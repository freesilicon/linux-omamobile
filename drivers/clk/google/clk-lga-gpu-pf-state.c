// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google Laguna (Tensor G5) GPU PFSM clock provider.
 *
 * Discovers silicon-binned "gpu" OPPs from the Central Power Manager (CPM)
 * power-block service over goog_mba_cpm_iface, drives the non-secure GPU
 * PFSM CSRs and fabric vote registers when the GPU power domain is active,
 * and saves/restores the target frequency across runtime suspend/resume.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/clk-provider.h>
#include <linux/delay.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/io.h>
#include <linux/iopoll.h>
#include <linux/limits.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/moduleparam.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/of_platform.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/pm_runtime.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/types.h>
#include <soc/google/goog_cpm_service_ids.h>
#include <soc/google/goog_mba_cpm_iface.h>
#include <soc/google/lga_gpu_pf_state.h>

#define LGA_CPM_MAX_DOMAINS		48U
#define LGA_CPM_MAX_OPPS		32U
#define LGA_CPM_MBOX_TIMEOUT_MS		3000U

#define LGA_PWRBLK_CMD_GET_NUM_DOMAINS	0x0003U
#define LGA_PWRBLK_CMD_GET_DOM_INFO	0x0103U
#define LGA_PWRBLK_CMD_GET_OPPS		0x0203U

#define LGA_PWRBLK_CMD_MASK		GENMASK(15, 0)
#define LGA_PWRBLK_DOM_MASK		GENMASK(23, 16)
#define LGA_PWRBLK_PAIR_MASK		GENMASK(31, 24)
#define LGA_PWRBLK_COUNT_MASK		GENMASK(7, 0)

#define LGA_OPP_FREQ_MASK		GENMASK(13, 0)
#define LGA_OPP_ENABLE_BIT		BIT(14)
#define LGA_OPP_VOLT_MASK		GENMASK(29, 16)
#define LGA_OPP_VALID_BIT		BIT(30)
#define LGA_OPP_FLAGS_MASK		(LGA_OPP_ENABLE_BIT | LGA_OPP_VALID_BIT)
#define LGA_OPP_VOLT_SENTINEL		0x3fffU

#define LGA_GPU_PFSM_CTRL_OFF		0x00U
#define LGA_GPU_PFSM_TRIG_OFF		0x04U
#define LGA_GPU_PFSM_STATUS_OFF		0x08U
#define LGA_GPU_PFSM_LEVEL_SHIFT	1U
#define LGA_GPU_PFSM_LEVEL_MASK		GENMASK(4, 0)
#define LGA_GPU_PFSM_STATE_MASK		GENMASK(6, 5)
#define LGA_GPU_PFSM_STATE_READY	0x20U
#define LGA_GPU_PFSM_ERR_READY_MASK	0x320U
#define LGA_GPU_PFSM_TIMEOUT_US		1000U

#define LGA_GPU_FABRIC_VOTE_OFF		0x1cU
#define LGA_GPU_FABRIC_TRIG_OFF		0x40U
#define LGA_GPU_FABRIC_ENABLE_BIT	BIT(15)
#define LGA_GPU_FABRIC_MAX_STATES	32U
#define LGA_GPU_FABRIC_MIN_UNSET	UINT_MAX

static bool fabric_vote_enable = true;
module_param(fabric_vote_enable, bool, 0644);
MODULE_PARM_DESC(fabric_vote_enable,
		 "Enable GPU-coupled 3-bus IRM fabric voting (FABHBW/MEMSS/GMC; default true)");

static unsigned int fabric_vote_min_levels[3] = {
	LGA_GPU_FABRIC_MIN_UNSET,
	LGA_GPU_FABRIC_MIN_UNSET,
	LGA_GPU_FABRIC_MIN_UNSET,
};

static unsigned int nr_fabric_vote_min_levels;
module_param_array(fabric_vote_min_levels, uint, &nr_fabric_vote_min_levels, 0644);
MODULE_PARM_DESC(fabric_vote_min_levels,
		 "Override minimum PF-state levels (fabhbw,memss,gmc) where 0 is fastest");

struct lga_gpu_opp {
	unsigned long freq_hz;
	unsigned long u_volt;
	u8 level;
	bool enabled;
};

struct lga_gpu_fabric_vote {
	u32 v0;
	u32 v1;
	u32 v2;
};

struct lga_gpu_pf_state {
	struct device *dev;
	struct clk_hw hw;
	void __iomem *pfsm;
	void __iomem *fabric;
	struct mutex lock; /* serializes PFSM and fabric vote updates */

	unsigned int nr_opps;
	unsigned int nr_enabled;
	struct lga_gpu_opp opps[LGA_CPM_MAX_OPPS];

	unsigned int nr_fabric_states;
	struct lga_gpu_fabric_vote fabric_votes[LGA_GPU_FABRIC_MAX_STATES];
	u32 dt_fabric_min_levels[3];

	unsigned long saved_rate;
	unsigned long min_rate;
};

static inline struct lga_gpu_pf_state *hw_to_pf_state(struct clk_hw *hw)
{
	return container_of(hw, struct lga_gpu_pf_state, hw);
}

static int lga_cpm_send_pwrblk(struct cpm_iface_client *client, u32 cmd,
			       struct cpm_iface_payload *resp)
{
	struct cpm_iface_payload req_msg = {
		.payload = { cmd, 0, 0 },
	};
	struct cpm_iface_req req = {
		.msg_type = REQUEST_MSG,
		.req_msg = &req_msg,
		.resp_msg = resp,
		.dst_id = CPM_COMMON_PWRBLK_SERVICE,
		.tout_ms = LGA_CPM_MBOX_TIMEOUT_MS,
	};

	memset(resp, 0, sizeof(*resp));
	return cpm_send_message(client, &req);
}

static int lga_gpu_pf_state_query_opps(struct lga_gpu_pf_state *pf,
				       const char *domain_name)
{
	struct cpm_iface_client *client;
	struct cpm_iface_payload resp;
	unsigned int nr_cpm_domains, cpm_dom;
	bool found = false;
	int ret;

	client = cpm_iface_request_client(pf->dev, 0, NULL, NULL);
	if (IS_ERR(client))
		return dev_err_probe(pf->dev, PTR_ERR(client),
				     "failed to request CPM client\n");

	ret = lga_cpm_send_pwrblk(client, LGA_PWRBLK_CMD_GET_NUM_DOMAINS, &resp);
	if (ret) {
		dev_err_probe(pf->dev, ret, "failed to query CPM domain count\n");
		goto out_free;
	}

	nr_cpm_domains = min_t(unsigned int,
			       FIELD_GET(LGA_PWRBLK_COUNT_MASK, resp.payload[0]),
			       LGA_CPM_MAX_DOMAINS);

	for (cpm_dom = 0; cpm_dom < nr_cpm_domains; cpm_dom++) {
		u32 cmd = FIELD_PREP(LGA_PWRBLK_CMD_MASK, LGA_PWRBLK_CMD_GET_DOM_INFO) |
			  FIELD_PREP(LGA_PWRBLK_DOM_MASK, cpm_dom);
		unsigned int num_opps, pair, slot;
		char name[9];

		ret = lga_cpm_send_pwrblk(client, cmd, &resp);
		if (ret)
			goto out_free;

		memcpy(name, &resp.payload[1], 8);
		name[8] = '\0';
		if (strcmp(name, domain_name))
			continue;

		found = true;
		num_opps = min_t(unsigned int,
				 FIELD_GET(LGA_PWRBLK_COUNT_MASK, resp.payload[0]),
				 LGA_CPM_MAX_OPPS);

		for (pair = 0; pair < num_opps; pair += 2) {
			u32 opp_cmd = FIELD_PREP(LGA_PWRBLK_CMD_MASK, LGA_PWRBLK_CMD_GET_OPPS) |
				      FIELD_PREP(LGA_PWRBLK_DOM_MASK, cpm_dom) |
				      FIELD_PREP(LGA_PWRBLK_PAIR_MASK, pair);

			ret = lga_cpm_send_pwrblk(client, opp_cmd, &resp);
			if (ret)
				goto out_free;

			for (slot = 0; slot < 2 && pair + slot < num_opps; slot++) {
				u32 raw = resp.payload[1 + slot];
				u32 freq_mhz = FIELD_GET(LGA_OPP_FREQ_MASK, raw);
				u32 volt_mv = FIELD_GET(LGA_OPP_VOLT_MASK, raw);
				struct lga_gpu_opp *opp;

				if (!(raw & LGA_OPP_FLAGS_MASK) || !freq_mhz)
					continue;
				if (pf->nr_opps >= ARRAY_SIZE(pf->opps))
					break;

				opp = &pf->opps[pf->nr_opps++];
				opp->freq_hz = (unsigned long)freq_mhz * 1000000UL;
				opp->u_volt = (volt_mv == LGA_OPP_VOLT_SENTINEL) ?
					      0UL : (unsigned long)volt_mv * 1000UL;
				opp->level = pair + slot;
				opp->enabled = !!(raw & LGA_OPP_ENABLE_BIT);
				if (opp->enabled) {
					pf->nr_enabled++;
					if (!pf->min_rate || opp->freq_hz < pf->min_rate)
						pf->min_rate = opp->freq_hz;
				}
			}
		}
		break;
	}

	if (!found || !pf->nr_enabled)
		ret = -ENODEV;

out_free:
	cpm_iface_free_client(client);
	return ret;
}

static const struct lga_gpu_opp *lga_gpu_find_by_level(const struct lga_gpu_pf_state *pf,
						       u8 level)
{
	unsigned int i;

	for (i = 0; i < pf->nr_opps; i++) {
		if (pf->opps[i].level == level)
			return &pf->opps[i];
	}
	return NULL;
}

static const struct lga_gpu_opp *lga_gpu_find_by_rate(const struct lga_gpu_pf_state *pf,
						      unsigned long rate)
{
	unsigned int i;

	for (i = 0; i < pf->nr_opps; i++) {
		if (pf->opps[i].enabled && pf->opps[i].freq_hz == rate)
			return &pf->opps[i];
	}
	return NULL;
}

static u32 lga_gpu_fabric_min_level(const struct lga_gpu_pf_state *pf,
				    unsigned int idx)
{
	u32 override = READ_ONCE(fabric_vote_min_levels[idx]);

	if (override != LGA_GPU_FABRIC_MIN_UNSET)
		return override;

	return pf->dt_fabric_min_levels[idx];
}

static void lga_gpu_write_fabric_vote(struct lga_gpu_pf_state *pf, u8 level)
{
	const struct lga_gpu_fabric_vote *v, *idle;
	u32 v0, v1, v2, val, trig;

	if (!pf->fabric || !pf->nr_fabric_states ||
	    level >= pf->nr_fabric_states)
		return;

	if (readl_poll_timeout(pf->fabric + LGA_GPU_FABRIC_TRIG_OFF,
			       trig, trig == 0, 2, 10000)) {
		dev_warn_ratelimited(pf->dev,
				     "IRM fabric trigger busy (trig=%#x)\n",
				     trig);
		return;
	}

	idle = &pf->fabric_votes[pf->nr_fabric_states - 1];
	if (!READ_ONCE(fabric_vote_enable)) {
		v0 = idle->v0;
		v1 = idle->v1;
		v2 = idle->v2;
	} else {
		v = &pf->fabric_votes[level];
		v0 = clamp_t(u32, max(v->v0, lga_gpu_fabric_min_level(pf, 0)),
			     0U, idle->v0);
		v1 = clamp_t(u32, max(v->v1, lga_gpu_fabric_min_level(pf, 1)),
			     0U, idle->v1);
		v2 = clamp_t(u32, max(v->v2, lga_gpu_fabric_min_level(pf, 2)),
			     0U, idle->v2);
	}

	val = LGA_GPU_FABRIC_ENABLE_BIT |
	      ((v0 & 0xfU) << 8) |
	      ((v1 & 0xfU) << 4) |
	      (v2 & 0xfU);
	writel(val, pf->fabric + LGA_GPU_FABRIC_VOTE_OFF);
	writel(0x1U, pf->fabric + LGA_GPU_FABRIC_TRIG_OFF);
}

static int lga_gpu_set_rate_hw(struct lga_gpu_pf_state *pf, unsigned long rate)
{
	const struct lga_gpu_opp *opp = lga_gpu_find_by_rate(pf, rate);
	u32 status;
	int ret = 0;

	if (!opp)
		return -EINVAL;

	mutex_lock(&pf->lock);

	status = readl(pf->pfsm + LGA_GPU_PFSM_STATUS_OFF);
	if ((status & LGA_GPU_PFSM_LEVEL_MASK) == opp->level) {
		lga_gpu_write_fabric_vote(pf, opp->level);
		pf->saved_rate = rate;
		goto out_unlock;
	}

	if ((status & LGA_GPU_PFSM_STATE_MASK) != LGA_GPU_PFSM_STATE_READY) {
		dev_err(pf->dev, "LPCM not ready for PFSM change (status=%#x)\n",
			status);
		ret = -EIO;
		goto out_unlock;
	}

	writel(((u32)opp->level << LGA_GPU_PFSM_LEVEL_SHIFT) | 0x1U,
	       pf->pfsm + LGA_GPU_PFSM_CTRL_OFF);
	writel(0x1U, pf->pfsm + LGA_GPU_PFSM_TRIG_OFF);

	ret = readl_poll_timeout(pf->pfsm + LGA_GPU_PFSM_STATUS_OFF,
				 status,
				 (status & LGA_GPU_PFSM_LEVEL_MASK) == opp->level,
				 10, LGA_GPU_PFSM_TIMEOUT_US);
	if (ret) {
		dev_err(pf->dev, "PFSM transition to level %u timed out (status=%#x)\n",
			opp->level, status);
		ret = -ETIMEDOUT;
		goto out_unlock;
	}

	if ((status & LGA_GPU_PFSM_ERR_READY_MASK) != LGA_GPU_PFSM_STATE_READY) {
		dev_err(pf->dev, "PFSM error on level %u (status=%#x)\n",
			opp->level, status);
		ret = -EIO;
		goto out_unlock;
	}

	lga_gpu_write_fabric_vote(pf, opp->level);
	pf->saved_rate = rate;

out_unlock:
	mutex_unlock(&pf->lock);
	return ret;
}

static unsigned long lga_gpu_pf_state_recalc_rate(struct clk_hw *hw,
						  unsigned long parent_rate)
{
	struct lga_gpu_pf_state *pf = hw_to_pf_state(hw);
	const struct lga_gpu_opp *opp;
	unsigned long rate = pf->saved_rate ? pf->saved_rate : pf->min_rate;
	int rpm_ret;

	rpm_ret = pm_runtime_get_if_active(pf->dev);
	if (rpm_ret <= 0)
		return rate;

	opp = lga_gpu_find_by_level(pf, readl(pf->pfsm + LGA_GPU_PFSM_STATUS_OFF) &
					LGA_GPU_PFSM_LEVEL_MASK);
	if (opp)
		rate = opp->freq_hz;

	pm_runtime_put_noidle(pf->dev);
	return rate;
}

static int lga_gpu_pf_state_determine_rate(struct clk_hw *hw,
					   struct clk_rate_request *req)
{
	struct lga_gpu_pf_state *pf = hw_to_pf_state(hw);
	unsigned long best_ceil = 0;
	unsigned long max_freq = 0;
	unsigned int i;

	for (i = 0; i < pf->nr_opps; i++) {
		unsigned long f = pf->opps[i].freq_hz;

		if (!pf->opps[i].enabled)
			continue;
		if (f > max_freq)
			max_freq = f;
		if (f >= req->rate && (!best_ceil || f < best_ceil))
			best_ceil = f;
	}

	req->rate = best_ceil ? best_ceil : max_freq;
	return 0;
}

static int lga_gpu_pf_state_set_rate(struct clk_hw *hw, unsigned long rate,
				     unsigned long parent_rate)
{
	struct lga_gpu_pf_state *pf = hw_to_pf_state(hw);
	int rpm_ret, ret;

	rpm_ret = pm_runtime_get_if_active(pf->dev);
	if (rpm_ret <= 0) {
		if (!lga_gpu_find_by_rate(pf, rate))
			return -EINVAL;
		mutex_lock(&pf->lock);
		pf->saved_rate = rate;
		mutex_unlock(&pf->lock);
		return 0;
	}

	ret = lga_gpu_set_rate_hw(pf, rate);
	pm_runtime_put_noidle(pf->dev);
	return ret;
}

static const struct clk_ops lga_gpu_pf_state_clk_ops = {
	.recalc_rate = lga_gpu_pf_state_recalc_rate,
	.determine_rate = lga_gpu_pf_state_determine_rate,
	.set_rate = lga_gpu_pf_state_set_rate,
};

int lga_gpu_pf_state_populate_opps(struct device *consumer_dev)
{
	struct device_node *clk_np;
	struct platform_device *clk_pdev;
	struct lga_gpu_pf_state *pf;
	unsigned int i;
	int ret = 0;

	if (!consumer_dev || !consumer_dev->of_node)
		return -EINVAL;

	clk_np = of_parse_phandle(consumer_dev->of_node, "clocks", 0);
	if (!clk_np)
		return -ENODEV;

	clk_pdev = of_find_device_by_node(clk_np);
	of_node_put(clk_np);
	if (!clk_pdev)
		return -EPROBE_DEFER;

	pf = platform_get_drvdata(clk_pdev);
	if (!pf) {
		put_device(&clk_pdev->dev);
		return -EPROBE_DEFER;
	}

	for (i = 0; i < pf->nr_opps; i++) {
		const struct lga_gpu_opp *o = &pf->opps[i];
		struct dev_pm_opp_data opp_data = {
			.level = o->level,
			.freq = o->freq_hz,
			.u_volt = o->u_volt,
		};

		ret = dev_pm_opp_add_dynamic(consumer_dev, &opp_data);
		if (ret)
			break;
		if (!o->enabled) {
			ret = dev_pm_opp_disable(consumer_dev, o->freq_hz);
			if (ret)
				break;
		}
	}

	put_device(&clk_pdev->dev);
	return ret;
}
EXPORT_SYMBOL_GPL(lga_gpu_pf_state_populate_opps);

static int lga_gpu_pf_state_runtime_suspend(struct device *dev)
{
	struct lga_gpu_pf_state *pf = dev_get_drvdata(dev);
	const struct lga_gpu_opp *min_opp = lga_gpu_find_by_rate(pf, pf->min_rate);

	if (min_opp) {
		mutex_lock(&pf->lock);
		lga_gpu_write_fabric_vote(pf, min_opp->level);
		mutex_unlock(&pf->lock);
	}
	return 0;
}

static int lga_gpu_pf_state_runtime_resume(struct device *dev)
{
	struct lga_gpu_pf_state *pf = dev_get_drvdata(dev);
	const struct lga_gpu_opp *opp;
	u8 cur_level;

	if (pf->saved_rate) {
		int ret = lga_gpu_set_rate_hw(pf, pf->saved_rate);

		if (ret)
			dev_warn(dev, "failed to restore GPU rate %lu Hz (%d)\n",
				 pf->saved_rate, ret);
		return 0;
	}

	mutex_lock(&pf->lock);
	cur_level = readl(pf->pfsm + LGA_GPU_PFSM_STATUS_OFF) &
		    LGA_GPU_PFSM_LEVEL_MASK;
	opp = lga_gpu_find_by_level(pf, cur_level);
	if (opp)
		pf->saved_rate = opp->freq_hz;
	lga_gpu_write_fabric_vote(pf, cur_level);
	mutex_unlock(&pf->lock);
	return 0;
}

static const struct dev_pm_ops lga_gpu_pf_state_pm_ops = {
	RUNTIME_PM_OPS(lga_gpu_pf_state_runtime_suspend,
		       lga_gpu_pf_state_runtime_resume, NULL)
};

static int lga_gpu_pf_state_parse_fabric_votes(struct lga_gpu_pf_state *pf)
{
	struct device_node *np = pf->dev->of_node;
	u32 raw[LGA_GPU_FABRIC_MAX_STATES * 3];
	int count, states, i, ret;

	count = of_property_count_u32_elems(np, "google,pf-state-rates");
	if (count == -EINVAL)
		return 0;
	if (count < 0)
		return count;
	if (count % 3)
		return -EINVAL;

	states = count / 3;
	if (states > LGA_GPU_FABRIC_MAX_STATES)
		return -EINVAL;

	ret = of_property_read_u32_array(np, "google,pf-state-rates", raw, count);
	if (ret)
		return ret;

	for (i = 0; i < states; i++) {
		pf->fabric_votes[i].v0 = raw[i * 3];
		pf->fabric_votes[i].v1 = raw[i * 3 + 1];
		pf->fabric_votes[i].v2 = raw[i * 3 + 2];
	}
	pf->nr_fabric_states = states;

	ret = of_property_read_u32_array(np, "google,fabric-vote-min-levels",
					 pf->dt_fabric_min_levels, 3);
	if (ret && ret != -EINVAL)
		return ret;

	return 0;
}

static int lga_gpu_pf_state_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct clk_init_data init = {
		.name = "gpu_pf_state_clk",
		.ops = &lga_gpu_pf_state_clk_ops,
	};
	struct lga_gpu_pf_state *pf;
	struct resource *res;
	const char *domain_name = "gpu";
	int ret;

	pf = devm_kzalloc(dev, sizeof(*pf), GFP_KERNEL);
	if (!pf)
		return -ENOMEM;

	pf->dev = dev;
	mutex_init(&pf->lock);

	pf->pfsm = devm_platform_ioremap_resource_byname(pdev, "pfsm-ns");
	if (IS_ERR(pf->pfsm))
		return dev_err_probe(dev, PTR_ERR(pf->pfsm),
				     "failed to map pfsm-ns registers\n");

	res = platform_get_resource_byname(pdev, IORESOURCE_MEM, "fabric_vote");
	if (res) {
		pf->fabric = devm_ioremap(dev, res->start, resource_size(res));
		if (!pf->fabric)
			return -ENOMEM;
	}

	ret = lga_gpu_pf_state_parse_fabric_votes(pf);
	if (ret)
		return dev_err_probe(dev, ret, "invalid google,pf-state-rates\n");

	of_property_read_string(dev->of_node, "google,domain-name", &domain_name);
	ret = lga_gpu_pf_state_query_opps(pf, domain_name);
	if (ret)
		return ret;

	platform_set_drvdata(pdev, pf);

	/*
	 * Enable runtime PM before registering the clock so the common clock
	 * framework records core->rpm_enabled and runtime-resumes this device
	 * (and sswrp_gpu_pd) across clk_prepare_enable()/clk_set_rate().
	 */
	pm_runtime_set_suspended(dev);
	ret = devm_pm_runtime_enable(dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable runtime PM\n");

	pf->hw.init = &init;
	ret = devm_clk_hw_register(dev, &pf->hw);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register gpu_pf_state_clk\n");

	ret = devm_of_clk_add_hw_provider(dev, of_clk_hw_simple_get, &pf->hw);
	if (ret)
		return dev_err_probe(dev, ret, "failed to register clock provider\n");

	dev_info(dev, "Laguna GPU PFSM clock ready: %u OPPs (%u enabled, min=%lu MHz)\n",
		 pf->nr_opps, pf->nr_enabled, pf->min_rate / 1000000UL);
	return 0;
}

static const struct of_device_id lga_gpu_pf_state_of_match[] = {
	{ .compatible = "google,lga-gpu-pf-state" },
	{ }
};
MODULE_DEVICE_TABLE(of, lga_gpu_pf_state_of_match);

static struct platform_driver lga_gpu_pf_state_driver = {
	.probe = lga_gpu_pf_state_probe,
	.driver = {
		.name = "google-lga-gpu-pf-state",
		.of_match_table = lga_gpu_pf_state_of_match,
		.pm = pm_ptr(&lga_gpu_pf_state_pm_ops),
	},
};
module_platform_driver(lga_gpu_pf_state_driver);

MODULE_AUTHOR("Bobby Bones <saariuscrypto@gmail.com>");
MODULE_DESCRIPTION("Google Laguna (Tensor G5) GPU PFSM clock provider");
MODULE_LICENSE("GPL");
