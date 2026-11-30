// SPDX-License-Identifier: GPL-2.0-only
/*
 * Google Laguna (Tensor G5) memory fabric devfreq driver.
 *
 * Discovers silicon-binned OPPs for memory and fabric domains (GMC, MEMSS,
 * FABHBW, and auxiliary fabrics) from the Central Power Manager (CPM)
 * power-block service, reads live hardware operating frequencies over the
 * LPCM mailbox service, and forwards devfreq PM QoS min/max frequency votes
 * to the CPM MIPM service.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/delay.h>
#include <linux/devfreq.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/minmax.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pm_opp.h>
#include <linux/pm_qos.h>
#include <linux/slab.h>
#include <linux/string.h>
#include <linux/types.h>
#include <soc/google/goog_cpm_service_ids.h>
#include <soc/google/goog_mba_cpm_iface.h>

#define LGA_CPM_MAX_DOMAINS		48U
#define LGA_CPM_MAX_OPPS		32U
#define LGA_CPM_MBOX_TIMEOUT_MS		3000U
#define LGA_CPM_MIPM_TIMEOUT_MS		10000U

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

#define LGA_LPCM_CMD_GET_PF_STATE	0x03U
#define LGA_LPCM_ID_MASK		GENMASK(15, 8)
#define LGA_LPCM_RESP_LEVEL_MASK	GENMASK(15, 8)
#define LGA_LPCM_STATUS_BUSY_RETRY	2U

#define LGA_MIPM_MSG_SET_VOTE		0x1U
#define LGA_MIPM_FABRIC_MAX_CMD		0x17U
#define LGA_MIPM_FABRIC_MIN_CMD		0x18U
#define LGA_MIPM_GMC_MAX_CMD		0x1bU
#define LGA_MIPM_GMC_MIN_CMD		0x1cU
#define LGA_MIPM_ID_MASK		GENMASK(15, 8)
#define LGA_MIPM_CMD_MASK		GENMASK(7, 0)
#define LGA_MIPM_RESP_ERR_REJECTED	0x8U

#define LGA_LPCM_FABRIC_FIRST		0x08U
#define LGA_LPCM_FABRIC_LAST		0x0dU
#define LGA_LPCM_GMC_FIRST		0x25U
#define LGA_LPCM_GMC_LAST		0x28U

struct lga_fabric_opp {
	unsigned long freq_hz;
	unsigned long u_volt;
	u8 level;
	bool enabled;
};

struct lga_mem_fabric {
	struct device *dev;
	struct cpm_iface_client *client;
	struct devfreq *devfreq;
	struct devfreq_dev_profile profile;
	struct notifier_block nb_min;
	struct notifier_block nb_max;

	const char *domain_name;
	u32 lpcm_id;
	u32 mipm_id;
	u8 min_cmd;
	u8 max_cmd;

	unsigned int nr_opps;
	unsigned int nr_enabled;
	struct lga_fabric_opp opps[LGA_CPM_MAX_OPPS];
	unsigned long min_rate;
	unsigned long max_rate;
	u8 min_opp_level;
	u8 max_opp_level;
};

/* Maps LPCM IDs 0x08..0x0d (fabhbw, memss, fabmed, fabrt, fabstby, fabsyss). */
static const u32 lga_fabric_lpcm_to_mipm[] = {
	4U, 5U, 0U, 2U, 3U, 1U,
};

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

static int lga_mem_fabric_query_opps(struct lga_mem_fabric *fab)
{
	struct cpm_iface_payload resp;
	unsigned int nr_cpm_domains, cpm_dom;
	bool found = false;
	int ret;

	ret = lga_cpm_send_pwrblk(fab->client, LGA_PWRBLK_CMD_GET_NUM_DOMAINS,
				  &resp);
	if (ret)
		return dev_err_probe(fab->dev, ret,
				     "failed to query CPM domain count\n");

	nr_cpm_domains = min_t(unsigned int,
			       FIELD_GET(LGA_PWRBLK_COUNT_MASK, resp.payload[0]),
			       LGA_CPM_MAX_DOMAINS);

	for (cpm_dom = 0; cpm_dom < nr_cpm_domains; cpm_dom++) {
		u32 cmd = FIELD_PREP(LGA_PWRBLK_CMD_MASK, LGA_PWRBLK_CMD_GET_DOM_INFO) |
			  FIELD_PREP(LGA_PWRBLK_DOM_MASK, cpm_dom);
		unsigned int num_opps, pair, slot;
		char name[9];

		ret = lga_cpm_send_pwrblk(fab->client, cmd, &resp);
		if (ret)
			return ret;

		memcpy(name, &resp.payload[1], 8);
		name[8] = '\0';
		if (strcmp(name, fab->domain_name))
			continue;

		found = true;
		num_opps = min_t(unsigned int,
				 FIELD_GET(LGA_PWRBLK_COUNT_MASK, resp.payload[0]),
				 LGA_CPM_MAX_OPPS);

		for (pair = 0; pair < num_opps; pair += 2) {
			u32 opp_cmd = FIELD_PREP(LGA_PWRBLK_CMD_MASK,
						 LGA_PWRBLK_CMD_GET_OPPS) |
				      FIELD_PREP(LGA_PWRBLK_DOM_MASK, cpm_dom) |
				      FIELD_PREP(LGA_PWRBLK_PAIR_MASK, pair);

			ret = lga_cpm_send_pwrblk(fab->client, opp_cmd, &resp);
			if (ret)
				return ret;

			for (slot = 0; slot < 2 && pair + slot < num_opps; slot++) {
				u32 raw = resp.payload[1 + slot];
				u32 freq_mhz = FIELD_GET(LGA_OPP_FREQ_MASK, raw);
				u32 volt_mv = FIELD_GET(LGA_OPP_VOLT_MASK, raw);
				struct lga_fabric_opp *opp;

				if (!(raw & LGA_OPP_FLAGS_MASK) || !freq_mhz)
					continue;
				if (fab->nr_opps >= ARRAY_SIZE(fab->opps))
					break;

				opp = &fab->opps[fab->nr_opps++];
				opp->freq_hz = (unsigned long)freq_mhz * 1000000UL;
				opp->u_volt = (volt_mv == LGA_OPP_VOLT_SENTINEL) ?
					      0UL : (unsigned long)volt_mv * 1000UL;
				opp->level = pair + slot;
				opp->enabled = !!(raw & LGA_OPP_ENABLE_BIT);
				if (opp->enabled) {
					fab->nr_enabled++;
					if (!fab->min_rate || opp->freq_hz < fab->min_rate) {
						fab->min_rate = opp->freq_hz;
						fab->min_opp_level = opp->level;
					}
					if (opp->freq_hz > fab->max_rate) {
						fab->max_rate = opp->freq_hz;
						fab->max_opp_level = opp->level;
					}
				}
			}
		}
		break;
	}

	if (!found || !fab->nr_enabled)
		return -ENODEV;

	return 0;
}

static const struct lga_fabric_opp *
lga_mem_fabric_find_by_level(const struct lga_mem_fabric *fab, u8 level)
{
	unsigned int i;

	for (i = 0; i < fab->nr_opps; i++) {
		if (fab->opps[i].level == level)
			return &fab->opps[i];
	}
	return NULL;
}

static int lga_mem_fabric_send_mipm(struct lga_mem_fabric *fab, u8 cmd_id,
				    u32 level)
{
	struct cpm_iface_payload req_msg = {
		.payload = {
			LGA_MIPM_MSG_SET_VOTE,
			FIELD_PREP(LGA_MIPM_ID_MASK, fab->mipm_id) |
			FIELD_PREP(LGA_MIPM_CMD_MASK, cmd_id),
			level,
		},
	};
	struct cpm_iface_payload resp = { };
	struct cpm_iface_req req = {
		.msg_type = REQUEST_MSG,
		.req_msg = &req_msg,
		.resp_msg = &resp,
		.dst_id = CPM_COMMON_MIPM_SERVICE,
		.tout_ms = LGA_CPM_MIPM_TIMEOUT_MS,
	};
	int ret;

	ret = cpm_send_message(fab->client, &req);
	if (ret) {
		dev_err(fab->dev, "MIPM vote failed (cmd=%#x lvl=%u): %d\n",
			cmd_id, level, ret);
		return ret;
	}

	if (resp.payload[1] == LGA_MIPM_RESP_ERR_REJECTED) {
		dev_err(fab->dev, "MIPM vote rejected (cmd=%#x lvl=%u)\n",
			cmd_id, level);
		return -EIO;
	}

	return 0;
}

static int lga_mem_fabric_get_cur_freq(struct device *dev, unsigned long *freq)
{
	struct lga_mem_fabric *fab = dev_get_drvdata(dev);
	struct cpm_iface_payload req_msg = {
		.payload = {
			FIELD_PREP(LGA_LPCM_ID_MASK, fab->lpcm_id) |
			LGA_LPCM_CMD_GET_PF_STATE,
			0,
			0,
		},
	};
	struct cpm_iface_payload resp = { };
	struct cpm_iface_req req = {
		.msg_type = REQUEST_MSG,
		.req_msg = &req_msg,
		.resp_msg = &resp,
		.dst_id = CPM_COMMON_LPCM_SERVICE,
		.tout_ms = LGA_CPM_MIPM_TIMEOUT_MS,
	};
	const struct lga_fabric_opp *opp;
	unsigned int attempt;
	u8 level;
	int ret;

	for (attempt = 0; attempt < LGA_LPCM_STATUS_BUSY_RETRY; attempt++) {
		memset(&resp, 0, sizeof(resp));
		ret = cpm_send_message(fab->client, &req);
		if (ret)
			return ret;

		if (!resp.payload[0])
			break;

		usleep_range(50, 100);
	}

	if (resp.payload[0])
		return -EIO;

	level = FIELD_GET(LGA_LPCM_RESP_LEVEL_MASK, resp.payload[1]);
	opp = lga_mem_fabric_find_by_level(fab, level);
	if (!opp) {
		dev_err(dev, "unknown live PF level %u for %s\n",
			level, fab->domain_name);
		return -EINVAL;
	}

	*freq = opp->freq_hz;
	return 0;
}

static int lga_mem_fabric_target(struct device *dev, unsigned long *freq,
				 u32 flags)
{
	struct dev_pm_opp *opp;

	opp = devfreq_recommended_opp(dev, freq, flags);
	if (IS_ERR(opp))
		return PTR_ERR(opp);

	*freq = dev_pm_opp_get_freq(opp);
	dev_pm_opp_put(opp);
	return 0;
}

static int lga_mem_fabric_qos_min_notify(struct notifier_block *nb,
					 unsigned long val, void *v)
{
	struct lga_mem_fabric *fab =
		container_of(nb, struct lga_mem_fabric, nb_min);
	struct dev_pm_opp *opp;
	unsigned long freq_hz;
	s32 qos_khz;
	u32 level;

	qos_khz = dev_pm_qos_read_value(fab->dev, DEV_PM_QOS_MIN_FREQUENCY);
	if (qos_khz < 0)
		return NOTIFY_OK;

	freq_hz = clamp_t(unsigned long, (unsigned long)qos_khz * 1000UL,
			  fab->min_rate, fab->max_rate);
	opp = dev_pm_opp_find_freq_ceil(fab->dev, &freq_hz);
	if (IS_ERR(opp)) {
		level = fab->max_opp_level;
	} else {
		level = dev_pm_opp_get_level(opp);
		dev_pm_opp_put(opp);
	}

	lga_mem_fabric_send_mipm(fab, fab->min_cmd, level);
	return NOTIFY_OK;
}

static int lga_mem_fabric_qos_max_notify(struct notifier_block *nb,
					 unsigned long val, void *v)
{
	struct lga_mem_fabric *fab =
		container_of(nb, struct lga_mem_fabric, nb_max);
	struct dev_pm_opp *opp;
	unsigned long freq_hz;
	s32 qos_khz;
	u32 level;

	qos_khz = dev_pm_qos_read_value(fab->dev, DEV_PM_QOS_MAX_FREQUENCY);
	if (qos_khz < 0)
		return NOTIFY_OK;

	if (qos_khz == PM_QOS_MAX_FREQUENCY_DEFAULT_VALUE)
		freq_hz = fab->max_rate;
	else
		freq_hz = clamp_t(unsigned long, (unsigned long)qos_khz * 1000UL,
				  fab->min_rate, fab->max_rate);

	opp = dev_pm_opp_find_freq_floor(fab->dev, &freq_hz);
	if (IS_ERR(opp)) {
		level = fab->min_opp_level;
	} else {
		level = dev_pm_opp_get_level(opp);
		dev_pm_opp_put(opp);
	}

	lga_mem_fabric_send_mipm(fab, fab->max_cmd, level);
	return NOTIFY_OK;
}

static void lga_mem_fabric_free_client(void *data)
{
	cpm_iface_free_client(data);
}

static void lga_mem_fabric_remove_opps(void *data)
{
	dev_pm_opp_remove_all_dynamic(data);
}

static void lga_mem_fabric_remove_min_nb(void *data)
{
	struct lga_mem_fabric *fab = data;

	dev_pm_qos_remove_notifier(fab->dev, &fab->nb_min,
				   DEV_PM_QOS_MIN_FREQUENCY);
}

static void lga_mem_fabric_remove_max_nb(void *data)
{
	struct lga_mem_fabric *fab = data;

	dev_pm_qos_remove_notifier(fab->dev, &fab->nb_max,
				   DEV_PM_QOS_MAX_FREQUENCY);
}

static int lga_mem_fabric_resolve_mipm(struct lga_mem_fabric *fab)
{
	if (fab->lpcm_id >= LGA_LPCM_FABRIC_FIRST &&
	    fab->lpcm_id <= LGA_LPCM_FABRIC_LAST) {
		fab->mipm_id = lga_fabric_lpcm_to_mipm[fab->lpcm_id -
						       LGA_LPCM_FABRIC_FIRST];
		fab->min_cmd = LGA_MIPM_FABRIC_MIN_CMD;
		fab->max_cmd = LGA_MIPM_FABRIC_MAX_CMD;
		return 0;
	}

	if (fab->lpcm_id >= LGA_LPCM_GMC_FIRST &&
	    fab->lpcm_id <= LGA_LPCM_GMC_LAST) {
		fab->mipm_id = 0U;
		fab->min_cmd = LGA_MIPM_GMC_MIN_CMD;
		fab->max_cmd = LGA_MIPM_GMC_MAX_CMD;
		return 0;
	}

	return -EINVAL;
}

static int lga_mem_fabric_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct lga_mem_fabric *fab;
	unsigned long init_freq = 0;
	unsigned int i;
	int ret;

	fab = devm_kzalloc(dev, sizeof(*fab), GFP_KERNEL);
	if (!fab)
		return -ENOMEM;

	fab->dev = dev;
	platform_set_drvdata(pdev, fab);

	ret = of_property_read_string(dev->of_node, "google,domain-name",
				      &fab->domain_name);
	if (ret)
		return dev_err_probe(dev, ret, "missing google,domain-name\n");

	ret = of_property_read_u32(dev->of_node, "google,lpcm-id",
				   &fab->lpcm_id);
	if (ret)
		return dev_err_probe(dev, ret, "missing google,lpcm-id\n");

	ret = lga_mem_fabric_resolve_mipm(fab);
	if (ret)
		return dev_err_probe(dev, ret, "unsupported lpcm-id %#x\n",
				     fab->lpcm_id);

	fab->client = cpm_iface_request_client(dev, 0, NULL, NULL);
	if (IS_ERR(fab->client))
		return dev_err_probe(dev, PTR_ERR(fab->client),
				     "failed to request CPM client\n");

	ret = devm_add_action_or_reset(dev, lga_mem_fabric_free_client,
				       fab->client);
	if (ret)
		return ret;

	ret = lga_mem_fabric_query_opps(fab);
	if (ret)
		return dev_err_probe(dev, ret,
				     "failed to query OPPs for %s\n",
				     fab->domain_name);

	for (i = 0; i < fab->nr_opps; i++) {
		const struct lga_fabric_opp *o = &fab->opps[i];
		struct dev_pm_opp_data opp_data = {
			.level = o->level,
			.freq = o->freq_hz,
			.u_volt = o->u_volt,
		};

		ret = dev_pm_opp_add_dynamic(dev, &opp_data);
		if (ret) {
			dev_pm_opp_remove_all_dynamic(dev);
			return ret;
		}
		if (!o->enabled) {
			ret = dev_pm_opp_disable(dev, o->freq_hz);
			if (ret) {
				dev_pm_opp_remove_all_dynamic(dev);
				return ret;
			}
		}
	}

	ret = devm_add_action_or_reset(dev, lga_mem_fabric_remove_opps, dev);
	if (ret)
		return ret;

	fab->nb_min.notifier_call = lga_mem_fabric_qos_min_notify;
	ret = dev_pm_qos_add_notifier(dev, &fab->nb_min,
				      DEV_PM_QOS_MIN_FREQUENCY);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add min QoS notifier\n");

	ret = devm_add_action_or_reset(dev, lga_mem_fabric_remove_min_nb, fab);
	if (ret)
		return ret;

	fab->nb_max.notifier_call = lga_mem_fabric_qos_max_notify;
	ret = dev_pm_qos_add_notifier(dev, &fab->nb_max,
				      DEV_PM_QOS_MAX_FREQUENCY);
	if (ret)
		return dev_err_probe(dev, ret, "failed to add max QoS notifier\n");

	ret = devm_add_action_or_reset(dev, lga_mem_fabric_remove_max_nb, fab);
	if (ret)
		return ret;

	if (lga_mem_fabric_get_cur_freq(dev, &init_freq))
		init_freq = fab->min_rate;

	fab->profile.initial_freq = init_freq;
	fab->profile.polling_ms = 0;
	fab->profile.target = lga_mem_fabric_target;
	fab->profile.get_cur_freq = lga_mem_fabric_get_cur_freq;

	fab->devfreq = devm_devfreq_add_device(dev, &fab->profile,
					       DEVFREQ_GOV_USERSPACE, NULL);
	if (IS_ERR(fab->devfreq))
		return dev_err_probe(dev, PTR_ERR(fab->devfreq),
				     "failed to register devfreq for %s\n",
				     fab->domain_name);

	dev_info(dev, "Laguna %s fabric devfreq ready: %u OPPs (%lu-%lu MHz, cur=%lu MHz)\n",
		 fab->domain_name, fab->nr_enabled,
		 fab->min_rate / 1000000UL, fab->max_rate / 1000000UL,
		 init_freq / 1000000UL);
	return 0;
}

static void lga_mem_fabric_shutdown(struct platform_device *pdev)
{
	struct lga_mem_fabric *fab = platform_get_drvdata(pdev);

	if (!fab || !fab->client)
		return;

	lga_mem_fabric_send_mipm(fab, fab->min_cmd, fab->min_opp_level);
	lga_mem_fabric_send_mipm(fab, fab->max_cmd, fab->max_opp_level);
}

static const struct of_device_id lga_mem_fabric_of_match[] = {
	{ .compatible = "google,lga-mem-fabric" },
	{ }
};
MODULE_DEVICE_TABLE(of, lga_mem_fabric_of_match);

static struct platform_driver lga_mem_fabric_driver = {
	.probe = lga_mem_fabric_probe,
	.shutdown = lga_mem_fabric_shutdown,
	.driver = {
		.name = "google-lga-mem-fabric",
		.of_match_table = lga_mem_fabric_of_match,
	},
};
module_platform_driver(lga_mem_fabric_driver);

MODULE_AUTHOR("Bobby Bones <saariuscrypto@gmail.com>");
MODULE_DESCRIPTION("Google Laguna (Tensor G5) memory fabric devfreq driver");
MODULE_LICENSE("GPL");
