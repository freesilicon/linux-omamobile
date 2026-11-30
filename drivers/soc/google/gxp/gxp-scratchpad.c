// SPDX-License-Identifier: GPL-2.0-only
/*
 * Clean-room direct-mode scratchpad provisioning and guarded DMA-coherent
 * fallback for Google Tensor Aurora DSP (GXP).
 *
 * Copyright (C) 2026 FreeSilicon Contributors
 */

#include <linux/device.h>
#include <linux/dma-mapping.h>
#include <linux/errno.h>
#include <linux/export.h>
#include <linux/gxp/gxp-scratchpad.h>
#include <linux/io.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/of_address.h>
#include <linux/sizes.h>
#include <linux/slab.h>
#include <linux/string.h>

#include "gxp-scratchpad-logic.h"

#define GXP_MAX_DT_PROTECTED_RANGES	8

static char *work_mode = "mcu";
module_param(work_mode, charp, 0444);
MODULE_PARM_DESC(work_mode, "Aurora DSP work mode: mcu (default) or direct");

static bool scratchpad_fallback = true;
module_param(scratchpad_fallback, bool, 0444);
MODULE_PARM_DESC(scratchpad_fallback,
		 "Allow guarded DMA-coherent scratchpad fallback in direct mode");

static unsigned long scratchpad_fallback_size = GXP_SCRATCHPAD_DEFAULT_FALLBACK_SIZE;
module_param(scratchpad_fallback_size, ulong, 0444);
MODULE_PARM_DESC(scratchpad_fallback_size,
		 "Direct-mode coherent scratchpad fallback size in bytes");

static const char *const gxp_protected_dt_props[] = {
	"gxp-secure-data-region",
	"gxp-mcu-fw-region",
	"gxp-fw-region",
};

enum gxp_work_mode gxp_parse_work_mode(const char *mode)
{
	if (!mode || strcmp(mode, "mcu") == 0)
		return GXP_WORK_MODE_MCU;

	return GXP_WORK_MODE_DIRECT;
}
EXPORT_SYMBOL_GPL(gxp_parse_work_mode);

static size_t gxp_collect_protected_ranges(struct device *dev,
					   const struct gxp_scratchpad_config *cfg,
					   struct gxp_logic_range *out,
					   size_t max_entries)
{
	size_t count = 0;
	size_t i;

	if (cfg && cfg->protected_ranges) {
		for (i = 0; i < cfg->num_protected && count < max_entries; i++) {
			out[count].base = cfg->protected_ranges[i].base;
			out[count].size = cfg->protected_ranges[i].size;
			count++;
		}
	}

	if (!dev || !dev->of_node)
		return count;

	for (i = 0; i < ARRAY_SIZE(gxp_protected_dt_props) && count < max_entries; i++) {
		struct device_node *np;
		struct resource res;
		int rc;

		np = of_parse_phandle(dev->of_node, gxp_protected_dt_props[i], 0);
		if (!np)
			continue;
		rc = of_address_to_resource(np, 0, &res);
		of_node_put(np);
		if (rc)
			continue;

		out[count].base = (u64)res.start;
		out[count].size = (u64)resource_size(&res);
		count++;
	}

	return count;
}

static bool gxp_lookup_dt_scratchpad(struct device *dev, u64 *base, u64 *size)
{
	struct device_node *np;
	struct resource res;
	int rc;

	if (!dev || !dev->of_node)
		return false;

	np = of_parse_phandle(dev->of_node, "gxp-scratchpad-region", 0);
	if (!np)
		return false;

	rc = of_address_to_resource(np, 0, &res);
	of_node_put(np);
	if (rc)
		return false;

	*base = (u64)res.start;
	*size = (u64)resource_size(&res);
	return true;
}

static void gxp_reset_region_struct(struct gxp_scratchpad_region *region)
{
	region->dev = NULL;
	region->vaddr = NULL;
	region->phys_addr = 0;
	region->dma_addr = 0;
	region->size = 0;
	region->source = GXP_SCRATCHPAD_SOURCE_NONE;
}

int gxp_scratchpad_init(struct device *dev,
			const struct gxp_scratchpad_config *cfg,
			struct gxp_scratchpad_region *region)
{
	struct gxp_logic_range protected_buf[GXP_MAX_DT_PROTECTED_RANGES];
	struct gxp_scratchpad_policy pol = { };
	struct gxp_scratchpad_plan plan = { };
	size_t nr_protected;
	dma_addr_t dma_handle;
	void *vaddr;
	int rc;

	if (!region)
		return -EINVAL;

	gxp_reset_region_struct(region);

	if (cfg) {
		pol.work_mode = (cfg->work_mode == GXP_WORK_MODE_DIRECT) ?
				GXP_LOGIC_MODE_DIRECT : GXP_LOGIC_MODE_MCU;
		pol.allow_coherent_fallback = cfg->allow_coherent_fallback;
		pol.fallback_size = cfg->fallback_size ?
				    cfg->fallback_size : scratchpad_fallback_size;
		pol.min_size = cfg->min_size;
		pol.max_size = cfg->max_size;
	} else {
		pol.work_mode = (gxp_parse_work_mode(work_mode) == GXP_WORK_MODE_DIRECT) ?
				GXP_LOGIC_MODE_DIRECT : GXP_LOGIC_MODE_MCU;
		pol.allow_coherent_fallback = scratchpad_fallback;
		pol.fallback_size = scratchpad_fallback_size;
	}

	if (pol.work_mode == GXP_LOGIC_MODE_MCU)
		return 0;

	if (!dev)
		return -EINVAL;

	nr_protected = gxp_collect_protected_ranges(dev, cfg, protected_buf,
						    ARRAY_SIZE(protected_buf));
	pol.page_size = PAGE_SIZE;
	pol.protected_ranges = protected_buf;
	pol.num_protected = nr_protected;
	pol.dt_present = gxp_lookup_dt_scratchpad(dev, &pol.dt_base, &pol.dt_size);

	rc = gxp_scratchpad_plan_init(&pol, &plan);
	if (rc) {
		dev_err(dev, "direct-mode scratchpad policy rejected (%d)\n", rc);
		return rc;
	}

	if (plan.source == GXP_LOGIC_SOURCE_DT) {
		vaddr = memremap((resource_size_t)plan.base, (size_t)plan.size,
				 MEMREMAP_WC);
		if (!vaddr) {
			dev_err(dev, "failed to memremap gxp-scratchpad-region\n");
			return -ENOMEM;
		}
		memset(vaddr, GXP_SCRATCHPAD_INIT_FILL_BYTE, (size_t)plan.size);

		region->dev = dev;
		region->vaddr = vaddr;
		region->phys_addr = (phys_addr_t)plan.base;
		region->size = (size_t)plan.size;
		region->source = GXP_SCRATCHPAD_SOURCE_DT;
		return 0;
	}

	vaddr = dma_alloc_coherent(dev, (size_t)plan.size, &dma_handle,
				   GFP_KERNEL | __GFP_ZERO);
	if (!vaddr)
		return -ENOMEM;

	rc = gxp_scratchpad_validate_iova((u64)dma_handle, plan.size,
					  cfg ? cfg->iova_window_base : 0,
					  cfg ? cfg->iova_window_size : 0,
					  PAGE_SIZE, protected_buf,
					  nr_protected);
	if (rc) {
		dev_err(dev,
			"coherent scratchpad fallback violated protection/IOVA guard (%d)\n",
			rc);
		memzero_explicit(vaddr, (size_t)plan.size);
		dma_free_coherent(dev, (size_t)plan.size, vaddr, dma_handle);
		return rc;
	}

	memset(vaddr, GXP_SCRATCHPAD_INIT_FILL_BYTE, (size_t)plan.size);
	region->dev = dev;
	region->vaddr = vaddr;
	region->dma_addr = dma_handle;
	region->size = (size_t)plan.size;
	region->source = GXP_SCRATCHPAD_SOURCE_COHERENT;
	return 0;
}
EXPORT_SYMBOL_GPL(gxp_scratchpad_init);

void gxp_scratchpad_exit(struct gxp_scratchpad_region *region)
{
	if (!region)
		return;

	if (region->vaddr) {
		if (region->source == GXP_SCRATCHPAD_SOURCE_DT) {
			memzero_explicit(region->vaddr, region->size);
			memunmap(region->vaddr);
		} else if (region->source == GXP_SCRATCHPAD_SOURCE_COHERENT &&
			   region->dev) {
			memzero_explicit(region->vaddr, region->size);
			dma_free_coherent(region->dev, region->size,
					  region->vaddr, region->dma_addr);
		}
	}

	gxp_reset_region_struct(region);
}
EXPORT_SYMBOL_GPL(gxp_scratchpad_exit);

#ifdef CONFIG_GOOGLE_GXP_KUNIT_TEST
#include "tests/gxp_scratchpad_kunit.c"
#endif

MODULE_LICENSE("GPL");
MODULE_AUTHOR("FreeSilicon Contributors");
MODULE_DESCRIPTION("Google Tensor Aurora DSP (GXP) direct-mode scratchpad support");
