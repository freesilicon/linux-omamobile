/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Pure C11/kernel-safe policy and address-validation helpers for Aurora DSP
 * (GXP) direct-mode scratchpad provisioning.
 *
 * Copyright (C) 2026 FreeSilicon Contributors
 */

#ifndef _GXP_SCRATCHPAD_LOGIC_H
#define _GXP_SCRATCHPAD_LOGIC_H

#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/types.h>
#else
#include <errno.h>
#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#ifndef u64
#define u64 unsigned long long
#endif
#ifndef UINT64_MAX
#define UINT64_MAX (~0ULL)
#endif
#endif

#define GXP_SCRATCHPAD_DEFAULT_MIN_SIZE		(32U * 1024U)
#define GXP_SCRATCHPAD_DEFAULT_FALLBACK_SIZE	(384U * 1024U)
#define GXP_SCRATCHPAD_DEFAULT_MAX_SIZE		(16U * 1024U * 1024U)
#define GXP_SCRATCHPAD_PAGE_SIZE		(4096U)
#define GXP_SCRATCHPAD_INIT_FILL_BYTE		0x66U

enum gxp_logic_work_mode {
	GXP_LOGIC_MODE_MCU = 0,
	GXP_LOGIC_MODE_DIRECT = 1,
};

enum gxp_logic_source {
	GXP_LOGIC_SOURCE_NONE = 0,
	GXP_LOGIC_SOURCE_DT = 1,
	GXP_LOGIC_SOURCE_COHERENT = 2,
};

struct gxp_logic_range {
	u64 base;
	u64 size;
};

struct gxp_scratchpad_policy {
	enum gxp_logic_work_mode work_mode;
	bool dt_present;
	u64 dt_base;
	u64 dt_size;
	bool allow_coherent_fallback;
	u64 fallback_size;
	u64 min_size;
	u64 max_size;
	u64 page_size;
	const struct gxp_logic_range *protected_ranges;
	size_t num_protected;
};

struct gxp_scratchpad_plan {
	enum gxp_logic_source source;
	u64 base;
	u64 size;
};

static inline bool gxp_logic_range_end(u64 base, u64 size, u64 *end_out)
{
	if (!size || base > UINT64_MAX - size)
		return false;
	*end_out = base + size;
	return true;
}

static inline bool gxp_logic_ranges_overlap(u64 a_base, u64 a_size,
					    u64 b_base, u64 b_size)
{
	u64 a_end;
	u64 b_end;

	if (!a_size || !b_size)
		return false;
	if (!gxp_logic_range_end(a_base, a_size, &a_end) ||
	    !gxp_logic_range_end(b_base, b_size, &b_end))
		return true;

	return a_base < b_end && b_base < a_end;
}

static inline int
gxp_scratchpad_validate_region(u64 base, u64 size, u64 min_size, u64 max_size,
			       u64 page_size,
			       const struct gxp_logic_range *protected_ranges,
			       size_t num_protected)
{
	u64 end;
	size_t i;

	if (!page_size || (page_size & (page_size - 1)) != 0)
		return -EINVAL;
	if (!size || !min_size || max_size < min_size)
		return -EINVAL;
	if ((base & (page_size - 1)) != 0 || (size & (page_size - 1)) != 0)
		return -EINVAL;
	if (size < min_size || size > max_size)
		return -EINVAL;
	if (!gxp_logic_range_end(base, size, &end))
		return -EINVAL;

	if (num_protected && !protected_ranges)
		return -EINVAL;

	for (i = 0; i < num_protected; i++) {
		u64 p_end;

		if (!protected_ranges[i].size)
			continue;
		if (!gxp_logic_range_end(protected_ranges[i].base,
					 protected_ranges[i].size, &p_end))
			return -EINVAL;
		if (gxp_logic_ranges_overlap(base, size,
					     protected_ranges[i].base,
					     protected_ranges[i].size))
			return -EACCES;
	}

	return 0;
}

static inline int
gxp_scratchpad_validate_iova(u64 addr, u64 size, u64 win_base, u64 win_size,
			     u64 page_size,
			     const struct gxp_logic_range *protected_ranges,
			     size_t num_protected)
{
	u64 addr_end;
	u64 win_end;
	size_t i;

	if (!page_size || (page_size & (page_size - 1)) != 0)
		return -EINVAL;
	if (!size || (addr & (page_size - 1)) != 0 ||
	    (size & (page_size - 1)) != 0)
		return -EINVAL;
	if (!gxp_logic_range_end(addr, size, &addr_end))
		return -EINVAL;

	if (win_size) {
		if (!gxp_logic_range_end(win_base, win_size, &win_end))
			return -EINVAL;
		if (addr < win_base || addr_end > win_end)
			return -EACCES;
	}

	if (num_protected && !protected_ranges)
		return -EINVAL;

	for (i = 0; i < num_protected; i++) {
		if (!protected_ranges[i].size)
			continue;
		if (gxp_logic_ranges_overlap(addr, size,
					     protected_ranges[i].base,
					     protected_ranges[i].size))
			return -EACCES;
	}

	return 0;
}

static inline int
gxp_scratchpad_plan_init(const struct gxp_scratchpad_policy *pol,
			 struct gxp_scratchpad_plan *plan)
{
	u64 min_sz;
	u64 max_sz;
	u64 pg_sz;
	u64 fb_sz;
	int rc;

	if (!pol || !plan)
		return -EINVAL;

	plan->source = GXP_LOGIC_SOURCE_NONE;
	plan->base = 0;
	plan->size = 0;

	/* Preserve MCU-mode behavior untouched: scratchpad fallback is a no-op. */
	if (pol->work_mode == GXP_LOGIC_MODE_MCU)
		return 0;
	if (pol->work_mode != GXP_LOGIC_MODE_DIRECT)
		return -EINVAL;

	min_sz = pol->min_size ? pol->min_size : GXP_SCRATCHPAD_DEFAULT_MIN_SIZE;
	max_sz = pol->max_size ? pol->max_size : GXP_SCRATCHPAD_DEFAULT_MAX_SIZE;
	pg_sz = pol->page_size ? pol->page_size : GXP_SCRATCHPAD_PAGE_SIZE;

	if (pol->dt_present) {
		rc = gxp_scratchpad_validate_region(pol->dt_base, pol->dt_size,
						    min_sz, max_sz, pg_sz,
						    pol->protected_ranges,
						    pol->num_protected);
		if (rc)
			return rc;

		plan->source = GXP_LOGIC_SOURCE_DT;
		plan->base = pol->dt_base;
		plan->size = pol->dt_size;
		return 0;
	}

	if (!pol->allow_coherent_fallback)
		return -ENODEV;

	fb_sz = pol->fallback_size ?
		pol->fallback_size : GXP_SCRATCHPAD_DEFAULT_FALLBACK_SIZE;
	if (!pg_sz || (pg_sz & (pg_sz - 1)) != 0)
		return -EINVAL;
	if ((fb_sz & (pg_sz - 1)) != 0 || fb_sz < min_sz || fb_sz > max_sz)
		return -EINVAL;

	plan->source = GXP_LOGIC_SOURCE_COHERENT;
	plan->base = 0;
	plan->size = fb_sz;
	return 0;
}

#endif /* _GXP_SCRATCHPAD_LOGIC_H */
