/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Google Tensor Aurora DSP (GXP) direct-mode scratchpad management API.
 *
 * Copyright (C) 2026 FreeSilicon Contributors
 */

#ifndef _LINUX_GXP_SCRATCHPAD_H
#define _LINUX_GXP_SCRATCHPAD_H

#include <linux/types.h>

struct device;

/**
 * enum gxp_work_mode - Runtime operating mode for Aurora DSP (GXP).
 * @GXP_WORK_MODE_MCU: Default MCU-managed scheduling mode.
 * @GXP_WORK_MODE_DIRECT: Bare-metal direct-mode ELF32 core execution.
 */
enum gxp_work_mode {
	GXP_WORK_MODE_MCU = 0,
	GXP_WORK_MODE_DIRECT = 1,
};

/**
 * enum gxp_scratchpad_source - Backing allocation provenance.
 * @GXP_SCRATCHPAD_SOURCE_NONE: Not initialized (e.g. MCU mode no-op).
 * @GXP_SCRATCHPAD_SOURCE_DT: Mapped from DT gxp-scratchpad-region phandle.
 * @GXP_SCRATCHPAD_SOURCE_COHERENT: Guarded DMA-coherent fallback buffer.
 */
enum gxp_scratchpad_source {
	GXP_SCRATCHPAD_SOURCE_NONE = 0,
	GXP_SCRATCHPAD_SOURCE_DT = 1,
	GXP_SCRATCHPAD_SOURCE_COHERENT = 2,
};

/**
 * struct gxp_mem_range - Physical/IOVA exclusion or reserved window.
 * @base: Base physical or device address.
 * @size: Window size in bytes.
 */
struct gxp_mem_range {
	u64 base;
	u64 size;
};

/**
 * struct gxp_scratchpad_config - Explicit init policy for direct mode.
 * @work_mode: Operating mode (MCU vs direct).
 * @allow_coherent_fallback: Enable DMA-coherent fallback when DT omits
 *	gxp-scratchpad-region.
 * @fallback_size: Desired fallback size in bytes (0 uses module default).
 * @min_size: Minimum accepted scratchpad size in bytes (0 uses default).
 * @max_size: Maximum accepted scratchpad size in bytes (0 uses default).
 * @iova_window_base: Optional inclusive lower bound for coherent DMA handle.
 * @iova_window_size: Size of IOVA containment window (0 skips upper bound).
 * @protected_ranges: Array of protected ranges (e.g. secure data, MCU FW).
 * @num_protected: Entry count in @protected_ranges.
 */
struct gxp_scratchpad_config {
	enum gxp_work_mode work_mode;
	bool allow_coherent_fallback;
	size_t fallback_size;
	size_t min_size;
	size_t max_size;
	u64 iova_window_base;
	u64 iova_window_size;
	const struct gxp_mem_range *protected_ranges;
	size_t num_protected;
};

/**
 * struct gxp_scratchpad_region - Active mapped direct-mode scratchpad state.
 * @dev: Owning device pointer (for coherent teardown).
 * @vaddr: CPU kernel virtual address (NULL when uninitialized).
 * @phys_addr: Physical address for DT-backed mappings (0 for coherent).
 * @dma_addr: Device/DMA handle for coherent fallback (0 for DT mapping).
 * @size: Mapped scratchpad byte length.
 * @source: Allocation provenance (none, DT, or coherent fallback).
 */
struct gxp_scratchpad_region {
	struct device *dev;
	void *vaddr;
	phys_addr_t phys_addr;
	dma_addr_t dma_addr;
	size_t size;
	enum gxp_scratchpad_source source;
};

enum gxp_work_mode gxp_parse_work_mode(const char *mode);

int gxp_scratchpad_init(struct device *dev,
			const struct gxp_scratchpad_config *cfg,
			struct gxp_scratchpad_region *region);

void gxp_scratchpad_exit(struct gxp_scratchpad_region *region);

#endif /* _LINUX_GXP_SCRATCHPAD_H */
