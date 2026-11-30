#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-only
#
# Host-side C11 verifier for drivers/soc/google/gxp/gxp-scratchpad-logic.h
# under ASan/UBSan and ThreadSanitizer.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
GXP_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
TMP_DIR="$(mktemp -d)"
trap 'rm -rf "$TMP_DIR"' EXIT

CC_BIN="${CC:-clang}"

cat > "$TMP_DIR/gxp_scratchpad_host_test.c" <<'EOF'
#define _POSIX_C_SOURCE 200809L
#include <assert.h>
#include <errno.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "gxp-scratchpad-logic.h"

struct host_sim_region {
	void *vaddr;
	uint64_t phys_addr;
	uint64_t dma_addr;
	size_t size;
	enum gxp_logic_source source;
	atomic_int alloc_balance;
};

static const struct gxp_logic_range g_protected[] = {
	{ .base = 0xa1400000ULL, .size = 0x00900000ULL }, /* secure-data */
	{ .base = 0xa1d00000ULL, .size = 0x00300000ULL }, /* fw */
	{ .base = 0xa2000000ULL, .size = 0x00400000ULL }, /* mcu-fw */
};

static int host_sim_init(const struct gxp_scratchpad_policy *pol,
			 uint64_t mock_dma_handle,
			 uint64_t win_base,
			 uint64_t win_size,
			 struct host_sim_region *reg)
{
	struct gxp_scratchpad_plan plan;
	int rc;

	memset(reg, 0, sizeof(*reg));
	rc = gxp_scratchpad_plan_init(pol, &plan);
	if (rc)
		return rc;

	if (plan.source == GXP_LOGIC_SOURCE_NONE)
		return 0;

	reg->vaddr = calloc(1, (size_t)plan.size);
	if (!reg->vaddr)
		return -ENOMEM;

	if (plan.source == GXP_LOGIC_SOURCE_DT) {
		memset(reg->vaddr, GXP_SCRATCHPAD_INIT_FILL_BYTE,
		       (size_t)plan.size);
		reg->phys_addr = plan.base;
		reg->size = (size_t)plan.size;
		reg->source = GXP_LOGIC_SOURCE_DT;
		atomic_fetch_add(&reg->alloc_balance, 1);
		return 0;
	}

	rc = gxp_scratchpad_validate_iova(mock_dma_handle, plan.size,
					  win_base, win_size,
					  GXP_SCRATCHPAD_PAGE_SIZE,
					  pol->protected_ranges,
					  pol->num_protected);
	if (rc) {
		free(reg->vaddr);
		reg->vaddr = NULL;
		return rc;
	}

	memset(reg->vaddr, GXP_SCRATCHPAD_INIT_FILL_BYTE, (size_t)plan.size);
	reg->dma_addr = mock_dma_handle;
	reg->size = (size_t)plan.size;
	reg->source = GXP_LOGIC_SOURCE_COHERENT;
	atomic_fetch_add(&reg->alloc_balance, 1);
	return 0;
}

static void host_sim_exit(struct host_sim_region *reg)
{
	if (!reg)
		return;
	if (reg->vaddr) {
		memset(reg->vaddr, 0, reg->size);
		free(reg->vaddr);
		atomic_fetch_sub(&reg->alloc_balance, 1);
	}
	reg->vaddr = NULL;
	reg->phys_addr = 0;
	reg->dma_addr = 0;
	reg->size = 0;
	reg->source = GXP_LOGIC_SOURCE_NONE;
}

static void test_dt_present_disjoint(void)
{
	struct gxp_scratchpad_policy pol = {
		.work_mode = GXP_LOGIC_MODE_DIRECT,
		.dt_present = true,
		.dt_base = 0xa1300000ULL,
		.dt_size = 0x00060000ULL,
		.allow_coherent_fallback = false,
		.page_size = GXP_SCRATCHPAD_PAGE_SIZE,
		.protected_ranges = g_protected,
		.num_protected = 3,
	};
	struct host_sim_region reg;

	assert(host_sim_init(&pol, 0, 0, 0, &reg) == 0);
	assert(reg.source == GXP_LOGIC_SOURCE_DT);
	assert(reg.phys_addr == 0xa1300000ULL);
	assert(reg.size == 0x00060000U);
	assert(((unsigned char *)reg.vaddr)[0] == 0x66U);
	assert(((unsigned char *)reg.vaddr)[reg.size - 1] == 0x66U);
	host_sim_exit(&reg);
	assert(atomic_load(&reg.alloc_balance) == 0);
	host_sim_exit(&reg); /* idempotent double exit */
	assert(reg.source == GXP_LOGIC_SOURCE_NONE);
}

static void test_dt_omitted_coherent_fallback(void)
{
	struct gxp_scratchpad_policy pol = {
		.work_mode = GXP_LOGIC_MODE_DIRECT,
		.dt_present = false,
		.allow_coherent_fallback = false,
		.page_size = GXP_SCRATCHPAD_PAGE_SIZE,
		.protected_ranges = g_protected,
		.num_protected = 3,
	};
	struct host_sim_region reg;

	/* Disabled fallback fails closed with -ENODEV. */
	assert(host_sim_init(&pol, 0xc0000000ULL, 0xc0000000ULL, 0x10000000ULL,
			     &reg) == -ENODEV);
	assert(reg.vaddr == NULL);

	/* Enabled fallback allocates page-aligned buffer within IOVA window. */
	pol.allow_coherent_fallback = true;
	pol.fallback_size = GXP_SCRATCHPAD_DEFAULT_FALLBACK_SIZE;
	assert(host_sim_init(&pol, 0xc0000000ULL, 0xc0000000ULL, 0x10000000ULL,
			     &reg) == 0);
	assert(reg.source == GXP_LOGIC_SOURCE_COHERENT);
	assert(reg.dma_addr == 0xc0000000ULL);
	assert(reg.size == GXP_SCRATCHPAD_DEFAULT_FALLBACK_SIZE);
	host_sim_exit(&reg);
	assert(atomic_load(&reg.alloc_balance) == 0);
}

static void test_protected_overlap_and_bounds_rejected(void)
{
	struct gxp_scratchpad_policy pol = {
		.work_mode = GXP_LOGIC_MODE_DIRECT,
		.dt_present = true,
		.dt_base = 0xa1410000ULL, /* inside secure-data */
		.dt_size = 0x00060000ULL,
		.allow_coherent_fallback = true,
		.page_size = GXP_SCRATCHPAD_PAGE_SIZE,
		.protected_ranges = g_protected,
		.num_protected = 3,
	};
	struct host_sim_region reg;

	/* DT inside secure region fails -EACCES and never silently falls back. */
	assert(host_sim_init(&pol, 0xc0000000ULL, 0, 0, &reg) == -EACCES);
	assert(reg.vaddr == NULL);

	/* Partial overlap with mcu-fw tail edge fails -EACCES. */
	pol.dt_base = 0xa1fd0000ULL;
	pol.dt_size = 0x00060000ULL;
	assert(host_sim_init(&pol, 0, 0, 0, &reg) == -EACCES);

	/* Unaligned base/size and wrap overflow fail -EINVAL. */
	pol.dt_base = 0xa1300800ULL;
	assert(host_sim_init(&pol, 0, 0, 0, &reg) == -EINVAL);
	pol.dt_base = UINT64_MAX - 0x4000ULL;
	pol.dt_size = 0x10000ULL;
	assert(host_sim_init(&pol, 0, 0, 0, &reg) == -EINVAL);

	/* Out-of-IOVA-window or overlapping DMA fallback handle fails -EACCES. */
	pol.dt_present = false;
	pol.allow_coherent_fallback = true;
	pol.fallback_size = GXP_SCRATCHPAD_DEFAULT_FALLBACK_SIZE;
	assert(host_sim_init(&pol, 0xbfff0000ULL, 0xc0000000ULL, 0x10000000ULL,
			     &reg) == -EACCES);
	assert(host_sim_init(&pol, 0xa2100000ULL, 0, 0, &reg) == -EACCES);
	assert(atomic_load(&reg.alloc_balance) == 0);
}

static void test_mcu_mode_untouched(void)
{
	struct gxp_scratchpad_policy pol = {
		.work_mode = GXP_LOGIC_MODE_MCU,
		.dt_present = false,
		.allow_coherent_fallback = true,
		.fallback_size = GXP_SCRATCHPAD_DEFAULT_FALLBACK_SIZE,
		.page_size = GXP_SCRATCHPAD_PAGE_SIZE,
		.protected_ranges = g_protected,
		.num_protected = 3,
	};
	struct host_sim_region reg;

	assert(host_sim_init(&pol, 0xc0000000ULL, 0, 0, &reg) == 0);
	assert(reg.source == GXP_LOGIC_SOURCE_NONE);
	assert(reg.vaddr == NULL);
	assert(reg.size == 0);
	host_sim_exit(&reg);
}

static void *concurrent_worker(void *arg)
{
	atomic_int *ok = (atomic_int *)arg;
	int iter;

	for (iter = 0; iter < 150; iter++) {
		struct gxp_scratchpad_policy pol = {
			.work_mode = (iter % 3 == 0) ?
				     GXP_LOGIC_MODE_MCU : GXP_LOGIC_MODE_DIRECT,
			.dt_present = (iter % 2 == 0),
			.dt_base = (iter % 4 == 0) ?
				   0xa1300000ULL : 0xa1410000ULL,
			.dt_size = 0x00060000ULL,
			.allow_coherent_fallback = true,
			.fallback_size = GXP_SCRATCHPAD_DEFAULT_FALLBACK_SIZE,
			.page_size = GXP_SCRATCHPAD_PAGE_SIZE,
			.protected_ranges = g_protected,
			.num_protected = 3,
		};
		struct host_sim_region reg;
		int rc = host_sim_init(&pol, 0xc0000000ULL,
				       0xc0000000ULL, 0x10000000ULL, &reg);

		if (pol.work_mode == GXP_LOGIC_MODE_MCU) {
			assert(rc == 0 && reg.source == GXP_LOGIC_SOURCE_NONE);
		} else if (pol.dt_present && pol.dt_base == 0xa1410000ULL) {
			assert(rc == -EACCES && reg.vaddr == NULL);
		} else {
			assert(rc == 0 && reg.vaddr != NULL);
		}
		host_sim_exit(&reg);
		assert(atomic_load(&reg.alloc_balance) == 0);
		atomic_fetch_add(ok, 1);
	}
	return NULL;
}

static void test_concurrent_stress(void)
{
	pthread_t threads[8];
	atomic_int ok = 0;
	int i;

	for (i = 0; i < 8; i++)
		assert(pthread_create(&threads[i], NULL, concurrent_worker, &ok) == 0);
	for (i = 0; i < 8; i++)
		assert(pthread_join(threads[i], NULL) == 0);
	assert(atomic_load(&ok) == 8 * 150);
}

int main(void)
{
	test_dt_present_disjoint();
	test_dt_omitted_coherent_fallback();
	test_protected_overlap_and_bounds_rejected();
	test_mcu_mode_untouched();
	test_concurrent_stress();
	printf("GXP_HOST_C11_VERIFY PASS: 5 suites + 1200 concurrent runs\n");
	return 0;
}
EOF

echo "[1/2] Building + running under ASan + UBSan..."
"$CC_BIN" -std=c11 -Wall -Wextra -Werror -O2 -g \
  -fsanitize=address,undefined -fno-omit-frame-pointer \
  -I"$GXP_DIR" "$TMP_DIR/gxp_scratchpad_host_test.c" \
  -lpthread -o "$TMP_DIR/test_asan"
"$TMP_DIR/test_asan"

echo "[2/2] Building + running under ThreadSanitizer..."
"$CC_BIN" -std=c11 -Wall -Wextra -Werror -O2 -g \
  -fsanitize=thread -fno-omit-frame-pointer \
  -I"$GXP_DIR" "$TMP_DIR/gxp_scratchpad_host_test.c" \
  -lpthread -o "$TMP_DIR/test_tsan"
"$TMP_DIR/test_tsan"
