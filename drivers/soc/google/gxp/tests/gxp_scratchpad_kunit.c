// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for Google Tensor GXP direct-mode scratchpad provisioning.
 *
 * Included by gxp-scratchpad.c when CONFIG_GOOGLE_GXP_KUNIT_TEST=y.
 *
 * Copyright (C) 2026 FreeSilicon Contributors
 */

#include <kunit/test.h>
#include <linux/errno.h>
#include <linux/gxp/gxp-scratchpad.h>
#include <linux/string.h>

static const struct gxp_logic_range test_protected[] = {
	{ .base = 0xa1400000ULL, .size = 0x00900000ULL }, /* secure-data */
	{ .base = 0xa1d00000ULL, .size = 0x00300000ULL }, /* fw */
	{ .base = 0xa2000000ULL, .size = 0x00400000ULL }, /* mcu-fw */
};

static void gxp_kunit_test_dt_present_valid(struct kunit *test)
{
	struct gxp_scratchpad_policy pol = {
		.work_mode = GXP_LOGIC_MODE_DIRECT,
		.dt_present = true,
		.dt_base = 0xa1300000ULL,
		.dt_size = 0x00060000ULL,
		.allow_coherent_fallback = false,
		.page_size = PAGE_SIZE,
		.protected_ranges = test_protected,
		.num_protected = ARRAY_SIZE(test_protected),
	};
	struct gxp_scratchpad_plan plan = { };

	KUNIT_EXPECT_EQ(test, gxp_scratchpad_plan_init(&pol, &plan), 0);
	KUNIT_EXPECT_EQ(test, plan.source, GXP_LOGIC_SOURCE_DT);
	KUNIT_EXPECT_EQ(test, plan.base, 0xa1300000ULL);
	KUNIT_EXPECT_EQ(test, plan.size, 0x00060000ULL);
}

static void gxp_kunit_test_dt_omitted_fallback_and_enodev(struct kunit *test)
{
	struct gxp_scratchpad_policy pol = {
		.work_mode = GXP_LOGIC_MODE_DIRECT,
		.dt_present = false,
		.allow_coherent_fallback = false,
		.page_size = PAGE_SIZE,
		.protected_ranges = test_protected,
		.num_protected = ARRAY_SIZE(test_protected),
	};
	struct gxp_scratchpad_plan plan = { };

	KUNIT_EXPECT_EQ(test, gxp_scratchpad_plan_init(&pol, &plan), -ENODEV);
	KUNIT_EXPECT_EQ(test, plan.source, GXP_LOGIC_SOURCE_NONE);

	pol.allow_coherent_fallback = true;
	pol.fallback_size = 0x00060000ULL;
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_plan_init(&pol, &plan), 0);
	KUNIT_EXPECT_EQ(test, plan.source, GXP_LOGIC_SOURCE_COHERENT);
	KUNIT_EXPECT_EQ(test, plan.size, 0x00060000ULL);
	KUNIT_EXPECT_EQ(test,
			gxp_scratchpad_validate_iova(0xc0000000ULL, plan.size,
						     0xc0000000ULL, 0x10000000ULL,
						     PAGE_SIZE, test_protected,
						     ARRAY_SIZE(test_protected)),
			0);
}

static void gxp_kunit_test_protected_overlap_rejected(struct kunit *test)
{
	struct gxp_scratchpad_policy pol = {
		.work_mode = GXP_LOGIC_MODE_DIRECT,
		.dt_present = true,
		.dt_base = 0xa13e0000ULL,
		.dt_size = 0x00060000ULL, /* crosses into 0xa1400000 secure */
		.allow_coherent_fallback = true,
		.page_size = PAGE_SIZE,
		.protected_ranges = test_protected,
		.num_protected = ARRAY_SIZE(test_protected),
	};
	struct gxp_scratchpad_plan plan = { };

	KUNIT_EXPECT_EQ(test, gxp_scratchpad_plan_init(&pol, &plan), -EACCES);
	KUNIT_EXPECT_EQ(test, plan.source, GXP_LOGIC_SOURCE_NONE);

	/* Overlapping coherent fallback DMA handle must fail closed. */
	KUNIT_EXPECT_EQ(test,
			gxp_scratchpad_validate_iova(0xa2100000ULL, 0x00060000ULL,
						     0, 0, PAGE_SIZE,
						     test_protected,
						     ARRAY_SIZE(test_protected)),
			-EACCES);
}

static void gxp_kunit_test_mcu_noop_and_teardown(struct kunit *test)
{
	struct gxp_scratchpad_config cfg = {
		.work_mode = GXP_WORK_MODE_MCU,
		.allow_coherent_fallback = true,
	};
	struct gxp_scratchpad_region region;

	memset(&region, 0x5a, sizeof(region));
	KUNIT_EXPECT_EQ(test, gxp_parse_work_mode("mcu"), GXP_WORK_MODE_MCU);
	KUNIT_EXPECT_EQ(test, gxp_parse_work_mode("direct"), GXP_WORK_MODE_DIRECT);
	KUNIT_EXPECT_EQ(test, gxp_scratchpad_init(NULL, &cfg, &region), 0);
	KUNIT_EXPECT_EQ(test, region.source, GXP_SCRATCHPAD_SOURCE_NONE);
	KUNIT_EXPECT_NULL(test, region.vaddr);
	KUNIT_EXPECT_EQ(test, region.size, (size_t)0);

	/* Idempotent teardown leaves zeroed struct cleanly. */
	gxp_scratchpad_exit(&region);
	gxp_scratchpad_exit(&region);
	KUNIT_EXPECT_EQ(test, region.source, GXP_SCRATCHPAD_SOURCE_NONE);
}

static struct kunit_case gxp_scratchpad_kunit_cases[] = {
	KUNIT_CASE(gxp_kunit_test_dt_present_valid),
	KUNIT_CASE(gxp_kunit_test_dt_omitted_fallback_and_enodev),
	KUNIT_CASE(gxp_kunit_test_protected_overlap_rejected),
	KUNIT_CASE(gxp_kunit_test_mcu_noop_and_teardown),
	{}
};

static struct kunit_suite gxp_scratchpad_kunit_suite = {
	.name = "gxp_scratchpad",
	.test_cases = gxp_scratchpad_kunit_cases,
};

kunit_test_suites(&gxp_scratchpad_kunit_suite);
