// SPDX-License-Identifier: GPL-2.0-only
/*
 * KUnit tests for the event-driven IIF DMA-fence bridge.
 *
 * Included by iif-dma-bridge.c when CONFIG_GOOGLE_IIF_KUNIT_TEST=y.
 *
 * Copyright (C) 2026 FreeSilicon Contributors
 */

#include <kunit/test.h>
#include <linux/dma-fence.h>
#include <linux/errno.h>
#include <linux/iif/iif-fence.h>
#include <linux/jiffies.h>
#include <linux/slab.h>
#include <linux/spinlock.h>

struct iif_kunit_dma_fence {
	struct dma_fence base;
	spinlock_t lock; /* Serializes mock dma_fence signaling and cb_list */
};

static const char *iif_kunit_dma_driver_name(struct dma_fence *fence)
{
	return fence ? "iif_kunit_dma" : "iif_kunit_dma";
}

static const char *iif_kunit_dma_timeline_name(struct dma_fence *fence)
{
	return fence ? "iif_kunit_timeline" : "iif_kunit_timeline";
}

static const struct dma_fence_ops iif_kunit_dma_ops = {
	.get_driver_name = iif_kunit_dma_driver_name,
	.get_timeline_name = iif_kunit_dma_timeline_name,
};

static struct iif_kunit_dma_fence *iif_kunit_alloc_dma_fence(struct kunit *test, u64 seqno)
{
	struct iif_kunit_dma_fence *kf;

	kf = kzalloc_obj(*kf, GFP_KERNEL);
	KUNIT_ASSERT_NOT_NULL(test, kf);
	spin_lock_init(&kf->lock);
	dma_fence_init(&kf->base, &iif_kunit_dma_ops, &kf->lock, 1, seqno);
	return kf;
}

static void iif_dma_bridge_test_signal_before_add_cb(struct kunit *test)
{
	struct iif_kunit_dma_fence *kf = iif_kunit_alloc_dma_fence(test, 1);
	struct iif_fence *iif;
	struct iif_dma_bridge *b;

	dma_fence_set_error(&kf->base, -EIO);
	dma_fence_signal(&kf->base);

	iif = iif_dma_fence_wait_timeout(NULL, &kf->base, msecs_to_jiffies(200));
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, iif);

	b = container_of(iif, struct iif_dma_bridge, base);
	KUNIT_EXPECT_EQ(test, b->fsm.state, IIF_BRIDGE_SIGNALED);
	KUNIT_EXPECT_FALSE(test, b->fsm.timer_armed);
	KUNIT_EXPECT_TRUE(test, iif_fence_is_signaled(iif));
	KUNIT_EXPECT_EQ(test, iif_fence_get_signal_status(iif), -EIO);

	iif_dma_fence_stop(iif);
	KUNIT_EXPECT_EQ(test, iif_fence_get_signal_status(iif), -EIO);

	iif_fence_put(iif);
	dma_fence_put(&kf->base);
}

static void iif_dma_bridge_test_async_cb_signal(struct kunit *test)
{
	struct iif_kunit_dma_fence *kf = iif_kunit_alloc_dma_fence(test, 2);
	struct iif_fence *iif;
	signed long rem;

	iif = iif_dma_fence_wait_timeout(NULL, &kf->base, msecs_to_jiffies(500));
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, iif);
	KUNIT_EXPECT_FALSE(test, iif_fence_is_signaled(iif));
	KUNIT_EXPECT_EQ(test, iif_fence_poll_ready(iif), -EPERM);

	dma_fence_signal(&kf->base);
	rem = iif_fence_wait_timeout(iif, false, msecs_to_jiffies(200));
	KUNIT_EXPECT_GT(test, rem, 0L);
	KUNIT_EXPECT_TRUE(test, iif_fence_is_signaled(iif));
	KUNIT_EXPECT_EQ(test, iif_fence_get_signal_status(iif), 0);
	KUNIT_EXPECT_EQ(test, iif_fence_poll_ready(iif), 0);

	iif_dma_fence_stop_and_put_async(iif);
	dma_fence_put(&kf->base);
}

static void iif_dma_bridge_test_timeout(struct kunit *test)
{
	struct iif_kunit_dma_fence *kf = iif_kunit_alloc_dma_fence(test, 3);
	struct iif_fence *iif;
	signed long rem;

	iif = iif_dma_fence_wait_timeout(NULL, &kf->base, msecs_to_jiffies(20));
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, iif);

	rem = iif_fence_wait_timeout(iif, false, msecs_to_jiffies(500));
	KUNIT_EXPECT_GT(test, rem, 0L);
	KUNIT_EXPECT_TRUE(test, iif_fence_is_signaled(iif));
	KUNIT_EXPECT_EQ(test, iif_fence_get_signal_status(iif), -ETIMEDOUT);

	iif_fence_put(iif);
	dma_fence_put(&kf->base);
}

static void iif_dma_bridge_test_stop_cancel_no_erestartsys(struct kunit *test)
{
	struct iif_kunit_dma_fence *kf = iif_kunit_alloc_dma_fence(test, 4);
	struct iif_fence *iif;

	iif = iif_dma_fence_wait_timeout(NULL, &kf->base, msecs_to_jiffies(500));
	KUNIT_ASSERT_NOT_ERR_OR_NULL(test, iif);
	KUNIT_EXPECT_FALSE(test, iif_fence_is_signaled(iif));

	iif_dma_fence_stop(iif);
	KUNIT_EXPECT_TRUE(test, iif_fence_is_signaled(iif));
	KUNIT_EXPECT_EQ(test, iif_fence_get_signal_status(iif), -ECANCELED);
	KUNIT_EXPECT_NE(test, iif_fence_get_signal_status(iif), -ERESTARTSYS);

	iif_fence_put(iif);
	dma_fence_put(&kf->base);
}

static struct kunit_case iif_dma_bridge_test_cases[] = {
	KUNIT_CASE(iif_dma_bridge_test_signal_before_add_cb),
	KUNIT_CASE(iif_dma_bridge_test_async_cb_signal),
	KUNIT_CASE(iif_dma_bridge_test_timeout),
	KUNIT_CASE(iif_dma_bridge_test_stop_cancel_no_erestartsys),
	{}
};

static struct kunit_suite iif_dma_bridge_test_suite = {
	.name = "iif_dma_bridge",
	.test_cases = iif_dma_bridge_test_cases,
};

kunit_test_suite(iif_dma_bridge_test_suite);
