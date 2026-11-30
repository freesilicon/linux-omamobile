/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Inter-IP Fence (IIF) synchronization primitives and DMA-fence bridge.
 *
 * Copyright (C) 2026 FreeSilicon Contributors
 */

#ifndef _LINUX_IIF_FENCE_H
#define _LINUX_IIF_FENCE_H

#include <linux/atomic.h>
#include <linux/bits.h>
#include <linux/dma-fence.h>
#include <linux/list.h>
#include <linux/refcount.h>
#include <linux/spinlock.h>
#include <linux/types.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

struct iif_fence;
struct iif_manager;

/* Disallow AP poll()/waiter bypass while an out-of-band bridge signaler owns completion. */
#define IIF_FLAGS_DISABLE_POLL	BIT(0)
#define IIF_FLAGS_RETIRED	BIT(2)

enum iif_signaler_type {
	IIF_SIGNALER_TYPE_IP = 0,
	IIF_SIGNALER_TYPE_DMA = 3,
};

struct iif_fence_ops {
	void (*on_release)(struct iif_fence *fence);
	const char *(*fence_name)(struct iif_fence *fence);
};

struct iif_fence {
	struct iif_manager *mgr;
	int id;
	enum iif_signaler_type signaler_type;
	u32 flags;
	u16 total_signalers;
	u16 submitted_signalers;
	u16 signaled_signalers;
	bool signaled;
	int signal_status;
	refcount_t refcount;
	rwlock_t lock;
	wait_queue_head_t waitq;
	struct work_struct waited_work;
	struct work_struct put_work;
	const struct iif_fence_ops *ops;
};

int iif_fence_init(struct iif_manager *mgr, struct iif_fence *fence,
		   const struct iif_fence_ops *ops,
		   enum iif_signaler_type signaler_type, u16 total_signalers);
struct iif_fence *iif_fence_get(struct iif_fence *fence);
void iif_fence_put(struct iif_fence *fence);
void iif_fence_put_async(struct iif_fence *fence);
int iif_fence_set_flags(struct iif_fence *fence, u32 flags, bool clear);
int iif_fence_submit_signaler(struct iif_fence *fence);
bool iif_fence_is_signaled(struct iif_fence *fence);
int iif_fence_get_signal_status(struct iif_fence *fence);
int iif_fence_poll_ready(struct iif_fence *fence);
int iif_fence_signal_with_status(struct iif_fence *fence, int status);
int iif_fence_signal_with_status_async(struct iif_fence *fence, int status);
void iif_fence_signaler_completed(struct iif_fence *fence);
void iif_fence_signaler_completed_async(struct iif_fence *fence);
signed long iif_fence_wait_timeout(struct iif_fence *fence, bool intr,
				   signed long timeout_jiffies);

struct iif_fence *iif_dma_fence_bridge(struct iif_manager *mgr,
				       struct dma_fence *dma_fence);
struct iif_fence *iif_dma_fence_wait_timeout(struct iif_manager *mgr,
					     struct dma_fence *dma_fence,
					     signed long timeout_jiffies);
void iif_dma_fence_stop(struct iif_fence *fence);
void iif_dma_fence_stop_and_put_async(struct iif_fence *fence);
struct dma_fence *iif_dma_fence_get_base(struct iif_fence *fence);

#endif /* _LINUX_IIF_FENCE_H */
