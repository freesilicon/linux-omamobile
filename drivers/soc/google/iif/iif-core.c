// SPDX-License-Identifier: GPL-2.0-only
/*
 * Inter-IP Fence (IIF) core synchronization primitives.
 *
 * Copyright (C) 2026 FreeSilicon Contributors
 */

#include <linux/atomic.h>
#include <linux/errno.h>
#include <linux/export.h>
#include <linux/iif/iif-fence.h>
#include <linux/module.h>
#include <linux/sched.h>

#include "iif-internal.h"

struct workqueue_struct *iif_wq;
static atomic_t iif_fence_next_id = ATOMIC_INIT(1);

static void iif_fence_destroy(struct iif_fence *fence)
{
	if (fence->ops && fence->ops->on_release)
		fence->ops->on_release(fence);
}

static void iif_fence_waited_work_fn(struct work_struct *work)
{
	struct iif_fence *fence = container_of(work, struct iif_fence, waited_work);

	wake_up_all(&fence->waitq);
	iif_fence_put(fence);
}

static void iif_fence_put_work_fn(struct work_struct *work)
{
	struct iif_fence *fence = container_of(work, struct iif_fence, put_work);

	iif_fence_destroy(fence);
}

int iif_fence_init(struct iif_manager *mgr, struct iif_fence *fence,
		   const struct iif_fence_ops *ops,
		   enum iif_signaler_type signaler_type, u16 total_signalers)
{
	if (!fence || !total_signalers)
		return -EINVAL;

	fence->mgr = mgr;
	fence->id = atomic_inc_return(&iif_fence_next_id);
	fence->signaler_type = signaler_type;
	fence->flags = 0;
	fence->total_signalers = total_signalers;
	fence->submitted_signalers = 0;
	fence->signaled_signalers = 0;
	fence->signaled = false;
	fence->signal_status = 0;
	refcount_set(&fence->refcount, 1);
	rwlock_init(&fence->lock);
	init_waitqueue_head(&fence->waitq);
	INIT_WORK(&fence->waited_work, iif_fence_waited_work_fn);
	INIT_WORK(&fence->put_work, iif_fence_put_work_fn);
	fence->ops = ops;

	return 0;
}
EXPORT_SYMBOL_GPL(iif_fence_init);

struct iif_fence *iif_fence_get(struct iif_fence *fence)
{
	if (fence)
		refcount_inc(&fence->refcount);
	return fence;
}
EXPORT_SYMBOL_GPL(iif_fence_get);

void iif_fence_put(struct iif_fence *fence)
{
	if (fence && refcount_dec_and_test(&fence->refcount))
		iif_fence_destroy(fence);
}
EXPORT_SYMBOL_GPL(iif_fence_put);

void iif_fence_put_async(struct iif_fence *fence)
{
	if (fence && refcount_dec_and_test(&fence->refcount))
		queue_work(iif_wq, &fence->put_work);
}
EXPORT_SYMBOL_GPL(iif_fence_put_async);

int iif_fence_set_flags(struct iif_fence *fence, u32 flags, bool clear)
{
	unsigned long irqflags;

	if (!fence)
		return -EINVAL;

	write_lock_irqsave(&fence->lock, irqflags);
	if ((flags & IIF_FLAGS_RETIRED) &&
	    (!(fence->flags & IIF_FLAGS_RETIRED) != clear)) {
		write_unlock_irqrestore(&fence->lock, irqflags);
		return -EINVAL;
	}
	if (clear)
		fence->flags &= ~flags;
	else
		fence->flags |= flags;
	write_unlock_irqrestore(&fence->lock, irqflags);

	return 0;
}
EXPORT_SYMBOL_GPL(iif_fence_set_flags);

int iif_fence_submit_signaler(struct iif_fence *fence)
{
	unsigned long irqflags;
	int ret = 0;

	if (!fence)
		return -EINVAL;

	write_lock_irqsave(&fence->lock, irqflags);
	if (fence->submitted_signalers >= fence->total_signalers)
		ret = -EBUSY;
	else
		fence->submitted_signalers++;
	write_unlock_irqrestore(&fence->lock, irqflags);

	return ret;
}
EXPORT_SYMBOL_GPL(iif_fence_submit_signaler);

bool iif_fence_is_signaled(struct iif_fence *fence)
{
	unsigned long irqflags;
	bool signaled;

	if (!fence)
		return false;

	read_lock_irqsave(&fence->lock, irqflags);
	signaled = fence->signaled;
	read_unlock_irqrestore(&fence->lock, irqflags);

	return signaled;
}
EXPORT_SYMBOL_GPL(iif_fence_is_signaled);

int iif_fence_get_signal_status(struct iif_fence *fence)
{
	unsigned long irqflags;
	int status;

	if (!fence)
		return -EINVAL;

	read_lock_irqsave(&fence->lock, irqflags);
	status = fence->signaled ? fence->signal_status : 0;
	read_unlock_irqrestore(&fence->lock, irqflags);

	return status;
}
EXPORT_SYMBOL_GPL(iif_fence_get_signal_status);

int iif_fence_poll_ready(struct iif_fence *fence)
{
	unsigned long irqflags;
	int ret;

	if (!fence)
		return -EINVAL;

	read_lock_irqsave(&fence->lock, irqflags);
	if ((fence->flags & IIF_FLAGS_DISABLE_POLL) && !fence->signaled)
		ret = -EPERM;
	else
		ret = fence->signaled ? fence->signal_status : -EAGAIN;
	read_unlock_irqrestore(&fence->lock, irqflags);

	return ret;
}
EXPORT_SYMBOL_GPL(iif_fence_poll_ready);

static int iif_fence_signal_and_update(struct iif_fence *fence, int status, bool sync)
{
	unsigned long irqflags;
	bool queue_waited = false;
	int ret = 0;

	if (!fence || status > 0)
		return -EINVAL;

	write_lock_irqsave(&fence->lock, irqflags);
	if (fence->signaled_signalers >= fence->total_signalers ||
	    fence->signaled_signalers >= fence->submitted_signalers) {
		ret = -EBUSY;
		goto unlock;
	}

	/* First non-zero error sticks; ignore duplicate signals once retired. */
	if (status < 0 && !fence->signal_status)
		fence->signal_status = status;

	fence->signaled_signalers++;
	if (fence->signaled_signalers == fence->total_signalers) {
		fence->signaled = true;
		fence->flags |= IIF_FLAGS_RETIRED;
		wake_up_all(&fence->waitq);
		if (!sync) {
			iif_fence_get(fence);
			queue_waited = true;
		}
	}
unlock:
	write_unlock_irqrestore(&fence->lock, irqflags);

	if (queue_waited && !queue_work(iif_wq, &fence->waited_work))
		iif_fence_put_async(fence);
	if (!ret && sync)
		flush_work(&fence->waited_work);

	return ret;
}

int iif_fence_signal_with_status(struct iif_fence *fence, int status)
{
	return iif_fence_signal_and_update(fence, status, true);
}
EXPORT_SYMBOL_GPL(iif_fence_signal_with_status);

int iif_fence_signal_with_status_async(struct iif_fence *fence, int status)
{
	return iif_fence_signal_and_update(fence, status, false);
}
EXPORT_SYMBOL_GPL(iif_fence_signal_with_status_async);

static void iif_fence_signaler_completed_internal(struct iif_fence *fence, bool sync)
{
	unsigned long irqflags;
	bool queue_waited = false;

	if (!fence)
		return;

	write_lock_irqsave(&fence->lock, irqflags);
	if (fence->signaled_signalers < fence->submitted_signalers &&
	    fence->signaled_signalers < fence->total_signalers) {
		fence->signaled_signalers = fence->submitted_signalers;
		if (fence->signaled_signalers == fence->total_signalers) {
			fence->signaled = true;
			fence->flags |= IIF_FLAGS_RETIRED;
			wake_up_all(&fence->waitq);
			if (!sync) {
				iif_fence_get(fence);
				queue_waited = true;
			}
		}
	}
	write_unlock_irqrestore(&fence->lock, irqflags);

	if (queue_waited && !queue_work(iif_wq, &fence->waited_work))
		iif_fence_put_async(fence);
	if (sync)
		flush_work(&fence->waited_work);
}

void iif_fence_signaler_completed(struct iif_fence *fence)
{
	iif_fence_signaler_completed_internal(fence, true);
}
EXPORT_SYMBOL_GPL(iif_fence_signaler_completed);

void iif_fence_signaler_completed_async(struct iif_fence *fence)
{
	iif_fence_signaler_completed_internal(fence, false);
}
EXPORT_SYMBOL_GPL(iif_fence_signaler_completed_async);

signed long iif_fence_wait_timeout(struct iif_fence *fence, bool intr,
				   signed long timeout_jiffies)
{
	signed long rem;

	if (!fence)
		return -EINVAL;
	if (iif_fence_is_signaled(fence))
		return timeout_jiffies ? timeout_jiffies : 1;
	if (!timeout_jiffies)
		return 0;

	if (intr)
		rem = wait_event_interruptible_timeout(fence->waitq,
						       iif_fence_is_signaled(fence),
						       timeout_jiffies);
	else
		rem = wait_event_timeout(fence->waitq,
					 iif_fence_is_signaled(fence),
					 timeout_jiffies);
	return rem;
}
EXPORT_SYMBOL_GPL(iif_fence_wait_timeout);

static int __init iif_module_init(void)
{
	int ret;

	iif_wq = alloc_workqueue("iif_wq", WQ_UNBOUND | WQ_HIGHPRI, 0);
	if (!iif_wq)
		return -ENOMEM;

	ret = iif_dma_bridge_module_init();
	if (ret) {
		destroy_workqueue(iif_wq);
		iif_wq = NULL;
	}
	return ret;
}

static void __exit iif_module_exit(void)
{
	if (iif_wq) {
		destroy_workqueue(iif_wq);
		iif_wq = NULL;
	}
	iif_dma_bridge_module_exit();
}

module_init(iif_module_init);
module_exit(iif_module_exit);

MODULE_DESCRIPTION("Google Tensor Inter-IP Fence (IIF) and event-driven DMA-fence bridge");
MODULE_LICENSE("GPL");
