// SPDX-License-Identifier: GPL-2.0-only
/*
 * Event-driven dma_fence <-> IIF bridge.
 *
 * Replaces per-command kthread_create_on_node()/kthread_stop() waiters with
 * kmem_cache allocation, direct dma_fence_add_callback() atomic signaling, and a
 * cold-path timer_list fallback serialized strictly under state_lock.
 *
 * Copyright (C) 2026 FreeSilicon Contributors
 */

#include <linux/atomic.h>
#include <linux/dma-fence.h>
#include <linux/err.h>
#include <linux/errno.h>
#include <linux/export.h>
#include <linux/iif/iif-fence.h>
#include <linux/jiffies.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/timer.h>
#include <linux/workqueue.h>

#include "iif-dma-bridge-fsm.h"
#include "iif-internal.h"

/*
 * Lock order (never invert):
 *   dma_fence->lock -> iif_dma_bridge->state_lock -> iif_fence->lock
 *
 * No dma_fence_* API (dma_fence_remove_callback, dma_fence_is_signaled,
 * dma_fence_signal_locked) may be invoked while holding state_lock.
 */
struct iif_dma_bridge {
	struct iif_fence base;
	struct dma_fence *dma_fence;
	struct dma_fence_cb cb;
	struct timer_list timer;
	spinlock_t state_lock; /* Protects fsm state, timer_armed, mod_timer/timer_delete */
	struct iif_dma_bridge_fsm fsm;
};

static struct kmem_cache *iif_dma_bridge_cache;

static void iif_dma_bridge_on_release(struct iif_fence *fence)
{
	struct iif_dma_bridge *b = container_of(fence, struct iif_dma_bridge, base);

	if (b->dma_fence) {
		dma_fence_remove_callback(b->dma_fence, &b->cb);
		dma_fence_put(b->dma_fence);
		b->dma_fence = NULL;
	}
	timer_delete_sync(&b->timer);
	kmem_cache_free(iif_dma_bridge_cache, b);
}

static const char *iif_dma_bridge_name(struct iif_fence *fence)
{
	return fence ? "iif_dma_fence_bridge" : "iif_dma_fence_bridge";
}

static const struct iif_fence_ops iif_dma_bridge_ops = {
	.on_release = iif_dma_bridge_on_release,
	.fence_name = iif_dma_bridge_name,
};

static void iif_dma_bridge_cb(struct dma_fence *dma_fence, struct dma_fence_cb *cb)
{
	struct iif_dma_bridge *b = container_of(cb, struct iif_dma_bridge, cb);
	bool need_timer_del = false;
	bool drop_timer_ref = false;
	unsigned long irqflags;
	bool won;

	/* Context: dma_fence->lock held (atomic/IRQ). Never sleep or block. */
	spin_lock_irqsave(&b->state_lock, irqflags);
	won = iif_dma_bridge_fsm_on_cb(&b->fsm, &need_timer_del);
	if (need_timer_del) {
		bool deleted = timer_delete(&b->timer) != 0;

		iif_dma_bridge_fsm_finish_timer_delete(&b->fsm, deleted, &drop_timer_ref);
	}
	spin_unlock_irqrestore(&b->state_lock, irqflags);

	if (won) {
		int status = iif_dma_bridge_fsm_normalize_error(READ_ONCE(dma_fence->error));

		iif_fence_signal_with_status_async(&b->base, status);
	}
	if (drop_timer_ref)
		iif_fence_put_async(&b->base);
}

static void iif_dma_timeout_timer_cb(struct timer_list *t)
{
	struct iif_dma_bridge *b = timer_container_of(b, t, timer);
	unsigned long irqflags;
	bool won;

	/* Context: timer softirq. Release state_lock before touching dma_fence. */
	spin_lock_irqsave(&b->state_lock, irqflags);
	won = iif_dma_bridge_fsm_on_timer(&b->fsm);
	spin_unlock_irqrestore(&b->state_lock, irqflags);

	if (won) {
		bool removed = dma_fence_remove_callback(b->dma_fence, &b->cb);
		int status = iif_dma_bridge_fsm_resolve_terminal(removed, -ETIMEDOUT,
								 READ_ONCE(b->dma_fence->error));

		iif_fence_signal_with_status_async(&b->base, status);
		iif_fence_signaler_completed_async(&b->base);
	}

	/* Drop the reference held by the armed timer. */
	iif_fence_put_async(&b->base);
}

static struct iif_dma_bridge *iif_dma_bridge_alloc_and_attach(struct iif_manager *mgr,
							      struct dma_fence *dma_fence,
							      bool *already_signaled)
{
	struct iif_dma_bridge *b;
	int ret;

	*already_signaled = false;
	if (!dma_fence)
		return ERR_PTR(-EINVAL);

	b = kmem_cache_zalloc(iif_dma_bridge_cache, GFP_KERNEL);
	if (!b)
		return ERR_PTR(-ENOMEM);

	ret = iif_fence_init(mgr, &b->base, &iif_dma_bridge_ops, IIF_SIGNALER_TYPE_DMA, 1);
	if (ret) {
		kmem_cache_free(iif_dma_bridge_cache, b);
		return ERR_PTR(ret);
	}

	spin_lock_init(&b->state_lock);
	b->fsm.state = IIF_BRIDGE_PENDING;
	b->fsm.timer_armed = false;
	b->dma_fence = dma_fence_get(dma_fence);
	timer_setup(&b->timer, iif_dma_timeout_timer_cb, 0);

	/*
	 * Disable AP poll bypass while pending so downstream waiters do not
	 * observe premature completion ahead of the DMA signaler callback.
	 */
	iif_fence_set_flags(&b->base, IIF_FLAGS_DISABLE_POLL, false);
	iif_fence_submit_signaler(&b->base);

	ret = dma_fence_add_callback(dma_fence, &b->cb, iif_dma_bridge_cb);
	if (ret) {
		unsigned long irqflags;
		bool signaled = dma_fence_is_signaled(dma_fence);

		spin_lock_irqsave(&b->state_lock, irqflags);
		if (signaled && b->fsm.state == IIF_BRIDGE_PENDING)
			b->fsm.state = IIF_BRIDGE_SIGNALED;
		spin_unlock_irqrestore(&b->state_lock, irqflags);

		if (signaled) {
			int err = READ_ONCE(dma_fence->error);
			int status = iif_dma_bridge_fsm_normalize_error(err);

			*already_signaled = true;
			iif_fence_signal_with_status_async(&b->base, status);
		} else {
			pr_warn("iif: dma_fence not signaled after add_callback error (%d)\n",
				ret);
		}
	}

	return b;
}

struct iif_fence *iif_dma_fence_bridge(struct iif_manager *mgr,
				       struct dma_fence *dma_fence)
{
	struct iif_dma_bridge *b;
	bool already_signaled = false;

	b = iif_dma_bridge_alloc_and_attach(mgr, dma_fence, &already_signaled);
	if (IS_ERR(b))
		return ERR_CAST(b);

	return &b->base;
}
EXPORT_SYMBOL_GPL(iif_dma_fence_bridge);

struct iif_fence *iif_dma_fence_wait_timeout(struct iif_manager *mgr,
					     struct dma_fence *dma_fence,
					     signed long timeout_jiffies)
{
	struct iif_dma_bridge *b;
	bool already_signaled = false;
	unsigned long irqflags;

	if (timeout_jiffies < 0)
		return ERR_PTR(-EINVAL);

	b = iif_dma_bridge_alloc_and_attach(mgr, dma_fence, &already_signaled);
	if (IS_ERR(b))
		return ERR_CAST(b);

	if (already_signaled)
		return &b->base;

	if (timeout_jiffies == 0) {
		bool won;

		spin_lock_irqsave(&b->state_lock, irqflags);
		won = iif_dma_bridge_fsm_on_timer(&b->fsm);
		spin_unlock_irqrestore(&b->state_lock, irqflags);

		if (won) {
			bool removed = dma_fence_remove_callback(b->dma_fence, &b->cb);
			int dma_err = READ_ONCE(dma_fence->error);
			int status = iif_dma_bridge_fsm_resolve_terminal(removed, -ETIMEDOUT,
									 dma_err);

			iif_fence_signal_with_status_async(&b->base, status);
			iif_fence_signaler_completed_async(&b->base);
		}
		return &b->base;
	}

	spin_lock_irqsave(&b->state_lock, irqflags);
	if (iif_dma_bridge_fsm_arm_timer(&b->fsm)) {
		/*
		 * Timer holds its own IIF reference until timer_cb runs or
		 * timer_delete() cancels it under state_lock.
		 */
		iif_fence_get(&b->base);
		mod_timer(&b->timer, jiffies + (unsigned long)timeout_jiffies);
	}
	spin_unlock_irqrestore(&b->state_lock, irqflags);

	return &b->base;
}
EXPORT_SYMBOL_GPL(iif_dma_fence_wait_timeout);

void iif_dma_fence_stop(struct iif_fence *fence)
{
	struct iif_dma_bridge *b;
	bool need_timer_del = false;
	bool drop_timer_ref = false;
	unsigned long irqflags;
	bool won;

	if (!fence)
		return;

	b = container_of(fence, struct iif_dma_bridge, base);

	spin_lock_irqsave(&b->state_lock, irqflags);
	won = iif_dma_bridge_fsm_on_stop(&b->fsm, &need_timer_del);
	if (need_timer_del) {
		bool deleted = timer_delete(&b->timer) != 0;

		iif_dma_bridge_fsm_finish_timer_delete(&b->fsm, deleted, &drop_timer_ref);
	}
	spin_unlock_irqrestore(&b->state_lock, irqflags);

	if (won) {
		bool removed = dma_fence_remove_callback(b->dma_fence, &b->cb);
		int status = iif_dma_bridge_fsm_resolve_terminal(removed, -ECANCELED,
								 READ_ONCE(b->dma_fence->error));

		iif_fence_signal_with_status_async(&b->base, status);
		iif_fence_signaler_completed_async(&b->base);
	}
	if (drop_timer_ref)
		iif_fence_put_async(&b->base);
}
EXPORT_SYMBOL_GPL(iif_dma_fence_stop);

void iif_dma_fence_stop_and_put_async(struct iif_fence *fence)
{
	if (!fence)
		return;

	iif_dma_fence_stop(fence);
	iif_fence_put_async(fence);
}
EXPORT_SYMBOL_GPL(iif_dma_fence_stop_and_put_async);

struct dma_fence *iif_dma_fence_get_base(struct iif_fence *fence)
{
	struct iif_dma_bridge *b;

	if (!fence || fence->signaler_type != IIF_SIGNALER_TYPE_DMA)
		return NULL;

	b = container_of(fence, struct iif_dma_bridge, base);
	return b->dma_fence;
}
EXPORT_SYMBOL_GPL(iif_dma_fence_get_base);

int iif_dma_bridge_module_init(void)
{
	iif_dma_bridge_cache = KMEM_CACHE(iif_dma_bridge, 0);
	if (!iif_dma_bridge_cache)
		return -ENOMEM;

	return 0;
}

void iif_dma_bridge_module_exit(void)
{
	kmem_cache_destroy(iif_dma_bridge_cache);
	iif_dma_bridge_cache = NULL;
}

#ifdef CONFIG_GOOGLE_IIF_KUNIT_TEST
#include "tests/iif_dma_bridge_kunit.c"
#endif
