/* SPDX-License-Identifier: GPL-2.0-only */
/*
 * Pure C11/kernel-safe finite-state machine for the event-driven IIF
 * DMA-fence bridge (no kthread_create_on_node, single terminal transition).
 *
 * Copyright (C) 2026 FreeSilicon Contributors
 */

#ifndef _IIF_DMA_BRIDGE_FSM_H
#define _IIF_DMA_BRIDGE_FSM_H

#ifdef __KERNEL__
#include <linux/errno.h>
#include <linux/types.h>
#else
#include <errno.h>
#include <stdbool.h>
#endif

/**
 * enum iif_dma_bridge_state - Lifecycle states for a bridged dma_fence.
 * @IIF_BRIDGE_PENDING: Waiting for dma_fence callback, timeout, or stop.
 * @IIF_BRIDGE_SIGNALED: Upstream dma_fence signaled cleanly or with error.
 * @IIF_BRIDGE_TIMED_OUT: Timeout expired first; awaiting callback barrier.
 * @IIF_BRIDGE_STOPPED: Consumer requested explicit cancellation/stop.
 */
enum iif_dma_bridge_state {
	IIF_BRIDGE_PENDING = 0,
	IIF_BRIDGE_SIGNALED,
	IIF_BRIDGE_TIMED_OUT,
	IIF_BRIDGE_STOPPED,
};

struct iif_dma_bridge_fsm {
	enum iif_dma_bridge_state state;
	bool timer_armed;
};

static inline int iif_dma_bridge_fsm_normalize_error(int err)
{
	return (err < 0) ? err : 0;
}

static inline bool
iif_dma_bridge_fsm_arm_timer(struct iif_dma_bridge_fsm *fsm)
{
	if (fsm->state != IIF_BRIDGE_PENDING || fsm->timer_armed)
		return false;
	fsm->timer_armed = true;
	return true;
}

/*
 * Caller holds state_lock and supplies the result of non-blocking timer_delete()
 * iff timer_armed was true. Returns true if this callback won PENDING ->
 * SIGNALED and must signal the downstream IIF fence.
 */
static inline bool
iif_dma_bridge_fsm_on_cb(struct iif_dma_bridge_fsm *fsm, bool *need_timer_delete)
{
	*need_timer_delete = false;
	if (fsm->state != IIF_BRIDGE_PENDING)
		return false;
	fsm->state = IIF_BRIDGE_SIGNALED;
	*need_timer_delete = fsm->timer_armed;
	return true;
}

static inline bool
iif_dma_bridge_fsm_on_timer(struct iif_dma_bridge_fsm *fsm)
{
	fsm->timer_armed = false;
	if (fsm->state != IIF_BRIDGE_PENDING)
		return false;
	fsm->state = IIF_BRIDGE_TIMED_OUT;
	return true;
}

static inline bool
iif_dma_bridge_fsm_on_stop(struct iif_dma_bridge_fsm *fsm, bool *need_timer_delete)
{
	*need_timer_delete = false;
	if (fsm->state != IIF_BRIDGE_PENDING)
		return false;
	fsm->state = IIF_BRIDGE_STOPPED;
	*need_timer_delete = fsm->timer_armed;
	return true;
}

static inline void
iif_dma_bridge_fsm_finish_timer_delete(struct iif_dma_bridge_fsm *fsm,
				       bool deleted, bool *drop_timer_ref)
{
	*drop_timer_ref = false;
	if (deleted) {
		fsm->timer_armed = false;
		*drop_timer_ref = true;
	}
}

/*
 * Resolves exact terminal status outside state_lock after
 * dma_fence_remove_callback() completes (which synchronizes with fence->lock).
 * If removed == false, the callback fired on another CPU after losing the
 * PENDING transition, so we forward upstream dma_error rather than timing out
 * or returning -ECANCELED; never emits -ERESTARTSYS (-512).
 */
static inline int
iif_dma_bridge_fsm_resolve_terminal(bool cb_removed, int fallback_err, int dma_error)
{
	if (!cb_removed)
		return iif_dma_bridge_fsm_normalize_error(dma_error);
	return fallback_err;
}

#endif /* _IIF_DMA_BRIDGE_FSM_H */
