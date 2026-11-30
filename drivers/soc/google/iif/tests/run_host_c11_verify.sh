#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-2.0-only
#
# Host-side C11 concurrency & FSM verifier exercising drivers/soc/google/iif/iif-dma-bridge-fsm.h
# under both ASan/UBSan and ThreadSanitizer.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
IIF_DIR="$(cd "$SCRIPT_DIR/.." && pwd)"
TMP_DIR="$(mktemp -d)"
trap 'rm -rf "$TMP_DIR"' EXIT

CC_BIN="${CC:-clang}"

cat > "$TMP_DIR/iif_dma_bridge_host_test.c" <<'EOF'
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
#include <time.h>

#include "iif-dma-bridge-fsm.h"

#define IIF_FLAGS_DISABLE_POLL (1u << 0)

struct sim_dma_cb;
struct sim_dma_fence;
typedef void (*sim_dma_cb_fn)(struct sim_dma_fence *f, struct sim_dma_cb *cb);

struct sim_dma_cb {
	sim_dma_cb_fn func;
	bool queued;
	struct sim_dma_cb *next;
};

struct sim_dma_fence {
	pthread_mutex_t lock;
	atomic_int refcnt;
	atomic_bool signaled;
	atomic_int error;
	struct sim_dma_cb *cb_head;
	atomic_long *live_ctr;
};

struct sim_timer {
	pthread_mutex_t sched_lock;
	bool pending;
	bool cancel_req;
	uint64_t deadline_ns;
	void (*fn)(struct sim_timer *);
	pthread_t thread;
	bool thread_started;
};

struct iif_dma_bridge {
	pthread_mutex_t iif_lock;
	pthread_cond_t iif_wq;
	atomic_int iif_refcnt;
	uint32_t iif_flags;
	bool signaled;
	int signal_status;
	atomic_int signal_calls;
	bool poll_rejected;

	pthread_mutex_t state_lock;
	struct iif_dma_bridge_fsm fsm;
	struct sim_dma_fence *dma_fence;
	struct sim_dma_cb cb;
	struct sim_timer timer;
	atomic_long *live_ctr;
};

static pthread_mutex_t g_async_lock = PTHREAD_MUTEX_INITIALIZER;
static pthread_t g_async_threads[65536];
static size_t g_async_count = 0;

static struct sim_dma_fence *sim_dma_create(atomic_long *ctr)
{
	struct sim_dma_fence *f = calloc(1, sizeof(*f));

	assert(f != NULL);
	pthread_mutex_init(&f->lock, NULL);
	atomic_init(&f->refcnt, 1);
	atomic_init(&f->signaled, false);
	atomic_init(&f->error, 0);
	f->live_ctr = ctr;
	atomic_fetch_add(ctr, 1);
	return f;
}

static void sim_dma_get(struct sim_dma_fence *f)
{
	int prev = atomic_fetch_add(&f->refcnt, 1);

	assert(prev >= 1);
}

static void sim_dma_put(struct sim_dma_fence *f)
{
	int prev = atomic_fetch_sub(&f->refcnt, 1);

	assert(prev >= 1);
	if (prev == 1) {
		assert(f->cb_head == NULL);
		atomic_fetch_sub(f->live_ctr, 1);
		pthread_mutex_destroy(&f->lock);
		free(f);
	}
}

static int sim_dma_add_cb(struct sim_dma_fence *f, struct sim_dma_cb *cb, sim_dma_cb_fn fn)
{
	pthread_mutex_lock(&f->lock);
	if (atomic_load_explicit(&f->signaled, memory_order_acquire)) {
		pthread_mutex_unlock(&f->lock);
		return -ENOENT;
	}
	assert(!cb->queued);
	cb->func = fn;
	cb->queued = true;
	cb->next = f->cb_head;
	f->cb_head = cb;
	pthread_mutex_unlock(&f->lock);
	return 0;
}

static bool sim_dma_remove_cb(struct sim_dma_fence *f, struct sim_dma_cb *cb)
{
	bool removed = false;

	pthread_mutex_lock(&f->lock);
	struct sim_dma_cb **pp = &f->cb_head;

	while (*pp) {
		if (*pp == cb) {
			*pp = cb->next;
			cb->next = NULL;
			cb->queued = false;
			removed = true;
			break;
		}
		pp = &((*pp)->next);
	}
	pthread_mutex_unlock(&f->lock);
	return removed;
}

static void sim_dma_signal(struct sim_dma_fence *f, int opt_err)
{
	pthread_mutex_lock(&f->lock);
	if (atomic_exchange_explicit(&f->signaled, true, memory_order_acq_rel)) {
		pthread_mutex_unlock(&f->lock);
		return;
	}
	if (opt_err < 0)
		atomic_store_explicit(&f->error, opt_err, memory_order_release);
	struct sim_dma_cb *cur = f->cb_head;

	f->cb_head = NULL;
	while (cur) {
		struct sim_dma_cb *nxt = cur->next;

		cur->next = NULL;
		cur->queued = false;
		cur->func(f, cur);
		cur = nxt;
	}
	pthread_mutex_unlock(&f->lock);
}

static void *timer_runner(void *arg)
{
	struct sim_timer *t = (struct sim_timer *)arg;
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	uint64_t now_ns = (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;

	pthread_mutex_lock(&t->sched_lock);
	while (t->pending && !t->cancel_req) {
		if (now_ns >= t->deadline_ns)
			break;
		uint64_t rem = t->deadline_ns - now_ns;

		pthread_mutex_unlock(&t->sched_lock);
		struct timespec slp = {
			.tv_sec = (time_t)(rem / 1000000000ULL),
			.tv_nsec = (long)(rem % 1000000000ULL),
		};
		nanosleep(&slp, NULL);
		clock_gettime(CLOCK_MONOTONIC, &ts);
		now_ns = (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
		pthread_mutex_lock(&t->sched_lock);
	}
	bool fire = (t->pending && !t->cancel_req);

	t->pending = false;
	pthread_mutex_unlock(&t->sched_lock);
	if (fire)
		t->fn(t);
	return NULL;
}

static void sim_timer_init(struct sim_timer *t, void (*fn)(struct sim_timer *))
{
	pthread_mutex_init(&t->sched_lock, NULL);
	t->pending = false;
	t->cancel_req = false;
	t->deadline_ns = 0;
	t->fn = fn;
	t->thread_started = false;
}

static void sim_timer_mod(struct sim_timer *t, uint64_t delay_ns)
{
	struct timespec ts;

	clock_gettime(CLOCK_MONOTONIC, &ts);
	uint64_t dl = (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec + delay_ns;

	pthread_mutex_lock(&t->sched_lock);
	t->pending = true;
	t->cancel_req = false;
	t->deadline_ns = dl;
	t->thread_started = true;
	assert(pthread_create(&t->thread, NULL, timer_runner, t) == 0);
	pthread_mutex_unlock(&t->sched_lock);
}

static bool sim_timer_delete(struct sim_timer *t)
{
	pthread_mutex_lock(&t->sched_lock);
	bool was = t->pending;

	if (was) {
		t->pending = false;
		t->cancel_req = true;
	}
	pthread_mutex_unlock(&t->sched_lock);
	return was;
}

static void iif_on_release(struct iif_dma_bridge *b)
{
	if (b->dma_fence) {
		sim_dma_remove_cb(b->dma_fence, &b->cb);
		sim_dma_put(b->dma_fence);
	}
	if (b->timer.thread_started) {
		pthread_join(b->timer.thread, NULL);
		b->timer.thread_started = false;
	}
	pthread_mutex_destroy(&b->timer.sched_lock);
	assert(atomic_load(&b->signal_calls) == 1);
	assert(b->signaled);
	pthread_cond_destroy(&b->iif_wq);
	pthread_mutex_destroy(&b->iif_lock);
	pthread_mutex_destroy(&b->state_lock);
	atomic_fetch_sub(b->live_ctr, 1);
	free(b);
}

static void iif_get(struct iif_dma_bridge *b)
{
	assert(atomic_fetch_add(&b->iif_refcnt, 1) >= 1);
}

static void iif_put(struct iif_dma_bridge *b)
{
	int prev = atomic_fetch_sub(&b->iif_refcnt, 1);

	assert(prev >= 1);
	if (prev == 1)
		iif_on_release(b);
}

static void *async_put_fn(void *arg)
{
	iif_on_release((struct iif_dma_bridge *)arg);
	return NULL;
}

static void iif_put_async(struct iif_dma_bridge *b)
{
	int prev = atomic_fetch_sub(&b->iif_refcnt, 1);

	assert(prev >= 1);
	if (prev == 1) {
		pthread_t tid;

		assert(pthread_create(&tid, NULL, async_put_fn, b) == 0);
		pthread_mutex_lock(&g_async_lock);
		assert(g_async_count < 65536);
		g_async_threads[g_async_count++] = tid;
		pthread_mutex_unlock(&g_async_lock);
	}
}

static void drain_async(void)
{
	while (true) {
		pthread_mutex_lock(&g_async_lock);
		if (g_async_count == 0) {
			pthread_mutex_unlock(&g_async_lock);
			break;
		}
		pthread_t tid = g_async_threads[--g_async_count];

		pthread_mutex_unlock(&g_async_lock);
		pthread_join(tid, NULL);
	}
}

static void iif_signal_status(struct iif_dma_bridge *b, int status)
{
	assert(status <= 0);
	pthread_mutex_lock(&b->iif_lock);
	assert(!b->signaled);
	b->signaled = true;
	b->signal_status = status;
	atomic_fetch_add(&b->signal_calls, 1);
	pthread_cond_broadcast(&b->iif_wq);
	pthread_mutex_unlock(&b->iif_lock);
}

static int iif_wait_status(struct iif_dma_bridge *b)
{
	pthread_mutex_lock(&b->iif_lock);
	while (!b->signaled)
		pthread_cond_wait(&b->iif_wq, &b->iif_lock);
	int st = b->signal_status;

	pthread_mutex_unlock(&b->iif_lock);
	return st;
}

static int iif_poll_ready(struct iif_dma_bridge *b)
{
	int ret;

	pthread_mutex_lock(&b->iif_lock);
	if ((b->iif_flags & IIF_FLAGS_DISABLE_POLL) && !b->signaled) {
		b->poll_rejected = true;
		ret = -EPERM;
	} else {
		ret = b->signaled ? b->signal_status : -EAGAIN;
	}
	pthread_mutex_unlock(&b->iif_lock);
	return ret;
}

static void bridge_cb(struct sim_dma_fence *f, struct sim_dma_cb *cb)
{
	struct iif_dma_bridge *b = (struct iif_dma_bridge *)((char *)cb - offsetof(struct iif_dma_bridge, cb));
	bool need_del = false;
	bool drop_ref = false;
	bool won;

	pthread_mutex_lock(&b->state_lock);
	won = iif_dma_bridge_fsm_on_cb(&b->fsm, &need_del);
	if (need_del) {
		bool del = sim_timer_delete(&b->timer);

		iif_dma_bridge_fsm_finish_timer_delete(&b->fsm, del, &drop_ref);
	}
	pthread_mutex_unlock(&b->state_lock);

	if (won) {
		int status = iif_dma_bridge_fsm_normalize_error(atomic_load_explicit(&f->error, memory_order_acquire));

		iif_signal_status(b, status);
	}
	if (drop_ref)
		iif_put_async(b);
}

static void timer_cb(struct sim_timer *t)
{
	struct iif_dma_bridge *b = (struct iif_dma_bridge *)((char *)t - offsetof(struct iif_dma_bridge, timer));
	bool won;

	pthread_mutex_lock(&b->state_lock);
	won = iif_dma_bridge_fsm_on_timer(&b->fsm);
	pthread_mutex_unlock(&b->state_lock);

	if (won) {
		bool rem = sim_dma_remove_cb(b->dma_fence, &b->cb);
		int status = iif_dma_bridge_fsm_resolve_terminal(rem, -ETIMEDOUT,
								 atomic_load_explicit(&b->dma_fence->error, memory_order_acquire));

		iif_signal_status(b, status);
	}
	iif_put_async(b);
}

static struct iif_dma_bridge *bridge_wait_timeout(struct sim_dma_fence *df, uint64_t timeout_ns,
						  atomic_long *ctr)
{
	struct iif_dma_bridge *b = calloc(1, sizeof(*b));

	assert(b != NULL);
	pthread_mutex_init(&b->iif_lock, NULL);
	pthread_cond_init(&b->iif_wq, NULL);
	pthread_mutex_init(&b->state_lock, NULL);
	atomic_init(&b->iif_refcnt, 1);
	b->iif_flags = IIF_FLAGS_DISABLE_POLL;
	b->fsm.state = IIF_BRIDGE_PENDING;
	b->fsm.timer_armed = false;
	b->dma_fence = df;
	sim_dma_get(df);
	sim_timer_init(&b->timer, timer_cb);
	b->live_ctr = ctr;
	atomic_fetch_add(ctr, 1);

	if (sim_dma_add_cb(df, &b->cb, bridge_cb) != 0) {
		pthread_mutex_lock(&b->state_lock);
		if (b->fsm.state == IIF_BRIDGE_PENDING)
			b->fsm.state = IIF_BRIDGE_SIGNALED;
		pthread_mutex_unlock(&b->state_lock);
		iif_signal_status(b, iif_dma_bridge_fsm_normalize_error(atomic_load_explicit(&df->error, memory_order_acquire)));
		return b;
	}

	if (timeout_ns > 0) {
		pthread_mutex_lock(&b->state_lock);
		if (iif_dma_bridge_fsm_arm_timer(&b->fsm)) {
			iif_get(b);
			sim_timer_mod(&b->timer, timeout_ns);
		}
		pthread_mutex_unlock(&b->state_lock);
	}
	return b;
}

static void bridge_stop(struct iif_dma_bridge *b)
{
	bool need_del = false;
	bool drop_ref = false;
	bool won;

	pthread_mutex_lock(&b->state_lock);
	won = iif_dma_bridge_fsm_on_stop(&b->fsm, &need_del);
	if (need_del) {
		bool del = sim_timer_delete(&b->timer);

		iif_dma_bridge_fsm_finish_timer_delete(&b->fsm, del, &drop_ref);
	}
	pthread_mutex_unlock(&b->state_lock);

	if (won) {
		bool rem = sim_dma_remove_cb(b->dma_fence, &b->cb);
		int status = iif_dma_bridge_fsm_resolve_terminal(rem, -ECANCELED,
								 atomic_load_explicit(&b->dma_fence->error, memory_order_acquire));

		iif_signal_status(b, status);
	}
	if (drop_ref)
		iif_put_async(b);
}

struct race_arg {
	struct sim_dma_fence *df;
	struct iif_dma_bridge *b;
	atomic_bool *go;
	uint64_t delay_ns;
	int err;
};

static void *sig_thread(void *arg)
{
	struct race_arg *r = (struct race_arg *)arg;

	while (!atomic_load_explicit(r->go, memory_order_acquire))
		;
	if (r->delay_ns > 0) {
		struct timespec slp = {0, (long)r->delay_ns};

		nanosleep(&slp, NULL);
	}
	sim_dma_signal(r->df, r->err);
	return NULL;
}

static void *stop_thread(void *arg)
{
	struct race_arg *r = (struct race_arg *)arg;

	while (!atomic_load_explicit(r->go, memory_order_acquire))
		;
	bridge_stop(r->b);
	iif_put_async(r->b);
	return NULL;
}

int main(void)
{
	atomic_long live_f = 0;
	atomic_long live_b = 0;

	/* 1. signal-before-add_cb */
	for (int i = 0; i < 200; i++) {
		struct sim_dma_fence *df = sim_dma_create(&live_f);
		int exp = (i % 3 == 0) ? -EIO : 0;

		sim_dma_signal(df, exp);
		struct iif_dma_bridge *b = bridge_wait_timeout(df, 50000000ULL, &live_b);

		assert(b->fsm.state == IIF_BRIDGE_SIGNALED);
		assert(!b->fsm.timer_armed);
		assert(iif_wait_status(b) == exp);
		assert(atomic_load(&b->signal_calls) == 1);
		bridge_stop(b);
		iif_put(b);
		sim_dma_put(df);
	}
	drain_async();
	assert(atomic_load(&live_f) == 0 && atomic_load(&live_b) == 0);
	printf("[PASS] signal-before-add_cb (200/200)\n");

	/* 2. timeout-vs-late-signal */
	int sig_cnt = 0;
	int to_cnt = 0;

	for (int i = 0; i < 400; i++) {
		struct sim_dma_fence *df = sim_dma_create(&live_f);
		struct iif_dma_bridge *b = bridge_wait_timeout(df, 200000ULL, &live_b);
		atomic_bool go = false;
		struct race_arg a = {.df = df, .go = &go, .delay_ns = (uint64_t)(120000 + (i % 7) * 30000), .err = (i % 5 == 0) ? -EIO : 0};
		pthread_t th;

		assert(pthread_create(&th, NULL, sig_thread, &a) == 0);
		atomic_store_explicit(&go, true, memory_order_release);
		pthread_join(th, NULL);
		int st = iif_wait_status(b);

		assert(atomic_load(&b->signal_calls) == 1);
		if (st == -ETIMEDOUT)
			to_cnt++;
		else {
			sig_cnt++;
			assert(st == a.err);
		}
		bridge_stop(b);
		iif_put(b);
		sim_dma_put(df);
	}
	drain_async();
	assert(atomic_load(&live_f) == 0 && atomic_load(&live_b) == 0);
	printf("[PASS] timeout-vs-late-signal (400/400: sig=%d to=%d)\n", sig_cnt, to_cnt);

	/* 3. error-propagation + IIF_FLAGS_DISABLE_POLL + zero -ERESTARTSYS */
	{
		struct sim_dma_fence *df = sim_dma_create(&live_f);
		struct iif_dma_bridge *b = bridge_wait_timeout(df, 50000000ULL, &live_b);

		assert(iif_poll_ready(b) == -EPERM);
		assert(b->poll_rejected);
		bridge_stop(b);
		int st = iif_wait_status(b);

		assert(st == -ECANCELED);
		assert(st != -512);
		assert(iif_poll_ready(b) == -ECANCELED);
		iif_put(b);
		sim_dma_put(df);
	}
	drain_async();
	assert(atomic_load(&live_f) == 0 && atomic_load(&live_b) == 0);
	printf("[PASS] error-propagation & DISABLE_POLL (-ECANCELED, 0 -ERESTARTSYS)\n");

	/* 4. close-while-pending 3-way race storm */
	for (int i = 0; i < 1500; i++) {
		struct sim_dma_fence *df = sim_dma_create(&live_f);
		struct iif_dma_bridge *b = bridge_wait_timeout(df, (i % 3 == 0) ? 50000ULL : 50000000ULL, &live_b);
		atomic_bool go = false;
		struct race_arg sa = {.df = df, .go = &go, .delay_ns = (uint64_t)(i % 5) * 10000ULL, .err = (i % 7 == 0) ? -EIO : 0};
		struct race_arg xa = {.b = b, .go = &go};
		pthread_t ts, tx;

		assert(pthread_create(&ts, NULL, sig_thread, &sa) == 0);
		assert(pthread_create(&tx, NULL, stop_thread, &xa) == 0);
		atomic_store_explicit(&go, true, memory_order_release);
		pthread_join(ts, NULL);
		pthread_join(tx, NULL);
		sim_dma_put(df);
	}
	drain_async();
	assert(atomic_load(&live_f) == 0 && atomic_load(&live_b) == 0);
	printf("[PASS] close-while-pending 3-way storm (1500/1500, 0 leaks/UAF/double-signals)\n");

	return 0;
}
EOF

"$CC_BIN" -O2 -g -std=c11 -Wall -Wextra -Werror -fsanitize=address,undefined -I"$IIF_DIR" \
  "$TMP_DIR/iif_dma_bridge_host_test.c" -o "$TMP_DIR/host_asan" -lpthread
"$TMP_DIR/host_asan"

"$CC_BIN" -O2 -g -std=c11 -Wall -Wextra -Werror -fsanitize=thread -I"$IIF_DIR" \
  "$TMP_DIR/iif_dma_bridge_host_test.c" -o "$TMP_DIR/host_tsan" -lpthread
"$TMP_DIR/host_tsan"
