/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_RT02_H
#define DSPMAX_RT02_H

#include <stdbool.h>
#include <stdint.h>
#include <stdatomic.h>

/* Core 0 publishes one job. Only Core 1 may return its buffers. */
typedef struct {
    atomic_bool pending;
} rt02_job_t;

static inline bool rt02_pending(const rt02_job_t *job) {
    return atomic_load_explicit(&job->pending, memory_order_acquire);
}

static inline void rt02_publish(rt02_job_t *job, bool pending) {
    atomic_store_explicit(&job->pending, pending, memory_order_release);
}

/* Reserve the last quarter of the block for packing and IRQ housekeeping.
 * Calculate at configuration time, never in the sample loop. */
static inline uint32_t rt02_budget_us(uint32_t frames, uint32_t hz) {
    uint32_t us = hz ? frames * 750000u / hz : 0u;
    return us ? us : 1u;
}

static inline bool rt02_expired(uint32_t start, uint32_t now, uint32_t budget) {
    return (uint32_t)(now - start) >= budget;
}

/* The clock function is inlined on target and deterministic in tests. */
static inline bool rt02_wait(const rt02_job_t *job, uint32_t start,
                             uint32_t budget, uint32_t (*now_us)(void)) {
    while (rt02_pending(job)) {
        if (rt02_expired(start, now_us(), budget)) return false;
    }
    return true;
}

/* Track the next expected completions. Balanced lanes may finish in either order. */
typedef struct {
    uint32_t mask[2];
    uint32_t pending;
    unsigned active;
} rt02_tx_t;

static inline void rt02_start(rt02_tx_t *tx) {
    tx->active = 0u;
    tx->pending = tx->mask[0];
}

static inline bool rt02_complete(rt02_tx_t *tx, uint32_t irq, uint32_t busy) {
    tx->pending = (tx->pending & ~irq) | (busy & tx->mask[tx->active]);
    if (tx->pending) return false;
    tx->active ^= 1u;
    tx->pending = tx->mask[tx->active];
    return true;
}
#endif
