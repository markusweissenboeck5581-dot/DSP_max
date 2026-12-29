/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */


#pragma once
#include <stdbool.h>
#include <stdint.h>

// Numeric values are also the argument of TX_RESTART / TX_LOCKED.
typedef enum {
    TX_OK = 0, TX_PREFILL_TIMEOUT, TX_NO_PROGRESS, TX_DMA_ERROR,
    TX_SLOT_CONFLICT, TX_BAL_DESYNC, TX_STALL_BURST, TX_QUEUE_EMPTY, TX_DSP_OVERLOAD
} tx_fault_t;

enum {
    TX_PREFILL_US = 1000u,
    TX_PROGRESS_US = 2000u, // longest normal block: 8 / 44100 = 182 us
    TX_STALL_WINDOW_US = 100000u,
    TX_HEALTHY_US = 1000000u,
    TX_RETRIES = 2u
};

typedef struct {
    volatile tx_fault_t fault;
    volatile uint32_t last_progress_us;
    unsigned stalls;
    uint64_t older_us, latest_us;
} tx_guard_t;

// A saturated producer can starve the supervisor even if each DMA
// handoff succeeds. A leaky counter tolerates isolated timing outliers.
static inline bool tx_overload(unsigned *score, unsigned elapsed, unsigned limit) {
    if (elapsed >= limit) {
        if (*score < 32) *score += 2;
    } else if (*score) --*score;
    return *score >= 32;
}

// Core 0 owns the ring. It survives reconfiguration and performance resets.
enum { TX_TRACE_DEPTH = 8 };
typedef struct {
    uint64_t at_us;
    uint32_t progress_age_us;
    uint8_t reason, stalled_sms, slot, in_ui;
    uint16_t remaining, inverse_remaining;
} tx_observation_t;

typedef struct {
    tx_observation_t entry[TX_TRACE_DEPTH];
    uint32_t next;
    unsigned count;
} tx_trace_t;

// Sticky flags are per SM. A one-sided stall can shift the inverted
// bitstream permanently. An isolated common pause is counted, not retried.
static inline tx_fault_t tx_guard_stall(tx_guard_t *g, uint32_t stalled,
                                        uint32_t active, uint64_t now) {
    if (!(stalled & active)) return TX_OK;
    if ((stalled & active) != active) return TX_BAL_DESYNC;
    // Keep the two previous observations. A fixed window misses bursts
    // straddling its boundary. Long idle periods can span a 32-bit timer wrap.
    if (g->stalls == 2u && now - g->older_us < TX_STALL_WINDOW_US)
        return TX_STALL_BURST;
    g->older_us = g->latest_us;
    g->latest_us = now;
    if (g->stalls < 2u) ++g->stalls;
    return TX_OK;
}

typedef struct {
    unsigned attempts;
    uint32_t last_attempt_us;
    bool locked;
} tx_recovery_t;

// Only a continuous healthy interval replenishes the retry budget.
static inline bool tx_allow_restart(tx_recovery_t *r, tx_fault_t fault, uint32_t now) {
    if (fault == TX_OK) {
        if (r->locked || (r->attempts && now - r->last_attempt_us >= TX_HEALTHY_US))
            *r = (tx_recovery_t){0};
        return false;
    }
    if (r->attempts >= TX_RETRIES) {
        r->locked = true;
        return false;
    }
    ++r->attempts;
    r->last_attempt_us = now;
    return true;
}
