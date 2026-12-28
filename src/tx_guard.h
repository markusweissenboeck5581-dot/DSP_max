/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */


#pragma once
#include <stdbool.h>
#include <stdint.h>

// Numeric values are also the argument of TX_RESTART / TX_LOCKED.
typedef enum {
    TX_OK = 0, TX_PREFILL_TIMEOUT, TX_NO_PROGRESS, TX_DMA_ERROR,
    TX_SLOT_CONFLICT, TX_BAL_DESYNC, TX_STALL_BURST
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
    uint32_t stall_start_us;
    unsigned stalls;
} tx_guard_t;

// Sticky flags are per SM. A one-sided stall can shift the inverted
// bitstream permanently. An isolated common pause is counted, not retried.
static inline tx_fault_t tx_guard_stall(tx_guard_t *g, uint32_t stalled,
                                        uint32_t active, uint32_t now) {
    if (!(stalled & active)) return TX_OK;
    if ((stalled & active) != active) return TX_BAL_DESYNC;
    if (!g->stalls || now - g->stall_start_us >= TX_STALL_WINDOW_US) {
        g->stall_start_us = now;
        g->stalls = 0;
    }
    return ++g->stalls >= 3u ? TX_STALL_BURST : TX_OK;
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
