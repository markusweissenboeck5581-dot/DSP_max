/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#pragma once
#include "dspmax_config.h"

enum { LAT_MANUAL, LAT_ULTRA, LAT_LOW, LAT_REFERENCE, LAT_MAXIMUM, TX_POOL_WORDS = 8192 };
typedef struct {
    uint32_t frames, slots, target, ceiling, vcxo_interval;
} audio_plan_t;

static inline unsigned audio_frames(uint8_t profile, uint8_t osr) {
    if (profile >= LAT_REFERENCE) return 16;
    if (profile == LAT_LOW) return 8;
    return osr == 16 ? 2 : osr == 1 ? 8 : 4;
}

// All time budgets are expressed in input frames. Reserve a block for RX
// phase and another for control drift where possible. Never round up a cap.
static inline audio_plan_t audio_plan(const dspmax_runtime_config_t *c,
                                     unsigned words, unsigned fir_ceil) {
    static const unsigned limit_ms[] = {20,4,8,15,20};
    static const unsigned queue_us[] = {0,0,1000,3000,4000};
    static const unsigned rx_us[] = {0,0,4000,8000,12000};
    const unsigned p = c->latency_profile <= LAT_MAXIMUM ? c->latency_profile : 0;
    const unsigned fs = c->sample_rate_hz;
    const unsigned n = audio_frames(p,c->osr_factor);
    unsigned slots = queue_us[p] * fs / (1000000u*n);
    if (slots > TX_POOL_WORDS / words) slots = TX_POOL_WORDS / words;
    if (slots < 3) slots = 2;
    unsigned budget = limit_ms[p]*fs/1000u;
    unsigned fixed = fir_ceil + slots*n + (8u+c->osr_factor-1u)/c->osr_factor;
    unsigned ceiling = budget > fixed+n ? budget-fixed-n : 32;
    unsigned target = p == LAT_MANUAL ? c->fifo_target_frames :
                      p == LAT_ULTRA ? 64 : fs*rx_us[p]/1000000u;
    if (target > 2048) target = 2048;
    // Ultra keeps its fixed 64-frame target even with the longest FIR.
    // The pre-read level includes the block which is about to be consumed.
    unsigned safe = p == LAT_ULTRA ? ceiling : (ceiling > 2*n ? ceiling-2*n : 32);
    if (target > safe) target = safe;
    if (target < 32) target = 32;
    return (audio_plan_t){n, slots, target, ceiling,
                          p >= LAT_REFERENCE ? 64u : p == LAT_LOW ? 32u : 16u};
}
