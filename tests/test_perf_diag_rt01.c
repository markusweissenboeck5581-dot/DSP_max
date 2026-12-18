/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax RT-01 - Host UBSan Testsuite fuer perf_diag
 * ============================================================================ */

#define DSPMAX_HOST_TEST 1

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "perf_diag.c"

static void test_wraparound_deltas(void) {
    /* 1. DWT 32-Bit Up-Counter Wraparound */
    assert(perf_diag_delta_cycles(PERF_TIMER_DWT_CYCCNT, 0xFFFFFFF0u, 0x00000010u) == 32u);
    assert(perf_diag_delta_cycles(PERF_TIMER_DWT_CYCCNT, 1000u, 2500u) == 1500u);

    /* 2. SysTick 24-Bit Down-Counter Wraparound (RELOAD = 0x00FFFFFF) */
    assert(perf_diag_delta_cycles(PERF_TIMER_SYSTICK, 100u, 0x00FFFFE0u) == (100u + 32u));
    assert(perf_diag_delta_cycles(PERF_TIMER_SYSTICK, 5000u, 4000u) == 1000u);

    /* 3. NONE fallback returns 0 */
    assert(perf_diag_delta_cycles(PERF_TIMER_NONE, 10u, 20u) == 0u);
}

static void test_stat_and_histogram(void) {
    perf_stat_t st;
    memset(&st, 0, sizeof(st));

    const uint32_t step = 100u;
    perf_diag_stat_record(&st, 50u, step);   /* bucket 0 */
    perf_diag_stat_record(&st, 150u, step);  /* bucket 1 */
    perf_diag_stat_record(&st, 250u, step);  /* bucket 2 */
    perf_diag_stat_record(&st, 750u, step);  /* bucket 7 (>= 7*100) */
    perf_diag_stat_record(&st, 2000u, step); /* bucket 7 saturate */

    assert(st.count == 5ULL);
    assert(st.min_cycles == 50u);
    assert(st.max_cycles == 2000u);
    assert(st.win_max_cycles == 2000u);
    assert(st.last_cycles == 2000u);
    assert(st.sum_cycles == (50ULL + 150ULL + 250ULL + 750ULL + 2000ULL));
    assert(st.hist[0] == 1u);
    assert(st.hist[1] == 1u);
    assert(st.hist[2] == 1u);
    assert(st.hist[7] == 2u);
}

static void test_dynamic_budget_and_slots(void) {
    perf_diag_init();
    g_perf_diag.timer_src[0] = PERF_TIMER_DWT_CYCCNT;
    g_perf_diag.timer_src[1] = PERF_TIMER_DWT_CYCCNT;

    /* 381 MHz @ 44.1 kHz, 4 frames -> ~34557.82 -> 34557 cycles */
    perf_diag_configure(381000000u, 44100u, 8u, 0u, 0u, 4u);
    assert(g_perf_diag.budget_cycles == (uint32_t)((381000000ULL * 4ULL) / 44100ULL));
    assert(g_perf_diag.budget_warn_cycles == (uint32_t)(((uint64_t)g_perf_diag.budget_cycles * 3ULL) / 4ULL));
    assert(g_perf_diag.effective_dac_hz == 352800u);
    assert(g_perf_diag.ticks_per_us == 381u);

    /* Guard against long delay via timerawl fallback */
    const uint32_t est = perf_diag_guard_cycles(PERF_TIMER_DWT_CYCCNT, 10u, 20u, 6000000u);
    assert(est == 6000000u * 381u);
    assert(g_perf_diag.deadline.timer_wrap_events == 1u);

    /* Fallback 307.2 MHz @ 192 kHz, 4 frames -> 6400 cycles */
    perf_diag_configure(307200000u, 192000u, 2u, 0u, 0u, 4u);
    assert(g_perf_diag.budget_cycles == 6400u);
    assert(g_perf_diag.budget_warn_cycles == 4800u);
    assert(g_perf_diag.active_slot == 1u);

    /* Deadline classification: 75% warn and >100% breach */
    perf_diag_check_deadline(4800u);
    perf_diag_check_deadline(6401u);
    assert(g_perf_diag.deadline.budget_warn_75 == 1u);
    assert(g_perf_diag.deadline.budget_over_100 == 1u);
    assert(g_perf_diag.slots[1].warn_75_cnt == 1u);
    assert(g_perf_diag.slots[1].over_100_cnt == 1u);

    /* Balanced skew + DMA conflict counters */
    perf_diag_record_dma_conflict(true, false);
    perf_diag_record_dma_conflict(false, true);
    perf_diag_record_bal_skew(1u);
    perf_diag_record_bal_skew(5u);
    assert(g_perf_diag.deadline.both_tx_irqs_pending == 1u);
    assert(g_perf_diag.deadline.buf_reuse_conflict == 1u);
    assert(g_perf_diag.deadline.dma_conflict_total == 2u);
    assert(g_perf_diag.deadline.bal_dma_max_skew == 5u);
    assert(g_perf_diag.deadline.bal_dma_skew_cnt == 1u);
    assert(g_perf_diag.hw_err.bal_dma_sync_err == 1u);

    /* Reconfig vs Run error separation */
    perf_diag_set_reconfig(true);
    assert(perf_diag_is_reconfig_window());
    perf_diag_record_pio_txstall();
    perf_diag_record_dma_err(true, true);
    perf_diag_set_reconfig(false);
    assert(g_perf_diag.grace_blocks == 2u);
    perf_diag_record_pio_txstall();
    perf_diag_tick_grace();
    perf_diag_tick_grace();
    assert(!perf_diag_is_reconfig_window());
    perf_diag_record_pio_txstall();
    perf_diag_record_rx_fifo_err(false);
    perf_diag_record_rx_fifo_err(true);
    assert(g_perf_diag.hw_err.pio_txstall_reconfig == 2u);
    assert(g_perf_diag.hw_err.pio_txstall_run == 1u);
    assert(g_perf_diag.hw_err.dma_read_err_reconfig == 1u);
    assert(g_perf_diag.hw_err.dma_read_err_run == 0u);
    assert(g_perf_diag.hw_err.rx_fifo_underrun_run == 1u);
    assert(g_perf_diag.hw_err.rx_ring_overrun_run == 1u);

    /* Fill beyond PERF_MAX_CFG_SLOTS safely */
    for (uint8_t s = 0u; s < 12u; ++s) {
        perf_diag_configure(381000000u, 48000u, 8u, s, 0u, 4u);
    }
    assert(g_perf_diag.active_slot < PERF_MAX_CFG_SLOTS);

    /* Controlled reset preserves config + timer_src while zeroing stats */
    perf_diag_reset();
    assert(g_perf_diag.magic == PERF_DIAG_MAGIC);
    assert(g_perf_diag.timer_src[0] == PERF_TIMER_DWT_CYCCNT);
    assert(g_perf_diag.budget_cycles == (uint32_t)((381000000ULL * 4ULL) / 48000ULL));
    assert(g_perf_diag.deadline.budget_over_100 == 0u);
    assert(g_perf_diag.hw_err.pio_txstall_run == 0u);
    assert(g_perf_diag.slots[g_perf_diag.active_slot].valid);
}

int main(void) {
    printf("=== DSPMax RT-01 perf_diag Host Verification ===\n");
    test_wraparound_deltas();
    test_stat_and_histogram();
    test_dynamic_budget_and_slots();
    printf("PASS: all RT-01 unit checks (wraparound, stats, budget, slots, W1C/reconfig, reset) succeeded.\n");
    return 0;
}
