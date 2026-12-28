/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax RT-01 - Echtzeit-Performance-Diagnose & Hardware-Fehlerzaehler
 * ============================================================================ */

#include "perf_diag.h"
#include <stdio.h>
#include <string.h>

#ifndef DSPMAX_HOST_TEST
#include "hardware/sync.h"
#include "hardware/timer.h"
#endif

perf_diag_state_t g_perf_diag;

static void clear_stats_only(perf_diag_state_t *st) {
    memset(st->c0_metrics, 0, sizeof(st->c0_metrics));
    memset(&st->c1_dsp, 0, sizeof(st->c1_dsp));
    memset(&st->deadline, 0, sizeof(st->deadline));
    memset(&st->hw_err, 0, sizeof(st->hw_err));
    memset(st->stage_cycles, 0, sizeof(st->stage_cycles));
    st->stage_samples = st->stalls_ui = 0;
    memset(st->slots, 0, sizeof(st->slots));
    st->active_slot = 0u;
}

static uint8_t find_or_alloc_slot(perf_diag_state_t *st,
                                  uint32_t fs_hz,
                                  uint8_t  osr,
                                  uint8_t  dac_mode,
                                  uint8_t  filter_mode,
                                  uint32_t budget_cycles) {
    uint8_t free_idx = PERF_MAX_CFG_SLOTS;
    for (uint8_t i = 0u; i < PERF_MAX_CFG_SLOTS; ++i) {
        if (st->slots[i].valid) {
            if (st->slots[i].sample_rate_hz == fs_hz &&
                st->slots[i].osr_factor     == osr &&
                st->slots[i].dac_mode       == dac_mode &&
                st->slots[i].filter_mode    == filter_mode) {
                st->slots[i].budget_cycles = budget_cycles;
                return i;
            }
        } else if (free_idx == PERF_MAX_CFG_SLOTS) {
            free_idx = i;
        }
    }
    const uint8_t idx = (free_idx < PERF_MAX_CFG_SLOTS) ? free_idx : (uint8_t)(PERF_MAX_CFG_SLOTS - 1u);
    memset(&st->slots[idx], 0, sizeof(st->slots[idx]));
    st->slots[idx].valid          = true;
    st->slots[idx].sample_rate_hz = fs_hz;
    st->slots[idx].osr_factor     = osr;
    st->slots[idx].dac_mode       = dac_mode;
    st->slots[idx].filter_mode    = filter_mode;
    st->slots[idx].budget_cycles  = budget_cycles;
    return idx;
}

void perf_diag_init(void) {
    memset(&g_perf_diag, 0, sizeof(g_perf_diag));
    g_perf_diag.magic   = PERF_DIAG_MAGIC;
    g_perf_diag.version = PERF_DIAG_VERSION;
    g_perf_diag.enabled = (uint8_t)(DSPMAX_ENABLE_PERF_DIAG ? 1u : 0u);
}

void perf_diag_init_core(uint32_t core_id) {
#if !defined(DSPMAX_HOST_TEST) && (DSPMAX_ENABLE_PERF_DIAG != 0)
    const uint32_t cid = core_id & 1u;
    uint8_t        src = (uint8_t)PERF_TIMER_NONE;

    /* 1. DWT_CYCCNT pruefen und aktivieren */
    m33_hw->demcr |= M33_DEMCR_TRCENA_BITS;
    if ((m33_hw->dwt_ctrl & M33_DWT_CTRL_NOCYCCNT_BITS) == 0u) {
        m33_hw->dwt_ctrl  |= M33_DWT_CTRL_CYCCNTENA_BITS;
        const uint32_t t0  = m33_hw->dwt_cyccnt;
        for (uint32_t i = 0u; i < 16u; ++i) {
            __asm volatile("nop");
        }
        const uint32_t t1 = m33_hw->dwt_cyccnt;
        if ((uint32_t)(t1 - t0) > 0u) {
            src = (uint8_t)PERF_TIMER_DWT_CYCCNT;
        }
    }

    /* 2. Rueckfall auf 24-Bit-SysTick (nur wenn SysTick nicht bereits anderweitig genutzt wird) */
    if (src == (uint8_t)PERF_TIMER_NONE &&
        (m33_hw->syst_csr & M33_SYST_CSR_ENABLE_BITS) == 0u) {
        m33_hw->syst_rvr = 0x00FFFFFFu;
        m33_hw->syst_cvr = 0u;
        m33_hw->syst_csr = M33_SYST_CSR_CLKSOURCE_BITS | M33_SYST_CSR_ENABLE_BITS;
        const uint32_t t0 = m33_hw->syst_cvr & 0x00FFFFFFu;
        for (uint32_t i = 0u; i < 16u; ++i) {
            __asm volatile("nop");
        }
        const uint32_t t1 = m33_hw->syst_cvr & 0x00FFFFFFu;
        if (((t0 - t1) & 0x00FFFFFFu) > 0u) {
            src = (uint8_t)PERF_TIMER_SYSTICK;
        }
    }

    g_perf_diag.timer_src[cid] = src;

    if (cid == 0u && src != (uint8_t)PERF_TIMER_NONE) {
        uint32_t acc = 0u;
        for (uint32_t i = 0u; i < 16u; ++i) {
            const uint32_t a = perf_diag_now_c0();
            const uint32_t b = perf_diag_now_c0();
            acc += perf_diag_delta_cycles(src, a, b);
        }
        g_perf_diag.measured_overhead_cycles = acc / 16u;
    }
#else
    (void)core_id;
#endif
}

void perf_diag_reset(void) {
#ifndef DSPMAX_HOST_TEST
    const uint32_t save = save_and_disable_interrupts();
#endif
    const uint32_t fs  = g_perf_diag.sample_rate_hz;
    const uint8_t  osr = g_perf_diag.osr_factor;
    const uint8_t  dac = g_perf_diag.dac_mode;
    const uint8_t  flt = g_perf_diag.filter_mode;
    const uint32_t bdg = g_perf_diag.budget_cycles;

    clear_stats_only(&g_perf_diag);
    if (fs > 0u && osr > 0u) {
        g_perf_diag.active_slot = find_or_alloc_slot(&g_perf_diag, fs, osr, dac, flt, bdg);
    }
#ifndef DSPMAX_HOST_TEST
    restore_interrupts(save);
#endif
}

void perf_diag_configure(uint32_t sys_clk_hz,
                         uint32_t sample_rate_hz,
                         uint8_t  osr_factor,
                         uint8_t  dac_mode,
                         uint8_t  filter_mode,
                         uint32_t input_frames) {
    if (sample_rate_hz == 0u) sample_rate_hz = 44100u;
    if (osr_factor == 0u)     osr_factor     = 1u;
    if (input_frames == 0u)   input_frames   = 1u;

    const uint64_t budget64 = ((uint64_t)sys_clk_hz * (uint64_t)input_frames) / (uint64_t)sample_rate_hz;
    const uint32_t budget   = (budget64 > UINT32_MAX) ? UINT32_MAX : (uint32_t)budget64;
    const uint32_t warn75   = (uint32_t)(((uint64_t)budget * 3ULL) / 4ULL);
    uint32_t       step     = budget >> 3u;
    if (step == 0u) {
        step = 1u;
    }

    const uint8_t  tsrc0      = g_perf_diag.timer_src[0];
    const uint32_t wrap_us    = (tsrc0 == (uint8_t)PERF_TIMER_SYSTICK) ? 40000u : 5000000u;
    const uint32_t ticks_us   = sys_clk_hz / 1000000u;

#ifndef DSPMAX_HOST_TEST
    const uint32_t save = save_and_disable_interrupts();
#endif
    g_perf_diag.sys_clk_hz         = sys_clk_hz;
    g_perf_diag.ticks_per_us       = ticks_us;
    g_perf_diag.wrap_thresh_us     = wrap_us;
    g_perf_diag.sample_rate_hz     = sample_rate_hz;
    g_perf_diag.osr_factor         = osr_factor;
    g_perf_diag.dac_mode           = dac_mode;
    g_perf_diag.filter_mode        = filter_mode;
    g_perf_diag.input_frames       = input_frames;
    g_perf_diag.effective_dac_hz   = sample_rate_hz * (uint32_t)osr_factor;
    g_perf_diag.budget_cycles      = budget;
    g_perf_diag.budget_warn_cycles = warn75;
    g_perf_diag.budget_step_cycles = step;
    g_perf_diag.active_slot        = find_or_alloc_slot(&g_perf_diag, sample_rate_hz,
                                                        osr_factor, dac_mode, filter_mode, budget);
#ifndef DSPMAX_HOST_TEST
    restore_interrupts(save);
#endif
}

void perf_diag_roll_window(void) {
#if !defined(DSPMAX_HOST_TEST) && (DSPMAX_ENABLE_PERF_DIAG != 0)
    const uint32_t save = save_and_disable_interrupts();
    for (uint32_t i = 0u; i < PERF_M_COUNT; ++i) {
        g_perf_diag.c0_metrics[i].last_win_max_cycles = g_perf_diag.c0_metrics[i].win_max_cycles;
        g_perf_diag.c0_metrics[i].win_max_cycles      = 0u;
    }
    g_perf_diag.c1_dsp.last_win_max_cycles = g_perf_diag.c1_dsp.win_max_cycles;
    g_perf_diag.c1_dsp.win_max_cycles      = 0u;
    restore_interrupts(save);
#endif
}

void perf_diag_get_snapshot(perf_diag_state_t *out_snap) {
    if (!out_snap) {
        return;
    }
#ifndef DSPMAX_HOST_TEST
    const uint32_t save = save_and_disable_interrupts();
    __dmb();
#endif
    memcpy(out_snap, &g_perf_diag, sizeof(*out_snap));
#ifndef DSPMAX_HOST_TEST
    restore_interrupts(save);
#endif
}

#if DSPMAX_ENABLE_PERF_DIAG
static const char *timer_src_name(uint8_t src) {
    if (src == (uint8_t)PERF_TIMER_DWT_CYCCNT) return "DWT_CYCCNT";
    if (src == (uint8_t)PERF_TIMER_SYSTICK)    return "SysTick24";
    return "NONE";
}

static void print_stat_row(const char *name, const perf_stat_t *s,
                           uint32_t sys_hz, uint32_t budget_cycles) {
    const double mhz     = (sys_hz > 0u) ? ((double)sys_hz / 1e6) : 1.0;
    const uint64_t avg_c = (s->count > 0ULL) ? (s->sum_cycles / s->count) : 0ULL;
    const uint32_t wmax  = (s->win_max_cycles > s->last_win_max_cycles)
                               ? s->win_max_cycles : s->last_win_max_cycles;
    const double avg_us  = (double)avg_c / mhz;
    const double max_us  = (double)s->max_cycles / mhz;
    const double pct_max = (budget_cycles > 0u)
                               ? (100.0 * (double)s->max_cycles / (double)budget_cycles) : 0.0;
    printf("  %-12s | n=%8llu | min=%5lu | avg=%5lu (%5.2fus) | win=%5lu | max=%5lu (%5.2fus, %5.1f%%)\n",
           name,
           (unsigned long long)s->count,
           (unsigned long)s->min_cycles,
           (unsigned long)avg_c,
           avg_us,
           (unsigned long)wmax,
           (unsigned long)s->max_cycles,
           max_us,
           pct_max);
}
#endif

void perf_diag_print_uart(void) {
#if !DSPMAX_ENABLE_PERF_DIAG
    printf("\n=== DSPMax RT-01 Performance ===\n");
    printf("  Disabled at build time (DSPMAX_ENABLE_PERF_DIAG=0).\n\n");
    return;
#else
    /* Statischer Snapshot vermeidet ~1 KB Stackbelastung auf Core 0 */
    static perf_diag_state_t snap;
    perf_diag_get_snapshot(&snap);

    printf("  TX stalls during UI dispatch/render = %lu\n", (unsigned long)snap.stalls_ui);
    if (snap.stage_samples) {
        printf("  16x Core0 cycles/input incl. sampling overhead (n=%lu) FIR1..4, gain/phase/deemph, NS+dither+quant",
               (unsigned long)snap.stage_samples);
        for (unsigned i=0; i<6; ++i)
            printf(" %llu", (unsigned long long)(snap.stage_cycles[i] / snap.stage_samples));
        printf("\n");
    }
    const double mhz       = (snap.sys_clk_hz > 0u) ? ((double)snap.sys_clk_hz / 1e6) : 1.0;
    const double budget_us = (double)snap.budget_cycles / mhz;

    printf("\n=== DSPMax RT-01 Real-Time Performance ===\n");
    printf("  Timer    : Core0=%s | Core1=%s | RawReadOverhead=%lu cyc\n",
           timer_src_name(snap.timer_src[0]),
           timer_src_name(snap.timer_src[1]),
           (unsigned long)snap.measured_overhead_cycles);
    printf("  Clock/Cfg: sys=%.3f MHz | Fs=%lu Hz | OSR=%ux (%lu Hz) | Blk=%lu Fr | DAC=%u | Flt=%u\n",
           mhz,
           (unsigned long)snap.sample_rate_hz,
           (unsigned)snap.osr_factor,
           (unsigned long)snap.effective_dac_hz,
           (unsigned long)snap.input_frames,
           (unsigned)snap.dac_mode,
           (unsigned)snap.filter_mode);
    printf("  Budget   : %lu cyc (%.2f us) | Warn(75%%)=%lu cyc | HistStep=%lu cyc\n",
           (unsigned long)snap.budget_cycles,
           budget_us,
           (unsigned long)snap.budget_warn_cycles,
           (unsigned long)snap.budget_step_cycles);

    static const char *const k_names[PERF_M_COUNT] = {
        "IRQ_TOTAL", "BLOCK_FILL", "CORE0_DSP", "CORE1_WAIT",
        "DAC_PACK",  "BAL_ARM", "SOFT_VCXO", "DEM_SPREAD"
    };
    printf("  -- Cycle Statistics (parallel Core 0 & Core 1 NOT summed) --\n");
    for (uint32_t i = 0u; i < PERF_M_COUNT; ++i) {
        print_stat_row(k_names[i], &snap.c0_metrics[i], snap.sys_clk_hz, snap.budget_cycles);
    }
    print_stat_row("CORE1_DSP", &snap.c1_dsp, snap.sys_clk_hz, snap.budget_cycles);

    printf("  -- IRQ_TOTAL Histogram (buckets x %lu cyc) --\n  ",
           (unsigned long)snap.budget_step_cycles);
    for (uint32_t b = 0u; b < PERF_HIST_BUCKETS; ++b) {
        printf("[%lu]=%lu ", (unsigned long)b, (unsigned long)snap.c0_metrics[PERF_M_IRQ_TOTAL].hist[b]);
    }
    printf("\n");

    printf("  -- Deadlines & DMA Progress --\n");
    printf("    Warn>=75%%=%lu | Over>100%%=%lu | BothTXPending=%lu | BufReuse=%lu | BalSkew=%lu (max=%lu w) | Wraps=%lu\n",
           (unsigned long)snap.deadline.budget_warn_75,
           (unsigned long)snap.deadline.budget_over_100,
           (unsigned long)snap.deadline.both_tx_irqs_pending,
           (unsigned long)snap.deadline.buf_reuse_conflict,
           (unsigned long)snap.deadline.bal_dma_skew_cnt,
           (unsigned long)snap.deadline.bal_dma_max_skew,
           (unsigned long)snap.deadline.timer_wrap_events);

    printf("  -- Hardware Errors (Run vs. Expected Reconfig, W1C) --\n");
    printf("    PIO TXSTALL : run=%lu | recfg=%lu   || DMA RD/WR ERR: run=%lu/%lu | recfg=%lu/%lu\n",
           (unsigned long)snap.hw_err.pio_txstall_run,
           (unsigned long)snap.hw_err.pio_txstall_reconfig,
           (unsigned long)snap.hw_err.dma_read_err_run,
           (unsigned long)snap.hw_err.dma_write_err_run,
           (unsigned long)snap.hw_err.dma_read_err_reconfig,
           (unsigned long)snap.hw_err.dma_write_err_reconfig);
    printf("    RX UR/OR(rn): %lu / %lu | BalSync=%lu | Reconfigs=%lu\n",
           (unsigned long)snap.hw_err.rx_fifo_underrun_run,
           (unsigned long)snap.hw_err.rx_ring_overrun_run,
           (unsigned long)snap.hw_err.bal_dma_sync_err,
           (unsigned long)snap.hw_err.reconfig_count);

    printf("  -- Config Slots --\n");
    for (uint32_t i = 0u; i < PERF_MAX_CFG_SLOTS; ++i) {
        const perf_cfg_slot_t *sl = &snap.slots[i];
        if (!sl->valid) {
            continue;
        }
        printf("    #%u: %luHz %ux DAC%u Flt%u | n=%llu | irqMax=%lu c0Max=%lu c1Max=%lu | W75=%lu O100=%lu Conf=%lu Err=%lu\n",
               (unsigned)i,
               (unsigned long)sl->sample_rate_hz,
               (unsigned)sl->osr_factor,
               (unsigned)sl->dac_mode,
               (unsigned)sl->filter_mode,
               (unsigned long long)sl->count,
               (unsigned long)sl->irq_max_cycles,
               (unsigned long)sl->core0_max_cycles,
               (unsigned long)sl->core1_max_cycles,
               (unsigned long)sl->warn_75_cnt,
               (unsigned long)sl->over_100_cnt,
               (unsigned long)sl->dma_conflict_cnt,
               (unsigned long)sl->hw_err_cnt);
    }
    printf("\n");
#endif
}
