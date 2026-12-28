/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_PERF_DIAG_H
#define DSPMAX_PERF_DIAG_H

/* ============================================================================
 * DSPMax RT-01 - Hochaufloesende Echtzeit-Performance-Diagnose (RP2350)
 *
 * - Nutzt primaer ARM Cortex-M33 DWT_CYCCNT auf Core 0 & Core 1, mit automatischem
 *   Rueckfall auf frei laufenden 24-Bit-SysTick (TICKINT=0, CPU-Takt).
 * - Hardware-Timer (`timer_hw->timerawl`) erkennt Counter-Wraparounds und
 *   laengere Zeitueberschreitungen zuverlaessig.
 * - Dynamisches Blockzeitbudget aus `clock_get_hz(clk_sys)`, Sample-Rate, OSR
 *   und Eingangsframes (unterstuetzt 381 MHz ebenso wie 307,2-MHz-Rueckfall).
 * - Komplett SRAM-resident, keine printf/Locks/Floats/Divisionen im DMA-IRQ.
 * - Ueber Build-Option `DSPMAX_ENABLE_PERF_DIAG=0` vollstaendig abschaltbar.
 * ============================================================================ */

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifndef DSPMAX_ENABLE_PERF_DIAG
#define DSPMAX_ENABLE_PERF_DIAG 1
#endif

#ifndef DSPMAX_HOST_TEST
#include "pico.h"
#include "hardware/structs/m33.h"
#else
#ifndef __not_in_flash_func
#define __not_in_flash_func(fn) fn
#endif
#endif

#define PERF_DIAG_MAGIC         0x50455246u /* "PERF" */
#define PERF_DIAG_VERSION       2u
#define PERF_HIST_BUCKETS       8u
#define PERF_MAX_CFG_SLOTS      8u

typedef enum {
    PERF_TIMER_NONE       = 0u,
    PERF_TIMER_DWT_CYCCNT = 1u,
    PERF_TIMER_SYSTICK    = 2u
} perf_timer_src_t;

/* Core-0-Messpunkte (parallel laufende Core-1-Zeit wird getrennt erfasst) */
typedef enum {
    PERF_M_IRQ_TOTAL  = 0,  /* Gesamter C-DMA-TX-IRQ-Handler (exkl. NVIC-Exception-Overhead) */
    PERF_M_BLOCK_FILL = 1,  /* audio_tx_block_fill_inner() */
    PERF_M_CORE0_DSP  = 2,  /* Core 0 Linkskanal FIR + Volume + Quantizer */
    PERF_M_CORE1_WAIT = 3,  /* Core 0 Wartezeit auf Core 1 FIFO-Abschluss */
    PERF_M_DAC_PACK   = 4,  /* pack_osr_block_for_dac() */
    PERF_M_BAL_ARM    = 5,  /* inverse DMA read address */
    PERF_M_SOFT_VCXO  = 6,  /* soft_vcxo_update() */
    PERF_M_DEM_SPREAD = 7,  /* Spread-DEM-Modulation */
    PERF_M_COUNT      = 8
} perf_metric_id_t;

typedef struct {
    uint64_t count;
    uint64_t sum_cycles;
    uint32_t min_cycles;
    uint32_t max_cycles;            /* Maximum seit Init/Reset */
    uint32_t win_max_cycles;        /* Laufendes 250-ms-Fenster-Maximum */
    uint32_t last_win_max_cycles;   /* Abgeschlossenes 250-ms-Fenster-Maximum */
    uint32_t last_cycles;
    uint32_t hist[PERF_HIST_BUCKETS];
} perf_stat_t;

/* Konfigurationsspezifischer Langzeit-Slot (Fs / OSR / DAC / Filter) */
typedef struct {
    bool     valid;
    uint8_t  osr_factor;
    uint8_t  dac_mode;
    uint8_t  filter_mode;
    uint32_t sample_rate_hz;
    uint32_t budget_cycles;
    uint64_t count;
    uint32_t irq_max_cycles;
    uint32_t block_max_cycles;
    uint32_t core0_max_cycles;
    uint32_t core1_max_cycles;
    uint32_t warn_75_cnt;
    uint32_t over_100_cnt;
    uint32_t dma_conflict_cnt;
    uint32_t hw_err_cnt;
} perf_cfg_slot_t;

typedef struct {
    uint32_t pio_txstall_run;
    uint32_t pio_txstall_reconfig;
    uint32_t dma_read_err_run;
    uint32_t dma_read_err_reconfig;
    uint32_t dma_write_err_run;
    uint32_t dma_write_err_reconfig;
    uint32_t rx_fifo_underrun_run;
    uint32_t rx_ring_overrun_run;
    uint32_t bal_dma_sync_err;
    uint32_t reconfig_count;
} perf_hw_errors_t;

typedef struct {
    uint32_t both_tx_irqs_pending;  /* Ch0 und Ch1 gleichzeitig aktiv im IRQ */
    uint32_t buf_reuse_conflict;    /* Pufferkanal bei Befuellung noch/wieder aktiv */
    uint32_t dma_conflict_total;
    uint32_t bal_dma_skew_cnt;      /* Abweichung zwischen TX+ und TX- Balanced-Kanal */
    uint32_t bal_dma_max_skew;      /* Maximale Transfer-Count-Differenz (Worte) */
    uint32_t budget_warn_75;        /* >= 75 % des dynamischen Blockbudgets */
    uint32_t budget_over_100;       /* > 100 % des rechnerischen Blockbudgets */
    uint32_t timer_wrap_events;     /* Ueberlauf/Fallback via Hardware-us-Timer erkannt */
} perf_deadline_t;

typedef struct {
    uint32_t         magic;
    uint16_t         version;
    uint8_t          enabled;
    uint8_t          in_reconfig;
    uint8_t          grace_blocks;
    uint8_t          active_slot;
    uint8_t          osr_factor;
    uint8_t          dac_mode;
    uint8_t          filter_mode;
    uint8_t          timer_src[2];          /* perf_timer_src_t je Core 0 / Core 1 */
    uint32_t         sys_clk_hz;
    uint32_t         ticks_per_us;
    uint32_t         wrap_thresh_us;        /* Ab hier ersetzt timerawl-Delta einen Wrap */
    uint32_t         sample_rate_hz;
    uint32_t         input_frames;
    uint32_t         effective_dac_hz;
    uint32_t         budget_cycles;
    uint32_t         budget_warn_cycles;    /* 75 % Schwelle */
    uint32_t         budget_step_cycles;    /* budget_cycles / 8 fuer Histogramm */
    uint32_t         measured_overhead_cycles;
    perf_stat_t      c0_metrics[PERF_M_COUNT];
    perf_stat_t      c1_dsp;                /* Getrennt auf Core 1 geschrieben */
    perf_deadline_t  deadline;
    perf_hw_errors_t hw_err;
    perf_cfg_slot_t  slots[PERF_MAX_CFG_SLOTS];
    uint64_t stage_cycles[6];
    uint32_t stage_samples;
    uint32_t stalls_ui;
    volatile bool in_ui;
} perf_diag_state_t;

extern perf_diag_state_t g_perf_diag;

void perf_diag_init(void);
void perf_diag_init_core(uint32_t core_id);
void perf_diag_reset(void);
void perf_diag_configure(uint32_t sys_clk_hz,
                         uint32_t sample_rate_hz,
                         uint8_t  osr_factor,
                         uint8_t  dac_mode,
                         uint8_t  filter_mode,
                         uint32_t input_frames);
void perf_diag_roll_window(void);
void perf_diag_get_snapshot(perf_diag_state_t *out_snap);
void perf_diag_print_uart(void);

/* Pure Zyklen-Differenz inkl. DWT-32-Bit- bzw. SysTick-24-Bit-Wraparound */
static inline uint32_t __not_in_flash_func(perf_diag_delta_cycles)(uint8_t timer_src,
                                                                   uint32_t t0,
                                                                   uint32_t t1) {
    if (timer_src == (uint8_t)PERF_TIMER_DWT_CYCCNT) {
        return (uint32_t)(t1 - t0);
    }
    if (timer_src == (uint8_t)PERF_TIMER_SYSTICK) {
        /* 24-Bit Abwaertszaehler */
        return (uint32_t)((t0 - t1) & 0x00FFFFFFu);
    }
    return 0u;
}

/* Rekonstruiert echte Zyklen auch bei laengeren Unterbrechungen / Multi-Wraps ueber us-Timer */
static inline uint32_t __not_in_flash_func(perf_diag_guard_cycles)(uint8_t timer_src,
                                                                   uint32_t t0,
                                                                   uint32_t t1,
                                                                   uint32_t us_delta) {
    if (us_delta > g_perf_diag.wrap_thresh_us && g_perf_diag.ticks_per_us > 0u) {
        g_perf_diag.deadline.timer_wrap_events++;
        const uint64_t est = (uint64_t)us_delta * (uint64_t)g_perf_diag.ticks_per_us;
        return (est > UINT32_MAX) ? UINT32_MAX : (uint32_t)est;
    }
    return perf_diag_delta_cycles(timer_src, t0, t1);
}

static inline void __not_in_flash_func(perf_diag_stat_record)(perf_stat_t *s,
                                                              uint32_t cycles,
                                                              uint32_t hist_step) {
    s->last_cycles = cycles;
    if (s->count == 0ULL || cycles < s->min_cycles) {
        s->min_cycles = cycles;
    }
    if (cycles > s->max_cycles) {
        s->max_cycles = cycles;
    }
    if (cycles > s->win_max_cycles) {
        s->win_max_cycles = cycles;
    }
    s->count++;
    s->sum_cycles += (uint64_t)cycles;

    if (hist_step > 0u) {
        uint32_t bucket = 0u;
        uint32_t edge   = hist_step;
        while (bucket < (PERF_HIST_BUCKETS - 1u) && cycles >= edge) {
            bucket++;
            edge += hist_step;
        }
        s->hist[bucket]++;
    } else {
        s->hist[0]++;
    }
}

#if DSPMAX_ENABLE_PERF_DIAG

#ifndef DSPMAX_HOST_TEST
static inline uint32_t __not_in_flash_func(perf_diag_now_core)(uint32_t core_id) {
    const uint8_t src = g_perf_diag.timer_src[core_id & 1u];
    if (src == (uint8_t)PERF_TIMER_DWT_CYCCNT) {
        return m33_hw->dwt_cyccnt;
    }
    if (src == (uint8_t)PERF_TIMER_SYSTICK) {
        return m33_hw->syst_cvr & 0x00FFFFFFu;
    }
    return 0u;
}
#define perf_diag_now_c0() perf_diag_now_core(0u)
#define perf_diag_now_c1() perf_diag_now_core(1u)
#else
static inline uint32_t perf_diag_now_c0(void) { return 0u; }
static inline uint32_t perf_diag_now_c1(void) { return 0u; }
#endif

static inline void __not_in_flash_func(perf_diag_record_c0)(perf_metric_id_t id, uint32_t cycles) {
    perf_diag_stat_record(&g_perf_diag.c0_metrics[(uint32_t)id],
                          cycles,
                          g_perf_diag.budget_step_cycles);
    if (g_perf_diag.active_slot < PERF_MAX_CFG_SLOTS) {
        perf_cfg_slot_t *slot = &g_perf_diag.slots[g_perf_diag.active_slot];
        if (id == PERF_M_IRQ_TOTAL && cycles > slot->irq_max_cycles) {
            slot->irq_max_cycles = cycles;
        } else if (id == PERF_M_BLOCK_FILL && cycles > slot->block_max_cycles) {
            slot->block_max_cycles = cycles;
        } else if (id == PERF_M_CORE0_DSP && cycles > slot->core0_max_cycles) {
            slot->core0_max_cycles = cycles;
        }
    }
}

static inline void __not_in_flash_func(perf_diag_record_c1)(uint32_t cycles) {
    perf_diag_stat_record(&g_perf_diag.c1_dsp, cycles, g_perf_diag.budget_step_cycles);
    if (g_perf_diag.active_slot < PERF_MAX_CFG_SLOTS) {
        perf_cfg_slot_t *slot = &g_perf_diag.slots[g_perf_diag.active_slot];
        if (cycles > slot->core1_max_cycles) {
            slot->core1_max_cycles = cycles;
        }
    }
}

static inline void __not_in_flash_func(perf_diag_check_deadline)(uint32_t irq_cycles) {
    const uint32_t budget = g_perf_diag.budget_cycles;
    if (budget == 0u) {
        return;
    }
    if (irq_cycles > budget) {
        g_perf_diag.deadline.budget_over_100++;
        if (g_perf_diag.active_slot < PERF_MAX_CFG_SLOTS) {
            g_perf_diag.slots[g_perf_diag.active_slot].over_100_cnt++;
        }
    } else if (irq_cycles >= g_perf_diag.budget_warn_cycles) {
        g_perf_diag.deadline.budget_warn_75++;
        if (g_perf_diag.active_slot < PERF_MAX_CFG_SLOTS) {
            g_perf_diag.slots[g_perf_diag.active_slot].warn_75_cnt++;
        }
    }
}

static inline void __not_in_flash_func(perf_diag_set_reconfig)(bool active) {
    if (active) {
        g_perf_diag.in_reconfig = 1u;
        g_perf_diag.hw_err.reconfig_count++;
    } else {
        g_perf_diag.in_reconfig  = 0u;
        g_perf_diag.grace_blocks = 2u;
    }
}

static inline bool __not_in_flash_func(perf_diag_is_reconfig_window)(void) {
    return (g_perf_diag.in_reconfig != 0u) || (g_perf_diag.grace_blocks > 0u);
}

static inline void __not_in_flash_func(perf_diag_tick_grace)(void) {
    if (g_perf_diag.grace_blocks > 0u) {
        g_perf_diag.grace_blocks--;
    }
}

static inline void __not_in_flash_func(perf_diag_record_dma_conflict)(bool both_pending,
                                                                       bool buf_reuse) {
    if (both_pending) {
        g_perf_diag.deadline.both_tx_irqs_pending++;
    }
    if (buf_reuse) {
        g_perf_diag.deadline.buf_reuse_conflict++;
    }
    if (both_pending || buf_reuse) {
        g_perf_diag.deadline.dma_conflict_total++;
        if (g_perf_diag.active_slot < PERF_MAX_CFG_SLOTS) {
            g_perf_diag.slots[g_perf_diag.active_slot].dma_conflict_cnt++;
        }
    }
}

static inline void __not_in_flash_func(perf_diag_record_bal_skew)(uint32_t skew_words) {
    if (skew_words > g_perf_diag.deadline.bal_dma_max_skew) {
        g_perf_diag.deadline.bal_dma_max_skew = skew_words;
    }
    if (skew_words > 2u) {
        g_perf_diag.deadline.bal_dma_skew_cnt++;
        g_perf_diag.hw_err.bal_dma_sync_err++;
    }
}

static inline void __not_in_flash_func(perf_diag_record_pio_txstall)(void) {
    if (perf_diag_is_reconfig_window()) {
        g_perf_diag.hw_err.pio_txstall_reconfig++;
    } else {
        g_perf_diag.hw_err.pio_txstall_run++;
        if (g_perf_diag.in_ui) g_perf_diag.stalls_ui++;
        if (g_perf_diag.active_slot < PERF_MAX_CFG_SLOTS) {
            g_perf_diag.slots[g_perf_diag.active_slot].hw_err_cnt++;
        }
    }
}

static inline void __not_in_flash_func(perf_diag_record_dma_err)(bool read_err, bool write_err) {
    const bool rec = perf_diag_is_reconfig_window();
    if (read_err) {
        if (rec) g_perf_diag.hw_err.dma_read_err_reconfig++;
        else     g_perf_diag.hw_err.dma_read_err_run++;
    }
    if (write_err) {
        if (rec) g_perf_diag.hw_err.dma_write_err_reconfig++;
        else     g_perf_diag.hw_err.dma_write_err_run++;
    }
    if (!rec && (read_err || write_err) && g_perf_diag.active_slot < PERF_MAX_CFG_SLOTS) {
        g_perf_diag.slots[g_perf_diag.active_slot].hw_err_cnt++;
    }
}

static inline void __not_in_flash_func(perf_diag_record_rx_fifo_err)(bool is_overrun) {
    if (!perf_diag_is_reconfig_window()) {
        if (is_overrun) {
            g_perf_diag.hw_err.rx_ring_overrun_run++;
        } else {
            g_perf_diag.hw_err.rx_fifo_underrun_run++;
        }
    }
}

static inline void __not_in_flash_func(perf_diag_slot_count_inc)(void) {
    if (g_perf_diag.active_slot < PERF_MAX_CFG_SLOTS) {
        g_perf_diag.slots[g_perf_diag.active_slot].count++;
    }
}

#else /* DSPMAX_ENABLE_PERF_DIAG == 0 -> null-overhead compile-time stubs */

static inline uint32_t perf_diag_now_c0(void) { return 0u; }
static inline uint32_t perf_diag_now_c1(void) { return 0u; }
static inline void perf_diag_record_c0(perf_metric_id_t id, uint32_t cycles) { (void)id; (void)cycles; }
static inline void perf_diag_record_c1(uint32_t cycles) { (void)cycles; }
static inline void perf_diag_check_deadline(uint32_t irq_cycles) { (void)irq_cycles; }
static inline void perf_diag_set_reconfig(bool active) { (void)active; }
static inline void perf_diag_tick_grace(void) {}
static inline void perf_diag_record_dma_conflict(bool both_pending, bool buf_reuse) { (void)both_pending; (void)buf_reuse; }
static inline void perf_diag_record_bal_skew(uint32_t skew_words) { (void)skew_words; }
static inline void perf_diag_record_pio_txstall(void) {}
static inline void perf_diag_record_dma_err(bool read_err, bool write_err) { (void)read_err; (void)write_err; }
static inline void perf_diag_record_rx_fifo_err(bool is_overrun) { (void)is_overrun; }
static inline void perf_diag_slot_count_inc(void) {}

#endif /* DSPMAX_ENABLE_PERF_DIAG */

#endif /* DSPMAX_PERF_DIAG_H */
