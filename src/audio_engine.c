/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax - Audio-Engine (PIO0 RX/MCLK, PIO1 DAC-TX, PIO2 DEM/LRCLK/SPDIF, Dual-Core FIR)
 *
 * Unterstuetzt alle 9 DAC-Formate, 6 Abtastraten (44,1 / 48 / 88,2 / 96 /
 * 176,4 / 192 kHz), Dual-TCXO (22,5792 / 24,5760 MHz), deterministische
 * PIO0-PIO2-Synchronisation sowie adaptives 1x/2x/4x/8x Oversampling auf
 * 352,8 / 384 kHz bei < 4 ms Ende-zu-Ende-Latenz:
 *   - 8x OSR (44,1/48 kHz):   4 Input-Frames -> 32 OSR-Samples / DMA-Block
 *   - 4x OSR (88,2/96 kHz):   4 Input-Frames -> 16 OSR-Samples / DMA-Block
 *   - 2x OSR (176,4/192 kHz): 4 Input-Frames ->  8 OSR-Samples / DMA-Block
 *   - 1x OSR (NOS):           8 Input-Frames ->  8 OSR-Samples / DMA-Block
 * ============================================================================ */

#include "audio_engine.h"
#include "audio_plan.h"
#if DSPMAX_CLOCK_MHZ == 512 && DSPMAX_ENABLE_PERF_DIAG
#include "lab_pattern.h"
lab_check_t lab_check;
#endif
#include "dac_format.h"
#include "filter_profiles.h"
#include <string.h>
#include <math.h>
#include <limits.h>
#include "pico.h"
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "pico/time.h"
#include "hardware/pio.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"
#include "hardware/timer.h"

#include "audio_dma.h"
#include "york_sync.h"
#include "dac_pack.h"
#include "rt02.h"
#include "soft_vcxo.h"
#include "fir_filter.h"
#include "tcxo_ctrl.h"
#include "event_log.h"
#include "perf_diag.h"
#include "spdif_rx.h"
#include "pio_resources.h"
#ifdef DSPMAX_SSD1322
#include "spectrum.h"
#endif

#include "i2s_slave_in.pio.h"
#include "mclk_out.pio.h"
#include "dac_out_burrbrown.pio.h"
#include "dac_out_york.pio.h"
#include "bclk_frame.pio.h"
#include "dac_out_slow.pio.h"
#include "dac_out_burst.pio.h"
#include "dac_out_i2s_stereo.pio.h"
#include "dac_out_i2s_bal.pio.h"
#include "dac_out_tda_sim.pio.h"
#include "dac_out_tda_sim_bal_n.pio.h"
#include "dac_out_tda1541_staggered.pio.h"
#include "dem_clk_out.pio.h"
#include "lrclk_measure.pio.h"

/* ============================================================================
 * Modul-interner Zustand
 * ============================================================================ */
static dspmax_runtime_config_t g_cfg;
static ext_mclk_sync_t g_ext_mclk;

static unsigned g_osr_target;
static dspmax_runtime_config_t g_saved_i2s;
static unsigned g_saved_target;
static bool g_resume_i2s;
static dspmax_input_source_t g_before_generator = DSPMAX_INPUT_I2S_SLAVE;
static dspmax_clk_source_t g_preferred_sync;

static bool word_sync_selected(void) {
    return word_sync_source(g_cfg.clk_source);
}
static uint8_t                 g_user_dither_pref = DSPMAX_DITHER_HP_TPDF; /* Merkt sich Nutzer-Wunsch vor 2nd-Order-Override */

/* Explizite Multicore-Blockuebergabe (Core 0 -> Core 1, atomic release/acquire + SEV) */
typedef struct {
    dspmax_runtime_config_t cfg;
    uint32_t                input_frames;
    int32_t                 target_gain_q31;
    int32_t                 gain_alpha_q31;
} core1_block_job_t;

/* rt02_publish/rt02_pending transfer exclusive ownership of the snapshot. */
static core1_block_job_t g_block_job;
static atomic_bool g_core1_ready;
static rt02_job_t g_right_job;
static uint32_t g_wait_budget_us;
static unsigned g_overload_score, g_overload_us;
static volatile uint32_t g_core1_timeouts;
static volatile bool g_reset_right;
static volatile bool g_reset_right_hdcd;
static volatile bool g_reset_input;
#if DSPMAX_ENABLE_PERF_DIAG
static uint32_t g_right_cycles;
#endif
static uint32_t                   g_block_input_frames = 4u;
static uint32_t                   g_block_osr_samples  = 32u;
static int32_t                    g_gain_alpha_q31     = 1;

static volatile bool     g_muted     = false;
static volatile bool     g_rx_locked = false;
static volatile uint32_t g_underruns = 0u;
static volatile uint32_t g_overruns  = 0u;
static uint32_t g_drift_trips;

/* Leichtgewichtige DSP-CPU-Lastmessung (1-us-Hardwaretimer, 250-ms-Fenster) */
static volatile uint32_t g_dsp_busy_us_acc   = 0u;
static volatile uint8_t  g_cpu_load_pct      = 0u;
static uint32_t          g_load_win_start_us = 0u;

/* Echtzeit-Spitzenpegel (L/R, 32-Bit-Betrag bis 2^31 = 0 dBFS) fuer Input & DAC-Output */
static volatile uint32_t g_peak_left_u31     = 0u;
static volatile uint32_t g_peak_right_u31    = 0u;
static volatile uint32_t g_out_peak_left_u31 = 0u;
static volatile uint32_t g_out_peak_right_u31= 0u;

/* Hardware-Mute-Relais-Supervisor (laeuft in main() ueber audio_engine_poll_supervisor) */
#define RELAY_RELEASE_DELAY_MS  300u    /* Signal muss so lange stabil sein vor Relais-Freigabe */
static volatile bool     g_flash_busy     = false;
static volatile bool     g_relay_on       = false;
static volatile bool     g_sig_ok_prev    = false;
static bool              g_auto_muted     = false;
static absolute_time_t   g_sig_ok_since;
static uint32_t          g_sup_underruns  = 0u;
static uint32_t          g_sup_overruns   = 0u;
static bool              g_sup_locked     = false;
static uint32_t          g_sup_fs_seen    = 0u;

/* Relais sofort oeffnen (vor jeder Rekonfiguration / bei Mute / Flash-Zugriff) */
static void __not_in_flash_func(relay_drop)(void) {
    gpio_put(DSPMAX_MUTE_RELAY_PIN, false);
    g_relay_on    = false;
    g_sig_ok_prev = false;
}

/* Q0.31 Psychoakustik-Lautstaerke-LUT (berechnet aus 64-Bit double C-inf Kurve)
 * sowie hard-wired -4,0 dB Intersample-Over-Headroom bei aktivem 4x/8x Oversampling */
typedef struct {
    int32_t gain[DSPMAX_VOL_STEPS_MAX + 1u];
    float db[DSPMAX_VOL_STEPS_MAX + 1u];
} volume_table_t;

// Immutable once TX starts. The block's configuration selects both tables.
_Alignas(8) static volume_table_t g_volume[DSPMAX_VOL_CURVE_LIN + 1u];
static int32_t g_iso_headroom_q31 = INT32_MAX;

static inline bool __not_in_flash_func(is_iso_headroom_active)(const dspmax_runtime_config_t *cfg) {
    return (cfg->osr_factor > DSPMAX_OSR_1X) && (cfg->filter_mode != DSPMAX_FILTER_NOS);
}

static void init_volume_table(dspmax_vol_curve_t curve) {
    volume_table_t *table = &g_volume[curve];
    table->gain[0] = 0;
    table->db[0]  = -120.0f;
    for (uint32_t s = 1u; s < DSPMAX_VOL_STEPS_MAX; ++s) {
        const double u   = (double)s / (double)DSPMAX_VOL_STEPS_MAX;
        const double inv = 1.0 - u;
        double       db  = 0.0;
        double       lin = 1.0;

        if (curve == DSPMAX_VOL_CURVE_LOG) {
            db  = (double)DSPMAX_VOL_MIN_DB * inv;
            lin = pow(10.0, db / 20.0);
        } else if (curve == DSPMAX_VOL_CURVE_LIN) {
            db  = 20.0 * log10(u);
            lin = u;
        } else {
            /* Perceptual psychoacoustic C-inf curve */
            db  = -60.0 * pow(inv, 1.45) - 18.0 * pow(inv, 6.0);
            lin = pow(10.0, db / 20.0);
        }
        table->db[s]  = (float)db;
        table->gain[s] = (int32_t)(lin * 2147483647.0);
    }
    table->db[DSPMAX_VOL_STEPS_MAX]  = 0.0f;
    table->gain[DSPMAX_VOL_STEPS_MAX] = INT32_MAX;
}

/* Recomputes the one-pole Q0.31 gain smoother coefficient outside DMA_IRQ_0 */
static void rebuild_gain_alpha(uint32_t osr_fs_hz, uint8_t ramp_ms) {
    const double osr_fs_d = (double)osr_fs_hz;
    const double tau_s    = (double)((ramp_ms > 0u) ? ramp_ms : DSPMAX_VOL_RAMP_DEFAULT_MS) * 0.001;
    const double a        = (osr_fs_d > 1.0 && tau_s > 0.0) ? (1.0 / (tau_s * osr_fs_d)) : 1.0;
    int32_t      qa;
    if (a >= 1.0) {
        qa = INT32_MAX;
    } else {
        qa = (int32_t)(a * 2147483647.0);
        if (qa < 1) {
            qa = 1;
        }
    }
    const uint32_t save = save_and_disable_interrupts();
    g_gain_alpha_q31 = qa;
    restore_interrupts(save);
}

_Alignas(8) static audio_dma_t            g_audio_dma;
_Alignas(8) static uint32_t               g_silence[AUDIO_DMA_TX_MAX_WORDS];
static soft_vcxo_t                        g_vcxo;
static siggen_t                           g_siggen;
_Alignas(8) static dspmax_channel_state_t g_ch_left;
_Alignas(8) static dspmax_channel_state_t g_ch_right;

_Alignas(8) static int32_t g_in_right_blk[DSPMAX_MAX_INPUT_FRAMES];
_Alignas(8) static int32_t g_out_left_blk[DSPMAX_MAX_OSR_SAMPLES];
_Alignas(8) static int32_t g_out_right_blk[DSPMAX_MAX_OSR_SAMPLES];

/* PIO0: I2S-Slave RX (SM0) + MCLK-Fallback (SM1) + S/PDIF RX (SM2) | PIO1: DAC-TX */
static PIO  g_rx_pio       = DSPMAX_RX_PIO;
static const uint g_sm_i2s_in = SM_I2S;
static const uint g_sm_mclk = SM_MCLK;
static uint g_mclk_prog_off = 0u;
static bool g_hw_mclk_active = false;

/* 256-Sample Stereo-Ringpuffer fuer Input- und DAC-Output-FFT (0 % FPU im IRQ) */
static int16_t           g_fft_ring_l[256];
static int16_t           g_fft_ring_r[256];
static volatile uint32_t g_fft_wr_idx     = 0u;
static int16_t           g_out_fft_ring_l[256];
static int16_t           g_out_fft_ring_r[256];
static volatile uint32_t g_out_fft_wr_idx = 0u;

/* Bauer/Meier Kopfhoerer-Crossfeed Tiefpass-Zustand (Input-Rate, Integer) */
static int32_t           g_xfeed_lp_l = 0;
static int32_t           g_xfeed_lp_r = 0;

/* Balance-Daempfungs-LUT in Q0.31: 0.0, -0.5, -1.0, -1.5, -2.0, -2.5, -3.0 dB */
static const int32_t k_bal_atten_q31[7] = {
    2147483647, /*  0.0 dB */
    2027354944, /* -0.5 dB */
    1913946354, /* -1.0 dB */
    1806880814, /* -1.5 dB */
    1705804637, /* -2.0 dB */
    1610382480, /* -2.5 dB */
    1520303216  /* -3.0 dB */
};

static PIO  g_dac_pio      = DSPMAX_DAC_PIO;
static const uint g_sm_dac = SM_DAC;
static const uint g_sm_dac_inv  = SM_INVERSE;
static const uint g_sm_ext_mclk = SM_EXT_MCLK;
static const pio_program_t *g_dac_prog      = NULL;
static uint g_dac_prog_off  = 0u;
static const pio_program_t *g_dac_inv_prog  = NULL;
static uint g_dac_inv_off   = 0u;
static const pio_program_t *g_ext_mclk_prog = NULL;
static uint g_ext_mclk_off  = 0u;

/* PIO1 SM3: Dual DEM (GP8/9), PIO2: LRCLK-Samplerate-Detektor (SM1 auf GPIO 12) */
static PIO  g_aux_pio        = DSPMAX_AUX_PIO;
static const uint g_sm_dem = SM_DEM;
static const uint g_sm_lrclk_meas = SM_LRCLK;
static uint g_dem_prog_off   = 0u;
static bool g_dem_loaded;
static uint off_i2s_in, off_lrclk;

/* Nicht-zeitkritischer Auto-Fs-Detektor (laeuft in main() ueber audio_engine_poll_control) */
static uint32_t        g_detected_fs_hz     = 0u;
static uint32_t        g_pending_fs_hz      = 0u;
static uint8_t         g_pending_fs_streak  = 0u;
static uint8_t         g_no_lrclk_polls     = 0u;
static absolute_time_t g_next_ctrl_poll;
static dspmax_clk_family_t g_active_clk_family = DSPMAX_CLK_FAMILY_44K;

/* High-End Spread-DEM (glattes 1-Hz Dreieck, Hard-Cap <= 384 kHz) */
#define DEM_MAX_HZ            384000.0f
#define DEM_SPREAD_MOD_HZ     1.0f
static float g_dem_base_hz      = 0.0f;
static float g_dem_inv_fs       = 0.0f;
static float g_dem_spread_phase = 0.0f;
static float g_dem_residual;

// Three DEM periods span 192 * Fs / Fdem incoming BCLK cycles.
// Distribute the remainder evenly. Spread changes counts, never the PIO clock.
static uint32_t __not_in_flash_func(dem_pattern)(uint32_t fs, float hz) {
    float exact = (192.0f * (float)fs) / hz + g_dem_residual;
    unsigned total = (unsigned)exact;
    g_dem_residual = exact - (float)total;
    uint32_t word = 0;
    unsigned prev = 0;
    for (unsigned i = 1; i <= 6; ++i) {
        unsigned end = (i * total + 3u) / 6u;
        word |= (end - prev - 1u) << (5u * (i - 1u));
        prev = end;
    }
    return word;
}

static uint32_t g_vcxo_frame_acc = 0u;

/* ============================================================================
 * Format- & OSR-Metadaten fuer alle 17 DAC-Modi
 * ============================================================================ */
static bool dac_mode_uses_inverse_pins(dspmax_dac_mode_t mode) {
    return (mode == DSPMAX_DAC_BURRBROWN_24_BAL ||
            mode == DSPMAX_DAC_BURRBROWN_20_BAL ||
            mode == DSPMAX_DAC_BURRBROWN_18_BAL ||
            mode == DSPMAX_DAC_BURRBROWN_16_BAL ||
            mode == DSPMAX_DAC_TDA1541_SIM_BAL  ||
            mode == DSPMAX_DAC_TDA1540_BAL);
}

static bool dac_mode_uses_inv_sm(dspmax_dac_mode_t mode) {
    return dac_mode_uses_inverse_pins(mode) && !dac_common_burst(&g_cfg);
}

static uint8_t dac_mode_default_bits(dspmax_dac_mode_t mode) {
    switch (mode) {
        case DSPMAX_DAC_I2S_16:
        case DSPMAX_DAC_I2S_16_BAL:      return 16u;
        case DSPMAX_DAC_I2S_32:
        case DSPMAX_DAC_I2S_32_BAL:      return 24u;
        case DSPMAX_DAC_BURRBROWN_24:
        case DSPMAX_DAC_BURRBROWN_24_BAL:return 24u;
        case DSPMAX_DAC_BURRBROWN_20:
        case DSPMAX_DAC_BURRBROWN_20_BAL:return 20u;
        case DSPMAX_DAC_BURRBROWN_18:
        case DSPMAX_DAC_BURRBROWN_18_BAL:return 18u;
        case DSPMAX_DAC_BURRBROWN_16:
        case DSPMAX_DAC_BURRBROWN_16_BAL:return 16u;
        case DSPMAX_DAC_TDA1541_SIM:
        case DSPMAX_DAC_TDA1541_SIM_BAL:
        case DSPMAX_DAC_TDA1541_STAG:    return 16u;
        case DSPMAX_DAC_TDA1540:
        case DSPMAX_DAC_TDA1540_BAL:     return 14u;
        default:                         return 24u;
    }
}

static bool is_valid_sample_rate(uint32_t fs_hz) {
    return (fs_hz == 44100u  || fs_hz == 48000u  ||
            fs_hz == 88200u  || fs_hz == 96000u  ||
            fs_hz == 176400u || fs_hz == 192000u);
}

uint8_t audio_engine_max_bits_for(dspmax_dac_mode_t mode) {
    return dac_mode_default_bits(mode);
}

static bool dac_mode_supports_16x(dspmax_dac_mode_t mode) {
    /* PCM1704 (24b), PCM1702/AD1862 (20b), PCM58 (18b), PCM56/61 (16b) inkl. BAL:
     * BCK <= 18,432 MHz bei 705,6 / 768 kHz (16x @ 44.1/48k, 8x @ 88.2/96k, 4x @ 176.4/192k). */
    return (mode == DSPMAX_DAC_BURRBROWN_24     ||
            mode == DSPMAX_DAC_BURRBROWN_24_BAL ||
            mode == DSPMAX_DAC_BURRBROWN_20     ||
            mode == DSPMAX_DAC_BURRBROWN_20_BAL ||
            mode == DSPMAX_DAC_BURRBROWN_18     ||
            mode == DSPMAX_DAC_BURRBROWN_18_BAL ||
            mode == DSPMAX_DAC_BURRBROWN_16     ||
            mode == DSPMAX_DAC_BURRBROWN_16_BAL);
}

uint8_t audio_engine_max_osr_for(dspmax_dac_mode_t mode, uint32_t fs_hz) {
    unsigned ceiling = dac_mode_supports_16x(mode) ? 16u : 8u;
    if (fs_hz > 48000u) ceiling >>= 1;
    if (fs_hz > 96000u) ceiling >>= 1;
    if (mode == g_cfg.dac_mode && tda1541a_can_experiment(&g_cfg)) return ceiling;
    return dac_limit_osr(mode == g_cfg.dac_mode ? g_cfg.dac_profile : DP_MANUAL,
                         fs_hz, ceiling);
}

/* A new profile or clock source must not silently enable experimental LE.
 * Preserve the user's explicit choice across Auto-Fs and wiring changes. */
static uint8_t automatic_osr_limit(bool keep_experiment) {
    const uint8_t max = audio_engine_max_osr_for(g_cfg.dac_mode, g_cfg.sample_rate_hz);
    return keep_experiment ? max : dac_limit_osr(g_cfg.dac_profile, g_cfg.sample_rate_hz, max);
}

static audio_plan_t g_plan;

static uint32_t dac_mode_cycles_per_sample(dspmax_dac_mode_t mode) {
    switch (mode) {
        case DSPMAX_DAC_I2S_16:
        case DSPMAX_DAC_I2S_16_BAL:      return dac_out_i2s_cycles_per_sample(16u);
        case DSPMAX_DAC_I2S_32:
        case DSPMAX_DAC_I2S_32_BAL:      return dac_out_i2s_cycles_per_sample(32u);
        case DSPMAX_DAC_BURRBROWN_24:
        case DSPMAX_DAC_BURRBROWN_24_BAL:
        case DSPMAX_DAC_BURRBROWN_20:
        case DSPMAX_DAC_BURRBROWN_20_BAL:
        case DSPMAX_DAC_BURRBROWN_18:
        case DSPMAX_DAC_BURRBROWN_18_BAL:
        case DSPMAX_DAC_BURRBROWN_16:
        case DSPMAX_DAC_BURRBROWN_16_BAL:
            return dac_bb_cycles(dac_mode_default_bits(mode), g_cfg.dac_profile, g_cfg.dac_bck);
        case DSPMAX_DAC_TDA1541_SIM:
        case DSPMAX_DAC_TDA1541_SIM_BAL: return dac_out_tda_sim_cycles_per_sample(16u);
        case DSPMAX_DAC_TDA1541_STAG:    return DAC_OUT_TDA1541_STAGGERED_CYCLES_PER_SAMPLE;
        case DSPMAX_DAC_TDA1540:
        case DSPMAX_DAC_TDA1540_BAL:     return dac_out_tda_sim_cycles_per_sample(14u);
        default:                         return dac_bb_cycles(24, DP_MANUAL, BCK_AUTO);
    }
}

/* ============================================================================
 * Core-1-Worker (im RAM): Rechnet Rechts-Block parallel zu Core 0
 * ============================================================================ */
static void __not_in_flash_func(core1_right_channel_worker)(void) {
    perf_diag_init_core(1u);
    atomic_store_explicit(&g_core1_ready, true, memory_order_release);
    while (true) {
        while (!rt02_pending(&g_right_job)) {
            __wfe();
        }

        const dspmax_runtime_config_t *local_cfg = &g_block_job.cfg;

        const uint32_t frames     = g_block_job.input_frames;
        const uint32_t osr        = (uint32_t)local_cfg->osr_factor;
        const int32_t  tgain_q31  = g_block_job.target_gain_q31;
        const int32_t  galpha_q31 = g_block_job.gain_alpha_q31;

#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_c1_0 = perf_diag_now_c1();
#endif
        if (osr == 4 && local_cfg->sample_rate_hz >= 176400u && local_cfg->filter_mode != DSPMAX_FILTER_NOS) {
            dspmax_process_hr4(&g_ch_right, g_in_right_blk, frames, local_cfg,
                               tgain_q31, galpha_q31, g_out_right_blk);
        } else for (uint32_t f = 0; f < frames; ++f) {
            dspmax_process_sample(&g_ch_right,
                                  g_in_right_blk[f],
                                  local_cfg,
                                  tgain_q31,
                                  galpha_q31,
                                  &g_out_right_blk[f * osr]);
        }
#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_c1_1 = perf_diag_now_c1();
        g_right_cycles = perf_diag_delta_cycles(g_perf_diag.timer_src[1], t_c1_0, t_c1_1);
#endif
        rt02_publish(&g_right_job, false);
    }
}

/* ============================================================================
 * DMA_IRQ_0-Callback (im RAM): Fuellt den freien TX-Block
 * ============================================================================ */
static inline uint32_t __not_in_flash_func(block_now_us)(void) {
    return timer_hw->timerawl;
}

#if DSPMAX_ENABLE_PERF_DIAG
static uint32_t __not_in_flash_func(stage_stamp)(void) {
    return perf_diag_now_c0();
}
#endif

static void __not_in_flash_func(audio_tx_block_fill_inner)(uint32_t *block, uint32_t block_words, uint32_t start_us) {
    const dspmax_runtime_config_t block_cfg = g_cfg;
    if (word_sync_source(block_cfg.clk_source) && (!g_ext_mclk.ready || g_ext_mclk.drift)) {
        dac_copy_silence(block, g_silence, block_words);
        return;
    }
    const uint32_t osr    = (uint32_t)block_cfg.osr_factor;
    const uint32_t frames = g_block_input_frames;
    const uint32_t osr_n  = g_block_osr_samples;
    const bool use_siggen = (block_cfg.input_source == DSPMAX_INPUT_SIGGEN) &&
                            (g_siggen.cfg.wave != SIGGEN_WAVE_OFF);
    const bool use_spdif  = (block_cfg.input_source == DSPMAX_INPUT_SPDIF);

    if (!use_siggen && !use_spdif) {
        /* An inactive generator or reserved input must never leak I2S data. */
        if (block_cfg.input_source != DSPMAX_INPUT_I2S_SLAVE) {
            dac_copy_silence(block, g_silence, block_words);
            return;
        }
        const uint32_t level = audio_dma_rx_level_frames(&g_audio_dma);
        const rx_action_t action = level > g_plan.ceiling + frames ? RX_OVERRUN : rx_action(g_rx_locked, level,
                                              g_audio_dma.rx_target_frames, frames);
        if (action == RX_READ && word_sync_source(block_cfg.clk_source) &&
            sync_drift(&g_ext_mclk, level)) {
            relay_drop();
            g_rx_locked = false;
            dac_copy_silence(block, g_silence, block_words);
            return;
        }
        if (action != RX_READ) {
            if (action == RX_UNDERRUN || action == RX_OVERRUN) {
                if (action == RX_UNDERRUN) ++g_underruns;
                else ++g_overruns;
                relay_drop();
                g_reset_input = true;
                perf_diag_record_rx_fifo_err(action == RX_OVERRUN);
                audio_dma_rx_reset_read_ptr(&g_audio_dma);
            }
            if (action != RX_WAIT) {
                g_rx_locked = action == RX_LOCK;
                g_vcxo_frame_acc = 0u;
                soft_vcxo_reset(&g_vcxo);
            }
            dac_copy_silence(block, g_silence, block_words);
            return;
        }
    }

    /* A late worker still owns input, output, job and right FIR state.
     * Discard its result. Do not advance either channel until it releases. */
    if (rt02_pending(&g_right_job)) {
        dac_copy_silence(block, g_silence, block_words);
        return;
    }
    // Only the owner may reset the decoder, even after a worker timeout.
    if (g_reset_right_hdcd) {
        hdcd_channel_init(&g_ch_right.hdcd);
        g_reset_right_hdcd = false;
    }
    if (g_reset_right) {
        dspmax_channel_reset_shaper(&g_ch_right);
        g_reset_right = false;
    }

    // Only reset histories once the right worker has released its state.
    if (g_reset_input) {
        dspmax_channel_init(&g_ch_left, 0x12345678u);
        dspmax_channel_init(&g_ch_right, 0x87654321u);
        g_xfeed_lp_l = g_xfeed_lp_r = 0;
        g_reset_input = false;
    }

    /* 3. Stereo-Frames aus Signalgenerator, S/PDIF-RX ODER I2S-RX-Ring lesen */
    int32_t in_left_blk[DSPMAX_MAX_INPUT_FRAMES];
    if (use_siggen) {
        for (uint32_t f = 0; f < frames; ++f) {
            siggen_next_frame(&g_siggen, &in_left_blk[f], &g_in_right_blk[f]);
        }
    } else if (use_spdif) {
        if (spdif_rx_get_level_frames() > g_plan.ceiling) spdif_rx_flush();
        if (!spdif_rx_read_block(in_left_blk, g_in_right_blk, frames,
                                 block_cfg.sample_rate_hz, g_plan.target)) {
            if (g_rx_locked) {
                relay_drop();
                g_rx_locked = false;
                g_reset_input = true;
                g_vcxo_frame_acc = 0;
                soft_vcxo_reset(&g_vcxo);
            }
            dac_copy_silence(block, g_silence, block_words);
            return;
        }
        g_rx_locked = true;
    } else {
        audio_dma_rx_read_block(&g_audio_dma, in_left_blk, g_in_right_blk, frames);
#if DSPMAX_CLOCK_MHZ == 512 && DSPMAX_ENABLE_PERF_DIAG
        if (lab_check.enabled) lab_verify(&lab_check, in_left_blk, g_in_right_blk, frames);
#endif
    }

    /* Optionaler Bauer/Meier Kopfhoerer-Crossfeed (Integer, 0 FPU, ~700 Hz LPF) */
    if (block_cfg.crossfeed) {
        int32_t lpl = g_xfeed_lp_l;
        int32_t lpr = g_xfeed_lp_r;
        for (uint32_t f = 0; f < frames; ++f) {
            const int32_t xl = in_left_blk[f];
            const int32_t xr = g_in_right_blk[f];
            lpl += (int32_t)(((int64_t)xl - lpl) >> 4);
            lpr += (int32_t)(((int64_t)xr - lpr) >> 4);
            in_left_blk[f]    = (int32_t)(((int64_t)xl * 13 + (int64_t)lpr * 3) >> 4);
            g_in_right_blk[f] = (int32_t)(((int64_t)xr * 13 + (int64_t)lpl * 3) >> 4);
        }
        g_xfeed_lp_l = lpl;
        g_xfeed_lp_r = lpr;
    }

    /* Echtzeit-Spitzenpegel (L/R) & 256-Sample FFT-Ring (Integer, 0 FPU) */
    uint32_t pk_l = g_peak_left_u31;
    uint32_t pk_r = g_peak_right_u31;
    uint32_t fwr  = g_fft_wr_idx;
    for (uint32_t f = 0; f < frames; ++f) {
        const int32_t sl = in_left_blk[f];
        const int32_t sr = g_in_right_blk[f];
        const uint32_t al = (sl == INT32_MIN) ? 0x80000000u : (uint32_t)((sl < 0) ? -sl : sl);
        const uint32_t ar = (sr == INT32_MIN) ? 0x80000000u : (uint32_t)((sr < 0) ? -sr : sr);
        if (al > pk_l) pk_l = al;
        if (ar > pk_r) pk_r = ar;
        g_fft_ring_l[fwr & 255u] = (int16_t)(sl >> 16);
        g_fft_ring_r[fwr & 255u] = (int16_t)(sr >> 16);
        fwr++;
    }
    g_fft_wr_idx     = fwr;
    g_peak_left_u31  = pk_l;
    g_peak_right_u31 = pk_r;

    /* Q0.31 Ziel-Gain (Volume + Soft-Mute + ISO-Headroom + L/R Balance) */
    const uint8_t vstep     = (block_cfg.volume_step <= DSPMAX_VOL_STEPS_MAX)
                                  ? block_cfg.volume_step
                                  : DSPMAX_VOL_STEPS_MAX;
    int32_t       tgain_q31 = 0;
    if (!g_muted) {
        const int32_t base_q31 = g_volume[block_cfg.vol_curve].gain[vstep];
        tgain_q31 = is_iso_headroom_active(&block_cfg)
                        ? (int32_t)(((int64_t)base_q31 * (int64_t)g_iso_headroom_q31) >> 31)
                        : base_q31;
    }
    int32_t tgain_l_q31 = tgain_q31;
    int32_t tgain_r_q31 = tgain_q31;
    if (block_cfg.balance_half_db > 0) {
        uint8_t b = (uint8_t)block_cfg.balance_half_db;
        if (b > 6u) b = 6u;
        tgain_l_q31 = (int32_t)(((int64_t)tgain_q31 * (int64_t)k_bal_atten_q31[b]) >> 31);
    } else if (block_cfg.balance_half_db < 0) {
        uint8_t b = (uint8_t)(-block_cfg.balance_half_db);
        if (b > 6u) b = 6u;
        tgain_r_q31 = (int32_t)(((int64_t)tgain_q31 * (int64_t)k_bal_atten_q31[b]) >> 31);
    }
    const int32_t galpha_q31 = g_gain_alpha_q31;

    /* 4. Core 1 (Rechts) wecken, Core 0 (Links) parallel rechnen (Fallback auf Core 0 falls Core 1 nicht bereit) */
    if (atomic_load_explicit(&g_core1_ready, memory_order_acquire)) {
        g_block_job.cfg = block_cfg;
        g_block_job.input_frames    = frames;
        g_block_job.target_gain_q31 = tgain_r_q31;
        g_block_job.gain_alpha_q31  = galpha_q31;

        rt02_publish(&g_right_job, true);
        __dsb();
        __sev();

#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_c0_0 = perf_diag_now_c0();
#endif
        if (osr == 4 && block_cfg.sample_rate_hz >= 176400u && block_cfg.filter_mode != DSPMAX_FILTER_NOS) {
            dspmax_process_hr4(&g_ch_left, in_left_blk, frames, &block_cfg,
                               tgain_l_q31, galpha_q31, g_out_left_blk);
        } else for (uint32_t f = 0; f < frames; ++f) {
#if DSPMAX_ENABLE_PERF_DIAG
            if (f == 0 && osr == DSPMAX_OSR_16X && block_cfg.filter_mode != DSPMAX_FILTER_NOS &&
                (g_perf_diag.c0_metrics[PERF_M_CORE0_DSP].count & 255u) == 0) {
                uint32_t t[7];
                dspmax_process_sample_profiled(&g_ch_left, in_left_blk[f], &block_cfg,
                                               tgain_l_q31, galpha_q31, g_out_left_blk, t, stage_stamp);
                for (unsigned j = 0; j < 6; ++j)
                    g_perf_diag.stage_cycles[j] += perf_diag_delta_cycles(g_perf_diag.timer_src[0], t[j], t[j+1]);
                ++g_perf_diag.stage_samples;
                continue;
            }
#endif
            dspmax_process_sample(&g_ch_left,
                                  in_left_blk[f],
                                  &block_cfg,
                                  tgain_l_q31,
                                  galpha_q31,
                                  &g_out_left_blk[f * osr]);
        }
#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_c0_1 = perf_diag_now_c0();
        perf_diag_record_c0(PERF_M_CORE0_DSP,
                            perf_diag_delta_cycles(g_perf_diag.timer_src[0], t_c0_0, t_c0_1));
        const uint32_t t_w0 = perf_diag_now_c0();
#endif
        if (!rt02_wait(&g_right_job, start_us, g_wait_budget_us, block_now_us)) {
            ++g_core1_timeouts;
            dac_copy_silence(block, g_silence, block_words);
            return;
        }
#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_w1 = perf_diag_now_c0();
        perf_diag_record_c1(g_right_cycles);
        perf_diag_record_c0(PERF_M_CORE1_WAIT,
                            perf_diag_delta_cycles(g_perf_diag.timer_src[0], t_w0, t_w1));
#endif
        __dmb();
    } else {
#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_c0_0 = perf_diag_now_c0();
#endif
        for (uint32_t f = 0; f < frames; ++f) {
            dspmax_process_sample(&g_ch_left,
                                  in_left_blk[f],
                                  &block_cfg,
                                  tgain_l_q31,
                                  galpha_q31,
                                  &g_out_left_blk[f * osr]);
            dspmax_process_sample(&g_ch_right,
                                  g_in_right_blk[f],
                                  &block_cfg,
                                  tgain_r_q31,
                                  galpha_q31,
                                  &g_out_right_blk[f * osr]);
        }
#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_c0_1 = perf_diag_now_c0();
        perf_diag_record_c0(PERF_M_CORE0_DSP,
                            perf_diag_delta_cycles(g_perf_diag.timer_src[0], t_c0_0, t_c0_1));
#endif
    }

    /* 4b. Echtzeit-Spitzenpegel & 256-Sample Stereo-FFT fuer DAC-Output (24-Bit signed, vor Packing) */
    {
        uint32_t opk_l = g_out_peak_left_u31;
        uint32_t opk_r = g_out_peak_right_u31;
        uint32_t ofwr  = g_out_fft_wr_idx;
        for (uint32_t i = 0; i < osr_n; ++i) {
            const int32_t  ol  = g_out_left_blk[i];
            const int32_t  or_ = g_out_right_blk[i];
            const uint32_t al  = (uint32_t)((ol  < 0) ? -ol  : ol)  << 8;
            const uint32_t ar  = (uint32_t)((or_ < 0) ? -or_ : or_) << 8;
            if (al > opk_l) opk_l = al;
            if (ar > opk_r) opk_r = ar;
            g_out_fft_ring_l[ofwr & 255u] = (int16_t)(ol  >> 8);
            g_out_fft_ring_r[ofwr & 255u] = (int16_t)(or_ >> 8);
            ofwr++;
        }
        g_out_fft_wr_idx     = ofwr;
        g_out_peak_left_u31  = opk_l;
        g_out_peak_right_u31 = opk_r;
    }

#ifdef DSPMAX_SSD1322
    // Capture only the displayed stream. No floating point or FFT in the IRQ.
    const spectrum_tap_t tap = spectrum_tap;
    if (tap == SPEC_INPUT)
        spectrum_feed(in_left_blk, g_in_right_blk, frames, 16);
    else if (tap == SPEC_OUTPUT)
        spectrum_feed(g_out_left_blk, g_out_right_blk, osr_n, 8);
#endif

    /* 5. OSR-Samples passend fuer das aktive DAC-Format in `block` packen */
#if DSPMAX_ENABLE_PERF_DIAG
    const uint32_t t_pk0 = perf_diag_now_c0();
#endif
    pack_osr_block_for_dac(block_cfg.dac_mode, osr_n, g_out_left_blk, g_out_right_blk, block);
#if DSPMAX_ENABLE_PERF_DIAG
    const uint32_t t_pk1 = perf_diag_now_c0();
    perf_diag_record_c0(PERF_M_DAC_PACK,
                        perf_diag_delta_cycles(g_perf_diag.timer_src[0], t_pk0, t_pk1));
#endif

    /* Same PI gains, fewer updates with a deep RX reserve. */
    if (!use_siggen && !word_sync_source(block_cfg.clk_source)) {
        g_vcxo_frame_acc += frames;
        if (g_vcxo_frame_acc >= g_plan.vcxo_interval) {
            g_vcxo_frame_acc -= g_plan.vcxo_interval;
#if DSPMAX_ENABLE_PERF_DIAG
            const uint32_t t_vx0 = perf_diag_now_c0();
#endif
            const int32_t vcxo_err = use_spdif
                                         ? ((int32_t)spdif_rx_get_level_frames() - (int32_t)g_plan.target)
                                         : audio_dma_rx_level_error(&g_audio_dma);
            soft_vcxo_update(&g_vcxo, vcxo_err);
#if DSPMAX_ENABLE_PERF_DIAG
            const uint32_t t_vx1 = perf_diag_now_c0();
            perf_diag_record_c0(PERF_M_SOFT_VCXO,
                                perf_diag_delta_cycles(g_perf_diag.timer_src[0], t_vx0, t_vx1));
#endif
        }
    }

    /* 7. Stetiges 1-Hz Dreieck Spread-DEM (+/-3% oder +/-5%, Hard-Cap <= 384 kHz) */
    if (block_cfg.dem_spread != DSPMAX_DEM_SPREAD_OFF &&
        block_cfg.dem_mode   != DSPMAX_DEM_OFF &&
        g_dem_base_hz > 1000.0f &&
        g_dem_inv_fs > 0.0f) {
#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_dm0 = perf_diag_now_c0();
#endif
        g_dem_spread_phase += ((float)frames * DEM_SPREAD_MOD_HZ) * g_dem_inv_fs;
        if (g_dem_spread_phase >= 1.0f) {
            g_dem_spread_phase -= 1.0f;
        }
        const float p     = g_dem_spread_phase;
        const float tri   = (p < 0.5f) ? (4.0f * p - 1.0f) : (3.0f - 4.0f * p); /* [-1, +1] */
        const float depth = (block_cfg.dem_spread == DSPMAX_DEM_SPREAD_5PCT) ? 0.05f : 0.03f;
        float f_hi = g_dem_base_hz * (1.0f + depth);
        float f_lo = g_dem_base_hz * (1.0f - depth);
        // At the highest ratio, shift the sweep down so even the shortest
        // BCLK half-period is at least the nominal half-period.
        if (block_cfg.dem_mode == dem_max_mode(block_cfg.sample_rate_hz)) {
            const float shift = f_hi - g_dem_base_hz;
            f_hi = g_dem_base_hz;
            f_lo -= shift;
        }
        const float f_target = 0.5f * (f_hi + f_lo) + 0.5f * (f_hi - f_lo) * tri;
        if (f_target > 1000.0f) {
            if (!pio_sm_is_tx_fifo_full(g_dac_pio, g_sm_dem))
                pio_sm_put(g_dac_pio, g_sm_dem, dem_pattern(block_cfg.sample_rate_hz, f_target));
        }
#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_dm1 = perf_diag_now_c0();
        perf_diag_record_c0(PERF_M_DEM_SPREAD,
                            perf_diag_delta_cycles(g_perf_diag.timer_src[0], t_dm0, t_dm1));
#endif
    }
}

static void __not_in_flash_func(audio_tx_block_fill_cb)(uint32_t *block, uint32_t block_words) {
#if DSPMAX_ENABLE_PERF_DIAG
    const uint32_t cyc0 = perf_diag_now_c0();
#endif
    const uint32_t t0 = timer_hw->timerawl;
    audio_tx_block_fill_inner(block, block_words, t0);
    const uint32_t us_d = timer_hw->timerawl - t0;
    g_dsp_busy_us_acc += us_d;
    if (tx_overload(&g_overload_score, us_d, g_overload_us))
        audio_dma_overload(&g_audio_dma);
#if DSPMAX_ENABLE_PERF_DIAG
    const uint32_t cyc1 = perf_diag_now_c0();
    perf_diag_record_c0(PERF_M_BLOCK_FILL,
                        perf_diag_guard_cycles(g_perf_diag.timer_src[0], cyc0, cyc1, us_d));
#endif
}

/* ============================================================================
 * PIO-Pad-Konfiguration: Slew-Rate & Drive-Strength (OFF = Max, LIM = Audio-Opt)
 * ============================================================================ */
static void apply_pio_pad_settings(bool limited) {
    const enum gpio_slew_rate      sr       = limited ? GPIO_SLEW_RATE_SLOW : GPIO_SLEW_RATE_FAST;
    const enum gpio_drive_strength drv_data = limited ? GPIO_DRIVE_STRENGTH_2MA : GPIO_DRIVE_STRENGTH_12MA;
    const enum gpio_drive_strength drv_clk  = limited ? GPIO_DRIVE_STRENGTH_4MA : GPIO_DRIVE_STRENGTH_12MA;

    /* Datenleitungen: bei LIM 2 mA + SLOW fuer minimales EMV-/Masse-Ringing */
    static const uint k_data_pins[] = {
        DSPMAX_DAC_OUT_DOL_PIN,
        DSPMAX_DAC_OUT_DOR_PIN,
        DSPMAX_DAC_OUT_DOL_N_PIN,
        DSPMAX_DAC_OUT_DOR_N_PIN
    };
    for (uint32_t i = 0u; i < (sizeof(k_data_pins) / sizeof(k_data_pins[0])); ++i) {
        gpio_set_slew_rate(k_data_pins[i], sr);
        gpio_set_drive_strength(k_data_pins[i], drv_data);
    }

    /* Taktleitungen (BCKO, MCLK): bei LIM 4 mA + SLOW (saubere Flanke, geringer Jitter) */
    // Keep LE separate for board tuning. Retain the existing drive settings.
    gpio_set_slew_rate(DSPMAX_DAC_OUT_WCKO_PIN, sr);
    gpio_set_drive_strength(DSPMAX_DAC_OUT_WCKO_PIN, limited ? GPIO_DRIVE_STRENGTH_2MA : GPIO_DRIVE_STRENGTH_12MA);
    gpio_set_slew_rate(DSPMAX_DAC_OUT_BCKO_PIN, sr);
    gpio_set_drive_strength(DSPMAX_DAC_OUT_BCKO_PIN, drv_clk);
    gpio_set_slew_rate(DSPMAX_MCLK_OUT_PIN, sr);
    gpio_set_drive_strength(DSPMAX_MCLK_OUT_PIN, drv_clk);
}

/* ============================================================================
 * Dual-DEM-Oszillator (PIO1 SM3, GPIO 8 & 9, immer SLOW Slew + 2 mA Drive)
 * ============================================================================ */
static float dem_ratio_for_mode(dspmax_dem_mode_t mode) {
    switch (mode) {
        case DSPMAX_DEM_2X: return 2.0f;
        case DSPMAX_DEM_4X: return 4.0f;
        case DSPMAX_DEM_6X: return 6.0f;
        case DSPMAX_DEM_8X: return 8.0f;
        case DSPMAX_DEM_OFF:
        default:            return 0.0f;
    }
}

static void update_dem_clock(dspmax_dem_mode_t mode, uint32_t fs_hz, bool enable_now) {
    pio_sm_set_enabled(g_dac_pio, g_sm_dem, false);
    pio_sm_clear_fifos(g_dac_pio, g_sm_dem);
    if (!g_dem_loaded) return;
    dem_clk_out_program_init(g_dac_pio, g_sm_dem, g_dem_prog_off, DSPMAX_DEM_OUT1_PIN);
    g_dem_base_hz = (float)fs_hz * dem_ratio_for_mode(mode);
    if (g_dem_base_hz > DEM_MAX_HZ) g_dem_base_hz = DEM_MAX_HZ;
    g_dem_spread_phase = g_dem_residual = 0.0f;
    if (g_dem_base_hz <= 0.0f) return;
    g_dem_inv_fs = 1.0f / (float)fs_hz;
    pio_sm_put(g_dac_pio, g_sm_dem, dem_pattern(fs_hz, g_dem_base_hz));
    if (enable_now) pio_enable_sm_mask_in_sync(g_dac_pio, 1u << g_sm_dem);
}

/* Only MCLK-capable profiles and Manual use GP13. The internal path
 * follows the FIFO controller together with the DAC serializer. */
static void configure_mclk_output(uint32_t fs_hz) {
    pio_sm_set_enabled(g_rx_pio, g_sm_mclk, false);

    if (!g_cfg.mclk_out_enabled || !gp13_available(&g_cfg)) {
        tcxo_ctrl_enable_hw_mclk(false);
        g_hw_mclk_active = false;
        gpio_init(DSPMAX_MCLK_OUT_PIN);
        gpio_put(DSPMAX_MCLK_OUT_PIN, false);
        gpio_set_dir(DSPMAX_MCLK_OUT_PIN, GPIO_OUT);
        return;
    }

    tcxo_ctrl_enable_hw_mclk(false);
    g_hw_mclk_active = false;
    const uint32_t mclk_hz = tcxo_nominal_hz_for_family(tcxo_family_for_fs(fs_hz)) / 2u;
    mclk_out_program_init(g_rx_pio, g_sm_mclk, g_mclk_prog_off,
                          DSPMAX_MCLK_OUT_PIN, mclk_hz);
}

/* ============================================================================
 * Dynamische PIO0/PIO1/PIO2-Konfiguration & deterministische Multi-PIO-Sync
 * ============================================================================ */
static uint load_required_program(PIO pio, const pio_program_t *program) {
    const int offset = pio_add_program(pio, program);
    if (offset < 0) {
        relay_drop();
        event_log_push(EVT_ERR, EVT_PIO_FAILED, pio_get_index(pio));
        panic("DSPMax PIO program allocation failed");
    }
    return (uint)offset;
}

static void configure_dac_polarity(bool use_inv) {
    const uint override = use_inv ? GPIO_OVERRIDE_INVERT : GPIO_OVERRIDE_NORMAL;
    gpio_set_outover(DSPMAX_DAC_OUT_DOL_N_PIN, override);
    gpio_set_outover(DSPMAX_DAC_OUT_DOR_N_PIN, override);
}

static void load_and_init_dac_pio(dspmax_dac_mode_t mode, uint32_t fs_hz, uint8_t osr_factor) {
    pio_sm_set_enabled(g_rx_pio,  g_sm_mclk,     false);
    pio_sm_set_enabled(g_dac_pio, g_sm_dac,      false);
    pio_sm_set_enabled(g_dac_pio, g_sm_dac_inv,  false);
    pio_sm_set_enabled(g_dac_pio, g_sm_ext_mclk, false);
    pio_sm_set_enabled(g_dac_pio, g_sm_dem,      false);
    pio_sm_clear_fifos(g_dac_pio, g_sm_dac);
    pio_sm_clear_fifos(g_dac_pio, g_sm_dac_inv);
    pio_sm_clear_fifos(g_dac_pio, g_sm_ext_mclk);

    if (g_ext_mclk_prog != NULL) {
        pio_remove_program(g_dac_pio, g_ext_mclk_prog, g_ext_mclk_off);
        g_ext_mclk_prog = NULL;
    }
    if (g_dac_inv_prog != NULL) {
        pio_remove_program(g_dac_pio, g_dac_inv_prog, g_dac_inv_off);
        g_dac_inv_prog = NULL;
    }
    if (g_dac_prog != NULL) {
        pio_remove_program(g_dac_pio, g_dac_prog, g_dac_prog_off);
        g_dac_prog = NULL;
    }

    // The aligned BCLK counter needs two extra instructions. Reserve
    // DEM space only for the three profiles which can actually use it.
    if (g_dem_loaded) {
        pio_remove_program(g_dac_pio, &dem_clk_out_program, g_dem_prog_off);
        g_dem_loaded = false;
    }
    for (uint pin = DSPMAX_DEM_OUT1_PIN; pin <= DSPMAX_DEM_OUT2_PIN; ++pin) {
        gpio_init(pin);
        gpio_put(pin, false);
        gpio_set_dir(pin, GPIO_OUT);
    }
    if (word_sync_selected() && gp20_dem_profile(g_cfg.dac_profile)) {
        g_dem_prog_off = load_required_program(g_dac_pio, &dem_clk_out_program);
        g_dem_loaded = true;
    }

    const uint32_t osr_fs_hz = fs_hz * (uint32_t)osr_factor;
    g_block_input_frames     = audio_frames(g_cfg.latency_profile, osr_factor);
    g_block_osr_samples      = g_block_input_frames * (uint32_t)osr_factor;
    /* TX is stopped here. Cache offset-binary and balanced silence as well. */
    static const int32_t zero[DSPMAX_MAX_OSR_SAMPLES] = {0};
    pack_osr_block_for_dac(mode, g_block_osr_samples, zero, zero, g_silence);
    g_plan = audio_plan(&g_cfg, dac_mode_tx_block_words(mode, g_block_osr_samples),
                        (unsigned)ceilf(dspmax_rate_delay(g_cfg.filter_mode, osr_factor, fs_hz)));
    audio_dma_set_queue(g_plan.slots, g_silence);
    audio_dma_set_rx_target_frames(&g_audio_dma, g_plan.target);
    g_overload_score = 0;
    g_overload_us = (g_block_input_frames * 920000u + fs_hz - 1u) / fs_hz;
    g_wait_budget_us = rt02_budget_us(g_block_input_frames, fs_hz);
    rebuild_gain_alpha(osr_fs_hz, g_cfg.vol_ramp_ms);
    dspmax_filter_set_deemph_state(spdif_rx_has_pre_emphasis(), osr_fs_hz);

    configure_mclk_output(fs_hz);

    const bool use_inv = dac_mode_uses_inv_sm(mode);
    const uint8_t bits = dac_mode_default_bits(mode);

    const bool ext_mclk = word_sync_selected(); // PIO external IRQ mode for either input
    if (ext_mclk) {
        g_ext_mclk = (ext_mclk_sync_t){0};
        g_reset_input = true;
        const bool bclk = g_cfg.clk_source == DSPMAX_CLK_SRC_BCLK;
        if (!bclk) tcxo_gpin_start();
        g_ext_mclk_prog = bclk ? &bclk_frame_program : &york_frame_program;
        g_ext_mclk_off = load_required_program(g_dac_pio, g_ext_mclk_prog);
        if (bclk)
            bclk_frame_program_init(g_dac_pio, g_sm_ext_mclk, g_ext_mclk_off, 64u / osr_factor);
        else
            ext_mclk_frame_program_init(g_dac_pio, g_sm_ext_mclk, g_ext_mclk_off,
                                        ext_mclk_pulses_per_frame(fs_hz, osr_factor, mode));
    }

    const bool burst = dac_common_burst(&g_cfg);
    const bool inverse_pins = dac_mode_uses_inverse_pins(mode);
    if (burst) {
        const bool ad = dac_ad_latch(g_cfg.dac_profile);
        const bool slow = slow_pcm(g_cfg.dac_profile);
        const bool sim = ad || dac_format_for(mode)->family == DAC_SIM ||
                         dac_format_for(mode)->family == DAC_1540;
        g_dac_prog = slow ? &pcm_slow_program : sim ? &sim_burst_program : &pcm_burst_program;
        g_dac_prog_off = load_required_program(g_dac_pio, g_dac_prog);
        dac_burst_program_init(g_dac_pio, g_sm_dac, g_dac_prog_off, sim, slow, ad, bits,
                               dac_burst_period(&g_cfg, clock_get_hz(clk_sys)), inverse_pins);
    } else if (ext_mclk && ext_mclk_use_fast_pcm1704(&g_cfg)) {
        g_dac_prog = &dac_out_york_program;
        g_dac_prog_off = load_required_program(g_dac_pio, g_dac_prog);
        dac_out_york_program_init(g_dac_pio, g_sm_dac, g_dac_prog_off,
                                  ext_mclk_half_cycles(clock_get_hz(clk_sys), tcxo_family_for_fs(fs_hz)));
    } else {
        switch (mode) {
            case DSPMAX_DAC_I2S_16:
            case DSPMAX_DAC_I2S_32:
                g_dac_prog     = &dac_out_i2s_stereo_program;
                g_dac_prog_off = load_required_program(g_dac_pio, g_dac_prog);
                dac_out_i2s_stereo_program_init(g_dac_pio, g_sm_dac, g_dac_prog_off,
                                                DSPMAX_DAC_OUT_DOL_PIN,
                                                DSPMAX_DAC_OUT_BCKO_PIN,
                                                (mode == DSPMAX_DAC_I2S_16) ? 16u : 32u,
                                                osr_fs_hz, ext_mclk);
                break;

            case DSPMAX_DAC_I2S_16_BAL:
            case DSPMAX_DAC_I2S_32_BAL:
                g_dac_prog     = &dac_out_i2s_bal_program;
                g_dac_prog_off = load_required_program(g_dac_pio, g_dac_prog);
                dac_out_i2s_bal_program_init(g_dac_pio, g_sm_dac, g_dac_prog_off,
                                             DSPMAX_DAC_OUT_DOL_PIN,
                                             DSPMAX_DAC_OUT_BCKO_PIN,
                                             (mode == DSPMAX_DAC_I2S_16_BAL) ? 16u : 32u,
                                             osr_fs_hz, ext_mclk);
                break;

            case DSPMAX_DAC_BURRBROWN_24:
            case DSPMAX_DAC_BURRBROWN_24_BAL:
            case DSPMAX_DAC_BURRBROWN_20:
            case DSPMAX_DAC_BURRBROWN_20_BAL:
            case DSPMAX_DAC_BURRBROWN_18:
            case DSPMAX_DAC_BURRBROWN_18_BAL:
            case DSPMAX_DAC_BURRBROWN_16:
            case DSPMAX_DAC_BURRBROWN_16_BAL:
                if (g_cfg.dac_profile == DP_SAA7350) {
                    /* SAA7350 Fig. 7: WSI=1 during pause (>= 1/(32*fs)), 20 burst clocks, Two's Complement */
                    const uint32_t saa_cyc = dac_mode_cycles_per_sample(mode);
                    g_dac_prog     = &dac_out_tda_sim_program;
                    g_dac_prog_off = load_required_program(g_dac_pio, g_dac_prog);
                    dac_out_tda_sim_program_init_cycles(g_dac_pio, g_sm_dac, g_dac_prog_off,
                                                        DSPMAX_DAC_OUT_DOL_PIN,
                                                        DSPMAX_DAC_OUT_BCKO_PIN,
                                                        bits, osr_fs_hz, saa_cyc, false);
                    if (use_inv) {
                        g_dac_inv_prog = &dac_out_tda_sim_bal_n_program;
                        g_dac_inv_off  = load_required_program(g_dac_pio, g_dac_inv_prog);
                        dac_out_bal_n_program_init(g_dac_pio, g_sm_dac_inv, g_dac_inv_off,
                                                   DSPMAX_DAC_OUT_DOL_N_PIN,
                                                   bits, saa_cyc, osr_fs_hz, false);
                    }
                    break;
                }
                {
                    /* In ext MCLK mode always reserve a latch pause for WAIT 1 IRQ 4. */
                    const unsigned bb_cyc = ext_mclk
                        ? dac_bb_cycles(bits, g_cfg.dac_profile, BCK_AUTO)
                        : dac_mode_cycles_per_sample(mode);
                    g_dac_prog = dac_ad_latch(g_cfg.dac_profile) ? &dac_out_ad_program
                                                                : &dac_out_burrbrown_program;
                    g_dac_prog_off = load_required_program(g_dac_pio, g_dac_prog);
                    dac_out_burrbrown_program_init(g_dac_pio, g_sm_dac, g_dac_prog_off,
                                                   DSPMAX_DAC_OUT_DOL_PIN,
                                                   DSPMAX_DAC_OUT_BCKO_PIN,
                                                   bits, osr_fs_hz, bb_cyc,
                                                   dac_ad_latch(g_cfg.dac_profile),
                                                   ext_mclk);
                    if (use_inv) {
                        g_dac_inv_prog = &dac_out_tda_sim_bal_n_program;
                        g_dac_inv_off  = load_required_program(g_dac_pio, g_dac_inv_prog);
                        dac_out_bal_n_program_init(g_dac_pio, g_sm_dac_inv, g_dac_inv_off,
                                                   DSPMAX_DAC_OUT_DOL_N_PIN,
                                                   bits, bb_cyc, osr_fs_hz, ext_mclk);
                    }
                }
                break;

            case DSPMAX_DAC_TDA1541_SIM:
            case DSPMAX_DAC_TDA1541_SIM_BAL:
            case DSPMAX_DAC_TDA1540:
            case DSPMAX_DAC_TDA1540_BAL:
                g_dac_prog     = &dac_out_tda_sim_program;
                g_dac_prog_off = load_required_program(g_dac_pio, g_dac_prog);
                dac_out_tda_sim_program_init(g_dac_pio, g_sm_dac, g_dac_prog_off,
                                             DSPMAX_DAC_OUT_DOL_PIN,
                                             DSPMAX_DAC_OUT_BCKO_PIN,
                                             bits, osr_fs_hz, ext_mclk);
                if (use_inv) {
                    g_dac_inv_prog = &dac_out_tda_sim_bal_n_program;
                    g_dac_inv_off  = load_required_program(g_dac_pio, g_dac_inv_prog);
                    dac_out_tda_sim_bal_n_program_init(g_dac_pio, g_sm_dac_inv, g_dac_inv_off,
                                                       DSPMAX_DAC_OUT_DOL_N_PIN,
                                                       bits, osr_fs_hz, ext_mclk);
                }
                break;

            case DSPMAX_DAC_TDA1541_STAG:
                g_dac_prog     = &dac_out_tda1541_staggered_program;
                g_dac_prog_off = load_required_program(g_dac_pio, g_dac_prog);
                dac_out_tda1541_staggered_program_init(g_dac_pio, g_sm_dac, g_dac_prog_off,
                                                       DSPMAX_DAC_OUT_DOL_PIN,
                                                       DSPMAX_DAC_OUT_BCKO_PIN,
                                                       osr_fs_hz, ext_mclk);
                break;
        }
    }

    if (!inverse_pins) {
        /* Unbenutzte !DATA-Leitungen definiert auf LOW legen, statt letzten Pegel zu halten */
        gpio_init(DSPMAX_DAC_OUT_DOL_N_PIN);
        gpio_init(DSPMAX_DAC_OUT_DOR_N_PIN);
        gpio_set_dir(DSPMAX_DAC_OUT_DOL_N_PIN, GPIO_OUT);
        gpio_set_dir(DSPMAX_DAC_OUT_DOR_N_PIN, GPIO_OUT);
        gpio_put(DSPMAX_DAC_OUT_DOL_N_PIN, false);
        gpio_put(DSPMAX_DAC_OUT_DOR_N_PIN, false);
    }

    // gpio_init/pio_gpio_init reset overrides. Apply after pin setup on
    // every restart, and explicitly restore LOW on unused inverse outputs.
    configure_dac_polarity(inverse_pins);

    if (ext_mclk) {
        const uint32_t sys_hz = clock_get_hz(clk_sys);
        float ext_div = 1.0f;
        if (!burst && !ext_mclk_use_fast_pcm1704(&g_cfg)) {
            if (mode == DSPMAX_DAC_TDA1541_STAG) {
                ext_div = ext_mclk_serializer_clkdiv(sys_hz, 64u, osr_fs_hz / 2u);
            } else {
                const uint32_t cyc = (dac_format_for(mode)->family == DAC_BB)
                    ? dac_bb_cycles(bits, g_cfg.dac_profile, BCK_AUTO)
                    : dac_mode_cycles_per_sample(mode);
                ext_div = ext_mclk_serializer_clkdiv(sys_hz, cyc, osr_fs_hz);
            }
        }
        // Even an RX underrun calls soft_vcxo_reset(). Keep its base at the active serializer div.
        soft_vcxo_init(&g_vcxo, g_rx_pio, g_sm_mclk, false,
                       g_dac_pio, g_sm_dac, 1.0f, ext_div);
        soft_vcxo_set_dac_dual_sm(&g_vcxo, g_sm_dac_inv, use_inv);
        soft_vcxo_set_sync_lock(&g_vcxo, true);
        apply_pio_pad_settings(g_cfg.slew_limit);
        update_dem_clock(g_cfg.dem_mode, fs_hz, false);
        return;
    }

    const uint32_t sys_hz     = clock_get_hz(clk_sys);
    const float    clk_sys_hz = (float)sys_hz;
    const uint32_t mclk_hz    = tcxo_nominal_hz_for_family(tcxo_family_for_fs(fs_hz)) / 2u;
    const uint32_t dac_cyc    = dac_mode_cycles_per_sample(mode);
    float base_mclk_div;
    float base_dac_div;

    const uint32_t period_q8 = dspmax_period_44_q8(sys_hz);
    if (period_q8 != 0u &&
        tcxo_family_for_fs(fs_hz) == DSPMAX_CLK_FAMILY_44K &&
        osr_fs_hz > 0u) {
        /* Common nominal period in clk_sys cycles at 8x. All DAC and MCLK
         * divisors fit PIO 16.8 exactly. 512 MHz gives -1.953 ppm. */
        const float period = (float)period_q8 / 256.0f;
        const float osr_scale = 352800.0f / (float)osr_fs_hz;
        base_mclk_div = period / 64.0f;
        base_dac_div  = (period / (float)dac_cyc) * osr_scale;
    } else {
        base_mclk_div = clk_sys_hz / (2.0f * (float)mclk_hz);
        base_dac_div  = clk_sys_hz / ((float)dac_cyc * (float)osr_fs_hz);
    }

    const bool mclk_pio_on = gp13_available(&g_cfg) && g_cfg.mclk_out_enabled && !g_hw_mclk_active;
    soft_vcxo_init(&g_vcxo, g_rx_pio, g_sm_mclk, mclk_pio_on,
                   g_dac_pio, g_sm_dac, base_mclk_div, base_dac_div);
    soft_vcxo_set_bandwidth(&g_vcxo, (uint8_t)g_cfg.vcxo_bw);
    soft_vcxo_set_dac_dual_sm(&g_vcxo, g_sm_dac_inv, use_inv);
    soft_vcxo_set_sync_lock(&g_vcxo, (g_cfg.clk_mode == DSPMAX_CLK_SYNC_SLAVE));
    apply_pio_pad_settings(g_cfg.slew_limit);
    update_dem_clock(g_cfg.dem_mode, fs_hz, false);
}

/* Deterministische Cross-PIO-Synchronisation ueber PIO0, PIO1 und PIO2:
 * Ein einzelner atomarer Schreibzugriff auf pio1->ctrl startet alle Clock-Divider
 * (Phase 0) und aktiviert MCLK (PIO0), DAC (+!DATA, PIO1) & DEM (PIO2) im selben Takt! */
static void enable_all_pios_in_sync(dspmax_dac_mode_t mode) {
    // Keep TX primed with silence while the passive clock check runs.
    if (word_sync_selected() && !g_ext_mclk.ready) return;
    if (!audio_dma_wait_tx_ready(&g_audio_dma)) return;
    const bool use_inv = dac_mode_uses_inv_sm(mode);
    const uint32_t mask_pio0 = (gp13_available(&g_cfg) && g_cfg.mclk_out_enabled && !g_hw_mclk_active) ? (1u << g_sm_mclk) : 0u;
    const uint32_t mask_pio1 = (1u << g_sm_dac) |
                               (use_inv ? (1u << g_sm_dac_inv) : 0u) |
                               (word_sync_selected() ? (1u << g_sm_ext_mclk) : 0u);
    const uint32_t dem_mask = (g_cfg.dem_mode != DSPMAX_DEM_OFF) ? (1u << g_sm_dem) : 0u;

    const uint32_t irq = save_and_disable_interrupts();
    if (g_audio_dma.guard.fault == TX_OK)
        pio_enable_sm_multi_mask_in_sync(g_dac_pio, mask_pio0, mask_pio1 | dem_mask, 0u);
    restore_interrupts(irq);
}

// Core 0 owns TX (including the software refill IRQ). Core 1 cannot
// receive another job until TX restarts. Discard RX data spanning the
// temporary 48 MHz clock used by the SDK while changing PLL_SYS.
static void switch_audio_family_stopped(dspmax_clk_family_t family) {
    const uint32_t current = clock_get_hz(clk_sys);
    const uint32_t target = ext_mclk_core_hz(word_sync_selected(), family, current);
    if (target == current) return;
    while (rt02_pending(&g_right_job)) tight_loop_contents(); // watchdog bounds a stuck worker
    pio_set_sm_mask_enabled(g_dac_pio, (1u << g_sm_dac) | (1u << g_sm_dac_inv) | (1u << g_sm_ext_mclk) | (1u << g_sm_dem), false);
    pio_set_sm_mask_enabled(g_rx_pio, (1u << g_sm_i2s_in) | (1u << g_sm_mclk), false);
    pio_set_sm_mask_enabled(g_aux_pio, 1u << g_sm_lrclk_meas, false);
    (void)tcxo_gpin_finish();
    board_switch_audio_pll(target);
    i2s_slave_in_program_init(g_rx_pio, g_sm_i2s_in, off_i2s_in,
        DSPMAX_I2S_IN_DATA_PIN, DSPMAX_I2S_IN_BCK_PIN, DSPMAX_I2S_IN_LRCLK_PIN);
    lrclk_measure_program_init(g_aux_pio, g_sm_lrclk_meas, off_lrclk, DSPMAX_I2S_IN_LRCLK_PIN);
    audio_dma_restart_rx(&g_audio_dma);
    g_pending_fs_streak = g_no_lrclk_polls = 0;
    g_reset_input = true;
    pio_sm_set_enabled(g_rx_pio, g_sm_i2s_in, true);
    pio_sm_set_enabled(g_aux_pio, g_sm_lrclk_meas, true);
}

static void apply_dac_and_dma_reconfig_stopped(bool switch_tcxo) {
    /* Voraussetzung: audio_dma_stop_tx() wurde bereits aufgerufen (im Mute-Zustand) */
    gp20_normalize(&g_cfg);
    if (switch_tcxo) {
        const dspmax_clk_family_t fam = tcxo_family_for_fs(g_cfg.sample_rate_hz);
        tcxo_ctrl_enable_hw_mclk(false);
        if (!DSPMAX_LOCAL_TCXO || g_cfg.clk_source != DSPMAX_CLK_SRC_EXT_MCLK) {
            tcxo_ctrl_disable_all();
        } else {
            (void)tcxo_ctrl_select_family(fam);
        }
        switch_audio_family_stopped(fam);
        g_active_clk_family = fam;
    }

    uint32_t save = save_and_disable_interrupts();
    g_rx_locked      = false;
    g_vcxo_frame_acc = 0u;
    dspmax_channel_reset_shaper(&g_ch_left);
    g_reset_right = true;
    spdif_rx_flush();
    load_and_init_dac_pio(g_cfg.dac_mode, g_cfg.sample_rate_hz, g_cfg.osr_factor);
    perf_diag_configure(clock_get_hz(clk_sys),
                        g_cfg.sample_rate_hz,
                        g_cfg.osr_factor,
                        (uint8_t)g_cfg.dac_mode,
                        (uint8_t)g_cfg.filter_mode,
                        g_block_input_frames);
    audio_dma_rx_reset_read_ptr(&g_audio_dma);
    const uint32_t words  = dac_mode_tx_block_words(g_cfg.dac_mode, g_block_osr_samples);
    const bool     is_bal = dac_mode_uses_inv_sm(g_cfg.dac_mode);
    restore_interrupts(save);

    g_audio_dma.ext_mclk_counter = word_sync_selected();
    audio_dma_reconfigure_tx(&g_audio_dma, g_dac_pio, g_sm_dac, g_sm_dac_inv, words, is_bal);
    perf_diag_configure(clock_get_hz(clk_sys),
                        g_cfg.sample_rate_hz,
                        g_cfg.osr_factor,
                        (uint8_t)g_cfg.dac_mode,
                        (uint8_t)g_cfg.filter_mode,
                        g_block_input_frames);
    enable_all_pios_in_sync(g_cfg.dac_mode);
}

/* ============================================================================
 * Oeffentliche API
 * ============================================================================ */
void audio_engine_init(const dspmax_runtime_config_t *initial_cfg) {
    const dspmax_runtime_config_t fallback = DSPMAX_RUNTIME_CONFIG_DEFAULT;
    g_cfg       = (initial_cfg != NULL) ? *initial_cfg : fallback;
    filter_restore(&g_cfg);
    if (g_cfg.latency_profile > LAT_MAXIMUM) g_cfg.latency_profile = LAT_MANUAL;
    g_muted     = false;
    g_rx_locked = false;
    g_underruns         = 0u;
    g_overruns          = 0u;
    g_dsp_busy_us_acc   = 0u;
    g_cpu_load_pct      = 0u;
    g_load_win_start_us = timer_hw->timerawl;

    /* Defensive Validierung gegen versehentlich genullte/ungueltige Startfelder */
    if (!is_valid_sample_rate(g_cfg.sample_rate_hz)) {
        g_cfg.sample_rate_hz = DSPMAX_DEFAULT_FS_HZ;
    }
    if (g_cfg.osr_factor != DSPMAX_OSR_1X &&
        g_cfg.osr_factor != DSPMAX_OSR_2X &&
        g_cfg.osr_factor != DSPMAX_OSR_4X &&
        g_cfg.osr_factor != DSPMAX_OSR_8X &&
        g_cfg.osr_factor != DSPMAX_OSR_16X) {
        g_cfg.osr_factor = g_cfg.dac_profile == DP_TDA1541A ? DSPMAX_OSR_1X : DSPMAX_OSR_8X;
    }
    if ((unsigned)g_cfg.dac_mode >= DSPMAX_DAC_MODE_COUNT) g_cfg.dac_mode = fallback.dac_mode;
    if (g_cfg.dac_profile == DP_AD1852) g_cfg.dac_profile = DP_I2S24; /* Alias -> I2S 24/32 Generic */
    g_cfg.dac_mode = dac_profile_mode(g_cfg.dac_profile, g_cfg.dac_mode);
    if (!dac_profile_matches(g_cfg.dac_profile, g_cfg.dac_mode)) g_cfg.dac_profile = DP_MANUAL;
    if (!dac_bck_selectable(g_cfg.dac_profile) || g_cfg.dac_bck > BCK_CONTINUOUS)
        g_cfg.dac_bck = BCK_AUTO;
    const uint8_t max_bits = dac_mode_default_bits(g_cfg.dac_mode);
    if (g_cfg.output_bits < 14u || g_cfg.output_bits > max_bits) {
        g_cfg.output_bits = max_bits;
    }
    if (g_cfg.shaper_order > DSPMAX_SHAPER_5TH) {
        g_cfg.shaper_order = DSPMAX_SHAPER_1ST;
    }
    if (g_cfg.dither_enabled >= DSPMAX_DITHER_COUNT) {
        g_cfg.dither_enabled = DSPMAX_DITHER_HP_TPDF;
    }
    g_user_dither_pref = g_cfg.dither_enabled;
    if (g_cfg.shaper_order >= DSPMAX_SHAPER_2ND && g_cfg.dither_enabled == DSPMAX_DITHER_OFF) {
        g_cfg.dither_enabled = DSPMAX_DITHER_HP_TPDF;
    }
    if ((unsigned)g_cfg.dem_mode > (unsigned)DSPMAX_DEM_8X) {
        g_cfg.dem_mode = DSPMAX_DEM_OFF;
    }
    if ((unsigned)g_cfg.dem_spread > (unsigned)DSPMAX_DEM_SPREAD_5PCT) {
        g_cfg.dem_spread = DSPMAX_DEM_SPREAD_OFF;
    }

    const uint8_t max_osr = audio_engine_max_osr_for(g_cfg.dac_mode, g_cfg.sample_rate_hz);
    if (g_cfg.osr_factor > max_osr) {
        g_cfg.osr_factor = max_osr;
    }

    // Legacy AUTO/TCXO sources never enable a driver on a passive GP20 board.
    if (!clock_source_allowed(&g_cfg, g_cfg.clk_source))
        g_cfg.clk_source = DSPMAX_CLK_SRC_INTERNAL;
    g_cfg.clk_mode = DSPMAX_CLK_ASYNC_VCXO;
    g_osr_target = osr_target(&g_cfg);
    g_resume_i2s = false;
    g_preferred_sync = g_cfg.clk_source;
    if (word_sync_selected()) {
        g_cfg.auto_fs = true;
    }
    gp20_normalize(&g_cfg);
    dspmax_filter_design_init();
    siggen_lut_init();
    dac_pack_init();
    siggen_init(&g_siggen, g_cfg.sample_rate_hz);
    /* Wideband PRNG Spread-DEM benoetigt keine Sinus-LUT */

    if ((unsigned)g_cfg.vol_curve > DSPMAX_VOL_CURVE_LIN) {
        g_cfg.vol_curve = DSPMAX_VOL_CURVE_PERC;
    }
    if ((uint8_t)g_cfg.vol_pot_filter > (uint8_t)DSPMAX_POT_FLT_STEEP) {
        g_cfg.vol_pot_filter = DSPMAX_POT_FLT_STEEP;
    }
    if (g_cfg.vol_ramp_ms != 12u && g_cfg.vol_ramp_ms != 25u && g_cfg.vol_ramp_ms != 50u) {
        g_cfg.vol_ramp_ms = DSPMAX_VOL_RAMP_DEFAULT_MS;
    }

    for (unsigned curve = 0; curve <= DSPMAX_VOL_CURVE_LIN; ++curve)
        init_volume_table((dspmax_vol_curve_t)curve);
    g_iso_headroom_q31 = (int32_t)(pow(10.0, (double)DSPMAX_ISO_HEADROOM_DB / 20.0) * 2147483647.0);

    if (g_cfg.volume_step > DSPMAX_VOL_STEPS_MAX) {
        g_cfg.volume_step = DSPMAX_VOL_STEPS_MAX;
    }
    if (g_cfg.fifo_target_frames != 64u && g_cfg.fifo_target_frames != 128u &&
        g_cfg.fifo_target_frames != 256u && g_cfg.fifo_target_frames != 512u &&
        g_cfg.fifo_target_frames != 768u && g_cfg.fifo_target_frames != 1024u &&
        g_cfg.fifo_target_frames != 2048u) {
        g_cfg.fifo_target_frames = DSPMAX_FIFO_DEFAULT_FRAMES;
    }
    dspmax_channel_init(&g_ch_left,  0x12345678u);
    dspmax_channel_init(&g_ch_right, 0x87654321u);

    board_switch_audio_pll(ext_mclk_core_hz(word_sync_selected(), tcxo_family_for_fs(g_cfg.sample_rate_hz),
                                            clock_get_hz(clk_sys)));
    perf_diag_init();
    perf_diag_init_core(0u);

    g_core1_ready = false;
    multicore_launch_core1(core1_right_channel_worker);
    {
        absolute_time_t c1_deadline = make_timeout_time_ms(200);
        while (!g_core1_ready && !time_reached(c1_deadline)) {
            tight_loop_contents();
        }
    }

    /* Dual-TCXO initialisieren (bei INTERNAL bleiben beide OE-Pins dauerhaft LOW) */
    tcxo_ctrl_init();
    g_active_clk_family = tcxo_family_for_fs(g_cfg.sample_rate_hz);
    if (!DSPMAX_LOCAL_TCXO || g_cfg.clk_source != DSPMAX_CLK_SRC_EXT_MCLK) {
        tcxo_ctrl_disable_all();
    } else {
        (void)tcxo_ctrl_select_family(g_active_clk_family);
    }

    pio_claim_sm_mask(g_rx_pio, (1u << SM_I2S) | (1u << SM_MCLK));
    pio_claim_sm_mask(g_dac_pio, (1u << SM_DAC) | (1u << SM_INVERSE) | (1u << SM_EXT_MCLK) | (1u << SM_DEM));
    pio_claim_sm_mask(g_aux_pio, 1u << SM_LRCLK);
    off_i2s_in = load_required_program(g_rx_pio, &i2s_slave_in_program);
    g_mclk_prog_off       = load_required_program(g_rx_pio, &mclk_out_program);

    i2s_slave_in_program_init(g_rx_pio, g_sm_i2s_in, off_i2s_in,
                              DSPMAX_I2S_IN_DATA_PIN,
                              DSPMAX_I2S_IN_BCK_PIN,
                              DSPMAX_I2S_IN_LRCLK_PIN);

    off_lrclk = load_required_program(g_aux_pio, &lrclk_measure_program);
    lrclk_measure_program_init(g_aux_pio, g_sm_lrclk_meas, off_lrclk, DSPMAX_I2S_IN_LRCLK_PIN);
    pio_sm_set_enabled(g_aux_pio, g_sm_lrclk_meas, true);
    // Reserve all mandatory programs before the optional GP7 input.
    if (!spdif_rx_init(DSPMAX_AUX_PIO, SM_SPDIF, DSPMAX_SPDIF_IN_PIN))
        event_log_push(EVT_ERR, EVT_PIO_FAILED, 2u);
    spdif_rx_set_enabled(g_cfg.input_source == DSPMAX_INPUT_SPDIF);
    g_next_ctrl_poll = make_timeout_time_ms(20);

    load_and_init_dac_pio(g_cfg.dac_mode, g_cfg.sample_rate_hz, g_cfg.osr_factor);
    perf_diag_configure(clock_get_hz(clk_sys),
                        g_cfg.sample_rate_hz,
                        g_cfg.osr_factor,
                        (uint8_t)g_cfg.dac_mode,
                        (uint8_t)g_cfg.filter_mode,
                        g_block_input_frames);

    audio_dma_init(&g_audio_dma,
                   g_rx_pio, g_sm_i2s_in,
                   g_dac_pio, g_sm_dac, g_sm_dac_inv,
                   dac_mode_tx_block_words(g_cfg.dac_mode, g_block_osr_samples),
                   dac_mode_uses_inv_sm(g_cfg.dac_mode));
    audio_dma_set_rx_target_frames(&g_audio_dma, g_plan.target);

    pio_sm_set_enabled(g_rx_pio, g_sm_i2s_in, true);

    g_audio_dma.ext_mclk_counter = word_sync_selected();
    audio_dma_start_tx(&g_audio_dma, audio_tx_block_fill_cb, relay_drop);
    enable_all_pios_in_sync(g_cfg.dac_mode);
}

void audio_engine_get_config(dspmax_runtime_config_t *out_cfg) {
    uint32_t save = save_and_disable_interrupts();
    *out_cfg = g_cfg;
    restore_interrupts(save);
}

void audio_engine_set_input(dspmax_input_source_t src) {
    if ((unsigned)src > DSPMAX_INPUT_SIGGEN) return;
    if (src == g_cfg.input_source && src != DSPMAX_INPUT_SIGGEN) return;
    if (src == DSPMAX_INPUT_SIGGEN && g_cfg.input_source != DSPMAX_INPUT_SIGGEN)
        g_before_generator = g_cfg.input_source;
    if (word_sync_selected() && src != DSPMAX_INPUT_I2S_SLAVE) {
        g_saved_i2s = g_cfg;
        g_saved_target = g_osr_target;
        g_resume_i2s = true;
        audio_engine_set_clk_source(DSPMAX_CLK_SRC_INTERNAL);
    }
    uint32_t save = save_and_disable_interrupts();
    relay_drop();
    g_reset_input = true;
    g_detected_fs_hz = g_pending_fs_hz = g_pending_fs_streak = 0;
    g_cfg.input_source = src;
    g_rx_locked = false;
    g_vcxo_frame_acc = 0u;
    spdif_rx_set_enabled(src == DSPMAX_INPUT_SPDIF);
    spdif_rx_flush();
    dspmax_filter_set_deemph_state(spdif_rx_has_pre_emphasis(),
                                   g_cfg.sample_rate_hz * (uint32_t)g_cfg.osr_factor);
    if (src == DSPMAX_INPUT_SIGGEN) {
        if (g_siggen.cfg.wave == SIGGEN_WAVE_OFF) {
            siggen_set_wave(&g_siggen, SIGGEN_WAVE_SINE);
        }
        soft_vcxo_reset(&g_vcxo);
    } else {
        audio_dma_rx_reset_read_ptr(&g_audio_dma);
        soft_vcxo_reset(&g_vcxo);
    }
    restore_interrupts(save);
    if (src == DSPMAX_INPUT_I2S_SLAVE && g_resume_i2s) {
        if (g_cfg.dac_profile == g_saved_i2s.dac_profile)
            audio_engine_set_clk_source(g_saved_i2s.clk_source);
        g_resume_i2s = false;
    }
}

static void replan_audio(uint8_t profile, uint16_t manual, dspmax_filter_mode_t filter) {
    relay_drop();
    const bool muted = g_muted;
    g_muted = true;
    sleep_ms(16);
    audio_dma_stop_tx(&g_audio_dma);
    g_cfg.latency_profile = profile;
    g_cfg.fifo_target_frames = manual;
    g_cfg.filter_mode = filter;
    g_reset_input = true;
    apply_dac_and_dma_reconfig_stopped(false);
    g_muted = muted;
}

void audio_engine_set_filter(dspmax_filter_mode_t mode) {
    if (filter_profile(mode) && mode != g_cfg.filter_mode)
        replan_audio(g_cfg.latency_profile, g_cfg.fifo_target_frames, mode);
}

bool audio_engine_set_profile(uint8_t profile) {
    if (profile > LAT_MAXIMUM) return false;
    if (profile != g_cfg.latency_profile)
        replan_audio(profile, g_cfg.fifo_target_frames, g_cfg.filter_mode);
    return true;
}

void audio_engine_set_dac_mode(dspmax_dac_mode_t mode) {
    audio_engine_set_dac_profile(mode, DP_MANUAL, BCK_AUTO);
}

bool audio_engine_sync_ready(void) {
    return word_sync_selected() && g_ext_mclk.ready && !g_ext_mclk.drift && g_audio_dma.guard.fault == TX_OK;
}

void audio_engine_set_dac_profile(dspmax_dac_mode_t mode, unsigned profile, unsigned bck) {
    if (!dac_profile_matches(profile, mode) || bck > BCK_CONTINUOUS) return;
    if (mode != dac_format_for(mode)->normal &&
        (!word_sync_selected() || !dac_is_multibit_no_mclk(profile))) return;
    relay_drop();
    const bool prev_mute = g_muted;
    g_muted = true;
    sleep_ms(16);

    audio_dma_stop_tx(&g_audio_dma);
    const unsigned prev_profile = g_cfg.dac_profile;
    if (profile != prev_profile) g_resume_i2s = false;
    const bool prev_multibit = dac_is_multibit_no_mclk(prev_profile);
    const bool next_multibit = dac_is_multibit_no_mclk(profile);
    g_cfg.output_bits = profile && profile != prev_profile ? dac_mode_default_bits(mode)
                      : dac_bits_after_switch(mode, &g_cfg, dac_mode_default_bits(mode));
    g_cfg.dac_profile = profile;
    g_cfg.dac_bck = dac_bck_selectable(profile) ? bck : BCK_AUTO;
    g_cfg.dac_mode    = mode;
    if (dac_no_shaper(profile)) {
        g_cfg.shaper_order   = DSPMAX_SHAPER_OFF;
        g_cfg.dither_enabled = g_user_dither_pref;
        if (profile != prev_profile) {
            g_cfg.filter_mode = DSPMAX_FILTER_MIN_SHARP; /* Westlake default: Audiophile (min-phase) */
        }
    }
    const uint8_t max_osr = automatic_osr_limit(prev_profile == profile &&
                                                tda1541a_experimental(&g_cfg, g_cfg.osr_factor));
    if (g_cfg.osr_factor > max_osr) {
        g_cfg.osr_factor = max_osr;
        event_log_push(EVT_WARN, EVT_OSR_CLAMPED, max_osr);
    }
    bool switch_clk = false;
    if (word_sync_selected() && !ext_mclk_supported(&g_cfg)) {
        (void)tcxo_gpin_finish();
        g_ext_mclk = (ext_mclk_sync_t){0};
        g_cfg.clk_source = DSPMAX_CLK_SRC_INTERNAL;
        switch_clk = true;
    } else if (!prev_multibit && next_multibit && g_cfg.input_source == DSPMAX_INPUT_I2S_SLAVE &&
               word_sync_source(g_preferred_sync)) {
        g_cfg.clk_source = g_preferred_sync;
        g_cfg.auto_fs = true;
        switch_clk = true;
    }
    if (profile != prev_profile) g_osr_target = osr_target(&g_cfg);
    apply_dac_and_dma_reconfig_stopped(switch_clk);
    g_muted = prev_mute;
}

bool audio_engine_set_osr(uint8_t osr_factor) {
    if (osr_factor != DSPMAX_OSR_1X &&
        osr_factor != DSPMAX_OSR_2X &&
        osr_factor != DSPMAX_OSR_4X &&
        osr_factor != DSPMAX_OSR_8X &&
        osr_factor != DSPMAX_OSR_16X) {
        return false;
    }

    const uint8_t max_osr = audio_engine_max_osr_for(g_cfg.dac_mode, g_cfg.sample_rate_hz);
    if (osr_factor > max_osr) {
        return false;
    }

    relay_drop();
    const bool prev_mute = g_muted;
    g_muted = true;
    sleep_ms(16);

    audio_dma_stop_tx(&g_audio_dma);
    g_cfg.osr_factor = osr_factor;
    g_osr_target = osr_target(&g_cfg);
    apply_dac_and_dma_reconfig_stopped(false);
    g_muted = prev_mute;
    return true;
}

bool audio_engine_set_output_bits(uint8_t bits) {
    if (bits != 14u && bits != 16u && bits != 18u && bits != 20u && bits != 24u) {
        return false;
    }
    const uint8_t max_bits = dac_mode_default_bits(g_cfg.dac_mode);
    if (bits > max_bits) {
        return false;
    }
    uint32_t save = save_and_disable_interrupts();
    g_cfg.output_bits = bits;
    dspmax_channel_reset_shaper(&g_ch_left);
    g_reset_right = true;
    restore_interrupts(save);
    return true;
}

void audio_engine_set_dither(uint8_t mode) {
    if (mode >= DSPMAX_DITHER_COUNT) return;
    uint32_t save = save_and_disable_interrupts();
    g_user_dither_pref = mode;
    /* 2nd-Order-Noise-Shaper erzwingt TPDF-Dither vor dem Quantisierer (keine Idle Tones) */
    g_cfg.dither_enabled = (g_cfg.shaper_order >= DSPMAX_SHAPER_2ND && mode == DSPMAX_DITHER_OFF)
                               ? DSPMAX_DITHER_HP_TPDF : mode;
    restore_interrupts(save);
}

void audio_engine_set_shaper_order(uint8_t order) {
    if (order <= DSPMAX_SHAPER_5TH) {
        uint32_t save = save_and_disable_interrupts();
        if (dac_no_shaper(g_cfg.dac_profile)) {
            order = DSPMAX_SHAPER_OFF;
        }
        g_cfg.shaper_order   = order;
        /* Ab 2nd-Order TPDF erzwingen; beim Zurueckschalten Nutzer-Praeferenz wiederherstellen */
        g_cfg.dither_enabled = (order >= DSPMAX_SHAPER_2ND && g_user_dither_pref == DSPMAX_DITHER_OFF)
                                   ? DSPMAX_DITHER_HP_TPDF : g_user_dither_pref;
        dspmax_channel_reset_shaper(&g_ch_left);
        g_reset_right = true;
        restore_interrupts(save);
    }
}

void audio_engine_set_slew_limit(bool limited) {
    uint32_t save = save_and_disable_interrupts();
    g_cfg.slew_limit = limited;
    apply_pio_pad_settings(limited);
    restore_interrupts(save);
}

void audio_engine_set_dem_mode(dspmax_dem_mode_t mode) {
    if (mode != DSPMAX_DEM_OFF && (!word_sync_selected() || !gp20_dem_profile(g_cfg.dac_profile))) return;
    if ((unsigned)mode <= (unsigned)dem_max_mode(g_cfg.sample_rate_hz)) {
        uint32_t save = save_and_disable_interrupts();
        g_cfg.dem_mode = mode;
        if (mode == DSPMAX_DEM_OFF) g_cfg.dem_spread = DSPMAX_DEM_SPREAD_OFF;
        update_dem_clock(mode, g_cfg.sample_rate_hz, audio_engine_sync_ready());
        restore_interrupts(save);
    }
}

void audio_engine_set_dem_spread(dspmax_dem_spread_t spread) {
    if (spread != DSPMAX_DEM_SPREAD_OFF && (!word_sync_selected() || g_cfg.dem_mode == DSPMAX_DEM_OFF)) return;
    if (spread <= DSPMAX_DEM_SPREAD_5PCT) {
        uint32_t save = save_and_disable_interrupts();
        g_cfg.dem_spread   = spread;
        g_dem_spread_phase = 0.0f;
        if (spread == DSPMAX_DEM_SPREAD_OFF) {
            update_dem_clock(g_cfg.dem_mode, g_cfg.sample_rate_hz, audio_engine_sync_ready());
        }
        restore_interrupts(save);
    }
}

float audio_engine_get_dem_hz(void) {
    uint32_t save = save_and_disable_interrupts();
    float hz = (float)g_cfg.sample_rate_hz * dem_ratio_for_mode(g_cfg.dem_mode);
    if (hz > DEM_MAX_HZ) hz = DEM_MAX_HZ;
    restore_interrupts(save);
    return hz;
}

void audio_engine_set_sample_rate(uint32_t fs_hz) {
    if (!is_valid_sample_rate(fs_hz)) {
        return;
    }

    /* Umschaltung zwingend im Mute-Zustand (16 ms Rampen-Abklang -> Stop -> TCXO-Switch
     * inkl. Einschwingzeit -> deterministischer PIO0-PIO2-Resync -> Unmute) */
    relay_drop();
    const bool prev_mute = g_muted;
    g_muted = true;
    sleep_ms(16);

    audio_dma_stop_tx(&g_audio_dma);
    const bool keep_experiment = tda1541a_experimental(&g_cfg, g_cfg.osr_factor);
    g_cfg.sample_rate_hz = fs_hz;
    siggen_set_sample_rate(&g_siggen, fs_hz);
    event_log_push(EVT_INFO, EVT_FS_CHANGED, (uint16_t)(fs_hz / 100u));

    g_cfg.osr_factor = osr_for_target(g_osr_target, fs_hz, automatic_osr_limit(keep_experiment));

    const dspmax_clk_family_t target_fam = tcxo_family_for_fs(fs_hz);
    const bool switch_tcxo = (target_fam != g_active_clk_family);
    apply_dac_and_dma_reconfig_stopped(switch_tcxo);

    g_muted = prev_mute;
}

void audio_engine_set_clk_source(dspmax_clk_source_t src) {
    if (!clock_source_allowed(&g_cfg, src) || src == g_cfg.clk_source) return;
    relay_drop();
    const bool prev_mute = g_muted;
    g_muted = true;
    sleep_ms(16);

    audio_dma_stop_tx(&g_audio_dma);
    if (word_sync_selected()) {
        (void)tcxo_gpin_finish();
        g_ext_mclk = (ext_mclk_sync_t){0};
    }
    bool keep_experiment = tda1541a_experimental(&g_cfg, g_cfg.osr_factor);
    g_cfg.clk_source = src;
    if (word_sync_selected()) {
        g_cfg.auto_fs = true;
        if (g_resume_i2s && g_cfg.dac_profile == g_saved_i2s.dac_profile) {
            g_cfg.dac_mode = g_saved_i2s.dac_mode;
            g_cfg.dem_mode = g_saved_i2s.dem_mode;
            g_cfg.dem_spread = g_saved_i2s.dem_spread;
            g_osr_target = g_saved_target;
            keep_experiment = tda1541a_experimental(&g_saved_i2s, g_saved_i2s.osr_factor);
        }
    }
    if (!g_resume_i2s) g_preferred_sync = src;
    if (!word_sync_selected() && keep_experiment)
        g_osr_target = 4;
    g_cfg.osr_factor = osr_for_target(g_osr_target, g_cfg.sample_rate_hz, automatic_osr_limit(keep_experiment));
    apply_dac_and_dma_reconfig_stopped(true);
    g_muted = prev_mute;
}

void audio_engine_set_clk_mode(dspmax_clk_mode_t mode) {
    if (word_sync_selected() || mode != DSPMAX_CLK_ASYNC_VCXO) return;
    uint32_t save = save_and_disable_interrupts();
    g_cfg.clk_mode = mode;
    soft_vcxo_set_sync_lock(&g_vcxo, (mode == DSPMAX_CLK_SYNC_SLAVE));
    restore_interrupts(save);
}

void audio_engine_set_vcxo_bw(dspmax_vcxo_bw_t bw) {
    if (word_sync_selected() || g_cfg.input_source == DSPMAX_INPUT_SIGGEN || bw > DSPMAX_VCXO_BW_FAST) {
        return;
    }
    uint32_t save = save_and_disable_interrupts();
    g_cfg.vcxo_bw = bw;
    soft_vcxo_set_bandwidth(&g_vcxo, (uint8_t)bw);
    restore_interrupts(save);
}

void audio_engine_set_mclk_out(bool enabled) {
    if (!gp13_available(&g_cfg)) return;
    relay_drop();
    const bool prev_mute = g_muted;
    g_muted = true;
    sleep_ms(16);

    audio_dma_stop_tx(&g_audio_dma);
    g_cfg.mclk_out_enabled = enabled;
    apply_dac_and_dma_reconfig_stopped(false);
    g_muted = prev_mute;
}

bool audio_engine_set_fifo_target(uint16_t target_frames) {
    if (target_frames != 64u && target_frames != 128u &&
        target_frames != 256u && target_frames != 512u && target_frames != 768u && target_frames != 1024u &&
        target_frames != 2048u) {
        return false;
    }
    replan_audio(LAT_MANUAL, target_frames, g_cfg.filter_mode);
    return true;
}

bool audio_engine_rescan_tcxo(void) {
    if (!DSPMAX_LOCAL_TCXO || g_cfg.clk_source != DSPMAX_CLK_SRC_EXT_MCLK) {
        return false;
    }
    relay_drop();
    const bool prev_mute = g_muted;
    g_muted = true;
    sleep_ms(16);

    audio_dma_stop_tx(&g_audio_dma);
    apply_dac_and_dma_reconfig_stopped(true);
    g_muted = prev_mute;

    tcxo_status_t ts;
    tcxo_ctrl_get_status(&ts);
    if (ts.ext_tcxo_detected) {
        event_log_push(EVT_INFO, EVT_POST_TCXO_OK, (uint16_t)(ts.measured_gpin0_khz / 10u));
    } else {
        event_log_push(EVT_WARN, EVT_POST_TCXO_FALLBACK, (uint16_t)(ts.measured_gpin0_khz / 10u));
    }
    return ts.ext_tcxo_detected;
}

void audio_engine_set_auto_fs(bool enabled) {
    if ((word_sync_selected() && !enabled) || g_cfg.input_source == DSPMAX_INPUT_SIGGEN) return;
    uint32_t save = save_and_disable_interrupts();
    g_cfg.auto_fs       = enabled;
    g_pending_fs_hz     = 0u;
    g_pending_fs_streak = 0u;
    restore_interrupts(save);
}

/* Ordnet eine gemessene LRCLK-Frequenz innerhalb +/- 2,5 % einer Standardrate zu */
static uint32_t snap_measured_fs(uint32_t raw_hz) {
    static const uint32_t k_rates[6] = {
        44100u, 48000u, 88200u, 96000u, 176400u, 192000u
    };
    for (uint32_t i = 0u; i < 6u; ++i) {
        const uint32_t r   = k_rates[i];
        const uint32_t tol = r / 40u; /* +/- 2,5 % */
        if (raw_hz >= (r - tol) && raw_hz <= (r + tol)) {
            return r;
        }
    }
    return 0u;
}

// Foreground only. The RX DMA runs independently of the muted DAC.
// Never switch to a locally clocked serializer on an externally clocked bus.
static void word_sync_poll(uint32_t detected) {
    // Only the TX supervisor can restart a faulted DMA, subject to its retry limit.
    if (g_audio_dma.guard.fault != TX_OK || rt02_pending(&g_right_job)) return;
    const bool bclk = g_cfg.clk_source == DSPMAX_CLK_SRC_BCLK;
    const uint32_t khz = bclk ? 0u : tcxo_gpin_finish();
    if (!bclk) tcxo_gpin_start();
    const bool running = g_ext_mclk.ready;
    const uint32_t irq = save_and_disable_interrupts();
    const uint32_t now = timer_hw->timerawl;
    const uint32_t frames = audio_dma_rx_producer(&g_audio_dma);
    restore_interrupts(irq);
    const bool valid = bclk ? bclk_check(&g_ext_mclk, now, frames, detected, g_cfg.sample_rate_hz)
                            : ext_mclk_check(&g_ext_mclk, now, frames, khz, detected,
                                      g_cfg.sample_rate_hz, g_cfg.osr_factor);
    if (running && !valid) {
        if (g_ext_mclk.drift) ++g_drift_trips;
        relay_drop();
        audio_dma_stop_tx(&g_audio_dma);
        apply_dac_and_dma_reconfig_stopped(false);
    } else if (!running && valid) {
        audio_dma_rx_reset_read_ptr(&g_audio_dma);
        enable_all_pios_in_sync(g_cfg.dac_mode);
    }
}

bool audio_engine_poll_control(void) {
    if (!time_reached(g_next_ctrl_poll)) {
        return false;
    }
    g_next_ctrl_poll = make_timeout_time_ms(20);

    /* S/PDIF Auto-De-Emphasis & Auto-Fs aus Bi-Phase-Mark Decoder nachfuehren */
    dspmax_filter_set_deemph_state(spdif_rx_has_pre_emphasis(),
                                   g_cfg.sample_rate_hz * (uint32_t)g_cfg.osr_factor);
    if (g_cfg.input_source == DSPMAX_INPUT_SPDIF) {
        const uint32_t raw_spdif = spdif_rx_get_detected_fs_hz();
        const uint32_t snapped   = snap_measured_fs(raw_spdif);
        g_detected_fs_hz         = snapped;
        if (snapped != 0u && g_cfg.auto_fs && snapped != g_cfg.sample_rate_hz) {
            if (snapped == g_pending_fs_hz) {
                if (++g_pending_fs_streak >= 4u) {
                    g_pending_fs_streak = 0u;
                    audio_engine_set_sample_rate(snapped);
                    return true;
                }
            } else {
                g_pending_fs_hz     = snapped;
                g_pending_fs_streak = 1u;
            }
        } else {
            g_pending_fs_streak = 0u;
        }
        return false;
    }

    /* Frische Periodenmessungen aus PIO2 SM1 (LRCLK-Detektor) auslesen */
    uint64_t ticks_sum = 0ULL;
    uint32_t count     = 0u;
    while (!pio_sm_is_rx_fifo_empty(g_aux_pio, g_sm_lrclk_meas) && count < 16u) {
        const uint32_t raw   = pio_sm_get(g_aux_pio, g_sm_lrclk_meas);
        const uint32_t ticks = ~raw;
        if (ticks >= 400u && ticks <= 12000u) {
            ticks_sum += ticks;
            count++;
        }
    }

    if (count == 0u) {
        if (word_sync_selected()) word_sync_poll(0);
        if (g_no_lrclk_polls < 5u) {
            g_no_lrclk_polls++;
        } else {
            g_detected_fs_hz    = 0u;
            g_pending_fs_hz     = 0u;
            g_pending_fs_streak = 0u;
        }
        return false;
    }
    g_no_lrclk_polls = 0u;

    const uint64_t avg_cycles = (2ULL * (ticks_sum / count)) + 3ULL;
    const uint32_t raw_fs     = (uint32_t)((uint64_t)clock_get_hz(clk_sys) / avg_cycles);
    const uint32_t snapped    = snap_measured_fs(raw_fs);
    g_detected_fs_hz          = snapped;
    if (word_sync_selected()) word_sync_poll(snapped);

    if (snapped == 0u || !g_cfg.auto_fs || g_cfg.input_source != DSPMAX_INPUT_I2S_SLAVE) {
        g_pending_fs_streak = 0u;
        return false;
    }

    if (snapped == g_cfg.sample_rate_hz) {
        g_pending_fs_hz     = snapped;
        g_pending_fs_streak = 0u;
        return false;
    }

    if (snapped == g_pending_fs_hz) {
        if (++g_pending_fs_streak >= 4u) { /* 80 ms stabil -> sicherer Wechsel inkl. TCXO */
            g_pending_fs_streak = 0u;
            audio_engine_set_sample_rate(snapped);
            return true;
        }
    } else {
        g_pending_fs_hz     = snapped;
        g_pending_fs_streak = 1u;
    }
    return false;
}

void audio_engine_set_mute(bool muted) {
    g_muted = muted;
    if (muted) {
        relay_drop(); /* Mute sofort; Freigabe erst verzoegert ueber den Supervisor */
    }
}

bool audio_engine_flash_guard(bool begin) {
    if (begin) {
        g_flash_busy = true;
        relay_drop();
        g_muted = true;
        sleep_ms(100); /* 12-ms-Gain-Rampe sicher auf < -60 dB abklingen lassen */
        audio_dma_stop_tx(&g_audio_dma);
        pio_sm_set_enabled(g_dac_pio, g_sm_dac,      false);
        pio_sm_set_enabled(g_dac_pio, g_sm_dac_inv,  false);
        pio_sm_set_enabled(g_dac_pio, g_sm_ext_mclk, false);
        if (!g_hw_mclk_active) {
            pio_sm_set_enabled(g_rx_pio, g_sm_mclk, false);
        }
        pio_sm_set_enabled(g_dac_pio, g_sm_dem, false);
        return g_core1_ready && !rt02_pending(&g_right_job);
    } else {
        apply_dac_and_dma_reconfig_stopped(false);
        g_flash_busy = false;
        return true;
    }
}

// All reconfiguration runs on core 0 outside the DMA IRQ. A locked fault
// keeps the relay open until an explicit TX reconfiguration succeeds.
static bool supervise_tx(void) {
    static tx_recovery_t recovery;
    if (g_flash_busy) return false;
    if (word_sync_selected() && !g_ext_mclk.ready && g_audio_dma.guard.fault == TX_OK) return false;
    const tx_fault_t fault = audio_dma_poll_tx(&g_audio_dma);
    // A stopped word reference also stops DMA. Probe a fresh interval while muted
    // before charging the retry budget. A live clock keeps the normal guard.
    static bool probing;
    static uint32_t probe_start, probe_frames;
    bool clock_lost = false;
    if (fault == TX_NO_PROGRESS && word_sync_selected() && g_ext_mclk.ready && !recovery.locked) {
        if (!probing) {
            if (g_cfg.clk_source == DSPMAX_CLK_SRC_BCLK)
                probe_frames = audio_dma_rx_producer(&g_audio_dma);
            else tcxo_gpin_start();
            probe_start = timer_hw->timerawl;
            probing = true;
            return false;
        }
        if (timer_hw->timerawl - probe_start < 3000u) return false;
        clock_lost = g_cfg.clk_source == DSPMAX_CLK_SRC_BCLK
                   ? probe_frames == audio_dma_rx_producer(&g_audio_dma)
                   : tcxo_gpin_finish() == 0u;
    }
    probing = false;
    if (fault == TX_OK) {
        (void)tx_allow_restart(&recovery, TX_OK, timer_hw->timerawl);
        return true;
    }
    if (recovery.locked || rt02_pending(&g_right_job)) return false;

    relay_drop();
    audio_dma_stop_tx(&g_audio_dma);
    if (!clock_lost && !tx_allow_restart(&recovery, fault, timer_hw->timerawl)) {
        event_log_push(EVT_ERR, EVT_TX_LOCKED, fault);
        return false;
    }

    event_log_push(EVT_WARN, EVT_TX_RESTART, fault);
    const bool muted = g_muted;
    g_muted = true;
    g_reset_input = true; // Reset both channel histories and ramp up from zero.
    apply_dac_and_dma_reconfig_stopped(false);
    g_muted = muted;
    return false;
}

/* Supervisor: CPU-Last, Relais-Freigabe + Laufzeit-Events (nicht-zeitkritisch, Core 0 / main) */
void audio_engine_poll_supervisor(void) {
    /* 0. DSP-CPU-Last alle 250 ms aus IRQ-Busy-Zeit berechnen */
    const uint32_t now_us     = timer_hw->timerawl;
    const uint32_t elapsed_us = now_us - g_load_win_start_us;
    if (elapsed_us >= 250000u) {
        const uint32_t irq  = save_and_disable_interrupts();
        const uint32_t busy = g_dsp_busy_us_acc;
        g_dsp_busy_us_acc   = 0u;
        restore_interrupts(irq);
        g_load_win_start_us = now_us;
        uint32_t pct = (uint32_t)(((uint64_t)busy * 100ULL) / (uint64_t)elapsed_us);
        if (pct > 100u) {
            pct = 100u;
        }
        g_cpu_load_pct = (uint8_t)pct;
        perf_diag_roll_window();
    }

    if (!supervise_tx()) return;
    const bool siggen_on = (g_cfg.input_source == DSPMAX_INPUT_SIGGEN) &&
                           (g_siggen.cfg.wave != SIGGEN_WAVE_OFF);
    const bool is_i2s    = (g_cfg.input_source == DSPMAX_INPUT_I2S_SLAVE);
    const bool locked    = g_rx_locked;

    /* 1. FIFO-Fehler (koalesziert pro Aufruf, kein Event-Flooding) */
    const uint32_t ur = g_underruns;
    const uint32_t orr = g_overruns;
    if (ur != g_sup_underruns) {
        const uint32_t d = ur - g_sup_underruns;
        if (is_i2s && g_sup_fs_seen != 0u) {
            event_log_push(EVT_WARN, EVT_FIFO_UNDERRUN, (uint16_t)((d > 0xFFFFu) ? 0xFFFFu : d));
        }
        g_sup_underruns = ur;
    }
    if (orr != g_sup_overruns) {
        const uint32_t d = orr - g_sup_overruns;
        event_log_push(EVT_WARN, EVT_FIFO_OVERRUN, (uint16_t)((d > 0xFFFFu) ? 0xFFFFu : d));
        g_sup_overruns = orr;
    }

    /* 2. Lock-Uebergaenge & Signalverlust */
    if (is_i2s && locked && !g_sup_locked) {
        event_log_push(EVT_INFO, EVT_I2S_LOCKED, (uint16_t)audio_dma_rx_level_frames(&g_audio_dma));
    }
    g_sup_locked = locked;

    const uint32_t det_fs = g_detected_fs_hz;
    if (is_i2s && g_sup_fs_seen != 0u && det_fs == 0u) {
        event_log_push(EVT_WARN, EVT_I2S_LOST, 0u);
    }
    g_sup_fs_seen = is_i2s ? det_fs : 0u;

    /* 3. Relais: Freigabe erst nach RELAY_RELEASE_DELAY_MS stabilem Signal, Abfall sofort */
    const bool external = is_i2s || g_cfg.input_source == DSPMAX_INPUT_SPDIF;
    const bool sig_ok = !g_flash_busy && !g_muted && (siggen_on || (external && locked));
    if (!sig_ok) {
        if (g_relay_on && !g_muted && !g_flash_busy) {
            g_auto_muted = true;
            event_log_push(EVT_WARN, EVT_MUTE_AUTO, 1u);
        }
        if (g_relay_on) {
            relay_drop();
        }
        g_sig_ok_prev = false;
        return;
    }
    if (!g_sig_ok_prev) {
        g_sig_ok_prev  = true;
        g_sig_ok_since = make_timeout_time_ms(RELAY_RELEASE_DELAY_MS);
    }
    if (!g_relay_on && time_reached(g_sig_ok_since)) {
        uint32_t irq = save_and_disable_interrupts();
        if (g_audio_dma.guard.fault != TX_OK || !g_sig_ok_prev || (!siggen_on && !g_rx_locked)) {
            restore_interrupts(irq);
            return;
        }
        gpio_put(DSPMAX_MUTE_RELAY_PIN, true);
        g_relay_on = true;
        restore_interrupts(irq);
        if (g_auto_muted) {
            g_auto_muted = false;
            event_log_push(EVT_INFO, EVT_MUTE_AUTO, 0u);
        }
    }
}

void audio_engine_set_volume_step(uint8_t step) {
    if (step > DSPMAX_VOL_STEPS_MAX) {
        step = DSPMAX_VOL_STEPS_MAX;
    }
    uint32_t save = save_and_disable_interrupts();
    g_cfg.volume_step = step;
    if (step > 0u) {
        g_muted = false; /* Aufdrehen hebt Soft-Mute intuitiv auf */
    }
    restore_interrupts(save);
}

void audio_engine_adjust_volume(int8_t delta) {
    uint32_t save = save_and_disable_interrupts();
    int32_t next = (int32_t)g_cfg.volume_step + (int32_t)delta;
    if (next < 0) next = 0;
    if (next > (int32_t)DSPMAX_VOL_STEPS_MAX) next = (int32_t)DSPMAX_VOL_STEPS_MAX;
    g_cfg.volume_step = (uint8_t)next;
    if (delta > 0 && next > 0) {
        g_muted = false;
    }
    restore_interrupts(save);
}

void audio_engine_set_volume_db(float db) {
    if (db <= DSPMAX_VOL_MIN_DB) {
        audio_engine_set_volume_step(0u);
        return;
    }
    const float iso_db   = audio_engine_is_iso_headroom_active() ? DSPMAX_ISO_HEADROOM_DB : 0.0f;
    const float target_c = db - iso_db;
    if (target_c >= 0.0f) {
        audio_engine_set_volume_step(DSPMAX_VOL_STEPS_MAX);
        return;
    }
    uint8_t best_step = 1u;
    float   best_err  = 1e9f;
    for (uint32_t s = 1u; s <= DSPMAX_VOL_STEPS_MAX; ++s) {
        const float err = fabsf(g_volume[g_cfg.vol_curve].db[s] - target_c);
        if (err < best_err) {
            best_err  = err;
            best_step = (uint8_t)s;
        }
    }
    audio_engine_set_volume_step(best_step);
}

uint8_t audio_engine_get_volume_step(void) {
    uint32_t save = save_and_disable_interrupts();
    const uint8_t s = g_cfg.volume_step;
    restore_interrupts(save);
    return s;
}

float audio_engine_get_volume_db(void) {
    uint32_t save = save_and_disable_interrupts();
    const uint8_t s = (g_cfg.volume_step <= DSPMAX_VOL_STEPS_MAX)
                          ? g_cfg.volume_step
                          : DSPMAX_VOL_STEPS_MAX;
    float db = g_volume[g_cfg.vol_curve].db[s];
    if (s > 0u && is_iso_headroom_active(&g_cfg)) {
        db += DSPMAX_ISO_HEADROOM_DB;
    }
    restore_interrupts(save);
    return db;
}

bool audio_engine_is_iso_headroom_active(void) {
    uint32_t save = save_and_disable_interrupts();
    const bool active = is_iso_headroom_active(&g_cfg);
    restore_interrupts(save);
    return active;
}

void audio_engine_set_vol_curve(dspmax_vol_curve_t curve) {
    if ((unsigned)curve > DSPMAX_VOL_CURVE_LIN) {
        curve = DSPMAX_VOL_CURVE_PERC;
    }
    const uint32_t save = save_and_disable_interrupts();
    g_cfg.vol_curve = curve;
    restore_interrupts(save);
}

bool audio_engine_set_vol_ramp_ms(uint8_t ramp_ms) {
    if (ramp_ms != 12u && ramp_ms != 25u && ramp_ms != 50u) {
        return false;
    }
    uint32_t save = save_and_disable_interrupts();
    g_cfg.vol_ramp_ms    = ramp_ms;
    const uint32_t osr_fs_hz = g_cfg.sample_rate_hz * (uint32_t)g_cfg.osr_factor;
    restore_interrupts(save);
    rebuild_gain_alpha(osr_fs_hz, ramp_ms);
    return true;
}

void audio_engine_set_vol_pot_enabled(bool enabled) {
    const uint32_t save = save_and_disable_interrupts();
    g_cfg.vol_pot_enabled = enabled;
    restore_interrupts(save);
}

void audio_engine_set_vol_pot_filter(dspmax_pot_flt_t filter) {
    if ((uint8_t)filter > (uint8_t)DSPMAX_POT_FLT_STEEP) {
        filter = DSPMAX_POT_FLT_STEEP;
    }
    const uint32_t save = save_and_disable_interrupts();
    g_cfg.vol_pot_filter = filter;
    restore_interrupts(save);
}

void audio_engine_get_siggen_config(siggen_config_t *out_cfg) {
    uint32_t save = save_and_disable_interrupts();
    *out_cfg = g_siggen.cfg;
    restore_interrupts(save);
}

void audio_engine_idle_generator(void) {
    uint32_t save = save_and_disable_interrupts();
    siggen_set_wave(&g_siggen, SIGGEN_WAVE_OFF);
    restore_interrupts(save);
}

void audio_engine_set_siggen_wave(siggen_wave_t wave) {
    uint32_t save = save_and_disable_interrupts();
    siggen_set_wave(&g_siggen, wave);
    restore_interrupts(save);
    // Reconfiguring clocks can wait for DMA and Core 1. Never do so
    // inside the interrupt mask used to update the waveform.
    if (wave != SIGGEN_WAVE_OFF && g_cfg.input_source != DSPMAX_INPUT_SIGGEN)
        audio_engine_set_input(DSPMAX_INPUT_SIGGEN);
    else if (wave == SIGGEN_WAVE_OFF && g_cfg.input_source == DSPMAX_INPUT_SIGGEN)
        audio_engine_set_input(g_before_generator);
    save = save_and_disable_interrupts();
    dspmax_channel_reset_shaper(&g_ch_left);
    g_reset_right = true;
    restore_interrupts(save);
}

void audio_engine_set_siggen_freq(float freq_hz) {
    uint32_t save = save_and_disable_interrupts();
    siggen_set_freq(&g_siggen, freq_hz);
    restore_interrupts(save);
}

void audio_engine_set_siggen_level_db(float level_dbfs) {
    // pow() can exceed the remaining FIFO time. Compute outside the IRQ mask.
    siggen_t pending = {0};
    siggen_set_level_db(&pending, level_dbfs);
    uint32_t save = save_and_disable_interrupts();
    g_siggen.cfg.level_dbfs = pending.cfg.level_dbfs;
    g_siggen.amp_linear = pending.amp_linear;
    restore_interrupts(save);
}

void audio_engine_set_siggen_channel(siggen_channel_t ch) {
    uint32_t save = save_and_disable_interrupts();
    siggen_set_channel(&g_siggen, ch);
    restore_interrupts(save);
}

unsigned audio_engine_tx_history(tx_observation_t out[TX_TRACE_DEPTH]) {
    const tx_trace_t *trace = &g_audio_dma.trace;
    uint32_t irq = save_and_disable_interrupts();
    const uint32_t end = trace->next;
    const unsigned count = trace->count;
    restore_interrupts(irq);
    for (unsigned i = 0; i < count; ++i) {
        const uint32_t seq = end - 1u - i;
        irq = save_and_disable_interrupts();
        // A new event may have overwritten an old slot between copies.
        if (trace->next - seq > TX_TRACE_DEPTH) {
            restore_interrupts(irq);
            return i;
        }
        out[i] = trace->entry[seq % TX_TRACE_DEPTH];
        restore_interrupts(irq);
    }
    return count;
}

void audio_engine_get_status(audio_engine_status_t *out_status) {
    tcxo_status_t tcxo;
    tcxo_ctrl_get_status(&tcxo);

    uint32_t save = save_and_disable_interrupts();
    const bool spdif = g_cfg.input_source == DSPMAX_INPUT_SPDIF;
    const spdif_stream_t *stream = spdif_rx_state();
    const uint32_t rx_lvl = spdif ? stream->count : audio_dma_rx_level_frames(&g_audio_dma);
    out_status->spdif_status = stream->status;
    out_status->spdif_errors = stream->errors;
    const uint32_t fs_hz  = g_cfg.sample_rate_hz;
    const uint8_t  osr    = g_cfg.osr_factor;
    const dspmax_filter_mode_t flt = g_cfg.filter_mode;
    const dspmax_input_source_t in = g_cfg.input_source;
    const uint32_t blk_in = g_block_input_frames;

    out_status->rx_target = g_plan.target;
    out_status->tx_slots = g_plan.slots;
    out_status->tx_low = audio_dma_queue_low();
    out_status->tx_misses = audio_dma_queue_misses();
    out_status->dma_rx_level      = rx_lvl;
    out_status->dma_rx_capacity   = spdif ? SPDIF_CAPACITY : AUDIO_DMA_RX_RING_FRAMES;
    out_status->dma_rx_underruns  = spdif ? stream->underruns : g_underruns;
    out_status->dma_rx_overruns   = spdif ? stream->overruns : g_overruns;
    out_status->late_refills      = g_audio_dma.late_refills;
    out_status->core1_timeouts    = g_core1_timeouts;
    out_status->vcxo_trim_ppm     = g_vcxo.trim_ppm;
    out_status->detected_fs_hz    = g_detected_fs_hz;
    out_status->sync_drift_trips  = g_drift_trips;
    out_status->ext_tcxo_detected = tcxo.ext_tcxo_detected;
    out_status->hw_mclk_active    = g_hw_mclk_active;
    out_status->word_sync_ready    = audio_engine_sync_ready();
    out_status->rx_locked         = g_rx_locked;
    out_status->muted             = g_muted;
    out_status->relay_on          = g_relay_on;
    out_status->measured_tcxo_khz = word_sync_selected() ? g_ext_mclk.khz : tcxo.measured_gpin0_khz;
    out_status->clk_family = g_active_clk_family;
    out_status->cpu_load_pct      = g_cpu_load_pct;
    // IRQ masking blocks new submissions, but a late Core 1 can still be writing.
    const bool right_valid = !g_reset_right_hdcd && !rt02_pending(&g_right_job);
    out_status->hdcd_active       = hdcd_is_active(&g_ch_left.hdcd) ||
                                    (right_valid && hdcd_is_active(&g_ch_right.hdcd));
    out_status->hdcd_pe_active    = hdcd_is_pe_active(&g_ch_left.hdcd) ||
                                    (right_valid && hdcd_is_pe_active(&g_ch_right.hdcd));
    out_status->spdif_pre_emphasis= spdif_rx_has_pre_emphasis();
    out_status->deemph_active     = (g_cfg.deemph_mode == DSPMAX_DEEMPH_ON) ||
                                    (g_cfg.deemph_mode == DSPMAX_DEEMPH_AUTO && out_status->spdif_pre_emphasis);
    {
        const uint8_t gl = hdcd_get_gain_steps(&g_ch_left.hdcd);
        const uint8_t gr = right_valid ? hdcd_get_gain_steps(&g_ch_right.hdcd) : 0u;
        out_status->hdcd_gain_steps = (gl >= gr) ? gl : gr;
    }
    restore_interrupts(save);

    /* Ende-zu-Ende-Latenz in ms: De-Jitter-FIFO + FIR-Gruppenlaufzeit + TX-Ping-Pong/PIO */
    const uint32_t rx_tgt = audio_dma_get_rx_target_frames(&g_audio_dma);
    const float fifo_samples = (in == DSPMAX_INPUT_SIGGEN)
                                   ? 0.0f
                                   : (float)(out_status->rx_locked ? rx_lvl : rx_tgt);
    const float fir_samples  = dspmax_rate_delay(flt, osr, fs_hz);
    const float tx_samples   = ((float)g_plan.slots * (float)blk_in) + (8.0f / (float)((osr > 0u) ? osr : 1u));
    out_status->latency_ms   = (fs_hz > 0u)
                                   ? (1000.0f * (fifo_samples + fir_samples + tx_samples)) / (float)fs_hz
                                   : 0.0f;
}

uint8_t audio_engine_get_cpu_load_pct(void) {
    return g_cpu_load_pct;
}

static void peaks_u31_to_dbfs(uint32_t pk_l, uint32_t pk_r,
                              float *out_left_db, float *out_right_db) {
    const float min_db = -96.0f;
    if (out_left_db) {
        *out_left_db = (pk_l > 0u)
                           ? (20.0f * log10f((float)pk_l * (1.0f / 2147483648.0f)))
                           : min_db;
        if (*out_left_db < min_db) *out_left_db = min_db;
        if (*out_left_db > 0.0f)   *out_left_db = 0.0f;
    }
    if (out_right_db) {
        *out_right_db = (pk_r > 0u)
                            ? (20.0f * log10f((float)pk_r * (1.0f / 2147483648.0f)))
                            : min_db;
        if (*out_right_db < min_db) *out_right_db = min_db;
        if (*out_right_db > 0.0f)   *out_right_db = 0.0f;
    }
}

void audio_engine_read_peaks_dbfs(float *out_left_db, float *out_right_db) {
    uint32_t save = save_and_disable_interrupts();
    const uint32_t pk_l = g_peak_left_u31;
    const uint32_t pk_r = g_peak_right_u31;
    g_peak_left_u31  = 0u;
    g_peak_right_u31 = 0u;
    restore_interrupts(save);
    peaks_u31_to_dbfs(pk_l, pk_r, out_left_db, out_right_db);
}

void audio_engine_read_out_peaks_dbfs(float *out_left_db, float *out_right_db) {
    uint32_t save = save_and_disable_interrupts();
    const uint32_t pk_l = g_out_peak_left_u31;
    const uint32_t pk_r = g_out_peak_right_u31;
    g_out_peak_left_u31  = 0u;
    g_out_peak_right_u31 = 0u;
    restore_interrupts(save);
    peaks_u31_to_dbfs(pk_l, pk_r, out_left_db, out_right_db);
}

uint32_t audio_engine_get_menu_hold_ms(void) {
    return 100u * g_cfg.menu_hold_100ms;
}

void audio_engine_set_menu_hold_100ms(uint8_t ticks) {
    if (ticks >= DSPMAX_MENU_HOLD_MIN_100MS && ticks <= DSPMAX_MENU_HOLD_MAX_100MS) {
        g_cfg.menu_hold_100ms = ticks;
    }
}

void audio_engine_set_display(uint8_t brightness, uint16_t dim_timeout_s, bool burnin_prot) {
    if (brightness < 10u)  brightness = 10u;
    if (brightness > 100u) brightness = 100u;
    uint32_t save = save_and_disable_interrupts();
    g_cfg.oled_brightness    = brightness;
    g_cfg.oled_dim_timeout_s = dim_timeout_s;
    g_cfg.oled_burnin_prot   = burnin_prot;
    restore_interrupts(save);
}

void audio_engine_set_hdcd_mode(dspmax_hdcd_mode_t mode) {
    if ((uint8_t)mode > (uint8_t)DSPMAX_HDCD_PMD100) {
        mode = DSPMAX_HDCD_AUTO;
    }
    uint32_t save = save_and_disable_interrupts();
    g_cfg.hdcd_mode = mode;
    if (mode == DSPMAX_HDCD_OFF) {
        hdcd_channel_init(&g_ch_left.hdcd);
        g_reset_right_hdcd = true;
    }
    restore_interrupts(save);
}

void audio_engine_set_deemph_mode(dspmax_deemph_mode_t mode) {
    if ((uint8_t)mode > (uint8_t)DSPMAX_DEEMPH_AUTO) {
        mode = DSPMAX_DEEMPH_AUTO;
    }
    uint32_t save = save_and_disable_interrupts();
    g_cfg.deemph_mode = mode;
    dspmax_filter_set_deemph_state(spdif_rx_has_pre_emphasis(),
                                   g_cfg.sample_rate_hz * (uint32_t)g_cfg.osr_factor);
    restore_interrupts(save);
}

void audio_engine_set_invert_phase(bool invert) {
    uint32_t save = save_and_disable_interrupts();
    g_cfg.invert_phase = invert;
    restore_interrupts(save);
}

void audio_engine_set_balance_half_db(int8_t half_db) {
    if (half_db < -6) half_db = -6;
    if (half_db >  6) half_db =  6;
    uint32_t save = save_and_disable_interrupts();
    g_cfg.balance_half_db = half_db;
    restore_interrupts(save);
}

void audio_engine_set_dc_blocker(bool enabled) {
    uint32_t save = save_and_disable_interrupts();
    g_cfg.dc_blocker = enabled;
    restore_interrupts(save);
}

void audio_engine_set_crossfeed(bool enabled) {
    uint32_t save = save_and_disable_interrupts();
    g_cfg.crossfeed = enabled;
    g_xfeed_lp_l    = 0;
    g_xfeed_lp_r    = 0;
    restore_interrupts(save);
}

void audio_engine_set_meter_mode(dspmax_meter_mode_t mode) {
    uint32_t save = save_and_disable_interrupts();
    g_cfg.oled_meter_mode = (mode == DSPMAX_METER_SPECTRUM) ? DSPMAX_METER_SPECTRUM : DSPMAX_METER_VU;
    restore_interrupts(save);
}

void audio_engine_read_fft_samples(int16_t *out_256) {
    if (!out_256) {
        return;
    }
    for (uint32_t attempt = 0u; attempt < 4u; ++attempt) {
        const uint32_t wr = g_fft_wr_idx;
        __dmb();
        for (uint32_t i = 0u; i < 256u; ++i) {
            const uint32_t idx = (wr + i) & 255u;
            out_256[i] = (int16_t)(((int32_t)g_fft_ring_l[idx] + (int32_t)g_fft_ring_r[idx]) >> 1);
        }
        __dmb();
        if (g_fft_wr_idx == wr) {
            break;
        }
    }
}

void audio_engine_read_fft_stereo(int16_t *out_l_256, int16_t *out_r_256) {
    if (!out_l_256 || !out_r_256) {
        return;
    }
    for (uint32_t attempt = 0u; attempt < 4u; ++attempt) {
        const uint32_t wr = g_fft_wr_idx;
        __dmb();
        for (uint32_t i = 0u; i < 256u; ++i) {
            const uint32_t idx = (wr + i) & 255u;
            out_l_256[i] = g_fft_ring_l[idx];
            out_r_256[i] = g_fft_ring_r[idx];
        }
        __dmb();
        if (g_fft_wr_idx == wr) {
            break;
        }
    }
}

void audio_engine_read_out_fft_stereo(int16_t *out_l_256, int16_t *out_r_256) {
    if (!out_l_256 || !out_r_256) {
        return;
    }
    for (uint32_t attempt = 0u; attempt < 4u; ++attempt) {
        const uint32_t wr = g_out_fft_wr_idx;
        __dmb();
        for (uint32_t i = 0u; i < 256u; ++i) {
            const uint32_t idx = (wr + i) & 255u;
            out_l_256[i] = g_out_fft_ring_l[idx];
            out_r_256[i] = g_out_fft_ring_r[idx];
        }
        __dmb();
        if (g_out_fft_wr_idx == wr) {
            break;
        }
    }
}
