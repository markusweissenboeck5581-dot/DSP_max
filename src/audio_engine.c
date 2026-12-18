/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax - Audio-Engine (PIO0 RX/MCLK, PIO1 DAC-TX, PIO2 DEM/LRCLK, Dual-Core FIR)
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
#include "soft_vcxo.h"
#include "fir_filter.h"
#include "tcxo_ctrl.h"
#include "event_log.h"
#include "perf_diag.h"

#include "i2s_slave_in.pio.h"
#include "mclk_out.pio.h"
#include "dac_out_burrbrown.pio.h"
#include "dac_out_tda1387_bal.pio.h"
#include "dac_out_tda_sim.pio.h"
#include "dac_out_tda_sim_bal_n.pio.h"
#include "dac_out_tda1541_staggered.pio.h"
#include "dem_clk_out.pio.h"
#include "lrclk_measure.pio.h"

/* ============================================================================
 * Modul-interner Zustand
 * ============================================================================ */
static dspmax_runtime_config_t g_cfg;
static bool                    g_user_dither_pref = true; /* Merkt sich Nutzer-Wunsch vor 2nd-Order-Override */

/* Explizite Multicore-Blockuebergabe (Core 0 -> Core 1, synchronisiert via FIFO + __dmb()) */
typedef struct {
    dspmax_runtime_config_t cfg;
    uint32_t                input_frames;
    int32_t                 target_gain_q31;
    int32_t                 gain_alpha_q31;
} core1_block_job_t;

static volatile core1_block_job_t g_block_job;
static volatile bool              g_core1_ready        = false;
static uint32_t                   g_block_input_frames = 4u;
static uint32_t                   g_block_osr_samples  = 32u;
static int32_t                    g_gain_alpha_q31     = 1;

static volatile bool     g_muted     = false;
static volatile bool     g_rx_locked = false;
static volatile uint32_t g_underruns = 0u;
static volatile uint32_t g_overruns  = 0u;

/* Leichtgewichtige DSP-CPU-Lastmessung (1-us-Hardwaretimer, 250-ms-Fenster) */
static volatile uint32_t g_dsp_busy_us_acc   = 0u;
static volatile uint8_t  g_cpu_load_pct      = 0u;
static uint32_t          g_load_win_start_us = 0u;

/* Hardware-Mute-Relais-Supervisor (laeuft in main() ueber audio_engine_poll_supervisor) */
#define RELAY_RELEASE_DELAY_MS  300u    /* Signal muss so lange stabil sein vor Relais-Freigabe */
static volatile bool     g_flash_busy     = false;
static bool              g_relay_on       = false;
static bool              g_sig_ok_prev    = false;
static bool              g_auto_muted     = false;
static absolute_time_t   g_sig_ok_since;
static uint32_t          g_sup_underruns  = 0u;
static uint32_t          g_sup_overruns   = 0u;
static bool              g_sup_locked     = false;
static uint32_t          g_sup_fs_seen    = 0u;

/* Relais sofort oeffnen (vor jeder Rekonfiguration / bei Mute / Flash-Zugriff) */
static void relay_drop(void) {
    gpio_put(DSPMAX_MUTE_RELAY_PIN, false);
    g_relay_on    = false;
    g_sig_ok_prev = false;
}

/* Q0.31 Psychoakustik-Lautstaerke-LUT (berechnet aus 64-Bit double C-inf Kurve)
 * sowie hard-wired -4,0 dB Intersample-Over-Headroom bei aktivem 4x/8x Oversampling */
static int32_t g_vol_gain_q31_lut[DSPMAX_VOL_STEPS_MAX + 1u];
static float   g_vol_db_lut[DSPMAX_VOL_STEPS_MAX + 1u];
static int32_t g_iso_headroom_q31 = INT32_MAX;

static inline bool __not_in_flash_func(is_iso_headroom_active)(const dspmax_runtime_config_t *cfg) {
    return (cfg->osr_factor > DSPMAX_OSR_1X) && (cfg->filter_mode != DSPMAX_FILTER_NOS);
}

/* Rebuilds the Q0.31 & dB volume lookup tables on Core 0 outside DMA_IRQ_0 */
static void rebuild_volume_lut(dspmax_vol_curve_t curve) {
    int32_t tmp_q31[DSPMAX_VOL_STEPS_MAX + 1u];
    float   tmp_db[DSPMAX_VOL_STEPS_MAX + 1u];

    tmp_q31[0] = 0;
    tmp_db[0]  = -120.0f;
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
        tmp_db[s]  = (float)db;
        tmp_q31[s] = (int32_t)(lin * 2147483647.0);
    }
    tmp_db[DSPMAX_VOL_STEPS_MAX]  = 0.0f;
    tmp_q31[DSPMAX_VOL_STEPS_MAX] = INT32_MAX;

    const uint32_t save = save_and_disable_interrupts();
    memcpy(g_vol_db_lut, tmp_db, sizeof(g_vol_db_lut));
    memcpy(g_vol_gain_q31_lut, tmp_q31, sizeof(g_vol_gain_q31_lut));
    restore_interrupts(save);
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

static audio_dma_t            g_audio_dma;
static soft_vcxo_t            g_vcxo;
static siggen_t               g_siggen;
static dspmax_channel_state_t g_ch_left;
static dspmax_channel_state_t g_ch_right;

static int32_t g_in_right_blk[DSPMAX_MAX_INPUT_FRAMES];
static int32_t g_out_left_blk[DSPMAX_MAX_OSR_SAMPLES];
static int32_t g_out_right_blk[DSPMAX_MAX_OSR_SAMPLES];

/* PIO0: I2S-Slave RX (SM0) + MCLK-Fallback (SM1) | PIO1: DAC-TX (SM0 + optional SM1) */
static PIO  g_rx_pio       = pio0;
static uint g_sm_i2s_in    = 0u;
static uint g_sm_mclk      = 1u;
static uint g_mclk_prog_off = 0u;
static bool g_hw_mclk_active = false;

static PIO  g_dac_pio      = pio1;
static uint g_sm_dac       = 0u;
static uint g_sm_dac_inv   = 1u;
static const pio_program_t *g_dac_prog     = NULL;
static uint g_dac_prog_off = 0u;
static const pio_program_t *g_dac_inv_prog = NULL;
static uint g_dac_inv_off  = 0u;

/* PIO2: Dual DEM-Oszillator (SM0 auf GPIO 10/11) + LRCLK-Samplerate-Detektor (SM1 auf GPIO 3) */
static PIO  g_dem_pio        = pio2;
static uint g_sm_dem         = 0u;
static uint g_sm_lrclk_meas  = 1u;
static uint g_dem_prog_off   = 0u;

/* Nicht-zeitkritischer Auto-Fs-Detektor (laeuft in main() ueber audio_engine_poll_control) */
static uint32_t        g_detected_fs_hz     = 0u;
static uint32_t        g_pending_fs_hz      = 0u;
static uint8_t         g_pending_fs_streak  = 0u;
static uint8_t         g_no_lrclk_polls     = 0u;
static absolute_time_t g_next_ctrl_poll;
static dspmax_clk_family_t g_active_clk_family = DSPMAX_CLK_FAMILY_44K;

/* Spread-DEM (+/- 10 Hz sinusfoermige Modulation im Takt der Sample-Rate) */
#define DEM_SPREAD_LUT_SIZE   256u
#define DEM_SPREAD_DEVIAT_HZ  10.0f
#define DEM_SPREAD_MOD_HZ     2.0f
static float g_dem_sin_lut[DEM_SPREAD_LUT_SIZE];
static float g_dem_base_hz      = 0.0f;
static float g_dem_spread_phase = 0.0f;

static uint32_t g_vcxo_frame_acc = 0u;

/* ============================================================================
 * Format- & OSR-Metadaten fuer alle 9 DAC-Modi
 * ============================================================================ */
static uint8_t dac_mode_default_bits(dspmax_dac_mode_t mode) {
    switch (mode) {
        case DSPMAX_DAC_BURRBROWN_24:    return 24u;
        case DSPMAX_DAC_BURRBROWN_20:    return 20u;
        case DSPMAX_DAC_BURRBROWN_18:    return 18u;
        case DSPMAX_DAC_BURRBROWN_16:    return 16u;
        case DSPMAX_DAC_TDA1387_BAL:     return 16u;
        case DSPMAX_DAC_TDA1541_SIM:     return 16u;
        case DSPMAX_DAC_TDA1541_SIM_BAL: return 16u;
        case DSPMAX_DAC_TDA1540:         return 14u;
        case DSPMAX_DAC_TDA1541_STAG:    return 16u;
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

uint8_t audio_engine_max_osr_for(dspmax_dac_mode_t mode, uint32_t fs_hz) {
    (void)mode;
    /* Alle 9 DAC-Modi (inkl. TDA1387 BAL bis 18,4 MHz BCK): Ziel-Ausgangsrate 352,8 / 384 kHz:
     *   44,1/48 kHz -> 8x | 88,2/96 kHz -> 4x | 176,4/192 kHz -> 2x */
    if (fs_hz <= 48000u) return DSPMAX_OSR_8X;
    if (fs_hz <= 96000u) return DSPMAX_OSR_4X;
    return DSPMAX_OSR_2X;
}

static uint32_t input_frames_for_osr(uint8_t osr) {
    /* 8x -> 4 Frames (32 OSR-Samples), 4x -> 4 (16), 2x -> 4 (8), 1x -> 8 (8).
     * Jede OSR-Sample-Anzahl ist ein Vielfaches von 8 -> exakte 32-Bit-DMA-Worte
     * fuer alle Bitbreiten (24, 20, 18, 16 und 14 Bit)! */
    return (osr == DSPMAX_OSR_1X) ? 8u : 4u;
}

static uint32_t dac_mode_cycles_per_sample(dspmax_dac_mode_t mode) {
    switch (mode) {
        case DSPMAX_DAC_BURRBROWN_24:    return dac_out_burrbrown_cycles_per_sample(24u);
        case DSPMAX_DAC_BURRBROWN_20:    return dac_out_burrbrown_cycles_per_sample(20u);
        case DSPMAX_DAC_BURRBROWN_18:    return dac_out_burrbrown_cycles_per_sample(18u);
        case DSPMAX_DAC_BURRBROWN_16:    return dac_out_burrbrown_cycles_per_sample(16u);
        case DSPMAX_DAC_TDA1387_BAL:     return DAC_OUT_TDA1387_BAL_CYCLES_PER_SAMPLE;
        case DSPMAX_DAC_TDA1541_SIM:     return dac_out_tda_sim_cycles_per_sample(16u);
        case DSPMAX_DAC_TDA1541_SIM_BAL: return dac_out_tda_sim_cycles_per_sample(16u);
        case DSPMAX_DAC_TDA1540:         return dac_out_tda_sim_cycles_per_sample(14u);
        case DSPMAX_DAC_TDA1541_STAG:    return DAC_OUT_TDA1541_STAGGERED_CYCLES_PER_SAMPLE;
        default:                         return dac_out_burrbrown_cycles_per_sample(24u);
    }
}

static uint32_t dac_mode_tx_block_words(dspmax_dac_mode_t mode, uint32_t osr_samples) {
    uint32_t bits_per_sample;
    switch (mode) {
        case DSPMAX_DAC_BURRBROWN_24:    bits_per_sample = 48u; break;
        case DSPMAX_DAC_BURRBROWN_20:    bits_per_sample = 40u; break;
        case DSPMAX_DAC_BURRBROWN_18:    bits_per_sample = 36u; break;
        case DSPMAX_DAC_TDA1387_BAL:     bits_per_sample = 64u; break;
        case DSPMAX_DAC_TDA1540:         bits_per_sample = 28u; break;
        default:                         bits_per_sample = 32u; break;
    }
    return (osr_samples * bits_per_sample) / 32u;
}

/* ============================================================================
 * Schnelles SWAR-Morton-Bit-Interleaving & MSB-first Bitstream-Packer (im RAM)
 * ============================================================================ */
static inline uint32_t __not_in_flash_func(spread16)(uint32_t x) {
    x &= 0x0000FFFFu;
    x = (x | (x << 8)) & 0x00FF00FFu;
    x = (x | (x << 4)) & 0x0F0F0F0Fu;
    x = (x | (x << 2)) & 0x33333333u;
    x = (x | (x << 1)) & 0x55555555u;
    return x;
}

typedef struct {
    uint32_t *out;
    uint32_t  idx;
    uint64_t  acc;
    uint32_t  bits;
} bitwriter_t;

static inline void __not_in_flash_func(bw_push)(bitwriter_t *bw, uint32_t val, uint32_t nbits) {
    bw->acc   = (bw->acc << nbits) | ((uint64_t)val & ((1ULL << nbits) - 1ULL));
    bw->bits += nbits;
    if (bw->bits >= 32u) {
        bw->bits -= 32u;
        bw->out[bw->idx++] = (uint32_t)(bw->acc >> bw->bits);
    }
}

static void __not_in_flash_func(pack_osr_block_for_dac)(
    dspmax_dac_mode_t mode,
    uint32_t osr_samples,
    const int32_t *l_samples,
    const int32_t *r_samples,
    uint32_t *block)
{
    switch (mode) {
        case DSPMAX_DAC_BURRBROWN_24: {
            uint32_t w = 0u;
            for (uint32_t s = 0; s < osr_samples; s += 2u) {
                const uint32_t ul0 = (uint32_t)l_samples[s]      & 0x00FFFFFFu;
                const uint32_t ur0 = (uint32_t)r_samples[s]      & 0x00FFFFFFu;
                const uint32_t ul1 = (uint32_t)l_samples[s + 1u] & 0x00FFFFFFu;
                const uint32_t ur1 = (uint32_t)r_samples[s + 1u] & 0x00FFFFFFu;

                const uint32_t s0_hi = spread16(ul0 >> 8)    | (spread16(ur0 >> 8)    << 1);
                const uint32_t s0_lo = spread16(ul0 & 0xFFu) | (spread16(ur0 & 0xFFu) << 1);
                const uint32_t s1_hi = spread16(ul1 >> 8)    | (spread16(ur1 >> 8)    << 1);
                const uint32_t s1_lo = spread16(ul1 & 0xFFu) | (spread16(ur1 & 0xFFu) << 1);

                block[w++] = s0_hi;
                block[w++] = (s0_lo << 16) | (s1_hi >> 16);
                block[w++] = (s1_hi << 16) | s1_lo;
            }
            break;
        }

        case DSPMAX_DAC_BURRBROWN_20: {
            bitwriter_t bw = { .out = block, .idx = 0u, .acc = 0ULL, .bits = 0u };
            for (uint32_t s = 0; s < osr_samples; ++s) {
                const uint32_t ul  = (uint32_t)l_samples[s] & 0x00FFFFFFu;
                const uint32_t ur  = (uint32_t)r_samples[s] & 0x00FFFFFFu;
                const uint32_t hi  = spread16(ul >> 8) | (spread16(ur >> 8) << 1);
                const uint32_t lo8 = spread16((ul >> 4) & 0xFu) | (spread16((ur >> 4) & 0xFu) << 1);
                bw_push(&bw, hi,  32u);
                bw_push(&bw, lo8, 8u);
            }
            break;
        }

        case DSPMAX_DAC_BURRBROWN_18: {
            bitwriter_t bw = { .out = block, .idx = 0u, .acc = 0ULL, .bits = 0u };
            for (uint32_t s = 0; s < osr_samples; ++s) {
                const uint32_t ul  = (uint32_t)l_samples[s] & 0x00FFFFFFu;
                const uint32_t ur  = (uint32_t)r_samples[s] & 0x00FFFFFFu;
                const uint32_t hi  = spread16(ul >> 8) | (spread16(ur >> 8) << 1);
                const uint32_t lo4 = spread16((ul >> 6) & 0x3u) | (spread16((ur >> 6) & 0x3u) << 1);
                bw_push(&bw, hi,  32u);
                bw_push(&bw, lo4, 4u);
            }
            break;
        }

        case DSPMAX_DAC_BURRBROWN_16:
        case DSPMAX_DAC_TDA1541_STAG: {
            for (uint32_t s = 0; s < osr_samples; ++s) {
                const uint32_t ul = ((uint32_t)l_samples[s] >> 8) & 0xFFFFu;
                const uint32_t ur = ((uint32_t)r_samples[s] >> 8) & 0xFFFFu;
                block[s] = spread16(ul) | (spread16(ur) << 1);
            }
            break;
        }

        case DSPMAX_DAC_TDA1387_BAL: {
            /* TDA1387 Dual-Mono Balanced I2S: Wort 0 = Morton(+L,+R), Wort 1 = Morton(!L,!R) */
            for (uint32_t s = 0; s < osr_samples; ++s) {
                const uint32_t ul = ((uint32_t)l_samples[s] >> 8) & 0xFFFFu;
                const uint32_t ur = ((uint32_t)r_samples[s] >> 8) & 0xFFFFu;
                const uint32_t w0 = spread16(ul) | (spread16(ur) << 1);
                block[2u * s]      = w0;
                block[2u * s + 1u] = ~w0;
            }
            break;
        }

        case DSPMAX_DAC_TDA1541_SIM:
        case DSPMAX_DAC_TDA1541_SIM_BAL: {
            /* TDA1541 Simultaneous / Balanced: 16-Bit OFFSET BINARY (MSB invertiert!).
             * Im BAL-Modus spiegelt audio_dma automatisch ~block in den !DATA-Kanal. */
            for (uint32_t s = 0; s < osr_samples; ++s) {
                const uint32_t ul = (((uint32_t)l_samples[s] >> 8) & 0xFFFFu) ^ 0x8000u;
                const uint32_t ur = (((uint32_t)r_samples[s] >> 8) & 0xFFFFu) ^ 0x8000u;
                block[s] = spread16(ul) | (spread16(ur) << 1);
            }
            break;
        }

        case DSPMAX_DAC_TDA1540: {
            /* TDA1540: 14-Bit OFFSET BINARY (MSB invertiert -> Bit 13!), 28 Bit / Sample */
            bitwriter_t bw = { .out = block, .idx = 0u, .acc = 0ULL, .bits = 0u };
            for (uint32_t s = 0; s < osr_samples; ++s) {
                const uint32_t ul = (((uint32_t)l_samples[s] >> 10) & 0x3FFFu) ^ 0x2000u;
                const uint32_t ur = (((uint32_t)r_samples[s] >> 10) & 0x3FFFu) ^ 0x2000u;
                const uint32_t w28 = spread16(ul) | (spread16(ur) << 1);
                bw_push(&bw, w28, 28u);
            }
            break;
        }
    }
}

static inline void __not_in_flash_func(volatile_write_cfg)(
    volatile dspmax_runtime_config_t *dst,
    const dspmax_runtime_config_t *src) {
    const volatile uint8_t *s = (const uint8_t *)src;
    volatile uint8_t       *d = (volatile uint8_t *)dst;
    for (uint32_t i = 0u; i < (uint32_t)sizeof(*src); ++i) {
        d[i] = s[i];
    }
}

static inline void __not_in_flash_func(volatile_read_cfg)(
    dspmax_runtime_config_t *dst,
    const volatile dspmax_runtime_config_t *src) {
    const volatile uint8_t *s = (const volatile uint8_t *)src;
    uint8_t                *d = (uint8_t *)dst;
    for (uint32_t i = 0u; i < (uint32_t)sizeof(*dst); ++i) {
        d[i] = s[i];
    }
}

/* ============================================================================
 * Core-1-Worker (im RAM): Rechnet Rechts-Block parallel zu Core 0
 * ============================================================================ */
static void __not_in_flash_func(core1_right_channel_worker)(void) {
    /* Ausschliesslich RAM-Code (inkl. _inline-FIFO-Zugriffe), damit Core 1 waehrend
     * eines Flash-Erase/Program (XIP aus) gefahrlos in der FIFO-Warteschleife verharrt. */
    perf_diag_init_core(1u);
    g_core1_ready = true;
    __sev();
    while (true) {
        (void)multicore_fifo_pop_blocking_inline();
        __dmb();

        dspmax_runtime_config_t local_cfg;
        volatile_read_cfg(&local_cfg, &g_block_job.cfg);

        const uint32_t frames     = g_block_job.input_frames;
        const uint32_t osr        = (uint32_t)local_cfg.osr_factor;
        const int32_t  tgain_q31  = g_block_job.target_gain_q31;
        const int32_t  galpha_q31 = g_block_job.gain_alpha_q31;

#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_c1_0 = perf_diag_now_c1();
#endif
        for (uint32_t f = 0; f < frames; ++f) {
            dspmax_process_sample(&g_ch_right,
                                  g_in_right_blk[f],
                                  &local_cfg,
                                  tgain_q31,
                                  galpha_q31,
                                  &g_out_right_blk[f * osr]);
        }
#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_c1_1 = perf_diag_now_c1();
        perf_diag_record_c1(perf_diag_delta_cycles(g_perf_diag.timer_src[1], t_c1_0, t_c1_1));
#endif
        __dmb();
        multicore_fifo_push_blocking_inline(1u);
    }
}

/* ============================================================================
 * DMA_IRQ_0-Callback (im RAM): Fuellt den freien TX-Block
 * ============================================================================ */
static void __not_in_flash_func(audio_tx_block_fill_inner)(uint32_t *block, uint32_t block_words) {
    (void)block_words;
    const dspmax_runtime_config_t block_cfg = g_cfg;
    const uint32_t osr    = (uint32_t)block_cfg.osr_factor;
    const uint32_t frames = g_block_input_frames;
    const uint32_t osr_n  = g_block_osr_samples;
    const bool use_siggen = (block_cfg.input_source == DSPMAX_INPUT_SIGGEN) &&
                            (g_siggen.cfg.wave != SIGGEN_WAVE_OFF);

    static const int32_t k_zero[DSPMAX_MAX_OSR_SAMPLES] = { 0 };

    if (!use_siggen) {
        const uint32_t level = audio_dma_rx_level_frames(&g_audio_dma);

        /* 1. Pre-Fill-Phase: digitale Stille ausgeben (Offset Binary = Mittenpegel!) */
        if (!g_rx_locked) {
            pack_osr_block_for_dac(block_cfg.dac_mode, osr_n, k_zero, k_zero, block);
            if (level >= g_audio_dma.rx_target_frames) {
                g_rx_locked = true;
                soft_vcxo_reset(&g_vcxo);
            }
            return;
        }

        /* 2. Underrun- / Overrun-Erkennung -> sauberer Re-Lock (32-KB Hardware-Ring) */
        if (level < frames || level > (AUDIO_DMA_RX_RING_FRAMES - 16u)) {
            if (level < frames) {
                g_underruns++;
                perf_diag_record_rx_fifo_err(false);
            } else {
                g_overruns++;
                perf_diag_record_rx_fifo_err(true);
            }
            g_rx_locked = false;
            audio_dma_rx_reset_read_ptr(&g_audio_dma);
            soft_vcxo_reset(&g_vcxo);
            pack_osr_block_for_dac(block_cfg.dac_mode, osr_n, k_zero, k_zero, block);
            return;
        }
    }

    /* 3. Stereo-Frames aus Signalgenerator ODER RX-Ring lesen */
    int32_t in_left_blk[DSPMAX_MAX_INPUT_FRAMES];
    for (uint32_t f = 0; f < frames; ++f) {
        int32_t l, r;
        if (use_siggen) {
            siggen_next_frame(&g_siggen, &l, &r);
        } else {
            audio_dma_rx_read_frame(&g_audio_dma, &l, &r);
        }
        in_left_blk[f]    = l;
        g_in_right_blk[f] = r;
    }

    /* Q0.31 Ziel-Gain (Volume + Soft-Mute + hard-wired -4 dB ISO-Headroom bei OSR) */
    const uint8_t vstep     = (block_cfg.volume_step <= DSPMAX_VOL_STEPS_MAX)
                                  ? block_cfg.volume_step
                                  : DSPMAX_VOL_STEPS_MAX;
    int32_t       tgain_q31 = 0;
    if (!g_muted) {
        const int32_t base_q31 = g_vol_gain_q31_lut[vstep];
        tgain_q31 = is_iso_headroom_active(&block_cfg)
                        ? (int32_t)(((int64_t)base_q31 * (int64_t)g_iso_headroom_q31) >> 31)
                        : base_q31;
    }
    const int32_t galpha_q31 = g_gain_alpha_q31;

    /* 4. Core 1 (Rechts) wecken, Core 0 (Links) parallel rechnen (Fallback auf Core 0 falls Core 1 nicht bereit) */
    if (g_core1_ready) {
        volatile_write_cfg(&g_block_job.cfg, &block_cfg);
        g_block_job.input_frames    = frames;
        g_block_job.target_gain_q31 = tgain_q31;
        g_block_job.gain_alpha_q31  = galpha_q31;

        __dmb();
        multicore_fifo_push_blocking_inline(1u);

#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_c0_0 = perf_diag_now_c0();
#endif
        for (uint32_t f = 0; f < frames; ++f) {
            dspmax_process_sample(&g_ch_left,
                                  in_left_blk[f],
                                  &block_cfg,
                                  tgain_q31,
                                  galpha_q31,
                                  &g_out_left_blk[f * osr]);
        }
#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_c0_1 = perf_diag_now_c0();
        perf_diag_record_c0(PERF_M_CORE0_DSP,
                            perf_diag_delta_cycles(g_perf_diag.timer_src[0], t_c0_0, t_c0_1));
        const uint32_t t_w0 = perf_diag_now_c0();
#endif
        (void)multicore_fifo_pop_blocking_inline();
#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_w1 = perf_diag_now_c0();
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
                                  tgain_q31,
                                  galpha_q31,
                                  &g_out_left_blk[f * osr]);
            dspmax_process_sample(&g_ch_right,
                                  g_in_right_blk[f],
                                  &block_cfg,
                                  tgain_q31,
                                  galpha_q31,
                                  &g_out_right_blk[f * osr]);
        }
#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_c0_1 = perf_diag_now_c0();
        perf_diag_record_c0(PERF_M_CORE0_DSP,
                            perf_diag_delta_cycles(g_perf_diag.timer_src[0], t_c0_0, t_c0_1));
#endif
    }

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

    /* 6. Soft-VCXO nur bei externer asynchroner Quelle alle 16 Input-Frames nachfuehren
     *    (reagiert < 0,4 ms fuer stabilen 64-Frame Low-Latency-FIFO) */
    if (!use_siggen) {
        g_vcxo_frame_acc += frames;
        if (g_vcxo_frame_acc >= 16u) {
            g_vcxo_frame_acc -= 16u;
#if DSPMAX_ENABLE_PERF_DIAG
            const uint32_t t_vx0 = perf_diag_now_c0();
#endif
            soft_vcxo_update(&g_vcxo, audio_dma_rx_level_error(&g_audio_dma));
#if DSPMAX_ENABLE_PERF_DIAG
            const uint32_t t_vx1 = perf_diag_now_c0();
            perf_diag_record_c0(PERF_M_SOFT_VCXO,
                                perf_diag_delta_cycles(g_perf_diag.timer_src[0], t_vx0, t_vx1));
#endif
        }
    }

    /* 7. Spread-DEM (+/- 10 Hz SIN- oder COS-Modulation im Takt der Sample-Rate) */
    if (block_cfg.dem_spread != DSPMAX_DEM_SPREAD_OFF &&
        block_cfg.dem_mode   != DSPMAX_DEM_OFF &&
        g_dem_base_hz > 20.0f &&
        block_cfg.sample_rate_hz > 0u) {
#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_dm0 = perf_diag_now_c0();
#endif
        g_dem_spread_phase += ((float)frames * DEM_SPREAD_MOD_HZ) / (float)block_cfg.sample_rate_hz;
        if (g_dem_spread_phase >= 1.0f) {
            g_dem_spread_phase -= 1.0f;
        }
        const uint32_t base_idx = (uint32_t)(g_dem_spread_phase * (float)DEM_SPREAD_LUT_SIZE);
        const uint32_t off      = (block_cfg.dem_spread == DSPMAX_DEM_SPREAD_COS)
                                      ? (DEM_SPREAD_LUT_SIZE / 4u)
                                      : 0u;
        const uint32_t idx      = (base_idx + off) & (DEM_SPREAD_LUT_SIZE - 1u);
        const float    delta_hz = DEM_SPREAD_DEVIAT_HZ * g_dem_sin_lut[idx];
        const float    denom_hz = g_dem_base_hz + delta_hz;
        if (denom_hz > 1.0f) {
            const float scale = g_dem_base_hz / denom_hz;
            soft_vcxo_apply_dem_spread(&g_vcxo, scale);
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
    audio_tx_block_fill_inner(block, block_words);
    const uint32_t us_d = timer_hw->timerawl - t0;
    g_dsp_busy_us_acc += us_d;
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

    /* Daten- & Latch-Leitungen: bei LIM 2 mA + SLOW fuer minimales EMV-/Masse-Ringing */
    static const uint k_data_pins[] = {
        DSPMAX_DAC_OUT_DOL_PIN,
        DSPMAX_DAC_OUT_DOR_PIN,
        DSPMAX_DAC_OUT_WCKO_PIN,
        DSPMAX_DAC_OUT_DOL_N_PIN,
        DSPMAX_DAC_OUT_DOR_N_PIN
    };
    for (uint32_t i = 0u; i < (sizeof(k_data_pins) / sizeof(k_data_pins[0])); ++i) {
        gpio_set_slew_rate(k_data_pins[i], sr);
        gpio_set_drive_strength(k_data_pins[i], drv_data);
    }

    /* Taktleitungen (BCKO, MCLK): bei LIM 4 mA + SLOW (saubere Flanke, geringer Jitter) */
    gpio_set_slew_rate(DSPMAX_DAC_OUT_BCKO_PIN, sr);
    gpio_set_drive_strength(DSPMAX_DAC_OUT_BCKO_PIN, drv_clk);
    gpio_set_slew_rate(DSPMAX_MCLK_OUT_PIN, sr);
    gpio_set_drive_strength(DSPMAX_MCLK_OUT_PIN, drv_clk);
}

/* ============================================================================
 * Dual-DEM-Oszillator (PIO2 SM0, GPIO 10 & 11, immer SLOW Slew + 2 mA Drive)
 * ============================================================================ */
static float dem_ratio_for_mode(dspmax_dem_mode_t mode) {
    switch (mode) {
        case DSPMAX_DEM_DIV8: return 0.125f;
        case DSPMAX_DEM_DIV4: return 0.25f;
        case DSPMAX_DEM_DIV2: return 0.5f;
        case DSPMAX_DEM_1X:   return 1.0f;
        case DSPMAX_DEM_2X:   return 2.0f;
        case DSPMAX_DEM_3X:   return 3.0f;
        case DSPMAX_DEM_OFF:
        default:              return 0.0f;
    }
}

static void update_dem_clock(dspmax_dem_mode_t mode, uint32_t fs_hz, bool enable_now) {
    const float ratio = dem_ratio_for_mode(mode);
    if (ratio <= 0.0f) {
        g_dem_base_hz = 0.0f;
        pio_sm_set_enabled(g_dem_pio, g_sm_dem, false);
        pio_sm_exec(g_dem_pio, g_sm_dem, pio_encode_set(pio_pins, 0u));
        soft_vcxo_set_dem(&g_vcxo, g_dem_pio, g_sm_dem, 65535.0f, false);
        return;
    }

    /* DEM-Takt richtet sich nach der eigentlichen Sample-Rate Fs (nicht OSR!) */
    const float dem_hz = (float)fs_hz * ratio;
    const float div    = (float)clock_get_hz(clk_sys) / (2.0f * dem_hz);
    g_dem_base_hz      = dem_hz;

    /* Pads bleiben zwingend auf SLOW Slew + 2 mA Drive (unabhaengig von slew_limit) */
    gpio_set_slew_rate(DSPMAX_DEM_OUT1_PIN, GPIO_SLEW_RATE_SLOW);
    gpio_set_slew_rate(DSPMAX_DEM_OUT2_PIN, GPIO_SLEW_RATE_SLOW);
    gpio_set_drive_strength(DSPMAX_DEM_OUT1_PIN, GPIO_DRIVE_STRENGTH_2MA);
    gpio_set_drive_strength(DSPMAX_DEM_OUT2_PIN, GPIO_DRIVE_STRENGTH_2MA);

    soft_vcxo_set_dem(&g_vcxo, g_dem_pio, g_sm_dem, div, true);
    if (enable_now) {
        pio_enable_sm_mask_in_sync(g_dem_pio, 1u << g_sm_dem);
    }
}

/* Konfiguriert MCLK (GPIO 13): bei erkanntem externem 512x-TCXO per reinem Hardware-Teiler
 * clk_gpout0 = GPIN0 / 2 (256x Fs_base, 0 Jitter), sonst PIO0 SM1 Fallback */
static void configure_mclk_output(uint32_t fs_hz) {
    pio_sm_set_enabled(g_rx_pio, g_sm_mclk, false);

    if (!g_cfg.mclk_out_enabled) {
        tcxo_ctrl_enable_hw_mclk(false);
        g_hw_mclk_active = false;
        gpio_init(DSPMAX_MCLK_OUT_PIN);
        gpio_put(DSPMAX_MCLK_OUT_PIN, false);
        gpio_set_dir(DSPMAX_MCLK_OUT_PIN, GPIO_OUT);
        return;
    }

    if (g_cfg.clk_source != DSPMAX_CLK_SRC_INTERNAL && tcxo_ctrl_enable_hw_mclk(true)) {
        g_hw_mclk_active = true;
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
static void load_and_init_dac_pio(dspmax_dac_mode_t mode, uint32_t fs_hz, uint8_t osr_factor) {
    pio_sm_set_enabled(g_rx_pio,  g_sm_mclk,    false);
    pio_sm_set_enabled(g_dac_pio, g_sm_dac,     false);
    pio_sm_set_enabled(g_dac_pio, g_sm_dac_inv, false);
    pio_sm_set_enabled(g_dem_pio, g_sm_dem,     false);
    pio_sm_clear_fifos(g_dac_pio, g_sm_dac);
    pio_sm_clear_fifos(g_dac_pio, g_sm_dac_inv);

    if (g_dac_inv_prog != NULL) {
        pio_remove_program(g_dac_pio, g_dac_inv_prog, g_dac_inv_off);
        g_dac_inv_prog = NULL;
    }
    if (g_dac_prog != NULL) {
        pio_remove_program(g_dac_pio, g_dac_prog, g_dac_prog_off);
        g_dac_prog = NULL;
    }

    const uint32_t osr_fs_hz = fs_hz * (uint32_t)osr_factor;
    g_block_input_frames     = input_frames_for_osr(osr_factor);
    g_block_osr_samples      = g_block_input_frames * (uint32_t)osr_factor;
    rebuild_gain_alpha(osr_fs_hz, g_cfg.vol_ramp_ms);

    configure_mclk_output(fs_hz);

    switch (mode) {
        case DSPMAX_DAC_BURRBROWN_24:
        case DSPMAX_DAC_BURRBROWN_20:
        case DSPMAX_DAC_BURRBROWN_18:
        case DSPMAX_DAC_BURRBROWN_16:
            g_dac_prog     = &dac_out_burrbrown_program;
            g_dac_prog_off = pio_add_program(g_dac_pio, g_dac_prog);
            dac_out_burrbrown_program_init(g_dac_pio, g_sm_dac, g_dac_prog_off,
                                           DSPMAX_DAC_OUT_DOL_PIN,
                                           DSPMAX_DAC_OUT_BCKO_PIN,
                                           dac_mode_default_bits(mode),
                                           osr_fs_hz);
            break;

        case DSPMAX_DAC_TDA1387_BAL:
            g_dac_prog     = &dac_out_tda1387_bal_program;
            g_dac_prog_off = pio_add_program(g_dac_pio, g_dac_prog);
            dac_out_tda1387_bal_program_init(g_dac_pio, g_sm_dac, g_dac_prog_off,
                                             DSPMAX_DAC_OUT_DOL_PIN,
                                             DSPMAX_DAC_OUT_BCKO_PIN,
                                             osr_fs_hz);
            break;

        case DSPMAX_DAC_TDA1541_SIM:
        case DSPMAX_DAC_TDA1540:
            g_dac_prog     = &dac_out_tda_sim_program;
            g_dac_prog_off = pio_add_program(g_dac_pio, g_dac_prog);
            dac_out_tda_sim_program_init(g_dac_pio, g_sm_dac, g_dac_prog_off,
                                         DSPMAX_DAC_OUT_DOL_PIN,
                                         DSPMAX_DAC_OUT_BCKO_PIN,
                                         dac_mode_default_bits(mode),
                                         osr_fs_hz);
            break;

        case DSPMAX_DAC_TDA1541_SIM_BAL:
            /* SM0: DATA_L+ / DATA_R+ + BCK/LE | SM1: !DATA_L / !DATA_R im Lock-Step */
            g_dac_prog     = &dac_out_tda_sim_program;
            g_dac_prog_off = pio_add_program(g_dac_pio, g_dac_prog);
            dac_out_tda_sim_program_init(g_dac_pio, g_sm_dac, g_dac_prog_off,
                                         DSPMAX_DAC_OUT_DOL_PIN,
                                         DSPMAX_DAC_OUT_BCKO_PIN,
                                         16u, osr_fs_hz);

            g_dac_inv_prog = &dac_out_tda_sim_bal_n_program;
            g_dac_inv_off  = pio_add_program(g_dac_pio, g_dac_inv_prog);
            dac_out_tda_sim_bal_n_program_init(g_dac_pio, g_sm_dac_inv, g_dac_inv_off,
                                               DSPMAX_DAC_OUT_DOL_N_PIN,
                                               16u, osr_fs_hz);
            break;

        case DSPMAX_DAC_TDA1541_STAG:
            g_dac_prog     = &dac_out_tda1541_staggered_program;
            g_dac_prog_off = pio_add_program(g_dac_pio, g_dac_prog);
            dac_out_tda1541_staggered_program_init(g_dac_pio, g_sm_dac, g_dac_prog_off,
                                                   DSPMAX_DAC_OUT_DOL_PIN,
                                                   DSPMAX_DAC_OUT_BCKO_PIN,
                                                   osr_fs_hz);
            break;
    }

    if (mode != DSPMAX_DAC_TDA1541_SIM_BAL) {
        /* Unbenutzte !DATA-Leitungen definiert auf LOW legen, statt letzten Pegel zu halten */
        gpio_init(DSPMAX_DAC_OUT_DOL_N_PIN);
        gpio_init(DSPMAX_DAC_OUT_DOR_N_PIN);
        gpio_set_dir(DSPMAX_DAC_OUT_DOL_N_PIN, GPIO_OUT);
        gpio_set_dir(DSPMAX_DAC_OUT_DOR_N_PIN, GPIO_OUT);
        gpio_put(DSPMAX_DAC_OUT_DOL_N_PIN, false);
        gpio_put(DSPMAX_DAC_OUT_DOR_N_PIN, false);
    }

    const uint32_t sys_hz     = clock_get_hz(clk_sys);
    const float    clk_sys_hz = (float)sys_hz;
    const uint32_t mclk_hz    = tcxo_nominal_hz_for_family(tcxo_family_for_fs(fs_hz)) / 2u;
    const uint32_t dac_cyc    = dac_mode_cycles_per_sample(mode);
    float base_mclk_div;
    float base_dac_div;

    if (sys_hz == DSPMAX_SYS_CLOCK_HZ &&
        tcxo_family_for_fs(fs_hz) == DSPMAX_CLK_FAMILY_44K &&
        osr_fs_hz > 0u) {
        /* 381 MHz @ 44,1-kHz-Familie: kohaerente 1080 Systemtakte/Sample @ 352,8 kHz
         * (-62,988 ppm: DAC div = 18 / 27 / 16,875 / 33,75; MCLK div = 16,875) */
        const float osr_scale = 352800.0f / (float)osr_fs_hz;
        base_mclk_div = 16.875f;
        base_dac_div  = (1080.0f / (float)dac_cyc) * osr_scale;
    } else {
        base_mclk_div = clk_sys_hz / (2.0f * (float)mclk_hz);
        base_dac_div  = clk_sys_hz / ((float)dac_cyc * (float)osr_fs_hz);
    }

    const bool mclk_pio_on = g_cfg.mclk_out_enabled && !g_hw_mclk_active;
    soft_vcxo_init(&g_vcxo, g_rx_pio, g_sm_mclk, mclk_pio_on,
                   g_dac_pio, g_sm_dac, base_mclk_div, base_dac_div);
    soft_vcxo_set_bandwidth(&g_vcxo, (uint8_t)g_cfg.vcxo_bw);
    soft_vcxo_set_dac_dual_sm(&g_vcxo, g_sm_dac_inv, (mode == DSPMAX_DAC_TDA1541_SIM_BAL));
    soft_vcxo_set_sync_lock(&g_vcxo, (g_cfg.clk_mode == DSPMAX_CLK_SYNC_SLAVE));
    apply_pio_pad_settings(g_cfg.slew_limit);
    update_dem_clock(g_cfg.dem_mode, fs_hz, false);
}

/* Deterministische Cross-PIO-Synchronisation ueber PIO0, PIO1 und PIO2:
 * Ein einzelner atomarer Schreibzugriff auf pio1->ctrl startet alle Clock-Divider
 * (Phase 0) und aktiviert MCLK (PIO0), DAC (+!DATA, PIO1) & DEM (PIO2) im selben Takt! */
static void enable_all_pios_in_sync(dspmax_dac_mode_t mode) {
    while (pio_sm_is_tx_fifo_empty(g_dac_pio, g_sm_dac)) {
        tight_loop_contents();
    }
    if (mode == DSPMAX_DAC_TDA1541_SIM_BAL) {
        while (pio_sm_is_tx_fifo_empty(g_dac_pio, g_sm_dac_inv)) {
            tight_loop_contents();
        }
    }

    const uint32_t mask_pio0 = (g_cfg.mclk_out_enabled && !g_hw_mclk_active) ? (1u << g_sm_mclk) : 0u;
    const uint32_t mask_pio1 = (1u << g_sm_dac) |
                               ((mode == DSPMAX_DAC_TDA1541_SIM_BAL) ? (1u << g_sm_dac_inv) : 0u);
    const uint32_t mask_pio2 = (g_cfg.dem_mode != DSPMAX_DEM_OFF) ? (1u << g_sm_dem) : 0u;

    pio_enable_sm_multi_mask_in_sync(g_dac_pio, mask_pio0, mask_pio1, mask_pio2);
}

static void apply_dac_and_dma_reconfig_stopped(bool switch_tcxo) {
    /* Voraussetzung: audio_dma_stop_tx() wurde bereits aufgerufen (im Mute-Zustand) */
    if (switch_tcxo) {
        const dspmax_clk_family_t fam = tcxo_family_for_fs(g_cfg.sample_rate_hz);
        tcxo_ctrl_enable_hw_mclk(false);
        if (g_cfg.clk_source == DSPMAX_CLK_SRC_INTERNAL) {
            tcxo_ctrl_disable_all();
        } else {
            (void)tcxo_ctrl_select_family(fam);
        }
        g_active_clk_family = fam;
    }

    uint32_t save = save_and_disable_interrupts();
    g_rx_locked      = false;
    g_vcxo_frame_acc = 0u;
    dspmax_channel_reset_shaper(&g_ch_left);
    dspmax_channel_reset_shaper(&g_ch_right);
    load_and_init_dac_pio(g_cfg.dac_mode, g_cfg.sample_rate_hz, g_cfg.osr_factor);
    perf_diag_configure(clock_get_hz(clk_sys),
                        g_cfg.sample_rate_hz,
                        g_cfg.osr_factor,
                        (uint8_t)g_cfg.dac_mode,
                        (uint8_t)g_cfg.filter_mode,
                        g_block_input_frames);
    audio_dma_rx_reset_read_ptr(&g_audio_dma);
    const uint32_t words  = dac_mode_tx_block_words(g_cfg.dac_mode, g_block_osr_samples);
    const bool     is_bal = (g_cfg.dac_mode == DSPMAX_DAC_TDA1541_SIM_BAL);
    restore_interrupts(save);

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
        g_cfg.osr_factor != DSPMAX_OSR_8X) {
        g_cfg.osr_factor = DSPMAX_OSR_8X;
    }
    const uint8_t max_bits = dac_mode_default_bits(g_cfg.dac_mode);
    if (g_cfg.output_bits < 14u || g_cfg.output_bits > max_bits) {
        g_cfg.output_bits = max_bits;
    }
    if (g_cfg.shaper_order > DSPMAX_SHAPER_2ND) {
        g_cfg.shaper_order = DSPMAX_SHAPER_1ST;
    }
    g_user_dither_pref = g_cfg.dither_enabled;
    if (g_cfg.shaper_order >= DSPMAX_SHAPER_2ND) {
        g_cfg.dither_enabled = true;
    }

    const uint8_t max_osr = audio_engine_max_osr_for(g_cfg.dac_mode, g_cfg.sample_rate_hz);
    if (g_cfg.osr_factor > max_osr) {
        g_cfg.osr_factor = max_osr;
    }

    dspmax_filter_design_init();
    siggen_lut_init();
    siggen_init(&g_siggen, g_cfg.sample_rate_hz);
    for (uint32_t i = 0u; i < DEM_SPREAD_LUT_SIZE; ++i) {
        g_dem_sin_lut[i] = sinf((2.0f * (float)M_PI * (float)i) / (float)DEM_SPREAD_LUT_SIZE);
    }

    if ((uint8_t)g_cfg.vol_curve > (uint8_t)DSPMAX_VOL_CURVE_LIN) {
        g_cfg.vol_curve = DSPMAX_VOL_CURVE_PERC;
    }
    if ((uint8_t)g_cfg.vol_pot_filter > (uint8_t)DSPMAX_POT_FLT_STEEP) {
        g_cfg.vol_pot_filter = DSPMAX_POT_FLT_STEEP;
    }
    if (g_cfg.vol_ramp_ms != 12u && g_cfg.vol_ramp_ms != 25u && g_cfg.vol_ramp_ms != 50u) {
        g_cfg.vol_ramp_ms = DSPMAX_VOL_RAMP_DEFAULT_MS;
    }

    rebuild_volume_lut(g_cfg.vol_curve);
    g_iso_headroom_q31 = (int32_t)(pow(10.0, (double)DSPMAX_ISO_HEADROOM_DB / 20.0) * 2147483647.0);

    if (g_cfg.volume_step > DSPMAX_VOL_STEPS_MAX) {
        g_cfg.volume_step = DSPMAX_VOL_STEPS_MAX;
    }
    if (g_cfg.fifo_target_frames != 64u && g_cfg.fifo_target_frames != 128u &&
        g_cfg.fifo_target_frames != 256u && g_cfg.fifo_target_frames != 1024u &&
        g_cfg.fifo_target_frames != 2048u) {
        g_cfg.fifo_target_frames = DSPMAX_FIFO_DEFAULT_FRAMES;
    }
    dspmax_channel_init(&g_ch_left,  0x12345678u);
    dspmax_channel_init(&g_ch_right, 0x87654321u);

    perf_diag_init();
    perf_diag_init_core(0u);

    g_core1_ready = false;
    multicore_launch_core1(core1_right_channel_worker);
    {
        absolute_time_t c1_deadline = make_timeout_time_ms(200);
        while (!g_core1_ready && !time_reached(c1_deadline)) {
            __wfe();
        }
    }

    /* Dual-TCXO initialisieren (bei INTERNAL bleiben beide OE-Pins dauerhaft LOW) */
    tcxo_ctrl_init();
    g_active_clk_family = tcxo_family_for_fs(g_cfg.sample_rate_hz);
    if (g_cfg.clk_source == DSPMAX_CLK_SRC_INTERNAL) {
        tcxo_ctrl_disable_all();
    } else {
        (void)tcxo_ctrl_select_family(g_active_clk_family);
    }

    const uint off_i2s_in = pio_add_program(g_rx_pio, &i2s_slave_in_program);
    g_mclk_prog_off       = pio_add_program(g_rx_pio, &mclk_out_program);

    i2s_slave_in_program_init(g_rx_pio, g_sm_i2s_in, off_i2s_in,
                              DSPMAX_I2S_IN_DATA_PIN,
                              DSPMAX_I2S_IN_BCK_PIN,
                              DSPMAX_I2S_IN_LRCLK_PIN);

    /* PIO2 SM0: Dual DEM-Oszillator (GPIO 10/11) + SM1: LRCLK-Samplerate-Detektor (GPIO 3) */
    g_dem_prog_off = pio_add_program(g_dem_pio, &dem_clk_out_program);
    dem_clk_out_program_init(g_dem_pio, g_sm_dem, g_dem_prog_off,
                             DSPMAX_DEM_OUT1_PIN, (float)g_cfg.sample_rate_hz);
    pio_sm_set_enabled(g_dem_pio, g_sm_dem, false);
    pio_sm_exec(g_dem_pio, g_sm_dem, pio_encode_set(pio_pins, 0u));

    const uint off_lrclk = pio_add_program(g_dem_pio, &lrclk_measure_program);
    lrclk_measure_program_init(g_dem_pio, g_sm_lrclk_meas, off_lrclk, DSPMAX_I2S_IN_LRCLK_PIN);
    pio_sm_set_enabled(g_dem_pio, g_sm_lrclk_meas, true);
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
                   (g_cfg.dac_mode == DSPMAX_DAC_TDA1541_SIM_BAL));
    audio_dma_set_rx_target_frames(&g_audio_dma, g_cfg.fifo_target_frames);

    pio_sm_set_enabled(g_rx_pio, g_sm_i2s_in, true);

    audio_dma_start_tx(&g_audio_dma, audio_tx_block_fill_cb);
    enable_all_pios_in_sync(g_cfg.dac_mode);
}

void audio_engine_get_config(dspmax_runtime_config_t *out_cfg) {
    uint32_t save = save_and_disable_interrupts();
    *out_cfg = g_cfg;
    restore_interrupts(save);
}

void audio_engine_set_input(dspmax_input_source_t src) {
    uint32_t save = save_and_disable_interrupts();
    g_cfg.input_source = src;
    if (src == DSPMAX_INPUT_SIGGEN) {
        if (g_siggen.cfg.wave == SIGGEN_WAVE_OFF) {
            siggen_set_wave(&g_siggen, SIGGEN_WAVE_SINE);
        }
        soft_vcxo_reset(&g_vcxo);
    } else {
        g_rx_locked = false;
        audio_dma_rx_reset_read_ptr(&g_audio_dma);
        soft_vcxo_reset(&g_vcxo);
    }
    restore_interrupts(save);
}

void audio_engine_set_filter(dspmax_filter_mode_t mode) {
    uint32_t save = save_and_disable_interrupts();
    g_cfg.filter_mode = mode;
    restore_interrupts(save);
    perf_diag_configure(clock_get_hz(clk_sys),
                        g_cfg.sample_rate_hz,
                        g_cfg.osr_factor,
                        (uint8_t)g_cfg.dac_mode,
                        (uint8_t)mode,
                        g_block_input_frames);
}

void audio_engine_set_dac_mode(dspmax_dac_mode_t mode) {
    relay_drop();
    const bool prev_mute = g_muted;
    g_muted = true;
    sleep_ms(16);

    audio_dma_stop_tx(&g_audio_dma);
    g_cfg.dac_mode    = mode;
    g_cfg.output_bits = dac_mode_default_bits(mode);
    const uint8_t max_osr = audio_engine_max_osr_for(mode, g_cfg.sample_rate_hz);
    if (g_cfg.osr_factor > max_osr) {
        g_cfg.osr_factor = max_osr;
        event_log_push(EVT_WARN, EVT_OSR_CLAMPED, max_osr);
    }
    apply_dac_and_dma_reconfig_stopped(false);
    g_muted = prev_mute;
}

bool audio_engine_set_osr(uint8_t osr_factor) {
    if (osr_factor != DSPMAX_OSR_1X &&
        osr_factor != DSPMAX_OSR_2X &&
        osr_factor != DSPMAX_OSR_4X &&
        osr_factor != DSPMAX_OSR_8X) {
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
    dspmax_channel_reset_shaper(&g_ch_right);
    restore_interrupts(save);
    return true;
}

void audio_engine_set_dither(bool enabled) {
    uint32_t save = save_and_disable_interrupts();
    g_user_dither_pref = enabled;
    /* 2nd-Order-Noise-Shaper erzwingt TPDF-Dither vor dem Quantisierer (keine Idle Tones) */
    g_cfg.dither_enabled = (g_cfg.shaper_order >= DSPMAX_SHAPER_2ND) ? true : g_user_dither_pref;
    restore_interrupts(save);
}

void audio_engine_set_shaper_order(uint8_t order) {
    if (order <= DSPMAX_SHAPER_2ND) {
        uint32_t save = save_and_disable_interrupts();
        g_cfg.shaper_order   = order;
        /* Bei 2nd-Order TPDF erzwingen; beim Zurueckschalten Nutzer-Praeferenz wiederherstellen */
        g_cfg.dither_enabled = (order >= DSPMAX_SHAPER_2ND) ? true : g_user_dither_pref;
        dspmax_channel_reset_shaper(&g_ch_left);
        dspmax_channel_reset_shaper(&g_ch_right);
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
    if (mode <= DSPMAX_DEM_3X) {
        uint32_t save = save_and_disable_interrupts();
        g_cfg.dem_mode = mode;
        update_dem_clock(mode, g_cfg.sample_rate_hz, true);
        restore_interrupts(save);
    }
}

void audio_engine_set_dem_spread(dspmax_dem_spread_t spread) {
    if (spread <= DSPMAX_DEM_SPREAD_COS) {
        uint32_t save = save_and_disable_interrupts();
        g_cfg.dem_spread   = spread;
        g_dem_spread_phase = 0.0f;
        if (spread == DSPMAX_DEM_SPREAD_OFF) {
            soft_vcxo_apply_dem_spread(&g_vcxo, 1.0f);
        }
        restore_interrupts(save);
    }
}

float audio_engine_get_dem_hz(void) {
    uint32_t save = save_and_disable_interrupts();
    const float hz = (float)g_cfg.sample_rate_hz * dem_ratio_for_mode(g_cfg.dem_mode);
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
    g_cfg.sample_rate_hz = fs_hz;
    siggen_set_sample_rate(&g_siggen, fs_hz);
    event_log_push(EVT_INFO, EVT_FS_CHANGED, (uint16_t)(fs_hz / 100u));

    /* Adaptives OSR fuer konstante Zielrate 352,8/384 kHz (bei 1x NOS beibehalten) */
    const uint8_t max_osr = audio_engine_max_osr_for(g_cfg.dac_mode, fs_hz);
    if (g_cfg.osr_factor != DSPMAX_OSR_1X) {
        g_cfg.osr_factor = max_osr;
    }

    const dspmax_clk_family_t target_fam = tcxo_family_for_fs(fs_hz);
    const bool switch_tcxo = (target_fam != g_active_clk_family);
    apply_dac_and_dma_reconfig_stopped(switch_tcxo);

    g_muted = prev_mute;
}

void audio_engine_set_clk_source(dspmax_clk_source_t src) {
    if (src > DSPMAX_CLK_SRC_EXT_TCXO) {
        return;
    }
    relay_drop();
    const bool prev_mute = g_muted;
    g_muted = true;
    sleep_ms(16);

    audio_dma_stop_tx(&g_audio_dma);
    g_cfg.clk_source = src;
    apply_dac_and_dma_reconfig_stopped(true);
    g_muted = prev_mute;
}

void audio_engine_set_clk_mode(dspmax_clk_mode_t mode) {
    uint32_t save = save_and_disable_interrupts();
    g_cfg.clk_mode = mode;
    soft_vcxo_set_sync_lock(&g_vcxo, (mode == DSPMAX_CLK_SYNC_SLAVE));
    restore_interrupts(save);
}

void audio_engine_set_vcxo_bw(dspmax_vcxo_bw_t bw) {
    if (bw > DSPMAX_VCXO_BW_FAST) {
        return;
    }
    uint32_t save = save_and_disable_interrupts();
    g_cfg.vcxo_bw = bw;
    soft_vcxo_set_bandwidth(&g_vcxo, (uint8_t)bw);
    restore_interrupts(save);
}

void audio_engine_set_mclk_out(bool enabled) {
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
        target_frames != 256u && target_frames != 1024u &&
        target_frames != 2048u) {
        return false;
    }
    relay_drop();
    const bool prev_mute = g_muted;
    g_muted = true;
    sleep_ms(16);

    uint32_t save = save_and_disable_interrupts();
    g_cfg.fifo_target_frames = target_frames;
    audio_dma_set_rx_target_frames(&g_audio_dma, target_frames);
    g_rx_locked      = false;
    g_vcxo_frame_acc = 0u;
    audio_dma_rx_reset_read_ptr(&g_audio_dma);
    soft_vcxo_reset(&g_vcxo);
    restore_interrupts(save);

    g_muted = prev_mute;
    return true;
}

bool audio_engine_rescan_tcxo(void) {
    if (g_cfg.clk_source == DSPMAX_CLK_SRC_INTERNAL) {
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

bool audio_engine_poll_control(void) {
    if (!time_reached(g_next_ctrl_poll)) {
        return false;
    }
    g_next_ctrl_poll = make_timeout_time_ms(20);

    /* Frische Periodenmessungen aus PIO2 SM1 (LRCLK-Detektor) auslesen */
    uint64_t ticks_sum = 0ULL;
    uint32_t count     = 0u;
    while (!pio_sm_is_rx_fifo_empty(g_dem_pio, g_sm_lrclk_meas) && count < 16u) {
        const uint32_t raw   = pio_sm_get(g_dem_pio, g_sm_lrclk_meas);
        const uint32_t ticks = ~raw;
        if (ticks >= 400u && ticks <= 12000u) {
            ticks_sum += ticks;
            count++;
        }
    }

    if (count == 0u) {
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

void audio_engine_flash_guard(bool begin) {
    if (begin) {
        g_flash_busy = true;
        relay_drop();
        g_muted = true;
        sleep_ms(100); /* 12-ms-Gain-Rampe sicher auf < -60 dB abklingen lassen */
        audio_dma_stop_tx(&g_audio_dma);
        pio_sm_set_enabled(g_dac_pio, g_sm_dac,     false);
        pio_sm_set_enabled(g_dac_pio, g_sm_dac_inv, false);
        if (!g_hw_mclk_active) {
            pio_sm_set_enabled(g_rx_pio, g_sm_mclk, false);
        }
        pio_sm_set_enabled(g_dem_pio, g_sm_dem, false);
    } else {
        apply_dac_and_dma_reconfig_stopped(false);
        g_flash_busy = false;
    }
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
    const bool sig_ok = !g_flash_busy && !g_muted && (siggen_on || (is_i2s && locked));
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
        gpio_put(DSPMAX_MUTE_RELAY_PIN, true);
        g_relay_on = true;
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
        const float err = fabsf(g_vol_db_lut[s] - target_c);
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
    float db = g_vol_db_lut[s];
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
    if ((uint8_t)curve > (uint8_t)DSPMAX_VOL_CURVE_LIN) {
        curve = DSPMAX_VOL_CURVE_PERC;
    }
    const uint32_t save = save_and_disable_interrupts();
    g_cfg.vol_curve = curve;
    restore_interrupts(save);
    rebuild_volume_lut(curve);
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

void audio_engine_set_siggen_wave(siggen_wave_t wave) {
    uint32_t save = save_and_disable_interrupts();
    siggen_set_wave(&g_siggen, wave);
    dspmax_channel_reset_shaper(&g_ch_left);
    dspmax_channel_reset_shaper(&g_ch_right);
    if (wave == SIGGEN_WAVE_OFF) {
        if (g_cfg.input_source == DSPMAX_INPUT_SIGGEN) {
            g_cfg.input_source = DSPMAX_INPUT_I2S_SLAVE;
            g_rx_locked        = false;
            audio_dma_rx_reset_read_ptr(&g_audio_dma);
            soft_vcxo_reset(&g_vcxo);
        }
    } else {
        g_cfg.input_source = DSPMAX_INPUT_SIGGEN;
        soft_vcxo_reset(&g_vcxo);
    }
    restore_interrupts(save);
}

void audio_engine_set_siggen_freq(float freq_hz) {
    uint32_t save = save_and_disable_interrupts();
    siggen_set_freq(&g_siggen, freq_hz);
    restore_interrupts(save);
}

void audio_engine_set_siggen_level_db(float level_dbfs) {
    uint32_t save = save_and_disable_interrupts();
    siggen_set_level_db(&g_siggen, level_dbfs);
    restore_interrupts(save);
}

void audio_engine_set_siggen_channel(siggen_channel_t ch) {
    uint32_t save = save_and_disable_interrupts();
    siggen_set_channel(&g_siggen, ch);
    restore_interrupts(save);
}

void audio_engine_get_status(audio_engine_status_t *out_status) {
    tcxo_status_t tcxo;
    tcxo_ctrl_get_status(&tcxo);

    uint32_t save = save_and_disable_interrupts();
    const uint32_t rx_lvl = audio_dma_rx_level_frames(&g_audio_dma);
    const uint32_t fs_hz  = g_cfg.sample_rate_hz;
    const uint8_t  osr    = g_cfg.osr_factor;
    const dspmax_filter_mode_t flt = g_cfg.filter_mode;
    const dspmax_input_source_t in = g_cfg.input_source;
    const uint32_t blk_in = g_block_input_frames;

    out_status->dma_rx_level      = rx_lvl;
    out_status->dma_rx_capacity   = AUDIO_DMA_RX_RING_FRAMES;
    out_status->dma_rx_underruns  = g_underruns;
    out_status->dma_rx_overruns   = g_overruns;
    out_status->vcxo_trim_ppm     = g_vcxo.trim_ppm;
    out_status->detected_fs_hz    = g_detected_fs_hz;
    out_status->clk_family        = tcxo.active_family;
    out_status->ext_tcxo_detected = tcxo.ext_tcxo_detected;
    out_status->hw_mclk_active    = g_hw_mclk_active;
    out_status->rx_locked         = g_rx_locked;
    out_status->muted             = g_muted;
    out_status->relay_on          = g_relay_on;
    out_status->measured_tcxo_khz = tcxo.measured_gpin0_khz;
    out_status->cpu_load_pct      = g_cpu_load_pct;
    restore_interrupts(save);

    /* Ende-zu-Ende-Latenz in ms: De-Jitter-FIFO + FIR-Gruppenlaufzeit + TX-Ping-Pong/PIO */
    const uint32_t rx_tgt = audio_dma_get_rx_target_frames(&g_audio_dma);
    const float fifo_samples = (in == DSPMAX_INPUT_SIGGEN)
                                   ? 0.0f
                                   : (float)(out_status->rx_locked ? rx_lvl : rx_tgt);
    const float fir_samples  = dspmax_filter_group_delay_samples(flt, osr);
    const float tx_samples   = (2.0f * (float)blk_in) + (8.0f / (float)((osr > 0u) ? osr : 1u));
    out_status->latency_ms   = (fs_hz > 0u)
                                   ? (1000.0f * (fifo_samples + fir_samples + tx_samples)) / (float)fs_hz
                                   : 0.0f;
}

uint8_t audio_engine_get_cpu_load_pct(void) {
    return g_cpu_load_pct;
}
