/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_FIR_FILTER_H
#define DSPMAX_FIR_FILTER_H

#include <stdint.h>
#include <stdbool.h>
#include "dspmax_config.h"
#include "hdcd_decoder.h"

/* ============================================================================
 * Three-stage fixed-point FIR with 64-bit accumulators and noise shaping.
 *
 *   Stage 1 (1x -> 2x): Reference or Audiophile.
 *   Stufe 2 (2x -> 4x): 51-Tap Half-Band (>162 dB @ 0..20 kHz)
 *   Stufe 3 (4x -> 8x): 35-Tap Half-Band (>165 dB @ 0..20 kHz)
 * ============================================================================ */
#define FIR_S1_SHARP_TAPS      255u /* Half-Band Linear Phase Sharp (128 History, 64 MACs) */
#define FIR_S1_SLOW_TAPS       63u  /* Half-Band Linear Phase Slow   (32 History, 16 MACs) */
#define FIR_S1_MIN_SHARP_TAPS  96u  /* Minimum Phase Sharp           (48 History, 96 MACs) */
#define FIR_LEG_7030_TAPS      75u  /* Legacy SAA7030 (TDA1540): >54 dB SB, +/-0.016 dB PB */
#define FIR_LEG_7220_TAPS      95u  /* Legacy SAA7220 (TDA1541): >63 dB SB, +/-0.006 dB PB */
#define FIR_LEG_5847_TAPS      171u /* Legacy SM5847  (BB/I2S): >117 dB SB, +/-0.000011 dB PB */

#define FIR_S2_TAPS            51u  /* 4*12 + 3 (Half-Band, 13 MACs) */
#define FIR_S3_TAPS            35u  /* 4*8  + 3 (Half-Band,  9 MACs) */
#define FIR_S4_TAPS            15u  /* 4*3  + 3 (Half-Band,  4 MACs, 8x -> 16x) */

#define FIR_HB_HIST(taps)      (((taps) + 1u) / 2u)
/* Longer first stage at 4x/8x (Reference) and 8x (Audiophile), shared mirrored delay line. */
#define FIR_REF_8X_TAPS        351u
#define FIR_AUDIO_8X_TAPS      224u
#define FIR_S1_HIST            FIR_HB_HIST(FIR_REF_8X_TAPS)
#define FIR_S2_HIST            FIR_HB_HIST(FIR_S2_TAPS)       /*  26 Samples */
#define FIR_S3_HIST            FIR_HB_HIST(FIR_S3_TAPS)       /*  18 Samples */
#define FIR_S4_HIST            FIR_HB_HIST(FIR_S4_TAPS)       /*   8 Samples */

typedef struct {
    /* Q3.29 Delay-Lines (doppelt lang fuer modulo-freies Lesen, +12 dB ISO-Headroom,
     * 32x32->64-Bit SMLAL-Akkumulation = 174 dB interne Dynamik) */
    _Alignas(8) int32_t s1[2u * FIR_S1_HIST];
    uint32_t s1_pos;
    _Alignas(8) int32_t s2[2u * FIR_S2_HIST];
    uint32_t s2_pos;
    _Alignas(8) int32_t s3[2u * FIR_S3_HIST];
    uint32_t s3_pos;
    _Alignas(8) int32_t s4[2u * FIR_S4_HIST];
    uint32_t s4_pos;

    /* TPDF-Dither-PRNG, Q32.32 5-Tap-Fehlerzustand (bis 5. Ordnung Chebyshev),
     * DC-Blocker, 8x De-Emphasis, HDCD-Decoder & Q0.31 Volume-Gain */
    uint32_t prng_state;
    int32_t  dither_prev;
    int64_t  ns_err1_q32;
    int64_t  ns_err2_q32;
    int64_t  ns_err3_q32;
    int64_t  ns_err4_q32;
    int64_t  ns_err5_q32;
    int32_t  dc_x1_q29;
    int64_t  dc_y1_q29;
    int32_t  deemph_x1_q29;
    int32_t  deemph_y1_q29;
    int32_t  vol_gain_q31;
    hdcd_channel_state_t hdcd;
} dspmax_channel_state_t;

/* Design the two profiles and shared stages at boot, then convert to Q2.30. */
void    dspmax_filter_design_init(void);

void    dspmax_channel_init(dspmax_channel_state_t *ch, uint32_t prng_seed);

/* Setzt nur den Noise-Shaper-Fehlerzustand zurueck (z. B. beim Profil-/Shaper-Wechsel) */
void    dspmax_channel_reset_shaper(dspmax_channel_state_t *ch);

/* Aktualisiert Redbook-De-Emphasis-Status (z. B. aus S/PDIF Channel Status) und Rate */
void    dspmax_filter_set_deemph_state(bool auto_detected, uint32_t out_fs_hz);

/* 1 Eingangssample (32 Bit MSB-buendig) -> cfg->osr_factor Ausgangssamples (1, 2, 4 oder 8)
 * Wendet geglaetteten Q0.31-Lautstaerke-/Mute-Gain NACH den FIR-Stufen und
 * UNMITTELBAR VOR Dither & Noise-Shaper an (voller Headroom, 0 dB = Bit-Perfect). */
void    dspmax_process_sample(dspmax_channel_state_t *ch,
                              int32_t in_sample_32,
                              const dspmax_runtime_config_t *cfg,
                              int32_t target_gain_q31,
                              int32_t gain_alpha_q31,
                              int32_t *out_samples);

/* Six intervals for 16x FIR. Other modes return zero timestamps. */
void dspmax_process_sample_profiled(dspmax_channel_state_t *ch, int32_t in_sample_32,
                                    const dspmax_runtime_config_t *cfg,
                                    int32_t target_gain_q31, int32_t gain_alpha_q31,
                                    int32_t *out_samples, uint32_t marks[7], uint32_t (*stamp)(void));

/* Interne FIR-Kaskaden-Knoten (Q3.29) fuer Westlake-Transiententests (0 % Echtzeit-Overhead) */
typedef struct {
    int32_t x_q29;      /* Eingang nach HDCD/DC-Blocker (1x) */
    int32_t s1_q29[2];  /* Stufe 1 Ausgang (2x) */
    int32_t s2_q29[4];  /* Stufe 2 Ausgang (4x) */
    int32_t s3_q29[8];  /* Stufe 3 Ausgang (8x, vor Volume & 20-Bit-Quantisierung) */
} dspmax_fir_trace_t;

void    dspmax_process_sample_trace(dspmax_channel_state_t *ch,
                                    int32_t in_sample_32,
                                    const dspmax_runtime_config_t *cfg,
                                    int32_t target_gain_q31,
                                    int32_t gain_alpha_q31,
                                    int32_t *out_samples,
                                    dspmax_fir_trace_t *trace);

/* Delay in input frames. Minimum phase uses an impulse-peak estimate. */
/* Both cores, 176.4/192 kHz 4x FIR only. Output capacity is 4 * frames. */
void dspmax_process_hr4(dspmax_channel_state_t *ch, const int32_t *in, unsigned frames,
                                   const dspmax_runtime_config_t *cfg, int32_t gain,
                                   int32_t alpha, int32_t *out);

float   dspmax_rate_delay(dspmax_filter_mode_t mode, uint8_t osr, uint32_t rate);
float   dspmax_filter_group_delay_samples(dspmax_filter_mode_t mode, uint8_t osr_factor);

/* Q3.29 [-1, +1) -> Ziel-Wortbreite (TPDF + 0./1./2.-Ordnung-Noise-Shaping, 64-Bit Q32.32) */
int32_t dspmax_quantize_dither(dspmax_channel_state_t *ch,
                               int32_t sample_q29,
                               uint8_t target_bits,
                               uint8_t dither_mode,
                               uint8_t shaper_order,
                               uint8_t osr_factor);

#endif /* DSPMAX_FIR_FILTER_H */
