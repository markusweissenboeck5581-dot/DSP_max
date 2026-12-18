/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_FIR_FILTER_H
#define DSPMAX_FIR_FILTER_H

#include <stdint.h>
#include <stdbool.h>
#include "dspmax_config.h"

/* ============================================================================
 * 64-Bit-Double 3-stufige 8x/4x-FIR-Kaskade + 0./1./2.-Ordnung-Noise-Shaper
 *
 *   Stufe 1 (1x -> 2x): 8 Profile (Half-Band, Apodizing, MP Sharp/Slow,
 *                       Low Dispersion, Super Slow, NOS) mit 64-Bit-Akkumulator
 *   Stufe 2 (2x -> 4x): 43-Tap Half-Band (YSF210B-Klasse, >120 dB)
 *   Stufe 3 (4x -> 8x): 23-Tap Half-Band (YSF210B-Klasse, >120 dB)
 * ============================================================================ */
#define FIR_S1_SHARP_TAPS      255u /* Half-Band Linear Phase Sharp (128 History, 64 MACs) */
#define FIR_S1_SLOW_TAPS       63u  /* Half-Band Linear Phase Slow   (32 History, 16 MACs) */
#define FIR_S1_APOD_TAPS       127u /* Sym. Linear Phase Apodizing   (64 History, 64 MACs) */
#define FIR_S1_MIN_SHARP_TAPS  96u  /* Minimum Phase Sharp           (48 History, 96 MACs) */
#define FIR_S1_MIN_SLOW_TAPS   48u  /* Minimum Phase Slow            (24 History, 48 MACs) */
#define FIR_S1_LOW_DISP_TAPS   64u  /* Low Dispersion Short Delay    (32 History, 64 MACs) */
#define FIR_S1_SUPER_SLOW_TAPS 8u   /* Super Slow Roll-off (Spline)   (4 History,  8 MACs) */

#define FIR_S2_TAPS            43u  /* 4*10 + 3 (YSF210B: 41-order) */
#define FIR_S3_TAPS            23u  /* 4*5  + 3 (YSF210B: 21-order) */

#define FIR_HB_HIST(taps)      (((taps) + 1u) / 2u)
#define FIR_S1_HIST            FIR_HB_HIST(FIR_S1_SHARP_TAPS) /* 128 Samples */
#define FIR_S2_HIST            FIR_HB_HIST(FIR_S2_TAPS)       /*  22 Samples */
#define FIR_S3_HIST            FIR_HB_HIST(FIR_S3_TAPS)       /*  12 Samples */

typedef struct {
    /* Q3.29 Delay-Lines (doppelt lang fuer modulo-freies Lesen, +12 dB ISO-Headroom,
     * 32x32->64-Bit SMLAL-Akkumulation = 174 dB interne Dynamik) */
    int32_t  s1[2u * FIR_S1_HIST];
    uint32_t s1_pos;
    int32_t  s2[2u * FIR_S2_HIST];
    uint32_t s2_pos;
    int32_t  s3[2u * FIR_S3_HIST];
    uint32_t s3_pos;

    /* TPDF-Dither-PRNG, Q32.32 2-Tap-Fehlerzustand & Q0.31 geglaetteter Lautstaerke-Gain */
    uint32_t prng_state;
    int64_t  ns_err1_q32;
    int64_t  ns_err2_q32;
    int32_t  vol_gain_q31;
} dspmax_channel_state_t;

/* Einmalig beim Start aufrufen: berechnet alle 8 Filterprofile in 64-Bit double */
void    dspmax_filter_design_init(void);

void    dspmax_channel_init(dspmax_channel_state_t *ch, uint32_t prng_seed);

/* Setzt nur den Noise-Shaper-Fehlerzustand zurueck (z. B. beim Profil-/Shaper-Wechsel) */
void    dspmax_channel_reset_shaper(dspmax_channel_state_t *ch);

/* 1 Eingangssample (32 Bit MSB-buendig) -> cfg->osr_factor Ausgangssamples (1, 2, 4 oder 8)
 * Wendet geglaetteten 64-Bit-Double-Lautstaerke-/Mute-Gain NACH den FIR-Stufen und
 * UNMITTELBAR VOR Dither & Noise-Shaper an (voller Headroom, 0 dB = Bit-Perfect). */
void    dspmax_process_sample(dspmax_channel_state_t *ch,
                              int32_t in_sample_32,
                              const dspmax_runtime_config_t *cfg,
                              int32_t target_gain_q31,
                              int32_t gain_alpha_q31,
                              int32_t *out_samples);

/* Exakte Gruppenlaufzeit der aktiven FIR-Kaskade in Eingangs-Samples (fuer Latenzbudget) */
float   dspmax_filter_group_delay_samples(dspmax_filter_mode_t mode, uint8_t osr_factor);

/* Q3.29 [-1, +1) -> Ziel-Wortbreite (TPDF + 0./1./2.-Ordnung-Noise-Shaping, 64-Bit Q32.32) */
int32_t dspmax_quantize_dither(dspmax_channel_state_t *ch,
                               int32_t sample_q29,
                               uint8_t target_bits,
                               bool enable_dither,
                               uint8_t shaper_order,
                               uint8_t osr_factor);

#endif /* DSPMAX_FIR_FILTER_H */
