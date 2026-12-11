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
    /* 64-Bit-Double Delay-Lines (doppelt lang fuer modulo-freies lineares Lesen) */
    double   s1[2u * FIR_S1_HIST];
    uint32_t s1_pos;
    double   s2[2u * FIR_S2_HIST];
    uint32_t s2_pos;
    double   s3[2u * FIR_S3_HIST];
    uint32_t s3_pos;

    /* TPDF-Dither-PRNG, 2-Tap-Fehlerzustand & 64-Bit geglaetteter Lautstaerke-Gain */
    uint32_t prng_state;
    double   ns_err1;
    double   ns_err2;
    double   vol_gain;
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
                              double target_gain,
                              double gain_alpha,
                              int32_t *out_samples);

/* Exakte Gruppenlaufzeit der aktiven FIR-Kaskade in Eingangs-Samples (fuer Latenzbudget) */
float   dspmax_filter_group_delay_samples(dspmax_filter_mode_t mode, uint8_t osr_factor);

/* 64-Bit Double [-1, +1) -> Ziel-Wortbreite (TPDF + 0./1./2.-Ordnung-Noise-Shaping) */
int32_t dspmax_quantize_dither(dspmax_channel_state_t *ch,
                               double sample,
                               uint8_t target_bits,
                               bool enable_dither,
                               uint8_t shaper_order,
                               uint8_t osr_factor);

#endif /* DSPMAX_FIR_FILTER_H */
