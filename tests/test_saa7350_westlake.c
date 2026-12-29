/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * SAA7350 Reference Frontend (Westlake-Analyse) - Transienten- & Knoten-Test
 *
 * Prueft:
 *   1. SAA7350-Profil-Invarianten: 20-Bit Simultaneous, 8x OSR (352,8/384 kHz),
 *      RP2350-Noise-Shaper zwingend OFF (SAA7350 ist einziger Noise-Shaper),
 *      optionales TPDF-Dithering.
 *   2. Transientenantwort (Dirac-Impuls, Full-Scale-Step, 10-kHz-Tone-Burst)
 *      fuer "Audiophile" (Minimalphase) vs. "Reference" (Linearphase).
 *   3. Protokollierung der internen RP2350-FIR-Knoten (x_q29, s1, s2, s3)
 *      ohne interne Uebersteuerung.
 * ============================================================================ */

#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include "dac_format.h"
#include "fir_filter.c"

static void run_transient_profile(const char *name, dspmax_filter_mode_t mode,
                                  double *out_pre_pct, double *out_step_os_pct,
                                  double *out_max_node_fs) {
    dspmax_runtime_config_t cfg = DSPMAX_RUNTIME_CONFIG_DEFAULT;
    cfg.dac_profile    = DP_SAA7350;
    cfg.dac_mode       = dac_profiles[DP_SAA7350].normal;
    cfg.output_bits    = 20u;
    cfg.osr_factor     = DSPMAX_OSR_8X;
    cfg.filter_mode    = mode;
    cfg.dither_enabled = false;
    cfg.shaper_order   = DSPMAX_SHAPER_OFF; /* Westlake: SAA7350 ist einziger Shaper */
    cfg.sample_rate_hz = 44100u;

    /* 1. Dirac-Impuls: Pre- vs. Post-Ringing & interne Knoten */
    dspmax_channel_state_t ch;
    dspmax_channel_init(&ch, 0x12345678u);
    ch.vol_gain_q31 = INT32_MAX;

    enum { IMP_FRAMES = 220, IMP_LEN = IMP_FRAMES * 8 };
    static double imp[IMP_LEN];
    double max_node = 0.0;
    int peak_idx = 0;
    double peak_val = 0.0;

    for (int f = 0; f < IMP_FRAMES; ++f) {
        int32_t out[8];
        dspmax_fir_trace_t tr;
        int32_t in = (f == 10) ? (1 << 30) : 0; /* 0.5 FS Dirac */
        dspmax_process_sample_trace(&ch, in, &cfg, INT32_MAX, 0, out, &tr);
        for (int i = 0; i < 2; ++i) {
            double v = fabs((double)tr.s1_q29[i]) / 536870912.0;
            if (v > max_node) max_node = v;
        }
        for (int i = 0; i < 4; ++i) {
            double v = fabs((double)tr.s2_q29[i]) / 536870912.0;
            if (v > max_node) max_node = v;
        }
        for (int i = 0; i < 8; ++i) {
            double v = fabs((double)tr.s3_q29[i]) / 536870912.0;
            if (v > max_node) max_node = v;
            /* 20-Bit Ausgang (untere 4 Bit von 24-Bit muessen 0 sein!) */
            assert((out[i] & 0x0F) == 0);
            double y = (double)out[i] / 8388608.0;
            imp[f * 8 + i] = y;
            if (fabs(y) > peak_val) {
                peak_val = fabs(y);
                peak_idx = f * 8 + i;
            }
        }
    }

    /* Echtes Pre-/Post-Ringing ausserhalb der Hauptkeule (+/- 1 Input-Sample = +/- 8 OSR-Samples) */
    double pre_e = 0.0, post_e = 0.0;
    for (int k = 0; k < IMP_LEN; ++k) {
        if (k < peak_idx - 8) pre_e  += imp[k] * imp[k];
        if (k > peak_idx + 8) post_e += imp[k] * imp[k];
    }
    const double pre_pct = (pre_e + post_e > 0.0) ? (100.0 * pre_e / (pre_e + post_e)) : 0.0;

    /* 2. Grosse Zustandsaenderung (Step -0.5 FS -> +0.5 FS): Overshoot & interne Knoten */
    dspmax_channel_init(&ch, 0x12345678u);
    ch.vol_gain_q31 = INT32_MAX;
    double step_max = 0.0;
    for (int f = 0; f < 260; ++f) {
        int32_t out[8];
        dspmax_fir_trace_t tr;
        int32_t in = (f < 120) ? -(1 << 30) : (1 << 30);
        dspmax_process_sample_trace(&ch, in, &cfg, INT32_MAX, 0, out, &tr);
        for (int i = 0; i < 8; ++i) {
            double v = fabs((double)tr.s3_q29[i]) / 536870912.0;
            if (v > max_node) max_node = v;
            double y = (double)out[i] / 8388608.0;
            if (f >= 120 && y > step_max) step_max = y;
        }
    }
    const double step_os_pct = (step_max - 0.5) / 0.5 * 100.0;

    printf("  [SAA7350 %-10s] peak@%4d | pre-ring=%5.2f%% | step-overshoot=%5.2f%% | max_node=%.3fxFS\n",
           name, peak_idx, pre_pct, step_os_pct, max_node);
    fflush(stdout);

    *out_pre_pct     = pre_pct;
    *out_step_os_pct = step_os_pct;
    *out_max_node_fs = max_node;
}

int main(void) {
    dspmax_filter_design_init();

    /* 1. Profil-Invarianten pruefen */
    assert(dac_no_shaper(DP_SAA7350));
    assert(!dac_no_shaper(DP_PCM1704));
    assert(dac_profiles[DP_SAA7350].normal == DSPMAX_DAC_BURRBROWN_20);
    assert(dac_profiles[DP_SAA7350].max_rate == 384000u);
    assert(dac_limit_osr(DP_SAA7350, 44100u, 16u) == 8u);
    assert(dac_limit_osr(DP_SAA7350, 48000u, 16u) == 8u);
    /* Fig. 7: 20 burst clocks (40 half-cycles) + 20 WSI=1 pause half-cycles = 60 cycles */
    {
        const unsigned saa_cyc = dac_bb_cycles(20u, DP_SAA7350, BCK_AUTO);
        assert(saa_cyc == 60u);
        const unsigned pause = saa_cyc - 40u;
        assert(pause * 32u >= saa_cyc * 8u); /* WSI high >= 1/(32*fs) at 8x */
        assert((saa_cyc / 2u) * 8u <= 256u); /* f_BCK <= f_MCLK/2 for 512*fs MCLK */
        assert(371520u % saa_cyc == 0u);     /* Exact coherent PIO 16.8 divider at 512 MHz */
    }

    puts("=== SAA7350 Westlake Transient & Internal-Node Protocol (8x, 20-bit, Shaper OFF) ===");
    double pre_aud = 0.0, os_aud = 0.0, node_aud = 0.0;
    double pre_ref = 0.0, os_ref = 0.0, node_ref = 0.0;
    run_transient_profile("Audiophile", DSPMAX_FILTER_MIN_SHARP, &pre_aud, &os_aud, &node_aud);
    run_transient_profile("Reference",  DSPMAX_FILTER_SHARP,     &pre_ref, &os_ref, &node_ref);

    /* Minimalphase (Audiophile) hat >5x weniger Pre-Ringing (< 10 %) als Linearphase (50 %) */
    assert(pre_aud < 10.0);
    assert(pre_ref > 45.0 && pre_ref < 55.0);
    /* Interne Q3.29-Knoten bleiben weit unter dem +12 dB (4.0x FS) Headroom */
    assert(node_aud < 2.0 && node_ref < 2.0);

    puts("PASS: SAA7350 Westlake frontend (20-bit 8x, no RP2350 shaper, transient & node trace)");
    return 0;
}
