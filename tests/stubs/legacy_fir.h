/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* Historical profiles for DSP-01 and response regression tests only.
 * Included after the shared coefficient design functions in fir_filter.c. */
#define FIR_S1_APOD_TAPS       127u /* Sym. Linear Phase Apodizing   (64 History, 64 MACs) */
#define FIR_S1_MIN_SLOW_TAPS   48u  /* Minimum Phase Slow            (24 History, 48 MACs) */
#define FIR_S1_LOW_DISP_TAPS   64u  /* Low Dispersion Short Delay    (32 History, 64 MACs) */
#define FIR_S1_SUPER_SLOW_TAPS 8u   /* Super Slow Roll-off (Spline)   (4 History,  8 MACs) */
/* --- Symmetrischer 2x-Polyphasen-Descriptor (fuer Apodizing: e0[i]==e0[len-1-i], e1[i]==e1[len-2-i]) --- */
typedef struct {
    const double *e0;   /* Laenge `len` (gerade), symmetrisch */
    const double *e1;   /* Laenge `len - 1` (ungerade), symmetrisch */
    uint32_t      len;
} sym_poly2_coeffs_t;

static int32_t g_q0_apod[FIR_HB_HIST(FIR_S1_APOD_TAPS)];
static int32_t g_q1_apod[FIR_HB_HIST(FIR_S1_APOD_TAPS)];
static int32_t g_q0_min_slow[FIR_S1_MIN_SLOW_TAPS / 2u];
static int32_t g_q1_min_slow[FIR_S1_MIN_SLOW_TAPS / 2u];
static int32_t g_q0_low_disp[FIR_S1_LOW_DISP_TAPS / 2u];
static int32_t g_q1_low_disp[FIR_S1_LOW_DISP_TAPS / 2u];
static int32_t g_q0_super_slow[FIR_S1_SUPER_SLOW_TAPS / 2u];
static int32_t g_q1_super_slow[FIR_S1_SUPER_SLOW_TAPS / 2u];
static double g_e0_apod[FIR_HB_HIST(FIR_S1_APOD_TAPS)];
static double g_e1_apod[FIR_HB_HIST(FIR_S1_APOD_TAPS)];
static double g_e0_min_slow[FIR_S1_MIN_SLOW_TAPS / 2u];
static double g_e1_min_slow[FIR_S1_MIN_SLOW_TAPS / 2u];

static double g_e0_low_disp[FIR_S1_LOW_DISP_TAPS / 2u];
static double g_e1_low_disp[FIR_S1_LOW_DISP_TAPS / 2u];

static double g_e0_super_slow[FIR_S1_SUPER_SLOW_TAPS / 2u];
static double g_e1_super_slow[FIR_S1_SUPER_SLOW_TAPS / 2u];

static sym_poly2_coeffs_t g_sym_apod;
static poly2_coeffs_t     g_p2_min_slow;
static poly2_coeffs_t     g_p2_low_disp;
static poly2_coeffs_t     g_p2_super_slow;

static void legacy_filter_design_init(void) {
    /* 2. Symmetrisches Linear Phase Apodizing (ES9039PRO, 127 Taps -> 64 gefaltete MACs) */
    {
        double h_apod[FIR_S1_APOD_TAPS];
        poly2_coeffs_t tmp;
        design_linear_lp(h_apod, FIR_S1_APOD_TAPS, 0.2225, 11.5);
        split_polyphase2(h_apod, FIR_S1_APOD_TAPS, g_e0_apod, g_e1_apod,
                         FIR_HB_HIST(FIR_S1_APOD_TAPS), &tmp);
        g_sym_apod.e0  = g_e0_apod;
        g_sym_apod.e1  = g_e1_apod;
        g_sym_apod.len = FIR_HB_HIST(FIR_S1_APOD_TAPS); /* 64 -> e0: 64 sym, e1: 63 sym */
    }

    /* 4. Short Delay / Minimum Phase Slow (48 Taps) */
    design_cepstrum_phase(FIR_S1_MIN_SLOW_TAPS, 0.225, 7.5, 1.0, 0u,
                          g_e0_min_slow, g_e1_min_slow, &g_p2_min_slow);

    /* 5. Low Dispersion Short Delay (64 Taps, alpha=0.55) */
    design_cepstrum_phase(FIR_S1_LOW_DISP_TAPS, 0.232, 9.0, 0.55, 6u,
                          g_e0_low_disp, g_e1_low_disp, &g_p2_low_disp);

    /* 6. Super Slow Roll-off (AK4191 Velvet Sound, 7-Tap Spline) */
    {
        static const double k_super_slow[FIR_S1_SUPER_SLOW_TAPS] = {
            0.0, 0.04, 0.21, 0.50, 0.21, 0.04, 0.0, 0.0
        };
        split_polyphase2(k_super_slow, FIR_S1_SUPER_SLOW_TAPS,
                         g_e0_super_slow, g_e1_super_slow,
                         FIR_S1_SUPER_SLOW_TAPS / 2u, &g_p2_super_slow);
    }

    convert_to_q30(g_e0_apod,       g_q0_apod,       FIR_HB_HIST(FIR_S1_APOD_TAPS));
    convert_to_q30(g_e1_apod,       g_q1_apod,       FIR_HB_HIST(FIR_S1_APOD_TAPS));
    convert_to_q30(g_e0_min_slow,   g_q0_min_slow,   FIR_S1_MIN_SLOW_TAPS / 2u);
    convert_to_q30(g_e1_min_slow,   g_q1_min_slow,   FIR_S1_MIN_SLOW_TAPS / 2u);
    convert_to_q30(g_e0_low_disp,   g_q0_low_disp,   FIR_S1_LOW_DISP_TAPS / 2u);
    convert_to_q30(g_e1_low_disp,   g_q1_low_disp,   FIR_S1_LOW_DISP_TAPS / 2u);
    convert_to_q30(g_e0_super_slow, g_q0_super_slow, FIR_S1_SUPER_SLOW_TAPS / 2u);
    convert_to_q30(g_e1_super_slow, g_q1_super_slow, FIR_S1_SUPER_SLOW_TAPS / 2u);
}

static inline int32_t q59_to_q29(int64_t acc);
/* Symmetrisch gefaltete 2x-Polyphasen-Interpolation (halbiert MACs fuer Apodizing!) */
static inline void sym_poly2_interp2(const int32_t *buf, uint32_t pos,
                                     const int32_t *e0, const int32_t *e1, uint32_t len,
                                     int32_t *y0, int32_t *y1) {
    const int32_t *x     = &buf[pos];
    const uint32_t half0 = len >> 1;
    const uint32_t len1  = len - 1u;
    const uint32_t half1 = len1 >> 1;

    int64_t a0 = 0;
    for (uint32_t i = 0u; i < half0; ++i) {
        a0 += (int64_t)e0[i] * (int64_t)(x[i] + x[len - 1u - i]);
    }

    int64_t a1 = (int64_t)e1[half1] * (int64_t)x[half1];
    for (uint32_t i = 0u; i < half1; ++i) {
        a1 += (int64_t)e1[i] * (int64_t)(x[i] + x[len1 - 1u - i]);
    }

    *y0 = q59_to_q29(a0);
    *y1 = q59_to_q29(a1);
}
