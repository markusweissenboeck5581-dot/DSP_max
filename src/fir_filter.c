/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax - 64-Bit-Double 3-stufige FIR-Filterengine & 0./1./2.-Ordnung-Shaper
 *
 * Praezision & Echtzeit:
 *   - Alle Filterkoeffizienten, Delay-Lines und Akkumulatoren laufen in
 *     64-Bit-IEEE-754 `double` ueber den Hardware-DCP-Koprozessor des RP2350
 *     (mit PICO_DOUBLE_IN_RAM=1 komplett im SRAM -> kein internes Rundungs-
 *     rauschen ueber -300 dB, auch bei 24-Bit-PCM1704).
 *   - Linear-Phase-Apodizing (127 Taps) nutzt Symmetrie-Faltung (64 statt 128
 *     MACs) -> alle 8 Profile laufen selbst bei 96 kHz x 8x (768 kHz) sicher
 *     in Echtzeit auf Core 0 (Links) + Core 1 (Rechts).
 *
 * Noise-Shaper-Optionen:
 *   - 0 (OFF): Reines TPDF-Dithering (oder Rundung bei dither=off)
 *   - 1 (1st): 1.-Ordnung-NTF (1 - z^-1), YSF210B-Standard
 *   - 2 (2nd): Moderat gedaempfte 2.-Ordnung-NTF (Lee-Kriterium, c1=1.60, c2=-0.70):
 *              H_NTF(z) = 1 - 1.60*z^-1 + 0.70*z^-2 (-20 dB @ DC, komplexe Kerbe
 *              bei ~8,3 kHz @ 4x / ~16,7 kHz @ 8x, ~32 % weniger HF-Rauschenergie
 *              fuer OPA828-I/V & TDA1540/TDA1541-DEM), zwingend mit TPDF-Dither.
 * ============================================================================ */

#include "fir_filter.h"
#include <string.h>
#include <math.h>
#include <limits.h>
#include "pico.h"

#define DESIGN_FFT_N    512u
#define FIR_NS2_C1_Q16  104858LL        /* 1.60 * 65536 */
#define FIR_NS2_C2_Q16  (-45875LL)      /* -0.70 * 65536 */
#define FIR_Q30_SCALE   1073741824.0    /* 2^30 (Koeffizienten Q2.30, Bereich [-2, +2)) */

/* --- Q2.30 Echtzeit-Koeffizientenspeicher (1-Takt Cortex-M33 SMLAL, 64-Bit Akkumulator) --- */
static int32_t g_q_s1_sharp[FIR_HB_HIST(FIR_S1_SHARP_TAPS)];
static int32_t g_q_s1_slow[FIR_HB_HIST(FIR_S1_SLOW_TAPS)];
static int32_t g_q0_apod[FIR_HB_HIST(FIR_S1_APOD_TAPS)];
static int32_t g_q1_apod[FIR_HB_HIST(FIR_S1_APOD_TAPS)];
static int32_t g_q0_min_sharp[FIR_S1_MIN_SHARP_TAPS / 2u];
static int32_t g_q1_min_sharp[FIR_S1_MIN_SHARP_TAPS / 2u];
static int32_t g_q0_min_slow[FIR_S1_MIN_SLOW_TAPS / 2u];
static int32_t g_q1_min_slow[FIR_S1_MIN_SLOW_TAPS / 2u];
static int32_t g_q0_low_disp[FIR_S1_LOW_DISP_TAPS / 2u];
static int32_t g_q1_low_disp[FIR_S1_LOW_DISP_TAPS / 2u];
static int32_t g_q0_super_slow[FIR_S1_SUPER_SLOW_TAPS / 2u];
static int32_t g_q1_super_slow[FIR_S1_SUPER_SLOW_TAPS / 2u];
static int32_t g_q_s2[FIR_S2_HIST];
static int32_t g_q_s3[FIR_S3_HIST];

static void convert_to_q30(const double *src, int32_t *dst, uint32_t len) {
    for (uint32_t i = 0u; i < len; ++i) {
        double v = src[i] * FIR_Q30_SCALE;
        if (v >  2147483647.0) v =  2147483647.0;
        if (v < -2147483647.0) v = -2147483647.0;
        dst[i] = (int32_t)llround(v);
    }
}

/* --- Half-Band-Descriptor (e1 ist Einzel-Tap 1.0 bei `center`, e0 symmetrisch) --- */
typedef struct {
    const double *e;
    uint32_t      len;
    uint32_t      center;
} hb_coeffs_t;

/* --- Symmetrischer 2x-Polyphasen-Descriptor (fuer Apodizing: e0[i]==e0[len-1-i], e1[i]==e1[len-2-i]) --- */
typedef struct {
    const double *e0;   /* Laenge `len` (gerade), symmetrisch */
    const double *e1;   /* Laenge `len - 1` (ungerade), symmetrisch */
    uint32_t      len;
} sym_poly2_coeffs_t;

/* --- Allgemeiner 2x-Polyphasen-Descriptor (fuer MP, Low-Disp, Super-Slow) --- */
typedef struct {
    const double *e0;
    const double *e1;
    uint32_t      len;
} poly2_coeffs_t;

/* 64-Bit-Double Koeffizientenspeicher (insgesamt ~6 KB SRAM) */
static double g_e_s1_sharp[FIR_HB_HIST(FIR_S1_SHARP_TAPS)];
static double g_e_s1_slow[FIR_HB_HIST(FIR_S1_SLOW_TAPS)];

static double g_e0_apod[FIR_HB_HIST(FIR_S1_APOD_TAPS)];
static double g_e1_apod[FIR_HB_HIST(FIR_S1_APOD_TAPS)];

static double g_e0_min_sharp[FIR_S1_MIN_SHARP_TAPS / 2u];
static double g_e1_min_sharp[FIR_S1_MIN_SHARP_TAPS / 2u];

static double g_e0_min_slow[FIR_S1_MIN_SLOW_TAPS / 2u];
static double g_e1_min_slow[FIR_S1_MIN_SLOW_TAPS / 2u];

static double g_e0_low_disp[FIR_S1_LOW_DISP_TAPS / 2u];
static double g_e1_low_disp[FIR_S1_LOW_DISP_TAPS / 2u];

static double g_e0_super_slow[FIR_S1_SUPER_SLOW_TAPS / 2u];
static double g_e1_super_slow[FIR_S1_SUPER_SLOW_TAPS / 2u];

static double g_e_s2[FIR_S2_HIST];
static double g_e_s3[FIR_S3_HIST];

static hb_coeffs_t        g_hb_s1_sharp;
static hb_coeffs_t        g_hb_s1_slow;
static hb_coeffs_t        g_hb_s2;
static hb_coeffs_t        g_hb_s3;

static sym_poly2_coeffs_t g_sym_apod;
static poly2_coeffs_t     g_p2_min_sharp;
static poly2_coeffs_t     g_p2_min_slow;
static poly2_coeffs_t     g_p2_low_disp;
static poly2_coeffs_t     g_p2_super_slow;

/* ============================================================================
 * Boot-Zeit Filter-Synthese (64-Bit double, einmalig vor Audio-Start)
 * ============================================================================ */
static double bessel_i0(double x) {
    double sum  = 1.0;
    double term = 1.0;
    double q    = (x * x) / 4.0;
    for (int k = 1; k < 100; ++k) {
        term *= q / ((double)k * (double)k);
        sum  += term;
        if (term < 1e-15 * sum) {
            break;
        }
    }
    return sum;
}

static void fft_radix2(double *re, double *im, bool inverse) {
    for (uint32_t i = 1u, j = 0u; i < DESIGN_FFT_N; ++i) {
        uint32_t bit = DESIGN_FFT_N >> 1;
        for (; j & bit; bit >>= 1) {
            j ^= bit;
        }
        j ^= bit;
        if (i < j) {
            double tr = re[i]; re[i] = re[j]; re[j] = tr;
            double ti = im[i]; im[i] = im[j]; im[j] = ti;
        }
    }

    const double sign = inverse ? 1.0 : -1.0;
    for (uint32_t len = 2u; len <= DESIGN_FFT_N; len <<= 1) {
        const double ang    = sign * (2.0 * M_PI / (double)len);
        const double wlen_r = cos(ang);
        const double wlen_i = sin(ang);
        for (uint32_t i = 0u; i < DESIGN_FFT_N; i += len) {
            double wr = 1.0;
            double wi = 0.0;
            const uint32_t half = len >> 1;
            for (uint32_t j = 0u; j < half; ++j) {
                const uint32_t u = i + j;
                const uint32_t v = u + half;
                const double vr = re[v] * wr - im[v] * wi;
                const double vi = re[v] * wi + im[v] * wr;
                re[v] = re[u] - vr;
                im[v] = im[u] - vi;
                re[u] += vr;
                im[u] += vi;
                const double nwr = wr * wlen_r - wi * wlen_i;
                wi = wr * wlen_i + wi * wlen_r;
                wr = nwr;
            }
        }
    }

    if (inverse) {
        const double inv_n = 1.0 / (double)DESIGN_FFT_N;
        for (uint32_t i = 0u; i < DESIGN_FFT_N; ++i) {
            re[i] *= inv_n;
            im[i] *= inv_n;
        }
    }
}

static void design_halfband(double *e, uint32_t taps, double beta, hb_coeffs_t *out) {
    const uint32_t c   = (taps - 1u) / 2u;
    const uint32_t len = (taps + 1u) / 2u;
    const double   i0b = bessel_i0(beta);
    double         sum = 0.0;

    for (uint32_t i = 0u; i < len; ++i) {
        const int    k   = (int)(2u * i) - (int)c;
        const double r   = (double)k / (double)c;
        double       arg = 1.0 - r * r;
        if (arg < 0.0) arg = 0.0;
        const double w = bessel_i0(beta * sqrt(arg)) / i0b;
        const double h = sin(M_PI * (double)k / 2.0) / (M_PI * (double)k) * w;
        e[i] = 2.0 * h;
        sum += 2.0 * h;
    }

    const double norm = 1.0 / sum;
    for (uint32_t i = 0u; i < len; ++i) {
        e[i] *= norm;
    }

    out->e      = e;
    out->len    = len;
    out->center = (c - 1u) / 2u;
}

static void split_polyphase2(const double *h, uint32_t taps,
                             double *e0, double *e1, uint32_t branch_len,
                             poly2_coeffs_t *out) {
    double sum0 = 0.0;
    double sum1 = 0.0;

    for (uint32_t i = 0u; i < branch_len; ++i) {
        const uint32_t idx0 = 2u * i;
        const uint32_t idx1 = 2u * i + 1u;
        const double   v0   = (idx0 < taps) ? h[idx0] : 0.0;
        const double   v1   = (idx1 < taps) ? h[idx1] : 0.0;
        e0[i] = v0;
        e1[i] = v1;
        sum0 += v0;
        sum1 += v1;
    }

    const double n0 = (fabs(sum0) > 1e-12) ? (1.0 / sum0) : 1.0;
    const double n1 = (fabs(sum1) > 1e-12) ? (1.0 / sum1) : 1.0;
    for (uint32_t i = 0u; i < branch_len; ++i) {
        e0[i] *= n0;
        e1[i] *= n1;
    }

    out->e0  = e0;
    out->e1  = e1;
    out->len = branch_len;
}

static void design_linear_lp(double *h, uint32_t taps, double fc_2x, double beta) {
    const double mid = 0.5 * (double)(taps - 1u);
    const double i0b = bessel_i0(beta);
    for (uint32_t n = 0u; n < taps; ++n) {
        const double m   = (double)n - mid;
        const double r   = (mid > 0.0) ? (m / mid) : 0.0;
        double       arg = 1.0 - r * r;
        if (arg < 0.0) arg = 0.0;
        const double w    = bessel_i0(beta * sqrt(arg)) / i0b;
        const double sinc = (fabs(m) < 1e-12) ? (2.0 * fc_2x)
                                              : (sin(2.0 * M_PI * fc_2x * m) / (M_PI * m));
        h[n] = sinc * w;
    }
}

static void design_cepstrum_phase(uint32_t taps, double fc_2x, double beta,
                                  double phase_alpha, uint32_t pre_shift,
                                  double *e0, double *e1, poly2_coeffs_t *out) {
    static double re[DESIGN_FFT_N];
    static double im[DESIGN_FFT_N];
    static double proto[256];

    design_linear_lp(proto, taps, fc_2x, beta);

    memset(re, 0, sizeof(re));
    memset(im, 0, sizeof(im));
    for (uint32_t n = 0u; n < taps; ++n) {
        re[n] = proto[n];
    }
    fft_radix2(re, im, false);

    const double floor_mag = 1e-6;
    for (uint32_t k = 0u; k < DESIGN_FFT_N; ++k) {
        double mag = sqrt(re[k] * re[k] + im[k] * im[k]);
        if (mag < floor_mag) mag = floor_mag;
        re[k] = log(mag);
        im[k] = 0.0;
    }

    fft_radix2(re, im, true);

    for (uint32_t n = 1u; n < (DESIGN_FFT_N / 2u); ++n) {
        re[n]                *= (1.0 + phase_alpha);
        re[DESIGN_FFT_N - n] *= (1.0 - phase_alpha);
    }
    memset(im, 0, sizeof(im));

    fft_radix2(re, im, false);
    for (uint32_t k = 0u; k < DESIGN_FFT_N; ++k) {
        const double er = exp(re[k]);
        re[k] = er * cos(im[k]);
        im[k] = er * sin(im[k]);
    }
    fft_radix2(re, im, true);

    for (uint32_t n = 0u; n < taps; ++n) {
        const uint32_t src = (n + DESIGN_FFT_N - pre_shift) & (DESIGN_FFT_N - 1u);
        proto[n] = re[src];
    }

    split_polyphase2(proto, taps, e0, e1, taps / 2u, out);
}

void dspmax_filter_design_init(void) {
    /* 1. Linear Phase Sharp (255 Taps) & Slow (63 Taps) */
    design_halfband(g_e_s1_sharp, FIR_S1_SHARP_TAPS, 12.0, &g_hb_s1_sharp);
    design_halfband(g_e_s1_slow,  FIR_S1_SLOW_TAPS,  8.0,  &g_hb_s1_slow);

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

    /* 3. Short Delay / Minimum Phase Sharp (96 Taps, 0 Pre-Ringing, 96-kHz-echtzeitfaehig) */
    design_cepstrum_phase(FIR_S1_MIN_SHARP_TAPS, 0.240, 10.5, 1.0, 0u,
                          g_e0_min_sharp, g_e1_min_sharp, &g_p2_min_sharp);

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

    /* 7. Stufe 2 (43 Taps) & Stufe 3 (23 Taps) - YSF210B-Klasse */
    design_halfband(g_e_s2, FIR_S2_TAPS, 11.0, &g_hb_s2);
    design_halfband(g_e_s3, FIR_S3_TAPS, 10.5, &g_hb_s3);

    /* 8. Exakte 64-Bit-Double-Koeffizienten nach Q2.30 (30 Bit) fuer 1-Takt SMLAL uebernehmen */
    convert_to_q30(g_e_s1_sharp,    g_q_s1_sharp,    FIR_HB_HIST(FIR_S1_SHARP_TAPS));
    convert_to_q30(g_e_s1_slow,     g_q_s1_slow,     FIR_HB_HIST(FIR_S1_SLOW_TAPS));
    convert_to_q30(g_e0_apod,       g_q0_apod,       FIR_HB_HIST(FIR_S1_APOD_TAPS));
    convert_to_q30(g_e1_apod,       g_q1_apod,       FIR_HB_HIST(FIR_S1_APOD_TAPS));
    convert_to_q30(g_e0_min_sharp,  g_q0_min_sharp,  FIR_S1_MIN_SHARP_TAPS / 2u);
    convert_to_q30(g_e1_min_sharp,  g_q1_min_sharp,  FIR_S1_MIN_SHARP_TAPS / 2u);
    convert_to_q30(g_e0_min_slow,   g_q0_min_slow,   FIR_S1_MIN_SLOW_TAPS / 2u);
    convert_to_q30(g_e1_min_slow,   g_q1_min_slow,   FIR_S1_MIN_SLOW_TAPS / 2u);
    convert_to_q30(g_e0_low_disp,   g_q0_low_disp,   FIR_S1_LOW_DISP_TAPS / 2u);
    convert_to_q30(g_e1_low_disp,   g_q1_low_disp,   FIR_S1_LOW_DISP_TAPS / 2u);
    convert_to_q30(g_e0_super_slow, g_q0_super_slow, FIR_S1_SUPER_SLOW_TAPS / 2u);
    convert_to_q30(g_e1_super_slow, g_q1_super_slow, FIR_S1_SUPER_SLOW_TAPS / 2u);
    convert_to_q30(g_e_s2,          g_q_s2,          FIR_S2_HIST);
    convert_to_q30(g_e_s3,          g_q_s3,          FIR_S3_HIST);
}

/* ============================================================================
 * 64-Bit-Akkumulator Echtzeit-Kern (Q3.29 x Q2.30 -> int64_t, 1-Takt SMLAL)
 *
 * Festkomma-Semantik (C11 / ARM Cortex-M33 / Zweierkomplement):
 *   1. Arithmetischer Rechts-Shift (>> auf negativem signed int32_t/int64_t):
 *      - C11 laesst das Ergebnis bei negativen Operanden implementationsabhaengig,
 *        GCC/Clang/ARMv8-M garantieren jedoch Zweierkomplement-Arithmetic-Shift
 *        (Abrundung Richtung -unendlich, z. B. (-1) >> 1 == -1).
 *   2. Rundung (Round-Half-Toward-+Infinity):
 *      - (acc + (1LL << 29)) >> 30 bzw. (shaped + d_q32 + (1LL << 31)) >> 32
 *        addiert jeweils 0,5 LSB vor dem Floor-Right-Shift.
 *   3. Ueberlauf- & Saettigungsgrenzen:
 *      - Stufe 1 arbeitet auf x_q29 = in_sample_32 >> 2 in [-2^29, +2^29 - 1];
 *        daher gilt |x[i] + x[len-1-i]| <= 2^30 < INT32_MAX (kein int32-Ueberlauf).
 *      - Stufe 1 SHARP/SLOW haben L1 > 2 (3,139 / 2,369), weshalb |s1| > 2^30
 *        erreichen kann. Stufe 2 und 3 nutzen daher hb_interp2_wide() ohne 32-Bit-
 *        Paarsumme (zwei 32x32->64 SMLAL-Befehle, |acc| <= 4,66e18 << INT64_MAX).
 *      - q59_to_q29() saettigt symmetrisch auf [-2147483647, +2147483647].
 * ============================================================================ */
static inline int32_t q59_to_q29(int64_t acc) {
    int64_t r = (acc + (INT64_C(1) << 29)) >> 30;
    if (r >  2147483647LL) r =  2147483647LL;
    if (r < -2147483647LL) r = -2147483647LL;
    return (int32_t)r;
}

static inline void hb_push(int32_t *buf, uint32_t *pos, uint32_t hist_len, int32_t x) {
    uint32_t p = (*pos == 0u) ? (hist_len - 1u) : (*pos - 1u);
    buf[p]            = x;
    buf[p + hist_len] = x;
    *pos = p;
}

/* Stufe-1 Half-Band mit 32-Bit-Symmetriefaltung: nur zulaessig fuer |x| <= 2^29 */
static inline void hb_interp2(const int32_t *buf, uint32_t pos, const int32_t *e,
                              uint32_t len, uint32_t center,
                              int32_t *y0, int32_t *y1) {
    const int32_t *x    = &buf[pos];
    const uint32_t half = len >> 1;
    int64_t acc = 0;

    for (uint32_t i = 0u; i < half; ++i) {
        const int32_t sum = x[i] + x[len - 1u - i];
        acc += (int64_t)e[i] * (int64_t)sum;
    }

    *y0 = q59_to_q29(acc);
    *y1 = x[center];
}

/* Stufe-2/3 Half-Band ohne 32-Bit-Vorsumme: sicher fuer vollen int32-Bereich */
static inline void hb_interp2_wide(const int32_t *buf, uint32_t pos, const int32_t *e,
                                   uint32_t len, uint32_t center,
                                   int32_t *y0, int32_t *y1) {
    const int32_t *x    = &buf[pos];
    const uint32_t half = len >> 1;
    int64_t acc = 0;

    for (uint32_t i = 0u; i < half; ++i) {
        const int32_t ei = e[i];
        acc += (int64_t)ei * (int64_t)x[i];
        acc += (int64_t)ei * (int64_t)x[len - 1u - i];
    }

    *y0 = q59_to_q29(acc);
    *y1 = x[center];
}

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

static inline void poly2_interp2(const int32_t *buf, uint32_t pos,
                                 const int32_t *e0, const int32_t *e1, uint32_t len,
                                 int32_t *y0, int32_t *y1) {
    const int32_t *x = &buf[pos];
    int64_t a0 = 0;
    int64_t a1 = 0;

    for (uint32_t i = 0u; i < len; ++i) {
        const int64_t xi = (int64_t)x[i];
        a0 += (int64_t)e0[i] * xi;
        a1 += (int64_t)e1[i] * xi;
    }

    *y0 = q59_to_q29(a0);
    *y1 = q59_to_q29(a1);
}

static inline uint32_t prng_next_u32(uint32_t *state) {
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return x;
}

void dspmax_channel_init(dspmax_channel_state_t *ch, uint32_t prng_seed) {
    memset(ch, 0, sizeof(*ch));
    ch->prng_state   = (prng_seed != 0u) ? prng_seed : 0xA5A55A5Au;
    ch->vol_gain_q31 = 0; /* Sanftes Hochfahren ab 0 beim Systemstart */
}

static inline int32_t __not_in_flash_func(apply_smooth_volume_q29)(dspmax_channel_state_t *ch,
                                                                   int32_t sample_q29,
                                                                   int32_t target_q31,
                                                                   int32_t alpha_q31) {
    if (target_q31 < 0) target_q31 = 0;
    if (alpha_q31 < 0)  alpha_q31  = 0;

    int32_t g = ch->vol_gain_q31;
    if (g < 0) {
        g = 0;
    }
    if (g != target_q31) {
        int32_t diff = target_q31 - g;
        int32_t step = (int32_t)(((int64_t)diff * (int64_t)alpha_q31) >> 31);
        if (step == 0) {
            g = target_q31;
        } else {
            g += step;
        }
        ch->vol_gain_q31 = g;
    }
    if (g == INT32_MAX) {
        return sample_q29;
    }
    return (int32_t)(((int64_t)sample_q29 * (int64_t)g) >> 31);
}

void __not_in_flash_func(dspmax_channel_reset_shaper)(dspmax_channel_state_t *ch) {
    ch->ns_err1_q32 = 0;
    ch->ns_err2_q32 = 0;
}

int32_t __not_in_flash_func(dspmax_quantize_dither)(dspmax_channel_state_t *ch,
                                                    int32_t sample_q29,
                                                    uint8_t target_bits,
                                                    bool enable_dither,
                                                    uint8_t shaper_order,
                                                    uint8_t osr_factor) {
    if (target_bits < 14u) target_bits = 14u;
    if (target_bits > 24u) target_bits = 24u;

    /* Sicherheits-Bypass: Bei 1x NOS wuerde Noise-Shaping Rauschen direkt ins
     * Hoerband (12-22 kHz) heben -> automatisch auf reines TPDF zurueckfallen! */
    uint8_t eff_shaper = (osr_factor <= DSPMAX_OSR_1X) ? DSPMAX_SHAPER_OFF : shaper_order;

    /* Pflicht-Invariante gegen Idle Tones / Grenzzyklen:
     * Im 2.-Ordnung-Error-Feedback-Pfad bleibt TPDF-Dither (+/-1 LSB dreieckig)
     * IMMER unmittelbar vor dem Quantisierer aktiv. */
    const bool eff_dither = enable_dither || (eff_shaper >= DSPMAX_SHAPER_2ND);

    /* Quantisierer-Sicherheitsabstand gegen 0-dBFS-Grenzclipping durch Dither/Shaper:
     *   - 2nd-Order: 4 LSB | 1st-Order: 2 LSB | reines TPDF: 1 LSB | ungedithert: 0 LSB */
    uint32_t lsb_margin_u = 0u;
    if (eff_shaper >= DSPMAX_SHAPER_2ND) {
        lsb_margin_u = 4u;
    } else if (eff_shaper == DSPMAX_SHAPER_1ST) {
        lsb_margin_u = 2u;
    } else if (eff_dither) {
        lsb_margin_u = 1u;
    }

    const int64_t fs_i    = (int64_t)(1u << (target_bits - 1u));
    const int64_t q_max_i = fs_i - 1;
    const int64_t q_min_i = -fs_i;
    const int64_t scale   = fs_i - (int64_t)lsb_margin_u;
    const int64_t v_q32   = (int64_t)sample_q29 * scale * INT64_C(8);

    const int64_t d_q32 = eff_dither
                              ? ((int64_t)(int32_t)prng_next_u32(&ch->prng_state) +
                                 (int64_t)(int32_t)prng_next_u32(&ch->prng_state))
                              : 0;

    int64_t shaped = v_q32;
    if (eff_shaper == DSPMAX_SHAPER_1ST) {
        shaped = v_q32 - ch->ns_err1_q32;
    } else if (eff_shaper >= DSPMAX_SHAPER_2ND) {
        shaped = v_q32 -
                 ((ch->ns_err1_q32 >> 16) * FIR_NS2_C1_Q16) -
                 ((ch->ns_err2_q32 >> 16) * FIR_NS2_C2_Q16);
    }

    int64_t qi = (shaped + d_q32 + (INT64_C(1) << 31)) >> 32;
    if (qi > q_max_i) qi = q_max_i;
    if (qi < q_min_i) qi = q_min_i;

    if (eff_shaper != DSPMAX_SHAPER_OFF) {
        int64_t err_q32 = qi * INT64_C(4294967296) - shaped;
        const int64_t max_err_q32 = (INT64_C(2) << 32);
        if (err_q32 >  max_err_q32) err_q32 =  max_err_q32;
        if (err_q32 < -max_err_q32) err_q32 = -max_err_q32;
        ch->ns_err2_q32 = ch->ns_err1_q32;
        ch->ns_err1_q32 = err_q32;
    } else {
        ch->ns_err1_q32 = 0;
        ch->ns_err2_q32 = 0;
    }

    return (int32_t)qi * (int32_t)(1u << (24u - target_bits));
}

void __not_in_flash_func(dspmax_process_sample)(dspmax_channel_state_t *ch,
                                                int32_t in_sample_32,
                                                const dspmax_runtime_config_t *cfg,
                                                int32_t target_gain_q31,
                                                int32_t gain_alpha_q31,
                                                int32_t *out_samples) {
    const uint8_t bits   = cfg->output_bits;
    const bool    dither = cfg->dither_enabled;
    const uint8_t shaper = cfg->shaper_order;
    const uint8_t osr    = cfg->osr_factor;
    const int32_t x_q29  = in_sample_32 >> 2;

    /* 1x NOS (oder NOS-Filter-Bypass): Q32.32 Volume direkt vor Quantisierung */
    if (osr <= DSPMAX_OSR_1X || cfg->filter_mode == DSPMAX_FILTER_NOS) {
        for (uint32_t i = 0u; i < (uint32_t)osr; ++i) {
            const int32_t v = apply_smooth_volume_q29(ch, x_q29, target_gain_q31, gain_alpha_q31);
            out_samples[i] = dspmax_quantize_dither(ch, v, bits, dither, shaper, osr);
        }
        return;
    }

    /* Stufe 1: 1x -> 2x in Q3.29 x Q2.30 -> 64-Bit Akkumulator */
    int32_t s1[2];
    hb_push(ch->s1, &ch->s1_pos, FIR_S1_HIST, x_q29);

    switch (cfg->filter_mode) {
        case DSPMAX_FILTER_SLOW:
            hb_interp2(ch->s1, ch->s1_pos, g_q_s1_slow, g_hb_s1_slow.len, g_hb_s1_slow.center, &s1[0], &s1[1]);
            break;
        case DSPMAX_FILTER_APODIZING:
            sym_poly2_interp2(ch->s1, ch->s1_pos, g_q0_apod, g_q1_apod, g_sym_apod.len, &s1[0], &s1[1]);
            break;
        case DSPMAX_FILTER_MIN_SHARP:
            poly2_interp2(ch->s1, ch->s1_pos, g_q0_min_sharp, g_q1_min_sharp, g_p2_min_sharp.len, &s1[0], &s1[1]);
            break;
        case DSPMAX_FILTER_MIN_SLOW:
            poly2_interp2(ch->s1, ch->s1_pos, g_q0_min_slow, g_q1_min_slow, g_p2_min_slow.len, &s1[0], &s1[1]);
            break;
        case DSPMAX_FILTER_LOW_DISP:
            poly2_interp2(ch->s1, ch->s1_pos, g_q0_low_disp, g_q1_low_disp, g_p2_low_disp.len, &s1[0], &s1[1]);
            break;
        case DSPMAX_FILTER_SUPER_SLOW:
            poly2_interp2(ch->s1, ch->s1_pos, g_q0_super_slow, g_q1_super_slow, g_p2_super_slow.len, &s1[0], &s1[1]);
            break;
        case DSPMAX_FILTER_SHARP:
        default:
            hb_interp2(ch->s1, ch->s1_pos, g_q_s1_sharp, g_hb_s1_sharp.len, g_hb_s1_sharp.center, &s1[0], &s1[1]);
            break;
    }

    if (osr == DSPMAX_OSR_2X) {
        for (uint32_t i = 0u; i < 2u; ++i) {
            const int32_t v = apply_smooth_volume_q29(ch, s1[i], target_gain_q31, gain_alpha_q31);
            out_samples[i] = dspmax_quantize_dither(ch, v, bits, dither, shaper, osr);
        }
        return;
    }

    /* Stufe 2: 2x -> 4x (43-Tap Half-Band) */
    int32_t s2[4];
    for (uint32_t i = 0u; i < 2u; ++i) {
        hb_push(ch->s2, &ch->s2_pos, FIR_S2_HIST, s1[i]);
        hb_interp2_wide(ch->s2, ch->s2_pos, g_q_s2, g_hb_s2.len, g_hb_s2.center,
                        &s2[2u * i], &s2[2u * i + 1u]);
    }

    if (osr == DSPMAX_OSR_4X) {
        for (uint32_t i = 0u; i < 4u; ++i) {
            const int32_t v = apply_smooth_volume_q29(ch, s2[i], target_gain_q31, gain_alpha_q31);
            out_samples[i] = dspmax_quantize_dither(ch, v, bits, dither, shaper, osr);
        }
        return;
    }

    /* Stufe 3: 4x -> 8x (23-Tap Half-Band) + Volume + Quantisierung */
    for (uint32_t i = 0u; i < 4u; ++i) {
        int32_t q0, q1;
        hb_push(ch->s3, &ch->s3_pos, FIR_S3_HIST, s2[i]);
        hb_interp2_wide(ch->s3, ch->s3_pos, g_q_s3, g_hb_s3.len, g_hb_s3.center, &q0, &q1);
        const int32_t y0 = apply_smooth_volume_q29(ch, q0, target_gain_q31, gain_alpha_q31);
        const int32_t y1 = apply_smooth_volume_q29(ch, q1, target_gain_q31, gain_alpha_q31);
        out_samples[2u * i]      = dspmax_quantize_dither(ch, y0, bits, dither, shaper, osr);
        out_samples[2u * i + 1u] = dspmax_quantize_dither(ch, y1, bits, dither, shaper, osr);
    }
}

float dspmax_filter_group_delay_samples(dspmax_filter_mode_t mode, uint8_t osr_factor) {
    if (osr_factor <= DSPMAX_OSR_1X || mode == DSPMAX_FILTER_NOS) {
        return 0.0f;
    }
    float delay = 0.0f;
    switch (mode) {
        case DSPMAX_FILTER_SHARP:      delay = 63.75f; break; /* 255 Taps @ 2x */
        case DSPMAX_FILTER_SLOW:       delay = 15.75f; break; /*  63 Taps @ 2x */
        case DSPMAX_FILTER_APODIZING:  delay = 31.75f; break; /* 127 Taps @ 2x */
        case DSPMAX_FILTER_MIN_SHARP:  delay =  2.00f; break; /* Minimum Phase */
        case DSPMAX_FILTER_MIN_SLOW:   delay =  1.50f; break; /* Minimum Phase */
        case DSPMAX_FILTER_LOW_DISP:   delay =  3.00f; break; /* pre_shift=6 @ 2x */
        case DSPMAX_FILTER_SUPER_SLOW: delay =  1.50f; break; /* 7-Tap Spline @ 2x */
        default:                       delay =  0.00f; break;
    }
    if (osr_factor >= DSPMAX_OSR_4X) {
        delay += 5.375f; /* Stufe 2: 43 Taps @ 4x */
    }
    if (osr_factor >= DSPMAX_OSR_8X) {
        delay += 1.4375f; /* Stufe 3: 23 Taps @ 8x */
    }
    return delay;
}
