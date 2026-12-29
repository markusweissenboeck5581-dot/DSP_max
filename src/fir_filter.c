/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax - Three-stage fixed-point FIR and noise shaper.
 * Double precision is used for coefficient design at boot.
 * Audio uses Q3.29 samples, Q2.30 coefficients and 64-bit accumulators.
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

/* Chebyshev-optimale Multi-Bit NTF-Koeffizienten (Q16, symmetrisch -> max. 2 Multiplikationen!):
 *   Tier 0: out_fs >= 300 kHz (8x @ 44.1/48k, 4x @ 88.2/96k, 2x @ 176.4/192k)
 *   Tier 1: out_fs >= 150 kHz (4x @ 44.1/48k, 2x @ 88.2/96k)
 *   Tier 2: out_fs <  150 kHz (2x @ 44.1/48k)
 *   Order 3: fb = a1*(e1 - e2) + e3
 *   Order 4: fb = a1*(e1 + e3) - a2*e2 - e4
 *   Order 5: fb = a1*(e1 - e4) - a2*(e2 - e3) + e5  (Full-In Extreme: 14b ~163 dB / 16b ~175 dB!) */
static const int64_t k_ns3_a1_q16[3] = { 190421LL, 172445LL, 108866LL };
static const int64_t k_ns4_a1_q16[3] = { 253895LL, 229926LL, 145065LL };
static const int64_t k_ns4_a2_q16[3] = { 376849LL, 330801LL, 187499LL };
static const int64_t k_ns5_a1_q16[3] = { 317369LL, 287407LL, 181333LL };
static const int64_t k_ns5_a2_q16[3] = { 624752LL, 539543LL, 284436LL };

/* Redbook De-Emphasis (50 us / 15 us) Q2.30 Koeffizienten & Auto-Status (SRAM) */
static volatile bool    g_deemph_auto_flag = false;
static volatile int32_t g_deemph_b0_q30    = 1073741824; /* 1.0 */
static volatile int32_t g_deemph_b1_q30    = 0;
static volatile int32_t g_deemph_a1_q30    = 0;
static uint32_t         g_deemph_fs_hz     = 0u;

void dspmax_filter_set_deemph_state(bool auto_detected, uint32_t out_fs_hz) {
    g_deemph_auto_flag = auto_detected;
    if (out_fs_hz < 44100u || out_fs_hz == g_deemph_fs_hz) {
        return;
    }
    /* Exakte bilineare Transformation fuer H(s) = (1 + s*T2) / (1 + s*T1),
     * T1 = 50 us, T2 = 15 us, bei OSR-Rate (z. B. 352,8 kHz: < 0,004 dB Fehler bis 20 kHz!) */
    const double fs = (double)out_fs_hz;
    const double k  = 2.0 * fs;
    const double t1 = 50.0e-6;
    const double t2 = 15.0e-6;
    const double a0 = 1.0 + k * t1;
    const double b0 = (1.0 + k * t2) / a0;
    const double b1 = (1.0 - k * t2) / a0;
    const double a1 = (1.0 - k * t1) / a0;
    g_deemph_b0_q30 = (int32_t)llround(b0 * FIR_Q30_SCALE);
    g_deemph_b1_q30 = (int32_t)llround(b1 * FIR_Q30_SCALE);
    g_deemph_a1_q30 = (int32_t)llround(a1 * FIR_Q30_SCALE);
    g_deemph_fs_hz  = out_fs_hz;
}

/* --- Q2.30 Echtzeit-Koeffizientenspeicher (1-Takt Cortex-M33 SMLAL, 64-Bit Akkumulator) --- */
// 4x at 176.4/192 kHz has a substantially wider transition band
// above the audio band than 4x at 44.1 kHz.
enum { HR_REF=55, HR_LEGACY=47, HR_MIN=40, HR_S2=23 };
_Alignas(8) static int32_t hr_ref[FIR_HB_HIST(HR_REF)], hr_legacy[FIR_HB_HIST(HR_LEGACY)];
_Alignas(8) static int32_t hr_even[HR_MIN/2], hr_odd[HR_MIN/2], hr_s2[FIR_HB_HIST(HR_S2)];
_Alignas(8) static int32_t g_ref8[FIR_S1_HIST];
_Alignas(8) static int32_t g_audio8_even[FIR_AUDIO_8X_TAPS / 2u];
_Alignas(8) static int32_t g_audio8_odd[FIR_AUDIO_8X_TAPS / 2u];
_Alignas(8) static int32_t g_q_s1_sharp[FIR_HB_HIST(FIR_S1_SHARP_TAPS)];
#ifdef DSPMAX_TEST_LEGACY_FIR
_Alignas(8) static int32_t g_q_s1_slow[FIR_HB_HIST(FIR_S1_SLOW_TAPS)];
#endif
_Alignas(8) static int32_t g_q0_min_sharp[FIR_S1_MIN_SHARP_TAPS / 2u];
_Alignas(8) static int32_t g_q1_min_sharp[FIR_S1_MIN_SHARP_TAPS / 2u];
_Alignas(8) static int32_t g_q_leg_7030[FIR_HB_HIST(FIR_LEG_7030_TAPS)];
_Alignas(8) static int32_t g_q_leg_7220[FIR_HB_HIST(FIR_LEG_7220_TAPS)];
_Alignas(8) static int32_t g_q_leg_5847[FIR_HB_HIST(FIR_LEG_5847_TAPS)];
_Alignas(8) static int32_t g_q_s2[FIR_S2_HIST];
_Alignas(8) static int32_t g_q_s3[FIR_S3_HIST];
_Alignas(8) static int32_t g_q_s4[FIR_S4_HIST];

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

/* Two polyphase branches for Audiophile (minimum-phase). */
typedef struct {
    const double *e0;
    const double *e1;
    uint32_t      len;
} poly2_coeffs_t;

/* Boot-time coefficient descriptors (tiny metadata; design buffers share scratch). */
static hb_coeffs_t        g_hb_s1_sharp;
#ifdef DSPMAX_TEST_LEGACY_FIR
static hb_coeffs_t        g_hb_s1_slow;
#endif
static hb_coeffs_t        g_hb_s2;
static hb_coeffs_t        g_hb_s3;
static hb_coeffs_t        g_hb_s4;

static poly2_coeffs_t     g_p2_min_sharp;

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

    /* Reuse `im` as prototype buffer before FFT to save 1.8 KB permanent .bss. */
    design_linear_lp(im, taps, fc_2x, beta);

    memset(re, 0, sizeof(re));
    memcpy(re, im, (size_t)taps * sizeof(double));
    memset(im, 0, sizeof(im));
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
        im[n] = re[src];
    }

    split_polyphase2(im, taps, e0, e1, taps / 2u, out);
}

#ifdef DSPMAX_TEST_LEGACY_FIR
#include "legacy_fir.h"
#endif

void dspmax_filter_design_init(void) {
    hdcd_tables_init();
    dspmax_filter_set_deemph_state(false, 352800u);
    /* Design once at boot. Reuse a single scratch buffer to save ~3.9 KB permanent .bss. */
    static double scratch[FIR_AUDIO_8X_TAPS];
    hb_coeffs_t hb;
    poly2_coeffs_t mp;
    _Static_assert(FIR_AUDIO_8X_TAPS >= FIR_S1_HIST, "half-band scratch");
    _Static_assert(FIR_AUDIO_8X_TAPS / 2u <= FIR_S1_HIST, "polyphase history");
    _Static_assert(FIR_AUDIO_8X_TAPS >= FIR_S2_HIST && FIR_AUDIO_8X_TAPS >= FIR_S3_HIST, "s2/s3 scratch");

    design_halfband(scratch, HR_REF, 17.0, &hb);
    convert_to_q30(scratch, hr_ref, hb.len);
    design_halfband(scratch, HR_LEGACY, 12.4, &hb);
    convert_to_q30(scratch, hr_legacy, hb.len);
    design_halfband(scratch, HR_S2, 14.0, &hb);
    convert_to_q30(scratch, hr_s2, hb.len);
    design_cepstrum_phase(HR_MIN, 0.240, 12.0, 1.0, 0u,
                          scratch, scratch+HR_MIN/2, &mp);
    convert_to_q30(mp.e0, hr_even, mp.len);
    convert_to_q30(mp.e1, hr_odd, mp.len);

    design_halfband(scratch, FIR_REF_8X_TAPS, 17.0, &hb);
    convert_to_q30(scratch, g_ref8, hb.len);
    design_cepstrum_phase(FIR_AUDIO_8X_TAPS, 0.247, 15.0, 1.0, 0u,
                          scratch, scratch + FIR_AUDIO_8X_TAPS / 2u, &mp);
    convert_to_q30(mp.e0, g_audio8_even, mp.len);
    convert_to_q30(mp.e1, g_audio8_odd, mp.len);

    /* Compact profile for 2x (beta=15.0 gives >146 dB stopband @ 20..24.1 kHz). */
    design_halfband(scratch, FIR_S1_SHARP_TAPS, 15.0, &g_hb_s1_sharp);
    convert_to_q30(scratch, g_q_s1_sharp, FIR_HB_HIST(FIR_S1_SHARP_TAPS));
    g_hb_s1_sharp.e = NULL;
#ifdef DSPMAX_TEST_LEGACY_FIR
    design_halfband(scratch, FIR_S1_SLOW_TAPS, 8.0, &g_hb_s1_slow);
    convert_to_q30(scratch, g_q_s1_slow, FIR_HB_HIST(FIR_S1_SLOW_TAPS));
    g_hb_s1_slow.e = NULL;
#endif

    /* Minimum Phase Sharp (Audiophile 2x/4x) */
    design_cepstrum_phase(FIR_S1_MIN_SHARP_TAPS, 0.240, 10.5, 1.0, 0u,
                          scratch, scratch + FIR_S1_MIN_SHARP_TAPS / 2u, &g_p2_min_sharp);
    convert_to_q30(g_p2_min_sharp.e0, g_q0_min_sharp, FIR_S1_MIN_SHARP_TAPS / 2u);
    convert_to_q30(g_p2_min_sharp.e1, g_q1_min_sharp, FIR_S1_MIN_SHARP_TAPS / 2u);
    g_p2_min_sharp.e0 = NULL;
    g_p2_min_sharp.e1 = NULL;

    /* Legacy-Profile (automatisch passend zum gewaehlten DAC):
     *   - SAA7030 (TDA1540): 75T, beta=4.9 -> -54.8 dB SB @ 24.3 kHz, +/-0.016 dB PB
     *   - SAA7220 (TDA1541): 95T, beta=6.2 -> -63.7 dB SB @ 24.1 kHz, +/-0.006 dB PB
     *   - SM5847  (BB/I2S): 171T, beta=12.4 -> -121.9 dB SB (Q3.29) / >117 dB @ 24b, +/-0.000007 dB PB */
    design_halfband(scratch, FIR_LEG_7030_TAPS, 4.9, &hb);
    convert_to_q30(scratch, g_q_leg_7030, hb.len);
    design_halfband(scratch, FIR_LEG_7220_TAPS, 6.2, &hb);
    convert_to_q30(scratch, g_q_leg_7220, hb.len);
    design_halfband(scratch, FIR_LEG_5847_TAPS, 12.4, &hb);
    convert_to_q30(scratch, g_q_leg_5847, hb.len);

    /* Shared stages 2 and 3. */
    /* Kaiser windows optimized over the original input band (0..Fs/2):
     *   S2 (51 taps, beta=17.5): >162 dB image rejection (68.2..88.2 kHz @ 44.1 kHz)
     *   S3 (35 taps, beta=17.0): >165 dB image rejection (156.4..176.4 kHz @ 44.1 kHz) */
    design_halfband(scratch, FIR_S2_TAPS, 17.5, &g_hb_s2);
    convert_to_q30(scratch, g_q_s2, FIR_S2_HIST);
    g_hb_s2.e = NULL;
    design_halfband(scratch, FIR_S3_TAPS, 17.0, &g_hb_s3);
    convert_to_q30(scratch, g_q_s3, FIR_S3_HIST);
    g_hb_s3.e = NULL;
    /* S4 (15 taps, beta=16.0): >160 dB image rejection (332.8..352.8 kHz @ 44.1 kHz, 8x -> 16x) */
    design_halfband(scratch, FIR_S4_TAPS, 16.0, &g_hb_s4);
    convert_to_q30(scratch, g_q_s4, FIR_S4_HIST);
    g_hb_s4.e = NULL;
#ifdef DSPMAX_TEST_LEGACY_FIR
    legacy_filter_design_init();
#endif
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
 *      - Stufe 1 SHARP/SLOW haben L1 > 2 (3,068 / 2,369), weshalb |s1| > 2^30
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

/* Single-instruction signed 32x32->64 SMULL >> 31 on Cortex-M33.
 * Prevents GCC from emitting a 5-instruction 64x64 multiply sequence when
 * the caller already holds a sign-extended int64_t intermediate. */
static inline int32_t mul_q29_q31(int32_t a, int32_t b) {
#if defined(__ARM_ARCH_8M_MAIN__)
    int32_t lo, hi;
    __asm__ ("smull %0, %1, %2, %3" : "=&r"(lo), "=&r"(hi) : "r"(a), "r"(b));
    return (int32_t)(((uint32_t)lo >> 31) | ((uint32_t)hi << 1));
#else
    return (int32_t)(((int64_t)a * (int64_t)b) >> 31);
#endif
}

/* Stufe-1 Half-Band mit 32-Bit-Symmetriefaltung: nur zulaessig fuer |x| <= 2^29.
 * Zwei unabhaengige 64-Bit-Akkumulatoren brechen die serielle SMLAL-Abhaengigkeitskette
 * und vermeiden Register-Spilling auf Cortex-M33 (kein #pragma GCC unroll 4). */
static inline void hb_interp2(const int32_t *buf, uint32_t pos, const int32_t *e,
                              uint32_t len, uint32_t center,
                              int32_t *y0, int32_t *y1) {
    const int32_t *x    = &buf[pos];
    const int32_t *xr   = &buf[pos + len - 1u];
    const uint32_t half = len >> 1;
    int64_t acc0 = 0;
    int64_t acc1 = 0;
    uint32_t i = 0u;

    for (; i + 1u < half; i += 2u) {
        const int32_t s0 = x[i]      + xr[-(int32_t)i];
        const int32_t s1 = x[i + 1u] + xr[-(int32_t)(i + 1u)];
        const int32_t c0 = e[i];
        const int32_t c1 = e[i + 1u];
        acc0 += (int64_t)c0 * (int64_t)s0;
        acc1 += (int64_t)c1 * (int64_t)s1;
    }
    if (i < half) {
        acc0 += (int64_t)e[i] * (int64_t)(x[i] + xr[-(int32_t)i]);
    }

    *y0 = q59_to_q29(acc0 + acc1);
    *y1 = x[center];
}

/* Stufe-2/3 Half-Band ohne 32-Bit-Vorsumme: sicher fuer vollen int32-Bereich.
 * Zwei Akkumulatoren trennen die beiden SMLALs jedes symmetrischen Paares. */
static inline void hb_interp2_wide(const int32_t *buf, uint32_t pos, const int32_t *e,
                                   uint32_t len, uint32_t center,
                                   int32_t *y0, int32_t *y1) {
    const int32_t *x    = &buf[pos];
    const uint32_t half = len >> 1;
    int64_t acc0 = 0;
    int64_t acc1 = 0;

    for (uint32_t i = 0u; i < half; ++i) {
        const int32_t ei = e[i];
        acc0 += (int64_t)ei * (int64_t)x[i];
        acc1 += (int64_t)ei * (int64_t)x[len - 1u - i];
    }

    *y0 = q59_to_q29(acc0 + acc1);
    *y1 = x[center];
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

void __not_in_flash_func(dspmax_channel_init)(dspmax_channel_state_t *ch, uint32_t prng_seed) {
    memset(ch, 0, sizeof(*ch));
    ch->prng_state   = (prng_seed != 0u) ? prng_seed : 0xA5A55A5Au;
    ch->vol_gain_q31 = 0; /* Sanftes Hochfahren ab 0 beim Systemstart */
    hdcd_channel_init(&ch->hdcd);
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
        int32_t step = mul_q29_q31(diff, alpha_q31);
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
    return mul_q29_q31(sample_q29, g);
}

void __not_in_flash_func(dspmax_channel_reset_shaper)(dspmax_channel_state_t *ch) {
    ch->ns_err1_q32   = 0;
    ch->ns_err2_q32   = 0;
    ch->ns_err3_q32   = 0;
    ch->ns_err4_q32   = 0;
    ch->ns_err5_q32   = 0;
    ch->deemph_x1_q29 = 0;
    ch->deemph_y1_q29 = 0;
}

static inline int32_t __not_in_flash_func(apply_dc_blocker_q29)(dspmax_channel_state_t *ch, int32_t x_q29) {
    /* 1st-Order HPF: y[n] = x[n] - x[n-1] + (1 - 2^-11) * y[n-1] (~3.4 Hz @ 44.1 kHz) */
    const int64_t diff = (int64_t)x_q29 - (int64_t)ch->dc_x1_q29;
    const int64_t y    = diff + ch->dc_y1_q29 - (ch->dc_y1_q29 >> 11);
    ch->dc_x1_q29 = x_q29;
    ch->dc_y1_q29 = y;
    if (y >  1073741823LL) return  1073741823;
    if (y < -1073741823LL) return -1073741823;
    return (int32_t)y;
}

static inline int32_t __not_in_flash_func(apply_deemph_q29)(dspmax_channel_state_t *ch,
                                                            int32_t x_q29,
                                                            int32_t b0_q30,
                                                            int32_t b1_q30,
                                                            int32_t a1_q30) {
    const int64_t acc = (int64_t)b0_q30 * (int64_t)x_q29 +
                        (int64_t)b1_q30 * (int64_t)ch->deemph_x1_q29 -
                        (int64_t)a1_q30 * (int64_t)ch->deemph_y1_q29;
    const int32_t y = q59_to_q29(acc);
    ch->deemph_x1_q29 = x_q29;
    ch->deemph_y1_q29 = y;
    return y;
}

/* Inlined core quantizer with pre-validated block-constant parameters. */
static inline int32_t __not_in_flash_func(quantize_dither_core)(dspmax_channel_state_t *ch,
                                                                int32_t sample_q29,
                                                                uint8_t target_bits,
                                                                uint8_t eff_dither,
                                                                uint8_t eff_shaper,
                                                                uint8_t rate_tier,
                                                                int32_t fs_i,
                                                                int32_t scale) {
    const int64_t v_q32 = (int64_t)sample_q29 * scale;

    int64_t d_q32 = 0;
    if (eff_dither == DSPMAX_DITHER_HP_TPDF) {
        uint32_t state = ch->prng_state;
        int32_t r = (int32_t)prng_next_u32(&state);
        d_q32 = (int64_t)r - (int64_t)ch->dither_prev;
        ch->dither_prev = r;
        ch->prng_state = state;
    } else if (eff_dither == DSPMAX_DITHER_TPDF) {
        uint32_t state = ch->prng_state;
        d_q32 = (int32_t)prng_next_u32(&state);
        d_q32 += (int32_t)prng_next_u32(&state);
        ch->prng_state = state;
    }

    int64_t shaped = v_q32;
    if (eff_shaper == DSPMAX_SHAPER_1ST) {
        shaped = v_q32 - ch->ns_err1_q32;
    } else if (eff_shaper == DSPMAX_SHAPER_2ND) {
        shaped = v_q32 -
                 ((ch->ns_err1_q32 >> 16) * FIR_NS2_C1_Q16) -
                 ((ch->ns_err2_q32 >> 16) * FIR_NS2_C2_Q16);
    } else if (eff_shaper == DSPMAX_SHAPER_3RD) {
        const int64_t fb = (((ch->ns_err1_q32 - ch->ns_err2_q32) >> 16) * k_ns3_a1_q16[rate_tier]) +
                           ch->ns_err3_q32;
        shaped = v_q32 - fb;
    } else if (eff_shaper == DSPMAX_SHAPER_4TH) {
        const int64_t fb = (((ch->ns_err1_q32 + ch->ns_err3_q32) >> 16) * k_ns4_a1_q16[rate_tier]) -
                           ((ch->ns_err2_q32 >> 16) * k_ns4_a2_q16[rate_tier]) -
                           ch->ns_err4_q32;
        shaped = v_q32 - fb;
    } else if (eff_shaper >= DSPMAX_SHAPER_5TH) {
        const int64_t fb = (((ch->ns_err1_q32 - ch->ns_err4_q32) >> 16) * k_ns5_a1_q16[rate_tier]) -
                           (((ch->ns_err2_q32 - ch->ns_err3_q32) >> 16) * k_ns5_a2_q16[rate_tier]) +
                           ch->ns_err5_q32;
        shaped = v_q32 - fb;
    }

    int32_t qi = (int32_t)((shaped + d_q32 + (INT64_C(1) << 31)) >> 32);
    if (qi >= fs_i) qi = fs_i - 1;
    if (qi < -fs_i) qi = -fs_i;

    if (eff_shaper != DSPMAX_SHAPER_OFF) {
        int64_t err_q32 = (int64_t)qi * INT64_C(4294967296) - shaped;
        const int64_t max_err_q32 = (INT64_C(2) << 32);
        if (err_q32 >  max_err_q32) err_q32 =  max_err_q32;
        if (err_q32 < -max_err_q32) err_q32 = -max_err_q32;
        ch->ns_err5_q32 = ch->ns_err4_q32;
        ch->ns_err4_q32 = ch->ns_err3_q32;
        ch->ns_err3_q32 = ch->ns_err2_q32;
        ch->ns_err2_q32 = ch->ns_err1_q32;
        ch->ns_err1_q32 = err_q32;
    } else {
        ch->ns_err1_q32 = 0;
        ch->ns_err2_q32 = 0;
        ch->ns_err3_q32 = 0;
        ch->ns_err4_q32 = 0;
        ch->ns_err5_q32 = 0;
    }

    return (int32_t)qi * (int32_t)(1u << (24u - target_bits));
}

static inline uint8_t shaper_rate_tier(uint32_t out_fs_hz) {
    if (out_fs_hz >= 300000u) return 0u; /* 352.8 / 384 kHz (8x-Klasse) */
    if (out_fs_hz >= 150000u) return 1u; /* 176.4 / 192 kHz (4x-Klasse) */
    return 2u;                           /*  88.2 /  96 kHz (2x-Klasse) */
}

static inline void prepare_quant_params(uint8_t bits_in, uint8_t dither_in,
                                        uint8_t shaper_in, uint8_t osr_in,
                                        uint8_t *bits_out, uint8_t *eff_dither_out,
                                        uint8_t *eff_shaper_out,
                                        int32_t *fs_i_out, int32_t *scale_out) {
    uint8_t target_bits = bits_in;
    if (target_bits < 14u) target_bits = 14u;
    if (target_bits > 24u) target_bits = 24u;

    /* Sicherheits-Bypass: Bei 1x NOS wuerde Noise-Shaping Rauschen direkt ins
     * Hoerband (12-22 kHz) heben -> automatisch auf reines TPDF zurueckfallen! */
    const uint8_t eff_shaper = (osr_in <= DSPMAX_OSR_1X) ? DSPMAX_SHAPER_OFF : shaper_in;

    /* Pflicht-Invariante gegen Idle Tones / Grenzzyklen:
     * Ab 2.-Ordnung-Error-Feedback bleibt TPDF-Dither (+/-1 LSB dreieckig,
     * Standard: HP-TPDF) IMMER unmittelbar vor dem Quantisierer aktiv. */
    uint8_t eff_dither = (dither_in < DSPMAX_DITHER_COUNT) ? dither_in : DSPMAX_DITHER_HP_TPDF;
    if (eff_dither == DSPMAX_DITHER_OFF && eff_shaper >= DSPMAX_SHAPER_2ND) {
        eff_dither = DSPMAX_DITHER_HP_TPDF;
    }

    /* Quantisierer-Sicherheitsabstand gegen 0-dBFS-Grenzclipping durch Dither/Shaper:
     *   - 5th: 48 LSB | 4th: 24 LSB | 3rd: 12 LSB | 2nd: 4 LSB | 1st: 2 LSB | TPDF: 1 LSB */
    uint32_t lsb_margin_u = 0u;
    if (eff_shaper >= DSPMAX_SHAPER_5TH) {
        lsb_margin_u = 48u;
    } else if (eff_shaper == DSPMAX_SHAPER_4TH) {
        lsb_margin_u = 24u;
    } else if (eff_shaper == DSPMAX_SHAPER_3RD) {
        lsb_margin_u = 12u;
    } else if (eff_shaper == DSPMAX_SHAPER_2ND) {
        lsb_margin_u = 4u;
    } else if (eff_shaper == DSPMAX_SHAPER_1ST) {
        lsb_margin_u = 2u;
    } else if (eff_dither != DSPMAX_DITHER_OFF) {
        lsb_margin_u = 1u;
    }

    const int32_t fs_i = (int32_t)(1u << (target_bits - 1u));
    *bits_out       = target_bits;
    *eff_dither_out = eff_dither;
    *eff_shaper_out = eff_shaper;
    *fs_i_out       = fs_i;
    *scale_out      = (fs_i - (int32_t)lsb_margin_u) * 8;
}

int32_t __not_in_flash_func(dspmax_quantize_dither)(dspmax_channel_state_t *ch,
                                                    int32_t sample_q29,
                                                    uint8_t target_bits,
                                                    uint8_t dither_mode,
                                                    uint8_t shaper_order,
                                                    uint8_t osr_factor) {
    uint8_t q_bits, q_shaper, q_dither;
    int32_t q_fs_i, q_scale;
    prepare_quant_params(target_bits, dither_mode, shaper_order, osr_factor,
                         &q_bits, &q_dither, &q_shaper, &q_fs_i, &q_scale);
    const uint8_t tier = (osr_factor >= DSPMAX_OSR_8X) ? 0u : ((osr_factor >= DSPMAX_OSR_4X) ? 1u : 2u);
    return quantize_dither_core(ch, sample_q29, q_bits, q_dither, q_shaper, tier, q_fs_i, q_scale);
}

static inline int32_t __not_in_flash_func(prepare_output)(dspmax_channel_state_t *ch,
                                                               int32_t s_q29,
                                                               bool deemph_on,
                                                               int32_t de_b0, int32_t de_b1, int32_t de_a1,
                                                               bool invert_phase,
                                                               int32_t target_gain_q31,
                                                               int32_t gain_alpha_q31) {
    if (deemph_on) {
        s_q29 = apply_deemph_q29(ch, s_q29, de_b0, de_b1, de_a1);
    }
    int32_t v = apply_smooth_volume_q29(ch, s_q29, target_gain_q31, gain_alpha_q31);
    if (invert_phase) {
        v = (v <= -2147483647) ? 2147483647 : -v;
    }
    return v;
}

static inline int32_t __not_in_flash_func(finalize_osr_sample)(dspmax_channel_state_t *ch,
                                                               int32_t s_q29,
                                                               bool deemph_on,
                                                               int32_t de_b0, int32_t de_b1, int32_t de_a1,
                                                               bool invert_phase,
                                                               int32_t target_gain_q31,
                                                               int32_t gain_alpha_q31,
                                                               uint8_t q_bits, uint8_t q_dither,
                                                               uint8_t q_shaper, uint8_t q_tier,
                                                               int32_t q_fs_i, int32_t q_scale) {
    const int32_t v = prepare_output(ch, s_q29, deemph_on, de_b0, de_b1, de_a1,
                                     invert_phase, target_gain_q31, gain_alpha_q31);
    return quantize_dither_core(ch, v, q_bits, q_dither, q_shaper, q_tier, q_fs_i, q_scale);
}

/* Branch sizes are fixed by the Q2.30 arrays. Keeping them constant lets
 * ARM GCC specialize the MAC loops without changing accumulation order. */
#define BRANCH_LEN(a) (sizeof(a) / sizeof((a)[0]))
#define HB_PARAMS(a) (a), BRANCH_LEN(a), (BRANCH_LEN(a) / 2u - 1u)

// At 192 kHz amortize the setup and shaper dispatch across the block.
// FIR, gain/de-emphasis and error feedback have independent histories.
// Each still runs in chronological order with the original rounding.
void __not_in_flash_func(dspmax_process_hr4)(
                                   dspmax_channel_state_t *ch, const int32_t *in, unsigned frames,
                                   const dspmax_runtime_config_t *cfg, int32_t gain,
                                   int32_t alpha, int32_t *out) {
    for (unsigned f=0; f<frames; ++f) {
        int32_t x=in[f] >> 2;
        if (cfg->dc_blocker) x=apply_dc_blocker_q29(ch,x);
        hb_push(ch->s1,&ch->s1_pos,FIR_S1_HIST,x);
        int32_t s[2];
        if (cfg->filter_mode==DSPMAX_FILTER_MIN_SHARP)
            poly2_interp2(ch->s1,ch->s1_pos,hr_even,hr_odd,HR_MIN/2,s,s+1);
        else if (cfg->filter_mode==DSPMAX_FILTER_LEGACY)
            hb_interp2(ch->s1,ch->s1_pos,HB_PARAMS(hr_legacy),s,s+1);
        else
            hb_interp2(ch->s1,ch->s1_pos,HB_PARAMS(hr_ref),s,s+1);
        for (unsigned i=0; i<2; ++i) {
            hb_push(ch->s2,&ch->s2_pos,FIR_S2_HIST,s[i]);
            int32_t *y=out+4*f+2*i;
            hb_interp2_wide(ch->s2,ch->s2_pos,HB_PARAMS(hr_s2),y,y+1);
        }
    }
    const unsigned n=frames*4;
    const bool de=cfg->deemph_mode==DSPMAX_DEEMPH_ON ||
                  (cfg->deemph_mode==DSPMAX_DEEMPH_AUTO && g_deemph_auto_flag);
    const int32_t b0=g_deemph_b0_q30, b1=g_deemph_b1_q30, a1=g_deemph_a1_q30;
    for (unsigned i=0;i<n;++i)
        out[i]=prepare_output(ch,out[i],de,b0,b1,a1,cfg->invert_phase,gain,alpha);

    uint8_t bits, order, dither;
    int32_t fs_i, scale;
    prepare_quant_params(cfg->output_bits,cfg->dither_enabled,cfg->shaper_order,4,
                         &bits,&dither,&order,&fs_i,&scale);
    // Both supported output rates use tier 0. TPDF is mandatory at orders 2..5.
#define HR_QUANT(k,d) do { \
    for (unsigned i=0;i<n;++i) \
        out[i]=quantize_dither_core(ch,out[i],bits,(d),(k),0,fs_i,scale); \
} while (0)
    switch (order) {
        case 0: HR_QUANT(0,dither); break;
        case 1: HR_QUANT(1,dither); break;
        case 2: HR_QUANT(2,dither); break;
        case 3: HR_QUANT(3,dither); break;
        case 4: HR_QUANT(4,dither); break;
        default: HR_QUANT(5,dither); break;
    }
#undef HR_QUANT
}

static void __attribute__((noinline, noclone)) __not_in_flash_func(process_sample_impl)(
                                    dspmax_channel_state_t *ch, int32_t in_sample_32,
                                    const dspmax_runtime_config_t *cfg,
                                    int32_t target_gain_q31, int32_t gain_alpha_q31,
                                    int32_t *out_samples, uint32_t marks[7], uint32_t (*stamp)(void)) {
    const uint8_t bits   = cfg->output_bits;
    const uint8_t dither = cfg->dither_enabled;
    const uint8_t shaper = cfg->shaper_order;
    const uint8_t osr    = cfg->osr_factor;
    int32_t x_q29        = (cfg->sample_rate_hz == 44100u && cfg->hdcd_mode != DSPMAX_HDCD_OFF)
                               ? hdcd_process_sample_q29(&ch->hdcd, in_sample_32,
                                                         cfg->hdcd_mode, target_gain_q31)
                               : (in_sample_32 >> 2);
    if (cfg->dc_blocker) {
        x_q29 = apply_dc_blocker_q29(ch, x_q29);
    }

    uint8_t q_bits, q_shaper, q_dither;
    int32_t q_fs_i, q_scale;
    prepare_quant_params(bits, dither, shaper, osr,
                         &q_bits, &q_dither, &q_shaper, &q_fs_i, &q_scale);
    const uint8_t q_tier     = shaper_rate_tier(cfg->sample_rate_hz * (uint32_t)osr);
    const bool    deemph_on  = (cfg->deemph_mode == DSPMAX_DEEMPH_ON) ||
                               (cfg->deemph_mode == DSPMAX_DEEMPH_AUTO && g_deemph_auto_flag);
    const int32_t de_b0      = g_deemph_b0_q30;
    const int32_t de_b1      = g_deemph_b1_q30;
    const int32_t de_a1      = g_deemph_a1_q30;
    const bool    inv_phase  = cfg->invert_phase;

    /* 1x NOS (oder NOS-Filter-Bypass): Q32.32 Volume direkt vor Quantisierung */
    if (osr <= DSPMAX_OSR_1X || cfg->filter_mode == DSPMAX_FILTER_NOS) {
        for (uint32_t i = 0u; i < (uint32_t)osr; ++i) {
            out_samples[i] = finalize_osr_sample(ch, x_q29, deemph_on, de_b0, de_b1, de_a1,
                                                 inv_phase, target_gain_q31, gain_alpha_q31,
                                                 q_bits, q_dither, q_shaper, q_tier, q_fs_i, q_scale);
        }
        return;
    }

    if (marks) marks[0] = stamp();
    /* Stufe 1: 1x -> 2x in Q3.29 x Q2.30 -> 64-Bit Akkumulator */
    int32_t s1[2];
    hb_push(ch->s1, &ch->s1_pos, FIR_S1_HIST, x_q29);

    const bool high_rate = osr == DSPMAX_OSR_4X && cfg->sample_rate_hz >= 176400u;
    switch (cfg->filter_mode) {
#ifdef DSPMAX_TEST_LEGACY_FIR
        case DSPMAX_FILTER_SLOW:
            hb_interp2(ch->s1, ch->s1_pos, HB_PARAMS(g_q_s1_slow), &s1[0], &s1[1]);
            break;
        case DSPMAX_FILTER_APODIZING:
            sym_poly2_interp2(ch->s1, ch->s1_pos, g_q0_apod, g_q1_apod, BRANCH_LEN(g_q0_apod), &s1[0], &s1[1]);
            break;
        case DSPMAX_FILTER_MIN_SLOW:
            poly2_interp2(ch->s1, ch->s1_pos, g_q0_min_slow, g_q1_min_slow, BRANCH_LEN(g_q0_min_slow), &s1[0], &s1[1]);
            break;
        case DSPMAX_FILTER_LOW_DISP:
            poly2_interp2(ch->s1, ch->s1_pos, g_q0_low_disp, g_q1_low_disp, BRANCH_LEN(g_q0_low_disp), &s1[0], &s1[1]);
            break;
        case DSPMAX_FILTER_SUPER_SLOW:
            poly2_interp2(ch->s1, ch->s1_pos, g_q0_super_slow, g_q1_super_slow, BRANCH_LEN(g_q0_super_slow), &s1[0], &s1[1]);
            break;
#endif
        case DSPMAX_FILTER_MIN_SHARP:
            if (high_rate)
                poly2_interp2(ch->s1, ch->s1_pos, hr_even, hr_odd, HR_MIN/2, &s1[0], &s1[1]);
            else if (osr >= DSPMAX_OSR_8X)
                poly2_interp2(ch->s1, ch->s1_pos, g_audio8_even, g_audio8_odd,
                              BRANCH_LEN(g_audio8_even), &s1[0], &s1[1]);
            else
                poly2_interp2(ch->s1, ch->s1_pos, g_q0_min_sharp, g_q1_min_sharp, BRANCH_LEN(g_q0_min_sharp), &s1[0], &s1[1]);
            break;
        case DSPMAX_FILTER_LEGACY:
            if (high_rate) {
                hb_interp2(ch->s1, ch->s1_pos, HB_PARAMS(hr_legacy), &s1[0], &s1[1]);
            } else if (cfg->dac_mode == DSPMAX_DAC_TDA1540 || cfg->dac_mode == DSPMAX_DAC_TDA1540_BAL) {
                hb_interp2(ch->s1, ch->s1_pos, HB_PARAMS(g_q_leg_7030), &s1[0], &s1[1]);
            } else if (cfg->dac_mode == DSPMAX_DAC_TDA1541_SIM ||
                       cfg->dac_mode == DSPMAX_DAC_TDA1541_SIM_BAL ||
                       cfg->dac_mode == DSPMAX_DAC_TDA1541_STAG) {
                hb_interp2(ch->s1, ch->s1_pos, HB_PARAMS(g_q_leg_7220), &s1[0], &s1[1]);
            } else {
                hb_interp2(ch->s1, ch->s1_pos, HB_PARAMS(g_q_leg_5847), &s1[0], &s1[1]);
            }
            break;
        case DSPMAX_FILTER_SHARP:
        default:
            if (high_rate)
                hb_interp2(ch->s1, ch->s1_pos, HB_PARAMS(hr_ref), &s1[0], &s1[1]);
            else if (osr >= DSPMAX_OSR_4X)
                hb_interp2(ch->s1, ch->s1_pos, HB_PARAMS(g_ref8), &s1[0], &s1[1]);
            else
                hb_interp2(ch->s1, ch->s1_pos, HB_PARAMS(g_q_s1_sharp), &s1[0], &s1[1]);
            break;
    }

    if (marks) marks[1] = stamp();
    if (osr == DSPMAX_OSR_2X) {
        for (uint32_t i = 0u; i < 2u; ++i) {
            out_samples[i] = finalize_osr_sample(ch, s1[i], deemph_on, de_b0, de_b1, de_a1,
                                                 inv_phase, target_gain_q31, gain_alpha_q31,
                                                 q_bits, q_dither, q_shaper, q_tier, q_fs_i, q_scale);
        }
        return;
    }

    /* Stufe 2: 2x -> 4x (51-Tap Half-Band) */
    int32_t s2[4];
    for (uint32_t i = 0u; i < 2u; ++i) {
        hb_push(ch->s2, &ch->s2_pos, FIR_S2_HIST, s1[i]);
        if (high_rate)
            hb_interp2_wide(ch->s2, ch->s2_pos, HB_PARAMS(hr_s2), &s2[2*i], &s2[2*i+1]);
        else
            hb_interp2_wide(ch->s2, ch->s2_pos, HB_PARAMS(g_q_s2),
                        &s2[2u * i], &s2[2u * i + 1u]);
    }

    if (marks) marks[2] = stamp();
    if (osr == DSPMAX_OSR_4X) {
        for (uint32_t i = 0u; i < 4u; ++i) {
            out_samples[i] = finalize_osr_sample(ch, s2[i], deemph_on, de_b0, de_b1, de_a1,
                                                 inv_phase, target_gain_q31, gain_alpha_q31,
                                                 q_bits, q_dither, q_shaper, q_tier, q_fs_i, q_scale);
        }
        return;
    }

    /* Stufe 3: 4x -> 8x (35-Tap Half-Band) */
    if (osr == DSPMAX_OSR_8X) {
        for (uint32_t i = 0u; i < 4u; ++i) {
            int32_t q0, q1;
            hb_push(ch->s3, &ch->s3_pos, FIR_S3_HIST, s2[i]);
            hb_interp2_wide(ch->s3, ch->s3_pos, HB_PARAMS(g_q_s3), &q0, &q1);
            out_samples[2u * i]      = finalize_osr_sample(ch, q0, deemph_on, de_b0, de_b1, de_a1,
                                                           inv_phase, target_gain_q31, gain_alpha_q31,
                                                           q_bits, q_dither, q_shaper, q_tier, q_fs_i, q_scale);
            out_samples[2u * i + 1u] = finalize_osr_sample(ch, q1, deemph_on, de_b0, de_b1, de_a1,
                                                           inv_phase, target_gain_q31, gain_alpha_q31,
                                                           q_bits, q_dither, q_shaper, q_tier, q_fs_i, q_scale);
        }
        return;
    }

    /* At 16x each stage processes the whole frame in chronological order.
     * The caller's output array doubles as scratch space after stage 3. */
    int32_t s3[8];
    for (uint32_t i = 0; i < 4; ++i) {
        hb_push(ch->s3, &ch->s3_pos, FIR_S3_HIST, s2[i]);
        hb_interp2_wide(ch->s3, ch->s3_pos, HB_PARAMS(g_q_s3), &s3[2*i], &s3[2*i+1]);
    }
    if (marks) marks[3] = stamp();
    for (uint32_t i = 0; i < 8; ++i) {
        hb_push(ch->s4, &ch->s4_pos, FIR_S4_HIST, s3[i]);
        hb_interp2_wide(ch->s4, ch->s4_pos, HB_PARAMS(g_q_s4), &out_samples[2*i], &out_samples[2*i+1]);
    }
    if (marks) marks[4] = stamp();
    for (uint32_t i = 0; i < 16; ++i)
        out_samples[i] = prepare_output(ch, out_samples[i], deemph_on, de_b0, de_b1, de_a1,
                                        inv_phase, target_gain_q31, gain_alpha_q31);
    if (marks) marks[5] = stamp();
    for (uint32_t i = 0; i < 16; ++i)
        out_samples[i] = quantize_dither_core(ch, out_samples[i], q_bits, q_dither, q_shaper,
                                               q_tier, q_fs_i, q_scale);
    if (marks) marks[6] = stamp();
}

void __not_in_flash_func(dspmax_process_sample)(dspmax_channel_state_t *ch,
                                                int32_t in_sample_32,
                                                const dspmax_runtime_config_t *cfg,
                                                int32_t target_gain_q31,
                                                int32_t gain_alpha_q31,
                                                int32_t *out_samples) {
    process_sample_impl(ch, in_sample_32, cfg, target_gain_q31, gain_alpha_q31, out_samples, NULL, NULL);
}

void __not_in_flash_func(dspmax_process_sample_profiled)(
                                    dspmax_channel_state_t *ch, int32_t in_sample_32,
                                    const dspmax_runtime_config_t *cfg,
                                    int32_t target_gain_q31, int32_t gain_alpha_q31,
                                    int32_t *out_samples, uint32_t marks[7], uint32_t (*stamp)(void)) {
    if (cfg->osr_factor != DSPMAX_OSR_16X || cfg->filter_mode == DSPMAX_FILTER_NOS) {
        memset(marks, 0, 7 * sizeof(*marks));
        process_sample_impl(ch, in_sample_32, cfg, target_gain_q31, gain_alpha_q31, out_samples, NULL, NULL);
        return;
    }
    process_sample_impl(ch, in_sample_32, cfg, target_gain_q31, gain_alpha_q31, out_samples, marks, stamp);
}

void dspmax_process_sample_trace(dspmax_channel_state_t *ch,
                                 int32_t in_sample_32,
                                 const dspmax_runtime_config_t *cfg,
                                 int32_t target_gain_q31,
                                 int32_t gain_alpha_q31,
                                 int32_t *out_samples,
                                 dspmax_fir_trace_t *trace) {
    if (!trace || cfg->osr_factor != DSPMAX_OSR_8X || cfg->filter_mode == DSPMAX_FILTER_NOS) {
        dspmax_process_sample(ch, in_sample_32, cfg, target_gain_q31, gain_alpha_q31, out_samples);
        return;
    }
    memset(trace, 0, sizeof(*trace));
    int32_t x_q29 = (cfg->sample_rate_hz == 44100u && cfg->hdcd_mode != DSPMAX_HDCD_OFF)
                        ? hdcd_process_sample_q29(&ch->hdcd, in_sample_32,
                                                  cfg->hdcd_mode, target_gain_q31)
                        : (in_sample_32 >> 2);
    if (cfg->dc_blocker) x_q29 = apply_dc_blocker_q29(ch, x_q29);
    trace->x_q29 = x_q29;

    uint8_t q_bits, q_shaper, q_dither;
    int32_t q_fs_i, q_scale;
    prepare_quant_params(cfg->output_bits, cfg->dither_enabled, cfg->shaper_order, cfg->osr_factor,
                         &q_bits, &q_dither, &q_shaper, &q_fs_i, &q_scale);
    const uint8_t q_tier    = shaper_rate_tier(cfg->sample_rate_hz * (uint32_t)cfg->osr_factor);
    const bool    deemph_on = (cfg->deemph_mode == DSPMAX_DEEMPH_ON) ||
                              (cfg->deemph_mode == DSPMAX_DEEMPH_AUTO && g_deemph_auto_flag);

    hb_push(ch->s1, &ch->s1_pos, FIR_S1_HIST, x_q29);
    if (cfg->filter_mode == DSPMAX_FILTER_MIN_SHARP) {
        poly2_interp2(ch->s1, ch->s1_pos, g_audio8_even, g_audio8_odd,
                      BRANCH_LEN(g_audio8_even), &trace->s1_q29[0], &trace->s1_q29[1]);
    } else {
        hb_interp2(ch->s1, ch->s1_pos, HB_PARAMS(g_ref8), &trace->s1_q29[0], &trace->s1_q29[1]);
    }
    for (uint32_t i = 0u; i < 2u; ++i) {
        hb_push(ch->s2, &ch->s2_pos, FIR_S2_HIST, trace->s1_q29[i]);
        hb_interp2_wide(ch->s2, ch->s2_pos, HB_PARAMS(g_q_s2),
                        &trace->s2_q29[2u * i], &trace->s2_q29[2u * i + 1u]);
    }
    for (uint32_t i = 0u; i < 4u; ++i) {
        hb_push(ch->s3, &ch->s3_pos, FIR_S3_HIST, trace->s2_q29[i]);
        hb_interp2_wide(ch->s3, ch->s3_pos, HB_PARAMS(g_q_s3),
                        &trace->s3_q29[2u * i], &trace->s3_q29[2u * i + 1u]);
        out_samples[2u * i] = finalize_osr_sample(ch, trace->s3_q29[2u * i], deemph_on,
                                                  g_deemph_b0_q30, g_deemph_b1_q30, g_deemph_a1_q30,
                                                  cfg->invert_phase, target_gain_q31, gain_alpha_q31,
                                                  q_bits, q_dither, q_shaper, q_tier, q_fs_i, q_scale);
        out_samples[2u * i + 1u] = finalize_osr_sample(ch, trace->s3_q29[2u * i + 1u], deemph_on,
                                                       g_deemph_b0_q30, g_deemph_b1_q30, g_deemph_a1_q30,
                                                       cfg->invert_phase, target_gain_q31, gain_alpha_q31,
                                                       q_bits, q_dither, q_shaper, q_tier, q_fs_i, q_scale);
    }
}

/* Linear phase delay (N-1)/2 expressed in input frames.
 * Minimum phase has frequency-dependent delay. Use its impulse peak
 * (output index 5 at 2x) as a timing estimate for the status display. */
float dspmax_filter_group_delay_samples(dspmax_filter_mode_t mode, uint8_t osr_factor) {
    if (osr_factor <= DSPMAX_OSR_1X || mode == DSPMAX_FILTER_NOS) return 0.0f;

    float delay;
    switch (mode) {
#ifdef DSPMAX_TEST_LEGACY_FIR
        case DSPMAX_FILTER_SLOW:      delay = (FIR_S1_SLOW_TAPS - 1u) / 4.0f; break;
#endif
        case DSPMAX_FILTER_MIN_SHARP: delay = 5.0f / 2.0f; break;
        case DSPMAX_FILTER_LEGACY:    delay = (FIR_LEG_5847_TAPS - 1u) / 4.0f; break;
        case DSPMAX_FILTER_SHARP:
        default:
            delay = ((osr_factor >= DSPMAX_OSR_4X ? FIR_REF_8X_TAPS : FIR_S1_SHARP_TAPS) - 1u) / 4.0f;
            break;
    }
    if (osr_factor >= DSPMAX_OSR_4X)  delay += (FIR_S2_TAPS - 1u) / 8.0f;
    if (osr_factor >= DSPMAX_OSR_8X)  delay += (FIR_S3_TAPS - 1u) / 16.0f;
    if (osr_factor >= DSPMAX_OSR_16X) delay += (FIR_S4_TAPS - 1u) / 32.0f;
    return delay;
}

float dspmax_rate_delay(dspmax_filter_mode_t mode, uint8_t osr, uint32_t rate) {
    if (osr != DSPMAX_OSR_4X || rate < 176400u || mode == DSPMAX_FILTER_NOS)
        return dspmax_filter_group_delay_samples(mode, osr);
    const float s1 = mode == DSPMAX_FILTER_MIN_SHARP ? 2.0f :
                     ((mode == DSPMAX_FILTER_LEGACY ? HR_LEGACY : HR_REF) - 1) / 4.0f;
    return s1 + (HR_S2 - 1) / 8.0f;
}
