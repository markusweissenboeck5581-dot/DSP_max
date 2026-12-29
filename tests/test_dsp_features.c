/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include <assert.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>

#include "fir_filter.c"
#include "spdif_bmc.h"

/* ============================================================================
 * 1. Messung der In-Band-SNR (0..20 kHz) fuer 14-Bit & 16-Bit Noise-Shaping
 *    bis 5. Ordnung Chebyshev Full-In Extreme bei 8x OSR (352,8 kHz)
 * ============================================================================ */
static double measure_shaper_snr_db_d(uint8_t bits, uint8_t dither_mode, uint8_t order, uint8_t osr) {
    dspmax_channel_state_t ch;
    dspmax_channel_init(&ch, 0x13579BDFu);
    ch.vol_gain_q31 = INT32_MAX;

    const unsigned N = 16384u; /* 16384 OSR-Samples @ 352.8 kHz -> Bin = 21.53 Hz */
    const unsigned bin_sig = 47u; /* ~1012 Hz (exakt periodisch im Fenster -> kein Leakage) */
    const double   fs_out  = 44100.0 * (double)osr;
    const unsigned max_bin = (unsigned)(20000.0 * (double)N / fs_out);

    /* Einschwingen (512 Samples) */
    for (unsigned i = 0u; i < 512u; ++i) {
        double s = 0.5 * sin(2.0 * M_PI * (double)bin_sig * (double)i / (double)N);
        int32_t q29 = (int32_t)llround(s * 536870912.0);
        (void)dspmax_quantize_dither(&ch, q29, bits, dither_mode, order, osr);
    }

    static double re[16384];
    static double im[16384];
    for (unsigned i = 0u; i < N; ++i) {
        double s = 0.5 * sin(2.0 * M_PI * (double)bin_sig * (double)i / (double)N);
        int32_t q29 = (int32_t)llround(s * 536870912.0);
        int32_t y24 = dspmax_quantize_dither(&ch, q29, bits, dither_mode, order, osr);
        /* 4-Term Blackman-Harris Fenster (-92 dB Nebenkeulen -> kein HF-Noise-Leakage!) */
        const double ph = 2.0 * M_PI * (double)i / (double)N;
        const double w  = 0.35875 - 0.48829 * cos(ph) + 0.14128 * cos(2.0 * ph) - 0.01168 * cos(3.0 * ph);
        re[i] = ((double)y24 / 8388608.0) * w;
        im[i] = 0.0;
    }

    /* Radix-2 FFT */
    for (unsigned i = 1u, j = 0u; i < N; ++i) {
        unsigned bit = N >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            double tr = re[i]; re[i] = re[j]; re[j] = tr;
        }
    }
    for (unsigned len = 2u; len <= N; len <<= 1) {
        const double ang = -2.0 * M_PI / (double)len;
        const double wlr = cos(ang), wli = sin(ang);
        const unsigned half = len >> 1;
        for (unsigned i = 0u; i < N; i += len) {
            double wr = 1.0, wi = 0.0;
            for (unsigned j = 0u; j < half; ++j) {
                const unsigned u = i + j, v = u + half;
                const double vr = re[v] * wr - im[v] * wi;
                const double vi = re[v] * wi + im[v] * wr;
                re[v] = re[u] - vr; im[v] = im[u] - vi;
                re[u] += vr;        im[u] += vi;
                const double nwr = wr * wlr - wi * wli;
                wi = wr * wli + wi * wlr;
                wr = nwr;
            }
        }
    }

    double sig_pwr = 0.0;
    for (unsigned k = bin_sig - 3u; k <= bin_sig + 3u; ++k) {
        sig_pwr += re[k] * re[k] + im[k] * im[k];
    }
    double noise_pwr = 0.0;
    for (unsigned k = 5u; k <= max_bin; ++k) {
        if (k >= bin_sig - 4u && k <= bin_sig + 4u) continue;
        noise_pwr += re[k] * re[k] + im[k] * im[k];
    }
    /* +6.02 dB Korrektur da Testton bei -6 dBFS (0.5 FS) liegt -> SNR bezogen auf Full Scale */
    return 10.0 * log10(sig_pwr / (noise_pwr + 1e-30)) + 6.0206;
}

static double measure_shaper_snr_db(uint8_t bits, uint8_t order, uint8_t osr) {
    return measure_shaper_snr_db_d(bits, DSPMAX_DITHER_HP_TPDF, order, osr);
}

/* ============================================================================
 * 2. Redbook De-Emphasis (50 us / 15 us) Frequenzgang-Verifikation @ 352.8 kHz
 * ============================================================================ */
static void test_deemphasis_8x(void) {
    dspmax_filter_set_deemph_state(false, 352800u);
    static const double k_freqs[4] = { 100.0, 3183.1, 10000.0, 20000.0 };
    const double t1 = 50.0e-6, t2 = 15.0e-6;

    for (unsigned f_idx = 0u; f_idx < 4u; ++f_idx) {
        const double f = k_freqs[f_idx];
        const double w = 2.0 * M_PI * f;
        const double expected_db = 10.0 * log10((1.0 + w * w * t2 * t2) / (1.0 + w * w * t1 * t1));

        dspmax_channel_state_t ch;
        dspmax_channel_init(&ch, 1u);
        double out_pwr = 0.0;
        const unsigned settle = 2048u;
        const unsigned meas_n = 35280u; /* exakt 100 ms = 10 volle Perioden @ 100 Hz */
        const unsigned total  = settle + meas_n;
        double in_pwr = 0.0;
        for (unsigned n = 0u; n < total; ++n) {
            double x = 0.5 * sin(2.0 * M_PI * f * (double)n / 352800.0);
            int32_t x_q29 = (int32_t)llround(x * 536870912.0);
            int32_t y_q29 = apply_deemph_q29(&ch, x_q29, g_deemph_b0_q30, g_deemph_b1_q30, g_deemph_a1_q30);
            if (n >= settle) {
                double y = (double)y_q29 / 536870912.0;
                in_pwr  += x * x;
                out_pwr += y * y;
            }
        }
        const double meas_db = 10.0 * log10(out_pwr / in_pwr);
        assert(fabs(meas_db - expected_db) < 0.05);
    }
    puts("PASS: Redbook 50us/15us De-Emphasis @ 352.8 kHz within +/-0.05 dB of analog curve");
}

/* ============================================================================
 * 3. S/PDIF Bi-Phase-Mark Decoder (44.1 kHz & 192 kHz + Pre-Emphasis Bit 3)
 * ============================================================================ */
static void emit_spdif_subframe(spdif_bmc_t *dec, uint8_t pre_kind, int32_t pcm24,
                                uint8_t c_bit, bool bad_parity, uint8_t t_ticks) {
    static const uint8_t k_pre[3][4] = {
        { 3, 1, 1, 3 }, /* B */
        { 3, 3, 1, 1 }, /* M */
        { 3, 2, 1, 2 }  /* W */
    };
    for (unsigned i = 0u; i < 4u; ++i) {
        spdif_bmc_feed_pulse(dec, (uint8_t)(k_pre[pre_kind][i] * t_ticks));
    }
    uint32_t payload = ((uint32_t)pcm24 & 0x00FFFFFFu) | ((uint32_t)(c_bit & 1u) << 26);
    if (spdif_bmc_parity28(payload) ^ (bad_parity ? 1u : 0u)) {
        payload |= (1u << 27);
    }
    for (unsigned b = 0u; b < 28u; ++b) {
        if ((payload >> b) & 1u) {
            spdif_bmc_feed_pulse(dec, t_ticks);
            spdif_bmc_feed_pulse(dec, t_ticks);
        } else {
            spdif_bmc_feed_pulse(dec, (uint8_t)(2u * t_ticks));
        }
    }
}

static void test_spdif_bmc(void) {
    /* Test @ 44.1 kHz (T = 45 Ticks @ 512 MHz) mit Pre-Emphasis Bit 3 = 1 */
    spdif_bmc_t dec;
    spdif_bmc_init(&dec);
    const uint8_t cs_byte0 = 0x08u; /* Consumer (bit 0=0), Pre-Emphasis 50/15 us (bits 5:3 = 001) */
    for (unsigned f = 0u; f < 16u; ++f) {
        const uint8_t c_bit = (f < 8u) ? (uint8_t)((cs_byte0 >> f) & 1u) : 0u;
        const int32_t l24 = (int32_t)(0x123400 + (int32_t)f);
        const int32_t r24 = (int32_t)(-0x056700 - (int32_t)f);
        emit_spdif_subframe(&dec, (f == 0u) ? 0u : 1u, l24, c_bit, false, 45u);
        emit_spdif_subframe(&dec, 2u, r24, 0u, false, 45u);
    }
    assert(dec.locked);
    assert(dec.pre_emphasis);
    assert(spdif_bmc_available_frames(&dec) >= 12u);
    const uint32_t fs_est = spdif_bmc_estimate_fs_hz(&dec, 512000000u);
    assert(fs_est >= 43000u && fs_est <= 45500u);

    /* Bitgenaue Pruefung des letzten Frames */
    const uint32_t last_idx = (dec.rx_write - 1u) & SPDIF_PCM_RING_MASK;
    assert(dec.pcm_l[last_idx] == (int32_t)((uint32_t)(0x123400 + 15) << 8));
    assert(dec.pcm_r[last_idx] == (int32_t)((uint32_t)(-0x056700 - 15) << 8));

    /* Paritaetsfehler muss verworfen werden */
    const uint32_t prev_good = dec.good_frames;
    emit_spdif_subframe(&dec, 1u, 0x111111, 0u, true, 45u);
    emit_spdif_subframe(&dec, 2u, 0x222222, 0u, false, 45u);
    assert(dec.good_frames == prev_good && dec.parity_errors == 1u);

    /* Test @ 192 kHz (T = 10 Ticks @ 512 MHz) */
    spdif_bmc_init(&dec);
    for (unsigned f = 0u; f < 24u; ++f) {
        emit_spdif_subframe(&dec, (f == 0u) ? 0u : 1u, 0x334455, 0u, false, 10u);
        emit_spdif_subframe(&dec, 2u, -0x221100, 0u, false, 10u);
    }
    assert(dec.locked && !dec.pre_emphasis);
    const uint32_t fs192 = spdif_bmc_estimate_fs_hz(&dec, 512000000u);
    assert(fs192 >= 180000u && fs192 <= 205000u);
    puts("PASS: S/PDIF BMC decoder (44.1 kHz & 192 kHz, 24-bit L/R, parity, Pre-Emphasis CS bit 3)");
}

static uint32_t fake_stamp(void) {
    static uint32_t ticks = UINT32_MAX-3;
    return ticks++;
}

static void check_profile(void) {
    dspmax_runtime_config_t cfg = DSPMAX_RUNTIME_CONFIG_DEFAULT;
    cfg.osr_factor = 16;
    cfg.sample_rate_hz = 48000;
    cfg.output_bits = 20;
    cfg.dither_enabled = cfg.invert_phase = true;
    cfg.filter_mode = DSPMAX_FILTER_SHARP;
    dspmax_channel_state_t a, b;
    dspmax_channel_init(&a, 123u);
    b = a;
    for (unsigned n=0; n<48000; ++n) {
        int32_t x[16], y[16];
        uint32_t t[7];
        cfg.shaper_order = n < 128 ? 4 : 5;
        int32_t input = (int32_t)(n*2654435761u);
        dspmax_process_sample(&a, input, &cfg, INT32_MAX, 123456, x);
        dspmax_process_sample_profiled(&b, input, &cfg, INT32_MAX, 123456, y, t, fake_stamp);
        for (int i=0; i<16; ++i) assert(x[i]==y[i]);
        for (int i=1; i<7; ++i) assert(t[i]-t[i-1]==1u);
    }
}

int main(void) {
    check_profile();
    dspmax_filter_design_init();

    /* 1. Noise-Shaping Full-In Extreme (14-Bit TDA1540 @ 8x OSR) */
    const double snr14_1 = measure_shaper_snr_db(14u, DSPMAX_SHAPER_1ST, 8u);
    const double snr14_2 = measure_shaper_snr_db(14u, DSPMAX_SHAPER_2ND, 8u);
    const double snr14_3 = measure_shaper_snr_db(14u, DSPMAX_SHAPER_3RD, 8u);
    const double snr14_4 = measure_shaper_snr_db(14u, DSPMAX_SHAPER_4TH, 8u);
    const double snr14_5 = measure_shaper_snr_db(14u, DSPMAX_SHAPER_5TH, 8u);
    const double snr16_5 = measure_shaper_snr_db(16u, DSPMAX_SHAPER_5TH, 8u);
    printf("14-bit @ 8x SNR (0-20k): 1st=%.1f | 2nd=%.1f | 3rd=%.1f | 4th=%.1f | 5th-MAX=%.1f dB (16b 5th=%.1f dB)\n",
           snr14_1, snr14_2, snr14_3, snr14_4, snr14_5, snr16_5);
    fflush(stdout);
    assert(snr14_3 > 125.0);
    assert(snr14_4 > 140.0);
    assert(snr14_5 > 152.0);
    assert(snr16_5 > 162.0);
    /* High-Pass TPDF must outperform white TPDF in-band (0-20 kHz) at 8x OSR */
    {
        const double snr_hp = measure_shaper_snr_db_d(14u, DSPMAX_DITHER_HP_TPDF, DSPMAX_SHAPER_OFF, 8u);
        const double snr_wh = measure_shaper_snr_db_d(14u, DSPMAX_DITHER_TPDF,    DSPMAX_SHAPER_OFF, 8u);
        assert(snr_hp > snr_wh + 3.0);
    }

    /* 2. Full-Scale 0 dBFS Stabilitaetstest fuer 5th-Order Full-In bei 14 Bit (kein Clipping/Overflow) */
    {
        dspmax_channel_state_t ch;
        dspmax_channel_init(&ch, 42u);
        for (unsigned i = 0u; i < 4096u; ++i) {
            int32_t s = (i & 1u) ? 536870911 : -536870911;
            int32_t y = dspmax_quantize_dither(&ch, s, 14u, true, DSPMAX_SHAPER_5TH, 8u);
            assert(y >= -8388608 && y <= 8388607);
        }
    }

    /* 3. De-Emphasis & S/PDIF BMC */
    test_deemphasis_8x();
    test_spdif_bmc();

    /* 4. DC-Blocker & 180-deg Phase Inversion */
    {
        dspmax_channel_state_t ch;
        dspmax_channel_init(&ch, 1u);
        int32_t last_dc = 0;
        for (unsigned i = 0u; i < 16384u; ++i) {
            last_dc = apply_dc_blocker_q29(&ch, 268435456); /* +0.5 FS DC */
        }
        assert(abs(last_dc) < 200000); /* > 62 dB DC-Unterdrueckung */

        dspmax_runtime_config_t cfg = DSPMAX_RUNTIME_CONFIG_DEFAULT;
        cfg.osr_factor     = 1u;
        cfg.dither_enabled = false;
        cfg.shaper_order   = DSPMAX_SHAPER_OFF;
        cfg.deemph_mode    = DSPMAX_DEEMPH_OFF;
        cfg.hdcd_mode      = DSPMAX_HDCD_OFF;
        cfg.invert_phase   = true;
        dspmax_channel_init(&ch, 1u);
        ch.vol_gain_q31 = INT32_MAX;
        int32_t out = 0;
        dspmax_process_sample(&ch, 1000000 << 8, &cfg, INT32_MAX, 0, &out);
        assert(out == -1000000);
    }

    puts("PASS: 3rd/4th/5th-Order Noise Shaping, 8x De-Emphasis, S/PDIF BMC, DC-Blocker & Phase");
    return 0;
}
