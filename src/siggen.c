/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax - Integrierter 64-Bit-Audio-Signalgenerator (100 % SRAM im Echtzeitpfad)
 *
 * Simuliert digitale Stereo-Eingangsframes (32-Bit MSB-buendig) direkt nach
 * der I2S-/S/PDIF-Eingangsstufe -> durchlaeuft identisch Soft-Mute, die FIR-Profile,
 * 1x/2x/4x/8x OSR, TPDF/Noise-Shaper und alle 9 DAC-Modi.
 * ============================================================================ */

#include "siggen.h"
#include <string.h>
#include <math.h>
#include "pico.h"

#define SIGGEN_LUT_SIZE     512u
#define SIGGEN_LUT_MASK     (SIGGEN_LUT_SIZE - 1u)
#define SIGGEN_SWEEP_START  20.0f
#define SIGGEN_SWEEP_END    20000.0f
#define SIGGEN_SWEEP_SEC    5.0

_Alignas(8) static float g_sin_lut[SIGGEN_LUT_SIZE];

/* Einmalige Berechnung der 512-Punkt-Sinus-LUT (2 KB SRAM) */
void siggen_lut_init(void) {
    for (uint32_t i = 0u; i < SIGGEN_LUT_SIZE; ++i) {
        g_sin_lut[i] = (float)sin((2.0 * M_PI * (double)i) / (double)SIGGEN_LUT_SIZE);
    }
}

/* Hochpraeziser RAM-Sinus (phase01 in [0, 1)): 512er-LUT + Taylor 3. Ordnung in Hardware-FPU */
static inline float __not_in_flash_func(fast_sin_2pi)(float phase01) {
    const float    pos  = phase01 * (float)SIGGEN_LUT_SIZE;
    const uint32_t ipos = (uint32_t)pos;
    const uint32_t idx  = ipos & SIGGEN_LUT_MASK;
    const float    frac = (pos - (float)ipos) * ((2.0f * (float)M_PI) / (float)SIGGEN_LUT_SIZE);

    const float s0 = g_sin_lut[idx];
    const float c0 = g_sin_lut[(idx + (SIGGEN_LUT_SIZE / 4u)) & SIGGEN_LUT_MASK];
    return s0 + frac * (c0 + frac * (-0.5f * s0 - (1.0f / 6.0f) * frac * c0));
}

static inline float __not_in_flash_func(prng_bipolar)(uint32_t *state) {
    uint32_t x = *state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    *state = x;
    return (float)(int32_t)x * (1.0f / 2147483648.0f);
}

static inline int32_t __not_in_flash_func(float_to_pcm32)(float v) {
    if (v >=  0.99999994f) return  2147483647;
    if (v <= -1.0f)        return -2147483647 - 1;
    return (int32_t)(v * 2147483647.0f);
}

static void update_derived_params(siggen_t *sg) {
    sg->inv_fs         = (float)(1.0 / (double)sg->fs_hz);
    sg->amp_linear     = (float)pow(10.0, (double)sg->cfg.level_dbfs / 20.0);
    sg->impulse_period = sg->fs_hz / 20u; /* Alle 50 ms ein Dirac-Impuls */
    if (sg->impulse_period < 64u) {
        sg->impulse_period = 64u;
    }
    const double total_sweep_samples = SIGGEN_SWEEP_SEC * (double)sg->fs_hz;
    sg->sweep_mul = (float)pow((double)SIGGEN_SWEEP_END / (double)SIGGEN_SWEEP_START,
                               1.0 / total_sweep_samples);

    const float max_freq = 0.49f * (float)sg->fs_hz;
    if (sg->cfg.freq_hz > max_freq) {
        sg->cfg.freq_hz = max_freq;
    }
}

void siggen_init(siggen_t *sg, uint32_t fs_hz) {
    memset(sg, 0, sizeof(*sg));
    sg->cfg.wave       = SIGGEN_WAVE_OFF;
    sg->cfg.channel    = SIGGEN_CH_BOTH;
    sg->cfg.freq_hz    = 1000.0f;
    sg->cfg.level_dbfs = -3.0f; /* -3 dBFS Default: sauberer Headroom fuer Filtertests */
    sg->fs_hz          = (fs_hz != 0u) ? fs_hz : 44100u;
    sg->sweep_freq     = SIGGEN_SWEEP_START;
    sg->prng_l         = 0x13579BDFu;
    sg->prng_r         = 0x2468ACE1u;
    update_derived_params(sg);
}

void siggen_set_sample_rate(siggen_t *sg, uint32_t fs_hz) {
    sg->fs_hz = (fs_hz != 0u) ? fs_hz : 44100u;
    update_derived_params(sg);
}

void siggen_set_wave(siggen_t *sg, siggen_wave_t wave) {
    sg->cfg.wave   = wave;
    sg->phase1     = 0.0f;
    sg->phase2     = 0.0f;
    sg->sweep_freq = SIGGEN_SWEEP_START;
    sg->sample_idx = 0u;
}

void siggen_set_freq(siggen_t *sg, float freq_hz) {
    const float max_freq = 0.49f * (float)sg->fs_hz;
    if (freq_hz < 10.0f)    freq_hz = 10.0f;
    if (freq_hz > max_freq) freq_hz = max_freq;
    sg->cfg.freq_hz = freq_hz;
}

void siggen_set_level_db(siggen_t *sg, float level_dbfs) {
    if (level_dbfs > 0.0f)    level_dbfs = 0.0f;
    if (level_dbfs < -120.0f) level_dbfs = -120.0f;
    sg->cfg.level_dbfs = level_dbfs;
    sg->amp_linear     = (float)pow(10.0, (double)level_dbfs / 20.0);
}

void siggen_set_channel(siggen_t *sg, siggen_channel_t ch) {
    sg->cfg.channel = ch;
}

void __not_in_flash_func(siggen_next_frame)(siggen_t *sg, int32_t *out_left, int32_t *out_right) {
    float l = 0.0f;
    float r = 0.0f;
    const float amp = sg->amp_linear;

    switch (sg->cfg.wave) {
        case SIGGEN_WAVE_SINE: {
            const float s = amp * fast_sin_2pi(sg->phase1);
            sg->phase1 += sg->cfg.freq_hz * sg->inv_fs;
            if (sg->phase1 >= 1.0f) sg->phase1 -= 1.0f;
            l = s;
            r = s;
            break;
        }

        case SIGGEN_WAVE_SWEEP: {
            const float s = amp * fast_sin_2pi(sg->phase1);
            sg->phase1 += sg->sweep_freq * sg->inv_fs;
            if (sg->phase1 >= 1.0f) sg->phase1 -= 1.0f;
            sg->sweep_freq *= sg->sweep_mul;
            if (sg->sweep_freq >= SIGGEN_SWEEP_END) {
                sg->sweep_freq = SIGGEN_SWEEP_START;
            }
            l = s;
            r = s;
            break;
        }

        case SIGGEN_WAVE_WHITE: {
            /* Zwei unabhaengige Generatoren -> unkorreliertes Stereo-Rauschen */
            l = amp * prng_bipolar(&sg->prng_l);
            r = amp * prng_bipolar(&sg->prng_r);
            break;
        }

        case SIGGEN_WAVE_IMPULSE: {
            /* Einzelner Dirac-Impuls alle 50 ms -> ideale FIR-Impulsantwort am Oszilloskop */
            const float imp = (sg->sample_idx == 0u) ? amp : 0.0f;
            if (++sg->sample_idx >= sg->impulse_period) {
                sg->sample_idx = 0u;
            }
            l = imp;
            r = imp;
            break;
        }

        case SIGGEN_WAVE_SQUARE: {
            const float sq = (sg->phase1 < 0.5f) ? amp : -amp;
            sg->phase1 += sg->cfg.freq_hz * sg->inv_fs;
            if (sg->phase1 >= 1.0f) sg->phase1 -= 1.0f;
            l = sq;
            r = sq;
            break;
        }

        case SIGGEN_WAVE_IMD: {
            /* CCIF-Zweiton-IMD: 19 kHz + 20 kHz (je 0,5 * amp -> kein Clipping bei 0 dBFS) */
            const float s = 0.5f * amp * (fast_sin_2pi(sg->phase1) + fast_sin_2pi(sg->phase2));
            sg->phase1 += 19000.0f * sg->inv_fs;
            sg->phase2 += 20000.0f * sg->inv_fs;
            if (sg->phase1 >= 1.0f) sg->phase1 -= 1.0f;
            if (sg->phase2 >= 1.0f) sg->phase2 -= 1.0f;
            l = s;
            r = s;
            break;
        }

        case SIGGEN_WAVE_JTEST: {
            /* J-Test: Fs/4 (-6 dBFS = 0,5) + 16-Bit-LSB-Rechteck bei Fs/192 (SRAM-resident) */
            __not_in_flash("siggen") static const float k_qsin[4] = { 0.0f, 0.5f, 0.0f, -0.5f };
            const float main_tone = k_qsin[sg->sample_idx & 3u];
            const float lsb_step  = (((sg->sample_idx / 96u) & 1u) == 0u)
                                        ? (1.0f / 32768.0f)
                                        : (-1.0f / 32768.0f);
            const float s = amp * (main_tone + lsb_step);
            if (++sg->sample_idx >= 192u) {
                sg->sample_idx = 0u;
            }
            l = s;
            r = s;
            break;
        }

        case SIGGEN_WAVE_OFF:
        default:
            break;
    }

    /* Kanal-Routing anwenden */
    if (sg->cfg.channel == SIGGEN_CH_LEFT) {
        r = 0.0f;
    } else if (sg->cfg.channel == SIGGEN_CH_RIGHT) {
        l = 0.0f;
    } else if (sg->cfg.channel == SIGGEN_CH_INVERT) {
        r = -l;
    }

    *out_left  = float_to_pcm32(l);
    *out_right = float_to_pcm32(r);
}
