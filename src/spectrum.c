/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include "spectrum.h"
#include "pico.h"
#include <math.h>
#include <stdatomic.h>
#include <string.h>

// The slowest window always runs at 1378.125 or 1500 Hz. Higher bands
// use shorter windows for fast transients, up to the actual DAC Nyquist.
enum { N = 512, RING = 2*N, LEVELS = 5, CROSSOVER = 64 };
typedef struct {
    uint32_t sum[3], prev[3];
} cic_t;
typedef struct {
    cic_t l, r;
    unsigned shift, phase, first;
    volatile uint32_t written;
    volatile bool filled;
} level_t;

volatile spectrum_tap_t spectrum_tap;
static level_t levels[LEVELS];
static volatile uint32_t history[LEVELS][RING];
static unsigned depth, last_source;
static uint32_t sample_rate;
static float log_scale;
static int16_t hann_q15[N], tw_cos[N/2], tw_sin[N/2];
static int32_t re[N], im[N];
static bool lut_ready;
static uint8_t band[LEVELS][N/2+1];

// Three cascaded integrators with modulo arithmetic. Differencing at the
// lower rate cancels wraps. Worst gain is 8^3 on signed 16-bit samples.
static inline void integrate(cic_t *c, int32_t x) {
    c->sum[0] += (uint32_t)x;
    c->sum[1] += c->sum[0];
    c->sum[2] += c->sum[1];
}

static inline int32_t decimate(cic_t *c, unsigned shift) {
    uint32_t x = c->sum[2];
    for (unsigned i = 0; i < 3; ++i) {
        uint32_t prev = c->prev[i];
        c->prev[i] = x;
        x -= prev;
    }
    return (int32_t)x >> (3 * shift);
}

void __not_in_flash_func(spectrum_feed)(const int32_t *l, const int32_t *r,
                                        unsigned n, unsigned shift) {
    for (unsigned i = 0; i < n; ++i) {
        int32_t a = l[i] >> shift, b = r[i] >> shift;
        for (unsigned j = 0; j < depth; ++j) {
            level_t *s = &levels[j];
            uint32_t w = s->written;
            history[j][w & (RING-1)] = (uint16_t)a | ((uint32_t)b << 16);
            atomic_signal_fence(memory_order_release);
            s->written = w + 1;
            if (w == N-1) s->filled = true;
            if (!s->shift) break;
            integrate(&s->l, a);
            integrate(&s->r, b);
            if (++s->phase < (1u << s->shift)) break;
            s->phase = 0;
            a = decimate(&s->l, s->shift);
            b = decimate(&s->r, s->shift);
        }
    }
}

static unsigned bar_for(float hz) {
    if (hz <= SPEC_MIN_HZ) return 0;
    unsigned b = (unsigned)(logf(hz / SPEC_MIN_HZ) * log_scale + 0.5f);
    return b < SPEC_BARS ? b : SPEC_BARS-1;
}

unsigned spectrum_bar(uint32_t rate, uint32_t hz) {
    if (hz <= SPEC_MIN_HZ) return 0;
    if (hz >= rate/2) return SPEC_BARS-1;
    return (unsigned)(0.5f + logf((float)hz / SPEC_MIN_HZ) *
                      ((SPEC_BARS-1) / logf((float)rate / (2 * SPEC_MIN_HZ))));
}

bool spectrum_select(spectrum_tap_t tap, uint32_t rate, unsigned source) {
    if (tap == spectrum_tap && (tap == SPEC_OFF ||
        (rate == sample_rate && source == last_source))) return false;
    // The IRQ and UI share core 0. Stop the producer while changing the
    // plan; never mask audio interrupts for a window copy or a transform.
    spectrum_tap = SPEC_OFF;
    atomic_signal_fence(memory_order_seq_cst);
    depth = 0;
    if (tap == SPEC_OFF || rate < 44100 || rate > 768000) return true;
    sample_rate = rate;
    last_source = source;
    memset(levels, 0, sizeof(levels));
    log_scale = (SPEC_BARS-1) / logf((float)rate / (2 * SPEC_MIN_HZ));
    if (!lut_ready) {
        for (unsigned i = 0; i < N; ++i)
            hann_q15[i] = (int16_t)lroundf((0.5f - 0.5f*cosf(6.283185307f*i/N)) * 32767.0f);
        for (unsigned k = 0; k < N/2; ++k) {
            float ang = -6.283185307f * (float)k / (float)N;
            tw_cos[k] = (int16_t)lroundf(cosf(ang) * 32767.0f);
            tw_sin[k] = (int16_t)lroundf(sinf(ang) * 32767.0f);
        }
        lut_ready = true;
    }

    // Divide by 8 first, then by 4 or 2 until the bass tier is reached.
    unsigned div = 1;
    for (unsigned j = 0; j < LEVELS; ++j) {
        ++depth;
        float bin = (float)rate / (N * div);
        for (unsigned k = 1; k <= (j ? CROSSOVER : N/2); ++k)
            band[j][k] = (uint8_t)bar_for(bin*k);
        if (rate <= div * 1500u) {
            levels[j].first = (unsigned)(SPEC_MIN_HZ/bin + 0.5f);
            break;
        }
        unsigned shift = j == 0 ? 3 : (rate <= div * 3000u ? 1 : 2);
        levels[j].first = CROSSOVER >> shift;
        levels[j].shift = shift;
        div <<= shift;
    }
    atomic_signal_fence(memory_order_seq_cst);
    spectrum_tap = tap;
    return true;
}

static void fft_radix2_int(int32_t *r, int32_t *im_arr) {
    for (unsigned i = 1u, j = 0u; i < N; ++i) {
        unsigned bit = N >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            int32_t tr = r[i]; r[i] = r[j]; r[j] = tr;
            int32_t ti = im_arr[i]; im_arr[i] = im_arr[j]; im_arr[j] = ti;
        }
    }
    for (unsigned len = 2u; len <= N; len <<= 1) {
        const unsigned half = len >> 1;
        const unsigned step = N / len;
        for (unsigned i = 0u; i < N; i += len) {
            for (unsigned j = 0u; j < half; ++j) {
                const unsigned u = i + j;
                const unsigned v = u + half;
                const int64_t wr = tw_cos[j * step];
                const int64_t wi = tw_sin[j * step];
                const int32_t vr = (int32_t)(((int64_t)r[v] * wr - (int64_t)im_arr[v] * wi) >> 15);
                const int32_t vi = (int32_t)(((int64_t)r[v] * wi + (int64_t)im_arr[v] * wr) >> 15);
                const int32_t ur = r[u];
                const int32_t ui = im_arr[u];
                r[v]      = (ur - vr) >> 1;
                im_arr[v] = (ui - vi) >> 1;
                r[u]      = (ur + vr) >> 1;
                im_arr[u] = (ui + vi) >> 1;
            }
        }
    }
}

static float normalized(float p) {
    // Periodic Hann, full-scale real sinusoid in Q20 (>>10 input, /512 FFT) = 262144 at a bin centre.
    const float ref = 262144.0f * 262144.0f;
    float power = p / ref;
    if (power <= 1e-6f) return 0;
    if (power >= 1) return 1;
    return 1 + log10f(power)/6;
}

void spectrum_read(float *left, float *right) {
    static uint32_t snap[N];
    memset(left, 0, SPEC_BARS*sizeof(float));
    memset(right, 0, SPEC_BARS*sizeof(float));
    for (unsigned j = 0; j < depth; ++j) {
        if (!levels[j].filled) continue;
        bool ok = false;
        for (unsigned attempt = 0; attempt < 3u; ++attempt) {
            uint32_t end = levels[j].written;
            atomic_signal_fence(memory_order_acquire);
            for (unsigned i = 0; i < N; ++i) {
                snap[i] = history[j][(end - N + i) & (RING-1)];
            }
            atomic_signal_fence(memory_order_acquire);
            /* Never mix two laps if preempted while copying. */
            if ((uint32_t)(levels[j].written - end) <= (RING - N)) {
                ok = true;
                break;
            }
        }
        if (!ok) continue;
        for (unsigned i = 0; i < N; ++i) {
            uint32_t pair = snap[i];
            re[i] = ((int32_t)(int16_t)pair * (int32_t)hann_q15[i]) >> 10;
            im[i] = ((int32_t)(int16_t)(pair >> 16) * (int32_t)hann_q15[i]) >> 10;
        }
        fft_radix2_int(re, im);
        // Only use the low eighth of each filtered rate. Higher bands
        // come from the next faster tier, away from CIC alias regions.
        unsigned first = levels[j].first;
        unsigned last = j ? CROSSOVER : N/2;
        for (unsigned k = first; k <= last; ++k) {
            unsigned b = band[j][k];
            unsigned nk = N-k;
            float scale = k == N/2 ? 0.25f : 0.5f;
            float lr = scale*(float)(re[k]+re[nk]), li = scale*(float)(im[k]-im[nk]);
            float rr = scale*(float)(im[k]+im[nk]), ri = scale*(float)(re[nk]-re[k]);
            float pl = lr*lr + li*li, pr = rr*rr + ri*ri;
            if (pl > left[b]) left[b] = pl;
            if (pr > right[b]) right[b] = pr;
        }
    }
    for (unsigned i = 0; i < SPEC_BARS; ++i) {
        left[i] = normalized(left[i]);
        right[i] = normalized(right[i]);
    }
}
