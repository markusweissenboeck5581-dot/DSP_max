/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */
#pragma once

#include "dac_format.h"
#include "rx_ring.h"

/* External MCLK sync (GP20): standard mode for all Multibit DACs without an MCLK input. */
static inline bool ext_mclk_supported(const dspmax_runtime_config_t *c) {
    return c->input_source == DSPMAX_INPUT_I2S_SLAVE &&
           dac_is_multibit_no_mclk(c->dac_profile) && dac_profile_matches(c->dac_profile, c->dac_mode);
}

static inline bool word_sync_source(dspmax_clk_source_t src) {
    return src == DSPMAX_CLK_SRC_EXT_MCLK || src == DSPMAX_CLK_SRC_BCLK;
}

static inline bool clock_source_allowed(const dspmax_runtime_config_t *c, dspmax_clk_source_t src) {
    return src == DSPMAX_CLK_SRC_INTERNAL || (word_sync_source(src) && ext_mclk_supported(c));
}

static inline bool gp13_available(const dspmax_runtime_config_t *c) {
    return !word_sync_source(c->clk_source) && !dac_is_multibit_no_mclk(c->dac_profile);
}

static inline unsigned rate_multiple(uint32_t fs) {
    return fs > 96000u ? 4u : fs > 48000u ? 2u : 1u;
}

// Zero denotes explicit NOS. A temporary reduction to 1x at high input
// rates must not erase a 2x/4x output target when the source switches back.
static inline unsigned osr_target(const dspmax_runtime_config_t *c) {
    return c->osr_factor == 1 ? 0u : c->osr_factor * rate_multiple(c->sample_rate_hz);
}

static inline unsigned osr_for_target(unsigned target, uint32_t fs, unsigned limit) {
    const unsigned factor = target / rate_multiple(fs);
    return !factor ? 1u : factor < limit ? factor : limit;
}

/* Only a word-synchronized SIM burst can fit 16 clocks at <=6.4 MHz
 * above 192 kHz. LE exceeds the Philips limit, so require explicit OSR. */
static inline bool tda1541a_can_experiment(const dspmax_runtime_config_t *c) {
    return c->dac_profile == DP_TDA1541A && word_sync_source(c->clk_source) &&
           ext_mclk_supported(c);
}

static inline bool tda1541a_experimental(const dspmax_runtime_config_t *c, unsigned osr) {
    return tda1541a_can_experiment(c) && c->sample_rate_hz * osr > 200000u;
}

// Largest supported even multiple with nominal DEM <= 384 kHz.
static inline dspmax_dem_mode_t dem_max_mode(uint32_t fs) {
    return fs > 96000u ? DSPMAX_DEM_2X : fs > 48000u ? DSPMAX_DEM_4X : DSPMAX_DEM_8X;
}

static inline bool gp20_dem_profile(unsigned id) {
    return id == DP_TDA1541 || id == DP_TDA1541A || id == DP_TDA1540;
}

/* Retain a pending selection during qualification. PIO start is gated by ready. */
static inline void gp20_normalize(dspmax_runtime_config_t *c) {
    const bool external = word_sync_source(c->clk_source) && ext_mclk_supported(c);
    if (!external) {
        c->dac_mode = dac_format_for(c->dac_mode)->normal;
        if (c->dac_profile == DP_TDA1541A)
            c->osr_factor = dac_limit_osr(c->dac_profile, c->sample_rate_hz, c->osr_factor);
    }
    if (!external || !gp20_dem_profile(c->dac_profile)) c->dem_mode = DSPMAX_DEM_OFF;
    if (c->dem_mode > dem_max_mode(c->sample_rate_hz)) c->dem_mode = dem_max_mode(c->sample_rate_hz);
    if (c->dem_mode == DSPMAX_DEM_OFF) c->dem_spread = DSPMAX_DEM_SPREAD_OFF;
}

/* Number of external 512*Fs_base MCLK pulses on GP20 per PIO serializer frame (.wrap). */
static inline uint32_t ext_mclk_pulses_per_frame(uint32_t fs_hz, unsigned osr,
                                                 dspmax_dac_mode_t mode) {
    if (fs_hz == 0u || osr == 0u) return 0u;
    const bool is_44k = (fs_hz % 44100u) == 0u;
    const bool is_48k = (fs_hz % 48000u) == 0u;
    const uint32_t mclk = is_44k ? DSPMAX_TCXO_44K_HZ
                        : is_48k ? DSPMAX_TCXO_48K_HZ : 0u;
    const uint32_t out_fs = fs_hz * osr;
    if (mclk == 0u || out_fs == 0u || (mclk % out_fs) != 0u) return 0u;
    uint32_t pulses = mclk / out_fs;
    if (mode == DSPMAX_DAC_TDA1541_STAG) pulses *= 2u; /* 2 OSR samples per .wrap */
    return pulses;
}

/* High-precision clkdiv=1.0 burst path for PCM1704 SE at 16x base rate (32 MCLK/word). */
static inline bool ext_mclk_use_fast_pcm1704(const dspmax_runtime_config_t *c) {
    return c->dac_profile == DP_PCM1704 &&
           c->dac_mode == DSPMAX_DAC_BURRBROWN_24 &&
           ext_mclk_pulses_per_frame(c->sample_rate_hz, c->osr_factor, c->dac_mode) == 32u;
}

/* One SM handles both polarities. Keep the existing PCM1704 fast path
 * at maximum OSR. Slower PCM1704 words have room for the common loop. */
static inline bool dac_common_burst(const dspmax_runtime_config_t *c) {
    if (!word_sync_source(c->clk_source) || !ext_mclk_supported(c)) return false;
    switch (c->dac_profile) {
    case DP_PCM56: case DP_PCM1700: case DP_TDA1540:
    case DP_AD1856: case DP_AD1860: case DP_AD1861: case DP_AD1862:
    case DP_AD1864: case DP_AD1865: return true;
    case DP_PCM1704: return !ext_mclk_use_fast_pcm1704(c);
    case DP_PCM1702: case DP_PCM63: case DP_PCM58: case DP_PCM61:
    case DP_TDA1541: case DP_TDA1541A: return true;
    default: return false;
    }
}

static inline bool slow_pcm(unsigned id) {
    return id == DP_PCM56 || id == DP_PCM1700;
}

/* Integer clk_sys ticks per active BCK period. Leave time to return to
 * WAIT at +1000 ppm including counter quantization. No change to PLL. */
static inline unsigned dac_burst_period(const dspmax_runtime_config_t *c, uint32_t sys) {
    const dac_format_t *f = dac_format_for(c->dac_mode);
    const uint32_t rate = c->sample_rate_hz * c->osr_factor;
    if (slow_pcm(c->dac_profile) || dac_ad_latch(c->dac_profile))
        return 2u * ((sys + 16799999u) / 16800000u); // <=8.4 MHz, 20 bits fit at 384 kHz
    if (f->family == DAC_SIM || f->family == DAC_1540) {
        // Reserve >1000 ppm below 6.4 MHz. Odd periods keep the spare
        // cycle on BCK LOW for data setup (49 ticks at 307.2 MHz).
        if (tda1541a_experimental(c, c->osr_factor))
            return (sys + 6389999u) / 6390000u;
        return 2u * ((sys + 7999999u) / 8000000u);
    }
    const unsigned half = (sys / rate - 12u) / (2u * f->width);
    return 2u * (half < 16u ? half : 16u);
}

/* Internal mode restores the build profile. Never leave a watchdog fallback or
 * raise a lower-voltage lab build to an ext MCLK PLL frequency. */
static inline uint32_t ext_mclk_core_hz(bool ext_mclk, dspmax_clk_family_t family, uint32_t current) {
    if (current == DSPMAX_FB_SYS_CLOCK_HZ || DSPMAX_CLOCK_MHZ != 512) return current;
    if (!ext_mclk) return DSPMAX_SYS_CLOCK_HZ;
    return family == DSPMAX_CLK_FAMILY_44K ? 508000000u : 480000000u;
}

/* Reserve room for the WAIT between 24-bit words, also at 307.2 MHz. */
static inline unsigned ext_mclk_half_cycles(uint32_t sys, dspmax_clk_family_t family) {
    if (sys >= 508000000u) return family == DSPMAX_CLK_FAMILY_44K ? 14u : 13u;
    if (sys >= 480000000u) return 12u;
    return sys <= 400000000u ? 8u : 9u;
}

/* Slightly faster clkdiv in ext MCLK mode so generic PIO serializers always reach
 * WAIT 1 IRQ 4 cleanly before the next GP20 word boundary. */
static inline float ext_mclk_serializer_clkdiv(uint32_t sys_hz, uint32_t total_cycles,
                                               uint32_t frame_rate_hz) {
    float div = ((float)sys_hz / ((float)(total_cycles + 2u) * (float)frame_rate_hz)) * 0.985f;
    return (div < 1.0f) ? 1.0f : div;
}

void board_switch_audio_pll(uint32_t hz);

/* GP20 provides 512*Fs_base external MCLK. Check the source family first, then
 * compare FC0 against complete stereo frames received over >=200 ms. */
typedef struct {
    uint32_t since_us, start_frame, khz;
    bool measuring;
    uint32_t baseline, deviations;
    volatile bool drift;
    volatile bool ready; /* Also read by the DMA fill callback. */
} ext_mclk_sync_t;

// Called at a fixed point in each TX refill. RX occupancy is the
// difference of actual produced and consumed frames. Reject sustained
// movement, not an isolated late interrupt. No floating point in IRQ.
static inline bool sync_drift(ext_mclk_sync_t *s, uint32_t level) {
    if (!s->baseline) s->baseline = level;
    const unsigned delta = level > s->baseline ? level - s->baseline : s->baseline - level;
    s->deviations = delta >= 12u ? s->deviations + 1u : 0u;
    if (s->deviations >= 4u) s->drift = true;
    return s->drift;
}

// The I2S PIO publishes only complete 64-BCLK stereo frames. Also
// check elapsed time so a stalled or malformed input cannot qualify.
static inline bool bclk_check(ext_mclk_sync_t *s, uint32_t now, uint32_t frames,
                              uint32_t detected, uint32_t fs) {
    if (!fs || detected != fs || s->drift) {
        s->measuring = s->ready = false;
        return false;
    }
    if (s->measuring) {
        const uint32_t dt = now - s->since_us;
        const uint32_t count = (frames - s->start_frame) & RX_FRAME_MASK;
        if (dt >= 10000u && !count) {
            s->measuring = s->ready = false;
            return false;
        }
        if (dt < 200000u) return s->ready;
        const uint64_t expected = (uint64_t)dt * fs;
        const uint64_t actual = (uint64_t)count * 1000000u;
        const uint64_t error = actual > expected ? actual - expected : expected - actual;
        s->ready = dt <= 500000u && error <= expected / 1000u + 2000000u;
    }
    s->measuring = true;
    s->since_us = now;
    s->start_frame = frames;
    return s->ready;
}

static inline bool ext_mclk_check(ext_mclk_sync_t *s, uint32_t now, uint32_t frames,
                                  uint32_t khz, uint32_t detected, uint32_t fs, unsigned osr) {
    const uint32_t hz = khz * 1000u;
    const bool is_44k = fs > 0u && (fs % 44100u) == 0u;
    const bool is_48k = fs > 0u && (fs % 48000u) == 0u;
    const uint32_t expected = is_44k ? DSPMAX_TCXO_44K_HZ
                            : is_48k ? DSPMAX_TCXO_48K_HZ : 0u;
    s->khz = khz;
    if (s->drift || detected != fs || expected == 0u || osr == 0u ||
        (expected % (fs * osr)) != 0u ||
        hz < expected - expected / 1000u || hz > expected + expected / 1000u) {
        s->measuring = s->ready = false;
        return false;
    }
    const uint32_t mclk_per_frame = expected / fs;
    if (s->measuring) {
        const uint32_t elapsed = now - s->since_us;
        if (elapsed < 200000u) return s->ready;
        const uint32_t count = (frames - s->start_frame) & RX_FRAME_MASK;
        const uint64_t ticks = (uint64_t)khz * elapsed;
        const uint64_t from_rx = (uint64_t)count * mclk_per_frame * 1000u;
        const uint64_t error = ticks > from_rx ? ticks - from_rx : from_rx - ticks;
        /* 1000 ppm (covers RP2350 FC0 8 kHz quantization = ~366 ppm) plus two RX frames. */
        s->ready = elapsed <= 500000u &&
                   error <= ticks / 1000u + 2000u * (uint64_t)mclk_per_frame;
    }
    s->since_us = now;
    s->start_frame = frames;
    s->measuring = true;
    return s->ready;
}
