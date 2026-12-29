/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax - Soft-VCXO (PI-Regler fuer FIFO-Fuellstand & Takt-Nachfuehrung)
 *
 * Moduliert die 16.8-PIO-Teiler von MCLK (PIO0 SM1), DAC-TX (PIO1 SM0) und
 * optional Dual-DEM (PIO2 SM0) synchron im ppm-Bereich (+/- 1000 ppm).
 * ============================================================================ */

#include "soft_vcxo.h"
#include "dspmax_config.h"
#include "pico.h"
#include <string.h>
#include <math.h>

static inline void __not_in_flash_func(apply_pio_div_fast)(PIO pio, uint sm,
                                                              float div, uint32_t *cache) {
    if (div < 1.0f)     div = 1.0f;
    if (div > 65535.0f) div = 65535.0f;
    uint32_t fixed    = (uint32_t)(div * 256.0f + 0.5f);
    uint16_t div_int  = (uint16_t)(fixed >> 8);
    uint8_t  div_frac = (uint8_t)(fixed & 0xFFu);
    /* Reinen Ganzzahl-Teiler ohne Fractional-Jitter erzwingen, wenn exakt getroffen */
    if (div_frac == 0u || (fabsf(div - (float)div_int) < 1e-4f)) {
        div_frac = 0u;
        fixed    = ((uint32_t)div_int) << 8;
    }
    if (cache != NULL && *cache == fixed) {
        return;
    }
    if (cache != NULL) {
        *cache = fixed;
    }
    pio_sm_set_clkdiv_int_frac(pio, sm, div_int, div_frac);
}

void soft_vcxo_init(soft_vcxo_t *vcxo,
                    PIO mclk_pio, uint mclk_sm, bool mclk_pio_enabled,
                    PIO dac_pio,  uint dac_sm,
                    float base_mclk_div, float base_dac_div) {
    memset(vcxo, 0, sizeof(*vcxo));
    /* Angepasst auf 128-Frame Low-Latency-Ring (Update alle 16 Frames) */
    vcxo->kp               = 0.25f;
    vcxo->ki               = 0.004f;
    vcxo->integral         = 0.0f;
    vcxo->trim_ppm         = 0.0f;
    vcxo->base_mclk_div    = base_mclk_div;
    vcxo->base_dac_div     = base_dac_div;
    vcxo->base_dem_div     = 65535.0f;
    vcxo->dem_dac_ratio    = 0.0f;
    vcxo->dem_spread_scale = 1.0f;
    vcxo->mclk_pio         = mclk_pio;
    vcxo->mclk_sm          = mclk_sm;
    vcxo->mclk_pio_enabled = mclk_pio_enabled;
    vcxo->dac_pio          = dac_pio;
    vcxo->dac_sm           = dac_sm;
    vcxo->dac_sm_inv       = 0u;
    vcxo->dac_dual_sm      = false;
    vcxo->dem_pio          = NULL;
    vcxo->dem_sm           = 0u;
    vcxo->dem_enabled      = false;
    vcxo->sync_lock        = false;
    soft_vcxo_reset(vcxo);
}

void soft_vcxo_set_sync_lock(soft_vcxo_t *vcxo, bool locked) {
    vcxo->sync_lock = locked;
    if (locked) {
        soft_vcxo_reset(vcxo);
    }
}

void soft_vcxo_set_bandwidth(soft_vcxo_t *vcxo, uint8_t bw_mode) {
    if (bw_mode == 0u) {          /* Slow / Low-Jitter */
        vcxo->kp = 0.12f;
        vcxo->ki = 0.0015f;
    } else if (bw_mode == 2u) {   /* Fast / High-Drift Tracking */
        vcxo->kp = 0.50f;
        vcxo->ki = 0.010f;
    } else {                      /* Normal (Default) */
        vcxo->kp = 0.25f;
        vcxo->ki = 0.004f;
    }
}

void soft_vcxo_set_dac_dual_sm(soft_vcxo_t *vcxo, uint dac_sm_inv, bool enabled) {
    vcxo->dac_sm_inv  = dac_sm_inv;
    vcxo->dac_dual_sm = enabled;
    if (enabled) {
        const float scale = 1.0f - (vcxo->trim_ppm * 1e-6f);
        apply_pio_div_fast(vcxo->dac_pio, dac_sm_inv, vcxo->base_dac_div * scale, NULL);
    }
}

static inline float __not_in_flash_func(compute_dem_div)(const soft_vcxo_t *vcxo, float scale) {
    if (vcxo->dem_dac_ratio > 0.0f && vcxo->last_dac_fixed > 0u) {
        /* Track actual quantized DAC PIO divider -> 0.000 Hz beat drift against WDCK/LE */
        return ((float)vcxo->last_dac_fixed * (1.0f / 256.0f)) * vcxo->dem_dac_ratio;
    }
    return vcxo->base_dem_div * scale;
}

void soft_vcxo_set_dem(soft_vcxo_t *vcxo, PIO dem_pio, uint dem_sm,
                       float base_dem_div, float dem_dac_ratio, bool enabled) {
    vcxo->dem_pio          = dem_pio;
    vcxo->dem_sm           = dem_sm;
    vcxo->base_dem_div     = base_dem_div;
    vcxo->dem_dac_ratio    = dem_dac_ratio;
    vcxo->dem_spread_scale = 1.0f;
    vcxo->dem_enabled      = enabled;
    vcxo->last_dem_fixed   = 0u;
    if (enabled) {
        const float scale = 1.0f - (vcxo->trim_ppm * 1e-6f);
        apply_pio_div_fast(dem_pio, dem_sm, compute_dem_div(vcxo, scale), &vcxo->last_dem_fixed);
    }
}

void __not_in_flash_func(soft_vcxo_apply_dem_spread)(soft_vcxo_t *vcxo, float spread_scale) {
    vcxo->dem_spread_scale = spread_scale;
    if (vcxo->dem_enabled) {
        const float scale = 1.0f - (vcxo->trim_ppm * 1e-6f);
        apply_pio_div_fast(vcxo->dem_pio, vcxo->dem_sm,
                           compute_dem_div(vcxo, scale) * spread_scale,
                           &vcxo->last_dem_fixed);
    }
}

void __not_in_flash_func(soft_vcxo_reset)(soft_vcxo_t *vcxo) {
    vcxo->integral        = 0.0f;
    vcxo->trim_ppm        = 0.0f;
    vcxo->last_mclk_fixed = 0u;
    vcxo->last_dac_fixed  = 0u;
    vcxo->last_dem_fixed  = 0u;
    if (vcxo->mclk_pio_enabled) {
        apply_pio_div_fast(vcxo->mclk_pio, vcxo->mclk_sm,
                           vcxo->base_mclk_div, &vcxo->last_mclk_fixed);
    }
    apply_pio_div_fast(vcxo->dac_pio, vcxo->dac_sm,
                       vcxo->base_dac_div, &vcxo->last_dac_fixed);
    if (vcxo->dac_dual_sm) {
        apply_pio_div_fast(vcxo->dac_pio, vcxo->dac_sm_inv, vcxo->base_dac_div, NULL);
    }
    if (vcxo->dem_enabled) {
        apply_pio_div_fast(vcxo->dem_pio, vcxo->dem_sm,
                           compute_dem_div(vcxo, 1.0f) * vcxo->dem_spread_scale,
                           &vcxo->last_dem_fixed);
    }
}

float __not_in_flash_func(soft_vcxo_update)(soft_vcxo_t *vcxo, int32_t fifo_error_frames) {
    if (vcxo->sync_lock) {
        return 0.0f;
    }

    float err = (float)fifo_error_frames;

    vcxo->integral += err * vcxo->ki;
    if (vcxo->integral > DSPMAX_VCXO_MAX_PPM) {
        vcxo->integral = DSPMAX_VCXO_MAX_PPM;
    } else if (vcxo->integral < -DSPMAX_VCXO_MAX_PPM) {
        vcxo->integral = -DSPMAX_VCXO_MAX_PPM;
    }

    float ppm = (err * vcxo->kp) + vcxo->integral;
    if (ppm > DSPMAX_VCXO_MAX_PPM) {
        ppm = DSPMAX_VCXO_MAX_PPM;
    } else if (ppm < -DSPMAX_VCXO_MAX_PPM) {
        ppm = -DSPMAX_VCXO_MAX_PPM;
    }
    vcxo->trim_ppm = ppm;

    float scale = 1.0f - (ppm * 1e-6f);
    if (vcxo->mclk_pio_enabled) {
        apply_pio_div_fast(vcxo->mclk_pio, vcxo->mclk_sm,
                           vcxo->base_mclk_div * scale, &vcxo->last_mclk_fixed);
    }
    const uint32_t prev_dac_fixed = vcxo->last_dac_fixed;
    apply_pio_div_fast(vcxo->dac_pio, vcxo->dac_sm,
                       vcxo->base_dac_div * scale, &vcxo->last_dac_fixed);
    if (vcxo->dac_dual_sm && vcxo->last_dac_fixed != prev_dac_fixed) {
        apply_pio_div_fast(vcxo->dac_pio, vcxo->dac_sm_inv, vcxo->base_dac_div * scale, NULL);
    }
    if (vcxo->dem_enabled) {
        apply_pio_div_fast(vcxo->dem_pio, vcxo->dem_sm,
                           compute_dem_div(vcxo, scale) * vcxo->dem_spread_scale,
                           &vcxo->last_dem_fixed);
    }

    return ppm;
}
