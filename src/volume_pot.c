/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax - 10k Linear-Potentiometer ueber RP2350 ADC (12-Bit, 0..4095)
 * ============================================================================ */

#include "volume_pot.h"
#include <string.h>
#include <math.h>
#include "pico/time.h"
#include "hardware/adc.h"
#include "dspmax_config.h"

#define VOL_POT_POLL_MS          10u
#define VOL_POT_OVERSAMPLE       8u
#define VOL_POT_DEFAULT_MIN_RAW  40.0f    /* ~1 % Totzone am unteren Endanschlag */
#define VOL_POT_DEFAULT_MAX_RAW  4055.0f  /* ~1 % Totzone am oberen Endanschlag */
#define VOL_POT_END_GUARD_COUNTS 20.0f    /* Sicherheits-Totzone bei manueller Kalibrierung */
#define VOL_POT_MIN_SPAN_COUNTS  512.0f   /* Mindest-Hub zwischen cal_min und cal_max */
#define VOL_POT_HYST_IDLE        18.0f    /* ~0.45% hysteresis when idle or reversing */
#define VOL_POT_HYST_TRACK       10.0f    /* ~0.25% finer hysteresis while turning */
#define VOL_POT_EMA_ALPHA_FAST   0.35f    /* Responsive 2nd-order tracking for >= 1% changes */
#define VOL_POT_EMA_ALPHA_OFF    0.15f    /* Light filter mode (< 1%) */
#define VOL_POT_EMA_ALPHA_MED    0.020f   /* Medium 2nd-order LPF (< 1%) */
#define VOL_POT_EMA_ALPHA_STEEP  0.008f   /* Steep 2nd-order LPF (< 1% jitter lock) */
#define VOL_POT_SMALL_SETTLE     4u       /* Consecutive polls (~40 ms) before < 2% step */

static float read_adc_avg(uint adc_ch) {
    adc_select_input(adc_ch);
    uint32_t sum = 0u;
    for (uint32_t i = 0u; i < VOL_POT_OVERSAMPLE; ++i) {
        sum += adc_read();
    }
    return (float)sum / (float)VOL_POT_OVERSAMPLE;
}

static uint8_t raw_to_step(const volume_pot_t *pot, float raw) {
    if (raw <= pot->cal_min_raw) {
        return 0u;
    }
    if (raw >= pot->cal_max_raw) {
        return DSPMAX_VOL_STEPS_MAX;
    }

    const float span = pot->cal_max_raw - pot->cal_min_raw;
    if (span < 1.0f) {
        return 0u;
    }
    float norm = (raw - pot->cal_min_raw) / span;
    if (norm < 0.0f) norm = 0.0f;
    if (norm > 1.0f) norm = 1.0f;

    /* Kurvenkompensation: u_comp = u^gamma (1.0 = ideales Linear-Poti) */
    if (fabsf(pot->curve_gamma - 1.0f) > 1e-3f) {
        norm = powf(norm, pot->curve_gamma);
    }

    int32_t step = (int32_t)(norm * (float)DSPMAX_VOL_STEPS_MAX + 0.5f);
    if (step < 0) step = 0;
    if (step > (int32_t)DSPMAX_VOL_STEPS_MAX) step = (int32_t)DSPMAX_VOL_STEPS_MAX;
    return (uint8_t)step;
}

void volume_pot_init(volume_pot_t *pot, uint gpio_pin, uint adc_channel) {
    memset(pot, 0, sizeof(*pot));
    pot->pin         = gpio_pin;
    pot->adc_ch      = adc_channel;
    pot->cal_min_raw = VOL_POT_DEFAULT_MIN_RAW;
    pot->cal_max_raw = VOL_POT_DEFAULT_MAX_RAW;
    pot->curve_gamma = 1.0f;
    pot->enabled     = true;
    pot->filter_mode = (uint8_t)DSPMAX_POT_FLT_STEEP;

    adc_init();
    adc_gpio_init(gpio_pin);

    const float initial    = read_adc_avg(adc_channel);
    pot->ema_raw           = initial;
    pot->ema2_raw          = initial;
    pot->last_reported_raw = initial;
    pot->current_step      = raw_to_step(pot, initial);
    pot->next_poll_ms      = to_ms_since_boot(get_absolute_time()) + VOL_POT_POLL_MS;
    pot->initialized       = true;
}

void volume_pot_set_enabled(volume_pot_t *pot, bool enabled) {
    if (!pot) {
        return;
    }
    const bool reenable = (!pot->enabled && enabled && pot->initialized);
    pot->enabled = enabled;
    if (reenable) {
        /* Resync filter state cleanly to current wiper voltage to prevent sudden jumps */
        const float raw        = read_adc_avg(pot->adc_ch);
        pot->ema_raw           = raw;
        pot->ema2_raw          = raw;
        pot->last_reported_raw = raw;
        pot->last_dir          = 0;
        pot->settle_count      = 0u;
        pot->current_step      = raw_to_step(pot, raw);
        pot->next_poll_ms      = to_ms_since_boot(get_absolute_time()) + VOL_POT_POLL_MS;
    }
}

void volume_pot_set_filter_mode(volume_pot_t *pot, uint8_t mode) {
    if (!pot) {
        return;
    }
    pot->filter_mode  = (mode > (uint8_t)DSPMAX_POT_FLT_STEEP)
                            ? (uint8_t)DSPMAX_POT_FLT_STEEP
                            : mode;
    pot->settle_count = 0u;
}

bool volume_pot_poll(volume_pot_t *pot, uint8_t *out_step) {
    if (!pot || !pot->initialized || !pot->enabled) {
        return false;
    }

    const uint32_t now_ms = to_ms_since_boot(get_absolute_time());
    if ((int32_t)(now_ms - pot->next_poll_ms) < 0) {
        return false;
    }
    pot->next_poll_ms = now_ms + VOL_POT_POLL_MS;

    const float span = pot->cal_max_raw - pot->cal_min_raw;
    if (span < 1.0f) {
        return false;
    }

    const float raw = read_adc_avg(pot->adc_ch);
    const float delta_raw = fabsf(raw - pot->ema_raw);
    const float thresh_1pct = 0.01f * span;

    /* Adaptive cascaded 2nd-order LPF:
     *   - < 1% change: steep LPF suppresses open/floating-wiper & ADC noise jitter
     *   - >= 1% change: fast tracking so intentional knob turns feel instantaneous */
    float alpha = VOL_POT_EMA_ALPHA_FAST;
    if (delta_raw < thresh_1pct) {
        if (pot->filter_mode >= (uint8_t)DSPMAX_POT_FLT_STEEP) {
            alpha = VOL_POT_EMA_ALPHA_STEEP;
        } else if (pot->filter_mode == (uint8_t)DSPMAX_POT_FLT_MED) {
            alpha = VOL_POT_EMA_ALPHA_MED;
        } else {
            alpha = VOL_POT_EMA_ALPHA_OFF;
        }
    }
    pot->ema_raw  += alpha * (raw - pot->ema_raw);
    pot->ema2_raw += alpha * (pot->ema_raw - pot->ema2_raw);

    const float  diff = pot->ema2_raw - pot->last_reported_raw;
    const int8_t dir  = (diff > 0.0f) ? 1 : ((diff < 0.0f) ? -1 : 0);
    const float  hyst = (dir != 0 && dir == pot->last_dir)
                            ? VOL_POT_HYST_TRACK
                            : VOL_POT_HYST_IDLE;

    if (fabsf(diff) < hyst) {
        pot->settle_count = 0u;
        return false;
    }

    /* Require multiple consecutive polls beyond hysteresis for small < 2% drifts */
    if (pot->filter_mode != (uint8_t)DSPMAX_POT_FLT_OFF && fabsf(diff) < (0.02f * span)) {
        if (pot->settle_count < VOL_POT_SMALL_SETTLE) {
            pot->settle_count++;
            if (pot->settle_count < VOL_POT_SMALL_SETTLE) {
                return false;
            }
        }
    }

    pot->settle_count      = 0u;
    pot->last_dir          = dir;
    pot->last_reported_raw = pot->ema2_raw;
    const uint8_t step     = raw_to_step(pot, pot->ema2_raw);
    if (step != pot->current_step) {
        pot->current_step = step;
        if (out_step) {
            *out_step = step;
        }
        return true;
    }
    return false;
}

uint8_t volume_pot_get_step(const volume_pot_t *pot) {
    return (pot && pot->initialized) ? pot->current_step : DSPMAX_VOL_DEFAULT_STEP;
}

bool volume_pot_cal_min(volume_pot_t *pot) {
    if (!pot || !pot->initialized) {
        return false;
    }
    const float raw = read_adc_avg(pot->adc_ch) + VOL_POT_END_GUARD_COUNTS;
    if ((pot->cal_max_raw - raw) < VOL_POT_MIN_SPAN_COUNTS) {
        return false;
    }
    pot->cal_min_raw       = raw;
    pot->ema_raw           = raw;
    pot->ema2_raw          = raw;
    pot->last_reported_raw = raw;
    pot->settle_count      = 0u;
    pot->current_step      = 0u;
    return true;
}

bool volume_pot_cal_max(volume_pot_t *pot) {
    if (!pot || !pot->initialized) {
        return false;
    }
    const float raw = read_adc_avg(pot->adc_ch) - VOL_POT_END_GUARD_COUNTS;
    if ((raw - pot->cal_min_raw) < VOL_POT_MIN_SPAN_COUNTS) {
        return false;
    }
    pot->cal_max_raw       = raw;
    pot->ema_raw           = raw;
    pot->ema2_raw          = raw;
    pot->last_reported_raw = raw;
    pot->settle_count      = 0u;
    pot->current_step      = DSPMAX_VOL_STEPS_MAX;
    return true;
}

bool volume_pot_cal_mid(volume_pot_t *pot) {
    if (!pot || !pot->initialized) {
        return false;
    }
    const float raw  = read_adc_avg(pot->adc_ch);
    const float span = pot->cal_max_raw - pot->cal_min_raw;
    if (span < 1.0f) {
        return false;
    }
    const float norm = (raw - pot->cal_min_raw) / span;
    /* Gueltiger Mittelpunkt-Bereich: 0,08..0,92 (deckt sowohl Linear- als auch Log-Potis ab) */
    if (norm <= 0.08f || norm >= 0.92f) {
        return false;
    }
    /* Loest norm^gamma = 0.5 -> gamma = ln(0.5) / ln(norm) */
    const float gamma = logf(0.5f) / logf(norm);
    if (gamma < 0.25f || gamma > 4.0f) {
        return false;
    }
    pot->curve_gamma       = gamma;
    pot->ema_raw           = raw;
    pot->ema2_raw          = raw;
    pot->last_reported_raw = raw;
    pot->settle_count      = 0u;
    pot->current_step      = raw_to_step(pot, raw);
    return true;
}

void volume_pot_cal_reset(volume_pot_t *pot) {
    if (!pot || !pot->initialized) {
        return;
    }
    pot->cal_min_raw = VOL_POT_DEFAULT_MIN_RAW;
    pot->cal_max_raw = VOL_POT_DEFAULT_MAX_RAW;
    pot->curve_gamma = 1.0f;
    pot->last_dir    = 0;
    const float raw        = read_adc_avg(pot->adc_ch);
    pot->ema_raw           = raw;
    pot->ema2_raw          = raw;
    pot->last_reported_raw = raw;
    pot->settle_count      = 0u;
    pot->current_step      = raw_to_step(pot, raw);
}

void volume_pot_get_cal(const volume_pot_t *pot, volume_pot_cal_t *out) {
    if (!pot || !out) {
        return;
    }
    out->min_raw = pot->cal_min_raw;
    out->max_raw = pot->cal_max_raw;
    out->gamma   = pot->curve_gamma;
}

void volume_pot_set_cal(volume_pot_t *pot, const volume_pot_cal_t *in) {
    if (!pot || !in) {
        return;
    }
    if ((in->max_raw - in->min_raw) < VOL_POT_MIN_SPAN_COUNTS ||
        in->gamma < 0.25f || in->gamma > 4.0f) {
        return;
    }
    pot->cal_min_raw       = in->min_raw;
    pot->cal_max_raw       = in->max_raw;
    pot->curve_gamma       = in->gamma;
    pot->ema2_raw          = pot->ema_raw;
    pot->last_reported_raw = pot->ema_raw;
    pot->settle_count      = 0u;
    pot->current_step      = raw_to_step(pot, pot->ema_raw);
}

bool volume_pot_self_test(volume_pot_t *pot, uint16_t *out_spread) {
    if (!pot || !pot->initialized) {
        return false;
    }
    adc_select_input(pot->adc_ch);
    uint16_t lo = 0xFFFFu;
    uint16_t hi = 0u;
    for (uint32_t i = 0u; i < 16u; ++i) {
        const uint16_t v = adc_read();
        if (v < lo) lo = v;
        if (v > hi) hi = v;
        sleep_us(200);
    }
    const uint16_t spread = (uint16_t)(hi - lo);
    if (out_spread) {
        *out_spread = spread;
    }
    return (spread <= 160u);
}
