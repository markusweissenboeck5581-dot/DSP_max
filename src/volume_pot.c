/* ============================================================================
 * DSPMax - 10k Linear-Potentiometer ueber RP2350 ADC (12-Bit, 0..4095)
 * ============================================================================ */

#include "volume_pot.h"
#include <string.h>
#include <math.h>
#include "pico/time.h"
#include "hardware/adc.h"
#include "dspmax_config.h"

#define VOL_POT_POLL_MS         10u
#define VOL_POT_OVERSAMPLE      8u
#define VOL_POT_MIN_RAW         40.0f    /* Unterer Endanschlag -> sicher 0% (Mute) */
#define VOL_POT_MAX_RAW         4055.0f  /* Oberer Endanschlag  -> sicher 100% (Max) */
#define VOL_POT_HYST_COUNTS     18.0f    /* ~0,45 % Hysterese gegen ADC-Rauschen */
#define VOL_POT_EMA_ALPHA       0.25f

static float read_adc_avg(uint adc_ch) {
    adc_select_input(adc_ch);
    uint32_t sum = 0u;
    for (uint32_t i = 0u; i < VOL_POT_OVERSAMPLE; ++i) {
        sum += adc_read();
    }
    return (float)sum / (float)VOL_POT_OVERSAMPLE;
}

static uint8_t raw_to_step(float raw) {
    if (raw <= VOL_POT_MIN_RAW) {
        return 0u;
    }
    if (raw >= VOL_POT_MAX_RAW) {
        return DSPMAX_VOL_STEPS_MAX;
    }
    const float norm = (raw - VOL_POT_MIN_RAW) / (VOL_POT_MAX_RAW - VOL_POT_MIN_RAW);
    int32_t step = (int32_t)(norm * (float)DSPMAX_VOL_STEPS_MAX + 0.5f);
    if (step < 0) step = 0;
    if (step > (int32_t)DSPMAX_VOL_STEPS_MAX) step = (int32_t)DSPMAX_VOL_STEPS_MAX;
    return (uint8_t)step;
}

void volume_pot_init(volume_pot_t *pot, uint gpio_pin, uint adc_channel) {
    memset(pot, 0, sizeof(*pot));
    pot->pin    = gpio_pin;
    pot->adc_ch = adc_channel;

    adc_init();
    adc_gpio_init(gpio_pin);

    const float initial    = read_adc_avg(adc_channel);
    pot->ema_raw           = initial;
    pot->last_reported_raw = initial;
    pot->current_step      = raw_to_step(initial);
    pot->next_poll_ms      = to_ms_since_boot(get_absolute_time()) + VOL_POT_POLL_MS;
    pot->initialized       = true;
}

bool volume_pot_poll(volume_pot_t *pot, uint8_t *out_step) {
    if (!pot || !pot->initialized) {
        return false;
    }

    const uint32_t now_ms = to_ms_since_boot(get_absolute_time());
    if ((int32_t)(now_ms - pot->next_poll_ms) < 0) {
        return false;
    }
    pot->next_poll_ms = now_ms + VOL_POT_POLL_MS;

    const float raw = read_adc_avg(pot->adc_ch);
    pot->ema_raw += VOL_POT_EMA_ALPHA * (raw - pot->ema_raw);

    if (fabsf(pot->ema_raw - pot->last_reported_raw) < VOL_POT_HYST_COUNTS) {
        return false;
    }

    const uint8_t step = raw_to_step(pot->ema_raw);
    pot->last_reported_raw = pot->ema_raw;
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
