/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax - Entprellter Quadratur-Drehencoder & Pushbutton-Treiber
 *
 * Nutzt eine 16-Eintraege-Gray-Code-Uebergangstabelle (immun gegen Prellen):
 * 4 gueltige Viertelschritte ergeben exakt 1 Rastung (ENC_EVENT_CW / CCW).
 * Pushbutton: 25 ms Entprellzeit, >= 700 ms = Langdruck (sofort), < 700 ms = Kurzdruck.
 * ============================================================================ */

#include "rotary_encoder.h"
#include <string.h>
#include "pico.h"
#include "hardware/gpio.h"
#include "hardware/sync.h"

#define ENC_BTN_DEBOUNCE_US  25000LL
#define ENC_BTN_LONG_US      700000LL

/* Gray-Code-Uebergangstabelle: Index = (altes_AB << 2) | neues_AB */
static const int8_t k_quad_table[16] = {
     0, -1, +1,  0,
    +1,  0,  0, -1,
    -1,  0,  0, +1,
     0, +1, -1,  0
};

static inline uint8_t read_ab(const rotary_encoder_t *enc) {
    uint8_t a = gpio_get(enc->pin_a) ? 1u : 0u;
    uint8_t b = gpio_get(enc->pin_b) ? 1u : 0u;
    return (uint8_t)((a << 1) | b);
}

static bool __not_in_flash_func(enc_timer_cb)(repeating_timer_t *rt) {
    rotary_encoder_t *enc = (rotary_encoder_t *)rt->user_data;
    const uint8_t ab      = read_ab(enc);
    if (ab != enc->ab_state) {
        const uint8_t idx = (uint8_t)((enc->ab_state << 2) | ab);
        enc->ab_state     = ab;
        enc->quarter_steps = (int8_t)(enc->quarter_steps + k_quad_table[idx]);

        if (enc->quarter_steps >= 4) {
            enc->quarter_steps = 0;
            enc->detent_accum++; /* Clockwise on the wired GP26/GP27 encoder. */
        } else if (enc->quarter_steps <= -4) {
            enc->quarter_steps = 0;
            enc->detent_accum--;
        }
    }
    return true;
}

void rotary_encoder_init(rotary_encoder_t *enc, uint pin_a, uint pin_b, uint pin_btn) {
    memset(enc, 0, sizeof(*enc));
    enc->pin_a   = pin_a;
    enc->pin_b   = pin_b;
    enc->pin_btn = pin_btn;

    gpio_init(pin_a);
    gpio_init(pin_b);
    gpio_init(pin_btn);
    gpio_set_dir(pin_a, GPIO_IN);
    gpio_set_dir(pin_b, GPIO_IN);
    gpio_set_dir(pin_btn, GPIO_IN);
    gpio_pull_up(pin_a);
    gpio_pull_up(pin_b);
    gpio_pull_up(pin_btn);
    gpio_set_slew_rate(pin_a, GPIO_SLEW_RATE_FAST);
    gpio_set_slew_rate(pin_b, GPIO_SLEW_RATE_FAST);
    gpio_set_slew_rate(pin_btn, GPIO_SLEW_RATE_FAST);
    gpio_set_drive_strength(pin_a, GPIO_DRIVE_STRENGTH_12MA);
    gpio_set_drive_strength(pin_b, GPIO_DRIVE_STRENGTH_12MA);
    gpio_set_drive_strength(pin_btn, GPIO_DRIVE_STRENGTH_12MA);

    enc->ab_state        = read_ab(enc);
    enc->btn_raw_last    = !gpio_get(pin_btn);
    enc->btn_stable      = enc->btn_raw_last;
    enc->long_press_us   = ENC_BTN_LONG_US;
    enc->btn_change_time = get_absolute_time();
    enc->btn_press_time  = enc->btn_change_time;

    /* 1-kHz-Timer-IRQ im RAM -> keine verpassten Schritte waehrend I2C-OLED-Flush */
    (void)add_repeating_timer_us(-1000, enc_timer_cb, enc, &enc->timer);
}

void rotary_encoder_set_long_press_ms(rotary_encoder_t *enc, uint32_t ms) {
    if (!enc) return;
    if (ms < 200u)  ms = 200u;
    if (ms > 5000u) ms = 5000u;
    enc->long_press_us = (int64_t)ms * 1000LL;
}

rotary_event_t rotary_encoder_poll(rotary_encoder_t *enc) {
    /* 1. Aufgelaufene Rastungen atomar aus dem 1-kHz-Timer-Ring abholen */
    const uint32_t save = save_and_disable_interrupts();
    int32_t delta = 0;
    if (enc->detent_accum > 0) {
        enc->detent_accum--;
        delta = 1;
    } else if (enc->detent_accum < 0) {
        enc->detent_accum++;
        delta = -1;
    }
    restore_interrupts(save);

    if (delta > 0) return ENC_EVENT_CW;
    if (delta < 0) return ENC_EVENT_CCW;

    /* 2. Pushbutton entprellen (aktiv LOW -> gedrueckt = true) */
    const absolute_time_t now = get_absolute_time();
    const bool raw_pressed    = !gpio_get(enc->pin_btn);

    if (raw_pressed != enc->btn_raw_last) {
        enc->btn_raw_last    = raw_pressed;
        enc->btn_change_time = now;
    }

    if (absolute_time_diff_us(enc->btn_change_time, now) >= ENC_BTN_DEBOUNCE_US) {
        if (raw_pressed != enc->btn_stable) {
            enc->btn_stable = raw_pressed;
            if (raw_pressed) {
                enc->btn_press_time = now;
                enc->long_fired     = false;
            } else {
                /* Beim Loslassen: Kurzdruck, sofern kein Langdruck ausgeloest wurde */
                if (!enc->long_fired) {
                    return ENC_EVENT_PRESS_SHORT;
                }
            }
        }
    }

    /* Langdruck sofort melden, sobald Haltedauer >= 700 ms erreicht ist */
    if (enc->btn_stable && !enc->long_fired) {
        if (absolute_time_diff_us(enc->btn_press_time, now) >= enc->long_press_us) {
            enc->long_fired = true;
            return ENC_EVENT_PRESS_LONG;
        }
    }

    return ENC_EVENT_NONE;
}
