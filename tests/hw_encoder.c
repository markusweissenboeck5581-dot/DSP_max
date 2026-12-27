/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include <stdio.h>
#include "pico/stdlib.h"
#include "dspmax_config.h"
#include "oled.h"
#include "rotary_encoder.h"

static oled_t panel;
static rotary_encoder_t encoder;

/* Contiguous counters for occasional SWD snapshots without halting. */
volatile struct {
    uint32_t frames, cw, ccw, short_presses, long_presses, levels;
} encoder_diag;

int main(void) {
    gpio_init(DSPMAX_MUTE_RELAY_PIN);
    gpio_put(DSPMAX_MUTE_RELAY_PIN, false);
    gpio_set_dir(DSPMAX_MUTE_RELAY_PIN, GPIO_OUT);
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    oled_init(&panel);
    rotary_encoder_init(&encoder, DSPMAX_ENC_A_PIN, DSPMAX_ENC_B_PIN, DSPMAX_ENC_BTN_PIN);

    int position = 0;
    const char *direction = "--";
    const char *press = "--";
    absolute_time_t next = get_absolute_time();
    while (true) {
        switch (rotary_encoder_poll(&encoder)) {
        case ENC_EVENT_CW:
            if (position < 999999) ++position;
            ++encoder_diag.cw;
            direction = "CW";
            break;
        case ENC_EVENT_CCW:
            if (position > -999999) --position;
            ++encoder_diag.ccw;
            direction = "CCW";
            break;
        case ENC_EVENT_PRESS_SHORT:
            ++encoder_diag.short_presses;
            press = "SHORT";
            break;
        case ENC_EVENT_PRESS_LONG:
            ++encoder_diag.long_presses;
            press = "LONG";
            break;
        case ENC_EVENT_NONE:
            break;
        }
        gpio_put(PICO_DEFAULT_LED_PIN, encoder.btn_stable);
        if (!time_reached(next)) {
            sleep_us(500);
            continue;
        }
        next = make_timeout_time_ms(40);
        unsigned ab = encoder.ab_state;
        encoder_diag.levels = (ab << 1) | gpio_get(DSPMAX_ENC_BTN_PIN);
        char line[40];
        oled_clear(&panel);
        oled_draw_str(&panel, 68, 1, "DSPMax  ENCODER", false);
        oled_draw_hline(&panel, 0, 10, OLED_WIDTH, true);
        snprintf(line, sizeof line, "POS %+d  %s", position, direction);
        oled_draw_str(&panel, 68, 14, line, false);
        snprintf(line, sizeof line, "A:%u B:%u  SW:%s", ab >> 1, ab & 1u,
                 encoder.btn_stable ? "DOWN" : "UP");
        oled_draw_str(&panel, 68, 26, line, false);
        snprintf(line, sizeof line, "LAST KEY: %s", press);
        oled_draw_str(&panel, 68, 38, line, false);
        snprintf(line, sizeof line, "S:%lu  L:%lu",
                 (unsigned long)encoder_diag.short_presses,
                 (unsigned long)encoder_diag.long_presses);
        oled_draw_str(&panel, 68, 51, line, false);
        oled_flush(&panel);
        ++encoder_diag.frames;
    }
}
