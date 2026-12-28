/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_ROTARY_ENCODER_H
#define DSPMAX_ROTARY_ENCODER_H

#include <stdint.h>
#include <stdbool.h>
#include "pico/time.h"

/* ============================================================================
 * DSPMax - Drehencoder (Quadratur-Gray-Code) + Pushbutton (Kurz-/Langdruck)
 * ============================================================================ */

typedef enum {
    ENC_EVENT_NONE = 0,
    ENC_EVENT_CW,           /* 1 Rastung im Uhrzeigersinn (+1) */
    ENC_EVENT_CCW,          /* 1 Rastung gegen den Uhrzeigersinn (-1) */
    ENC_EVENT_PRESS_SHORT,  /* Kurzer Tastendruck (< 700 ms, beim Loslassen) */
    ENC_EVENT_PRESS_LONG    /* Langer Tastendruck (>= 700 ms, sofort ausgeloest) */
} rotary_event_t;

typedef struct {
    uint            pin_a;
    uint            pin_b;
    uint            pin_btn;

    /* Quadratur-Zustandsautomat (1 kHz Timer-IRQ -> uebersteht I2C OLED-Flush) */
    volatile uint8_t  ab_state;
    volatile int8_t   quarter_steps;
    volatile int32_t  detent_accum;
    repeating_timer_t timer;

    /* Entprellung & Kurz-/Langdruck-Erkennung des Pushbuttons */
    bool            btn_raw_last;
    bool            btn_stable;
    bool            long_fired;
    int64_t         long_press_us;
    absolute_time_t btn_change_time;
    absolute_time_t btn_press_time;
} rotary_encoder_t;

void           rotary_encoder_init(rotary_encoder_t *enc, uint pin_a, uint pin_b, uint pin_btn);
void           rotary_encoder_set_long_press_ms(rotary_encoder_t *enc, uint32_t ms);
rotary_event_t rotary_encoder_poll(rotary_encoder_t *enc);

#endif /* DSPMAX_ROTARY_ENCODER_H */
