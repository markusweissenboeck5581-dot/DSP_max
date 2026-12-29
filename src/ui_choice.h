/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

// The value is local to the encoder until the second short press.
// A float preserves fractional UART generator settings and all supported rates.
typedef enum {
    UI_BOOL, UI_DITHER, UI_POT, UI_CURVE, UI_POT_FILTER, UI_RAMP, UI_BITS, UI_SHAPER,
    UI_HDCD, UI_DEEMPH, UI_PHASE, UI_BALANCE, UI_WAVE, UI_FREQ, UI_DB,
    UI_CHANNEL, UI_CLOCK, UI_SYNC, UI_BW, UI_FIFO, UI_PROFILE, UI_DIM_TIME, UI_BURN, UI_MENU_HOLD,
    UI_DAC_TYPE, UI_DAC_WIDTH, UI_DAC_BAL, UI_FILTER, UI_OSR, UI_BRIGHT, UI_VOLUME, UI_SPREAD, UI_DEM, UI_RATE,
    UI_DAC_PROFILE, UI_DAC_BCK
} ui_kind_t;

typedef struct {
    ui_kind_t kind;
    const char *title;
    float original, value;
    int min, max;
    const uint32_t *choices;
    unsigned count;
} ui_choice_t;

static inline ui_choice_t ui_range(ui_kind_t kind, const char *title, float value, int min, int max) {
    return (ui_choice_t){kind, title, value, value, min, max, NULL, 0};
}

static inline ui_choice_t ui_options(ui_kind_t kind, const char *title, float value,
                                      const uint32_t *choices, unsigned count) {
    return (ui_choice_t){kind, title, value, value, 0, 0, choices, count};
}

static inline float ui_next(const ui_choice_t *c, float v, int dir) {
    if (c->count) {
        // Sorted presets. Also handle a custom value set via UART.
        for (unsigned i = 0; i < c->count; ++i) {
            unsigned k = dir > 0 ? i : c->count-1-i;
            if (dir > 0 ? c->choices[k] > v : c->choices[k] < v)
                return c->choices[k];
        }
        return c->choices[dir > 0 ? 0 : c->count-1];
    }
    int step = 1;
    bool continuous = c->kind == UI_FREQ || c->kind == UI_DB ||
                      c->kind == UI_VOLUME || c->kind == UI_BALANCE;
    if (c->kind == UI_FREQ) {
        // Frequency steps have the same size in both directions at a boundary.
        float edge = dir < 0 ? v - 1 : v;
        step = edge < 100 ? 10 : edge < 1000 ? 50 : edge < 10000 ? 250 : 500;
    }
    float next = v + dir * step;
    if (next > c->max) return continuous ? c->max : c->min;
    if (next < c->min) return continuous ? c->min : c->max;
    return next;
}
