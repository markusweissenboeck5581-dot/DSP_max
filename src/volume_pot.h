/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_VOLUME_POT_H
#define DSPMAX_VOLUME_POT_H

#include <stdint.h>
#include <stdbool.h>
#include "pico/types.h"

/* ============================================================================
 * DSPMax - 10k Linear-Potentiometer ueber RP2350 ADC (GPIO 28 = ADC2)
 *
 * - 8x Hardware-Oversampling + IIR-Tiefpass + richtungsabhaengige Hysterese
 * - Endpunkt-Erkennung & 3-Punkt-Kalibrierung (Min / Max / Mid -> Gamma)
 * - Kurvenkompensation u_comp = u^gamma fuer Bahntoleranzen oder Log-Potis
 * - Meldet nur echte Poti-Bewegungen, sodass USART 'vol ...' koexistiert
 * ============================================================================ */

typedef struct {
    uint     pin;
    uint     adc_ch;
    float    ema_raw;         /* Stage 1 LPF accumulator */
    float    ema2_raw;        /* Stage 2 cascaded 2nd-order LPF accumulator */
    float    last_reported_raw;
    int8_t   last_dir;        /* -1, 0, +1 for directional hysteresis */
    uint8_t  filter_mode;     /* 0 = Off/Light, 1 = Med, 2 = Steep */
    uint8_t  settle_count;    /* Consecutive polls outside hyst for small moves */
    bool     enabled;         /* True = ADC2 pot polling active; false = ignored */
    float    cal_min_raw;     /* Calibrated 0% endstop incl. deadzone */
    float    cal_max_raw;     /* Calibrated 100% endstop incl. deadzone */
    float    curve_gamma;     /* 1.0 = ideal linear pot; adjustable via cal_mid */
    uint8_t  current_step;
    uint32_t next_poll_ms;
    bool     initialized;
} volume_pot_t;

void    volume_pot_init(volume_pot_t *pot, uint gpio_pin, uint adc_channel);

void    volume_pot_set_enabled(volume_pot_t *pot, bool enabled);
void    volume_pot_set_filter_mode(volume_pot_t *pot, uint8_t mode);

/* Non-blocking poll; returns true when step (0..100) changed */
bool    volume_pot_poll(volume_pot_t *pot, uint8_t *out_step);

uint8_t volume_pot_get_step(const volume_pot_t *pot);

typedef struct {
    float min_raw;
    float max_raw;
    float gamma;
} volume_pot_cal_t;

/* Kalibrierungs-API (Endpunkte, Mittelpunkt-Kurvenkompensation, Reset) */
bool    volume_pot_cal_min(volume_pot_t *pot);
bool    volume_pot_cal_max(volume_pot_t *pot);
bool    volume_pot_cal_mid(volume_pot_t *pot);
void    volume_pot_cal_reset(volume_pot_t *pot);
void    volume_pot_get_cal(const volume_pot_t *pot, volume_pot_cal_t *out);
void    volume_pot_set_cal(volume_pot_t *pot, const volume_pot_cal_t *in);

/* POST: 16 Einzelmessungen; false, wenn die Spannweite auf einen offenen oder
 * wackligen Schleifer hindeutet (> 160 Counts). out_spread optional. */
bool    volume_pot_self_test(volume_pot_t *pot, uint16_t *out_spread);

#endif /* DSPMAX_VOLUME_POT_H */
