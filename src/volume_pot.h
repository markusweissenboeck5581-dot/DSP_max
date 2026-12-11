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
    float    ema_raw;
    float    last_reported_raw;
    int8_t   last_dir;        /* -1, 0, +1 fuer richtungsabhaengige Hysterese */
    float    cal_min_raw;     /* Kalibrierter 0%-Anschlag inkl. Totzone */
    float    cal_max_raw;     /* Kalibrierter 100%-Anschlag inkl. Totzone */
    float    curve_gamma;     /* 1.0 = ideales Linear-Poti; via cal_mid anpassbar */
    uint8_t  current_step;
    uint32_t next_poll_ms;
    bool     initialized;
} volume_pot_t;

void    volume_pot_init(volume_pot_t *pot, uint gpio_pin, uint adc_channel);

/* Nicht-blockierend pollen; gibt true zurueck, wenn sich die Stufe (0..100) geaendert hat */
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
