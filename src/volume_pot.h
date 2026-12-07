#ifndef DSPMAX_VOLUME_POT_H
#define DSPMAX_VOLUME_POT_H

#include <stdint.h>
#include <stdbool.h>
#include "pico/types.h"

/* ============================================================================
 * DSPMax - 10k Linear-Potentiometer ueber RP2350 ADC (GPIO 28 = ADC2)
 *
 * - 8x Hardware-Oversampling + IIR-Tiefpass + Hysterese (kein Zittern)
 * - Endanschlag-Totzonen (<=1% -> 0% Mute, >=99% -> 100% Max)
 * - Meldet nur echte Poti-Bewegungen, sodass USART 'vol ...' koexistiert
 * ============================================================================ */

typedef struct {
    uint            pin;
    uint            adc_ch;
    float           ema_raw;
    float           last_reported_raw;
    uint8_t         current_step;
    uint32_t        next_poll_ms;
    bool            initialized;
} volume_pot_t;

void    volume_pot_init(volume_pot_t *pot, uint gpio_pin, uint adc_channel);

/* Nicht-blockierend pollen; gibt true zurueck, wenn sich die Stufe (0..100) geaendert hat */
bool    volume_pot_poll(volume_pot_t *pot, uint8_t *out_step);

uint8_t volume_pot_get_step(const volume_pot_t *pot);

#endif /* DSPMAX_VOLUME_POT_H */
