/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_SPDIF_RX_H
#define DSPMAX_SPDIF_RX_H

#include <stdint.h>
#include <stdbool.h>
#include "hardware/pio.h"

/* Initialisiert PIO0 SM2 + zyklischen 1024-Byte DMA-Ring auf GPIO 7 */
void     spdif_rx_init(PIO pio, uint sm, uint gpio_pin);

/* Aktiviert/deaktiviert den S/PDIF-Capture-Betrieb */
void     spdif_rx_set_enabled(bool enabled);

/* Verarbeitet aufgelaufene DMA-Pulsbreiten und liest `frames` Stereo-Samples (32b MSB) */
bool     spdif_rx_read_block(int32_t *left, int32_t *right, uint32_t frames);

/* Status-Abfragen fuer Auto-Fs, Auto-De-Emphasis & UI */
bool     spdif_rx_is_locked(void);
bool     spdif_rx_has_pre_emphasis(void);
uint32_t spdif_rx_get_detected_fs_hz(void);
uint32_t spdif_rx_get_level_frames(void);

#endif /* DSPMAX_SPDIF_RX_H */
