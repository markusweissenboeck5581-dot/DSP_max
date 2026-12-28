/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#pragma once
#include "hardware/pio.h"
#include "spdif_stream.h"

bool spdif_rx_init(PIO pio, uint sm, uint pin);
void spdif_rx_set_enabled(bool enabled);
void spdif_rx_flush(void);
bool spdif_rx_read_block(int32_t *l, int32_t *r, uint32_t frames, uint32_t fs, uint32_t target);
bool spdif_rx_has_pre_emphasis(void);
uint32_t spdif_rx_get_detected_fs_hz(void);
uint32_t spdif_rx_get_level_frames(void);
const spdif_stream_t *spdif_rx_state(void);
