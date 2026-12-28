/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#pragma once
#include <stdbool.h>
#include <stdint.h>

enum { SPEC_BARS = 56, SPEC_MIN_HZ = 20 };
typedef enum { SPEC_OFF, SPEC_INPUT, SPEC_OUTPUT } spectrum_tap_t;

// Core 0 foreground. Returns true on a change of frequency axis or source.
bool spectrum_select(spectrum_tap_t tap, uint32_t rate, unsigned source);
void spectrum_read(float *left, float *right);
unsigned spectrum_bar(uint32_t rate, uint32_t hz);

// Core 0 audio IRQ. Only the visible tap records samples.
extern volatile spectrum_tap_t spectrum_tap;
void spectrum_feed(const int32_t *l, const int32_t *r, unsigned n, unsigned shift);
