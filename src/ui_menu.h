/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_UI_MENU_H
#define DSPMAX_UI_MENU_H

#include <stdbool.h>
#include "oled.h"
#include "rotary_encoder.h"
#include "volume_pot.h"
#include "uart_parser.h"

/* ============================================================================
 * DSPMax - Vereinheitlichte Bedienmenue-Statemachine (OLED + Encoder + USART)
 * ============================================================================ */

typedef enum {
    MENU_STATE_IDLE = 0,        /* Start-/Statusbildschirm (3 Seiten via Drehencoder) */
    MENU_STATE_MAIN,            /* Main menu */
    MENU_STATE_INPUT,           /* Input source (I2S / S/PDIF / SigGen) */
    MENU_STATE_VOLUME,          /* Volume control, taper curve, adaptive pot filter */
    MENU_STATE_FILTER,          /* Selectable FIR profiles */
    MENU_STATE_DAC,             /* DAC-Typ, Hardwarebreite, Balanced, DSP-Bittiefe */
    MENU_STATE_AUDIO_OPTS,      /* Dither / Shaper / Soft-Mute */
    MENU_STATE_SAMPLERATE,      /* Abtastrate (44.1 / 48 / 96 kHz) */
    MENU_STATE_OSR,             /* Oversampling (8x / 4x / 1x NOS) */
    MENU_STATE_SIGGEN,          /* Signalgenerator Wellenformen */
    MENU_STATE_SIGGEN_PARAMS,   /* Signalgenerator Parameter-Presets */
    MENU_STATE_DEM,             /* Dual DEM-Oszillator (OFF, 1/8 .. 3x Wordclock) */
    MENU_STATE_SLEW,            /* PIO Slew-Rate / Drive-Strength (OFF / LIM) */
    MENU_STATE_CLOCKING,        /* Clocking (Quelle AUTO/INT/EXT, VCXO, MCLK, Auto-Fs) */
    MENU_STATE_DISPLAY,         /* Display (Helligkeit, Auto-Dim, Burn-In-Schutz) */
    MENU_STATE_PINOUT,          /* Dynamic GPIO & Pico 2 pinout (5 pages) */
    MENU_STATE_EVENTS,          /* Event-/Error-Log Viewer (OLED) */
    MENU_STATE_CREDITS          /* Credits / About screen (2 pages) */
} menu_state_t;

void ui_menu_init(oled_t *oled, rotary_encoder_t *enc,
                  volume_pot_t *vol_pot, uart_parser_t *uart);

/* Nicht-blockierend in main()-Schleife aufrufen: verarbeitet Encoder, USART,
 * OLED-Refresh und optionales periodisches UART-Diagnose-Log. */
void ui_menu_poll(void);

#endif /* DSPMAX_UI_MENU_H */
