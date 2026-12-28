/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_HDCD_DECODER_H
#define DSPMAX_HDCD_DECODER_H

#include <stdint.h>
#include <stdbool.h>
#include "dspmax_config.h"

/* ============================================================================
 * DSPMax - Echtzeit HDCD-Decoder (PMD100-kompatibel + pegelangepasster Auto-Modus)
 *
 * Arbeitet bei 44,1 kHz unmittelbar vor FIR-Stufe 1 im Q3.29-Format (+12 dB
 * interner Headroom). Erkennt HDCD-Steuerpakete (Typ A 8-Bit & Typ B 16-Bit)
 * ueber das LSB-Schieberegister (window ^ (window >> 5) ^ (window >> 23)).
 *
 * Modi (dspmax_hdcd_mode_t):
 *   - OFF    : Vollstaendiger Bypass (0 Zyklen, 100 % unveraendert)
 *   - AUTO   : Pegelangepasst! Kein -6-dB-Sprung bei PE=0 oder wenn die
 *              Lautstaerkeregelung bereits >= 6 dB Headroom (Vol <= -6 dB) bietet;
 *              sanfte Anti-Clip-Absenkung nur bei PE=1 und Vol > -6 dB.
 *   - PMD100 : Klassisches PMD100-Verhalten (feste -6 dB Absenkung bei HDCD).
 * ============================================================================ */

#define HDCD_PEAK_EXT_LEVEL     22913u   /* 0x5981 (-3.11 dBFS im 16-Bit-Raum) */
#define HDCD_SUSTAIN_SAMPLES    88200u   /* 2,0 s Code-Detect-Timer @ 44,1 kHz */

typedef struct {
    uint64_t window;            /* 64-Bit LSB-Schieberegister */
    uint32_t sustain;           /* Verbleibende Samples bis HDCD-Timeout */
    uint8_t  control;           /* Aktives Steuerbyte: [3:0]=LLE, [4]=PE, [5]=TF */
    uint32_t packet_count;      /* Zaehler gueltiger Pakete (Diagnose) */
    int32_t  lle_gain_q30;      /* Geglaetteter LLE-Gain (Q2.30, 1.0 = 1<<30) */
    int32_t  headroom_gain_q30; /* Geglaetteter Pegel-/Anti-Clip-Gain (Q2.30) */
} hdcd_channel_state_t;

/* Initialisiert die Boot-Zeit Peak-Extension- & LLE-Gain-Tabellen im SRAM */
void hdcd_tables_init(void);

/* Setzt den Kanalzustand zurueck (bei Start / Sample-Rate-Wechsel) */
void hdcd_channel_init(hdcd_channel_state_t *st);

/* Verarbeitet 1 Sample (32-Bit MSB-buendig -> Q3.29 Ausgang mit bis zu +6 dB PE).
 * `target_vol_q31` ist der aktuelle Ziel-Lautstaerke-Gain fuer pegelangepasstes
 * Anti-Clip-Headroom-Management im AUTO-Modus. */
int32_t hdcd_process_sample_q29(hdcd_channel_state_t *st,
                                int32_t in_sample_32,
                                dspmax_hdcd_mode_t mode,
                                int32_t target_vol_q31);

/* Status-Abfragen fuer UI & Diagnose */
static inline bool hdcd_is_active(const hdcd_channel_state_t *st) {
    return st && (st->sustain > 0u);
}

static inline bool hdcd_is_pe_active(const hdcd_channel_state_t *st) {
    return st && (st->sustain > 0u) && ((st->control & 0x10u) != 0u);
}

static inline bool hdcd_is_tf_active(const hdcd_channel_state_t *st) {
    return st && (st->sustain > 0u) && ((st->control & 0x20u) != 0u);
}

static inline uint8_t hdcd_get_gain_steps(const hdcd_channel_state_t *st) {
    return (st && st->sustain > 0u) ? (uint8_t)(st->control & 0x0Fu) : 0u;
}

#endif /* DSPMAX_HDCD_DECODER_H */
