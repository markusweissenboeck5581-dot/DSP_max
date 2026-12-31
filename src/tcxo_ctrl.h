/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_TCXO_CTRL_H
#define DSPMAX_TCXO_CTRL_H

#include <stdint.h>
#include <stdbool.h>
#include "dspmax_config.h"

/* ============================================================================
 * DSPMax - Dual-TCXO Taktsteuerung (22,5792 MHz & 24,5760 MHz, 512x Fs_base)
 *
 * Hardware-Konzept:
 *   - Beide TCXOs (Low-Noise-LDO + lokale Abblockung) teilen sich ueber
 *     Serienwiderstaende (22-33 Ohm) den 3,3V-TTL-Taktbus zu GPIO 20 (GPIN0)
 *     sowie zur externen Reclocking-Stufe nahe den DACs.
 *   - Umschaltung erfolgt zwingend Break-Before-Make ueber Tri-State OE-Pins:
 *       GPIO 21 : TCXO_44K_OE (22,5792 MHz -> 44,1 / 88,2 / 176,4 kHz)
 *       GPIO 22 : TCXO_48K_OE (24,5760 MHz -> 48,0 / 96,0 / 192,0 kHz)
 *   - Bei aktivem externem TCXO kann RP2350 clk_gpout0 (GPIO 13) direkt mit
 *     ganzzahligem Hardware-Teiler /2 (256x Fs_base = 11,2896 / 12,2880 MHz)
 *     aus GPIN0 gespeist werden (0 PLL-/PIO-/Fractional-Jitter).
 * ============================================================================ */

typedef struct {
    dspmax_clk_family_t active_family;
    bool                ext_tcxo_detected;
    bool                gpout0_mclk_active;
    uint32_t            measured_gpin0_khz;
} tcxo_status_t;

/* Hilfsfunktion: ordnet jede unterstuetzte Abtastrate ihrer Taktfamilie zu */
dspmax_clk_family_t tcxo_family_for_fs(uint32_t fs_hz);

/* Nennfrequenz des aktiven 512x-TCXO (22,5792 MHz oder 24,5760 MHz) */
uint32_t tcxo_nominal_hz_for_family(dspmax_clk_family_t family);

/* Initialisiert OE-Pins (beide LOW / Tri-State) und GPIN0 (GPIO 20) */
void tcxo_ctrl_init(void);

// Passive GP20 measurement. Never select a local TCXO for ext MCLK mode.
void tcxo_gpin_start(void);
uint32_t tcxo_gpin_finish(void);

/* Schaltet im Mute-Zustand Break-Before-Make auf die Ziel-Taktfamilie um
 * (inkl. Tri-State-Totzeit, TCXO-Einschwingzeit & Hardware-FC0-Pruefung auf GPIN0).
 * Gibt true zurueck, wenn ein gueltiger externer TCXO auf GPIN0 erkannt wurde. */
bool tcxo_ctrl_select_family(dspmax_clk_family_t family);

/* Schaltet MCLK_OUT (GPIO 13) bei erkanntem TCXO auf reinen Hardware-Teiler
 * GPIN0 / 2 (clk_gpout0 -> 256x Fs_base, 0 Jitter). Gibt true bei Erfolg zurueck. */
bool tcxo_ctrl_enable_hw_mclk(bool enable);

/* Schaltet beide externen TCXOs dauerhaft ab (OE = LOW / Tri-State) und stoppt GPOUT0
 * fuer reinen internen PLL-/VCXO-Testbetrieb ohne externe Oszillatoren. */
void tcxo_ctrl_disable_all(void);

/* Liefert aktuellen TCXO- & GPIN0-Status fuer Diagnose / OLED */
void tcxo_ctrl_get_status(tcxo_status_t *out_status);

#endif /* DSPMAX_TCXO_CTRL_H */
