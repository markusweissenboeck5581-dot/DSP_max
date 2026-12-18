/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_SIGGEN_H
#define DSPMAX_SIGGEN_H

#include <stdint.h>
#include <stdbool.h>

/* ============================================================================
 * DSPMax - Integrierter 64-Bit-Audio-Signalgenerator (direkt nach I2S/SPDIF)
 *
 * Alle Echtzeit-Generatoren laufen 100 % im SRAM ohne libm-Aufrufe im IRQ
 * (512-Punkt-Double-Sinus-LUT + 3.-Ordnung-Taylor -> <-180 dB Eigen-THD).
 * ============================================================================ */

typedef enum {
    SIGGEN_WAVE_OFF     = 0, /* Generator aus (normale Eingangsstufe aktiv) */
    SIGGEN_WAVE_SINE    = 1, /* Reiner Sinus (frei waehlbare Frequenz, Default 1000 Hz) */
    SIGGEN_WAVE_SWEEP   = 2, /* Logarithmischer Sinus-Sweep (20 Hz -> 20 kHz, 5 s) */
    SIGGEN_WAVE_WHITE   = 3, /* Weisses Rauschen (unkorreliert fuer L & R) */
    SIGGEN_WAVE_IMPULSE = 4, /* Dirac-Einheitsimpuls (alle 50 ms -> FIR-Ringing-Test) */
    SIGGEN_WAVE_SQUARE  = 5, /* Rechtecksignal (einstellbare Frequenz, Default 1000 Hz) */
    SIGGEN_WAVE_IMD     = 6, /* CCIF-Zweiton-IMD (19 kHz + 20 kHz, je -6 dB relativ) */
    SIGGEN_WAVE_JTEST   = 7  /* J-Test (Fs/4 @ -6 dBFS + LSB-Toggle @ Fs/192) */
} siggen_wave_t;

typedef enum {
    SIGGEN_CH_BOTH   = 0,    /* L = R (gleichphasig) */
    SIGGEN_CH_LEFT   = 1,    /* Nur Links aktiv, Rechts = 0 (Uebersprech-Test) */
    SIGGEN_CH_RIGHT  = 2,    /* Nur Rechts aktiv, Links = 0 */
    SIGGEN_CH_INVERT = 3     /* L = +x, R = -x (gegenphasig / Symmetrie-Check) */
} siggen_channel_t;

typedef struct {
    siggen_wave_t    wave;
    siggen_channel_t channel;
    float            freq_hz;    /* Frequenz fuer Sine / Square (10 .. Fs/2) */
    float            level_dbfs; /* Pegel in dBFS (-120.0 .. 0.0) */
} siggen_config_t;

typedef struct {
    siggen_config_t cfg;
    uint32_t        fs_hz;
    float           inv_fs;
    float           amp_linear;

    /* Phasen- & Zustandsvariablen (Hardware-FPU float fuer 1-Takt-IRQ) */
    float           phase1;
    float           phase2;
    float           sweep_freq;
    float           sweep_mul;
    uint32_t        sample_idx;
    uint32_t        impulse_period;
    uint32_t        prng_l;
    uint32_t        prng_r;
} siggen_t;

/* Einmalig beim Start aufrufen: berechnet die 512-Punkt-Double-Sinus-LUT */
void siggen_lut_init(void);

/* Initialisiert eine Generator-Instanz fuer die aktuelle Abtastrate */
void siggen_init(siggen_t *sg, uint32_t fs_hz);

/* Parameter aktualisieren (vor Aufruf Interrupts sichern oder DMA stoppen) */
void siggen_set_sample_rate(siggen_t *sg, uint32_t fs_hz);
void siggen_set_wave(siggen_t *sg, siggen_wave_t wave);
void siggen_set_freq(siggen_t *sg, float freq_hz);
void siggen_set_level_db(siggen_t *sg, float level_dbfs);
void siggen_set_channel(siggen_t *sg, siggen_channel_t ch);

/* Erzeugt 1 Stereo-Frame (32-Bit MSB-buendig signed PCM, 100 % RAM-resident) */
void siggen_next_frame(siggen_t *sg, int32_t *out_left, int32_t *out_right);

#endif /* DSPMAX_SIGGEN_H */
