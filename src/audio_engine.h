/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_AUDIO_ENGINE_H
#define DSPMAX_AUDIO_ENGINE_H

#include <stdint.h>
#include <stdbool.h>
#include "dspmax_config.h"
#include "siggen.h"
#include "tx_guard.h"
#include "spdif_decode.h"
#include "tcxo_ctrl.h"

/* Core 0 foreground, newest first. Copies at most one entry per IRQ mask. */
unsigned audio_engine_tx_history(tx_observation_t out[TX_TRACE_DEPTH]);

/* Laufzeit-Diagnosedaten der Audio-Engine */
typedef struct {
    uint32_t            rx_target, tx_slots, tx_low, tx_misses;
    uint32_t            dma_rx_level;
    uint32_t            dma_rx_capacity;
    uint32_t            dma_rx_underruns;
    uint32_t            dma_rx_overruns;
    uint32_t            core1_timeouts;
    uint32_t            late_refills;
    float               vcxo_trim_ppm;
    float               latency_ms;
    uint32_t            detected_fs_hz;
    dspmax_clk_family_t clk_family;
    bool                ext_tcxo_detected;
    bool                hw_mclk_active;
    uint32_t            sync_drift_trips;
    bool                word_sync_ready;
    bool                rx_locked;
    bool                muted;
    bool                relay_on;           /* Hardware-Mute-Relais (GP2) freigegeben */
    uint32_t            measured_tcxo_khz;  /* FC0-Messwert an GPIN0 (0 = kein TCXO) */
    uint8_t             cpu_load_pct;       /* Gemessene DSP-Auslastung (0..100 %, 250 ms Fenster) */
    bool                hdcd_active;        /* HDCD-Steuerpaket aktiv erkannt (L oder R) */
    bool                hdcd_pe_active;     /* HDCD Peak Extension (+6 dB) aktiv */
    uint8_t             hdcd_gain_steps;    /* HDCD Low-Level Gain Steps (0..15 -> 0..-7.5 dB) */
    spdif_status_t      spdif_status;
    uint32_t            spdif_errors;
    bool                spdif_pre_emphasis; /* S/PDIF Channel-Status Bit 3 (50/15 us) */
    bool                deemph_active;      /* Redbook De-Emphasis aktuell im DSP-Pfad aktiv */
} audio_engine_status_t;

/* Initialisiert FIR-Koeffizienten, Core 1, PIO0 (I2S-RX, MCLK), PIO1 (DAC-TX),
 * Soft-VCXO und DMA-Ring/Ping-Pong-Interrupts. */
void audio_engine_init(const dspmax_runtime_config_t *initial_cfg);

/* Laufzeit-Konfiguration lesen / aendern (Interrupt-sicher) */
bool    audio_engine_sync_ready(void);
void    audio_engine_get_config(dspmax_runtime_config_t *out_cfg);
void    audio_engine_set_input(dspmax_input_source_t src);
void    audio_engine_set_filter(dspmax_filter_mode_t mode);
void    audio_engine_set_dac_mode(dspmax_dac_mode_t mode);
void    audio_engine_set_dac_profile(dspmax_dac_mode_t mode, unsigned profile, unsigned bck);
bool    audio_engine_set_osr(uint8_t osr_factor);
bool    audio_engine_set_output_bits(uint8_t bits);
void    audio_engine_set_dither(uint8_t mode);
void    audio_engine_set_shaper_order(uint8_t order);
void    audio_engine_set_hdcd_mode(dspmax_hdcd_mode_t mode);
void    audio_engine_set_deemph_mode(dspmax_deemph_mode_t mode);
void    audio_engine_set_invert_phase(bool invert);
void    audio_engine_set_balance_half_db(int8_t half_db);
void    audio_engine_set_dc_blocker(bool enabled);
void    audio_engine_set_crossfeed(bool enabled);
void    audio_engine_set_meter_mode(dspmax_meter_mode_t mode);
void    audio_engine_set_slew_limit(bool limited);
void    audio_engine_set_dem_mode(dspmax_dem_mode_t mode);
void    audio_engine_set_dem_spread(dspmax_dem_spread_t spread);
float   audio_engine_get_dem_hz(void);
void    audio_engine_set_sample_rate(uint32_t fs_hz);
void    audio_engine_set_clk_source(dspmax_clk_source_t src);
void    audio_engine_set_clk_mode(dspmax_clk_mode_t mode);
void    audio_engine_set_vcxo_bw(dspmax_vcxo_bw_t bw);
void    audio_engine_set_mclk_out(bool enabled);
bool    audio_engine_set_profile(uint8_t profile);
bool    audio_engine_set_fifo_target(uint16_t target_frames);
bool    audio_engine_rescan_tcxo(void);
void    audio_engine_set_auto_fs(bool enabled);
void    audio_engine_set_mute(bool muted);

/* Nicht-zeitkritischer Steuer-Task (aus main() pollen: Auto-Fs-Erkennung & TCXO-Wechsel).
 * Gibt true zurueck, falls automatisch eine neue Abtastrate uebernommen wurde. */
bool    audio_engine_poll_control(void);

/* Supervisor (aus main() pollen): verzoegerte Mute-Relais-Freigabe (300 ms stabiles Signal),
 * sofortiges Auto-Mute bei Lock-/Signalverlust sowie Laufzeit-Events (FIFO, Lock, I2S). */
void    audio_engine_poll_supervisor(void);

/* Klammert Flash-Schreibzugriffe: begin=true -> Relais aus, Soft-Mute, 100 ms Abklingen;
 * begin=false -> Supervisor darf wieder freigeben (Nutzer-Mute danach separat setzen). */
/* Bei false keinen Flash-Zugriff ausfuehren, Guard trotzdem beenden. */
bool    audio_engine_flash_guard(bool begin);

/* 64-Bit Psychoakustische Lautstaerkeregelung + Hard-Wired -4 dB ISO-Headroom */
void    audio_engine_set_volume_step(uint8_t step);
void    audio_engine_adjust_volume(int8_t delta);
void    audio_engine_set_volume_db(float db);
uint8_t audio_engine_get_volume_step(void);
float   audio_engine_get_volume_db(void);
bool    audio_engine_is_iso_headroom_active(void);
void    audio_engine_set_vol_curve(dspmax_vol_curve_t curve);
bool    audio_engine_set_vol_ramp_ms(uint8_t ramp_ms);
void    audio_engine_set_vol_pot_enabled(bool enabled);
void    audio_engine_set_vol_pot_filter(dspmax_pot_flt_t filter);

/* Integrierter Signalgenerator (simuliert Quelle direkt nach I2S/SPDIF) */
void    audio_engine_get_siggen_config(siggen_config_t *out_cfg);
void    audio_engine_idle_generator(void);
void    audio_engine_set_siggen_wave(siggen_wave_t wave);
void    audio_engine_set_siggen_freq(float freq_hz);
void    audio_engine_set_siggen_level_db(float level_dbfs);
void    audio_engine_set_siggen_channel(siggen_channel_t ch);

/* Maximal zulaessiges OSR & maximale Hardware-Wortbreite fuer den DAC-Modus */
uint8_t audio_engine_max_osr_for(dspmax_dac_mode_t mode, uint32_t fs_hz);
uint8_t audio_engine_max_bits_for(dspmax_dac_mode_t mode);

/* Liest und setzt die Echtzeit-Spitzenpegel (L/R) in dBFS (-96.0 .. 0.0) zurueck (Input / Output). */
void    audio_engine_read_peaks_dbfs(float *out_left_db, float *out_right_db);
void    audio_engine_read_out_peaks_dbfs(float *out_left_db, float *out_right_db);

/* Kopiert die letzten 256 Mono- bzw. Stereo-Samples (16-Bit) fuer Input-/Output-FFT. */
void    audio_engine_read_fft_samples(int16_t *out_256);
void    audio_engine_read_fft_stereo(int16_t *out_l_256, int16_t *out_r_256);
void    audio_engine_read_out_fft_stereo(int16_t *out_l_256, int16_t *out_r_256);

uint32_t audio_engine_get_menu_hold_ms(void);
void     audio_engine_set_menu_hold_100ms(uint8_t ticks);

/* Display-Einstellungen (Helligkeit, Auto-Dim-Timeout, Burn-In-Schutz) aktualisieren */
void    audio_engine_set_display(uint8_t brightness, uint16_t dim_timeout_s, bool burnin_prot);

/* Aktuelle Diagnosewerte fuer Status-Ausgabe / UART-Parser abfragen */
void    audio_engine_get_status(audio_engine_status_t *out_status);
uint8_t audio_engine_get_cpu_load_pct(void);

#endif /* DSPMAX_AUDIO_ENGINE_H */
