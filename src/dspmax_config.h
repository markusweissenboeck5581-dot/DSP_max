/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_CONFIG_H
#define DSPMAX_CONFIG_H

#include <stdint.h>
#include <stdbool.h>
#include "hardware/vreg.h"

/* ============================================================================
 * DSPMax (PMD100-Edition) Hardware & System Configuration (RP2350 / Pico 2)
 * ============================================================================ */

/* --- Systemtakt & PLL (Standardprofil: 512 MHz @ 1,50 V, Flash /7 = 73,1 MHz) --- */
#ifndef DSPMAX_CLOCK_MHZ
#define DSPMAX_CLOCK_MHZ 512
#endif
#define DSPMAX_SYS_CLOCK_HZ (DSPMAX_CLOCK_MHZ * 1000000u)

/* Common period at 352.8 kHz, expressed in 1/256 clk_sys cycles.
 * Zero selects the general divider path, including watchdog fallback. */
static inline uint32_t dspmax_period_44_q8(uint32_t sys_hz) {
    if (sys_hz == 512000000u) return 371520u;
    if (sys_hz == 381000000u) return 276480u;
    return 0u;
}

#if DSPMAX_CLOCK_MHZ == 381
#define DSPMAX_PLL_VCO_HZ       1524000000u
#define DSPMAX_PLL_POSTDIV1     4u
#define DSPMAX_PLL_POSTDIV2     1u
#define DSPMAX_FLASH_CLKDIV     5u
#elif DSPMAX_CLOCK_MHZ == 404 || DSPMAX_CLOCK_MHZ == 408 || DSPMAX_CLOCK_MHZ == 424 || DSPMAX_CLOCK_MHZ == 432
#define DSPMAX_PLL_VCO_HZ       (DSPMAX_SYS_CLOCK_HZ * 3u)
#define DSPMAX_PLL_POSTDIV1     3u
#define DSPMAX_PLL_POSTDIV2     1u
#define DSPMAX_FLASH_CLKDIV     6u
#elif DSPMAX_CLOCK_MHZ == 512
#define DSPMAX_PLL_VCO_HZ       1536000000u
#define DSPMAX_PLL_POSTDIV1     3u
#define DSPMAX_PLL_POSTDIV2     1u
#define DSPMAX_FLASH_CLKDIV     7u
#else
#error Unsupported DSPMax clock profile
#endif
#if defined(PICO_FLASH_SPI_CLKDIV) && PICO_FLASH_SPI_CLKDIV != DSPMAX_FLASH_CLKDIV
#error Flash divider mismatch
#endif
#if DSPMAX_CLOCK_MHZ == 512
#define DSPMAX_VREG             VREG_VOLTAGE_1_50
#define DSPMAX_VREG_LABEL       "1.50V"
#else
#define DSPMAX_VREG             VREG_VOLTAGE_1_25
#define DSPMAX_VREG_LABEL       "1.25V"
#endif

/* --- Rueckfallprofil (307,2 MHz @ 1,20 V, Flash /4 = 76,8 MHz) --- */
#define DSPMAX_FB_SYS_CLOCK_HZ  307200000u
#define DSPMAX_FB_PLL_VCO_HZ    1536000000u
#define DSPMAX_FB_PLL_POSTDIV1  5u
#define DSPMAX_FB_PLL_POSTDIV2  1u
#define DSPMAX_FB_FLASH_CLKDIV  4u
#define DSPMAX_FB_VREG          VREG_VOLTAGE_1_20

/* --- I2S Slave Input (Priority 1, 3.3V logic only! Must be consecutive pins) --- */
#define DSPMAX_I2S_IN_DATA_PIN      10u
#define DSPMAX_I2S_IN_BCK_PIN       11u  /* DATA + 1 */
#define DSPMAX_I2S_IN_LRCLK_PIN     12u  /* DATA + 2 (also JMP pin) */

/* --- S/PDIF Toslink Input (3.3V receiver e.g. TORX141 / PLR135) --- */
#define DSPMAX_SPDIF_IN_PIN         7u

/* --- Universal Stereo DAC Output (PIO1 SM0 + optional SM1 fuer !DATA Balanced) ---
 */
#define DSPMAX_DAC_OUT_DOL_PIN      16u  /* DATA_L / DL / I2S-DATA */
#define DSPMAX_DAC_OUT_DOR_PIN      17u  /* DATA_R / DR (DOL + 1) */
#define DSPMAX_DAC_OUT_DOL_N_PIN    18u /* !DATA_L fuer TDA1541_SIM_BAL (Chip 1 Pin 4) */
#define DSPMAX_DAC_OUT_DOR_N_PIN    19u /* !DATA_R fuer TDA1541_SIM_BAL (Chip 2 Pin 4) */
#define DSPMAX_DAC_OUT_BCKO_PIN     14u /* BCKO / BCK / CL */
#define DSPMAX_DAC_OUT_WCKO_PIN     15u /* WCKO / WS / LE (BCKO + 1) */

#ifdef DSPMAX_SSD1322
/* Dedicated PIO2 SM2 bus. Strap CS# low and select 3-wire on the module. */
#define DSPMAX_OLED_DATA_PIN  4u
#define DSPMAX_OLED_CLK_PIN   5u
#define DSPMAX_OLED_RESET_PIN 6u
#else
/* --- Control Surface / I2C (SSD1309 128x64 OLED Display) --- */
#define DSPMAX_I2C_PORT             i2c0
#define DSPMAX_I2C_SDA_PIN          4u
#define DSPMAX_I2C_SCL_PIN          5u
#define DSPMAX_I2C_BAUD_HZ          400000u
#define DSPMAX_OLED_I2C_ADDR        0x3Cu   /* Standard SSD1309 I2C-Adresse (alternativ 0x3D) */

#endif

/* --- Rotary Encoder #1: Menue + Pushbutton (interner Pull-Up, aktiv LOW gegen GND) --- */
#define DSPMAX_ENC_A_PIN            26u     /* Quadratur-Phase A */
#define DSPMAX_ENC_B_PIN            27u     /* Quadratur-Phase B */
#define DSPMAX_ENC_BTN_PIN          3u     /* Pushbutton (kurz = OK/Menue, lang = Zurueck/Mute) */

/* --- Analoges 10k-Linear-Potentiometer fuer 64-Bit-Lautstaerke (RP2350 ADC2) ---
 *   10k lin zwischen 3V3 und GND, Schleifer an GPIO 28 (+ 100 nF gegen GND empfohlen).
 *   GPIO 2: relay, GPIO 6: optional OLED reset. */
#define DSPMAX_VOL_POT_PIN          28u     /* ADC2 Eingang fuer 10k lin Lautstaerke-Poti */
#define DSPMAX_VOL_POT_ADC_CH       2u      /* RP2350A ADC-Kanal 2 = GPIO 28 */
#define DSPMAX_VOL_STEPS_MAX        100u    /* 0 = Mute (-inf dB) .. 100 = Max */
#define DSPMAX_VOL_DEFAULT_STEP     80u     /* Fallback-Startpegel */
#define DSPMAX_VOL_DIM_STEP         54u     /* Studio-DIM-Pegel (~ -20 bis -24 dB) */
#define DSPMAX_VOL_MIN_DB           (-80.0f) /* <= -80.0 dB corresponds to Mute (Step 0) */
#define DSPMAX_ISO_HEADROOM_DB      (-4.0f)  /* Hard-wired Intersample-Over Headroom at 4x/8x OSR */
#define DSPMAX_VOL_RAMP_DEFAULT_MS  12u      /* Default gain smoother time constant (ms) */

/* Passive GP20 input by default. Local OE is a board population choice. */
#ifndef DSPMAX_LOCAL_TCXO
#define DSPMAX_LOCAL_TCXO 0
#endif
/* --- Dual-TCXO (512x Fs_base, Low-Noise-LDO, Tri-State OE Break-Before-Make) ---
 *   - 22,5792 MHz (512x 44,1 kHz): 44,1 / 88,2 / 176,4 kHz -> 352,8 kHz Zielrate
 *   - 24,5760 MHz (512x 48,0 kHz): 48,0 / 96,0 / 192,0 kHz -> 384,0 kHz Zielrate
 *   Gemeinsamer Bus (Serienwiderstaende 22-33 Ohm) speist GPIN0 (GPIO 20) & DAC-Reclocking. */
#define DSPMAX_MCLK_OUT_PIN         13u     /* 256x Fs_base (HW clk_gpout0=GPIN0/2 oder PIO0 SM1) */
#define DSPMAX_EXT_MCLK_GPIN0_PIN   20u     /* Ext. 3,3V TTL Dual-TCXO Eingang (RP2350 GPIN0) */
#define DSPMAX_TCXO_44K_OE_PIN      21u      /* Enable (OE, aktiv HIGH) fuer 22,5792 MHz TCXO */
#define DSPMAX_TCXO_48K_OE_PIN      22u      /* Enable (OE, aktiv HIGH) fuer 24,5760 MHz TCXO */
#define DSPMAX_TCXO_44K_HZ          22579200u
#define DSPMAX_TCXO_48K_HZ          24576000u
#define DSPMAX_TCXO_DEADTIME_MS     2u      /* Tri-State Break-Before-Make Totzeit */
#define DSPMAX_TCXO_SETTLE_MS       10u     /* TCXO-Einschwingzeit vor PIO-Resync & Unmute */

/* --- Dual DEM-Oszillator Ausgaenge (PIO2 SM0, immer SLOW Slew + 2 mA Drive) --- */
#define DSPMAX_DEM_OUT1_PIN         8u     /* DEM-Clock Ausgang 1 (z. B. TDA1541 #1) */
#define DSPMAX_DEM_OUT2_PIN         9u     /* DEM-Clock Ausgang 2 (z. B. TDA1541 #2, DEM1 + 1) */

/* --- USART Console / Parser (UART0) --- */
#define DSPMAX_UART_TX_PIN          0u
#define DSPMAX_UART_RX_PIN          1u

/* --- Hardware Mute-Relais (P04 / GP2: HIGH = Freigabe, LOW = Stumm/Boot) --- */
#define DSPMAX_MUTE_RELAY_PIN       2u

/* --- Audio, Oversampling & DMA Block Parameters (Ziel-Ausgangsrate 352,8 / 384 kHz) --- */
#define DSPMAX_DEFAULT_FS_HZ        44100u
#define DSPMAX_OSR_1X               1u      /* Echtes 1x NOS (kein Oversampling) */
#define DSPMAX_OSR_2X               2u      /* 2x Oversampling (176,4 -> 352,8 / 192 -> 384 kHz) */
#define DSPMAX_OSR_4X               4u      /* 4x Oversampling (88,2 -> 352,8 / 96 -> 384 kHz) */
#define DSPMAX_OSR_8X               8u      /* 8x Oversampling (44,1 -> 352,8 / 48 -> 384 kHz) */
#define DSPMAX_OSR_16X              16u     /* 16x Oversampling (44,1 -> 705,6 / 48 -> 768 kHz, BB/AD1862) */
#define DSPMAX_OSR_MAX              DSPMAX_OSR_16X

/* Maximalwerte fuer statische Block-Puffer:
 *  16x OSR: 2 Input-Frames -> 32 OSR-Samples (48/40/36/32 Worte)
 *   8x OSR: 4 Input-Frames -> 32 OSR-Samples (48/40/36/32/28 Worte)
 *   4x OSR: 4 Input-Frames -> 16 OSR-Samples (24/20/18/16/14 Worte)
 *   2x OSR: 4 Input-Frames ->  8 OSR-Samples (12/10/ 9/ 8/ 7 Worte)
 *   1x OSR: 8 Input-Frames ->  8 OSR-Samples (12/10/ 9/ 8/ 7 Worte) */
#define DSPMAX_MAX_INPUT_FRAMES     16u
#define DSPMAX_MAX_OSR_SAMPLES      256u

/* --- Soft-VCXO PI Controller Limits --- */
#define DSPMAX_VCXO_MAX_PPM         1000.0f

/* Persistent IDs, never menu indices. Only 0 and 3 select FIR profiles.
 * Other IDs are reserved for migration and historical host tests. */
typedef enum {
    DSPMAX_FILTER_SHARP      = 0, /* Reference */
    DSPMAX_FILTER_SLOW       = 1, /* [2] Linear Phase Slow       (63 Taps, AK4191 / ES9039) */
    DSPMAX_FILTER_APODIZING  = 2, /* [3] Linear Phase Apodizing  (127 Taps, ES9039PRO) */
    DSPMAX_FILTER_MIN_SHARP  = 3, /* Audiophile */
    DSPMAX_FILTER_MIN_SLOW   = 4, /* [5] Short Delay Slow  (MP)  (48 Taps, AK4191 / ES9039) */
    DSPMAX_FILTER_LOW_DISP   = 5, /* [6] Low Dispersion Short D. (64 Taps, AK4191 / ES9039) */
    DSPMAX_FILTER_SUPER_SLOW = 6, /* [7] Super Slow Roll-off     (8 Taps / 7 aktiv, AK4191 Velvet) */
    DSPMAX_FILTER_NOS        = 7, /* [8] Non-Oversampling Bypass (0 Taps) */
    DSPMAX_FILTER_LEGACY     = 8  /* Legacy (SAA7030 / SAA7220 / SM5847 je nach DAC) */
} dspmax_filter_mode_t;

/* --- Alle 17 DAC-Ausgabeformate --- */
typedef enum {
    DSPMAX_DAC_I2S_16          = 0,  /* [1]  I2S 16-Bit Stereo (32 BCK/Frame) */
    DSPMAX_DAC_I2S_16_BAL      = 1,  /* [2]  I2S 16-Bit Dual-Mono Balanced (32 BCK/Frame) */
    DSPMAX_DAC_I2S_32          = 2,  /* [3]  I2S 32-Bit Stereo (64 BCK/Frame, 24b im 32b Slot) */
    DSPMAX_DAC_I2S_32_BAL      = 3,  /* [4]  I2S 32-Bit Dual-Mono Balanced (64 BCK/Frame) */
    DSPMAX_DAC_BURRBROWN_24    = 4,  /* [5]  24-Bit Right-Justified (PCM1704) */
    DSPMAX_DAC_BURRBROWN_24_BAL= 5,  /* [6]  24-Bit Right-Justified Balanced (4x PCM1704) */
    DSPMAX_DAC_BURRBROWN_20    = 6,  /* [7]  20-Bit Right-Justified (PCM1702 / PCM63) */
    DSPMAX_DAC_BURRBROWN_20_BAL= 7,  /* [8]  20-Bit Right-Justified Balanced (4x PCM1702/63) */
    DSPMAX_DAC_BURRBROWN_18    = 8,  /* [9]  18-Bit Right-Justified (AD1865 / PCM1701) */
    DSPMAX_DAC_BURRBROWN_18_BAL= 9,  /* [10] 18-Bit Right-Justified Balanced (4x AD1865) */
    DSPMAX_DAC_BURRBROWN_16    = 10, /* [11] 16-Bit Right-Justified (PCM56) */
    DSPMAX_DAC_BURRBROWN_16_BAL= 11, /* [12] 16-Bit Right-Justified Balanced (4x PCM56/58) */
    DSPMAX_DAC_TDA1541_SIM     = 12, /* [13] TDA1541/A 16-Bit Simultaneous (Offset Binary) */
    DSPMAX_DAC_TDA1541_SIM_BAL = 13, /* [14] TDA1541/A 16-Bit Dual-Mono Balanced (DATA & !DATA) */
    DSPMAX_DAC_TDA1541_STAG    = 14, /* [15] TDA1541/A 16-Bit Sony Staggered 8Fs I2S */
    DSPMAX_DAC_TDA1540         = 15, /* [16] TDA1540   14-Bit Simultaneous (Offset Binary) */
    DSPMAX_DAC_TDA1540_BAL     = 16  /* [17] TDA1540   14-Bit Dual-Mono Balanced (4x TDA1540) */
} dspmax_dac_mode_t;

/* Stable flash IDs. Zero keeps the legacy UART format and wiring. */
enum {
    DP_MANUAL, DP_PCM56, DP_PCM58, DP_PCM61, DP_PCM1702, DP_PCM1704,
    DP_AD1852, DP_AD1860, DP_AD1862, DP_AD1864, DP_AD1865,
    DP_TDA1387, DP_TDA1541, DP_TDA1541A, DP_TDA1540, DP_I2S16, DP_I2S24,
    DP_PCM63, DP_PCM1700, DP_AD1856, DP_AD1861, DP_TDA1543, DP_TDA1545A,
    DP_SAA7350,
    DP_COUNT
};

#define DSPMAX_DAC_MODE_COUNT       17u

/* --- Input Sources --- */
typedef enum {
    DSPMAX_INPUT_I2S_SLAVE = 0,
    DSPMAX_INPUT_SPDIF     = 1,
    DSPMAX_INPUT_SIGGEN    = 2  /* Interner 64-Bit-Signalgenerator (nach Eingangsstufe) */
} dspmax_input_source_t;

/* --- HDCD-Decoder-Modus (PMD100-Edition) --- */
typedef enum {
    DSPMAX_HDCD_OFF    = 0,  /* Bypass (kein LSB-Scanning, 100 % unveraendert) */
    DSPMAX_HDCD_AUTO   = 1,  /* Pegelangepasst: kein -6-dB-Sprung bei PE=0 / Vol <= -6 dB */
    DSPMAX_HDCD_PMD100 = 2   /* Klassisches PMD100-Verhalten (feste -6 dB bei HDCD) */
} dspmax_hdcd_mode_t;

/* --- Redbook De-Emphasis (50 us / 15 us, 64-Bit @ OSR-Rate) --- */
typedef enum {
    DSPMAX_DEEMPH_OFF  = 0,  /* Aus */
    DSPMAX_DEEMPH_ON   = 1,  /* Dauerhaft aktiv (z. B. I2S ohne Pre-Emphasis-Flag) */
    DSPMAX_DEEMPH_AUTO = 2   /* Automatisch ueber S/PDIF Channel-Status Bit 3 */
} dspmax_deemph_mode_t;

/* --- SSD1322 Hauptseiten-Anzeige rechts (VU-Meter vs. 256-Punkt-FFT Spektrum) --- */
typedef enum {
    DSPMAX_METER_VU       = 0,  /* L/R Echtzeit-Pegelmeter bis 0 dBFS */
    DSPMAX_METER_SPECTRUM = 1   /* 28-Band Echtzeit-Spektrumanalyzer (256-pt FFT) */
} dspmax_meter_mode_t;

/* --- Dither-Modus (Standard: High-Pass / Out-of-Band TPDF) --- */
#define DSPMAX_DITHER_OFF           0u      /* Kein Dither (reine Rundung) */
#define DSPMAX_DITHER_HP_TPDF       1u      /* High-Pass TPDF (Out-of-Band, Standard) */
#define DSPMAX_DITHER_TPDF          2u      /* Klassischer weisser TPDF */
#define DSPMAX_DITHER_COUNT         3u

/* --- Noise-Shaper-Ordnung (bei 1x NOS wird NS automatisch auf 0 umgangen) --- */
#define DSPMAX_SHAPER_OFF           0u      /* Kein Noise-Shaping (nur TPDF / Rundung) */
#define DSPMAX_SHAPER_1ST           1u      /* 1. Ordnung (YSF210B-Standard, 1 - z^-1) */
#define DSPMAX_SHAPER_2ND           2u      /* 2. Ordnung (gedaempft, fuer TDA1540/TDA1541) */
#define DSPMAX_SHAPER_3RD           3u      /* 3. Ordnung Chebyshev Optimal (14b: ~133 dB SNR @ 8x) */
#define DSPMAX_SHAPER_4TH           4u      /* 4. Ordnung Chebyshev Optimal (14b: ~148 dB SNR @ 8x) */
#define DSPMAX_SHAPER_5TH           5u      /* 5. Ordnung Full-In Extreme   (14b: ~163 dB SNR @ 8x) */

/* --- High-End Dual-DEM-Oszillator fuer TDA1540 (OSC1/2 Pins 8/9) & TDA1541/A (Pins 16/17) ---
 * Nur Ultraschall-Frequenzen (keine Hoerband-Teiler Fs/8..Fs/2):
 *   - 2x Fs ( 88.2 /  96 kHz): sanft fuer TDA1540 / Test-Option fuer TDA1541(A)
 *   - 4x Fs (176.4 / 192 kHz): klassischer TDA1540/TDA1541 Sweet Spot (Sync-4x)
 *   - 6x Fs (264.6 / 288 kHz): hoher TDA1541A Sweet Spot
 *   - 8x Fs (352.8 / 384 kHz): Sync-8x fuer TDA1541A (Hard-Cap <= 384 kHz) */
typedef enum {
    DSPMAX_DEM_OFF = 0,     /* Aus (beide Ausgaenge ruhig auf LOW) */
    DSPMAX_DEM_2X  = 1,     /* 2x Fs ( 88.2 /  96 kHz) */
    DSPMAX_DEM_4X  = 2,     /* 4x Fs (176.4 / 192 kHz, Sync-4x) */
    DSPMAX_DEM_6X  = 3,     /* 6x Fs (264.6 / 288 kHz) */
    DSPMAX_DEM_8X  = 4      /* 8x Fs (352.8 / 384 kHz, Sync-8x) */
} dspmax_dem_mode_t;

/* --- Wideband Spread-Spectrum DEM (glattes 1-Hz Dreieck, Hard-Cap <= 384 kHz) ---
 * Keine zufaelligen Block-Spruenge im Hoerband; loest diskrete DEM-Spurs
 * im Ultraschallbereich sub-audibel und stetig auf. */
typedef enum {
    DSPMAX_DEM_SPREAD_OFF  = 0, /* Starr phasensynchron zu DAC WDCK/LE */
    DSPMAX_DEM_SPREAD_3PCT = 1, /* Stetiger Dreieck-Spread (+/- 3%, 1 Hz) */
    DSPMAX_DEM_SPREAD_5PCT = 2  /* Stetiger Dreieck-Spread (+/- 5%, 1 Hz) */
} dspmax_dem_spread_t;

/* Passive GP20 input by default. Local OE is a board population choice. */
#ifndef DSPMAX_LOCAL_TCXO
#define DSPMAX_LOCAL_TCXO 0
#endif
/* --- Dual-TCXO Taktfamilien & Taktdomaenen-Kopplung --- */
typedef enum {
    DSPMAX_CLK_FAMILY_44K = 0,  /* 22,5792 MHz (44,1 / 88,2 / 176,4 kHz -> 352,8 kHz) */
    DSPMAX_CLK_FAMILY_48K = 1   /* 24,5760 MHz (48,0 / 96,0 / 192,0 kHz -> 384,0 kHz) */
} dspmax_clk_family_t;

typedef enum {
    DSPMAX_CLK_ASYNC_VCXO = 0,  /* Asynchrone Quelle: Soft-VCXO PI-Regelung auf 64-Frame-FIFO */
    DSPMAX_CLK_SYNC_SLAVE = 1   /* Legacy fixed divider, migrated to ASYNC */
} dspmax_clk_mode_t;

typedef enum {
    DSPMAX_CLK_SRC_AUTO     = 0, /* Auto: ext. Dual-TCXO falls vorhanden, sonst Int-PLL/VCXO */
    DSPMAX_CLK_SRC_INTERNAL = 1, /* Nur interne RP2350-PLL + Soft-VCXO (TCXO-OEs dauerhaft AUS) */
    DSPMAX_CLK_SRC_EXT_TCXO = 2, /* Externer Dual-TCXO bevorzugt (Warnung falls fehlend) */
    DSPMAX_CLK_SRC_EXT_MCLK = 3, /* Board-selected GP20 reference */
    DSPMAX_CLK_SRC_BCLK     = 4  /* GP11, 64 clocks per I2S frame */
} dspmax_clk_source_t;

typedef enum {
    DSPMAX_VCXO_BW_SLOW   = 0,  /* Langsam / minimaler Jitter (0,5x PI-Bandbreite) */
    DSPMAX_VCXO_BW_NORMAL = 1,  /* Ausgewogen (1,0x PI-Bandbreite, Standard) */
    DSPMAX_VCXO_BW_FAST   = 2   /* Schnell / hohes Tracking fuer starke Drift (2,0x) */
} dspmax_vcxo_bw_t;

/* --- Konfigurierbarer De-Jittering RX-FIFO Soll-Fuellstand (Frames) --- */
#define DSPMAX_FIFO_DEFAULT_FRAMES  64u     /* Ultra-Low (< 4 ms Gesamtlatenz @ 44,1 kHz) */

/* --- Volume Curves & Adaptive Potentiometer Low-Pass Filter --- */
typedef enum {
    DSPMAX_VOL_CURVE_PERC = 0,  /* Perceptual psychoacoustic C-inf curve */
    DSPMAX_VOL_CURVE_LOG  = 1,  /* Constant dB/step (linear in dB, -80..0 dB) */
    DSPMAX_VOL_CURVE_LIN  = 2   /* Linear amplitude gain (0..100%) */
} dspmax_vol_curve_t;

typedef enum {
    DSPMAX_POT_FLT_OFF   = 0,   /* Light smoothing (fastest, no settling guard) */
    DSPMAX_POT_FLT_MED   = 1,   /* Adaptive 2nd-order LPF (medium damping < 1%) */
    DSPMAX_POT_FLT_STEEP = 2    /* Adaptive 2nd-order steep LPF (< 1% jitter lock) */
} dspmax_pot_flt_t;

typedef struct {
    dspmax_input_source_t input_source;
    dspmax_filter_mode_t  filter_mode;
    dspmax_dac_mode_t     dac_mode;
    uint8_t               osr_factor;     /* 1, 2, 4, 8 oder 16 */
    uint8_t               output_bits;    /* 24, 20, 18, 16, oder 14 */
    uint8_t               dither_enabled; /* DSPMAX_DITHER_OFF / HP_TPDF (Default) / TPDF */
    uint8_t               shaper_order;   /* 0 = off, 1..5 = order, bypass at 1x */
    dspmax_hdcd_mode_t    hdcd_mode;      /* HDCD-Decoder (OFF / AUTO pegelangepasst / PMD100) */
    bool                  slew_limit;     /* false = OFF (FAST/12mA), true = LIM (SLOW 2/4mA) */
    dspmax_dem_mode_t     dem_mode;       /* Dual-DEM-Takt (OFF, 2x/4x/6x/8x Fs, <=384kHz) */
    dspmax_dem_spread_t   dem_spread;     /* Spread-DEM (Sync / +-3% Tri / +-5% Tri, <=384kHz) */
    dspmax_clk_source_t   clk_source;     /* INTERNAL / EXT_MCLK / BCLK, legacy AUTO and TCXO */
    dspmax_clk_mode_t     clk_mode;       /* ASYNC or legacy fixed divider */
    dspmax_vcxo_bw_t      vcxo_bw;        /* Soft-VCXO PI-Regelbandbreite (SLOW/NORMAL/FAST) */
    bool                  mclk_out_enabled; /* MCLK-Ausgang auf GPIO 13 ein/aus */
    uint8_t               dac_profile : 6; /* V4: former ARM padding byte */
    uint8_t               dac_bck : 2;
    uint16_t              fifo_target_frames; /* Requested manual RX target before latency cap */
    bool                  auto_fs;        /* Automatische Eingangsfamilien-/Samplerate-Erkennung */
    uint8_t               volume_step;    /* 0 (Mute) .. 100 (Max) */
    dspmax_vol_curve_t    vol_curve;      /* Volume taper curve (Perc / Log / Lin) */
    dspmax_pot_flt_t      vol_pot_filter; /* Adaptive pot LPF strength (Off / Med / Steep) */
    bool                  vol_pot_enabled;/* True = ADC2 pot + encoder, false = encoder only */
    uint8_t               vol_ramp_ms;    /* Gain smoother time constant (12 / 25 / 50 ms) */
    uint32_t              sample_rate_hz; /* 44100, 48000, 88200, 96000, 176400, oder 192000 */
    uint8_t               oled_brightness;    /* 10..100 % absolute OLED-Helligkeit */
    uint8_t               menu_hold_100ms;    /* Home -> Menue, in Zehntelsekunden */
    uint16_t              oled_dim_timeout_s; /* 0 = OFF, sonst Sekunden bis Auto-Dim */
    bool                  oled_burnin_prot;   /* true = 2D Pixel-Shift Orbiting aktiv */
    dspmax_meter_mode_t   oled_meter_mode;    /* VU-Meter vs. 256-pt FFT Spektrum */
    dspmax_deemph_mode_t  deemph_mode;        /* Redbook 50/15 us De-Emphasis (OFF/ON/AUTO) */
    bool                  invert_phase;       /* Absolute Phase 180 deg invertieren */
    int8_t                balance_half_db;    /* L/R Balance: -6..+6 (-3.0 .. +3.0 dB) */
    bool                  dc_blocker;         /* Schaltbarer 3 Hz DC-Blocker vor FIR */
    bool                  crossfeed;          /* Bauer/Meier Kopfhoerer-Crossfeed */
    uint8_t               latency_profile; /* 0 manual, 1..4 automatic */
} dspmax_runtime_config_t;

#define DSPMAX_MENU_HOLD_MIN_100MS      3u
#define DSPMAX_MENU_HOLD_DEFAULT_100MS 20u
#define DSPMAX_MENU_HOLD_MAX_100MS     50u

/* Sicherer Standard-Initializer gegen uninitialisierte / ungueltige Null-Felder */
#define DSPMAX_RUNTIME_CONFIG_DEFAULT {                  \
    .input_source       = DSPMAX_INPUT_I2S_SLAVE,        \
    .filter_mode        = DSPMAX_FILTER_SHARP,           \
    .dac_mode           = DSPMAX_DAC_BURRBROWN_24,       \
    .dac_profile        = DP_PCM1704,                    \
    .osr_factor         = DSPMAX_OSR_16X,                \
    .output_bits        = 24u,                           \
    .dither_enabled     = DSPMAX_DITHER_HP_TPDF,         \
    .shaper_order       = DSPMAX_SHAPER_1ST,             \
    .hdcd_mode          = DSPMAX_HDCD_AUTO,              \
    .slew_limit         = true,                          \
    .dem_mode           = DSPMAX_DEM_OFF,                \
    .dem_spread         = DSPMAX_DEM_SPREAD_OFF,         \
    .clk_source         = DSPMAX_CLK_SRC_EXT_MCLK,       \
    .clk_mode           = DSPMAX_CLK_ASYNC_VCXO,         \
    .vcxo_bw            = DSPMAX_VCXO_BW_NORMAL,         \
    .mclk_out_enabled   = true,                          \
    .fifo_target_frames = DSPMAX_FIFO_DEFAULT_FRAMES,    \
    .auto_fs            = true,                          \
    .volume_step        = DSPMAX_VOL_DEFAULT_STEP,       \
    .vol_curve          = DSPMAX_VOL_CURVE_PERC,         \
    .vol_pot_filter     = DSPMAX_POT_FLT_STEEP,          \
    .vol_pot_enabled    = false,                         \
    .vol_ramp_ms        = DSPMAX_VOL_RAMP_DEFAULT_MS,    \
    .sample_rate_hz     = DSPMAX_DEFAULT_FS_HZ,          \
    .oled_brightness    = 80u,                           \
    .menu_hold_100ms    = DSPMAX_MENU_HOLD_DEFAULT_100MS, \
    .oled_dim_timeout_s = 60u,                           \
    .oled_burnin_prot   = true,                          \
    .oled_meter_mode    = DSPMAX_METER_VU,               \
    .deemph_mode        = DSPMAX_DEEMPH_AUTO,            \
    .invert_phase       = false,                         \
    .balance_half_db    = 0,                             \
    .dc_blocker         = false,                         \
    .crossfeed          = false                          \
}

#endif /* DSPMAX_CONFIG_H */
