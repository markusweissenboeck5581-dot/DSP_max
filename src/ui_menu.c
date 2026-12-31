/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax - Vereinheitlichte Bedienmenue-Statemachine (OLED + Encoder + USART)
 *
 * Bedienung ueber Drehencoder + Pushbutton:
 *   - Home: Drehen = Lautstaerke, Kurzdruck = Seite, Langdruck = Menue
 *   - Menue: Druecken, Auswahl drehen, erneut druecken zum Uebernehmen
 *   - Langdruck: Entwurf verwerfen oder eine Ebene zurueck
 * Bedienung ueber USART:
 *   - Alle Direktbefehle ('filter ...', 'dac ...', 'gen ...', 'status', ...)
 *     und Ziffern-Navigation ('menu', '1'..'9', '0') jederzeit synchron aktiv.
 * ============================================================================ */

#include "ui_menu.h"
#include "ui_choice.h"
#include "dac_format.h"
#include "york_sync.h"
#include "filter_profiles.h"
#include <math.h>
#include <stdio.h>
#include <string.h>
#include "pico/time.h"
#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/structs/qmi.h"
#include "hardware/regs/addressmap.h"
#include "dspmax_config.h"
#include "audio_engine.h"
#include "event_log.h"
#include "config_store.h"
#include "perf_diag.h"

extern char __bss_end__[];

#define OLED_VISIBLE_ROWS   5u
#define OLED_ROW_START_Y    13u
#define OLED_ROW_PITCH_Y    10u

static oled_t        *g_oled           = NULL;
static rotary_encoder_t *g_enc            = NULL;
static volume_pot_t     *g_vol_pot        = NULL;
static uart_parser_t    *g_uart           = NULL;
static bool              g_ui_initialized = false;

static menu_state_t      g_state        = MENU_STATE_IDLE;
static uint8_t           g_cursor       = 0u;
static uint8_t           g_scroll       = 0u;
static uint8_t           g_home_page    = 0u;
static uint8_t           g_pinout_page  = 0u;
static uint8_t           g_credits_page = 0u;
static ui_choice_t       g_edit; /* title != NULL while previewing */
static uint8_t           g_main_row;
static bool              g_vol_dim_active   = false;
static uint8_t           g_vol_dim_prev_step = DSPMAX_VOL_DEFAULT_STEP;
static siggen_wave_t     g_siggen_last_wave  = SIGGEN_WAVE_SINE;
static bool              g_oled_dirty   = true;
static bool              g_diag_enabled = false;
static absolute_time_t   g_next_oled_refresh;
static absolute_time_t   g_next_uart_diag;

/* Display-Steuerung: Auto-Dim & 2D-Pixel-Shift-Orbiting (Burn-In-Schutz) */
static bool              g_oled_dimmed         = false;
static uint8_t           g_oled_eff_brightness = 80u;
static uint32_t          g_last_activity_ms    = 0u;
static uint32_t          g_next_orbit_ms       = 0u;
static uint8_t           g_orbit_step          = 0u;

static const int8_t k_orbit_dx[14] = { 0,  1,  2,  2,  1,  0, -1, -2, -2, -2, -1,  0,  1,  2 };
static const int8_t k_orbit_dy[14] = { 0,  0,  0,  1,  1,  1,  1,  1,  0, -1, -1, -1, -1, -1 };

static uint8_t ui_compute_eff_brightness(uint8_t abs_bri, bool dimmed) {
    if (abs_bri < 10u)  abs_bri = 10u;
    if (abs_bri > 100u) abs_bri = 100u;
    if (!dimmed) return abs_bri;
    uint8_t d = (uint8_t)(abs_bri / 4u);
    return (d < 10u) ? 10u : d;
}

static void ui_display_apply_brightness(void) {
    dspmax_runtime_config_t cfg;
    audio_engine_get_config(&cfg);
    const uint8_t eff = ui_compute_eff_brightness(cfg.oled_brightness, g_oled_dimmed);
    if (eff != g_oled_eff_brightness) {
        g_oled_eff_brightness = eff;
        g_oled_dirty = true;
    }
    if (g_oled && g_oled->present) {
        oled_set_brightness(g_oled, eff);
    }
}

static void ui_display_wake(void) {
    g_last_activity_ms = to_ms_since_boot(get_absolute_time());
    if (g_oled_dimmed) {
        g_oled_dimmed = false;
        ui_display_apply_brightness();
    }
}

static void ui_display_poll_power_and_burnin(void) {
    if (!g_oled || !g_oled->present) {
        return;
    }
    dspmax_runtime_config_t cfg;
    audio_engine_get_config(&cfg);
    const uint32_t now_ms = to_ms_since_boot(get_absolute_time());

    /* 1. Zeitbasierte Absenkung der absoluten Helligkeit (Auto-Dim) */
    if (cfg.oled_dim_timeout_s > 0u) {
        const uint32_t timeout_ms = (uint32_t)cfg.oled_dim_timeout_s * 1000u;
        if (!g_oled_dimmed && (now_ms - g_last_activity_ms) >= timeout_ms) {
            g_oled_dimmed = true;
            ui_display_apply_brightness();
        }
    } else if (g_oled_dimmed) {
        g_oled_dimmed = false;
        ui_display_apply_brightness();
    }

    /* 2. Burn-In-Schutz: langsamer 2D-Pixel-Shift-Orbit (+/-2 px X, +/-1 px Y, alle 45 s) */
    if (cfg.oled_burnin_prot) {
        if ((int32_t)(now_ms - g_next_orbit_ms) >= 0) {
            g_next_orbit_ms = now_ms + 45000u;
            g_orbit_step = (uint8_t)((g_orbit_step + 1u) % 14u);
            oled_set_pixel_shift(g_oled, k_orbit_dx[g_orbit_step], k_orbit_dy[g_orbit_step]);
            g_oled_dirty = true;
        }
    } else if (g_oled->shift_x != 0 || g_oled->shift_y != 0) {
        oled_set_pixel_shift(g_oled, 0, 0);
        g_orbit_step = 0u;
        g_oled_dirty = true;
    }
}

/* ============================================================================
 * Klartext-Namen (Kurz fuer 128px OLED, Lang fuer USART)
 * ============================================================================ */
static const char *spdif_label(spdif_status_t status) {
    switch (status) {
        case SPDIF_RATE: return "RATE";
        case SPDIF_NON_PCM: return "DATA";
        case SPDIF_INVALID: return "INVL";
        case SPDIF_PARITY: return "PAR";
        case SPDIF_SYNC: return "SYNC";
        case SPDIF_OVERFLOW: return "OVER";
        case SPDIF_UNAVAILABLE: return "FAIL";
        case SPDIF_READY: return "LOCK";
        default: return "WAIT";
    }
}

static const char *input_name(dspmax_input_source_t s) {
    if (s == DSPMAX_INPUT_SPDIF)  return "S/PDIF";
    if (s == DSPMAX_INPUT_SIGGEN) return "Signal Gen (int)";
    return "I2S-Slave";
}

static const char *filter_short(dspmax_filter_mode_t f) {
    const filter_profile_t *profile = filter_profile(f);
    return profile ? profile->label : "Unknown";
}

static void format_filter_name(dspmax_filter_mode_t f, dspmax_dac_mode_t d,
                               char *buf, size_t len) {
    if (f == DSPMAX_FILTER_LEGACY) {
        snprintf(buf, len, "Legacy %s", filter_legacy_chip_name(d));
    } else {
        snprintf(buf, len, "%s", filter_short(f));
    }
}

static bool dac_is_4pin_bal(dspmax_dac_mode_t d) {
    return (d == DSPMAX_DAC_BURRBROWN_24_BAL || d == DSPMAX_DAC_BURRBROWN_20_BAL ||
            d == DSPMAX_DAC_BURRBROWN_18_BAL || d == DSPMAX_DAC_BURRBROWN_16_BAL ||
            d == DSPMAX_DAC_TDA1541_SIM_BAL  || d == DSPMAX_DAC_TDA1540_BAL);
}

static const char *dac_short(dspmax_dac_mode_t d) {
    switch (d) {
        case DSPMAX_DAC_I2S_16:          return "I2S 16b (32f)";
        case DSPMAX_DAC_I2S_16_BAL:      return "I2S 16b BAL";
        case DSPMAX_DAC_I2S_32:          return "I2S 32b (64f)";
        case DSPMAX_DAC_I2S_32_BAL:      return "I2S 32b BAL";
        case DSPMAX_DAC_BURRBROWN_24:    return "BurrBrown 24b";
        case DSPMAX_DAC_BURRBROWN_24_BAL:return "BB 24b BAL";
        case DSPMAX_DAC_BURRBROWN_20:    return "BurrBrown 20b";
        case DSPMAX_DAC_BURRBROWN_20_BAL:return "BB 20b BAL";
        case DSPMAX_DAC_BURRBROWN_18:    return "BurrBrown 18b";
        case DSPMAX_DAC_BURRBROWN_18_BAL:return "BB 18b BAL";
        case DSPMAX_DAC_BURRBROWN_16:    return "BurrBrown 16b";
        case DSPMAX_DAC_BURRBROWN_16_BAL:return "BB 16b BAL";
        case DSPMAX_DAC_TDA1541_SIM:     return "TDA1541 SIM";
        case DSPMAX_DAC_TDA1541_SIM_BAL: return "TDA1541 BAL";
        case DSPMAX_DAC_TDA1541_STAG:    return "TDA1541 STAG";
        case DSPMAX_DAC_TDA1540:         return "TDA1540 SIM";
        case DSPMAX_DAC_TDA1540_BAL:     return "TDA1540 BAL";
        default:                         return "BurrBrown 24b";
    }
}

static const char *dither_short(uint8_t mode) {
    switch (mode) {
        case DSPMAX_DITHER_HP_TPDF: return "HP-TPDF";
        case DSPMAX_DITHER_TPDF:    return "TPDF";
        default:                    return "OFF";
    }
}

static const char *shaper_short(uint8_t order) {
    switch (order) {
        case DSPMAX_SHAPER_1ST: return "1st";
        case DSPMAX_SHAPER_2ND: return "2nd";
        case DSPMAX_SHAPER_3RD: return "3rd";
        case DSPMAX_SHAPER_4TH: return "4th";
        case DSPMAX_SHAPER_5TH: return "5th!";
        default:                return "OFF";
    }
}

static const char *deemph_short(dspmax_deemph_mode_t m) {
    if (m == DSPMAX_DEEMPH_ON)   return "ON";
    if (m == DSPMAX_DEEMPH_AUTO) return "Auto";
    return "OFF";
}

static const char *hdcd_short(dspmax_hdcd_mode_t m) {
    if (m == DSPMAX_HDCD_AUTO)   return "Auto (Lvl)";
    if (m == DSPMAX_HDCD_PMD100) return "PMD100 -6dB";
    return "OFF";
}

static const char *siggen_wave_short(siggen_wave_t w) {
    switch (w) {
        case SIGGEN_WAVE_SINE:    return "Sine";
        case SIGGEN_WAVE_SWEEP:   return "Log-Sweep";
        case SIGGEN_WAVE_WHITE:   return "White Noise";
        case SIGGEN_WAVE_IMPULSE: return "Dirac 50ms";
        case SIGGEN_WAVE_SQUARE:  return "Square";
        case SIGGEN_WAVE_IMD:     return "CCIF 19+20k";
        case SIGGEN_WAVE_JTEST:   return "J-Test";
        default:                  return "OFF";
    }
}

static const char *siggen_ch_short(siggen_channel_t ch) {
    switch (ch) {
        case SIGGEN_CH_LEFT:   return "L";
        case SIGGEN_CH_RIGHT:  return "R";
        case SIGGEN_CH_INVERT: return "L/-R";
        default:               return "L+R";
    }
}

static const char *dem_short(dspmax_dem_mode_t m) {
    switch (m) {
        case DSPMAX_DEM_2X: return "2x Fs";
        case DSPMAX_DEM_4X: return "4x Fs";
        case DSPMAX_DEM_6X: return "6x EXP";
        case DSPMAX_DEM_8X: return "8x Fs";
        default:            return "OFF";
    }
}

static const char *dem_spread_short(dspmax_dem_spread_t s) {
    if (s != DSPMAX_DEM_SPREAD_OFF) {
        dspmax_runtime_config_t cfg;
        audio_engine_get_config(&cfg);
        if (cfg.dem_mode == dem_max_mode(cfg.sample_rate_hz))
            return s == DSPMAX_DEM_SPREAD_3PCT ? "-6..0%" : "-10..0%";
    }
    if (s == DSPMAX_DEM_SPREAD_3PCT) return "+-3% Tri";
    if (s == DSPMAX_DEM_SPREAD_5PCT) return "+-5% Tri";
    return "Sync";
}

static const char *clk_src_short(dspmax_clk_source_t s) {
    if (s == DSPMAX_CLK_SRC_BCLK) return "BCLK Sync";
    if (s == DSPMAX_CLK_SRC_EXT_MCLK) return DSPMAX_LOCAL_TCXO ? "TCXO Sync" : "ext MCLK";
    if (s == DSPMAX_CLK_SRC_INTERNAL) return "INT PLL";
    if (s == DSPMAX_CLK_SRC_EXT_TCXO) return "EXT TCXO";
    return "AUTO";
}

static const char *vcxo_bw_short(dspmax_vcxo_bw_t b) {
    if (b == DSPMAX_VCXO_BW_SLOW) return "Slow";
    if (b == DSPMAX_VCXO_BW_FAST) return "Fast";
    return "Normal";
}

static const char *vol_curve_short(dspmax_vol_curve_t c) {
    if (c == DSPMAX_VOL_CURVE_LOG) return "Log";
    if (c == DSPMAX_VOL_CURVE_LIN) return "Lin";
    return "Perc";
}

static const char *pot_flt_short(dspmax_pot_flt_t f) {
    if (f == DSPMAX_POT_FLT_OFF) return "Off";
    if (f == DSPMAX_POT_FLT_MED) return "Med";
    return "Steep";
}

/* ============================================================================
 * Menu Structure Definition (item count & labels per menu state)
 * ============================================================================ */
static const char *menu_title(menu_state_t s) {
    switch (s) {
        case MENU_STATE_MAIN:          return "Menu";
        case MENU_STATE_INPUT:         return "Input";
        case MENU_STATE_VOLUME:        return "Volume";
        case MENU_STATE_FILTER:        return "Digital Filter";
        case MENU_STATE_DAC:           return "DAC Type";
        case MENU_STATE_AUDIO_OPTS:    return "DAC Options";
        case MENU_STATE_SAMPLERATE:    return "Sample Rate";
        case MENU_STATE_OSR:           return "Oversampling";
        case MENU_STATE_SIGGEN:        return "Signal Generator";
        case MENU_STATE_SIGGEN_PARAMS: return "SigGen Presets";
        case MENU_STATE_DEM:           return "DEM Clock";
        case MENU_STATE_SLEW:          return "PIO Slew-Rate";
        case MENU_STATE_CLOCKING:      return "Clocking";
        case MENU_STATE_DISPLAY:       return "Display";
        case MENU_STATE_PINOUT:        return "Pico2 Pinout";
        case MENU_STATE_EVENTS:        return "Event Log";
        case MENU_STATE_CREDITS:       return "Credits";
        default:                       return "Audio";
    }
}

static const char *profile_name(unsigned p) {
    static const char *const names[] = {"Manual","Ultra 4ms","Low 8ms","Ref 15ms","Max 20ms"};
    return names[p < 5 ? p : 0];
}

/* Alphabetische Anzeige-Reihenfolge fuer DAC Type (Flash-IDs in dac_format.h bleiben stabil!
 * DP_AD1852 wird durch "I2S 24/32 Generic" abgedeckt, inkl. AD1955 / PCM179x.) */
static const uint8_t k_dac_menu_order[] = {
    DP_AD1856, DP_AD1860, DP_AD1861, DP_AD1862, DP_AD1864, DP_AD1865,
    DP_I2S16,  DP_I2S24,  DP_MANUAL,
    DP_PCM1700, DP_PCM1702, DP_PCM1704, DP_PCM56, DP_PCM58, DP_PCM61, DP_PCM63,
    DP_SAA7350,
    DP_TDA1387, DP_TDA1540, DP_TDA1541, DP_TDA1541A, DP_TDA1543, DP_TDA1545A
};
#define DAC_MENU_COUNT (sizeof(k_dac_menu_order) / sizeof(k_dac_menu_order[0]))

static bool word_sync_menu(void) {
    dspmax_runtime_config_t cfg;
    audio_engine_get_config(&cfg);
    return word_sync_source(cfg.clk_source);
}

static const char *clock_warning(void) {
    dspmax_runtime_config_t cfg;
    audio_engine_get_config(&cfg);
    return cfg.clk_source == DSPMAX_CLK_SRC_BCLK ? "!BCLK" : "!MCLK";
}

// Keep UART numbering stable. In either synchronized mode only the source, FIFO,
// latency profile, measured clock and Back are relevant on the OLED.
static const uint8_t ext_mclk_main_rows[] = {0, 1, 2, 3, 4, 6, 7, 8, 9, 10, 11, 12, 13, 14};

static uint8_t menu_item_count(menu_state_t s) {
    switch (s) {
        case MENU_STATE_MAIN:          return 15u; /* 14 items + Close */
        case MENU_STATE_INPUT:         return 4u;  /* 3 sources + Back */
        case MENU_STATE_VOLUME:        return 8u;  /* 7 options + Back */
        case MENU_STATE_FILTER:        return FILTER_PROFILE_COUNT + 1u;
        case MENU_STATE_DAC:           return (uint8_t)DAC_MENU_COUNT + 1u; /* Visible DAC profiles + Back */
        case MENU_STATE_AUDIO_OPTS:    return 24u; /* Filter, OSR, 5 bits, 9 audio, 7 DAC/DEM + Back */
        case MENU_STATE_SAMPLERATE:    return 8u;  /* 6 rates + Auto-Fs + Back */
        case MENU_STATE_OSR:           return 6u;  /* 16x, 8x, 4x, 2x, 1x NOS + Back */
        case MENU_STATE_SIGGEN:        return 7u;  /* State, Wave, Freq, Level, Ch, Presets + Back */
        case MENU_STATE_SIGGEN_PARAMS: return 14u; /* 13 Presets + Back */
        case MENU_STATE_DEM:           return 7u;  /* OFF, 2x..8x, Spread-DEM + Back */
        case MENU_STATE_SLEW:          return 3u;  /* OFF, LIM + Back */
        case MENU_STATE_CLOCKING:      return 10u; /* 8 options + status line + Back */
        case MENU_STATE_DISPLAY:       return 5u;  /* Brightness, Auto-Dim, Burn-In, Menu hold + Back */
        default:                       return 0u;
    }
}

static const uint32_t k_sample_rates[6] = {
    44100u, 48000u, 88200u, 96000u, 176400u, 192000u
};
static const uint8_t k_osr_factors[5] = { 16u, 8u, 4u, 2u, 1u };

typedef struct {
    const char *label;
    uint8_t     kind; /* 0 = Freq, 1 = Level */
    float       fval;
} siggen_preset_t;

static const siggen_preset_t k_siggen_presets[13] = {
    { " Freq 20 Hz",      0u,    20.0f },
    { " Freq 100 Hz",     0u,   100.0f },
    { " Freq 440 Hz",     0u,   440.0f },
    { " Freq 997 Hz",     0u,   997.0f },
    { " Freq 1000 Hz",    0u,  1000.0f },
    { " Freq 10000 Hz",   0u, 10000.0f },
    { " Freq 19000 Hz",   0u, 19000.0f },
    { " Freq 20000 Hz",   0u, 20000.0f },
    { " Level 0 dBFS",    1u,     0.0f },
    { " Level -3 dBFS",   1u,    -3.0f },
    { " Level -20 dBFS",  1u,   -20.0f },
    { " Level -60 dBFS",  1u,   -60.0f },
    { " Level -90 dBFS",  1u,   -90.0f }
};

static const uint8_t k_word_bits[5] = { 24u, 20u, 18u, 16u, 14u };

// Keep UART numbering stable. On the OLED a multi-row field occupies one
// row in its parent; opening that row shows the individual choices.
static unsigned grouped_rows(menu_state_t s) {
    switch (s) {
        case MENU_STATE_SAMPLERATE: return 6;
        case MENU_STATE_DEM: return 5;
        default: return 1;
    }
}

static uint8_t osr_offset(void) {
    dspmax_runtime_config_t cfg;
    audio_engine_get_config(&cfg);
    uint8_t max = audio_engine_max_osr_for(cfg.dac_mode, cfg.sample_rate_hz);
    uint8_t first = 0;
    while (first < 4 && k_osr_factors[first] > max) ++first;
    return first;
}

enum {
    OPT_DAC_TYPE     = 14u,
    OPT_DAC_WIDTH    = 15u,
    OPT_DAC_BCK      = 16u,
    OPT_DAC_BALANCED = 17u,
    OPT_DAC_BITS     = 18u,
    OPT_DEM          = 19u,
    OPT_DEM_SPREAD   = 20u,
    OPT_FILTER       = 21u,
    OPT_OSR          = 22u,
    OPT_BACK         = 23u
};

static bool sync_dem_available(bool spread) {
    dspmax_runtime_config_t cfg;
    audio_engine_get_config(&cfg);
    return word_sync_menu() && gp20_dem_profile(cfg.dac_profile) &&
           (!spread || cfg.dem_mode != DSPMAX_DEM_OFF);
}

// OLED fields for DAC Options, dynamically tailored to the selected DAC Type.
static uint8_t audio_opts_rows(uint8_t rows[20]) {
    dspmax_runtime_config_t cfg;
    audio_engine_get_config(&cfg);
    const dac_format_t *f = dac_format_for(cfg.dac_mode);
    uint8_t n = 0u;
    if (cfg.osr_factor > 1u) rows[n++] = OPT_FILTER;
    const bool ext_mclk = word_sync_source(cfg.clk_source);
    rows[n++] = OPT_OSR;
    if (!cfg.dac_profile) {
        rows[n++] = OPT_DAC_TYPE;
        if (f->family == DAC_I2S || f->family == DAC_BB) rows[n++] = OPT_DAC_WIDTH;
    }
    if (!ext_mclk && dac_bck_selectable(cfg.dac_profile)) rows[n++] = OPT_DAC_BCK;
    if (word_sync_menu() && f->normal != f->balanced && dac_profile_matches(cfg.dac_profile, f->balanced)) rows[n++] = OPT_DAC_BALANCED;
    if (audio_engine_max_bits_for(cfg.dac_mode) > 14u) rows[n++] = OPT_DAC_BITS;
    if (sync_dem_available(false)) {
        rows[n++] = OPT_DEM;
        if (cfg.dem_mode != DSPMAX_DEM_OFF) rows[n++] = OPT_DEM_SPREAD;
    }
    for (uint8_t i = 5u; i <= 13u; ++i) {
        if (i == 6u && (cfg.osr_factor <= 1u || dac_no_shaper(cfg.dac_profile))) continue; /* SAA7350: no RP2350 shaper */
        rows[n++] = i;
    }
    rows[n++] = OPT_BACK;
    return n;
}

static dspmax_dac_mode_t dac_selection(dspmax_dac_mode_t mode, uint8_t field, unsigned value) {
    const dac_format_t *current = dac_format_for(mode);
    if (field == OPT_DAC_BALANCED) return value ? current->balanced : current->normal;
    for (unsigned i = 0; i < sizeof(dac_formats)/sizeof(dac_formats[0]); ++i) {
        const dac_format_t *f = &dac_formats[i];
        if ((field == OPT_DAC_TYPE && f->family == value) ||
            (field == OPT_DAC_WIDTH && f->family == current->family && f->width == value))
            return mode != current->normal ? f->balanced : f->normal;
    }
    return mode;
}

static bool contextual_menu(menu_state_t s) {
    return s == MENU_STATE_VOLUME || s == MENU_STATE_CLOCKING ||
           s == MENU_STATE_SIGGEN || s == MENU_STATE_SIGGEN_PARAMS;
}

// Map both the displayed list and its action IDs from one snapshot.
static uint8_t contextual_rows(menu_state_t s, uint8_t rows[14]) {
    dspmax_runtime_config_t cfg;
    audio_engine_get_config(&cfg);
    const bool ext = word_sync_source(cfg.clk_source);
    bool adjustable = false;
    if (s == MENU_STATE_SIGGEN || s == MENU_STATE_SIGGEN_PARAMS) {
        siggen_config_t sg;
        audio_engine_get_siggen_config(&sg);
        siggen_wave_t wave = cfg.input_source == DSPMAX_INPUT_SIGGEN && sg.wave != SIGGEN_WAVE_OFF
                           ? sg.wave : g_siggen_last_wave;
        adjustable = wave == SIGGEN_WAVE_SINE || wave == SIGGEN_WAVE_SQUARE;
    }
    uint8_t n = 0;
    for (uint8_t i = 0; i < menu_item_count(s); ++i) {
        if (s == MENU_STATE_VOLUME && i == 5 && !cfg.vol_pot_enabled) continue;
        if (s == MENU_STATE_CLOCKING) {
            if (i == 0 && !ext_mclk_supported(&cfg)) continue;
            if (i == 1 || i == 7) continue; // legacy fixed divider and TCXO probe
            if (i == 4 && !gp13_available(&cfg)) continue;
            if ((ext || cfg.input_source == DSPMAX_INPUT_SIGGEN) && (i == 2 || i == 5)) continue;
            if (i == 2 && cfg.clk_mode != DSPMAX_CLK_ASYNC_VCXO) continue;
            if (i == 3 && cfg.latency_profile != 0) continue;
        }
        if (!adjustable && s == MENU_STATE_SIGGEN && i == 2) continue;
        if (!adjustable && s == MENU_STATE_SIGGEN_PARAMS && i < 13 &&
            k_siggen_presets[i].kind == 0) continue;
        rows[n++] = i;
    }
    return n;
}

static uint8_t gui_count(menu_state_t s) {
    if (contextual_menu(s)) {
        uint8_t rows[14];
        return contextual_rows(s, rows);
    }
    if (s == MENU_STATE_MAIN && word_sync_menu()) return sizeof(ext_mclk_main_rows);
    if (s == MENU_STATE_AUDIO_OPTS) {
        uint8_t rows[20];
        return audio_opts_rows(rows);
    }
    if (s == MENU_STATE_DAC) return (uint8_t)DAC_MENU_COUNT + 1u;
    if (s == MENU_STATE_OSR) return menu_item_count(s) - osr_offset();
    return menu_item_count(s) - (grouped_rows(s) - 1);
}

static bool is_option_list(menu_state_t s) {
    return s == MENU_STATE_INPUT || s == MENU_STATE_FILTER || s == MENU_STATE_OSR ||
           s == MENU_STATE_SLEW || s == MENU_STATE_SIGGEN_PARAMS;
}

// Long press replaces the Back row on horizontal lists. UART keeps its IDs.
static uint8_t option_count(menu_state_t s) {
    return gui_count(s) - (is_option_list(s) ? 1u : 0u);
}

static uint8_t gui_item(menu_state_t s, uint8_t row) {
    if (contextual_menu(s)) {
        uint8_t rows[14];
        return row < contextual_rows(s, rows) ? rows[row] : menu_item_count(s) - 1u;
    }
    if (s == MENU_STATE_MAIN && word_sync_menu())
        return row < sizeof(ext_mclk_main_rows) ? ext_mclk_main_rows[row] : 14;
    if (s == MENU_STATE_AUDIO_OPTS) {
        uint8_t rows[20];
        return row < audio_opts_rows(rows) ? rows[row] : OPT_BACK;
    }
    if (s == MENU_STATE_DAC) return row < DAC_MENU_COUNT ? k_dac_menu_order[row] : DP_COUNT;
    if (s == MENU_STATE_OSR) return row + osr_offset();
    return row ? row + grouped_rows(s) - 1 : 0;
}

static ui_choice_t menu_parameter(menu_state_t s, uint8_t idx) {
    static const uint32_t bits[] = {14, 16, 18, 20, 24};
    static const uint32_t ramps[] = {12, 25, 50};
    static const uint32_t fifo[] = {64, 128, 256, 512, 768, 1024, 2048};
    static const uint32_t brightness[] = {10, 20, 40, 60, 80, 100};
    static const uint32_t dim[] = {0, 15, 30, 60, 120, 300};
    dspmax_runtime_config_t cfg;
    audio_engine_get_config(&cfg);
    if ((s == MENU_STATE_VOLUME && idx == 1) || (s == MENU_STATE_AUDIO_OPTS && idx == 13)) {
        audio_engine_status_t st;
        audio_engine_get_status(&st);
        return ui_range(UI_BOOL, "Mute", st.muted, 0, 1);
    }
    switch (s) {
    case MENU_STATE_VOLUME:
        switch (idx) {
        case 0: return ui_range(UI_VOLUME, "Volume", cfg.volume_step, 0, DSPMAX_VOL_STEPS_MAX);
        case 2: return ui_range(UI_BOOL, "Dim -20dB", g_vol_dim_active, 0, 1);
        case 3: return ui_range(UI_POT, "Source", cfg.vol_pot_enabled, 0, 1);
        case 4: return ui_range(UI_CURVE, "Curve", cfg.vol_curve, 0, 2);
        case 5: return ui_range(UI_POT_FILTER, "Pot Filt", cfg.vol_pot_filter, 0, 2);
        case 6: return ui_options(UI_RAMP, "Ramp", cfg.vol_ramp_ms, ramps, 3);
        }
        break;
    case MENU_STATE_AUDIO_OPTS: {
        static const uint32_t slots[] = {16, 32};
        static const uint32_t widths[] = {16, 18, 20, 24};
        const dac_format_t *f = dac_format_for(cfg.dac_mode);
        switch (idx) {
        case OPT_FILTER: {
            unsigned cur = 0u;
            for (unsigned i = 0u; i < FILTER_PROFILE_COUNT; ++i)
                if (filter_profiles[i].id == cfg.filter_mode) { cur = i; break; }
            return ui_range(UI_FILTER, "Filter", (float)cur, 0, FILTER_PROFILE_COUNT - 1u);
        }
        case OPT_OSR: {
            static const uint32_t k_osr_opts[5] = { 1u, 2u, 4u, 8u, 16u };
            const uint8_t max = audio_engine_max_osr_for(cfg.dac_mode, cfg.sample_rate_hz);
            unsigned n = 5u;
            while (n > 1u && k_osr_opts[n - 1u] > max) --n;
            return ui_options(UI_OSR, "OSR", cfg.osr_factor, k_osr_opts, n);
        }
        case OPT_DAC_TYPE: return ui_range(UI_DAC_TYPE, "Format", f->family, DAC_I2S, DAC_1540);
        case OPT_DAC_WIDTH:
            if (f->family == DAC_I2S) return ui_options(UI_DAC_WIDTH, "I2S slot", f->width, slots, 2);
            if (f->family == DAC_BB) return ui_options(UI_DAC_WIDTH, "DAC word", f->width, widths, 4);
            break;
        case OPT_DAC_BCK: return ui_range(UI_DAC_BCK, "BCK", cfg.dac_bck, BCK_AUTO, BCK_CONTINUOUS);
        case OPT_DAC_BALANCED:
            if (word_sync_menu() && f->normal != f->balanced && dac_profile_matches(cfg.dac_profile, f->balanced))
                return ui_range(UI_DAC_BAL, "Balanced", cfg.dac_mode != f->normal, 0, 1);
            break;
        case OPT_DAC_BITS: {
            unsigned n = 5;
            while (n > 1 && bits[n-1] > audio_engine_max_bits_for(cfg.dac_mode)) --n;
            return ui_options(UI_BITS, "DSP bits", cfg.output_bits, bits, n);
        }
        case OPT_DEM: return ui_range(UI_DEM, "DEM Clock", cfg.dem_mode, 0, dem_max_mode(cfg.sample_rate_hz));
        case OPT_DEM_SPREAD: return ui_range(UI_SPREAD, "DEM Mode", cfg.dem_spread, 0, DSPMAX_DEM_SPREAD_5PCT);
        case 5: return ui_range(UI_DITHER, "Dither", cfg.dither_enabled,
                                cfg.shaper_order >= DSPMAX_SHAPER_2ND ? DSPMAX_DITHER_HP_TPDF : DSPMAX_DITHER_OFF,
                                DSPMAX_DITHER_TPDF);
        case 6: return ui_range(UI_SHAPER, "Shaper", cfg.shaper_order, 0, DSPMAX_SHAPER_5TH);
        case 7: return ui_range(UI_HDCD, "HDCD", cfg.hdcd_mode, 0, 2);
        case 8: return ui_range(UI_DEEMPH, "De-Emph", cfg.deemph_mode, 0, 2);
        case 9: return ui_range(UI_PHASE, "Phase", cfg.invert_phase, 0, 1);
        case 10: return ui_range(UI_BALANCE, "L/R Trim", cfg.balance_half_db, -6, 6);
        case 11: return ui_range(UI_BOOL, "DC Block", cfg.dc_blocker, 0, 1);
        case 12: return ui_range(UI_BOOL, "Crossfeed", cfg.crossfeed, 0, 1);
        }
        break;
    }
    case MENU_STATE_SAMPLERATE:
        if (idx == 0) return ui_options(UI_RATE, "Rate", cfg.sample_rate_hz, k_sample_rates,
                                       cfg.input_source == DSPMAX_INPUT_SPDIF ? 2 : 6);
        if (idx == 6) return ui_range(UI_BOOL, "Auto-Fs", cfg.auto_fs, 0, 1);
        break;
    case MENU_STATE_DEM:
        if (idx == 0) return ui_range(UI_DEM, "DEM Clock", cfg.dem_mode, 0, dem_max_mode(cfg.sample_rate_hz));
        if (idx == 5) return ui_range(UI_SPREAD, "DEM Mode", cfg.dem_spread, 0, DSPMAX_DEM_SPREAD_5PCT);
        break;
    case MENU_STATE_SIGGEN: {
        siggen_config_t sg;
        audio_engine_get_siggen_config(&sg);
        bool on = cfg.input_source == DSPMAX_INPUT_SIGGEN && sg.wave != SIGGEN_WAVE_OFF;
        switch (idx) {
        case 0: return ui_range(UI_BOOL, "Generator", on, 0, 1);
        case 1: return ui_range(UI_WAVE, "Wave", on ? sg.wave : g_siggen_last_wave,
                                SIGGEN_WAVE_SINE, SIGGEN_WAVE_JTEST);
        case 2: return ui_range(UI_FREQ, "Frequency", sg.freq_hz, 10, cfg.sample_rate_hz*49/100);
        case 3: return ui_range(UI_DB, "Level", sg.level_dbfs, -120, 0);
        case 4: return ui_range(UI_CHANNEL, "Channel", sg.channel, 0, 3);
        }
        break;
    }
    case MENU_STATE_CLOCKING:
        switch (idx) {
        case 0: {
            static const uint32_t wired[] = {DSPMAX_CLK_SRC_INTERNAL, DSPMAX_CLK_SRC_EXT_MCLK,
                                             DSPMAX_CLK_SRC_BCLK};
            return ui_options(UI_CLOCK, "Source", cfg.clk_source, wired, ext_mclk_supported(&cfg) ? 3 : 1);
        }
        case 1: return ui_range(UI_SYNC, "Mode", cfg.clk_mode, 0, 1);
        case 2: return ui_range(UI_BW, "VCXO BW", cfg.vcxo_bw, 0, 2);
        case 3: return ui_options(UI_FIFO, "Manual FIFO", cfg.fifo_target_frames, fifo, 7);
        case 4: return ui_range(UI_BOOL, "MCLK GP13", cfg.mclk_out_enabled, 0, 1);
        case 5: return ui_range(UI_BOOL, "Auto-Fs", cfg.auto_fs, 0, 1);
        case 6: return ui_range(UI_PROFILE, "Latency", cfg.latency_profile, 0, 4);
        }
        break;
    case MENU_STATE_DISPLAY:
        switch (idx) {
        case 0: return ui_options(UI_BRIGHT, "Light", cfg.oled_brightness, brightness, 6);
        case 1: return ui_options(UI_DIM_TIME, "Auto-Dim", cfg.oled_dim_timeout_s, dim, 6);
        case 2: return ui_range(UI_BURN, "Burn-In", cfg.oled_burnin_prot, 0, 1);
        case 3: return ui_range(UI_MENU_HOLD, "Menu hold", cfg.menu_hold_100ms,
                                DSPMAX_MENU_HOLD_MIN_100MS, DSPMAX_MENU_HOLD_MAX_100MS);
        }
        break;
    default: break;
    }
    return (ui_choice_t){0};
}

static void format_choice(const ui_choice_t *c, float value, char *buf, size_t len) {
    int v = (int)value;
    const char *name = NULL;
    switch (c->kind) {
    case UI_DAC_PROFILE: name = dac_profiles[v].name; break;
    case UI_DAC_BCK: name = v == BCK_AUTO ? "Auto" : v == BCK_STOPPED ? "Stopped" : "Continuous"; break;
    case UI_DAC_TYPE: {
        static const char *const names[] = {"I2S", "BurrBrown", "TDA1541 SIM", "TDA1541 STAG", "TDA1540 14b"};
        name = names[v]; break;
    }
    case UI_DAC_BAL:
    case UI_BOOL: name = v ? "ON" : "OFF"; break;
    case UI_FILTER: {
        dspmax_runtime_config_t cfg;
        audio_engine_get_config(&cfg);
        format_filter_name(filter_profiles[v].id, cfg.dac_mode, buf, len);
        return;
    }
    case UI_OSR: {
        dspmax_runtime_config_t cfg;
        audio_engine_get_config(&cfg);
        snprintf(buf, len, "%dx%s", v, tda1541a_experimental(&cfg, v) ? " EXP" : v == 1 ? " NOS" : "");
        return;
    }
    case UI_DITHER: name = dither_short(v); break;
    case UI_POT: name = v ? "Pot + Encoder" : "Encoder"; break;
    case UI_CURVE: name = vol_curve_short(v); break;
    case UI_POT_FILTER: name = pot_flt_short(v); break;
    case UI_SHAPER: name = shaper_short(v); break;
    case UI_HDCD: name = hdcd_short(v); break;
    case UI_DEEMPH: name = deemph_short(v); break;
    case UI_PHASE: name = v ? "180 INV" : "0 deg"; break;
    case UI_WAVE: name = siggen_wave_short(v); break;
    case UI_CHANNEL: name = siggen_ch_short(v); break;
    case UI_CLOCK: name = clk_src_short(v); break;
    case UI_SYNC: name = v == DSPMAX_CLK_SYNC_SLAVE ? "Fixed (old)" : "ASYNC VCXO"; break;
    case UI_BW: name = vcxo_bw_short(v); break;
    case UI_BURN: name = v ? "Orbit" : "OFF"; break;
    case UI_SPREAD: name = dem_spread_short(v); break;
    case UI_DEM: name = dem_short(v); break;
    case UI_BRIGHT:
    case UI_VOLUME: snprintf(buf, len, "%d%%", v); return;
    case UI_DB: snprintf(buf, len, "%.1f dBFS", (double)value); return;
    case UI_FREQ: snprintf(buf, len, "%.1f Hz", (double)value); return;
    case UI_RATE: snprintf(buf, len, "%d Hz", v); return;
    case UI_PROFILE: name = profile_name(v); break;
    case UI_FIFO: snprintf(buf, len, "%d frames", v); return;
    case UI_DAC_WIDTH:
    case UI_BITS: snprintf(buf, len, "%d bit", v); return;
    case UI_RAMP: snprintf(buf, len, "%d ms", v); return;
    case UI_MENU_HOLD: snprintf(buf, len, "%d.%d s", v / 10, v % 10); return;
    case UI_DIM_TIME:
        if (v) { snprintf(buf, len, "%d s", v); return; }
        name = "OFF"; break;
    case UI_BALANCE:
        if (v) {
            snprintf(buf, len, "%c +%.1f dB", v < 0 ? 'L' : 'R', 0.5*(v < 0 ? -v : v));
            return;
        }
        name = "Center"; break;
    }
    snprintf(buf, len, "%s", name);
}

// Dedicated choice lists open on the saved value, including filters whose
// persistent IDs differ from their menu positions.
static uint8_t current_row(menu_state_t s) {
    dspmax_runtime_config_t cfg;
    audio_engine_get_config(&cfg);
    switch (s) {
    case MENU_STATE_INPUT: return cfg.input_source;
    case MENU_STATE_DAC:
        for (uint8_t r = 0u; r < DAC_MENU_COUNT; ++r)
            if (k_dac_menu_order[r] == cfg.dac_profile) return r;
        return 0u;
    case MENU_STATE_SLEW: return cfg.slew_limit;
    case MENU_STATE_FILTER:
        for (unsigned i = 0; i < FILTER_PROFILE_COUNT; ++i)
            if (filter_profiles[i].id == cfg.filter_mode) return i;
        break;
    case MENU_STATE_OSR: {
        uint8_t first = osr_offset();
        for (uint8_t i = first; i < 5; ++i)
            if (k_osr_factors[i] == cfg.osr_factor) return i - first;
        break;
    }
    default: break;
    }
    return 0;
}

/* Returns label + optional active '*' marker for item `idx` (0-based) */
static void menu_item_label(menu_state_t s, uint8_t idx, char *buf, size_t len) {
    dspmax_runtime_config_t cfg;
    audio_engine_status_t   st;
    siggen_config_t         sg;
    audio_engine_get_config(&cfg);
    audio_engine_get_status(&st);
    audio_engine_get_siggen_config(&sg);

    const uint8_t last = (s == MENU_STATE_DAC) ? (uint8_t)DP_COUNT
                                               : (uint8_t)(menu_item_count(s) - 1u);
    if (idx == last) {
        snprintf(buf, len, (s == MENU_STATE_MAIN) ? "< Close" : "< Back");
        return;
    }

    switch (s) {
        case MENU_STATE_MAIN: {
            static const char *const k_main[14] = {
                " Input", " Volume", " Signal Generator", " DAC Type",
                " DAC Options", " Sample Rate", " Clocking", " PIO Slew",
                " Display", " Save Config", " Events / Log", " Pinout P01-40",
                " Status", " Credits"
            };
            if (idx == 10u && event_log_has_alert()) {
                snprintf(buf, len, "!Events / Log");
            } else {
                snprintf(buf, len, "%s", k_main[idx]);
            }
            break;
        }
        case MENU_STATE_INPUT: {
            const bool act = ((idx == 0u && cfg.input_source == DSPMAX_INPUT_I2S_SLAVE) ||
                              (idx == 1u && cfg.input_source == DSPMAX_INPUT_SPDIF) ||
                              (idx == 2u && cfg.input_source == DSPMAX_INPUT_SIGGEN));
            static const char *const k_in[3] = { "I2S-Slave", "S/PDIF", "Signal Gen (int)" };
            snprintf(buf, len, "%c%s", act ? '*' : ' ', k_in[idx]);
            break;
        }
        case MENU_STATE_VOLUME: {
            switch (idx) {
                case 0u:
                    snprintf(buf, len, " Level: %3u%%", (unsigned)cfg.volume_step);
                    break;
                case 1u:
                    snprintf(buf, len, "%cMute: %s", st.muted ? '*' : ' ', st.muted ? "ON" : "OFF");
                    break;
                case 2u:
                    snprintf(buf, len, "%cDim (-20dB): %s",
                             g_vol_dim_active ? '*' : ' ', g_vol_dim_active ? "ON" : "OFF");
                    break;
                case 3u:
                    snprintf(buf, len, " Src: %s", cfg.vol_pot_enabled ? "Pot+Enc" : "Encoder");
                    break;
                case 4u:
                    snprintf(buf, len, " Curve: %s", vol_curve_short(cfg.vol_curve));
                    break;
                case 5u:
                    snprintf(buf, len, " Pot Flt: %s", pot_flt_short(cfg.vol_pot_filter));
                    break;
                default:
                    snprintf(buf, len, " Ramp: %u ms", (unsigned)cfg.vol_ramp_ms);
                    break;
            }
            break;
        }
        case MENU_STATE_FILTER: {
            const bool act = cfg.filter_mode == filter_profiles[idx].id;
            char fname[24];
            format_filter_name(filter_profiles[idx].id, cfg.dac_mode, fname, sizeof(fname));
            snprintf(buf, len, "%c%s", act ? '*' : ' ', fname);
            break;
        }
        case MENU_STATE_DAC: {
            const bool act = (cfg.dac_profile == idx);
            snprintf(buf, len, "%c%s", act ? '*' : ' ',
                     idx < DP_COUNT ? dac_profiles[idx].name : "Manual");
            break;
        }
        case MENU_STATE_AUDIO_OPTS: {
            if (idx < 5u) {
                const uint8_t b = k_word_bits[idx];
                snprintf(buf, len, "%cBits: %u Bit", (cfg.output_bits == b) ? '*' : ' ', (unsigned)b);
                break;
            }
            switch (idx) {
                case 5u: snprintf(buf, len, "%cDither: %s",   cfg.dither_enabled ? '*' : ' ', dither_short(cfg.dither_enabled)); break;
                case 6u: snprintf(buf, len, "%cShaper: %s",   (cfg.shaper_order > 0u) ? '*' : ' ', shaper_short(cfg.shaper_order)); break;
                case 7u: snprintf(buf, len, "%cHDCD: %s",     (cfg.hdcd_mode != DSPMAX_HDCD_OFF) ? '*' : ' ', hdcd_short(cfg.hdcd_mode)); break;
                case 8u: snprintf(buf, len, "%cDe-Emph: %s",  st.deemph_active ? '*' : ' ', deemph_short(cfg.deemph_mode)); break;
                case 9u: snprintf(buf, len, "%cPhase: %s",    cfg.invert_phase ? '*' : ' ', cfg.invert_phase ? "180 INV" : "0 deg"); break;
                case 10u:
                    if (cfg.balance_half_db == 0) {
                        snprintf(buf, len, " L/R Trim: Center");
                    } else if (cfg.balance_half_db > 0) {
                        unsigned d10 = (unsigned)cfg.balance_half_db * 5u;
                        snprintf(buf, len, "*L/R Trim: R +%u.%udB", d10 / 10u, d10 % 10u);
                    } else {
                        unsigned d10 = (unsigned)(-cfg.balance_half_db) * 5u;
                        snprintf(buf, len, "*L/R Trim: L +%u.%udB", d10 / 10u, d10 % 10u);
                    }
                    break;
                case 11u: snprintf(buf, len, "%cDC Block: %s", cfg.dc_blocker ? '*' : ' ', cfg.dc_blocker ? "ON (3Hz)" : "OFF"); break;
                case 12u: snprintf(buf, len, "%cCrossfeed: %s",cfg.crossfeed  ? '*' : ' ', cfg.crossfeed  ? "ON" : "OFF"); break;
                default:  snprintf(buf, len, "%cSoft-Mute: %s",st.muted       ? '*' : ' ', st.muted       ? "ON" : "OFF"); break;
            }
            break;
        }
        case MENU_STATE_SAMPLERATE: {
            if (idx < 6u) {
                snprintf(buf, len, "%c%lu Hz", (cfg.sample_rate_hz == k_sample_rates[idx]) ? '*' : ' ',
                         (unsigned long)k_sample_rates[idx]);
            } else {
                snprintf(buf, len, "%cAuto-Fs: %s", cfg.auto_fs ? '*' : ' ', cfg.auto_fs ? "ON" : "OFF");
            }
            break;
        }
        case MENU_STATE_OSR: {
            static const char *const k_lbl[5] = {
                "16x Oversamp.", "8x Oversamp.", "4x Oversamp.", "2x Oversamp.", "1x NOS"
            };
            const unsigned osr = k_osr_factors[idx];
            const char marker = cfg.osr_factor == osr ? '*' : ' ';
            if (tda1541a_experimental(&cfg, osr))
                snprintf(buf, len, "%c%ux EXP", marker, osr);
            else
                snprintf(buf, len, "%c%s", marker, k_lbl[idx]);
            break;
        }
        case MENU_STATE_SIGGEN: {
            const bool          sg_on      = (cfg.input_source == DSPMAX_INPUT_SIGGEN &&
                                              sg.wave != SIGGEN_WAVE_OFF);
            const siggen_wave_t shown_wave = sg_on ? sg.wave : g_siggen_last_wave;
            switch (idx) {
                case 0u:
                    snprintf(buf, len, "%cState: %s", sg_on ? '*' : ' ', sg_on ? "ON" : "OFF");
                    break;
                case 1u:
                    snprintf(buf, len, " Wave: %s", siggen_wave_short(shown_wave));
                    break;
                case 2u:
                    snprintf(buf, len, " Freq: %5.0f Hz", (double)sg.freq_hz);
                    break;
                case 3u:
                    snprintf(buf, len, " Level: %4.0f dB", (double)sg.level_dbfs);
                    break;
                case 4u:
                    snprintf(buf, len, " Channel: %s", siggen_ch_short(sg.channel));
                    break;
                default:
                    snprintf(buf, len, " > Presets (F/dB)");
                    break;
            }
            break;
        }
        case MENU_STATE_SIGGEN_PARAMS: {
            snprintf(buf, len, "%s", k_siggen_presets[idx].label);
            break;
        }
        case MENU_STATE_DEM: {
            if (idx < 5u) {
                const bool act = ((uint8_t)cfg.dem_mode == idx);
                snprintf(buf, len, "%c%s", act ? '*' : ' ', dem_short((dspmax_dem_mode_t)idx));
            } else {
                snprintf(buf, len, "%cDEM Mode: %s",
                         (cfg.dem_spread != DSPMAX_DEM_SPREAD_OFF) ? '*' : ' ',
                         dem_spread_short(cfg.dem_spread));
            }
            break;
        }
        case MENU_STATE_SLEW: {
            if (idx == 0u) {
                snprintf(buf, len, "%cOFF (FAST/12mA)", !cfg.slew_limit ? '*' : ' ');
            } else {
                snprintf(buf, len, "%cLIM (SLOW 2/4mA)", cfg.slew_limit ? '*' : ' ');
            }
            break;
        }
        case MENU_STATE_CLOCKING: {
            switch (idx) {
                case 0u:
                    snprintf(buf, len, " Source: %s", clk_src_short(cfg.clk_source));
                    break;
                case 1u:
                    snprintf(buf, len, " Mode: %s",
                             (cfg.clk_mode == DSPMAX_CLK_SYNC_SLAVE) ? "Fixed (old)" : "ASYNC VCXO");
                    break;
                case 2u:
                    snprintf(buf, len, " VCXO BW: %s", vcxo_bw_short(cfg.vcxo_bw));
                    break;
                case 3u:
                    snprintf(buf, len, " Manual FIFO: %u", (unsigned)cfg.fifo_target_frames);
                    break;
                case 4u:
                    snprintf(buf, len, " MCLK GP13: %s", cfg.mclk_out_enabled ? "ON" : "OFF");
                    break;
                case 5u:
                    snprintf(buf, len, " Auto-Fs: %s", cfg.auto_fs ? "ON" : "OFF");
                    break;
                case 6u:
                    snprintf(buf, len, " Latency: %s", profile_name(cfg.latency_profile));
                    break;
                case 7u:
                    snprintf(buf, len, " > TCXO Re-Scan");
                    break;
                default:
                    if (cfg.clk_source == DSPMAX_CLK_SRC_BCLK) {
                        snprintf(buf, len, " GP11 64xFs %s", st.word_sync_ready ? "OK" : "WAIT");
                    } else if (cfg.clk_source == DSPMAX_CLK_SRC_EXT_MCLK) {
                        snprintf(buf, len, " GP20 %lu kHz %s", (unsigned long)st.measured_tcxo_khz,
                                 st.word_sync_ready ? "OK" : "WAIT");
                    } else if (cfg.clk_source == DSPMAX_CLK_SRC_INTERNAL) {
                        snprintf(buf, len, " [IntPLL %+.0fppm]", (double)st.vcxo_trim_ppm);
                    } else if (st.ext_tcxo_detected) {
                        snprintf(buf, len, " [TCXO %.2fMHz]", (double)st.measured_tcxo_khz / 1000.0);
                    } else {
                        snprintf(buf, len, " [NoTCXO->PLL]");
                    }
                    break;
            }
            break;

        case MENU_STATE_DISPLAY:
            switch (idx) {
                case 0u:
                    snprintf(buf, len, " Brightness: %u%%", (unsigned)cfg.oled_brightness);
                    break;
                case 1u:
                    if (cfg.oled_dim_timeout_s == 0u) {
                        snprintf(buf, len, " Auto-Dim: OFF");
                    } else if (cfg.oled_dim_timeout_s >= 60u && (cfg.oled_dim_timeout_s % 60u) == 0u) {
                        snprintf(buf, len, " Auto-Dim: %um", (unsigned)(cfg.oled_dim_timeout_s / 60u));
                    } else {
                        snprintf(buf, len, " Auto-Dim: %us", (unsigned)cfg.oled_dim_timeout_s);
                    }
                    break;
                case 3u:
                    snprintf(buf, len, " Menu hold: %d.%d s",
                             cfg.menu_hold_100ms / 10, cfg.menu_hold_100ms % 10);
                    break;
                default:
                    snprintf(buf, len, " Burn-In: %s", cfg.oled_burnin_prot ? "Orbit" : "OFF");
                    break;
            }
            break;
        }
        default:
            buf[0] = '\0';
            break;
    }
}

/* ============================================================================
 * USART Status- & Menue-Ausgaben
 * ============================================================================ */
static void print_uart_status(void) {
    dspmax_runtime_config_t cfg;
    audio_engine_status_t   st;
    siggen_config_t         sg;
    audio_engine_get_config(&cfg);
    audio_engine_get_status(&st);
    audio_engine_get_siggen_config(&sg);

    const uint32_t out_fs = cfg.sample_rate_hz * (uint32_t)cfg.osr_factor;
    printf("\n=== DSPMax Status ===\n");
    printf("  Input     : %s | Lock: %s\n",
           input_name(cfg.input_source),
           (cfg.input_source == DSPMAX_INPUT_SIGGEN) ? "INTERNAL (0 ppm)" :
           (st.rx_locked ? "LOCKED" : "WAIT (Pre-Fill)"));
    if (cfg.input_source == DSPMAX_INPUT_SPDIF) {
        printf("  S/PDIF    : %s | PCM 44.1/48 kHz | errors %lu\n",
               spdif_label(st.spdif_status), (unsigned long)st.spdif_errors);
    }
    if (cfg.input_source == DSPMAX_INPUT_SIGGEN) {
        printf("  SigGen    : %s | %.1f Hz | %.1f dBFS | Ch: %s\n",
               siggen_wave_short(sg.wave),
               (double)sg.freq_hz,
               (double)sg.level_dbfs,
               siggen_ch_short(sg.channel));
    }
    char flt_name[24];
    format_filter_name(cfg.filter_mode, cfg.dac_mode, flt_name, sizeof(flt_name));
    printf("  Filter    : %s | OSR: %ux (%lu Hz)\n",
           cfg.osr_factor == DSPMAX_OSR_1X ? "NOS (1x)" : flt_name,
           (unsigned)cfg.osr_factor,
           (unsigned long)out_fs);
    printf("  DAC Type  : %s / %s (%u-bit)\n", dac_profiles[cfg.dac_profile].name,
           dac_short(cfg.dac_mode), (unsigned)cfg.output_bits);
    if (cfg.dac_mode == DSPMAX_DAC_I2S_16 || cfg.dac_mode == DSPMAX_DAC_I2S_16_BAL ||
        cfg.dac_mode == DSPMAX_DAC_I2S_32 || cfg.dac_mode == DSPMAX_DAC_I2S_32_BAL) {
        const uint32_t bck_mul = (cfg.dac_mode == DSPMAX_DAC_I2S_16 || cfg.dac_mode == DSPMAX_DAC_I2S_16_BAL) ? 32u : 64u;
        printf("  I2S Clock : %lu BCK/Frame -> BCK = %lu Hz\n",
               (unsigned long)bck_mul, (unsigned long)(out_fs * bck_mul));
        if (cfg.dac_profile == DP_AD1852)
            printf("  AD1852    : check external I2S mode, interpolation pins and synchronous MCLK\n");
    } else if (dac_common_burst(&cfg)) {
        const uint32_t sys = clock_get_hz(clk_sys);
        const unsigned div = dac_burst_period(&cfg, sys);
        if (tda1541a_experimental(&cfg, cfg.osr_factor))
            printf("  TDA1541A  : EXP - LE exceeds 200 kHz\n");
        printf("  DAC Clock : GP14 BCK x%u, %.3f MHz active, SYS /%u, %lu Hz word rate (%s)\n",
               (unsigned)dac_format_for(cfg.dac_mode)->width, sys / (div * 1e6), div,
               (unsigned long)out_fs, st.word_sync_ready ? "OK" : "WAIT");
    } else if (word_sync_source(cfg.clk_source) && ext_mclk_use_fast_pcm1704(&cfg)) {
        const uint32_t sys = clock_get_hz(clk_sys);
        const unsigned div = 2u * ext_mclk_half_cycles(sys, tcxo_family_for_fs(cfg.sample_rate_hz));
        printf("  DAC Clock : GP14 BCK x24, %.3f MHz active, SYS /%u, %lu Hz word rate (%s)\n",
               sys / (div * 1e6), div, (unsigned long)out_fs, st.word_sync_ready ? "OK" : "WAIT");
    } else if (dac_format_for(cfg.dac_mode)->family == DAC_BB) {
        unsigned word = dac_format_for(cfg.dac_mode)->width;
        unsigned cycles = dac_bb_cycles(word, cfg.dac_profile, cfg.dac_bck);
        printf("  DAC Clock : %u-bit frame, %s BCK, nominal active %lu Hz\n",
               word, cycles == word*2 ? "continuous" : "stopped",
               (unsigned long)out_fs * cycles / 2);
    }
    printf("  Dither    : %s | Shaper: %s%s | HDCD: %s%s | Soft-Mute: %s\n",
           dither_short(cfg.dither_enabled),
           shaper_short(cfg.shaper_order),
           (cfg.osr_factor <= DSPMAX_OSR_1X && cfg.shaper_order > 0u) ? " [1x-NOS Bypass]" : "",
           hdcd_short(cfg.hdcd_mode),
           st.hdcd_active ? (st.hdcd_pe_active ? " [LOCK+PE]" : " [LOCK]") : "",
           st.muted ? "ON" : "OFF");
    if (cfg.volume_step == 0u || st.muted) {
        printf("  Volume    : %u%% (-inf dB, %s) | Src: %s | Curve: %s | PotFlt: %s | Ramp: %ums\n",
               (unsigned)cfg.volume_step, st.muted ? "MUTE" : "MIN",
               cfg.vol_pot_enabled ? "Pot+Enc" : "Encoder",
               vol_curve_short(cfg.vol_curve),
               pot_flt_short(cfg.vol_pot_filter),
               (unsigned)cfg.vol_ramp_ms);
    } else {
        const bool iso_active = audio_engine_is_iso_headroom_active();
        const char *mode_txt  = iso_active
                                    ? "64-bit, ISO -4dB Headroom"
                                    : ((cfg.volume_step == DSPMAX_VOL_STEPS_MAX)
                                           ? "64-bit Bit-Perfect"
                                           : "64-bit Volume");
        printf("  Volume    : %u%% (%.1f dB, %s) | Src: %s | Curve: %s | PotFlt: %s | Ramp: %ums\n",
               (unsigned)cfg.volume_step,
               (double)audio_engine_get_volume_db(),
               mode_txt,
               cfg.vol_pot_enabled ? "Pot+Enc" : "Encoder",
               vol_curve_short(cfg.vol_curve),
               pot_flt_short(cfg.vol_pot_filter),
               (unsigned)cfg.vol_ramp_ms);
    }
    printf("  PIO Slew  : %s\n",
           cfg.slew_limit ? "LIM (SLOW, 2mA Data / 4mA Clock)" : "OFF (FAST, 12mA Max)");
    printf("  DEM Clock : %s (%.2f kHz, GPIO%u/%u, SLOW/2mA) | Spread-DEM: %s\n",
           dem_short(cfg.dem_mode),
           (double)(audio_engine_get_dem_hz() / 1000.0f),
           (unsigned)DSPMAX_DEM_OUT1_PIN,
           (unsigned)DSPMAX_DEM_OUT2_PIN,
           dem_spread_short(cfg.dem_spread));
    const uint32_t mclk_hz = tcxo_nominal_hz_for_family(st.clk_family) / 2u;
    printf("  SampleRate: %lu Hz (Auto-Fs: %s, Detected: %lu Hz) | Mode: %s\n",
           (unsigned long)cfg.sample_rate_hz,
           cfg.auto_fs ? "ON" : "OFF",
           (unsigned long)st.detected_fs_hz,
           word_sync_source(cfg.clk_source) ? clk_src_short(cfg.clk_source) :
           (cfg.clk_mode == DSPMAX_CLK_SYNC_SLAVE) ? "Fixed (old)" : "ASYNC (Soft-VCXO)");
    if (cfg.clk_source == DSPMAX_CLK_SRC_BCLK)
        printf("  GP11      : 64 BCLK/frame %s, GP13 and TCXOs OFF\n", st.word_sync_ready ? "qualified" : "WAIT");
    else if (cfg.clk_source == DSPMAX_CLK_SRC_EXT_MCLK)
        printf("  GP20      : %lu kHz %s, GP13 OFF, %s\n", (unsigned long)st.measured_tcxo_khz,
               st.word_sync_ready ? "qualified" : "WAIT", DSPMAX_LOCAL_TCXO ? "local TCXO" : "both TCXOs OFF");
    else if (gp13_available(&cfg) && cfg.mclk_out_enabled)
        printf("  GP13      : %lu Hz nominal via PIO0-SM1\n", (unsigned long)mclk_hz);
    else printf("  GP13      : OFF\n");
    printf("  Sync drift trips: %lu\n", (unsigned long)st.sync_drift_trips);
    printf("  Core 1 timeouts: %lu | Late DMA refills (RT-01): %lu\n",
           (unsigned long)st.core1_timeouts, (unsigned long)st.late_refills);
    printf("  %s RX target=%lu TX slots=%lu min-ready=%lu misses=%lu\n",
           profile_name(cfg.latency_profile), (unsigned long)st.rx_target, (unsigned long)st.tx_slots,
           (unsigned long)st.tx_low, (unsigned long)st.tx_misses);
    printf("  Lat / DMA : %.2f ms (est.) | FIFO %lu/%u Fr | UR=%lu OR=%lu | VCXO: %.2f ppm | OLED: %s\n\n",
           (double)st.latency_ms,
           (unsigned long)st.dma_rx_level,
           (unsigned)st.dma_rx_capacity,
           (unsigned long)st.dma_rx_underruns,
           (unsigned long)st.dma_rx_overruns,
           (double)st.vcxo_trim_ppm,
           (g_oled && g_oled->present) ? OLED_READY : "not detected");
}

static bool uart_dynamic_rows(menu_state_t s) {
    return s == MENU_STATE_DAC || contextual_menu(s) || s == MENU_STATE_AUDIO_OPTS ||
           (word_sync_menu() && s == MENU_STATE_MAIN);
}

static void print_uart_menu(menu_state_t s) {
    if (s == MENU_STATE_IDLE) {
        printf("[Menu closed - use 'menu', 'help' or rotary encoder]\n");
        return;
    }
    const bool dynamic = uart_dynamic_rows(s);
    const uint8_t count = dynamic ? gui_count(s) : menu_item_count(s);
    printf("\n=== %s ===\n", menu_title(s));
    for (uint8_t i = 0u; i < count; ++i) {
        char lbl[28];
        menu_item_label(s, dynamic ? gui_item(s, i) : i, lbl, sizeof(lbl));
        if (i == (uint8_t)(count - 1u)) {
            printf("  [0] %s\n> ", lbl);
        } else {
            printf("  [%u] %s\n", (unsigned)(i + 1u), lbl);
        }
    }
}

/* ============================================================================
 * OLED-Rendering (128x64 / 256x64: 3-seitiger Live-Status & scrollbare Menues)
 * ============================================================================ */
/* Formatiert die aktuelle Lautstaerke kompakt rechtsbuendig (7 Zeichen) fuer die Kopfzeile */
static void format_vol_header(char *buf, size_t len) {
    dspmax_runtime_config_t cfg;
    audio_engine_status_t   st;
    audio_engine_get_config(&cfg);
    audio_engine_get_status(&st);

    if (st.muted || cfg.volume_step == 0u) {
        snprintf(buf, len, "   MUTE");
        return;
    }
    float db = audio_engine_get_volume_db();
    if (db > -0.05f) {
        snprintf(buf, len, "  0.0dB");
        return;
    }
    if (db < -99.9f) db = -99.9f;
    if (db > 0.0f)   db = 0.0f;
    unsigned db10 = (unsigned)(-db * 10.0f + 0.5f);
    if (db10 > 999u) db10 = 999u;
    if (db10 >= 100u) {
        snprintf(buf, len, "-%u.%udB", (db10 / 10u) & 0x7Fu, db10 % 10u);
    } else {
        snprintf(buf, len, " -%u.%udB", (db10 / 10u) & 0xFu, db10 % 10u);
    }
}

static float read_cpu_temp_c(void) {
    static bool     s_temp_sensor_enabled = false;
    static bool     s_ema_initialized     = false;
    static float    s_temp_ema_c          = 0.0f;
    static uint32_t s_last_ms             = 0u;
    const uint32_t now_ms = to_ms_since_boot(get_absolute_time());
    if (s_ema_initialized && now_ms - s_last_ms < 500u) return s_temp_ema_c;

    const uint previous = adc_get_selected_input();
    if (!s_temp_sensor_enabled) {
        adc_set_temp_sensor_enabled(true);
        s_temp_sensor_enabled = true;
    }
    adc_select_input(ADC_TEMPERATURE_CHANNEL_NUM);
    (void)adc_read(); /* Einschwingen nach Kanalwechsel */
    uint32_t sum = 0u;
    for (unsigned i = 0u; i < 16u; ++i) {
        sum += adc_read();
    }
    adc_select_input(previous);
    (void)adc_read(); /* Settle the shared ADC before the next pot reading. */
    const float volts = (float)sum * (3.3f / (4096.0f * 16.0f));
    const float raw_c = 27.0f - (volts - 0.706f) / 0.001721f;

    /* 5-Sekunden-Glaettung (zeitadaptiver EMA mit tau = 5000 ms) */
    if (!s_ema_initialized) {
        s_temp_ema_c      = raw_c;
        s_ema_initialized = true;
    } else {
        const uint32_t dt_ms = now_ms - s_last_ms;
        float alpha = (float)dt_ms / 5000.0f;
        if (alpha < 0.005f) alpha = 0.005f;
        if (alpha > 1.0f)   alpha = 1.0f;
        s_temp_ema_c += alpha * (raw_c - s_temp_ema_c);
    }
    s_last_ms = now_ms;
    return s_temp_ema_c;
}

// Four display cells (the degree sign takes two UTF-8 bytes).
static void draw_header_temp(unsigned x, unsigned y, bool inverted) {
    const int c = (int)lroundf(read_cpu_temp_c());
    char text[6] = "00°C";
    if (c < 0) {
        text[0] = 'L'; text[1] = 'O';
    } else if (c > 99) {
        text[0] = 'H'; text[1] = 'I';
    } else {
        text[0] += c / 10;
        text[1] += c % 10;
    }
    oled_draw_str(g_oled, x, y, text, inverted);
}

#ifndef DSPMAX_SSD1322
static void compact_header(const char *title, bool show_volume) {
    char clipped[17];
    snprintf(clipped, sizeof(clipped), "%.*s", show_volume ? 9 : 16, title);
    oled_fill_rect(g_oled, 0u, 0u, OLED_WIDTH, 10u, true);
    oled_draw_str(g_oled, 2u, 1u, clipped, true);
    draw_header_temp(show_volume ? 58u : 102u, 1u, true);
    if (show_volume) {
        char volume[16];
        format_vol_header(volume, sizeof(volume));
        const bool wait = word_sync_menu() && !audio_engine_sync_ready();
        oled_draw_str(g_oled, 84u, 1u, wait ? clock_warning() : volume, true);
    }
}

static const char *compact_menu_title(menu_state_t state) {
    switch (state) {
        case MENU_STATE_FILTER:        return "Filter";
        case MENU_STATE_DAC:           return "DAC Type";
        case MENU_STATE_AUDIO_OPTS:    return "DAC Opts";
        case MENU_STATE_SAMPLERATE:    return "Rate";
        case MENU_STATE_OSR:           return "OSR";
        case MENU_STATE_SIGGEN:        return "Generator";
        case MENU_STATE_SIGGEN_PARAMS: return "Presets";
        case MENU_STATE_SLEW:          return "PIO Slew";
        default:                       return menu_title(state);
    }
}
#endif

#ifdef DSPMAX_SSD1322
#include "spectrum.h"
/* Helligkeits-skalierte Graustufen fuer hohen Kontrast zwischen abgedunkelten
 * Sekundaerelementen und aktiven Werten (15):
 *   - Bei hoher absoluter Helligkeit (80..100 %) tiefer abgedunkelt (4 vs. 15)
 *   - Bei niedriger Helligkeit / Auto-Dim leicht angehoben (6..7 vs. 15), damit lesbar */
static uint8_t wide_gray_label(void) {
    (void)g_oled_eff_brightness;
    return 2u; /* Maximum contrast vs active 15 (strictly > subtle=1) */
}

static uint8_t wide_gray_mid(void) {
    return 3u; /* Maximum contrast vs active 15 (strictly > label=2) */
}

static uint8_t wide_gray_subtle(void) {
    return 1u; /* Lowest non-zero 4-bit grayscale (1:15 contrast vs active) */
}

/* Two columns of 20 cells. Keep the 5x7 strokes at native panel resolution. */
static void wide_meter(unsigned x, unsigned y, unsigned segments, unsigned pct) {
    const uint8_t bg = 1u; /* Lowest non-zero 4-bit grayscale for maximum contrast */
    unsigned lit = (pct * segments + 50u) / 100u;
    for (unsigned i = 0; i < segments; ++i)
        for (unsigned dy = 0; dy < 5; ++dy)
            for (unsigned dx = 0; dx < 2; ++dx)
                oled_gray_pixel(g_oled, x + 3*i + dx, y + dy, i < lit ? 15u : bg);
}

static void wide_header(const char *title, const char *badge) {
    char volume[16];
    format_vol_header(volume, sizeof(volume));
    const uint8_t sub = wide_gray_subtle();
    oled_text(g_oled, 3, 2, title, 15, 0);
    const bool wait = word_sync_menu() && !audio_engine_sync_ready();
    oled_text(g_oled, 100, 2, wait ? clock_warning() : badge, wait ? 15 : wide_gray_mid(), 0);
    draw_header_temp(140, 2, false);
    if (event_log_has_alert()) oled_text(g_oled, 131, 2, "!", 15, 0);
    wide_meter(169, 3, 13, strstr(volume, "MUTE") ? 0 : audio_engine_get_volume_step());
    oled_text(g_oled, 212, 2, volume, 15, 0);
    for (unsigned x = 2; x < 254; ++x)
        oled_gray_pixel(g_oled, x, 11, x < 40 ? 15u : sub);
}

static void wide_field(unsigned column, unsigned row, const char *label, const char *value) {
    unsigned x = column ? 133 : 3;
    unsigned y = 15 + 10 * row;
    unsigned size = strlen(value);
    if (size > 20) size = 20;
    if (strlen(label) + size < 20)
        oled_text(g_oled, x, y, label, wide_gray_label(), 0);
    oled_text(g_oled, x + 6 * (20 - size), y, value, 15, 0);
}

static void wide_divider(unsigned x) {
    const uint8_t sub = wide_gray_subtle();
    for (unsigned y = 15; y < 62; ++y) oled_gray_pixel(g_oled, x, y, sub);
}

/* Echtzeit-Aussteuerungsanzeige (L/R, -60 .. 0 dBFS) links auf Seite 1/5 (IN) & 2/5 (OUT) */
#define VU_MIN_DB       (-60.0f)
#define VU_SEGMENTS     27u
#define VU_BAR_X        14u
#define VU_BAR_STEP     4u      /* 3 px Segment + 1 px Spalt -> 107 px Gesamtbreite (x=14..120) */
#define VU_HOLD_MS      700u

typedef struct {
    float    l_db;
    float    r_db;
    float    peak_l_db;
    float    peak_r_db;
    uint32_t hold_l_ms;
    uint32_t hold_r_ms;
    uint32_t last_ms;
} vu_state_t;

static vu_state_t g_vu_in  = { VU_MIN_DB, VU_MIN_DB, VU_MIN_DB, VU_MIN_DB, 0u, 0u, 0u };
static vu_state_t g_vu_out = { VU_MIN_DB, VU_MIN_DB, VU_MIN_DB, VU_MIN_DB, 0u, 0u, 0u };

static unsigned vu_db_to_seg(float db) {
    if (db <= VU_MIN_DB) return 0u;
    if (db >= 0.0f)      return VU_SEGMENTS;
    float norm = (db - VU_MIN_DB) / (-VU_MIN_DB);
    unsigned seg = (unsigned)(norm * (float)VU_SEGMENTS + 0.5f);
    return (seg > VU_SEGMENTS) ? VU_SEGMENTS : seg;
}

static void vu_update_ballistics(vu_state_t *vu, bool is_output) {
    float raw_l = VU_MIN_DB;
    float raw_r = VU_MIN_DB;
    if (is_output) {
        audio_engine_read_out_peaks_dbfs(&raw_l, &raw_r);
    } else {
        audio_engine_read_peaks_dbfs(&raw_l, &raw_r);
    }
    if (raw_l < VU_MIN_DB) raw_l = VU_MIN_DB;
    if (raw_r < VU_MIN_DB) raw_r = VU_MIN_DB;

    const uint32_t now_ms = to_ms_since_boot(get_absolute_time());
    uint32_t dt_ms = (vu->last_ms != 0u && now_ms >= vu->last_ms)
                         ? (now_ms - vu->last_ms) : 33u;
    if (dt_ms > 250u) dt_ms = 250u;
    vu->last_ms = now_ms;
    const float bar_decay  = 0.028f * (float)dt_ms; /* ~28 dB/s sanfter Abfall */
    const float peak_decay = 0.015f * (float)dt_ms; /* ~15 dB/s nach Hold */

    /* Linker Kanal */
    if (raw_l >= vu->l_db) {
        vu->l_db = raw_l;
    } else {
        vu->l_db -= bar_decay;
        if (vu->l_db < raw_l) vu->l_db = raw_l;
    }
    if (raw_l >= vu->peak_l_db) {
        vu->peak_l_db = raw_l;
        vu->hold_l_ms = now_ms + VU_HOLD_MS;
    } else if ((int32_t)(now_ms - vu->hold_l_ms) >= 0) {
        vu->peak_l_db -= peak_decay;
        if (vu->peak_l_db < vu->l_db) vu->peak_l_db = vu->l_db;
    }

    /* Rechter Kanal */
    if (raw_r >= vu->r_db) {
        vu->r_db = raw_r;
    } else {
        vu->r_db -= bar_decay;
        if (vu->r_db < raw_r) vu->r_db = raw_r;
    }
    if (raw_r >= vu->peak_r_db) {
        vu->peak_r_db = raw_r;
        vu->hold_r_ms = now_ms + VU_HOLD_MS;
    } else if ((int32_t)(now_ms - vu->hold_r_ms) >= 0) {
        vu->peak_r_db -= peak_decay;
        if (vu->peak_r_db < vu->r_db) vu->peak_r_db = vu->r_db;
    }
}

static void wide_vu_bar(unsigned y, const char *ch_lbl, float level_db, float peak_db) {
    const uint8_t bg_shade  = 1u;  /* Lowest non-zero 4-bit grayscale (maximum contrast) */
    const uint8_t low_shade = 15u; /* Active = highest brightness (15:1 contrast vs inactive) */
    oled_text(g_oled, 3, (uint8_t)(y + 1u), ch_lbl, 15, 0);
    const unsigned lit  = vu_db_to_seg(level_db);
    const unsigned peak = vu_db_to_seg(peak_db);

    for (unsigned i = 0u; i < VU_SEGMENTS; ++i) {
        uint8_t shade = (i < lit) ? low_shade : bg_shade;
        if (peak > 0u && i == (peak - 1u)) {
            shade = 15u; /* Peak-Hold-Segment */
        }
        const unsigned sx = VU_BAR_X + i * VU_BAR_STEP;
        for (unsigned dy = 0u; dy < 7u; ++dy) {
            for (unsigned dx = 0u; dx < 3u; ++dx) {
                oled_gray_pixel(g_oled, (uint16_t)(sx + dx), (uint8_t)(y + dy), shade);
            }
        }
    }
}

static void wide_vu_panel(bool is_output) {
    vu_state_t *vu = is_output ? &g_vu_out : &g_vu_in;
    vu_update_ballistics(vu, is_output);

    const uint8_t lbl = wide_gray_label();
    const uint8_t mid = wide_gray_mid();
    const bool clip = (vu->peak_l_db >= -0.1f) || (vu->peak_r_db >= -0.1f);
    oled_text(g_oled, 3, 15, is_output ? "DAC OUT" : "INPUT", lbl, 0);
    oled_text(g_oled, clip ? 98 : 86, 15, clip ? "CLIP" : "0 dBFS", clip ? 15u : mid, 0);

    /* Feine dB-Skalen-Ticks ueber den Balken: -48, -24, -12, -6, -3, 0 dBFS */
    static const float k_ticks[] = { -48.0f, -24.0f, -12.0f, -6.0f, -3.0f, 0.0f };
    for (unsigned t = 0u; t < (sizeof(k_ticks) / sizeof(k_ticks[0])); ++t) {
        unsigned seg = vu_db_to_seg(k_ticks[t]);
        unsigned tx  = (seg > 0u) ? (VU_BAR_X + (seg - 1u) * VU_BAR_STEP + 1u) : VU_BAR_X;
        uint8_t  sh  = (t == 5u) ? 15u : lbl;
        oled_gray_pixel(g_oled, (uint16_t)tx, 25, sh);
        oled_gray_pixel(g_oled, (uint16_t)tx, 26, sh);
    }

    wide_vu_bar(29, "L", vu->l_db, vu->peak_l_db);
    wide_vu_bar(40, "R", vu->r_db, vu->peak_r_db);

    /* Kompakte Skalenbeschriftung unter den Balken */
    oled_text(g_oled, 24,  54, "-48", lbl, 0);
    oled_text(g_oled, 66,  54, "-24", lbl, 0);
    oled_text(g_oled, 91,  54, "-12", mid, 0);
    oled_text(g_oled, 114, 54, "0", 15, 0);
}

/* 3x5-Pixel-Mikroschrift fuer ultrakompakte Skalen- & Kanalbeschriftung (4 px Pitch) */
static void wide_micro_char(unsigned x, unsigned y, char c, uint8_t fg) {
    static const uint8_t k_digits[10][5] = {
        { 7, 5, 5, 5, 7 }, /* 0 */
        { 2, 6, 2, 2, 7 }, /* 1 */
        { 7, 1, 7, 4, 7 }, /* 2 */
        { 7, 1, 3, 1, 7 }, /* 3 */
        { 5, 5, 7, 1, 1 }, /* 4 */
        { 7, 4, 7, 1, 7 }, /* 5 */
        { 7, 4, 7, 5, 7 }, /* 6 */
        { 7, 1, 1, 2, 2 }, /* 7 */
        { 7, 5, 7, 5, 7 }, /* 8 */
        { 7, 5, 7, 1, 7 }  /* 9 */
    };
    static const uint8_t k_dot[5] = { 0, 0, 0, 0, 2 };
    static const uint8_t k_h[5] = { 5, 5, 7, 5, 5 };
    static const uint8_t k_z[5] = { 0, 7, 1, 2, 7 };
    static const uint8_t k_k[5] = { 4, 5, 6, 5, 5 };
    static const uint8_t k_L[5] = { 4, 4, 4, 4, 7 };
    static const uint8_t k_R[5] = { 6, 5, 6, 5, 5 };
    const uint8_t *rows = NULL;
    if (c >= '0' && c <= '9') {
        rows = k_digits[c - '0'];
    } else if (c == '.') {
        rows = k_dot;
    } else if (c == 'H') {
        rows = k_h;
    } else if (c == 'z') {
        rows = k_z;
    } else if (c == 'k' || c == 'K') {
        rows = k_k;
    } else if (c == 'L') {
        rows = k_L;
    } else if (c == 'R') {
        rows = k_R;
    } else {
        return;
    }
    for (unsigned ry = 0u; ry < 5u; ++ry) {
        const uint8_t bits = rows[ry];
        for (unsigned rx = 0u; rx < 3u; ++rx) {
            if (bits & (4u >> rx)) {
                oled_gray_pixel(g_oled, (uint16_t)(x + rx), (uint8_t)(y + ry), fg);
            }
        }
    }
}

static void wide_micro_text(unsigned x, unsigned y, const char *s, uint8_t fg) {
    for (; *s; ++s, x += 4u) {
        wide_micro_char(x, y, *s, fg);
    }
}

/* Stereo, 112 pixels: one column per logarithmic band plus a gap. */

typedef struct {
    float    val_l[SPEC_BARS];
    float    pk_l[SPEC_BARS];
    uint32_t hold_l_ms[SPEC_BARS];
    float    val_r[SPEC_BARS];
    float    pk_r[SPEC_BARS];
    uint32_t hold_r_ms[SPEC_BARS];
    uint32_t last_ms;
} spec_state_t;

static spec_state_t g_spec;

static void wide_spectrum_draw_ch(unsigned base_y, unsigned max_h,
                                  float *val, float *pk, uint32_t *hold_ms,
                                  const float *band_norm,
                                  uint32_t now_ms, float decay, float pk_decay) {
    const uint8_t sub = wide_gray_subtle();
    const uint8_t trail = wide_gray_label();
    const uint8_t peak = wide_gray_mid();
    for (unsigned b = 0u; b < SPEC_BARS; ++b) {
        const float norm = band_norm[b];
        if (norm >= val[b]) {
            val[b] = norm;
        } else {
            val[b] -= decay;
            if (val[b] < norm) val[b] = norm;
        }
        if (norm >= pk[b]) {
            pk[b]      = norm;
            hold_ms[b] = now_ms + 600u;
        } else if ((int32_t)(now_ms - hold_ms[b]) >= 0) {
            pk[b] -= pk_decay;
            if (pk[b] < val[b]) pk[b] = val[b];
        }

        const unsigned live_h  = (unsigned)(norm   * (float)max_h + 0.5f);
        const unsigned trail_h = (unsigned)(val[b] * (float)max_h + 0.5f);
        const unsigned peak_h  = (unsigned)(pk[b]  * (float)max_h + 0.5f);
        const unsigned bx = 137u + b * 2u;
        for (unsigned dy = 0u; dy < max_h; ++dy) {
            const uint8_t py = (uint8_t)(base_y - dy);
            uint8_t sh = (dy == 0u) ? sub : 0u;
            // The panel applies master brightness and auto-dim to all levels.
            // Only the latest FFT can light a pixel at full intensity.
            if (dy < live_h) {
                sh = 15u;
            } else if (dy + 1u == peak_h) {
                sh = peak;
            } else if (dy < trail_h) {
                sh = trail;
            }
            if (sh > 0u) {
                oled_gray_pixel(g_oled, (uint16_t)bx, py, sh);
            }
        }
    }
}

static void wide_spectrum_panel(uint32_t fs_hz) {
    static float norm_l[SPEC_BARS], norm_r[SPEC_BARS];
    spectrum_read(norm_l, norm_r);
    spec_state_t *sp = &g_spec;
    const uint32_t now_ms = to_ms_since_boot(get_absolute_time());
    uint32_t       dt_ms  = (sp->last_ms != 0u && now_ms >= sp->last_ms)
                                ? (now_ms - sp->last_ms) : 33u;
    if (dt_ms > 250u) dt_ms = 250u;
    sp->last_ms = now_ms;
    const float decay    = 0.0014f * (float)dt_ms;
    const float pk_decay = 0.0007f * (float)dt_ms;

    const uint8_t lbl = wide_gray_label();
    const uint8_t mid = wide_gray_mid();

    /* Stereo-Spektrum: oben L (y=15..34), unten R (y=37..56), ohne Titelzeile */
    wide_micro_text(131u, 22u, "L", mid);
    wide_spectrum_draw_ch(34u, 20u, sp->val_l, sp->pk_l, sp->hold_l_ms,
                          norm_l, now_ms, decay, pk_decay);

    wide_micro_text(131u, 44u, "R", mid);
    wide_spectrum_draw_ch(56u, 20u, sp->val_r, sp->pk_r, sp->hold_r_ms,
                          norm_r, now_ms, decay, pk_decay);

    // Anchor the endpoints and omit intermediate labels that would overlap.
    char top[12];
    unsigned nyq = fs_hz / 2u;
    if (nyq % 100u)
        snprintf(top, sizeof(top), "%u.%02uk", nyq/1000u, (nyq%1000u)/10u);
    else if (nyq % 1000u)
        snprintf(top, sizeof(top), "%u.%uk", nyq/1000u, (nyq%1000u)/100u);
    else
        snprintf(top, sizeof(top), "%uk", nyq/1000u);
    unsigned end = 250u - 4u*(unsigned)strlen(top);
    wide_micro_text(137u, 58u, "20Hz", lbl);
    wide_micro_text(end, 58u, top, mid);
    static const struct { unsigned hz; const char *text; } ticks[] = {
        {200, "200"}, {1000, "1k"}, {10000, "10k"}, {100000, "100k"}
    };
    unsigned next = 155;
    for (unsigned i = 0; i < sizeof(ticks)/sizeof(ticks[0]); ++i) {
        unsigned w = 4u*(unsigned)strlen(ticks[i].text);
        unsigned x = 137u + 2u*spectrum_bar(fs_hz, ticks[i].hz) - w/2;
        if (x >= next && x+w+2 <= end) {
            wide_micro_text(x, 58u, ticks[i].text, lbl);
            next = x+w+2;
        }
    }
}

static void wide_status(const dspmax_runtime_config_t *cfg, const audio_engine_status_t *st,
                        const siggen_config_t *sg) {
    char title[24], value[40];
    const bool gen = cfg->input_source == DSPMAX_INPUT_SIGGEN;
    const char *names[] = {"INPUT", "OUTPUT", "PLAY", "CLOCK", "SYSTEM"};
    const uint8_t pg = (g_home_page < 5u) ? g_home_page : 0u;
    snprintf(title, sizeof(title), "%s  %u/5", names[pg], (unsigned)(pg + 1u));
    wide_header(title,
                gen ? "GEN" : cfg->input_source == DSPMAX_INPUT_SPDIF && !st->rx_locked
                    ? spdif_label(st->spdif_status) : (st->hdcd_active ? (st->hdcd_pe_active ? "HDCD+" : "HDCD")
                                       : (st->rx_locked ? "LOCK" : "WAIT")));
    const unsigned rate = cfg->sample_rate_hz;
    const unsigned out  = rate * cfg->osr_factor;
    spectrum_tap_t tap = SPEC_OFF;
    if (gen || st->rx_locked) {
        if (pg == 0) tap = SPEC_INPUT;
        if (pg == 1) tap = SPEC_OUTPUT;
    }
    if (spectrum_select(tap, pg == 1 ? out : rate, (rate << 2) | cfg->input_source))
        memset(&g_spec, 0, sizeof(g_spec));
    if (pg == 0u) {
        /* Seite 1/5: Input -> links L/R Input-VU, rechts Input Stereo-Spektrum (20 Hz..Fs/2) */
        wide_divider(127);
        wide_vu_panel(false);
        wide_spectrum_panel(rate);
    } else if (pg == 1u) {
        /* Seite 2/5: Output -> links L/R DAC-Output-VU, rechts DAC-Output Stereo-Spektrum (20 Hz..OSR*Fs/2) */
        wide_divider(127);
        wide_vu_panel(true);
        wide_spectrum_panel(out);
    } else if (pg == 2u) {
        /* Seite 3/5: Wiedergabe-, Filter-, DAC- & HiFi-Optionen */
        wide_divider(127);
        wide_field(0, 0, gen ? "GEN" : "INPUT",
                   gen ? siggen_wave_short(sg->wave) : input_name(cfg->input_source));
        snprintf(value, sizeof(value), "%u.%u kHz", rate / 1000u, rate / 100u % 10u);
        wide_field(0, 1, "RATE", value);
        if (cfg->osr_factor == DSPMAX_OSR_1X) {
            snprintf(value, sizeof(value), "1x NOS");
        } else {
            snprintf(value, sizeof(value), "%ux %u.%u kHz",
                     cfg->osr_factor, out / 1000u, out / 100u % 10u);
        }
        wide_field(0, 2, "OUT", value);
        if (cfg->osr_factor == DSPMAX_OSR_1X) {
            wide_field(0, 3, "FILTER", "Bypass");
        } else {
            format_filter_name(cfg->filter_mode, cfg->dac_mode, value, sizeof(value));
            wide_field(0, 3, "FILTER", value);
        }
        wide_field(0, 4, "DAC", cfg->dac_profile ? dac_profiles[cfg->dac_profile].name : dac_short(cfg->dac_mode));

        snprintf(value, sizeof(value), "%ub  NS %s", cfg->output_bits, shaper_short(cfg->shaper_order));
        wide_field(1, 0, "FORMAT", value);
        wide_field(1, 1, "HDCD", st->hdcd_active ? (st->hdcd_pe_active ? "LOCK +PE" : "LOCKED")
                                                 : hdcd_short(cfg->hdcd_mode));
        wide_field(1, 2, "DE-EMPH", st->deemph_active ? "ACTIVE" : deemph_short(cfg->deemph_mode));
        snprintf(value, sizeof(value), "%s %s", cfg->invert_phase ? "180" : "0deg",
                 cfg->dc_blocker ? "DC" : "");
        wide_field(1, 3, "PHASE", value);
        if (cfg->crossfeed) {
            wide_field(1, 4, "STAGE", "Crossfeed ON");
        } else if (cfg->balance_half_db != 0) {
            snprintf(value, sizeof(value), "%+.1f dB", (double)cfg->balance_half_db * 0.5);
            wide_field(1, 4, "BALANCE", value);
        } else {
            wide_field(1, 4, "BALANCE", "Center");
        }
    } else if (pg == 3u) {
        /* Seite 4/5: Taktung, DEM & RX-Puffer */
        wide_divider(127);
        const bool ext_mclk = word_sync_source(cfg->clk_source);
        wide_field(0, 0, "CLOCK", clk_src_short(cfg->clk_source));
        wide_field(0, 1, "MCLK", !gp13_available(cfg) || !cfg->mclk_out_enabled ? "OFF" :
                   st->clk_family == DSPMAX_CLK_FAMILY_44K ? "11.2896 MHz" : "12.288 MHz");
        snprintf(value, sizeof(value), "%+.1f ppm", (double)st->vcxo_trim_ppm);
        if (ext_mclk) wide_field(0, 2, cfg->clk_source == DSPMAX_CLK_SRC_BCLK ? "GP11" : "GP20", st->word_sync_ready ? "OK" : "WAIT");
        else wide_field(0, 2, cfg->clk_mode == DSPMAX_CLK_SYNC_SLAVE ? "SYNC" : "VCXO", value);
        snprintf(value, sizeof(value), "%s %s", dem_short(cfg->dem_mode),
                 cfg->dem_mode == DSPMAX_DEM_OFF ? "" : dem_spread_short(cfg->dem_spread));
        wide_field(0, 3, "DEM", value);
        wide_field(0, 4, "AUTO FS", cfg->auto_fs ? "ON" : "OFF");

        snprintf(value, sizeof(value), "%s / %s", dither_short(cfg->dither_enabled),
                   cfg->slew_limit ? "LIM" : "OFF");
        wide_field(1, 0, "DITH/SLW", value);
        snprintf(value, sizeof(value), "%lu/%u", (unsigned long)st->dma_rx_level,
                   (unsigned)st->rx_target);
        wide_field(1, 1, "RX FIFO", gen ? "--" : value);
        snprintf(value, sizeof(value), "%.2f ms", (double)st->latency_ms);
        wide_field(1, 2, "LATENCY", value);
        snprintf(value, sizeof(value), "%lu Hz", (unsigned long)st->detected_fs_hz);
        wide_field(1, 3, "DET FS", st->detected_fs_hz ? value : "--");
        if (gen) {
            snprintf(value, sizeof(value), "%.0fHz %.0fdB %s", (double)sg->freq_hz,
                     (double)sg->level_dbfs, siggen_ch_short(sg->channel));
            wide_field(1, 4, "SG", value);
        } else {
            snprintf(value, sizeof(value), "%lu / %lu",
                     (unsigned long)st->dma_rx_underruns, (unsigned long)st->dma_rx_overruns);
            wide_field(1, 4, "UR / OR", value);
        }
    } else {
        /* Seite 5/5: RP2350 System, CPU, Steuerung & Temperatur */
        wide_divider(127);
        const uint32_t sys = clock_get_hz(clk_sys);
        const uint32_t div = (qmi_hw->m[0].timing & QMI_M0_TIMING_CLKDIV_BITS) >> QMI_M0_TIMING_CLKDIV_LSB;
        const uint32_t up = to_ms_since_boot(get_absolute_time()) / 1000u;
        snprintf(value, sizeof(value), "%.1f MHz", sys / 1e6);
        wide_field(0, 0, "RP2350", value);
        wide_field(0, 1, "VREG SET", sys == DSPMAX_FB_SYS_CLOCK_HZ ? "1.20V" : DSPMAX_VREG_LABEL);
        snprintf(value, sizeof(value), "%.1f MHz /%u", div ? sys / 1e6 / div : 0.0, (unsigned)div);
        wide_field(0, 2, "FLASH", value);
        snprintf(value, sizeof(value), "%u / 520 KiB", (unsigned)(((uintptr_t)__bss_end__ - SRAM_BASE) / 1024));
        wide_field(0, 3, "STATIC", value);
        snprintf(value, sizeof(value), "%02u:%02u:%02u", (unsigned)(up/3600), (unsigned)(up/60%60), (unsigned)(up%60));
        wide_field(0, 4, "UPTIME", value);
        snprintf(value, sizeof(value), "%u%%", st->cpu_load_pct);
        wide_field(1, 0, "CPU", value);
        wide_meter(162, 16, 20, st->cpu_load_pct);
        wide_field(1, 1, "RELAY", st->relay_on ? "ACTIVE" : "MUTED");
        wide_field(1, 2, "CONTROL", cfg->vol_pot_enabled ? "Pot + Enc" : "Encoder");
        snprintf(value, sizeof(value), "%lu / %lu",
                 (unsigned long)st->core1_timeouts, (unsigned long)st->late_refills);
        wide_field(1, 3, "C1 / LATE", value);
        snprintf(value, sizeof(value), "%.1f C", (double)read_cpu_temp_c());
        wide_field(1, 4, "CPU TEMP", value);
    }
}

/* Persistent context beside the scrollable list. */
static void wide_sidebar(void) {
    dspmax_runtime_config_t cfg;
    audio_engine_status_t st;
    char value[24];
    audio_engine_get_config(&cfg);
    audio_engine_get_status(&st);
    const uint8_t lbl = wide_gray_label();
    wide_divider(146);
    oled_text(g_oled, 154, 15, cfg.input_source == DSPMAX_INPUT_SIGGEN ? "GENERATOR" :
              st.rx_locked ? "INPUT LOCKED" : "WAITING FOR IN", lbl, 0);
    snprintf(value, sizeof(value), "%u.%u kHz  %ux", (unsigned)(cfg.sample_rate_hz/1000),
             (unsigned)(cfg.sample_rate_hz/100%10), cfg.osr_factor);
    oled_draw_str(g_oled, 154, 25, value, false);
    oled_draw_str(g_oled, 154, 35, cfg.dac_profile ? dac_profiles[cfg.dac_profile].name : dac_short(cfg.dac_mode), false);
    oled_text(g_oled, 154, 45, cfg.vol_pot_enabled ? "POT + ENCODER" : "ENCODER", lbl, 0);
    snprintf(value, sizeof(value), "%u%%", st.cpu_load_pct);
    oled_text(g_oled, 154, 55, "CPU", lbl, 0);
    wide_meter(178, 56, 16, st.cpu_load_pct);
    oled_draw_str(g_oled, 229, 55, value, false);
}
#endif

static void oled_render_home(void) {
    dspmax_runtime_config_t cfg;
    audio_engine_status_t   st;
    siggen_config_t         sg;
    audio_engine_get_config(&cfg);
    audio_engine_get_status(&st);
    audio_engine_get_siggen_config(&sg);

#ifdef DSPMAX_SSD1322
    oled_clear(g_oled);
    wide_status(&cfg, &st, &sg);
#else
    char line[36];
    oled_clear(g_oled);

    const char *badge = (cfg.input_source == DSPMAX_INPUT_SIGGEN) ? "GEN " :
                        cfg.input_source == DSPMAX_INPUT_SPDIF && !st.rx_locked ? spdif_label(st.spdif_status) :
                        (st.hdcd_active ? "HDCD" : (st.rx_locked ? "LOCK" : "WAIT"));
    snprintf(line, sizeof(line), "%u/3 %s", (unsigned)(g_home_page + 1u), badge);
    compact_header(line, true);

    if (g_home_page == 0u) {
        if (cfg.input_source == DSPMAX_INPUT_SIGGEN) {
            snprintf(line, sizeof(line), "GEN: %-16s", siggen_wave_short(sg.wave));
        } else {
            snprintf(line, sizeof(line), "IN : %-16s", input_name(cfg.input_source));
        }
        oled_draw_str(g_oled, 0u, 12u, line, false);

        char flt_lbl[24];
        format_filter_name(cfg.filter_mode, cfg.dac_mode, flt_lbl, sizeof(flt_lbl));
        snprintf(line, sizeof(line), "FLT: %-16s", cfg.osr_factor == DSPMAX_OSR_1X ? "NOS (1x)" : flt_lbl);
        oled_draw_str(g_oled, 0u, 22u, line, false);

        snprintf(line, sizeof(line), "DAC: %-16s", cfg.dac_profile ? dac_profiles[cfg.dac_profile].name : dac_short(cfg.dac_mode));
        oled_draw_str(g_oled, 0u, 32u, line, false);

        snprintf(line, sizeof(line), "FS : %uk %ux %ub",
                 (unsigned)((cfg.sample_rate_hz / 1000u) & 0xFFu),
                 (unsigned)(cfg.osr_factor & 0x1Fu),
                 (unsigned)(cfg.output_bits & 0x3Fu));
        oled_draw_str(g_oled, 0u, 42u, line, false);

        snprintf(line, sizeof(line), "NS:%-3s D:%-2s SL:%s",
                 shaper_short(cfg.shaper_order),
                 (cfg.dither_enabled == DSPMAX_DITHER_HP_TPDF) ? "HP" : (cfg.dither_enabled ? "TP" : "OF"),
                 cfg.slew_limit ? "LIM" : "OFF");
        oled_draw_str(g_oled, 0u, 54u, line, false);
    } else if (g_home_page == 1u) {
        const char *tcxo_lbl = (st.clk_family == DSPMAX_CLK_FAMILY_44K) ? "22.58M" : "24.58M";
        if (word_sync_source(cfg.clk_source))
            snprintf(line, sizeof(line), "%s %s", clk_src_short(cfg.clk_source), st.word_sync_ready ? "OK" : "WAIT");
        else snprintf(line, sizeof(line), "TCXO:%s %s",
                 tcxo_lbl, st.ext_tcxo_detected ? "EXT" : "PLL");
        oled_draw_str(g_oled, 0u, 12u, line, false);

        snprintf(line, sizeof(line), "DMA:%lu/%u LAT:%.1fms",
                 (unsigned long)st.dma_rx_level,
                 (unsigned)st.dma_rx_capacity,
                 (double)st.latency_ms);
        oled_draw_str(g_oled, 0u, 22u, line, false);

        snprintf(line, sizeof(line), "%s:%+.0fppm CPU:%u%%",
                 (word_sync_source(cfg.clk_source) || cfg.clk_mode == DSPMAX_CLK_SYNC_SLAVE) ? "SYNC" : "VCXO",
                 (double)st.vcxo_trim_ppm,
                 (unsigned)st.cpu_load_pct);
        oled_draw_str(g_oled, 0u, 32u, line, false);

        snprintf(line, sizeof(line), "UR:%lu OR:%lu A:%s",
                 (unsigned long)st.dma_rx_underruns,
                 (unsigned long)st.dma_rx_overruns,
                 cfg.auto_fs ? "ON" : "OF");
        oled_draw_str(g_oled, 0u, 42u, line, false);

        if (cfg.input_source == DSPMAX_INPUT_SIGGEN) {
            snprintf(line, sizeof(line), "SG:%.0fHz %.0fdB %s",
                     (double)sg.freq_hz, (double)sg.level_dbfs, siggen_ch_short(sg.channel));
        } else if (cfg.dem_mode != DSPMAX_DEM_OFF) {
            snprintf(line, sizeof(line), "DEM:%.6s %.8s", dem_short(cfg.dem_mode), dem_spread_short(cfg.dem_spread));
        } else {
            snprintf(line, sizeof(line), "%s", cfg.clk_source == DSPMAX_CLK_SRC_BCLK ? "GP11 64 BCLK/frame" :
                     cfg.clk_source == DSPMAX_CLK_SRC_EXT_MCLK ? "GP20 MCLK 3V3" : "INT PLL");
        }
        oled_draw_str(g_oled, 0u, 54u, line, false);
    } else {
        /* Seite 3/3: RP2350 System-Info (Takt, VREG, Flash, SRAM, CPU, Relais, Uptime) */
        const uint32_t sys_hz    = clock_get_hz(clk_sys);
        const uint32_t qmi_div   = (qmi_hw->m[0].timing & QMI_M0_TIMING_CLKDIV_BITS)
                                   >> QMI_M0_TIMING_CLKDIV_LSB;
        const double   flash_mhz = (qmi_div > 0u) ? ((double)sys_hz / (double)qmi_div / 1e6) : 0.0;
        const uint32_t ram_kb    = (uint32_t)(((uintptr_t)__bss_end__ - (uintptr_t)SRAM_BASE) / 1024u);
        const uint32_t up_s      = to_ms_since_boot(get_absolute_time()) / 1000u;

        snprintf(line, sizeof(line), "SYS: %.1fMHz %s",
                 (double)sys_hz / 1e6,
                 sys_hz == DSPMAX_FB_SYS_CLOCK_HZ ? "1.20V" : DSPMAX_VREG_LABEL);
        oled_draw_str(g_oled, 0u, 12u, line, false);

        snprintf(line, sizeof(line), "FLS: %.1fMHz (/%lu)",
                 flash_mhz, (unsigned long)qmi_div);
        oled_draw_str(g_oled, 0u, 22u, line, false);

        snprintf(line, sizeof(line), "RAM: %lu / 520 KB", (unsigned long)ram_kb);
        oled_draw_str(g_oled, 0u, 32u, line, false);

        snprintf(line, sizeof(line), "CPU: %u%%  REL:%s",
                 (unsigned)st.cpu_load_pct, st.relay_on ? "ON" : "OFF");
        oled_draw_str(g_oled, 0u, 42u, line, false);

        snprintf(line, sizeof(line), "UP : %02lu:%02lu:%02lu",
                 (unsigned long)((up_s / 3600u) % 100u),
                 (unsigned long)((up_s / 60u) % 60u),
                 (unsigned long)(up_s % 60u));
        oled_draw_str(g_oled, 0u, 54u, line, false);
    }

#endif
    oled_flush(g_oled);
}

enum { MENU_ROW_WIDTH = OLED_WIDTH == 256 ? 143 : OLED_WIDTH };

// Format only the option text, without UART markers or status snapshots.
static void list_value(uint8_t row, char *out, size_t len) {
    uint8_t idx = gui_item(g_state, row);
    switch (g_state) {
    case MENU_STATE_INPUT: snprintf(out, len, "%s", input_name(idx)); break;
    case MENU_STATE_OSR: {
        const ui_choice_t osr = menu_parameter(MENU_STATE_AUDIO_OPTS, OPT_OSR);
        format_choice(&osr, k_osr_factors[idx], out, len);
        break;
    }
    case MENU_STATE_FILTER: {
        dspmax_runtime_config_t cfg;
        audio_engine_get_config(&cfg);
        format_filter_name(filter_profiles[idx].id, cfg.dac_mode, out, len);
        break;
    }
    case MENU_STATE_SLEW: snprintf(out, len, "%s", idx ? "SLOW 2/4mA" : "FAST 12mA"); break;
    case MENU_STATE_SIGGEN_PARAMS:
        snprintf(out, len, "%.0f %s", (double)k_siggen_presets[idx].fval,
                 k_siggen_presets[idx].kind ? "dBFS" : "Hz");
        break;
    default: out[0] = 0; break;
    }
}

// Draw only inside the selected nine-pixel row. A long option takes
// priority over neighbouring previews, including on the 128-pixel panel.
static void oled_render_choice(uint8_t y) {
    char left[18] = "", value[18], right[18] = "";
    if (g_edit.title) {
        float prev = ui_next(&g_edit, g_edit.value, -1);
        float next = ui_next(&g_edit, g_edit.value, 1);
        format_choice(&g_edit, g_edit.value, value, sizeof(value));
        if (prev != g_edit.value && prev != next)
            format_choice(&g_edit, prev, left, sizeof(left));
        if (next != g_edit.value)
            format_choice(&g_edit, next, right, sizeof(right));
        if (prev == next && next != g_edit.value && next < g_edit.value) {
            strcpy(left, right);
            right[0] = 0;
        }
    } else {
        unsigned n = option_count(g_state);
        list_value(g_cursor, value, sizeof(value));
        if (n > 2 || g_cursor > 0) list_value((g_cursor+n-1)%n, left, sizeof(left));
        if (n > 2 || g_cursor+1u < n) list_value((g_cursor+1)%n, right, sizeof(right));
    }
    const unsigned w = 6u * strlen(value);
    const unsigned x = (MENU_ROW_WIDTH - w) / 2u;
    oled_fill_rect(g_oled, x-3, y-1, w+6, 9, true);
    oled_draw_str(g_oled, x, y, value, true);
    const unsigned lw = 6u * strlen(left), rw = 6u * strlen(right);
    if (lw) {
        oled_draw_str(g_oled, x-11, y, "<", false);
        if (lw+15 <= x) oled_text(g_oled, x-13-lw, y, left, 2, 0);
    }
    if (rw) {
        oled_draw_str(g_oled, x+w+5, y, ">", false);
        if (rw+15 <= x) oled_text(g_oled, x+w+13, y, right, 2, 0);
    }
}

static void oled_render_menu(void) {
    // Dedicated option lists keep their own cursor for the encoder and
    // UART, but appear in the row that opened them on the OLED.
    const bool list = is_option_list(g_state);
    const bool presets = g_state == MENU_STATE_SIGGEN_PARAMS;
    const menu_state_t page = !list ? g_state : (presets ? MENU_STATE_SIGGEN : MENU_STATE_MAIN);
    const uint8_t cursor = !list ? g_cursor : (presets ? gui_count(MENU_STATE_SIGGEN) - 2u : g_main_row);
    const uint8_t count = gui_count(page);
    /* Scroll-Fenster nachfuehren, damit cursor immer sichtbar bleibt */
    if (cursor < g_scroll) {
        g_scroll = cursor;
    } else if (cursor >= (uint8_t)(g_scroll + OLED_VISIBLE_ROWS)) {
        g_scroll = (uint8_t)(cursor - OLED_VISIBLE_ROWS + 1u);
    }

    oled_clear(g_oled);

#ifdef DSPMAX_SSD1322
    char badge[12];
    snprintf(badge, sizeof(badge), "%u/%u", cursor + 1u, (unsigned)count);
    wide_header(menu_title(page), badge);
    wide_sidebar();
#else
    compact_header(compact_menu_title(page), true);
#endif
    /* Bis zu 5 sichtbare Menuezeilen rendern */
    for (uint8_t row = 0u; row < OLED_VISIBLE_ROWS; ++row) {
        const uint8_t idx = (uint8_t)(g_scroll + row);
        if (idx >= count) {
            break;
        }
        const uint8_t y   = (uint8_t)(OLED_ROW_START_Y + (row * OLED_ROW_PITCH_Y));
        const bool    sel = (idx == cursor);

        if (sel && (g_edit.title || list)) {
            oled_render_choice(y);
            continue;
        }
        char lbl[32]; /* Include the marker before clipping to the panel width. */
        const uint8_t item = gui_item(page, idx);
        if ((idx == 0 && grouped_rows(page) > 1) ||
            (page == MENU_STATE_AUDIO_OPTS && item >= OPT_DAC_TYPE && item < OPT_BACK)) {
            ui_choice_t param = menu_parameter(page, item);
            char value[20];
            format_choice(&param, param.value, value, sizeof(value));
            if (param.kind == UI_DAC_TYPE)
                snprintf(lbl, sizeof(lbl), " Fmt: %.13s", value);
            else
                snprintf(lbl, sizeof(lbl), " %.9s: %.10s", param.title, value);
        } else {
            menu_item_label(page, item, lbl, sizeof(lbl));
        }
        if (sel) {
            oled_fill_rect(g_oled, 0u, (uint8_t)(y - 1u), MENU_ROW_WIDTH, 9u, true);
        }
        lbl[(MENU_ROW_WIDTH-2)/6] = 0;
        oled_draw_str(g_oled, 2u, y, lbl, sel);
    }

    oled_flush(g_oled);
}

static void print_uart_pinout(void) {
    dspmax_runtime_config_t cfg;
    audio_engine_status_t   st;
    audio_engine_get_config(&cfg);
    audio_engine_get_status(&st);
    const bool bal_4pin   = dac_is_4pin_bal(cfg.dac_mode);
    const bool dem_active = (cfg.dem_mode != DSPMAX_DEM_OFF);
    const bool is_44k     = (tcxo_family_for_fs(cfg.sample_rate_hz) == DSPMAX_CLK_FAMILY_44K);
    const float mclk_mhz  = is_44k ? 11.2896f : 12.2880f;

    const char *left_fn  = "DOL (Left Data)";
    const char *right_fn  = "DOR (Right Data)";
    const char *gp14_fn = "BCKO (Bit Clock)";
    const char *gp15_fn = "WCKO / LE";

    if (cfg.dac_mode == DSPMAX_DAC_I2S_16 || cfg.dac_mode == DSPMAX_DAC_I2S_32) {
        left_fn  = "I2S DATA (L/R)";
        right_fn = "UNUSED";
        gp14_fn  = (cfg.dac_mode == DSPMAX_DAC_I2S_16) ? "BCK (32*OSR*Fs)" : "BCK (64*OSR*Fs)";
        gp15_fn  = "WS (OSR*Fs)";
    } else if (cfg.dac_mode == DSPMAX_DAC_I2S_16_BAL || cfg.dac_mode == DSPMAX_DAC_I2S_32_BAL) {
        left_fn  = "DATA_L (+L / -L I2S)";
        right_fn = "DATA_R (+R / -R I2S)";
        gp14_fn  = (cfg.dac_mode == DSPMAX_DAC_I2S_16_BAL) ? "BCK (32*OSR*Fs)" : "BCK (64*OSR*Fs)";
        gp15_fn  = "WS (OSR*Fs)";
    } else if (cfg.dac_mode == DSPMAX_DAC_TDA1541_SIM) {
        left_fn  = "DATA_L (16b OffBin)";
        right_fn = "DATA_R (16b OffBin)";
        gp14_fn  = "BCK";
        gp15_fn  = "LE (Latch Enable)";
    } else if (cfg.dac_mode == DSPMAX_DAC_TDA1541_SIM_BAL) {
        left_fn  = "+DATA_L (16b OffBin)";
        right_fn = "+DATA_R (16b OffBin)";
        gp14_fn  = "BCK";
        gp15_fn  = "LE (Latch Enable)";
    } else if (cfg.dac_mode == DSPMAX_DAC_TDA1541_STAG) {
        left_fn  = "DATA_L (Staggered)";
        right_fn = "DATA_R (Staggered)";
        gp14_fn  = "BCK";
        gp15_fn  = "WS (4*Fs)";
    } else if (cfg.dac_mode == DSPMAX_DAC_TDA1540 || cfg.dac_mode == DSPMAX_DAC_TDA1540_BAL) {
        left_fn  = bal_4pin ? "+DATA_L (14b OffBin)" : "DATA_L (14b OffBin)";
        right_fn = bal_4pin ? "+DATA_R (14b OffBin)" : "DATA_R (14b OffBin)";
        gp14_fn  = "CL (Bit Clock)";
        gp15_fn  = "LE (Latch Enable)";
    }

    printf("\n=== DSPMax Pico 2 Pinout [%s] ===\n", dac_short(cfg.dac_mode));
    printf("  -- DAC Output --\n");
    printf("  P21 | GP16 : %s\n", left_fn);
    printf("  P22 | GP17 : %s\n", right_fn);
    printf("  P19 | GP14 : %s\n", (word_sync_source(cfg.clk_source) && ext_mclk_use_fast_pcm1704(&cfg))
                                      ? "BCK, 24 pulses per DAC word" : gp14_fn);
    printf("  P20 | GP15 : %s\n", gp15_fn);
    printf("  P17 | GP13 : MCLK OUT (%.4f MHz) [%s]\n",
           (double)mclk_mhz, cfg.mclk_out_enabled && gp13_available(&cfg) ? "ON" : "OFF");
    printf("  P24 | GP18 : %s\n", bal_4pin   ? "!DATA_L (Balanced Inv)" : "UNUSED (LOW)");
    printf("  P25 | GP19 : %s\n", bal_4pin   ? "!DATA_R (Balanced Inv)" : "UNUSED (LOW)");
    printf("  P11 | GP8  : %s\n", dem_active ? "DEM Clock A (TDA1541)"  : "DEM A (OFF)");
    printf("  P12 | GP9  : %s\n", dem_active ? "DEM Clock B (TDA1541)"  : "DEM B (OFF)");
    printf("  -- Audio Input & Dual-TCXO --\n");
    printf("  P14 | GP10 : I2S DATA IN (Slave)\n");
    printf("  P15 | GP11 : I2S BCK IN\n");
    printf("  P16 | GP12 : I2S LRCLK IN (+Auto-Fs)\n");
    printf("  P10 | GP7  : S/PDIF RX (PCM 44.1/48 kHz)\n");
    if (cfg.clk_source == DSPMAX_CLK_SRC_BCLK) {
        printf("  GP11 BCLK Sync | GP20 unused | TCXOs OFF\n");
    } else if (cfg.clk_source == DSPMAX_CLK_SRC_EXT_MCLK) {
        printf("  P27/29 TCXOs %s | P26 GP20 MCLK %lu kHz\n", DSPMAX_LOCAL_TCXO ? "local" : "OFF",
               (unsigned long)st.measured_tcxo_khz);
    } else if (cfg.clk_source == DSPMAX_CLK_SRC_INTERNAL) {
        printf("  P27 | GP21 : TCXO 44.1k OE [OFF (INT PLL)]\n");
        printf("  P29 | GP22 : TCXO 48.0k OE [OFF (INT PLL)]\n");
        printf("  P26 | GP20 : EXT MCLK IN (GPIN0) [UNUSED - INT PLL]\n");
    } else {
        printf("  P27 | GP21 : TCXO 44.1k OE (22.5792M) [%s]\n", is_44k ? "ACTIVE" : "OFF");
        printf("  P29 | GP22 : TCXO 48.0k OE (24.5760M) [%s]\n", is_44k ? "OFF" : "ACTIVE");
        printf("  P26 | GP20 : EXT MCLK IN (GPIN0) [%s]\n",
               st.ext_tcxo_detected ? "OK" : "no signal -> Int-PLL");
    }
    printf("  -- Controls & Interfaces --\n");
#ifdef DSPMAX_SSD1322
    printf("  P06 | GP4  : OLED SDIN (3SPI)\n  P07 | GP5  : OLED SCLK\n");
#else
    printf("  P06 | GP4  : OLED I2C0 SDA (0x3C)\n");
    printf("  P07 | GP5  : OLED I2C0 SCL\n");
#endif
    printf("  P01 | GP0  : UART0 TX (115200 8N1)\n");
    printf("  P02 | GP1  : UART0 RX\n");
    printf("  P31 | GP26 : Encoder A\n");
    printf("  P32 | GP27 : Encoder B\n");
    printf("  P05 | GP3  : Encoder Pushbutton\n");
    printf("  P34 | GP28 : Volume Pot 10k lin (ADC2) [%s]\n",
           cfg.vol_pot_enabled ? "ON" : "OFF (Encoder only)");
    printf("  -- Relay / Spare / Board / Power --\n");
    printf("  P04 | GP2  : Hardware Mute Relay [%s]\n",
           st.relay_on ? "ON (HIGH)" : "MUTE (LOW)");
#ifdef DSPMAX_SSD1322
    printf("  P09 | GP6  : OLED RESET# (CS# grounded)\n");
#else
    printf("  P09 | GP6  : FREE (25/26 header GPIOs used)\n");
#endif
    printf("  INT | GP25 : On-board LED (CPU load heartbeat)\n");
    printf("  GND : P03, P08, P13, P18, P23, P28, P33(AGND), P38\n");
    printf("  PWR : P35=ADC_VREF, P36=3V3(OUT), P39=VSYS, P40=VBUS\n\n");
}

static void oled_render_pinout(void) {
    dspmax_runtime_config_t cfg;
    audio_engine_status_t   st;
    audio_engine_get_config(&cfg);
    audio_engine_get_status(&st);
    const bool bal_4pin   = dac_is_4pin_bal(cfg.dac_mode);
    const bool dem_active = (cfg.dem_mode != DSPMAX_DEM_OFF);
    const bool is_44k     = (tcxo_family_for_fs(cfg.sample_rate_hz) == DSPMAX_CLK_FAMILY_44K);
    const char *mclk_lbl  = cfg.mclk_out_enabled && gp13_available(&cfg)
                                ? (is_44k ? "MCLK 11.29M" : "MCLK 12.29M")
                                : "MCLK OFF";

    oled_clear(g_oled);
    char hdr[32];
    const char *rows[5] = { "", "", "", "", "" };
    char dyn[5][28];

    if (g_pinout_page == 0u) {
        const uint32_t out_fs = cfg.sample_rate_hz * (uint32_t)cfg.osr_factor;
        snprintf(hdr, sizeof(hdr), "PIN 1/5:%-13.13s", dac_short(cfg.dac_mode));
        if (cfg.dac_mode == DSPMAX_DAC_I2S_16 || cfg.dac_mode == DSPMAX_DAC_I2S_16_BAL ||
            cfg.dac_mode == DSPMAX_DAC_I2S_32 || cfg.dac_mode == DSPMAX_DAC_I2S_32_BAL) {
            const uint32_t bck_mul = (cfg.dac_mode == DSPMAX_DAC_I2S_16 || cfg.dac_mode == DSPMAX_DAC_I2S_16_BAL) ? 32u : 64u;
            const bool is_bal_i2s  = (cfg.dac_mode == DSPMAX_DAC_I2S_16_BAL || cfg.dac_mode == DSPMAX_DAC_I2S_32_BAL);
            const float bck_mhz = (float)(out_fs * bck_mul) / 1000000.0f;
            const float ws_khz  = (float)out_fs / 1000.0f;
            snprintf(dyn[0], sizeof(dyn[0]), is_bal_i2s ? "P21 GP16:DATA_L +/-" : "P21 GP16:I2S DATA");
            snprintf(dyn[1], sizeof(dyn[1]), is_bal_i2s ? "P22 GP17:DATA_R +/-" : "P22 GP17:UNUSED");
            snprintf(dyn[2], sizeof(dyn[2]), "P19 GP14:BCK %.2fM", (double)bck_mhz);
            snprintf(dyn[3], sizeof(dyn[3]), "P20 GP15:WS %.1fk",  (double)ws_khz);
            snprintf(dyn[4], sizeof(dyn[4]), "P17 GP13:%s", mclk_lbl);
        } else if (bal_4pin) {
            snprintf(dyn[0], sizeof(dyn[0]), "P21/22  :+DATA L/R");
            snprintf(dyn[1], sizeof(dyn[1]), "P24/25  :!DATA L/R");
            snprintf(dyn[2], sizeof(dyn[2]), "P19/20  :BCK / LE");
            snprintf(dyn[3], sizeof(dyn[3]), "P11/12  :DEM %s", dem_active ? "A/B ON" : "OFF");
            snprintf(dyn[4], sizeof(dyn[4]), "P17 GP13:%s", mclk_lbl);
        } else if (cfg.dac_mode == DSPMAX_DAC_TDA1541_SIM ||
                   cfg.dac_mode == DSPMAX_DAC_TDA1541_STAG) {
            snprintf(dyn[0], sizeof(dyn[0]), "P21/22  :DATA L / R");
            snprintf(dyn[1], sizeof(dyn[1]), "P19 GP14:BCK");
            snprintf(dyn[2], sizeof(dyn[2]), "P20 GP15:LE");
            snprintf(dyn[3], sizeof(dyn[3]), "P11/12  :DEM %s", dem_active ? "A/B ON" : "OFF");
            snprintf(dyn[4], sizeof(dyn[4]), "P17 GP13:%s", mclk_lbl);
        } else if (cfg.dac_mode == DSPMAX_DAC_TDA1540) {
            snprintf(dyn[0], sizeof(dyn[0]), "P21/22  :DATA L/R 14");
            snprintf(dyn[1], sizeof(dyn[1]), "P19 GP14:CL (BCK)");
            snprintf(dyn[2], sizeof(dyn[2]), "P20 GP15:LE");
            snprintf(dyn[3], sizeof(dyn[3]), "P17 GP13:%s", mclk_lbl);
            snprintf(dyn[4], sizeof(dyn[4]), "P11/12  :DEM %s", dem_active ? "ON" : "OFF");
        } else {
            unsigned width = dac_format_for(cfg.dac_mode)->width;
            unsigned cycles = dac_bb_cycles(width, cfg.dac_profile, cfg.dac_bck);
            snprintf(dyn[0], sizeof(dyn[0]), "P21 GP16:DOL (%ub)", width);
            snprintf(dyn[1], sizeof(dyn[1]), "P22 GP17:DOR (%ub)", width);
            if (word_sync_source(cfg.clk_source) && ext_mclk_use_fast_pcm1704(&cfg))
                snprintf(dyn[2], sizeof(dyn[2]), "P19 GP14:BCK x24");
            else if (dac_common_burst(&cfg))
                snprintf(dyn[2], sizeof(dyn[2]), "P19 GP14:BCK x%u", width);
            else snprintf(dyn[2], sizeof(dyn[2]), "P19 GP14:BCK %.2fM", out_fs * cycles / 2e6);
            snprintf(dyn[3], sizeof(dyn[3]), "P20 GP15:WCKO / LE");
            snprintf(dyn[4], sizeof(dyn[4]), "P17 GP13:%s", mclk_lbl);
        }
        for (uint8_t i = 0u; i < 5u; ++i) rows[i] = dyn[i];
    } else if (g_pinout_page == 1u) {
        const bool is_i2s = (cfg.input_source == DSPMAX_INPUT_I2S_SLAVE);
        snprintf(hdr, sizeof(hdr), "PIN 2/5: IN & CLK");
        snprintf(dyn[0], sizeof(dyn[0]), "P14/15  :%cI2S D/BCK", is_i2s ? '*' : ' ');
        snprintf(dyn[1], sizeof(dyn[1]), "P16 GP12:%cI2S LRCLK", is_i2s ? '*' : ' ');
        snprintf(dyn[2], sizeof(dyn[2]), "P10 GP7 :%cSPDIF RX",
                 (cfg.input_source == DSPMAX_INPUT_SPDIF) ? '*' : ' ');
        if (cfg.clk_source == DSPMAX_CLK_SRC_BCLK) {
            snprintf(dyn[3], sizeof(dyn[3]), "P27/29  :TCXO OFF");
            snprintf(dyn[4], sizeof(dyn[4]), "GP11:BCLK Sync %s", st.word_sync_ready ? "OK" : "WAIT");
        } else if (cfg.clk_source == DSPMAX_CLK_SRC_EXT_MCLK) {
            snprintf(dyn[3], sizeof(dyn[3]), "P27/29  :TCXO %s", DSPMAX_LOCAL_TCXO ? "ON" : "OFF");
            snprintf(dyn[4], sizeof(dyn[4]), "P26 GP20:extMCLK %s", st.word_sync_ready ? "OK" : "WAIT");
        } else if (cfg.clk_source == DSPMAX_CLK_SRC_INTERNAL) {
            snprintf(dyn[3], sizeof(dyn[3]), "P27/29  :TCXO OFF");
            snprintf(dyn[4], sizeof(dyn[4]), "P26 GP20:UNUSED(PLL)");
        } else {
            snprintf(dyn[3], sizeof(dyn[3]), "P27/29  :TCXO %s", is_44k ? "*44/48" : "44/*48");
            snprintf(dyn[4], sizeof(dyn[4]), "P26 GP20:EXT MCLK %s",
                     st.ext_tcxo_detected ? "OK" : "--");
        }
        for (uint8_t i = 0u; i < 5u; ++i) rows[i] = dyn[i];
    } else if (g_pinout_page == 2u) {
        snprintf(hdr, sizeof(hdr), "PIN 3/5: UI & CTRL");
#ifdef DSPMAX_SSD1322
        rows[0] = "P06/07  :OLED DIN/CK";
#else
        rows[0] = "P06/07  :OLED SDA/SC";
#endif
        rows[1] = "P01/02  :UART TX/RX";
        rows[2] = "P31/32  :ENC A / B";
        rows[3] = "P05 GP3 :ENC BUTTON";
        snprintf(dyn[4], sizeof(dyn[4]), "P34 GP28:%s",
                 cfg.vol_pot_enabled ? "POT ADC2 ON" : "POT OFF(ENC)");
        rows[4] = dyn[4];
    } else if (g_pinout_page == 3u) {
        snprintf(hdr, sizeof(hdr), "PIN 4/5: AUX & RELAY");
        snprintf(dyn[0], sizeof(dyn[0]), "P04 GP2 :RELAY %s", st.relay_on ? "ON" : "MUTE");
        snprintf(dyn[1], sizeof(dyn[1]), "P11/12  :DEM %s", dem_active ? "ACTIVE" : "OFF");
        snprintf(dyn[2], sizeof(dyn[2]), "P24/25  :!D %s",  bal_4pin   ? "ACTIVE" : "OFF");
#ifdef DSPMAX_SSD1322
        snprintf(dyn[3], sizeof(dyn[3]), "P09 GP6 :OLED RESET");
#else
        snprintf(dyn[3], sizeof(dyn[3]), "P09 GP6 :FREE (SPARE)");
#endif
        snprintf(dyn[4], sizeof(dyn[4]), "INT GP25:LED CPU LOAD");
        for (uint8_t i = 0u; i < 5u; ++i) rows[i] = dyn[i];
    } else {
        snprintf(hdr, sizeof(hdr), "PIN 5/5: PWR & GND");
        rows[0] = "P36:3V3  P35:ADC_VRF";
        rows[1] = "P39:VSYS P40:VBUS";
#ifdef DSPMAX_SSD1322
        rows[2] = "USED:26/26 HEADER IO";
#else
        rows[2] = "USED:25/26 HEADER IO";
#endif
        rows[3] = "GND:3,8,13,18,23,28";
        rows[4] = "GND:P33(AGND), P38";
    }

#ifdef DSPMAX_SSD1322
    wide_header(hdr, "");
    wide_sidebar();
#else
    compact_header(hdr + 4, false); /* omit the common "PIN " prefix */
#endif
    for (uint8_t row = 0u; row < OLED_VISIBLE_ROWS; ++row) {
        const uint8_t y = (uint8_t)(OLED_ROW_START_Y + (row * OLED_ROW_PITCH_Y));
#ifdef DSPMAX_SSD1322
        char clipped[24];
        snprintf(clipped, sizeof(clipped), "%.23s", rows[row]);
        oled_draw_str(g_oled, 2u, y, clipped, false);
#else
        oled_draw_str(g_oled, 2u, y, rows[row], false);
#endif
    }
    oled_flush(g_oled);
}

static void do_save_config(void) {
    dspmax_runtime_config_t cfg;
    volume_pot_cal_t        pcal;
    audio_engine_status_t   st;
    audio_engine_get_config(&cfg);
    audio_engine_get_status(&st);
    volume_pot_get_cal(g_vol_pot, &pcal);

    const bool user_muted = st.muted;
    if (!audio_engine_flash_guard(true)) {
        audio_engine_flash_guard(false);
        audio_engine_set_mute(user_muted);
        printf("ERROR: Core 1 still busy, flash unchanged.\n");
        return;
    }
    const bool ok = config_store_save(&cfg, &pcal);
    audio_engine_flash_guard(false);
    audio_engine_set_mute(user_muted);

    if (ok) {
        event_log_push(EVT_INFO, EVT_CFG_SAVED, 0u);
        printf("OK: Configuration & pot calibration saved to Flash (verified).\n");
    } else {
        event_log_push(EVT_ERR, EVT_CFG_SAVED, 1u);
        printf("ERROR: Flash save failed (read-back mismatch).\n");
    }
    g_oled_dirty = true;
}

static void do_factory_reset(void) {
    audio_engine_status_t st;
    audio_engine_get_status(&st);
    const bool user_muted = st.muted;
    if (!audio_engine_flash_guard(true)) {
        audio_engine_flash_guard(false);
        audio_engine_set_mute(user_muted);
        printf("ERROR: Core 1 still busy, flash unchanged.\n");
        return;
    }
    (void)config_store_factory_reset();
    audio_engine_flash_guard(false);
    audio_engine_set_mute(user_muted);

    volume_pot_cal_reset(g_vol_pot);
    event_log_push(EVT_WARN, EVT_CFG_RESET, 0u);
    printf("OK: Factory reset complete (Flash erased, reboot recommended).\n");
    g_oled_dirty = true;
}

static void oled_render_events(void) {
    oled_clear(g_oled);
    const uint32_t total = event_log_count();
    char hdr[28];
    snprintf(hdr, sizeof(hdr), "EVENTS (%lu)", (unsigned long)total);
#ifdef DSPMAX_SSD1322
    wide_header(hdr, "");
    wide_sidebar();
#else
    compact_header(hdr, false);
#endif

    if (total == 0u) {
        oled_draw_str(g_oled, 2u, OLED_ROW_START_Y, "(no entries)", false);
    } else {
        for (uint8_t row = 0u; row < OLED_VISIBLE_ROWS; ++row) {
            const uint32_t idx = (uint32_t)g_scroll + (uint32_t)row;
            if (idx >= total) {
                break;
            }
            event_entry_t e;
            if (event_log_get_recent(idx, &e)) {
                char line[24];
                event_log_format_short(&e, line, sizeof(line));
                const uint8_t y = (uint8_t)(OLED_ROW_START_Y + (row * OLED_ROW_PITCH_Y));
                oled_draw_str(g_oled, 2u, y, line, false);
            }
        }
    }
    oled_flush(g_oled);
}

static void print_uart_credits(void) {
    printf("\n=== DSPMax (PMD100-Edition) Credits ===\n");
    printf("  Concept & Author : Markus Weissenboeck (c) 2026\n");
    printf("  License          : All Rights Reserved - Non-Commercial\n");
    printf("  Platform         : Raspberry Pi Pico 2 (RP2350 Dual-Core Cortex-M33 @ 512 MHz)\n");
    printf("  DSP Engine       : 64-bit 8x FIR, 5th-Order Chebyshev NS, HDCD, 8x De-Emphasis\n");
    printf("  Legacy Filters   : SAA7030 (TDA1540), SAA7220 (TDA1541), SM5847 (24b BB/I2S)\n");
    printf("  Interfaces       : PIO I2S / S/PDIF / BurrBrown / TDA1541 / TDA1540, Dual-TCXO\n");
    printf("  AI Co-Dev        : Antigravity (Google DeepMind)\n\n");
}

static void oled_render_credits(void) {
    oled_clear(g_oled);
    const uint8_t pg = g_credits_page & 1u;
#ifdef DSPMAX_SSD1322
    const uint8_t lbl = wide_gray_label();
    const uint8_t mid = wide_gray_mid();
    wide_header("Credits", pg == 0u ? "1/2" : "2/2");
    wide_divider(127);
    if (pg == 0u) {
        oled_text(g_oled, 3,   15, "DSPMax (PMD100-Ed.)", 15, 0);
        oled_text(g_oled, 3,   25, "Concept & Author:", lbl, 0);
        oled_text(g_oled, 3,   35, "Markus Weissenboeck", 15, 0);
        oled_text(g_oled, 3,   45, "(c) 2026 All Rights", mid, 0);
        oled_text(g_oled, 3,   55, "Non-Commercial", lbl, 0);

        oled_text(g_oled, 133, 15, "RP2350 Dual-Core M33", 15, 0);
        oled_text(g_oled, 133, 25, "512 MHz / 64-bit DSP", mid, 0);
        oled_text(g_oled, 133, 35, "8x FIR + 5th-Ord NS", mid, 0);
        oled_text(g_oled, 133, 45, "HDCD + S/PDIF + FFT", mid, 0);
        oled_text(g_oled, 133, 55, "Turn: 2/2  Btn: Back", lbl, 0);
    } else {
        oled_text(g_oled, 3,   15, "Platform: Pico 2 SDK", 15, 0);
        oled_text(g_oled, 3,   25, "Filters: Kaiser/PM", mid, 0);
        oled_text(g_oled, 3,   35, "Legacy: SAA7030/7220", mid, 0);
        oled_text(g_oled, 3,   45, "        SM5847 (24b)", mid, 0);
        oled_text(g_oled, 3,   55, "AI Dev: Antigravity", 15, 0);

        oled_text(g_oled, 133, 15, "PIO I2S/TDA/BB DACs", mid, 0);
        oled_text(g_oled, 133, 25, "Dual-TCXO Soft-VCXO", mid, 0);
        oled_text(g_oled, 133, 35, "8x Redbook De-Emph", mid, 0);
        oled_text(g_oled, 133, 45, "SSD1322 4-bit Gray", mid, 0);
        oled_text(g_oled, 133, 55, "Turn: 1/2  Btn: Back", lbl, 0);
    }
#else
    char hdr[24];
    snprintf(hdr, sizeof(hdr), "CREDITS (%u/2)", (unsigned)(pg + 1u));
    compact_header(hdr, false);
    if (pg == 0u) {
        oled_draw_str(g_oled, 2u, 13u, "DSPMax (PMD100-Ed.)", false);
        oled_draw_str(g_oled, 2u, 23u, "Markus Weissenboeck", false);
        oled_draw_str(g_oled, 2u, 33u, "(c) 2026 Non-Comm.", false);
        oled_draw_str(g_oled, 2u, 43u, "RP2350 Dual-Core DSP", false);
        oled_draw_str(g_oled, 2u, 53u, "Turn:2/2  Btn:Back", false);
    } else {
        oled_draw_str(g_oled, 2u, 13u, "Pico 2 SDK / ARM M33", false);
        oled_draw_str(g_oled, 2u, 23u, "8x FIR + 5th-Ord NS", false);
        oled_draw_str(g_oled, 2u, 33u, "HDCD + S/PDIF + FFT", false);
        oled_draw_str(g_oled, 2u, 43u, "AI Dev: Antigravity", false);
        oled_draw_str(g_oled, 2u, 53u, "Turn:1/2  Btn:Back", false);
    }
#endif
    oled_flush(g_oled);
}

static void oled_render_now(void) {
#ifdef DSPMAX_SSD1322
    if (g_state != MENU_STATE_IDLE || !g_oled || !g_oled->present)
        spectrum_select(SPEC_OFF, 0, 0);
#endif
    if (!g_oled || !g_oled->present) {
        return;
    }
    if (g_state == MENU_STATE_IDLE) {
        oled_render_home();
    } else if (g_state == MENU_STATE_PINOUT) {
        oled_render_pinout();
    } else if (g_state == MENU_STATE_EVENTS) {
        oled_render_events();
    } else if (g_state == MENU_STATE_CREDITS) {
        oled_render_credits();
    } else {
        oled_render_menu();
    }
    g_oled_dirty = false;
}

/* ============================================================================
 * Zustandsuebergaenge & Aktionsausfuehrung (gemeinsam fuer Encoder & USART)
 * ============================================================================ */
static void menu_transition(menu_state_t next, bool echo_uart) {
    menu_state_t previous = g_state;
    g_state = next;
    g_edit = (ui_choice_t){0};
    g_cursor = current_row(next);
    if (next == MENU_STATE_MAIN)
        g_cursor = (previous == MENU_STATE_IDLE || echo_uart) ? 0 : g_main_row;
    if (next == MENU_STATE_SIGGEN && previous == MENU_STATE_SIGGEN_PARAMS)
        g_cursor = gui_count(MENU_STATE_SIGGEN) - 2u;
    if (!is_option_list(next) && !is_option_list(previous)) g_scroll = 0;
    g_oled_dirty = true;
    if (echo_uart) {
        print_uart_menu(g_state);
    }
}

static void menu_go_back(bool echo_uart) {
    if (g_state == MENU_STATE_SIGGEN_PARAMS) {
        menu_transition(MENU_STATE_SIGGEN, echo_uart);
    } else if (g_state == MENU_STATE_MAIN || g_state == MENU_STATE_IDLE) {
        menu_transition(MENU_STATE_IDLE, echo_uart);
    } else {
        menu_transition(MENU_STATE_MAIN, echo_uart);
    }
}

static void apply_osr_with_feedback(uint8_t osr) {
    if (audio_engine_set_osr(osr)) {
        dspmax_runtime_config_t cfg;
        audio_engine_get_config(&cfg);
        printf("OK: Oversampling = %ux%s\n", (unsigned)osr,
               tda1541a_experimental(&cfg, osr) ? " EXP - TDA1541A LE exceeds 200 kHz" : "");
    } else {
        dspmax_runtime_config_t cfg;
        audio_engine_get_config(&cfg);
        printf("Rejected: %ux OSR > limit for %s @ %lu Hz (max %ux)\n",
               (unsigned)osr, dac_short(cfg.dac_mode), (unsigned long)cfg.sample_rate_hz,
               (unsigned)audio_engine_max_osr_for(cfg.dac_mode, cfg.sample_rate_hz));
    }
    g_oled_dirty = true;
}

static void apply_dac_with_feedback(dspmax_dac_mode_t mode) {
    dspmax_runtime_config_t before, after;
    audio_engine_get_config(&before);
    audio_engine_set_dac_mode(mode);
    audio_engine_get_config(&after);
    printf("OK: DAC = %s (%u-bit, %ux OSR)\n",
           dac_short(after.dac_mode), (unsigned)after.output_bits, (unsigned)after.osr_factor);
    if (after.osr_factor != before.osr_factor) {
        printf("Note: OSR automatically clamped from %ux to %ux (BCK limit).\n",
               (unsigned)before.osr_factor, (unsigned)after.osr_factor);
    }
    g_oled_dirty = true;
}

static void apply_bits_with_feedback(uint8_t bits) {
    if (audio_engine_set_output_bits(bits)) {
        printf("OK: Word width = %u-bit\n", (unsigned)bits);
    } else {
        dspmax_runtime_config_t cfg;
        audio_engine_get_config(&cfg);
        printf("Rejected: %u-bit > DAC limit (%u-bit for %s)\n",
               (unsigned)bits, (unsigned)audio_engine_max_bits_for(cfg.dac_mode), dac_short(cfg.dac_mode));
    }
    g_oled_dirty = true;
}

static void apply_dither_with_feedback(uint8_t mode) {
    audio_engine_set_dither(mode);
    dspmax_runtime_config_t cfg;
    audio_engine_get_config(&cfg);
    if (mode == DSPMAX_DITHER_OFF && cfg.dither_enabled != DSPMAX_DITHER_OFF) {
        printf("Note: HP-TPDF dither stays ON for 2nd-5th order shaper.\n");
    } else {
        printf("OK: Dither = %s\n", dither_short(cfg.dither_enabled));
    }
    g_oled_dirty = true;
}

static void apply_shaper_with_feedback(uint8_t order) {
    audio_engine_set_shaper_order(order);
    printf("OK: Shaper = %s%s\n", shaper_short(order),
           (order >= DSPMAX_SHAPER_2ND) ? " (TPDF ON)" : "");
    g_oled_dirty = true;
}

static void apply_slew_with_feedback(bool limited) {
    audio_engine_set_slew_limit(limited);
    printf("OK: PIO Slew = %s\n",
           limited ? "LIM (SLOW, 2mA Data / 4mA Clock)" : "OFF (FAST, 12mA Max)");
    g_oled_dirty = true;
}

static void apply_dem_with_feedback(dspmax_dem_mode_t mode) {
    dspmax_runtime_config_t cfg;
    audio_engine_get_config(&cfg);
    if (mode > dem_max_mode(cfg.sample_rate_hz)) {
        printf("DEM ratio exceeds the limit for this input rate.\n");
        return;
    }
    if (!sync_dem_available(false)) {
        printf("DEM requires a compatible DAC and BCLK or MCLK Sync.\n");
        return;
    }
    audio_engine_set_dem_mode(mode);
    printf("OK: DEM Clock = %s (%.2f kHz, GPIO%u/%u)\n",
           dem_short(mode), (double)(audio_engine_get_dem_hz() / 1000.0f),
           (unsigned)DSPMAX_DEM_OUT1_PIN, (unsigned)DSPMAX_DEM_OUT2_PIN);
    g_oled_dirty = true;
}

static void apply_dem_spread_with_feedback(dspmax_dem_spread_t spread) {
    if (!sync_dem_available(true)) {
        printf("Spread requires active DEM and BCLK or MCLK Sync.\n");
        return;
    }
    audio_engine_set_dem_spread(spread);
    printf("OK: DEM Mode = %s (1 Hz Tri, <=384 kHz)\n", dem_spread_short(spread));
    g_oled_dirty = true;
}

/* Executes item `idx` (0-based) in the current menu state */
static void menu_activate_item(uint8_t idx, bool echo_uart, float selected) {
    const uint8_t last = (g_state == MENU_STATE_DAC) ? (uint8_t)DP_COUNT
                                                     : (uint8_t)(menu_item_count(g_state) - 1u);
    if (idx >= last) {
        menu_go_back(echo_uart);
        return;
    }

    // UART digit shortcuts retain their immediate actions. An encoder
    // confirmation passes the selected value without replaying intermediate steps.
    if (echo_uart && g_state != MENU_STATE_MAIN && g_state != MENU_STATE_DAC) {
        ui_choice_t param = menu_parameter(g_state, idx);
        if (param.title) selected = ui_next(&param, param.value, 1);
    }

    switch (g_state) {
        case MENU_STATE_MAIN: {
            static const menu_state_t k_sub[9] = {
                MENU_STATE_INPUT, MENU_STATE_VOLUME, MENU_STATE_SIGGEN,
                MENU_STATE_DAC, MENU_STATE_AUDIO_OPTS, MENU_STATE_SAMPLERATE,
                MENU_STATE_CLOCKING, MENU_STATE_SLEW, MENU_STATE_DISPLAY
            };
            g_main_row = echo_uart ? 0u : g_cursor;
            if (word_sync_menu() && idx == 5) {
                printf("Sync: Auto-Fs is active; select INT PLL to set manual rate.\n");
                return;
            }
            if (idx < 9u) {
                menu_transition(k_sub[idx], echo_uart);
            } else if (idx == 9u) {
                do_save_config();
                menu_transition(MENU_STATE_MAIN, echo_uart);
            } else if (idx == 10u) {
                event_log_clear_alert();
                g_scroll     = 0u;
                g_state      = MENU_STATE_EVENTS;
                g_oled_dirty = true;
                if (echo_uart) {
                    event_log_print_uart();
                }
            } else if (idx == 11u) {
                g_pinout_page = 0u;
                g_state       = MENU_STATE_PINOUT;
                g_oled_dirty  = true;
                if (echo_uart) {
                    print_uart_pinout();
                }
            } else if (idx == 12u) {
                print_uart_status();
                menu_transition(MENU_STATE_IDLE, false);
            } else {
                g_credits_page = 0u;
                g_state        = MENU_STATE_CREDITS;
                g_oled_dirty   = true;
                if (echo_uart) {
                    print_uart_credits();
                }
            }
            break;
        }

        case MENU_STATE_INPUT:
            if (idx == DSPMAX_INPUT_SIGGEN) audio_engine_set_siggen_wave(g_siggen_last_wave);
            else audio_engine_set_input((dspmax_input_source_t)idx);
            printf("OK: Input = %s\n", input_name((dspmax_input_source_t)idx));
            menu_transition(MENU_STATE_MAIN, echo_uart);
            break;

        case MENU_STATE_VOLUME: {
            dspmax_runtime_config_t cfg;
            audio_engine_get_config(&cfg);

            if (idx == 0u) {
                if (!echo_uart) {
                    g_vol_dim_active = false;
                    audio_engine_set_volume_step((uint8_t)selected);
                } else {
                    printf("Volume: %u%% (%.1f dB) - use 'vol <0..100|dim|mute|max>'\n",
                           (unsigned)cfg.volume_step, (double)audio_engine_get_volume_db());
                }
            } else if (idx == 1u) {
                audio_engine_set_mute((bool)selected);
                printf("OK: Soft-Mute = %s\n", (bool)selected ? "ON" : "OFF");
            } else if (idx == 2u) {
                if (!g_vol_dim_active) {
                    g_vol_dim_prev_step = cfg.volume_step;
                    if (cfg.volume_step > 0u) {
                        audio_engine_set_volume_db(audio_engine_get_volume_db() - 20.0f);
                    }
                    g_vol_dim_active = true;
                    printf("OK: Volume Dim (-20 dB) = ON (%u%%, %.1f dB)\n",
                           (unsigned)audio_engine_get_volume_step(),
                           (double)audio_engine_get_volume_db());
                } else {
                    audio_engine_set_volume_step(g_vol_dim_prev_step);
                    g_vol_dim_active = false;
                    printf("OK: Volume Dim = OFF (%u%%, %.1f dB)\n",
                           (unsigned)audio_engine_get_volume_step(),
                           (double)audio_engine_get_volume_db());
                }
            } else if (idx == 3u) {
                const bool next = (bool)selected;
                audio_engine_set_vol_pot_enabled(next);
                if (g_vol_pot) {
                    volume_pot_set_enabled(g_vol_pot, next);
                }
                printf("OK: Volume Source = %s\n", next ? "Pot+Encoder" : "Encoder Only");
            } else if (idx == 4u) {
                const dspmax_vol_curve_t next = (dspmax_vol_curve_t)selected;
                audio_engine_set_vol_curve(next);
                printf("OK: Volume Curve = %s (%.1f dB @ %u%%)\n",
                       vol_curve_short(next),
                       (double)audio_engine_get_volume_db(),
                       (unsigned)audio_engine_get_volume_step());
            } else if (idx == 5u) {
                const dspmax_pot_flt_t next = (dspmax_pot_flt_t)selected;
                audio_engine_set_vol_pot_filter(next);
                if (g_vol_pot) {
                    volume_pot_set_filter_mode(g_vol_pot, (uint8_t)next);
                }
                printf("OK: Pot Filter = %s\n", pot_flt_short(next));
            } else if (idx == 6u) {
                const uint8_t next = (uint8_t)selected;
                (void)audio_engine_set_vol_ramp_ms(next);
                printf("OK: Volume Ramp = %u ms\n", (unsigned)next);
            }
            g_oled_dirty = true;
            if (echo_uart) {
                print_uart_menu(MENU_STATE_VOLUME);
            }
            break;
        }

        case MENU_STATE_FILTER: {
            audio_engine_set_filter(filter_profiles[idx].id);
            dspmax_runtime_config_t cfg;
            audio_engine_get_config(&cfg);
            char fname[24];
            format_filter_name(filter_profiles[idx].id, cfg.dac_mode, fname, sizeof(fname));
            printf("OK: Filter = %s\n", fname);
            menu_transition(MENU_STATE_MAIN, echo_uart);
            break;
        }

        case MENU_STATE_DAC: {
            if (idx < DP_COUNT) {
                dspmax_runtime_config_t cfg;
                audio_engine_get_config(&cfg);
                unsigned id = idx;
                unsigned bck = BCK_AUTO;
                dspmax_dac_mode_t mode = cfg.dac_mode;
                if (id) {
                    const bool bal = word_sync_menu() && dac_is_multibit_no_mclk(id) &&
                                     mode != dac_format_for(mode)->normal;
                    const dac_format_t *f = dac_format_for(dac_profiles[id].normal);
                    mode = dac_profile_mode(id, bal ? f->balanced : f->normal);
                }
                if (!id) mode = dac_format_for(mode)->normal;
                audio_engine_set_dac_profile(mode, id, bck);
                dspmax_runtime_config_t after;
                audio_engine_get_config(&after);
                printf("OK: DAC Type = %s (%s, %u-bit, %ux OSR)\n",
                       dac_profiles[id].name, dac_short(after.dac_mode),
                       (unsigned)after.output_bits, (unsigned)after.osr_factor);
                g_oled_dirty = true;
            }
            menu_transition(MENU_STATE_MAIN, echo_uart);
            break;
        }

        case MENU_STATE_AUDIO_OPTS: {
            if (idx < 5u) {
                apply_bits_with_feedback(echo_uart ? k_word_bits[idx] : (uint8_t)selected);
            } else if (idx == OPT_FILTER) {
                unsigned fi = (unsigned)selected;
                if (fi < FILTER_PROFILE_COUNT) {
                    audio_engine_set_filter(filter_profiles[fi].id);
                    dspmax_runtime_config_t cfg;
                    audio_engine_get_config(&cfg);
                    char fname[24];
                    format_filter_name(filter_profiles[fi].id, cfg.dac_mode, fname, sizeof(fname));
                    printf("OK: Filter = %s\n", fname);
                    g_oled_dirty = true;
                }
            } else if (idx == OPT_OSR) {
                apply_osr_with_feedback((uint8_t)selected);
            } else if (idx == OPT_DAC_BITS) {
                apply_bits_with_feedback((uint8_t)selected);
            } else if (idx == OPT_DAC_TYPE || idx == OPT_DAC_WIDTH ||
                       idx == OPT_DAC_BCK  || idx == OPT_DAC_BALANCED) {
                dspmax_runtime_config_t cfg;
                audio_engine_get_config(&cfg);
                unsigned id = cfg.dac_profile;
                unsigned bck = (idx == OPT_DAC_BCK) ? (unsigned)selected : cfg.dac_bck;
                dspmax_dac_mode_t mode = (idx == OPT_DAC_BCK)
                                             ? cfg.dac_mode
                                             : dac_selection(cfg.dac_mode, idx, (unsigned)selected);
                audio_engine_set_dac_profile(mode, id, bck);
                g_oled_dirty = true;
            } else if (idx == OPT_DEM) {
                apply_dem_with_feedback((dspmax_dem_mode_t)selected);
            } else if (idx == OPT_DEM_SPREAD) {
                apply_dem_spread_with_feedback((dspmax_dem_spread_t)selected);
            } else if (idx == 5u) {
                apply_dither_with_feedback((uint8_t)selected);
            } else if (idx == 6u) {
                apply_shaper_with_feedback((uint8_t)selected);
            } else if (idx == 7u) {
                const dspmax_hdcd_mode_t next = (dspmax_hdcd_mode_t)selected;
                audio_engine_set_hdcd_mode(next);
                printf("OK: HDCD = %s\n", hdcd_short(next));
                g_oled_dirty = true;
            } else if (idx == 8u) {
                const dspmax_deemph_mode_t next = (dspmax_deemph_mode_t)selected;
                audio_engine_set_deemph_mode(next);
                printf("OK: De-Emphasis = %s\n", deemph_short(next));
                g_oled_dirty = true;
            } else if (idx == 9u) {
                audio_engine_set_invert_phase((bool)selected);
                printf("OK: Phase = %s\n", (bool)selected ? "180 deg INV" : "0 deg");
                g_oled_dirty = true;
            } else if (idx == 10u) {
                int8_t next = (int8_t)selected;
                audio_engine_set_balance_half_db(next);
                printf("OK: Balance = %+.1f dB\n", (double)next * 0.5);
                g_oled_dirty = true;
            } else if (idx == 11u) {
                audio_engine_set_dc_blocker((bool)selected);
                printf("OK: DC Blocker = %s\n", (bool)selected ? "ON (3Hz)" : "OFF");
                g_oled_dirty = true;
            } else if (idx == 12u) {
                audio_engine_set_crossfeed((bool)selected);
                printf("OK: Crossfeed = %s\n", (bool)selected ? "ON" : "OFF");
                g_oled_dirty = true;
            } else {
                audio_engine_set_mute((bool)selected);
                printf("OK: Soft-Mute = %s\n", (bool)selected ? "ON" : "OFF");
                g_oled_dirty = true;
            }
            if (echo_uart) menu_transition(MENU_STATE_MAIN, true);
            break;
        }

        case MENU_STATE_SAMPLERATE: {
            if (idx < 6u) {
                audio_engine_set_sample_rate(echo_uart ? k_sample_rates[idx] : (uint32_t)selected);
                dspmax_runtime_config_t after;
                audio_engine_get_config(&after);
                printf("OK: Fs = %lu Hz (OSR = %ux, Clock = %s)\n",
                       (unsigned long)after.sample_rate_hz,
                       (unsigned)after.osr_factor,
                       clk_src_short(after.clk_source));
                if (echo_uart) menu_transition(MENU_STATE_MAIN, true);
            } else {
                audio_engine_set_auto_fs((bool)selected);
                printf("OK: Auto-Fs = %s\n", (bool)selected ? "ON" : "OFF");
                g_oled_dirty = true;
                if (echo_uart) menu_transition(MENU_STATE_MAIN, true);
            }
            break;
        }

        case MENU_STATE_OSR: {
            apply_osr_with_feedback(k_osr_factors[idx]);
            menu_transition(MENU_STATE_MAIN, echo_uart);
            break;
        }

        case MENU_STATE_SIGGEN: {
            dspmax_runtime_config_t cfg;
            siggen_config_t         sg;
            audio_engine_get_config(&cfg);
            audio_engine_get_siggen_config(&sg);
            const bool          sg_on      = (cfg.input_source == DSPMAX_INPUT_SIGGEN &&
                                              sg.wave != SIGGEN_WAVE_OFF);

            if (idx == 0u) {
                if (sg_on) {
                    g_siggen_last_wave = sg.wave;
                    audio_engine_set_siggen_wave(SIGGEN_WAVE_OFF);
                    printf("OK: Signal Generator = OFF\n");
                } else {
                    audio_engine_set_siggen_wave(g_siggen_last_wave);
                    printf("OK: Signal Generator = ON (%s)\n", siggen_wave_short(g_siggen_last_wave));
                }
            } else if (idx == 1u) {
                const siggen_wave_t next = (siggen_wave_t)selected;
                g_siggen_last_wave = next;
                if (sg_on) {
                    audio_engine_set_siggen_wave(next);
                }
                printf("OK: SigGen Wave = %s\n", siggen_wave_short(next));
            } else if (idx == 2u) {
                if (!echo_uart) {
                    audio_engine_set_siggen_freq(selected);
                } else {
                    printf("SigGen Freq: %.0f Hz - use 'gen freq <Hz>'\n", (double)sg.freq_hz);
                }
            } else if (idx == 3u) {
                if (!echo_uart) {
                    audio_engine_set_siggen_level_db(selected);
                } else {
                    printf("SigGen Level: %.1f dBFS - use 'gen level <dBFS>'\n", (double)sg.level_dbfs);
                }
            } else if (idx == 4u) {
                const siggen_channel_t next = (siggen_channel_t)selected;
                audio_engine_set_siggen_channel(next);
                printf("OK: SigGen Ch = %s\n", siggen_ch_short(next));
            } else if (idx == 5u) {
                menu_transition(MENU_STATE_SIGGEN_PARAMS, echo_uart);
                break;
            }
            g_oled_dirty = true;
            if (echo_uart) {
                print_uart_menu(MENU_STATE_SIGGEN);
            }
            break;
        }

        case MENU_STATE_SIGGEN_PARAMS: {
            const siggen_preset_t *p = &k_siggen_presets[idx];
            if (p->kind == 0u) {
                audio_engine_set_siggen_freq(p->fval);
                printf("OK: SigGen Freq = %.0f Hz\n", (double)p->fval);
            } else {
                audio_engine_set_siggen_level_db(p->fval);
                printf("OK: SigGen Level = %.0f dBFS\n", (double)p->fval);
            }
            menu_transition(MENU_STATE_SIGGEN, echo_uart);
            break;
        }

        case MENU_STATE_DEM:
            if (idx < 5u) {
                apply_dem_with_feedback(echo_uart ? (dspmax_dem_mode_t)idx : (dspmax_dem_mode_t)selected);
                if (echo_uart) menu_transition(MENU_STATE_MAIN, true);
            } else {
                apply_dem_spread_with_feedback((dspmax_dem_spread_t)selected);
                if (echo_uart) menu_transition(MENU_STATE_MAIN, true);
            }
            break;

        case MENU_STATE_SLEW:
            apply_slew_with_feedback(idx != 0u);
            menu_transition(MENU_STATE_MAIN, echo_uart);
            break;

        case MENU_STATE_CLOCKING: {
            if (idx == 0u) {
                const dspmax_clk_source_t next = (dspmax_clk_source_t)selected;
                audio_engine_set_clk_source(next);
                g_main_row = word_sync_menu() ? 5 : 6;
                printf("OK: Clock Source = %s\n", clk_src_short(next));
            } else if (idx == 1u) {
                const dspmax_clk_mode_t next = (dspmax_clk_mode_t)selected;
                audio_engine_set_clk_mode(next);
                printf("OK: Clock Mode = %s\n",
                       (next == DSPMAX_CLK_SYNC_SLAVE) ? "Fixed (old)" : "ASYNC VCXO");
            } else if (idx == 2u) {
                const dspmax_vcxo_bw_t next = (dspmax_vcxo_bw_t)selected;
                audio_engine_set_vcxo_bw(next);
                printf("OK: VCXO Bandwidth = %s\n", vcxo_bw_short(next));
            } else if (idx == 3u) {
                uint16_t next = (uint16_t)selected;
                (void)audio_engine_set_fifo_target(next);
                audio_engine_status_t st;
                audio_engine_get_status(&st);
                printf("OK: RX-FIFO = %u frames (latency ~%.2f ms)\n",
                       (unsigned)next, (double)st.latency_ms);
            } else if (idx == 4u) {
                const bool next = (bool)selected;
                audio_engine_set_mclk_out(next);
                printf("OK: MCLK Output GP13 = %s\n", next ? "ON" : "OFF");
            } else if (idx == 5u) {
                const bool next = (bool)selected;
                audio_engine_set_auto_fs(next);
                printf("OK: Auto-Fs = %s\n", next ? "ON" : "OFF");
            } else if (idx == 6u) {
                (void)audio_engine_set_profile((uint8_t)selected);
            } else if (idx == 7u) {
                const bool ok = audio_engine_rescan_tcxo();
                audio_engine_status_t st;
                audio_engine_get_status(&st);
                printf("TCXO Re-Scan: %s (%lu kHz)\n",
                       ok ? "EXT TCXO OK" : "Int-PLL active",
                       (unsigned long)st.measured_tcxo_khz);
            }
            g_oled_dirty = true;
            if (echo_uart) {
                print_uart_menu(MENU_STATE_CLOCKING);
            }
            break;
        }

        case MENU_STATE_DISPLAY: {
            dspmax_runtime_config_t cfg;
            audio_engine_get_config(&cfg);
            if (idx == 0u) {
                uint8_t next = (uint8_t)selected;
                audio_engine_set_display(next, cfg.oled_dim_timeout_s, cfg.oled_burnin_prot);
                g_oled_dimmed = false;
                ui_display_apply_brightness();
                printf("OK: Display Brightness = %u%%\n", (unsigned)next);
            } else if (idx == 1u) {
                uint16_t next = (uint16_t)selected;
                audio_engine_set_display(cfg.oled_brightness, next, cfg.oled_burnin_prot);
                g_oled_dimmed = false;
                ui_display_apply_brightness();
                printf("OK: Display Auto-Dim = %us\n", (unsigned)next);
            } else if (idx == 2u) {
                const bool next = (bool)selected;
                audio_engine_set_display(cfg.oled_brightness, cfg.oled_dim_timeout_s, next);
                if (!next && g_oled) {
                    oled_set_pixel_shift(g_oled, 0, 0);
                    g_orbit_step = 0u;
                }
                printf("OK: OLED Burn-In Protection = %s\n", next ? "Orbit (2D Pixel-Shift)" : "OFF");
            } else if (idx == 3u) {
                audio_engine_set_menu_hold_100ms((uint8_t)selected);
                printf("OK: Menu hold = %lu ms\n", (unsigned long)audio_engine_get_menu_hold_ms());
            }
            g_oled_dirty = true;
            if (echo_uart) {
                print_uart_menu(MENU_STATE_DISPLAY);
            }
            break;
        }

        default:
            break;
    }
}

/* ============================================================================
 * Rotary Encoder Event Handling (Menu Navigation & Inline Volume Control)
 * ============================================================================ */
static uint32_t menu_long_press_ms(void) {
    return g_state == MENU_STATE_IDLE ? audio_engine_get_menu_hold_ms() : 700u;
}

static void handle_encoder_event(rotary_event_t ev) {
    if (g_state == MENU_STATE_IDLE) {
        const uint8_t num_pages = (OLED_WIDTH == 256u) ? 5u : 3u;
        if (ev == ENC_EVENT_CW || ev == ENC_EVENT_CCW) {
            /* Default auf allen Home-Seiten: Encoder regelt direkt die Lautstaerke */
            uint8_t step = audio_engine_get_volume_step();
            if (ev == ENC_EVENT_CW) {
                if (step < DSPMAX_VOL_STEPS_MAX) step++;
                audio_engine_set_mute(false);
            } else {
                if (step > 0u) step--;
            }
            g_vol_dim_active = false;
            audio_engine_set_volume_step(step);
            g_oled_dirty = true;
        } else if (ev == ENC_EVENT_PRESS_SHORT) {
            /* Kurzdruck schaltet zyklisch durch die Haupt-Anzeigen (1/4 .. 4/4) */
            g_home_page  = (uint8_t)((g_home_page + 1u) % num_pages);
            g_oled_dirty = true;
        } else if (ev == ENC_EVENT_PRESS_LONG) {
            /* Langdruck oeffnet das Einstellmenue */
            menu_transition(MENU_STATE_MAIN, false);
        }
        return;
    }

    if (g_state == MENU_STATE_PINOUT) {
        if (ev == ENC_EVENT_CW) {
            g_pinout_page = (uint8_t)((g_pinout_page + 1u) % 5u);
            g_oled_dirty  = true;
        } else if (ev == ENC_EVENT_CCW) {
            g_pinout_page = (g_pinout_page == 0u) ? 4u : (uint8_t)(g_pinout_page - 1u);
            g_oled_dirty  = true;
        } else if (ev == ENC_EVENT_PRESS_SHORT || ev == ENC_EVENT_PRESS_LONG) {
            menu_go_back(false);
        }
        return;
    }

    if (g_state == MENU_STATE_CREDITS) {
        if (ev == ENC_EVENT_CW || ev == ENC_EVENT_CCW) {
            g_credits_page ^= 1u;
            g_oled_dirty    = true;
        } else if (ev == ENC_EVENT_PRESS_SHORT || ev == ENC_EVENT_PRESS_LONG) {
            menu_go_back(false);
        }
        return;
    }

    if (g_state == MENU_STATE_EVENTS) {
        const uint32_t total = event_log_count();
        if (total > OLED_VISIBLE_ROWS) {
            const uint8_t max_scroll = (uint8_t)(total - OLED_VISIBLE_ROWS);
            if (ev == ENC_EVENT_CW) {
                g_scroll     = (g_scroll >= max_scroll) ? 0u : (uint8_t)(g_scroll + 1u);
                g_oled_dirty = true;
            } else if (ev == ENC_EVENT_CCW) {
                g_scroll     = (g_scroll == 0u) ? max_scroll : (uint8_t)(g_scroll - 1u);
                g_oled_dirty = true;
            }
        }
        if (ev == ENC_EVENT_PRESS_SHORT || ev == ENC_EVENT_PRESS_LONG) {
            menu_go_back(false);
        }
        return;
    }

    if (g_edit.title) {
        if (ev == ENC_EVENT_CW || ev == ENC_EVENT_CCW) {
            g_edit.value = ui_next(&g_edit, g_edit.value, ev == ENC_EVENT_CW ? 1 : -1);
        } else if (ev == ENC_EVENT_PRESS_SHORT || ev == ENC_EVENT_PRESS_LONG) {
            if (ev == ENC_EVENT_PRESS_SHORT && g_edit.value != g_edit.original) {
                uint8_t idx = gui_item(g_state, g_cursor);
                // Do not overwrite an intervening change from another control.
                ui_choice_t live = menu_parameter(g_state, idx);
                if (live.title && live.original == g_edit.original && live.kind == g_edit.kind &&
                    live.min == g_edit.min && live.max == g_edit.max && live.count == g_edit.count)
                {
                    menu_activate_item(idx, false, g_edit.value);
                    // An option above the active row may have appeared or disappeared.
                    for (uint8_t r = 0; r < gui_count(g_state); ++r)
                        if (gui_item(g_state, r) == idx) { g_cursor = r; break; }
                }
            }
            g_edit = (ui_choice_t){0};
        }
        g_oled_dirty = true;
        return;
    }

    const uint8_t count = option_count(g_state);
    if (ev == ENC_EVENT_CW && count > 0u) {
        g_cursor     = (uint8_t)((g_cursor + 1u) % count);
        g_oled_dirty = true;
    } else if (ev == ENC_EVENT_CCW && count > 0u) {
        g_cursor     = (g_cursor == 0u) ? (uint8_t)(count - 1u) : (uint8_t)(g_cursor - 1u);
        g_oled_dirty = true;
    } else if (ev == ENC_EVENT_PRESS_SHORT) {
        const uint8_t idx = gui_item(g_state, g_cursor);
        g_edit = menu_parameter(g_state, idx);
        if (!g_edit.title) {
            // A dedicated list is already a choice screen. Confirming its
            // active row should not restart the DAC or reset input lock.
            if (is_option_list(g_state) && g_state != MENU_STATE_SIGGEN_PARAMS &&
                g_cursor == current_row(g_state))
                menu_go_back(false);
            else
                menu_activate_item(idx, false, 0);
        }
        g_oled_dirty = true;
    } else if (ev == ENC_EVENT_PRESS_LONG) {
        menu_go_back(false);
    }
}

/* ============================================================================
 * USART Command Handling (Synchronized with Encoder State Machine)
 * ============================================================================ */
static void handle_uart_cmd(const uart_cmd_t *cmd) {
    if (cmd->id == UART_CMD_TCXO_RESCAN || (cmd->id == UART_CMD_SET_CLK_MODE &&
        cmd->arg.clk_mode != DSPMAX_CLK_ASYNC_VCXO)) {
        printf("Legacy clock option unavailable. Select clk src int, bclk or extmclk.\n");
        return;
    }
    if (cmd->id == UART_CMD_SET_MCLK_OUT || cmd->id == UART_CMD_SET_VCXO_BW || cmd->id == UART_CMD_SET_AUTO_FS) {
        dspmax_runtime_config_t cfg;
        audio_engine_get_config(&cfg);
        if (cmd->id == UART_CMD_SET_MCLK_OUT ? !gp13_available(&cfg) : cfg.input_source == DSPMAX_INPUT_SIGGEN) {
            printf("Clock option inactive for this input or DAC.\n");
            return;
        }
    }
    if (word_sync_menu()) {
        switch (cmd->id) {
        case UART_CMD_SET_FS: case UART_CMD_SET_AUTO_FS:
        case UART_CMD_SET_CLK_MODE: case UART_CMD_SET_VCXO_BW: case UART_CMD_SET_MCLK_OUT:
        case UART_CMD_TCXO_RESCAN:
            printf("Sync: select clk src int first.\n");
            return;
        default: break;
        }
    }
    switch (cmd->id) {
        case UART_CMD_HELP:
            uart_parser_print_help();
            break;
        case UART_CMD_MENU:
            menu_transition(MENU_STATE_MAIN, true);
            break;
        case UART_CMD_BACK:
            menu_go_back(true);
            break;
        case UART_CMD_EXIT:
            menu_transition(MENU_STATE_IDLE, true);
            break;
        case UART_CMD_STATUS:
            print_uart_status();
            break;
        case UART_CMD_PERF: {
            perf_diag_print_uart();
            static tx_observation_t history[TX_TRACE_DEPTH];
            const unsigned n = audio_engine_tx_history(history);
            for (unsigned i = 0; i < n; ++i) {
                const tx_observation_t *e = &history[i];
                printf("TX t=%lluus reason=%u stallSM=0x%x slot=%u left=%u/%u age=%luus ui=%u\n",
                       (unsigned long long)e->at_us, e->reason, e->stalled_sms, e->slot,
                       e->remaining, e->inverse_remaining, (unsigned long)e->progress_age_us, e->in_ui);
            }
            break;
        }
        case UART_CMD_PERF_RESET:
            perf_diag_reset();
            printf("OK: RT-01 performance stats reset.\n");
            break;
        case UART_CMD_PINOUT:
            print_uart_pinout();
            break;
        case UART_CMD_LOG:
            event_log_clear_alert();
            event_log_print_uart();
            g_oled_dirty = true;
            break;
        case UART_CMD_SAVE_CFG:
            do_save_config();
            break;
        case UART_CMD_FACTORY_RESET:
            do_factory_reset();
            break;
        case UART_CMD_MENU_DIGIT:
            g_edit = (ui_choice_t){0};
            g_oled_dirty = true;
            if (g_state == MENU_STATE_IDLE) {
                printf("Note: Enter 'menu' first or use a direct command ('help').\n");
            } else if (cmd->arg.digit == 0u) {
                menu_go_back(true);
            } else {
                const uint8_t idx = (uint8_t)(cmd->arg.digit - 1u);
                const bool dynamic = uart_dynamic_rows(g_state);
                const uint8_t count = dynamic ? gui_count(g_state) : menu_item_count(g_state);
                if (idx < (uint8_t)(count - 1u)) {
                    menu_activate_item(dynamic ? gui_item(g_state, idx) : idx, true, 0);
                }
            }
            break;
        case UART_CMD_SET_INPUT:
            audio_engine_set_input(cmd->arg.input_src);
            printf("OK: Input = %s\n", input_name(cmd->arg.input_src));
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_FILTER:
            audio_engine_set_filter(cmd->arg.filter_mode);
            printf("OK: Filter = %s\n", filter_short(cmd->arg.filter_mode));
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_OSR:
            apply_osr_with_feedback(cmd->arg.osr);
            break;
        case UART_CMD_SET_DAC:
            if (cmd->dac_profile && cmd->dac_bck != BCK_AUTO && word_sync_menu()) {
                printf("BCK selection requires INT PLL. Sync uses stopped BCK.\n");
                break;
            }
            if (cmd->arg.dac_mode != dac_format_for(cmd->arg.dac_mode)->normal &&
                (!word_sync_menu() || !dac_is_multibit_no_mclk(cmd->dac_profile))) {
                printf("Balanced requires a compatible DAC and BCLK or MCLK Sync.\n");
                break;
            }
            if (cmd->dac_profile) {
                audio_engine_set_dac_profile(cmd->arg.dac_mode, cmd->dac_profile, cmd->dac_bck);
                printf("OK: %s / %s\n", dac_profiles[cmd->dac_profile].name, dac_short(cmd->arg.dac_mode));
                g_oled_dirty = true;
            } else {
                apply_dac_with_feedback(cmd->arg.dac_mode);
            }
            if (g_state == MENU_STATE_DAC) menu_transition(MENU_STATE_DAC, false);
            break;
        case UART_CMD_SET_BITS:
            apply_bits_with_feedback(cmd->arg.bits);
            break;
        case UART_CMD_SET_DITHER:
            apply_dither_with_feedback(cmd->arg.dither);
            break;
        case UART_CMD_SET_SHAPER:
            apply_shaper_with_feedback(cmd->arg.shaper);
            break;
        case UART_CMD_SET_HDCD:
            audio_engine_set_hdcd_mode(cmd->arg.hdcd_mode);
            printf("OK: HDCD = %s\n", hdcd_short(cmd->arg.hdcd_mode));
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_DEEMPH:
            audio_engine_set_deemph_mode(cmd->arg.deemph_mode);
            printf("OK: De-Emphasis = %s\n", deemph_short(cmd->arg.deemph_mode));
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_PHASE:
            audio_engine_set_invert_phase(cmd->arg.flag);
            printf("OK: Phase = %s\n", cmd->arg.flag ? "180 deg INV" : "0 deg");
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_DC_BLOCK:
            audio_engine_set_dc_blocker(cmd->arg.flag);
            printf("OK: DC Blocker = %s\n", cmd->arg.flag ? "ON" : "OFF");
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_CROSSFEED:
            audio_engine_set_crossfeed(cmd->arg.flag);
            printf("OK: Crossfeed = %s\n", cmd->arg.flag ? "ON" : "OFF");
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_METER:
            audio_engine_set_meter_mode(cmd->arg.meter_mode);
            printf("OK: Meter = %s\n", cmd->arg.meter_mode == DSPMAX_METER_SPECTRUM ? "Spectrum" : "VU");
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_SLEW:
            apply_slew_with_feedback(cmd->arg.flag);
            break;
        case UART_CMD_SET_DEM:
            apply_dem_with_feedback(cmd->arg.dem_mode);
            break;
        case UART_CMD_SET_DEM_SPREAD:
            apply_dem_spread_with_feedback(cmd->arg.dem_spread);
            break;
        case UART_CMD_SET_FS: {
            audio_engine_set_sample_rate(cmd->arg.fs_hz);
            dspmax_runtime_config_t after;
            audio_engine_get_config(&after);
            printf("OK: Sample Rate = %lu Hz (OSR = %ux, Clock = %s)\n",
                   (unsigned long)after.sample_rate_hz,
                   (unsigned)after.osr_factor,
                   clk_src_short(after.clk_source));
            g_oled_dirty = true;
            break;
        }
        case UART_CMD_SET_AUTO_FS:
            audio_engine_set_auto_fs(cmd->arg.flag);
            printf("OK: Auto-Fs = %s\n", cmd->arg.flag ? "ON" : "OFF");
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_CLK_MODE:
            audio_engine_set_clk_mode(cmd->arg.clk_mode);
            printf("OK: Clock Mode = %s\n",
                   (cmd->arg.clk_mode == DSPMAX_CLK_SYNC_SLAVE)
                       ? "Fixed (old)" : "ASYNC (Soft-VCXO)");
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_CLK_SOURCE: {
            dspmax_runtime_config_t cfg;
            audio_engine_get_config(&cfg);
            if (!clock_source_allowed(&cfg, cmd->arg.clk_source)) {
                printf("Use clk src int, or bclk/extmclk with I2S and a compatible DAC.\n");
                break;
            }
            audio_engine_set_clk_source(cmd->arg.clk_source);
            menu_transition(MENU_STATE_IDLE, false);
            printf("OK: Clock Source = %s\n", clk_src_short(cmd->arg.clk_source));
            g_oled_dirty = true;
            break;
        }
        case UART_CMD_SET_VCXO_BW:
            audio_engine_set_vcxo_bw(cmd->arg.vcxo_bw);
            printf("OK: VCXO Bandwidth = %s\n", vcxo_bw_short(cmd->arg.vcxo_bw));
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_MCLK_OUT:
            audio_engine_set_mclk_out(cmd->arg.flag);
            printf("OK: MCLK Output GP13 = %s\n", cmd->arg.flag ? "ON" : "OFF");
            g_oled_dirty = true;
            break;
        case UART_CMD_PROFILE:
            if (audio_engine_set_profile((uint8_t)cmd->arg.fifo_frames))
                printf("OK: %s\n", profile_name(cmd->arg.fifo_frames));
            break;
        case UART_CMD_SET_FIFO_TARGET:
            if (audio_engine_set_fifo_target(cmd->arg.fifo_frames)) {
                audio_engine_status_t st;
                audio_engine_get_status(&st);
                printf("OK: RX-FIFO = %u frames (latency ~%.2f ms)\n",
                       (unsigned)cmd->arg.fifo_frames, (double)st.latency_ms);
            }
            g_oled_dirty = true;
            break;
        case UART_CMD_TCXO_RESCAN: {
            const bool ok = audio_engine_rescan_tcxo();
            audio_engine_status_t st;
            audio_engine_get_status(&st);
            printf("TCXO Re-Scan: %s (%lu kHz)\n",
                   ok ? "EXT TCXO OK" : "Int-PLL active",
                   (unsigned long)st.measured_tcxo_khz);
            g_oled_dirty = true;
            break;
        }
        case UART_CMD_SET_VOL_STEP:
            g_vol_dim_active = false;
            audio_engine_set_volume_step(cmd->arg.vol_step);
            printf("OK: Volume = %u%% (%.1f dB)\n",
                   (unsigned)audio_engine_get_volume_step(),
                   (double)audio_engine_get_volume_db());
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_VOL_DB:
            g_vol_dim_active = false;
            audio_engine_set_volume_db(cmd->arg.fval);
            printf("OK: Volume = %u%% (%.1f dB)\n",
                   (unsigned)audio_engine_get_volume_step(),
                   (double)audio_engine_get_volume_db());
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_VOL_CURVE:
            audio_engine_set_vol_curve(cmd->arg.vol_curve);
            printf("OK: Volume Curve = %s (%.1f dB @ %u%%)\n",
                   vol_curve_short(cmd->arg.vol_curve),
                   (double)audio_engine_get_volume_db(),
                   (unsigned)audio_engine_get_volume_step());
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_VOL_POT:
            audio_engine_set_vol_pot_enabled(cmd->arg.flag);
            if (g_vol_pot) {
                volume_pot_set_enabled(g_vol_pot, cmd->arg.flag);
            }
            printf("OK: Volume Source = %s\n", cmd->arg.flag ? "Pot+Encoder" : "Encoder Only");
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_VOL_FILTER:
            audio_engine_set_vol_pot_filter(cmd->arg.pot_filter);
            if (g_vol_pot) {
                volume_pot_set_filter_mode(g_vol_pot, (uint8_t)cmd->arg.pot_filter);
            }
            printf("OK: Pot Filter = %s\n", pot_flt_short(cmd->arg.pot_filter));
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_VOL_RAMP:
            if (audio_engine_set_vol_ramp_ms(cmd->arg.vol_ramp_ms)) {
                printf("OK: Volume Ramp = %u ms\n", (unsigned)cmd->arg.vol_ramp_ms);
            }
            g_oled_dirty = true;
            break;
        case UART_CMD_POT_CAL:
            if (!g_vol_pot) {
                printf("No ADC pot initialized.\n");
                break;
            }
            if (cmd->arg.pot_op == 1u) {
                printf("%s (min=%.0f)\n",
                       volume_pot_cal_min(g_vol_pot) ? "OK: Pot MIN calibrated" : "Error: MIN too close to MAX",
                       (double)g_vol_pot->cal_min_raw);
            } else if (cmd->arg.pot_op == 2u) {
                printf("%s (max=%.0f)\n",
                       volume_pot_cal_max(g_vol_pot) ? "OK: Pot MAX calibrated" : "Error: MAX too close to MIN",
                       (double)g_vol_pot->cal_max_raw);
            } else if (cmd->arg.pot_op == 3u) {
                printf("%s (gamma=%.3f)\n",
                       volume_pot_cal_mid(g_vol_pot) ? "OK: Pot MID calibrated" : "Error: set pot near 50%%",
                       (double)g_vol_pot->curve_gamma);
            } else if (cmd->arg.pot_op == 4u) {
                volume_pot_cal_reset(g_vol_pot);
                printf("OK: Pot calibration reset to default.\n");
            }
            printf("  Pot ADC2: raw=%.0f | min=%.0f | max=%.0f | gamma=%.3f | step=%u%%\n",
                   (double)g_vol_pot->ema_raw,
                   (double)g_vol_pot->cal_min_raw,
                   (double)g_vol_pot->cal_max_raw,
                   (double)g_vol_pot->curve_gamma,
                   (unsigned)g_vol_pot->current_step);
            if (g_vol_pot->enabled) {
                audio_engine_set_volume_step(volume_pot_get_step(g_vol_pot));
            }
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_MUTE:
            audio_engine_set_mute(cmd->arg.flag);
            printf("OK: Soft-Mute = %s\n", cmd->arg.flag ? "ON" : "OFF");
            g_oled_dirty = true;
            break;
        case UART_CMD_SET_DIAG:
            g_diag_enabled = cmd->arg.flag;
            printf("OK: Diagnostics log = %s\n", g_diag_enabled ? "ON" : "OFF");
            break;
        case UART_CMD_GEN_WAVE:
            if (cmd->arg.gen_wave != SIGGEN_WAVE_OFF) {
                g_siggen_last_wave = cmd->arg.gen_wave;
            }
            audio_engine_set_siggen_wave(cmd->arg.gen_wave);
            printf("OK: SigGen = %s\n", siggen_wave_short(cmd->arg.gen_wave));
            g_oled_dirty = true;
            break;
        case UART_CMD_GEN_FREQ:
            audio_engine_set_siggen_freq(cmd->arg.fval);
            printf("OK: SigGen Freq = %.1f Hz\n", (double)cmd->arg.fval);
            g_oled_dirty = true;
            break;
        case UART_CMD_GEN_LEVEL:
            audio_engine_set_siggen_level_db(cmd->arg.fval);
            printf("OK: SigGen Level = %.1f dBFS\n", (double)cmd->arg.fval);
            g_oled_dirty = true;
            break;
        case UART_CMD_GEN_CH:
            audio_engine_set_siggen_channel(cmd->arg.gen_ch);
            printf("OK: SigGen Ch = %s\n", siggen_ch_short(cmd->arg.gen_ch));
            g_oled_dirty = true;
            break;
        case UART_CMD_UNKNOWN:
            printf("Unknown command: '%s' ('help' for overview)\n", cmd->raw_line);
            break;
        default:
            break;
    }
}

/* ============================================================================
 * Public API
 * ============================================================================ */
void ui_menu_init(oled_t *oled, rotary_encoder_t *enc,
                  volume_pot_t *vol_pot, uart_parser_t *uart) {
    g_oled               = oled;
    g_enc                = enc;
    g_vol_pot            = vol_pot;
    g_uart               = uart;
    g_state              = MENU_STATE_IDLE;
    g_cursor             = 0u;
    g_scroll             = 0u;
    g_home_page          = 0u;
    g_edit = (ui_choice_t){0};
    g_main_row = 0;
    g_oled_dirty         = true;
    g_oled_dimmed        = false;
    g_last_activity_ms   = to_ms_since_boot(get_absolute_time());
    g_next_orbit_ms      = g_last_activity_ms + 45000u;
    g_orbit_step         = 0u;
    g_next_oled_refresh  = make_timeout_time_ms(250);
    g_next_uart_diag     = make_timeout_time_ms(2000);
    g_ui_initialized     = true;
    ui_display_apply_brightness();
    oled_render_now();
}

void ui_menu_poll(void) {
    if (!g_ui_initialized) {
        return;
    }

#if DSPMAX_CLOCK_MHZ == 512 && DSPMAX_ENABLE_PERF_DIAG
    // Keep normal OLED work in the benchmark, freeze control inputs and persistence.
    extern volatile uint32_t lab_result[20];
    if (lab_result[0] == 1 || lab_result[0] == 2) goto refresh_display;
#endif
    /* 0. Non-time-critical control task: Auto-Fs detection & TCXO family switch */
    if (audio_engine_poll_control()) {
        if (g_state == MENU_STATE_OSR) g_cursor = current_row(g_state);
        if (g_state == MENU_STATE_AUDIO_OPTS) {
            g_edit = (ui_choice_t){0};
            if (g_cursor >= gui_count(g_state)) g_cursor = 0;
        }
        if (g_edit.title && (g_edit.kind == UI_RATE || g_edit.kind == UI_FREQ))
            g_edit = (ui_choice_t){0};
        dspmax_runtime_config_t cfg;
        audio_engine_status_t   st;
        audio_engine_get_config(&cfg);
        audio_engine_get_status(&st);
        printf("[Auto-Fs] %lu Hz | OSR=%ux | Clock=%s | Latency=%.2f ms\n",
               (unsigned long)cfg.sample_rate_hz,
               (unsigned)cfg.osr_factor,
               clk_src_short(cfg.clk_source),
               (double)st.latency_ms);
        g_oled_dirty = true;
    }

    static bool previous_ready;
    const bool ready = audio_engine_sync_ready();
    if (ready != previous_ready) {
        previous_ready = ready;
        g_oled_dirty = true;
    }

    /* 1a. Poll menu rotary encoder + pushbutton */
    if (g_enc) {
        rotary_encoder_set_long_press_ms(g_enc, menu_long_press_ms());
        rotary_event_t ev = rotary_encoder_poll(g_enc);
        if (ev != ENC_EVENT_NONE) {
            ui_display_wake();
#if DSPMAX_ENABLE_PERF_DIAG
            g_perf_diag.in_ui = true;
#endif
            handle_encoder_event(ev);
#if DSPMAX_ENABLE_PERF_DIAG
            g_perf_diag.in_ui = false;
#endif
        }
    }

    /* 1b. Poll 10k linear potentiometer (ADC2) when enabled */
    if (g_vol_pot) {
        uint8_t step = 0u;
        if (volume_pot_poll(g_vol_pot, &step)) {
            if (g_edit.kind == UI_VOLUME) g_edit = (ui_choice_t){0};
            ui_display_wake();
            g_vol_dim_active = false;
            audio_engine_set_volume_step(step);
            g_oled_dirty = true;
        }
    }

    /* 2. USART-Parser abfragen */
    if (g_uart) {
        uart_cmd_t cmd;
        if (uart_parser_poll(g_uart, &cmd)) {
            ui_display_wake();
#if DSPMAX_ENABLE_PERF_DIAG
            g_perf_diag.in_ui = true;
#endif
            handle_uart_cmd(&cmd);
#if DSPMAX_ENABLE_PERF_DIAG
            g_perf_diag.in_ui = false;
#endif
            if (g_state == MENU_STATE_OSR && g_cursor >= option_count(g_state))
                g_cursor = current_row(g_state);
        }
    }

#if DSPMAX_CLOCK_MHZ == 512 && DSPMAX_ENABLE_PERF_DIAG
refresh_display:
#endif
    /* 2b. Display Auto-Dim & 2D-Pixel-Shift Burn-In-Schutz */
    ui_display_poll_power_and_burnin();

    /* 3. OLED bei Aenderung sofort, auf SSD1322 Seite 1/5 & 2/5 mit ~30 Hz (VU+FFT), sonst 250 ms (SSD1309-Menues 500 ms) */
    if (g_oled && g_oled->present) {
        if (g_oled_dirty || time_reached(g_next_oled_refresh)) {
            const uint32_t period_ms = (OLED_WIDTH == 256u && g_state == MENU_STATE_IDLE && g_home_page <= 1u)
                                           ? 33u : (OLED_WIDTH == 128u && g_state != MENU_STATE_IDLE ? 500u : 250u);
            g_next_oled_refresh = make_timeout_time_ms(period_ms);
#if DSPMAX_ENABLE_PERF_DIAG
            g_perf_diag.in_ui = true;
#endif
            oled_render_now();
#if DSPMAX_ENABLE_PERF_DIAG
            g_perf_diag.in_ui = false;
#endif
        }
    }

    /* 4. Optionales periodisches UART-Diagnose-Log */
    if (g_diag_enabled && time_reached(g_next_uart_diag)) {
        g_next_uart_diag = make_timeout_time_ms(2000);
        audio_engine_status_t st;
        audio_engine_get_status(&st);
        printf("[DSPMax] %s | DMA_RX=%lu/%u | VCXO=%.2f ppm | UR=%lu OR=%lu\n",
               st.rx_locked ? "LOCKED" : "WAIT",
               (unsigned long)st.dma_rx_level,
               (unsigned)st.dma_rx_capacity,
               (double)st.vcxo_trim_ppm,
               (unsigned long)st.dma_rx_underruns,
               (unsigned long)st.dma_rx_overruns);
    }
}
