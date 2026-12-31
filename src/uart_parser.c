/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax - Nicht-blockierender USART-Zeilenempfaenger & Befehls-Parser
 *
 * Befehlsarchitektur (Case-Insensitive, Leerzeichen-getrennt):
 *   menu | back | exit | help | status
 *   input  <i2s | spdif | siggen>
 *   filter <reference | audiophile>
 *   osr    <1 | 2 | 4 | 8>
 *   dac    <bb24 | bb20 | bb18 | bb16 | tda1387 | tda1541_sim | tda1541_bal | tda1540 | tda1541_staggered>
 *   bits   <14 | 16 | 18 | 20 | 24>
 *   dither <on | off>
 *   shaper <0 | 1 | 2>
 *   slew   <off | lim>
 *   dem    <off | 1/8 | 1/4 | 1/2 | 1x | 2x | 3x> | dem spread <off | sin | cos>
 *   fs     <44100 | 48000 | 88200 | 96000 | 176400 | 192000> | fs auto <on | off>
 *   clk src <int | bclk | extmclk>
 *   vol    <0..100 | -80..0dB | max | dim | mute>
 *   mute   <on | off>
 *   diag   <on | off>
 *   gen    <off | sine | sweep | white | impulse | square | imd | jtest>
 *   gen    freq <Hz> | gen level <dBFS> | gen ch <both | left | right | invert>
 *   0..9   (Kurz-Auswahl innerhalb der Bedienmenue-Statemachine)
 * ============================================================================ */

#include "uart_parser.h"
#include "filter_profiles.h"
#include "dac_format.h"
#include <stdio.h>
#include <string.h>
#include <ctype.h>
#include <stdlib.h>
#include <math.h>
#include "pico/stdlib.h"

typedef struct {
    const char *key;
    int         val;
} cmd_map_entry_t;

static void str_to_lower(char *s) {
    while (*s) {
        *s = (char)tolower((unsigned char)*s);
        ++s;
    }
}

static bool lookup_map(const cmd_map_entry_t *tbl, size_t count, const char *tok, int *out_val) {
    for (size_t i = 0u; i < count; ++i) {
        if (strcmp(tok, tbl[i].key) == 0) {
            *out_val = tbl[i].val;
            return true;
        }
    }
    return false;
}

static bool parse_on_off(const char *arg, bool *out_flag) {
    static const cmd_map_entry_t k_bool_map[] = {
        { "on", 1 }, { "1", 1 }, { "true",  1 },
        { "off", 0 }, { "0", 0 }, { "false", 0 }
    };
    int v = 0;
    if (!lookup_map(k_bool_map, sizeof(k_bool_map) / sizeof(k_bool_map[0]), arg, &v)) {
        return false;
    }
    *out_flag = (v != 0);
    return true;
}

/* Striktes Float-Parsing: weist NaN/Inf und unerlaubte Suffixe ab */
static bool parse_strict_float(const char *s, const char *opt_suffix, float *out_val) {
    char *endp = NULL;
    float v = strtof(s, &endp);
    if (endp == s || !isfinite(v)) {
        return false;
    }
    if (*endp != '\0' && (opt_suffix == NULL || strcmp(endp, opt_suffix) != 0)) {
        return false;
    }
    *out_val = v;
    return true;
}

/* Striktes Ganzzahl-Parsing: weist leere oder unerlaubt angehaengte Strings ab */
static bool parse_strict_long(const char *s, const char *opt_suffix, long *out_val) {
    char *endp = NULL;
    long v = strtol(s, &endp, 10);
    if (endp == s) {
        return false;
    }
    if (*endp != '\0' && (opt_suffix == NULL || strcmp(endp, opt_suffix) != 0)) {
        return false;
    }
    *out_val = v;
    return true;
}

static bool parse_vol_cmd(const char *tok2, const char *tok3, uart_cmd_t *cmd) {
    if (strcmp(tok2, "curve") == 0 && tok3 != NULL) {
        static const cmd_map_entry_t k_curve_map[] = {
            { "perc", DSPMAX_VOL_CURVE_PERC }, { "perceptual", DSPMAX_VOL_CURVE_PERC },
            { "log",  DSPMAX_VOL_CURVE_LOG  }, { "logarithmic", DSPMAX_VOL_CURVE_LOG },
            { "lin",  DSPMAX_VOL_CURVE_LIN  }, { "linear",     DSPMAX_VOL_CURVE_LIN  }
        };
        int v = 0;
        if (lookup_map(k_curve_map, sizeof(k_curve_map) / sizeof(k_curve_map[0]), tok3, &v)) {
            cmd->id            = UART_CMD_SET_VOL_CURVE;
            cmd->arg.vol_curve = (dspmax_vol_curve_t)v;
            return true;
        }
        return false;
    }
    if (strcmp(tok2, "pot") == 0 && tok3 != NULL && parse_on_off(tok3, &cmd->arg.flag)) {
        cmd->id = UART_CMD_SET_VOL_POT;
        return true;
    }
    if ((strcmp(tok2, "filter") == 0 || strcmp(tok2, "flt") == 0) && tok3 != NULL) {
        static const cmd_map_entry_t k_flt_map[] = {
            { "off",   DSPMAX_POT_FLT_OFF   }, { "0", DSPMAX_POT_FLT_OFF   },
            { "med",   DSPMAX_POT_FLT_MED   }, { "medium", DSPMAX_POT_FLT_MED }, { "1", DSPMAX_POT_FLT_MED },
            { "steep", DSPMAX_POT_FLT_STEEP }, { "high", DSPMAX_POT_FLT_STEEP   }, { "2", DSPMAX_POT_FLT_STEEP }
        };
        int v = 0;
        if (lookup_map(k_flt_map, sizeof(k_flt_map) / sizeof(k_flt_map[0]), tok3, &v)) {
            cmd->id             = UART_CMD_SET_VOL_FILTER;
            cmd->arg.pot_filter = (dspmax_pot_flt_t)v;
            return true;
        }
        return false;
    }
    if (strcmp(tok2, "ramp") == 0 && tok3 != NULL) {
        long ms = 0;
        if (parse_strict_long(tok3, "ms", &ms) && (ms == 12 || ms == 25 || ms == 50)) {
            cmd->id              = UART_CMD_SET_VOL_RAMP;
            cmd->arg.vol_ramp_ms = (uint8_t)ms;
            return true;
        }
        return false;
    }
    if (strcmp(tok2, "max") == 0 || strcmp(tok2, "bypass") == 0 || strcmp(tok2, "0db") == 0) {
        cmd->id           = UART_CMD_SET_VOL_STEP;
        cmd->arg.vol_step = DSPMAX_VOL_STEPS_MAX;
        return true;
    }
    if (strcmp(tok2, "dim") == 0) {
        cmd->id           = UART_CMD_SET_VOL_STEP;
        cmd->arg.vol_step = DSPMAX_VOL_DIM_STEP;
        return true;
    }
    if (strcmp(tok2, "mute") == 0 || strcmp(tok2, "min") == 0) {
        cmd->id           = UART_CMD_SET_VOL_STEP;
        cmd->arg.vol_step = 0u;
        return true;
    }
    if (tok2[0] == '-') {
        float db = 0.0f;
        if (parse_strict_float(tok2, "db", &db) && db <= 0.0f && db >= DSPMAX_VOL_MIN_DB) {
            cmd->id       = UART_CMD_SET_VOL_DB;
            cmd->arg.fval = db;
            return true;
        }
        return false;
    }
    long step = 0;
    if (parse_strict_long(tok2, "%", &step) && step >= 0 && step <= (long)DSPMAX_VOL_STEPS_MAX) {
        cmd->id           = UART_CMD_SET_VOL_STEP;
        cmd->arg.vol_step = (uint8_t)step;
        return true;
    }
    return false;
}

static bool parse_dem_cmd(const char *tok2, const char *tok3, uart_cmd_t *cmd) {
    static const cmd_map_entry_t k_dem_map[] = {
        { "off",  DSPMAX_DEM_OFF }, { "0", DSPMAX_DEM_OFF },
        { "2x",   DSPMAX_DEM_2X  }, { "2", DSPMAX_DEM_2X  },
        { "4x",   DSPMAX_DEM_4X  }, { "4", DSPMAX_DEM_4X  },
        { "6x",   DSPMAX_DEM_6X  }, { "6", DSPMAX_DEM_6X  },
        { "8x",   DSPMAX_DEM_8X  }, { "8", DSPMAX_DEM_8X  }
    };
    static const cmd_map_entry_t k_spread_map[] = {
        { "off",  DSPMAX_DEM_SPREAD_OFF  }, { "sync", DSPMAX_DEM_SPREAD_OFF  }, { "0", DSPMAX_DEM_SPREAD_OFF  },
        { "3%",   DSPMAX_DEM_SPREAD_3PCT }, { "3",    DSPMAX_DEM_SPREAD_3PCT }, { "on", DSPMAX_DEM_SPREAD_3PCT }, { "1", DSPMAX_DEM_SPREAD_3PCT },
        { "5%",   DSPMAX_DEM_SPREAD_5PCT }, { "5",    DSPMAX_DEM_SPREAD_5PCT }, { "2",  DSPMAX_DEM_SPREAD_5PCT }
    };

    int v = 0;
    if (lookup_map(k_dem_map, sizeof(k_dem_map) / sizeof(k_dem_map[0]), tok2, &v)) {
        cmd->id           = UART_CMD_SET_DEM;
        cmd->arg.dem_mode = (dspmax_dem_mode_t)v;
        return true;
    }
    if (strcmp(tok2, "spread") == 0 && tok3 != NULL &&
        lookup_map(k_spread_map, sizeof(k_spread_map) / sizeof(k_spread_map[0]), tok3, &v)) {
        cmd->id             = UART_CMD_SET_DEM_SPREAD;
        cmd->arg.dem_spread = (dspmax_dem_spread_t)v;
        return true;
    }
    return false;
}

static bool parse_gen_cmd(const char *tok2, const char *tok3, uart_cmd_t *cmd) {
    static const cmd_map_entry_t k_wave_map[] = {
        { "off",     SIGGEN_WAVE_OFF     }, { "0",     SIGGEN_WAVE_OFF     },
        { "sine",    SIGGEN_WAVE_SINE    }, { "sinus", SIGGEN_WAVE_SINE    },
        { "sweep",   SIGGEN_WAVE_SWEEP   },
        { "white",   SIGGEN_WAVE_WHITE   }, { "noise", SIGGEN_WAVE_WHITE   },
        { "impulse", SIGGEN_WAVE_IMPULSE }, { "dirac", SIGGEN_WAVE_IMPULSE },
        { "square",  SIGGEN_WAVE_SQUARE  }, { "rect",  SIGGEN_WAVE_SQUARE  },
        { "imd",     SIGGEN_WAVE_IMD     },
        { "jtest",   SIGGEN_WAVE_JTEST   }
    };
    static const cmd_map_entry_t k_ch_map[] = {
        { "both",   SIGGEN_CH_BOTH   }, { "lr",  SIGGEN_CH_BOTH   },
        { "left",   SIGGEN_CH_LEFT   }, { "l",   SIGGEN_CH_LEFT   },
        { "right",  SIGGEN_CH_RIGHT  }, { "r",   SIGGEN_CH_RIGHT  },
        { "invert", SIGGEN_CH_INVERT }, { "inv", SIGGEN_CH_INVERT }
    };

    int v = 0;
    if (lookup_map(k_wave_map, sizeof(k_wave_map) / sizeof(k_wave_map[0]), tok2, &v)) {
        cmd->id           = UART_CMD_GEN_WAVE;
        cmd->arg.gen_wave = (siggen_wave_t)v;
        return true;
    }
    if ((strcmp(tok2, "freq") == 0 || strcmp(tok2, "f") == 0) && tok3 != NULL) {
        float f = 0.0f;
        if (parse_strict_float(tok3, "hz", &f) && f >= 10.0f) {
            cmd->id       = UART_CMD_GEN_FREQ;
            cmd->arg.fval = f;
            return true;
        }
        return false;
    }
    if ((strcmp(tok2, "level") == 0 || strcmp(tok2, "db") == 0) && tok3 != NULL) {
        float db = 0.0f;
        if (parse_strict_float(tok3, "db", &db) && db <= 0.0f && db >= -120.0f) {
            cmd->id       = UART_CMD_GEN_LEVEL;
            cmd->arg.fval = db;
            return true;
        }
        return false;
    }
    if ((strcmp(tok2, "ch") == 0 || strcmp(tok2, "channel") == 0) && tok3 != NULL &&
        lookup_map(k_ch_map, sizeof(k_ch_map) / sizeof(k_ch_map[0]), tok3, &v)) {
        cmd->id         = UART_CMD_GEN_CH;
        cmd->arg.gen_ch = (siggen_channel_t)v;
        return true;
    }
    return false;
}

/* Zerlegt eine abgeschlossene Eingabezeile in Befehl + Argument */
static void parse_line(const char *line, uart_cmd_t *cmd) {
    static const cmd_map_entry_t k_nav_map[] = {
        { "help", UART_CMD_HELP   }, { "?", UART_CMD_HELP   },
        { "menu", UART_CMD_MENU   }, { "m", UART_CMD_MENU   },
        { "back", UART_CMD_BACK   }, { "b", UART_CMD_BACK   },
        { "exit", UART_CMD_EXIT   }, { "q", UART_CMD_EXIT   },
        { "status", UART_CMD_STATUS }, { "s", UART_CMD_STATUS },
        { "pinout", UART_CMD_PINOUT }, { "pins", UART_CMD_PINOUT }, { "gpio", UART_CMD_PINOUT },
        { "log",    UART_CMD_LOG    }, { "events", UART_CMD_LOG  },
        { "save",   UART_CMD_SAVE_CFG },
        { "factory", UART_CMD_FACTORY_RESET }
    };
    static const cmd_map_entry_t k_input_map[] = {
        { "i2s",    DSPMAX_INPUT_I2S_SLAVE },
        { "spdif",  DSPMAX_INPUT_SPDIF     },
        { "siggen", DSPMAX_INPUT_SIGGEN    }, { "gen", DSPMAX_INPUT_SIGGEN }
    };
    static const cmd_map_entry_t k_osr_map[] = {
        { "1", DSPMAX_OSR_1X }, { "1x", DSPMAX_OSR_1X }, { "nos", DSPMAX_OSR_1X },
        { "2", DSPMAX_OSR_2X }, { "2x", DSPMAX_OSR_2X },
        { "4", DSPMAX_OSR_4X }, { "4x", DSPMAX_OSR_4X },
        { "8", DSPMAX_OSR_8X }, { "8x", DSPMAX_OSR_8X },
        { "16", DSPMAX_OSR_16X }, { "16x", DSPMAX_OSR_16X }
    };
    static const cmd_map_entry_t k_dac_map[] = {
        { "i2s_16",            DSPMAX_DAC_I2S_16          }, { "i2s16",          DSPMAX_DAC_I2S_16          },
        { "i2s_16_bal",        DSPMAX_DAC_I2S_16_BAL      }, { "i2s16_bal",      DSPMAX_DAC_I2S_16_BAL      }, { "i2s_bal",   DSPMAX_DAC_I2S_16_BAL },
        { "i2s_32",            DSPMAX_DAC_I2S_32          }, { "i2s32",          DSPMAX_DAC_I2S_32          }, { "i2s",       DSPMAX_DAC_I2S_32     },
        { "i2s_32_bal",        DSPMAX_DAC_I2S_32_BAL      }, { "i2s32_bal",      DSPMAX_DAC_I2S_32_BAL      },
        { "burrbrown_24",      DSPMAX_DAC_BURRBROWN_24    }, { "bb24",           DSPMAX_DAC_BURRBROWN_24    },
        { "burrbrown_24_bal",  DSPMAX_DAC_BURRBROWN_24_BAL}, { "bb24_bal",       DSPMAX_DAC_BURRBROWN_24_BAL},
        { "burrbrown_20",      DSPMAX_DAC_BURRBROWN_20    }, { "bb20",           DSPMAX_DAC_BURRBROWN_20    },
        { "burrbrown_20_bal",  DSPMAX_DAC_BURRBROWN_20_BAL}, { "bb20_bal",       DSPMAX_DAC_BURRBROWN_20_BAL},
        { "burrbrown_18",      DSPMAX_DAC_BURRBROWN_18    }, { "bb18",           DSPMAX_DAC_BURRBROWN_18    },
        { "burrbrown_18_bal",  DSPMAX_DAC_BURRBROWN_18_BAL}, { "bb18_bal",       DSPMAX_DAC_BURRBROWN_18_BAL},
        { "burrbrown_16",      DSPMAX_DAC_BURRBROWN_16    }, { "bb16",           DSPMAX_DAC_BURRBROWN_16    },
        { "burrbrown_16_bal",  DSPMAX_DAC_BURRBROWN_16_BAL}, { "bb16_bal",       DSPMAX_DAC_BURRBROWN_16_BAL},
        { "tda1541_sim",       DSPMAX_DAC_TDA1541_SIM     },
        { "tda1541_sim_bal",   DSPMAX_DAC_TDA1541_SIM_BAL }, { "tda1541_bal",    DSPMAX_DAC_TDA1541_SIM_BAL }, { "balanced",  DSPMAX_DAC_TDA1541_SIM_BAL },
        { "tda1541_staggered", DSPMAX_DAC_TDA1541_STAG    }, { "sony_staggered", DSPMAX_DAC_TDA1541_STAG    }, { "staggered", DSPMAX_DAC_TDA1541_STAG },
        { "tda1540_sim", DSPMAX_DAC_TDA1540 },
        { "tda1540_bal",       DSPMAX_DAC_TDA1540_BAL     }, { "tda1540_sim_bal",DSPMAX_DAC_TDA1540_BAL     }
    };
    static const cmd_map_entry_t k_shaper_map[] = {
        { "0", DSPMAX_SHAPER_OFF }, { "off", DSPMAX_SHAPER_OFF },
        { "1", DSPMAX_SHAPER_1ST }, { "1st", DSPMAX_SHAPER_1ST },
        { "2", DSPMAX_SHAPER_2ND }, { "2nd", DSPMAX_SHAPER_2ND },
        { "3", DSPMAX_SHAPER_3RD }, { "3rd", DSPMAX_SHAPER_3RD },
        { "4", DSPMAX_SHAPER_4TH }, { "4th", DSPMAX_SHAPER_4TH },
        { "5", DSPMAX_SHAPER_5TH }, { "5th", DSPMAX_SHAPER_5TH }, { "max", DSPMAX_SHAPER_5TH }
    };
    static const cmd_map_entry_t k_slew_map[] = {
        { "off", 0 }, { "max", 0 }, { "0", 0 },
        { "lim", 1 }, { "on",  1 }, { "1", 1 }
    };

    memset(cmd, 0, sizeof(*cmd));
    snprintf(cmd->raw_line, sizeof(cmd->raw_line), "%s", line);

    char work[UART_LINE_BUF_SIZE];
    snprintf(work, sizeof(work), "%s", line);
    str_to_lower(work);

    char *tok1 = strtok(work, " \t");
    if (!tok1) {
        cmd->id = UART_CMD_NONE;
        return;
    }
    char *tok2 = strtok(NULL, " \t");
    char *tok3 = strtok(NULL, " \t");

    /* Einzelne Ziffer ('0'..'9') fuer Menue-Navigation */
    if (tok2 == NULL && strlen(tok1) == 1u && tok1[0] >= '0' && tok1[0] <= '9') {
        cmd->id        = UART_CMD_MENU_DIGIT;
        cmd->arg.digit = (uint8_t)(tok1[0] - '0');
        return;
    }

    int val = 0;
    if (strcmp(tok1, "perf") == 0) {
        if (tok2 != NULL && (strcmp(tok2, "reset") == 0 || strcmp(tok2, "clear") == 0)) {
            cmd->id = UART_CMD_PERF_RESET;
            return;
        }
        if (tok2 == NULL) {
            cmd->id = UART_CMD_PERF;
            return;
        }
        cmd->id = UART_CMD_UNKNOWN;
        return;
    }
    if (lookup_map(k_nav_map, sizeof(k_nav_map) / sizeof(k_nav_map[0]), tok1, &val)) {
        cmd->id = (uart_cmd_id_t)val;
        return;
    }
    if (!tok2) {
        cmd->id = UART_CMD_UNKNOWN;
        return;
    }

    if (strcmp(tok1, "input") == 0 &&
        lookup_map(k_input_map, sizeof(k_input_map) / sizeof(k_input_map[0]), tok2, &val)) {
        cmd->id            = UART_CMD_SET_INPUT;
        cmd->arg.input_src = (dspmax_input_source_t)val;
        return;
    }
    if (strcmp(tok1, "filter") == 0) {
        if (strcmp(tok2, "sharp") == 0) tok2 = "reference";
        if (strcmp(tok2, "min_sharp") == 0 || strcmp(tok2, "sd_sharp") == 0 ||
            strcmp(tok2, "mp_fast") == 0) tok2 = "audiophile";
        for (size_t i = 0; i < FILTER_PROFILE_COUNT; ++i) {
            if (strcmp(tok2, filter_profiles[i].command) == 0) {
                cmd->id = UART_CMD_SET_FILTER;
                cmd->arg.filter_mode = filter_profiles[i].id;
                return;
            }
        }
        cmd->id = UART_CMD_UNKNOWN;
        return;
    }
    if (strcmp(tok1, "osr") == 0 &&
        lookup_map(k_osr_map, sizeof(k_osr_map) / sizeof(k_osr_map[0]), tok2, &val)) {
        cmd->id      = UART_CMD_SET_OSR;
        cmd->arg.osr = (uint8_t)val;
        return;
    }
    if (strcmp(tok1, "dac") == 0) {
        for (unsigned id = 1; id < DP_COUNT; ++id) {
            if (strcmp(tok2, dac_profiles[id].token)) continue;
            const dac_format_t *f = dac_format_for(dac_profiles[id].normal);
            bool balanced = tok3 && !strcmp(tok3, "bal");
            if (balanced && !dac_profile_matches(id, f->balanced)) {
                cmd->id = UART_CMD_UNKNOWN;
                return;
            }
            const char *clock = balanced ? strtok(NULL, " \t") : tok3;
            if (clock) {
                if (!dac_bck_selectable(id) || strtok(NULL, " \t")) {
                    cmd->id = UART_CMD_UNKNOWN;
                    return;
                }
                if (!strcmp(clock, "continuous")) cmd->dac_bck = BCK_CONTINUOUS;
                else if (!strcmp(clock, "stopped")) cmd->dac_bck = BCK_STOPPED;
                else if (strcmp(clock, "auto")) {
                    cmd->id = UART_CMD_UNKNOWN;
                    return;
                }
            }
            cmd->id = UART_CMD_SET_DAC;
            cmd->dac_profile = id;
            cmd->arg.dac_mode = balanced ? f->balanced : f->normal;
            return;
        }
    }
    if (strcmp(tok1, "dac") == 0 &&
        lookup_map(k_dac_map, sizeof(k_dac_map) / sizeof(k_dac_map[0]), tok2, &val)) {
        cmd->id           = UART_CMD_SET_DAC;
        cmd->arg.dac_mode = (dspmax_dac_mode_t)val;
        return;
    }
    if (strcmp(tok1, "deemph") == 0) {
        if (strcmp(tok2, "off") == 0 || strcmp(tok2, "0") == 0) {
            cmd->id = UART_CMD_SET_DEEMPH; cmd->arg.deemph_mode = DSPMAX_DEEMPH_OFF; return;
        }
        if (strcmp(tok2, "on") == 0 || strcmp(tok2, "1") == 0) {
            cmd->id = UART_CMD_SET_DEEMPH; cmd->arg.deemph_mode = DSPMAX_DEEMPH_ON; return;
        }
        if (strcmp(tok2, "auto") == 0) {
            cmd->id = UART_CMD_SET_DEEMPH; cmd->arg.deemph_mode = DSPMAX_DEEMPH_AUTO; return;
        }
    }
    if (strcmp(tok1, "phase") == 0) {
        if (strcmp(tok2, "0") == 0 || strcmp(tok2, "norm") == 0) {
            cmd->id = UART_CMD_SET_PHASE; cmd->arg.flag = false; return;
        }
        if (strcmp(tok2, "180") == 0 || strcmp(tok2, "inv") == 0) {
            cmd->id = UART_CMD_SET_PHASE; cmd->arg.flag = true; return;
        }
    }
    if (strcmp(tok1, "dc") == 0 && parse_on_off(tok2, &cmd->arg.flag)) {
        cmd->id = UART_CMD_SET_DC_BLOCK; return;
    }
    if ((strcmp(tok1, "xfeed") == 0 || strcmp(tok1, "crossfeed") == 0) && parse_on_off(tok2, &cmd->arg.flag)) {
        cmd->id = UART_CMD_SET_CROSSFEED; return;
    }
    if (strcmp(tok1, "meter") == 0) {
        if (strcmp(tok2, "vu") == 0) {
            cmd->id = UART_CMD_SET_METER; cmd->arg.meter_mode = DSPMAX_METER_VU; return;
        }
        if (strcmp(tok2, "fft") == 0 || strcmp(tok2, "spec") == 0 || strcmp(tok2, "spectrum") == 0) {
            cmd->id = UART_CMD_SET_METER; cmd->arg.meter_mode = DSPMAX_METER_SPECTRUM; return;
        }
    }
    if (strcmp(tok1, "hdcd") == 0) {
        if (strcmp(tok2, "off") == 0 || strcmp(tok2, "0") == 0) {
            cmd->id            = UART_CMD_SET_HDCD;
            cmd->arg.hdcd_mode = DSPMAX_HDCD_OFF;
            return;
        }
        if (strcmp(tok2, "auto") == 0 || strcmp(tok2, "on") == 0 || strcmp(tok2, "lvl") == 0) {
            cmd->id            = UART_CMD_SET_HDCD;
            cmd->arg.hdcd_mode = DSPMAX_HDCD_AUTO;
            return;
        }
        if (strcmp(tok2, "pmd100") == 0 || strcmp(tok2, "pmd") == 0 || strcmp(tok2, "-6") == 0) {
            cmd->id            = UART_CMD_SET_HDCD;
            cmd->arg.hdcd_mode = DSPMAX_HDCD_PMD100;
            return;
        }
    }
    if (strcmp(tok1, "bits") == 0) {
        long b = 0;
        if (parse_strict_long(tok2, NULL, &b) &&
            (b == 14 || b == 16 || b == 18 || b == 20 || b == 24)) {
            cmd->id       = UART_CMD_SET_BITS;
            cmd->arg.bits = (uint8_t)b;
            return;
        }
    } else if (strcmp(tok1, "fs") == 0) {
        if (strcmp(tok2, "auto") == 0 && tok3 != NULL && parse_on_off(tok3, &cmd->arg.flag)) {
            cmd->id = UART_CMD_SET_AUTO_FS;
            return;
        }
        long fs = 0;
        if (parse_strict_long(tok2, "hz", &fs) &&
            (fs == 44100 || fs == 48000 || fs == 88200 ||
             fs == 96000 || fs == 176400 || fs == 192000)) {
            cmd->id        = UART_CMD_SET_FS;
            cmd->arg.fs_hz = (uint32_t)fs;
            return;
        }
    } else if (strcmp(tok1, "clk") == 0 || strcmp(tok1, "clock") == 0) {
        if (strcmp(tok2, "async") == 0 || strcmp(tok2, "vcxo") == 0) {
            cmd->id           = UART_CMD_SET_CLK_MODE;
            cmd->arg.clk_mode = DSPMAX_CLK_ASYNC_VCXO;
            return;
        }
        if (strcmp(tok2, "sync") == 0 || strcmp(tok2, "slave") == 0) {
            cmd->id           = UART_CMD_SET_CLK_MODE;
            cmd->arg.clk_mode = DSPMAX_CLK_SYNC_SLAVE;
            return;
        }
        if ((strcmp(tok2, "src") == 0 || strcmp(tok2, "source") == 0) && tok3 != NULL) {
            static const cmd_map_entry_t k_src_map[] = {
                { "bclk",     DSPMAX_CLK_SRC_BCLK },
                { "extmclk",  DSPMAX_CLK_SRC_EXT_MCLK },
                { "ext_mclk", DSPMAX_CLK_SRC_EXT_MCLK },
                { "york",     DSPMAX_CLK_SRC_EXT_MCLK },
                { "auto",     DSPMAX_CLK_SRC_AUTO },
                { "int",      DSPMAX_CLK_SRC_INTERNAL }, { "internal", DSPMAX_CLK_SRC_INTERNAL }, { "pll", DSPMAX_CLK_SRC_INTERNAL },
                { "ext",      DSPMAX_CLK_SRC_EXT_TCXO }, { "tcxo",     DSPMAX_CLK_SRC_EXT_TCXO }
            };
            if (lookup_map(k_src_map, sizeof(k_src_map) / sizeof(k_src_map[0]), tok3, &val)) {
                cmd->id             = UART_CMD_SET_CLK_SOURCE;
                cmd->arg.clk_source = (dspmax_clk_source_t)val;
                return;
            }
        }
        if (strcmp(tok2, "bw") == 0 && tok3 != NULL) {
            static const cmd_map_entry_t k_bw_map[] = {
                { "slow",   DSPMAX_VCXO_BW_SLOW   }, { "low",  DSPMAX_VCXO_BW_SLOW   },
                { "normal", DSPMAX_VCXO_BW_NORMAL }, { "norm", DSPMAX_VCXO_BW_NORMAL }, { "mid", DSPMAX_VCXO_BW_NORMAL },
                { "fast",   DSPMAX_VCXO_BW_FAST   }, { "high", DSPMAX_VCXO_BW_FAST   }
            };
            if (lookup_map(k_bw_map, sizeof(k_bw_map) / sizeof(k_bw_map[0]), tok3, &val)) {
                cmd->id          = UART_CMD_SET_VCXO_BW;
                cmd->arg.vcxo_bw = (dspmax_vcxo_bw_t)val;
                return;
            }
        }
        if (strcmp(tok2, "mclk") == 0 && tok3 != NULL && parse_on_off(tok3, &cmd->arg.flag)) {
            cmd->id = UART_CMD_SET_MCLK_OUT;
            return;
        }
        if (strcmp(tok2, "profile") == 0 && tok3 != NULL) {
            long p = 0;
            if (parse_strict_long(tok3, NULL, &p) && p >= 0 && p <= 4) {
                cmd->id = UART_CMD_PROFILE;
                cmd->arg.fifo_frames = (uint16_t)p;
                return;
            }
        }
        if (strcmp(tok2, "fifo") == 0 && tok3 != NULL) {
            long f = 0;
            if (parse_strict_long(tok3, NULL, &f) &&
                (f == 64 || f == 128 || f == 256 || f == 512 || f == 768 || f == 1024 || f == 2048)) {
                cmd->id              = UART_CMD_SET_FIFO_TARGET;
                cmd->arg.fifo_frames = (uint16_t)f;
                return;
            }
        }
        if (strcmp(tok2, "rescan") == 0 || strcmp(tok2, "scan") == 0) {
            cmd->id = UART_CMD_TCXO_RESCAN;
            return;
        }
    } else if (strcmp(tok1, "dither") == 0) {
        if (strcmp(tok2, "hp") == 0 || strcmp(tok2, "hp-tpdf") == 0 || strcmp(tok2, "on") == 0 || strcmp(tok2, "1") == 0) {
            cmd->id         = UART_CMD_SET_DITHER;
            cmd->arg.dither = DSPMAX_DITHER_HP_TPDF;
            return;
        } else if (strcmp(tok2, "tpdf") == 0 || strcmp(tok2, "white") == 0 || strcmp(tok2, "2") == 0) {
            cmd->id         = UART_CMD_SET_DITHER;
            cmd->arg.dither = DSPMAX_DITHER_TPDF;
            return;
        } else if (strcmp(tok2, "off") == 0 || strcmp(tok2, "0") == 0) {
            cmd->id         = UART_CMD_SET_DITHER;
            cmd->arg.dither = DSPMAX_DITHER_OFF;
            return;
        }
    } else if ((strcmp(tok1, "shaper") == 0 || strcmp(tok1, "ns") == 0) &&
               lookup_map(k_shaper_map, sizeof(k_shaper_map) / sizeof(k_shaper_map[0]), tok2, &val)) {
        cmd->id         = UART_CMD_SET_SHAPER;
        cmd->arg.shaper = (uint8_t)val;
        return;
    } else if (strcmp(tok1, "slew") == 0 &&
               lookup_map(k_slew_map, sizeof(k_slew_map) / sizeof(k_slew_map[0]), tok2, &val)) {
        cmd->id       = UART_CMD_SET_SLEW;
        cmd->arg.flag = (val != 0);
        return;
    } else if (strcmp(tok1, "dem") == 0 && parse_dem_cmd(tok2, tok3, cmd)) {
        return;
    } else if ((strcmp(tok1, "vol") == 0 || strcmp(tok1, "volume") == 0) &&
               parse_vol_cmd(tok2, tok3, cmd)) {
        return;
    } else if (strcmp(tok1, "pot") == 0) {
        if (strcmp(tok2, "status") == 0 || strcmp(tok2, "s") == 0) {
            cmd->id         = UART_CMD_POT_CAL;
            cmd->arg.pot_op = 0u;
            return;
        }
        if (strcmp(tok2, "cal") == 0 && tok3 != NULL) {
            static const cmd_map_entry_t k_pot_map[] = {
                { "min", 1 }, { "max", 2 }, { "mid", 3 }, { "reset", 4 }
            };
            if (lookup_map(k_pot_map, sizeof(k_pot_map) / sizeof(k_pot_map[0]), tok3, &val)) {
                cmd->id         = UART_CMD_POT_CAL;
                cmd->arg.pot_op = (uint8_t)val;
                return;
            }
        }
    } else if (strcmp(tok1, "mute") == 0 && parse_on_off(tok2, &cmd->arg.flag)) {
        cmd->id = UART_CMD_SET_MUTE;
        return;
    } else if (strcmp(tok1, "diag") == 0 && parse_on_off(tok2, &cmd->arg.flag)) {
        cmd->id = UART_CMD_SET_DIAG;
        return;
    } else if ((strcmp(tok1, "gen") == 0 || strcmp(tok1, "siggen") == 0) &&
               parse_gen_cmd(tok2, tok3, cmd)) {
        return;
    }

    cmd->id = UART_CMD_UNKNOWN;
}

void uart_parser_init(uart_parser_t *parser) {
    memset(parser, 0, sizeof(*parser));
}

bool uart_parser_poll(uart_parser_t *parser, uart_cmd_t *out_cmd) {
    /* Alle aktuell anstehenden Zeichen nicht-blockierend aus dem UART holen */
    int ch;
    while ((ch = getchar_timeout_us(0)) != PICO_ERROR_TIMEOUT) {
        if (ch == '\r' || ch == '\n') {
            if (parser->line_len > 0u) {
                parser->line_buf[parser->line_len] = '\0';
                putchar('\n');
                parse_line(parser->line_buf, out_cmd);
                parser->line_len = 0u;
                return (out_cmd->id != UART_CMD_NONE);
            }
            continue;
        }

        /* Backspace / Delete unterstuetzen */
        if (ch == '\b' || ch == 127) {
            if (parser->line_len > 0u) {
                parser->line_len--;
                printf("\b \b");
            }
            continue;
        }

        /* Druckbare ASCII-Zeichen puffern und lokal zurueck-echoen */
        if (ch >= 32 && ch < 127 && parser->line_len < (UART_LINE_BUF_SIZE - 1u)) {
            parser->line_buf[parser->line_len++] = (char)ch;
            putchar(ch);
        }
    }
    return false;
}

void uart_parser_print_help(void) {
    printf("\n--- DSPMax USART Command Reference ---\n");
    printf("  menu                         : Open interactive menu\n");
    printf("  status                       : Show current parameters & diagnostics\n");
    printf("  perf | perf reset            : Show/reset RT-01 cycle & deadline diagnostics\n");
    printf("  pinout                       : Show active Pico 2 & GPIO pinout\n");
    printf("  log | events                 : Show event / error log\n");
    printf("  save | factory               : Save config to Flash / factory reset\n");
    printf("  input  <i2s|spdif|siggen>    : Select audio input source\n");
    printf("  filter <reference|audiophile>\n");
    printf("                               : Select digital filter profile\n");
    printf("  osr    <8|4|2|1>             : Oversampling factor (8x, 4x, 2x, 1x NOS)\n");
    printf("  dac    <bb24|bb20|bb18|bb16|tda1387|tda1541_sim|tda1541_bal|tda1540|tda1541_staggered>\n");
    printf("  dac <type> [bal] [auto|stopped|continuous] (PCM1704 uses hardware inversion, BCK only for PCM1702/1704)\n  Types:");
    for (unsigned i = 1; i < DP_COUNT; ++i) printf(" %s", dac_profiles[i].token);
    printf("\n");
    printf("  bits   <14|16|18|20|24>      : Set output word width\n");
    printf("  dither <hp|tpdf|off>         : High-Pass TPDF (default), white TPDF, or off\n");
    printf("  shaper <0|1|2>               : Noise shaper (0=OFF, 1=1st, 2=2nd-Order)\n");
    printf("  slew   <off|lim>             : PIO slew/drive (off=FAST/12mA, lim=SLOW 2/4mA)\n");
    printf("  dem    <off|2x|4x|6x|8x> | dem spread <off|sync|3%%|5%%>\n");
    printf("                               : Dual DEM clock (relative to Fs) & +/-10 Hz spread\n");
    printf("  fs     <44100|48000|88200|96000|176400|192000> | fs auto <on|off>\n");
    printf("                               : Sample rate + Dual-TCXO family (22.58/24.58 MHz)\n");
    printf("  clk src <int|bclk|extmclk> | clk bw <slow|normal|fast>\n");
    printf("         I2S multibit: bclk GP11 (64x Fs), extmclk GP20 (512x base)\n");
    printf("         clk mclk <on|off> | clk fifo <64|128|256|512|768|1024|2048> \n         clk profile <0 manual|1 ultra|2 low|3 reference|4 maximum>\n");
    printf("  vol    <0..100|-80..0dB|max|dim|mute> | vol curve <perc|log|lin>\n");
    printf("         vol pot <on|off> | vol filter <steep|med|off> | vol ramp <12|25|50>\n");
    printf("                               : 64-bit volume control, pot filter & taper curve\n");
    printf("  pot    <status|cal min|max|mid|reset>\n");
    printf("                               : ADC2 pot calibration (endpoints & curve gamma)\n");
    printf("  mute   <on|off>              : Soft-mute audio output\n");
    printf("  diag   <on|off>              : Periodic 2s diagnostics on/off\n");
    printf("  gen    <off|sine|sweep|white|impulse|square|imd|jtest>\n");
    printf("                               : Control internal 64-bit signal generator\n");
    printf("  gen freq <Hz> | gen level <dBFS> | gen ch <both|left|right|invert>\n");
    printf("                               : Generator frequency, level (-120..0), channel\n");
    printf("  back | exit | help           : Menu navigation / help\n\n");
}
