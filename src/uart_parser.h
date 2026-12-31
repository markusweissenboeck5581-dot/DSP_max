/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_UART_PARSER_H
#define DSPMAX_UART_PARSER_H

#include <stdint.h>
#include <stdbool.h>
#include "dspmax_config.h"
#include "siggen.h"

#define UART_LINE_BUF_SIZE  64u

/* ============================================================================
 * Befehls-IDs des USART-Parsers (steuern Parameter & Bedienmenue-Statemachine)
 * ============================================================================ */
typedef enum {
    UART_CMD_NONE = 0,
    UART_CMD_UNKNOWN,
    UART_CMD_HELP,
    UART_CMD_MENU,
    UART_CMD_BACK,
    UART_CMD_EXIT,
    UART_CMD_STATUS,
    UART_CMD_PERF,              /* perf: RT-01 real-time diagnostics snapshot */
    UART_CMD_PERF_RESET,        /* perf reset: reset RT-01 counters cleanly */
    UART_CMD_PINOUT,            /* pinout | pins | gpio: aktive Pico-2- & GPIO-Belegung */
    UART_CMD_LOG,               /* log | events [clear]: Event-/Error-Log anzeigen/loeschen */
    UART_CMD_SAVE_CFG,          /* save: Konfiguration & Poti-Kalibrierung im Flash sichern */
    UART_CMD_FACTORY_RESET,     /* factory: Werkseinstellungen & Flash loeschen */
    UART_CMD_MENU_DIGIT,        /* Ziffern-Auswahl '0'..'9' im interaktiven Menue */
    UART_CMD_SET_INPUT,         /* input <i2s|spdif> */
    UART_CMD_SET_FILTER,        /* filter <reference|audiophile> */
    UART_CMD_SET_OSR,           /* osr <1|2|4|8> */
    UART_CMD_SET_DAC,           /* dac <bb24|bb20|bb18|bb16|tda1387|tda1541_sim|tda1541_bal|tda1540|tda1541_staggered> */
    UART_CMD_SET_BITS,          /* bits <14|16|18|20|24> */
    UART_CMD_SET_DITHER,        /* dither <on|off> */
    UART_CMD_SET_SHAPER,        /* shaper <0|1|2|3|4|5> */
    UART_CMD_SET_HDCD,          /* hdcd <off|auto|pmd100> */
    UART_CMD_SET_DEEMPH,        /* deemph <off|on|auto> */
    UART_CMD_SET_PHASE,         /* phase <0|180> */
    UART_CMD_SET_BALANCE,       /* bal <-6..+6 half-dB> */
    UART_CMD_SET_DC_BLOCK,      /* dc <on|off> */
    UART_CMD_SET_CROSSFEED,     /* xfeed <on|off> */
    UART_CMD_SET_METER,         /* meter <vu|fft> */
    UART_CMD_SET_SLEW,          /* slew <off|lim> */
    UART_CMD_SET_DEM,           /* dem <off|1/8|1/4|1/2|1x|2x|3x> */
    UART_CMD_SET_DEM_SPREAD,    /* dem spread <off|sin|cos> */
    UART_CMD_SET_FS,            /* fs <44100|48000|88200|96000|176400|192000> */
    UART_CMD_SET_AUTO_FS,       /* fs auto <on|off> */
    UART_CMD_SET_CLK_MODE,      /* clk <async|sync> */
    UART_CMD_SET_CLK_SOURCE,    /* clk src <auto|int|ext|extmclk> */
    UART_CMD_SET_VCXO_BW,       /* clk bw <slow|normal|fast> */
    UART_CMD_SET_MCLK_OUT,      /* clk mclk <on|off> */
    UART_CMD_PROFILE,
    UART_CMD_SET_FIFO_TARGET,   /* clk fifo <64|128|256|512|768|1024|2048> */
    UART_CMD_TCXO_RESCAN,       /* clk rescan */
    UART_CMD_SET_VOL_STEP,      /* vol <0..100 | max | dim | mute> */
    UART_CMD_SET_VOL_DB,        /* vol <-XX.X[dB]> */
    UART_CMD_SET_VOL_CURVE,     /* vol curve <perc | log | lin> */
    UART_CMD_SET_VOL_POT,       /* vol pot <on | off> */
    UART_CMD_SET_VOL_FILTER,    /* vol filter <steep | med | off> */
    UART_CMD_SET_VOL_RAMP,      /* vol ramp <12 | 25 | 50> */
    UART_CMD_POT_CAL,           /* pot <status | cal min|max|mid|reset> */
    UART_CMD_SET_MUTE,          /* mute <on|off> */
    UART_CMD_SET_DIAG,          /* diag <on|off> */
    UART_CMD_GEN_WAVE,          /* gen <off|sine|sweep|white|impulse|square|imd|jtest> */
    UART_CMD_GEN_FREQ,          /* gen freq <Hz> */
    UART_CMD_GEN_LEVEL,         /* gen level <dBFS> */
    UART_CMD_GEN_CH             /* gen ch <both|left|right|invert> */
} uart_cmd_id_t;

/* Gepaarter Befehl inkl. typisiertem Argument */
typedef struct {
    uart_cmd_id_t id;
    uint8_t dac_profile;
    uint8_t dac_bck;
    union {
        uint8_t               digit;
        dspmax_input_source_t input_src;
        dspmax_filter_mode_t  filter_mode;
        dspmax_dac_mode_t     dac_mode;
        dspmax_dem_mode_t     dem_mode;
        dspmax_dem_spread_t   dem_spread;
        dspmax_clk_mode_t     clk_mode;
        dspmax_hdcd_mode_t    hdcd_mode;
        dspmax_deemph_mode_t  deemph_mode;
        dspmax_meter_mode_t   meter_mode;
        int8_t                balance_half_db;
        dspmax_clk_source_t   clk_source;
        dspmax_vcxo_bw_t      vcxo_bw;
        dspmax_vol_curve_t    vol_curve;
        dspmax_pot_flt_t      pot_filter;
        uint8_t               bits;
        uint8_t               osr;
        uint8_t               shaper;
        uint8_t               dither;
        uint8_t               vol_step;
        uint8_t               vol_ramp_ms;
        uint16_t              fifo_frames;
        uint8_t               pot_op; /* 0=status, 1=min, 2=max, 3=mid, 4=reset */
        uint32_t              fs_hz;
        bool                  flag;
        siggen_wave_t         gen_wave;
        siggen_channel_t      gen_ch;
        float                 fval;
    } arg;
    char raw_line[UART_LINE_BUF_SIZE];
} uart_cmd_t;

/* Zustand des nicht-blockierenden Zeilenempfaengers */
typedef struct {
    char     line_buf[UART_LINE_BUF_SIZE];
    uint32_t line_len;
} uart_parser_t;

void uart_parser_init(uart_parser_t *parser);

/* Nicht-blockierend: liest verfuegbare Zeichen ueber stdio/UART.
 * Gibt true zurueck, sobald eine vollstaendige Zeile geparst wurde. */
bool uart_parser_poll(uart_parser_t *parser, uart_cmd_t *out_cmd);

/* Gibt die kompakte Befehlsreferenz ueber USART aus */
void uart_parser_print_help(void);

#endif /* DSPMAX_UART_PARSER_H */
