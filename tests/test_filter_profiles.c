/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include <assert.h>
#include "uart_parser.c"

int main(void) {
    const unsigned ids[] = {0, 3, 8};
    const char *commands[] = {"filter reference", "filter audiophile", "filter legacy"};
    assert(FILTER_PROFILE_COUNT == 3);
    uart_cmd_t cmd;
    for (unsigned i = 0; i < FILTER_PROFILE_COUNT; ++i) {
        parse_line(commands[i], &cmd);
        assert(cmd.id == UART_CMD_SET_FILTER && cmd.arg.filter_mode == ids[i]);
        assert(filter_profiles[i].id == ids[i]);
    }
    parse_line("filter sharp", &cmd);
    assert(cmd.id == UART_CMD_SET_FILTER && cmd.arg.filter_mode == DSPMAX_FILTER_SHARP);
    parse_line("filter min_sharp", &cmd);
    assert(cmd.id == UART_CMD_SET_FILTER && cmd.arg.filter_mode == DSPMAX_FILTER_MIN_SHARP);
    const char *removed[] = {"slow", "apod", "apodizing", "min_slow", "sd_slow", "mp_slow",
                             "low_disp", "ld", "super_slow", "sslow", "nos"};
    for (unsigned i = 0; i < sizeof(removed)/sizeof(removed[0]); ++i) {
        char line[64];
        snprintf(line, sizeof(line), "filter %s", removed[i]);
        parse_line(line, &cmd);
        assert(cmd.id == UART_CMD_UNKNOWN);
    }
    parse_line("osr nos", &cmd);
    assert(cmd.id == UART_CMD_SET_OSR && cmd.arg.osr == 1);
    for (unsigned id = 0; id <= 9; ++id) {
        dspmax_runtime_config_t cfg = DSPMAX_RUNTIME_CONFIG_DEFAULT;
        cfg.filter_mode = (dspmax_filter_mode_t)id;
        cfg.osr_factor = 4;
        cfg.sample_rate_hz = 96000;
        filter_restore(&cfg);
        assert(cfg.filter_mode == ((id == 3 || id == 8) ? id : 0));
        assert(cfg.osr_factor == (id == 7 ? 1 : 4));
        assert(cfg.sample_rate_hz == 96000);
    }
    puts("PASS: FIR catalogue, UART commands and legacy settings");
    return 0;
}
