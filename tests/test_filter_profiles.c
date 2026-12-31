/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include <assert.h>
#include "uart_parser.c"

int main(void) {
    const unsigned ids[] = {0, 3, 8};
    const char *commands[] = {"filter reference", "filter audiophile", "filter legacy"};
    assert(FILTER_PROFILE_COUNT == 3);
    uart_cmd_t cmd;
    parse_line("clk src bclk", &cmd);
    assert(cmd.id == UART_CMD_SET_CLK_SOURCE && cmd.arg.clk_source == DSPMAX_CLK_SRC_BCLK);
    parse_line("clk src extmclk", &cmd);
    assert(cmd.id == UART_CMD_SET_CLK_SOURCE && cmd.arg.clk_source == DSPMAX_CLK_SRC_EXT_MCLK);
    parse_line("clk src york", &cmd);
    assert(cmd.id == UART_CMD_SET_CLK_SOURCE && cmd.arg.clk_source == DSPMAX_CLK_SRC_EXT_MCLK);
    parse_line("clk sync", &cmd);
    assert(cmd.id == UART_CMD_SET_CLK_MODE && cmd.arg.clk_mode == DSPMAX_CLK_SYNC_SLAVE);
    for (unsigned id=1; id<DP_COUNT; ++id) {
        char line[64];
        snprintf(line,sizeof(line),"dac %s bal",dac_profiles[id].token);
        parse_line(line,&cmd);
        if (id == DP_PCM1704) {
            assert(cmd.id == UART_CMD_UNKNOWN);
            continue;
        }
        assert(cmd.id==UART_CMD_SET_DAC && cmd.dac_profile==id);
        assert(cmd.arg.dac_mode==dac_format_for(dac_profiles[id].normal)->balanced);
    }
    parse_line("dac PCM1702 bal continuous",&cmd);
    assert(cmd.dac_profile==DP_PCM1702 && cmd.dac_bck==BCK_CONTINUOUS);
    parse_line("dac pcm1704 stopped",&cmd);
    assert(cmd.dac_profile==DP_PCM1704 && cmd.dac_bck==BCK_STOPPED);
    parse_line("dac pcm58",&cmd);
    assert(cmd.dac_profile==DP_PCM58 && cmd.arg.dac_mode==DSPMAX_DAC_BURRBROWN_18);
    parse_line("dac ad1862 continuous",&cmd);
    assert(cmd.id==UART_CMD_UNKNOWN);
    parse_line("dac bb20_bal",&cmd);
    assert(cmd.id==UART_CMD_SET_DAC && !cmd.dac_profile && cmd.arg.dac_mode==DSPMAX_DAC_BURRBROWN_20_BAL);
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
