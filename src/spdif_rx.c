/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include "spdif_rx.h"
#include "spdif_rx.pio.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "hardware/timer.h"
#include "pico.h"

static volatile uint32_t raw[SPDIF_WORDS] __attribute__((aligned(1u << SPDIF_RING_BITS)));
static spdif_pcm_t pcm[SPDIF_CAPACITY];
static spdif_stream_t stream;
static PIO port;
static uint machine, entry;
static int channel = -1;
static bool active;

bool spdif_rx_init(PIO pio, uint sm, uint pin) {
    stream.status = SPDIF_UNAVAILABLE;
    if (pio_sm_is_claimed(pio, sm)) return false;
    int offset = pio_add_program(pio, &spdif_rx_program);
    if (offset < 0) return false;
    pio_sm_claim(pio, sm);
    pio_sm_config cfg = spdif_rx_program_get_default_config(offset);
    sm_config_set_in_pins(&cfg, pin);
    sm_config_set_jmp_pin(&cfg, pin);
    sm_config_set_fifo_join(&cfg, PIO_FIFO_JOIN_RX);
    sm_config_set_in_shift(&cfg, true, true, 32);
    sm_config_set_clkdiv(&cfg, (float)clock_get_hz(clk_sys) / (46000 * 128 * 16));
    pio_gpio_init(pio, pin);
    gpio_pull_down(pin);
    if (pio_sm_init(pio, sm, offset, &cfg) != PICO_OK ||
        (channel = dma_claim_unused_channel(false)) < 0) {
        pio_sm_unclaim(pio, sm);
        pio_remove_program(pio, &spdif_rx_program, offset);
        return false;
    }
    port = pio;
    machine = sm;
    entry = (uint)offset;
    dma_channel_config c = dma_channel_get_default_config(channel);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, true);
    channel_config_set_ring(&c, true, SPDIF_RING_BITS);
    channel_config_set_high_priority(&c, true);
    channel_config_set_dreq(&c, pio_get_dreq(port, machine, false));
    dma_channel_configure(channel, &c, raw, &port->rxf[machine],
                          dma_encode_transfer_count_with_self_trigger(SPDIF_RELOAD), false);
    stream.status = SPDIF_WAIT;
    return true;
}

static inline uint32_t written(void) {
    return spdif_delta(SPDIF_RELOAD, dma_hw->ch[channel].transfer_count);
}

void spdif_rx_flush(void) {
    if (!active) return;
    stream = (spdif_stream_t){.errors = stream.errors, .overruns = stream.overruns,
                              .underruns = stream.underruns};
    stream.rd = stream.start_wr = written();
    stream.start_us = timer_hw->timerawl;
}

void spdif_rx_set_enabled(bool enabled) {
    if (channel < 0 || active == enabled) return;
    pio_sm_set_enabled(port, machine, false);
    if (active) dma_channel_abort(channel);
    pio_sm_clear_fifos(port, machine);
    pio_sm_restart(port, machine);
    pio_sm_exec(port, machine, pio_encode_jmp(entry));
    port->fdebug = 1u << (PIO_FDEBUG_RXSTALL_LSB + machine);
    active = enabled;
    stream = (spdif_stream_t){0};
    if (active) {
        // The build clock can have been restored after an ext MCLK boot.
        pio_sm_set_clkdiv(port, machine, (float)clock_get_hz(clk_sys) / (46000 * 128 * 16));
        dma_channel_set_write_addr(channel, raw, false);
        dma_channel_set_trans_count(channel,
            dma_encode_transfer_count_with_self_trigger(SPDIF_RELOAD), true);
        stream.start_us = timer_hw->timerawl;
        pio_sm_set_enabled(port, machine, true);
    }
}

bool __not_in_flash_func(spdif_rx_read_block)(int32_t *l, int32_t *r, uint32_t frames,
                                               uint32_t fs, uint32_t target) {
    if (!active) return false;
    uint32_t stall = 1u << (PIO_FDEBUG_RXSTALL_LSB + machine);
    if (pio_sm_get_pc(port, machine) == entry + spdif_rx_offset_glitch ||
        (port->fdebug & stall)) {
        spdif_loss(&stream, (port->fdebug & stall) ? SPDIF_OVERFLOW : SPDIF_RATE);
        port->fdebug = stall;
        pio_sm_set_enabled(port, machine, false);
        pio_sm_restart(port, machine);
        pio_sm_exec(port, machine, pio_encode_jmp(entry));
        pio_sm_set_enabled(port, machine, true);
        stream.rd = stream.start_wr = written();
        stream.start_us = timer_hw->timerawl;
        stream.rate = 0;
        return false;
    }
    return spdif_service(&stream, raw, pcm, written(), timer_hw->timerawl,
                         fs, target, l, r, frames);
}

bool spdif_rx_has_pre_emphasis(void) {
    return stream.qualified && stream.block.emphasis;
}

uint32_t spdif_rx_get_detected_fs_hz(void) {
    return stream.qualified ? stream.rate : 0;
}

uint32_t __not_in_flash_func(spdif_rx_get_level_frames)(void) { return stream.count; }
const spdif_stream_t *spdif_rx_state(void) { return &stream; }
