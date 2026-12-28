/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include "spdif_rx.h"
#include "spdif_bmc.h"
#include "spdif_rx.pio.h"
#include "hardware/clocks.h"
#include "hardware/dma.h"
#include "pico.h"

#define SPDIF_DMA_RING_BITS   10u
#define SPDIF_DMA_RING_BYTES  (1u << SPDIF_DMA_RING_BITS) /* 1024 Bytes */
#define SPDIF_DMA_RING_MASK   (SPDIF_DMA_RING_BYTES - 1u)

static uint8_t __attribute__((aligned(SPDIF_DMA_RING_BYTES))) g_spdif_dma_ring[SPDIF_DMA_RING_BYTES];
static spdif_bmc_t g_spdif_bmc;
static PIO         g_spdif_pio      = NULL;
static uint        g_spdif_sm       = 0u;
static int         g_spdif_dma_ch   = -1;
static uint32_t    g_spdif_dma_rd   = 0u;
static bool        g_spdif_enabled  = false;
static uint32_t    g_spdif_sys_hz   = 512000000u;

void spdif_rx_init(PIO pio, uint sm, uint gpio_pin) {
    g_spdif_pio    = pio;
    g_spdif_sm     = sm;
    g_spdif_sys_hz = clock_get_hz(clk_sys);
    spdif_bmc_init(&g_spdif_bmc);

    const uint off = pio_add_program(pio, &spdif_rx_program);
    spdif_rx_program_init(pio, sm, off, gpio_pin);

    g_spdif_dma_ch = dma_claim_unused_channel(true);
    dma_channel_config c = dma_channel_get_default_config(g_spdif_dma_ch);
    channel_config_set_transfer_data_size(&c, DMA_SIZE_8);
    channel_config_set_read_increment(&c, false);
    channel_config_set_write_increment(&c, true);
    channel_config_set_ring(&c, true, SPDIF_DMA_RING_BITS);
    channel_config_set_dreq(&c, pio_get_dreq(pio, sm, false));
    dma_channel_configure(g_spdif_dma_ch, &c,
                          g_spdif_dma_ring,
                          &pio->rxf[sm],
                          0xFFFFFFFFu,
                          false);
    g_spdif_enabled = false;
}

void spdif_rx_set_enabled(bool enabled) {
    if (!g_spdif_pio || g_spdif_dma_ch < 0 || enabled == g_spdif_enabled) {
        return;
    }
    if (enabled) {
        spdif_bmc_init(&g_spdif_bmc);
        g_spdif_dma_rd = 0u;
        g_spdif_sys_hz = clock_get_hz(clk_sys);
        pio_sm_set_enabled(g_spdif_pio, g_spdif_sm, false);
        pio_sm_clear_fifos(g_spdif_pio, g_spdif_sm);
        dma_channel_set_write_addr(g_spdif_dma_ch, g_spdif_dma_ring, false);
        dma_channel_set_trans_count(g_spdif_dma_ch, 0xFFFFFFFFu, true);
        pio_sm_set_enabled(g_spdif_pio, g_spdif_sm, true);
        g_spdif_enabled = true;
    } else {
        pio_sm_set_enabled(g_spdif_pio, g_spdif_sm, false);
        dma_channel_abort(g_spdif_dma_ch);
        g_spdif_bmc.locked       = false;
        g_spdif_bmc.pre_emphasis = false;
        g_spdif_enabled          = false;
    }
}

static void __not_in_flash_func(spdif_rx_drain_dma)(void) {
    if (!g_spdif_enabled || g_spdif_dma_ch < 0) {
        return;
    }
    const uintptr_t wr_addr = dma_hw->ch[g_spdif_dma_ch].write_addr;
    const uint32_t  wr_idx  = (uint32_t)(wr_addr - (uintptr_t)g_spdif_dma_ring) & SPDIF_DMA_RING_MASK;
    uint32_t avail = (wr_idx - g_spdif_dma_rd) & SPDIF_DMA_RING_MASK;
    /* Maximal 512 Pulse pro Block abarbeiten (begrenzt IRQ-Zeit deterministisch) */
    if (avail > 512u) {
        g_spdif_dma_rd = (wr_idx - 512u) & SPDIF_DMA_RING_MASK;
        avail = 512u;
    }
    for (uint32_t i = 0u; i < avail; ++i) {
        const uint8_t w = g_spdif_dma_ring[g_spdif_dma_rd];
        g_spdif_dma_rd = (g_spdif_dma_rd + 1u) & SPDIF_DMA_RING_MASK;
        spdif_bmc_feed_pulse(&g_spdif_bmc, w);
    }
}

bool __not_in_flash_func(spdif_rx_read_block)(int32_t *left, int32_t *right, uint32_t frames) {
    spdif_rx_drain_dma();
    if (spdif_bmc_available_frames(&g_spdif_bmc) < frames) {
        for (uint32_t f = 0u; f < frames; ++f) {
            left[f]  = 0;
            right[f] = 0;
        }
        return false;
    }
    for (uint32_t f = 0u; f < frames; ++f) {
        const uint32_t idx = g_spdif_bmc.rx_read & SPDIF_PCM_RING_MASK;
        left[f]  = g_spdif_bmc.pcm_l[idx];
        right[f] = g_spdif_bmc.pcm_r[idx];
        g_spdif_bmc.rx_read++;
    }
    return true;
}

bool spdif_rx_is_locked(void) {
    return g_spdif_enabled && g_spdif_bmc.locked;
}

bool spdif_rx_has_pre_emphasis(void) {
    return g_spdif_enabled && g_spdif_bmc.locked && g_spdif_bmc.pre_emphasis;
}

uint32_t spdif_rx_get_detected_fs_hz(void) {
    if (!g_spdif_enabled) {
        return 0u;
    }
    return spdif_bmc_estimate_fs_hz(&g_spdif_bmc, g_spdif_sys_hz);
}

uint32_t spdif_rx_get_level_frames(void) {
    return g_spdif_enabled ? spdif_bmc_available_frames(&g_spdif_bmc) : 0u;
}
