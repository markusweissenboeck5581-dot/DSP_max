/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax - DMA-Treiber (Endlos-RX-Ring + dynamisches TX-Ping-Pong, optional
 *          synchrones !DATA-Spiegel-Ping-Pong fuer TDA1541_SIM_BAL)
 * ============================================================================ */

#include "audio_dma.h"
#include <string.h>
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "pico.h"

static int32_t g_rx_ring_buf[AUDIO_DMA_RX_RING_WORDS]
    __attribute__((aligned(AUDIO_DMA_RX_RING_BYTES)));

static audio_dma_t        *g_dma_ctx = NULL;
static audio_dma_fill_cb_t g_fill_cb = NULL;

static inline void __not_in_flash_func(mirror_inv_buffer)(audio_dma_t *dma, uint32_t buf_idx) {
    const uint32_t words = dma->tx_block_words;
    for (uint32_t w = 0u; w < words; ++w) {
        dma->tx_inv_buf[buf_idx][w] = ~dma->tx_buf[buf_idx][w];
    }
}

static void __isr __not_in_flash_func(audio_dma_tx_irq_handler)(void) {
    for (uint32_t i = 0; i < 2u; ++i) {
        const uint ch = (uint)g_dma_ctx->tx_chan[i];
        if (dma_channel_get_irq0_status(ch)) {
            dma_channel_acknowledge_irq0(ch);
            dma_channel_set_read_addr(ch, g_dma_ctx->tx_buf[i], false);
            if (g_fill_cb) {
                g_fill_cb(g_dma_ctx->tx_buf[i], g_dma_ctx->tx_block_words);
            }
            if (g_dma_ctx->tx_inv_enabled) {
                mirror_inv_buffer(g_dma_ctx, i);
                dma_channel_set_read_addr((uint)g_dma_ctx->tx_inv_chan[i],
                                          g_dma_ctx->tx_inv_buf[i], false);
            }
        }
    }
}

static void abort_pair(int ch0, int ch1) {
    dma_channel_config c0 = dma_get_channel_config(ch0);
    dma_channel_config c1 = dma_get_channel_config(ch1);
    channel_config_set_chain_to(&c0, ch0);
    channel_config_set_chain_to(&c1, ch1);
    dma_channel_set_config(ch0, &c0, false);
    dma_channel_set_config(ch1, &c1, false);
    dma_channel_abort(ch0);
    dma_channel_abort(ch1);
    dma_channel_acknowledge_irq0(ch0);
    dma_channel_acknowledge_irq0(ch1);
}

static void configure_tx_channels(audio_dma_t *dma, PIO tx_pio,
                                  uint sm_dac_out, uint sm_dac_inv,
                                  uint32_t block_words, bool enable_inv) {
    if (block_words == 0u || block_words > AUDIO_DMA_TX_MAX_WORDS) {
        block_words = AUDIO_DMA_TX_MAX_WORDS;
    }
    dma->tx_block_words = block_words;
    dma->tx_inv_enabled = enable_inv;

    /* Offset-Binary-Stille fuer Startblock (bei Balanced: 0xAAAA5555 / ~ = 0x5555AAAA) */
    memset(dma->tx_buf, 0, sizeof(dma->tx_buf));
    memset(dma->tx_inv_buf, 0xFF, sizeof(dma->tx_inv_buf));

    for (uint32_t i = 0; i < 2u; ++i) {
        dma_channel_config ct = dma_channel_get_default_config(dma->tx_chan[i]);
        channel_config_set_transfer_data_size(&ct, DMA_SIZE_32);
        channel_config_set_read_increment(&ct, true);
        channel_config_set_write_increment(&ct, false);
        channel_config_set_dreq(&ct, pio_get_dreq(tx_pio, sm_dac_out, true));
        channel_config_set_chain_to(&ct, dma->tx_chan[i ^ 1u]);
        dma_channel_configure(dma->tx_chan[i], &ct,
                              &tx_pio->txf[sm_dac_out],
                              dma->tx_buf[i],
                              block_words,
                              false);
        dma_channel_acknowledge_irq0(dma->tx_chan[i]);
        dma_channel_set_irq0_enabled(dma->tx_chan[i], true);

        if (enable_inv) {
            dma_channel_config ci = dma_channel_get_default_config(dma->tx_inv_chan[i]);
            channel_config_set_transfer_data_size(&ci, DMA_SIZE_32);
            channel_config_set_read_increment(&ci, true);
            channel_config_set_write_increment(&ci, false);
            channel_config_set_dreq(&ci, pio_get_dreq(tx_pio, sm_dac_inv, true));
            channel_config_set_chain_to(&ci, dma->tx_inv_chan[i ^ 1u]);
            dma_channel_configure(dma->tx_inv_chan[i], &ci,
                                  &tx_pio->txf[sm_dac_inv],
                                  dma->tx_inv_buf[i],
                                  block_words,
                                  false);
        }
    }
}

void audio_dma_init(audio_dma_t *dma,
                    PIO rx_pio, uint sm_i2s_in,
                    PIO tx_pio, uint sm_dac_out, uint sm_dac_inv,
                    uint32_t initial_tx_words, bool enable_inv) {
    memset(dma, 0, sizeof(*dma));
    memset(g_rx_ring_buf, 0, sizeof(g_rx_ring_buf));
    dma->rx_target_frames = AUDIO_DMA_RX_TARGET_FRAMES;
    g_dma_ctx = dma;

    /* --- RX: Endlos-Ringtransfer PIO0-RX-FIFO -> g_rx_ring_buf --- */
    dma->rx_chan = dma_claim_unused_channel(true);
    dma_channel_config cr = dma_channel_get_default_config(dma->rx_chan);
    channel_config_set_transfer_data_size(&cr, DMA_SIZE_32);
    channel_config_set_read_increment(&cr, false);
    channel_config_set_write_increment(&cr, true);
    channel_config_set_ring(&cr, true, AUDIO_DMA_RX_RING_BITS);
    channel_config_set_dreq(&cr, pio_get_dreq(rx_pio, sm_i2s_in, false));
    dma_channel_configure(dma->rx_chan, &cr,
                          g_rx_ring_buf,
                          &rx_pio->rxf[sm_i2s_in],
                          dma_encode_endless_transfer_count(),
                          true);

    /* --- TX: Ping-Pong-Paar fuer SM0 + optionales Spiegel-Paar fuer SM1 (!DATA) --- */
    dma->tx_chan[0]     = dma_claim_unused_channel(true);
    dma->tx_chan[1]     = dma_claim_unused_channel(true);
    dma->tx_inv_chan[0] = dma_claim_unused_channel(true);
    dma->tx_inv_chan[1] = dma_claim_unused_channel(true);

    configure_tx_channels(dma, tx_pio, sm_dac_out, sm_dac_inv, initial_tx_words, enable_inv);
}

static void prime_tx_buffers(audio_dma_t *dma) {
    /* Beide Ping-Pong-Puffer vor DMA-Start ueber fill_cb befuellen, damit bei
     * Offset-Binary-DACs (TDA1541_SIM / BAL / TDA1540) kein -FullScale-DC-Pop entsteht */
    for (uint32_t i = 0u; i < 2u; ++i) {
        if (g_fill_cb) {
            g_fill_cb(dma->tx_buf[i], dma->tx_block_words);
        }
        if (dma->tx_inv_enabled) {
            mirror_inv_buffer(dma, i);
        }
    }
}

static void start_tx_channels(audio_dma_t *dma) {
    uint32_t mask = 1u << (uint)dma->tx_chan[0];
    if (dma->tx_inv_enabled) {
        mask |= 1u << (uint)dma->tx_inv_chan[0];
    }
    dma_start_channel_mask(mask);
}

void audio_dma_start_tx(audio_dma_t *dma, audio_dma_fill_cb_t fill_cb) {
    g_fill_cb = fill_cb;
    prime_tx_buffers(dma);
    irq_set_exclusive_handler(DMA_IRQ_0, audio_dma_tx_irq_handler);
    irq_set_priority(DMA_IRQ_0, PICO_HIGHEST_IRQ_PRIORITY);
    irq_set_enabled(DMA_IRQ_0, true);
    start_tx_channels(dma);
}

void audio_dma_stop_tx(audio_dma_t *dma) {
    irq_set_enabled(DMA_IRQ_0, false);
    abort_pair(dma->tx_chan[0], dma->tx_chan[1]);
    abort_pair(dma->tx_inv_chan[0], dma->tx_inv_chan[1]);
}

void audio_dma_reconfigure_tx(audio_dma_t *dma, PIO tx_pio,
                              uint sm_dac_out, uint sm_dac_inv,
                              uint32_t block_words, bool enable_inv) {
    configure_tx_channels(dma, tx_pio, sm_dac_out, sm_dac_inv, block_words, enable_inv);
    prime_tx_buffers(dma);
    irq_set_enabled(DMA_IRQ_0, true);
    start_tx_channels(dma);
}

uint32_t __not_in_flash_func(audio_dma_rx_level_frames)(const audio_dma_t *dma) {
    const uint32_t base  = (uint32_t)(uintptr_t)g_rx_ring_buf;
    const uint32_t waddr = dma_hw->ch[dma->rx_chan].write_addr;
    const uint32_t w     = ((waddr - base) & (AUDIO_DMA_RX_RING_BYTES - 1u)) / (2u * sizeof(int32_t));
    const uint32_t r     = dma->rx_read_frame & (AUDIO_DMA_RX_RING_FRAMES - 1u);
    return (w - r) & (AUDIO_DMA_RX_RING_FRAMES - 1u);
}

int32_t __not_in_flash_func(audio_dma_rx_level_error)(const audio_dma_t *dma) {
    return (int32_t)audio_dma_rx_level_frames(dma) - (int32_t)dma->rx_target_frames;
}

void audio_dma_set_rx_target_frames(audio_dma_t *dma, uint32_t target_frames) {
    if (!dma) {
        return;
    }
    if (target_frames < 32u) {
        target_frames = 32u;
    } else if (target_frames > (AUDIO_DMA_RX_RING_FRAMES / 2u)) {
        target_frames = AUDIO_DMA_RX_RING_FRAMES / 2u;
    }
    dma->rx_target_frames = target_frames;
}

uint32_t audio_dma_get_rx_target_frames(const audio_dma_t *dma) {
    return dma ? dma->rx_target_frames : AUDIO_DMA_RX_TARGET_FRAMES;
}

void __not_in_flash_func(audio_dma_rx_reset_read_ptr)(audio_dma_t *dma) {
    const uint32_t base  = (uint32_t)(uintptr_t)g_rx_ring_buf;
    const uint32_t waddr = dma_hw->ch[dma->rx_chan].write_addr;
    dma->rx_read_frame   = ((waddr - base) & (AUDIO_DMA_RX_RING_BYTES - 1u)) / (2u * sizeof(int32_t));
}

void __not_in_flash_func(audio_dma_rx_read_frame)(audio_dma_t *dma,
                                                  int32_t *out_left, int32_t *out_right) {
    const uint32_t idx = (dma->rx_read_frame & (AUDIO_DMA_RX_RING_FRAMES - 1u)) * 2u;
    __asm volatile("dmb" ::: "memory");
    *out_left  = g_rx_ring_buf[idx];
    *out_right = g_rx_ring_buf[idx + 1u];
    dma->rx_read_frame++;
}
