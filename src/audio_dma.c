/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax - DMA-Treiber (Endlos-RX-Ring + dynamisches TX-Ping-Pong, optional
 *          synchrones !DATA-Spiegel-Ping-Pong fuer TDA1541_SIM_BAL)
 * ============================================================================ */

#include "audio_dma.h"
#include "rt02.h"
#include "hardware/sync.h"
#include <string.h>
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/timer.h"
#include "pico.h"
#include "perf_diag.h"

static int32_t g_rx_ring_buf[AUDIO_DMA_RX_RING_WORDS]
    __attribute__((aligned(AUDIO_DMA_RX_RING_BYTES)));

static rt02_tx_t g_tx;
static audio_dma_t        *g_dma_ctx = NULL;
static audio_dma_fill_cb_t g_fill_cb = NULL;

static inline void __not_in_flash_func(mirror_inv_buffer)(audio_dma_t *dma, uint32_t buf_idx) {
    const uint32_t words = dma->tx_block_words;
    for (uint32_t w = 0u; w < words; ++w) {
        dma->tx_inv_buf[buf_idx][w] = ~dma->tx_buf[buf_idx][w];
    }
}

static inline void __not_in_flash_func(check_dma_chan_errors)(uint ch) {
#if DSPMAX_ENABLE_PERF_DIAG
    const uint32_t ctrl = dma_hw->ch[ch].al1_ctrl;
    const uint32_t err  = ctrl & (DMA_CH0_CTRL_TRIG_READ_ERROR_BITS |
                                  DMA_CH0_CTRL_TRIG_WRITE_ERROR_BITS);
    if (err != 0u) {
        /* W1C ueber atomares SET-Alias loescht nur gesetzte Error-Flags, bewahrt RW-Bits */
        hw_set_bits(&dma_hw->ch[ch].al1_ctrl, err);
        perf_diag_record_dma_err((err & DMA_CH0_CTRL_TRIG_READ_ERROR_BITS) != 0u,
                                 (err & DMA_CH0_CTRL_TRIG_WRITE_ERROR_BITS) != 0u);
    }
#else
    (void)ch;
#endif
}

static inline void __not_in_flash_func(check_pio_txstall_flags)(PIO pio, uint32_t sm_mask) {
#if DSPMAX_ENABLE_PERF_DIAG
    if (!pio) {
        return;
    }
    const uint32_t stall_mask = (sm_mask & 0xFu) << PIO_FDEBUG_TXSTALL_LSB;
    const uint32_t fdbg       = pio->fdebug & stall_mask;
    if (fdbg != 0u) {
        pio->fdebug = fdbg; /* Sticky W1C */
        perf_diag_record_pio_txstall();
    }
#else
    (void)pio;
    (void)sm_mask;
#endif
}

static void __isr __not_in_flash_func(audio_dma_tx_irq_handler)(void) {
#if DSPMAX_ENABLE_PERF_DIAG
    const uint32_t t_irq0  = perf_diag_now_c0();
    const uint32_t us_irq0 = timer_hw->timerawl;
#endif
    /* No hardware chain can restart a slot during refill. Start the already
     * primed peer first, then return the completed slot to the CPU. */
    const uint32_t irq = dma_hw->ints0 & (g_tx.mask[0] | g_tx.mask[1]);
    if (!irq) return; /* No TX completion, e.g. a stale NVIC request. */
    dma_hw->ints0 = irq;
    const unsigned i = g_tx.active;
    const uint ch = (uint)g_dma_ctx->tx_chan[i];
    const uint inv = (uint)g_dma_ctx->tx_inv_chan[i];
    uint32_t busy = dma_channel_is_busy(ch) ? 1u << ch : 0u;
    if (g_dma_ctx->tx_inv_enabled && dma_channel_is_busy(inv)) {
        busy |= 1u << inv;
    }
    if ((irq & busy) || (irq & ~g_tx.mask[i])) {
        perf_diag_record_dma_conflict((irq & ~g_tx.mask[i]) != 0u, (irq & busy) != 0u);
    }
    /* A split balanced completion is not a second audio block. */
    if (!rt02_complete(&g_tx, irq, busy)) return;

    __dmb();
    dma_start_channel_mask(g_tx.pending);
    if (g_fill_cb) {
        g_fill_cb(g_dma_ctx->tx_buf[i], g_dma_ctx->tx_block_words);
    }
    dma_channel_set_read_addr(ch, g_dma_ctx->tx_buf[i], false);
    if (g_dma_ctx->tx_inv_enabled) {
#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_bal0 = perf_diag_now_c0();
#endif
        mirror_inv_buffer(g_dma_ctx, i);
        dma_channel_set_read_addr((uint)g_dma_ctx->tx_inv_chan[i],
                                  g_dma_ctx->tx_inv_buf[i], false);
#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_bal1 = perf_diag_now_c0();
        perf_diag_record_c0(PERF_M_BAL_MIRROR,
                            perf_diag_delta_cycles(g_perf_diag.timer_src[0], t_bal0, t_bal1));

        /* Abweichung des aktiven Ping-Pong-Zwillingkanals zwischen DATA+ und !DATA */
        const uint peer_pos = (uint)g_dma_ctx->tx_chan[i ^ 1u];
        const uint peer_inv = (uint)g_dma_ctx->tx_inv_chan[i ^ 1u];
        const uint32_t rem_pos = dma_hw->ch[peer_pos].transfer_count;
        const uint32_t rem_inv = dma_hw->ch[peer_inv].transfer_count;
        const uint32_t skew = (rem_pos >= rem_inv) ? (rem_pos - rem_inv) : (rem_inv - rem_pos);
        perf_diag_record_bal_skew(skew);
#endif
    }
#if DSPMAX_ENABLE_PERF_DIAG
    /* The peer has already exhausted its FIFO requests during this refill. */
    if (dma_hw->ints0 & g_tx.pending) {
        ++g_dma_ctx->late_refills;
    }
    uint32_t sm_mask = 1u << g_dma_ctx->sm_dac_out;
    if (g_dma_ctx->tx_inv_enabled) {
        sm_mask |= 1u << g_dma_ctx->sm_dac_inv;
    }
    check_pio_txstall_flags(g_dma_ctx->tx_pio, sm_mask);
    check_dma_chan_errors((uint)g_dma_ctx->rx_chan);
    check_dma_chan_errors((uint)g_dma_ctx->tx_chan[0]);
    check_dma_chan_errors((uint)g_dma_ctx->tx_chan[1]);
    if (g_dma_ctx->tx_inv_enabled) {
        check_dma_chan_errors((uint)g_dma_ctx->tx_inv_chan[0]);
        check_dma_chan_errors((uint)g_dma_ctx->tx_inv_chan[1]);
    }

    const uint32_t t_irq1  = perf_diag_now_c0();
    const uint32_t us_irq1 = timer_hw->timerawl;
    const uint32_t irq_cyc = perf_diag_guard_cycles(g_perf_diag.timer_src[0],
                                                    t_irq0, t_irq1, us_irq1 - us_irq0);
    perf_diag_record_c0(PERF_M_IRQ_TOTAL, irq_cyc);
    perf_diag_check_deadline(irq_cyc);
    perf_diag_slot_count_inc();
    perf_diag_tick_grace();
#endif
}

static void configure_tx_channels(audio_dma_t *dma, PIO tx_pio,
                                  uint sm_dac_out, uint sm_dac_inv,
                                  uint32_t block_words, bool enable_inv) {
    if (block_words == 0u || block_words > AUDIO_DMA_TX_MAX_WORDS) {
        block_words = AUDIO_DMA_TX_MAX_WORDS;
    }
    dma->tx_pio         = tx_pio;
    dma->sm_dac_out     = sm_dac_out;
    dma->sm_dac_inv     = sm_dac_inv;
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
        channel_config_set_high_priority(&ct, true);
        channel_config_set_dreq(&ct, pio_get_dreq(tx_pio, sm_dac_out, true));
        channel_config_set_chain_to(&ct, dma->tx_chan[i]);
        dma_channel_configure(dma->tx_chan[i], &ct,
                              &tx_pio->txf[sm_dac_out],
                              dma->tx_buf[i],
                              block_words,
                              false);
        dma_channel_acknowledge_irq0(dma->tx_chan[i]);
        dma_channel_set_irq0_enabled(dma->tx_chan[i], true);

        g_tx.mask[i] = 1u << (uint)dma->tx_chan[i];
        dma_channel_acknowledge_irq0(dma->tx_inv_chan[i]);
        dma_channel_set_irq0_enabled(dma->tx_inv_chan[i], enable_inv);
        if (enable_inv) {
            g_tx.mask[i] |= 1u << (uint)dma->tx_inv_chan[i];
            dma_channel_config ci = dma_channel_get_default_config(dma->tx_inv_chan[i]);
            channel_config_set_transfer_data_size(&ci, DMA_SIZE_32);
            channel_config_set_read_increment(&ci, true);
            channel_config_set_write_increment(&ci, false);
            channel_config_set_high_priority(&ci, true);
            channel_config_set_dreq(&ci, pio_get_dreq(tx_pio, sm_dac_inv, true));
            channel_config_set_chain_to(&ci, dma->tx_inv_chan[i]);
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
    channel_config_set_high_priority(&cr, true);
    channel_config_set_dreq(&cr, pio_get_dreq(rx_pio, sm_i2s_in, false));
    channel_config_set_irq_quiet(&cr, true);
    dma_channel_configure(dma->rx_chan, &cr,
                          g_rx_ring_buf,
                          &rx_pio->rxf[sm_i2s_in],
                          dma_encode_transfer_count_with_self_trigger(RX_RELOAD_WORDS),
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

static void start_tx_channels(void) {
    rt02_start(&g_tx);
    __dmb();
    irq_set_enabled(DMA_IRQ_0, true);
    dma_start_channel_mask(g_tx.pending);
}

void audio_dma_start_tx(audio_dma_t *dma, audio_dma_fill_cb_t fill_cb) {
    g_fill_cb = fill_cb;
    perf_diag_set_reconfig(true);
    prime_tx_buffers(dma);
    if (dma->tx_pio) {
        uint32_t sm_mask = (1u << dma->sm_dac_out) |
                           (dma->tx_inv_enabled ? (1u << dma->sm_dac_inv) : 0u);
        dma->tx_pio->fdebug = (sm_mask & 0xFu) << PIO_FDEBUG_TXSTALL_LSB;
    }
    irq_set_exclusive_handler(DMA_IRQ_0, audio_dma_tx_irq_handler);
    irq_set_priority(DMA_IRQ_0, PICO_HIGHEST_IRQ_PRIORITY);
    start_tx_channels();
    perf_diag_set_reconfig(false);
}

void audio_dma_stop_tx(audio_dma_t *dma) {
    perf_diag_set_reconfig(true);
    irq_set_enabled(DMA_IRQ_0, false);
    /* RP2350-E5: all TX channels are self-chained (no cross-trigger).
     * SDK cleanup clears EN and masks channel IRQs before abort, then
     * clears raw completion status. Claims survive for configure_tx_channels.
     * Leave the independently running RX ring untouched. */
    for (unsigned i = 0; i < 2u; ++i) {
        dma_channel_cleanup(dma->tx_chan[i]);
        dma_channel_cleanup(dma->tx_inv_chan[i]);
    }
    irq_clear(DMA_IRQ_0); /* Exclusive IRQ, all TX sources now quiescent. */
}

void audio_dma_reconfigure_tx(audio_dma_t *dma, PIO tx_pio,
                              uint sm_dac_out, uint sm_dac_inv,
                              uint32_t block_words, bool enable_inv) {
    configure_tx_channels(dma, tx_pio, sm_dac_out, sm_dac_inv, block_words, enable_inv);
    prime_tx_buffers(dma);
    if (dma->tx_pio) {
        uint32_t sm_mask = (1u << dma->sm_dac_out) |
                           (dma->tx_inv_enabled ? (1u << dma->sm_dac_inv) : 0u);
        dma->tx_pio->fdebug = (sm_mask & 0xFu) << PIO_FDEBUG_TXSTALL_LSB;
    }
    start_tx_channels();
    perf_diag_set_reconfig(false);
}

static inline uint32_t __not_in_flash_func(rx_producer)(const audio_dma_t *dma) {
    const uint32_t remaining = dma_hw->ch[dma->rx_chan].transfer_count;
    return rx_completed_frames(remaining & DMA_CH0_TRANS_COUNT_COUNT_BITS);
}

uint32_t __not_in_flash_func(audio_dma_rx_level_frames)(const audio_dma_t *dma) {
    return rx_available(rx_producer(dma), dma->rx_read_frame);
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
    dma->rx_read_frame = rx_producer(dma);
}

void __not_in_flash_func(audio_dma_rx_read_block)(audio_dma_t *dma,
                                                  int32_t *left, int32_t *right,
                                                  uint32_t frames) {
    const uint32_t read_frame = dma->rx_read_frame;
    __dmb();
    rx_copy_frames(g_rx_ring_buf, read_frame, left, right, frames);
    dma->rx_read_frame = read_frame + frames;
}
