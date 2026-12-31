/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax - DMA-Treiber (Endlos-RX-Ring + dynamisches TX-Ping-Pong, optional
 *          synchrones !DATA-Spiegel-Ping-Pong fuer TDA1541_SIM_BAL)
 * ============================================================================ */

#include "audio_dma.h"
#include "pio_resources.h"
#include "rt02.h"
#include "audio_plan.h"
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
static void (*g_mute_tx)(void);

// Completed slots return to the producer in order. Only DMA IRQ writes
// released, only the lower-priority software IRQ publishes produced.
static struct {
    volatile uint32_t released, produced;
    uint32_t slots, read, write;
    volatile uint32_t low, misses;
    const uint32_t *silence;
    uint irq;
} queue;
_Alignas(8) static uint32_t pool[TX_POOL_WORDS];

void audio_dma_set_queue(unsigned slots, const uint32_t *silence) {
    queue.slots = slots > 2 ? slots : 0;
    queue.silence = silence;
}
uint32_t audio_dma_queue_low(void) { return queue.low; }
uint32_t audio_dma_queue_misses(void) { return queue.misses; }

static void __isr __not_in_flash_func(produce_audio)(void) {
    audio_dma_t *dma = g_dma_ctx;
    if (!queue.slots || dma->guard.fault || queue.released == queue.produced) return;
    __dmb();
#if DSPMAX_ENABLE_PERF_DIAG
    const uint32_t t = perf_diag_now_c0();
#endif
    g_fill_cb(pool + queue.write * dma->tx_block_words, dma->tx_block_words);
    if (++queue.write == queue.slots) queue.write = 0;
    __dmb();
    ++queue.produced;
#if DSPMAX_ENABLE_PERF_DIAG
    perf_diag_check_deadline(perf_diag_delta_cycles(g_perf_diag.timer_src[0], t, perf_diag_now_c0()));
#endif
    // IRQ requests coalesce. Recheck after publishing instead of spinning.
    if (queue.released != queue.produced && !dma->guard.fault) irq_set_pending(queue.irq);
}

static inline uint32_t tx_sm_mask(const audio_dma_t *dma) {
    return (1u << dma->sm_dac_out) |
           (dma->tx_inv_enabled ? (1u << dma->sm_dac_inv) : 0u) |
           (dma->ext_mclk_counter ? (1u << SM_EXT_MCLK) : 0u);
}

// Keep the fault path in SRAM. Retry only when the low word rolls over.
static inline uint64_t __not_in_flash_func(tx_now_us)(void) {
    uint32_t hi, lo;
    do {
        hi = timer_hw->timerawh;
        lo = timer_hw->timerawl;
    } while (hi != timer_hw->timerawh);
    return ((uint64_t)hi << 32) | lo;
}

// Called only for exceptional events. The slot is the next expected completion.
static void __not_in_flash_func(trace_tx)(audio_dma_t *dma, tx_fault_t reason,
                                         uint32_t stalled, uint64_t now) {
    tx_trace_t *trace = &dma->trace;
    tx_observation_t *e = &trace->entry[trace->next % TX_TRACE_DEPTH];
    const unsigned i = g_tx.active;
    e->at_us = now;
    e->progress_age_us = (uint32_t)now - dma->guard.last_progress_us;
    e->reason = reason;
    e->stalled_sms = stalled >> PIO_FDEBUG_TXSTALL_LSB;
    e->slot = i;
#if DSPMAX_ENABLE_PERF_DIAG
    e->in_ui = g_perf_diag.in_ui;
#else
    e->in_ui = 0;
#endif
    e->remaining = (uint16_t)dma_hw->ch[dma->tx_chan[i]].transfer_count;
    e->inverse_remaining = dma->tx_inv_enabled
        ? (uint16_t)dma_hw->ch[dma->tx_inv_chan[i]].transfer_count : 0;
    ++trace->next;
    if (trace->count < TX_TRACE_DEPTH) ++trace->count;
}

// Core 0, in the TX IRQ or with interrupts masked. Leave abort, logging
// and reconfiguration to the foreground. Never stop RX, OLED or S/PDIF.
static void __not_in_flash_func(stop_on_fault)(audio_dma_t *dma, tx_fault_t reason, uint32_t stalled) {
    if (dma->guard.fault != TX_OK) return;
    g_mute_tx();
    dma->guard.fault = reason;
    hw_clear_bits(&dma_hw->inte0, g_tx.mask[0] | g_tx.mask[1]);
    pio_set_sm_mask_enabled(dma->tx_pio, tx_sm_mask(dma), false);
    trace_tx(dma, reason, stalled, tx_now_us());
}

static inline void __not_in_flash_func(trip_tx)(audio_dma_t *dma, tx_fault_t reason) {
    stop_on_fault(dma, reason, 0);
}

// At most one forward link per lane. Never write CTRL_TRIG to change
// CHAIN_TO: AL1_CTRL is the non-triggering alias, including on an active DMA.
static inline void __not_in_flash_func(tx_link)(uint from, uint to) {
    hw_write_masked(&dma_hw->ch[from].al1_ctrl, to << DMA_CH0_CTRL_TRIG_CHAIN_TO_LSB,
                    DMA_CH0_CTRL_TRIG_CHAIN_TO_BITS);
}

void __not_in_flash_func(audio_dma_overload)(audio_dma_t *dma) {
    uint32_t irq = save_and_disable_interrupts();
    trip_tx(dma, TX_DSP_OVERLOAD);
    restore_interrupts(irq);
}

static inline void __not_in_flash_func(check_dma_chan_errors)(uint ch, uint32_t ctrl) {
    const uint32_t err  = ctrl & (DMA_CH0_CTRL_TRIG_READ_ERROR_BITS |
                                  DMA_CH0_CTRL_TRIG_WRITE_ERROR_BITS);
    if (err != 0u) {
        /* W1C ueber atomares SET-Alias loescht nur gesetzte Error-Flags, bewahrt RW-Bits */
        hw_set_bits(&dma_hw->ch[ch].al1_ctrl, err);
        perf_diag_record_dma_err((err & DMA_CH0_CTRL_TRIG_READ_ERROR_BITS) != 0u,
                                 (err & DMA_CH0_CTRL_TRIG_WRITE_ERROR_BITS) != 0u);
    }
}

static inline void __not_in_flash_func(check_pio_txstall_flags)(audio_dma_t *dma) {
    const uint32_t mask = tx_sm_mask(dma) << PIO_FDEBUG_TXSTALL_LSB;
    const uint32_t stalled = dma->tx_pio->fdebug & mask;
    if (!stalled) return;
    dma->tx_pio->fdebug = stalled; // W1C only owned state machines
    perf_diag_record_pio_txstall();
    const uint64_t now = tx_now_us();
    // A missed BCK slot breaks frame alignment. Requalify immediately.
    tx_fault_t fault = dma->ext_mclk_counter ? TX_STALL_BURST :
                       tx_guard_stall(&dma->guard, stalled, mask, now);
    if (fault != TX_OK) stop_on_fault(dma, fault, stalled);
    else trace_tx(dma, TX_OK, stalled, now);
}

static void __isr __not_in_flash_func(audio_dma_tx_irq_handler)(void) {
#if DSPMAX_ENABLE_PERF_DIAG
    const uint32_t t_irq0  = perf_diag_now_c0();
#endif
    const uint32_t us_irq0 = timer_hw->timerawl;
    /* A completed lane has already triggered the prepared peer. Its
     * return link stays disabled while the CPU owns the completed slot. */
    const uint32_t irq = dma_hw->ints0 & (g_tx.mask[0] | g_tx.mask[1]);
    if (!irq) return; /* No TX completion, e.g. a stale NVIC request. */
    dma_hw->ints0 = irq;
    if (g_dma_ctx->guard.fault != TX_OK) return;
    const unsigned i = g_tx.active;
    const uint ch = (uint)g_dma_ctx->tx_chan[i];
    const uint inv = (uint)g_dma_ctx->tx_inv_chan[i];
    const uint32_t ctrl = dma_hw->ch[ch].al1_ctrl;
    const uint32_t inv_ctrl = g_dma_ctx->tx_inv_enabled ? dma_hw->ch[inv].al1_ctrl : 0u;
    if ((ctrl | inv_ctrl) & (DMA_CH0_CTRL_TRIG_READ_ERROR_BITS | DMA_CH0_CTRL_TRIG_WRITE_ERROR_BITS)) {
        check_dma_chan_errors(ch, ctrl);
        check_dma_chan_errors(inv, inv_ctrl);
        trip_tx(g_dma_ctx, TX_DMA_ERROR);
        return;
    }
    const uint32_t busy = ((ctrl & DMA_CH0_CTRL_TRIG_BUSY_BITS) ? 1u << ch : 0u) |
                          ((inv_ctrl & DMA_CH0_CTRL_TRIG_BUSY_BITS) ? 1u << inv : 0u);
    if ((irq & busy) || (irq & ~g_tx.mask[i])) {
        perf_diag_record_dma_conflict((irq & ~g_tx.mask[i]) != 0u, (irq & busy) != 0u);
        trip_tx(g_dma_ctx, TX_SLOT_CONFLICT);
        return;
    }
    /* A split balanced completion is not a second audio block. */
    if (!rt02_complete(&g_tx, irq, busy)) return;

    const uint peer = (uint)g_dma_ctx->tx_chan[i ^ 1u];
    const uint peer_inv = (uint)g_dma_ctx->tx_inv_chan[i ^ 1u];
    tx_link(ch, ch);
    if (g_dma_ctx->tx_inv_enabled) tx_link(inv, inv);
    g_dma_ctx->guard.last_progress_us = us_irq0;
    uint32_t *next = g_dma_ctx->tx_buf[i];
    if (queue.slots) {
        const uint32_t debt = queue.released - queue.produced;
        if (debt >= queue.slots - 2u) {
            ++queue.misses;
            queue.low = 0;
            trip_tx(g_dma_ctx, TX_QUEUE_EMPTY);
            return;
        }
        const uint32_t ready = queue.slots - 2u - debt;
        if (ready < queue.low) queue.low = ready;
        __dmb();
        next = pool + queue.read * g_dma_ctx->tx_block_words;
        if (++queue.read == queue.slots) queue.read = 0;
    } else if (g_fill_cb) {
        g_fill_cb(next, g_dma_ctx->tx_block_words);
    }
    if (g_dma_ctx->guard.fault) return;
    dma_channel_set_read_addr(ch, next, false);
    if (g_dma_ctx->tx_inv_enabled) {
#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_bal0 = perf_diag_now_c0();
#endif
        // Both DMA lanes read the same immutable data. GP18/19 invert it.
        dma_channel_set_read_addr(inv, next, false);
#if DSPMAX_ENABLE_PERF_DIAG
        const uint32_t t_bal1 = perf_diag_now_c0();
        perf_diag_record_c0(PERF_M_BAL_ARM,
                            perf_diag_delta_cycles(g_perf_diag.timer_src[0], t_bal0, t_bal1));
#endif
        /* Abweichung des aktiven Ping-Pong-Zwillingkanals zwischen DATA+ und !DATA */
        const uint32_t rem_pos = dma_hw->ch[peer].transfer_count;
        const uint32_t rem_inv = dma_hw->ch[peer_inv].transfer_count;
        const uint32_t skew = (rem_pos >= rem_inv) ? (rem_pos - rem_inv) : (rem_inv - rem_pos);
        perf_diag_record_bal_skew(skew);
        if (skew > 2u) trip_tx(g_dma_ctx, TX_BAL_DESYNC);
    }
    check_pio_txstall_flags(g_dma_ctx);
    if (g_dma_ctx->guard.fault == TX_OK) {
        // Publish both read addresses before either lane can return.
        __dmb();
        tx_link(peer, ch);
        if (g_dma_ctx->tx_inv_enabled) tx_link(peer_inv, inv);
        // If a peer completed before its return link was visible we cannot
        // safely retrigger just one lane. Fail closed even without diagnostics.
        if (dma_hw->ints0 & g_tx.pending) {
            ++g_dma_ctx->late_refills;
            trip_tx(g_dma_ctx, TX_SLOT_CONFLICT);
        }
    }
#if DSPMAX_ENABLE_PERF_DIAG
    const uint rx = (uint)g_dma_ctx->rx_chan;
    check_dma_chan_errors(rx, dma_hw->ch[rx].al1_ctrl);
    const uint32_t t_irq1  = perf_diag_now_c0();
    const uint32_t us_irq1 = timer_hw->timerawl;
    const uint32_t irq_cyc = perf_diag_guard_cycles(g_perf_diag.timer_src[0],
                                                    t_irq0, t_irq1, us_irq1 - us_irq0);
    perf_diag_record_c0(PERF_M_IRQ_TOTAL, irq_cyc);
    if (!queue.slots) perf_diag_check_deadline(irq_cyc);
    perf_diag_slot_count_inc();
    perf_diag_tick_grace();
#endif
    if (queue.slots && !g_dma_ctx->guard.fault) {
        __dmb();
        ++queue.released;
        irq_set_pending(queue.irq);
    }
}

static void configure_tx_channels(audio_dma_t *dma, PIO tx_pio,
                                  uint sm_dac_out, uint sm_dac_inv,
                                  uint32_t block_words, bool enable_inv) {
    if (block_words == 0u || block_words > AUDIO_DMA_TX_MAX_WORDS) {
        block_words = AUDIO_DMA_TX_MAX_WORDS;
    }
    if (queue.slots > TX_POOL_WORDS / block_words) panic("TX pool capacity");
    dma->guard = (tx_guard_t){0};
    dma->tx_pio         = tx_pio;
    dma->sm_dac_out     = sm_dac_out;
    dma->sm_dac_inv     = sm_dac_inv;
    dma->tx_block_words = block_words;
    dma->tx_inv_enabled = enable_inv;

    /* prime_tx_buffers supplies the DAC-specific offset-binary silence. */
    memset(dma->tx_buf, 0, sizeof(dma->tx_buf));

    for (uint32_t i = 0; i < 2u; ++i) {
        dma_channel_config ct = dma_channel_get_default_config(dma->tx_chan[i]);
        channel_config_set_transfer_data_size(&ct, DMA_SIZE_32);
        channel_config_set_read_increment(&ct, true);
        channel_config_set_write_increment(&ct, false);
        channel_config_set_high_priority(&ct, true);
        channel_config_set_dreq(&ct, pio_get_dreq(tx_pio, sm_dac_out, true));
        // Slot 0 starts slot 1. Slot 1 is terminal until slot 0 is refilled.
        channel_config_set_chain_to(&ct, dma->tx_chan[1]);
        dma_channel_configure(dma->tx_chan[i], &ct,
                              &tx_pio->txf[sm_dac_out],
                              queue.slots ? pool + i*block_words : dma->tx_buf[i],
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
            channel_config_set_chain_to(&ci, dma->tx_inv_chan[1]);
            dma_channel_configure(dma->tx_inv_chan[i], &ci,
                                  &tx_pio->txf[sm_dac_inv],
                                  queue.slots ? pool + i*block_words : dma->tx_buf[i],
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

// RX SM stopped and FIFO cleared. Re-base both ring address and transfer
// counter together so the first post-PLL stereo pair starts on an even word.
void audio_dma_restart_rx(audio_dma_t *dma) {
    dma_channel_abort(dma->rx_chan);
    dma->rx_read_frame = 0;
    dma_channel_set_write_addr(dma->rx_chan, g_rx_ring_buf, false);
    dma_channel_set_trans_count(dma->rx_chan,
        dma_encode_transfer_count_with_self_trigger(RX_RELOAD_WORDS), true);
}

static void prime_tx_buffers(audio_dma_t *dma) {
    queue.released = queue.produced = queue.write = 0;
    queue.read = 2;
    queue.low = queue.slots ? queue.slots - 2 : 0;
    if (queue.slots) {
        for (unsigned i=0; i<queue.slots; ++i)
            memcpy(pool+i*dma->tx_block_words, queue.silence, dma->tx_block_words*sizeof(uint32_t));
        return;
    }
    /* Beide Ping-Pong-Puffer vor DMA-Start ueber fill_cb befuellen, damit bei
     * Offset-Binary-DACs (TDA1541_SIM / BAL / TDA1540) kein -FullScale-DC-Pop entsteht */
    for (uint32_t i = 0u; i < 2u; ++i) {
        if (g_fill_cb) {
            g_fill_cb(dma->tx_buf[i], dma->tx_block_words);
        }
    }
}

static void start_tx_channels(void) {
    rt02_start(&g_tx);
    __dmb();
    irq_set_enabled(DMA_IRQ_0, true);
    dma_start_channel_mask(g_tx.pending);
}

void audio_dma_start_tx(audio_dma_t *dma, audio_dma_fill_cb_t fill_cb, void (*mute)(void)) {
    queue.irq = (uint)user_irq_claim_unused(true);
    irq_set_exclusive_handler(queue.irq, produce_audio);
    irq_set_priority(queue.irq, 0x40);
    irq_set_enabled(queue.irq, true);
    g_mute_tx = mute;
    g_fill_cb = fill_cb;
    perf_diag_set_reconfig(true);
    prime_tx_buffers(dma);
    if (dma->tx_pio) {
        dma->tx_pio->fdebug = tx_sm_mask(dma) << PIO_FDEBUG_TXSTALL_LSB;
    }
    irq_set_exclusive_handler(DMA_IRQ_0, audio_dma_tx_irq_handler);
    irq_set_priority(DMA_IRQ_0, PICO_HIGHEST_IRQ_PRIORITY);
    start_tx_channels();
    perf_diag_set_reconfig(false);
}

void audio_dma_stop_tx(audio_dma_t *dma) {
    perf_diag_set_reconfig(true);
    irq_set_enabled(DMA_IRQ_0, false);
    irq_clear(queue.irq); // foreground owns both handlers until restart
    // RP2350-E5: disable every potential chain target before the first
    // abort. SDK cleanup then removes links and clears stale IRQ status.
    for (unsigned i = 0; i < 2u; ++i) {
        hw_clear_bits(&dma_hw->ch[dma->tx_chan[i]].al1_ctrl, DMA_CH0_CTRL_TRIG_EN_BITS);
        hw_clear_bits(&dma_hw->ch[dma->tx_inv_chan[i]].al1_ctrl, DMA_CH0_CTRL_TRIG_EN_BITS);
    }
    __dmb();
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
        dma->tx_pio->fdebug = tx_sm_mask(dma) << PIO_FDEBUG_TXSTALL_LSB;
    }
    start_tx_channels();
    perf_diag_set_reconfig(false);
}

// All DAC programs use joined eight-word TX FIFOs. Short TDA1540
// blocks can complete during priming, before the state machines run.
bool audio_dma_wait_tx_ready(audio_dma_t *dma) {
    const uint32_t start = timer_hw->timerawl;
    const uint32_t target = dma->tx_block_words < 8u ? dma->tx_block_words : 8u;
    while (dma->guard.fault == TX_OK) {
        if (pio_sm_get_tx_fifo_level(dma->tx_pio, dma->sm_dac_out) >= target &&
            (!dma->tx_inv_enabled ||
             pio_sm_get_tx_fifo_level(dma->tx_pio, dma->sm_dac_inv) >= target)) {
            dma->guard.last_progress_us = timer_hw->timerawl;
            return true;
        }
        if (timer_hw->timerawl - start >= TX_PREFILL_US) {
            uint32_t irq = save_and_disable_interrupts();
            trip_tx(dma, TX_PREFILL_TIMEOUT);
            restore_interrupts(irq);
            break;
        }
    }
    return false;
}

tx_fault_t audio_dma_poll_tx(audio_dma_t *dma) {
    // Recheck under the IRQ mask only on a suspected loss of completions.
    uint32_t last = dma->guard.last_progress_us;
    if (dma->guard.fault == TX_OK && timer_hw->timerawl - last >= TX_PROGRESS_US) {
        uint32_t irq = save_and_disable_interrupts();
        if (dma->guard.last_progress_us == last) trip_tx(dma, TX_NO_PROGRESS);
        restore_interrupts(irq);
    }
    return dma->guard.fault;
}

static inline uint32_t __not_in_flash_func(rx_producer)(const audio_dma_t *dma) {
    const uint32_t remaining = dma_hw->ch[dma->rx_chan].transfer_count;
    return rx_completed_frames(remaining & DMA_CH0_TRANS_COUNT_COUNT_BITS);
}

uint32_t audio_dma_rx_producer(const audio_dma_t *dma) {
    return rx_producer(dma);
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
