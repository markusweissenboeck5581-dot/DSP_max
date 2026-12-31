/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_AUDIO_DMA_H
#define DSPMAX_AUDIO_DMA_H

#include <stdint.h>
#include <stdbool.h>
#include "hardware/pio.h"
#include "dspmax_config.h"

#include "rx_ring.h"
#include "tx_guard.h"

/* Worst case storage, actual transfers use format-specific packed sizes. */
#define AUDIO_DMA_TX_MAX_WORDS      ((DSPMAX_MAX_OSR_SAMPLES * 128u) / 32u)

/* Callback im DMA-Interrupt: fuellt `block_words` Worte im freien TX-Puffer */
typedef void (*audio_dma_fill_cb_t)(uint32_t *block, uint32_t block_words);

typedef struct {
    int      rx_chan;           /* Endlos-Kanal PIO0-RX -> Ringpuffer */
    uint32_t rx_read_frame;     /* Software-Lesezeiger (Frames) */
    uint32_t rx_target_frames;  /* Laufzeit-Sollfuellstand (64..2048 Frames) */
    int      tx_chan[2];        /* IRQ-gesteuerte Ping-Pong-Kanaele fuer PIO1 SM0 (DATA+) */
    int      tx_inv_chan[2];    /* Optionale Ping-Pong-Kanaele fuer PIO1 SM1 (!DATA) */
    PIO      tx_pio;            /* Aktive PIO-Instanz fuer TXSTALL-Diagnose */
    uint     sm_dac_out;
    uint     sm_dac_inv;
    bool     tx_inv_enabled;
    bool     ext_mclk_counter; /* SM_EXT_MCLK counts GP20 */
    uint32_t tx_block_words;    /* Aktive Blockgroesse (7..48 Worte je nach DAC & OSR) */
    volatile uint32_t late_refills; /* Peer completed before return link was safely armed */
    tx_guard_t guard;
    uint32_t tx_buf[2][AUDIO_DMA_TX_MAX_WORDS];
    tx_trace_t trace;
} audio_dma_t;

void audio_dma_overload(audio_dma_t *dma);
void audio_dma_set_queue(unsigned slots, const uint32_t *silence);
uint32_t audio_dma_queue_low(void);
uint32_t audio_dma_queue_misses(void);
void     audio_dma_init(audio_dma_t *dma,
                        PIO rx_pio, uint sm_i2s_in,
                        PIO tx_pio, uint sm_dac_out, uint sm_dac_inv,
                        uint32_t initial_tx_words, bool enable_inv);

void audio_dma_restart_rx(audio_dma_t *dma);
void     audio_dma_start_tx(audio_dma_t *dma, audio_dma_fill_cb_t fill_cb, void (*mute)(void));
bool     audio_dma_wait_tx_ready(audio_dma_t *dma);
tx_fault_t audio_dma_poll_tx(audio_dma_t *dma);
void     audio_dma_stop_tx(audio_dma_t *dma);
void     audio_dma_reconfigure_tx(audio_dma_t *dma, PIO tx_pio,
                                  uint sm_dac_out, uint sm_dac_inv,
                                  uint32_t block_words, bool enable_inv);

uint32_t audio_dma_rx_producer(const audio_dma_t *dma);
uint32_t audio_dma_rx_level_frames(const audio_dma_t *dma);
int32_t  audio_dma_rx_level_error(const audio_dma_t *dma);
void     audio_dma_set_rx_target_frames(audio_dma_t *dma, uint32_t target_frames);
uint32_t audio_dma_get_rx_target_frames(const audio_dma_t *dma);
void     audio_dma_rx_reset_read_ptr(audio_dma_t *dma);
void     audio_dma_rx_read_block(audio_dma_t *dma, int32_t *left, int32_t *right, uint32_t frames);

#endif /* DSPMAX_AUDIO_DMA_H */
