/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_AUDIO_DMA_H
#define DSPMAX_AUDIO_DMA_H

#include <stdint.h>
#include <stdbool.h>
#include "hardware/pio.h"
#include "dspmax_config.h"

/* Konfigurierbarer De-Jittering RX-Ringpuffer (physisch 32 KB Hardware-Ring):
 *   8192 Worte = 4096 Stereo-Frames = 32768 Byte (2^15, RP2350 DMA Ring-Alignment)
 *   Soll-Fuellstand zur Laufzeit waehlbar: 64 / 128 / 256 / 1024 / 2048 Frames
 *   -> Default 64 Frames: max. 3,25 ms Gesamtlatenz @ 44,1 kHz (< 4 ms!) */
#define AUDIO_DMA_RX_RING_BITS      15u
#define AUDIO_DMA_RX_RING_BYTES     (1u << AUDIO_DMA_RX_RING_BITS)
#define AUDIO_DMA_RX_RING_WORDS     (AUDIO_DMA_RX_RING_BYTES / sizeof(int32_t))
#define AUDIO_DMA_RX_RING_FRAMES    (AUDIO_DMA_RX_RING_WORDS / 2u)
#define AUDIO_DMA_RX_TARGET_FRAMES  DSPMAX_FIFO_DEFAULT_FRAMES

/* TX-Block: maximal 64 Worte (32 OSR-Samples x 64 Bit / 32 bei 8x TDA1387_BAL).
 * Bei BurrBrown_24: max. 48 Worte; bei 16-Bit-Modi: 32 Worte. */
#define AUDIO_DMA_TX_MAX_WORDS      ((DSPMAX_MAX_OSR_SAMPLES * 64u) / 32u)

/* Callback im DMA-Interrupt: fuellt `block_words` Worte im freien TX-Puffer */
typedef void (*audio_dma_fill_cb_t)(uint32_t *block, uint32_t block_words);

typedef struct {
    int      rx_chan;           /* Endlos-Kanal PIO0-RX -> Ringpuffer */
    uint32_t rx_read_frame;     /* Software-Lesezeiger (Frames) */
    uint32_t rx_target_frames;  /* Laufzeit-Sollfuellstand (64..2048 Frames) */
    int      tx_chan[2];        /* Verkettete Ping-Pong-Kanaele fuer PIO1 SM0 (DATA+) */
    int      tx_inv_chan[2];    /* Optionale Ping-Pong-Kanaele fuer PIO1 SM1 (!DATA) */
    PIO      tx_pio;            /* Aktive PIO-Instanz fuer TXSTALL-Diagnose */
    uint     sm_dac_out;
    uint     sm_dac_inv;
    bool     tx_inv_enabled;
    uint32_t tx_block_words;    /* Aktive Blockgroesse (7..48 Worte je nach DAC & OSR) */
    uint32_t tx_buf[2][AUDIO_DMA_TX_MAX_WORDS];
    uint32_t tx_inv_buf[2][AUDIO_DMA_TX_MAX_WORDS];
} audio_dma_t;

void     audio_dma_init(audio_dma_t *dma,
                        PIO rx_pio, uint sm_i2s_in,
                        PIO tx_pio, uint sm_dac_out, uint sm_dac_inv,
                        uint32_t initial_tx_words, bool enable_inv);

void     audio_dma_start_tx(audio_dma_t *dma, audio_dma_fill_cb_t fill_cb);
void     audio_dma_stop_tx(audio_dma_t *dma);
void     audio_dma_reconfigure_tx(audio_dma_t *dma, PIO tx_pio,
                                  uint sm_dac_out, uint sm_dac_inv,
                                  uint32_t block_words, bool enable_inv);

uint32_t audio_dma_rx_level_frames(const audio_dma_t *dma);
int32_t  audio_dma_rx_level_error(const audio_dma_t *dma);
void     audio_dma_set_rx_target_frames(audio_dma_t *dma, uint32_t target_frames);
uint32_t audio_dma_get_rx_target_frames(const audio_dma_t *dma);
void     audio_dma_rx_reset_read_ptr(audio_dma_t *dma);
void     audio_dma_rx_read_frame(audio_dma_t *dma, int32_t *out_left, int32_t *out_right);

#endif /* DSPMAX_AUDIO_DMA_H */
