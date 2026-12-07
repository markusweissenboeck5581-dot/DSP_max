#ifndef DSPMAX_AUDIO_DMA_H
#define DSPMAX_AUDIO_DMA_H

#include <stdint.h>
#include <stdbool.h>
#include "hardware/pio.h"
#include "dspmax_config.h"

/* Low-Latency De-Jittering RX-Ringpuffer fuer < 4 ms Gesamtlatenz:
 *   256 Worte = 128 Stereo-Frames = 1024 Byte (2^10, Hardware-Ring-Alignment)
 *   Soll-Fuellstand = 64 Frames (1,45 ms @ 44,1 kHz | 0,67 ms @ 96 kHz | 0,33 ms @ 192 kHz)
 *   -> Gesamtlatenz inkl. 255-Tap-FIR & TX-Ping-Pong: max. 3,25 ms @ 44,1 kHz (< 4 ms!) */
#define AUDIO_DMA_RX_RING_BITS      10u
#define AUDIO_DMA_RX_RING_BYTES     (1u << AUDIO_DMA_RX_RING_BITS)
#define AUDIO_DMA_RX_RING_WORDS     (AUDIO_DMA_RX_RING_BYTES / sizeof(int32_t))
#define AUDIO_DMA_RX_RING_FRAMES    (AUDIO_DMA_RX_RING_WORDS / 2u)
#define AUDIO_DMA_RX_TARGET_FRAMES  (AUDIO_DMA_RX_RING_FRAMES / 2u)

/* TX-Block: maximal 48 Worte (32 OSR-Samples x 48 Bit / 32 bei 8x BurrBrown_24).
 * Bei 4x OSR (16 OSR-Samples): 24/20/18/16/14 Worte; bei 1x OSR (8 Samples): 12/10/9/8/7 Worte. */
#define AUDIO_DMA_TX_MAX_WORDS      ((DSPMAX_MAX_OSR_SAMPLES * 48u) / 32u)

/* Callback im DMA-Interrupt: fuellt `block_words` Worte im freien TX-Puffer */
typedef void (*audio_dma_fill_cb_t)(uint32_t *block, uint32_t block_words);

typedef struct {
    int      rx_chan;           /* Endlos-Kanal PIO0-RX -> Ringpuffer */
    uint32_t rx_read_frame;     /* Software-Lesezeiger (Frames) */
    int      tx_chan[2];        /* Verkettete Ping-Pong-Kanaele fuer PIO1 SM0 (DATA+) */
    int      tx_inv_chan[2];    /* Optionale Ping-Pong-Kanaele fuer PIO1 SM1 (!DATA) */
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
void     audio_dma_rx_reset_read_ptr(audio_dma_t *dma);
void     audio_dma_rx_read_frame(audio_dma_t *dma, int32_t *out_left, int32_t *out_right);

#endif /* DSPMAX_AUDIO_DMA_H */
