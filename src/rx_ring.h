/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_RX_RING_H
#define DSPMAX_RX_RING_H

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

/* RP2350 TRIGGER_SELF counts completed 32-bit writes. Reload after
 * 16384 physical laps, so a full ring remains distinguishable from empty.
 * Only complete stereo frames are published. At 192 kHz the counter spans
 * over 349 seconds, far longer than the running watchdog interval. */
#define RX_RELOAD_WORDS (1u << 27)
#define RX_FRAME_MASK   ((RX_RELOAD_WORDS / 2u) - 1u)
#define RX_GUARD_FRAMES 16u

static inline uint32_t rx_completed_frames(uint32_t remaining) {
    return ((RX_RELOAD_WORDS - remaining) >> 1) & RX_FRAME_MASK;
}

static inline uint32_t rx_available(uint32_t written, uint32_t consumed) {
    const uint32_t level = (written - consumed) & RX_FRAME_MASK;
    return level > AUDIO_DMA_RX_RING_FRAMES ? AUDIO_DMA_RX_RING_FRAMES : level;
}

typedef enum { RX_WAIT, RX_LOCK, RX_READ, RX_UNDERRUN, RX_OVERRUN } rx_action_t;

static inline rx_action_t rx_action(bool locked, uint32_t level,
                                    uint32_t target, uint32_t frames) {
    if (level > AUDIO_DMA_RX_RING_FRAMES - RX_GUARD_FRAMES) return RX_OVERRUN;
    if (!locked) return level >= target ? RX_LOCK : RX_WAIT;
    return level < frames ? RX_UNDERRUN : RX_READ;
}

static inline void rx_copy_frames(const int32_t *ring, uint32_t start,
                                  int32_t *left, int32_t *right, uint32_t count) {
    for (uint32_t i = 0; i < count; ++i) {
        const uint32_t index = ((start + i) & (AUDIO_DMA_RX_RING_FRAMES - 1u)) * 2u;
        left[i] = ring[index];
        right[i] = ring[index + 1u];
    }
}
#endif
