/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include <assert.h>
#include <stdio.h>
#include "rx_ring.h"

int main(void) {
    const uint32_t cap = AUDIO_DMA_RX_RING_FRAMES;
    assert(cap == 4096u && AUDIO_DMA_RX_TARGET_FRAMES == 64u);
    assert(rx_completed_frames(RX_RELOAD_WORDS) == 0u);
    assert(rx_completed_frames(RX_RELOAD_WORDS - 1u) == 0u);
    assert(rx_completed_frames(RX_RELOAD_WORDS - 2u) == 1u);
    assert(rx_completed_frames(1u) == RX_FRAME_MASK);
    assert(rx_completed_frames(0u) == 0u);
    assert(rx_available(0u, RX_FRAME_MASK) == 1u);
    assert(rx_available(2u, UINT32_MAX) == 3u);
    for (unsigned lap = 1; lap <= 16; ++lap) {
        uint32_t pos = rx_completed_frames(RX_RELOAD_WORDS - 2u * (lap * cap + 9u));
        assert(rx_available(pos, 9u) == cap);
        assert(rx_available(pos, 8u) == cap);
    }
    assert(rx_action(false, 63, 64, 4) == RX_WAIT);
    assert(rx_action(false, 64, 64, 4) == RX_LOCK);
    assert(rx_action(false, cap, 64, 4) == RX_OVERRUN);
    assert(rx_action(true, cap - 16u, 64, 4) == RX_READ);
    assert(rx_action(true, cap - 15u, 64, 4) == RX_OVERRUN);
    static int32_t ring[AUDIO_DMA_RX_RING_WORDS];
    for (unsigned i = 0; i < cap; ++i) {
        ring[2*i] = (int32_t)i;
        ring[2*i+1] = -1 - (int32_t)i;
    }
    for (unsigned n = 4; n <= 8; n *= 2) {
        assert(rx_action(true, n - 1u, 64, n) == RX_UNDERRUN);
        assert(rx_action(true, n, 64, n) == RX_READ);
        for (unsigned start = 0; start < cap; ++start) {
            int32_t l[9] = {0}, r[9] = {0};
            rx_copy_frames(ring, start, l, r, n);
            for (unsigned j = 0; j < n; ++j) {
                int32_t idx = (int32_t)((start + j) % cap);
                assert(l[j] == idx && r[j] == -1 - idx);
            }
            assert(l[n] == 0 && r[n] == 0);
        }
    }
    puts("PASS: RX counter, laps, half-frame, refill, 8192 stereo blocks");
    return 0;
}
