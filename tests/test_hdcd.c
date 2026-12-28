/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#include <assert.h>
#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdint.h>
#include <stdlib.h>
#include "hdcd_decoder.h"

/* Erzeugt die echte LFSR-codierte Bitfolge, die beim Descrambler
 * wbits = window ^ (window >> 5) ^ (window >> 23) exakt `target` ergibt. */
static void send_hdcd_bits(hdcd_channel_state_t *st, uint64_t target, unsigned nbits,
                           dspmax_hdcd_mode_t mode, int32_t vol_q31) {
    uint64_t tx_win = st->window;
    for (int b = (int)nbits - 1; b >= 0; --b) {
        uint64_t want = (target >> b) & 1ULL;
        /* Nach shift: wbits_lsb = new_lsb ^ ((tx_win >> 4) & 1) ^ ((tx_win >> 22) & 1) */
        uint64_t fb = ((tx_win >> 4) ^ (tx_win >> 22)) & 1ULL;
        uint64_t new_lsb = want ^ fb;
        tx_win = (tx_win << 1) | new_lsb;
        int32_t sample32 = (int32_t)((new_lsb ? 1u : 0u) << 16);
        (void)hdcd_process_sample_q29(st, sample32, mode, vol_q31);
    }
}

static uint8_t make_packet_a_byte(uint8_t gain3, bool pe, bool tf) {
    uint8_t raw = (uint8_t)((gain3 & 0x07u) | (pe ? 0x08u : 0u) | (tf ? 0x10u : 0u));
    uint32_t p = raw;
    p ^= p >> 4; p ^= p >> 2; p ^= p >> 1;
    if (p & 1u) raw |= 0x80u; /* gerade Paritaet */
    return raw;
}

int main(void) {
    hdcd_tables_init();

    /* 1. Bypass-Test (OFF) */
    {
        hdcd_channel_state_t st;
        hdcd_channel_init(&st);
        const int32_t s = 0x12345678;
        assert(hdcd_process_sample_q29(&st, s, DSPMAX_HDCD_OFF, INT32_MAX) == (s >> 2));
        assert(!hdcd_is_active(&st));
    }

    /* 2. Pakettyp A Erkennung (PE=1, LLE=-3 dB, TF=1) */
    {
        hdcd_channel_state_t st;
        hdcd_channel_init(&st);
        uint8_t byte_a = make_packet_a_byte(3u, true, true);
        uint64_t pkt_a = (0x7E0FA005ULL << 8) | byte_a;
        send_hdcd_bits(&st, pkt_a, 40u, DSPMAX_HDCD_AUTO, INT32_MAX / 4);
        assert(hdcd_is_active(&st));
        assert(hdcd_is_pe_active(&st));
        assert(hdcd_is_tf_active(&st));
        assert(hdcd_get_gain_steps(&st) == 6u); /* 3 dB = 6 x 0.5 dB */
    }

    /* 3. Pakettyp B Erkennung (PE=1, LLE=-7.5 dB, TF=0) + Komplementpruefung */
    {
        hdcd_channel_state_t st;
        hdcd_channel_init(&st);
        uint8_t ctrl = 0x1Fu; /* PE=1 (0x10) | gain=15 (-7.5 dB) */
        uint64_t pkt_b = (0x7E0FA006ULL << 16) | ((uint64_t)ctrl << 8) | ((uint8_t)~ctrl);
        send_hdcd_bits(&st, pkt_b, 48u, DSPMAX_HDCD_AUTO, INT32_MAX / 4);
        assert(hdcd_is_active(&st));
        assert(hdcd_is_pe_active(&st));
        assert(!hdcd_is_tf_active(&st));
        assert(hdcd_get_gain_steps(&st) == 15u);

        /* Korruptes Paket B darf nicht uebernommen werden */
        uint64_t bad_b = (0x7E0FA006ULL << 16) | (0x00u << 8) | 0x00u;
        send_hdcd_bits(&st, bad_b, 48u, DSPMAX_HDCD_AUTO, INT32_MAX / 4);
        assert(hdcd_get_gain_steps(&st) == 15u);
    }

    /* 4. Pegelangepasster AUTO-Modus vs. PMD100-Modus + Peak-Extension (+6 dB) */
    {
        hdcd_channel_state_t st_auto_low, st_auto_full, st_pmd;
        hdcd_channel_init(&st_auto_low);
        hdcd_channel_init(&st_auto_full);
        hdcd_channel_init(&st_pmd);

        /* Paket B: PE=1, LLE=0 dB */
        uint8_t ctrl = 0x10u;
        uint64_t pkt_b = (0x7E0FA006ULL << 16) | ((uint64_t)ctrl << 8) | ((uint8_t)~ctrl);
        const int32_t vol_low  = INT32_MAX / 4; /* -12 dB -> genuegend Headroom */
        const int32_t vol_full = INT32_MAX;     /*   0 dB -> braucht -6 dB Anti-Clip */
        send_hdcd_bits(&st_auto_low,  pkt_b, 48u, DSPMAX_HDCD_AUTO,   vol_low);
        send_hdcd_bits(&st_auto_full, pkt_b, 48u, DSPMAX_HDCD_AUTO,   vol_full);
        send_hdcd_bits(&st_pmd,       pkt_b, 48u, DSPMAX_HDCD_PMD100, vol_low);

        /* Gain-Rampen einschwingen lassen (12000 Samples bei PE=1, LLE=0 dB) */
        for (int i = 0; i < 12000; ++i) {
            (void)hdcd_process_sample_q29(&st_auto_low,  0, DSPMAX_HDCD_AUTO,   vol_low);
            (void)hdcd_process_sample_q29(&st_auto_full, 0, DSPMAX_HDCD_AUTO,   vol_full);
            (void)hdcd_process_sample_q29(&st_pmd,       0, DSPMAX_HDCD_PMD100, vol_low);
        }

        /* Unterhalb der PE-Schwelle (10000 << 22913):
         *   - AUTO @ -12 dB Vol -> 1:1 Pegel (0 dB Sprung!)
         *   - AUTO @   0 dB Vol -> -6 dB (Anti-Clip fuer +6 dB Peaks)
         *   - PMD100 @ -12 dB   -> -6 dB (klassisch) */
        const int32_t low_in = 10000 << 16;
        const int32_t y_low  = hdcd_process_sample_q29(&st_auto_low,  low_in, DSPMAX_HDCD_AUTO,   vol_low);
        const int32_t y_full = hdcd_process_sample_q29(&st_auto_full, low_in, DSPMAX_HDCD_AUTO,   vol_full);
        const int32_t y_pmd  = hdcd_process_sample_q29(&st_pmd,       low_in, DSPMAX_HDCD_PMD100, vol_low);
        assert(y_low  == (10000 << 14));
        assert(abs(y_full - (5000 << 14)) <= 4);
        assert(abs(y_pmd  - (5000 << 14)) <= 4);

        /* Vollpegel-Peak (+32767 -> +6.02 dB = 2.0 FS):
         *   - AUTO @ -12 dB Vol -> ~2.0 * 2^29 = 1073741824 (passt in Q3.29!)
         *   - AUTO @   0 dB Vol -> ~1.0 * 2^29 =  536870912 (kein DAC-Clipping!) */
        const int32_t peak_in = 32767 << 16;
        const int32_t p_low   = hdcd_process_sample_q29(&st_auto_low,  peak_in, DSPMAX_HDCD_AUTO, vol_low);
        const int32_t p_full  = hdcd_process_sample_q29(&st_auto_full, peak_in, DSPMAX_HDCD_AUTO, vol_full);
        assert(p_low  > 1070000000 && p_low  <= 1073741824);
        assert(p_full >  535000000 && p_full <=  536870912);
    }

    /* 5. PE=0 im AUTO-Modus bei 0 dB Volume: absolut kein -6 dB Verlust! */
    {
        hdcd_channel_state_t st;
        hdcd_channel_init(&st);
        uint8_t ctrl = 0x00u; /* PE=0, LLE=0 dB */
        uint64_t pkt_b = (0x7E0FA006ULL << 16) | ((uint64_t)ctrl << 8) | ((uint8_t)~ctrl);
        send_hdcd_bits(&st, pkt_b, 48u, DSPMAX_HDCD_AUTO, INT32_MAX);
        for (int i = 0; i < 4000; ++i) {
            (void)hdcd_process_sample_q29(&st, 0, DSPMAX_HDCD_AUTO, INT32_MAX);
        }
        assert(hdcd_is_active(&st) && !hdcd_is_pe_active(&st));
        assert(hdcd_process_sample_q29(&st, 16000 << 16, DSPMAX_HDCD_AUTO, INT32_MAX) == (16000 << 14));
    }

    /* 6. Fehlalarm-Immunität auf Pseudozufallsrauschen (200.000 Samples) */
    {
        hdcd_channel_state_t st;
        hdcd_channel_init(&st);
        uint32_t rng = 0xDEADBEEFu;
        for (int i = 0; i < 200000; ++i) {
            rng = rng * 1664525u + 1013904223u;
            (void)hdcd_process_sample_q29(&st, (int32_t)rng, DSPMAX_HDCD_AUTO, INT32_MAX);
        }
        assert(!hdcd_is_active(&st));
        assert(st.packet_count == 0u);
    }

    puts("PASS: HDCD Packet A/B, Peak Extension (+6 dB), LLE, Level-Matched AUTO & PMD100");
    return 0;
}
