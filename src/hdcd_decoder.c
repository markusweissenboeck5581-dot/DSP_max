/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax - Echtzeit HDCD-Decoder (SRAM-resident, Q3.29 / Q2.30 Festkomma)
 * ============================================================================ */

#include "hdcd_decoder.h"
#include <string.h>
#include <math.h>
#include "pico.h"

#define HDCD_Q30_ONE        1073741824      /* 1.0 in Q2.30 (2^30) */
#define HDCD_Q30_HALF       536870912       /* 0.5 in Q2.30 (-6.02 dB) */
#define HDCD_PE_LUT_SIZE    257u            /* 256 Segmente fuer [0x5981 .. 0x8000] */
#define HDCD_PE_SPAN        (32768u - HDCD_PEAK_EXT_LEVEL) /* 9855 = 0x267F */

/* Glaettungs-Schrittweite pro Sample (~5,8 ms Zeitkonstante @ 44,1 kHz: 1 / 256) */
#define HDCD_RAMP_SHIFT     8u

/* Q2.30 Peak-Extension-Tabelle (257 Eintraege = 1 KiB SRAM):
 *   u = (|s16| - 0x5981) / (0x8000 - 0x5981) in [0, 1]
 *   y(0) = 0x5981 / 0x8000 (0.69925 FS), y'(0) = 1.0 (C1-stetig), y(1) = 2.0 (+6.02 dB) */
_Alignas(8) static int32_t g_hdcd_pe_q29[HDCD_PE_LUT_SIZE];

/* Q2.30 Low-Level-Gain-Tabelle (0,0 .. -7,5 dB in 0,5-dB-Schritten) */
_Alignas(8) static int32_t g_hdcd_lle_q30[16];

static bool g_hdcd_tables_ready = false;

void hdcd_tables_init(void) {
    if (g_hdcd_tables_ready) {
        return;
    }

    /* 1. Low-Level Gain Extension (LLE): 10^(-0.5 * step / 20) in Q2.30 */
    for (uint32_t i = 0u; i < 16u; ++i) {
        const double db = -0.5 * (double)i;
        const double lin = pow(10.0, db / 20.0);
        g_hdcd_lle_q30[i] = (int32_t)llround(lin * (double)HDCD_Q30_ONE);
    }

    /* 2. Peak Extension (PE): C1-stetige kubische Expansionskurve [0x5981 .. 0x8000] -> [0.69925 .. 2.0] FS
     *    y(u) = t + (1 - t) * u + 0.35 * u^2 + 0.65 * u^3   (Q3.29: 1.0 FS = 2^29) */
    const double t = (double)HDCD_PEAK_EXT_LEVEL / 32768.0;
    const double s = 1.0 - t;
    for (uint32_t i = 0u; i < HDCD_PE_LUT_SIZE; ++i) {
        const double u = (double)i / (double)(HDCD_PE_LUT_SIZE - 1u);
        const double y = t + s * u + 0.35 * u * u + 0.65 * u * u * u;
        int64_t q = llround(y * 536870912.0); /* 2^29 */
        if (q > 1073741823LL) q = 1073741823LL; /* <(1<<30) -> kein int32-Ueberlauf in hb_interp2 */
        g_hdcd_pe_q29[i] = (int32_t)q;
    }
    g_hdcd_tables_ready = true;
}

void __not_in_flash_func(hdcd_channel_init)(hdcd_channel_state_t *st) {
    if (!st) {
        return;
    }
    memset(st, 0, sizeof(*st));
    st->lle_gain_q30      = HDCD_Q30_ONE;
    st->headroom_gain_q30 = HDCD_Q30_ONE;
}

static inline uint32_t __not_in_flash_func(hdcd_parity8)(uint32_t x) {
    x ^= x >> 4;
    x ^= x >> 2;
    x ^= x >> 1;
    return x & 1u;
}

static inline int32_t __not_in_flash_func(hdcd_mul_q29_q30)(int32_t x_q29, int32_t g_q30) {
    int64_t p = (int64_t)x_q29 * (int64_t)g_q30;
    int64_t r = (p + (INT64_C(1) << 29)) >> 30;
    if (r >  2147483647LL) r =  2147483647LL;
    if (r < -2147483647LL) r = -2147483647LL;
    return (int32_t)r;
}

static inline int32_t __not_in_flash_func(hdcd_expand_peak_q29)(uint32_t mag16) {
    if (mag16 <= HDCD_PEAK_EXT_LEVEL) {
        return (int32_t)(mag16 << 14);
    }
    uint32_t off = mag16 - HDCD_PEAK_EXT_LEVEL;
    if (off >= HDCD_PE_SPAN) {
        return g_hdcd_pe_q29[HDCD_PE_LUT_SIZE - 1u];
    }
    /* Fixpunkt-Index: pos_q16 = off * 256 / HDCD_PE_SPAN */
    const uint32_t scaled = (uint32_t)(((uint64_t)off * ((HDCD_PE_LUT_SIZE - 1u) << 16)) / HDCD_PE_SPAN);
    const uint32_t idx    = scaled >> 16;
    const uint32_t frac   = scaled & 0xFFFFu;
    const int32_t  y0     = g_hdcd_pe_q29[idx];
    const int32_t  y1     = g_hdcd_pe_q29[idx + 1u];
    return y0 + (int32_t)(((int64_t)(y1 - y0) * (int64_t)frac) >> 16);
}

int32_t __not_in_flash_func(hdcd_process_sample_q29)(hdcd_channel_state_t *st,
                                                     int32_t in_sample_32,
                                                     dspmax_hdcd_mode_t mode,
                                                     int32_t target_vol_q31) {
    const int32_t passthrough_q29 = in_sample_32 >> 2;
    if (!st || mode == DSPMAX_HDCD_OFF) {
        return passthrough_q29;
    }

    /* 1. 16-Bit-LSB extrahieren & in 64-Bit-Fenster schieben */
    const int32_t  s16 = in_sample_32 >> 16;
    const uint64_t lsb = (uint64_t)((uint32_t)s16 & 1u);
    st->window = (st->window << 1) | lsb;

    /* 2. Pacific Microsonics LFSR-Descrambler: window ^ (window >> 5) ^ (window >> 23) */
    const uint64_t wbits = st->window ^ (st->window >> 5) ^ (st->window >> 23);

    bool packet_ok = false;
    uint8_t new_ctrl = st->control;

    /* Pakettyp A: 32-Bit-Sync 0x7e0fa005 + 8-Bit-Code (gerade Paritaet, Bit 6 = 0) */
    if (((wbits >> 8) & 0xFFFFFFFFULL) == 0x7E0FA005ULL) {
        const uint32_t raw = (uint32_t)(wbits & 0xFFu);
        if (hdcd_parity8(raw) == 0u && ((raw & 0x40u) == 0u)) {
            const uint8_t gain4 = (uint8_t)((raw & 0x07u) << 1); /* 1-dB-Schritte -> 3.1-Format */
            const uint8_t pe    = (raw & 0x08u) ? 0x10u : 0u;
            const uint8_t tf    = (raw & 0x10u) ? 0x20u : 0u;
            new_ctrl  = (uint8_t)(gain4 | pe | tf);
            packet_ok = true;
        }
    }
    /* Pakettyp B: 32-Bit-Sync 0x7e0fa006 + 8-Bit-Code + 8-Bit-Komplement */
    else if (((wbits >> 16) & 0xFFFFFFFFULL) == 0x7E0FA006ULL) {
        const uint32_t code = (uint32_t)((wbits >> 8) & 0xFFu);
        const uint32_t inv  = (uint32_t)(wbits & 0xFFu);
        if ((((code ^ (~inv)) & 0xFFu) == 0u) && ((code & 0xC0u) == 0u)) {
            new_ctrl  = (uint8_t)code;
            packet_ok = true;
        }
    }

    if (packet_ok) {
        st->control = new_ctrl;
        st->sustain = HDCD_SUSTAIN_SAMPLES;
        st->packet_count++;
    } else if (st->sustain > 0u) {
        st->sustain--;
        if (st->sustain == 0u) {
            st->control = 0u;
        }
    }

    /* 3. Ziel-Gains bestimmen (LLE + pegelangepasster Headroom) */
    const bool active = (st->sustain > 0u);
    const bool pe_on  = active && ((st->control & 0x10u) != 0u);
    const int32_t target_lle_q30 = active ? g_hdcd_lle_q30[st->control & 0x0Fu] : HDCD_Q30_ONE;

    int32_t target_hr_q30 = HDCD_Q30_ONE;
    if (active) {
        if (mode == DSPMAX_HDCD_PMD100) {
            /* Klassischer PMD100: feste -6,02 dB Absenkung bei aktivem HDCD */
            target_hr_q30 = HDCD_Q30_HALF;
        } else if (pe_on) {
            /* Pegelangepasst (AUTO):
             *   - Bei Vol <= -6 dB (<= 0.5 FS) ist bereits >= 6 dB digitaler Headroom
             *     vorhanden -> 0,0 dB Pegelsprung!
             *   - Bei Vol > -6 dB wird exakt so weit abgesenkt, dass PE-Peaks (+6 dB)
             *     am DAC nie clippen (effektiver Peak-Gain <= 0 dBFS). */
            const int32_t half_vol = 1073741824; /* 0.5 * 2^31 */
            if (target_vol_q31 > half_vol) {
                target_hr_q30 = (int32_t)(((int64_t)half_vol * (int64_t)HDCD_Q30_ONE) /
                                          (int64_t)target_vol_q31);
                if (target_hr_q30 < HDCD_Q30_HALF) target_hr_q30 = HDCD_Q30_HALF;
                if (target_hr_q30 > HDCD_Q30_ONE)  target_hr_q30 = HDCD_Q30_ONE;
            }
        }
    }

    /* Sanfte, klickfreie Gain-Rampe (~20 ms Zeitkonstante) */
    st->lle_gain_q30      += (target_lle_q30 - st->lle_gain_q30) >> HDCD_RAMP_SHIFT;
    st->headroom_gain_q30 += (target_hr_q30  - st->headroom_gain_q30) >> HDCD_RAMP_SHIFT;
    if (st->lle_gain_q30 != target_lle_q30 &&
        ((target_lle_q30 - st->lle_gain_q30) > -1024 && (target_lle_q30 - st->lle_gain_q30) < 1024)) {
        st->lle_gain_q30 = target_lle_q30;
    }
    if (st->headroom_gain_q30 != target_hr_q30 &&
        ((target_hr_q30 - st->headroom_gain_q30) > -1024 && (target_hr_q30 - st->headroom_gain_q30) < 1024)) {
        st->headroom_gain_q30 = target_hr_q30;
    }

    /* Schnellpfad wenn inaktiv und Gains vollstaendig auf 1.0 zurueckgekehrt */
    if (!active && st->lle_gain_q30 == HDCD_Q30_ONE && st->headroom_gain_q30 == HDCD_Q30_ONE) {
        return passthrough_q29;
    }

    /* 4. Peak Extension (PE) + LLE + pegelangepasster Headroom in Q3.29 */
    int32_t y_q29;
    if (pe_on) {
        const bool neg = (s16 < 0);
        const uint32_t mag = neg ? (uint32_t)(-s16) : (uint32_t)s16;
        const int32_t exp_q29 = hdcd_expand_peak_q29(mag);
        y_q29 = neg ? -exp_q29 : exp_q29;
    } else {
        y_q29 = passthrough_q29;
    }

    if (st->lle_gain_q30 != HDCD_Q30_ONE) {
        y_q29 = hdcd_mul_q29_q30(y_q29, st->lle_gain_q30);
    }
    if (st->headroom_gain_q30 != HDCD_Q30_ONE) {
        y_q29 = hdcd_mul_q29_q30(y_q29, st->headroom_gain_q30);
    }
    if (y_q29 >  1073741823) y_q29 =  1073741823;
    if (y_q29 < -1073741823) y_q29 = -1073741823;
    return y_q29;
}
