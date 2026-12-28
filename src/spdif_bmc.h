/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#ifndef DSPMAX_SPDIF_BMC_H
#define DSPMAX_SPDIF_BMC_H

#include <stdint.h>
#include <stdbool.h>
#include <string.h>

/* ============================================================================
 * Portabler IEC-60958 / S/PDIF Bi-Phase-Mark (BMC) Pulsbreiten-Decoder
 *
 * Arbeitet rein auf 8-Bit Pulsbreiten-Ticks (2 clk_sys-Takte/Tick).
 * Erkennt automatisch 44,1..192 kHz, B/M/W-Praeambeln, 24-Bit L/R PCM,
 * gerade Paritaet und Channel-Status Bit 3 (Redbook Pre-Emphasis).
 * ============================================================================ */

#define SPDIF_PCM_RING_FRAMES   128u    /* Zweierpotenz fuer schnellen Ringpuffer */
#define SPDIF_PCM_RING_MASK     (SPDIF_PCM_RING_FRAMES - 1u)

typedef struct {
    uint32_t t_est_q4;          /* Adaptiver 1T-Schaetzwert in Q4 (Ticks * 16) */
    uint8_t  pre_p[4];          /* Letzte 4 Puls-Klassen (1/2/3) fuer B/M/W-Sync */
    uint8_t  pre_w[4];          /* Letzte 4 Roh-Pulsbreiten (Ticks) fuer 8T-Kalibrierung */
    uint8_t  state;             /* 0 = Suche Sync, 1 = Lese 28 Payload-Bits */
    uint8_t  subframe_ch;       /* 0 = Left (B/M), 1 = Right (W) */
    uint8_t  half_one;          /* 1 = erstes 1T eines '1'-Bits gesehen */
    uint8_t  bit_idx;           /* 0..27 */
    uint32_t shift_reg;         /* 28-Bit Subframe-Payload (LSB first) */
    int32_t  pending_left;      /* Gepuffertes Left-Sample bis Right ankommt */
    bool     have_left;
    uint16_t cs_frame_idx;      /* 0..191 Channel-Status Block-Position */
    uint8_t  cs_byte0_acc;      /* Bits 0..7 des laufenden Channel-Status */
    bool     pre_emphasis;      /* Erkanntes Redbook Pre-Emphasis-Flag (CS Bit 3) */
    bool     locked;            /* True sobald gueltige Subframes dekodiert werden */
    uint32_t good_frames;       /* Zaehler gueltiger Stereo-Frames */
    uint32_t parity_errors;     /* Zaehler Paritaetsfehler */
    uint32_t rx_write;
    uint32_t rx_read;
    int32_t  pcm_l[SPDIF_PCM_RING_FRAMES];
    int32_t  pcm_r[SPDIF_PCM_RING_FRAMES];
} spdif_bmc_t;

static inline void spdif_bmc_init(spdif_bmc_t *dec) {
    memset(dec, 0, sizeof(*dec));
    dec->t_est_q4 = 45u * 16u; /* Startwert ~44,1 kHz @ 512 MHz */
}

static inline uint32_t spdif_bmc_parity28(uint32_t v) {
    v ^= v >> 16;
    v ^= v >> 8;
    v ^= v >> 4;
    v ^= v >> 2;
    v ^= v >> 1;
    return v & 1u;
}

static inline uint32_t spdif_bmc_estimate_fs_hz(const spdif_bmc_t *dec, uint32_t sys_hz) {
    if (!dec || !dec->locked || dec->t_est_q4 < 64u) {
        return 0u;
    }
    /* 1 Stereo-Frame = 128T = 256 * T_ticks clk_sys-Zyklen -> fs = (sys_hz / 16) / t_est_q4 */
    return (sys_hz >> 4) / dec->t_est_q4;
}

static inline uint32_t spdif_bmc_available_frames(const spdif_bmc_t *dec) {
    return (dec->rx_write - dec->rx_read);
}

/* Verarbeitet eine einzelne Pulsbreite `w` (1..255 Ticks). */
static inline void spdif_bmc_feed_pulse(spdif_bmc_t *dec, uint8_t w) {
    if (w < 4u || w > 240u) {
        dec->state    = 0u;
        dec->half_one = 0u;
        return;
    }

    /* Selbst-Akquisition: verfolgt das Minimum fuer 1T wenn noch nicht gelockt */
    const uint32_t w_q4 = (uint32_t)w << 4;
    if (!dec->locked) {
        if (w_q4 < dec->t_est_q4) {
            dec->t_est_q4 = (dec->t_est_q4 * 3u + w_q4) >> 2;
        } else if (w_q4 > dec->t_est_q4 * 4u) {
            dec->t_est_q4 = (dec->t_est_q4 * 7u + (w_q4 / 3u)) >> 3;
        }
        if (dec->t_est_q4 < 120u) dec->t_est_q4 = 120u;
    }

    /* Puls-Klassifikation gegen 1.5T, 2.5T, 3.8T */
    uint8_t cls = 0u;
    const uint32_t t = dec->t_est_q4;
    if (w_q4 * 2u < t * 3u) {
        cls = 1u;
    } else if (w_q4 * 2u < t * 5u) {
        cls = 2u;
    } else if (w_q4 * 4u < t * 15u) {
        cls = 3u;
    } else {
        dec->state    = 0u;
        dec->half_one = 0u;
        return;
    }

    /* 4-Puls-Fenster fuer Praeambel-Erkennung (B/M/W) */
    dec->pre_p[0] = dec->pre_p[1]; dec->pre_p[1] = dec->pre_p[2];
    dec->pre_p[2] = dec->pre_p[3]; dec->pre_p[3] = cls;
    dec->pre_w[0] = dec->pre_w[1]; dec->pre_w[1] = dec->pre_w[2];
    dec->pre_w[2] = dec->pre_w[3]; dec->pre_w[3] = w;

    /* Praeambel-Check: 3T kommt in Nutzdaten niemals vor -> eindeutige Synchronisation!
     *   B (Left, Blockstart): 3, 1, 1, 3
     *   M (Left):             3, 3, 1, 1
     *   W (Right):            3, 2, 1, 2 */
    if (dec->pre_p[0] == 3u) {
        int pre_kind = -1;
        if (dec->pre_p[1] == 1u && dec->pre_p[2] == 1u && dec->pre_p[3] == 3u) {
            pre_kind = 0; /* B */
        } else if (dec->pre_p[1] == 3u && dec->pre_p[2] == 1u && dec->pre_p[3] == 1u) {
            pre_kind = 1; /* M */
        } else if (dec->pre_p[1] == 2u && dec->pre_p[2] == 1u && dec->pre_p[3] == 2u) {
            pre_kind = 2; /* W */
        }
        if (pre_kind >= 0) {
            /* Exakte 1T-Nachfuehrung aus den 4 Praeambel-Pulsen (Summe = exakt 8T) */
            const uint32_t sum8 = (uint32_t)dec->pre_w[0] + dec->pre_w[1] +
                                  dec->pre_w[2] + dec->pre_w[3];
            const uint32_t new_t_q4 = sum8 << 1; /* (sum8 / 8) * 16 = sum8 * 2 */
            dec->t_est_q4 = (dec->t_est_q4 * 7u + new_t_q4) >> 3;
            dec->state       = 1u;
            dec->half_one    = 0u;
            dec->bit_idx     = 0u;
            dec->shift_reg   = 0u;
            dec->subframe_ch = (pre_kind == 2) ? 1u : 0u;
            if (pre_kind == 0) {
                dec->cs_frame_idx = 0u;
                dec->cs_byte0_acc = 0u;
            }
            return;
        }
    }

    if (dec->state != 1u) {
        return;
    }

    /* Payload-Dekodierung: 2T -> Bit 0, 1T+1T -> Bit 1 */
    uint32_t bit_val;
    if (cls == 2u) {
        if (dec->half_one) {
            dec->state    = 0u;
            dec->half_one = 0u;
            return;
        }
        bit_val = 0u;
    } else if (cls == 1u) {
        if (!dec->half_one) {
            dec->half_one = 1u;
            return;
        }
        dec->half_one = 0u;
        bit_val = 1u;
    } else {
        /* Unerwartetes 3T mitten im Payload -> Sync verloren */
        dec->state    = 0u;
        dec->half_one = 0u;
        return;
    }

    dec->shift_reg |= (bit_val << dec->bit_idx);
    dec->bit_idx++;

    if (dec->bit_idx == 28u) {
        dec->state = 0u;
        if (spdif_bmc_parity28(dec->shift_reg) != 0u) {
            dec->parity_errors++;
            return;
        }
        /* 24-Bit Audio (Bits 0..23) -> 32-Bit linksbuendig */
        const int32_t pcm32 = (int32_t)((dec->shift_reg & 0x00FFFFFFu) << 8);
        const uint8_t c_bit = (uint8_t)((dec->shift_reg >> 26) & 1u);

        if (dec->subframe_ch == 0u) {
            dec->pending_left = pcm32;
            dec->have_left    = true;
            if (dec->cs_frame_idx < 8u) {
                if (c_bit) {
                    dec->cs_byte0_acc |= (uint8_t)(1u << dec->cs_frame_idx);
                }
                if (dec->cs_frame_idx == 7u) {
                    /* IEC-60958 Consumer Channel Status Byte 0:
                     * Bit 0 = 0 (Consumer), Bits 3..5 == 001 (50/15 us Pre-Emphasis) */
                    const bool consumer = ((dec->cs_byte0_acc & 0x01u) == 0u);
                    const uint8_t emph  = (uint8_t)((dec->cs_byte0_acc >> 3) & 0x07u);
                    dec->pre_emphasis   = consumer && (emph == 1u);
                }
            }
            if (dec->cs_frame_idx < 192u) {
                dec->cs_frame_idx++;
            }
        } else if (dec->have_left) {
            dec->have_left = false;
            dec->locked    = true;
            dec->good_frames++;
            if ((dec->rx_write - dec->rx_read) < SPDIF_PCM_RING_FRAMES) {
                const uint32_t idx = dec->rx_write & SPDIF_PCM_RING_MASK;
                dec->pcm_l[idx] = dec->pending_left;
                dec->pcm_r[idx] = pcm32;
                dec->rx_write++;
            }
        }
    }
}

#endif /* DSPMAX_SPDIF_BMC_H */
