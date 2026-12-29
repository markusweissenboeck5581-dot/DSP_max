/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#pragma once
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "lab_pattern.h"

// SWD-only commissioning fixture. Never arm with a source on GP10..12.
// One free PIO0 SM drives the original RX pads. No bypass of RX PIO or DMA.
enum { LAB_SM=2 };
static int lab_dma=-1, lab_offset;
static uint16_t lab_op;
static const pio_program_t lab_prog={.instructions=&lab_op,.length=1,.origin=-1};
_Alignas(256) static uint32_t lab_words[64];

static void lab_source_stop(void) {
    if (lab_dma<0) return;
    pio_sm_set_enabled(pio0,LAB_SM,false);
    pio_sm_set_consecutive_pindirs(pio0,LAB_SM,DSPMAX_I2S_IN_DATA_PIN,3,false);
    dma_channel_cleanup(lab_dma);
    dma_channel_unclaim(lab_dma);
    pio_sm_clear_fifos(pio0,LAB_SM);
    pio_remove_program(pio0,&lab_prog,lab_offset);
    pio_sm_unclaim(pio0,LAB_SM);
    lab_dma=-1;
}

static bool lab_source_start(void) {
    if (pio_sm_is_claimed(pio0,LAB_SM)) return false;
    lab_op=pio_encode_out(pio_pins,3);
    lab_offset=pio_add_program(pio0,&lab_prog);
    if (lab_offset<0) return false;
    lab_dma=dma_claim_unused_channel(false);
    if (lab_dma<0) {
        pio_remove_program(pio0,&lab_prog,lab_offset);
        return false;
    }
    pio_sm_claim(pio0,LAB_SM);
    pio_sm_config c=pio_get_default_sm_config();
    sm_config_set_wrap(&c,lab_offset,lab_offset);
    sm_config_set_out_pins(&c,DSPMAX_I2S_IN_DATA_PIN,3);
    sm_config_set_out_shift(&c,true,true,30);
    sm_config_set_fifo_join(&c,PIO_FIFO_JOIN_TX);
    sm_config_set_clkdiv_int_frac(&c,20,213); // 512 MHz / 20.83203125 / 128
    if (pio_sm_init(pio0,LAB_SM,lab_offset,&c)!=PICO_OK) {
        lab_source_stop();
        return false;
    }
    lab_encode(lab_words);
    dma_channel_config d=dma_channel_get_default_config(lab_dma);
    channel_config_set_ring(&d,false,8);
    channel_config_set_read_increment(&d,true);
    channel_config_set_write_increment(&d,false);
    channel_config_set_high_priority(&d,true);
    channel_config_set_dreq(&d,pio_get_dreq(pio0,LAB_SM,true));
    dma_channel_configure(lab_dma,&d,&pio0->txf[LAB_SM],lab_words,
                          dma_encode_transfer_count_with_self_trigger(1u<<27),true);
    pio_sm_set_consecutive_pindirs(pio0,LAB_SM,DSPMAX_I2S_IN_DATA_PIN,3,true);
    pio_sm_set_enabled(pio0,LAB_SM,true);
    return true;
}
