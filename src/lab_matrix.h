/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

#pragma once
#include "lab_source.h"
#include "audio_plan.h"

extern lab_check_t lab_check;
volatile uint32_t lab_drive_key;
enum { MATRIX_ROWS=42 };
volatile uint32_t lab_rows[MATRIX_ROWS][32];
static unsigned row, matrix_phase;
static uint32_t matrix_start;
static dspmax_runtime_config_t matrix_saved;
static audio_engine_status_t matrix_before;
static siggen_config_t matrix_gen;

// Row 0 NOS, rows 1..36 are 2x/4x x 3 FIR x NS0..5.
// Row 37 sustains 192k/4x NS5. Rows 38..41 exercise 48k/16x NS5.
static void matrix_finish(unsigned result) {
    audio_engine_set_mute(true);
    lab_check.enabled=0;
    lab_source_stop();
    audio_engine_set_siggen_wave(SIGGEN_WAVE_OFF);
    audio_engine_set_sample_rate(matrix_saved.sample_rate_hz);
    audio_engine_set_osr(matrix_saved.osr_factor);
    audio_engine_set_filter(matrix_saved.filter_mode);
    audio_engine_set_profile(matrix_saved.latency_profile);
    audio_engine_set_shaper_order(matrix_saved.shaper_order);
    audio_engine_set_auto_fs(matrix_saved.auto_fs);
    audio_engine_set_dc_blocker(matrix_saved.dc_blocker);
    audio_engine_set_crossfeed(matrix_saved.crossfeed);
    audio_engine_set_deemph_mode(matrix_saved.deemph_mode);
    audio_engine_set_siggen_wave(matrix_gen.wave);
    audio_engine_set_input(matrix_saved.input_source);
    // set_input(SIGGEN) starts a sine when the saved source was idle.
    // Restore the exact idle generator state without opening the relay.
    if (matrix_gen.wave==SIGGEN_WAVE_OFF && matrix_saved.input_source==DSPMAX_INPUT_SIGGEN)
        audio_engine_idle_generator();
    gpio_set_outover(DSPMAX_MUTE_RELAY_PIN,GPIO_OVERRIDE_NORMAL);
    audio_engine_set_mute(false);
    matrix_phase=0;
    lab_result[0]=result;
}

static void matrix_setup(void) {
    static const uint8_t filters[]={DSPMAX_FILTER_SHARP,DSPMAX_FILTER_MIN_SHARP,DSPMAX_FILTER_LEGACY};
    audio_engine_set_mute(true);
    if (row==38) {
        lab_check.enabled=0;
        audio_engine_set_input(DSPMAX_INPUT_SIGGEN);
        lab_source_stop();
        audio_engine_set_sample_rate(48000u);
        audio_engine_set_siggen_wave(SIGGEN_WAVE_SWEEP);
    }
    unsigned index=row ? row-1 : 0;
    unsigned osr=row>=38 ? 16 : !row ? 1 : row<=18 ? 2 : 4;
    unsigned profile=row>=38 ? row-37 : LAT_REFERENCE;
    unsigned mode=row>=37 ? DSPMAX_FILTER_SHARP : filters[index/6%3];
    unsigned ns=row>=37 ? 5 : index%6;
    dspmax_runtime_config_t c;
    audio_engine_get_config(&c);
    if (c.osr_factor!=osr && !audio_engine_set_osr(osr)) { matrix_finish(6); return; }
    audio_engine_set_filter(mode);
    audio_engine_set_profile(profile);
    audio_engine_set_shaper_order(ns);
    // Only drive the pads after the RX clock, DMA and buffer target agree.
    if (!row && !lab_source_start()) { matrix_finish(5); return; }
    audio_engine_set_mute(false);
    matrix_start=time_us_32();
    matrix_phase=1;
    lab_result[0]=1;
}

static void matrix_poll(void) {
    if (!matrix_phase) {
        lab_request=0;
        bool armed=lab_drive_key==0x49325331u;
        lab_drive_key=0;
        audio_engine_get_config(&matrix_saved);
        audio_engine_get_status(&matrix_before);
        audio_engine_get_siggen_config(&matrix_gen);
        if (!armed || clock_get_hz(clk_sys)!=512000000u || matrix_before.muted ||
            matrix_before.rx_locked || matrix_saved.input_source==DSPMAX_INPUT_SPDIF ||
            audio_engine_max_osr_for(matrix_saved.dac_mode,192000u)!=4) {
            lab_result[0]=4;
            return;
        }
        gpio_set_outover(DSPMAX_MUTE_RELAY_PIN,GPIO_OVERRIDE_LOW);
        audio_engine_set_mute(true);
        sleep_ms(20);
        if (gpio_get(DSPMAX_MUTE_RELAY_PIN)) { matrix_finish(5); return; }
        audio_engine_set_auto_fs(false);
        audio_engine_set_profile(LAT_REFERENCE);
        audio_engine_set_osr(1);
        audio_engine_set_sample_rate(192000);
        audio_engine_set_input(DSPMAX_INPUT_I2S_SLAVE);
        audio_engine_set_dc_blocker(true);
        audio_engine_set_crossfeed(true);
        audio_engine_set_deemph_mode(DSPMAX_DEEMPH_ON);
        row=0;
        matrix_setup();
        return;
    }
    if (row<38) (void)audio_engine_poll_control();
    uint32_t elapsed=time_us_32()-matrix_start;
    const uint32_t flags=(1u<<(PIO_FDEBUG_TXSTALL_LSB+LAB_SM)) | (1u<<PIO_FDEBUG_RXSTALL_LSB);
    if (matrix_phase==1) {
        if (elapsed<500000u) return;
        audio_engine_get_status(&matrix_before);
        perf_diag_reset();
        pio0->fdebug=flags;
        uint32_t irq=save_and_disable_interrupts();
        lab_check=(lab_check_t){.next=5,.enabled=row<38};
        restore_interrupts(irq);
        matrix_start=time_us_32();
        matrix_phase=2;
        lab_result[0]=2;
        return;
    }
    if (elapsed < (row==41 ? 60000000u : row==37 ? 30000000u : 2000000u)) return;
    lab_check.enabled=0;
    perf_diag_get_snapshot(&lab_perf);
    audio_engine_status_t s;
    dspmax_runtime_config_t c;
    audio_engine_get_status(&s);
    audio_engine_get_config(&c);
    const perf_stat_t *fill=&lab_perf.c0_metrics[PERF_M_BLOCK_FILL];
    const perf_stat_t *dma=&lab_perf.c0_metrics[PERF_M_IRQ_TOTAL];
    const perf_hw_errors_t *hw=&lab_perf.hw_err;
    uint32_t data[32]={elapsed,c.sample_rate_hz,c.osr_factor,c.shaper_order,c.filter_mode,c.latency_profile,
        s.rx_locked,s.detected_fs_hz,lab_check.frames,lab_check.errors,pio0->fdebug&flags,
        s.dma_rx_underruns-matrix_before.dma_rx_underruns,s.dma_rx_overruns-matrix_before.dma_rx_overruns,
        s.core1_timeouts-matrix_before.core1_timeouts,s.late_refills-matrix_before.late_refills,
        s.tx_misses-matrix_before.tx_misses,hw->pio_txstall_run,
        hw->dma_read_err_run+hw->dma_write_err_run+hw->bal_dma_sync_err+lab_perf.deadline.dma_conflict_total,
        lab_perf.deadline.budget_warn_75,lab_perf.deadline.budget_over_100,lab_perf.budget_cycles,
        fill->count,fill->count ? fill->sum_cycles/fill->count : 0,fill->max_cycles,
        dma->count ? dma->sum_cycles/dma->count : 0,dma->max_cycles,s.tx_slots,s.tx_low,s.rx_target,
        s.dma_rx_level,(uint32_t)(1000*s.latency_ms),gpio_get(DSPMAX_MUTE_RELAY_PIN)};
    for (unsigned j=0;j<32;j++) lab_rows[row][j]=data[j];
    if (++row==MATRIX_ROWS) matrix_finish(3);
    else matrix_setup();
}
