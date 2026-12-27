/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* SWD-only RP2350 qualification. No flash writes, no persistent clock changes. */
#include "pico/stdlib.h"
#include "pico/multicore.h"
#include "hardware/adc.h"
#include "hardware/clocks.h"
#include "hardware/vreg.h"
#include "hardware/watchdog.h"
#include "hardware/structs/qmi.h"
#include "hardware/pll.h"
#include "dspmax_config.h"

enum { WORDS = 32768, STAGES = 8 };
static volatile uint32_t ram[2][WORDS];
static const struct { unsigned mhz; enum vreg_voltage vsel; } plan[STAGES] = {
    {150, VREG_VOLTAGE_1_10}, {381, VREG_VOLTAGE_1_25},
    {408, VREG_VOLTAGE_1_30}, {432, VREG_VOLTAGE_1_35},
    {456, VREG_VOLTAGE_1_40}, {480, VREG_VOLTAGE_1_50}, {504, VREG_VOLTAGE_1_50},
    {512, VREG_VOLTAGE_1_50}
};

typedef struct {
    uint32_t mhz, vsel, measured_khz, pll_cs, pll_fb, qmi;
    int32_t peak_deci_c;
    uint32_t passes, errors0, errors1, elapsed_us, complete;
} stage_t;
volatile struct {
    uint32_t magic, stage, status, restored_khz, restored_vsel, control;
    stage_t row[STAGES];
    struct { uint32_t address, expected, first, second; } fault[2];
#ifdef DSPMAX_OC_STRESS
    int32_t temperature_deci_c[61];
#endif
} oc_log;

static unsigned check(unsigned core, volatile uint32_t *p, uint32_t expected) {
    uint32_t value = *p;
    if (value == expected) return 0;
    if (!oc_log.fault[core].address) {
        uint32_t second = *p;
        oc_log.fault[core].address = (uintptr_t)p;
        oc_log.fault[core].expected = expected;
        oc_log.fault[core].first = value;
        oc_log.fault[core].second = second;
    }
    return 1;
}

static unsigned exercise(unsigned core, uint32_t seed) {
    volatile uint32_t *p = ram[core];
    unsigned errors = 0;
    for (unsigned i = 0; i < WORDS; ++i)
        p[i] = (i * 0x9e3779b9u) ^ seed;
    __dmb();
    for (unsigned i = WORDS; i-- > 0;) {
        uint32_t expected = (i * 0x9e3779b9u) ^ seed;
        errors += check(core, &p[i], expected);
        p[i] = ~expected;
    }
    __dmb();
    for (unsigned i = 0; i < WORDS; ++i)
        errors += check(core, &p[i], ~((i * 0x9e3779b9u) ^ seed));
    return errors;
}

static void worker(void) {
    for (;;) {
        uint32_t seed = multicore_fifo_pop_blocking();
        multicore_fifo_push_blocking(exercise(1, ~seed));
    }
}

static int temperature(void) {
    uint32_t sum = 0;
    for (unsigned i = 0; i < 32; ++i) sum += adc_read();
    float volts = sum * (3.3f / (4096 * 32));
    return (int)(270.0f - (volts - 0.706f) * (10.0f / 0.001721f));
}

static uint32_t measured(void) {
    return frequency_count_khz(CLOCKS_FC0_SRC_VALUE_CLK_SYS);
}

int main(void) {
    gpio_init(DSPMAX_MUTE_RELAY_PIN);
    gpio_put(DSPMAX_MUTE_RELAY_PIN, false);
    gpio_set_dir(DSPMAX_MUTE_RELAY_PIN, GPIO_OUT);
    gpio_init(PICO_DEFAULT_LED_PIN);
    gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
    oc_log.magic = 0x44535035;
    oc_log.status = 1;
    const enum vreg_voltage initial = vreg_get_voltage();
    adc_init();
    adc_set_temp_sensor_enabled(true);
    adc_select_input(ADC_TEMPERATURE_CHANNEL_NUM);
    sleep_ms(10);
    watchdog_enable(1500, false);
    multicore_launch_core1(worker);
    /* SRAM execution only. Keep QMI below 76.2 MHz even at 512 MHz. */
    hw_write_masked(&qmi_hw->m[0].timing, 7u << QMI_M0_TIMING_CLKDIV_LSB,
                    QMI_M0_TIMING_CLKDIV_BITS);
    __dsb();
    (void)*(const volatile uint32_t *)XIP_NOCACHE_NOALLOC_BASE;
    __dsb();
    for (unsigned i = 0; i < STAGES; ++i) {
#ifdef DSPMAX_OC_STRESS
        /* Warm up briefly at stock and 381 MHz before the 60 s load. */
        if (i > 1 && i != STAGES - 1) continue;
        const uint32_t duration = i == STAGES - 1 ? 60000000u : 1000000u;
#else
        const uint32_t duration = 3000000u;
#endif
        volatile stage_t *r = &oc_log.row[i];
        oc_log.stage = i + 1;
        r->mhz = plan[i].mhz;
        r->peak_deci_c = temperature();
        if (r->peak_deci_c >= 700 || r->peak_deci_c < -100) { oc_log.status = 2; break; }
        if (plan[i].vsel > VREG_VOLTAGE_MAX) vreg_disable_voltage_limit();
        vreg_set_voltage(plan[i].vsel);
        sleep_ms(10);
        r->vsel = vreg_get_voltage();
        if (r->vsel != plan[i].vsel) { oc_log.status = 3; break; }
        if (r->mhz == 150) set_sys_clock_pll(1500000000u, 5, 2);
        else if (r->mhz == 381) set_sys_clock_pll(1524000000u, 4, 1);
        else set_sys_clock_pll(plan[i].mhz * 3000000u, 3, 1);
        r->pll_cs = pll_sys->cs;
        r->pll_fb = pll_sys->fbdiv_int;
        r->qmi = qmi_hw->m[0].timing;
        r->measured_khz = measured();
        if (r->measured_khz + 100 < r->mhz * 1000 ||
            r->measured_khz > r->mhz * 1000 + 100) { oc_log.status = 4; break; }
        uint32_t start = time_us_32();
#ifdef DSPMAX_OC_STRESS
        unsigned sample = 0;
        if (i == STAGES - 1) oc_log.temperature_deci_c[sample++] = temperature();
#endif
        do {
            uint32_t seed = 0xa5a5a5a5u + r->passes * 0x1234567u;
            multicore_fifo_push_blocking(seed);
            r->errors0 += exercise(0, seed);
            r->errors1 += multicore_fifo_pop_blocking();
            r->passes++;
            if (r->errors0 || r->errors1) {
                r->elapsed_us = time_us_32() - start;
                oc_log.status = 5;
                break;
            }
            if ((r->passes & 15u) == 0) {
                int t = temperature();
#ifdef DSPMAX_OC_STRESS
                if (i == STAGES - 1 && sample < 60 && time_us_32() - start >= sample * 1000000u)
                    oc_log.temperature_deci_c[sample++] = t;
#endif
                if (t > r->peak_deci_c) r->peak_deci_c = t;
                if (t >= 700 || t < -100) { oc_log.status = 2; break; }
                watchdog_update();
            }
            r->elapsed_us = time_us_32() - start;
        } while (r->elapsed_us < duration);
        if (oc_log.status != 1) break;
#ifdef DSPMAX_OC_STRESS
        if (i == STAGES - 1) {
            int t = temperature();
            oc_log.temperature_deci_c[60] = t;
            if (t > r->peak_deci_c) r->peak_deci_c = t;
            if (t >= 700 || t < -100) { oc_log.status = 2; break; }
        }
#endif
        r->complete = 1;
    }
    set_sys_clock_pll(1500000000u, 5, 2);
    vreg_set_voltage(initial);
    hw_clear_bits(&powman_hw->vreg_ctrl,
                  POWMAN_PASSWORD_BITS | POWMAN_VREG_CTRL_DISABLE_VOLTAGE_LIMIT_BITS);
    sleep_ms(10);
    oc_log.restored_khz = measured();
    oc_log.restored_vsel = vreg_get_voltage();
    oc_log.control = powman_hw->vreg_ctrl;
    if (oc_log.status == 1) oc_log.status = 0;
    for (;;) {
        watchdog_update();
        gpio_put(PICO_DEFAULT_LED_PIN, oc_log.status == 0);
        sleep_ms(100);
    }
}
