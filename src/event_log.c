/* SPDX-FileCopyrightText: 2026 Markus Weissenböck */
/* SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial */

/* ============================================================================
 * DSPMax - Deterministische Event- & Error-Engine (SRAM-Ringpuffer)
 * ============================================================================ */

#include "event_log.h"
#include <stdio.h>
#include "pico.h"
#include "pico/time.h"
#include "hardware/sync.h"

static event_entry_t     g_ring[EVENT_LOG_CAPACITY];
static volatile uint32_t g_head  = 0u;
static volatile uint32_t g_count = 0u;
static volatile bool     g_alert = false;

static const char *sev_str(uint8_t sev) {
    if (sev == EVT_ERR)  return "ERR ";
    if (sev == EVT_WARN) return "WARN";
    return "INFO";
}

static const char *code_str(uint8_t code) {
    switch ((event_code_t)code) {
        case EVT_BOOT_OK:            return "BOOT_OK";
        case EVT_WDT_REBOOT:         return "WDT_REBOOT";
        case EVT_POST_TCXO_OK:       return "TCXO_OK";
        case EVT_POST_TCXO_FALLBACK: return "TCXO_INT_FB";
        case EVT_POST_OLED_MISSING:  return "OLED_MISS";
        case EVT_POST_POT_RANGE:     return "POT_RANGE";
        case EVT_CFG_LOADED:         return "CFG_LOADED";
        case EVT_CFG_DEFAULT:        return "CFG_DEFAULT";
        case EVT_CFG_SAVED:          return "CFG_SAVED";
        case EVT_CFG_RESET:          return "CFG_RESET";
        case EVT_FS_CHANGED:         return "FS_CHANGE";
        case EVT_I2S_LOCKED:         return "I2S_LOCK";
        case EVT_I2S_LOST:           return "I2S_LOST";
        case EVT_FIFO_UNDERRUN:      return "FIFO_UNDER";
        case EVT_FIFO_OVERRUN:       return "FIFO_OVER";
        case EVT_OSR_CLAMPED:        return "OSR_CLAMP";
        case EVT_PIO_FAILED:         return "PIO_FAILED";
        case EVT_TX_RESTART:         return "TX_RESTART";
        case EVT_TX_LOCKED:          return "TX_LOCKED";
        case EVT_MUTE_AUTO:          return "AUTO_MUTE";
        default:                     return "UNKNOWN";
    }
}

void event_log_init(void) {
    g_head  = 0u;
    g_count = 0u;
    g_alert = false;
}

void __not_in_flash_func(event_log_push)(event_sev_t sev, event_code_t code, uint16_t arg) {
    const uint32_t irq = save_and_disable_interrupts();
    const uint32_t idx = g_head & (EVENT_LOG_CAPACITY - 1u);
    g_ring[idx].ts_ms  = to_ms_since_boot(get_absolute_time());
    g_ring[idx].arg    = arg;
    g_ring[idx].sev    = (uint8_t)sev;
    g_ring[idx].code   = (uint8_t)code;
    g_head++;
    if (g_count < EVENT_LOG_CAPACITY) {
        g_count++;
    }
    if (sev >= EVT_WARN) {
        g_alert = true;
    }
    restore_interrupts(irq);
}

bool event_log_has_alert(void) {
    return g_alert;
}

void event_log_clear_alert(void) {
    g_alert = false;
}

void event_log_clear_all(void) {
    const uint32_t irq = save_and_disable_interrupts();
    g_head  = 0u;
    g_count = 0u;
    g_alert = false;
    restore_interrupts(irq);
}

uint32_t event_log_count(void) {
    return g_count;
}

bool event_log_get_recent(uint32_t idx, event_entry_t *out) {
    if (!out) {
        return false;
    }
    const uint32_t irq = save_and_disable_interrupts();
    if (idx >= g_count) {
        restore_interrupts(irq);
        return false;
    }
    const uint32_t pos = (g_head - 1u - idx) & (EVENT_LOG_CAPACITY - 1u);
    *out = g_ring[pos];
    restore_interrupts(irq);
    return true;
}

void event_log_format_short(const event_entry_t *e, char *buf, size_t len) {
    if (!e || !buf || len == 0u) {
        return;
    }
    const char s = (e->sev == EVT_ERR) ? 'E' : (e->sev == EVT_WARN ? 'W' : 'I');
    if (e->arg != 0u) {
        snprintf(buf, len, "%c %-11.11s %u", s, code_str(e->code), (unsigned)e->arg);
    } else {
        snprintf(buf, len, "%c %-16.16s", s, code_str(e->code));
    }
}

void event_log_print_uart(void) {
    const uint32_t n = event_log_count();
    printf("\n=== DSPMax Event Log (%lu entries) ===\n", (unsigned long)n);
    if (n == 0u) {
        printf("  (empty)\n\n");
        return;
    }
    for (uint32_t i = 0u; i < n; ++i) {
        event_entry_t e;
        if (event_log_get_recent(i, &e)) {
            const uint32_t sec = e.ts_ms / 1000u;
            const uint32_t ms  = (e.ts_ms % 1000u) / 100u;
            printf("  [%4lu.%lus] %s %-13s (arg=%u)\n",
                   (unsigned long)sec, (unsigned long)ms,
                   sev_str(e.sev), code_str(e.code), (unsigned)e.arg);
        }
    }
    printf("\n");
}
