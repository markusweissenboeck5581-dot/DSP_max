#ifndef DSPMAX_EVENT_LOG_H
#define DSPMAX_EVENT_LOG_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* ============================================================================
 * DSPMax - Deterministische Event- & Error-Engine (SRAM-Ringpuffer)
 *
 * - 32 Eintraege im SRAM, ISR-/Core1-sicher (__not_in_flash_func, kein printf)
 * - Speist OLED-Warnindikator ('!'), OLED-Event-Viewer und UART-Befehl 'log'
 * ============================================================================ */

#define EVENT_LOG_CAPACITY  32u

typedef enum {
    EVT_INFO = 0,
    EVT_WARN = 1,
    EVT_ERR  = 2
} event_sev_t;

typedef enum {
    EVT_NONE = 0,
    EVT_BOOT_OK,            /* arg = 0 */
    EVT_WDT_REBOOT,         /* arg = 1 (Watchdog-Neustart erkannt) */
    EVT_POST_TCXO_OK,       /* arg = gemessene kHz / 10 (z.B. 2457 = 24.57 MHz) */
    EVT_POST_TCXO_FALLBACK, /* arg = 0 (kein ext. TCXO an GP20 -> Int-PLL) */
    EVT_POST_OLED_MISSING,  /* arg = I2C-Adresse (0x3C) */
    EVT_POST_POT_RANGE,     /* arg = ADC-Rohwert */
    EVT_CFG_LOADED,         /* arg = Version */
    EVT_CFG_DEFAULT,        /* arg = 0 (keine gueltige Flash-Config) */
    EVT_CFG_SAVED,          /* arg = 0 */
    EVT_CFG_RESET,          /* arg = 0 (Factory Reset) */
    EVT_FS_CHANGED,         /* arg = kHz (z.B. 44, 48, 96, 192) */
    EVT_I2S_LOCKED,         /* arg = FIFO-Fuellstand */
    EVT_I2S_LOST,           /* arg = 0 (Signalverlust -> Auto-Mute) */
    EVT_FIFO_UNDERRUN,      /* arg = Fuellstand */
    EVT_FIFO_OVERRUN,       /* arg = Fuellstand */
    EVT_OSR_CLAMPED,        /* arg = neuer OSR-Faktor */
    EVT_MUTE_AUTO           /* arg = 1 (ein) / 0 (aus) */
} event_code_t;

typedef struct {
    uint32_t ts_ms;
    uint16_t arg;
    uint8_t  sev;
    uint8_t  code;
} event_entry_t;

void     event_log_init(void);
void     event_log_push(event_sev_t sev, event_code_t code, uint16_t arg);
bool     event_log_has_alert(void);
void     event_log_clear_alert(void);
void     event_log_clear_all(void);
uint32_t event_log_count(void);

/* Liefert den idx-neuesten Eintrag (0 = neuester) */
bool     event_log_get_recent(uint32_t idx, event_entry_t *out);

/* Formatiert einen kompakten <=20-Zeichen-String fuer das 128x64 OLED */
void     event_log_format_short(const event_entry_t *e, char *buf, size_t len);

/* Gibt alle gespeicherten Events ueber UART aus */
void     event_log_print_uart(void);

#endif /* DSPMAX_EVENT_LOG_H */
