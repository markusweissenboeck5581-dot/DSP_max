# DSPMax (PMD100-Edition) – GPIO-Belegungsplan (RP2350 / Raspberry Pi Pico 2)

**Taktwahl für Multibit-DACs**

- `ext MCLK` ist die bestehende Werkseinstellung. GP20 benötigt 22,5792 oder 24,576 MHz aus derselben Referenz wie der I²S-Eingang.
- `BCLK Sync` nutzt GP11 mit 64 BCLK je Stereo-Frame und richtet den Start an GP12 aus. GP20 bleibt unbenutzt.
- In beiden Fällen treibt der RP2350 GP14 (BCK), GP15 (WCLK/LE/WS), GP16/17 und bei Vierdraht-Balanced auch GP18/19. GP13 bleibt LOW.
- Im Standard-Build bleiben GP21/22 LOW. Nur bei exklusiver lokaler TCXO-Bestückung ist `DSPMAX_LOCAL_TCXO=ON` zulässig. Keine zweite aktive Quelle an GP20 anschließen.
- Bei `INT PLL` kann GP13 für Manual und Profile mit MCLK-Eingang eingeschaltet werden.

Quelle der Wahrheit: [`src/dspmax_config.h`](src/dspmax_config.h) & [`CMakeLists.txt`](CMakeLists.txt)  
Alle Signale arbeiten ausschließlich mit **3,3 V TTL/CMOS-Logikpegeln** (RP2350 ist nicht 5 V-tolerant).

---

## 1. Vollständige GPIO-Übersicht (GPIO 0 – GPIO 28)

| GPIO | Pico 2 Pin | Makro (`dspmax_config.h`) | Signal / Funktion | Richtung | Einheit / PIO | Slew / Drive / Pull |
| :---: | :---: | :--- | :--- | :---: | :--- | :--- |
| **0** | 1 | `DSPMAX_UART_TX_PIN` | USART0 Konsole / CLI `TX` (115200 8N1) | OUT | `uart0` | Standard UART |
| **1** | 2 | `DSPMAX_UART_RX_PIN` | USART0 Konsole / CLI `RX` (115200 8N1) | IN | `uart0` | Standard UART |
| **2** | 4 | `DSPMAX_MUTE_RELAY_PIN` | Hardware Mute-Relais (HIGH = Freigabe, LOW = Stumm/Boot/Flash) | OUT | GPIO (SIO) | Standard-Output (`false` beim Boot) |
| **3** | 5 | `DSPMAX_ENC_BTN_PIN` | Menü-Pushbutton (aktiv LOW: kurz = OK/Menü, lang = Zurück/Mute) | IN | GPIO (SIO) | Interner Pull-Up, **`FAST` / 12 mA (Pad-Max)** |
| **4** | 6 | `DSPMAX_I2C_SDA_PIN` / `DSPMAX_OLED_DATA_PIN` | SSD1322 SDIN oder I²C0 `SDA` → SSD1309 128×64 OLED (`0x3C`, 400 kHz) | I/O | `PIO2 SM2` / `i2c0` | Nur I²C: interner Pull-Up, **fest `FAST` / 12 mA** |
| **5** | 7 | `DSPMAX_I2C_SCL_PIN` / `DSPMAX_OLED_CLK_PIN` | SSD1322 SCLK oder I²C0 `SCL` → SSD1309 128×64 OLED (`0x3C`, 400 kHz) | I/O | `PIO2 SM2` / `i2c0` | Nur I²C: interner Pull-Up, **fest `FAST` / 12 mA** |
| **6** | 9 | `DSPMAX_OLED_RESET_PIN` | SSD1322 RESET# (SSD1309 frei) | OUT | GPIO (SIO) | Aktiv LOW |
| **7** | 10 | `DSPMAX_SPDIF_IN_PIN` | S/PDIF Toslink Eingang (3,3 V Empfänger, z. B. TORX141 / PLR135), PCM 44,1/48 kHz | IN | `PIO2 SM3` | Pull-Down |
| **8** | 11 | `DSPMAX_DEM_OUT1_PIN` | Dual DEM-Oszillator Ausgang 1 (`DEM1`, z. B. TDA1541 #1) | OUT | `PIO1 SM3` | **Fest `SLOW` / 2 mA** |
| **9** | 12 | `DSPMAX_DEM_OUT2_PIN` | Dual DEM-Oszillator Ausgang 2 (`DEM2`, `DEM1 + 1`, TDA1541 #2) | OUT | `PIO1 SM3` | **Fest `SLOW` / 2 mA** |
| **10** | 14 | `DSPMAX_I2S_IN_DATA_PIN` | I²S-Slave Eingang `DATA` (64 BCK/Frame, MSB first) | IN | `PIO0 SM0` | Standard-Input |
| **11** | 15 | `DSPMAX_I2S_IN_BCK_PIN` | I²S-Slave Eingang `BCK` (`DATA + 1`) | IN | `PIO0 SM0` + `PIO1 SM2/SM3` | Standard-Input |
| **12** | 16 | `DSPMAX_I2S_IN_LRCLK_PIN` | I²S-Slave Eingang `LRCLK` (`DATA + 2`, auch `JMP`-Pin & Auto-Fs) | IN | `PIO0 SM0` + `PIO2 SM1` + `PIO1 SM2` | Standard-Input |
| **13** | 17 | `DSPMAX_MCLK_OUT_PIN` | Master-Clock `256× Fs_base` (`11,2896` / `12,2880 MHz`, abschaltbar) | OUT | `PIO0 SM1` | Menü `LIM`: `SLOW` 4 mA · `OFF`: `FAST` 12 mA |
| **14** | 19 | `DSPMAX_DAC_OUT_BCKO_PIN` | DAC-Bittakt `BCKO` / `BCK` / `CL` | OUT | `PIO1 SM0` | Menü `LIM`: `SLOW` 4 mA · `OFF`: `FAST` 12 mA |
| **15** | 20 | `DSPMAX_DAC_OUT_WCKO_PIN` | DAC-Wordclock / Latch `WCKO` / `WS` / `LE` (`BCKO + 1`) | OUT | `PIO1 SM0` | Menü `LIM`: `SLOW` 2 mA · `OFF`: `FAST` 12 mA |
| **16** | 21 | `DSPMAX_DAC_OUT_DOL_PIN` | DAC-Ausgang `DOL` / `DATA_L+` / `DL` / `I2S-DATA` | OUT | `PIO1 SM0` | Menü `LIM`: `SLOW` 2 mA · `OFF`: `FAST` 12 mA |
| **17** | 22 | `DSPMAX_DAC_OUT_DOR_PIN` | DAC-Ausgang `DOR` / `DATA_R+` / `DR` (`DOL + 1`) | OUT | `PIO1 SM0` | Menü `LIM`: `SLOW` 2 mA · `OFF`: `FAST` 12 mA |
| **18** | 24 | `DSPMAX_DAC_OUT_DOL_N_PIN` | Invertierter Ausgang `!DATA_L` bei Vierdraht-Balanced (TDA1541 Chip 1 Pin 4) | OUT | `PIO1 SM0` oder `SM1` (sonst LOW) | Menü `LIM`: `SLOW` 2 mA · `OFF`: `FAST` 12 mA |
| **19** | 25 | `DSPMAX_DAC_OUT_DOR_N_PIN` | Invertierter Ausgang `!DATA_R` bei Vierdraht-Balanced (TDA1541 Chip 2 Pin 4) | OUT | `PIO1 SM0` oder `SM1` (sonst LOW) | Menü `LIM`: `SLOW` 2 mA · `OFF`: `FAST` 12 mA |
| **20** | 26 | `DSPMAX_EXT_MCLK_GPIN0_PIN` | Externer 3,3 V TTL Dual-TCXO Eingang (`512× Fs_base`, RP2350 `GPIN0`) | IN | `GPIO_FUNC_GPCK` (`GPIN0`, `FC0`) und `PIO1 SM2` bei ext MCLK | Interner Pull-Down |
| **21** | 27 | `DSPMAX_TCXO_44K_OE_PIN` | Enable (OE, aktiv HIGH) für **22,5792 MHz TCXO** (44,1k-Familie) | OUT | GPIO (SIO) | `SLOW` / 2 mA (Break-Before-Make) |
| **22** | 29 | `DSPMAX_TCXO_48K_OE_PIN` | Enable (OE, aktiv HIGH) für **24,5760 MHz TCXO** (48k-Familie) | OUT | GPIO (SIO) | `SLOW` / 2 mA (Break-Before-Make) |
| **26** | 31 | `DSPMAX_ENC_A_PIN` | Menü-Drehencoder Phase A (gegen GND) | IN | GPIO (SIO) | Interner Pull-Up, **`FAST` / 12 mA (Pad-Max)** |
| **27** | 32 | `DSPMAX_ENC_B_PIN` | Menü-Drehencoder Phase B (gegen GND) | IN | GPIO (SIO) | Interner Pull-Up, **`FAST` / 12 mA (Pad-Max)** |
| **28** | 34 | `DSPMAX_VOL_POT_PIN` | **10 kΩ Linear-Poti** für 64-Bit-Lautstärke (`ADC2`, 3,3 V / GND, abschaltbar) | IN | `ADC2` | Analog-Eingang (+ 100 nF gegen GND) |
| **25** | *(intern)* | `PICO_DEFAULT_LED_PIN` | On-board Status-LED (CPU-Last: 0–10 % alle 2 s, <50 % 1 s, ≥50 % 3×/s) | OUT | GPIO (SIO) | `SLOW` / 2 mA |
| *(23–24)* | — | *(intern Pico 2)* | Nicht am Header herausgeführt (SMPS Power-Save, VBUS-Sense) | — | Board-intern | — |

**Neue Verdrahtung erforderlich.** USB oben, Bauteilseite vorne. Am SWD-Ende liegen links LRCLK und die DAC-Takte, rechts die vier DAC-Datenleitungen. GP20 bleibt der externe Takteingang. GP28 liegt auf P34, P33 ist AGND.

| Links | Signal | Signal | Rechts |
|---|---|---|---|
| P14 GP10 | I²S DATA | TCXO OE 44,1 kHz | GP21 P27 |
| P15 GP11 | I²S BCK | GPIN0 | GP20 P26 |
| P16 GP12 | I²S LRCLK | !DATA R | GP19 P25 |
| P17 GP13 | MCLK | !DATA L | GP18 P24 |
| P18 | GND | GND | P23 |
| P19 GP14 | BCKO | DATA R | GP17 P22 |
| P20 GP15 | WCKO / LE | DATA L | GP16 P21 |

- **SSD1309** nutzt 25 GPIOs. GP6 (P09) bleibt frei.
- **SSD1322** nutzt alle 26 GPIOs. Modul auf 3-Draht-SPI einstellen, CS# und D/C# an GND. D1 an GP4, D0 an GP5, RESET# an GP6. Die Schnittstelle sendet mit 5 MHz und unterstützt keine Anwesenheitserkennung.

---

## 2. PIO-State-Machine-Belegung (RP2350 `PIO0`–`PIO2`)

| PIO-Block | State Machine | Programm | Genutzte GPIOs | Aufgabe |
| :--- | :---: | :--- | :--- | :--- |
| **`PIO0`** | `SM0` | `i2s_slave_in.pio` | GPIO 10, 11, 12 | I²S-Slave RX (64 BCK/Frame, 44,1–192 kHz) → 32-KB-DMA-Ring (4096 Frames) |
| **`PIO0`** | `SM1` | `mclk_out.pio` | GPIO 13 | Optionale MCLK (`256× Fs_base`) bei `INT PLL` |
| **`PIO1`** | `SM0` | Dynamisch (je DAC-Modus) | GPIO 14–17, optional 18/19 | DAC-Ausgang, bei `dac_out_burst.pio` auch beide invertierten Datenleitungen |
| **`PIO1`** | `SM1` | Je nach DAC-Modus | GPIO 18, 19 | Zweite Datenspur für Vierdraht-Balanced außerhalb von `dac_out_burst.pio` |
| **`PIO1`** | `SM2` | `dac_out_york.pio` oder `bclk_frame.pio` | GPIO 20 oder 11/12 | Zählt MCLK- oder BCLK-Impulse je Wort und setzt IRQ 4 |
| **`PIO1`** | `SM3` | `dem_clk_out.pio` | GPIO 8, 9 | DEM aus GP11 (64 BCLK je Stereo-Frame), 2/4/6/8× Fs, optional Spread |
| **`PIO2`** | `SM1` | `lrclk_measure.pio` | GPIO 12 *(nur lesend)* | Auto-Fs |
| **`PIO2`** | `SM2` | `oled_spi.pio` | GPIO 4, 5 | Nur SSD1322, 9 Bit pro Wort |
| **`PIO2`** | `SM3` | `spdif_rx.pio` | GPIO 7 | S/PDIF PCM 44,1/48 kHz |

> Bei beiden Synchronquellen gibt `PIO1 SM2` den Wortbeginn vor. Für PCM56/58/61/63/1700/1702, AD18xx, TDA1540 und TDA1541(A) SIM schreibt `SM0` im Balanced-Betrieb GP16–19 mit einem einzigen Befehl. Die Invertierung von GP18/19 erfolgt im GPIO-Block. DEM zählt die eingehende BCLK an GP11.

---

## 3. DAC-Ausgangsbelegung nach Modus (`PIO1`)

| DAC-Modus | GPIO 16 | GPIO 17 | GPIO 18 | GPIO 19 | GPIO 14 | GPIO 15 |
| :--- | :--- | :--- | :--- | :--- | :--- | :--- |
| `BurrBrown 24/20/18/16` | `DOL` (Links) | `DOR` (Rechts) | `LOW` | `LOW` | `BCKO` | `WCKO` |
| `BurrBrown BAL` (außer PCM1704) | `DOL` | `DOR` | `!DOL` | `!DOR` | `BCKO` | `WCKO` |
| `TDA1387 BAL` (2× Mono I²S) | `DATA_L` (`+L/!L` #1) | `DATA_R` (`+R/!R` #2) | `LOW` | `LOW` | `BCK` (256× Fs @ 8×) | `WS` (8× Fs) |
| `TDA1541 SIM` (16 Bit OB) | `DATA_L` (Pin 3) | `DATA_R` (Pin 4) | `LOW` | `LOW` | `BCK` (Pin 2) | `LE` (Pin 1) |
| `TDA1541 BAL` (2× Mono OB) | `DATA_L+` (#1 Pin 3) | `DATA_R+` (#2 Pin 3) | `!DATA_L` (#1 Pin 4) | `!DATA_R` (#2 Pin 4) | `BCK` (#1/#2 Pin 2) | `LE` (#1/#2 Pin 1) |
| `TDA1540` (2× Mono 14 Bit OB) | `DL` (Links) | `DR` (Rechts) | `LOW` | `LOW` | `CL` | `LE` |
| `TDA1541 Stag` (Sony 8Fs I2S) | `DATAL` (#1 L A+B) | `DATAR` (#2 R A+B) | `LOW` | `LOW` | `BCK` (128× Fs) | `WS` (4× Fs) |

---

## 4. Hardware-Empfehlungen
- **Dual-TCXO-Stufe:** Beide TCXOs (22,5792 MHz & 24,5760 MHz, Tri-State OE) über einen eigenen Low-Noise-LDO mit lokaler Abblockung versorgen; je ein Serienwiderstand (22–33 Ω) an beiden Ausgängen auf den gemeinsamen Bus zu **GPIO 20 (`GPIN0`)** und ggf. zur externen Reclocking-Stufe nahe den DACs.
- **Dämpfung / EMV:** Bei kurzen Leiterbahnen im Menü `PIO Slew = LIM` verwenden (`SLOW` + 2 mA auf Daten/Latch, 4 mA auf `BCKO`/`MCLK`); zusätzlich 22–47 Ω Serienwiderstände nahe den Pico-2-Ausgängen dämpfen HF-Überschwinger weiter.
- **Bedien-Encoder & I²C:** Der Drehencoder schließt gegen `GND` (interne Pull-Ups aktiv; optional 10 nF Hardware-Filterkondensatoren). Für das SSD1309 OLED werden externe `4,7 kΩ` Pull-Ups an `SDA`/`SCL` (GPIO 4/5) empfohlen (interne Pull-Ups sind zusätzlich aktiv).
