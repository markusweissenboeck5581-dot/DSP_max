# DSPMax (PMD100-Edition)

**Standalone 64-bit `double` Stereo Digital Audio Filter, Oversampler & Multi-DAC Engine for Raspberry Pi Pico 2 (RP2350)**

DSPMax is a real-time, ultra-low-latency (`< 4 ms`) digital audio processor inspired by classic and modern reference digital filters (**PMD100**, **YSF210B**, **AK4191EQ**, **ES9039PRO**, and **Sony CXD1244S**). Running at **307.2 MHz** on the RP2350 dual-core Cortex-M33 with hardware double-precision coprocessor (DCP), all real-time DSP, FIR coefficients, and DMA handlers execute 100% from SRAM (`PICO_DOUBLE_IN_RAM=1`).

---

## Key Features

- **64-bit IEEE-754 `double` 3-Stage FIR Engine:** 8 selectable filter profiles (up to 255 taps in Stage 1 + 43-tap Stage 2 + 23-tap Stage 3), dual-core parallel processing (Core 0 = Left, Core 1 = Right).
- **Configurable De-Jittering RX FIFO (`< 4 ms` to `48 ms`):** 32 KB hardware-aligned SRAM ring buffer (`4096` stereo frames) with live-selectable target depth (`64 / 128 / 256 / 1024 / 2048` frames). Default `64` frames keeps total input-to-DAC latency between **0.71 ms (192 kHz)** and **3.25 ms (44.1 kHz, 255-tap Sharp)**.
- **6 Input Sample Rates & Auto-Detection:** `44.1 / 48 / 88.2 / 96 / 176.4 / 192 kHz` with hardware `LRCLK` period measurement (`PIO2 SM1`) and adaptive oversampling (`8× / 4× / 2× / 1× NOS`) targeting `352.8 / 384 kHz`.
- **Flexible Clocking (`AUTO` / `INT PLL` / `EXT TCXO`):** Optional Dual-TCXO (`22.5792 / 24.5760 MHz`, break-before-make OE, hardware `FC0` verification on `GPIN0`, zero-jitter `clk_gpout0 = GPIN0/2` MCLK) or pure internal RP2350 PLL + Soft-VCXO mode for testing without external oscillators, configurable VCXO bandwidth (`Slow / Normal / Fast`), and switchable `MCLK` output (`GPIO 13`).
- **9 Live-Selectable DAC Output Formats:** Burr-Brown 24/20/18/16-bit Right-Justified, Philips TDA1387 Dual-Mono Balanced I²S (`+L/!L` on `GP6`, `+R/!R` on `GP7`, up to 8× OSR), Philips TDA1541 (Simultaneous, Dual-Mono Balanced `DATA` & `!DATA`, Sony CXD1244S Overlap-Staggered 8Fs), and Philips TDA1540 (14-bit Simultaneous) with exact integer PIO dividers and atomic cross-PIO sync (`PIO0–PIO2`).
- **64-bit Perceptual Volume & Hard-Wired `-4.0 dB` ISO Headroom:** Smooth $C^\infty$ psychoacoustic curve (`0..100%`) controlled via a **10 kΩ linear potentiometer (`ADC2`)** with 3-point calibration (`min / max / mid → gamma`) or CLI, applied post-FIR / pre-shaper with 12 ms one-pole smoothing and automatic `-4.0 dB` intersample-over headroom during oversampling (`0.0 dB` bit-perfect in `1× NOS`).
- **TPDF Dither & 0/1st/2nd-Order Noise Shaper:** Lee-damped 2nd-order NTF (`c1 = 1.60, c2 = -0.70`) with mandatory pre-quantizer TPDF dither and automatic bypass in `1× NOS`.
- **Dual DEM Clock Oscillator:** Synchronized outputs (`GPIO 10/11`, permanently locked to `SLOW` slew / `2 mA` drive) at `1/8, 1/4, 1/2, 1×, 2×, 3× Fs` plus optional **Spread-DEM** (`±10 Hz` `SIN` / `COS` modulation).
- **Integrated 64-bit Signal Generator:** `sine`, `sweep`, `white`, `impulse`, `square`, `imd` (CCIF 19+20 kHz), and `jtest` injected directly after the input stage.
- **Trouble-Free Setup & Diagnostics:** Persistent CRC32 Flash config store (`save` / `factory` + 3 s boot-button reset), 32-entry SRAM Event/Error Log (OLED viewer + `!` alert indicator + `log` CLI), Power-On Self-Test (TCXO, OLED, Pot), Hardware Mute Relay supervisor (`GPIO 12`, 300 ms lock delay + instant drop on signal loss), RP2350 Hardware Watchdog, and a dynamic **4-page Pico 2 Pinout menu (`P01–P40` + `GP0–GP28`)**.
- **Standalone UI + USART CLI:** 128×64 landscape **SSD1309 I²C OLED** (`0x3C`) with always-visible top-right volume readout, rotary encoder with pushbutton, and synchronized `115200 8N1` USART command-line interface.

---

## Audio Signal Path

```text
I2S Slave RX (PIO0 SM0, 44.1–192 kHz)  ──┐
Internal 64-bit Signal Generator        ─┼─► 32 KB SRAM De-Jitter Ring (64..2048-Frame Target)
                                         │        │
                                         │        ▼
                                         │   Dual-Core 64-bit double 3-Stage FIR
                                         │   (Core 0: Left | Core 1: Right, 1x/2x/4x/8x OSR)
                                         │        │
                                         │        ▼
                                         │   64-bit Perceptual Volume + 12 ms Smoother
                                         │   + Hard-Wired -4.0 dB ISO Headroom (OSR only)
                                         │        │
                                         │        ▼
                                         │   TPDF Dither + 0/1st/2nd-Order Noise Shaper
                                         │   + LSB Quantizer Margin (1/2/4 LSB)
                                         │        │
                                         │        ▼
                                         └──► Ping-Pong TX DMA ──► PIO1 SM0 (+ SM1 Balanced) ──► DAC
```

---

## Filter Profiles (`64-bit double`)

| # | Profile | Stage-1 Taps | Characteristics |
| :-: | :--- | :---: | :--- |
| 1 | `sharp` | 255 | Linear-phase Half-Band Sharp (PMD100 / YSF210B class) |
| 2 | `slow` | 63 | Linear-phase Half-Band Slow |
| 3 | `apodizing` | 127 | Symmetrical folded linear-phase Apodizing (ES9039PRO style) |
| 4 | `min_sharp` | 96 | Minimum-phase Short Delay Sharp (zero pre-ringing) |
| 5 | `min_slow` | 48 | Minimum-phase Short Delay Slow |
| 6 | `low_disp` | 64 | Low-Dispersion Short Delay |
| 7 | `super_slow` | 8 (7 active) | Super Slow Roll-off spline (AK4191 Velvet style) |
| 8 | `nos` | 0 | Non-Oversampling Bypass (`0.0 dB` bit-perfect at 100% volume) |

---

## Supported DAC Output Formats (`PIO1`)

| # | CLI Name | Format | Word Width | PIO Cycles/Sample | Notes |
| :-: | :--- | :--- | :---: | :---: | :--- |
| 1 | `bb24` | Burr-Brown Right-Justified | 24-bit | 50 (`div = 16` @ 384k) | PCM1704 |
| 2 | `bb20` | Burr-Brown Right-Justified | 20-bit | 50 (`div = 16` @ 384k) | PCM1702 / PCM63 |
| 3 | `bb18` | Burr-Brown Right-Justified | 18-bit | 40 (`div = 20` @ 384k) | AD1865 / PCM1701 |
| 4 | `bb16` | Burr-Brown Right-Justified | 16-bit | 40 (`div = 20` @ 384k) | PCM56 / PCM58 |
| 5 | `tda1387` | TDA1387 Dual-Mono Balanced I²S | 16-bit | 64 (`11.29/12.29 MHz` @ 8×) | 2× TDA1387 (`+L/!L` on GPIO 6, `+R/!R` on GPIO 7, ≤ 18.4 MHz) |
| 6 | `tda1541_sim` | TDA1541 Simultaneous (OB) | 16-bit | 40 (`div = 20` @ 384k) | Offset Binary, `LE` latch |
| 7 | `tda1541_bal` | TDA1541 Dual-Mono Balanced | 16-bit | 40 (`div = 20` @ 384k) | `DATA_L/R+` (SM0) + `!DATA_L/R` (SM1) lock-step |
| 8 | `tda1540` | TDA1540 Simultaneous (OB) | 14-bit | 32 (`div = 25` @ 384k) | 2× Mono chips, 14-bit Offset Binary |
| 9 | `tda1541_staggered` | Sony CXD1244S Staggered 8Fs | 16-bit | 32 (`div = 25` @ 384k) | 2× TDA1541 Dual-Mono (`BCK = 128× Fs`, `WS = 4× Fs`) |

---

## Hardware Pinout Summary (Raspberry Pi Pico 2 / RP2350)

All signals are **3.3 V logic only**. See [`GPIO_PINOUT.md`](GPIO_PINOUT.md) for the complete pin-by-pin table, PIO assignment, and hardware recommendations.

| Function | GPIOs | Details |
| :--- | :--- | :--- |
| **I²S Slave Input** | `GPIO 1, 2, 3` | `DATA`, `BCK`, `LRCLK` (`PIO0 SM0` + `PIO2 SM1` Auto-Fs) |
| **S/PDIF Input** | `GPIO 5` | Reserved for 3.3 V optical receiver |
| **DAC Output (`PIO1`)** | `GPIO 6, 7, 14, 15` | `DOL/DATA_L+`, `DOR/DATA_R+`, `BCKO/CL`, `WCKO/WS/LE` |
| **DAC Balanced `!DATA`** | `GPIO 26, 27` | `!DATA_L`, `!DATA_R` (`PIO1 SM1` for `tda1541_bal`; `LOW` otherwise) |
| **Dual-TCXO & MCLK** | `GPIO 0, 4, 20, 13` | `OE_44K` (`0`), `OE_48K` (`4`), `GPIN0` (`20`, 3.3 V TTL), `MCLK_OUT` (`13`) |
| **Dual DEM Clock** | `GPIO 10, 11` | `DEM1`, `DEM2` (`PIO2 SM0`, permanently `SLOW` slew / `2 mA`) |
| **SSD1309 128×64 OLED** | `GPIO 8, 9` | `I2C0 SDA / SCL` (`400 kHz`, address `0x3C`) |
| **Menu Rotary Encoder** | `GPIO 18, 19, 21` | `A`, `B`, `Pushbutton` (internal pull-ups, active LOW) |
| **Volume Potentiometer** | `GPIO 28` (`ADC2`) | 10 kΩ linear pot (`3V3` / `GND`, 100 nF wiper cap recommended) |
| **USART0 Console** | `GPIO 16, 17` | `TX`, `RX` (`115200 8N1`) |
| **Hardware Mute Relay** | `GPIO 12` (`P16`) | Active-HIGH release (300 ms lock delay, instant drop on mute/loss/flash) |
| **Free / Spare** | `GPIO 22` (`P29`) | Unassigned (25 / 26 header GPIOs used; dynamic pinout on OLED) |

---

## Controls & USART CLI

### Hardware Controls
- **Menu Encoder (`GPIO 18/19/21`):**
  - On Home Screen: Rotate switches Status Page `1/2` ↔ `2/2` · Short press opens Main Menu · Long press (`≥ 700 ms`) toggles Soft-Mute.
  - Inside Menus: Rotate scrolls · Short press selects · Long press goes back one level.
- **Volume Potentiometer (`GPIO 28 / ADC2`):** Always active independently of the current menu; current dB / `MUTE` level is continuously displayed in the top-right corner of the OLED.

### USART Commands (`115200 8N1`)
```text
menu | back | exit | help | status | pinout | log | save | factory
input  <i2s | spdif | siggen>
filter <sharp | slow | apodizing | min_sharp | min_slow | low_disp | super_slow | nos>
osr    <8 | 4 | 2 | 1>
dac    <bb24 | bb20 | bb18 | bb16 | tda1387 | tda1541_sim | tda1541_bal | tda1540 | tda1541_staggered>
bits   <14 | 16 | 18 | 20 | 24>
dither <on | off>
shaper <0 | 1 | 2>
slew   <off | lim>
dem    <off | 1/8 | 1/4 | 1/2 | 1x | 2x | 3x> | dem spread <off | sin | cos>
fs     <44100 | 48000 | 88200 | 96000 | 176400 | 192000> | fs auto <on | off>
clk    <async | sync> | clk src <auto | int | ext> | clk bw <slow | normal | fast>
clk    mclk <on | off> | clk fifo <64 | 128 | 256 | 1024 | 2048> | clk rescan
vol    <0..100 | -80..0dB | max | dim | mute>
pot    <status | cal min | cal max | cal mid | cal reset>
mute   <on | off>
diag   <on | off>
gen    <off | sine | sweep | white | impulse | square | imd | jtest>
gen    freq <Hz> | gen level <dBFS> | gen ch <both | left | right | invert>
```

---

## Latency & RP2350 Resource Budget

| Input Rate | OSR → Output | Worst-Case Latency (`SHARP` 255T) | CPU Load / Core (`SHARP` @ 307.2 MHz) |
| :--- | :--- | :---: | :---: |
| `44.1 / 48 kHz` | `8×` → `352.8 / 384 kHz` | **3.25 / 2.98 ms** | ~30–35 % |
| `88.2 / 96 kHz` | `4×` → `352.8 / 384 kHz` | **1.61 / 1.48 ms** | ~45–50 % |
| `176.4 / 192 kHz` | `2×` → `352.8 / 384 kHz` | **0.77 / 0.71 ms** | ~62–68 % |

- **Flash:** ~124 KB / 4 MB (~3.0%)
- **SRAM:** ~66 KB `.bss` (~80 KB total incl. stacks) / 520 KB (~15%, >440 KB free)
- **DMA:** 5 / 16 channels · **PIO:** 6 / 12 state machines · **QSPI Flash Clock:** `76.8 MHz` (`PICO_FLASH_SPI_CLKDIV=4` at `307.2 MHz` `clk_sys`, `VREG 1.20 V`).

---

## Building & Flashing

### Prerequisites
- **Raspberry Pi Pico SDK 2.3.1** (RP2350 / `PICO_BOARD=pico2`)
- **ARM GNU Toolchain** (`arm-none-eabi-gcc` 15.2+)
- **CMake** (≥ 3.13) & **Ninja**

### Build
```bash
cmake -B build -G Ninja -DPICO_BOARD=pico2
cmake --build build
```

### Flash
Hold `BOOTSEL` on the Raspberry Pi Pico 2, connect USB, and copy `build/DSP_max.uf2` to the `RP2350` mass-storage drive (or flash via `picotool load -f build/DSP_max.uf2`).

---

## Project Structure

```text
DSP_max/
├── DSP_max.c                  # Hardware init (QMI /4, 307.2 MHz PLL, I2C, UART) & main loop
├── CMakeLists.txt             # Pico SDK 2.3.1 build config (-Wall -Wextra, RAM double/float)
├── GPIO_PINOUT.md             # Complete GPIO, PIO & DAC wiring reference
├── pio/
│   ├── i2s_slave_in.pio       # PIO0 SM0: Philips I2S 64-BCK slave receiver
│   ├── mclk_out.pio           # PIO0 SM1: Fallback 256x Fs_base MCLK generator
│   ├── dac_out_burrbrown.pio  # PIO1 SM0: 24/20/18/16-bit Right-Justified (50/40 cyc)
│   ├── dac_out_tda1387_bal.pio# PIO1 SM0: TDA1387 Dual-Mono Balanced I2S (64 cyc, 2-pin)
│   ├── dac_out_tda_sim.pio    # PIO1 SM0: 16/14-bit Offset Binary Simultaneous (40/32 cyc)
│   ├── dac_out_tda_sim_bal_n.pio # PIO1 SM1: Lock-step inverted !DATA_L/!DATA_R
│   ├── dac_out_tda1541_staggered.pio # PIO1 SM0: Sony CXD1244S 8Fs Staggered I2S (32 cyc)
│   ├── dem_clk_out.pio        # PIO2 SM0: Dual DEM clock (fixed SLOW / 2 mA)
│   └── lrclk_measure.pio      # PIO2 SM1: Hardware LRCLK period meter for Auto-Fs
└── src/
    ├── dspmax_config.h        # Central hardware pinout, enums & default config macro
    ├── audio_engine.{h,c}     # Dual-core streaming, PIO0-PIO2 sync, Auto-Fs, volume & ISO
    ├── audio_dma.{h,c}        # 32 KB (4096-frame) RX ring & ping-pong TX (+ inverted mirror) DMA
    ├── fir_filter.{h,c}       # 64-bit double 3-stage FIR, volume smoother & noise shaper
    ├── tcxo_ctrl.{h,c}        # Dual-TCXO break-before-make OE, FC0 probe & HW GPOUT0 MCLK
    ├── soft_vcxo.{h,c}        # PI FIFO controller (Slow/Normal/Fast BW) + sync lock
    ├── siggen.{h,c}           # 64-bit RAM-resident test signal generator
    ├── ssd1309.{h,c}          # 128x64 I2C OLED framebuffer driver
    ├── rotary_encoder.{h,c}   # Gray-code quadrature encoder & pushbutton driver
    ├── volume_pot.{h,c}       # 10k linear ADC2 pot (oversampling, hysteresis, 3-pt cal, POST)
    ├── event_log.{h,c}        # 32-entry RAM-resident Event/Error ring buffer (OLED & UART)
    ├── config_store.{h,c}     # Persistent CRC32 Flash config & pot-calibration store
    ├── uart_parser.{h,c}      # Non-blocking table-driven USART command parser
    └── ui_menu.{h,c}          # Unified OLED, encoder, potentiometer & USART state machine
```

---

## Changelog

### 2026-12-11
- **License & Authorship:** Added `LICENSE` (Copyright © 2026 Markus Weissenböck — All Rights Reserved / Private, Non-Commercial Use Only) and SPDX headers across all `.c`, `.h`, `.pio`, and `CMakeLists.txt` files.
- **Configurable 32 KB De-Jittering RX FIFO:** Upgraded DMA RX ring to 4096 stereo frames (`32 KB`) with live-selectable target depths (`64 / 128 / 256 / 1024 / 2048` frames) in the `Clocking` menu and via `clk fifo <N>`.
- **Optional External TCXOs & New `Clocking` Menu:** Added `AUTO / INT PLL / EXT TCXO` clock source selection, Soft-VCXO bandwidth presets (`Slow / Normal / Fast`), switchable `MCLK` output (`GPIO 13`), and live `TCXO Re-Scan`.
- **Trouble-Free Setup & Hardening:** Added CRC32 Flash config persistence (`config_store.{h,c}`, RAM-safe Core-1 write + read-back verification), 32-entry SRAM Event/Error Log (`event_log.{h,c}`), Hardware Mute Relay supervisor (`GPIO 12`, 300 ms lock delay + auto-mute on signal loss), Power-On Self-Test (TCXO, OLED, ADC2 pot spread), 3 s boot-button Factory Reset, RP2350 Hardware Watchdog, and division-by-zero guards.
- **Dynamic Pico 2 Pinout Menu:** Added 4-page live `Pinout P01-40` OLED view and `pinout` CLI command showing physical Pico 2 pin numbers (`P01–P40`) and active signals; unified all `TDA1541A` labels to `TDA1541`.

### 2026-12-08
- **TDA1387 Dual-Mono Balanced I²S (`tda1387`):** Replaced `TDA1541 I2S` with 2-pin Balanced I²S (`+L/!L` on `GPIO 6`, `+R/!R` on `GPIO 7`) running full `8× OSR` (`352.8 / 384 kHz`, `BCK ≤ 12.29 MHz`).
- **Low-Latency & Dual-TCXO Architecture:** Implemented `< 4 ms` end-to-end latency, 44.1–192 kHz Auto-Fs (`PIO2 SM1`), Dual-TCXO break-before-make control, 10 kΩ linear `ADC2` volume pot with 3-point calibration, and `GPIO_PINOUT.md`.

---

## License & Copyright

**Copyright © 2026 Markus Weissenböck. All Rights Reserved.**

This project is licensed for **private, non-commercial use only**. Commercial use or redistribution requires prior written permission from the author. See [`LICENSE`](LICENSE) for full terms.
