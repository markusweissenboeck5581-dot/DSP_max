# DSPMax (PMD100-Edition)

**Standalone fixed-point Stereo Digital Audio Filter, Oversampler & Multi-DAC Engine for Raspberry Pi Pico 2 (RP2350)**

DSPMax is a real-time, ultra-low-latency (`< 4 ms`) digital audio processor inspired by classic and modern reference digital filters (**PMD100**, **YSF210B**, **AK4191EQ**, **ES9039PRO**, and **Sony CXD1244S**). Running at **512.0 MHz** (`1.50 V`, `QSPI /7 = 73.1 MHz`, `307.2 MHz @ 1.20 V` watchdog-safe fallback) on the RP2350 dual-core Cortex-M33 from its standard **12 MHz XOSC**, all real-time DSP, filter tables, and DMA handlers execute 100% from SRAM (`PICO_DOUBLE_IN_RAM=1`).

---

## Key Features

- **Fixed-point 3-Stage FIR Engine:** 2 selectable filter profiles (up to 351 taps in Stage 1 + 51-tap Stage 2 + 35-tap Stage 3), dual-core parallel processing (Core 0 = Left, Core 1 = Right).
- **Configurable De-Jittering RX FIFO (`< 4 ms` to `48 ms`):** 32 KB hardware-aligned SRAM ring buffer (`4096` stereo frames) with live-selectable target depth (`64 / 128 / 256 / 1024 / 2048` frames). Default `64` frames keeps total input-to-DAC latency between **0.73 ms (192 kHz)** and **3.83 ms (44.1 kHz, 351-tap Reference)**.
- **S/PDIF RX** on GP7 (PIO2 SM3) accepts stereo linear PCM at 44.1 or 48 kHz only, up to 24 bits. Use `input spdif` and enable Auto-Fs or match the output rate manually. Other rates, non-audio and invalid frames stay muted. The display reports WAIT (acquisition/prefill), RATE (timing or rate mismatch), DATA (non-PCM), INVL, PAR, SYNC, OVER or FAIL. UART status includes receive errors. Hardware qualification is pending.
- **6 I²S Input Sample Rates & Auto-Detection:** `44.1 / 48 / 88.2 / 96 / 176.4 / 192 kHz` with hardware `LRCLK` period measurement (`PIO2 SM1`) and adaptive oversampling (`8× / 4× / 2× / 1× NOS`) targeting `352.8 / 384 kHz`.
- **Flexible Clocking (`INT PLL` Default / `AUTO` / `EXT TCXO`):** Defaults to internal **12 MHz XOSC → 512 MHz** PLL + Soft-VCXO (zero external oscillators required). Optional Dual-TCXO (`22.5792 / 24.5760 MHz`, break-before-make OE, hardware `FC0` verification on `GPIN0`, hardware `clk_gpout0 = GPIN0/2` MCLK) remains selectable via menu/CLI, along with VCXO bandwidth (`Slow / Normal / Fast`) and switchable `MCLK` output (`GPIO 13`).
- **9 Live-Selectable DAC Output Formats:** Burr-Brown 24/20/18/16-bit Right-Justified, Philips TDA1387 Dual-Mono Balanced I²S (`+L/!L` on `GP16`, `+R/!R` on `GP17`, up to 8× OSR), Philips TDA1541 (Simultaneous, Dual-Mono Balanced `DATA` & `!DATA`, Sony CXD1244S Overlap-Staggered 8Fs), and Philips TDA1540 (14-bit Simultaneous) with exact integer PIO dividers and atomic cross-PIO sync (`PIO0–PIO2`).
- **64-bit Perceptual Volume & Hard-Wired `-4.0 dB` ISO Headroom:** Selectable volume taper curves (**Perceptual $C^\infty$ / Logarithmic dB / Linear**), configurable gain smoother ramp (`12 / 25 / 50 ms`), instant `-20 dB` Studio Dim, and dedicated **Volume** OLED menu (confirmed rotary encoder level adjustment + **Encoder-only** vs. **Pot+Encoder** source toggle). The **10 kΩ linear potentiometer (`ADC2`)** uses 3-point calibration (`min / max / mid → gamma`) and an **adaptive cascaded 2nd-order low-pass filter** (steep damping below `< 1%` delta to suppress floating/open-wiper display jitter, fast tracking for `≥ 1%` turns), with automatic `-4.0 dB` intersample-over headroom during oversampling (`0.0 dB` headroom attenuation in `1× NOS`).
- **TPDF Dither & 0/1st/2nd-Order Noise Shaper:** Lee-damped 2nd-order NTF (`c1 = 1.60, c2 = -0.70`) with mandatory pre-quantizer TPDF dither and automatic bypass in `1× NOS`.
- **Dual DEM Clock Oscillator:** Synchronized outputs (`GPIO 8/9`, permanently locked to `SLOW` slew / `2 mA` drive) at `1/8, 1/4, 1/2, 1×, 2×, 3× Fs` plus optional **Spread-DEM** (`±10 Hz` `SIN` / `COS` modulation).
- **SSD1322 spectrum:** 56 logarithmic stereo bars from 20 Hz to half the input rate on INPUT and half the oversampled DAC rate on OUTPUT. A 512-point Hann FFT combines multiple filtered rates. Allow 0.34–0.37 seconds for the lowest frequencies after a page, source or rate change. The display is a level indicator, not a calibrated measurement instrument.
- **Integrated Signal Generator:** `sine`, `sweep`, `white`, `impulse`, `square`, `imd` (CCIF 19+20 kHz), and `jtest` injected directly after the input stage. Generated at the current input sample rate before oversampling, using floating-point phase and 32-bit PCM. Initial settings are off, 1 kHz, -3 dBFS and both channels.
- **Trouble-Free Setup & Diagnostics:** Persistent CRC32 Flash config store (`save` / `factory` + 3 s boot-button reset), 32-entry SRAM Event/Error Log (OLED viewer + `!` alert indicator + `log` CLI), Power-On Self-Test (TCXO, OLED, Pot), Hardware Mute Relay supervisor (`GPIO 2`, 300 ms lock delay + instant drop on signal loss), RP2350 Hardware Watchdog, on-board LED CPU-load heartbeat (`GPIO 25`: `0–10%` every 2 s, `<50%` every 1 s, `≥50%` 3×/s), and a dynamic **5-page Pico 2 Pinout menu (`P01–P40` + `GP0–GP28`)**.
- **Standalone English UI + USART CLI:** **SSD1309** (128×64 I²C) or **SSD1322** (256×64 3-wire SPI, native 5×7 glyphs and grayscale status panels) with always-visible top-right volume readout, rotary encoder with pushbutton (including **Volume** level editing), and synchronized `115200 8N1` USART command-line interface.

---

## Audio Signal Path

```text
I2S Slave RX (PIO0 SM0, 44.1–192 kHz)  ──┐
Internal Signal Generator               ─┼─► 32 KB SRAM De-Jitter Ring (64..2048-Frame Target)
                                         │        │
                                         │        ▼
                                         │   Dual-Core Q3.29 / Q2.30 3-Stage FIR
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

## Filter profiles

The OLED and UART offer two FIR profiles. Stage 1 uses Q3.29 samples,
Q2.30 coefficients and 64-bit accumulators. The tap count describes the
first stage only. Stages 2 and 3 are shared.

| Menu | UART | Taps | MACs per input sample per channel | When to use it |
| --- | --- | ---: | ---: | --- |
| 1 | `filter reference` | 351 / 255 | 88 / 64 | Default. Symmetric linear phase for constant group delay. |
| 2 | `filter audiophile` | 224 / 96 | 224 / 96 | Minimum-phase design for an early impulse peak with frequency-dependent delay. |

For `Reference`, the first number applies to 4× and 8× (44.1–96 kHz) and the second to 2× (176.4/192 kHz).
For `Audiophile`, the first number applies to 8× (44.1/48 kHz) and the second to 2×/4×.
At 44.1 kHz the target passband ends at 20 kHz and the first image starts
at 24.1 kHz. The longer Reference filter adds 24 input samples of delay.
Legacy UART names `sharp` and `min_sharp` still select the corresponding profiles.

Use `osr 1` for NOS. The FIR selection is remembered until oversampling resumes.
Volume and quantization still apply. Legacy NOS settings select 1x and retain
Reference for subsequent oversampling. Retired profiles including Slow fall back to Reference.
The firmware does not rewrite saved settings until you issue `save`.
The Reference profile uses Kaiser-windowed half-band stages tuned for >150 dB
Q3.29 image rejection at 4×/8× (Stage 1: 351 taps / β = 17.0, Stage 2: 51 taps / β = 17.5,
Stage 3: 35 taps / β = 17.0; >162 dB coefficient stopband) and >145 dB at 2× (Stage 1: 255 taps / β = 15.0).
Retired FIR designs are compiled only by historical host tests using
`DSPMAX_TEST_LEGACY_FIR`. Firmware builds initialize only the two active
profiles and the two shared half-band stages. The latency display uses
(N-1)/2 samples at each linear stage's output rate. For Audiophile,
it estimates stage 1 timing from the impulse peak at 2.5 input frames.
Actual minimum-phase group delay varies with frequency.

---

## Supported DAC Output Formats (`PIO1` @ 381 MHz)

| # | CLI Name | Format | Word Width | Cycles/Sample | Div @ 352.8k (`44.1k` fam.) | Ideal / 16.8 Div @ 384k (`48k` fam.) | Notes |
| :-: | :--- | :--- | :---: | :---: | :---: | :---: | :--- |
| 1 | `bb24` | Burr-Brown Right-Justified | 24-bit | **60** (`48+12`) | **18** (`1080` clk) | `16.5365` → `16.5352` (`+78.8 ppm`) | PCM1704 |
| 2 | `bb20` | Burr-Brown Right-Justified | 20-bit | **60** (`40+20`) | **18** (`1080` clk) | `16.5365` → `16.5352` (`+78.8 ppm`) | PCM1702 / PCM63 |
| 3 | `bb18` | Burr-Brown Right-Justified | 18-bit | 40 (`36+4`) | **27** (`1080` clk) | `24.8047` → `24.8047` (`0.0 ppm`) | AD1865 / PCM1701 |
| 4 | `bb16` | Burr-Brown Right-Justified | 16-bit | 40 (`32+8`) | **27** (`1080` clk) | `24.8047` → `24.8047` (`0.0 ppm`) | PCM56 / PCM58 |
| 5 | `tda1387` | TDA1387 Dual-Mono Balanced I²S | 16-bit | 64 | **16.875** (`1080` clk) | `15.5029` → `15.5039` (`-63.0 ppm`) | 2× TDA1387 (`+L/!L` GP16, `+R/!R` GP17, ≤ 18.4 MHz) |
| 6 | `tda1541_sim` | TDA1541 Simultaneous (OB) | 16-bit | 40 (`32+8`) | **27** (`1080` clk) | `24.8047` → `24.8047` (`0.0 ppm`) | Offset Binary, `LE` latch |
| 7 | `tda1541_bal` | TDA1541 Dual-Mono Balanced | 16-bit | 40 (`32+8`) | **27** (`1080` clk) | `24.8047` → `24.8047` (`0.0 ppm`) | `DATA_L/R+` (SM0) + `!DATA_L/R` (SM1) lock-step |
| 8 | `tda1540` | TDA1540 Simultaneous (OB) | 14-bit | 32 (`28+4`) | **33.75** (`1080` clk) | `31.0059` → `31.0078` (`-63.0 ppm`) | 2× Mono chips, 14-bit Offset Binary |
| 9 | `tda1541_staggered` | Sony CXD1244S Staggered 8Fs | 16-bit | 32 | **33.75** (`1080` clk) | `31.0059` → `31.0078` (`-63.0 ppm`) | 2× TDA1541 Dual-Mono (`BCK = 128× Fs`, `WS = 4× Fs`) |

> **512 MHz Default Coherent Mode (`-1.953 ppm` @ 44.1 kHz):** At the default **512 MHz** system clock, all `44.1 kHz`-family DAC modes and `PIO0` MCLK share the coherent Q8 period `371520` (`1451.25` `clk_sys` cycles/sample @ `352.8 kHz`, **`-1.953 ppm`** offset). The table above shows the optional `381 MHz` profile dividers (`1080` `clk_sys` cycles/sample, `-62.988 ppm`).

---

## Hardware Pinout Summary (Raspberry Pi Pico 2 / RP2350)

All signals are **3.3 V logic only**. See [`GPIO_PINOUT.md`](GPIO_PINOUT.md) for the complete pin-by-pin table, PIO assignment, and hardware recommendations.

| Function | GPIOs | Details |
| :--- | :--- | :--- |
| **I²S Slave Input** | `GPIO 10, 11, 12` | `DATA`, `BCK`, `LRCLK` (`PIO0 SM0` + `PIO2 SM1` Auto-Fs) |
| **S/PDIF Input** | `GPIO 7` | 3.3 V optical receiver, PCM 44.1/48 kHz (PIO2 SM3) |
| **DAC Output (`PIO1`)** | `GPIO 16, 17, 14, 15` | `DOL/DATA_L+`, `DOR/DATA_R+`, `BCKO/CL`, `WCKO/WS/LE` |
| **DAC Balanced `!DATA`** | `GPIO 18, 19` | `!DATA_L`, `!DATA_R` (PIO1 SM1 with GPIO inversion for four-wire Balanced modes, `LOW` otherwise) |
| **Dual-TCXO & MCLK** | `GPIO 21, 22, 20, 13` | `OE_44K` (`21`), `OE_48K` (`22`), `GPIN0` (`20`, 3.3 V TTL), `MCLK_OUT` (`13`) |
| **Dual DEM Clock** | `GPIO 8, 9` | `DEM1`, `DEM2` (`PIO2 SM0`, permanently `SLOW` slew / `2 mA`) |
| **SSD1309 128×64 OLED** | `GPIO 4, 5` | `I2C0 SDA / SCL` (`400 kHz`, address `0x3C`) |
| **SSD1322 256×64 OLED** | `GPIO 4, 5, 6` | SDIN, SCLK, RESET# (CS# and D/C# grounded) |
| **Menu Rotary Encoder** | `GPIO 26, 27, 3` | `A`, `B`, `Pushbutton` (internal pull-ups, active LOW) |
| **Volume Potentiometer** | `GPIO 28` (`ADC2`) | 10 kΩ linear pot (`3V3` / `GND`, 100 nF wiper cap recommended) |
| **USART0 Console** | `GPIO 0, 1` | `TX`, `RX` (`115200 8N1`) |
| **Hardware Mute Relay** | `GPIO 2` (`P04`) | Active-HIGH release (300 ms lock delay, instant drop on mute/loss/flash) |
| **Free / Spare** | `GPIO 6` (`P09`) | SSD1309 only |

---

## Controls & USART CLI

### Hardware Controls
- **Menu Encoder (`GPIO 26/27/3`):**
  - Home screen: turn for immediate volume, press to change pages, hold to open the menu (default 2 seconds).
  - **Display → Menu hold** sets the home-screen hold time from 0.3 to 5.0 seconds in 0.1-second steps. Press to edit, turn to choose, then press to confirm. Use **Save Config** to keep it after restart. Inside the menu, holding for 0.7 seconds still cancels or goes back.
  - Menus scroll vertically. Press a parameter to browse horizontally in its own row. Turn to preview a value and press again to apply. The highlighted value stays centered in the row, with adjacent options shown when space permits. Input, filter, oversampling, slew rate and generator presets use the same inline selection and wrap without a Back row. Hold for 700 ms to cancel or go back. The current value stays active until confirmation, including for ON/OFF options and menu volume.
  - **DAC Mode** groups the 17 output modes by DAC type. Select I2S, BurrBrown, TDA1541 SIM, TDA1541 STAG or TDA1540. **I2S slot** (16/32 bits) or **DAC word** (16/18/20/24 bits for BurrBrown) controls the hardware format. **DSP bits** sets the actual audio resolution up to the format limit (24 bits in a 32-bit I2S slot). Changing type or hardware width resets resolution to the new maximum. TDA1540 is fixed at 14 bits.
  - **Balanced** switches output wiring and preserves DSP resolution. It is unavailable for TDA1541 STAG. **Audio Opts → L/R Trim** adjusts relative channel levels. Numbered UART DAC and bit selections remain unchanged.
  - Input, filter, oversampling and slew lists open at the active setting. Sample rate and DEM mode each occupy one row in their parent menu. The encoder only offers supported DAC widths and oversampling factors and limits S/PDIF to 44.1/48 kHz.
  - Save Config, TCXO rescan and information pages remain direct actions. UART commands and the optional potentiometer remain independent of menu previews.
- **Volume Potentiometer (`GPIO 28 / ADC2`):** Disabled by default (encoder only). Active in `Pot+Enc` mode independently of the current menu, or disabled via the **Volume** menu / CLI (`vol pot off`) for pure encoder control; current dB / `MUTE` level is continuously displayed in the top-right corner of the OLED.

### USART Commands (`115200 8N1`)
```text
menu | back | exit | help | status | pinout | log | save | factory
input  <i2s | spdif | siggen>
filter <reference | audiophile>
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
vol    <0..100 | -80..0dB | max | dim | mute> | vol curve <perc|log|lin>
vol    pot <on|off> | vol filter <steep|med|off> | vol ramp <12|25|50>
pot    <status | cal min | cal max | cal mid | cal reset>
mute   <on | off>
diag   <on | off>
gen    <off | sine | sweep | white | impulse | square | imd | jtest>
gen    freq <Hz> | gen level <dBFS> | gen ch <both | left | right | invert>
```

---

## DAC output protection

Each active TX lane chains to one prepared buffer. The return link stays disabled until Core 0 finishes refilling the previous buffer and publishes its read addresses. A completion during refill trips fault 4. On four-wire Balanced outputs, both DMA lanes read the same data and GPIO 18/19 invert the second pair. Two-wire Balanced I²S keeps its in-frame polarity encoding.

Performance diagnostics v2 report `BAL_ARM` for the inverse DMA address update. With 16× FIR active, Core 0 samples one input frame every 256 processed blocks. The six intervals cover FIR stages 1–4, output gain/phase/de-emphasis and noise shaping with dither and quantization. They include timestamp overhead. A UI stall count indicates where a stall was observed and cannot establish causation.

On 512 MHz diagnostic builds the foreground accepts a one-shot SWD write of `0x44535036` to `lab_request` during an active 44.1 kHz 16× FIR generator session. This holds the relay output low, switches to 48 kHz and NS5, waits one second, resets performance counters and captures 60 seconds in `lab_perf`. Controls pause while the display refreshes. The original rate and shaper are restored before normal relay supervision resumes. Read `lab_result[0]` after the run (3 complete, 4 rejected). A separate `0x44535037` request starts an audible sweep from idle with the configured volume and generator level. Use only after checking output levels and wiring.

Both DAC state machines start together after the active TX FIFOs have filled (up to eight words per path). A missing FIFO fill times out after 1 ms. The foreground supervisor checks for a gap of at least 2 ms between completed blocks. Detection of a stopped stream depends on the foreground polling interval.

The driver opens the mute relay and stops only the DAC state machines on a TX fault. The supervisor reconfigures the output while muted and waits for the existing 300 ms stable-signal delay before relay release. Two automatic retries are available. One second of healthy operation restores the retry budget. A further fault before recovery leaves the output muted until a successful explicit TX reconfiguration, for example a DAC mode change.

The event log reports `TX_RESTART` or `TX_LOCKED` with a numeric reason.

| Code | Reason |
| --- | --- |
| 1 | TX FIFO prefill timeout |
| 2 | No completed block |
| 3 | TX DMA read or write error |
| 4 | Completion for a busy or unexpected DMA slot, or late refill |
| 5 | One-sided Balanced stall or more than two words of DMA skew |
| 6 | Three TX stall observations within 100 ms |

An isolated common stall increments diagnostics without forcing a relay cycle. These counters do not measure analog output quality.

## Latency & RP2350 Resource Budget

| Input Rate | OSR → Output | Estimated Latency (Reference) | Target Clock / CPU Load (`@ 512 MHz`) |
| :--- | :--- | :---: | :---: |
| `44.1 / 48 kHz` | `8×` → `352.8 / 384 kHz` | **3.83 / 3.52 ms** | *Pending HW measurement (+34.4% headroom vs. 381 MHz)* |
| `88.2 / 96 kHz` | `4×` → `352.8 / 384 kHz` | **1.90 / 1.75 ms** | *Pending HW measurement (351-tap Stage 1 + 51-tap Stage 2)* |
| `176.4 / 192 kHz` | `2×` → `352.8 / 384 kHz` | **0.79 / 0.73 ms** | *Pending HW measurement* |

- **Flash:** ~124 KB / 4 MB (~3.0%)
- **SRAM:** ~66 KB `.bss` (~80 KB total incl. stacks) / 520 KB (~15%, >440 KB free)
- **DMA:** 5 / 16 channels · **PIO:** 6 / 12 state machines (SSD1322 adds one DMA channel, one state machine and 16 KiB SRAM) · **System Clock:** `512.0 MHz` (`1536 MHz VCO / 3`, `VREG 1.50 V`), **QSPI Flash Clock:** `73.1 MHz` (`PICO_FLASH_SPI_CLKDIV=7`). Automatic watchdog-safe fallback: `307.2 MHz` (`1536 MHz / 5`, `VREG 1.20 V`, `CLKDIV=4`).

---

## Building & Flashing

### Prerequisites
- **Raspberry Pi Pico SDK 2.3.1** (RP2350 / `PICO_BOARD=pico2`)
- **ARM GNU Toolchain** (`arm-none-eabi-gcc` 15.2+)
- **CMake** (≥ 3.13) & **Ninja**

### Build
```bash
cmake -B build -G Ninja -DPICO_BOARD=pico2 -DCMAKE_BUILD_TYPE=Release
cmake --build build
```

### Flash
**Rewire first.** See [the Pico 2 pinout](GPIO_PINOUT.md). Each Release build produces both images. Choose only the one matching the wired display.

- `build/DSP_max_SSD1309.uf2` for I²C
- `build/DSP_max_SSD1322.uf2` for 3-wire SPI

The old `DSP_max.uf2` is no longer generated. To install, hold BOOTSEL while connecting USB and copy the selected image to the RP2350 drive.

---

## Project Structure

```text
DSP_max/
├── DSP_max.c                  # Hardware init (VREG 1.25V, QMI /5, 381 MHz PLL, 307.2M fallback) & main loop
├── CMakeLists.txt             # Pico SDK 2.3.1 build config (-Wall -Wextra, Flash /5, RAM double/float)
├── GPIO_PINOUT.md             # Complete GPIO, PIO & DAC wiring reference
├── pio/
│   ├── i2s_slave_in.pio       # PIO0 SM0: Philips I2S 64-BCK slave receiver
│   ├── mclk_out.pio           # PIO0 SM1: Fallback 256x Fs_base MCLK generator
│   ├── dac_out_burrbrown.pio  # PIO1 SM0: 24/20/18/16-bit Right-Justified (60/40 cyc)
│   ├── dac_out_tda1387_bal.pio# PIO1 SM0: TDA1387 Dual-Mono Balanced I2S (64 cyc, 2-pin)
│   ├── dac_out_tda_sim.pio    # PIO1 SM0: 16/14-bit Offset Binary Simultaneous (40/32 cyc)
│   ├── dac_out_tda_sim_bal_n.pio # PIO1 SM1: Lock-step inverted !DATA_L/!DATA_R
│   ├── dac_out_tda1541_staggered.pio # PIO1 SM0: Sony CXD1244S 8Fs Staggered I2S (32 cyc)
│   ├── dem_clk_out.pio        # PIO2 SM0: Dual DEM clock (fixed SLOW / 2 mA)
│   └── lrclk_measure.pio      # PIO2 SM1: Hardware LRCLK period meter for Auto-Fs
└── src/
    ├── dspmax_config.h        # Central hardware pinout, enums & default config macro
    ├── audio_engine.{h,c}     # Dual-core streaming, PIO0-PIO2 sync, Auto-Fs, volume & ISO
    ├── audio_dma.{h,c}        # 32 KB (4096-frame) RX ring & guarded ping-pong TX DMA with shared Balanced data
    ├── fir_filter.{h,c}       # Fixed-point 3-stage FIR, volume smoother & noise shaper
    ├── tcxo_ctrl.{h,c}        # Dual-TCXO break-before-make OE, FC0 probe & HW GPOUT0 MCLK
    ├── soft_vcxo.{h,c}        # PI FIFO controller (Slow/Normal/Fast BW) + sync lock
    ├── siggen.{h,c}           # RAM-resident test signal generator
    ├── oled.{h,c}             # Shared monochrome canvas
    ├── ssd1309.c              # I2C display
    ├── ssd1322.c              # 3-wire SPI display
    ├── rotary_encoder.{h,c}   # Gray-code quadrature encoder & pushbutton driver
    ├── volume_pot.{h,c}       # 10k linear ADC2 pot (oversampling, hysteresis, 3-pt cal, POST)
    ├── event_log.{h,c}        # 32-entry RAM-resident Event/Error ring buffer (OLED & UART)
    ├── config_store.{h,c}     # Persistent CRC32 Flash config & pot-calibration store
    ├── uart_parser.{h,c}      # Non-blocking table-driven USART command parser
    └── ui_menu.{h,c}          # Unified OLED, encoder, potentiometer & USART state machine
```

---

## Changelog

### 2026-12-18
- **Signal Generator Menu (`ui_menu.c`):** Renamed `SigGen` to **`Signal Generator`** and reworked it with direct `State (ON/OFF)`, `Wave` cycling, live inline-editable `Freq` (adaptive `10 / 50 / 250 / 500 Hz` steps) & `Level` (`1 dB` steps), `Channel` (`L+R / L / R / L/-R`) cycling, and expanded `SigGen Presets` (`20 Hz..20 kHz`, `0..-90 dBFS`).
- **OLED & Encoder Max Pad Drive/Slew (`DSP_max.c`, `rotary_encoder.c`, `GPIO_PINOUT.md`):** Explicitly forced `GPIO_SLEW_RATE_FAST` and `GPIO_DRIVE_STRENGTH_12MA` on the SSD1309 I²C pins (`GPIO 4/5`) and rotary encoder/button pins (`GPIO 26/27/3`) independently of the `PIO Slew` setting.
- **Pinout Menu & Documentation Update (`ui_menu.{h,c}`, `GPIO_PINOUT.md`):** Expanded the live OLED Pinout viewer from 4 to **5 pages** (`P01–P40`, `GP0–GP28`, internal `GP25` CPU-load LED, `GP2` Mute Relay state, `GP13` MCLK frequency & enable state, `GP21/GP22/GP20` internal PLL vs. external TCXO state, `GP28` pot enable state, power/GND & `25/26` or `26/26` used header IOs), synchronized the UART `pinout` output with live runtime states, and updated `GPIO_PINOUT.md` accordingly.
- **English UI, Volume Menu & Adaptive Potentiometer LPF (`DSP_max.c`, `dspmax_config.h`, `volume_pot.{h,c}`, `audio_engine.{h,c}`, `ui_menu.{h,c}`, `uart_parser.{h,c}`, `event_log.c`):** Translated the entire OLED menu system, boot messages, and USART CLI to English; added an **adaptive cascaded 2nd-order low-pass filter** (`Off / Med / Steep`) on `ADC2` that applies heavy damping below `< 1%` delta and a 4-poll settling gate to stop floating/open-wiper display jitter while staying responsive above `1%`; added a dedicated **`Volume`** OLED menu with inline rotary encoder level control, `-20 dB` Dim toggle, `Pot+Enc` / `Encoder` source selection, `Perc / Log / Lin` taper curves, `Steep / Med / Off` pot filter, and `12 / 25 / 50 ms` gain ramp presets (with matching `vol curve|pot|filter|ramp` CLI commands and Flash config persistence).
- **OLED UI & Encoder Navigation (`rotary_encoder.c`, `ui_menu.{h,c}`):** Reversed rotary encoder quadrature direction (`CW/CCW`), added bidirectional wrap-around navigation across all Status pages (`1/3..3/3`), menus, Pinout, and Events, added **Page 3/3 (RP2350 System Info)** showing live `clk_sys`, `VREG`, QSPI Flash clock, SRAM usage (`/ 520 KB`), CPU load, relay status, and uptime, and removed numeric prefixes from the Main Menu while reordering items by signal flow.
- **381 MHz System Clock Architecture (`DSP_max.c`, `dspmax_config.h`, `CMakeLists.txt`, `audio_engine.c`, `soft_vcxo.{h,c}`, `dac_out_burrbrown.pio`):** Upgraded `clk_sys` to **381 MHz** (`1524 MHz VCO / 4`, `1.25 V VREG`, QSPI Flash `/5` = `76.2 MHz`, `PICO_FLASH_SPI_CLKDIV=5`) with automatic watchdog-safe **307.2 MHz (`1.20 V`, Flash `/4`) fallback** via `watchdog_hw->scratch[0]`. Changed Burr-Brown 20/24-bit PIO cycle count from 50 to **60** (`div = 18` @ 352.8 kHz), locked all `44.1 kHz`-family DAC modes and PIO MCLK to coherent **1080 `clk_sys`/sample** dividers (`-62.988 ppm`), cached Soft-VCXO PIO divider writes, set `INTERNAL` as default clock source, and hardened `audio_engine_flash_guard()` to stop TX DMA & PIOs before flash erase/program.
- **Full Fixed-Point Real-Time DSP Path (`fir_filter.{h,c}`, `audio_engine.c`, `siggen.{h,c}`):** Converted volume smoothing (`Q0.31`), noise shaper & TPDF quantizer (`Q32.32 int64_t`) and `siggen_next_frame()` (`float` hardware FPU) to eliminate all remaining `double` (`__wrap___aeabi_d*`) calls inside `DMA_IRQ_0`, added a Core 1 startup ready handshake with Core 0 fallback, and added live `CPU:%` readout on OLED Home Page 2.
- **1 kHz Timer-IRQ Rotary Encoder (`rotary_encoder.{h,c}`):** Moved quadrature A/B sampling to a 1 kHz RAM-resident repeating timer callback so fast turns never miss detents during ~24 ms I²C OLED page flushes.
- **Fixed DSP IRQ Overload / Watchdog Freeze on SigGen & Active Audio (`fir_filter.{h,c}`):** Switched the real-time 3-stage FIR MAC loops from DCP `double` function calls (~115 µs/block > 90.7 µs budget at 44.1 kHz / 8× OSR `SHARP`, which starved `main()` and triggered a 4 s watchdog reset) to **Q3.29 × Q2.30 → 64-bit `int64_t` (`SMLAL`, 1-cycle MAC, 174 dB internal dynamic range, +12 dB headroom)** while retaining 64-bit `double` boot-time filter design, volume, and noise shaping. Also replaced Flash-resident `floor()` in `dspmax_quantize_dither()` with inline RAM rounding.
- **Fixed SSD1309 OLED Flush Timeout (`ssd1309.c`):** Increased `SSD1309_I2C_TIMEOUT_US` from `2500 µs` to `25000 µs` (a single 129-byte page write at 400 kHz requires ~2.93 ms, causing `ssd1309_flush()` to abort after Page 0 and leave Pages 1–7 showing random GDDRAM) and moved Display ON (`0xAF`) after the initial clear/flush.
- **On-Board LED CPU-Load Indicator (`GPIO 25`):** Added lightweight DSP busy-time measurement in `audio_engine.{h,c}` (1 µs hardware timer, 250 ms window, RAM-resident) and non-blocking on-board LED pulse feedback in `DSP_max.c` (`SLOW` slew / `2 mA`): `0–10%` → every 2 s, `11–49%` → every 1 s, `≥50%` → 3×/s.

### 2026-12-11
- **License & Authorship:** Added `LICENSE` (Copyright © 2026 Markus Weissenböck — All Rights Reserved / Private, Non-Commercial Use Only) and SPDX headers across all `.c`, `.h`, `.pio`, and `CMakeLists.txt` files.
- **Configurable 32 KB De-Jittering RX FIFO:** Upgraded DMA RX ring to 4096 stereo frames (`32 KB`) with live-selectable target depths (`64 / 128 / 256 / 1024 / 2048` frames) in the `Clocking` menu and via `clk fifo <N>`.
- **Optional External TCXOs & New `Clocking` Menu:** Added `AUTO / INT PLL / EXT TCXO` clock source selection, Soft-VCXO bandwidth presets (`Slow / Normal / Fast`), switchable `MCLK` output (`GPIO 13`), and live `TCXO Re-Scan`.
- **Trouble-Free Setup & Hardening:** Added CRC32 Flash config persistence (`config_store.{h,c}`, RAM-safe Core-1 write + read-back verification), 32-entry SRAM Event/Error Log (`event_log.{h,c}`), Hardware Mute Relay supervisor (`GPIO 2`, 300 ms lock delay + auto-mute on signal loss), Power-On Self-Test (TCXO, OLED, ADC2 pot spread), 3 s boot-button Factory Reset, RP2350 Hardware Watchdog, and division-by-zero guards.
- **Dynamic Pico 2 Pinout Menu:** Added 4-page live `Pinout P01-40` OLED view and `pinout` CLI command showing physical Pico 2 pin numbers (`P01–P40`) and active signals; unified all `TDA1541A` labels to `TDA1541`.

### 2026-12-08
- **TDA1387 Dual-Mono Balanced I²S (`tda1387`):** Replaced `TDA1541 I2S` with 2-pin Balanced I²S (`+L/!L` on `GPIO 16`, `+R/!R` on `GPIO 17`) running full `8× OSR` (`352.8 / 384 kHz`, `BCK ≤ 12.29 MHz`).
- **Low-Latency & Dual-TCXO Architecture:** Implemented `< 4 ms` end-to-end latency, 44.1–192 kHz Auto-Fs (`PIO2 SM1`), Dual-TCXO break-before-make control, 10 kΩ linear `ADC2` volume pot with 3-point calibration, and `GPIO_PINOUT.md`.

---

## License & Copyright

**Copyright © 2026 Markus Weissenböck. All Rights Reserved.**

This project is licensed for **private, non-commercial use only**. Commercial use or redistribution requires prior written permission from the author. See [`LICENSE`](LICENSE) for full terms.
