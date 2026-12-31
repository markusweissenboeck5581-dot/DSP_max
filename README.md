# DSPMax (PMD100-Edition)

**Standalone fixed-point Stereo Digital Audio Filter, Oversampler & Multi-DAC Engine for Raspberry Pi Pico 2 (RP2350)**

DSPMax is a real-time, ultra-low-latency (`< 4 ms`) digital audio processor inspired by classic and modern reference digital filters (**PMD100**, **YSF210B**, **AK4191EQ**, **ES9039PRO**, and **Sony CXD1244S**). Running at **512.0 MHz** (`1.50 V`, `QSPI /7 = 73.1 MHz`, `307.2 MHz @ 1.20 V` watchdog-safe fallback) on the RP2350 dual-core Cortex-M33 from its standard **12 MHz XOSC**, all real-time DSP, filter tables, and DMA handlers execute 100% from SRAM (`PICO_DOUBLE_IN_RAM=1`).

---

## Key Features

- **Fixed-point FIR Engine:** 3 selectable profiles and up to four stages (351, 51, 35 and 15 taps), dual-core parallel processing (Core 0 = Left, Core 1 = Right).
- **Configurable latency** via Clocking → Latency. The default manual target remains 64 stereo frames. The controller accounts for the rate, FIR, packed output format and TX depth.
- **S/PDIF RX** on GP7 (PIO2 SM3) accepts stereo linear PCM at 44.1 or 48 kHz only, up to 24 bits. Use `input spdif` and enable Auto-Fs or match the output rate manually. Other rates, non-audio and invalid frames stay muted. The display reports WAIT (acquisition/prefill), RATE (timing or rate mismatch), DATA (non-PCM), INVL, PAR, SYNC, OVER or FAIL. UART status includes receive errors. Hardware qualification is pending.
- **6 I²S Input Sample Rates & Auto-Detection:** `44.1 / 48 / 88.2 / 96 / 176.4 / 192 kHz` with hardware `LRCLK` period measurement (`PIO2 SM1`) and adaptive oversampling (`16× / 8× / 4× / 2× / 1× NOS`) within the selected DAC profile limit.
- **Clocking** offers synchronous word timing from the existing GP20 MCLK or the 64× I²S BCLK on GP11. Select `INT PLL` for asynchronous FIFO tracking. See the [clock and measurement plan](measurements/Taktarchitektur.md).
- **DAC Type** offers 22 named profiles plus Manual access to the 17 existing output modes. Profiles select the wire format, latch timing and output-rate ceiling. DSP precision can be reduced independently.
- **64-bit Perceptual Volume & Hard-Wired `-4.0 dB` ISO Headroom:** Selectable volume taper curves (**Perceptual $C^\infty$ / Logarithmic dB / Linear**), configurable gain smoother ramp (`12 / 25 / 50 ms`), instant `-20 dB` Studio Dim, and dedicated **Volume** OLED menu (confirmed rotary encoder level adjustment + **Encoder-only** vs. **Pot+Encoder** source toggle). The **10 kΩ linear potentiometer (`ADC2`)** uses 3-point calibration (`min / max / mid → gamma`) and an **adaptive cascaded 2nd-order low-pass filter** (steep damping below `< 1%` delta to suppress floating/open-wiper display jitter, fast tracking for `≥ 1%` turns), with automatic `-4.0 dB` intersample-over headroom during oversampling (`0.0 dB` headroom attenuation in `1× NOS`).
- **TPDF Dither & 0/1st/2nd-Order Noise Shaper:** Lee-damped 2nd-order NTF (`c1 = 1.60, c2 = -0.70`) with mandatory pre-quantizer TPDF dither and automatic bypass in `1× NOS`.
- **Dual DEM clock** on GP8/9 (SLOW, 2 mA) counts rising I²S BCLK edges on GP11 (64 per stereo frame). The selected word reference qualifies startup. Without BCLK the outputs stop toggling. The 2×, 4× and 8× modes divide BCLK by 32, 16 and 8. At 6× the half-period sequence is 5, 6, 5, 5, 6, 5 BCLK cycles. Optional spread varies integer counts in six-half-period patterns. The sweep shifts down at the highest ratio. Rate changes clamp the saved selection in RAM to 8×, 4× or 2× for base, double or quad rates.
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
                                         └──► Ping-Pong TX DMA ──► PIO1 SM0 (+ SM1 if needed) ──► DAC
```

---

## Filter profiles

The OLED and UART offer three FIR profiles. Stage 1 uses Q3.29 samples,
Q2.30 coefficients and 64-bit accumulators. The tap count describes the
first stage only. The table covers the standard path.

| Menu | UART | Taps | MACs per input sample per channel | When to use it |
| --- | --- | ---: | ---: | --- |
| 1 | `filter reference` | 351 / 255 | 88 / 64 | Default. Symmetric linear phase for constant group delay. |
| 2 | `filter audiophile` | 224 / 96 | 224 / 96 | Minimum-phase design for an early impulse peak with frequency-dependent delay. |
| 3 | `filter legacy` | 75 / 95 / 171 | 19 / 24 / 43 | DAC-specific linear phase. |

Reference uses 351 taps from 4× and 255 at 2×. Audiophile uses 224 taps from 8× and 96 at 2×/4×.

**176.4 and 192 kHz at 4×** use a separate design. The wider transition above the audio band permits shorter filters. Stage 1 uses 55 taps for Reference, 40 for Audiophile and 47 for Legacy. Legacy here is a rate-specific variant, not the original 171-tap response. All three use a 23-tap second stage. The release host impulse test covers 0–20 kHz and the corresponding first and second image bands at 125 Hz spacing. It does not certify the entire ultrasonic range or analog output. At these input rates only the Burr-Brown family permits 4×. Other formats permit up to 2×. The fast 4× implementation processes a full block per channel and specializes the quantization loop by order. The host test compares its samples and channel state against the scalar implementation. At 1× noise shaping is bypassed. At 2× and 4× orders 0–5 are selectable, with TPDF forced from order 2.

At 44.1 kHz the target passband ends at 20 kHz and the first image starts
at 24.1 kHz. The longer Reference filter adds 24 input samples of delay.
Legacy UART names `sharp` and `min_sharp` still select the corresponding profiles.

Use `osr 1` for NOS. The FIR selection is remembered until oversampling resumes.
Volume and quantization still apply. Legacy NOS settings select 1x and retain
Reference for subsequent oversampling. Retired profiles including Slow fall back to Reference.
The firmware does not rewrite saved settings until you issue `save`.
The Reference profile uses Kaiser-windowed half-band stages tuned for >150 dB
Q3.29 image rejection at standard 4×/8× up to 96 kHz (Stage 1: 351 taps / β = 17.0, Stage 2: 51 taps / β = 17.5,
Stage 3: 35 taps / β = 17.0; >162 dB coefficient stopband) and >145 dB at 2× (Stage 1: 255 taps / β = 15.0).
Retired FIR designs are compiled only by historical host tests using
`DSPMAX_TEST_LEGACY_FIR`. Firmware builds initialize the three profiles and rate-specific coefficient sets. The latency display uses
(N-1)/2 samples at each linear stage's output rate. For Audiophile,
it uses the impulse peak (2 input frames in the 176.4/192 kHz 4× path, otherwise 2.5).
Actual minimum-phase group delay varies with frequency.

---

## DAC Type and PIO1 clocking

Press the encoder on **DAC Type → Type**, scroll and press again to apply. Long press cancels. Selecting a chip retains compatible balanced wiring, selects native DSP precision and clamps excessive OSR. It leaves the filter, dither and noise shaper alone. **Save Config** persists the selection. Old records start in Manual with their original wiring and DSP precision. Manual BB20/24 also use the corrected PCM timing.

| Profile or UART token | Wire format | Board ceiling (kHz) |
|---|---|---:|
| pcm56 | 16-bit parallel L/R serial streams | 384 |
| pcm58, pcm61 | 18-bit parallel L/R serial streams | 768 |
| pcm1702, pcm1704 | 20 / 24 bits, selectable BCK | 768 |
| ad1860, ad1864, ad1865 | 18 bits, AD latch pulse | 384 |
| ad1862 | 20 bits, AD latch pulse | 384 |
| ad1852 | I²S, 24 bits in 32-bit slots | 192 |
| tda1387 | I²S, 16 bits | 192 |
| tda1541 | Simultaneous, 16-bit offset binary | 192 |
| tda1541a | Simultaneous, 16-bit offset binary | 192 (384 EXP with GP11 or GP20) |
| tda1540 | Simultaneous, 14-bit offset binary | 192 |
| i2s16, i2s24 | Generic Philips I²S, 16 / 32-bit slots | 384 |

The TDA1541A profile normally stays at or below 192 kHz. With BCLK Sync or external MCLK configured, **DAC Options → OSR → 8x EXP** or `osr 8` selects 352.8/384 kHz at 44.1/48 kHz input. At double and quad input rates the same experiment is labelled **4x EXP** and **2x EXP**. This applies to single-ended and Balanced wiring. Selecting the profile alone leaves EXP off. Auto-Fs tracks the selected output range across sample rate changes. Select a lower OSR or switch to INT PLL to exit EXP.

**Experimental operation exceeds the [Philips 200 kHz LE limit, pp. 6–7](https://www.audiodesignguide.com/DacNoOverSampling/TDA1541A.pdf#page=6)** even though the calculated BCK stays below 6.4 MHz. Check BCK, LE and both data polarities at the DAC pins before evaluating the analog output. Manual mode bypasses chip-specific limits.

The PCM1704 profile uses GP16/17 only. Use the DAC's hardware inversion option for the opposite polarity. Firmware rejects `dac pcm1704 bal` and loads older PCM1704 balanced settings as normal wiring. Balanced and DEM require a configured GP11 or GP20 reference in I²S slave mode. The !BCLK and !MCLK warnings indicate missing qualification. Options remain editable while waiting. Manual modes cannot enable Balanced. Spread requires active DEM. Losing lock suspends output until requalification. Selecting INT PLL clears Balanced and DEM. A temporary input switch restores the synchronized settings on return to I²S if the profile is unchanged.

Use `dac pcm1702 bal` with either sync source selected, `dac pcm1704 stopped` in INT PLL mode or `dac ad1865`. UART selects normal wiring unless `bal` is present. For TDA1387 dual mono use `dac tda1387 bal`. Manual commands such as `dac bb20` and `dac tda1541_staggered` bypass chip-specific limits. Manual Balanced commands such as `dac bb20_bal` are rejected. Check hardware wiring before changing profiles.

In INT PLL mode, PCM1702/1704 **Auto** selects **Stopped**. LE/WCLK stays low during the pause and the first two bits. **Continuous** skips the pause on both state machines. At 768 kHz the nominal active BCK is 18.432 / 20.736 MHz stopped (48 / 54 PIO cycles), or 15.360 / 18.432 MHz continuous (40 / 48 cycles). 16/18-bit frames use 40 cycles. AD186x ends its latch pulse before the MSB. For AD1864/65 wire both latch inputs to GP15. At 512 MHz the 44.1 kHz family uses a common nominal Q8 period of 371520 at 352.8 kHz. Fractional division and ASYNC tracking affect individual edges.

AD1852 requires the hardware I²S mode, synchronous MCLK and matching interpolation pins or register settings for the actual output rate. Firmware does not program the chip or change those pins. Verify the mode after each rate change. The board limits are design targets. Scope BCK, LE/WS, L/R and inverted data at the DAC under full load before hardware qualification. Compare both clock modes at equal gain with an analog analyzer.

---

## Hardware Pinout Summary (Raspberry Pi Pico 2 / RP2350)

All signals are **3.3 V logic only**. See [`GPIO_PINOUT.md`](GPIO_PINOUT.md) for the complete pin-by-pin table, PIO assignment, and hardware recommendations.

| Function | GPIOs | Details |
| :--- | :--- | :--- |
| **I²S Slave Input** | `GPIO 10, 11, 12` | `DATA`, `BCK`, `LRCLK` (`PIO0 SM0` + `PIO2 SM1` Auto-Fs) |
| **S/PDIF Input** | `GPIO 7` | 3.3 V optical receiver, PCM 44.1/48 kHz (PIO2 SM3) |
| **DAC Output (`PIO1`)** | `GPIO 16, 17, 14, 15` | `DOL/DATA_L+`, `DOR/DATA_R+`, `BCKO/CL`, `WCKO/WS/LE` |
| **DAC Balanced `!DATA`** | `GPIO 18, 19` | `!DATA_L`, `!DATA_R` (PIO1 SM0 or SM1 with GPIO inversion for four-wire Balanced modes, `LOW` otherwise) |
| **Dual-TCXO & MCLK** | `GPIO 21, 22, 20, 13` | `OE_44K` (`21`), `OE_48K` (`22`), `GPIN0` (`20`, 3.3 V TTL), `MCLK_OUT` (`13`) |
| **Dual DEM Clock** | `GPIO 8, 9` | `DEM1`, `DEM2` (`PIO1 SM3`, permanently `SLOW` slew / `2 mA`) |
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
  - **DAC Type → Manual** exposes I²S slot width, Burr-Brown word width, TDA1541 SIM/STAG and TDA1540. **DSP bits** changes quantization without changing wire width. TDA1540 is fixed at 14 bits.
  - **Balanced** switches output wiring and preserves DSP resolution. It is unavailable for TDA1541 STAG. **Audio Opts → L/R Trim** adjusts relative channel levels. Numbered UART DAC and bit selections remain unchanged.
  - DAC Options hides FIR and noise shaping at 1×. Pot filtering requires the potentiometer. Clocking shows VCXO bandwidth for asynchronous external inputs, the FIFO target in Manual latency and GP13 only for Manual or MCLK-capable profiles. Only sine and square waves offer frequency and frequency presets.
  - Input, filter, oversampling and slew lists open at the active setting. Sample rate and DEM mode each occupy one row in their parent menu. The encoder only offers supported DAC widths and oversampling factors and limits S/PDIF to 44.1/48 kHz.
  - Save Config and information pages remain direct actions. UART commands and the optional potentiometer remain independent of menu previews.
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
clk    src <int | bclk | extmclk> | clk bw <slow | normal | fast>
clk    mclk <on | off> | clk fifo <64 | 128 | 256 | 512 | 768 | 1024 | 2048>
clk    profile <0..4>
vol    <0..100 | -80..0dB | max | dim | mute> | vol curve <perc|log|lin>
vol    pot <on|off> | vol filter <steep|med|off> | vol ramp <12|25|50>
pot    <status | cal min | cal max | cal mid | cal reset>
mute   <on | off>
diag   <on | off>
gen    <off | sine | sweep | white | impulse | square | imd | jtest>
gen    freq <Hz> | gen level <dBFS> | gen ch <both | left | right | invert>
```

---

## Clock reference and DAC timing

The factory profile remains PCM1704 with I²S slave, Auto-Fs and GP20. Select a named multibit DAC without an MCLK input to access **Clocking → Source** on I²S. Save Config persists the active configuration.

| Source | UART | Behavior |
|---|---|---|
| BCLK Sync | `clk src bclk` | Continuous GP11 clocks, two 32-bit slots. SM2 aligns once to falling LRCLK on GP12 and counts 64/OSR BCLK pulses per DAC word. GP20 is unused. |
| ext MCLK | `clk src extmclk` | GP20 supplies 22.5792 or 24.576 MHz, synchronous with the I²S stream. The legacy `york` alias remains valid. |
| INT PLL | `clk src int` | Soft-VCXO tracks I²S or S/PDIF. The generator runs locally. GP13 is optional for Manual and DACs with MCLK input. |

Both sync paths require complete I²S frames before TX starts. Auto-Fs preserves the selected output multiple of 44.1/48 kHz within the DAC limit, including explicit NOS. A sustained shift of 12 or more RX frames over four consecutive TX refills drops the relay and starts requalification. UART `status` reports cumulative sync drift trips. The measurement uses buffer occupancy, so delayed refills can also cause trips.

The standard build keeps GP21/22 LOW. Only boards with exclusive local oscillator wiring may use the separate `DSPMAX_LOCAL_TCXO=ON` build option. This enables the matching OE in GP20 mode. The upstream I²S source must share that reference. Legacy AUTO and EXT TCXO selections load as INT PLL. Old fixed-divider SYNC loads as ASYNC. The old clock commands are rejected.

### Integer BCK timing with GP11 or GP20

PIO1 SM2 signals each word via IRQ 4. SM0 runs at `clk_sys` with divider 1 for PCM56/58/61/63/1700/1702/1704, AD1856/1860/1861/1862/1864/1865, TDA1540 and TDA1541(A) Simultaneous. Each BCK half-period uses a fixed integer number of cycles. BCK pauses between words. PCM1704 retains its dedicated 24-bit program at 705.6/768 kHz. AD1862 is limited to 384 kHz for latch margin. DEM continues to count the incoming BCLK on GP11.

| Profile | Input and OSR | Active BCK at nominal external-mode core clock | Pulses per word |
|---|---|---|---|
| PCM1702 | 44.1 / 48 kHz ×16 | 15.875 / 16 MHz | 20 |
| PCM58 | 44.1 / 48 kHz ×16 | 15.875 / 15 MHz | 18 |
| TDA1541(A) | 44.1 / 48 kHz ×4 | 3.96875 / 4 MHz | 16 |
| TDA1541A EXP | 44.1 / 48 kHz ×8 | 6.350 / 6.316 MHz | 16 |

These figures assume 508 / 480 MHz respectively. The UART status shows the calculated active BCK. Sampling either reference still quantizes word starts to the system clock. Actual jitter and pin skew require measurements at the DAC.

## DAC output protection

Each active TX lane chains to one prepared buffer. The return link stays disabled until Core 0 finishes refilling the previous buffer and publishes its read addresses. A completion during refill trips fault 4. In the integer BCK program, one DMA lane feeds SM0, which writes all four Balanced data pins in one instruction. Other four-wire Balanced programs use two DMA lanes reading the same data. GPIO 18/19 invert the second pair in both cases. Two-wire Balanced I²S keeps its in-frame polarity encoding.

All three volume curves are initialized in SRAM before audio starts. Switching curves selects an existing gain and dB table with the block configuration. If Core 1 misses its deadline, HDCD status uses only the left decoder until the right decoder is available and any requested reset has been applied.

UART `perf` also prints the last eight TX observations, newest first. These survive TX recovery and performance counter resets until reboot. Time is microseconds since boot. Reason 0 means a common stall below the shutdown threshold. Other codes match the fault table. `stallSM` is the stalled state-machine mask, `slot` the expected completion, `left` the remaining positive/inverse DMA word counts (zero for a disabled inverse channel), and `age` the microseconds since last progress (modulo 2^32). `ui` indicates UI dispatch/render at observation time when performance diagnostics are enabled. These are observations of sticky flags, not a count of individual missed clocks.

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
| 6 | Three common TX stall observations spanning less than 100 ms (sliding window) |
| 7 | No complete TX block available for the next DMA slot |
| 8 | Sustained DSP overload. Each fill taking ≥92% of its nominal period adds two points and a shorter fill removes one. At 32 points the relay drops and TX stops. |

An isolated common stall increments diagnostics without forcing a relay cycle. These counters do not measure analog output quality.

## Latency & RP2350 Resource Budget

Select a profile in Clocking → Latency or use `clk profile N`. Choosing a manual FIFO value returns to profile 0. Use the existing save action for persistence. V4 reads V1–V3 and keeps V3 latency settings. The ARM configuration remains 40 bytes.

| N | Profile | Model limit | Input frames/block | Requested RX | Target TX duration |
|---|---|---|---|---|---|
| 0 | Manual | 20 ms | 2–8 | 64–2048 frames | 2 blocks |
| 1 | Ultra | 4 ms | 2–8 | 64 frames | 2 blocks |
| 2 | Low | 8 ms | 8 | 4 ms | 1 ms |
| 3 | Reference | 15 ms | 16 | 8 ms | 3 ms |
| 4 | Maximum | 20 ms | 16 | 12 ms | 4 ms |

Profiles 0–1 use the original direct refill path. Profiles 2–4 use a 32 KiB packed TX pool including the two DMA-owned slots. The highest-priority handler publishes completed buffers and arms only ready buffers. A lower-priority software interrupt runs the parallel DSP job and publishes the refill after packing. Empty queues mute and enter bounded recovery. The ASYNC feedback interval changes from 16 to 32 or 64 input frames with deeper buffers. The synchronous modes bypass FIFO trim.

The RX target is limited to 2048 frames and reduced if necessary to fit the budget after filter delay, queue, PIO and block margins. Use `status` for the effective target, total TX slots, minimum ready blocks before handoff and cumulative starvation events. The latency display estimates digital streaming delay from the current FIFO fill. The generator bypasses RX. Startup, relay qualification and external converters are excluded. Minimum-phase delay is an estimate. A physical latency guarantee needs independent measurement.

In `perf`, IRQ_TOTAL measures the DMA handler. In queued profiles BLOCK_FILL measures the DSP producer, which is also checked against the block deadline. DMA may preempt the producer. Do not equate IRQ_TOTAL alone with CPU load. The low-water mark restarts with each TX configuration.

### Muted bench

The 512 MHz diagnostic build supports a one-shot SWD matrix. **Disconnect all drivers from GP10–12 before arming.** The fixture briefly drives the I²S input pads with PIO0 SM2 and an additional DMA channel. It loops five stereo frames containing complementary 32-bit words. The normal PIO receiver, RX DMA and both cores remain in the path. Frames are checked before crossfeed. The nominal source rate is 192 kHz (512 MHz / 20.83203125 / 128). It shares the system clock and cannot qualify an asynchronous external transmitter.

Write `0x49325331` to `lab_drive_key` followed by `0x44535039` to `lab_request` only with the pins free. Leave SWD disconnected while running. The fixture forces the relay low, disables Auto-Fs during the matrix, restores the configuration and releases the pins on completion. Read `lab_result[0]` (3 complete, 4 rejected, 5 setup failure, 6 OSR failure) and `lab_rows` after completion. A completed run can include failing rows. See `src/lab_matrix.h` for row order and counters.

- **SRAM:** use the release linker map from `__end__` to `__HeapLimit` for the remaining contiguous space before dynamic allocation. Each core has a separate 4 KiB stack.
- **System Clock:** `512.0 MHz` (`1536 MHz VCO / 3`, `VREG 1.50 V`), **QSPI Flash Clock:** `73.1 MHz` (`PICO_FLASH_SPI_CLKDIV=7`). Automatic watchdog-safe fallback: `307.2 MHz` (`1536 MHz / 5`, `VREG 1.20 V`, `CLKDIV=4`).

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
│   ├── bclk_frame.pio         # PIO1 SM2: GP11 pulse count after LRCLK alignment
│   ├── dac_out_slow.pio       # PCM56/1700 integer BCK timing
│   ├── dac_out_burst.pio      # PIO1 SM0: fixed BCK half-periods, optional four-wire output
│   ├── dac_out_york.pio       # PIO1 SM2: GP20 counter, SM0: fast PCM1704
│   ├── dac_out_burrbrown.pio  # PIO1 SM0: 24/20/18/16-bit Right-Justified (60/40 cyc)
│   ├── dac_out_tda1387_bal.pio# PIO1 SM0: TDA1387 Dual-Mono Balanced I2S (64 cyc, 2-pin)
│   ├── dac_out_tda_sim.pio    # PIO1 SM0: 16/14-bit Offset Binary Simultaneous (40/32 cyc)
│   ├── dac_out_tda_sim_bal_n.pio # PIO1 SM1: Lock-step inverted !DATA_L/!DATA_R
│   ├── dac_out_tda1541_staggered.pio # PIO1 SM0: Sony CXD1244S 8Fs Staggered I2S (32 cyc)
│   ├── dem_clk_out.pio        # PIO1 SM3: Dual DEM clock (fixed SLOW / 2 mA)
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
