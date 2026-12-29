<!-- SPDX-FileCopyrightText: 2026 Markus Weissenböck -->
<!-- SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial -->

# DSPMax – Verbindliche Test- und Validierungsrichtlinien

Diese Richtlinien sind für **alle zukünftigen Programmieraufträge** im Projekt **DSPMax** verbindlich einzuhalten.

---

## 1. Allgemeine Validierungspflicht

- **Vor und nach jeder Änderung** am produktiven Quellcode müssen **sämtliche vorhandenen automatisierten Tests** ausgeführt werden.
- Ein Programmierauftrag gilt erst dann als erfolgreich abgeschlossen, wenn:
  1. alle relevanten Host-Tests bestanden wurden und
  2. der reguläre **RP2350-Release-Build** erfolgreich durchgeführt wurde.
- Eine reine Syntaxprüfung (`-fsyntax-only`) oder bloße Kompilierung einer Testsuite ersetzt **niemals** deren tatsächliche Ausführung.

---

## 2. Host-Testumgebung

Das Entwicklungssystem nutzt folgende Komponenten:

- **Betriebssystem / IDE:** Windows 11 + Visual Studio Code
- **Target-Build:** Raspberry Pi Pico SDK mit **ARM-GCC (`arm-none-eabi-gcc`)** ausschließlich für den RP2350-Firmware-Build
- **Host-Tests:** **WSL2 (Ubuntu)** mit **nativem Linux-GCC** und **Undefined Behavior Sanitizer (UBSan)**

Verbindliche Ausführungsregel:
- Host-Tests werden aus Windows heraus über `wsl.exe` (z. B. `wsl.exe -d Ubuntu -- bash tests/run_all_tests.sh`) kompiliert und ausgeführt.
- Verwende für Host-Tests **niemals** `arm-none-eabi-gcc`.

---

## 3. Verbindliche Compiler-Flags

Für alle UBSan-Host-Tests sind grundsätzlich folgende Compiler-Flags verbindlich:

```text
-std=c11
-O2
-g
-Wall
-Wextra
-fsanitize=undefined
-fno-sanitize-recover=all
```

Zusätzliche Anforderungen:
- **Assertions (`assert(...)`) müssen aktiviert bleiben** (kein `-DNDEBUG`).
- Die **produktive DSP-Implementierung** (z. B. `src/fir_filter.c`) muss vollständig in die Sanitizer-Instrumentierung einbezogen werden.

---

## 4. Zentrales Testskript (`tests/run_all_tests.sh`)

Das zentrale Testskript [tests/run_all_tests.sh](tests/run_all_tests.sh) steuert alle Host-Tests:

- Kompiliert sämtliche vorhandenen C-Host-Tests (`tests/test_*.c`) mit den verbindlichen UBSan-Flags in separate Host-Build-Verzeichnisse (`build_host/`).
- Ermittelt die benötigten Produktiv-Quellcode-Abhängigkeiten und Link-Flags jeder Testsuite selbstständig.
- Führt sämtliche C-Tests (inkl. **DSP-01**) sowie Python-Referenzprüfungen (`tests/verify_*.py`) tatsächlich aus.
- Integriert zukünftig hinzugefügte `tests/test_*.c`- und `tests/verify_*.py`-Tests automatisch.
- Erkennt sowohl Compiler-/Linker-Fehler als auch Laufzeit-/Sanitizer-/Assertion-Fehler.
- Gibt bei jedem Fehler einen **Exit-Code ungleich null** zurück.
- Gibt bei Erfolg eine vollständige Zusammenfassung (Testanzahl, Exit-Codes, UBSan-Status) aus.

---

## 5. VS-Code-Integration (`.vscode/tasks.json`)

In [`.vscode/tasks.json`](.vscode/tasks.json) stehen folgende verbindliche Tasks bereit (unter Beibehaltung aller bestehenden Pico-SDK-/OpenOCD-/Picotool-Tasks):

- **`DSPMax: Host Tests (UBSan)`** – führt `tests/run_all_tests.sh` in WSL2 (`Ubuntu`) aus.
- **`DSPMax: Firmware Release Build`** – erstellt den RP2350-Release-Build über CMake.
- **`DSPMax: Full Validation`** – führt sequentiell zuerst `DSPMax: Host Tests (UBSan)` und danach `DSPMax: Firmware Release Build` aus.

---

## 6. Fehlerbehandlung

Bei einem fehlgeschlagenen Test gilt ausnahmslos:

1. Fehlerursache präzise ermitteln.
2. Falls sie zur aktuellen Aufgabe gehört: im Code korrigieren und **anschließend sämtliche Tests erneut ausführen**.
3. **Keine Tests entfernen oder abschwächen.**
4. **Keine Compiler-Warnungen oder Sanitizer-Fehler unterdrücken.**
5. Aufgabenunabhängige Fehler sauber dokumentieren und zur Entscheidung vorlegen.

Bei fehlender Toolchain oder fehlender Ausführungsberechtigung muss der Auftrag ausdrücklich als **nicht vollständig validiert** gekennzeichnet werden.

---

## 7. Abschlussbericht

Jeder abgeschlossene Programmierauftrag muss folgende Angaben enthalten:

- Liste der geänderten Dateien
- Anzahl der tatsächlich ausgeführten Tests
- Anzahl bestandener und fehlgeschlagener Tests
- UBSan-Ergebnis
- Exit-Codes der ausgeführten Test- und Build-Läufe
- Ergebnis des RP2350-Release-Builds
- Verbleibende Risiken
- Gegebenenfalls erforderliche Hardwaretests

**Wichtig:** Hardwaretests sind strikt getrennt von Host-Tests zu dokumentieren. Nicht durchgeführte Hardwaretests dürfen niemals als bestanden gekennzeichnet werden, und erfolgreiche Hardwaretests dürfen ausschließlich dann behauptet werden, wenn sie tatsächlich auf realer Hardware durchgeführt wurden.

---

## 8. Unveränderliche Systemparameter

Folgende Architektur- und Taktparameter dürfen **ohne ausdrückliche Freigabe** nicht verändert werden:

- **Systemtakt (`clk_sys`):** `512 MHz` (`1536 MHz VCO / 3`)
- **CPU-Kernspannung (`VREG`):** `1,50 V`
- **QSPI-Flash-Teiler:** `7`
- **QSPI-Flash-Takt:** `73,14 MHz`
- **Standard-Taktquelle:** Interner `12-MHz`-Quarz (`INTERNAL`)
- **Externe TCXOs:** Ausschließlich optional (`22,5792 MHz` / `24,5760 MHz`)
- **DSP-Architektur:** Bestehende Dual-Core-DSP-Architektur (Core 0 = Links, Core 1 = Rechts, RAM-resident)

---

## 9. Hardware-Debugging und Validierung

- **Debug-Probe & Konfiguration:** Ein funktionsfähiger **CMSIS-DAP-Debugger** über einen **RP2040** als Debug-Probe für den **RP2350** steht zur Verfügung. Nutze bei Bedarf die bestehende VS-Code-, OpenOCD- (`interface/cmsis-dap.cfg`, `target/rp2350.cfg`, `adapter speed 5000`) und GDB-Konfiguration ([`.vscode/launch.json`](.vscode/launch.json) / [`.vscode/tasks.json`](.vscode/tasks.json)).
- **Umfang der Hardware-Validierung:**
  - Überprüfung des tatsächlichen Systemtaktes (`clk_sys`)
  - Kontrolle relevanter PLL-, QMI-, DMA- und PIO-Register
  - Untersuchung beider Cortex-M33-Kerne (Core 0 und Core 1)
  - Analyse von HardFaults und Watchdog-Resets
  - Überprüfung von Stack- und Speicherbelegung
  - Erfassung von DSP-Verarbeitungszeiten
  - Überwachung von FIFO- und DMA-Fehlerzählern
- **Echtzeit-Messregeln:**
  - Echtzeitmessungen müssen ausschließlich bei **frei laufenden CPU-Kernen ohne aktive Haltepunkte** durchgeführt werden.
  - Verwende möglichst **nichtblockierende Messinstrumentierung**, Hardware-Timer und gegebenenfalls `DWT_CYCCNT`.
  - **Keine `printf`-Ausgaben** im zeitkritischen DSP-Interrupt (`DMA_IRQ_0`).
- **Dokumentations- & Freigaberegeln:**
  - Hardwaretests sind stets **getrennt von Host-Tests** zu dokumentieren; nicht durchgeführte Hardwaretests dürfen **niemals** als bestanden gekennzeichnet werden.
  - **Freigabe erforderlich.** Keine Firmware-Uploads, Flash-Vorgänge, Hardware-Resets oder Git-Pushes ohne ausdrückliche Benutzerfreigabe. Diese Vorgabe ersetzt die ältere pauschale Freigabe in GEMINI.md.
  - Die bestehenden Taktparameter (Abschnitt 8) bleiben unverändert.

## 10. Ergänzende verbindliche Vorgaben der Projektübernahme

- Maßgeblich ist der lokale Stand. Vor Beginn Git-Status prüfen, lokale Änderungen, Implementierungen, Testskripte und VS-Code-Konfigurationen erhalten. Vor Abschluss Git-Diff einschließlich Index und neue Dateien auf unbeabsichtigte Änderungen prüfen.
- Vor und nach jeder produktiven Quellcodeänderung die vollständige Validierung ausführen und Ergebnisse samt Exit-Codes protokollieren. Neue Funktionen mit geeigneten Tests absichern. Fehler weder verschweigen noch unterdrücken.
- Zuerst im Projektstamm unter Windows `wsl.exe -d Ubuntu -- bash tests/run_all_tests.sh` ausführen. Das Skript nutzt zusätzlich `-Werror` und erzeugt `build_host/` neu. Danach den bestehenden Release-Task für `build/` ausführen. Host- und ARM-Builds strikt trennen. Bei Ninja muss der CMake-Cache Release und pico2 ausweisen.
- Auch die folgenden Parameter setzen für jede Änderung eine ausdrückliche Benutzerfreigabe voraus.
  - RP2350 / Raspberry Pi Pico 2 mit zwei Cortex-M33-Kernen, Fallback 307,2 MHz bei 1,20 V.
  - Standardmodus ASYNC, RX-FIFO-Zieltiefe standardmäßig 64 Stereo-Frames.
  - Dreistufiges FIR-Oversampling mit Q3.29-Signalen, Q2.30-Koeffizienten und 64-Bit-FIR-Akkumulatoren, Lautstärkeregelung Q0.31 und Noise-Shaping Q32.32.
- Während zeitkritischer Benchmarks keine permanente SWD-Speicherabfrage. Beide Kerne frei laufen lassen. Register- und SRAM-Diagnosen zeitlich von der Messung trennen.

---

## 11. GUI-Benutzbarkeit, Sinnhaftigkeit & automatisierte Rendering-Prüfung

Für alle Änderungen an Menüs, Display-Layouts, Bedienlogik (`src/ui_menu.c`, `src/dac_format.h`, `src/rotary_encoder.c`, `src/ssd1322.c`, `src/ssd1309.c`) gelten zusätzlich folgende verbindliche Regeln:

- **Sinnhaftigkeits- & UX-Prüfung (vor jeder UI-Änderung):**
  - **Alltags-Priorität:** Häufige Hör-Funktionen stehen im Hauptmenü oben (möglichst in den ersten 5 Zeilen ohne Scrollen), einmalige Hardware-Setups in der Mitte, Diagnose und Info unten.
  - **Kontextabhängige Sichtbarkeit:** Hardware-spezifische Optionen (z. B. `DEM Clock` nur bei TDA1541/TDA1541A, `BCK` nur bei PCM1702/PCM1704, OSR-Limits je DAC) werden nur dort angezeigt, wo sie für die aktive Konfiguration tatsächlich wirksam sind.
  - **Konsistente Ein-Knopf-Bedienung:** Jede Ebene muss eindeutig und ohne Sackgasse per Drehen, Kurzdruck (Auswahl/Bestätigen) und Langdruck (Zurück/Abbrechen) bedienbar sein; keine unbeabsichtigten Redundanzen.
  - **Platz- & Lesbarkeitsbudget:** Alle Texte, Einheiten und Skalen müssen auf **SSD1309 (`128×64`)** und **SSD1322 (`256×64`)** ohne sinnentstellendes Abschneiden und ohne Pixel-Überlappungen lesbar bleiben.
- **Pflicht zur automatisierten Rendered-Text-Prüfung (Host-Tests):**
  - UI-Änderungen gelten erst als validiert, wenn `tests/verify_encoder_menu.py` (und bei Spektrum-/Header-Änderungen `tests/verify_spectrum_display.py` / `tests/verify_temperature_header.py`) den **tatsächlich gerenderten Text (`oled_draw_str` / `oled_text`)** für beide Display-Größen prüft:
    - Kein leerer Text, kein `(null)`, keine Pixel-Kollisionen.
    - Lange Auswahllisten (z. B. `DAC Type`) rendern jeden Eintrag sichtbar und markieren den aktiven Zustand mit `*`.
    - Dynamische Menüs (z. B. `DAC Options`) werden über die relevanten DAC-Profile (`Manual`, `PCM1704`, `TDA1541A`, `TDA1540` usw.) auf korrektes Ein- und Ausblenden geprüft.
- **Dokumentation im Abschlussbericht (Abschnitt 7):**
  - Bei UI-Änderungen werden die automatisiert geprüften GUI-Szenarien kurz aufgeführt — weiterhin strikt getrennt von der haptischen und optischen Sichtprüfung am realen OLED.
