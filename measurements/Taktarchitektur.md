<!-- SPDX-FileCopyrightText: 2026 Markus Weissenböck -->
<!-- SPDX-License-Identifier: LicenseRef-AllRightsReserved-NonCommercial -->

# DSPMax – Taktarchitektur und Messplan

Stand 31.12.2026. Firmware, Rechenmodell und offene Hardwaretests sind getrennt aufgeführt. Die bisherigen York-Dateien enthalten frühere Entwurfsstände.

## Betrieb der aktuellen Platine

| Quelle | Voraussetzung | Start des DAC-Worts | Verhalten bei Ausfall |
|---|---|---|---|
| BCLK Sync | I²S mit 32 Bit je Slot, kontinuierliche BCLK | GP12 richtet den Zähler beim Start aus. GP11 liefert 64/OSR vollständige BCLK-Impulse je Wort. | Stumm, `!BCLK`, neue Prüfung |
| ext MCLK | I²S mit 64 BCLK je Frame, GP20 aus derselben Zeitbasis | 22,5792 bzw. 24,576 MHz geteilt durch die Ausgangsrate | Stumm, `!MCLK`, neue Prüfung |
| INT PLL | I²S, S/PDIF oder Signalgenerator | Lokale PIO-Teiler, FIFO-Regelung bei externen Audiodaten | Bestehende RX- und TX-Überwachung |

Bei Multibit-Profilen ohne MCLK-Eingang ist GP13 aus. Das Profil PCM1704 verwendet weiterhin die Invertierung am DAC. Bei PCM58, PCM1702 und TDA1541(A) kommen die vier Balanced-Datenleitungen aus einem PIO-Befehl. Die Invertierung der zweiten Leitung je Kanal erfolgt im GPIO-Block.

Die Auswahl auf GP11 setzt einen vollständigen I²S-Stream voraus. Die RX-PIO prüft die Slotlänge. Der Wortzähler richtet sich einmal an der fallenden LRCLK-Flanke aus und zählt anschließend selbstständig. Ein einzelner zusätzlicher oder fehlender Impuls kann bis zur erneuten Synchronisation die Phase verschieben. Dies ist ein eigener Testfall. Weder GP11 noch GP20 beseitigen die Quantisierung am Eingang der PIO.

### Ausfall und Wiederanlauf

- Alle 20 ms prüft die Firmware den Eingang. Zur Freigabe müssen gültige Stereoframes über mindestens 200 ms zur erkannten Rate passen. Bei GP20 kommt die FC0-Messung hinzu.
- Nach dem Start erfasst die Firmware den RX-Füllstand am gleichen Punkt jedes TX-Nachfüllvorgangs. Die Differenz zum Ausgangswert entspricht der Verschiebung zwischen RX-Produktion und dem vom TX angeforderten Datenvolumen. Sie enthält auch Schwankungen der Ausführungszeit.
- Ab zwölf Frames Differenz über vier aufeinanderfolgende Nachfüllvorgänge öffnet das Relais. Die Firmware prüft die Quelle erneut. `status` meldet die Anzahl unter `Sync drift trips`. Bei 48 kHz und 50 ppm entstehen rechnerisch 2,4 Frames Drift je Sekunde. Eine unabhängige Quelle kann daher wiederholt aussetzen.
- Im Polling-Modell liegt die Freigabe bei 220 ms. Für die Relaisfreigabe kommen 300 ms stabiler Empfang, der FIFO-Aufbau und bei einem Familienwechsel die Ratenerkennung und PLL-Umschaltung hinzu. Die Forderung unter einer Sekunde ist am Board zu prüfen.

### Verdrahtung

Im Standard-Build bleiben GP21 und GP22 LOW. Die Variante `DSPMAX_LOCAL_TCXO=ON` ist für eine separate Platinenbestückung mit ausschließlich lokal getriebenem GP20 vorgesehen. Ein externer Treiber darf bei dieser Bestückung nicht denselben Bus treiben. Die zugehörige I²S-Quelle muss mit der ausgewählten lokalen Referenz laufen. Ein zweiter frei laufender Quarz gleicher Nennfrequenz genügt dafür nicht.

## Laborvariante mit 441 und 480 MHz

Die folgende Rechnung ändert keine Firmware-Takte. Die bestehende Referenz ist 508/480 MHz im synchronen Betrieb und 512 MHz im regulären internen Profil. Das 307,2-MHz-Rückfallprofil bleibt erhalten.

| Eingangsfamilie | SYS im Modell | REFDIV | FBDIV | VCO | POSTDIV | Takte je DAC-Wort bei 16× Basisrate |
|---|---:|---:|---:|---:|---:|---:|
| 44,1 kHz | 441 MHz | 2 | 147 | 882 MHz | 2 | 625 |
| 48 kHz | 480 MHz | 1 | 120 | 1440 MHz | 3 | 625 |

Die 441-MHz-Variante benötigt einen eigenen PLL-Pfad mit REFDIV 2. Die bestehende Umschaltung mit 12 MHz und Postdivider 3 kann diese Einstellung nicht direkt erzeugen. Bei Flash-Teiler 7 ergäben sich 63 MHz. Im Vergleich zu 508 MHz stehen 13,2 % weniger Prozessortakte zur Verfügung. Beim PCM1704 sind 12 Systemtakte pro BCK-Hälfte ein möglicher Laborwert. 24 Pulse belegen dann 576 der nominell 625 Takte.

Das ideale ganzzahlige Verhältnis verschwindet bereits bei einer kleinen relativen Frequenzabweichung. Zusätzlich kann der niedrigere VCO die PLL-Eigenschaften verändern. Der [RP2350, Abschnitt 8.6.3](https://docs.sparkfun.com/SparkFun_Thing_Plus_RP2350/assets/component_documentation/rp2350-datasheet.pdf#page=565) beschreibt die Abwägung zwischen VCO-Frequenz und Jitter. Alle genannten SYS-Profile liegen oberhalb der [Herstellerspezifikation von 150 MHz](https://www.raspberrypi.com/products/rp2350/).

## Messreihe nach Hardwarefreigabe

1. **Referenzvergleich.** Bei identischer Quelle zunächst GP20 und anschließend GP11 wählen. PCM1702 und PCM58 mit 8× und 16× bei 44,1/48 kHz, TDA1541(A) mit 4× und TDA1541A separat mit 8× EXP. Jeweils Single-Ended und Balanced prüfen. Zusätzlich PCM1704 mit 16× messen.
2. **Flanken am DAC.** Referenz, BCK, LE/WCLK und DATA zeitgleich am Empfänger erfassen. Tastköpfe abgleichen, dieselbe Masseführung verwenden. Je Profil die tatsächliche Übernahmeflanke aus dem Datenblatt auswerten. Minimalen Setup-/Hold-Abstand, Pulsbreiten, Versatz der komplementären Daten, Periodenabweichung und Zeitfehler über mindestens 100.000 Wörter aufzeichnen. Messbandbreite und Trigger dokumentieren.
3. **Grenzfälle.** Beim TDA1541A EXP liegt LE über der [Philips-Grenze von 200 kHz](https://www.audiodesignguide.com/DacNoOverSampling/TDA1541A.pdf#page=6). Für 384 kHz verbleiben bei 480 MHz nominal 62,5 ns LE-HIGH. Beim AD1862 zuerst die [Latch-Zeiten aus Abb. 12b](https://www.analog.com/media/en/technical-documentation/data-sheets/ad1862.pdf#page=8) bei 384 kHz prüfen. Das aktuelle 384-kHz-Limit ist eine konservative Firmwareentscheidung.
4. **Robustheit.** Je Quelle mindestens 20 Ausfälle mit unveränderter Rate und mit Familienwechsel erzeugen. Fehlende LRCLK, 32/48 statt 64 BCLK, unterbrochene BCLK und falsche GP20-Familie simulieren. Zeit von der Rückkehr gültiger Eingänge bis zum ersten korrekten DAC-Wort und separat bis zur Relaisfreigabe protokollieren. Ziel ist jeweils weniger als eine Sekunde. Kein selbstständiger Wechsel auf eine freie lokale Quelle.
5. **Drift.** Bei kohärenten Eingängen mindestens 30 Minuten je Familie prüfen. Keine Drift-Auslösungen, FIFO-Fehler, DMA-Stalls oder späten Refills zulassen. Dann GP20 mit ±50 ppm Differenz zur I²S-Quelle testen und Zähler sowie Stummschaltung prüfen.
6. **GPIO und DEM.** Mit LIM bei 4 mA für BCK und 2 mA für Daten und LE beginnen. Bei identischer Last Anstiegszeit, Überschwingen und Mehrfachdurchgänge an der Schaltschwelle prüfen. Änderungen an LE getrennt von BCK und Daten bewerten. DEM zuerst ohne Spread bei 2×, 4× und 8× prüfen. Danach 6× EXP und Spread getrennt vergleichen.
7. **Analogmessung.** Bei gleichem Pegel, Filter und analoger Bandbreite die Seitenbänder und THD+N bei 1 kHz und einem hochfrequenten Sinus vergleichen. CPU-Reserve, Temperatur und Stabilität mit frei laufenden Kernen erfassen. Registerdiagnosen und Laufzeitmessungen zeitlich trennen.

## Ausblick auf eine eigene Platine

Eine gemeinsame Audiozeitbasis könnte den I²S-Sender und den RP2350 über einen geeigneten Referenzpfad versorgen. Dafür sind die Taktverteilung zum Sender, ein eigener geeigneter XIN-Pfad, der Start bei fehlender Audioquelle und eine unabhängige USB-Taktversorgung zu untersuchen. Für einen Prototyp zuerst Reset und Boot mit stabiler Referenz sicherstellen, dann die Umschaltung der beiden Frequenzfamilien bei stummem Ausgang prüfen. Eine direkt an GP20 angeschlossene MCLK speist die System-PLL des Pico 2 nicht. Die bestehende Platine benötigt für BCLK Sync keinen externen Re-Clocker.
