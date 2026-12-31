# DSPMax · Oszilloskop-Messplan für Pico 2

Stand 29.12.2026 · Quellstand `46cbaa9` · Alle Messungen offen

**Ziel für heute** — Bei 48 kHz zuerst Eingang und DAC-Schnittstelle unter realer Last prüfen. Danach den Wechsel auf 44,1 kHz, die Relaissteuerung und den Betrieb an der zulässigen Höchstrate erfassen. Für die ersten vier Schritte etwa 45 Minuten einplanen.

## York USB-Interface · vor dem Anschluss

Zuerst die Hinweise zu Masse, Tastköpfen und Ausgangspegel unter [Aufbau und erster Trigger](#aufbau-und-erster-trigger) beachten. Dann Y1 bis Y4 durchführen. Y2 enthält die unten beschriebenen Messungen M1 bis M4. M5 folgt zum Schluss.

**Y1 · Quelle allein.** York als USB-Wiedergabegerät wählen, Resampling und Klangbearbeitung am PC deaktivieren. Je Rate eine passende Stereo-PCM-Datei abspielen. Exakte York-Variante, Pinbelegung, Massebezug und Ausgangsart prüfen. Nur bestätigte 3,3-V-kompatible Single-Ended-Signale direkt an DSPMax führen. Bei differentiellen Ausgängen einen passenden Empfänger einsetzen. Zuerst ohne DSPMax an York messen, CH1 LRCLK, CH2 BCK, CH3 DATA, CH4 **York-MCLK**. Pegel, Frequenz und Verhältnis MCLK/LRCLK pro Rate erfassen, auch bei Pause und Familienwechsel.

| York LRCLK (kHz) | BCK bei 64 Bit/Frame (MHz) | Für GP20 passender York-MCLK (MHz) | Verhältnis MCLK/LRCLK |
|---:|---:|---:|---:|
| 48 | 3,072 | 24,576 | 512 |
| 44,1 | 2,8224 | 22,5792 | 512 |
| 88,2 | 5,6448 | 22,5792 | 256 |
| 96 | 6,144 | 24,576 | 256 |
| 176,4 | 11,2896 | 22,5792 | 128 |
| 192 | 12,288 | 24,576 | 128 |
| 352,8 falls verfügbar | 22,5792 | nur York messen | Istwert |
| 384 | 24,576 | nur York messen | Istwert |

Die MCLK-Spalte beschreibt den Bedarf von DSPMax. Die tatsächliche York-Frequenz ist offen. Die [I²S-Ratenerkennung](../src/audio_engine.c) unterstützt die ersten sechs Zeilen. 352,8 und 384 kHz nur am getrennten York prüfen. 384 kHz am DAC-Ausgang lassen sich z. B. mit 192 kHz × 2 erreichen.

**Y2 · I²S mit internem Takt.** York DATA → GP10, BCK → GP11, LRCLK → GP12, gemeinsame Signalmasse. York-MCLK zunächst getrennt lassen. Mit `input i2s`, `fs auto on`, `clk async` und `clk src int` M1–M4 bei 48 und 44,1 kHz durchführen. Danach die weiteren unterstützten Raten jeweils 60 s prüfen, OSR vorab passend begrenzen. Lock, Ist-Rate und Fehlerzähler dokumentieren.

**Y3 · York-MCLK im Vergleich.** Nur bei bestätigtem Pegel und passender Frequenz anschließen. York-MCLK → **GP20/P26 (GPIN0)**. **GP13/P17 ist ein Ausgang.** Vorher sicherstellen, dass kein anderer Treiber an GP20 hängt. Die Firmware aktiviert beim externen Scan GP21 bzw. GP22. Bestückte TCXO-Ausgänge daher elektrisch vom gemeinsamen Taktbus trennen. Fehlt diese Möglichkeit, Y3 auslassen.

1. CH1 LRCLK, CH2 GP20, CH3 GP13, CH4 DAC-LE/WS. Bei unveränderter Rate, OSR und ASYNC zunächst den internen Betrieb aufnehmen. Dann `clk mclk on`, `clk src ext` und bei Bedarf `clk rescan`. Während der Umschaltung Ausgang stumm halten.
2. Im UART-Status auf `HW-GPOUT0/2` achten. Bei erfolgreicher Erkennung GP13 = GP20 ÷ 2 prüfen. Bei `PIO0-SM1` ist der externe Pfad nicht nachgewiesen, auch wenn GP13 die richtige Frequenz zeigt. Das [FC0-Erkennungsfenster](../src/tcxo_ctrl.c) beträgt ±2 % und dient nur der Quellenerkennung.
3. Beide Taktfamilien einzeln prüfen. Danach 48 → 44,1 → 48 kHz erfassen, sofern York bei allen drei Schritten einen passenden MCLK liefert. Aussetzer, erneute Erkennung, GP13 und DAC-Frameperioden vergleichen. GP20 speist hier den MCLK-Ausgang über einen Teiler. Eine Synchronisation von Systemtakt oder DAC-BCK mit York ist damit nicht belegt. Zum Schluss `clk src int` wiederherstellen.

**Y4 · S/PDIF.** York optisch über Toslink-Empfänger oder koaxial über geeigneten S/PDIF-Leitungsempfänger anschließen. Nur dessen 3,3-V-Logikausgang an **GP7/P10** führen. Keinen Koax-Direktanschluss verwenden. Für den Vergleich INTERNAL wählen, `input spdif` und `fs auto on`. Dasselbe Stereo-PCM wie bei Y2 für 44,1 und 48 kHz je 60 s abspielen. CH1 GP7, CH2 DAC-LE/WS, CH3 GP2, CH4 DAC-Daten. Auf GP7 ist ein codierter Datenstrom zu sehen. Die Rate über Status und DAC-Frameperiode prüfen.

Erwartet werden stabiler Lock, richtige Kanalzuordnung und keine neuen Paritäts-, Sync- oder Überlauffehler. M4 mit GP7 anstelle von LRCLK wiederholen. Optional bei verfügbarer 96-kHz-PCM-Ausgabe die Stummschaltung prüfen. Der [Decoder](../src/spdif_decode.h) unterstützt nur 44,1 und 48 kHz. Anschließend auf 48 kHz zurückgehen und Wiederanlauf prüfen.

## Aufbau und erster Trigger

- Endstufe bzw. Kopfhörer abtrennen. DAC als elektrische Last angeschlossen lassen. Nur an der Niederspannungsseite messen. Bei einem geerdeten Tischgerät vor dem Anschließen gemeinsamen Massebezug von Quelle, USB, DAC und Oszi klären. Alle Massefedern nur an verifizierte Masse, nie an einen Signalausgang oder den Minuszweig eines symmetrischen Ausgangs. Schutzleiter angeschlossen lassen. Bei unklarem Bezug stoppen und geeigneten Differenztastkopf verwenden. [Tektronix zur Messmasse](https://www.tek.com/en/documents/technical-brief/floating-oscilloscope-measurements-and-operator-protection)
- Kompensierte 10×-Tastköpfe, Kanal ebenfalls 10×, 1 MΩ, DC, 1 V/div, volle Bandbreite. Kurze Massefeder direkt am Messort. Für Flanken möglichst ≥ 1 GSa/s je aktivem Kanal, tatsächliche Rate und Bandbreite vermerken. Kanalversatz vor Zeitmessungen an derselben Flanke bestimmen und korrigieren.
- Vorher UART (115200 8N1) mit `status`, `pinout` und, soweit verfügbar, `perf` sichern. DAC-Aufdruck, Verdrahtung, Profil, BAL, BCK-Modus, effektives OSR, Eingang, Auto-Fs, MCLK, Slew, Filter, NS und RX-Ziel festhalten. Ausgangspunkt INTERNAL, ASYNC. Nur zum Aufbau passende Profile verwenden. Keine SWD-Testquelle bei angeschlossenem Sender aktivieren.
- Externe Quelle auf Philips-I²S, 48 kHz, 32 Bit je Slot. Zuerst 1 kHz Sinus links bei −20 dBFS, rechts digitale Stille, danach tauschen. Crossfeed für Kanalprüfung aus. Ausgangspegel niedrig halten. Falls nur der interne Generator verfügbar ist, bei M2 beginnen und externe RX-Prüfungen offen lassen.

| Messung | CH1 | CH2 | CH3 | CH4 |
|---|---|---|---|---|
| M1 Eingang am Pico | LRCLK GP12/P16 | BCK GP11/P15 | DATA GP10/P14 | MCLK GP13/P17 falls aktiv |
| M2/M3 am DAC-Eingang | LE/WS GP15/P20 | BCKO GP14/P19 | L bzw. SD GP16/P21 | R GP17/P22 falls aktiv |
| M4 Freigabe | Relais GP2/P4 | LRCLK GP12/P16 | LE/WS GP15/P20 | optional Line-Out gegen zulässige Masse |

P bezeichnet den physischen Header-Pin. GND am Pico z. B. P18 oder P23. Bei zwei Kanälen zuerst Taktpaar, dann BCK und jeweils eine Datenleitung messen. Für BAL zusätzlich GP18/P24 und GP19/P25 jeweils mit dem zugehörigen positiven Signal vergleichen, sofern das Format inverse Ausgänge nutzt.

## Ablauf

**M1 · Eingang, 5 min.** CH1 fallend bei ca. 1,65 V, 5 µs/div. Von fallender zu fallender LRCLK-Flanke 64 BCK-Perioden zählen, 32 je Halbframe. Bei 100 ns/div den I²S-Versatz prüfen. Das MSB folgt einen Bittakt nach dem WS-Wechsel. Lock und erkannte Rate mit UART abgleichen. Bei falscher Rate oder fehlendem Lock zuerst Quelle und Verdrahtung klären.

| Eingang | LRCLK-Periode | BCK Eingang | MCLK nominal bei 256 × Basisrate |
|---|---:|---:|---:|
| 44,1 kHz | 22,676 µs | 2,8224 MHz | 11,2896 MHz |
| 48 kHz | 20,833 µs | 3,072 MHz | 12,288 MHz |
| 96 kHz | 10,417 µs | 6,144 MHz | 12,288 MHz |
| 192 kHz | 5,208 µs | 12,288 MHz | 12,288 MHz |

**M2 · DAC-Frame, 10 min.** CH1 fallend, 1 µs/div bei 384 kHz. Mindestens drei komplette Frames speichern. Für die folgenden Formate gilt f_out = Eingangsrate × effektives OSR. Bei 48 kHz × 8 sind das 384 kHz bzw. 2,604 µs, bei 44,1 kHz × 8 sind es 352,8 kHz bzw. 2,834 µs. Bei einem 192-kHz-Limit mit 4× starten. Grenzwerte im [Profilcode](../src/dac_format.h) und am konkreten DAC prüfen.

| Aktives Format | BCK im aktiven Abschnitt | Erwartetes Bild |
|---|---:|---|
| PCM1702 Auto/Stopped | 24 × f_out | 20 steigende Flanken, Pause von 4 Bitzeiten |
| PCM1704 Auto/Stopped | 27 × f_out | 24 steigende Flanken, Pause von 3 Bitzeiten |
| PCM1702 / PCM1704 Continuous | 20 / 24 × f_out | durchlaufend, 20 / 24 Bits |
| Generisches I²S16 / I²S24 | 32 / 64 × f_out | 16 / 32 BCK pro WS-Hälfte, L/R auf SD |

Beispiel PCM1704 bei 384 kHz — 10,368 MHz aktiv in Stopped, 9,216 MHz in Continuous. Bei Stopped zwei benachbarte steigende Flanken **innerhalb** des Bursts messen. Der Frequenzzähler über den gesamten Frame kann beide Modi gleich anzeigen. Beim [PCM-Ausgang](../pio/dac_out_burrbrown.pio) bleibt LE während der Pause und der ersten zwei Bits LOW. Für TDA-, AD- und Sonderformate die jeweilige PIO-Sequenz und das Chipdatenblatt heranziehen. Kanaltausch anhand der dekodierten Werte prüfen. Dither und Noise-Shaping können auch im stillen Kanal Datenwechsel erzeugen.

**M3 · Flanken und Reserven, 15 min.** Auf BCK triggern, zuerst 20 ns/div, dann 2–5 ns/div. Persistenz über viele Frames. Am DAC und bei Auffälligkeiten mit identischer Einstellung direkt am Pico messen.

1. Vmin/Vmax, stabile LOW/HIGH-Pegel, Anstieg und Abfall (10–90 %), kürzeste HIGH/LOW-Zeit und erneute Schwellendurchgänge protokollieren. Verdächtiges Klingeln zuerst mit kürzerer Masseverbindung nachprüfen.
2. Beim PCM-Ausgang ab letzter Datenänderung bis BCK↑ die Setup-Zeit messen, ab BCK↑ bis zur nächsten Änderung die Hold-Zeit. Zusätzlich letzte BCK↑ bis LE↓ und LE-Pulsbreite erfassen. Für andere Chips deren Abtastflanke verwenden. Beide Kanäle einschließlich Wortgrenze prüfen.
3. Datenblattrevision, Messschwellen und Grenzwerte eintragen. Zeitreserve = kleinstes Messergebnis − gefordertes Minimum − Messunsicherheit. Nur bei positiver Reserve, gültigen Logikpegeln und eingehaltenen Spannungsgrenzen freigeben. Bei unbekannten Grenzen oder unzureichender Auflösung bleibt die Bewertung offen. Bei Grenzverletzung Belastungstest stoppen.

**M4 · Lock und Relais, 15 min.** Generator aus, externe Wiedergabe ohne manuelles Mute. Single, GP2 fallend und anschließend steigend, 100 ms/div, 50 % Vorlauf. Quellentakt stoppen und wieder starten, dann 48 → 44,1 → 48 kHz wechseln. Je dreimal wiederholen. Prüfen, ob LRCLK beim Stop tatsächlich aussetzt. Digitale Stille bei laufendem Takt ist kein Lock-Verlust.

- Bei erkanntem Lock-Verlust soll GP2 ohne zusätzliche Wartezeit LOW werden. Zeit vom letzten LRCLK bis GP2↓ separat als Gesamtreaktion erfassen. Bei durchgehendem Lock keinen Relaiswechsel voraussetzen.
- Die [Firmware](../src/audio_engine.c) wartet vor HIGH mindestens 300 ms ab stabiler interner Freigabebedingung. Erster LRCLK bis GP2↑ enthält auch die Erkennungszeit. Auf kurze Freigabeimpulse achten. GP2 zeigt die Ansteuerung. Kontaktbewegung und Knackimpuls bei Bedarf separat am analogen Ausgang erfassen.

**M5 · Belastung, weitere 15–25 min.** Nur nach M1–M4. Nacheinander 48 kHz × 8, 44,1 kHz × 8, 192 kHz × 4 und 48 kHz × 16 prüfen, jeweils auf das zulässige OSR reduzieren und Istwert festhalten. Die letzten beiden Kombinationen erfordern 768-kHz-Freigabe. Bei der höchsten zulässigen Rate M2/M3 wiederholen. Je 60 s stabil laufen lassen, anschließend den kritischsten Fall 10 min. Beide Kerne frei laufen lassen, keine Haltepunkte oder laufenden SWD-Abfragen.

Vor und nach jedem stationären Intervall `status`, `perf` und `log` vergleichen. Ziel sind durchgehender Lock, keine unerklärten Frame-Lücken und keine neuen Underruns, Overruns, TX-Stalls, Starvation-, DMA- oder Core-1-Fehler. Bei verfügbarem Timeout-Trigger auf ausbleibende LE↓/WS↓ länger als 1,5 Frameperioden triggern. BCK-Pausen bei Stopped sind regulär. Die [42 bisherigen Laborzeilen](rp2350-2026-12-29.csv) stammen aus interner Testquelle bzw. Generator. Sie decken externe Taktdrift und elektrische Signalqualität am DAC nicht ab.

## Protokoll und Abschluss

Je Aufnahme eine Zeile im [Messprotokoll](Messprotokoll_Oszilloskop.csv) ergänzen. Screenshots mit sichtbarer Zeitbasis, Tastkopffaktor und Trigger sowie Rohdaten unter derselben ID speichern, etwa `M3_48k_x8_L_DAC_01`. Bei Abweichung zuerst Messaufbau, dann Sender- und Empfängerende vergleichen. Pro Wiederholung nur eine Einstellung ändern. Ausgangskonfiguration wiederherstellen, keine Konfiguration speichern.

Die Frequenzen sind nominal. Bei ASYNC und fraktionalen Teilern Mittelwert über viele Frames und kürzeste Einzelperiode getrennt auswerten. Ein einzelner Screenshot belegt weder den internen 512-MHz-Systemtakt noch Audiojitter, THD+N oder Langzeitstabilität.
