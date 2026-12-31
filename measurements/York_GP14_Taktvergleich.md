# York an GP20 mit BCK-Ausgabe an GP14

Entwurfsrechnung vom 30.12.2026. Die bestehende YORK-SYNC-Firmware setzt GP14 hochohmig. Die folgenden Varianten existieren als [Zeitmodell](../tests/verify_york_gp14.py). Sie wurden nicht auf einem Pico gemessen.

## Auswahl für den Laborvergleich

Für den PCM1704 bei maximaler OSR legt jedes 32. MCLK-Ereignis den Beginn eines DAC-Worts fest. Variante A bildet jede MCLK-Periode auf GP14 nach. Variante B startet pro Wort eine Folge von 24 BCK-Impulsen und hält BCK danach LOW. Die zweite steigende Flanke nach WCLK↓ liegt bei B in festem Abstand zum erkannten Rahmenstart. Die 32 Takte zählt ein unabhängiger PIO-Zähler auch während der Ausgabe. Im Modell bleiben mindestens 32 Systemtakte für Abschluss und erneute Startbereitschaft.

| Familie in kHz | PLL aus 12 MHz | Takte je DAC-Wort | BCK bei B | Kürzeste BCK-Periode A / B |
|---|---|---:|---:|---:|
| 44,1 / 88,2 / 176,4 | 12 × 127 / 3 = 508 MHz | 719,95465 | 508 / 28 MHz | 43,31 / 55,12 ns |
| 48 / 96 / 192 | 12 × 120 / 3 = 480 MHz | 625 | 480 / 24 MHz | 39,58 / 50,00 ns |

Für 480 MHz scheidet A wegen der 40-ns-Grenze aus. Für beide Familien B gegen B bei konstant 512 MHz vergleichen. Die realen PIO-Programme müssen die zeitkritischen Flanken mit Systemtaktauflösung erzeugen. Eine langsam geteilte, auf IRQ wartende Ausgabe kann gröber quantisieren.

## Was die Optimierung leistet

Annahmen sind ein 12-MHz-Quarz, REFDIV 1, ganzzahlige PLL-Postdivider, kein zusätzlicher Systemteiler, über 450 bis einschließlich 512 MHz, 50 % Tastgrad und feste Synchronisationslatenz. Das Modell zählt Flanken auf dem nächsten Systemtakt. Es berechnet den Effektivwert der **Periodenabweichung** aus dem Nachkommaanteil p der Takte je Wort als √(p·(1−p)) / f_sys. Beide Varianten haben im Modell dieselbe Statistik der Wandlungsabstände.

| Familie | MHz | Periodenabweichung RMS nominal | Größter RMS bei 0, ±50, ±100 ppm | Zeitfehler RMS nominal nach Abzug der mittleren Verzögerung |
|---|---:|---:|---:|---:|
| 44,1 | 512 | 0,946 ns | 0,971 ns | 0,564 ns |
| 44,1 | 474 | 0,890 ns | 0,965 ns | 0,609 ns |
| 44,1 | 508 | 0,410 ns | 0,634 ns | 0,568 ns |
| 48 | 512 | 0,921 ns | 0,957 ns | 0,532 ns |
| 48 | 492 | 0,984 ns | 1,009 ns | 0,582 ns |
| 48 | 480 | 0 ns | 0,504 ns | 0 ns |

Die Nullwerte erfordern ein exakt ganzzahliges Verhältnis. Schon bei +50 ppm beträgt der modellierte Zeitfehler bei 480 MHz rund 0,601 ns RMS. Der Effektivwert der Periodenabweichung sinkt, der absolute Zeitfehler der Flanken kann wachsen. Periodische Fehler können Seitenbänder erzeugen. Die Rechnung sagt keine Verbesserung am analogen Ausgang voraus.

## Mess- und Umschaltplan

1. Bei 512 MHz als Referenz beginnen. Gleiche Firmwarevariante B, gleicher Filter, gleiche OSR und gleicher Pegel für die Vergleichsmessungen. BCK, WCLK, Daten und GP20 am Oszilloskop prüfen. Abstände und Zeitfehler der zweiten steigenden BCK-Flanke nach WCLK↓ über viele Wörter erfassen. Analoge Seitenbänder und THD+N bei 1 kHz sowie einem höherfrequenten Sinus vergleichen.
2. PLL nur beim Wechsel zwischen den beiden Familien neu konfigurieren. Innerhalb der Familie nur OSR und Audio-Pfad anpassen. Für den Wechsel etwa eine Sekunde Unterbrechung einplanen. Relais öffnen, DMA und PIO stoppen, beide Kerne koordinieren, Flash-Timing und abhängige Peripherie berücksichtigen, Takt prüfen, Audio neu starten und Lock abwarten. Bei fehlendem Takt stumm bleiben.
3. Vor Übernahme DSP-Laufzeit, FIFO-Fehler, Temperatur und Stabilität prüfen. 508 und 480 MHz verändern bei Flash-Teiler 7 den QSPI-Takt auf 72,57 und 68,57 MHz. Alle verglichenen Frequenzen liegen außerhalb der nominellen RP2350-Spezifikation. Der Watchdog-Rückfall auf 307,2 MHz benötigt eigene Zeitprüfungen.

Grundlagen sind das [PCM1704-Datenblatt, Seite 7](https://mm.digikey.com/Volume0/opasdata/d220001/medias/docus/817/PCM1704.pdf#page=7) und die [RP2350-PLL-Beschreibung](https://docs.sparkfun.com/SparkFun_Thing_Plus_RP2350/assets/component_documentation/rp2350-datasheet.pdf#page=565).
