# DSPMax · York-MCLK als Takt für den PCM1704

Untersuchung vom 29.12.2026 · Pico 2 / SSD1322 · Firmwarestand mit korrigiertem I²S-Empfänger

## Entscheidung

YORK SYNC ist die Werkseinstellung für I²S und PCM1704 ohne Balanced. Ohne gültige gespeicherte Konfiguration startet DSPMax mit Auto-Fs und 44,1 kHz bei 16× OSR. Gespeicherte Einstellungen haben Vorrang. Bei einem bisherigen INTERNAL-Profil nach der Umverdrahtung I²S Slave und PCM1704 wählen, dann `clk src york` und `save` ausführen.

Den unveränderten York-MCLK über eine kurze Taktverteilung zum BCLK-Eingang beider PCM1704 führen. Auf dem RP2350 die seriellen Daten und WCLK synchron zu GP20 erzeugen. Diese drei Signale mit einem gemeinsamen Register an der fallenden York-Flanke übernehmen. Den vorhandenen GP14-BCK-Treiber dafür am DAC elektrisch abtrennen. **Keine zwei Taktausgänge miteinander verbinden.**

Der Vorteil wäre eine definierte Zeitbasis für die Wandlung. Eine Verbesserung von Jitter oder analogem Störabstand ist erst durch Vergleichsmessungen nachweisbar.

## Implementierter Modus YORK SYNC

Der Modus ist in der Firmware integriert. Der nachfolgende Messbefund und der isolierte Machbarkeitstest stammen aus der Voruntersuchung. Der neue Signalweg ist noch nicht auf Hardware verifiziert.

1. Vor dem Anschluss GP14 vom externen BCLK-Netz trennen, auch für den Bootvorgang. Die Taktverteilung und das gemeinsame Register wie unten beschrieben aufbauen. Lokale TCXOs am selben Netz elektrisch isolieren oder sicher deaktivieren. Solange York den Bus treibt, AUTO und EXT vermeiden.
2. I²S Slave und PCM1704 ohne Balanced wählen. York und I²S müssen aus derselben Zeitbasis laufen. Zum Einstieg bei 48 kHz genau 24,576 MHz an GP20 prüfen. 1024 × 48 kHz ist ungeeignet.
3. Über **Clocking → Source → YORK SYNC** oder direkt per `clk src york` aktivieren. Auto-Fs und maximale OSR werden gesetzt und bleiben beim Verlassen eingestellt. GP13 sowie beide TCXO-Freigaben bleiben LOW. PIO1 wartet bei festem Teiler 1 auf GP20. Der Soft-VCXO regelt hier nicht nach.
4. Bei **WAIT** bleibt das Relais offen. Die Firmware prüft etwa alle 20 ms die Taktfamilie mit ±0,1 % und vergleicht über mindestens 200 ms die empfangenen Stereo-Frames mit der GP20-Frequenz (±300 ppm plus zwei Frames). **OK** bestätigt nur diese Prüfung. Für die Relaisfreigabe gelten zusätzlich RX-Lock, TX-Überwachung und die normale Wartezeit. Die Messung kann zwei unabhängige, ähnlich schnelle Oszillatoren nicht sicher unterscheiden.
5. Bei Ausfall erfolgt keine automatische Umschaltung auf GP14. Nach einem Taktverlust wird die Freigabe erneut geprüft. Wiederholte TX-Fehler können den Neustart sperren. Dann Ursache beheben und die Quelle neu auswählen. Für den manuellen Ersatzbetrieb stummschalten, Takt- und Datenpfad elektrisch sicher auf die GP14-Verdrahtung umschalten und `clk src int` sowie `clk async` wählen. Nur speichern, wenn der Ersatzbetrieb auch beim nächsten Start aktiv sein soll.

## Tatsächlicher Aufbau vor der Integration

- Laufende Hardware mit York-I²S bei 88,2 kHz und 8× OSR. Die Konfiguration zeigte INTERNAL, ASYNC und eingeschalteten MCLK-Ausgang. GP13 war auf PIO0 geschaltet, GP14/15 auf PIO1 und GP20 auf GPIN0. Das GPOUT0-Register allein zeigt nicht, welches Signal am Pin erscheint.
- FC0 an GP20 ergab mit Intervall 15 etwa **22,57825 MHz** (Rohwert `0x000B0648`, Einheit 1/32 kHz). Unter derselben lokalen Zeitbasis ergaben die RX-DMA-Zähler über 54,875 s rund 88.196,36 Stereo-Frames/s. Das Verhältnis von etwa 256 passt zum Sollwert. FC0 und DMA wurden getrennt erfasst. Der Vergleich belegt weder absolute ppm-Genauigkeit noch eine feste Phase. Die Zähler blieben bei fünf Unterläufen und 39 Überläufen. Das FC0-Intervall wurde auf 10 zurückgestellt.
- [Taktwahl](../src/tcxo_ctrl.c) schaltet für AUTO und EXT die lokalen TCXO-Freigaben GP21/22 und prüft GP20 mit ±2 %. Bei Erfolg kann GP13 die halbe externe Frequenz ausgeben. Bei INTERNAL stammt GP13 aus PIO0. Ein eigener York-Modus muss beide OE-Leitungen inaktiv halten. Vorher klären, welche Treiber tatsächlich am Taktbus hängen.
- [Audio-Engine](../src/audio_engine.c) erzeugt BCK und WCLK über PIO1 aus clk_sys. [Soft-VCXO](../src/soft_vcxo.c) korrigiert in ASYNC den PIO-Teiler anhand der FIFO-Abweichung. SYNC setzt die Regelung aus. Er koppelt PIO1 nicht an GP20. Der [Pico SDK](https://www.raspberrypi.com/documentation/pico-sdk/hardware.html#hardware_pio) beschreibt den PIO-Teiler als Freigabe einzelner Systemtakte. GP14 hat laut RP2350-Pinmux GPIN1, GP13 hat GPOUT0. Ein einfaches Umschalten von GP14 auf GPOUT ist nicht möglich.

## Warum 32 Takte pro Ausgabewort?

Laut [PCM1704-Datenblatt, S. 7, Abb. 1 und 2](https://www.mouser.com/catalog/specsheets/texas%20instruments_pcm1704.pdf#page=7) übernimmt der Baustein bei fallendem WCLK die letzten 24 Bits. Das Ausgangssignal ändert sich an der zweiten steigenden BCLK-Flanke danach. Führende Füllbits sind zulässig. Der Entwurf verwendet durchlaufendes BCLK und getrennte L/R-Leitungen mit je acht Füllbits und 24 Nutzbits, MSB zuerst.

| Eingang kHz | OSR | Ausgang kHz | York-MCLK / BCLK MHz | MCLK je Eingangsframe | BCLK je Ausgangswort |
|---:|---:|---:|---:|---:|---:|
| 44,1 | 16 | 705,6 | 22,5792 | 512 | 32 |
| 48 | 16 | 768 | 24,576 | 512 | 32 |
| 88,2 | 8 | 705,6 | 22,5792 | 256 | 32 |
| 96 | 8 | 768 | 24,576 | 256 | 32 |
| 176,4 | 4 | 705,6 | 22,5792 | 128 | 32 |
| 192 | 4 | 768 | 24,576 | 128 | 32 |

Die Tabelle nennt Sollwerte für den York-Ausgang. Nur die Zeile 88,2 kHz wurde in dieser Untersuchung an GP20 geprüft. Die 512×-Angabe bezieht sich hier auf die **Basisrate**. Für reduzierte OSR, NOS, andere DACs und unabhängige Quellen wie S/PDIF gilt diese Tabelle nicht.

[Bestehendes PCM1704-Format](../src/dac_format.h) mit [PIO-Ausgabe](../pio/dac_out_burrbrown.pio) hat bei Stopped 24 Nutzbits und eine Pause von drei Bitzeiten, also 27 Bitzeiten je Wort. Continuous hat 24. Bei 768 kHz ergeben sich 20,736 bzw. 18,432 MHz. Die bisherige Ausgabe auf den nächsten York-Takt zu runden würde die Wortstruktur nicht korrekt umsetzen. GP13 mit dem vorhandenen Teiler 2 liefert nur 16 Takte je Wort.

## Architekturvergleich

| Variante | Eigenschaften | Entscheidung |
|---|---|---|
| INTERNAL + ASYNC | Erprobt bei sechs Raten. PIO-Teiler folgt dem RX-Füllstand. | Referenz und Rückfallbetrieb bei bestehender Verdrahtung |
| AUTO / EXT wie heute | Weitergabe von GP20/2 an GP13. PCM1704 hat keinen separaten MCLK-Eingang. | Kein direkter Nutzen für seine Wandlungsflanke |
| GP20 per PIO abtasten und BCLK auf GP14 nachbilden | Ausgabeflanken liegen auf dem Systemtaktraster. Bei 512 MHz und 24,576 MHz sind 20 oder 21 Systemzyklen möglich. 20 Zyklen dauern 39,0625 ns. | Verwerfen, weil die 40-ns-Grenze unterschritten werden kann |
| GP13 als GPOUT0 mit Teiler 1, geänderte BCLK-Verdrahtung | Möglicher Laboraufbau ohne separaten Taktpuffer. Die Verzögerung bis zum DAC und die relative Datenphase müssen geprüft werden. Der bisherige GP13-MCLK entfällt. | Zweite Wahl, keine direkte Freigabe |
| York-BCLK direkt verteilt, DATA und WCLK über Register | Die für die Wandlung maßgebliche BCLK-Flanke kommt direkt aus dem Audiotakt. Ausgangsregister entkoppelt die Datenphase vom Systemtaktraster. | Bevorzugter Prototyp |
| Externer FIFO mit CPLD-Serializer | Getrennte Taktdomänen, autonomer Rahmenzähler, ggf. Hardware-Mute bei Unterlauf. Mehr Logik und Schnittstellenaufwand. | Option bei höheren Anforderungen an Fehlerbeherrschung und weitere Formate |

## Vorgeschlagene Verdrahtung und Timing

```text
York MCLK ── Taktverteilung ─┬── PCM1704 L/R BCLK (Pin 2)
                            ├── GP20 / PIO1 WAIT
                            └── Register, Übernahme bei BCLK ↓
GP15 WCLK ─────────────────────► Register ──► beide WCLK (Pin 7)
GP16 DATA L ───────────────────► Register ──► DATA L
GP17 DATA R ───────────────────► Register ──► DATA R
GP14 ── bisheriger BCK-Pfad getrennt oder über definierten Umschalter
```

PIO stellt nach einer fallenden Flanke die Werte für die **nächste** fallende Flanke bereit. Das Register verzögert WCLK und Daten gemeinsam um einen Bittakt. WCLK fällt nach dem LSB, bleibt acht Füllbits LOW und während der 24 Datenbits HIGH. Die nächste steigende BCLK-Flanke nach jeder Registerübernahme liest das jeweilige Bit. Taktverteilung, Logikpegel, eventuelle Inversion und Laufzeiten am tatsächlichen Board prüfen.

| Prüfgröße am PCM1704 | Datenblattgrenze | Bei 24,576 MHz und idealer Symmetrie |
|---|---:|---:|
| BCLK-Periode | ≥ 40 ns | 40,690 ns, Reserve 0,690 ns |
| BCLK HIGH / LOW | je ≥ 14 ns | je 20,345 ns |
| DATA Setup / Hold | je ≥ 10 ns | vor Laufzeiten je 20,345 ns |
| BCLK↑ bis WCLK↓ und WCLK↓ bis BCLK↑ | je ≥ 10 ns | vor Laufzeiten je 20,345 ns |
| WCLK HIGH / LOW | jeweils länger als eine BCLK-Periode | 24 / 8 Perioden |

Bei 22,5792 MHz beträgt eine Periode 44,289 ns. Bei 24,576 MHz verbleiben für die späteste Datenankunft ideal 10,345 ns nach Abzug der Setup-Vorgabe. Bei nur 45 % LOW sind es 8,311 ns. Registerlaufzeit, Taktversatz, Leiterbahnen, Pegelwandler, Flankenunsicherheit und Messfehler davon abziehen. Hold separat mit der frühesten Ankunft prüfen. Zusätzlich Setup und Hold am vorgeschalteten Register prüfen. Bauteilauswahl erst anhand garantierter Min/Max-Werte über Temperatur, Versorgung und Last.

## Isolierter PIO-Machbarkeitstest

Nur für den nicht symmetrischen PCM1704. PIO1 mit Teiler 1, WAIT auf GP20, SET und OUT auf GP16/17, optionales Side-set auf GP15, Linksschieben und Autopull nach 32 Bits. Der [bestehende Packer](../src/dac_pack.h) liefert weiter 48 Bits je Stereopaar. Die acht SET-Operationen benötigen keine DMA-Wörter. Dieser Entwurf setzt das externe Register voraus.

```pio
.program york_pcm1704_probe
.side_set 1 opt
.wrap_target
    set x, 7
pad:
    wait 1 gpio 20
    wait 0 gpio 20
    set pins, 0 side 0
    jmp x-- pad
    set x, 23
bits:
    wait 1 gpio 20
    wait 0 gpio 20
    out pins, 2 side 1
    jmp x-- bits
.wrap
```

Pico SDK 2.3.1 pioasm, Version 1 des PIO-Ziels, Exit 0. Zehn 16-Bit-Instruktionen, in Hex `e027 2094 2014 f000 0041 e037 2094 2014 7802 0046`. Ein separates Ablaufmodell prüfte 512 und 307,2 MHz, beide Audiofrequenzen, 45/50/55 % Tastgrad und 64 Startphasen. 768 von 768 Kombinationen ergaben über je 16 Rahmen acht SET und 24 OUT an aufeinanderfolgenden fallenden Flanken. Annahmen waren zwei Takte Eingangssynchronisation, stabiles MCLK und stets gefülltes TX-FIFO. Das Modell prüft keine Padlaufzeiten, Metastabilität, DMA-Staus, Dateninhalte oder Taktabrisse. Keine Integration, kein Hardwaretest dieses Programms.

## Bedingungen für den Einsatz

1. York-Betrieb nur explizit mit I²S, passender Wortbreite und bestätigt gemeinsamem Takt freigeben. GP21/22 LOW halten. FC0 zur Familienerkennung verwenden und MCLK zu LRCLK über längere Zeit auf das ganzzahlige Verhältnis prüfen. Die bestehende ±2-%-Erkennung reicht dafür nicht.
2. Beim Wechsel zuerst stummschalten. Alte PIO- und DMA-Zustände verwerfen, Quelle stabilisieren, FIFO füllen und definierte Nullwörter ausgeben. Erst nach gültigem Lock und Relaiswartezeit freigeben. Für diesen Pfad darf die FIFO-Regelung den WAIT-Ablauf nicht nachstimmen.
3. Fehlenden MCLK, falsche Rate, FIFO-Drift und TX-Stillstand überwachen. Die [TX-Überwachung](../src/tx_guard.h) allein erkennt nicht jeden falschen Rahmen. Bei Taktverlust stumm bleiben, bis Takt und Wortgrenzen wieder stimmen. Ein automatischer interner Rückfall erfordert auch eine sichere physische BCLK-Umschaltung. Ohne Umschalter bleibt der DAC stumm.
4. Am Oszilloskop gleichzeitig BCLK, WCLK, DATA und York-Referenz messen, auf WCLK↓ triggern. Minimalperiode, Setup/Hold, zweite BCLK↑ und 32 Takte je Wort prüfen. Mit 48 kHz × 16 beginnen, danach alle sechs Raten, Pausen, USB-Stopp und Familienwechsel. Bei 48 kHz × 16 ist die Zeitreserve am kleinsten.
5. Analog bei gleicher Lautstärke, Filterung, Dither, NS und identischem Messaufbau gegen INTERNAL vergleichen. Neben 1 kHz einen höherfrequenten Sinus verwenden und Seitenbänder, Rauschen und THD+N dokumentieren. Eine Frequenzzählung allein bewertet keinen Jitter.
