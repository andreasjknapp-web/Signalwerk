# Änderungen gegenüber OnAir

Signalwerk übernimmt die Filter aus dem Programm „Filter“ (github.com/andreasjknapp-web/Filter) mit allen dortigen Fehlerbehebungen.

Grundlage: OnAir, Stand vom 26.11.2026 (github.com/adswill/OnAir, Branch `main`).
Jede Änderung ist im Quelltext mit „Filter fix“ (Fehlerbehebung) oder „Filter:“ (Anpassung) kommentiert.
Die Messwerte stammen aus `tests/test_filter_fixes.cpp`, einmal gegen den Originalcode und einmal gegen diesen Stand.

## Fehlerbehebungen

| # | Problem in OnAir | Ursache | Behebung | Vorher | Nachher |
|---|---|---|---|---|---|
| 1 | CTCSS-Squelch öffnet bei Nachbartönen (z. B. 159,8 Hz, wenn 162,2 Hz eingestellt ist) | Messblock 0,2 s: Töne unter ~5 Hz Abstand nicht unterscheidbar; Vergleich nur mit ±12 Hz | 0,8-s-Fenster, alle 0,2 s aktualisiert (4 Teilblöcke, phasenstetiger Oszillator); zusätzlich 6 dB Abstand zu beiden Nachbartönen der Normtabelle verlangt | 71 Fehlöffnungen | 0 Fehlöffnungen, kein Ton verpasst, Öffnen nach ≤ 0,8 s |
| 2 | Klarifier/CW-Tonhöhe erzeugt Spiegeltöne | Hilbert-Filter mit nur 63 Werten (Hamming) | 383 Werte, Kaiser-Fenster (β = 5), Verzögerung 4 ms | Spiegel 7,5 / 13 / 19 / 32 dB unter dem Nutzton (bei 300/500/700/1000 Hz) | 60 / 69 / 71 / 69 dB |
| 3 | Auto-Kerbe der Filterkette entfernt Sprache | NLMS-Linienverstärker mit 0,5 ms Verzögerung: stimmhafte Sprache ist darüber genauso vorhersagbar wie ein Pfeifton | Ersetzt durch den Tonverfolger der Klangbereinigung (`auto_notch.h`), je Kanal | Änderung 7,6 dB *größer* als die Sprache | Sprache unverändert; Pfeifton im Sprachband 22,7 dB gedämpft |
| 4 | Tonverfolger verliert Pfeiftöne mitten in Sprache | Spur wurde nach 5 Analysefenstern (~50 ms) ohne Treffer gelöscht – jede Silbe verdeckt den Ton | Spur hält 24 Fenster (~0,25 s); Bestätigung weiterhin erst nach 22 Treffern bei stabilem Pegel | Pfeifton bei 1234 Hz in Sprache: 0 dB gedämpft | 22–24 dB |
| 5 | Ein-/Ausschalten der Klangbereinigung klingt kurz „phasig“ | Überblendung von unverzögertem und um 5 ms verzögertem Ton, dazu leere Verzögerungsleitung | Kurzes Abblenden: Eingang 3 ms aus, dann Kettenausgang 3 ms ein (und umgekehrt) | 38,6 ms Mischklang je Umschaltung | 6,1 ms sauberes Ein-/Ausblenden |
| 6 | Nach Mono-Phase spielt der rechte Kanal alten Ton | Rechter Kanal wurde bei Mono nicht weitergerechnet | Rechter Kanal wird immer gerechnet | Übereinstimmung mit dem Eingang 5,2 dB | exakt |

## Anpassungen (kein Fehler)

- `dect2/common/ring.h`: ersetzt durch eine Minimalfassung (nur der Typ `cf32`); OnAirs Fassung hängt an Rust-Code.
- `lib/src/dsp_compat.cpp`: eigene, portable FFT (`fftSplit`) – OnAirs Fassung enthält SIMD- und macOS-Code, der hier nicht gebraucht wird.
- `noise_blanker.{h,cpp}`: Störaustaster aus `general_rx.cpp` als eigene Klasse, Verhalten unverändert.
- `auto_notch.h`: Tonverfolger aus `audio_cleanup.cpp` in eine eigene Datei verschoben, damit beide Ketten ihn nutzen.
- `std::popcount` statt `__builtin_popcount`, damit Visual Studio den Code übersetzt.

## Anpassungen für Visual Studio

- RNNoise: Arrays variabler Länge durch feste Größen ersetzt (Visual Studio kennt keine VLAs); Rechenweg unverändert.

## Signalwerk Stufe 1: Rack

- Rack mit Modulen, typisierten Anschlüssen (Audio; IQ, Text und Bild vorbereitet) und Kabeln; Verarbeitung in Signalreihenfolge
  in Blöcken von 10 ms auf einem eigenen Thread; Schleifen und unpassende Verbindungen werden abgelehnt.
- Jedes Gerät hat einen eigenen Puffer zwischen seinem Takt und dem Takt des Racks (einstellbar, Standard 40 ms).
- Module: Audioeingang, Ton abgreifen (Loopback), Testsignal, Klangbereinigung, Filterkette, Spektrum, Lautsprecher.
- Ketten speichern, laden, löschen; die aktuelle Verkabelung wird automatisch gesichert.
- Warnung bei Rückkopplung (Ton abgreifen und Lautsprecher auf demselben Gerät).
- Bekannte Grenze: Taktunterschiede zwischen Geräten werden durch gelegentliches Verwerfen bzw. Nachfüllen ausgeglichen (hörbar als kurzer
  Aussetzer); eine Abtastratenanpassung folgt.

## Signalwerk Stufe 2: Audio-Werkzeuge

Aus OnAir übernommen (Werkzeug-Familie „x40“), auf Ton aus einem Empfänger angepasst und geprüft:

| Messgerät | Fehler in OnAir | Behebung | Test |
|---|---|---|---|
| CW-Tastqualität | Zeichen- und Wortpause wurden nie berechnet: die vier Zuweisungen standen am Ende eines Kommentars und wurden nie ausgeführt – die Anzeige zeigte immer „-“ | Zuweisungen in eine eigene Zeile | PARIS mit 20 WpM: 20,0 WpM, Strich 3,10, Zeichenpause 3,2, Wortpause 7,4 |
| FSK-Analyse | Die Schrittrate wurde oft als Vielfaches erkannt: die stärkste Linie des quadrierten Signals ist oft eine Oberwelle, und ein Vielfaches tastet die Stufen genauso sauber ab. RTTY 45,45 Bd las 590,8 Bd, 50 Bd las 650 Bd | Schrittrate aus den Übergängen selbst (Impulsfolge: Linien bei allen Vielfachen, keine bei Bruchteilen; die unterste starke Linie ist die Rate) | 45,45 / 50 / 100 / 300 Bd richtig, Shift 170 / 450 / 850 / 200 Hz richtig |
| AFSK-Analyse | Der Space-Ton las etwa 2 % zu hoch (2242 Hz statt 2200): das 70. Perzentil der Periodenlängen enthält bei 1200 Bd Mischperioden an Tonwechseln | Nur Perioden innerhalb gleichbleibender Abschnitte (beide Nachbarn innerhalb 2 %), davon der Median | Mark 1196 Hz, Space 2203 Hz |

Weitere Anpassungen der Messgeräte:
- Anzeigen auf Deutsch.
- FSK-Analyse: kleinste Schrittrate und Blocklänge einstellbar (OnAir: 100 Bd, 2 s; Signalwerk für Ton: 30 Bd, 8 s), damit RTTY mit 45 Bd erkannt wird.
- AFSK-Analyse: Audio-Modus – nimmt den Ton direkt statt FM-demoduliertes Rohsignal; statt Hub (kHz) wird der Spitzenpegel (dBFS) angezeigt.
- CW und FSK bekommen das analytische Signal des Tons (Hilbert-Filter, 383 Werte), um die Mittenfrequenz nach 0 Hz verschoben.
- Zwei überflüssige Zeilen in der AFSK-Analyse entfernt (eine nie benutzte Spektrumkopie und eine leere Schleife).
- Die Messungen laufen im Verarbeitungs-Thread; die Anzeige liest alle 0,25 s einen Schnappschuss (OnAir las die Werte direkt).

Eigene Werkzeuge: Spektrum mit Wasserfall, Pegelmesser, Aufnahme (WAV, eigener Schreib-Thread), Datei abspielen (WAV/FLAC/MP3 über
miniaudio, eigener Lese-Thread). Werkzeuge reichen den Ton jetzt unverändert weiter.

Oberfläche: lange Modulnamen und Zustandszeilen werden sauber gekürzt (vorher konnte die Kürzung ein Umlaut-Zeichen zerschneiden).

## Signalwerk Stufe 3: RTL-SDR und Empfänger

Übernommen aus OnAir: Mischer, Halbband-Dezimator und Tiefpass-Entwurf (`qo100_dsp`, `dmr_dsp`) als `lib/src/iq_dsp.cpp`,
der exakte Umtaster (`exact_resampler.cpp`, nur der Diagnose-Aufruf entfernt), Kanalbreiten, Filterkanten und Demodulation des
allgemeinen Empfängers (`general_rx.cpp`), der AM-Prozessor und der Störaustaster.

Neu geschrieben statt übernommen:

- **Empfängerkern** (`app/modules/receiver.cpp`): OnAirs `general_rx.cpp` hängt an Tonausgabe, Aufnahme, Telemetrie, QO-100- und
  USB-Code. Signalwerk hat dafür eigene Module, deshalb ein schlanker Kern mit demselben Signalweg
  (Mischen → Halbieren → Umtasten → Kanalfilter → Demodulator). Die Rauschsperre arbeitet mit einer Schwelle in dBFS statt
  OnAirs automatischer Rauschschätzung; Stereo-UKW gibt es noch nicht (WFM ist mono).
- **Takt-Ausgleich:** der Stick hat seinen eigenen Quarz. Das RTL-SDR-Modul hält seinen Puffer bei etwa 40 ms, indem es je Block
  ein paar Abtastwerte mehr oder weniger nimmt; der Empfänger gleicht den Rest über den Umtaster aus (höchstens 0,1 %, mit
  Totband, damit die Tonhöhe nicht schwankt).
- **RTL-SDR:** OnAir lädt `rtlsdr.dll` zur Laufzeit. Signalwerk baut den Treiber von RTL-SDR Blog (mit V4-Unterstützung) samt
  libusb fest ein. Einzige Änderung am Treiber: `min()` wird auch definiert, wenn `windows.h` mit `NOMINMAX` eingebunden ist.

Gemessen in `tests/test_receiver.cpp` mit dem IQ-Testsignal bei 240 kS/s, 1,024 und 2,048 MS/s: AM-Töne im erwarteten
Verhältnis (1 kHz : 400 Hz = 0,67 : 0,33), USB- und LSB-Zweiton je 0,50, CW-Ton 700 Hz, NFM und WFM 1 kHz zu 100 % des Tons,
Klick im Spektrum-Explorer stimmt den Empfänger um, keine Aussetzer bei ±12 % schwankenden Blockgrößen.

## Signalwerk Stufe 4: IQ-Messgeräte und Störungssuche (erstes Paket)

Übernommen aus OnAir (`core/src/x40`): 14 Messgeräte und 8 Störungssucher, Texte ins Deutsche übersetzt
(`tools/translate_x40_stufe4.py`), Rechenweg unverändert bis auf die Fehlerbehebung unten. Ein gemeinsames Modul
(`app/modules/iq_meters.cpp`) mischt den Kanal auf 0 Hz und dezimiert ihn auf die Rate aus OnAirs Tabelle, bzw. gibt das
ganze Band weiter.

### Fehlerbehebung

| Problem in OnAir | Ursache | Behebung | Vorher | Nachher |
|---|---|---|---|---|
| Phasenrauschmesser zeigt auf einem sauberen Träger Nebenlinien alle 16 kHz und einen zu hohen Boden; alle Messgeräte mit großer FFT betroffen | `fftx` rechnete die Drehfaktoren schrittweise in `float` (`w *= wl`); nach 2^17 Schritten ist der Fehler groß | Drehfaktoren in `double` gerechnet, alle 1024 Schritte neu aus cos/sin, als Tabelle | Nebenlinie −86 dBc bei 16 kHz, Boden −150 dBc/Hz | keine Linie über −157 dBc (Rechengenauigkeit), Boden −195 dBc/Hz |

### Prüfung

`tests/test_iq_meters.cpp` speist jedes Gerät mit einem künstlichen IQ-Signal bekannter Eigenschaften (1,024 MS/s, wie vom Stick
in 10-ms-Blöcken) und vergleicht:

| Gerät | Signal | Erwartet | Gemessen |
|---|---|---|---|
| Frequenzgenauigkeit | Träger +37,5 Hz neben der Abstimmung | +37,5 Hz | +37,50 Hz |
| Belegte Bandbreite | 51 Töne in ±10 kHz | ≈ 20 kHz | 20,06 kHz |
| Crest-Faktor | Träger / Gaußrauschen | 0 dB / CCDF 1 % 6,6 dB | 0,00 / 6,6 dB |
| FM-SINAD | 1 kHz, 3 kHz Hub | Ton 1000 Hz, Hub 3,00 kHz | 1000 Hz, 3,00 kHz, > 30 dB |
| NFM-Hub und CTCSS | 2 kHz Sprache + 88,5 Hz mit 500 Hz | 88,5 Hz, 500 Hz, 2,0 kHz | erkannt, innerhalb der Toleranz |
| SSB-Sendertest | Zweiton mit IMD3 −30 dB | −30 dB | −30 dB (±1,5) |
| SDR-Eingangszustand | 1 dB IQ-Verstärkungsfehler | 1,0 dB | 1,0 dB |
| Dauerträger | 3 Träger | 3 | 3 |
| Burst-Finder | 5-ms-Burst alle 0,5 s | 0,500 s | 0,500 s |
| Datenstrom-Aussetzer | alle 0,7 s ein Abtastwert weniger | 5 Lücken | 5 |
| Stromleitungs-Störer | 100 Impulse/s | 100 Hz, Stromleitung | 100,00 Hz |
| Frequenzspringer | 10 Kanäle, 25 kHz, 100 Sprünge/s | 100/s, 25 kHz | 100,0/s, 25,02 kHz |
| Kanalbelegung | 1 s von 4 s belegt | 25 % | 26,2 % |
| Intermodulation | 2·f1−f2, kubisch zu den Signalen | folgt dem Gesetz | Steigung 1,00, Korrelation 1,00 |
| Nebenwellen und Spiegel | Spiegel 35 dB darunter | 1 Spiegel, 35 dB | 35 dB |
| Spektrale Kurtosis | gepulster Störer + Dauerträger | beide | beide |
| Rauschboden-Logger | gleichmäßiges Rauschen | nichts erhöht | 0 von 16 |
| Modulationsqualität | QPSK 25 kBd, ~30 dB | QPSK, 25 kBd | QPSK, 25 000 Bd, MER 27 dB |
| Phasenrauschen | Random-Walk-Phase | −20 dB je Dekade | −89,7 / −109,7 dBc/Hz |
| Sender-Frequenzstabilität | Einschwingen von +300 Hz | Anfang > 100 Hz, Ende ≈ 0 | +151 / 0 Hz |
| Sendezeit-Logger | 2 s an, 3 s aus | 4 Aussendungen | 4 |
| Rauschzahl (Y-Faktor) | Rauschsprung 3 dB | Y = 3,0 dB | 3,00 dB |

## Signalwerk Stufe 4: Spektrum-Analysator, Signal-Werkbank, IQ-Aufnahme (zweites Paket)

Übernommen aus OnAir: der Durchlauf-Scanner (`sweep/sweep.cpp`, `sweep_io.cpp`), die Signal-Werkbank (`wb/*`: Quelle, Spektrogramm,
Messen, Demodulieren, Bits, Testsignale, Export) und das Lesen von IQ-Dateien (`source/iq_file.cpp`). Dazu OnAirs eigene Tests
(`tests/onair/`: wb_bits, wb_demod, wb_measure, wb_source, sweep) – sie laufen alle unverändert durch.

Weggelassen oder ersetzt:

- **Signal-Erkennung** in der Werkbank (OnAirs `engine/sig_ident`, rund 2000 Zeilen mit den Tabellen aller Betriebsarten): nicht übernommen.
- **FFmpeg** für Audiodateien: ersetzt durch miniaudio (WAV, FLAC, MP3).
- **BLUE-Format** (X-Midas): nicht übernommen.
- **SigMF- und WAV-Lesen:** in OnAir in einer Rust-Bibliothek; in Signalwerk als kleines C++ (`files_proto_sw.cpp`).
- **Thread-Pool und Automationen** im Durchlauf-Scanner: entfernt (der Durchlauf rechnet auf seinem eigenen Thread).

### Fehlerbehebungen

| Problem | Behebung |
|---|---|
| Dateien über 2 GB: Größe über `ftell` (unter Windows 32 Bit) | `std::filesystem::file_size` |
| Pfade mit Umlauten unter Windows (`fopen`) | UTF-8-sicheres Öffnen (`u8fopen`) |
| SDR#- und HDSDR-Aufnahmen: Mittenfrequenz im `auxi`-Block wurde nicht gelesen | wird gelesen; der Dateiname bleibt Ersatz |
| Kleine IQ-WAV-Dateien wurden als Audio geöffnet | eine Stereo-WAV mit Frequenzangabe ist eine IQ-Aufnahme, gleich wie groß |
| Meldungen der Werkbank auf Englisch | auf Deutsch |

### Prüfung

- `tests/test_iq_files.cpp`: IQ-Testsignal aufnehmen (SigMF und IQ-WAV) und wieder abspielen: SigMF bitgenau, WAV innerhalb der 16-Bit-Rundung (2,6·10⁻⁵), Rate und Mittenfrequenz kommen zurück.
- `tests/test_workbench.cpp`: Spektrum-Analysator über 86–108 MHz mit künstlichem Band findet alle Träger; Werkbank misst an einem 2-FSK-Signal 1200,0 Bd und demoduliert 2999 Bits ohne Fehler; Schnappschuss vom IQ-Eingang, darin der AM-Sender mit 2 kHz belegter Bandbreite.

## Fehlerbehebung 28.11.2026: Maus im Rack

Die Module ließen sich nicht am Kopf verschieben, und der Ein/Aus-Schalter auf den Modulen reagierte nicht. Ursache: die unsichtbare
Schaltfläche des Hintergrunds (zum Verschieben der Ansicht) lag über allem, und ImGui gibt die Maus dem zuerst angelegten Element.
Behebung: der Hintergrund lässt Überlappung zu (`SetNextItemAllowOverlap`). Neuer Test `tests/test_ui_mouse.cpp` mit simulierter Maus:
Modul ziehen, Schalter, Kabel abziehen und wieder stecken, Ansicht verschieben, Auswahl – ohne die Behebung schlagen 4 Prüfungen fehl.

## Signalwerk Stufe 6a: Decoder für Kurzwellen-Ton

Übernommen aus OnAir: Wetterfax und NAVTEX (`marine_fax`, `marine_navtex`, `marine_dsp`), RTTY (`rtty`, `rtty_auto`), die Kbd-Familie
(Olivia, Contestia, MFSK, THOR, DominoEX, Hellschreiber), der PSK- und der CW-Empfänger (mit Morse-Sprachmodell und Handschrift-Erkennung).
Neu in Signalwerk: die Module in `app/modules/decoders.cpp` – Ton (48 kHz) → analytisches Signal bzw. 8 kHz → Decoder; Text, Bild, Speichern.

### Anpassungen

- **PSK- und CW-Empfänger** verlangten mindestens 250 kHz Abtastrate (für IQ vom Stick gedacht). Sie arbeiten auch mit dem 48-kHz-Ton
  eines Empfängers; die Grenze ist auf 48 kHz gesenkt.
- **Tonausgabe, PSK Reporter, Diagnose** der Decoder: durch stumme Platzhalter ersetzt (`onair_stubs.cpp`); Signalwerk gibt den Ton über den Rack-Ausgang weiter.
- **NAVTEX-Themen** (Navigationswarnung, Wetterwarnung, Eisbericht …) auf Deutsch.
- **Wetterfax als PNG:** eigener kleiner PNG-Schreiber (Graustufen, ohne Zusatzbibliothek).

### Fehlerbehebung

| Problem in OnAir (bei Ton statt IQ) | Ursache | Behebung | Vorher | Nachher |
|---|---|---|---|---|
| CW-Empfänger meldet im Rauschen Dutzende Scheinsignale mit Buchstabensalat | Rauschboden = Median des ganzen ±7-kHz-Fensters; beim Ton eines Empfängers ist die untere Hälfte (und alles außerhalb des Empfängerfilters) leer, der Median liegt weit unter dem echten Rauschen | Rauschboden nur aus dem Durchlassbereich (300–2700 Hz, `setFloorBandHz`) und dort nur aus den Bins, die Rauschen tragen (bis 20 dB unter dem 90-%-Wert) | 24 Signale bei 2 Sendern | 2 Signale; mit 500-Hz-CW-Filter 1 |

### Prüfung

`tests/test_decoders.cpp` speist jedes Modul mit dem Ton, den ein Empfänger liefern würde (48 kHz, mit Rauschen), erzeugt von OnAirs eigenen Testsendern:
RTTY 45,45 Bd/170 Hz mit automatischer Suche, Olivia 8/250, zwei PSK31-Signale gleichzeitig, zwei CW-Sender (20 und 28 WpM) gleichzeitig,
ein CW-Sender hinter einem 500-Hz-Filter, eine NAVTEX-Meldung (SITOR-B, zweimal gesendet), eine Wetterkarte (IOC 576, 120 U/min, 240 Zeilen) –
alle Texte werden gelesen, die Karte hat 1809 Bildpunkte Breite und landet als PNG im Ordner. Dazu laufen OnAirs eigene Tests der Decoder
(`tests/onair/test_cw_*`, `test_psk_*`, `test_hfdig_*`).

## Signalwerk Stufe 6b: Decoder am RTL-SDR-Stick

Übernommen aus OnAir: die Empfänger für ADS-B (`adsb_rx`, `adsb_demod`, `adsb_track`, `adsb_trust`, `adsb_reg`), AIS (`ais_rx`, `ais_phy`,
`ais_apps`, `ais_alerts`, `ais_anomaly`, `ais_sat`, `ais_mid`), APRS/Packet (`packet_rx`, `packet_demod`, `packet_fec`, `packet_path`, `aprs_board`),
POCSAG/FLEX (`pager_rx`, `pager_combine`, `pager_intel`, Fünftonfolgen `seq_decoder`) und die 433-MHz-Sensoren (`ism_*`, `sigfox_proto`),
dazu ihre Testsender. Die Protokollschichten von ADS-B, AIS/NMEA, AX.25/APRS und POCSAG/FLEX gibt es in OnAir nur noch in Rust: die
Kisten `onair_common`, `onair_proto`, `onair_adsb`, `onair_ax25`, `onair_pager` liegen unverändert in `third_party/onair_rs` und werden als
eine `no_std`-Bibliothek gebaut. Reed-Solomon für FX.25: Phil Karns Bibliothek (LGPL, `third_party/karn_rs`).
Neu in Signalwerk: die Module in `app/modules/rtl_decoders.cpp` – IQ durchreichen, ein Ring von einer halben Sekunde zu einem eigenen
Decoder-Thread (ein langsamer Decoder hält das Rack nie auf; verworfene Abtastwerte werden angezeigt), Tabellen, Speichern als CSV.

### Anpassungen

- **Regel-Automatik, Datenweiterleitung (SBS, Beast, AIS- und APRS-IS-Feeds, KISS), Wireshark-Ausgabe, Sitzungsstatistik, Seenot-Lagebild,
  fremde ADS-B-Quellen, Satellitenbahnen:** in Signalwerk nicht vorhanden; stumme Platzhalter in `onair_stubs_rtl.cpp`.
- **Deutsche Anzeige:** Schiffsarten und Navigationsstatus, Gerätearten und Messwerte der Sensoren (Temperatur, Luftfeuchte, Wind …),
  Höhen und Geschwindigkeiten zusätzlich in m und km/h.

### Fehlerbehebung

| Problem | Behebung |
|---|---|
| `__builtin_popcount` (nur GCC/Clang) in ADS-B, Pager-Kombinierer und AX.25 – mit Visual Studio nicht übersetzbar | `std::popcount` (C++20) |

### Prüfung

`tests/test_rtl_decoders.cpp` speist jedes Modul mit einem IQ-Band, wie es der Stick liefert (Mittenfrequenz wie beim echten Abstimmen),
aus OnAirs Testsendern: zwei Flugzeuge mit Rufzeichen, Höhe und Position (2,4 MS/s, Rauschen); OnAirs AIS-Szene mit gut zehn Schiffen,
Landstation und Seezeichen (alle mit Position, die meisten mit Namen); der APRS-Zyklus (alle Rahmen); ein POCSAG-1200-Funkruf mit
„Grüße … schön“; drei Funksensoren (Nexus, LaCrosse, Bresser 6-in-1) mit ihren Werten. Dazu: Stick auf falscher Frequenz wird gemeldet.

## Signalwerk Paket 6c: ADS-B ausgebaut

Die Daten lieferte OnAirs ADS-B-Empfänger schon; neu ist, was Signalwerk davon zeigt (`app/modules/rtl_decoders.cpp`, `app/ui/map_view.cpp`):

- **Karte** (`map_view`): Web-Mercator, OpenStreetMap-Kacheln über WinHTTP (zwei gleichzeitig, eindeutige Kennung, nach 403/429 keine Anfragen mehr),
  zwischengespeichert, mit stb_image dekodiert; ohne Kacheln OnAirs grober Weltumriss (`worldlow.h`). Flugzeuge als Pfeile in Höhenfarben,
  Spuren, Namen mit Flugfläche, Reichweitenringe und Empfangsbereich um den eigenen Standort, Klick wählt, Ziehen/Rad verschiebt/zoomt.
- **Detailbereich** je Flugzeug, **Wetter**-, **Reichweiten**- und **Warnungs**-Reiter; Länder, Flugzeugklassen, Notfälle, TCAS-Texte und die
  Gründe des Vertrauenswerts (`adsb_trust.cpp`) auf Deutsch.

### Prüfung

`tests/test_map_view.cpp`: Web Mercator in beide Richtungen (auch an den Rändern, Zoom 3–15), Frankfurt in Kachel 8/134/86, Abstände in km,
eine Kachel aus dem Zwischenspeicher dekodiert (ohne Netz). `tests/test_rtl_decoders.cpp`: mit eigenem Standort Entfernung und Richtung
eines nach Osten fliegenden Flugzeugs (20 km, 67°), seine Spur und die gezählten Positionen der Reichweite.

## Signalwerk: RTL-SDR-Sticks zentral verwaltet (30.11.2026)

### Fehlerbehebung

| Problem | Ursache | Behebung |
|---|---|---|
| Nach Benutzen des Spektrum-Analysators startet das RTL-SDR-Modul nicht mehr („Stick lässt sich nicht öffnen“), auch nach Programmneustart | Der Analysator bleibt in der gespeicherten Kette, läuft bei jedem Start mit und öffnet den Stick – oft vor dem RTL-SDR-Modul. Er ließ sich nicht ausschalten und gab den Stick auch nach einem Fehler nicht frei. | Stick-Verwaltung: ein Modul je Stick, das zweite sagt, wer ihn hat; das RTL-SDR-Modul startet zuerst; der Analysator hat einen Schalter „Analysator an“ und gibt den Stick bei Fehler oder Ausschalten sofort frei |
| Programm hängt beim Beenden oder beim Neustart des Durchlaufs, wenn der Stick keine Daten mehr liefert | `rtlsdr_read_sync` (RTL-SDR-Blog-Treiber) wartete ohne Zeitgrenze | höchstens 1 s warten, dann meldet der Analysator „Der Stick liefert keine Daten mehr“ |

### Neu

- **Einstellungen → RTL-SDR-Sticks:** alle gefundenen Sticks mit Hersteller, Seriennummer und eigenem Namen; je Stick Frequenzkorrektur (ppm),
  Standard-Verstärkung und Bias-T, gespeichert in `%APPDATA%\Signalwerk\sticks.ini` (je Seriennummer); wer den Stick gerade benutzt, mit „freigeben“.
  Änderungen gelten sofort für das Modul, das den Stick benutzt. Dieselben Einstellungen auch im RTL-SDR-Modul und im Analysator (aufklappbar).
- Verstärkung im Modul: „wie Stick“ (neu, Voreinstellung), „automatisch“ oder „von Hand“. ppm und Bias-T aus alten Ketten wandern beim ersten Start in die Stick-Einstellungen.
- RTL-SDR-Modul: „Neu verbinden“, wenn der Stick nicht offen ist.

### Prüfung

`tests/test_sticks.cpp`: Einstellungen überstehen einen Neustart, ein zweites Modul bekommt einen belegten Stick nicht (und erfährt, wer ihn hat),
„freigeben“ erreicht nur das Modul, das den Stick hält, danach kann ein anderes ihn nehmen.

## Signalwerk Stufe 7: SDR-Modul aus OnAir

Übernommen aus OnAir: die Netz-Empfänger `source_kiwisdr`, `source_rtltcp`, `source_spyserver` mit `tcp_client.h`, `ws_client.h`, `kiwisdr_proto.h`,
`kiwi_list.cpp` und der Rust-Kiste `onair_net` (Protokolle, WebSocket) samt `net_proto_rs.cpp`; die automatische Verstärkung `autogain*.cpp`,
`gain_meter.cpp`; OnAirs volle `source.h` (Empfänger-Schnittstelle) und `ring.h`.
Neu in Signalwerk: `app/modules/sdr.cpp` (ersetzt `rtl_sdr.cpp`, Typ-Kennung bleibt `rtl_sdr`), `app/core/http.cpp` (eine WinHTTP-Abfrage für
Kartenkacheln und die KiwiSDR-Liste), die Schnittstelle `IqTunable` mit `gIqSourceOf` (der IQ-Quellmodul vor einem Modul, über die Kabel).

### Anpassungen

- **Auto-Gain ohne OnAirs Engine:** der Adapter `EngineAgIo`/`autogainRun(Engine&, …)` und `qualityFrom(RxTelemetry)` sind entfernt; Signalwerk
  füttert den Regler selbst (Messung im Rack-Faden, Regelschritt im Oberflächen-Faden).
- **KiwiSDR:** meldet sich als `ident_user=Signalwerk` statt `OnAir`.
- **DVB-T2-Generator:** `t2gen.h` ist ein leerer Platzhalter (`TxParams`), nur damit `source.h` übersetzt.
- **Stubs** (`onair_stubs_sdr.cpp`): die Einstellungs-Beschreiber aus OnAirs `source.cpp` (kopiert), Fähigkeiten der nicht angebotenen Netz-Radios (leer).

### Prüfung

`tests/test_sdr.cpp`: ein ADS-B-Decoder hinter einem Explorer findet das SDR über die Kabel und stellt es auf 1090 MHz / 2,4 MS/s; ein KiwiSDR lehnt
1090 MHz mit Begründung ab und nimmt 7,074 MHz; ein kleiner rtl_tcp-Server auf demselben Rechner liefert IQ (Ton bei einem Viertel der Rate),
das Modul gibt es mit 2,048 MS/s weiter, der Server bekommt 100 MHz und nach dem Umstimmen 145,8 MHz; die automatische Verstärkung auf einem
nachgebildeten Stick (Antennenrauschen, starker Träger, Eigenrauschen, 8 Bit, Begrenzung) endet „fertig“ bei 32,8 dB mit Reserve.

## Signalwerk: Start mit Werkseinstellungen (30.11.2026)

- Signalwerk startet jetzt immer mit der Standardkette (Audioeingang → Klangbereinigung → Filterkette → Lautsprecher, Spektrum), nicht mit der
  zuletzt benutzten Kette. Abschaltbar unter Einstellungen („Immer mit Werkseinstellungen starten“, `start_werkseinstellung` in `signalwerk.ini`).
- Die letzte Sitzung geht nicht verloren: sie wird beim Start als `vorherige_sitzung.swk` aufgehoben und lässt sich unter Kette → „Vorherige Sitzung laden“ zurückholen.
- Unverändert bleiben die Stick-Einstellungen (Name, ppm, Bias-T), die gemerkten Verstärkungen und die gespeicherten Ketten.
- Prüfung: `tests/test_start_default.cpp`.

## Übernommen aus SDRangel (Stufe 8)

- `third_party/wdsp`: WDSP von Warren Pratt (NR0V) in der Fassung von SDRangel (GPL-3.0): EMNR (NR2), ANR (NR1), ANF und WCPAGC unverändert;
  `fftw3.h` ist ein kleiner Ersatz (Radix-2-FFT, sonst direkte DFT), damit FFTW nicht mitgebaut werden muss; `export.h` setzt `WDSP_API` leer.
- rigctl-Server: Protokoll wie SDRangels `rigctlserver`, ergänzt um `\dump_state` (in der Form von gqrx), `\chk_vfo`, VFO, PTT und Split,
  damit WSJT-X und fldigi sich ohne Fehlermeldung verbinden.
- Frequenz-Scanner: Ablauf nach SDRangels „Frequency Scanner“ (Kanäle im Band gleichzeitig messen, sonst Band weiterschieben), eigene Umsetzung.

## Paket 9b: ADS-B nach dem Vorbild von tar1090

- Höhenfarben: die Skala aus tar1090s `config.js` (Farbton und Helligkeit je Höhe), nachgerechnet in `app/modules/adsb_extra.cpp`.
- Militär-Adressbereiche: die Liste aus tar1090-db (`ranges.json`); Datenbank-Format und dbFlags (Militär, interessant, PIA, LADD) wie readsb.
- Die Datenbank selbst (tar1090-db, Mictronics) wird nicht mitgeliefert, sondern auf Knopfdruck geladen.
- Flaggen: flag-icons (MIT) als Atlas `app/assets/flags.png`, erzeugt mit `tools/make_flags.cpp`.

## Vorrang-Paket: Sprache sauber machen (01.12.2026)

### Neu
- **Sprachentrauscher (DeepFilterNet 3):** C-Schnittstelle von DeepFilterNet (Stand 7b14b89), zur Laufzeit geladen (`df.dll`), im
  Windows-Build aus dem Quelltext gebaut. Fehlt die Bibliothek, meldet das Modul es klar und lässt den Ton durch.
- **Automatische Filterstärke:** Dämpfungsgrenze = 6 dB + (Höchstwert − 6 dB) · (25 dB − Störabstand) / 20 dB, Störabstand aus
  DeepFilterNet selbst, geglättet.
- **Sprachprozessor:** Hochpass → Präsenz (2 kHz) → Pausen-Absenkung unter dem Rauschboden (kleinster Blockpegel der letzten 2 s)
  → Verdichter (weiches Knie) → Begrenzer −1 dBFS.
- **Vorher/Nachher-Taste (F2):** umgeht alle Klangfilter gemeinsam, ohne die gespeicherten Umgehen-Schalter zu ändern.
- DPDFNet als Vergleichskandidat vorgemerkt (noch nicht eingebaut).

### Prüfung
- `tests/test_speech_chain.cpp`: Rauschboden ±3 dB, Präsenz-Anhebung ≈ 6 dB, Begrenzer, Vorher/Nachher = Eingang;
  DeepFilterNet (in der Windows-CI Pflicht): weißes Rauschen > 15 dB gedämpft, 12-dB-Grenze wird eingehalten.

## Paket 10a: Sender-Wecker, RTTY, Wetterfax-Galerie (01.12.2026)

### Fehlerbehebung
| # | Problem | Ursache | Behebung | Vorher | Nachher |
|---|---|---|---|---|---|
| 10a-1 | RTTY „Automatisch“ fand nie etwas anderes als 45,45 Bd / 170 Hz | Das Modul schaltete die Automatik ein und setzte danach Geschwindigkeit, Shift und Polarität – das schaltet sie im Decoder wieder aus | Handwerte nur ohne Automatik, Automatik zuletzt; eine Auswahl von Hand schaltet die Automatik aus | DWD 50 Bd / 450 Hz und umgekehrte Polarität: kein Klartext | beide gelesen (`test_decoders rtty_dwd`, `rtty_rev`) |

### Neu
- **Sender-Wecker** (`app/modules/wecker.cpp`): melden (Wache im IQ-Band, ein Alarm je Auftauchen) und einschalten (Zeitfenster UTC,
  SDR + Empfänger + Betriebsart, danach zurück). Die Betriebsart reist mit der Marke (`Signal::markMode`) zum Empfänger.
- **Wetterfax-Galerie** mit Film derselben Karte (Sendezeit ±10 min).

### Prüfung
- `tests/test_wecker.cpp`, `tests/test_fax_gallery.cpp`, `tests/test_decoders.cpp` (neu: rtty_dwd, rtty_rev).

## Paket 10b: Pi-Universalempfänger und Sensor-Logbuch (01.12.2026)

### Neu
- **Pi-Helfer** (`pi/signalwerk-pi.py`, Dienst, `install.sh`): ein Stick, von Hand umschaltbar ADS-B (readsb) ↔ 433 MHz (rtl_433,
  433,92 / 868,3 / 315 MHz im Wechsel, mit Pegel); Steuerung Port 30100, Sensoren als JSON-Zeilen auf Port 30433.
- **Sensoren aus dem Netz** (`lib/src/dec/ism/ism_netin.cpp`): rtl_433-JSON über TCP, deutsche Feldnamen und Einheiten.
- **Sensor-Logbuch** (`app/modules/sensor_log.cpp`): 10 Byte je Meldung, eine Datei je UTC-Tag; Gruppen, Rhythmus, Entfernung, bewegt,
  Seite bei zwei Empfängern, Tagesmuster, 30-Tage-Leiste, Signalverlauf, unbekannte Signale; Namen automatisch oder eigene.
- **Umschalter** im ADS-B- und Sensoren-Modul; **Bänder wechseln** für den Stick am PC.

### Prüfung
- `tests/test_sensors.cpp`: JSON-Zeile, Netzempfang ins Modul und ins Logbuch, Steuerbefehl an den Pi-Helfer, Auswertung (immer da /
  neu / verschwunden, Rhythmus, Entfernung, bewegt, Seite), Liste übersteht Neustart, unbekannte Signale.
- Pi-Helfer lokal mit nachgebildetem systemctl und rtl_433 geprüft (Umschalten, JSON-Weitergabe, Fehlerbefehl).

## Paket 10c: AIS am Rhein (01.12.2026)

### Neu
- **Inland-AIS** (DAC 200 FI 10) im AIS-Modul: ERI-Schiffsart deutsch, ENI, Maße, Tiefgang, beladen/leer, blaue Kegel; Fahrtrichtung
  zu Berg / zu Tal aus Kurs und Fließrichtung.
- **Rhein-Karte**, **Schiffs-Logbuch** (`app/modules/ais_log.cpp`, ein Besuch je Zeile, Monatsdateien) und **Auswertung** (Stammgäste,
  Tageszeiten, Wochentage, Rekorde).
- **Pegel** von PEGELONLINE (`stations.json`, Trend aus den letzten 3 Stunden); kleiner JSON-Leser `app/core/json_lite.h`.

### Prüfung
- `tests/test_ais_rhein.cpp`: zwei Binnenschiffe als echte AIS-Bursts (Position + Inland-Daten) durch das Modul, Richtung, Logbuch,
  Wiederkehr nach zwei Stunden, Auswertung, Antwort von PEGELONLINE.

## Paket 10d: Funkbude-Kopplung (01.12.2026)

- `tools/funkbude/signalwerk_kopplung.py`: Verbindung zu Signalwerks rigctl-Server (Frequenz/Betriebsart verfolgen, abstimmen,
  Neuverbindung), EiBi-Zeit- und Tageslogik (über Mitternacht, „Mo-Fr“, „1245“), Senderfinder, EiBi-Leser; Anleitung zum Einbau.
- Geprüft mit `test_signalwerk_kopplung.py` gegen einen nachgebildeten und gegen den echten rigctl-Server (`test_rigctl --halten`).

## Paket 10e: Radio-Pi (02.12.2026)

- `pi/radio-pi/install.sh`: Radio-Pi in einem Schritt (RTL-SDR-Blog-Treiber, DVB-Treiber sperren, rtl_tcp-Dienst, Stickprüfung).
- SDR-Modul, Quelle rtl_tcp: Bias-T, Kurzwelleneingang (automatisch / I / Q), Frequenzkorrektur, Knopf „Radio-Pi eintragen“.
- `tests/test_sdr.cpp`: die Einstellungen kommen als rtl_tcp-Befehle beim Server an (0x0e Bias-T, 0x09 Direkt Q, 0x05 ppm, 250 kS/s).
