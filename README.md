# Signalwerk

Ein Funk-Baukasten für Windows: Bausteine (Module) aus [OnAir](https://github.com/adswill/OnAir) werden zu einem Signalweg
zusammengesetzt – zum Beispiel KW-Radio → Klangbereinigung → Filterkette → Lautsprecher, oder SDR → Spektrum → Empfänger → Lautsprecher.

**Stand: Stufe 9** – Oberfläche „Bühne + Signalweg“; Filter, Audio-Werkzeuge, SDR-Modul (Stick, KiwiSDR, rtl_tcp, SpyServer),
Decoder für Kurzwelle und RTL-SDR, 24 IQ-Messgeräte und Störungssucher, WDSP-Rauschminderung, Frequenz-Scanner, rigctl-Server.
MIDI folgt (siehe Strategiepapier).

## Module

| Modul | Art | Was es macht |
|---|---|---|
| RTL-SDR-Stick | Quelle (IQ) | RTL-SDR Blog V3 und V4, Nooelec NESDR SMArt v5 u. a.: Frequenz, Bandsprung, Abtastrate, Verstärkung, Kurzwelle (V4: Aufwärtsmischer, V3/v5: Direktabtastung unter 24 MHz), ppm, Bias-T |
| IQ-Datei | Quelle (IQ) | Spielt IQ-Aufnahmen in Echtzeit ab: SigMF, IQ-WAV (SDR#, HDSDR; Frequenz aus dem auxi-Block), cu8, cs8, cs16, cf32 (Rate aus dem Namen oder einstellbar), auch Stereo-Audio als IQ; Stelle, Pause, Wiederholen |
| IQ-Testsignal | Quelle (IQ) | Ein IQ-Band mit AM-, USB-, CW- und NFM-Sender, Rauschen und auf Wunsch Zündfunken – zum Üben ohne Stick |
| Audioeingang | Quelle | Ton von Line-In (KW-Radio), Mikrofon, USB-Soundkarte, virtuellem Audiokabel |
| Ton abgreifen | Quelle | Nimmt auf, was ein Ausgabegerät abspielt (Windows-Loopback) – z. B. das SDR-Programm auf HDMI oder Headset |
| Testsignal | Quelle | Sinus, Zweiton, Wobbelton, Rauschen oder sprachähnlicher Ton mit Pfeifton und Brummen |
| Datei abspielen | Quelle | WAV, FLAC oder MP3 (auf 48 kHz umgerechnet), mit Position, Endlos und Pegel |
| Störaustaster | Signalbearbeitung (IQ) | Blendet Störspitzen im ganzen IQ-Band aus (aus OnAir) |
| Allgemeiner Empfänger | Signalbearbeitung (IQ → Ton) | AM mit dem AM-Prozessor (Synchrondemodulator, Seitenbandwahl, Rauschminderung, Kerben), USB, LSB, CW, NFM, WFM; Breite, AGC, Rauschsperre, Störaustaster (aus OnAir) |
| Rauschminderung (WDSP) | Signalbearbeitung | NR2 (spektral, mit Nachfilter gegen „Musical Noise“), NR1 (adaptiv), automatische Kerbe gegen Pfeiftöne, AGC mit Haltezeit – die Rauschminderung der OpenHPSDR-Funkgeräte, für SSB und AM (WDSP von NR0V, aus SDRangel) |
| Klangbereinigung | Signalbearbeitung | Rauschminderung, KI-Rauschentferner, Pfeiftöne, Sprach-EQ, De-Esser, Rauschsperre, Pegelausgleich |
| Filterkette | Signalbearbeitung | Hoch-/Tiefpass, Kerbe, Equalizer, De-Emphasis, AGC, Klarifier, Squelch mit CTCSS/DCS |
| Spektrum-Explorer | Werkzeug (IQ) | Spektrum und Wasserfall des IQ-Bands mit den Kanälen der Empfänger; Klick stimmt ab, Mausrad zoomt, rechte Maustaste verschiebt; großes eigenes Fenster |
| Frequenz-Scanner | Werkzeug (IQ) | Geht eine Kanalliste („145500 Anruf 2 m“) oder einen Bereich mit Schrittweite durch und hält bei Signalen über der Rauschsperre; der Empfänger dahinter wird auf den Treffer gestellt. Kanäle im IQ-Band werden alle gleichzeitig gemessen, außerhalb stellt der Scanner das SDR abschnittsweise nach. Nachlaufzeit, „Weiter“, Kanäle sperren, Trefferliste mit Uhrzeit, Pegel und Dauer (CSV) |
| Spektrum-Analysator | Werkzeug (eigener Stick) | Durchläuft große Bereiche (Vorlagen: UKW, Flugfunk, 2 m, DAB+, 70 cm, ISM, PMR, SRD, Kurzwelle, alles): Spur, Max-Halten, Mittelwert, Wasserfall der Durchläufe, Liste der Signale, CSV-Export; Klick kopiert die Frequenz (aus OnAir) |
| Signal-Werkbank | Werkzeug (IQ → Ton) | Untersucht eine Aufnahme oder einen Schnappschuss der letzten Sekunden: Spektrogramm, Auswahl mit der Maus, Messen (Bandbreiten, 99 %, Symbolrate, Bursts), Demodulieren (AM, FM, SSB, CW mit Ton zum Ausgang; ASK, FSK, AFSK, BPSK, QPSK, 8PSK, MSK, GMSK mit Augendiagramm und Konstellation), Bits umwandeln und durchsuchen, Export (aus OnAir) |
| Spektrum und Wasserfall | Werkzeug | Spektrum und Wasserfall des Tons, im Modul und groß im Inspektor |
| Pegelmesser | Werkzeug | Spitze, RMS, Crest-Faktor, Übersteuerung, Gleichanteil je Kanal |
| CW-Tastqualität | Werkzeug | Tempo (WpM), Strich/Punkt, Pausen, Gewicht, Flanken, Chirp einer CW-Aussendung (aus OnAir) |
| FSK-Analyse | Werkzeug | Schrittrate, Shift, Stufen, Modulationsindex – z. B. RTTY 45,45 Bd / 170 Hz (aus OnAir) |
| AFSK-Analyse | Werkzeug | Mark-/Space-Ton, Twist und Pegel von 1200-Baud-Packet (APRS) im FM-Ton (aus OnAir) |
| Lautsprecher | Ziel | Ausgabe auf Lautsprecher oder Kopfhörer, mit Lautstärke und Stummschaltung |
| IQ-Aufnahme | Ziel (IQ) | Nimmt das IQ-Band auf: SigMF (cf32) oder IQ-WAV 16 Bit (SDR#-kompatibel), Frequenz und Rate im Namen, in `Dokumente\Signalwerk\IQ` |
| Aufnahme | Ziel | WAV-Datei (16 Bit oder 32 Bit Gleitkomma, Stereo oder Mono) in `Musik\Signalwerk` |

### Decoder für den Ton eines Kurzwellenempfängers (aus OnAir)

Jeder Decoder hat einen Toneingang und reicht den Ton unverändert weiter (z. B. zum Lautsprecher). Der Empfänger – KW-Radio, ATS25 oder der
Allgemeine Empfänger in USB – wird so abgestimmt, dass die Töne des Signals bei etwa 300–3000 Hz liegen. Jeder Decoder hat „Speichern“
(Text in `Dokumente\Signalwerk\Decoder`), „Leeren“ und ein großes eigenes Fenster.

| Decoder | Was er macht |
|---|---|
| Wetterfax | Wetterkarten (DWD Pinneberg 3855 / 7880 / 13882,5 kHz u. a.): Start-/Stoppton, Phasing, 60–240 U/min, IOC 576/288, Schräglauf automatisch; jedes fertige Bild als PNG in `Dokumente\Signalwerk\Wetterfax` |
| NAVTEX | Seewetter und Warnungen auf 518 / 490 kHz (SITOR-B): Meldungen mit Kopf, Thema auf Deutsch und Fehlerquote; sucht die beiden Töne selbst, beide Polaritäten |
| RTTY | 45,45 / 50 / 75 / 100 Baud, Shift 85–850 Hz, umgekehrt, automatische Suche (Amateurfunk, DWD-Wetter-RTTY) |
| Olivia & Co. | Olivia, Contestia (Töne/Bandbreite einstellbar oder erkannt), MFSK, THOR, DominoEX, Hellschreiber (als Druckstreifen) |
| PSK31 | BPSK31 bis 8PSK250: liest **alle** PSK-Signale im Ton gleichzeitig, eine Zeile je Signal; Klick zeigt den Text groß |
| CW (Morse) | liest **alle** Morsesignale im Ton gleichzeitig, Tempo je Sender gelernt; auch mit schmalem CW-Filter |

### SDR-Modul (aus OnAir)

Das Quellmodul „SDR“ liefert IQ aus
- einem **RTL-SDR-Stick** am USB (wie bisher; Stick-Verwaltung siehe unten),
- einem **KiwiSDR** im Internet: Kurzwellen-Empfänger von Funkamateuren weltweit (10 kHz bis 30 MHz, 12 kHz breit). „Liste laden“ holt die
  öffentliche Liste, sortiert nach Entfernung vom eigenen Standort; Signalwerk meldet sich dort als „Signalwerk“,
- **rtl_tcp** (ein Stick an einem anderen Rechner, `rtl_tcp -a 0.0.0.0`) oder einem **SpyServer** im Netz.

**Automatische Verstärkung** (OnAirs Auto-Gain, für Stick und rtl_tcp): „einmal einmessen“ sucht die Verstärkung mit genug Reserve bis zur
Übersteuerung und behält sie; „laufend nachführen“ regelt nach und merkt sich die Verstärkung je Frequenzbereich (`verstaerkung.txt`).

**Abstimmen von hinten:** Jeder Decoder am IQ hat „SDR hierher stellen“ (ADS-B: 1090 MHz und 2,4 MS/s; APRS/POCSAG 50 kHz, Sensoren 250 kHz neben
dem Kanal, damit das Signal nicht auf der Störspitze liegt). Ein Doppelklick in einen Spektrum-Explorer stellt die Mitte des SDR dorthin.
Alte Ketten mit dem RTL-SDR-Modul laden als SDR-Modul am USB-Stick.

### rigctl-Server (für WSJT-X, fldigi, Logprogramme)

Unter **Einstellungen → rigctl-Server** gibt sich Signalwerk als Funkgerät nach Hamlib aus („rigctld“, Port 4532). Im anderen Programm als
Funkgerät **„Hamlib NET rigctl“** mit der Adresse `127.0.0.1:4532` wählen – dann liest und stellt WSJT-X, JTDX, fldigi, Log4OM, gpredict usw.
Frequenz und Betriebsart des Allgemeinen Empfängers (oder, als Ziel gewählt, die Mitte des SDR-Moduls). Liegt die neue Frequenz außerhalb
des IQ-Bands, wird das SDR davor mitgestellt. „aus dem Netz erreichbar“ öffnet den Port für andere Rechner. Signalwerk sendet nie: PTT wird
angenommen, bleibt aber aus.

### RTL-SDR-Sticks

Unter **Einstellungen → RTL-SDR-Sticks** stehen alle angesteckten Sticks. Je Stick: eigener Name, Frequenzkorrektur (ppm), Standard-Verstärkung,
Bias-T – das gilt für jedes Modul, das den Stick benutzt. Ein Stick kann nur von einem Modul gleichzeitig benutzt werden (RTL-SDR-Quelle oder
Spektrum-Analysator); dort steht, wer ihn gerade hat, und „freigeben“ holt ihn zurück. Der Spektrum-Analysator hat einen Schalter „Analysator an“:
aus, lässt er den Stick frei.

### Decoder am RTL-SDR-Stick (aus OnAir)

Jeder hat einen IQ-Eingang und reicht das IQ unverändert weiter, kann also neben Empfänger und Explorer an denselben Stick. Er dekodiert
auf einem eigenen Thread, damit der Ton nie stockt. Kanal-Decoder zeigen ihren Kanal im Spektrum-Explorer und übernehmen auf Wunsch die
Frequenz per Klick. Liegt die Frequenz nicht im IQ-Band, meldet das Modul es (rot).

| Decoder | Stick | Was er zeigt |
|---|---|---|
| ADS-B (Flugzeuge) | 1090 MHz, mindestens 2 MS/s | Tabelle; **Karte** (OpenStreetMap, zwischengespeichert) mit Spuren in Höhenfarben, Reichweitenringen und Empfangsbereich; **Details** je Flugzeug (Land, Kennzeichen, Klasse, GPS-Höhe, Fahrt, Mach, eingestellte Höhe/Kurs, QNH, Querlage, Genauigkeit, Vertrauen); **Wetter** aus der Luft (Wind, Temperatur, Druck, Turbulenz); **Reichweite** nach Richtung und Höhe; **Warnungen** (Notfall-Squawks, TCAS-Ausweichmanöver, zweifelhafte Flugzeuge) |
| AIS (Schiffe) | etwa 162,0 MHz | beide Kanäle gleichzeitig: MMSI, Name, Rufzeichen, Schiffsart, Status, Position, Fahrt, Kurs, Ziel |
| APRS | 50 kHz neben 144,800 MHz | Rahmen mit Uhrzeit und Klartext, Stationsliste mit Position und Kommentar |
| POCSAG / FLEX | 50 kHz neben dem Kanal (DAPNET 439,9875 MHz) | Funkrufe mit RIC, Art und Text, deutsche Umlaute |
| 433-MHz-Sensoren | 250 kHz über 433,92 MHz (auch 868,3 / 315 MHz) | gut 100 Gerätearten aus rtl_433: Wetterstationen, Thermometer, Reifendruck, Funkschalter, Zähler – mit Werten auf Deutsch |

„Speichern“ legt eine CSV- bzw. Textdatei in `Dokumente\Signalwerk\Decoder` ab.

### ADS-B-Empfänger im Netz (z. B. Raspberry Pi mit RTL-Stick)

Ein Raspberry Pi (ab Pi 3) mit RTL-SDR-Stick und 1090-MHz-Antenne an einem guten Platz (Dachboden, Fenster) dekodiert selbst mit
**readsb** und schickt die fertigen Nachrichten über WLAN – nur wenige kB/s. Auf dem Pi:

```
sudo bash -c "$(wget -O - https://github.com/wiedehopf/adsb-scripts/raw/master/readsb-install.sh)"
sudo readsb-set-location 50.03 8.57      # eigener Standort: Breite, Länge
sudo readsb-gain auto                    # oder eine feste Verstärkung, z. B. 43.9
sudo reboot
```

In Signalwerk beim ADS-B-Modul unter Einstellungen **Empfänger im Netz** z. B. `adsb-pi.local:30005` (Beast) eintragen – mehrere
durch Komma; SBS auf Port 30003 geht auch. Das Modul braucht dann keinen eigenen Stick; Karte, Tabelle, Verlauf und Auswertungen
laufen wie gewohnt, der Signalpegel kommt aus dem Beast-Strom mit. Aus Sicherheitsgründen nur Adressen im eigenen Netz, außer
„auch außerhalb des Heimnetzes“ ist an. Auf dem Pi gibt es zusätzlich tar1090 im Browser: `http://adsb-pi.local/tar1090`.

Das rohe IQ per rtl_tcp zu schicken (SDR-Modul, Quelle rtl_tcp) geht auch, braucht für ADS-B aber rund 38 Mbit/s – zu viel für das
WLAN eines Pi 3.

### ADS-B nach dem Vorbild von tar1090

Aus [tar1090](https://github.com/wiedehopf/tar1090) übernommen, was mit einem Stick an einem Standort wirklich hilft:

- **Flaggen** des Landes (aus der ICAO-Adresse) in Tabelle, Details und Kartenbeschriftung (Flaggen: flag-icons, MIT).
- **Symbole nach Flugzeugart:** Strahlflugzeug, Großraumflugzeug, Propeller, Hubschrauber, Kampfjet, Segler, Ballon, Drohne, Bodenfahrzeug.
- **Höhenfarben wie tar1090** für Symbole, Spuren und Tabelle, mit Farblegende auf der Karte.
- **Flugzeug-Datenbank:** in den Einstellungen „Flugzeug-Datenbank laden“ (einmal ≈ 9 MB von GitHub, die tar1090-Datenbank von
  Mictronics; bleibt im Ordner `%APPDATA%\Signalwerk`, wird nicht mit Signalwerk verteilt). Danach ohne Internet: Kennzeichen, Typ,
  Typname, Baujahr, Betreiber.
- **Militär / Behörden:** Kennzeichnung „MIL“ (Datenbank und die bekannten Militär-Adressbereiche), PIA- und LADD-Adressen.
- **Tabelle:** Spalten per Rechtsklick auf die Kopfzeile ein- und ausblenden (Land, Kennzeichen, Typ, Betreiber, Signal …), Klick
  auf eine Spalte sortiert, Spalten lassen sich verschieben; Doppelklick auf eine Zeile zeigt das Flugzeug auf der Karte.
- **Filter** über Tabelle und Karte: Suche (Rufzeichen, Kennzeichen, Typ, Betreiber, Adresse), Höhe von–bis, nur Militär, nur mit Position.
- **Tastatur auf der Karte:** W/A/S/D verschieben, Q/E zoomen, Esc Auswahl aufheben, B Karte abdunkeln.
- **Verlauf:** jede bestätigte Position wird mitgeschrieben (je Flugzeug höchstens alle 10 s, eine Datei pro Tag im Ordner
  `ADS-B-Verlauf`, etwa 5–10 MB pro Tag, abschaltbar). Im Reiter „Verlauf“: **Wiedergabe** mit Zeitregler (10× bis 1200×) und
  **Heatmap** für die letzte Stunde bis 7 Tage.
- **Auswertung** (heute, gestern, 7 Tage, 30 Tage, alles) aus dem Verlauf und dem Sichtungsprotokoll (je Besuch eines Flugzeugs: erstes
  und letztes Mal, Nachrichten, kleinste/größte Entfernung, größte Höhe, bestes Signal):
  - **Statistik:** Flugzeuge, Sichtungen, Positionen, Militär, zum ersten Mal gesehene; Rekorde (weitestes, höchstes, meiste an einem
    Tag); Diagramme Flugzeuge je Stunde des Tages und je Tag.
  - **Logbuch:** jedes Flugzeug mit Flagge, Kennzeichen, Typ, Betreiber, erstmals/zuletzt, Besuchen, nächster Entfernung, größter Höhe
    und Signal – suchbar, sortierbar, als CSV.
  - **Top-Listen:** Typen, Fluggesellschaften (am Rufzeichen erkannt), Länder mit Flagge, Betreiber; zum ersten Mal gesehen; Militär.
  - **Antenne:** Reichweite je Richtung und Höhenband im Vergleich zum gleich langen Zeitraum davor (z. B. vor und nach einer neuen
    Antenne, mit Flächenänderung in Prozent) und die Signalstärke über der Entfernung – zeigt, ob Verstärkung und Antenne passen.

### Messgeräte und Störungssuche für IQ (aus OnAir)

Jedes ist ein eigenes Modul mit IQ-Eingang und -Ausgang; es reicht das IQ unverändert weiter und kann hinter einen Spektrum-Explorer
gehängt werden. Kanal-Messgeräte stellen sich per Klick im Explorer auf eine Frequenz ein; Band-Messgeräte werten das ganze IQ-Band aus
(oder, abschaltbar, einen Ausschnitt). Alle zeigen eine Überschrift, eine Wertetabelle und einen Verlauf mit Uhrzeit.

| Messgeräte | Störungssuche |
|---|---|
| Modulationsqualität (MER/EVM), Frequenzgenauigkeit (Hz, ppm, Drift, Allan), Sendezeit-Logger, SDR-Eingangszustand, Phasenrauschen, SSB-Sendertest (IMD), FM-SINAD, Rauschzahl (Y-Faktor), Rauschboden-Logger, NFM-Hub und CTCSS, Sender-Frequenzstabilität, Crest-Faktor (PAPR/CCDF), belegte Bandbreite, SDR-Datenstrom-Aussetzer | Stromleitungs-Störer, Kanalbelegung, Intermodulation, Nebenwellen und Spiegel, Frequenzspringer, Dauerträger (Birdies), Burst-Finder, spektrale Kurtosis |

Dazu die drei Audio-Messgeräte CW-Tastqualität, FSK- und AFSK-Analyse (Menü „Messgeräte“).

Werkzeuge und die Aufnahme reichen den Ton unverändert weiter – man kann sie an jeder Stelle der Kette einhängen.

Filter und Messgeräte stammen aus OnAir, mit Fehlerbehebungen (siehe [CHANGES.md](CHANGES.md)).

## Herunterladen und starten

1. Auf GitHub unter **Releases** → „Signalwerk – aktueller Stand“ die Datei `Signalwerk-Windows.zip` herunterladen.
2. Entpacken und `Signalwerk.exe` starten (keine Installation). Bei „Der Computer wurde durch Windows geschützt“: „Weitere Informationen“ → „Trotzdem ausführen“ (das Programm ist nicht signiert).
3. Beim ersten Start ist die Standardkette geladen: Audioeingang → Klangbereinigung → Filterkette → Lautsprecher, dazu ein Spektrum.
4. Unten im Signalweg auf **Audioeingang** klicken und oben den Eingang wählen (z. B. Line-In mit dem KW-Radio), auf **Lautsprecher** klicken und den Ausgang wählen.
5. Oben in der Mitte **Start**.

## RTL-SDR-Stick einrichten (einmalig)

Windows braucht für den Stick den WinUSB-Treiber; der RTL-SDR-Treiber selbst ist in Signalwerk eingebaut (keine `rtlsdr.dll` nötig).

1. Stick einstecken, [Zadig](https://zadig.akeo.ie) herunterladen und starten.
2. Menü „Options“ → „List All Devices“ anhaken.
3. In der Liste „Bulk-In, Interface (Interface 0)“ wählen (bei manchen Sticks „RTL2838UHIDIR“ oder „Blog V4“) – **nicht** ein anderes USB-Gerät.
4. Rechts „WinUSB“ wählen und „Replace Driver“ (bzw. „Install Driver“) drücken.

Danach in Signalwerk: links **Quellen** → **RTL-SDR-Stick**, dann mit „+“ **Spektrum-Explorer**, **Allgemeiner Empfänger** und
**Lautsprecher** anhängen, Start. Im Explorer auf einen Sender klicken – der Empfänger springt hin. Kurzwelle: V4 einfach die Frequenz eingeben;
V3 und NESDR v5 schalten unter 24 MHz von selbst auf Direktabtastung (Q-Zweig).

Hat ein anderes SDR-Programm den Stick offen, kann Signalwerk ihn nicht öffnen – das andere Programm vorher schließen.

## Bedienung

Signalwerk hat zwei Ansichten (oben umschaltbar): **Signalweg** (Standard) und **Rack** (Experten).

**Signalweg – „Bühne + Signalweg“**
- **Unten der Signalweg:** die Module als Karten in einer Reihe; die Reihenfolge ist die Verbindung. Ein Zweig (z. B. SDR → ADS-B neben
  SDR → Empfänger) steht als eigene Reihe darunter. Jede Karte zeigt den wichtigsten Wert groß, darunter den Zustand und den Pegel;
  der Schalter umgeht das Modul.
- **Oben die Bühne:** das angeklickte Modul groß – Spektrum und Wasserfall, Decoder-Text, Karte –, daneben seine Einstellungen. Bei
  Empfänger und SDR steht die Frequenz in großen Ziffern: **Mausrad auf einer Ziffer** (oder Klick oben/unten) stimmt in dieser Stelle ab.
- **Links die Bibliothek:** Quellen, Bearbeiten, Werkzeuge, Messen, Decoder, Ziele. Ein Modul daraus kommt hinter das angeklickte; eine
  Quelle beginnt eine neue Reihe.
- **„+“ am Ende einer Reihe:** ein Modul anhängen.
- **Rechtsklick auf eine Karte:** danach einfügen, nach links/rechts verschieben, umgehen, umbenennen, entfernen. Beim Entfernen
  (auch Entf-Taste) schließt sich die Kette wieder.
- Ein Modul ohne passenden Ausgang (z. B. ein zweiter Lautsprecher) wird zum Zweig; eines mit anderer Signalart (Ton hinter IQ) steht
  allein und meldet das.

**Rack – frei verkabeln**
- **Module hinzufügen:** oben „+ Modul“, dann die Gruppe.
- **Verbinden:** vom Ausgang (rechts am Modul) zum Eingang (links am nächsten Modul) ziehen. Ein Ausgang kann mehrere Eingänge speisen.
- **Kabel lösen:** den Eingang anklicken – das Kabel hängt dann an der Maus und kann woanders eingesteckt werden.
- **Einstellungen:** Modul anklicken, rechts erscheinen seine Regler.
- **Rechtsklick auf den Modulkopf:** umbenennen, umgehen, entfernen. **Ansicht verschieben:** Hintergrund ziehen.

Beide Ansichten zeigen dieselbe Kette. **Ketten:** oben auf den Namen der Kette klicken – speichern, laden, löschen. Die aktuelle
Verkabelung wird außerdem automatisch gesichert.

Gespeichert wird in `%APPDATA%\Signalwerk` (Ketten im Unterordner `Ketten`).

**Sender-Wecker** (Werkzeuge; zwischen SDR und Empfänger stecken, wie den Scanner)
- **melden:** wacht im aktuellen IQ-Band über vorgemerkte Frequenzen und meldet sich (Fenster oben rechts, Ton, blinkende Taskleiste),
  sobald dort ein Signal erscheint – einmal je Auftauchen; erst nach einer Minute Ruhe meldet derselbe Sender wieder.
- **einschalten:** stellt zu festen Zeiten (Weltzeit UTC, z. B. „05:10-05:25, 18:30-19:15“) SDR und Empfänger samt Betriebsart selbst um
  und danach wieder zurück. Ein Wetterfax- oder RTTY-Decoder hinter dem Empfänger zeichnet dann auf.
- **Vorschläge:** The Buzzer (4625 kHz), DWD-Sturmwarnungen per RTTY (alle 3 Stunden, englisch 10100,8 / deutsch 11039 kHz),
  DWD-Wetterfax 3855 / 7880 / 13882,5 kHz zu den Zeiten der Bodenvorhersage. Knöpfe öffnen den Priyom-Sendeplan der Zahlensender,
  das Signal Identification Wiki und den DWD-Sendeplan (Sendezeiten ändern sich – dort nachsehen).

**Wetterfax-Galerie:** im Wetterfax-Modul „Galerie“ – alle gespeicherten Karten nach Zeit; **Film abspielen** zeigt dieselbe Karte
(gleiche Sendezeit ±10 min) Tag für Tag hintereinander, so sieht man die Zugbahn der Tiefs.

**RTTY automatisch:** Geschwindigkeit, Shift und Polarität werden selbst gefunden (z. B. DWD 50 Bd / 450 Hz, Amateurfunk 45,45 Bd /
170 Hz). Eine Auswahl von Hand schaltet die Automatik aus.

**433-MHz-Sensoren: Logbuch, Pi und Netz**
- **Geräte:** alles, was gerade funkt – vom Stick an diesem PC und von rtl_433 auf dem Pi –, mit lesbarem Namen („Wetterstation
  Bresser“, „Reifendrucksensor Renault“), Werten, Quelle und Signalstärke.
- **Logbuch:** jeder je gehörte Sensor mit Gruppe (immer da / neu / kommt ab und zu / verschwunden), Sende-Rhythmus, grober
  Entfernung (sehr nah / Nachbarschaft / weit weg), „bewegt“ (z. B. Reifendrucksensoren vorbeifahrender Autos) und – wenn Pi und Stick
  ihn hören – auf welcher Seite er liegt. Angeklickt: die letzten 30 Tage, die Tageszeiten und der Signalverlauf; eigener Name möglich.
- **Unbekannte Signale:** was keines der Protokolle lesen konnte, mit Pulsmuster (Funkklingeln, Garagentore …).
- **Bänder wechseln:** der Stick geht reihum über 433,92 / 868,3 / 315 MHz.
- **Pi-Empfänger:** ein Stick am Raspberry Pi, von Signalwerk aus umschaltbar zwischen **ADS-B** und **433 MHz** (Knöpfe im ADS-B- und im
  Sensoren-Modul). Dazu auf dem Pi einmal den Helfer einrichten: Ordner `Pi-Helfer` aus dem Download (oder `pi/` im Repository) auf den
  Pi kopieren, dort `sudo sh install.sh`. Der Helfer schaltet readsb und rtl_433 um und schickt die Sensoren auf Port 30433.

**AIS am Rhein**
- **Schiffe:** zusätzlich zu AIS die Inland-AIS-Daten der Binnenschiffe: Art (ERI, z. B. Motortankschiff), ENI, Länge × Breite,
  Tiefgang, beladen/leer, blaue Kegel (Gefahrgut), dazu „zu Berg“ / „zu Tal“ aus Kurs und der eingestellten Fließrichtung.
- **Rhein-Karte:** Schiffe als Pfeile mit Spur, Farbe nach Ladung (blau beladen, grün leer, orange Gefahrgut); Klick zeigt die Daten.
- **Logbuch und Auswertung:** jeder Besuch (Zeit, Richtung, Tiefgang, Ladung, Gefahrgut); Stammgäste, Tageszeiten, Wochentage, Rekorde.
- **Pegel:** Wasserstand eines wählbaren Rheinpegels und des Richtpegels Kaub von PEGELONLINE (freie Daten der WSV), mit Trend.

**Radio-Pi (rtl_tcp):** ein eigener Pi mit Stick (z. B. RTL-SDR Blog V4) an der Antenne auf dem Dachboden. Einrichten mit
`sudo sh install.sh` aus `Pi-Helfer/radio-pi` (Treiber, Fernseh-Treiber sperren, rtl_tcp als Dienst). In Signalwerk: SDR-Modul,
Quelle „rtl_tcp“, „Radio-Pi eintragen“; dort auch **Bias-T** (Strom für eine aktive Antenne), **Kurzwelle < 24 MHz** (automatisch für
den V4, direkt I/Q für Sticks ohne Aufwärtsmischer) und **Frequenzkorrektur**. 0,25 MS/s reichen für einen Sender und schonen das WLAN.

**Funkbude koppeln:** Ordner `Funkbude-Kopplung` im Download (`tools/funkbude/`): `signalwerk_kopplung.py` lässt die Funkbude über
rigctl sehen, worauf Signalwerk steht, und den passenden EiBi-Sender markieren; ein Klick in der Funkbude stimmt Signalwerk ab.
Anleitung in `ANLEITUNG.md`.

**Sprache sauber machen – Vorher/Nachher**
- **Sprachentrauscher (DeepFilterNet):** KI-Rauschunterdrückung (DeepFilterNet 3). Braucht `df.dll` und `DeepFilterNet3_onnx.tar.gz`
  neben `Signalwerk.exe` (liegen im Download bei). Das Modell lädt beim Start im Hintergrund; bis dahin geht der Ton unverändert durch.
  **Automatisch** (Standard): die Stärke richtet sich nach dem gemessenen Störabstand – starkes Signal wird kaum angefasst, schwaches
  bis zur eingestellten **Höchsten Dämpfung** (6–100 dB, 100 = unbegrenzt) entrauscht. Die Karte zeigt Störabstand und Rechenlast.
- **Sprachprozessor** (ans Ende der Kette, vor den Lautsprecher): Hochpass gegen Brummen, Präsenz-Anhebung bei 2 kHz für
  Verständlichkeit, Pausen-Absenkung unter dem selbst gemessenen Rauschboden, Verdichtung (gleich laute Stationen) und ein Begrenzer
  bei −1 dBFS.
- **Vorher/Nachher (F2):** oben in der Leiste – schaltet alle Klangfilter (Klangbereinigung, Lautstärke, WDSP-Rauschminderung,
  DeepFilterNet, Sprachprozessor) auf einmal aus und wieder ein, ohne die Einstellungen anzufassen. Die Karten zeigen dann „Vorher: aus“.

## Bauen

CMake 3.20+, ein C++20-Compiler (Visual Studio 2022 oder neuer) und Rust (cargo/rustc ab 1.70, z. B. über rustup) für OnAirs
Protokollschichten von ADS-B, AIS, APRS und POCSAG (`third_party/onair_rs`, ohne fremde Pakete, gebaut mit `cargo build --offline`).
Unter Linux lassen sich Bibliothek, Tests und das Vorschau-Werkzeug bauen.

```
cmake -S . -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

GitHub Actions baut bei jeder Änderung unter Windows und Linux und veröffentlicht die Windows-Version als Vorabversion „aktuell“.

## Aufbau

- `lib/` – Signalverarbeitung aus OnAir (Filter, AM-Prozessor, IQ-Bausteine; Messgeräte in `lib/src/x40`)
- `third_party/rtl-sdr-blog`, `third_party/libusb` – RTL-SDR-Blog-Treiber und libusb, fest eingebaut
- `app/core/` – Rack (Module, Kabel, Verarbeitungs-Thread, Ketten-Dateien), Audiogeräte; `chain.cpp`: die Kette als Signalweg (Reihen, Einfügen, Entfernen)
- `app/modules/` – die Module; `registry.cpp` listet sie
- `app/ui/` – Oberfläche (Dear ImGui): `signal_path.cpp` Bühne und Signalweg, `rack_ui.cpp` Kopfleiste, Rack und Inspektor, Bedienelemente
- `tools/preview.cpp` – zeichnet die Oberfläche ohne Bildschirm als PNG
- `tests/` – Tests der Filter, des Racks, der Werkzeuge, des Empfängers und der IQ-Messgeräte

## Lizenz

GPL-3.0-or-later (wie OnAir), siehe [LICENSE](LICENSE). Module und Signalverarbeitung stammen aus OnAir: https://github.com/adswill/OnAir.
Der RTL-SDR-Blog-Treiber steht unter GPL-2.0-or-later, libusb unter LGPL-2.1-or-later (Quelltext liegt in `third_party/` bei),
RNNoise steht unter BSD-3-Clause, Dear ImGui unter MIT, miniaudio unter MIT-0 / Public Domain, die Schriften Inter und JetBrains Mono
unter der SIL Open Font License 1.1. Die Flaggen stammen aus flag-icons (MIT, `third_party/flag-icons`), gezeichnet mit nanosvg
(zlib, `third_party/nanosvg`, nur für das Werkzeug `tools/make_flags.cpp`). WDSP (Warren Pratt, NR0V) steht unter GPL-3.0.
DeepFilterNet (Hendrik Schröter, github.com/Rikorose/DeepFilterNet) steht unter MIT / Apache-2.0; `df.dll` wird im Build aus
einem festen Stand gebaut und mit dem Modell DeepFilterNet3 beigelegt (Lizenztexte im Ordner `Lizenzen`).
