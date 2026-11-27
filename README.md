# Signalwerk

Ein Funk-Baukasten für Windows: Bausteine (Module) aus [OnAir](https://github.com/adswill/OnAir) werden in einem „Rack“ eingesetzt
und mit der Maus verkabelt – zum Beispiel KW-Radio → Klangbereinigung → Filterkette → Lautsprecher.

**Stand: Stufe 2** – Rack mit Filtern und Audio-Werkzeugen. RTL-SDR, weitere Werkzeuge, MIDI und Decoder folgen (siehe Strategiepapier).

## Module

| Modul | Art | Was es macht |
|---|---|---|
| Audioeingang | Quelle | Ton von Line-In (KW-Radio), Mikrofon, USB-Soundkarte, virtuellem Audiokabel |
| Ton abgreifen | Quelle | Nimmt auf, was ein Ausgabegerät abspielt (Windows-Loopback) – z. B. das SDR-Programm auf HDMI oder Headset |
| Testsignal | Quelle | Sinus, Zweiton, Wobbelton, Rauschen oder sprachähnlicher Ton mit Pfeifton und Brummen |
| Datei abspielen | Quelle | WAV, FLAC oder MP3 (auf 48 kHz umgerechnet), mit Position, Endlos und Pegel |
| Klangbereinigung | Signalbearbeitung | Rauschminderung, KI-Rauschentferner, Pfeiftöne, Sprach-EQ, De-Esser, Rauschsperre, Pegelausgleich |
| Filterkette | Signalbearbeitung | Hoch-/Tiefpass, Kerbe, Equalizer, De-Emphasis, AGC, Klarifier, Squelch mit CTCSS/DCS |
| Spektrum und Wasserfall | Werkzeug | Spektrum und Wasserfall des Tons, im Modul und groß im Inspektor |
| Pegelmesser | Werkzeug | Spitze, RMS, Crest-Faktor, Übersteuerung, Gleichanteil je Kanal |
| CW-Tastqualität | Werkzeug | Tempo (WpM), Strich/Punkt, Pausen, Gewicht, Flanken, Chirp einer CW-Aussendung (aus OnAir) |
| FSK-Analyse | Werkzeug | Schrittrate, Shift, Stufen, Modulationsindex – z. B. RTTY 45,45 Bd / 170 Hz (aus OnAir) |
| AFSK-Analyse | Werkzeug | Mark-/Space-Ton, Twist und Pegel von 1200-Baud-Packet (APRS) im FM-Ton (aus OnAir) |
| Lautsprecher | Ziel | Ausgabe auf Lautsprecher oder Kopfhörer, mit Lautstärke und Stummschaltung |
| Aufnahme | Ziel | WAV-Datei (16 Bit oder 32 Bit Gleitkomma, Stereo oder Mono) in `Musik\Signalwerk` |

Werkzeuge und die Aufnahme reichen den Ton unverändert weiter – man kann sie an jeder Stelle der Kette einhängen.

Filter und Messgeräte stammen aus OnAir, mit Fehlerbehebungen (siehe [CHANGES.md](CHANGES.md)).

## Herunterladen und starten

1. Auf GitHub unter **Releases** → „Signalwerk – aktueller Stand“ die Datei `Signalwerk-Windows.zip` herunterladen.
2. Entpacken und `Signalwerk.exe` starten (keine Installation). Bei „Der Computer wurde durch Windows geschützt“: „Weitere Informationen“ → „Trotzdem ausführen“ (das Programm ist nicht signiert).
3. Beim ersten Start ist die Standardkette geladen: Audioeingang → Klangbereinigung → Filterkette → Lautsprecher, dazu ein Spektrum.
4. Auf **Audioeingang** klicken und rechts den Eingang wählen (z. B. Line-In mit dem KW-Radio), auf **Lautsprecher** klicken und den Ausgang wählen.
5. Oben rechts **Start**.

## Bedienung

- **Module hinzufügen:** oben „+ Modul“.
- **Verbinden:** vom Ausgang (rechts am Modul) zum Eingang (links am nächsten Modul) ziehen. Ein Ausgang kann mehrere Eingänge speisen.
- **Kabel lösen:** den Eingang anklicken – das Kabel hängt dann an der Maus und kann woanders eingesteckt werden.
- **Einstellungen:** Modul anklicken, rechts erscheinen seine Regler.
- **Umgehen:** der Schalter oben rechts im Modul lässt den Ton unverändert durch (zum Vergleichen).
- **Rechtsklick auf den Modulkopf:** umbenennen, umgehen, entfernen. Entfernen geht auch mit der Entf-Taste.
- **Ansicht verschieben:** Hintergrund ziehen.
- **Ketten:** unter „Kette“ speichern, laden, löschen. Die aktuelle Verkabelung wird außerdem automatisch gesichert.

Gespeichert wird in `%APPDATA%\Signalwerk` (Ketten im Unterordner `Ketten`).

## Bauen

CMake 3.20+ und ein C++20-Compiler (Visual Studio 2022 oder neuer). Unter Linux lassen sich Bibliothek, Tests und das Vorschau-Werkzeug bauen.

```
cmake -S . -B build
cmake --build build --config Release
ctest --test-dir build -C Release --output-on-failure
```

GitHub Actions baut bei jeder Änderung unter Windows und Linux und veröffentlicht die Windows-Version als Vorabversion „aktuell“.

## Aufbau

- `lib/` – Signalverarbeitung aus OnAir (Filter; Messgeräte in `lib/src/x40`)
- `app/core/` – Rack (Module, Kabel, Verarbeitungs-Thread, Ketten-Dateien), Audiogeräte
- `app/modules/` – die Module; `registry.cpp` listet sie
- `app/ui/` – Oberfläche (Dear ImGui): Arbeitsfläche, Inspektor, Bedienelemente
- `tools/preview.cpp` – zeichnet die Oberfläche ohne Bildschirm als PNG
- `tests/` – Tests der Filter und des Racks

## Lizenz

GPL-3.0-or-later (wie OnAir), siehe [LICENSE](LICENSE). Module und Signalverarbeitung stammen aus OnAir: https://github.com/adswill/OnAir.
RNNoise steht unter BSD-3-Clause, Dear ImGui unter MIT, miniaudio unter MIT-0 / Public Domain, die Schriften Inter und JetBrains Mono
unter der SIL Open Font License 1.1.
