// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: every module type the program knows, in the order of the "Modul hinzufügen" menu.
#include "modules.h"

namespace sw {

const std::vector<ModuleInfo>& moduleTypes() {
    static const std::vector<ModuleInfo> list = {
        {"audio_in", "Audioeingang", "Quellen", "Ton von einem Aufnahmegerät: Line-In (z. B. KW-Radio), Mikrofon, USB-Soundkarte, virtuelles Audiokabel.", makeAudioIn},
        {"loopback_in", "Ton abgreifen", "Quellen", "Nimmt auf, was ein Ausgabegerät abspielt (z. B. das SDR-Programm auf HDMI oder einem Headset). Nur Windows.", makeLoopbackIn},
        {"test_signal", "Testsignal", "Quellen", "Erzeugt Töne, Rauschen oder sprachähnlichen Ton mit Störungen – zum Ausprobieren einer Kette ohne Radio.", makeTestSignal},
        {"file_in", "Datei abspielen", "Quellen", "Spielt eine WAV-, FLAC- oder MP3-Datei ab – z. B. eine eigene Aufnahme.", makeFilePlayer},
        {"cleanup", "Klangbereinigung", "Signalbearbeitung", "Rauschminderung, KI-Rauschentferner, Pfeiftöne, Sprach-EQ, De-Esser, Rauschsperre, Pegelausgleich.", makeCleanup},
        {"control", "Filterkette", "Signalbearbeitung", "Hoch-/Tiefpass, Kerbe, Equalizer, De-Emphasis, AGC, Klarifier, Squelch mit CTCSS/DCS.", makeControl},
        {"spectrum", "Spektrum und Wasserfall", "Werkzeuge", "Zeigt Spektrum und Wasserfall des Tons und reicht ihn unverändert weiter.", makeSpectrum},
        {"level_meter", "Pegelmesser", "Werkzeuge", "Spitze, RMS, Crest-Faktor, Übersteuerung und Gleichanteil je Kanal; reicht den Ton unverändert weiter.", makeLevelMeter},
        {"cw_keying", "CW-Tastqualität", "Werkzeuge", "Tempo, Strich/Punkt-Verhältnis, Pausen, Gewicht, Flanken und Chirp einer CW-Aussendung (aus OnAir).", makeCwKeying},
        {"fsk_analysis", "FSK-Analyse", "Werkzeuge", "Schrittrate, Shift, Stufen und Modulationsindex einer FSK-Aussendung im Ton, z. B. RTTY (aus OnAir).", makeFskAnalysis},
        {"afsk_analysis", "AFSK-Analyse", "Werkzeuge", "Mark-/Space-Ton, Twist und Pegel von 1200-Baud-Packet (APRS) im FM-Ton (aus OnAir).", makeAfskAnalysis},
        {"speaker", "Lautsprecher", "Ziele", "Gibt den Ton auf einem Ausgabegerät aus: Lautsprecher, Kopfhörer.", makeSpeaker},
        {"recorder", "Aufnahme", "Ziele", "Nimmt den Ton als WAV-Datei auf (16 Bit oder 32 Bit Gleitkomma) und reicht ihn weiter.", makeRecorder},
    };
    return list;
}

const ModuleInfo* findModuleType(const std::string& typeId) {
    for (const auto& m : moduleTypes()) if (m.typeId == typeId) return &m;
    return nullptr;
}

}  // namespace sw
