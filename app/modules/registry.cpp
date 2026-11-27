// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: every module type the program knows, in the order of the "Modul hinzufügen" menu.
#include "modules.h"

namespace sw {

const std::vector<ModuleInfo>& moduleTypes() {
    static const std::vector<ModuleInfo> list = {
        {"audio_in", "Audioeingang", "Quellen", "Ton von einem Aufnahmegerät: Line-In (z. B. KW-Radio), Mikrofon, USB-Soundkarte, virtuelles Audiokabel.", makeAudioIn},
        {"loopback_in", "Ton abgreifen", "Quellen", "Nimmt auf, was ein Ausgabegerät abspielt (z. B. das SDR-Programm auf HDMI oder einem Headset). Nur Windows.", makeLoopbackIn},
        {"test_signal", "Testsignal", "Quellen", "Erzeugt Töne, Rauschen oder sprachähnlichen Ton mit Störungen – zum Ausprobieren einer Kette ohne Radio.", makeTestSignal},
        {"cleanup", "Klangbereinigung", "Signalbearbeitung", "Rauschminderung, KI-Rauschentferner, Pfeiftöne, Sprach-EQ, De-Esser, Rauschsperre, Pegelausgleich.", makeCleanup},
        {"control", "Filterkette", "Signalbearbeitung", "Hoch-/Tiefpass, Kerbe, Equalizer, De-Emphasis, AGC, Klarifier, Squelch mit CTCSS/DCS.", makeControl},
        {"spectrum", "Spektrum", "Werkzeuge", "Zeigt das Spektrum des Tons, ohne ihn zu verändern.", makeSpectrum},
        {"speaker", "Lautsprecher", "Ziele", "Gibt den Ton auf einem Ausgabegerät aus: Lautsprecher, Kopfhörer.", makeSpeaker},
    };
    return list;
}

const ModuleInfo* findModuleType(const std::string& typeId) {
    for (const auto& m : moduleTypes()) if (m.typeId == typeId) return &m;
    return nullptr;
}

}  // namespace sw
