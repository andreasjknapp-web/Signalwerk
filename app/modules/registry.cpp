// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: every module type the program knows, in the order of the "Modul hinzufügen" menu.
#include "modules.h"

namespace sw {

const std::vector<ModuleInfo>& moduleTypes() {
    static const std::vector<ModuleInfo> list = [] {
        std::vector<ModuleInfo> v = {
        {"audio_in", "Audioeingang", "Quellen", "Ton von einem Aufnahmegerät: Line-In (z. B. KW-Radio), Mikrofon, USB-Soundkarte, virtuelles Audiokabel.", makeAudioIn},
        {"loopback_in", "Ton abgreifen", "Quellen", "Nimmt auf, was ein Ausgabegerät abspielt (z. B. das SDR-Programm auf HDMI oder einem Headset). Nur Windows.", makeLoopbackIn},
        {"test_signal", "Testsignal", "Quellen", "Erzeugt Töne, Rauschen oder sprachähnlichen Ton mit Störungen – zum Ausprobieren einer Kette ohne Radio.", makeTestSignal},
        {"file_in", "Datei abspielen", "Quellen", "Spielt eine WAV-, FLAC- oder MP3-Datei ab – z. B. eine eigene Aufnahme.", makeFilePlayer},
        {"rtl_sdr", "RTL-SDR-Stick", "Quellen", "IQ vom RTL-SDR-Stick (RTL-SDR Blog V3 und V4, Nooelec NESDR SMArt v5 u. a.): Frequenz, Abtastrate, Verstärkung, Kurzwelle, Bias-T.", makeRtlSdr},
        {"iq_test", "IQ-Testsignal", "Quellen", "Ein IQ-Band mit AM-, USB-, CW- und NFM-Sender und Rauschen – zum Ausprobieren eines Empfängers ohne Stick.", makeIqTestSignal},
        {"iq_nb", "Störaustaster", "Signalbearbeitung", "Blendet kurze Störspitzen (Zündfunken, Weidezaun) im IQ-Band aus, bevor ein Empfänger sie hört (aus OnAir).", makeIqNoiseBlanker},
        {"receiver", "Allgemeiner Empfänger", "Signalbearbeitung", "Macht aus IQ hörbaren Ton: AM mit dem AM-Prozessor, USB, LSB, CW, NFM und WFM (aus OnAir).", makeReceiver},
        {"iq_explorer", "Spektrum-Explorer", "Werkzeuge", "Spektrum und Wasserfall des IQ-Bands; ein Klick stimmt die Empfänger dahinter ab. Großes Fenster möglich.", makeIqExplorer},
        {"cleanup", "Klangbereinigung", "Signalbearbeitung", "Rauschminderung, KI-Rauschentferner, Pfeiftöne, Sprach-EQ, De-Esser, Rauschsperre, Pegelausgleich.", makeCleanup},
        {"control", "Filterkette", "Signalbearbeitung", "Hoch-/Tiefpass, Kerbe, Equalizer, De-Emphasis, AGC, Klarifier, Squelch mit CTCSS/DCS.", makeControl},
        {"spectrum", "Spektrum und Wasserfall", "Werkzeuge", "Zeigt Spektrum und Wasserfall des Tons und reicht ihn unverändert weiter.", makeSpectrum},
        {"level_meter", "Pegelmesser", "Werkzeuge", "Spitze, RMS, Crest-Faktor, Übersteuerung und Gleichanteil je Kanal; reicht den Ton unverändert weiter.", makeLevelMeter},
        {"cw_keying", "CW-Tastqualität", "Messgeräte", "Tempo, Strich/Punkt-Verhältnis, Pausen, Gewicht, Flanken und Chirp einer CW-Aussendung (aus OnAir).", makeCwKeying},
        {"fsk_analysis", "FSK-Analyse", "Messgeräte", "Schrittrate, Shift, Stufen und Modulationsindex einer FSK-Aussendung im Ton, z. B. RTTY (aus OnAir).", makeFskAnalysis},
        {"afsk_analysis", "AFSK-Analyse", "Messgeräte", "Mark-/Space-Ton, Twist und Pegel von 1200-Baud-Packet (APRS) im FM-Ton (aus OnAir).", makeAfskAnalysis},
        };
        addIqMeterTypes(v);   // Messgeräte and Störungssuche for IQ
        const std::vector<ModuleInfo> targets = {
        {"speaker", "Lautsprecher", "Ziele", "Gibt den Ton auf einem Ausgabegerät aus: Lautsprecher, Kopfhörer.", makeSpeaker},
        {"recorder", "Aufnahme", "Ziele", "Nimmt den Ton als WAV-Datei auf (16 Bit oder 32 Bit Gleitkomma) und reicht ihn weiter.", makeRecorder},
        };
        v.insert(v.end(), targets.begin(), targets.end());
        return v;
    }();
    return list;
}

const ModuleInfo* findModuleType(const std::string& typeId) {
    for (const auto& m : moduleTypes()) if (m.typeId == typeId) return &m;
    return nullptr;
}

}  // namespace sw
