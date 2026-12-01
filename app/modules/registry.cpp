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
        {"iq_file", "IQ-Datei", "Quellen", "Spielt IQ-Aufnahmen ab: SigMF, IQ-WAV (SDR#, HDSDR), cu8, cs8, cs16, cf32 – auch eigene Aufnahmen. Für Tests ohne Stick und zum Nachhören.", makeIqFilePlayer},
        {"iq_test", "IQ-Testsignal", "Quellen", "Ein IQ-Band mit AM-, USB-, CW- und NFM-Sender und Rauschen – zum Ausprobieren eines Empfängers ohne Stick.", makeIqTestSignal},
        {"iq_nb", "Störaustaster", "Signalbearbeitung", "Blendet kurze Störspitzen (Zündfunken, Weidezaun) im IQ-Band aus, bevor ein Empfänger sie hört (aus OnAir).", makeIqNoiseBlanker},
        {"receiver", "Allgemeiner Empfänger", "Signalbearbeitung", "Macht aus IQ hörbaren Ton: AM mit dem AM-Prozessor, USB, LSB, CW, NFM und WFM (aus OnAir).", makeReceiver},
        {"spectrum_analyser", "Spektrum-Analysator", "Werkzeuge", "Durchläuft mit einem eigenen Stick große Bereiche (etwa das UKW-Band oder 24 bis 1766 MHz): Spur, Max-Halten, Wasserfall der Durchläufe und eine Liste der gefundenen Signale (aus OnAir).", makeAnalyser},
        {"workbench", "Signal-Werkbank", "Werkzeuge", "Untersucht Aufnahmen oder einen Schnappschuss vom IQ-Eingang: Spektrogramm, Auswahl mit der Maus, Messen (Bandbreiten, Symbolrate, Bursts), Demodulieren (AM bis 8PSK, Augendiagramm, Konstellation), Bits umwandeln und durchsuchen, Export (aus OnAir).", makeWorkbench},
        {"iq_explorer", "Spektrum-Explorer", "Werkzeuge", "Spektrum und Wasserfall des IQ-Bands; ein Klick stimmt die Empfänger dahinter ab. Großes Fenster möglich.", makeIqExplorer},
        {"wecker", "Sender-Wecker", "Werkzeuge", "Wacht über Sender: meldet, wenn auf einer vorgemerkten Frequenz ein Signal erscheint (z. B. The Buzzer), oder stellt SDR und Empfänger zu festen Zeiten (UTC) selbst um – etwa auf die DWD-Wetterkarten oder Sturmwarnungen; Decoder dahinter zeichnen dann auf.", makeWecker},
        {"scanner", "Frequenz-Scanner", "Werkzeuge", "Geht eine Kanalliste oder einen Bereich durch und hält bei Signalen über der Rauschsperre; der Empfänger dahinter wird auf jeden Treffer gestellt. Außerhalb des IQ-Bands wird das SDR nachgestellt. Trefferliste mit Uhrzeit.", makeScanner},
        {"deepfilter", "Sprachentrauscher (DeepFilterNet)", "Signalbearbeitung", "KI-Rauschentfernung mit DeepFilterNet 3: nimmt das Rauschen heraus und baut die Sprache wieder auf, statt sie nur wegzuschneiden. Stärke automatisch nach dem Signal/Rausch-Abstand.", makeDeepFilter},
        {"sprachprozessor", "Sprachprozessor", "Signalbearbeitung", "Holt die Sprache nach der Rauschminderung wieder nach vorn: Hochpass, Präsenz-Anhebung um 2 kHz, Pausen leiser (Schwelle folgt dem Rauschboden), Kompressor, Begrenzer.", makeSpeechProcessor},
        {"cleanup", "Klangbereinigung", "Signalbearbeitung", "Rauschminderung, KI-Rauschentferner, Pfeiftöne, Sprach-EQ, De-Esser, Rauschsperre, Pegelausgleich.", makeCleanup},
            {"wdsp_nr", "Rauschminderung (WDSP)", "Signalbearbeitung", "NR2 (spektral), NR1 (adaptiv), automatische Kerbe gegen Pfeiftöne und AGC mit Haltezeit – die Rauschminderung der OpenHPSDR-Funkgeräte, für SSB und AM auf Kurzwelle (WDSP von NR0V, aus SDRangel).", makeWdspNr},
        {"control", "Filterkette", "Signalbearbeitung", "Hoch-/Tiefpass, Kerbe, Equalizer, De-Emphasis, AGC, Klarifier, Squelch mit CTCSS/DCS.", makeControl},
        {"spectrum", "Spektrum und Wasserfall", "Werkzeuge", "Zeigt Spektrum und Wasserfall des Tons und reicht ihn unverändert weiter.", makeSpectrum},
        {"level_meter", "Pegelmesser", "Werkzeuge", "Spitze, RMS, Crest-Faktor, Übersteuerung und Gleichanteil je Kanal; reicht den Ton unverändert weiter.", makeLevelMeter},
        {"cw_keying", "CW-Tastqualität", "Messgeräte", "Tempo, Strich/Punkt-Verhältnis, Pausen, Gewicht, Flanken und Chirp einer CW-Aussendung (aus OnAir).", makeCwKeying},
        {"fsk_analysis", "FSK-Analyse", "Messgeräte", "Schrittrate, Shift, Stufen und Modulationsindex einer FSK-Aussendung im Ton, z. B. RTTY (aus OnAir).", makeFskAnalysis},
        {"afsk_analysis", "AFSK-Analyse", "Messgeräte", "Mark-/Space-Ton, Twist und Pegel von 1200-Baud-Packet (APRS) im FM-Ton (aus OnAir).", makeAfskAnalysis},
            {"fax", "Wetterfax", "Decoder", "Wetterkarten von der Kurzwelle (DWD Pinneberg u. a.): Start-/Stoppton, Phasing, Schräglauf; Bilder als PNG gespeichert (aus OnAir).", makeFax},
            {"navtex", "NAVTEX", "Decoder", "Seewetter und Navigationswarnungen auf 518 / 490 kHz (SITOR-B): Meldungen mit Kopf, Thema und Fehlerquote (aus OnAir).", makeNavtex},
            {"rtty", "RTTY", "Decoder", "Fernschreiben 45,45 bis 100 Baud, 85 bis 850 Hz Shift, mit automatischer Suche – Amateurfunk und DWD-Wetter (aus OnAir).", makeRtty},
            {"olivia", "Olivia & Co.", "Decoder", "Olivia, Contestia, MFSK, THOR, DominoEX und Hellschreiber – robuste Textbetriebsarten des Amateurfunks (aus OnAir).", makeKbd},
            {"psk", "PSK31", "Decoder", "BPSK31 bis 8PSK250: liest alle PSK-Signale im Ton gleichzeitig, Text je Signal (aus OnAir).", makePsk},
            {"cw_decoder", "CW (Morse)", "Decoder", "Liest alle Morsesignale im Ton gleichzeitig und lernt das Tempo jedes Senders (aus OnAir).", makeCwDecoder},
            {"adsb", "ADS-B (Flugzeuge)", "Decoder", "Flugzeuge auf 1090 MHz: Kennung, Rufzeichen, Höhe, Geschwindigkeit, Kurs, Position, Entfernung (aus OnAir). Stick auf 1090 MHz, 2,4 MS/s.", makeAdsb},
            {"ais", "AIS (Schiffe)", "Decoder", "Schiffe auf 161,975 / 162,025 MHz: Name, Rufzeichen, Art, Status, Position, Fahrt, Ziel (aus OnAir).", makeAis},
            {"aprs", "APRS", "Decoder", "Packet-Radio 1200 Bd auf 144,800 MHz: Positionen, Wetter, Nachrichten der Funkamateure (aus OnAir).", makeAprs},
            {"pocsag", "POCSAG / FLEX", "Decoder", "Funkrufe (Pager) POCSAG 512–2400 Bd und FLEX, z. B. DAPNET auf 439,9875 MHz (aus OnAir).", makePager},
            {"ism", "433-MHz-Sensoren", "Decoder", "Funk-Wetterstationen, Thermometer, Reifendruck, Funkschalter, Zähler auf 433 / 868 MHz – die Protokolle von rtl_433 (aus OnAir).", makeIsm},
        };
        addIqMeterTypes(v);   // Messgeräte and Störungssuche for IQ
        const std::vector<ModuleInfo> targets = {
        {"iq_recorder", "IQ-Aufnahme", "Ziele", "Nimmt das IQ-Band auf: SigMF (cf32) oder IQ-WAV 16 Bit mit Frequenz im auxi-Block (SDR#, HDSDR). Frequenz und Rate im Dateinamen.", makeIqRecorder},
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
