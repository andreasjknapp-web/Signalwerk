// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk modules: the two filter chains from OnAir (via the Filter program): sound cleanup and audio control.
#include "modules.h"
#include "dect2/audio/audio_cleanup.h"
#include "dect2/audio/audio_control.h"
#include "dect2/tones/tones_proto.h"
#include "ui/widgets.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace sw {
using namespace dect2::actl;
namespace {

const char* kStereoNames[] = {"Stereo", "Mono", "Kanäle tauschen", "Nur links", "Nur rechts"};
const char* kEqNames[] = {"Flach", "Sprache", "Musik", "CW", "Eigene"};
const char* kAgcNames[] = {"Aus", "Schnell", "Langsam"};
const char* kDeemphNames[] = {"Aus", "50 µs (Europa)", "75 µs (USA)"};
const char* kSqNames[] = {"Aus", "Pegel", "Signal/Rauschen", "CTCSS-Ton", "DCS-Code"};
const char* kSlopeNames[] = {"12 dB/Oktave", "24 dB/Oktave"};

// ---------------------------------------------------------------- Klangbereinigung

class CleanupModule : public Module {
public:
    CleanupModule() { chain_.setConfig(&cfg_); c.master = true; c.nr = true; cfg_.set(c); }
    const char* typeId() const override { return "cleanup"; }
    std::vector<PortDesc> inputs() const override { return {{"Audio", PortType::Audio}}; }
    std::vector<PortDesc> outputs() const override { return {{"Audio", PortType::Audio}}; }
    void prepare() override { chain_.prepare(kRate); }
    void process(const Signal* const* in, Signal* out) override {
        const float* src = in[0] ? in[0]->audio.data() : zero_;
        const float* r = chain_.process(src, kBlock, scratch_);
        std::copy(r, r + kBlock * 2, out[0].audio.begin());
        out[0].silent = !in[0] || in[0]->silent;
    }
    bool drawSettings() override {
        const bool on = c.master;
        bool ch = false;
    ch |= ui::sectionBegin("nr", "Rauschminderung", &c.nr, "Lernt das gleichmäßige Grundrauschen und senkt es ab, ohne das typische Blubbern. "
                       "Stärke: 6 bis 28 dB Absenkung.");
    ch |= ui::percent("Stärke", "##nrs", &c.nrStrength);
    ui::sectionEnd();
    ch |= ui::sectionBegin("ki", "KI-Rauschentferner", &c.neural, "RNNoise, ein kleines neuronales Netz: entfernt Rauschen aus Sprache. "
                       "Nur für Sprache – nicht für Musik, CW oder Daten. Verzögert um ca. 20 ms.");
    ch |= ui::percent("Stärke", "##kis", &c.neuralStrength);
    ui::sectionEnd();
    ch |= ui::sectionBegin("an", "Automatische Kerbe", &c.autoNotch, "Findet bis zu 4 gleichmäßige Pfeiftöne und schneidet sie heraus. "
                       "Ein Ton muss ca. 0,25 s stehen, damit Sprache unberührt bleibt.");
    ui::sectionEnd();
    ch |= ui::sectionBegin("mn", "Manuelle Kerbe", &c.notch, "Schneidet eine feste Frequenz heraus, z. B. einen bekannten Störton.");
    ch |= ui::sliderF("Frequenz", "##mnf", &c.notchHz, 100.f, 5000.f, "%.0f Hz", ImGuiSliderFlags_Logarithmic);
    ch |= ui::percent("Breite", "##mnw", &c.notchWidth);
    ui::sectionEnd();
    ch |= ui::sectionBegin("vo", "Sprach-EQ", &c.voice, "Hebt den Sprachbereich an und nimmt Dröhnen weg: Sprache wird verständlicher.");
    ch |= ui::percent("Menge", "##voa", &c.voiceAmount);
    ui::sectionEnd();
    ch |= ui::sectionBegin("de", "De-Esser", &c.deess, "Dämpft scharfe Zischlaute (s, sch).");
    ch |= ui::percent("Menge", "##dea", &c.deessAmount);
    ui::sectionEnd();
    ch |= ui::sectionBegin("ga", "Rauschsperre", &c.gate, "Schaltet stumm, solange nur Rauschen kommt: der Pegel muss so viel über dem Rauschboden liegen.");
    ch |= ui::sliderF("Abstand", "##gao", &c.gateOffsetDb, 3.f, 24.f, "%.0f dB");
    ui::sectionEnd();
    ch |= ui::sectionBegin("le", "Pegelausgleich", &c.level, "Hält die Lautstärke gleichmäßig. Ein Begrenzer am Ende verhindert Übersteuern.");
    ch |= ui::sliderF("Zielpegel", "##let", &c.levelTargetDb, -30.f, -10.f, "%.0f dBFS");
    ch |= ui::percent("Menge", "##lea", &c.levelAmount);
    ui::label("Pausen");
    if (ui::toggle("##leh", &c.levelHold)) ch = true;
    ImGui::SameLine(0, 10); ImGui::AlignTextToFramePadding(); ImGui::TextUnformatted("Rauschen in Sprechpausen nicht hochziehen");
    ui::sectionEnd();
        (void)on;
        c.master = true;
        if (ch) cfg_.set(c);
        return ch;
    }
    std::string status() const override {
        char t[96]; std::string s;
        if (c.nr) { std::snprintf(t, sizeof t, "Rauschminderung %.0f dB", cfg_.statNrDb.load()); s = t; }
        const float n = c.autoNotch ? cfg_.statNotchHz.load() : 0.f;
        if (n > 0) { std::snprintf(t, sizeof t, "%sPfeifton %.0f Hz weg", s.empty() ? "" : " · ", n); s += t; }
        if (c.gate) s += chain_.gateOpen() ? (s.empty() ? "Sperre offen" : " · Sperre offen") : (s.empty() ? "Sperre zu" : " · Sperre zu");
        return s;
    }
    std::vector<Field> fields() override {
        return {fieldBool("nr", c.nr), fieldFloat("nr_staerke", c.nrStrength, 0.f, 1.f), fieldBool("ki", c.neural), fieldFloat("ki_staerke", c.neuralStrength, 0.f, 1.f),
                fieldBool("auto_kerbe", c.autoNotch), fieldBool("kerbe", c.notch), fieldFloat("kerbe_hz", c.notchHz, 50.f, 20000.f), fieldFloat("kerbe_breite", c.notchWidth, 0.f, 1.f),
                fieldBool("pegel", c.level), fieldFloat("pegel_ziel_db", c.levelTargetDb, -40.f, -6.f), fieldFloat("pegel_menge", c.levelAmount, 0.f, 1.f), fieldBool("pegel_pausen", c.levelHold),
                fieldBool("sperre", c.gate), fieldFloat("sperre_abstand_db", c.gateOffsetDb, 0.f, 30.f), fieldBool("sprache", c.voice), fieldFloat("sprache_menge", c.voiceAmount, 0.f, 1.f),
                fieldBool("deesser", c.deess), fieldFloat("deesser_menge", c.deessAmount, 0.f, 1.f)};
    }
    void applySettings() override { c.master = true; cfg_.set(c); }

private:
    dect2::AudioCleanupSettings c;
    dect2::AudioCleanupConfig cfg_;
    dect2::AudioCleanup chain_;
    float scratch_[dect2::AudioCleanup::kMaxChunk * 2] = {};
    float zero_[kBlock * 2] = {};
};

// ---------------------------------------------------------------- Filterkette

class ControlModule : public Module {
public:
    ControlModule() { chain_.setConfig(&cfg_); k.on = true; cfg_.set(k); }
    const char* typeId() const override { return "control"; }
    std::vector<PortDesc> inputs() const override { return {{"Audio", PortType::Audio}}; }
    std::vector<PortDesc> outputs() const override { return {{"Audio", PortType::Audio}}; }
    void prepare() override { chain_.prepare(kRate); }
    void process(const Signal* const* in, Signal* out) override {
        const float* src = in[0] ? in[0]->audio.data() : zero_;
        const float* r = chain_.process(src, kBlock, scratch_);
        std::copy(r, r + kBlock * 2, out[0].audio.begin());
        out[0].silent = !in[0] || in[0]->silent;
    }
    bool drawSettings() override {
    bool ch = false;
    ch |= ui::combo("Kanäle", "##st", &k.stereo, kStereoNames, 5);
    ImGui::Dummy(ImVec2(0, 2));

    ch |= ui::sectionBegin("hp", "Hochpass", &k.hp, "Nimmt tiefe Töne weg (Brummen, Rumpeln).");
    ch |= ui::sliderF("Grenze", "##hpf", &k.hpHz, 20.f, 2000.f, "%.0f Hz", ImGuiSliderFlags_Logarithmic);
    { int i = k.hpSlope == 24; ui::label("Steilheit"); if (ImGui::Combo("##hps", &i, kSlopeNames, 2)) { k.hpSlope = i ? 24 : 12; ch = true; } }
    ui::sectionEnd();
    ch |= ui::sectionBegin("lp", "Tiefpass", &k.lp, "Nimmt hohe Töne weg (Zischen, Rauschen über dem Sprachband).");
    ch |= ui::sliderF("Grenze", "##lpf", &k.lpHz, 500.f, 15000.f, "%.0f Hz", ImGuiSliderFlags_Logarithmic);
    { int i = k.lpSlope == 24; ui::label("Steilheit"); if (ImGui::Combo("##lps", &i, kSlopeNames, 2)) { k.lpSlope = i ? 24 : 12; ch = true; } }
    ui::sectionEnd();
    ch |= ui::sectionBegin("no", "Kerbe", &k.notch, "Schneidet eine feste Frequenz heraus. Güte: je höher, desto schmaler.");
    ch |= ui::sliderF("Frequenz", "##nof", &k.notchHz, 100.f, 5000.f, "%.0f Hz", ImGuiSliderFlags_Logarithmic);
    ch |= ui::sliderF("Güte", "##noq", &k.notchQ, 2.f, 50.f, "%.0f", ImGuiSliderFlags_Logarithmic);
    ui::sectionEnd();
    ch |= ui::sectionBegin("an", "Automatische Kerbe", &k.autoNotch, "Wie in der Klangbereinigung: entfernt gleichmäßige Pfeiftöne, lässt Sprache in Ruhe.");
    ui::sectionEnd();
    ch |= ui::sectionBegin("eq", "Equalizer", &k.eq, "5 Bänder: 120 Hz, 400 Hz, 1 kHz, 2,5 kHz, 6 kHz.");
    if (ui::combo("Vorlage", "##eqp", &k.eqPreset, kEqNames, 5)) { if (k.eqPreset != EqPreset::Custom) eqPresetGains(k.eqPreset, k.eqDb); ch = true; }
    {
        const char* bands[] = {"120 Hz", "400 Hz", "1 kHz", "2,5 kHz", "6 kHz"};
        for (int i = 0; i < kEqBands; i++) {
            char id[16]; std::snprintf(id, sizeof id, "##eq%d", i);
            if (ui::sliderF(bands[i], id, &k.eqDb[i], -12.f, 12.f, "%+.1f dB")) { k.eqPreset = EqPreset::Custom; ch = true; }
        }
    }
    ui::sectionEnd();
    {
        bool on = k.deemph != Deemph::Off;
        ch |= ui::sectionBegin("dm", "De-Emphasis", &on, "Für UKW-Rundfunk: senkt die beim Senden angehobenen Höhen wieder ab.");
        if (on && k.deemph == Deemph::Off) { k.deemph = Deemph::Us50; ch = true; }
        if (!on && k.deemph != Deemph::Off) { k.deemph = Deemph::Off; ch = true; }
        int i = std::max(0, (int)k.deemph - 1);
        const char* n[] = {kDeemphNames[1], kDeemphNames[2]};
        ui::label("Zeitkonstante");
        if (ImGui::Combo("##dmt", &i, n, 2)) { k.deemph = (Deemph)(i + 1); ch = true; }
        ui::sectionEnd();
    }
    {
        bool on = k.agc != AgcMode::Off;
        ch |= ui::sectionBegin("agc", "AGC", &on, "Automatische Lautstärkeregelung. Zieht das Rauschen in Sprechpausen nicht hoch.");
        if (on && k.agc == AgcMode::Off) { k.agc = AgcMode::Slow; ch = true; }
        if (!on && k.agc != AgcMode::Off) { k.agc = AgcMode::Off; ch = true; }
        int i = std::max(0, (int)k.agc - 1);
        const char* n[] = {kAgcNames[1], kAgcNames[2]};
        ui::label("Regelung");
        if (ImGui::Combo("##agm", &i, n, 2)) { k.agc = (AgcMode)(i + 1); ch = true; }
        ch |= ui::sliderF("Zielpegel", "##agt", &k.agcTargetDb, -30.f, -10.f, "%.0f dBFS");
        ui::sectionEnd();
    }
    {
        bool on = k.shiftHz != 0.f || k.cwToneHz != 0.f;
        static float lastShift = 100.f;
        ch |= ui::sectionBegin("cl", "Klarifier / CW-Tonhöhe", &on, "Verschiebt die Tonhöhe: bei SSB, wenn die Stimme zu hoch oder zu tief klingt; "
                           "bei CW stellt die Tonhöhe den Pfeifton auf die gewünschte Höhe (Ausgang des Empfängers: 700 Hz).");
        if (on && k.shiftHz == 0.f && k.cwToneHz == 0.f) { k.shiftHz = lastShift; ch = true; }
        if (!on && (k.shiftHz != 0.f || k.cwToneHz != 0.f)) { if (k.shiftHz != 0.f) lastShift = k.shiftHz; k.shiftHz = 0.f; k.cwToneHz = 0.f; ch = true; }
        ch |= ui::sliderF("Verschiebung", "##sh", &k.shiftHz, -1000.f, 1000.f, "%+.0f Hz");
        ui::label("CW-Tonhöhe");
        if (ImGui::SliderFloat("##cw", &k.cwToneHz, 0.f, 1200.f, k.cwToneHz == 0.f ? "aus" : "%.0f Hz", ImGuiSliderFlags_AlwaysClamp)) ch = true;
        ui::sectionEnd();
    }
    {
        bool on = k.sqKind != SquelchKind::Off;
        static SquelchKind lastKind = SquelchKind::Snr;
        ch |= ui::sectionBegin("sq", "Squelch", &on, "Schaltet stumm, wenn kein Signal da ist. Pegel: nach Lautstärke. Signal/Rauschen: nach Sprachqualität. "
                           "CTCSS/DCS: nur bei Aussendungen mit diesem Unterton bzw. Code.");
        if (on && k.sqKind == SquelchKind::Off) { k.sqKind = lastKind; ch = true; }
        if (!on && k.sqKind != SquelchKind::Off) { lastKind = k.sqKind; k.sqKind = SquelchKind::Off; ch = true; }
        int i = std::max(0, (int)k.sqKind - 1);
        const char* n[] = {kSqNames[1], kSqNames[2], kSqNames[3], kSqNames[4]};
        ui::label("Art");
        if (ImGui::Combo("##sqk", &i, n, 4)) { k.sqKind = (SquelchKind)(i + 1); ch = true; }
        if (k.sqKind == SquelchKind::Level || (k.sqKind == SquelchKind::Off && lastKind == SquelchKind::Level))
            ch |= ui::sliderF("Schwelle", "##sqo", &k.sqOpenDb, -90.f, -10.f, "%.0f dBFS");
        else if (k.sqKind == SquelchKind::Snr || (k.sqKind == SquelchKind::Off && lastKind == SquelchKind::Snr))
            ch |= ui::sliderF("Schwelle", "##sqs", &k.sqOpenDb, 0.f, 30.f, "%.0f dB");
        else if (k.sqKind == SquelchKind::Ctcss) {
            ui::label("CTCSS-Ton");
            char cur[24]; std::snprintf(cur, sizeof cur, k.ctcssHz > 0 ? "%.1f Hz" : "wählen", k.ctcssHz);
            if (ImGui::BeginCombo("##ctc", cur)) {
                for (int t = 0; t < 50; t++) {
                    char nm[24]; std::snprintf(nm, sizeof nm, "%.1f Hz", kCtcssHz[t]);
                    if (ImGui::Selectable(nm, std::fabs(k.ctcssHz - kCtcssHz[t]) < 0.05f)) { k.ctcssHz = kCtcssHz[t]; ch = true; }
                }
                ImGui::EndCombo();
            }
        } else if (k.sqKind == SquelchKind::Dcs) {
            ui::label("DCS-Code");
            char buf[8]; std::snprintf(buf, sizeof buf, "%03d", k.dcsCode);
            if (ImGui::InputText("##dcs", buf, sizeof buf, ImGuiInputTextFlags_CharsDecimal)) {
                int v = std::atoi(buf);
                bool octal = true; for (char* q = buf; *q; q++) if (*q > '7') octal = false;
                if (octal && v >= 0 && v <= 777) { k.dcsCode = v; ch = true; }
            }
            if (!dect2::tones::dcsStandard(k.dcsCode)) { ImGui::SameLine(); ImGui::TextColored(col::v(col::warn), "kein Standardcode"); }
        }
        if (k.sqKind == SquelchKind::Level || k.sqKind == SquelchKind::Snr) ch |= ui::sliderF("Hysterese", "##sqh", &k.sqHystDb, 0.f, 12.f, "%.0f dB");
        ch |= ui::sliderF("Nachlauf", "##sqg", &k.sqHangMs, 0.f, 2000.f, "%.0f ms");
        ch |= ui::sliderF("Ende abschneiden", "##sqt", &k.sqTailMs, 0.f, 400.f, k.sqTailMs == 0.f ? "aus" : "%.0f ms");
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("Der Ton läuft so viel später, damit das Rauschen am Ende einer Aussendung\nabgeschnitten wird, bevor man es hört.");
        ui::sectionEnd();
    }
        k.on = true;
        if (ch) cfg_.set(k);
        return ch;
    }
    std::string status() const override {
        char t[96]; std::string s;
        if (k.hp || k.lp) { std::snprintf(t, sizeof t, "%s%.0f–%.0f Hz", "", k.hp ? k.hpHz : 0.f, k.lp ? k.lpHz : 24000.f); s = t; }
        if (k.sqKind != SquelchKind::Off) s += cfg_.statSqOpen.load() ? (s.empty() ? "Squelch offen" : " · Squelch offen") : (s.empty() ? "Squelch zu" : " · Squelch zu");
        if (k.agc != AgcMode::Off) { std::snprintf(t, sizeof t, "%sAGC %+.0f dB", s.empty() ? "" : " · ", cfg_.statAgcDb.load()); s += t; }
        return s;
    }
    std::vector<Field> fields() override {
        std::vector<Field> f = {
            {"kanaele", [this] { return std::to_string((int)k.stereo); }, [this](const std::string& s) { try { k.stereo = (StereoMode)std::clamp(std::stoi(s), 0, 4); } catch (...) {} }},
            fieldBool("hochpass", k.hp), fieldFloat("hochpass_hz", k.hpHz, 20.f, 5000.f), fieldInt("hochpass_steil", k.hpSlope, 12, 24),
            fieldBool("tiefpass", k.lp), fieldFloat("tiefpass_hz", k.lpHz, 300.f, 20000.f), fieldInt("tiefpass_steil", k.lpSlope, 12, 24),
            fieldBool("eq", k.eq),
            {"eq_vorlage", [this] { return std::to_string((int)k.eqPreset); }, [this](const std::string& s) { try { k.eqPreset = (EqPreset)std::clamp(std::stoi(s), 0, (int)EqPreset::Count - 1); } catch (...) {} }},
            fieldBool("kerbe", k.notch), fieldFloat("kerbe_hz", k.notchHz, 50.f, 20000.f), fieldFloat("kerbe_q", k.notchQ, 1.f, 100.f),
            fieldBool("auto_kerbe", k.autoNotch),
            {"deemphasis", [this] { return std::to_string((int)k.deemph); }, [this](const std::string& s) { try { k.deemph = (Deemph)std::clamp(std::stoi(s), 0, 2); } catch (...) {} }},
            {"agc", [this] { return std::to_string((int)k.agc); }, [this](const std::string& s) { try { k.agc = (AgcMode)std::clamp(std::stoi(s), 0, 2); } catch (...) {} }},
            fieldFloat("agc_ziel_db", k.agcTargetDb, -40.f, -6.f), fieldFloat("klarifier_hz", k.shiftHz, -1000.f, 1000.f), fieldFloat("cw_ton_hz", k.cwToneHz, 0.f, 1500.f),
            {"squelch", [this] { return std::to_string((int)k.sqKind); }, [this](const std::string& s) { try { k.sqKind = (SquelchKind)std::clamp(std::stoi(s), 0, 4); } catch (...) {} }},
            fieldFloat("squelch_db", k.sqOpenDb, -100.f, 40.f), fieldFloat("squelch_hyst_db", k.sqHystDb, 0.f, 20.f), fieldFloat("squelch_nachlauf_ms", k.sqHangMs, 0.f, 3000.f),
            fieldFloat("squelch_ende_ms", k.sqTailMs, 0.f, 400.f), fieldFloat("ctcss_hz", k.ctcssHz, 0.f, 300.f), fieldInt("dcs", k.dcsCode, 0, 777)};
        static const char* eqk[] = {"eq_db0", "eq_db1", "eq_db2", "eq_db3", "eq_db4"};
        for (int i = 0; i < kEqBands; i++) f.push_back(fieldFloat(eqk[i], k.eqDb[i], -18.f, 18.f));
        return f;
    }
    void applySettings() override { k.on = true; cfg_.set(k); }

private:
    AudioControlSettings k;
    dect2::AudioControlConfig cfg_;
    dect2::AudioControl chain_;
    float scratch_[dect2::AudioControl::kMaxChunk * 2] = {};
    float zero_[kBlock * 2] = {};
};

}  // namespace

Module* makeCleanup() { return new CleanupModule(); }
Module* makeControl() { return new ControlModule(); }

}  // namespace sw
