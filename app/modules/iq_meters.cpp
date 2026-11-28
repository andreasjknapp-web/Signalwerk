// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk modules: OnAir's IQ measuring instruments and interference finders (the "4.0" tool family), one module each.
// Each passes the IQ on unchanged and feeds a copy to OnAir's analyser:
//   narrow instruments (a channel): the channel is mixed to 0 Hz and decimated to at least the analyser's rate (OnAir's table);
//   band instruments (rate 1 MS/s or more): the whole band as it comes, or a part of it when the source is much wider.
// The frequency follows a click in a spectrum explorer before it, like a receiver, and shows in the explorers.
#include "modules.h"
#include "dect2/dsp/iq_dsp.h"
#include "dect2/x40/x40_meter.h"
#include "ui/widgets.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <deque>
#include <mutex>

namespace dect2::x40 {
std::unique_ptr<Decoder> makeEvm();
std::unique_ptr<Decoder> makeFreqAcc();
std::unique_ptr<Decoder> makePttLog();
std::unique_ptr<Decoder> makeInputHealth();
std::unique_ptr<Decoder> makePhaseNoise();
std::unique_ptr<Decoder> makeSsbTest();
std::unique_ptr<Decoder> makeSinad();
std::unique_ptr<Decoder> makeYFactor();
std::unique_ptr<Decoder> makeNoiseFloor();
std::unique_ptr<Decoder> makeNfmDev();
std::unique_ptr<Decoder> makeTxStability();
std::unique_ptr<Decoder> makePapr();
std::unique_ptr<Decoder> makeOccBw();
std::unique_ptr<Decoder> makeGlitch();
std::unique_ptr<Decoder> makePlNoise();
std::unique_ptr<Decoder> makeOccupancy();
std::unique_ptr<Decoder> makeIntermod();
std::unique_ptr<Decoder> makeSpur();
std::unique_ptr<Decoder> makeHopAnalyser();
std::unique_ptr<Decoder> makeBirdie();
std::unique_ptr<Decoder> makeBurst();
std::unique_ptr<Decoder> makeSpecKurt();
}  // namespace dect2::x40

namespace sw {
namespace {
namespace x = dect2::x40;

struct Tool {
    const char* id;            // typeId is "iq_" + id
    const char* name;
    const char* help;          // the description in the menu and the inspector
    double rate, minRate;      // OnAir's working and lowest sample rate
    double bwHz;               // OnAir's channel bandwidth (shown in the explorers)
    std::unique_ptr<x::Decoder> (*make)();
    bool band() const { return rate >= 1e6; }
};

const Tool kTools[] = {
    // Messgeräte
    {"mer", "Modulationsqualität (MER)", "Misst MER und EVM eines PSK-Trägers (BPSK, QPSK, 8-PSK) samt Symbolrate, Roll-off und Trägerablage. "
        "Den Empfänger bzw. die Frequenz auf die Mitte des Signals stellen.", 250000, 96000, 90000, x::makeEvm},
    {"freqacc", "Frequenzgenauigkeit", "Misst einen Träger in ±2,8 kHz um die eingestellte Frequenz: Ablage in Hz und ppm, Drift, Allan-Abweichung "
        "und Träger-Rausch-Dichte. Gut zum Prüfen des eigenen Quarzes (ppm-Korrektur des Sticks) an einem genauen Sender.", 48000, 16000, 6000, x::makeFreqAcc},
    {"pttlog", "Sendezeit-Logger", "Schreibt jede Aussendung auf einem Kanal mit Beginn, Länge und Pegel mit, zählt Belegung, kurzes Tasten "
        "und hängende Tasten.", 48000, 16000, 12000, x::makePttLog},
    {"inputhealth", "SDR-Eingangszustand", "Prüft das Signal des Sticks selbst: Pegel, Spitze, Übersteuerung, Gleichanteil und IQ-Fehler – "
        "mit einem Urteil, ob die Verstärkung passt.", 2000000, 100000, 2000000, x::makeInputHealth},
    {"phasenoise", "Phasenrauschen", "Phasenrauschen eines sauberen Trägers bei 10 Hz bis 100 kHz Abstand in dBc/Hz, integrierter Jitter und "
        "Nebenlinien.", 250000, 50000, 100000, x::makePhaseNoise},
    {"ssbtest", "SSB-Sendertest", "Für den Zweiton- oder Eintontest eines SSB-Senders: IMD3/5/7, Trägerrest, Gegenseitenband und Oberwellen. "
        "Frequenz auf den (unterdrückten) Träger stellen.", 48000, 12000, 4000, x::makeSsbTest},
    {"sinad", "FM-SINAD", "SINAD, THD und Hub eines FM-Senders mit Prüfton (300–3000 Hz) – z. B. zur Empfindlichkeitsmessung (12 dB SINAD).",
        48000, 24000, 16000, x::makeSinad},
    {"yfactor", "Rauschzahl (Y-Faktor)", "Rauschzahl eines Vorverstärkers oder des Sticks mit einer schaltbaren Rauschquelle: die Quelle ein- und "
        "ausschalten, das Modul misst den Y-Faktor und rechnet die Rauschzahl für übliche ENR-Werte aus.", 2000000, 250000, 200000, x::makeYFactor},
    {"noisefloor", "Rauschboden-Logger", "Beobachtet den Rauschboden in 16 Teilbändern über lange Zeit und meldet, wenn einer ansteigt – "
        "z. B. ein neues Störgerät in der Nachbarschaft.", 2000000, 500000, 2000000, x::makeNoiseFloor},
    {"nfmdev", "NFM-Hub und CTCSS", "Spitzenhub der Sprache, Übermodulation (2,5 / 5 kHz) und der CTCSS-Ton mit seinem Hub.", 48000, 24000, 16000, x::makeNfmDev},
    {"txstability", "Sender-Frequenzstabilität", "Wie ein Sender beim Tasten einschwingt: Frequenz am Anfang und am Ende, Einschwingzeit und Drift "
        "jeder Aussendung von 1 s oder länger.", 48000, 24000, 16000, x::makeTxStability},
    {"papr", "Crest-Faktor (PAPR)", "Verhältnis von Spitzen- zu mittlerer Leistung und die CCDF-Kurve – zeigt, ob ein Signal konstant (FM), "
        "gaußähnlich (OFDM) oder begrenzt ist.", 1000000, 100000, 500000, x::makePapr},
    {"occbw", "Belegte Bandbreite", "Belegte Bandbreite (99 %), Bandbreite bei -3/-6/-20/-26 dB, Mitte des Signals und Nachbarkanalleistung.",
        1000000, 100000, 500000, x::makeOccBw},
    {"glitch", "SDR-Datenstrom-Aussetzer", "Sucht Lücken im Datenstrom des Sticks: fehlende oder doppelte Abtastwerte, Nullfolgen, doppelte "
        "Blöcke und Pegelsprünge (USB-Probleme, überlasteter PC).", 2000000, 100000, 2000000, x::makeGlitch},
    // Störungssuche
    {"plnoise", "Stromleitungs-Störer", "Findet Impulsstörungen und ihren Takt: 100 Hz (Stromleitung, Isolator), 50 Hz (Halbwelle) oder ein "
        "anderer gleichmäßiger Takt (Schaltnetzteil). Am besten in AM-Bandbreite auf einer freien Frequenz.", 250000, 24000, 20000, x::makePlNoise},
    {"occupancy", "Kanalbelegung", "Teilt das Band in Kanäle und misst, wie oft und wie lange jeder belegt ist; listet die meistbelegten.",
        2000000, 500000, 2000000, x::makeOccupancy},
    {"intermod", "Intermodulation", "Sucht Spitzen auf Intermodulationsfrequenzen starker Signale (2·f1−f2 usw.) und prüft, ob sie den Signalen "
        "folgen – also im Empfänger entstehen – oder eigene Sender sind.", 2000000, 500000, 2000000, x::makeIntermod},
    {"spur", "Nebenwellen und Spiegel", "Sucht Spiegelfrequenzen, Oberwellen und feste Nebenlinien des Empfängers selbst und die Gleichanteil-Spitze.",
        2000000, 500000, 2000000, x::makeSpur},
    {"hop", "Frequenzspringer", "Erkennt Frequenzsprung-Sender: Sprungrate, Verweilzeit, Kanalzahl und Kanalabstand.", 2000000, 1000000, 2000000, x::makeHopAnalyser},
    {"birdie", "Dauerträger (Birdies)", "Listet schmale, dauerhafte Träger im Band mit Pegel und Drift – Pfeifstellen des eigenen Empfängers, "
        "Schaltnetzteile, Nachbargeräte.", 2000000, 500000, 2000000, x::makeBirdie},
    {"burst", "Burst-Finder", "Findet kurze Aussendungen (Funkfernbedienungen, Sensoren, Telemetrie) mit Zeit, Länge, Breite – und erkennt "
        "Quellen, die sich regelmäßig wiederholen.", 2000000, 1000000, 2000000, x::makeBurst},
    {"speckurt", "Spektrale Kurtosis", "Teilt das Band in saubere (gaußsches Rauschen) und auffällige Bereiche: gepulste Störer und Dauerträger.",
        2000000, 250000, 2000000, x::makeSpecKurt},
};
constexpr int kToolCount = (int)(sizeof(kTools) / sizeof(kTools[0]));
constexpr int kFirstInterference = 14;   // kTools[14...] are the interference finders

class IqMeter : public Module, public x::Sink {
public:
    explicit IqMeter(const Tool& t) : tool_(t) { type_ = std::string("iq_") + t.id; dec_ = t.make(); dec_->attach(this); }
    ~IqMeter() override { dropRxMark(id); }
    const char* typeId() const override { return type_.c_str(); }
    std::vector<PortDesc> inputs() const override { return {{"IQ", PortType::IQ}}; }
    std::vector<PortDesc> outputs() const override { return {{"IQ", PortType::IQ}}; }

    void build(double inRate) {
        built_ = false;
        inRate_ = inRate;
        // the whole band when the analyser wants about as much as the source gives, else a channel around the frequency
        whole_ = tool_.band() && wholeBand_.load() && inRate <= tool_.rate * 1.3 && inRate >= tool_.minRate;
        if (whole_) { workRate_ = inRate; }
        else {
            const double want = std::max(tool_.minRate, std::min(tool_.rate, inRate));
            dec_n_.configure(inRate, std::min(0.45 * want, 0.5 * tool_.bwHz + 0.1 * want), want);
            workRate_ = dec_n_.outRate();
            if (workRate_ < tool_.minRate * 0.99) { problem_.store(true); return; }
        }
        problem_.store(false);
        dec_->configure(workRate_);
        dec_->reset();
        nco_.reset(); dec_n_.reset();
        mixHz_ = 1e300;
        t_ = 0; lastFill_ = -1;
        built_ = true;
    }

    void process(const Signal* const* in, Signal* out) override {
        if (!in[0]) { out[0].iq.clear(); out[0].silent = true; return; }
        out[0].copyFrom(*in[0]);
        const Signal& s = *in[0];
        if (s.silent || s.iq.empty() || s.iqRate <= 0) return;
        if (s.markSeq != 0 && s.markSeq != lastMark_) {
            lastMark_ = s.markSeq;
            if (follow_.load(std::memory_order_relaxed)) freqHz_.store(s.markHz);
        }
        centre_.store(s.centreHz, std::memory_order_relaxed);
        bandRate_.store(s.iqRate, std::memory_order_relaxed);
        const bool reset = resetReq_.exchange(false);
        if (!built_ || s.iqRate != inRate_ || reset || rebuild_.exchange(false)) { build(s.iqRate); clearRows(); }
        if (!built_) return;
        const double f = whole_ ? s.centreHz : freqHz_.load(std::memory_order_relaxed);
        if (f != usedFreq_) {   // a new frequency is a new measurement
            if (usedFreq_ != 0 && !whole_) { dec_->reset(); clearRows(); }
            usedFreq_ = f;
            dec_->setCenterHz(f);
        }
        if (whole_) {
            dec_->feed(s.iq.data(), s.iq.size());
        } else {
            const double off = f - s.centreHz;
            inRange_.store(std::fabs(off) < 0.5 * s.iqRate * 0.95);
            if (off != mixHz_) { mixHz_ = off; nco_.set(off, s.iqRate); }
            mixed_.resize(s.iq.size());
            for (size_t i = 0; i < s.iq.size(); i++) mixed_[i] = nco_.mix(s.iq[i]);
            work_.clear();
            dec_n_.process(mixed_.data(), mixed_.size(), work_);
            dec_->feed(work_.data(), work_.size());
        }
        t_ += (double)s.iq.size() / s.iqRate;
        if (t_ - lastFill_ >= 0.25) {
            lastFill_ = t_;
            dect2::X40Telemetry tel;
            dec_->fill(tel);
            std::lock_guard<std::mutex> lk(mu_);
            headline_ = tel.headline;
            facts_ = tel.facts;
        }
    }

    // Sink (processing thread)
    void row(const char* kind, const std::string& id, const std::string& text, float) override {
        std::lock_guard<std::mutex> lk(mu_);
        char t[32]; const int s = (int)t_;
        std::snprintf(t, sizeof t, "%02d:%02d:%02d", s / 3600, (s / 60) % 60, s % 60);
        rows_.push_front({t, std::string(kind) + " " + id, text});
        if (rows_.size() > 60) rows_.pop_back();
    }
    void good(float, double) override {}
    void bad() override {}
    void energy() override {}
    double now() const override { return t_; }

    bool drawSettings() override {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        bool ch = false;
        if (tool_.band()) {
            ui::label("Ganzes Band");
            bool w = wholeBand_.load();
            if (ui::toggle("##whole", &w)) { wholeBand_.store(w); rebuild_.store(true); ch = true; }
            ImGui::SameLine(); ui::help("Ein: das ganze IQ-Band der Quelle wird ausgewertet. Aus: nur ein Ausschnitt um die Frequenz unten.");
        }
        if (!tool_.band() || !wholeBand_.load()) {
            double khz = freqHz_.load() / 1e3;
            ui::label("Frequenz");
            ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
            if (ImGui::InputDouble("##f", &khz, 0, 0, "%.3f kHz", ImGuiInputTextFlags_EnterReturnsTrue) || ImGui::IsItemDeactivatedAfterEdit()) { freqHz_.store(khz * 1e3); ch = true; }
            ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * dpi);
            if (ImGui::Button("auf Mitte")) { freqHz_.store(centre_.load()); ch = true; }
            ui::label("Folgt Klicks");
            bool fol = follow_.load();
            if (ui::toggle("##fol", &fol)) { follow_.store(fol); ch = true; }
            ImGui::SameLine(); ui::help("Ein Klick in einen Spektrum-Explorer vor diesem Modul stellt die Frequenz ein.");
            if (!inRange_.load()) { ImGui::PushStyleColor(ImGuiCol_Text, col::warn); ImGui::TextWrapped("Die Frequenz liegt außerhalb des IQ-Bands der Quelle."); ImGui::PopStyleColor(); }
        }
        if (problem_.load()) {
            ImGui::PushStyleColor(ImGuiCol_Text, col::bad);
            ImGui::TextWrapped("Die Quelle liefert zu wenig Bandbreite: dieses Messgerät braucht mindestens %.0f kS/s.", tool_.minRate / 1e3);
            ImGui::PopStyleColor();
        }
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * dpi);
        if (ImGui::Button("Messung neu beginnen")) resetReq_.store(true);
        ImGui::Spacing();
        std::lock_guard<std::mutex> lk(mu_);
        ImGui::PushFont(fonts().bold, 0.f);
        ImGui::TextWrapped("%s", headline_.empty() ? "wartet auf Daten" : headline_.c_str());
        ImGui::PopFont();
        if (!facts_.empty() && ImGui::BeginTable("##facts", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
            ImGui::TableSetupColumn("a", ImGuiTableColumnFlags_WidthStretch, 0.38f);
            ImGui::TableSetupColumn("b", ImGuiTableColumnFlags_WidthStretch, 0.62f);
            for (const auto& [k, v] : facts_) {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0); ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextWrapped("%s", k.c_str()); ImGui::PopStyleColor();
                ImGui::TableSetColumnIndex(1); ImGui::TextWrapped("%s", v.c_str());
            }
            ImGui::EndTable();
        }
        if (!rows_.empty()) {
            ImGui::Spacing();
            ui::heading("Verlauf");
            ImGui::PushFont(fonts().mono, 0.f);
            for (const auto& r : rows_) {
                ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextUnformatted(r.time.c_str()); ImGui::PopStyleColor();
                ImGui::SameLine(); ImGui::TextUnformatted(r.what.c_str());
                ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextWrapped("%s", r.text.c_str()); ImGui::PopStyleColor();
            }
            ImGui::PopFont();
        }
        return ch;
    }
    void drawWindows() override {
        if (tool_.band() && wholeBand_.load()) { dropRxMark(id); return; }
        RxMark m;
        m.id = id; m.hz = freqHz_.load(); m.lo = -0.5 * tool_.bwHz; m.hi = 0.5 * tool_.bwHz;
        m.label = title.empty() ? tool_.name : title;
        publishRxMark(m);
    }
    std::string status() const override { std::lock_guard<std::mutex> lk(mu_); return headline_.empty() ? "wartet auf Daten" : headline_; }
    bool hasProblem() const override { return problem_.load(); }
    std::vector<Field> fields() override {
        return {{"frequenz_hz", [this] { char t[32]; std::snprintf(t, sizeof t, "%.0f", freqHz_.load()); return std::string(t); },
                 [this](const std::string& s) { try { freqHz_.store(std::stod(s)); } catch (...) {} }},
                fieldAtomicBool("folgt_klicks", follow_), fieldAtomicBool("ganzes_band", wholeBand_)};
    }
    void applySettings() override { rebuild_.store(true); }

    // for tests
    std::string headline() const { std::lock_guard<std::mutex> lk(mu_); return headline_; }
    std::vector<std::pair<std::string, std::string>> facts() const { std::lock_guard<std::mutex> lk(mu_); return facts_; }
    std::vector<std::string> rowTexts() const { std::lock_guard<std::mutex> lk(mu_); std::vector<std::string> v; for (auto& r : rows_) v.push_back(r.what + ": " + r.text); return v; }
    void setFreq(double hz) { freqHz_.store(hz); }

private:
    struct Row { std::string time, what, text; };
    void clearRows() { std::lock_guard<std::mutex> lk(mu_); rows_.clear(); headline_.clear(); facts_.clear(); }

    const Tool& tool_;
    std::string type_;
    std::unique_ptr<x::Decoder> dec_;
    dect2::iq::Nco nco_;
    dect2::iq::Decimator dec_n_;
    std::vector<cf32> mixed_, work_;
    bool built_ = false, whole_ = false;
    double inRate_ = 0, workRate_ = 0, mixHz_ = 1e300, usedFreq_ = 0, t_ = 0, lastFill_ = -1;
    uint32_t lastMark_ = 0;
    std::atomic<double> freqHz_{7.1e6}, centre_{0}, bandRate_{0};
    std::atomic<bool> follow_{true}, wholeBand_{true}, resetReq_{false}, rebuild_{false}, problem_{false}, inRange_{true};
    mutable std::mutex mu_;
    std::string headline_;
    std::vector<std::pair<std::string, std::string>> facts_;
    std::deque<Row> rows_;
};

}  // namespace

void addIqMeterTypes(std::vector<ModuleInfo>& v) {
    for (int i = 0; i < kToolCount; i++) {
        const Tool* t = &kTools[i];
        v.push_back({std::string("iq_") + t->id, t->name, i < kFirstInterference ? "Messgeräte" : "Störungssuche",
                     std::string(t->help) + " (aus OnAir)", [t] { return (Module*)new IqMeter(*t); }});
    }
}
std::string iqMeterHeadline(Module* m) { if (auto* x = dynamic_cast<IqMeter*>(m)) return x->headline(); return {}; }
std::vector<std::pair<std::string, std::string>> iqMeterFacts(Module* m) { if (auto* x = dynamic_cast<IqMeter*>(m)) return x->facts(); return {}; }
std::vector<std::string> iqMeterRows(Module* m) { if (auto* x = dynamic_cast<IqMeter*>(m)) return x->rowTexts(); return {}; }
void iqMeterSetFreq(Module* m, double hz) { if (auto* x = dynamic_cast<IqMeter*>(m)) x->setFreq(hz); }

}  // namespace sw
