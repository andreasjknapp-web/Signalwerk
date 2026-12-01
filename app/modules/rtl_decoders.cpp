// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk modules, stage 6b: decoders on the IQ band of an RTL-SDR stick (OnAir's receivers):
//   ADS-B (Flugzeuge)   AdsbReceiver: Mode S / ADS-B on 1090 MHz, the stick tuned to 1090 MHz, at least 2 MS/s
//   AIS (Schiffe)       AisReceiver: both channels 161.975 / 162.025 MHz, the stick near 162 MHz
//   APRS                PacketReceiver: AX.25 1200 Bd AFSK on an FM channel (Europe 144.800 MHz)
//   POCSAG              PagerReceiver: POCSAG 512 / 1200 / 2400 and FLEX pagers (e.g. DAPNET 439.9875 MHz)
//   433-MHz-Sensoren    IsmReceiver: weather stations, tyre pressure, remote controls, meters (rtl_433's protocols) around the dial
// Each passes the IQ on unchanged and decodes on its own thread (a ring of about half a second between), so a slow decoder never holds up the rack.
#include "modules.h"
#include "decoder_util.h"
#include "dect2/adsb/adsb_msg.h"
#include "dect2/adsb/adsb_reg.h"
#include "dect2/adsb/adsb_rx.h"
#include "dect2/ais/ais_rx.h"
#include "dect2/ism/ism_proto.h"
#include "dect2/ism/ism_rx.h"
#include "dect2/ism/ism_tel.h"
#include "dect2/packet/packet_rx.h"
#include "dect2/pager/pager_rx.h"
#include "dect2/pager/pager_tel.h"
#include "ui/map_view.h"
#include "ui/widgets.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cfloat>
#include <cstdio>
#include <cstring>
#include <map>
#include <mutex>
#include <thread>

namespace sw {
namespace {

std::string ago(double s) {
    char t[32];
    if (s < 60) std::snprintf(t, sizeof t, "%.0f s", s);
    else if (s < 3600) std::snprintf(t, sizeof t, "%.0f min", s / 60);
    else std::snprintf(t, sizeof t, "%.1f h", s / 3600);
    return t;
}
std::string mhz(double hz) { char t[32]; std::snprintf(t, sizeof t, "%.4f MHz", hz / 1e6); return t; }
std::string csvQ(const std::string& s) { std::string o = "\""; for (char c : s) { if (c == '"') o += '"'; o += (c == '\n' || c == '\r') ? ' ' : c; } return o + "\""; }

// ---------------------------------------------------------------- the common part: IQ through, a ring to the decoder thread, the window
class IqDecoderBase : public Module {
public:
    std::vector<PortDesc> inputs() const override { return {{"IQ", PortType::IQ}}; }
    std::vector<PortDesc> outputs() const override { return {{"IQ", PortType::IQ}}; }

    void process(const Signal* const* in, Signal* out) override {
        if (!in[0]) { out[0].iq.clear(); out[0].silent = true; return; }
        out[0].copyFrom(*in[0]);
        const Signal& s = *in[0];
        if (s.silent || s.iq.empty() || s.iqRate <= 0) return;
        if (s.markSeq != 0 && s.markSeq != lastMark_) { lastMark_ = s.markSeq; if (follow_.load()) onMark(s.markHz); }
        if (!th_.joinable()) th_ = std::thread([this] { loop(); });
        std::lock_guard<std::mutex> lk(rmu_);
        if (s.iqRate != rate_ || s.centreHz != centre_) {   // a new band: the decoder starts again (after what is queued)
            rate_ = s.iqRate; centre_ = s.centreHz;
            ring_.assign((size_t)std::max(65536.0, rate_ * 0.5), cf32());
            head_ = tail_ = fill_ = 0;
            bandChanged_ = true;
        }
        const size_t n = s.iq.size(), cap = ring_.size();
        if (fill_ + n > cap) { dropped_ += n; return; }
        for (size_t i = 0; i < n; i++) { ring_[head_] = s.iq[i]; head_ = head_ + 1 == cap ? 0 : head_ + 1; }
        fill_ += n;
        cv_.notify_one();
    }
    void stopWorker() {
        { std::lock_guard<std::mutex> lk(rmu_); quit_ = true; }
        cv_.notify_all();
        if (th_.joinable()) th_.join();
    }
    // tests and the preview: wait until everything queued is decoded, then read the telemetry
    void sync() {
        for (int i = 0; i < 20000; i++) {
            { std::lock_guard<std::mutex> lk(rmu_); if (fill_ == 0 && !busy_) break; }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        std::lock_guard<std::mutex> lk(decMu_);
        flushDecoder();
        poll();
    }

    // what each decoder does (all on the decoder thread, under decMu_)
    virtual void band(double rate, double centreHz) = 0;   // a new band: configure, set the offset
    virtual void feedDecoder(const cf32* x, size_t n) = 0;
    virtual void poll() = 0;                                // telemetry into the module's snapshot
    virtual void flushDecoder() {}
    virtual void onMark(double hz) { (void)hz; }
    // the window
    virtual void view(float h) = 0;
    virtual void settings(bool& ch) = 0;
    virtual std::string saveText() = 0;
    virtual const char* saveExt() const { return "csv"; }
    virtual void clearAll() = 0;
    virtual const char* fileTag() const = 0;

    bool hasStage() const override { return true; }
    bool drawStage(float w, float h) override {
        ImGui::BeginChild("##stageview", ImVec2(w, h), ImGuiChildFlags_None, ImGuiWindowFlags_NoScrollbar);
        view(h - 4);
        ImGui::EndChild();
        return false;
    }
    bool drawSettings() override {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        bool ch = false;
        if (!onStage) {   // on the stage the view stands large beside the settings
            view(260 * dpi);
            if (ImGui::Button(big_ ? "Fenster schließen" : "Großes Fenster")) { big_ = !big_; ch = true; }
            ImGui::SameLine();
        }
        if (ImGui::Button("Speichern")) saved_ = saveDecoderText(saveText(), fileTag(), saveExt());
        ImGui::SameLine();
        if (ImGui::Button("Leeren")) clearAll();
        if (!saved_.empty()) { ImGui::PushStyleColor(ImGuiCol_Text, col::faint); ImGui::TextWrapped("%s", saved_.c_str()); ImGui::PopStyleColor(); }
        const uint64_t d = droppedShown();
        if (d) { ImGui::PushStyleColor(ImGuiCol_Text, col::warn); ImGui::TextWrapped("Rechner zu langsam: %llu Abtastwerte verworfen", (unsigned long long)d); ImGui::PopStyleColor(); }
        settings(ch);
        return ch;
    }
    void drawWindows() override {
        if (!big_) return;
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        ImGui::SetNextWindowSize(ImVec2(1000 * dpi, 640 * dpi), ImGuiCond_FirstUseEver);
        char name[96]; std::snprintf(name, sizeof name, "%s###rtldec%d", title.empty() ? typeId() : title.c_str(), id);
        if (ImGui::Begin(name, &big_, ImGuiWindowFlags_NoCollapse)) view(ImGui::GetContentRegionAvail().y - 4);
        ImGui::End();
    }
    std::vector<Field> baseFields() { return {fieldBool("grosses_fenster", big_)}; }
    uint64_t droppedShown() const { std::lock_guard<std::mutex> lk(rmu_); return dropped_; }
    // where the band is (for the window): rate, centre
    void bandNow(double& rate, double& centre) const { std::lock_guard<std::mutex> lk(rmu_); rate = rate_; centre = centre_; }

    static bool beginTable(const char* id, int cols, float h) {
        return ImGui::BeginTable(id, cols, ImGuiTableFlags_ScrollY | ImGuiTableFlags_ScrollX | ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_Resizable | ImGuiTableFlags_SizingFixedFit,
                                 ImVec2(-1, h));
    }
    static void statusLine(bool good, const std::string& t) {
        ImGui::PushStyleColor(ImGuiCol_Text, good ? col::accent : col::dim);
        ImGui::TextWrapped("%s", t.c_str());
        ImGui::PopStyleColor();
    }
    static void hint(const char* t) { ImGui::PushStyleColor(ImGuiCol_Text, col::faint); ImGui::TextWrapped("%s", t); ImGui::PopStyleColor(); }
    // "SDR hierher stellen": the SDR module in front of this one (along the IQ cables) to centreHz with at least minRate
    void tuneSdrRow(double centreHz, double minRate, const char* what) {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * dpi);
        if (ImGui::Button("SDR hierher stellen")) {
            IqTunable* t = iqTunableFor(id);
            std::string why;
            if (!t) { tuneMsg_ = "Vor diesem Modul hängt kein SDR-Modul (IQ-Kabel)."; tuneOk_ = false; }
            else if (t->tuneTo(centreHz, minRate, &why)) {
                char b[200]; std::snprintf(b, sizeof b, "„%s“ steht jetzt auf %s (%s).", t->tunableName().c_str(), mhz(centreHz).c_str(), what);
                tuneMsg_ = b; tuneOk_ = true;
            } else { tuneMsg_ = why; tuneOk_ = false; }
        }
        ImGui::SameLine(); ui::help("Stellt das SDR-Modul davor auf die passende Frequenz und Abtastrate – mit etwas Abstand, damit das Signal nicht auf der Störspitze in der Bandmitte liegt.");
        if (!tuneMsg_.empty()) { ImGui::PushStyleColor(ImGuiCol_Text, tuneOk_ ? col::dim : col::warn); ImGui::TextWrapped("%s", tuneMsg_.c_str()); ImGui::PopStyleColor(); }
    }
    std::string tuneMsg_;
    bool tuneOk_ = false;

protected:
    std::mutex decMu_;          // the decoder object
    mutable std::mutex mu_;     // the snapshot the window shows
    std::atomic<bool> follow_{false};
    bool big_ = false;
    std::string saved_;

private:
    void loop() {
        std::vector<cf32> chunk;
        double lastPoll = 0, t = 0;
        for (;;) {
            bool newBand = false;
            double rate = 0, centre = 0;
            {
                std::unique_lock<std::mutex> lk(rmu_);
                cv_.wait_for(lk, std::chrono::milliseconds(100), [&] { return quit_ || fill_ > 0; });
                if (quit_) return;
                busy_ = true;
                newBand = bandChanged_; bandChanged_ = false;
                rate = rate_; centre = centre_;
                const size_t n = std::min(fill_, (size_t)std::max(4096.0, rate_ * 0.05)), cap = ring_.size();
                chunk.resize(n);
                for (size_t i = 0; i < n; i++) { chunk[i] = ring_[tail_]; tail_ = tail_ + 1 == cap ? 0 : tail_ + 1; }
                fill_ -= n;
            }
            {
                std::lock_guard<std::mutex> lk(decMu_);
                if (newBand && rate > 0) band(rate, centre);
                if (!chunk.empty()) feedDecoder(chunk.data(), chunk.size());
                if (rate > 0) t += (double)chunk.size() / rate;
                if (t - lastPoll >= 0.25 || chunk.empty()) { lastPoll = t; poll(); }
            }
            std::lock_guard<std::mutex> lk(rmu_);
            busy_ = false;
        }
    }
    std::thread th_;
    mutable std::mutex rmu_;
    std::condition_variable cv_;
    std::vector<cf32> ring_;
    size_t head_ = 0, tail_ = 0, fill_ = 0;
    bool quit_ = false, busy_ = false, bandChanged_ = false;
    double rate_ = 0, centre_ = 0;
    uint64_t dropped_ = 0;
    uint32_t lastMark_ = 0;
};

// a channel decoder (APRS, POCSAG, ISM, AIS): a frequency in the band, set by hand or by a click in the explorer
class ChannelDecoder : public IqDecoderBase {
public:
    explicit ChannelDecoder(double hz) : freq_(hz) {}
    void band(double rate, double centre) override { rate_ = rate; centre_ = centre; configure(rate); retune(); }
    void retune() {
        const double off = centre_ != 0 ? freq_.load() - centre_ : 0.0;
        inBand_.store(centre_ == 0 || std::fabs(off) < 0.5 * rate_ - guard());
        setOffset(off, centre_);
    }
    virtual void configure(double rate) = 0;
    virtual void setOffset(double off, double centre) = 0;
    virtual double guard() const { return 15000; }
    void feedDecoder(const cf32* x, size_t n) override {
        if (retune_.exchange(false)) retune();
        feedChannel(x, n);
    }
    virtual void feedChannel(const cf32* x, size_t n) = 0;
    void onMark(double hz) override { freq_.store(hz); retune_.store(true); }
    void setFreq(double hz) { freq_.store(hz); retune_.store(true); }
    bool hasProblem() const override { return !inBand_.load(); }
    void drawWindows() override {
        IqDecoderBase::drawWindows();
        RxMark m;
        m.id = id; m.hz = freq_.load(); m.lo = -markHalf(); m.hi = markHalf();
        m.label = title.empty() ? fileTag() : title;
        publishRxMark(m);
    }
    virtual double markHalf() const { return 12500; }
    virtual double sdrCentre() const { return freq_.load() + 50e3; }   // the SDR a little beside the channel (the spike in the middle)
    virtual double sdrMinRate() const { return 1.024e6; }
    ~ChannelDecoder() override { dropRxMark(id); }
    // the frequency row of the settings
    bool freqRow(const char* const* presetNames, const double* presets, int nPresets) {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        bool ch = false;
        ui::label("Frequenz");
        double m = freq_.load() / 1e6;
        ImGui::SetNextItemWidth(160 * dpi);
        if (ImGui::InputDouble("##f", &m, 0, 0, "%.4f MHz", ImGuiInputTextFlags_EnterReturnsTrue) || ImGui::IsItemDeactivatedAfterEdit()) { setFreq(m * 1e6); ch = true; }
        if (nPresets > 0) ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * dpi);
        for (int i = 0; i < nPresets; i++) {
            if (i) ImGui::SameLine();
            if (ImGui::SmallButton(presetNames[i])) { setFreq(presets[i]); ch = true; }
        }
        tuneSdrRow(sdrCentre(), sdrMinRate(), "Kanal im Band");
        ui::label("folgt Klicks");
        bool f = follow_.load();
        if (ui::toggle("##follow", &f)) { follow_.store(f); ch = true; }
        ImGui::SameLine(); ui::help("Ein Klick in einen Spektrum-Explorer vor diesem Modul stellt die Frequenz ein.");
        double r, c;
        bandNow(r, c);
        if (r > 0 && !inBand_.load()) {
            ImGui::PushStyleColor(ImGuiCol_Text, col::warn);
            ImGui::TextWrapped("Die Frequenz liegt nicht im IQ-Band (%s ± %.2f MHz). Den Stick näher an %s stellen.", mhz(c).c_str(), r / 2e6, mhz(freq_.load()).c_str());
            ImGui::PopStyleColor();
        }
        return ch;
    }
    std::vector<Field> chanFields() {
        auto v = baseFields();
        v.push_back({"frequenz_hz", [this] { char t[32]; std::snprintf(t, sizeof t, "%.0f", freq_.load()); return std::string(t); },
                     [this](const std::string& s) { try { setFreq(std::stod(s)); } catch (...) {} }});
        v.push_back(fieldAtomicBool("folgt_klicks", follow_));
        return v;
    }
protected:
    std::atomic<double> freq_;
    std::atomic<bool> retune_{false}, inBand_{true};
    double rate_ = 0, centre_ = 0;
};

// ================================================================ ADS-B

const char* categoryDe(const std::string& c) {
    static const std::map<std::string, const char*> m = {
        {"A1", "leicht (unter 7 t)"}, {"A2", "klein (7–34 t)"}, {"A3", "groß (34–136 t)"}, {"A4", "starke Wirbelschleppe (B757)"}, {"A5", "schwer (über 136 t)"},
        {"A6", "Hochleistung (über 5 g, 400 kn)"}, {"A7", "Hubschrauber"}, {"B1", "Segelflugzeug"}, {"B2", "Ballon / Luftschiff"}, {"B3", "Fallschirmspringer"},
        {"B4", "Ultraleicht / Gleitschirm"}, {"B6", "Drohne"}, {"B7", "Raumfahrzeug"}, {"C1", "Fahrzeug Notdienst"}, {"C2", "Fahrzeug Bodendienst"},
        {"C3", "Hindernis"}, {"C4", "Hindernisgruppe"}, {"C5", "Leitungshindernis"}};
    auto it = m.find(c);
    return it != m.end() ? it->second : "";
}
std::string countryDe(const char* iso, const char* name) {
    static const std::map<std::string, const char*> m = {
        {"DE", "Deutschland"}, {"AT", "Österreich"}, {"CH", "Schweiz"}, {"FR", "Frankreich"}, {"NL", "Niederlande"}, {"BE", "Belgien"}, {"LU", "Luxemburg"},
        {"GB", "Großbritannien"}, {"IE", "Irland"}, {"IT", "Italien"}, {"ES", "Spanien"}, {"PT", "Portugal"}, {"DK", "Dänemark"}, {"NO", "Norwegen"},
        {"SE", "Schweden"}, {"FI", "Finnland"}, {"PL", "Polen"}, {"CZ", "Tschechien"}, {"SK", "Slowakei"}, {"HU", "Ungarn"}, {"SI", "Slowenien"},
        {"HR", "Kroatien"}, {"GR", "Griechenland"}, {"TR", "Türkei"}, {"RO", "Rumänien"}, {"BG", "Bulgarien"}, {"RU", "Russland"}, {"UA", "Ukraine"},
        {"US", "USA"}, {"CA", "Kanada"}, {"CN", "China"}, {"JP", "Japan"}, {"AE", "Vereinigte Arabische Emirate"}, {"QA", "Katar"}, {"IL", "Israel"},
        {"IS", "Island"}, {"EE", "Estland"}, {"LV", "Lettland"}, {"LT", "Litauen"}, {"MT", "Malta"}, {"CY", "Zypern"}, {"IN", "Indien"}, {"AU", "Australien"}};
    auto it = m.find(iso ? iso : "");
    return it != m.end() ? it->second : (name ? name : "");
}
const char* emergencyDe(int e) {
    static const char* const n[8] = {"", "allgemeiner Notfall", "medizinischer Notfall", "Treibstoff knapp", "kein Funkkontakt", "Entführung", "abgestürzt", "Notfall"};
    return e > 0 && e < 8 ? n[e] : "";
}
const char* squawkDe(int s) { return s == 7500 ? "7500 Entführung" : s == 7600 ? "7600 Funkausfall" : s == 7700 ? "7700 Notfall" : nullptr; }
std::string raDe(std::string t) {
    const std::pair<const char*, const char*> r[] = {{"multiple threats", "mehrere Gegner"}, {"sense reversal", "Richtungsumkehr"}, {"increase rate", "Rate erhöhen"},
                                                     {"no climb", "nicht steigen"}, {"no descend", "nicht sinken"}, {"no left", "nicht links"}, {"no right", "nicht rechts"},
                                                     {"corrective", "korrigierend"}, {"preventive", "vorbeugend"}, {"positive", "positiv"}, {"crossing", "kreuzend"},
                                                     {"terminated", "beendet"}, {"advisory", "Ausweichempfehlung"}, {"climb", "steigen"}, {"descend", "sinken"}};
    for (auto [a, b] : r) for (size_t p; (p = t.find(a)) != std::string::npos;) t.replace(p, std::strlen(a), b);
    return t;
}
// altitude colours: ground grey, then green (low) .. yellow .. orange .. magenta .. violet (40000 ft and above)
ImU32 altColour(bool hasAlt, int ft, bool ground, int alpha = 255) {
    if (ground) return col::rgb(150, 154, 160, alpha);
    if (!hasAlt) return col::rgb(220, 222, 226, alpha);
    static const float stops[][4] = {{0, 70, 200, 90}, {5000, 160, 220, 60}, {12000, 240, 200, 50}, {22000, 245, 130, 50}, {32000, 235, 70, 140}, {42000, 170, 110, 245}};
    const float f = (float)std::clamp(ft, 0, 42000);
    int i = 0;
    while (i < 4 && f > stops[i + 1][0]) i++;
    const float t = (f - stops[i][0]) / (stops[i + 1][0] - stops[i][0]);
    auto mix = [&](int c) { return (int)std::lround(stops[i][c] + t * (stops[i + 1][c] - stops[i][c])); };
    return col::rgb(mix(1), mix(2), mix(3), alpha);
}
const char* kBandColNames[] = {"unter 3000 m", "3000–6000 m", "6000–9000 m", "9000–12000 m", "über 12000 m"};
ImU32 bandColour(int b) { const int ft[] = {3000, 15000, 25000, 35000, 42000}; return altColour(true, ft[std::clamp(b, 0, 4)], false); }

class AdsbModule : public IqDecoderBase {
public:
    AdsbModule() { rx_.setCorrection(2); }
    ~AdsbModule() override { stopWorker(); }
    const char* typeId() const override { return "adsb"; }
    const char* fileTag() const override { return "ADS-B"; }
    void band(double rate, double centre) override {
        rx_.configure(rate);
        tuned_.store(centre == 0 || std::fabs(centre - 1090e6) < 200e3);
        fast_.store(rx_.ready());
    }
    void feedDecoder(const cf32* x, size_t n) override {
        if (refReq_.exchange(false)) { std::lock_guard<std::mutex> lk(mu_); if (refOn_) rx_.setReference(lat_, lon_); else rx_.clearReference(); }
        if (clearReq_.exchange(false)) rx_.clearAircraft();
        rx_.feed(x, n);
    }
    void poll() override { dect2::AdsbTelemetry t; if (rx_.telemetry(t, seq_)) { seq_ = t.seq; t.frames.clear(); std::lock_guard<std::mutex> lk(mu_); tel_ = std::move(t); } }
    bool hasProblem() const override { return !tuned_.load() || !fast_.load(); }

    // ---------------------------------------------------------------- the window
    void view(float h) override {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        std::lock_guard<std::mutex> lk(mu_);
        char s[220];
        std::snprintf(s, sizeof s, "%s  ·  %u Flugzeuge, %u mit Position  ·  %.1f Nachrichten/s  ·  %llu gut, %llu repariert%s",
                      tel_.state == 2 ? "empfängt" : tel_.state == 1 ? "Pulse, aber keine gute Nachricht" : "sucht", tel_.aircraftCount, tel_.withPosition, tel_.msgsPerSec,
                      (unsigned long long)tel_.blocksOk, (unsigned long long)tel_.corrected, tel_.maxRangeNm > 0 ? ("  ·  weitestes " + std::to_string((int)std::lround(tel_.maxRangeNm * 1.852)) + " km").c_str() : "");
        statusLine(tel_.state == 2, s);
        if (!tuned_.load()) warnLine("Der Stick muss auf 1090 MHz stehen.");
        if (!fast_.load()) warnLine("ADS-B braucht mindestens 2 MS/s Abtastrate (am Stick 2,4 MS/s einstellen).");
        const dect2::AdsbAircraft* sel = selected();
        const float avail = ImGui::GetContentRegionAvail().x;
        const bool side = avail > 760 * dpi;                 // big window: the details beside, else under
        const float detW = side ? 330 * dpi : 0;
        const float tabsH = std::max(120.f, h - ImGui::GetTextLineHeightWithSpacing() * 1.2f);
        ImGui::BeginGroup();
        ImGui::BeginChild("##adsbmain", ImVec2(side ? avail - detW - 8 * dpi : -1, side || !sel ? tabsH : tabsH * 0.62f), ImGuiChildFlags_None, ImGuiWindowFlags_NoScrollbar);
        const float ih = ImGui::GetContentRegionAvail().y - ImGui::GetFrameHeightWithSpacing() - 4 * dpi;
        if (ImGui::BeginTabBar("##adsbtabs")) {
            if (ImGui::BeginTabItem("Tabelle", nullptr, tabReq_ == 0 ? ImGuiTabItemFlags_SetSelected : 0)) { table(ih); ImGui::EndTabItem(); }
            if (ImGui::BeginTabItem("Karte", nullptr, tabReq_ == 1 ? ImGuiTabItemFlags_SetSelected : 0)) { mapTab(ih); ImGui::EndTabItem(); }
            if (ImGui::BeginTabItem("Wetter", nullptr, tabReq_ == 2 ? ImGuiTabItemFlags_SetSelected : 0)) { weatherTab(ih); ImGui::EndTabItem(); }
            if (ImGui::BeginTabItem("Reichweite", nullptr, tabReq_ == 3 ? ImGuiTabItemFlags_SetSelected : 0)) { rangeTab(ih); ImGui::EndTabItem(); }
            int warnN = 0;
            for (const auto& a : tel_.aircraft) if (a.emergency || (a.hasSquawk && squawkDe(a.squawk)) || a.hasRa || (a.trust >= 0 && a.trust < 80)) warnN++;
            char tn[48]; std::snprintf(tn, sizeof tn, warnN ? "Warnungen (%d)###warn" : "Warnungen###warn", warnN);
            if (warnN) ImGui::PushStyleColor(ImGuiCol_Text, col::warn);
            const bool open = ImGui::BeginTabItem(tn, nullptr, tabReq_ == 4 ? ImGuiTabItemFlags_SetSelected : 0);
            if (warnN) ImGui::PopStyleColor();
            if (open) { warnTab(ih); ImGui::EndTabItem(); }
            ImGui::EndTabBar();
            if (ImGui::GetFrameCount() > tabReqFrame_ + 2) tabReq_ = -1;   // the side panel and the big window both take it
        }
        ImGui::EndChild();
        ImGui::EndGroup();
        if (sel) {
            if (side) ImGui::SameLine();
            ImGui::BeginChild("##adsbdet", ImVec2(side ? detW : -1, side ? tabsH : tabsH * 0.38f), ImGuiChildFlags_Borders);
            details(*sel);
            ImGui::EndChild();
        }
    }
    static void warnLine(const char* t) { ImGui::PushStyleColor(ImGuiCol_Text, col::warn); ImGui::TextWrapped("%s", t); ImGui::PopStyleColor(); }
    const dect2::AdsbAircraft* selected() const {
        if (!selIcao_) return nullptr;
        for (const auto& a : tel_.aircraft) if (a.icao == selIcao_) return &a;
        return nullptr;
    }
    static std::string callOf(const dect2::AdsbAircraft& a) { char b[16]; std::snprintf(b, sizeof b, "%06X", a.icao & 0xFFFFFF); return a.callsign.empty() ? b : a.callsign; }

    void table(float h) {
        if (!beginTable("##ac", 11, h)) return;
        for (const char* c : {"Adresse", "Rufzeichen", "Squawk", "Höhe", "Geschw.", "Kurs", "Steigen", "Position", "Entfernung", "Nachr.", "zuletzt"}) ImGui::TableSetupColumn(c);
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableHeadersRow();
        for (const auto& a : tel_.aircraft) {
            ImGui::TableNextRow();
            ImGui::TableNextColumn();
            char b[64];
            std::snprintf(b, sizeof b, "%06X##r%06X", a.icao & 0xFFFFFF, a.icao);
            const bool warn = a.emergency || (a.hasSquawk && squawkDe(a.squawk));
            if (warn) ImGui::PushStyleColor(ImGuiCol_Text, col::warn);
            if (ImGui::Selectable(b, a.icao == selIcao_, ImGuiSelectableFlags_SpanAllColumns)) selIcao_ = a.icao == selIcao_ ? 0 : a.icao;
            if (warn) ImGui::PopStyleColor();
            auto cell = [](const char* t, ImU32 c = 0) { ImGui::TableNextColumn(); if (c) ImGui::PushStyleColor(ImGuiCol_Text, c); ImGui::TextUnformatted(t); if (c) ImGui::PopStyleColor(); };
            cell(a.callsign.empty() ? "–" : a.callsign.c_str());
            if (a.hasSquawk) std::snprintf(b, sizeof b, "%04d", a.squawk); else std::snprintf(b, sizeof b, "–");
            cell(b, a.hasSquawk && squawkDe(a.squawk) ? col::warn : 0);
            if (a.ground) std::snprintf(b, sizeof b, "am Boden"); else if (a.hasAlt) std::snprintf(b, sizeof b, "%d ft (%d m)", a.altFt, (int)std::lround(a.altFt * 0.3048)); else std::snprintf(b, sizeof b, "–");
            cell(b, altColour(a.hasAlt, a.altFt, a.ground));
            if (a.hasSpeed) std::snprintf(b, sizeof b, "%.0f kn (%.0f km/h)", a.speedKt, a.speedKt * 1.852); else std::snprintf(b, sizeof b, "–");
            cell(b);
            if (a.hasHeading) std::snprintf(b, sizeof b, "%.0f°", a.headingDeg); else std::snprintf(b, sizeof b, "–");
            cell(b);
            if (a.hasVrate) std::snprintf(b, sizeof b, "%+d ft/min", a.vrateFpm); else std::snprintf(b, sizeof b, "–");
            cell(b);
            if (a.hasPos) std::snprintf(b, sizeof b, "%.4f, %.4f", a.lat, a.lon); else std::snprintf(b, sizeof b, "–");
            cell(b);
            if (a.hasRange) std::snprintf(b, sizeof b, "%.0f km, %.0f°", a.distNm * 1.852, a.bearingDeg); else std::snprintf(b, sizeof b, "–");
            cell(b);
            std::snprintf(b, sizeof b, "%u", a.messages); cell(b);
            cell(("vor " + ago(a.ageSec)).c_str(), col::dim);
        }
        ImGui::EndTable();
    }

    // ---------------------------------------------------------------- map
    void mapTab(float h) {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        if (!mapCentred_) {   // the first look: the own position, else the first aircraft with one
            if (tel_.refValid) { view_.lat = tel_.refLat; view_.lon = tel_.refLon; mapCentred_ = true; }
            else for (const auto& a : tel_.aircraft) if (a.hasPos) { view_.lat = a.lat; view_.lon = a.lon; mapCentred_ = true; break; }
        }
        ImGui::Checkbox("Spuren", &trails_); ImGui::SameLine();
        ImGui::Checkbox("Namen", &labels_); ImGui::SameLine();
        ImGui::Checkbox("Reichweite", &coverage_); ImGui::SameLine();
        if (ImGui::SmallButton("Mitte")) { mapCentred_ = false; }
        ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
        ImGui::TextUnformatted("Ziehen: verschieben · Rad: zoomen · Klick: Flugzeug wählen");
        ImGui::PopStyleColor();
        const map::Result r = map::begin("##adsbmap", view_, ImVec2(ImGui::GetContentRegionAvail().x, std::max(120.f, h - ImGui::GetFrameHeightWithSpacing())));
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const map::Proj& P = r.proj;
        // own position, range rings, coverage
        if (tel_.refValid) {
            const ImVec2 c = P(tel_.refLat, tel_.refLon);
            const float pk = P.pxPerKm(tel_.refLat);
            for (int km : {50, 100, 200, 300, 400}) {
                const float rr = km * pk;
                if (rr < 25 || rr > 4 * std::max(P.size.x, P.size.y)) continue;
                dl->AddCircle(c, rr, col::rgb(200, 210, 225, 90), 96, 1.f);
                char t[16]; std::snprintf(t, sizeof t, "%d km", km);
                dl->AddText(ImVec2(c.x + 3, c.y - rr - ImGui::GetTextLineHeight()), col::rgb(220, 228, 240, 170), t);
            }
            if (coverage_ && tel_.stats.positions > 0) {
                std::vector<ImVec2> pts;
                for (int i = 0; i < dect2::kAdsbSectors; i++) {
                    const double brg = (i + 0.5) * 10.0 * 3.14159265358979 / 180.0, rr = tel_.stats.sectorMaxNm[i] * 1.852 * pk;
                    pts.push_back(ImVec2(c.x + (float)(std::sin(brg) * rr), c.y - (float)(std::cos(brg) * rr)));
                }
                for (size_t i = 0; i < pts.size(); i++) dl->AddTriangleFilled(c, pts[i], pts[(i + 1) % pts.size()], col::rgb(46, 190, 160, 26));   // a fan: the shape is not convex
                pts.push_back(pts.front());
                dl->AddPolyline(pts.data(), (int)pts.size(), col::rgb(46, 190, 160, 150), 0, 1.5f);
            }
            dl->AddCircleFilled(c, 4.5f * dpi, col::rgb(46, 190, 160));
            dl->AddCircle(c, 7.f * dpi, col::rgb(46, 190, 160), 0, 1.5f);
        }
        // trails, then aircraft
        if (trails_)
            for (const auto& a : tel_.aircraft) {
                for (size_t i = 1; i < a.track.size(); i++) {
                    const auto& p = a.track[i - 1];
                    const auto& q = a.track[i];
                    dl->AddLine(P(p.lat, p.lon), P(q.lat, q.lon), altColour(q.hasAlt, q.altFt(), q.ground, a.icao == selIcao_ ? 255 : 170), (a.icao == selIcao_ ? 2.5f : 1.6f) * dpi);
                }
            }
        uint32_t near = 0;
        float nearD = 14 * dpi;
        for (const auto& a : tel_.aircraft) {
            if (!a.hasPos) continue;
            const ImVec2 c = P(a.lat, a.lon);
            if (!P.inside(c, 30)) continue;
            const bool isSel = a.icao == selIcao_;
            const float k = (isSel ? 1.35f : 1.f) * dpi;
            const double hd = (a.hasHeading ? a.headingDeg : 0) * 3.14159265358979 / 180.0;
            const float sn = (float)std::sin(hd), cs = (float)std::cos(hd);
            auto rot = [&](float x, float y) { return ImVec2(c.x + x * cs - y * sn, c.y + x * sn + y * cs); };   // y pointing forward is -y on the screen
            const ImVec2 tip = rot(0, -11 * k), l = rot(-7 * k, 7 * k), m = rot(0, 3.5f * k), rr = rot(7 * k, 7 * k);
            const bool stale = a.posAgeSec > 30;
            const ImU32 fill = altColour(a.hasAlt, a.altFt, a.ground, stale ? 120 : 255);
            const bool warn = a.emergency || (a.hasSquawk && squawkDe(a.squawk)) || a.hasRa;
            if (warn) dl->AddCircle(c, 15 * k, col::warn, 0, 2.f);
            if (a.hasHeading) { dl->AddTriangleFilled(tip, l, m, fill); dl->AddTriangleFilled(tip, m, rr, fill); dl->AddQuad(tip, l, m, rr, col::rgb(15, 18, 22, 200), 1.f); }
            else { dl->AddCircleFilled(c, 5 * k, fill); dl->AddCircle(c, 5 * k, col::rgb(15, 18, 22, 200)); }
            if (isSel) dl->AddCircle(c, 17 * k, col::rgb(255, 255, 255, 220), 0, 1.5f);
            if (labels_ && (view_.zoom >= 6 || isSel)) {
                char t[48];
                if (a.ground) std::snprintf(t, sizeof t, "%s  Boden", callOf(a).c_str());
                else if (a.hasAlt) std::snprintf(t, sizeof t, "%s  FL%03d", callOf(a).c_str(), (int)std::lround(a.altFt / 100.0));
                else std::snprintf(t, sizeof t, "%s", callOf(a).c_str());
                const ImVec2 tp(c.x + 12 * k, c.y - 8 * k), ts = ImGui::CalcTextSize(t);
                dl->AddRectFilled(ImVec2(tp.x - 2, tp.y - 1), ImVec2(tp.x + ts.x + 2, tp.y + ts.y), col::rgb(18, 21, 26, 190), 3);
                dl->AddText(tp, isSel ? col::rgb(255, 255, 255) : col::rgb(225, 230, 236), t);
            }
            if (r.clicked) { const float d = std::hypot(r.clickPos.x - c.x, r.clickPos.y - c.y); if (d < nearD) { nearD = d; near = a.icao; } }
            if (r.hovered && std::hypot(ImGui::GetIO().MousePos.x - c.x, ImGui::GetIO().MousePos.y - c.y) < 12 * dpi) {
                ImGui::SetTooltip("%s%s%s\n%s", callOf(a).c_str(), a.hasAlt ? ("  " + std::to_string(a.altFt) + " ft").c_str() : "",
                                  a.hasSpeed ? ("  " + std::to_string((int)a.speedKt) + " kn").c_str() : "", countryDe(dect2::adsbCountry(a.icao & 0xFFFFFF).iso, dect2::adsbCountry(a.icao & 0xFFFFFF).name).c_str());
            }
        }
        if (r.clicked) selIcao_ = near;
        map::end(r);
    }

    // ---------------------------------------------------------------- weather
    void weatherTab(float h) {
        std::vector<const dect2::AdsbAircraft*> w;
        for (const auto& a : tel_.aircraft) if (a.hasWindDer || a.hasWindRep || a.hasSat || a.hasPressure || a.hasHumidity || a.turbulence >= 0 || a.icing >= 0) w.push_back(&a);
        std::sort(w.begin(), w.end(), [](auto* a, auto* b) { return (a->hasAlt ? a->altFt : -1) > (b->hasAlt ? b->altFt : -1); });
        if (w.empty()) {
            hint("Noch kein Flugzeug mit Wetterdaten. Viele Verkehrsflugzeuge beantworten Abfragen der Flugsicherung mit Kurs, Fahrt und Mach (Mode-S EHS); "
                 "daraus werden Wind und Außentemperatur berechnet. Wenige melden Wetter direkt (Wind, Temperatur, Druck, Turbulenz).");
            return;
        }
        const char* lv[4] = {"keine", "leicht", "mäßig", "stark"};
        if (!beginTable("##wx", 8, h)) return;
        for (const char* c : {"Flugzeug", "Höhe", "Wind", "", "Temperatur", "Druck", "Feuchte", "Turbulenz / Vereisung"}) ImGui::TableSetupColumn(c);
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableHeadersRow();
        for (const auto* a : w) {
            ImGui::TableNextRow();
            char b[96];
            ImGui::TableNextColumn();
            std::snprintf(b, sizeof b, "%s##wx%06X", callOf(*a).c_str(), a->icao);
            if (ImGui::Selectable(b, a->icao == selIcao_, ImGuiSelectableFlags_SpanAllColumns)) selIcao_ = a->icao;
            ImGui::TableNextColumn();
            if (a->hasAlt) ImGui::TextColored(col::v(altColour(true, a->altFt, false)), "%d m (FL%03d)", (int)std::lround(a->altFt * 0.3048), (int)std::lround(a->altFt / 100.0)); else ImGui::TextUnformatted("–");
            ImGui::TableNextColumn();
            const bool rep = a->hasWindRep;
            if (rep || a->hasWindDer) {
                const float dir = rep ? a->windRepDir : a->windDerDir, kt = rep ? a->windRepKt : a->windDerKt;
                std::snprintf(b, sizeof b, "aus %03.0f°, %.0f km/h", dir, kt * 1.852); ImGui::TextUnformatted(b);
                ImGui::TableNextColumn(); ImGui::PushStyleColor(ImGuiCol_Text, col::faint); ImGui::TextUnformatted(rep ? "gemeldet" : "berechnet"); ImGui::PopStyleColor();
            } else { ImGui::TextUnformatted("–"); ImGui::TableNextColumn(); }
            ImGui::TableNextColumn();
            if (a->hasSat) { std::snprintf(b, sizeof b, "%.0f °C%s", a->satC, a->satDerived ? " (ber.)" : ""); ImGui::TextUnformatted(b); } else ImGui::TextUnformatted("–");
            ImGui::TableNextColumn();
            if (a->hasPressure) ImGui::Text("%d hPa", a->pressureHpa); else ImGui::TextUnformatted("–");
            ImGui::TableNextColumn();
            if (a->hasHumidity) ImGui::Text("%.0f %%", a->humidityPct); else ImGui::TextUnformatted("–");
            ImGui::TableNextColumn();
            std::string t;
            if (a->turbulence >= 0) t += std::string("Turbulenz ") + lv[std::clamp(a->turbulence, 0, 3)];
            if (a->icing >= 0) t += (t.empty() ? "" : ", ") + std::string("Vereisung ") + lv[std::clamp(a->icing, 0, 3)];
            if (a->windShear > 0) t += (t.empty() ? "" : ", ") + std::string("Windscherung");
            ImGui::TextUnformatted(t.empty() ? "–" : t.c_str());
        }
        ImGui::EndTable();
    }

    // ---------------------------------------------------------------- range
    void rangeTab(float h) {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        const auto& st = tel_.stats;
        if (!tel_.refValid) { hint("Für die Reichweite den eigenen Standort eintragen (Einstellungen unten): dann zählt jede bestätigte Position nach Richtung und Höhe."); }
        char b[160];
        std::snprintf(b, sizeof b, "weitestes Flugzeug %.0f km  ·  %llu Positionen gezählt%s", st.maxRangeNm * 1.852, (unsigned long long)st.positions,
                      st.hasMaxAlt ? ("  ·  höchstes " + std::to_string((int)std::lround(st.maxAltFt * 0.3048)) + " m").c_str() : "");
        ImGui::TextUnformatted(b);
        const float avail = ImGui::GetContentRegionAvail().x;
        const float plot = std::min(h - ImGui::GetTextLineHeightWithSpacing(), avail * 0.55f);
        // the polar plot: the farthest position in each 10° sector, all heights and per height band
        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        ImGui::Dummy(ImVec2(plot, plot));
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImVec2 c(p0.x + plot * 0.5f, p0.y + plot * 0.5f);
        const float R = plot * 0.5f - 18 * dpi;
        float maxKm = 50;
        for (int i = 0; i < dect2::kAdsbSectors; i++) maxKm = std::max(maxKm, st.sectorMaxNm[i] * 1.852f);
        const float step = maxKm > 300 ? 100.f : maxKm > 120 ? 50.f : 25.f;
        const float outer = std::ceil(maxKm / step) * step;
        dl->AddCircleFilled(c, R, col::rgb(19, 22, 27));
        for (float km = step; km <= outer + 1; km += step) {
            dl->AddCircle(c, R * km / outer, col::rgb(60, 68, 78), 96, 1.f);
            std::snprintf(b, sizeof b, "%.0f km", km);
            dl->AddText(ImVec2(c.x + 4, c.y + R * km / outer - ImGui::GetTextLineHeight()), col::faint, b);   // on the south axis, inside the ring
        }
        for (int d = 0; d < 360; d += 30) {
            const float a = d * 3.14159265f / 180.f;
            dl->AddLine(c, ImVec2(c.x + std::sin(a) * R, c.y - std::cos(a) * R), col::rgb(48, 54, 62));
        }
        const char* nesw[4] = {"N", "O", "S", "W"};
        for (int i = 0; i < 4; i++) { const float a = i * 1.5707963f; const ImVec2 ts = ImGui::CalcTextSize(nesw[i]); dl->AddText(ImVec2(c.x + std::sin(a) * (R + 9 * dpi) - ts.x / 2, c.y - std::cos(a) * (R + 9 * dpi) - ts.y / 2), col::dim, nesw[i]); }
        auto shape = [&](const float* v, ImU32 cl, float th) {
            std::vector<ImVec2> pts;
            for (int i = 0; i < dect2::kAdsbSectors; i++) {
                const float a = (i + 0.5f) * 10.f * 3.14159265f / 180.f, rr = R * std::min(1.f, v[i] * 1.852f / outer);
                pts.push_back(ImVec2(c.x + std::sin(a) * rr, c.y - std::cos(a) * rr));
            }
            pts.push_back(pts.front());
            dl->AddPolyline(pts.data(), (int)pts.size(), cl, 0, th);
        };
        for (int bnd = 0; bnd < dect2::kAdsbAltBands; bnd++) shape(st.sectorBandMaxNm[bnd], bandColour(bnd), 1.3f * dpi);
        shape(st.sectorMaxNm, col::rgb(255, 255, 255), 2.2f * dpi);
        if (tel_.refValid) dl->AddCircleFilled(c, 3 * dpi, col::accent);
        // legend and the time series beside
        ImGui::SameLine();
        ImGui::BeginGroup();
        ImGui::TextColored(col::v(col::rgb(255, 255, 255)), "— alle Höhen");
        for (int bnd = 0; bnd < dect2::kAdsbAltBands; bnd++) ImGui::TextColored(col::v(bandColour(bnd)), "— %s", kBandColNames[bnd]);
        ImGui::Spacing();
        const float gw = std::max(120.f, avail - plot - 16 * dpi);
        if (st.rateSeries.size() >= 2) {
            ImGui::TextUnformatted("Nachrichten je Sekunde (alle 10 s)");
            ImGui::PlotLines("##rate", st.rateSeries.data(), (int)st.rateSeries.size(), 0, nullptr, 0.f, FLT_MAX, ImVec2(gw, 60 * dpi));
        }
        if (st.countSeries.size() >= 2) {
            std::vector<float> cs(st.countSeries.begin(), st.countSeries.end());
            ImGui::TextUnformatted("Flugzeuge in der Liste");
            ImGui::PlotLines("##cnt", cs.data(), (int)cs.size(), 0, nullptr, 0.f, FLT_MAX, ImVec2(gw, 60 * dpi));
        }
        if (st.positions > 0) {
            int last = 0;
            for (int i = 0; i < dect2::kAdsbRangeBins; i++) if (st.rangeHist[i]) last = i;
            std::vector<float> hv;
            for (int i = 0; i <= last; i++) hv.push_back((float)st.rangeHist[i]);
            ImGui::TextUnformatted("Positionen nach Entfernung (Stufen à 18,5 km)");
            ImGui::PlotHistogram("##hist", hv.data(), (int)hv.size(), 0, nullptr, 0.f, FLT_MAX, ImVec2(gw, 60 * dpi));
        }
        if (ImGui::SmallButton("Reichweite als CSV speichern")) { std::lock_guard<std::mutex> lb(baseMu_); saved_ = saveDecoderText(dect2::adsbCoverageCsv(st), "ADS-B_Reichweite", "csv"); }
        ImGui::EndGroup();
    }

    // ---------------------------------------------------------------- warnings
    void warnTab(float h) {
        ImGui::BeginChild("##warn", ImVec2(-1, h));
        bool any = false;
        ImGui::PushFont(fonts().bold, 0.f); ImGui::TextUnformatted("Notfälle"); ImGui::PopFont();
        for (const auto& a : tel_.aircraft) {
            const char* sq = a.hasSquawk ? squawkDe(a.squawk) : nullptr;
            if (!a.emergency && !sq) continue;
            any = true;
            char b[64]; std::snprintf(b, sizeof b, "%s##em%06X", callOf(a).c_str(), a.icao);
            ImGui::PushStyleColor(ImGuiCol_Text, col::warn);
            if (ImGui::Selectable(b, a.icao == selIcao_)) selIcao_ = a.icao;
            ImGui::PopStyleColor();
            ImGui::SameLine(160 * ImGui::GetStyle().FontScaleDpi);
            ImGui::Text("%s%s%s  ·  vor %s", sq ? "Squawk " : "", sq ? sq : "", a.emergency ? (std::string(sq ? ", " : "") + emergencyDe(a.emergency)).c_str() : "", ago(a.ageSec).c_str());
        }
        if (!any) hint("keine – Squawk 7500 / 7600 / 7700 und Notfallmeldungen erscheinen hier.");
        ImGui::Spacing();
        ImGui::PushFont(fonts().bold, 0.f); ImGui::TextUnformatted("TCAS-Ausweichmanöver"); ImGui::PopFont();
        if (tel_.raEvents.empty()) hint("keine – wenn zwei Flugzeuge sich zu nahe kommen, geben ihre Kollisionswarnsysteme Ausweichbefehle; die stehen dann hier.");
        for (auto it = tel_.raEvents.rbegin(); it != tel_.raEvents.rend(); ++it) {
            const auto& e = *it;
            char who[64], other[64];
            std::snprintf(who, sizeof who, "%s", e.callsign.empty() ? ([&] { static char t[8]; std::snprintf(t, 8, "%06X", e.icao & 0xFFFFFF); return t; })() : e.callsign.c_str());
            if (!e.threatCallsign.empty()) std::snprintf(other, sizeof other, "%s", e.threatCallsign.c_str());
            else if (e.threat) std::snprintf(other, sizeof other, "%06X", e.threat & 0xFFFFFF);
            else std::snprintf(other, sizeof other, "unbekannt");
            ImGui::TextColored(col::v(col::warn), "%s wegen %s: %s", who, other, raDe(dect2::adsb::raText(e.ara, e.rac, e.terminated)).c_str());
            ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
            ImGui::Text("   vor %s%s%s%s", ago(std::max(0.0, tel_.timeSec - e.lastSec)).c_str(), e.hasAlt ? ("  ·  " + std::to_string((int)std::lround(e.altFt * 0.3048)) + " m").c_str() : "",
                        e.hasSeparation ? ("  ·  Abstand " + std::to_string((int)std::lround(e.separationNm * 1852)) + " m").c_str() : "", e.via.empty() ? "" : ("  ·  über " + e.via).c_str());
            ImGui::PopStyleColor();
        }
        ImGui::Spacing();
        ImGui::PushFont(fonts().bold, 0.f); ImGui::TextUnformatted("Zweifelhafte Flugzeuge"); ImGui::PopFont();
        any = false;
        for (const auto& a : tel_.aircraft) {
            if (a.trust < 0 || a.trust >= 80) continue;
            any = true;
            char b[64]; std::snprintf(b, sizeof b, "%s##tr%06X", callOf(a).c_str(), a.icao);
            if (ImGui::Selectable(b, a.icao == selIcao_)) selIcao_ = a.icao;
            ImGui::SameLine(160 * ImGui::GetStyle().FontScaleDpi);
            ImGui::TextColored(col::v(a.trust < 50 ? col::bad : col::warn), "Vertrauen %d %%: %s", a.trust, a.trustWhy.empty() ? "–" : a.trustWhy.c_str());
        }
        if (!any) hint(tel_.trustCalibrated ? "keine – Flugzeuge mit unglaubwürdigen Angaben (Geister, Fälschungen, Fehler) erscheinen hier."
                                            : "keine – die Prüfung des Signalpegels lernt noch (braucht einige bestätigte Flugzeuge).");
        ImGui::EndChild();
    }

    // ---------------------------------------------------------------- the details of one aircraft
    void details(const dect2::AdsbAircraft& a) {
        const uint32_t icao = a.icao & 0xFFFFFF;
        ImGui::PushFont(fonts().bold, 0.f);
        ImGui::TextUnformatted(callOf(a).c_str());
        ImGui::PopFont();
        ImGui::SameLine();
        if (ImGui::SmallButton("×")) { selIcao_ = 0; return; }
        const auto ctry = dect2::adsbCountry(icao);
        const std::string reg = dect2::adsbAlgorithmicRegistration(icao);
        auto row = [](const char* k, const std::string& v, ImU32 c = 0) {
            if (v.empty()) return;
            ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextUnformatted(k); ImGui::PopStyleColor();
            ImGui::SameLine(125 * ImGui::GetStyle().FontScaleDpi);
            if (c) ImGui::PushStyleColor(ImGuiCol_Text, c);
            ImGui::TextWrapped("%s", v.c_str());
            if (c) ImGui::PopStyleColor();
        };
        char b[128];
        auto f = [&](const char* fmt, auto... x) { std::snprintf(b, sizeof b, fmt, x...); return std::string(b); };
        row("Adresse", f("%06X%s", icao, a.icao > 0xFFFFFF ? " (anonym)" : a.tisb ? " (TIS-B / ADS-R)" : ""));
        row("Land", countryDe(ctry.iso, ctry.name));
        row("Kennzeichen", reg.empty() ? std::string() : reg + " (aus der Adresse)");
        if (!a.category.empty()) row("Klasse", std::string(categoryDe(a.category)).empty() ? a.category : a.category + " · " + categoryDe(a.category));
        if (a.hasSquawk) row("Squawk", f("%04d%s", a.squawk, squawkDe(a.squawk) ? "  Notfall!" : ""), squawkDe(a.squawk) ? col::warn : 0);
        if (a.emergency) row("Notfall", emergencyDe(a.emergency), col::warn);
        if (a.hasRa) row("TCAS", raDe(dect2::adsb::raText(a.raAra, a.raRac, a.raTerminated)) + f(" (vor %.0f s)", a.raAgeSec), col::warn);
        ImGui::Separator();
        if (a.ground) row("Höhe", "am Boden");
        else if (a.hasAlt) row("Höhe", f("%d ft = %d m (Luftdruck, 1013 hPa)", a.altFt, (int)std::lround(a.altFt * 0.3048)), altColour(true, a.altFt, false));
        if (a.hasGeoAlt) row("GPS-Höhe", f("%d ft = %d m", a.geoAltFt, (int)std::lround(a.geoAltFt * 0.3048)));
        else if (a.hasGnssDiff && a.hasAlt) row("GPS-Höhe", f("%d ft (%+d ft zur Druckhöhe)", a.altFt + a.gnssDiffFt, a.gnssDiffFt));
        if (a.hasVrate) row("Steigen", f("%+d ft/min = %+.1f m/s", a.vrateFpm, a.vrateFpm * 0.00508));
        if (a.hasSpeed) row(a.speedKind == 0 ? "über Grund" : a.speedKind == 1 ? "angez. Fahrt" : "wahre Fahrt", f("%.0f kn = %.0f km/h", a.speedKt, a.speedKt * 1.852));
        if (a.hasIas) row("angez. Fahrt", f("%d kn", a.iasKt));
        if (a.hasMach) row("Mach", f("%.3f", a.mach));
        if (a.hasHeading) row(a.headingIsTrack ? "Kurs über Grund" : "Steuerkurs", f("%.0f°", a.headingDeg));
        if (a.hasRoll) row("Querlage", f("%+.0f°%s", a.rollDeg, std::fabs(a.rollDeg) > 3 ? (a.rollDeg > 0 ? " (Rechtskurve)" : " (Linkskurve)") : ""));
        if (a.hasSelAlt) row("eingest. Höhe", f("%d ft = %d m", a.selAltFt, (int)std::lround(a.selAltFt * 0.3048)));
        if (a.hasSelHdg) row("eingest. Kurs", f("%.0f°", a.selHdgDeg));
        if (a.hasBaroSet) row("QNH", f("%.0f hPa", a.baroSetMb));
        ImGui::Separator();
        if (a.hasPos) {
            const char* pk[4] = {"", "vorläufig (aus dem Standort)", "bestätigt", "fortgeführt"};
            row("Position", f("%.5f, %.5f", a.lat, a.lon));
            row("", f("%s, vor %.0f s", pk[std::clamp(a.posKind, 0, 3)], a.posAgeSec));
        } else row("Position", a.cprHave ? "halbe Meldung, wartet auf die zweite" : "keine");
        if (a.hasRange) row("Entfernung", f("%.1f km in Richtung %.0f°", a.distNm * 1.852, a.bearingDeg));
        if (a.hasWindRep || a.hasWindDer || a.hasSat || a.hasPressure) {
            ImGui::Separator();
            if (a.hasWindRep) row("Wind", f("aus %03.0f°, %.0f km/h (gemeldet)", a.windRepDir, a.windRepKt * 1.852));
            else if (a.hasWindDer) row("Wind", f("aus %03.0f°, %.0f km/h (berechnet)", a.windDerDir, a.windDerKt * 1.852));
            if (a.hasSat) row("Außentemp.", f("%.0f °C%s", a.satC, a.satDerived ? " (berechnet)" : ""));
            if (a.hasPressure) row("Luftdruck", f("%d hPa", a.pressureHpa));
            if (a.hasHumidity) row("Feuchte", f("%.0f %%", a.humidityPct));
        }
        ImGui::Separator();
        row("Signal", f("%.0f dBFS", a.levelDbfs));
        row("Nachrichten", f("%u, zuletzt vor %.0f s", a.messages, a.ageSec));
        if (a.adsbVersion >= 0) row("ADS-B-Version", f("%d", a.adsbVersion));
        if (a.nacp >= 0) {
            static const char* const nac[] = {"unbekannt", "< 18,5 km", "< 7,4 km", "< 3,7 km", "< 1,85 km", "< 926 m", "< 556 m", "< 185 m", "< 93 m", "< 30 m", "< 10 m", "< 3 m"};
            row("Genauigkeit", f("NACp %d (%s)%s", a.nacp, nac[std::clamp(a.nacp, 0, 11)], a.sil >= 0 ? (", SIL " + std::to_string(a.sil)).c_str() : ""));
        }
        if (a.capAcas >= 0 || a.acasRa) row("TCAS an Bord", a.capAcas == 1 || a.acasRa ? "ja" : "nein");
        if (a.trust >= 0) row("Vertrauen", f("%d %%", a.trust) + (a.trustWhy.empty() ? "" : ": " + a.trustWhy), a.trust < 50 ? col::bad : a.trust < 80 ? col::warn : col::good);
    }

    void settings(bool& ch) override {
        ui::heading("Einstellungen");
        tuneSdrRow(1090e6, 2.4e6, "1090 MHz, 2,4 MS/s");
        bool rc = false;
        {
            std::lock_guard<std::mutex> lk(mu_);
            ui::label("eigener Standort");
            rc |= ui::toggle("##ref", &refOn_);
            ImGui::SameLine(); ui::help("Mit dem eigenen Standort werden Positionen schneller bestimmt, Entfernung und Richtung angezeigt und die Reichweite gezählt.");
            if (refOn_) {
                const float dpi = ImGui::GetStyle().FontScaleDpi;
                ui::label("Breite / Länge");
                ImGui::SetNextItemWidth(110 * dpi);
                rc |= ImGui::InputDouble("##lat", &lat_, 0, 0, "%.4f°");
                ImGui::SameLine(); ImGui::SetNextItemWidth(110 * dpi);
                rc |= ImGui::InputDouble("##lon", &lon_, 0, 0, "%.4f°");
            }
        }
        if (rc) { refReq_.store(true); mapCentred_ = false; ch = true; }
        ui::label("Karte aus dem Internet");
        bool on = map::online();
        if (ui::toggle("##online", &on)) { map::setOnline(on); online_ = on; ch = true; }
        ImGui::SameLine(); ui::help("Lädt Kartenkacheln von OpenStreetMap und speichert sie auf dem Rechner. Der Kartenserver sieht nur, welchen Ausschnitt du ansiehst – nicht, was empfangen wird. Aus: nur schon gespeicherte Kacheln und ein grober Weltumriss.");
        hint("Stick auf 1090 MHz, Abtastrate 2,4 MS/s, Verstärkung eher hoch. Eine Antenne für 1090 MHz (ca. 6,9 cm Stab) bringt viel mehr Reichweite.");
    }
    std::string saveText() override {
        std::lock_guard<std::mutex> lk(mu_);
        std::string s = "Adresse;Rufzeichen;Land;Klasse;Squawk;Hoehe_ft;Geschwindigkeit_kn;Kurs;Steigen_ftmin;Breite;Laenge;Nachrichten\n";
        for (const auto& a : tel_.aircraft) {
            const auto ct = dect2::adsbCountry(a.icao & 0xFFFFFF);
            char b[320];
            std::snprintf(b, sizeof b, "%06X;%s;%s;%s;%s;%s;%s;%s;%s;%s;%s;%u\n", a.icao & 0xFFFFFF, csvQ(a.callsign).c_str(), csvQ(countryDe(ct.iso, ct.name)).c_str(), a.category.c_str(),
                          a.hasSquawk ? std::to_string(a.squawk).c_str() : "", a.hasAlt ? std::to_string(a.altFt).c_str() : "", a.hasSpeed ? std::to_string((int)a.speedKt).c_str() : "",
                          a.hasHeading ? std::to_string((int)a.headingDeg).c_str() : "", a.hasVrate ? std::to_string(a.vrateFpm).c_str() : "",
                          a.hasPos ? std::to_string(a.lat).c_str() : "", a.hasPos ? std::to_string(a.lon).c_str() : "", a.messages);
            s += b;
        }
        return tel_.aircraft.empty() ? std::string() : s;
    }
    void clearAll() override { clearReq_.store(true); std::lock_guard<std::mutex> lk(mu_); selIcao_ = 0; }
    std::string status() const override {
        std::lock_guard<std::mutex> lk(mu_);
        if (!tuned_.load()) return "Stick nicht auf 1090 MHz";
        char t[80]; std::snprintf(t, sizeof t, "%u Flugzeuge  ·  %.1f Nachr./s", tel_.aircraftCount, tel_.msgsPerSec);
        return t;
    }
    std::vector<Field> fields() override {
        auto v = baseFields();
        v.push_back(fieldBool("standort", refOn_));
        v.push_back({"breite", [this] { return std::to_string(lat_); }, [this](const std::string& s) { try { lat_ = std::stod(s); } catch (...) {} }});
        v.push_back({"laenge", [this] { return std::to_string(lon_); }, [this](const std::string& s) { try { lon_ = std::stod(s); } catch (...) {} }});
        v.push_back(fieldBool("karte_online", online_));
        v.push_back(fieldBool("spuren", trails_));
        v.push_back(fieldBool("namen", labels_));
        v.push_back(fieldBool("reichweite_karte", coverage_));
        v.push_back(fieldInt("zoom", view_.zoom, map::kMinZoom, map::kMaxZoom));
        return v;
    }
    void applySettings() override { refReq_.store(true); map::setOnline(online_); mapCentred_ = false; }
    std::string testText() {
        std::lock_guard<std::mutex> lk(mu_);
        std::string s;
        for (const auto& a : tel_.aircraft) { char b[160]; std::snprintf(b, sizeof b, "%06X|%s|%d|%d|%.3f|%.3f\n", a.icao & 0xFFFFFF, a.callsign.c_str(), a.hasAlt ? a.altFt : -1, a.hasPos, a.lat, a.lon); s += b; }
        return s;
    }
    dect2::AdsbTelemetry testTelemetry() { std::lock_guard<std::mutex> lk(mu_); return tel_; }
    void testSetReference(double lat, double lon) { { std::lock_guard<std::mutex> lk(mu_); refOn_ = true; lat_ = lat; lon_ = lon; } refReq_.store(true); }
    void testSelect(uint32_t icao, int zoom, int tab = -1) { std::lock_guard<std::mutex> lk(mu_); selIcao_ = icao; view_.zoom = zoom; mapCentred_ = false; tabReq_ = tab; tabReqFrame_ = ImGui::GetCurrentContext() ? ImGui::GetFrameCount() : 0; }
private:
    dect2::AdsbReceiver rx_;
    uint64_t seq_ = 0;
    dect2::AdsbTelemetry tel_;
    std::atomic<bool> tuned_{true}, fast_{true}, refReq_{false}, clearReq_{false};
    bool refOn_ = false, online_ = true, trails_ = true, labels_ = true, coverage_ = true, mapCentred_ = false;
    double lat_ = 51.0, lon_ = 10.0;
    uint32_t selIcao_ = 0;
    int tabReq_ = -1, tabReqFrame_ = 0;
    map::View view_;
    std::mutex baseMu_;
};

// ================================================================ AIS

const char* navStatusDe(int s) {
    static const char* const n[16] = {"unter Maschine", "vor Anker", "manövrierunfähig", "eingeschränkt manövrierfähig", "tiefgangbehindert", "festgemacht", "auf Grund",
                                      "fischt", "segelt", "(reserviert)", "(reserviert)", "schleppt", "schiebt", "(reserviert)", "AIS-SART (Notfall)", "–"};
    return s >= 0 && s < 16 ? n[s] : "–";
}
std::string shipTypeDe(int t, int cls) {
    if (cls == dect2::AIS_CLASS_BASE) return "Landstation";
    if (cls == dect2::AIS_CLASS_ATON) return "Seezeichen";
    if (cls == dect2::AIS_CLASS_SAR) return "SAR-Flugzeug";
    if (t < 0) return "–";
    switch (t) {
    case 30: return "Fischer"; case 31: case 32: return "Schleppverband"; case 33: return "Bagger"; case 34: return "Taucher"; case 35: return "Militär";
    case 36: return "Segelboot"; case 37: return "Sportboot"; case 50: return "Lotse"; case 51: return "Seenotrettung"; case 52: return "Schlepper";
    case 53: return "Hafenversorger"; case 54: return "Umweltschutz"; case 55: return "Polizei"; case 58: return "Sanität"; default: break;
    }
    switch (t / 10) {
    case 2: return "Bodeneffektfahrzeug"; case 4: return "Schnellfahrzeug"; case 6: return "Passagierschiff"; case 7: return "Frachter"; case 8: return "Tanker";
    default: return "Sonstiges";
    }
}

class AisModule : public ChannelDecoder {
public:
    AisModule() : ChannelDecoder(162.0e6) {}
    ~AisModule() override { stopWorker(); }
    const char* typeId() const override { return "ais"; }
    const char* fileTag() const override { return "AIS"; }
    void configure(double rate) override { rx_.configure(rate); }
    void setOffset(double off, double centre) override { rx_.setCenterHz(centre); rx_.setSignalOffset(off); }
    double guard() const override { return 50000; }
    double markHalf() const override { return 37500; }
    double sdrCentre() const override { return freq_.load(); }   // between the two channels: neither sits on the spike
    void feedChannel(const cf32* x, size_t n) override { if (clearReq_.exchange(false)) rx_.clearResults(); rx_.feed(x, n); }
    void poll() override { dect2::AisTelemetry t; if (rx_.telemetry(t, seq_)) { seq_ = t.seq; t.recent.clear(); t.apps.clear(); std::lock_guard<std::mutex> lk(mu_); tel_ = std::move(t); } }
    void view(float h) override {
        std::lock_guard<std::mutex> lk(mu_);
        char s[200];
        std::snprintf(s, sizeof s, "%s  ·  %u Stationen  ·  Kanal A %.0f, B %.0f Meldungen/min  ·  %llu gut, %llu fehlerhaft", tel_.state == 2 ? "empfängt" : tel_.state == 1 ? "Signal, keine gute Meldung" : "sucht",
                      tel_.vesselCount, tel_.burstsPerMin[0], tel_.burstsPerMin[1], (unsigned long long)tel_.blocksOk, (unsigned long long)tel_.blocksBad);
        statusLine(tel_.state == 2, s);
        if (beginTable("##ships", 10, h)) {
            for (const char* c : {"MMSI", "Name", "Rufzeichen", "Art", "Status", "Position", "Fahrt", "Kurs", "Ziel", "zuletzt"}) ImGui::TableSetupColumn(c);
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableHeadersRow();
            for (const auto& v : tel_.vessels) {
                ImGui::TableNextRow();
                auto cell = [](const std::string& t, ImU32 c = 0) { ImGui::TableNextColumn(); if (c) ImGui::PushStyleColor(ImGuiCol_Text, c); ImGui::TextUnformatted(t.empty() ? "–" : t.c_str()); if (c) ImGui::PopStyleColor(); };
                char b[64];
                cell(std::to_string(v.mmsi), v.navStatus == 14 ? col::warn : 0);
                cell(v.name); cell(v.callsign); cell(shipTypeDe(v.shipType, v.cls)); cell(navStatusDe(v.navStatus));
                if (v.hasPos) std::snprintf(b, sizeof b, "%.4f, %.4f", v.lat, v.lon); else b[0] = 0;
                cell(b);
                if (v.sog >= 0) std::snprintf(b, sizeof b, "%.1f kn", v.sog); else b[0] = 0;
                cell(b);
                if (v.cog >= 0) std::snprintf(b, sizeof b, "%.0f°", v.cog); else b[0] = 0;
                cell(b);
                cell(v.destination);
                cell("vor " + ago(v.ageSec), col::dim);
            }
            ImGui::EndTable();
        }
    }
    void settings(bool& ch) override {
        ui::heading("Einstellungen");
        static const char* const pn[] = {"162,000"};
        static const double pf[] = {162.0e6};
        ch |= freqRow(pn, pf, 1);
        ImGui::SameLine(); ui::help("Die Mitte zwischen den beiden AIS-Kanälen 161,975 und 162,025 MHz; beide werden gleichzeitig gelesen.");
        hint("Stick auf etwa 162 MHz (z. B. 162,0 MHz, 2,4 MS/s). Empfang an der Küste und an großen Flüssen (Rhein, Elbe, Donau), mit einer Antenne für 2 m / Seefunk.");
    }
    std::string saveText() override {
        std::lock_guard<std::mutex> lk(mu_);
        if (tel_.vessels.empty()) return {};
        std::string s = "MMSI;Name;Rufzeichen;Art;Status;Breite;Laenge;Fahrt_kn;Kurs;Ziel\n";
        for (const auto& v : tel_.vessels) {
            char b[400];
            std::snprintf(b, sizeof b, "%u;%s;%s;%s;%s;%s;%s;%s;%s;%s\n", v.mmsi, csvQ(v.name).c_str(), csvQ(v.callsign).c_str(), shipTypeDe(v.shipType, v.cls).c_str(), navStatusDe(v.navStatus),
                          v.hasPos ? std::to_string(v.lat).c_str() : "", v.hasPos ? std::to_string(v.lon).c_str() : "", v.sog >= 0 ? std::to_string(v.sog).c_str() : "",
                          v.cog >= 0 ? std::to_string(v.cog).c_str() : "", csvQ(v.destination).c_str());
            s += b;
        }
        return s;
    }
    void clearAll() override { clearReq_.store(true); }
    std::string status() const override { std::lock_guard<std::mutex> lk(mu_); char t[64]; std::snprintf(t, sizeof t, "%u Stationen", tel_.vesselCount); return t; }
    std::vector<Field> fields() override { return chanFields(); }
    std::string testText() {
        std::lock_guard<std::mutex> lk(mu_);
        std::string s;
        for (const auto& v : tel_.vessels) { char b[200]; std::snprintf(b, sizeof b, "%u|%s|%d|%.4f|%.4f\n", v.mmsi, v.name.c_str(), v.hasPos, v.lat, v.lon); s += b; }
        return s;
    }
private:
    dect2::AisReceiver rx_;
    uint64_t seq_ = 0;
    dect2::AisTelemetry tel_;
    std::atomic<bool> clearReq_{false};
};

// ================================================================ APRS

class AprsModule : public ChannelDecoder {
public:
    AprsModule() : ChannelDecoder(144.800e6) { rx_.setSilent(true); }
    ~AprsModule() override { stopWorker(); }
    const char* typeId() const override { return "aprs"; }
    const char* fileTag() const override { return "APRS"; }
    const char* saveExt() const override { return "txt"; }
    void configure(double rate) override { rx_.configure(rate); }
    void setOffset(double off, double) override { rx_.setSignalOffset(off); }
    void feedChannel(const cf32* x, size_t n) override { if (clearReq_.exchange(false)) rx_.clearResults(); rx_.feed(x, n); }
    void poll() override {
        dect2::PacketTelemetry t;
        if (!rx_.telemetry(t, seq_)) return;
        seq_ = t.seq;
        t.digis.clear(); t.edges.clear();
        std::lock_guard<std::mutex> lk(mu_);
        // a wall-clock time for each new frame (the receiver counts signal seconds)
        for (const auto& f : t.frames) if (!when_.count(f.timeSec)) when_[f.timeSec] = stamp("%H:%M:%S");
        while (when_.size() > 600) when_.erase(when_.begin());
        tel_ = std::move(t);
    }
    void view(float h) override {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        std::lock_guard<std::mutex> lk(mu_);
        char s[200];
        std::snprintf(s, sizeof s, "%s  ·  %zu Rahmen, %zu Stationen", tel_.dataValid ? "empfängt" : "sucht", tel_.frames.size(), tel_.stations.size());
        statusLine(tel_.dataValid, s);
        if (ImGui::BeginTabBar("##aprs")) {
            if (ImGui::BeginTabItem("Rahmen")) {
                ImGui::PushStyleColor(ImGuiCol_ChildBg, col::v(col::rgb(19, 22, 27)));
                ImGui::BeginChild("##fr", ImVec2(-1, h - 30 * dpi), ImGuiChildFlags_Borders);
                const bool atEnd = ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 4;
                ImGui::PushFont(fonts().mono, 0.f);
                for (const auto& f : tel_.frames) {
                    auto w = when_.find(f.timeSec);
                    ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextUnformatted(w != when_.end() ? w->second.c_str() : ""); ImGui::PopStyleColor();
                    ImGui::SameLine();
                    ImGui::TextColored(col::v(col::accent), "%s", f.from.c_str());
                    ImGui::SameLine(0, 0);
                    ImGui::TextUnformatted((">" + f.to + (f.path.empty() ? "" : "," + f.path)).c_str());
                    ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextWrapped("   %s: %s", f.type.c_str(), f.summary.c_str()); ImGui::PopStyleColor();
                }
                ImGui::PopFont();
                if (tel_.frames.empty()) hint("Noch kein Rahmen. APRS in Europa auf 144,800 MHz (FM, 1200 Bd).");
                if (atEnd) ImGui::SetScrollHereY(1.f);
                ImGui::EndChild();
                ImGui::PopStyleColor();
                ImGui::EndTabItem();
            }
            if (ImGui::BeginTabItem("Stationen")) {
                if (beginTable("##st", 5, h - 30 * dpi)) {
                    for (const char* c : {"Rufzeichen", "Position", "Rahmen", "zuletzt", "Kommentar"}) ImGui::TableSetupColumn(c);
                    ImGui::TableSetupScrollFreeze(0, 1);
                    ImGui::TableHeadersRow();
                    for (const auto& st : tel_.stations) {
                        ImGui::TableNextRow();
                        char b[64];
                        ImGui::TableNextColumn(); ImGui::TextUnformatted(st.call.c_str());
                        ImGui::TableNextColumn(); if (st.hasPos) { std::snprintf(b, sizeof b, "%.4f, %.4f", st.lat, st.lon); ImGui::TextUnformatted(b); } else ImGui::TextUnformatted("–");
                        ImGui::TableNextColumn(); ImGui::Text("%u", st.count);
                        ImGui::TableNextColumn(); ImGui::TextUnformatted(("vor " + ago(std::max(0.0, tel_.timeSec - st.lastHeardSec))).c_str());
                        ImGui::TableNextColumn(); ImGui::TextUnformatted(st.comment.c_str());
                    }
                    ImGui::EndTable();
                }
                ImGui::EndTabItem();
            }
            ImGui::EndTabBar();
        }
    }
    void settings(bool& ch) override {
        ui::heading("Einstellungen");
        static const char* const pn[] = {"144,800 (EU)", "144,390 (USA)"};
        static const double pf[] = {144.800e6, 144.390e6};
        ch |= freqRow(pn, pf, 2);
        hint("Den Stick etwa 50 kHz neben die Frequenz stellen (z. B. 144,850 MHz): in der Bandmitte liegt eine Störspitze.");
        ui::label("schmaler Kanal");
        if (ui::toggle("##narrow", &narrow_)) { rx_.setNarrowChannel(narrow_); ch = true; }
        ImGui::SameLine(); ui::help("12,5 kHz statt 25 kHz: hilft gegen einen starken Nachbarkanal; das Signal muss dann genau in der Mitte liegen.");
    }
    std::string saveText() override {
        std::lock_guard<std::mutex> lk(mu_);
        std::string s;
        for (const auto& f : tel_.frames) { auto w = when_.find(f.timeSec); s += (w != when_.end() ? w->second : "") + "  " + f.from + ">" + f.to + (f.path.empty() ? "" : "," + f.path) + ":" + f.info + "\n"; }
        return s;
    }
    void clearAll() override { clearReq_.store(true); std::lock_guard<std::mutex> lk(mu_); when_.clear(); }
    std::string status() const override { std::lock_guard<std::mutex> lk(mu_); char t[64]; std::snprintf(t, sizeof t, "%zu Rahmen  ·  %zu Stationen", tel_.frames.size(), tel_.stations.size()); return t; }
    std::vector<Field> fields() override { auto v = chanFields(); v.push_back(fieldBool("schmal", narrow_)); return v; }
    void applySettings() override { rx_.setNarrowChannel(narrow_); }
    std::string testText() { std::lock_guard<std::mutex> lk(mu_); std::string s; for (const auto& f : tel_.frames) s += f.from + ">" + f.to + ":" + f.info + "\n"; return s; }
private:
    dect2::PacketReceiver rx_;
    uint64_t seq_ = 0;
    dect2::PacketTelemetry tel_;
    std::map<double, std::string> when_;
    std::atomic<bool> clearReq_{false};
    bool narrow_ = false;
};

// ================================================================ POCSAG / FLEX

const char* kPagerTypeDe[] = {"Ton", "Ziffern", "Text", "verschlüsselt", "Binär"};

class PagerModule : public ChannelDecoder {
public:
    PagerModule() : ChannelDecoder(439.9875e6) {}
    ~PagerModule() override { stopWorker(); }
    const char* typeId() const override { return "pocsag"; }
    const char* fileTag() const override { return "POCSAG"; }
    const char* saveExt() const override { return "txt"; }
    void configure(double rate) override { rx_.configure(rate); rx_.setProtocols(flex_ ? 3 : 1); }
    void setOffset(double off, double) override { rx_.setSignalOffset(off); }
    void feedChannel(const cf32* x, size_t n) override {
        if (protoReq_.exchange(false)) rx_.setProtocols(flex_ ? 3 : 1);
        if (clearReq_.exchange(false)) rx_.clearResults();
        rx_.feed(x, n);
    }
    void poll() override { dect2::PagerTelemetry t; if (rx_.telemetry(t, seq_)) { seq_ = t.seq; std::lock_guard<std::mutex> lk(mu_); tel_ = std::move(t); } }
    std::string textOf(const dect2::PagerMessage& m) const { return german_ ? dect2::pagerApplyCharset(m.text, dect2::kPagerCharGerman) : m.text; }
    static std::string whenOf(const dect2::PagerMessage& m) {
        if (m.wallTime <= 0) return {};
        char t[24]; const std::time_t w = (std::time_t)m.wallTime; std::tm tmv{};
#ifdef _WIN32
        localtime_s(&tmv, &w);
#else
        localtime_r(&w, &tmv);
#endif
        std::strftime(t, sizeof t, "%d.%m. %H:%M:%S", &tmv);
        return t;
    }
    void view(float h) override {
        std::lock_guard<std::mutex> lk(mu_);
        char s[200];
        std::snprintf(s, sizeof s, "%s  ·  %llu Meldungen  ·  %llu Codewörter gut, %llu verloren%s", tel_.sync ? "eingerastet" : tel_.signal ? "Träger" : "sucht",
                      (unsigned long long)tel_.messagesTotal, (unsigned long long)tel_.blocksOk, (unsigned long long)tel_.blocksBad,
                      tel_.lastSpeed >= 0 ? (std::string("  ·  ") + dect2::pagerSpeedName(tel_.lastSpeed)).c_str() : "");
        statusLine(tel_.sync || tel_.dataValid, s);
        if (beginTable("##pg", 5, h)) {
            for (const char* c : {"Zeit", "RIC", "Art", "Geschwindigkeit", "Text"}) ImGui::TableSetupColumn(c);
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableHeadersRow();
            if (tel_.messages)
                for (const auto& m : *tel_.messages) {
                    ImGui::TableNextRow();
                    ImGui::TableNextColumn(); ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextUnformatted(whenOf(m).c_str()); ImGui::PopStyleColor();
                    ImGui::TableNextColumn(); ImGui::Text("%u%s", m.address, m.function >= 0 ? (std::string("/") + (char)('A' + m.function)).c_str() : "");
                    ImGui::TableNextColumn(); ImGui::TextUnformatted(m.type >= 0 && m.type <= 4 ? kPagerTypeDe[m.type] : "?");
                    ImGui::TableNextColumn(); ImGui::TextUnformatted(dect2::pagerSpeedName(m.speed));
                    ImGui::TableNextColumn();
                    if (m.damaged) ImGui::PushStyleColor(ImGuiCol_Text, col::warn);
                    ImGui::TextUnformatted(textOf(m).c_str());
                    if (m.damaged) ImGui::PopStyleColor();
                }
            ImGui::EndTable();
        }
    }
    void settings(bool& ch) override {
        ui::heading("Einstellungen");
        static const char* const pn[] = {"439,9875 (DAPNET)"};
        static const double pf[] = {439.9875e6};
        ch |= freqRow(pn, pf, 1);
        ui::label("auch FLEX");
        if (ui::toggle("##flex", &flex_)) { protoReq_.store(true); ch = true; }
        ui::label("deutsche Umlaute");
        ch |= ui::toggle("##de", &german_);
        ImGui::SameLine(); ui::help("Liest [ \\ ] { | } ~ als Ä Ö Ü ä ö ü ß (deutscher Zeichensatz der Funkrufdienste).");
        hint("Den Stick etwa 50 kHz neben die Frequenz stellen: in der Bandmitte liegt eine Störspitze.");
        hint("Hinweis: Funkrufe sind oft nicht öffentlich. Nach § 5 TDDDG (früher TTDSG) dürfen Inhalte, die nicht für einen bestimmt sind, nicht weitergegeben oder verwertet werden. Amateurfunk (DAPNET) ist offen.");
    }
    std::string saveText() override {
        std::lock_guard<std::mutex> lk(mu_);
        std::string s;
        if (tel_.messages)
            for (auto it = tel_.messages->rbegin(); it != tel_.messages->rend(); ++it) s += whenOf(*it) + "  RIC " + std::to_string(it->address) + "  " + textOf(*it) + "\n";
        return s;
    }
    void clearAll() override { clearReq_.store(true); }
    std::string status() const override { std::lock_guard<std::mutex> lk(mu_); char t[64]; std::snprintf(t, sizeof t, "%s  ·  %llu Meldungen", tel_.sync ? "eingerastet" : "sucht", (unsigned long long)tel_.messagesTotal); return t; }
    std::vector<Field> fields() override { auto v = chanFields(); v.push_back(fieldBool("flex", flex_)); v.push_back(fieldBool("umlaute", german_)); return v; }
    void applySettings() override { protoReq_.store(true); }
    std::string testText() { std::lock_guard<std::mutex> lk(mu_); std::string s; if (tel_.messages) for (const auto& m : *tel_.messages) s += std::to_string(m.address) + "|" + textOf(m) + "\n"; return s; }
private:
    dect2::PagerReceiver rx_;
    uint64_t seq_ = 0;
    dect2::PagerTelemetry tel_;
    std::atomic<bool> clearReq_{false}, protoReq_{false};
    bool flex_ = true, german_ = true;
};

// ================================================================ 433 / 868 MHz sensors

std::string fieldNameDe(const std::string& n) {
    static const std::map<std::string, std::string> m = {
        {"Temperature", "Temperatur"}, {"Humidity", "Luftfeuchte"}, {"Pressure", "Druck"}, {"Wind direction", "Windrichtung"}, {"Wind speed", "Wind"},
        {"Wind gust", "Böen"}, {"Rain", "Regen"}, {"UV index", "UV-Index"}, {"Light", "Licht"}, {"Moisture", "Bodenfeuchte"}, {"Battery", "Batterie"},
        {"Channel", "Kanal"}, {"Button", "Taste"}, {"Power", "Leistung"}, {"Current", "Strom"}, {"Voltage", "Spannung"}, {"Consumption", "Verbrauch"},
        {"Counter", "Zähler"}, {"State", "Zustand"}, {"Status", "Status"}, {"Command", "Befehl"}, {"Tamper", "Sabotage"}, {"Interval", "Intervall"}};
    auto it = m.find(n);
    return it != m.end() ? it->second : n;
}
std::string kindDe(const std::string& k) {
    if (k == "Weather") return "Wetter";
    if (k == "TPMS") return "Reifendruck";
    if (k == "Remote") return "Fernbedienung";
    if (k == "Energy") return "Energie";
    if (k == "Meter") return "Zähler";
    return k;
}
std::string fieldText(const dect2::IsmField& f) {
    if (!f.text.empty()) return fieldNameDe(f.name) + " " + f.text;
    char b[64];
    std::string u = f.unit == "C" ? "°C" : f.unit == "F" ? "°F" : f.unit == "deg" ? "°" : f.unit;
    std::snprintf(b, sizeof b, "%.*f", std::clamp(f.decimals, 0, 4), f.value);
    std::string v = b;
    for (char& c : v) if (c == '.') c = ',';
    return fieldNameDe(f.name) + " " + v + (u.empty() ? "" : " " + u);
}

class IsmModule : public ChannelDecoder {
public:
    IsmModule() : ChannelDecoder(433.92e6) { rx_.setRealtime(true); }
    ~IsmModule() override { stopWorker(); }
    const char* typeId() const override { return "ism"; }
    const char* fileTag() const override { return "Sensoren"; }
    double guard() const override { return 100000; }
    double markHalf() const override { return 100000; }
    double sdrCentre() const override { return freq_.load() + 250e3; }
    void configure(double rate) override { rx_.configure(rate); }
    void setOffset(double off, double centre) override { rx_.setCenterHz(centre); rx_.setSignalOffset(off); }
    void feedChannel(const cf32* x, size_t n) override { if (clearReq_.exchange(false)) rx_.clearDevices(); rx_.feed(x, n); }
    void flushDecoder() override { rx_.flush(); }
    void poll() override { dect2::IsmTelemetry t; if (rx_.telemetry(t, seq_)) { seq_ = t.seq; t.raws.clear(); t.sigfox = {}; std::lock_guard<std::mutex> lk(mu_); tel_ = std::move(t); } }
    void view(float h) override {
        std::lock_guard<std::mutex> lk(mu_);
        char s[200];
        std::snprintf(s, sizeof s, "%s  ·  %zu Geräte  ·  %llu Pakete gelesen, %llu unbekannte Signale", tel_.state == 2 ? "empfängt" : tel_.state == 1 ? "hört zu" : "wartet",
                      tel_.devices.size(), (unsigned long long)tel_.blocksOk, (unsigned long long)tel_.blocksBad);
        statusLine(tel_.state == 2, s);
        if (beginTable("##dev", 6, h)) {
            for (const char* c : {"Gerät", "Art", "Kennung", "Werte", "Frequenz", "zuletzt"}) ImGui::TableSetupColumn(c);
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableHeadersRow();
            const auto now = std::time(nullptr);
            for (const auto& d : tel_.devices) {
                ImGui::TableNextRow();
                ImGui::TableNextColumn(); ImGui::TextUnformatted(d.model.c_str());
                ImGui::TableNextColumn(); ImGui::TextUnformatted(kindDe(d.kind).c_str());
                ImGui::TableNextColumn();
                std::string idt = d.id;
                if (d.channel >= 0) idt += ", Kanal " + std::to_string(d.channel); else if (!d.channelName.empty()) idt += ", Kanal " + d.channelName;
                ImGui::TextUnformatted(idt.c_str());
                ImGui::TableNextColumn();
                std::string v;
                for (const auto& f : d.fields) { if (!v.empty()) v += "  ·  "; v += fieldText(f); }
                if (d.battery == 0) v += "  ·  Batterie schwach";
                ImGui::TextUnformatted(v.c_str());
                ImGui::TableNextColumn(); ImGui::TextUnformatted(d.freqHz > 1e6 ? mhz(d.freqHz).c_str() : "");
                ImGui::TableNextColumn(); ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextUnformatted(("vor " + ago(std::max<double>(0, (double)(now - d.lastWall)))).c_str()); ImGui::PopStyleColor();
            }
            ImGui::EndTable();
        }
    }
    void settings(bool& ch) override {
        ui::heading("Einstellungen");
        static const char* const pn[] = {"433,92", "868,30", "315,00"};
        static const double pf[] = {433.92e6, 868.30e6, 315.0e6};
        ch |= freqRow(pn, pf, 3);
        float t = thr_;
        if (ui::sliderF("Signal ab", "##thr", &t, 8.f, 25.f, "%.0f dB über Rauschen")) { thr_ = t; rx_.setThresholdDb(thr_); ch = true; }
        hint("Liest gut 100 Gerätearten (aus rtl_433): Wetterstationen, Thermometer, Reifendruck-Sensoren, Funkschalter, Strom- und Wasserzähler. "
             "Stick etwa 250 kHz über die Frequenz stellen (434,17 MHz), damit die Sensoren nicht auf der Störspitze in der Bandmitte liegen; 2,4 MS/s.");
    }
    std::string saveText() override {
        std::lock_guard<std::mutex> lk(mu_);
        if (tel_.devices.empty()) return {};
        std::string s = "Geraet;Art;Kennung;Kanal;Werte;Frequenz_MHz\n";
        for (const auto& d : tel_.devices) {
            std::string v;
            for (const auto& f : d.fields) { if (!v.empty()) v += ", "; v += fieldText(f); }
            char b[48]; std::snprintf(b, sizeof b, "%.4f", d.freqHz / 1e6);
            s += csvQ(d.model) + ";" + kindDe(d.kind) + ";" + csvQ(d.id) + ";" + (d.channel >= 0 ? std::to_string(d.channel) : d.channelName) + ";" + csvQ(v) + ";" + b + "\n";
        }
        return s;
    }
    void clearAll() override { clearReq_.store(true); }
    std::string status() const override { std::lock_guard<std::mutex> lk(mu_); char t[64]; std::snprintf(t, sizeof t, "%zu Geräte", tel_.devices.size()); return t; }
    std::vector<Field> fields() override { auto v = chanFields(); v.push_back(fieldFloat("schwelle_db", thr_, 8.f, 25.f)); return v; }
    void applySettings() override { rx_.setThresholdDb(thr_); }
    void testRealtime(bool on) { rx_.setRealtime(on); }
    std::string testText() {
        std::lock_guard<std::mutex> lk(mu_);
        std::string s;
        for (const auto& d : tel_.devices) { s += d.model + "|" + d.id + "|"; for (const auto& f : d.fields) s += fieldText(f) + ";"; s += "\n"; }
        return s;
    }
private:
    dect2::IsmReceiver rx_;
    uint64_t seq_ = 0;
    dect2::IsmTelemetry tel_;
    std::atomic<bool> clearReq_{false};
    float thr_ = 13.f;
};

}  // namespace

Module* makeAdsb() { return new AdsbModule(); }
Module* makeAis() { return new AisModule(); }
Module* makeAprs() { return new AprsModule(); }
Module* makePager() { return new PagerModule(); }
Module* makeIsm() { return new IsmModule(); }

// tests and the preview
void rtlDecoderSync(Module* m) { if (auto* b = dynamic_cast<IqDecoderBase*>(m)) b->sync(); }
std::string rtlDecoderText(Module* m) {
    if (auto* a = dynamic_cast<AdsbModule*>(m)) return a->testText();
    if (auto* a = dynamic_cast<AisModule*>(m)) return a->testText();
    if (auto* a = dynamic_cast<AprsModule*>(m)) return a->testText();
    if (auto* a = dynamic_cast<PagerModule*>(m)) return a->testText();
    if (auto* a = dynamic_cast<IsmModule*>(m)) return a->testText();
    return {};
}
void rtlDecoderSetFreq(Module* m, double hz) { if (auto* c = dynamic_cast<ChannelDecoder*>(m)) c->setFreq(hz); }
void adsbTestReference(Module* m, double lat, double lon) { if (auto* a = dynamic_cast<AdsbModule*>(m)) a->testSetReference(lat, lon); }
void adsbTestSelect(Module* m, uint32_t icao, int zoom, int tab) { if (auto* a = dynamic_cast<AdsbModule*>(m)) a->testSelect(icao, zoom, tab); }
bool adsbTestInfo(Module* m, uint32_t icao, double* distKm, double* bearing, int* trackPoints, unsigned long long* positions) {
    auto* a = dynamic_cast<AdsbModule*>(m);
    if (!a) return false;
    const auto t = a->testTelemetry();
    if (positions) *positions = (unsigned long long)t.stats.positions;
    for (const auto& x : t.aircraft)
        if ((x.icao & 0xFFFFFF) == icao) {
            if (distKm) *distKm = x.hasRange ? x.distNm * 1.852 : -1;
            if (bearing) *bearing = x.bearingDeg;
            if (trackPoints) *trackPoints = (int)x.track.size();
            return true;
        }
    return false;
}
void ismTestRealtime(Module* m, bool on) { if (auto* i = dynamic_cast<IsmModule*>(m)) i->testRealtime(on); }

}  // namespace sw
