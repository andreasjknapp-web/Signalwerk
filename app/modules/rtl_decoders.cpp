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
#include "adsb_extra.h"
#include "adsb_stats.h"
#include "sensor_log.h"
#include "ais_log.h"
#include "pi_switch.h"
#include "dect2/ism/ism_netin.h"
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
#include <memory>
#include <mutex>
#include <ctime>
#include <thread>
#include <unordered_map>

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
// altitude colours: tar1090's scale (adsb_extra.cpp)
ImU32 altColour(bool hasAlt, int ft, bool ground, int alpha = 255) { return adsbx::altColour(hasAlt, ft, ground, alpha); }
const char* kBandColNames[] = {"unter 3000 m", "3000–6000 m", "6000–9000 m", "9000–12000 m", "über 12000 m"};
ImU32 bandColour(int b) { const int ft[] = {3000, 15000, 25000, 35000, 42000}; return altColour(true, ft[std::clamp(b, 0, 4)], false); }

class AdsbModule : public IqDecoderBase {
public:
    AdsbModule() {
        rx_.setCorrection(2);
        static bool dbStarted = false;   // the aircraft database: read once in the background when it is on this computer
        if (!dbStarted) { dbStarted = true; adsbx::db::loadAsync(); }
    }
    // the network sources; a small thread keeps the clock and the table going when no stick is connected in front
    void applyNet() {
        std::vector<std::string> v;
        std::string cur;
        for (char c : netList_ + ",") {
            if (c == ',' || c == ';' || c == ' ') { if (!cur.empty()) v.push_back(cur); cur.clear(); }
            else cur += c;
        }
        rx_.setExternalSources(v, netAny_);
        if (!v.empty() && !netTh_.joinable()) {
            netQuit_ = false;
            netTh_ = std::thread([this] {
                while (!netQuit_.load()) {
                    rx_.idleTick();
                    { std::lock_guard<std::mutex> lk(decMu_); poll(); }
                    std::this_thread::sleep_for(std::chrono::milliseconds(200));
                }
            });
        }
    }
    ~AdsbModule() override {
        netQuit_ = true;
        if (netTh_.joinable()) netTh_.join();
        rx_.setExternalSources({}, false);
        stopWorker();
        if (histThread_.joinable()) histThread_.join();
        if (repThread_.joinable()) repThread_.join();
        adsbx::hist::closeAll();
    }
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
    void poll() override {
        dect2::AdsbTelemetry t;
        if (!rx_.telemetry(t, seq_)) return;
        seq_ = t.seq;
        t.frames.clear();
        // the history on disk (Verlauf): fresh, confirmed positions only
        const uint32_t now = (uint32_t)std::time(nullptr);
        for (const auto& a : t.aircraft) {
            if (a.trust >= 0 && a.trust < 50) continue;   // ghosts and fakes stay out of the history
            if (a.hasPos && a.posAgeSec < 3 && a.posKind >= 2) adsbx::hist::record(now, a.icao, a.lat, a.lon, a.hasAlt, a.altFt, a.ground, a.levelDbfs);
            if (a.ageSec < 3) adsbx::hist::seen(now, a.icao, a.callsign, a.category, a.messages, a.hasRange ? (float)(a.distNm * 1.852) : -1.f, a.hasAlt && !a.ground, a.altFt, a.levelDbfs);
        }
        std::lock_guard<std::mutex> lk(mu_);
        tel_ = std::move(t);
    }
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
        filterBar();
        const dect2::AdsbAircraft* sel = wideTab_ ? nullptr : selected();   // history and evaluations take the whole width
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
            wideTab_ = false;
            if (ImGui::BeginTabItem("Verlauf", nullptr, tabReq_ == 5 ? ImGuiTabItemFlags_SetSelected : 0)) { wideTab_ = true; historyTab(ih); ImGui::EndTabItem(); }
            if (ImGui::BeginTabItem("Auswertung", nullptr, tabReq_ == 6 ? ImGuiTabItemFlags_SetSelected : 0)) { wideTab_ = true; reportTab(ih); ImGui::EndTabItem(); }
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

    // ---------------------------------------------------------------- the database, the filter
    const adsbx::DbInfo* info(uint32_t icao) {
        const int n = adsbx::db::count();
        if (n != dbCount_) { dbCache_.clear(); dbCount_ = n; }
        if (!n) return nullptr;
        auto it = dbCache_.find(icao);
        if (it == dbCache_.end()) {
            adsbx::DbInfo d;
            const bool ok = (icao & 0x1000000) == 0 && adsbx::db::lookup(icao, d);
            if (!ok) d.reg = "\x01";   // marks "not in the database"
            it = dbCache_.emplace(icao, d).first;
            if (dbCache_.size() > 20000) dbCache_.clear();
        }
        return it->second.reg == "\x01" ? nullptr : &it->second;
    }
    std::string regOf(const dect2::AdsbAircraft& a) {
        const adsbx::DbInfo* d = info(a.icao);
        if (d && !d->reg.empty()) return d->reg;
        return (a.icao & 0x1000000) ? std::string() : dect2::adsbAlgorithmicRegistration(a.icao & 0xFFFFFF);
    }
    bool passes(const dect2::AdsbAircraft& a) {
        if (onlyPos_ && !a.hasPos) return false;
        if (a.hasAlt && !a.ground && (a.altFt < altMin_ || (altMax_ < 50000 && a.altFt > altMax_))) return false;
        if ((altMin_ > 0) && (a.ground || !a.hasAlt)) return false;
        const adsbx::DbInfo* d = info(a.icao);
        if (onlyMil_ && !adsbx::isMilitary(a.icao, d)) return false;
        if (search_[0]) {
            std::string q = search_;
            for (char& c : q) c = (char)std::toupper((unsigned char)c);
            char hx[8]; std::snprintf(hx, sizeof hx, "%06X", a.icao & 0xFFFFFF);
            std::string hay = std::string(hx) + "|" + a.callsign + "|" + regOf(a) + (d ? "|" + d->type + "|" + d->desc + "|" + d->owner : "");
            for (char& c : hay) c = (char)std::toupper((unsigned char)c);
            if (hay.find(q) == std::string::npos) return false;
        }
        return true;
    }
    void filterBar() {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        ImGui::SetNextItemWidth(170 * dpi);
        ImGui::InputTextWithHint("##adsbq", "Suche: Rufzeichen, Kennzeichen, Typ …", search_, sizeof search_);
        ImGui::SameLine();
        ImGui::SetNextItemWidth(210 * dpi);
        if (ImGui::DragIntRange2("##alt", &altMin_, &altMax_, 100.f, 0, 50000, altMin_ == 0 ? "ab Boden" : "ab %d ft", altMax_ >= 50000 ? "bis oben" : "bis %d ft")) dirty_ = true;
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("Höhe von – bis (ziehen); 0 und 50000: keine Grenze");
        ImGui::SameLine();
        if (ImGui::Checkbox("nur Militär", &onlyMil_)) dirty_ = true;
        ImGui::SameLine();
        if (ImGui::Checkbox("nur mit Position", &onlyPos_)) dirty_ = true;
        int shown = 0;
        for (const auto& a : tel_.aircraft) if (passes(a)) shown++;
        const bool filtered = search_[0] || altMin_ > 0 || altMax_ < 50000 || onlyMil_ || onlyPos_;
        if (filtered) {
            ImGui::SameLine();
            ImGui::TextColored(col::v(col::dim), "%d von %d", shown, (int)tel_.aircraft.size());
            ImGui::SameLine();
            if (ImGui::SmallButton("Filter aus")) { search_[0] = 0; altMin_ = 0; altMax_ = 50000; onlyMil_ = onlyPos_ = false; dirty_ = true; }
        }
    }

    // the columns of the table: chosen by right click on the header, kept with the chain
    enum Col { CFlag, CIcao, CCall, CReg, CType, CSquawk, CAlt, CSpeed, CTrack, CVrate, CDist, CSignal, CMsgs, CAge, COwner, CPos, CDesc, CCount };
    void table(float h) {
        static const char* const names[CCount] = {"Land", "Adresse", "Rufzeichen", "Kennzeichen", "Typ", "Squawk", "Höhe", "Geschw.", "Kurs", "Steigen",
                                                  "Entfernung", "Signal", "Nachr.", "zuletzt", "Betreiber", "Position", "Typname"};
        const ImGuiTableFlags fl = ImGuiTableFlags_ScrollY | ImGuiTableFlags_ScrollX | ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_Resizable |
                                   ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_Sortable | ImGuiTableFlags_Hideable | ImGuiTableFlags_Reorderable;
        if (!ImGui::BeginTable("##ac2", CCount, fl, ImVec2(-1, h))) return;
        for (int i = 0; i < CCount; i++) {
            ImGuiTableColumnFlags cf = 0;
            if (i == CFlag) cf |= ImGuiTableColumnFlags_NoSort;
            if (i == CAlt) cf |= ImGuiTableColumnFlags_PreferSortDescending;
            ImGui::TableSetupColumn(names[i], cf);
        }
        ImGui::TableSetupScrollFreeze(0, 1);
        if (!colsApplied_) {   // the saved choice of columns
            for (int i = 0; i < CCount; i++) ImGui::TableSetColumnEnabled(i, (cols_ >> i) & 1);
            colsApplied_ = true;
        } else {
            uint32_t m = 0;
            for (int i = 0; i < CCount; i++) if (ImGui::TableGetColumnFlags(i) & ImGuiTableColumnFlags_IsEnabled) m |= 1u << i;
            if (m != cols_) { cols_ = m; dirty_ = true; }
        }
        ImGui::TableHeadersRow();
        std::vector<const dect2::AdsbAircraft*> rows;
        for (const auto& a : tel_.aircraft) if (passes(a)) rows.push_back(&a);
        if (ImGuiTableSortSpecs* ss = ImGui::TableGetSortSpecs(); ss && ss->SpecsCount > 0) {
            const int c = ss->Specs[0].ColumnIndex;
            const bool desc = ss->Specs[0].SortDirection == ImGuiSortDirection_Descending;
            auto num = [&](const dect2::AdsbAircraft* a) -> double {
                switch (c) {
                case CIcao: return a->icao & 0xFFFFFF;
                case CSquawk: return a->hasSquawk ? a->squawk : -1;
                case CAlt: return a->ground ? -1 : a->hasAlt ? a->altFt : -2;
                case CSpeed: return a->hasSpeed ? a->speedKt : -1;
                case CTrack: return a->hasHeading ? a->headingDeg : -1;
                case CVrate: return a->hasVrate ? a->vrateFpm : -1e9;
                case CDist: return a->hasRange ? a->distNm : 1e9;
                case CSignal: return a->levelDbfs;
                case CMsgs: return a->messages;
                case CAge: return a->ageSec;
                case CPos: return a->hasPos ? a->lat : -999;
                default: return 0;
                }
            };
            auto str = [&](const dect2::AdsbAircraft* a) -> std::string {
                const adsbx::DbInfo* d = info(a->icao);
                switch (c) {
                case CCall: return a->callsign.empty() ? "~" : a->callsign;
                case CReg: { const std::string r = regOf(*a); return r.empty() ? "~" : r; }
                case CType: return d && !d->type.empty() ? d->type : "~";
                case COwner: return d && !d->owner.empty() ? d->owner : "~";
                case CDesc: return d && !d->desc.empty() ? d->desc : "~";
                default: return {};
                }
            };
            const bool text = c == CCall || c == CReg || c == CType || c == COwner || c == CDesc;
            std::stable_sort(rows.begin(), rows.end(), [&](auto* x, auto* y) {
                if (text) { const std::string a = str(x), b = str(y); return desc ? a > b : a < b; }
                const double a = num(x), b = num(y);
                return desc ? a > b : a < b;
            });
        }
        const float fh = ImGui::GetTextLineHeight() * 0.78f;
        for (const auto* ap : rows) {
            const auto& a = *ap;
            const adsbx::DbInfo* d = info(a.icao);
            const auto ctry = dect2::adsbCountry(a.icao & 0xFFFFFF);
            const bool mil = adsbx::isMilitary(a.icao, d);
            const bool warn = a.emergency || (a.hasSquawk && squawkDe(a.squawk));
            ImGui::TableNextRow();
            char b[96];
            auto cell = [](const char* t, ImU32 c = 0) { if (c) ImGui::PushStyleColor(ImGuiCol_Text, c); ImGui::TextUnformatted(t); if (c) ImGui::PopStyleColor(); };
            // the first visible column carries the row's selectable
            bool selDone = false;
            auto selectable = [&]() {
                if (selDone) return;
                selDone = true;
                std::snprintf(b, sizeof b, "##row%06X", a.icao);
                ImGui::PushID((int)a.icao);
                if (ImGui::Selectable(b, a.icao == selIcao_, ImGuiSelectableFlags_SpanAllColumns | ImGuiSelectableFlags_AllowOverlap | ImGuiSelectableFlags_AllowDoubleClick)) {
                    selIcao_ = a.icao == selIcao_ && !ImGui::IsMouseDoubleClicked(0) ? 0 : a.icao;
                    if (ImGui::IsMouseDoubleClicked(0) && a.hasPos) { view_.lat = a.lat; view_.lon = a.lon; mapCentred_ = true; tabReq_ = 1; tabReqFrame_ = ImGui::GetFrameCount(); }
                }
                ImGui::PopID();
                ImGui::SameLine(0, 0);
            };
            for (int c = 0; c < CCount; c++) {
                if (!ImGui::TableSetColumnIndex(c)) continue;
                if (!(ImGui::TableGetColumnFlags(c) & ImGuiTableColumnFlags_IsEnabled)) continue;
                selectable();
                switch (c) {
                case CFlag: adsbx::flagItem(ctry.iso, countryDe(ctry.iso, ctry.name), fh); break;
                case CIcao: std::snprintf(b, sizeof b, "%06X%s", a.icao & 0xFFFFFF, mil ? "  MIL" : ""); cell(b, mil ? col::rgb(240, 140, 120) : warn ? col::warn : 0); break;
                case CCall: cell(a.callsign.empty() ? "–" : a.callsign.c_str(), warn ? col::warn : 0); break;
                case CReg: { const std::string r = regOf(a); cell(r.empty() ? "–" : r.c_str()); break; }
                case CType: cell(d && !d->type.empty() ? d->type.c_str() : "–"); break;
                case CSquawk: if (a.hasSquawk) std::snprintf(b, sizeof b, "%04d", a.squawk); else std::snprintf(b, sizeof b, "–"); cell(b, a.hasSquawk && squawkDe(a.squawk) ? col::warn : 0); break;
                case CAlt:
                    if (a.ground) std::snprintf(b, sizeof b, "am Boden"); else if (a.hasAlt) std::snprintf(b, sizeof b, "%d ft (%d m)", a.altFt, (int)std::lround(a.altFt * 0.3048)); else std::snprintf(b, sizeof b, "–");
                    cell(b, altColour(a.hasAlt, a.altFt, a.ground)); break;
                case CSpeed: if (a.hasSpeed) std::snprintf(b, sizeof b, "%.0f kn (%.0f km/h)", a.speedKt, a.speedKt * 1.852); else std::snprintf(b, sizeof b, "–"); cell(b); break;
                case CTrack: if (a.hasHeading) std::snprintf(b, sizeof b, "%.0f°", a.headingDeg); else std::snprintf(b, sizeof b, "–"); cell(b); break;
                case CVrate: if (a.hasVrate) std::snprintf(b, sizeof b, "%+d ft/min", a.vrateFpm); else std::snprintf(b, sizeof b, "–"); cell(b); break;
                case CDist: if (a.hasRange) std::snprintf(b, sizeof b, "%.0f km, %.0f°", a.distNm * 1.852, a.bearingDeg); else std::snprintf(b, sizeof b, "–"); cell(b); break;
                case CSignal: std::snprintf(b, sizeof b, "%.0f dBFS", a.levelDbfs); cell(b); break;
                case CMsgs: std::snprintf(b, sizeof b, "%u", a.messages); cell(b); break;
                case CAge: cell(("vor " + ago(a.ageSec)).c_str(), col::dim); break;
                case COwner: cell(d && !d->owner.empty() ? d->owner.c_str() : "–"); break;
                case CPos: if (a.hasPos) std::snprintf(b, sizeof b, "%.4f, %.4f", a.lat, a.lon); else std::snprintf(b, sizeof b, "–"); cell(b); break;
                case CDesc: cell(d && !d->desc.empty() ? d->desc.c_str() : "–"); break;
                }
            }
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
        ImGui::Checkbox("dunkel", &dimMap_); ImGui::SameLine();
        if (ImGui::SmallButton("Mitte")) { mapCentred_ = false; }
        ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
        ImGui::TextUnformatted("Ziehen/WASD: verschieben · Rad/Q E: zoomen · Klick: wählen · Esc: abwählen · B: dunkel");
        ImGui::PopStyleColor();
        const map::Result r = map::begin("##adsbmap", view_, ImVec2(ImGui::GetContentRegionAvail().x, std::max(120.f, h - ImGui::GetFrameHeightWithSpacing())));
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const map::Proj& P = r.proj;
        mapKeys(r, view_);
        if (dimMap_) dl->AddRectFilled(P.p0, ImVec2(P.p0.x + P.size.x, P.p0.y + P.size.y), col::rgb(0, 0, 0, 110));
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
                if (!passes(a)) continue;
                for (size_t i = 1; i < a.track.size(); i++) {
                    const auto& p = a.track[i - 1];
                    const auto& q = a.track[i];
                    dl->AddLine(P(p.lat, p.lon), P(q.lat, q.lon), altColour(q.hasAlt, q.altFt(), q.ground, a.icao == selIcao_ ? 255 : 170), (a.icao == selIcao_ ? 2.5f : 1.6f) * dpi);
                }
            }
        uint32_t near = 0;
        float nearD = 14 * dpi;
        for (const auto& a : tel_.aircraft) {
            if (!a.hasPos || !passes(a)) continue;
            const ImVec2 c = P(a.lat, a.lon);
            if (!P.inside(c, 30)) continue;
            const adsbx::DbInfo* d = info(a.icao);
            const bool isSel = a.icao == selIcao_;
            const adsbx::Kind kind = adsbx::kindOf(a.category, d ? d->type : std::string());
            const float size = kind == adsbx::Kind::Heavy ? 1.15f : a.category == "A1" || a.category == "A2" ? 0.85f : 1.f;
            const float k = (isSel ? 1.3f : 1.f) * dpi;
            const bool stale = a.posAgeSec > 30;
            const ImU32 fill = altColour(a.hasAlt, a.altFt, a.ground, stale ? 120 : 255);
            const bool warn = a.emergency || (a.hasSquawk && squawkDe(a.squawk)) || a.hasRa;
            if (warn) dl->AddCircle(c, 16 * k, col::warn, 0, 2.f);
            adsbx::drawSymbol(dl, c, a.headingDeg, a.hasHeading, kind, fill, isSel ? col::rgb(255, 255, 255) : col::rgb(12, 14, 18, 220), k * size);
            if (isSel) dl->AddCircle(c, 18 * k, col::rgb(255, 255, 255, 200), 0, 1.5f);
            if (labels_ && (view_.zoom >= 6 || isSel)) {
                char t[64];
                if (a.ground) std::snprintf(t, sizeof t, "%s  Boden", callOf(a).c_str());
                else if (a.hasAlt) std::snprintf(t, sizeof t, "%s  FL%03d", callOf(a).c_str(), (int)std::lround(a.altFt / 100.0));
                else std::snprintf(t, sizeof t, "%s", callOf(a).c_str());
                std::string line2 = d && !d->type.empty() ? d->type : std::string();
                if (adsbx::isMilitary(a.icao, d)) line2 += line2.empty() ? "MIL" : "  MIL";
                const auto ctry = dect2::adsbCountry(a.icao & 0xFFFFFF);
                const float fh = ImGui::GetTextLineHeight() * 0.72f, fw = adsbx::hasFlag(ctry.iso) ? fh * 4.f / 3.f + 4 : 0;
                const ImVec2 tp(c.x + 13 * k, c.y - 9 * k), ts = ImGui::CalcTextSize(t);
                ImGui::PushFont(nullptr, ImGui::GetStyle().FontSizeBase * 0.8f);
                const ImVec2 t2 = line2.empty() ? ImVec2(0, 0) : ImGui::CalcTextSize(line2.c_str());
                ImGui::PopFont();
                dl->AddRectFilled(ImVec2(tp.x - 3, tp.y - 1), ImVec2(tp.x + fw + std::max(ts.x, t2.x) + 3, tp.y + ts.y + t2.y + 1), col::rgb(18, 19, 23, 200), 3);
                if (fw > 0) adsbx::drawFlag(dl, ImVec2(tp.x, tp.y + (ts.y - fh) * 0.5f), fh, ctry.iso);
                dl->AddText(ImVec2(tp.x + fw, tp.y), isSel ? col::rgb(255, 255, 255) : col::rgb(225, 230, 236), t);
                if (!line2.empty()) {
                    ImGui::PushFont(nullptr, ImGui::GetStyle().FontSizeBase * 0.8f);
                    dl->AddText(ImVec2(tp.x + fw, tp.y + ts.y), adsbx::isMilitary(a.icao, d) ? col::rgb(240, 150, 130) : col::dim, line2.c_str());
                    ImGui::PopFont();
                }
            }
            if (r.clicked) { const float dd = std::hypot(r.clickPos.x - c.x, r.clickPos.y - c.y); if (dd < nearD) { nearD = dd; near = a.icao; } }
            if (r.hovered && std::hypot(ImGui::GetIO().MousePos.x - c.x, ImGui::GetIO().MousePos.y - c.y) < 12 * dpi) {
                const auto ct = dect2::adsbCountry(a.icao & 0xFFFFFF);
                ImGui::SetTooltip("%s%s%s\n%s%s%s", callOf(a).c_str(), a.hasAlt ? ("  " + std::to_string(a.altFt) + " ft").c_str() : "",
                                  a.hasSpeed ? ("  " + std::to_string((int)a.speedKt) + " kn").c_str() : "", countryDe(ct.iso, ct.name).c_str(),
                                  d && !d->desc.empty() ? ("\n" + d->desc).c_str() : "", d && !d->owner.empty() ? ("\n" + d->owner).c_str() : "");
            }
        }
        adsbx::altLegend(dl, ImVec2(P.p0.x + 14 * dpi, P.p0.y + P.size.y - 52 * dpi), std::min(320 * dpi, P.size.x - 80 * dpi));
        if (r.clicked) selIcao_ = near;
        map::end(r);
    }

    // W/A/S/D move, Q/E zoom, Esc deselect, B darker (tar1090's keys); only while the pointer is over the map and no text is typed
    void mapKeys(const map::Result& r, map::View& v) {
        if (!r.hovered || ImGui::GetIO().WantTextInput) return;
        const map::Proj& P = r.proj;
        auto pan = [&](float fx, float fy) {
            double la, lo;
            P.unproject(ImVec2(P.p0.x + P.size.x * (0.5f + fx), P.p0.y + P.size.y * (0.5f + fy)), la, lo);
            v.lat = std::clamp(la, -84.0, 84.0); v.lon = lo; mapCentred_ = true;
        };
        if (ImGui::IsKeyPressed(ImGuiKey_W)) pan(0, -0.25f);
        if (ImGui::IsKeyPressed(ImGuiKey_S)) pan(0, 0.25f);
        if (ImGui::IsKeyPressed(ImGuiKey_A)) pan(-0.25f, 0);
        if (ImGui::IsKeyPressed(ImGuiKey_D)) pan(0.25f, 0);
        if (ImGui::IsKeyPressed(ImGuiKey_Q)) v.zoom = std::max(map::kMinZoom, v.zoom - 1);
        if (ImGui::IsKeyPressed(ImGuiKey_E)) v.zoom = std::min(map::kMaxZoom, v.zoom + 1);
        if (ImGui::IsKeyPressed(ImGuiKey_Escape)) selIcao_ = 0;
        if (ImGui::IsKeyPressed(ImGuiKey_B)) { dimMap_ = !dimMap_; dirty_ = true; }
    }

    // ---------------------------------------------------------------- history: replay and heatmap
    void historyTab(float h) {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        static const int hours[] = {1, 3, 8, 24, 72, 168};
        static const char* const rangeNames[] = {"letzte Stunde", "letzte 3 Stunden", "letzte 8 Stunden", "letzte 24 Stunden", "letzte 3 Tage", "letzte 7 Tage"};
        if (!histViewSet_) {   // the history map starts where the live map is (or at the own position)
            histView_ = view_;
            if (tel_.refValid) { histView_.lat = tel_.refLat; histView_.lon = tel_.refLon; }
            histViewSet_ = true;
        }
        if (!adsbx::hist::on()) hint("Der Verlauf wird nicht aufgezeichnet (Einstellungen unten).");
        ImGui::SetNextItemWidth(170 * dpi);
        bool reload = ImGui::Combo("##hrange", &histRange_, rangeNames, 6);
        ImGui::SameLine();
        if (ImGui::RadioButton("Wiedergabe", histMode_ == 0)) histMode_ = 0;
        ImGui::SameLine();
        if (ImGui::RadioButton("Heatmap", histMode_ == 1)) { histMode_ = 1; heatKey_.clear(); }
        ImGui::SameLine();
        reload |= ImGui::SmallButton("neu laden");
        if (!histLoaded_ && !histLoading_.load()) reload = true;
        if (reload && !histLoading_.exchange(true)) {
            if (histThread_.joinable()) histThread_.join();
            const uint32_t to = (uint32_t)std::time(nullptr), from = to - hours[std::clamp(histRange_, 0, 5)] * 3600u;
            histThread_ = std::thread([this, from, to] {
                auto recs = adsbx::hist::load(from, to);
                std::unordered_map<uint32_t, std::vector<int>> by;
                for (int i = 0; i < (int)recs.size(); i++) by[recs[(size_t)i].icao].push_back(i);
                std::lock_guard<std::mutex> lk(histMu_);
                hrec_ = std::move(recs); hby_ = std::move(by); hFrom_ = from; hTo_ = to; playT_ = to; histLoaded_ = true; heatKey_.clear();   // at first the newest moment
                histLoading_.store(false);
            });
        }
        std::lock_guard<std::mutex> hl(histMu_);
        ImGui::SameLine();
        const double mb = adsbx::hist::bytesOnDisk() / 1048576.0;
        ImGui::TextColored(col::v(col::dim), histLoading_.load() ? "lädt …" : "%zu Positionen, %zu Flugzeuge  ·  %.1f MB auf der Platte", hrec_.size(), hby_.size(), mb);
        if (histMode_ == 0) {
            // the time line
            if (ImGui::Button(playing_ ? "Pause" : "Abspielen")) { playing_ = !playing_; if (playing_ && playT_ >= hTo_) playT_ = hFrom_; }
            ImGui::SameLine();
            static const int speeds[] = {10, 60, 300, 1200};
            static const char* const speedNames[] = {"10×", "60×", "300×", "1200×"};
            ImGui::SetNextItemWidth(80 * dpi);
            ImGui::Combo("##spd", &speedIdx_, speedNames, 4);
            ImGui::SameLine();
            const std::time_t tt = (std::time_t)playT_;
            char tb[32];
            std::strftime(tb, sizeof tb, "%d.%m. %H:%M:%S", std::localtime(&tt));
            ImGui::SetNextItemWidth(-1);
            float f = hTo_ > hFrom_ ? (float)((playT_ - hFrom_) / (hTo_ - hFrom_)) : 0.f;
            if (ImGui::SliderFloat("##time", &f, 0.f, 1.f, tb)) playT_ = hFrom_ + f * (hTo_ - hFrom_);
            if (playing_) { playT_ += ImGui::GetIO().DeltaTime * speeds[std::clamp(speedIdx_, 0, 3)]; if (playT_ >= hTo_) { playT_ = hTo_; playing_ = false; } }
        }
        const map::Result r = map::begin("##histmap", histView_, ImVec2(ImGui::GetContentRegionAvail().x, std::max(120.f, ImGui::GetContentRegionAvail().y)));
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const map::Proj& P = r.proj;
        mapKeys(r, histView_);
        dl->AddRectFilled(P.p0, ImVec2(P.p0.x + P.size.x, P.p0.y + P.size.y), col::rgb(0, 0, 0, histMode_ == 1 ? 120 : (dimMap_ ? 110 : 0)));
        if (tel_.refValid) dl->AddCircleFilled(P(tel_.refLat, tel_.refLon), 4.5f * dpi, col::rgb(46, 190, 160));
        if (histMode_ == 1) {
            // heatmap: positions counted in cells of 5 px, kept while the view stays
            const float cell = 5 * dpi;
            const int cw = std::max(1, (int)(P.size.x / cell)), ch = std::max(1, (int)(P.size.y / cell));
            char key[96];
            std::snprintf(key, sizeof key, "%.5f|%.5f|%d|%d|%d|%zu", histView_.lat, histView_.lon, histView_.zoom, cw, ch, hrec_.size());
            if (heatKey_ != key) {
                heatKey_ = key;
                heat_.assign((size_t)cw * ch, 0);
                heatMax_ = 1;
                for (const auto& rc : hrec_) {
                    const ImVec2 q = P(rc.lat, rc.lon);
                    const int x = (int)((q.x - P.p0.x) / cell), y = (int)((q.y - P.p0.y) / cell);
                    if (x < 0 || y < 0 || x >= cw || y >= ch) continue;
                    int& n = heat_[(size_t)y * cw + x];
                    heatMax_ = std::max(heatMax_, ++n);
                }
            }
            const float lm = std::log((float)heatMax_ + 1);
            for (int y = 0; y < ch; y++)
                for (int x = 0; x < cw; x++) {
                    const int n = heat_[(size_t)y * cw + x];
                    if (!n) continue;
                    const float t = std::log((float)n + 1) / lm;   // blue - cyan - yellow - red
                    const ImU32 c = t < 0.33f ? col::rgb(40, (int)(120 + 300 * t), 255, (int)(110 + 200 * t)) : t < 0.66f ? col::rgb((int)(40 + 600 * (t - 0.33f)), 230, (int)(255 - 700 * (t - 0.33f)), 200)
                                                                                    : col::rgb(255, (int)(230 - 560 * (t - 0.66f)), 30, 230);
                    dl->AddRectFilled(ImVec2(P.p0.x + x * cell, P.p0.y + y * cell), ImVec2(P.p0.x + (x + 1) * cell, P.p0.y + (y + 1) * cell), c);
                }
            const char* ht = "Heatmap: wo wie oft eine Position empfangen wurde (blau selten, rot oft)";
            const ImVec2 hs = ImGui::CalcTextSize(ht);
            dl->AddRectFilled(ImVec2(P.p0.x + 6 * dpi, P.p0.y + 5 * dpi), ImVec2(P.p0.x + 14 * dpi + hs.x, P.p0.y + 11 * dpi + hs.y), col::rgb(17, 18, 21, 210), 4 * dpi);
            dl->AddText(ImVec2(P.p0.x + 10 * dpi, P.p0.y + 8 * dpi), col::text, ht);
        } else {
            // replay: each aircraft where it was at playT_, with the last 10 minutes as a trail
            int shown = 0;
            for (const auto& [icao, idx] : hby_) {
                auto it = std::upper_bound(idx.begin(), idx.end(), playT_, [&](double t, int i) { return t < hrec_[(size_t)i].t; });
                if (it == idx.begin()) continue;
                const int li = *(it - 1);
                const adsbx::HistRec& L = hrec_[(size_t)li];
                if (playT_ - L.t > 90) continue;
                const bool ground = L.alt == adsbx::kHistGround, hasAlt = L.alt > adsbx::kHistGround;
                ImVec2 prev;
                bool havePrev = false;
                float hdg = 0;
                bool hasHdg = false;
                for (auto j = it; j != idx.begin();) {
                    --j;
                    const adsbx::HistRec& q = hrec_[(size_t)*j];
                    if (playT_ - q.t > 600) break;
                    const ImVec2 pq = P(q.lat, q.lon);
                    if (havePrev) dl->AddLine(pq, prev, altColour(q.alt > adsbx::kHistGround, q.alt, q.alt == adsbx::kHistGround, 170), 1.6f * dpi);
                    else if (j != idx.begin()) {
                        const adsbx::HistRec& q0 = hrec_[(size_t)*(j - 1)];
                        hdg = (float)(std::atan2((q.lon - q0.lon) * std::cos(q.lat * 0.0174533), q.lat - q0.lat) * 57.29578);
                        hasHdg = true;
                    }
                    prev = pq; havePrev = true;
                }
                const ImVec2 c = P(L.lat, L.lon);
                if (!P.inside(c, 20)) continue;
                const adsbx::DbInfo* d = info(icao);
                adsbx::drawSymbol(dl, c, hdg, hasHdg, adsbx::kindOf("", d ? d->type : std::string()), altColour(hasAlt, L.alt, ground), col::rgb(12, 14, 18, 220), dpi);
                shown++;
            }
            char t[64];
            std::snprintf(t, sizeof t, "%d Flugzeuge zu dieser Zeit", shown);
            dl->AddText(ImVec2(P.p0.x + 10 * dpi, P.p0.y + 8 * dpi), col::text, t);
            adsbx::altLegend(dl, ImVec2(P.p0.x + 14 * dpi, P.p0.y + P.size.y - 52 * dpi), std::min(320 * dpi, P.size.x - 80 * dpi));
        }
        map::end(r);
        (void)h;
    }

    // ---------------------------------------------------------------- evaluations (paket 9c)
    static std::string when(uint32_t t, bool date = true) {
        if (!t) return "–";
        const std::time_t tt = (std::time_t)t;
        char b[32];
        std::strftime(b, sizeof b, date ? "%d.%m. %H:%M" : "%H:%M", std::localtime(&tt));
        return b;
    }
    void startReport() {
        if (repBusy_.exchange(true)) return;
        if (repThread_.joinable()) repThread_.join();
        const uint32_t now = (uint32_t)std::time(nullptr);
        std::time_t tt = now;
        std::tm l = *std::localtime(&tt);
        l.tm_hour = l.tm_min = l.tm_sec = 0; l.tm_isdst = -1;
        const uint32_t midnight = (uint32_t)std::mktime(&l);
        uint32_t from = midnight, to = now;
        switch (repRange_) {
        case 1: from = midnight - 86400; to = midnight - 1; break;
        case 2: from = now - 7 * 86400; break;
        case 3: from = now - 30 * 86400; break;
        case 4: from = std::max<uint32_t>(1, adsbx::hist::earliest()); break;
        default: break;
        }
        const uint32_t len = to - from;
        adsbx::ReportInput in;
        in.from = from; in.to = to;
        in.haveRef = refOn_; in.refLat = lat_; in.refLon = lon_;   // view() holds mu_ already
        const bool before = repRange_ != 4 && from > len;
        repThread_ = std::thread([this, in, before, from, len]() mutable {
            in.visits = adsbx::hist::loadVisits(in.from, in.to);
            in.firstSeen = adsbx::hist::firstSeenAll();
            in.lookup = [](uint32_t icao, adsbx::DbInfo& d) { return adsbx::db::lookup(icao, d); };
            in.country = [](uint32_t icao, std::string& iso, std::string& name) { const auto c = dect2::adsbCountry(icao); iso = c.iso ? c.iso : ""; name = countryDe(c.iso, c.name); };
            const uint32_t f = in.from, t = in.to;
            in.eachRec = [f, t](const std::function<void(const adsbx::HistRec&)>& cb) { adsbx::hist::forEach(f, t, cb); };
            if (before) in.eachRecBefore = [from, len](const std::function<void(const adsbx::HistRec&)>& cb) { adsbx::hist::forEach(from - len, from - 1, cb); };
            auto r = std::make_shared<adsbx::Report>(adsbx::makeReport(in));
            std::lock_guard<std::mutex> lk(histMu_);
            report_ = r;
            repBusy_.store(false);
        });
    }
    // a bar chart: values with labels under every n-th bar; the value of the bar under the pointer as tooltip
    static void bars(const char* id, const std::vector<float>& v, const std::vector<std::string>& labels, int labelEvery, ImVec2 size, ImU32 c, const char* unit) {
        const ImVec2 p = ImGui::GetCursorScreenPos();
        ImGui::InvisibleButton(id, size);
        const bool hov = ImGui::IsItemHovered();
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const float lh = ImGui::GetTextLineHeight(), h = size.y - lh - 4;
        float mx = 1;
        for (float x : v) mx = std::max(mx, x);
        dl->AddLine(ImVec2(p.x, p.y + h), ImVec2(p.x + size.x, p.y + h), col::border);
        const float bw = size.x / std::max<size_t>(1, v.size());
        for (size_t i = 0; i < v.size(); i++) {
            const float x0 = p.x + i * bw + bw * 0.15f, x1 = p.x + (i + 1) * bw - bw * 0.15f, y0 = p.y + h - h * v[i] / mx;
            const bool on = hov && ImGui::GetIO().MousePos.x >= p.x + i * bw && ImGui::GetIO().MousePos.x < p.x + (i + 1) * bw;
            dl->AddRectFilled(ImVec2(x0, y0), ImVec2(x1, p.y + h), on ? col::text : c, 2);
            if (labelEvery > 0 && i % (size_t)labelEvery == 0 && i < labels.size()) dl->AddText(ImVec2(x0, p.y + h + 2), col::faint, labels[i].c_str());
            if (on) ImGui::SetTooltip("%s: %.1f %s", i < labels.size() ? labels[i].c_str() : "", v[i], unit);
        }
        char t[32]; std::snprintf(t, sizeof t, "%.0f", mx);
        dl->AddText(ImVec2(p.x + 2, p.y), col::faint, t);
    }
    void reportTab(float h) {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        static const char* const ranges[] = {"heute", "gestern", "letzte 7 Tage", "letzte 30 Tage", "alles"};
        ImGui::SetNextItemWidth(150 * dpi);
        bool again = ImGui::Combo("##rep", &repRange_, ranges, 5);
        ImGui::SameLine();
        again |= ImGui::SmallButton("neu berechnen");
        std::shared_ptr<adsbx::Report> r;
        { std::lock_guard<std::mutex> lk(histMu_); r = report_; }
        if (again || (!r && !repBusy_.load())) startReport();
        ImGui::SameLine();
        if (repBusy_.load()) ImGui::TextColored(col::v(col::dim), "rechnet …");
        else if (r) ImGui::TextColored(col::v(col::dim), "%s – %s", when(r->from).c_str(), when(r->to).c_str());
        if (!adsbx::hist::on()) hint("Der Verlauf wird nicht aufgezeichnet (Einstellungen unten) – ohne ihn gibt es nichts auszuwerten.");
        if (!r) return;
        if (!ImGui::BeginTabBar("##reptabs")) return;
        const float ih = ImGui::GetContentRegionAvail().y - ImGui::GetFrameHeightWithSpacing();
        auto tab = [&](int i, const char* name) {
            const bool open = ImGui::BeginTabItem(name, nullptr, repTabReq_ == i ? ImGuiTabItemFlags_SetSelected : 0);
            if (open && repTab_ != i) { repTab_ = i; dirty_ = true; }
            return open;
        };
        if (tab(0, "Statistik")) { statsView(*r, ih); ImGui::EndTabItem(); }
        if (tab(1, "Logbuch")) { logView(*r, ih); ImGui::EndTabItem(); }
        if (tab(2, "Top-Listen")) { topView(*r, ih); ImGui::EndTabItem(); }
        if (tab(3, "Antenne")) { antennaView(*r, ih); ImGui::EndTabItem(); }
        repTabReq_ = -1;
        ImGui::EndTabBar();
        (void)h;
    }
    void statsView(const adsbx::Report& r, float h) {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        ImGui::BeginChild("##stats", ImVec2(-1, h));
        // the numbers
        const struct { const char* k; std::string v; } kpi[] = {{"Flugzeuge", std::to_string(r.aircraft)}, {"Sichtungen", std::to_string(r.visits)},
                                                                {"Positionen", std::to_string(r.positions)}, {"Militär", std::to_string(r.military)},
                                                                {"zum ersten Mal", std::to_string(r.newCount)}};
        const float cw = (ImGui::GetContentRegionAvail().x - 4 * 10 * dpi) / 5;
        for (int i = 0; i < 5; i++) {
            if (i) ImGui::SameLine(0, 10 * dpi);
            const ImVec2 p = ImGui::GetCursorScreenPos();
            ImGui::Dummy(ImVec2(cw, 58 * dpi));
            ImDrawList* dl = ImGui::GetWindowDrawList();
            dl->AddRectFilled(p, ImVec2(p.x + cw, p.y + 58 * dpi), col::cardHi, 8 * dpi);
            dl->AddText(ImVec2(p.x + 12 * dpi, p.y + 8 * dpi), col::dim, kpi[i].k);
            ImGui::PushFont(fonts().mono, ImGui::GetStyle().FontSizeBase * 1.4f);
            dl->AddText(ImVec2(p.x + 12 * dpi, p.y + 26 * dpi), col::text, kpi[i].v.c_str());
            ImGui::PopFont();
        }
        ImGui::Spacing();
        // records
        ImGui::PushFont(fonts().bold, 0.f); ImGui::TextUnformatted("Rekorde"); ImGui::PopFont();
        if (r.farKm > 0) ImGui::Text("weitestes Flugzeug:  %.0f km  ·  %s  ·  %s", r.farKm, r.farWho.c_str(), when(r.farT).c_str());
        else hint("weitestes Flugzeug: braucht den eigenen Standort (Einstellungen).");
        if (r.highFt > adsbx::kHistGround) ImGui::Text("höchstes:  %d ft = %d m  ·  %s  ·  %s", r.highFt, (int)std::lround(r.highFt * 0.3048), r.highWho.c_str(), when(r.highT).c_str());
        if (r.busiestDayN > 0 && r.perDay.size() > 1) ImGui::Text("meiste an einem Tag:  %d Flugzeuge am %s", r.busiestDayN, when(r.busiestDay).substr(0, 6).c_str());
        ImGui::Spacing();
        // per hour of the day
        ImGui::PushFont(fonts().bold, 0.f); ImGui::TextUnformatted(r.perDay.size() > 1 ? "Flugzeuge je Stunde (Mittel über die Tage)" : "Flugzeuge je Stunde"); ImGui::PopFont();
        std::vector<float> hv(r.perHour.begin(), r.perHour.end());
        std::vector<std::string> hl;
        for (int i = 0; i < 24; i++) hl.push_back(std::to_string(i));
        bars("##ph", hv, hl, 3, ImVec2(ImGui::GetContentRegionAvail().x, 130 * dpi), col::sigIq, "Flugzeuge");
        if (r.perDay.size() > 1) {
            ImGui::Spacing();
            ImGui::PushFont(fonts().bold, 0.f); ImGui::TextUnformatted("Flugzeuge je Tag"); ImGui::PopFont();
            std::vector<float> dv;
            std::vector<std::string> dlab;
            for (auto& [d, n] : r.perDay) { dv.push_back((float)n); dlab.push_back(when(d).substr(0, 6)); }
            bars("##pd", dv, dlab, std::max(1, (int)dv.size() / 8), ImVec2(ImGui::GetContentRegionAvail().x, 130 * dpi), col::sigAudio, "Flugzeuge");
        }
        ImGui::EndChild();
    }
    void logView(const adsbx::Report& r, float h) {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        ImGui::SetNextItemWidth(220 * dpi);
        ImGui::InputTextWithHint("##logq", "Suche: Rufzeichen, Kennzeichen, Typ, Betreiber", logSearch_, sizeof logSearch_);
        ImGui::SameLine();
        if (ImGui::SmallButton("als CSV speichern")) {
            std::string s = "Adresse;Rufzeichen;Kennzeichen;Typ;Typname;Betreiber;Land;Militaer;erstmals;zuletzt;Besuche;naechste_km;hoechste_ft;Signal_dBFS\n";
            for (const auto& L : r.log) {
                char b[512];
                std::snprintf(b, sizeof b, "%06X;%s;%s;%s;%s;%s;%s;%s;%s;%s;%d;%s;%s;%.1f\n", L.icao & 0xFFFFFF, csvQ(L.call).c_str(), csvQ(L.reg).c_str(), csvQ(L.type).c_str(),
                              csvQ(L.desc).c_str(), csvQ(L.owner).c_str(), csvQ(L.country).c_str(), L.mil ? "ja" : "", when(L.first).c_str(), when(L.last).c_str(), L.visits,
                              L.minKm >= 0 ? std::to_string((int)std::lround(L.minKm)).c_str() : "", L.maxAlt > adsbx::kHistGround ? std::to_string(L.maxAlt).c_str() : "", L.bestDb);
                s += b;
            }
            std::lock_guard<std::mutex> lb(baseMu_);
            saved_ = saveDecoderText(s, "ADS-B_Logbuch", "csv");
        }
        std::string q = logSearch_;
        for (char& c : q) c = (char)std::toupper((unsigned char)c);
        const ImGuiTableFlags fl = ImGuiTableFlags_ScrollY | ImGuiTableFlags_ScrollX | ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_Resizable |
                                   ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_Sortable;
        if (!ImGui::BeginTable("##log", 12, fl, ImVec2(-1, h - ImGui::GetFrameHeightWithSpacing()))) return;
        for (const char* c : {"Land", "Adresse", "Rufzeichen", "Kennzeichen", "Typ", "Betreiber", "erstmals", "zuletzt", "Besuche", "nächste", "höchste", "Signal"})
            ImGui::TableSetupColumn(c, std::string(c) == "Land" ? ImGuiTableColumnFlags_NoSort : 0);
        ImGui::TableSetupScrollFreeze(0, 1);
        ImGui::TableHeadersRow();
        std::vector<const adsbx::LogRow*> rows;
        for (const auto& L : r.log) {
            if (!q.empty()) {
                char hx[8]; std::snprintf(hx, sizeof hx, "%06X", L.icao & 0xFFFFFF);
                std::string hay = std::string(hx) + "|" + L.call + "|" + L.reg + "|" + L.type + "|" + L.desc + "|" + L.owner + "|" + L.country;
                for (char& c : hay) c = (char)std::toupper((unsigned char)c);
                if (hay.find(q) == std::string::npos) continue;
            }
            rows.push_back(&L);
        }
        if (ImGuiTableSortSpecs* ss = ImGui::TableGetSortSpecs(); ss && ss->SpecsCount > 0) {
            const int c = ss->Specs[0].ColumnIndex;
            const bool desc = ss->Specs[0].SortDirection == ImGuiSortDirection_Descending;
            std::stable_sort(rows.begin(), rows.end(), [&](auto* a, auto* b) {
                auto cmp = [&](auto x, auto y) { return desc ? x > y : x < y; };
                switch (c) {
                case 1: return cmp(a->icao & 0xFFFFFF, b->icao & 0xFFFFFF);
                case 2: return cmp(a->call, b->call);
                case 3: return cmp(a->reg, b->reg);
                case 4: return cmp(a->type, b->type);
                case 5: return cmp(a->owner, b->owner);
                case 6: return cmp(a->first, b->first);
                case 7: return cmp(a->last, b->last);
                case 8: return cmp(a->visits, b->visits);
                case 9: return cmp(a->minKm < 0 ? 1e9f : a->minKm, b->minKm < 0 ? 1e9f : b->minKm);
                case 10: return cmp(a->maxAlt, b->maxAlt);
                case 11: return cmp(a->bestDb, b->bestDb);
                default: return false;
                }
            });
        }
        ImGuiListClipper clip;
        clip.Begin((int)rows.size());
        const float fh = ImGui::GetTextLineHeight() * 0.78f;
        while (clip.Step())
            for (int i = clip.DisplayStart; i < clip.DisplayEnd; i++) {
                const auto& L = *rows[(size_t)i];
                ImGui::TableNextRow();
                ImGui::TableNextColumn(); adsbx::flagItem(L.iso.c_str(), L.country, fh);
                ImGui::TableNextColumn(); ImGui::TextColored(col::v(L.mil ? col::rgb(240, 150, 130) : col::text), "%06X%s", L.icao & 0xFFFFFF, L.mil ? "  MIL" : "");
                ImGui::TableNextColumn(); ImGui::TextUnformatted(L.call.empty() ? "–" : L.call.c_str());
                ImGui::TableNextColumn(); ImGui::TextUnformatted(L.reg.empty() ? "–" : L.reg.c_str());
                ImGui::TableNextColumn(); ImGui::TextUnformatted(L.type.empty() ? "–" : L.type.c_str());
                if (!L.desc.empty() && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", L.desc.c_str());
                ImGui::TableNextColumn(); ImGui::TextUnformatted(L.owner.empty() ? "–" : L.owner.c_str());
                ImGui::TableNextColumn(); ImGui::TextUnformatted(when(L.first).c_str());
                ImGui::TableNextColumn(); ImGui::TextUnformatted(when(L.last).c_str());
                ImGui::TableNextColumn(); ImGui::Text("%d", L.visits);
                ImGui::TableNextColumn(); if (L.minKm >= 0) ImGui::Text("%.0f km", L.minKm); else ImGui::TextUnformatted("–");
                ImGui::TableNextColumn();
                if (L.maxAlt > adsbx::kHistGround) ImGui::TextColored(col::v(altColour(true, L.maxAlt, false)), "%d m", (int)std::lround(L.maxAlt * 0.3048)); else ImGui::TextUnformatted("–");
                ImGui::TableNextColumn(); if (L.bestDb > -98) ImGui::Text("%.0f dBFS", L.bestDb); else ImGui::TextUnformatted("–");
            }
        ImGui::EndTable();
    }
    void topView(const adsbx::Report& r, float h) {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        ImGui::BeginChild("##tops", ImVec2(-1, h));
        const float colW = (ImGui::GetContentRegionAvail().x - 16 * dpi) / 2;
        auto list = [&](const char* title, const std::vector<adsbx::TopEntry>& v, bool flags, const char* empty) {
            ImGui::BeginGroup();
            ImGui::PushFont(fonts().bold, 0.f); ImGui::TextUnformatted(title); ImGui::PopFont();
            if (v.empty()) { ImGui::PushStyleColor(ImGuiCol_Text, col::faint); ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + colW); ImGui::TextWrapped("%s", empty); ImGui::PopTextWrapPos(); ImGui::PopStyleColor(); }
            const int mx = v.empty() ? 1 : v.front().n;
            for (size_t i = 0; i < std::min<size_t>(v.size(), 12); i++) {
                const ImVec2 p = ImGui::GetCursorScreenPos();
                const float lh = ImGui::GetTextLineHeightWithSpacing();
                ImGui::Dummy(ImVec2(colW, lh));
                ImDrawList* dl = ImGui::GetWindowDrawList();
                dl->AddRectFilled(ImVec2(p.x, p.y + 2), ImVec2(p.x + colW * 0.98f * v[i].n / mx, p.y + lh - 2), col::rgb(140, 126, 255, 45), 3);
                float x = p.x + 6 * dpi;
                if (flags && adsbx::drawFlag(dl, ImVec2(x, p.y + lh * 0.22f), lh * 0.56f, v[i].iso.c_str())) x += lh * 0.56f * 4 / 3 + 6 * dpi;
                dl->AddText(ImVec2(x, p.y + 2), col::text, v[i].label.c_str());
                char n[16]; std::snprintf(n, sizeof n, "%d", v[i].n);
                dl->AddText(ImVec2(p.x + colW - ImGui::CalcTextSize(n).x - 6 * dpi, p.y + 2), col::dim, n);
            }
            ImGui::EndGroup();
        };
        list("Typen", r.types, false, "Braucht die Flugzeug-Datenbank (Einstellungen).");
        ImGui::SameLine(0, 16 * dpi);
        list("Fluggesellschaften (nach Rufzeichen)", r.airlines, false, "–");
        ImGui::Spacing();
        list("Länder", r.countries, true, "–");
        ImGui::SameLine(0, 16 * dpi);
        list("Betreiber (Datenbank)", r.owners, false, "Braucht die Flugzeug-Datenbank (Einstellungen).");
        ImGui::Spacing();
        auto rows = [&](const char* title, const std::vector<adsbx::LogRow>& v, const char* empty) {
            ImGui::BeginGroup();
            ImGui::PushFont(fonts().bold, 0.f); ImGui::Text("%s (%zu)", title, v.size()); ImGui::PopFont();
            if (v.empty()) { ImGui::PushStyleColor(ImGuiCol_Text, col::faint); ImGui::TextUnformatted(empty); ImGui::PopStyleColor(); }
            const float fh = ImGui::GetTextLineHeight() * 0.78f;
            for (size_t i = 0; i < std::min<size_t>(v.size(), 15); i++) {
                const auto& L = v[i];
                adsbx::flagItem(L.iso.c_str(), L.country, fh);
                ImGui::SameLine();
                char hx[8]; std::snprintf(hx, sizeof hx, "%06X", L.icao & 0xFFFFFF);
                ImGui::Text("%-9s %-8s %-5s %s", L.call.empty() ? hx : L.call.c_str(), L.reg.c_str(), L.type.c_str(), when(L.first).c_str());
                if (ImGui::IsItemHovered() && (!L.desc.empty() || !L.owner.empty())) ImGui::SetTooltip("%s\n%s", L.desc.c_str(), L.owner.c_str());
            }
            ImGui::EndGroup();
        };
        ImGui::BeginGroup(); ImGui::PushItemWidth(colW);
        rows("Zum ersten Mal gesehen", r.newRows, "keines in diesem Zeitraum");
        ImGui::PopItemWidth(); ImGui::EndGroup();
        ImGui::SameLine(colW + 16 * dpi);
        rows("Militär", r.militaryRows, "keines in diesem Zeitraum");
        ImGui::EndChild();
    }
    void antennaView(const adsbx::Report& r, float h) {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        if (!r.haveRef) { hint("Der Antennen-Check braucht den eigenen Standort (Einstellungen unten): dann zählt jede Position nach Richtung, Höhe und Entfernung."); return; }
        static const char* const bandNames[] = {"alle Höhen", "unter 3000 m", "3000–6000 m", "6000–9000 m", "9000–12000 m", "über 12000 m"};
        ImGui::SetNextItemWidth(160 * dpi);
        ImGui::Combo("##band", &repBand_, bandNames, 6);
        ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
        ImGui::TextUnformatted(r.posBefore ? "weiß: dieser Zeitraum  ·  grau gestrichelt: der Zeitraum davor (gleich lang)" : "weiß: dieser Zeitraum (davor keine Daten zum Vergleich)");
        ImGui::PopStyleColor();
        const float* now = repBand_ == 0 ? r.sector[0] : r.band[0][repBand_ - 1];
        const float* bef = repBand_ == 0 ? r.sector[1] : r.band[1][repBand_ - 1];
        // the mean range and the area against before
        double sNow = 0, sBef = 0, aNow = 0, aBef = 0;
        int nNow = 0, nBef = 0;
        for (int i = 0; i < adsbx::kSectors; i++) {
            if (now[i] > 0) { sNow += now[i]; nNow++; aNow += now[i] * now[i]; }
            if (bef[i] > 0) { sBef += bef[i]; nBef++; aBef += bef[i] * bef[i]; }
        }
        if (nNow) {
            ImGui::Text("Reichweite im Mittel %.0f km über %d von 36 Richtungen", sNow / nNow, nNow);
            if (nBef && aBef > 0) {
                ImGui::SameLine();
                const double pct = (aNow / aBef - 1) * 100;
                ImGui::TextColored(col::v(pct >= 0 ? col::good : col::bad), "  ·  vorher %.0f km, Fläche %+.0f %%", sBef / nBef, pct);
            }
        } else hint("Noch keine Positionen in diesem Zeitraum.");
        const float avail = ImGui::GetContentRegionAvail().x, ph = h - ImGui::GetFrameHeightWithSpacing() * 2;
        const float plot = std::min(ph, avail * 0.48f);
        const ImVec2 p0 = ImGui::GetCursorScreenPos();
        ImGui::Dummy(ImVec2(plot, plot));
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImVec2 c(p0.x + plot * 0.5f, p0.y + plot * 0.5f);
        const float R = plot * 0.5f - 16 * dpi;
        float maxKm = 50;
        for (int i = 0; i < adsbx::kSectors; i++) maxKm = std::max({maxKm, now[i], bef[i]});
        const float step = maxKm > 300 ? 100.f : maxKm > 120 ? 50.f : 25.f, outer = std::ceil(maxKm / step) * step;
        dl->AddCircleFilled(c, R, col::rgb(22, 23, 27));
        char b[32];
        for (float km = step; km <= outer + 1; km += step) {
            dl->AddCircle(c, R * km / outer, col::rgb(55, 58, 66), 96, 1.f);
            std::snprintf(b, sizeof b, "%.0f km", km);
            dl->AddText(ImVec2(c.x + 4, c.y + R * km / outer - ImGui::GetTextLineHeight()), col::faint, b);
        }
        const char* nesw[4] = {"N", "O", "S", "W"};
        for (int i = 0; i < 4; i++) { const float a = i * 1.5707963f; const ImVec2 ts = ImGui::CalcTextSize(nesw[i]); dl->AddText(ImVec2(c.x + std::sin(a) * (R + 9 * dpi) - ts.x / 2, c.y - std::cos(a) * (R + 9 * dpi) - ts.y / 2), col::dim, nesw[i]); }
        auto shape = [&](const float* v, ImU32 cl, bool dashed, bool fill) {
            ImVec2 pts[adsbx::kSectors + 1];
            for (int i = 0; i < adsbx::kSectors; i++) {
                const float a = (i + 0.5f) * 10.f * 3.14159265f / 180.f, rr = R * std::min(1.f, v[i] / outer);
                pts[i] = ImVec2(c.x + std::sin(a) * rr, c.y - std::cos(a) * rr);
            }
            pts[adsbx::kSectors] = pts[0];
            if (fill) for (int i = 0; i < adsbx::kSectors; i++) dl->AddTriangleFilled(c, pts[i], pts[i + 1], col::rgb(140, 126, 255, 40));
            if (!dashed) dl->AddPolyline(pts, adsbx::kSectors + 1, cl, 0, 2.f * dpi);
            else for (int i = 0; i < adsbx::kSectors; i++) {
                const ImVec2 a = pts[i], m(a.x + (pts[i + 1].x - a.x) * 0.55f, a.y + (pts[i + 1].y - a.y) * 0.55f);
                dl->AddLine(a, m, cl, 1.5f * dpi);
            }
        };
        if (r.posBefore) shape(bef, col::rgb(150, 154, 162), true, false);
        shape(now, col::rgb(255, 255, 255), false, true);
        dl->AddCircleFilled(c, 3 * dpi, col::accent);
        // signal over distance
        ImGui::SameLine(0, 18 * dpi);
        ImGui::BeginGroup();
        ImGui::PushFont(fonts().bold, 0.f); ImGui::TextUnformatted("Signal über Entfernung"); ImGui::PopFont();
        const float gw = avail - plot - 18 * dpi, gh = plot - ImGui::GetTextLineHeightWithSpacing() * 3;
        const ImVec2 g0 = ImGui::GetCursorScreenPos();
        ImGui::Dummy(ImVec2(gw, gh));
        const ImVec2 g1(g0.x + gw, g0.y + gh);
        dl->AddRectFilled(g0, g1, col::rgb(22, 23, 27));
        int last = 0, mxc = 1;
        for (int d = 0; d < adsbx::kDistBins; d++) for (int l = 0; l < adsbx::kLevelBins; l++) { const int n = r.scatter[(size_t)d * adsbx::kLevelBins + l]; if (n) { last = std::max(last, d); mxc = std::max(mxc, n); } }
        const int nd = std::max(5, last + 2);
        const float cw = gw / nd, chh = gh / adsbx::kLevelBins;
        for (int d = 0; d < nd && d < adsbx::kDistBins; d++)
            for (int l = 0; l < adsbx::kLevelBins; l++) {
                const int n = r.scatter[(size_t)d * adsbx::kLevelBins + l];
                if (!n) continue;
                const float t = std::log((float)n + 1) / std::log((float)mxc + 1);
                dl->AddRectFilled(ImVec2(g0.x + d * cw, g1.y - (l + 1) * chh), ImVec2(g0.x + (d + 1) * cw, g1.y - l * chh), col::rgb(140, 126, 255, (int)(40 + 200 * t)));
            }
        std::vector<ImVec2> mean;
        for (int d = 0; d < nd && d < adsbx::kDistBins; d++) if (r.meanN[(size_t)d] >= 5) mean.push_back(ImVec2(g0.x + (d + 0.5f) * cw, g1.y - (r.meanDb[(size_t)d] + 50.f) * chh));
        if (mean.size() > 1) dl->AddPolyline(mean.data(), (int)mean.size(), col::rgb(250, 204, 21), 0, 2.f * dpi);
        for (int db = -40; db <= 0; db += 10) { std::snprintf(b, sizeof b, "%d", db); dl->AddText(ImVec2(g0.x + 3, g1.y - (db + 50.f) * chh - ImGui::GetTextLineHeight() * 0.5f), col::faint, b); }
        for (int km = 0; km <= nd * 10; km += nd > 20 ? 100 : 50) { std::snprintf(b, sizeof b, "%d km", km); dl->AddText(ImVec2(g0.x + km / 10.f * cw, g1.y + 2), col::faint, b); }
        ImGui::Dummy(ImVec2(1, ImGui::GetTextLineHeight()));
        ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
        ImGui::PushTextWrapPos(ImGui::GetCursorPosX() + gw);
        ImGui::TextWrapped("dBFS über km, gelb der Mittelwert. Fällt die gelbe Linie schon nah steil ab, ist die Verstärkung zu niedrig oder die Antenne schwach; "
                           "liegen nahe Flugzeuge oben am Rand (über −3 dBFS), ist die Verstärkung zu hoch.");
        ImGui::PopTextWrapPos();
        ImGui::PopStyleColor();
        ImGui::EndGroup();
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
        const adsbx::DbInfo* d = info(a.icao);
        const std::string reg = d && !d->reg.empty() ? d->reg : dect2::adsbAlgorithmicRegistration(icao);
        const bool mil = adsbx::isMilitary(a.icao, d);
        if (d && !d->desc.empty()) { ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextWrapped("%s%s", d->desc.c_str(), d->year.empty() ? "" : (", Baujahr " + d->year).c_str()); ImGui::PopStyleColor(); }
        if (mil || (d && (d->pia || d->ladd || d->interesting))) {
            std::string m = mil ? "Militär" : "";
            if (d && d->pia) m += std::string(m.empty() ? "" : " · ") + "PIA (Adresse verschleiert)";
            if (d && d->ladd) m += std::string(m.empty() ? "" : " · ") + "LADD (Halter will nicht angezeigt werden)";
            if (d && d->interesting && !mil) m += std::string(m.empty() ? "" : " · ") + "besonderes Flugzeug";
            ImGui::TextColored(col::v(col::rgb(240, 150, 130)), "%s", m.c_str());
        }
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
        {
            ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextUnformatted("Land"); ImGui::PopStyleColor();
            ImGui::SameLine(125 * ImGui::GetStyle().FontScaleDpi);
            const std::string cn = countryDe(ctry.iso, ctry.name);
            if (adsbx::hasFlag(ctry.iso)) { adsbx::flagItem(ctry.iso, cn, ImGui::GetTextLineHeight() * 0.85f); ImGui::SameLine(); }
            ImGui::TextUnformatted(cn.c_str());
        }
        row("Kennzeichen", reg.empty() ? std::string() : reg + (d && !d->reg.empty() ? "" : " (aus der Adresse)"));
        if (d && !d->type.empty()) row("Typ", d->type + "  ·  " + adsbx::kindDe(adsbx::kindOf(a.category, d->type)));
        if (d && !d->owner.empty()) row("Betreiber", d->owner);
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
        // the Pi universal receiver (Paket 10b): switch its one stick between ADS-B and 433 MHz
        if (pi::switchRow(piHost_)) ch = true;
        if (!piHost_.empty() && netList_.empty()) {
            ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * ImGui::GetStyle().FontScaleDpi);
            if (ImGui::SmallButton("Pi als Empfänger im Netz eintragen")) { netList_ = piHost_ + ":30005"; std::snprintf(netBuf_, sizeof netBuf_, "%s", netList_.c_str()); applyNet(); ch = true; }
        }
        // receivers on the network (a Raspberry Pi with readsb, dump1090, another computer): Beast on port 30005 or SBS on 30003
        ui::label("Empfänger im Netz");
        ImGui::SetNextItemWidth(-1);
        if (ImGui::InputTextWithHint("##net", "raspberrypi.local:30005", netBuf_, sizeof netBuf_, ImGuiInputTextFlags_EnterReturnsTrue) || ImGui::IsItemDeactivatedAfterEdit()) {
            netList_ = netBuf_;
            applyNet();
            ch = true;
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("Adresse:Port, mehrere durch Komma. Beast (readsb/dump1090 Port 30005) oder SBS (Port 30003).");
        ui::label("auch außerhalb des Heimnetzes");
        if (ui::toggle("##netany", &netAny_)) { applyNet(); ch = true; }
        ImGui::SameLine(); ui::help("Aus Sicherheitsgründen verbindet sich Signalwerk sonst nur mit Adressen im eigenen Netz (192.168.x.x, *.local …).");
        for (size_t i = 1; i < tel_.sources.size(); i++) {
            const auto& so = tel_.sources[i];
            const ImU32 c = so.state == 1 ? col::good : so.error.empty() ? col::warn : col::bad;
            ImGui::TextColored(col::v(c), "●");
            ImGui::SameLine();
            if (so.state == 1) ImGui::Text("%s  ·  %s  ·  %llu Nachrichten  ·  %u Flugzeuge", so.name.c_str(), so.format.empty() ? "verbunden" : so.format.c_str(), (unsigned long long)so.msgs, so.aircraft);
            else ImGui::Text("%s  ·  %s", so.name.c_str(), so.error.empty() ? "verbindet …" : so.error.c_str());
        }
        ui::label("Flugzeug-Datenbank");
        ImGui::BeginDisabled(adsbx::db::busy());
        if (ImGui::Button(adsbx::db::count() ? "aktualisieren" : "laden (≈ 9 MB)")) adsbx::db::downloadAsync();
        ImGui::EndDisabled();
        ImGui::SameLine(); ui::help("Kennzeichen, Typ, Typname, Betreiber und Militär-Kennung zur Adresse: die Datenbank von tar1090 (Mictronics), "
                                    "einmal von GitHub geladen und auf diesem Rechner gespeichert. Danach geht alles ohne Internet.");
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
        ImGui::TextWrapped("%s", adsbx::db::state().c_str());
        ImGui::PopStyleColor();
        ui::label("Verlauf aufzeichnen");
        bool hon = adsbx::hist::on();
        if (ui::toggle("##hist", &hon)) { adsbx::hist::setOn(hon); histOn_ = hon; ch = true; }
        ImGui::SameLine(); ui::help("Jede bestätigte Position wird mitgeschrieben (je Flugzeug höchstens alle 10 s), eine Datei pro Tag im Ordner ADS-B-Verlauf. "
                                    "Damit gehen Wiedergabe und Heatmap im Reiter „Verlauf“. Etwa 5–10 MB pro Tag.");
        if (dirty_) { dirty_ = false; ch = true; }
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
        v.push_back({"spalten", [this] { return std::to_string(cols_); }, [this](const std::string& x) { try { cols_ = (uint32_t)std::stoul(x); colsApplied_ = false; } catch (...) {} }});
        v.push_back(fieldBool("karte_dunkel", dimMap_));
        v.push_back(fieldBool("nur_militaer", onlyMil_));
        v.push_back(fieldBool("nur_position", onlyPos_));
        v.push_back(fieldInt("hoehe_von", altMin_, 0, 50000));
        v.push_back(fieldInt("hoehe_bis", altMax_, 0, 50000));
        v.push_back(fieldBool("verlauf", histOn_));
        v.push_back(fieldInt("verlauf_ansicht", histMode_, 0, 1));
        v.push_back(fieldInt("verlauf_zeitraum", histRange_, 0, 5));
        v.push_back(fieldInt("auswertung_zeitraum", repRange_, 0, 4));
        v.push_back(fieldString("netz_empfaenger", netList_));
        v.push_back(fieldString("pi_adresse", piHost_));
        v.push_back(fieldBool("netz_ueberall", netAny_));
        v.push_back({"auswertung_reiter", [this] { return std::to_string(repTab_); }, [this](const std::string& x) { try { repTab_ = repTabReq_ = std::clamp(std::stoi(x), 0, 3); } catch (...) {} }});
        return v;
    }
    void applySettings() override {
        refReq_.store(true); map::setOnline(online_); mapCentred_ = false; adsbx::hist::setOn(histOn_);
        std::snprintf(netBuf_, sizeof netBuf_, "%s", netList_.c_str());
        applyNet();
    }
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
    // paket 9b (tar1090)
    std::unordered_map<uint32_t, adsbx::DbInfo> dbCache_;
    int dbCount_ = -1;
    char search_[48] = {};
    int altMin_ = 0, altMax_ = 50000;
    bool onlyMil_ = false, onlyPos_ = false, dimMap_ = false, histOn_ = true, dirty_ = false, colsApplied_ = false;
    uint32_t cols_ = 0xFFFFFFFFu & ~((1u << CPos) | (1u << CDesc) | (1u << CTrack)) & ((1u << CCount) - 1);
    // history
    std::mutex histMu_;
    std::thread histThread_;
    std::atomic<bool> histLoading_{false};
    bool histLoaded_ = false, playing_ = false, histViewSet_ = false;
    std::vector<adsbx::HistRec> hrec_;
    std::unordered_map<uint32_t, std::vector<int>> hby_;
    uint32_t hFrom_ = 0, hTo_ = 0;
    double playT_ = 0;
    int histRange_ = 2, histMode_ = 0, speedIdx_ = 1;
    map::View histView_;
    std::string heatKey_;
    std::vector<int> heat_;
    int heatMax_ = 1;
    // evaluations
    std::thread repThread_;
    std::atomic<bool> repBusy_{false};
    std::shared_ptr<adsbx::Report> report_;
    int repRange_ = 0, repBand_ = 0, repTab_ = 0, repTabReq_ = 0;
    bool wideTab_ = false;
    // receivers on the network
    std::string netList_, piHost_;
    char netBuf_[256] = {};
    bool netAny_ = false;
    std::thread netTh_;
    std::atomic<bool> netQuit_{false};
    char logSearch_[48] = {};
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

// Inland AIS (CCNR, DAC 200 FI 10): what the Rhine barges send besides the normal AIS
struct InlandData { std::string eni, typeDe; float lengthM = 0, beamM = 0, draughtM = 0; int loaded = -1, cones = -1; };
float leadingNum(const std::string& s) { return (float)std::atof(s.c_str()); }
bool inlandFrom(const dect2::AisAppRecord& r, InlandData& d) {
    if (r.dac != 200 || r.fi != 10) return false;
    for (const auto& f : r.fields) {
        if (f.key == "ENI") d.eni = f.value;
        else if (f.key == "Length") d.lengthM = leadingNum(f.value);
        else if (f.key == "Beam") d.beamM = leadingNum(f.value);
        else if (f.key == "Draught") d.draughtM = leadingNum(f.value);
        else if (f.key == "Load") d.loaded = f.value == "loaded" ? 1 : f.value == "unloaded" ? 0 : -1;
        else if (f.key == "Hazard") d.cones = f.value.empty() ? -1 : f.value[0] >= '0' && f.value[0] <= '3' ? f.value[0] - '0' : f.value == "B-flag" ? 4 : -1;
        else if (f.key == "Ship type") {
            const size_t o = f.value.rfind('(');
            const int code = o == std::string::npos ? 0 : std::atoi(f.value.c_str() + o + 1);
            d.typeDe = aislog::eriDe(code);
            if (d.typeDe.empty() && code) d.typeDe = "ERI-Typ " + std::to_string(code);
        }
    }
    return true;
}
std::string conesDe(int c) { return c == 0 ? "kein Gefahrgut" : c == 1 ? "1 blauer Kegel" : c == 2 || c == 3 ? std::to_string(c) + " blaue Kegel" : c == 4 ? "B-Flagge" : "–"; }

class AisModule : public ChannelDecoder {
public:
    AisModule() : ChannelDecoder(162.0e6) {}
    ~AisModule() override {
        quit_ = true;
        if (gaugeTh_.joinable()) gaugeTh_.join();
        if (repTh_.joinable()) repTh_.join();
        stopWorker();
        aislog::closeAll((int64_t)std::time(nullptr));
    }
    const char* typeId() const override { return "ais"; }
    const char* fileTag() const override { return "AIS"; }
    void configure(double rate) override { rx_.configure(rate); }
    void setOffset(double off, double centre) override { rx_.setCenterHz(centre); rx_.setSignalOffset(off); }
    double guard() const override { return 50000; }
    double markHalf() const override { return 37500; }
    double sdrCentre() const override { return freq_.load(); }   // between the two channels: neither sits on the spike
    void feedChannel(const cf32* x, size_t n) override { if (clearReq_.exchange(false)) rx_.clearResults(); rx_.feed(x, n); }
    void poll() override {
        dect2::AisTelemetry t;
        if (!rx_.telemetry(t, seq_)) return;
        seq_ = t.seq;
        std::map<uint32_t, InlandData> inl;
        for (const auto& r : t.apps) { InlandData d; if (inlandFrom(r, d)) inl[r.mmsi] = d; }
        t.recent.clear(); t.apps.clear();
        const int64_t now = (int64_t)std::time(nullptr);
        std::lock_guard<std::mutex> lk(mu_);
        for (auto& kv : inl) inland_[kv.first] = kv.second;
        // the logbook: every station with a new message
        if (logOn_.load())
            for (const auto& v : t.vessels) {
                if (v.cls == dect2::AIS_CLASS_BASE || v.cls == dect2::AIS_CLASS_ATON) continue;
                uint32_t& seen = msgs_[v.mmsi];
                if (v.messages == seen) continue;
                seen = v.messages;
                aislog::Obs o;
                o.mmsi = v.mmsi; o.name = v.name; o.callsign = v.callsign; o.sogKn = v.sog; o.cogDeg = v.cog; o.hasPos = v.hasPos; o.lat = v.lat; o.lon = v.lon;
                o.type = shipTypeDe(v.shipType, v.cls); o.draughtM = v.draughtM;
                if (v.dimA + v.dimB > 0) o.lengthM = (float)(v.dimA + v.dimB);
                auto it = inland_.find(v.mmsi);
                if (it != inland_.end()) {
                    const InlandData& d = it->second;
                    if (!d.typeDe.empty()) o.type = d.typeDe;
                    if (d.lengthM > 0) o.lengthM = d.lengthM;
                    if (d.draughtM > 0) o.draughtM = d.draughtM;
                    o.loaded = d.loaded; o.cones = d.cones; o.eni = d.eni;
                }
                aislog::update(now, o);
            }
        aislog::tick(now);
        tel_ = std::move(t);
    }
    // ------------------------------------------------ the view
    void view(float h) override {
        static const char* const tabs[] = {"Schiffe", "Rhein-Karte", "Logbuch", "Auswertung"};
        for (int i = 0; i < 4; i++) { if (i) ImGui::SameLine(); if (ImGui::RadioButton(tabs[i], tab_ == i)) { tab_ = i; if (i >= 2) startReport(); } }
        gaugeLine();
        h -= ImGui::GetFrameHeightWithSpacing();
        if (tab_ >= 2 && !repOnce_) { repOnce_ = true; startReport(); }
        if (tab_ == 1) { mapView(h); return; }
        if (tab_ == 2) { logView(h); return; }
        if (tab_ == 3) { reportView(h); return; }
        std::lock_guard<std::mutex> lk(mu_);
        char s[200];
        std::snprintf(s, sizeof s, "%s  ·  %u Stationen  ·  Kanal A %.0f, B %.0f Meldungen/min  ·  %llu gut, %llu fehlerhaft", tel_.state == 2 ? "empfängt" : tel_.state == 1 ? "Signal, keine gute Meldung" : "sucht",
                      tel_.vesselCount, tel_.burstsPerMin[0], tel_.burstsPerMin[1], (unsigned long long)tel_.blocksOk, (unsigned long long)tel_.blocksBad);
        statusLine(tel_.state == 2, s);
        if (beginTable("##ships", 12, h - ImGui::GetTextLineHeightWithSpacing() * 1.2f)) {
            for (const char* c : {"MMSI", "Name", "Art", "Länge", "Tiefgang", "Ladung", "Gefahrgut", "Status", "Fahrt", "Richtung", "Ziel", "zuletzt"}) ImGui::TableSetupColumn(c);
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableHeadersRow();
            for (const auto& v : tel_.vessels) {
                const Row r = row(v);
                ImGui::TableNextRow();
                auto cell = [](const std::string& t, ImU32 c = 0) { ImGui::TableNextColumn(); if (c) ImGui::PushStyleColor(ImGuiCol_Text, c); ImGui::TextUnformatted(t.empty() ? "–" : t.c_str()); if (c) ImGui::PopStyleColor(); };
                ImGui::TableNextColumn();
                if (ImGui::Selectable((std::to_string(v.mmsi) + "##s").c_str(), sel_ == v.mmsi, ImGuiSelectableFlags_SpanAllColumns)) sel_ = v.mmsi;
                cell(v.name); cell(r.type); cell(r.length); cell(r.draught); cell(r.load); cell(r.cones, r.conesN > 0 ? col::warn : 0);
                cell(navStatusDe(v.navStatus), v.navStatus == 14 ? col::bad : 0); cell(r.speed); cell(r.dir); cell(v.destination);
                cell("vor " + ago(v.ageSec), col::dim);
            }
            ImGui::EndTable();
        }
    }
    struct Row { std::string type, length, draught, load, cones, speed, dir, eni; int conesN = -1, loaded = -1; float lengthM = 0, draughtM = 0; };
    Row row(const dect2::AisVessel& v) const {   // under mu_
        Row r;
        r.type = shipTypeDe(v.shipType, v.cls);
        r.lengthM = v.dimA + v.dimB > 0 ? (float)(v.dimA + v.dimB) : 0;
        r.draughtM = v.draughtM;
        auto it = inland_.find(v.mmsi);
        if (it != inland_.end()) {
            const InlandData& d = it->second;
            if (!d.typeDe.empty()) r.type = d.typeDe;
            if (d.lengthM > 0) r.lengthM = d.lengthM;
            if (d.draughtM > 0) r.draughtM = d.draughtM;
            r.loaded = d.loaded; r.conesN = d.cones; r.eni = d.eni;
        }
        char b[48];
        if (r.lengthM > 0) { std::snprintf(b, sizeof b, "%.0f m", r.lengthM); r.length = b; }
        if (r.draughtM > 0) { std::snprintf(b, sizeof b, "%.2f m", r.draughtM); r.draught = b; for (char& c : r.draught) if (c == '.') c = ','; }
        r.load = r.loaded == 1 ? "beladen" : r.loaded == 0 ? "leer" : "";
        r.cones = r.conesN >= 0 ? conesDe(r.conesN) : "";
        if (v.sog >= 0) { std::snprintf(b, sizeof b, "%.1f km/h", v.sog * 1.852); r.speed = b; for (char& c : r.speed) if (c == '.') c = ','; }
        if (v.sog >= 1.0f && v.cog >= 0) { const int d = aislog::directionOf(v.cog, flow_); r.dir = d == 1 ? "zu Berg" : d == -1 ? "zu Tal" : "quer"; }
        return r;
    }

    // the Rhine map: ships as arrows, coloured by what they carry; click: details beside
    void mapView(float h) {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        std::lock_guard<std::mutex> lk(mu_);
        if (!mapCentred_) {
            mapCentred_ = true;
            if (homeOn_) { view_.lat = lat_; view_.lon = lon_; view_.zoom = 12; }
            else for (const auto& v : tel_.vessels) if (v.hasPos) { view_.lat = v.lat; view_.lon = v.lon; view_.zoom = 11; break; }
        }
        const float detW = 290 * dpi;
        const map::Result r = map::begin("##aismap", view_, ImVec2(std::max(120.f, ImGui::GetContentRegionAvail().x - detW - 8 * dpi), std::max(120.f, h)));
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const map::Proj& P = r.proj;
        if (homeOn_) { const ImVec2 c = P(lat_, lon_); dl->AddCircleFilled(c, 4.5f * dpi, col::rgb(46, 190, 160)); dl->AddCircle(c, 7.f * dpi, col::rgb(46, 190, 160), 0, 1.5f); }
        uint32_t near = 0;
        float nearD = 14 * dpi;
        for (const auto& v : tel_.vessels) {
            if (!v.hasPos) continue;
            const Row rw = row(v);
            const ImU32 c = rw.conesN > 0 && rw.conesN <= 3 ? col::rgb(240, 120, 60) : rw.loaded == 1 ? col::rgb(96, 150, 255) : rw.loaded == 0 ? col::rgb(150, 210, 160)
                          : v.cls == dect2::AIS_CLASS_ATON ? col::rgb(250, 204, 21) : col::rgb(200, 205, 215);
            for (size_t i = 1; i < v.track.size(); i++) dl->AddLine(P(v.track[i - 1].lat, v.track[i - 1].lon), P(v.track[i].lat, v.track[i].lon), (c & 0x00FFFFFF) | 0x90000000, 1.5f * dpi);
            const ImVec2 p = P(v.lat, v.lon);
            if (!P.inside(p, 30)) continue;
            const bool isSel = v.mmsi == sel_;
            const float k = (isSel ? 1.35f : 1.f) * dpi;
            const float hd = v.heading >= 0 && v.heading < 360 ? (float)v.heading : v.cog >= 0 ? v.cog : -1;
            if (hd >= 0 && v.cls != dect2::AIS_CLASS_ATON) {
                const float a = hd * 3.14159265f / 180.f, s = std::sin(a), co = std::cos(a);
                auto pt = [&](float x, float y) { return ImVec2(p.x + (x * co + y * s) * k, p.y + (x * s - y * co) * k); };   // y forward
                const ImVec2 q[4] = {pt(0, 10), pt(5, -6), pt(0, -3), pt(-5, -6)};
                dl->AddConcavePolyFilled(q, 4, c);
                dl->AddPolyline(q, 4, col::rgb(10, 12, 16), ImDrawFlags_Closed, 1.f);
            } else dl->AddCircleFilled(p, 4.5f * k, c);
            if (isSel) dl->AddCircle(p, 13 * k, col::rgb(255, 255, 255), 0, 1.5f);
            if (view_.zoom >= 12 && !v.name.empty()) dl->AddText(ImVec2(p.x + 9 * dpi, p.y - 7 * dpi), col::rgb(230, 235, 245), v.name.c_str());
            if (r.clicked) { const float d = std::hypot(p.x - r.clickPos.x, p.y - r.clickPos.y); if (d < nearD) { nearD = d; near = v.mmsi; } }
        }
        if (r.clicked) sel_ = near;
        // the legend
        const ImVec2 lg(P.p0.x + 8 * dpi, P.p0.y + 8 * dpi);
        const std::pair<ImU32, const char*> items[] = {{col::rgb(96, 150, 255), "beladen"}, {col::rgb(150, 210, 160), "leer"}, {col::rgb(240, 120, 60), "Gefahrgut"}, {col::rgb(200, 205, 215), "unbekannt"}};
        dl->AddRectFilled(lg, ImVec2(lg.x + 108 * dpi, lg.y + 78 * dpi), col::rgb(15, 17, 21, 200), 4 * dpi);
        for (int i = 0; i < 4; i++) {
            dl->AddCircleFilled(ImVec2(lg.x + 10 * dpi, lg.y + (11 + 18 * i) * dpi), 4.5f * dpi, items[i].first);
            dl->AddText(ImVec2(lg.x + 20 * dpi, lg.y + (3 + 18 * i) * dpi), col::rgb(220, 226, 236), items[i].second);
        }
        map::end(r);
        ImGui::SameLine();
        ImGui::BeginChild("##aisdet", ImVec2(detW, std::max(120.f, h)), ImGuiChildFlags_Borders);
        details();
        ImGui::EndChild();
    }
    void details() {   // under mu_
        const dect2::AisVessel* v = nullptr;
        for (const auto& x : tel_.vessels) if (x.mmsi == sel_) v = &x;
        if (!v) { hint("Ein Schiff auf der Karte anklicken."); gaugeBox(); return; }
        const Row r = row(*v);
        ImGui::PushStyleColor(ImGuiCol_Text, col::accent);
        ImGui::TextWrapped("%s", v->name.empty() ? "(Name noch nicht empfangen)" : v->name.c_str());
        ImGui::PopStyleColor();
        auto kv = [](const char* k, const std::string& val) { if (val.empty()) return; ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextUnformatted(k); ImGui::PopStyleColor(); ImGui::SameLine(110 * ImGui::GetStyle().FontScaleDpi); ImGui::TextWrapped("%s", val.c_str()); };
        kv("Art", r.type);
        kv("MMSI", std::to_string(v->mmsi));
        kv("ENI", r.eni);
        kv("Rufzeichen", v->callsign);
        std::string dims = r.length;
        auto it = inland_.find(v->mmsi);
        if (it != inland_.end() && it->second.beamM > 0) { char b[32]; std::snprintf(b, sizeof b, " × %.1f m", it->second.beamM); for (char* c = b; *c; c++) if (*c == '.') *c = ','; dims += b; }
        else if (v->dimC + v->dimD > 0) dims += " × " + std::to_string(v->dimC + v->dimD) + " m";
        kv("Größe", dims);
        kv("Tiefgang", r.draught);
        kv("Ladung", r.load);
        kv("Gefahrgut", r.cones);
        kv("Status", navStatusDe(v->navStatus));
        kv("Fahrt", r.speed);
        kv("Richtung", r.dir);
        if (v->cog >= 0) kv("Kurs", std::to_string((int)v->cog) + "°");
        kv("Ziel", v->destination);
        kv("zuletzt", "vor " + ago(v->ageSec));
        if (r.draughtM > 0 && gaugeKaub_ >= 0) {
            ImGui::Spacing();
            ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
            ImGui::TextWrapped("Tiefgang %.2f m bei Pegel Kaub %.0f cm (Faustregel: Fahrrinne am Mittelrhein etwa Pegel Kaub + 1,0 bis 1,9 m).", r.draughtM, gaugeKaub_);
            ImGui::PopStyleColor();
        }
        gaugeBox();
    }
    // ------------------------------------------------ the water level
    void gaugeLine() {
        std::lock_guard<std::mutex> lk(gMu_);
        if (!pegelOn_ || gaugeName_.empty()) return;
        ImGui::SameLine(0, 24 * ImGui::GetStyle().FontScaleDpi);
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
        if (gaugeCm_ >= 0) ImGui::Text("Pegel %s %.0f cm%s", gaugeName_.c_str(), gaugeCm_, trendKnown_ ? (trend_ > 0 ? " ↑" : trend_ < 0 ? " ↓" : " →") : "");
        else ImGui::Text("Pegel %s …", gaugeName_.c_str());
        ImGui::PopStyleColor();
    }
    void gaugeBox() {
        std::lock_guard<std::mutex> lk(gMu_);
        if (!pegelOn_) return;
        ImGui::Spacing();
        ui::heading("Wasserstand (PEGELONLINE)");
        if (!gaugeErr_.empty()) { ImGui::PushStyleColor(ImGuiCol_Text, col::warn); ImGui::TextWrapped("%s", gaugeErr_.c_str()); ImGui::PopStyleColor(); }
        if (gaugeCm_ >= 0) {
            ImGui::Text("%s: %.0f cm", gaugeName_.c_str(), gaugeCm_);
            if (trendKnown_) { ImGui::SameLine(); ImGui::TextColored(col::v(col::dim), trend_ > 0 ? "steigt %d cm/h" : trend_ < 0 ? "fällt %d cm/h" : "gleichbleibend", std::abs(trend_)); }
            ImGui::PushStyleColor(ImGuiCol_Text, col::faint); ImGui::TextUnformatted(gaugeTime_.c_str()); ImGui::PopStyleColor();
        }
        if (gaugeKaub_ >= 0 && gaugeName_ != "KAUB") ImGui::Text("KAUB (Richtpegel): %.0f cm", gaugeKaub_);
    }
    void gaugeLoop() {
        double next = 0;
        while (!quit_.load()) {
            const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
            if (pegelOn_ && (now >= next || gaugeReq_.exchange(false))) {
                next = now + 900;   // every 15 minutes (PEGELONLINE measures every 15 minutes)
                std::vector<aislog::Gauge> g;
                std::string err;
                const bool ok = aislog::fetchGauges(g, err);
                std::string uuid;
                {
                    std::lock_guard<std::mutex> lk(gMu_);
                    gaugeErr_ = ok ? "" : err;
                    if (ok) {
                        gauges_ = g;
                        gaugeCm_ = -1; gaugeKaub_ = -1;
                        for (const auto& x : g) {
                            if (x.name == gaugeName_) { gaugeCm_ = x.levelCm; gaugeTime_ = x.time.substr(0, 16); uuid = x.uuid; for (char& c : gaugeTime_) if (c == 'T') c = ' '; }
                            if (x.name == "KAUB") gaugeKaub_ = x.levelCm;
                        }
                    }
                }
                int tr = 0;
                if (!uuid.empty() && aislog::fetchTrend(uuid, tr, err)) { std::lock_guard<std::mutex> lk(gMu_); trend_ = tr; trendKnown_ = true; }
            }
            for (int i = 0; i < 10 && !quit_.load() && !gaugeReq_.load(); i++) std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
    void startGauges() { if (!gaugeTh_.joinable()) gaugeTh_ = std::thread([this] { gaugeLoop(); }); gaugeReq_ = true; }

    // ------------------------------------------------ logbook and evaluation
    void startReport() {
        if (repBusy_.load()) return;
        if (repTh_.joinable()) repTh_.join();
        repBusy_ = true;
        const int days = kRepDays[std::clamp(period_, 0, 3)];
        repTh_ = std::thread([this, days] {
            const int64_t now = (int64_t)std::time(nullptr);
            auto v = aislog::visits(days > 0 ? now - (int64_t)days * 86400 : 0, now);
            auto r = aislog::report(v);
            std::lock_guard<std::mutex> lk(repMu_);
            visits_ = std::move(v); rep_ = std::move(r);
            repBusy_ = false;
        });
    }
    bool periodRow() {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        static const char* const pn[] = {"heute", "7 Tage", "30 Tage", "alles"};
        ImGui::SetNextItemWidth(100 * dpi);
        bool ch = ImGui::Combo("##aper", &period_, pn, 4);
        ImGui::SameLine();
        if (ImGui::Button(repBusy_.load() ? "rechnet …" : "neu auswerten")) ch = true;
        return ch;
    }
    void logView(float h) {
        if (periodRow()) startReport();
        std::lock_guard<std::mutex> lk(repMu_);
        if (beginTable("##visits", 9, h - ImGui::GetFrameHeightWithSpacing())) {
            for (const char* c : {"Zeit", "Schiff", "Art", "Richtung", "Länge", "Tiefgang", "Ladung", "Gefahrgut", "Dauer"}) ImGui::TableSetupColumn(c);
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableHeadersRow();
            for (const auto& v : visits_) {
                ImGui::TableNextRow();
                char b[48]; const std::time_t tt = (std::time_t)v.start; std::tm l{};
#ifdef _WIN32
                localtime_s(&l, &tt);
#else
                localtime_r(&tt, &l);
#endif
                std::strftime(b, sizeof b, "%d.%m. %H:%M", &l);
                ImGui::TableNextColumn(); ImGui::TextUnformatted(b);
                ImGui::TableNextColumn(); ImGui::TextUnformatted(v.name.empty() ? std::to_string(v.mmsi).c_str() : v.name.c_str());
                ImGui::TableNextColumn(); ImGui::TextUnformatted(v.type.c_str());
                ImGui::TableNextColumn(); ImGui::TextUnformatted(v.dir == 1 ? "zu Berg" : v.dir == -1 ? "zu Tal" : "–");
                ImGui::TableNextColumn(); if (v.lengthM > 0) ImGui::Text("%.0f m", v.lengthM);
                ImGui::TableNextColumn(); if (v.draughtM > 0) { char d[24]; std::snprintf(d, sizeof d, "%.2f m", v.draughtM); for (char* c = d; *c; c++) if (*c == '.') *c = ','; ImGui::TextUnformatted(d); }
                ImGui::TableNextColumn(); ImGui::TextUnformatted(v.loaded == 1 ? "beladen" : v.loaded == 0 ? "leer" : "");
                ImGui::TableNextColumn(); if (v.cones > 0) ImGui::TextColored(col::v(col::warn), "%s", conesDe(v.cones).c_str());
                ImGui::TableNextColumn(); ImGui::TextUnformatted(ago((double)(v.end - v.start)).c_str());
            }
            ImGui::EndTable();
        }
        if (visits_.empty()) hint(repBusy_.load() ? "wertet aus …" : "Noch keine Besuche. Ein Besuch endet, wenn ein Schiff 20 Minuten nicht mehr gehört wurde.");
    }
    void reportView(float h) {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        if (periodRow()) startReport();
        std::lock_guard<std::mutex> lk(repMu_);
        const aislog::Report& r = rep_;
        ImGui::Text("%d Besuche von %d Schiffen  ·  zu Berg %d, zu Tal %d  ·  beladen %d, leer %d  ·  mit Gefahrgut %d", r.visits, r.ships, r.up, r.down, r.loaded, r.empty, r.hazard);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        // busy hours and weekdays
        const ImVec2 p = ImGui::GetCursorScreenPos();
        const float W = ImGui::GetContentRegionAvail().x, bh = 70 * dpi;
        dl->AddText(p, col::faint, "Tageszeit 0–23 Uhr");
        int mx = 1; for (int c : r.hours) mx = std::max(mx, c);
        for (int i = 0; i < 24; i++) { const float x = p.x + i * (W * 0.6f / 24), y = p.y + 16 * dpi + bh, hh = bh * r.hours[(size_t)i] / (float)mx; dl->AddRectFilled(ImVec2(x + 1, y - hh), ImVec2(x + W * 0.6f / 24 - 1, y), col::sigAudio, 1); }
        const float x2 = p.x + W * 0.64f;
        dl->AddText(ImVec2(x2, p.y), col::faint, "Wochentag");
        static const char* const wd[7] = {"Mo", "Di", "Mi", "Do", "Fr", "Sa", "So"};
        int mw = 1; for (int c : r.weekdays) mw = std::max(mw, c);
        for (int i = 0; i < 7; i++) {
            const float x = x2 + i * (W * 0.34f / 7), y = p.y + 16 * dpi + bh, hh = bh * r.weekdays[(size_t)i] / (float)mw;
            dl->AddRectFilled(ImVec2(x + 2, y - hh), ImVec2(x + W * 0.34f / 7 - 2, y), col::sigIq, 1);
            dl->AddText(ImVec2(x + 4, y + 2), col::dim, wd[i]);
        }
        ImGui::Dummy(ImVec2(W, bh + 36 * dpi));
        ui::heading("Rekorde");
        auto rec = [](const char* what, const aislog::Visit& v, const std::string& val) { if (v.mmsi) ImGui::Text("%s: %s – %s", what, val.c_str(), v.name.empty() ? std::to_string(v.mmsi).c_str() : v.name.c_str()); };
        auto de = [](const char* f, double v) { char b[48]; std::snprintf(b, sizeof b, f, v); std::string t = b; for (char& c : t) if (c == '.') c = ','; return t; };
        rec("längstes Schiff", r.longest, de("%.0f m", r.longest.lengthM));
        rec("größter Tiefgang", r.deepest, de("%.2f m", r.deepest.draughtM));
        rec("schnellstes", r.fastest, de("%.1f km/h", r.fastest.maxSogKn * 1.852));
        ui::heading("Stammgäste");
        if (beginTable("##reg", 2, std::max(60.f, h - (ImGui::GetCursorScreenPos().y - ImGui::GetWindowPos().y) - 8 * dpi))) {
            ImGui::TableSetupColumn("Schiff"); ImGui::TableSetupColumn("Besuche");
            ImGui::TableHeadersRow();
            for (const auto& g : r.regulars) { ImGui::TableNextRow(); ImGui::TableNextColumn(); ImGui::TextUnformatted(g.first.c_str()); ImGui::TableNextColumn(); ImGui::Text("%d", g.second); }
            ImGui::EndTable();
        }
    }

    void settings(bool& ch) override {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        ui::heading("Einstellungen");
        static const char* const pn[] = {"162,000"};
        static const double pf[] = {162.0e6};
        ch |= freqRow(pn, pf, 1);
        ImGui::SameLine(); ui::help("Die Mitte zwischen den beiden AIS-Kanälen 161,975 und 162,025 MHz; beide werden gleichzeitig gelesen.");
        if (ui::sliderF("Fließrichtung", "##flow", &flow_, 0.f, 359.f, "%.0f°")) { aislog::setFlow(flow_); ch = true; }
        ImGui::SameLine(); ui::help("Wohin der Rhein hier fließt (0° = Norden, 315° = Nordwesten). Daraus wird „zu Berg“ (stromauf) und „zu Tal“ (stromab). "
                                    "Oberrhein bei Karlsruhe etwa 0–20°, Mittelrhein etwa 315°, Niederrhein etwa 320°.");
        ui::label("eigener Standort");
        if (ui::toggle("##home", &homeOn_)) { aislog::setHome(homeOn_, lat_, lon_); mapCentred_ = false; ch = true; }
        if (homeOn_) {
            ImGui::SameLine(); ImGui::SetNextItemWidth(100 * dpi);
            bool c = ImGui::InputDouble("##lat", &lat_, 0, 0, "%.4f°");
            ImGui::SameLine(); ImGui::SetNextItemWidth(100 * dpi);
            c |= ImGui::InputDouble("##lon", &lon_, 0, 0, "%.4f°");
            if (c) { aislog::setHome(true, lat_, lon_); ch = true; }
        }
        ui::label("Karte aus dem Internet");
        bool on = map::online();
        if (ui::toggle("##online", &on)) { map::setOnline(on); ch = true; }
        ui::label("Logbuch schreiben");
        bool lo = logOn_.load();
        if (ui::toggle("##log", &lo)) { logOn_ = lo; ch = true; }
        ImGui::SameLine(); ui::help("Jeder Besuch eines Schiffs (Zeit, Richtung, Tiefgang, Ladung, Gefahrgut) kommt in eine Monatsdatei im Ordner Schiffe.");
        if (gOpenFolder) { ImGui::SameLine(); if (ImGui::SmallButton("Ordner")) gOpenFolder(aislog::dir()); }
        ui::label("Pegel aus dem Internet");
        {
            std::lock_guard<std::mutex> lk(gMu_);
            if (ui::toggle("##pegel", &pegelOn_)) { ch = true; }
            ImGui::SameLine(); ui::help("Wasserstand von PEGELONLINE (Wasserstraßen- und Schifffahrtsverwaltung des Bundes, freie Daten), alle 15 Minuten. Nur die Pegelliste wird abgefragt – nicht, was empfangen wird.");
            if (pegelOn_) {
                ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * dpi);
                ImGui::SetNextItemWidth(200 * dpi);
                if (ImGui::BeginCombo("##gauge", gaugeName_.empty() ? "Pegel wählen" : gaugeName_.c_str())) {
                    if (gauges_.empty()) ImGui::TextDisabled("lädt die Pegelliste …");
                    for (const auto& g : gauges_) {
                        char b[96]; std::snprintf(b, sizeof b, "%s (Rhein-km %.0f)", g.name.c_str(), g.km);
                        if (ImGui::Selectable(b, g.name == gaugeName_)) { gaugeName_ = g.name; gaugeCm_ = g.levelCm; trendKnown_ = false; gaugeReq_ = true; ch = true; }
                    }
                    ImGui::EndCombo();
                }
            }
        }
        if (pegelOn_) startGauges();
        hint("Stick auf etwa 162 MHz (z. B. 162,0 MHz, 2,4 MS/s). Binnenschiffe senden Inland-AIS: ENI, Länge, Tiefgang, beladen/leer und blaue Kegel (Gefahrgut).");
    }
    std::string saveText() override {
        std::lock_guard<std::mutex> lk(mu_);
        if (tel_.vessels.empty()) return {};
        std::string s = "MMSI;ENI;Name;Rufzeichen;Art;Laenge_m;Tiefgang_m;Ladung;Gefahrgut;Status;Breite;Laenge;Fahrt_kmh;Kurs;Richtung;Ziel\n";
        for (const auto& v : tel_.vessels) {
            const Row r = row(v);
            char b[600];
            std::snprintf(b, sizeof b, "%u;%s;%s;%s;%s;%.0f;%.2f;%s;%s;%s;%s;%s;%s;%s;%s;%s\n", v.mmsi, r.eni.c_str(), csvQ(v.name).c_str(), csvQ(v.callsign).c_str(), csvQ(r.type).c_str(), r.lengthM, r.draughtM,
                          r.load.c_str(), r.cones.c_str(), navStatusDe(v.navStatus), v.hasPos ? std::to_string(v.lat).c_str() : "", v.hasPos ? std::to_string(v.lon).c_str() : "",
                          v.sog >= 0 ? std::to_string(v.sog * 1.852).c_str() : "", v.cog >= 0 ? std::to_string(v.cog).c_str() : "", r.dir.c_str(), csvQ(v.destination).c_str());
            s += b;
        }
        return s;
    }
    void clearAll() override { clearReq_.store(true); }
    std::string status() const override {
        std::lock_guard<std::mutex> lk(mu_);
        char t[96];
        int barges = 0;
        for (const auto& kv : inland_) if (kv.second.loaded >= 0 || !kv.second.eni.empty()) barges++;
        if (barges) std::snprintf(t, sizeof t, "%u Stationen  ·  %d Binnenschiffe", tel_.vesselCount, barges);
        else std::snprintf(t, sizeof t, "%u Stationen", tel_.vesselCount);
        return t;
    }
    std::vector<Field> fields() override {
        auto v = chanFields();
        v.push_back(fieldFloat("fliessrichtung", flow_, 0.f, 359.f));
        v.push_back(fieldBool("standort", homeOn_));
        v.push_back({"breite", [this] { return std::to_string(lat_); }, [this](const std::string& x) { lat_ = std::atof(x.c_str()); }});
        v.push_back({"laenge", [this] { return std::to_string(lon_); }, [this](const std::string& x) { lon_ = std::atof(x.c_str()); }});
        v.push_back(fieldAtomicBool("logbuch", logOn_));
        v.push_back(fieldBool("pegel", pegelOn_));
        v.push_back(fieldString("pegel_name", gaugeName_));
        v.push_back(fieldInt("reiter", tab_, 0, 3));
        v.push_back(fieldInt("zeitraum", period_, 0, 3));
        return v;
    }
    void applySettings() override {
        aislog::setFlow(flow_);
        aislog::setHome(homeOn_, lat_, lon_);
        if (pegelOn_) startGauges();
    }
    std::string testText() {
        std::lock_guard<std::mutex> lk(mu_);
        std::string s;
        for (const auto& v : tel_.vessels) {
            const Row r = row(v);
            char b[300]; std::snprintf(b, sizeof b, "%u|%s|%d|%.4f|%.4f|%s|%s|%s|%s\n", v.mmsi, v.name.c_str(), v.hasPos, v.lat, v.lon, r.type.c_str(), r.load.c_str(), r.cones.c_str(), r.eni.c_str());
            s += b;
        }
        return s;
    }
private:
    static constexpr int kRepDays[4] = {1, 7, 30, 0};
    dect2::AisReceiver rx_;
    uint64_t seq_ = 0;
    dect2::AisTelemetry tel_;
    std::atomic<bool> clearReq_{false}, logOn_{true}, quit_{false}, gaugeReq_{false}, repBusy_{false};
    std::map<uint32_t, InlandData> inland_;
    std::map<uint32_t, uint32_t> msgs_;
    uint32_t sel_ = 0;
    int tab_ = 0, period_ = 1;
    float flow_ = 0;
    bool homeOn_ = false, mapCentred_ = false, pegelOn_ = false;
    double lat_ = 0, lon_ = 0;
    map::View view_;
    std::thread gaugeTh_, repTh_;
    std::mutex gMu_, repMu_;
    std::vector<aislog::Gauge> gauges_;
    std::string gaugeName_ = "KAUB", gaugeErr_, gaugeTime_;
    double gaugeCm_ = -1, gaugeKaub_ = -1;
    int trend_ = 0;
    bool trendKnown_ = false;
    std::vector<aislog::Visit> visits_;
    aislog::Report rep_;
    bool repOnce_ = false;
public:
    void testView(int tab, uint32_t sel) { tab_ = tab; sel_ = sel; repOnce_ = false; }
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
    IsmModule() : ChannelDecoder(433.92e6) {
        rx_.setRealtime(true);
        net_.setCallback([this](const dect2::IsmNetReading& r) { onNet(r); });
    }
    ~IsmModule() override {
        net_.stop();
        stopWorker();
        if (anaTh_.joinable()) anaTh_.join();
        sensorlog::flush();
    }
    const char* typeId() const override { return "ism"; }
    const char* fileTag() const override { return "Sensoren"; }
    double guard() const override { return 100000; }
    double markHalf() const override { return 100000; }
    double sdrCentre() const override { return freq_.load() + 250e3; }
    void configure(double rate) override { rx_.configure(rate); }
    void setOffset(double off, double centre) override { rx_.setCenterHz(centre); rx_.setSignalOffset(off); }
    void feedChannel(const cf32* x, size_t n) override { if (clearReq_.exchange(false)) rx_.clearDevices(); rx_.feed(x, n); }
    void flushDecoder() override { rx_.flush(); }
    void poll() override {
        dect2::IsmTelemetry t;
        if (!rx_.telemetry(t, seq_)) return;
        seq_ = t.seq;
        // the logbook: every new transmission of a device (its count went up), and the bursts no protocol read
        if (logOn_.load()) {
            for (const auto& d : t.devices) {
                const std::string k = d.model + "|" + d.id + "|" + (d.channel >= 0 ? std::to_string(d.channel) : d.channelName);
                uint64_t& seen = counts_[k];
                if (d.count > seen) {
                    sensorlog::Obs o;
                    o.wall = d.lastWall; o.model = d.model; o.id = d.id; o.channel = d.channel >= 0 ? std::to_string(d.channel) : d.channelName;
                    o.kind = d.kind == "Weather" && !hasWindRain(d) ? "Thermo" : d.kind;
                    std::string v;
                    for (const auto& f : d.fields) { if (!v.empty()) v += "  ·  "; v += fieldText(f); }
                    o.values = v; o.snrDb = d.snrDb; o.source = 0;
                    sensorlog::record(o);
                    seen = d.count;
                }
            }
            for (auto it = t.raws.rbegin(); it != t.raws.rend(); ++it) {
                if (it->wallTime < lastRaw_ || (it->wallTime == lastRaw_ && it->sec <= lastRawSec_)) continue;
                lastRaw_ = it->wallTime; lastRawSec_ = it->sec;
                sensorlog::Unknown u;
                u.wall = it->wallTime; u.freqHz = it->freqHz; u.fsk = it->fsk; u.pulses = (int)it->pulses.size(); u.snrDb = it->snrDb;
                char g[200];
                std::snprintf(g, sizeof g, "%s%s  kurz %.0f µs, lang %.0f µs, Pause %.0f µs, %d Bit", it->fsk ? "FSK " : "OOK ", it->guess.code.c_str(), it->guess.shortUs, it->guess.longUs, it->guess.gapUs, it->guess.bits);
                u.code = g;
                sensorlog::recordUnknown(u);
            }
        }
        t.raws.clear(); t.sigfox = {};
        std::lock_guard<std::mutex> lk(mu_);
        tel_ = std::move(t);
    }
    static bool hasWindRain(const dect2::IsmDevice& d) {
        for (const auto& f : d.fields) if (f.name.find("wind") != std::string::npos || f.name.find("rain") != std::string::npos) return true;
        return false;
    }
    // a reading from rtl_433 on the network (connection thread)
    void onNet(const dect2::IsmNetReading& r) {
        std::vector<std::string> keys;
        std::string v;
        for (const auto& f : r.fields) {
            keys.push_back(f.key);
            if (!v.empty()) v += "  ·  ";
            if (!f.text.empty()) v += f.name + " " + f.text;
            else { char b[64]; std::snprintf(b, sizeof b, "%.*f", std::clamp(f.decimals, 0, 4), f.value); std::string n = b; for (char& c : n) if (c == '.') c = ','; v += f.name + " " + n + (f.unit.empty() ? "" : " " + f.unit); }
        }
        if (r.battery == 0) v += "  ·  Batterie schwach";
        sensorlog::Obs o;
        o.wall = r.wall; o.model = r.model; o.id = r.id; o.channel = r.channel; o.kind = sensorlog::kindOf(r.type, keys);
        o.values = v; o.snrDb = r.snrDb; o.source = r.source;
        if (logOn_.load()) sensorlog::record(o);
        std::lock_guard<std::mutex> lk(mu_);
        NetDev& d = netDevs_[r.model + "|" + r.id + "|" + r.channel];
        d.o = o; d.count++; d.freqHz = r.freqHz;
        netLines_++;
    }
    struct NetDev { sensorlog::Obs o; uint64_t count = 0; double freqHz = 0; };

    // ------------------------------------------------ the view: devices now, the logbook, unknown signals
    void view(float h) override {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        static const char* const tabs[] = {"Geräte", "Logbuch", "Unbekannte Signale"};
        for (int i = 0; i < 3; i++) {
            if (i) ImGui::SameLine();
            if (ImGui::RadioButton(tabs[i], tab_ == i)) { tab_ = i; if (i > 0) startAnalysis(); }
        }
        h -= ImGui::GetFrameHeightWithSpacing();
        if (tab_ > 0 && !anaOnce_) { anaOnce_ = true; startAnalysis(); }   // a tab restored from the settings
        if (tab_ == 1) { logbook(h); return; }
        if (tab_ == 2) { unknownView(h); return; }
        std::lock_guard<std::mutex> lk(mu_);
        char s[220];
        std::snprintf(s, sizeof s, "%s  ·  %zu Geräte am Stick, %zu aus dem Netz  ·  %llu Pakete gelesen, %llu unbekannte Signale", tel_.state == 2 ? "empfängt" : tel_.state == 1 ? "hört zu" : "wartet",
                      tel_.devices.size(), netDevs_.size(), (unsigned long long)tel_.blocksOk, (unsigned long long)tel_.blocksBad);
        statusLine(tel_.state == 2 || !netDevs_.empty(), s);
        if (beginTable("##dev", 7, h - ImGui::GetTextLineHeightWithSpacing() * 1.2f)) {
            for (const char* c : {"Gerät", "Modell", "Kennung", "Werte", "Quelle", "Signal", "zuletzt"}) ImGui::TableSetupColumn(c);
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableHeadersRow();
            const auto now = std::time(nullptr);
            auto row = [&](const std::string& kind, const std::string& model, const std::string& id, const std::string& ch, const std::string& vals, const std::string& src, float snr, int64_t last) {
                ImGui::TableNextRow();
                ImGui::TableNextColumn(); ImGui::TextUnformatted(sensorlog::autoName(model, kind).c_str());
                ImGui::TableNextColumn(); ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextUnformatted(model.c_str()); ImGui::PopStyleColor();
                ImGui::TableNextColumn(); ImGui::TextUnformatted((id + (ch.empty() ? "" : ", Kanal " + ch)).c_str());
                ImGui::TableNextColumn(); ImGui::TextUnformatted(vals.c_str());
                ImGui::TableNextColumn(); ImGui::TextUnformatted(src.c_str());
                ImGui::TableNextColumn(); if (snr > -150) ImGui::Text("%.0f dB", snr);
                ImGui::TableNextColumn(); ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextUnformatted(("vor " + ago(std::max<double>(0, (double)(now - last)))).c_str()); ImGui::PopStyleColor();
            };
            for (const auto& d : tel_.devices) {
                std::string v;
                for (const auto& f : d.fields) { if (!v.empty()) v += "  ·  "; v += fieldText(f); }
                if (d.battery == 0) v += "  ·  Batterie schwach";
                row(d.kind == "Weather" && !hasWindRain(d) ? "Thermo" : d.kind, d.model, d.id, d.channel >= 0 ? std::to_string(d.channel) : d.channelName, v, "Stick", d.snrDb, d.lastWall);
            }
            std::vector<const NetDev*> nd;
            for (const auto& kv : netDevs_) nd.push_back(&kv.second);
            std::sort(nd.begin(), nd.end(), [](const NetDev* a, const NetDev* b) { return a->o.wall > b->o.wall; });
            for (const NetDev* d : nd) row(d->o.kind, d->o.model, d->o.id, d->o.channel, d->o.values, "Netz " + std::to_string(d->o.source), d->o.snrDb, d->o.wall);
            ImGui::EndTable();
        }
        (void)dpi;
    }

    // the logbook (background analysis of the day files)
    void startAnalysis() {
        if (anaBusy_.load()) return;
        if (anaTh_.joinable()) anaTh_.join();
        anaBusy_ = true;
        const int days = kDays[std::clamp(period_, 0, 2)];
        anaTh_ = std::thread([this, days] {
            const int64_t now = (int64_t)std::time(nullptr);
            auto a = sensorlog::analyse(now, days);
            auto s = sensorlog::sensors();
            auto u = sensorlog::unknowns(now, std::min(days, 7));
            std::lock_guard<std::mutex> lk(anaMu_);
            ana_ = std::move(a); sens_ = std::move(s); unk_ = std::move(u);
            anaAt_ = now;
            anaBusy_ = false;
        });
    }
    void logbook(float h) {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        std::lock_guard<std::mutex> lk(anaMu_);
        static const char* const pn[] = {"24 Stunden", "7 Tage", "30 Tage"};
        ImGui::SetNextItemWidth(110 * dpi);
        if (ImGui::Combo("##per", &period_, pn, 3)) { anaMu_.unlock(); startAnalysis(); anaMu_.lock(); }
        ImGui::SameLine();
        if (ImGui::Button(anaBusy_.load() ? "rechnet …" : "neu auswerten")) { anaMu_.unlock(); startAnalysis(); anaMu_.lock(); }
        int cnt[4] = {0, 0, 0, 0};
        const int64_t now = (int64_t)std::time(nullptr);
        for (const auto& a : ana_) if (a.idx < (int)sens_.size() && (a.readings > 0 || a.group == sensorlog::Gone)) cnt[a.group]++;
        for (int g : {0, 1, 2, 3}) {
            ImGui::SameLine();
            char b[48]; std::snprintf(b, sizeof b, "%s (%d)", sensorlog::groupDe((sensorlog::Group)g), cnt[g]);
            bool on = (groups_ >> g) & 1;
            if (ImGui::Checkbox(b, &on)) groups_ = on ? (groups_ | (1 << g)) : (groups_ & ~(1 << g));
        }
        const float detH = sel_ >= 0 ? 190 * dpi : 0;
        if (beginTable("##log", 8, std::max(80.f, h - ImGui::GetFrameHeightWithSpacing() - detH))) {
            for (const char* c : {"Gerät", "Gruppe", "Rhythmus", "Entfernung", "Lage", "zuletzt", "Meldungen", "letzte Werte"}) ImGui::TableSetupColumn(c);
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableHeadersRow();
            std::vector<const sensorlog::Analysis*> rows;
            for (const auto& a : ana_) if (a.idx < (int)sens_.size() && (a.readings > 0 || a.group == sensorlog::Gone) && ((groups_ >> a.group) & 1)) rows.push_back(&a);
            std::sort(rows.begin(), rows.end(), [&](auto* x, auto* y) { return sens_[(size_t)x->idx].last > sens_[(size_t)y->idx].last; });
            for (const auto* a : rows) {
                const sensorlog::Sensor& s = sens_[(size_t)a->idx];
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                if (ImGui::Selectable((s.name() + "##" + std::to_string(s.idx)).c_str(), sel_ == s.idx, ImGuiSelectableFlags_SpanAllColumns)) { sel_ = s.idx; std::snprintf(nameBuf_, sizeof nameBuf_, "%s", s.user.c_str()); }
                ImGui::TableNextColumn(); ImGui::TextUnformatted(sensorlog::groupDe(a->group));
                ImGui::TableNextColumn(); ImGui::TextUnformatted(a->intervalS > 0 ? (a->intervalS < 120 ? std::to_string((int)a->intervalS) + " s" : std::to_string((int)(a->intervalS / 60)) + " min").c_str() : "–");
                ImGui::TableNextColumn(); ImGui::TextUnformatted(sensorlog::distanceDe(a->distance));
                ImGui::TableNextColumn(); ImGui::TextUnformatted(a->moving ? "bewegt" : a->side == 1 ? "näher am Pi" : a->side == -1 ? "näher am Stick" : a->side == 2 ? "Mitte" : "fest");
                ImGui::TableNextColumn(); ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextUnformatted(("vor " + ago((double)std::max<int64_t>(0, now - s.last))).c_str()); ImGui::PopStyleColor();
                ImGui::TableNextColumn(); ImGui::Text("%llu", (unsigned long long)a->readings);
                ImGui::TableNextColumn(); ImGui::TextUnformatted(s.values.c_str());
            }
            ImGui::EndTable();
        }
        if (ana_.empty()) hint(anaBusy_.load() ? "wertet aus …" : "Noch nichts im Logbuch. Jede Meldung eines Sensors wird mitgeschrieben (Stick und Pi); die Auswertung füllt sich mit der Zeit.");
        if (sel_ >= 0 && sel_ < (int)sens_.size() && sel_ < (int)ana_.size()) details(sens_[(size_t)sel_], ana_[(size_t)sel_], detH);
    }
    void details(const sensorlog::Sensor& s, const sensorlog::Analysis& a, float h) {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        ImGui::BeginChild("##det", ImVec2(-1, h), ImGuiChildFlags_Borders);
        ImGui::SetNextItemWidth(220 * dpi);
        if (ImGui::InputTextWithHint("##nm", sensorlog::autoName(s.model, s.kind).c_str(), nameBuf_, sizeof nameBuf_, ImGuiInputTextFlags_EnterReturnsTrue) || ImGui::IsItemDeactivatedAfterEdit()) {
            sensorlog::rename(s.idx, nameBuf_);
            sens_[(size_t)s.idx].user = nameBuf_;
        }
        ImGui::SameLine();
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
        auto when = [](int64_t t) { char b[32]; const std::time_t tt = (std::time_t)t; std::tm l{};
#ifdef _WIN32
            localtime_s(&l, &tt);
#else
            localtime_r(&tt, &l);
#endif
            std::strftime(b, sizeof b, "%d.%m.%Y %H:%M", &l); return std::string(b); };
        ImGui::Text("%s, Kennung %s%s  ·  zuerst %s  ·  zuletzt %s  ·  %llu Meldungen insgesamt", s.model.c_str(), s.id.c_str(), s.channel.empty() ? "" : (", Kanal " + s.channel).c_str(),
                    when(s.first).c_str(), when(s.last).c_str(), (unsigned long long)s.count);
        ImGui::PopStyleColor();
        std::string line = sensorlog::rhythmDe(a.intervalS, s.kind);
        if (a.distance >= 0) line += std::string("  ·  ") + sensorlog::distanceDe(a.distance);
        if (a.moving) line += "  ·  bewegt sich (z. B. vorbeifahrendes Auto)";
        if (a.side == 1) line += "  ·  liegt näher am Pi"; else if (a.side == -1) line += "  ·  liegt näher am Stick am PC"; else if (a.side == 2) line += "  ·  etwa gleich weit von Pi und Stick";
        ImGui::TextWrapped("%s", line.c_str());
        // three small charts: the last 30 days, the hours of the day, the signal course
        ImDrawList* dl = ImGui::GetWindowDrawList();
        const ImVec2 p = ImGui::GetCursorScreenPos();
        const float W = ImGui::GetContentRegionAvail().x, ch = std::max(40.f, h - (ImGui::GetCursorScreenPos().y - ImGui::GetWindowPos().y) - 26 * dpi);
        const float w1 = W * 0.28f, w2 = W * 0.30f, w3 = W - w1 - w2 - 24 * dpi;
        auto title = [&](float x, const char* t) { dl->AddText(ImVec2(x, p.y), col::faint, t); };
        const float y0 = p.y + 16 * dpi, y1 = y0 + ch;
        title(p.x, "letzte 30 Tage (heute rechts)");
        for (int d = 0; d < 30; d++) {
            const float x = p.x + w1 - (d + 1) * (w1 / 30.f);
            dl->AddRectFilled(ImVec2(x + 1, y0), ImVec2(x + w1 / 30.f - 1, y1), a.days[(size_t)d] ? col::accent : col::card, 2);
        }
        const float x2 = p.x + w1 + 12 * dpi;
        title(x2, "Tageszeit 0–23 Uhr");
        int mx = 1;
        for (int c : a.hours) mx = std::max(mx, c);
        for (int hr = 0; hr < 24; hr++) {
            const float x = x2 + hr * (w2 / 24.f), bh = (y1 - y0) * a.hours[(size_t)hr] / (float)mx;
            dl->AddRectFilled(ImVec2(x + 1, y1 - bh), ImVec2(x + w2 / 24.f - 1, y1), col::sigAudio, 1);
        }
        const float x3 = x2 + w2 + 12 * dpi;
        title(x3, "Signal über die Zeit (dB über Rauschen)");
        dl->AddRectFilled(ImVec2(x3, y0), ImVec2(x3 + w3, y1), col::rgb(19, 22, 27), 3);
        if (a.course.size() >= 2) {
            const int64_t t0 = a.course.front().first, t1 = std::max(a.course.back().first, t0 + 1);
            for (const auto& c : a.course) {
                const float x = x3 + w3 * (float)(c.first - t0) / (float)(t1 - t0), y = y1 - (y1 - y0) * std::clamp(c.second / 50.f, 0.f, 1.f);
                dl->AddCircleFilled(ImVec2(x, y), 1.6f * dpi, col::sigDecoder);
            }
        }
        ImGui::Dummy(ImVec2(W, ch + 18 * dpi));
        ImGui::EndChild();
    }
    void unknownView(float h) {
        std::lock_guard<std::mutex> lk(anaMu_);
        hint("Signale, die keines der Protokolle lesen konnte (Funkklingeln, Garagentore, unbekannte Geräte) – mit Pulsmuster. Nur vom Stick an diesem PC; die letzten 7 Tage.");
        if (beginTable("##unk", 5, h - ImGui::GetTextLineHeightWithSpacing() * 2.4f)) {
            for (const char* c : {"Zeit", "Frequenz", "Art", "Pulse", "Muster"}) ImGui::TableSetupColumn(c);
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableHeadersRow();
            for (const auto& u : unk_) {
                ImGui::TableNextRow();
                char b[32]; const std::time_t tt = (std::time_t)u.wall; std::tm l{};
#ifdef _WIN32
                localtime_s(&l, &tt);
#else
                localtime_r(&tt, &l);
#endif
                std::strftime(b, sizeof b, "%d.%m. %H:%M:%S", &l);
                ImGui::TableNextColumn(); ImGui::TextUnformatted(b);
                ImGui::TableNextColumn(); ImGui::TextUnformatted(u.freqHz > 1e6 ? mhz(u.freqHz).c_str() : "");
                ImGui::TableNextColumn(); ImGui::TextUnformatted(u.fsk ? "FSK" : "OOK");
                ImGui::TableNextColumn(); ImGui::Text("%d", u.pulses);
                ImGui::TableNextColumn(); ImGui::TextUnformatted(u.code.c_str());
            }
            ImGui::EndTable();
        }
    }

    void settings(bool& ch) override {
        ui::heading("Einstellungen");
        static const char* const pn[] = {"433,92", "868,30", "315,00"};
        static const double pf[] = {433.92e6, 868.30e6, 315.0e6};
        ch |= freqRow(pn, pf, 3);
        ui::label("Bänder wechseln");
        if (ui::toggle("##hop", &hop_)) { ch = true; nextHop_ = 0; }
        ImGui::SameLine(); ui::help("Stellt den Stick abwechselnd auf 433,92 / 868,3 / 315 MHz – so werden alle Sensoren gehört, jeder Bereich aber nur einen Teil der Zeit.");
        if (hop_) { float s = (float)hopS_; if (ui::sliderF("je Band", "##hops", &s, 20.f, 600.f, "%.0f s")) { hopS_ = (int)s; ch = true; } }
        float t = thr_;
        if (ui::sliderF("Signal ab", "##thr", &t, 8.f, 25.f, "%.0f dB über Rauschen")) { thr_ = t; rx_.setThresholdDb(thr_); ch = true; }
        ui::label("Logbuch schreiben");
        bool lo = logOn_.load();
        if (ui::toggle("##log", &lo)) { logOn_ = lo; ch = true; }
        ImGui::SameLine(); ui::help("Jede Meldung (Zeit, Sensor, Signalstärke) kommt in eine Tagesdatei im Ordner Sensoren – etwa 10 Byte je Meldung.");
        if (gOpenFolder) { ImGui::SameLine(); if (ImGui::SmallButton("Ordner")) gOpenFolder(sensorlog::dir()); }
        ui::heading("Raspberry Pi und Netz");
        if (pi::switchRow(piHost_)) ch = true;
        ui::label("Empfänger im Netz");
        ImGui::SetNextItemWidth(-1);
        if (ImGui::InputTextWithHint("##net", "raspberrypi.local:30433", netBuf_, sizeof netBuf_, ImGuiInputTextFlags_EnterReturnsTrue) || ImGui::IsItemDeactivatedAfterEdit()) {
            netList_ = netBuf_; applyNet(); ch = true;
        }
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("rtl_433 mit JSON-Ausgabe über TCP (der Signalwerk-Helfer auf dem Pi: Port 30433). Mehrere durch Komma.");
        if (!piHost_.empty() && netList_.empty()) {
            ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * ImGui::GetStyle().FontScaleDpi);
            if (ImGui::SmallButton("vom Pi-Empfänger übernehmen")) { netList_ = piHost_ + ":30433"; std::snprintf(netBuf_, sizeof netBuf_, "%s", netList_.c_str()); applyNet(); ch = true; }
        }
        ui::label("auch außerhalb des Heimnetzes");
        if (ui::toggle("##netany", &netAny_)) { applyNet(); ch = true; }
        for (const auto& so : net_.info()) {
            const ImU32 c = so.state == 1 ? col::good : so.error.empty() ? col::warn : col::bad;
            ImGui::TextColored(col::v(c), "●");
            ImGui::SameLine();
            if (so.state == 1) ImGui::Text("%s  ·  verbunden  ·  %llu Meldungen", so.name.c_str(), (unsigned long long)so.lines);
            else ImGui::Text("%s  ·  %s", so.name.c_str(), so.error.empty() ? "verbindet …" : so.error.c_str());
        }
        hint("Liest gut 100 Gerätearten (aus rtl_433): Wetterstationen, Thermometer, Reifendruck-Sensoren, Funkschalter, Strom- und Wasserzähler. "
             "Stick etwa 250 kHz über die Frequenz stellen (434,17 MHz), damit die Sensoren nicht auf der Störspitze in der Bandmitte liegen; 2,4 MS/s.");
    }
    void applyNet() {
        std::vector<std::string> v;
        std::string cur;
        for (char c : netList_ + ",") { if (c == ',' || c == ';' || c == ' ') { if (!cur.empty()) v.push_back(cur); cur.clear(); } else cur += c; }
        net_.setSources(v, netAny_);
    }
    void drawWindows() override {
        ChannelDecoder::drawWindows();
        if (!hop_) return;
        const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        if (now < nextHop_) return;
        nextHop_ = now + std::max(20, hopS_);
        static const double pf[] = {433.92e6, 868.30e6, 315.0e6};
        hopIdx_ = (hopIdx_ + 1) % 3;
        setFreq(pf[hopIdx_]);
        std::string why;
        if (IqTunable* t = iqTunableFor(id)) t->tuneTo(sdrCentre(), sdrMinRate(), &why);
    }
    std::string saveText() override {
        std::lock_guard<std::mutex> lk(mu_);
        if (tel_.devices.empty() && netDevs_.empty()) return {};
        std::string s = "Geraet;Modell;Kennung;Kanal;Werte;Quelle;Frequenz_MHz\n";
        for (const auto& d : tel_.devices) {
            std::string v;
            for (const auto& f : d.fields) { if (!v.empty()) v += ", "; v += fieldText(f); }
            char b[48]; std::snprintf(b, sizeof b, "%.4f", d.freqHz / 1e6);
            s += csvQ(sensorlog::autoName(d.model, d.kind)) + ";" + csvQ(d.model) + ";" + csvQ(d.id) + ";" + (d.channel >= 0 ? std::to_string(d.channel) : d.channelName) + ";" + csvQ(v) + ";Stick;" + b + "\n";
        }
        for (const auto& kv : netDevs_) {
            const auto& d = kv.second;
            char b[48]; std::snprintf(b, sizeof b, "%.4f", d.freqHz / 1e6);
            s += csvQ(sensorlog::autoName(d.o.model, d.o.kind)) + ";" + csvQ(d.o.model) + ";" + csvQ(d.o.id) + ";" + d.o.channel + ";" + csvQ(d.o.values) + ";Netz " + std::to_string(d.o.source) + ";" + b + "\n";
        }
        return s;
    }
    void clearAll() override { clearReq_.store(true); std::lock_guard<std::mutex> lk(mu_); netDevs_.clear(); }
    std::string status() const override {
        std::lock_guard<std::mutex> lk(mu_);
        char t[96];
        if (netDevs_.empty()) std::snprintf(t, sizeof t, "%zu Geräte", tel_.devices.size());
        else std::snprintf(t, sizeof t, "%zu Geräte  ·  %zu aus dem Netz", tel_.devices.size(), netDevs_.size());
        return t;
    }
    std::vector<Field> fields() override {
        auto v = chanFields();
        v.push_back(fieldFloat("schwelle_db", thr_, 8.f, 25.f));
        v.push_back(fieldAtomicBool("logbuch", logOn_));
        v.push_back(fieldString("pi_adresse", piHost_));
        v.push_back(fieldString("netz_empfaenger", netList_));
        v.push_back(fieldBool("netz_ueberall", netAny_));
        v.push_back(fieldBool("baender_wechseln", hop_));
        v.push_back(fieldInt("baender_s", hopS_, 20, 600));
        v.push_back(fieldInt("logbuch_zeitraum", period_, 0, 2));
        v.push_back(fieldInt("reiter", tab_, 0, 2));
        return v;
    }
    void applySettings() override {
        rx_.setThresholdDb(thr_);
        std::snprintf(netBuf_, sizeof netBuf_, "%s", netList_.c_str());
        applyNet();
    }
    void testRealtime(bool on) { rx_.setRealtime(on); }
    std::string testText() {
        std::lock_guard<std::mutex> lk(mu_);
        std::string s;
        for (const auto& d : tel_.devices) { s += d.model + "|" + d.id + "|"; for (const auto& f : d.fields) s += fieldText(f) + ";"; s += "\n"; }
        for (const auto& kv : netDevs_) s += "net:" + kv.second.o.model + "|" + kv.second.o.id + "|" + kv.second.o.values + "\n";
        return s;
    }
private:
    static constexpr int kDays[3] = {1, 7, 30};
    dect2::IsmReceiver rx_;
    dect2::IsmNetIn net_;
    uint64_t seq_ = 0;
    dect2::IsmTelemetry tel_;
    std::atomic<bool> clearReq_{false}, logOn_{true}, anaBusy_{false};
    float thr_ = 13.f;
    std::map<std::string, uint64_t> counts_;
    int64_t lastRaw_ = 0;
    double lastRawSec_ = -1;
    std::map<std::string, NetDev> netDevs_;
    uint64_t netLines_ = 0;
    std::string piHost_, netList_;
    char netBuf_[256] = "";
    bool netAny_ = false, hop_ = false;
    int hopS_ = 120, hopIdx_ = 0, tab_ = 0, period_ = 1, groups_ = 15, sel_ = -1;
    double nextHop_ = 0;
    std::thread anaTh_;
    std::mutex anaMu_;
    std::vector<sensorlog::Analysis> ana_;
    std::vector<sensorlog::Sensor> sens_;
    std::vector<sensorlog::Unknown> unk_;
    int64_t anaAt_ = 0;
    char nameBuf_[128] = "";
    bool anaOnce_ = false;
public:
    void testView(int tab, int sel) { tab_ = tab; sel_ = sel; anaOnce_ = false; }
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

void ismTestView(Module* m, int tab, int sel) { static_cast<IsmModule*>(m)->testView(tab, sel); }
void aisTestView(Module* m, int tab, uint32_t sel) { static_cast<AisModule*>(m)->testView(tab, sel); }

}  // namespace sw
