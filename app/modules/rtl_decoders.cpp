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
#include "dect2/adsb/adsb_rx.h"
#include "dect2/ais/ais_rx.h"
#include "dect2/ism/ism_proto.h"
#include "dect2/ism/ism_rx.h"
#include "dect2/ism/ism_tel.h"
#include "dect2/packet/packet_rx.h"
#include "dect2/pager/pager_rx.h"
#include "dect2/pager/pager_tel.h"
#include "ui/widgets.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstdio>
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

    bool drawSettings() override {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        bool ch = false;
        view(260 * dpi);
        if (ImGui::Button(big_ ? "Fenster schließen" : "Großes Fenster")) { big_ = !big_; ch = true; }
        ImGui::SameLine();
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
        if (refReq_.exchange(false)) { if (refOn_) rx_.setReference(lat_, lon_); else rx_.clearReference(); }
        if (clearReq_.exchange(false)) rx_.clearAircraft();
        rx_.feed(x, n);
    }
    void poll() override { dect2::AdsbTelemetry t; if (rx_.telemetry(t, seq_)) { seq_ = t.seq; t.frames.clear(); std::lock_guard<std::mutex> lk(mu_); tel_ = std::move(t); } }
    bool hasProblem() const override { return !tuned_.load() || !fast_.load(); }
    void view(float h) override {
        std::lock_guard<std::mutex> lk(mu_);
        char s[200];
        std::snprintf(s, sizeof s, "%s  ·  %u Flugzeuge, %u mit Position  ·  %.1f Nachrichten/s  ·  %llu gut, %llu repariert%s",
                      tel_.state == 2 ? "empfängt" : tel_.state == 1 ? "Pulse, aber keine gute Nachricht" : "sucht", tel_.aircraftCount, tel_.withPosition, tel_.msgsPerSec,
                      (unsigned long long)tel_.blocksOk, (unsigned long long)tel_.corrected, tel_.maxRangeNm > 0 ? ("  ·  weitestes " + std::to_string((int)std::lround(tel_.maxRangeNm * 1.852)) + " km").c_str() : "");
        statusLine(tel_.state == 2, s);
        if (!tuned_.load()) { ImGui::PushStyleColor(ImGuiCol_Text, col::warn); ImGui::TextWrapped("Der Stick muss auf 1090 MHz stehen."); ImGui::PopStyleColor(); }
        if (!fast_.load()) { ImGui::PushStyleColor(ImGuiCol_Text, col::warn); ImGui::TextWrapped("ADS-B braucht mindestens 2 MS/s Abtastrate (am Stick 2,4 MS/s einstellen)."); ImGui::PopStyleColor(); }
        if (beginTable("##ac", 11, h)) {
            for (const char* c : {"Adresse", "Rufzeichen", "Squawk", "Höhe", "Geschw.", "Kurs", "Steigen", "Position", "Entfernung", "Nachr.", "zuletzt"}) ImGui::TableSetupColumn(c);
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableHeadersRow();
            for (const auto& a : tel_.aircraft) {
                ImGui::TableNextRow();
                auto cell = [](const char* t, ImU32 c = 0) { ImGui::TableNextColumn(); if (c) ImGui::PushStyleColor(ImGuiCol_Text, c); ImGui::TextUnformatted(t); if (c) ImGui::PopStyleColor(); };
                char b[64];
                std::snprintf(b, sizeof b, "%06X", a.icao & 0xFFFFFF); cell(b, a.emergency ? col::warn : 0);
                cell(a.callsign.empty() ? "–" : a.callsign.c_str());
                if (a.hasSquawk) std::snprintf(b, sizeof b, "%04d", a.squawk); else std::snprintf(b, sizeof b, "–");
                cell(b, a.hasSquawk && (a.squawk == 7500 || a.squawk == 7600 || a.squawk == 7700) ? col::warn : 0);
                if (a.ground) std::snprintf(b, sizeof b, "am Boden"); else if (a.hasAlt) std::snprintf(b, sizeof b, "%d ft (%d m)", a.altFt, (int)std::lround(a.altFt * 0.3048)); else std::snprintf(b, sizeof b, "–");
                cell(b);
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
    }
    void settings(bool& ch) override {
        ui::heading("Einstellungen");
        ui::label("eigener Standort");
        if (ui::toggle("##ref", &refOn_)) { refReq_.store(true); ch = true; }
        ImGui::SameLine(); ui::help("Mit dem eigenen Standort werden Positionen schneller bestimmt und Entfernung und Richtung angezeigt.");
        if (refOn_) {
            const float dpi = ImGui::GetStyle().FontScaleDpi;
            ui::label("Breite / Länge");
            ImGui::SetNextItemWidth(110 * dpi);
            if (ImGui::InputDouble("##lat", &lat_, 0, 0, "%.4f°") ) { refReq_.store(true); ch = true; }
            ImGui::SameLine(); ImGui::SetNextItemWidth(110 * dpi);
            if (ImGui::InputDouble("##lon", &lon_, 0, 0, "%.4f°")) { refReq_.store(true); ch = true; }
        }
        hint("Stick auf 1090 MHz, Abtastrate 2,4 MS/s, Verstärkung eher hoch. Eine Antenne für 1090 MHz (ca. 6,9 cm Stab) bringt viel mehr Reichweite.");
    }
    std::string saveText() override {
        std::lock_guard<std::mutex> lk(mu_);
        std::string s = "Adresse;Rufzeichen;Squawk;Hoehe_ft;Geschwindigkeit_kn;Kurs;Steigen_ftmin;Breite;Laenge;Nachrichten\n";
        for (const auto& a : tel_.aircraft) {
            char b[256];
            std::snprintf(b, sizeof b, "%06X;%s;%s;%s;%s;%s;%s;%s;%s;%u\n", a.icao & 0xFFFFFF, csvQ(a.callsign).c_str(), a.hasSquawk ? std::to_string(a.squawk).c_str() : "",
                          a.hasAlt ? std::to_string(a.altFt).c_str() : "", a.hasSpeed ? std::to_string((int)a.speedKt).c_str() : "", a.hasHeading ? std::to_string((int)a.headingDeg).c_str() : "",
                          a.hasVrate ? std::to_string(a.vrateFpm).c_str() : "", a.hasPos ? std::to_string(a.lat).c_str() : "", a.hasPos ? std::to_string(a.lon).c_str() : "", a.messages);
            s += b;
        }
        return tel_.aircraft.empty() ? std::string() : s;
    }
    void clearAll() override { clearReq_.store(true); }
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
        return v;
    }
    void applySettings() override { refReq_.store(true); }
    std::string testText() {
        std::lock_guard<std::mutex> lk(mu_);
        std::string s;
        for (const auto& a : tel_.aircraft) { char b[160]; std::snprintf(b, sizeof b, "%06X|%s|%d|%d|%.3f|%.3f\n", a.icao & 0xFFFFFF, a.callsign.c_str(), a.hasAlt ? a.altFt : -1, a.hasPos, a.lat, a.lon); s += b; }
        return s;
    }
private:
    dect2::AdsbReceiver rx_;
    uint64_t seq_ = 0;
    dect2::AdsbTelemetry tel_;
    std::atomic<bool> tuned_{true}, fast_{true}, refReq_{false}, clearReq_{false};
    bool refOn_ = false;
    double lat_ = 51.0, lon_ = 10.0;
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
void ismTestRealtime(Module* m, bool on) { if (auto* i = dynamic_cast<IsmModule*>(m)) i->testRealtime(on); }

}  // namespace sw
