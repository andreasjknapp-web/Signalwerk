// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk Paket 10a: the station alarm ("Sender-Wecker"). Sits in the IQ cable between the SDR and a receiver (SDR -> Wecker ->
// Empfänger), like the scanner. Two kinds of entry:
//   - "melden": watch a frequency inside the IQ band and raise the alarm when a signal appears there (a rare shortwave station, the
//     voice messages on The Buzzer). An alarm comes once per appearance: the station must have been quiet for a minute before it
//     alarms again.
//   - "einschalten": at the set times (UTC) tune the SDR and the receiver behind to the station, with the mode – the decoders behind
//     (weather fax, RTTY) then record on their own. When the time is over, the SDR goes back to where it was.
// The measuring runs on the UI thread (drawWindows), the processing thread only copies the IQ into a ring and passes the marks on.
#include "modules.h"
#include "decoder_util.h"
#include "dect2/dsp/dsp_compat.h"
#include "ui/widgets.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <mutex>
#include <sstream>
#include <vector>

namespace sw {

NotifyFn gNotify = nullptr;

namespace {

constexpr double kPi = 3.14159265358979323846;
const char* const kModes[] = {"AM", "USB", "LSB", "CW"};
const char* const kActions[] = {"melden", "einschalten"};

struct Win { int a = 0, b = 0; };   // minutes of the UTC day, [a, b); b < a runs over midnight

struct Entry {
    std::string name;
    double khz = 0;      // the dial frequency (what the receiver is tuned to)
    int mode = 1;        // kModes
    int action = 0;      // kActions
    std::string times;   // "05:10-05:25, 18:30-19:15" (UTC); empty: always
    bool on = true;
    // the run
    bool wasActive = false, heard = false;
    double aboveSince = -1, belowSince = -1;
    float level = -99.f;
    int where = 0;   // 0 not watched, 1 in the band, 2 outside the band
};

struct Alert { std::string time, name, what; double khz; };

// a preset (Vorschlag)
struct Preset { const char* group; const char* name; double khz; int mode, action; const char* times; };
// DWD Pinneberg: RTTY 50 Bd / 450 Hz (DDK 9 English, DDH 9 German), storm warnings every 3 hours on the hour; the receiver 1.5 kHz
// below the centre puts the tones at 1275 / 1725 Hz. Weather fax: USB 1.9 kHz below the assigned frequency, 120 rpm / IOC 576 – the
// surface charts (Bodenvorhersage) at 05:12, 07:17 and from 18:34 UTC.
const char* const kEvery3h = "00:00-00:20, 03:00-03:20, 06:00-06:20, 09:00-09:20, 12:00-12:20, 15:00-15:20, 18:00-18:20, 21:00-21:20";
const Preset kPresets[] = {
    {"Rätselsender", "The Buzzer (UVB-76)", 4625.0, 1, 0, ""},
    {"Wetter DWD", "DWD Sturmwarnungen RTTY englisch (DDK 9)", 10099.3, 1, 1, kEvery3h},
    {"Wetter DWD", "DWD Sturmwarnungen RTTY deutsch (DDH 9)", 11037.5, 1, 1, kEvery3h},
    {"Wetter DWD", "DWD Wetterfax 7880 kHz (DDK 3) Bodenvorhersage", 7878.1, 1, 1, "05:10-05:25, 07:15-07:30, 18:30-19:15"},
    {"Wetter DWD", "DWD Wetterfax 3855 kHz (DDH 3, nachts besser)", 3853.1, 1, 1, "05:10-05:25, 18:30-19:15"},
    {"Wetter DWD", "DWD Wetterfax 13882,5 kHz (DDK 6, tags weit)", 13880.6, 1, 1, "07:15-07:30, 18:30-19:15"},
};

std::vector<Win> parseTimes(const std::string& t, bool* ok) {
    std::vector<Win> v;
    if (ok) *ok = true;
    std::string s = t;
    for (char& c : s) if (c == ';') c = ',';
    std::stringstream ss(s);
    std::string part;
    while (std::getline(ss, part, ',')) {
        int h1, m1, h2, m2;
        while (!part.empty() && part.front() == ' ') part.erase(part.begin());
        if (part.empty()) continue;
        if (std::sscanf(part.c_str(), "%d:%d-%d:%d", &h1, &m1, &h2, &m2) == 4 && h1 >= 0 && h1 <= 24 && h2 >= 0 && h2 <= 24 && m1 >= 0 && m1 < 60 && m2 >= 0 && m2 < 60)
            v.push_back({h1 * 60 + m1, h2 * 60 + m2});
        else if (ok) *ok = false;
    }
    return v;
}
bool inWindows(const std::vector<Win>& w, int minute) {
    if (w.empty()) return true;
    for (const Win& x : w) {
        if (x.a == x.b) continue;
        if (x.a < x.b ? (minute >= x.a && minute < x.b) : (minute >= x.a || minute < x.b)) return true;
    }
    return false;
}
std::string clean(std::string s) { for (char& c : s) if (c == '|' || c == '~' || c == '\n' || c == '\r') c = ' '; return s; }
std::string fmtKhz(double khz) {
    char b[32];
    std::snprintf(b, sizeof b, khz >= 1e5 ? "%.3f" : "%.1f", khz);
    std::string s = b;
    for (char& c : s) if (c == '.') c = ',';
    return s + " kHz";
}
double parseNum(std::string s) { for (char& c : s) if (c == ',') c = '.'; return std::atof(s.c_str()); }
int utcMinuteNow(std::string* hhmm) {
    const std::time_t tt = std::time(nullptr);
    std::tm g{};
#ifdef _WIN32
    gmtime_s(&g, &tt);
#else
    gmtime_r(&tt, &g);
#endif
    if (hhmm) { char b[16]; std::strftime(b, sizeof b, "%H:%M", &g); *hhmm = b; }
    return g.tm_hour * 60 + g.tm_min;
}
bool inputStr(const char* id, std::string& v) {
    char buf[256];
    std::snprintf(buf, sizeof buf, "%s", v.c_str());
    if (ImGui::InputText(id, buf, sizeof buf)) { v = buf; return true; }
    return false;
}
std::string hhmmOf(int minute) { char b[8]; std::snprintf(b, sizeof b, "%02d:%02d", (minute / 60) % 24, minute % 60); return b; }

class Wecker : public Module {
public:
    static constexpr int kHist = 1 << 17;
    Wecker() : hist_(kHist, cf32(0, 0)) {}
    const char* typeId() const override { return "wecker"; }
    std::vector<PortDesc> inputs() const override { return {{"IQ", PortType::IQ}}; }
    std::vector<PortDesc> outputs() const override { return {{"IQ", PortType::IQ}}; }

    void process(const Signal* const* in, Signal* out) override {
        if (!in[0]) { out[0].iq.clear(); out[0].silent = true; return; }
        out[0].copyFrom(*in[0]);
        const uint32_t up = in[0]->markSeq;
        if (up != 0 && up != lastUp_) { lastUp_ = up; outSeq_ = up; outHz_ = in[0]->markHz; outMode_ = in[0]->markMode; upHz_.store(in[0]->markHz); }
        const uint32_t mine = mySeq_.load(std::memory_order_acquire);
        if (mine != lastMine_) { lastMine_ = mine; outSeq_ = 0x50000000u + mine; outHz_ = myHz_.load(); outMode_ = myMode_.load(); }
        if (outSeq_) { out[0].markSeq = outSeq_; out[0].markHz = outHz_; out[0].markMode = outMode_; }
        if (in[0]->silent || in[0]->iq.empty()) return;
        uint64_t p = pos_.load(std::memory_order_relaxed);
        if (in[0]->centreHz != centre_.load(std::memory_order_relaxed) || in[0]->iqRate != rate_.load(std::memory_order_relaxed)) {
            centre_.store(in[0]->centreHz, std::memory_order_relaxed);
            rate_.store(in[0]->iqRate, std::memory_order_relaxed);
            changePos_.store(p, std::memory_order_relaxed);
        }
        for (const cf32 v : in[0]->iq) hist_[(size_t)(p++ & (kHist - 1))] = v;
        pos_.store(p, std::memory_order_release);
    }

    // ------------------------------------------------ the watch (UI thread)
    void tick(double now, int utcMin) {
        const bool fresh = measure();
        const double c = centre_.load(), r = rate_.load();
        int newest = -1;
        for (size_t i = 0; i < es_.size(); i++) {
            Entry& e = es_[i];
            const bool act = e.on && inWindows(parseTimes(e.times, nullptr), utcMin);
            const double hz = e.khz * 1e3;
            const bool inBand = r > 0 && std::fabs(hz - c) < r * 0.45;
            if (e.action == 0) {
                e.where = !act ? 0 : inBand ? 1 : 2;
                if (!act || !inBand) { e.aboveSince = e.belowSince = -1; e.level = -99.f; continue; }
                if (!fresh || avgN_ < 3) continue;
                e.level = level(e);
                if (e.level >= thrDb_) {
                    e.belowSince = -1;
                    if (e.aboveSince < 0) e.aboveSince = now;
                    if (!e.heard && now - e.aboveSince >= 2.0) { e.heard = true; alert(i, "ist zu hören", utcMin); }
                } else {
                    e.aboveSince = -1;
                    if (e.level < thrDb_ - 3.f) {
                        if (e.belowSince < 0) e.belowSince = now;
                        if (e.heard && now - e.belowSince >= 60.0) e.heard = false;
                    }
                }
            } else {
                e.where = 0;
                if (act && !e.wasActive) newest = (int)i;
                if (!act && e.wasActive && (int)i == switched_) switchOff(utcMin);
                e.wasActive = act;
            }
        }
        if (newest >= 0) switchOn(newest, utcMin, false);
        // a manual or timed switch whose tuning was refused while the SDR was settling: nothing more to do here
    }

    // ------------------------------------------------ the view
    bool hasStage() const override { return true; }
    bool drawStage(float w, float h) override {
        ImGui::BeginChild("##weckerstage", ImVec2(w, h));
        const bool ch = table(h * 0.62f);
        log(-1);
        ImGui::EndChild();
        return ch;
    }
    bool drawSettings() override {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        bool ch = false;
        std::string hhmm;
        utcMinuteNow(&hhmm);
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
        ImGui::Text("Weltzeit (UTC) %s  ·  %d Einträge", hhmm.c_str(), (int)es_.size());
        ImGui::PopStyleColor();
        if (!msg_.empty()) { ImGui::PushStyleColor(ImGuiCol_Text, col::warn); ImGui::TextWrapped("%s", msg_.c_str()); ImGui::PopStyleColor(); }
        if (!onStage) ch |= table(220 * dpi);
        if (ImGui::Button("+ Eintrag")) { Entry e; e.name = "Neuer Sender"; e.khz = std::round(centre_.load() / 1e3); es_.push_back(e); ch = true; }
        ImGui::SameLine();
        ImGui::SetNextItemWidth(200 * dpi);
        if (ImGui::BeginCombo("##preset", "Vorschlag hinzufügen")) {
            const char* grp = "";
            for (const Preset& p : kPresets) {
                if (std::string(grp) != p.group) { grp = p.group; ImGui::SeparatorText(grp); }
                if (ImGui::Selectable(p.name)) { Entry e; e.name = p.name; e.khz = p.khz; e.mode = p.mode; e.action = p.action; e.times = p.times; es_.push_back(e); ch = true; }
            }
            ImGui::EndCombo();
        }
        ui::heading("Einstellungen");
        ch |= ui::sliderF("Meldet ab", "##thr", &thrDb_, 4.f, 30.f, "%.0f dB über dem Rauschen");
        ui::label("danach zurück");
        ch |= ui::toggle("##back", &back_);
        ImGui::SameLine(); ui::help("Nach dem Ende einer Einschaltzeit stellt der Wecker das SDR und den Empfänger wieder dorthin, wo sie vorher waren.");
        ui::label("Sendepläne");
        {   // the links, wrapped onto the next line when the panel is narrow
            const char* const names[] = {"Priyom (Zahlensender)", "Signal bestimmen (sigidwiki)", "DWD-Sendeplan"};
            const char* const urls[] = {"https://priyom.org/number-stations/station-schedule", "https://www.sigidwiki.com/wiki/Signal_Identification_Guide", "https://www.dwd.de/sendeplan"};
            const float x0 = ImGui::GetCursorPosX(), right = ImGui::GetContentRegionMax().x;
            for (int i = 0; i < 3; i++) {
                const float w = ImGui::CalcTextSize(names[i]).x + ImGui::GetStyle().FramePadding.x * 2;
                if (i > 0) {
                    ImGui::SameLine();
                    if (ImGui::GetCursorPosX() + w > right) { ImGui::NewLine(); ImGui::SetCursorPosX(x0); }
                }
                if (ImGui::SmallButton(names[i]) && gOpenFolder) gOpenFolder(urls[i]);
            }
        }
        ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
        ImGui::TextWrapped("Zeiten in Weltzeit (UTC), z. B. „05:10-05:25, 18:30-19:15“; leer = immer. „melden“ wacht im aktuellen IQ-Band, "
                           "„einschalten“ stellt SDR und Empfänger zur Zeit selbst um – ein Wetterfax- oder RTTY-Decoder dahinter zeichnet dann auf. "
                           "Frequenz ist die Einstellung am Empfänger (bei Fax 1,9 kHz unter der Sendefrequenz).");
        ImGui::PopStyleColor();
        if (!onStage) log(140 * dpi);
        return ch;
    }
    void drawWindows() override {
        const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        tick(now, utcMinuteNow(nullptr));
        if (popup_.empty()) return;
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        const ImGuiViewport* vp = ImGui::GetMainViewport();
        ImGui::SetNextWindowPos(ImVec2(vp->WorkPos.x + vp->WorkSize.x - 16 * dpi, vp->WorkPos.y + 64 * dpi), ImGuiCond_Always, ImVec2(1, 0));
        ImGui::SetNextWindowBgAlpha(0.96f);
        char nm[48]; std::snprintf(nm, sizeof nm, "Sender-Wecker###weckerpop%d", id);
        if (ImGui::Begin(nm, nullptr, ImGuiWindowFlags_AlwaysAutoResize | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing)) {
            const Alert a = popup_.back();
            ImGui::PushStyleColor(ImGuiCol_Text, col::accent);
            ImGui::Text("%s", a.name.c_str());
            ImGui::PopStyleColor();
            ImGui::Text("%s  ·  %s  ·  %s UTC", a.what.c_str(), fmtKhz(a.khz).c_str(), a.time.c_str());
            if (ImGui::Button("Hinhören")) { mark(a.khz * 1e3, -1); popup_.clear(); }
            ImGui::SameLine();
            if (ImGui::Button(popup_.size() > 1 ? "OK (alle)" : "OK")) popup_.clear();
        }
        ImGui::End();
    }
    std::string status() const override {
        if (!msg_.empty()) return msg_;
        int watch = 0, heard = 0, timed = 0;
        for (const Entry& e : es_) { if (!e.on) continue; if (e.action == 0) { watch++; heard += e.heard; } else timed++; }
        if (switched_ >= 0 && switched_ < (int)es_.size()) return "eingeschaltet: " + es_[(size_t)switched_].name;
        char b[96];
        std::snprintf(b, sizeof b, "%d wachen%s  ·  %d nach Zeit", watch, heard ? (" (" + std::to_string(heard) + " zu hören)").c_str() : "", timed);
        return b;
    }
    std::vector<Field> fields() override {
        Field l{"eintraege",
                [this] {
                    std::string s;
                    for (const Entry& e : es_) {
                        char k[32]; std::snprintf(k, sizeof k, "%.3f", e.khz);
                        s += clean(e.name) + "~" + k + "~" + std::to_string(e.mode) + "~" + std::to_string(e.action) + "~" + clean(e.times) + "~" + (e.on ? "1" : "0") + "|";
                    }
                    return s;
                },
                [this](const std::string& v) { setEntries(v); }};
        return {l, fieldFloat("schwelle_db", thrDb_, 4.f, 30.f), fieldBool("zurueck", back_)};
    }

    // tests
    void setEntries(const std::string& v) {
        es_.clear();
        std::stringstream ss(v);
        std::string ln;
        while (std::getline(ss, ln, '|')) {
            if (ln.empty()) continue;
            std::vector<std::string> f;
            std::stringstream ls(ln);
            std::string x;
            while (std::getline(ls, x, '~')) f.push_back(x);
            if (f.size() < 6) continue;
            Entry e;
            e.name = f[0]; e.khz = parseNum(f[1]); e.mode = std::clamp(std::atoi(f[2].c_str()), 0, 3); e.action = std::clamp(std::atoi(f[3].c_str()), 0, 1);
            e.times = f[4]; e.on = f[5] == "1";
            es_.push_back(e);
        }
        switched_ = -1;
    }
    void setThr(float t) { thrDb_ = t; }
    std::vector<Alert> alerts_;   // newest first
    int switched_ = -1;
    std::vector<Entry> es_;

private:
    // ------------------------------------------------ actions
    void alert(size_t i, const char* what, int utcMin) {
        const Entry& e = es_[i];
        Alert a{hhmmOf(utcMin), e.name, what, e.khz};
        alerts_.insert(alerts_.begin(), a);
        if (alerts_.size() > 300) alerts_.pop_back();
        if (e.action == 0) {
            popup_.push_back(a);
            if (gNotify) gNotify("Sender-Wecker", e.name + " " + what + " (" + fmtKhz(e.khz) + ")");
        }
    }
    void mark(double hz, int mode) {
        myHz_.store(hz);
        myMode_.store(mode);
        mySeq_.fetch_add(1, std::memory_order_release);
    }
    static int receiverMode(int m) { return m == 0 ? 0 : m == 1 ? 1 : m == 2 ? 2 : 3; }   // kModes -> the receiver's modes (AM, USB, LSB, CW)
    void switchOn(int i, int utcMin, bool manual) {
        const Entry& e = es_[(size_t)i];
        const double hz = e.khz * 1e3, c = centre_.load(), r = rate_.load();
        if (switched_ < 0) { prevCentre_ = c; prevHz_ = upHz_.load() > 0 ? upHz_.load() : lastMarkHz_; }
        msg_.clear();
        if (!(r > 0 && std::fabs(hz - c) < r * 0.4)) {
            // outside the band: the SDR goes there, the station a quarter of the band above the centre (away from the stick's DC spike)
            IqTunable* t = iqTunableFor(id);
            std::string why;
            const double want = hz - (r > 0 ? r * 0.25 : 50e3);
            if (!t || !t->tuneTo(want, 0, &why)) { msg_ = "SDR lässt sich nicht verstellen" + (why.empty() ? std::string() : ": " + why); }
        }
        mark(hz, receiverMode(e.mode));
        lastMarkHz_ = hz;
        switched_ = manual ? -1 : i;
        alert((size_t)i, manual ? "von Hand eingeschaltet" : "eingeschaltet", utcMin);
    }
    void switchOff(int utcMin) {
        const int i = switched_;
        switched_ = -1;
        if (!back_ || i < 0) return;
        if (prevCentre_ > 0 && std::fabs(prevCentre_ - centre_.load()) > 1) {
            IqTunable* t = iqTunableFor(id);
            std::string why;
            if (t) t->tuneTo(prevCentre_, 0, &why);
        }
        if (prevHz_ > 0) { mark(prevHz_, -1); lastMarkHz_ = prevHz_; }
        alert((size_t)i, "Zeit vorbei, zurückgestellt", utcMin);
    }

    // ------------------------------------------------ the table
    bool table(float h) {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        bool ch = false;
        int del = -1, go = -1;
        const ImGuiTableFlags fl = ImGuiTableFlags_RowBg | ImGuiTableFlags_BordersInnerH | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingFixedFit;
        if (ImGui::BeginTable("##wecker", 8, fl, ImVec2(-1, h))) {
            ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, 26 * dpi);
            ImGui::TableSetupColumn("Name", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableSetupColumn("Frequenz kHz", ImGuiTableColumnFlags_WidthFixed, 92 * dpi);
            ImGui::TableSetupColumn("Art", ImGuiTableColumnFlags_WidthFixed, 62 * dpi);
            ImGui::TableSetupColumn("Aktion", ImGuiTableColumnFlags_WidthFixed, 96 * dpi);
            ImGui::TableSetupColumn("Zeiten (UTC)", ImGuiTableColumnFlags_WidthStretch);
            ImGui::TableSetupColumn("Zustand", ImGuiTableColumnFlags_WidthFixed, 120 * dpi);
            ImGui::TableSetupColumn("", ImGuiTableColumnFlags_WidthFixed, 64 * dpi);
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableHeadersRow();
            for (int i = 0; i < (int)es_.size(); i++) {
                Entry& e = es_[(size_t)i];
                ImGui::PushID(i);
                ImGui::TableNextRow();
                ImGui::TableNextColumn(); ch |= ImGui::Checkbox("##on", &e.on);
                ImGui::TableNextColumn(); ImGui::SetNextItemWidth(-1); ch |= inputStr("##n", e.name);
                ImGui::TableNextColumn(); ImGui::SetNextItemWidth(-1);
                if (ImGui::InputDouble("##f", &e.khz, 0, 0, "%.1f")) ch = true;
                ImGui::TableNextColumn(); ImGui::SetNextItemWidth(-1); ch |= ImGui::Combo("##m", &e.mode, kModes, 4);
                ImGui::TableNextColumn(); ImGui::SetNextItemWidth(-1); ch |= ImGui::Combo("##a", &e.action, kActions, 2);
                ImGui::TableNextColumn(); ImGui::SetNextItemWidth(-1);
                bool ok = true;
                parseTimes(e.times, &ok);
                if (!ok) ImGui::PushStyleColor(ImGuiCol_Text, col::warn);
                ch |= inputStr("##t", e.times);
                if (!ok) ImGui::PopStyleColor();
                if (ImGui::IsItemHovered()) ImGui::SetTooltip(ok ? "Weltzeit (UTC): hh:mm-hh:mm, mehrere mit Komma; leer = immer" : "Nicht lesbar – Form: 05:10-05:25, 18:30-19:15");
                ImGui::TableNextColumn();
                std::string st;
                ImU32 c = col::faint;
                if (!e.on) st = "aus";
                else if (e.action == 1) { st = i == switched_ ? "eingeschaltet" : e.wasActive ? "Zeit läuft" : "wartet"; if (i == switched_) c = col::accent; }
                else if (e.where == 0) st = "außerhalb der Zeit";
                else if (e.where == 2) st = "nicht im IQ-Band";
                else { char b[48]; std::snprintf(b, sizeof b, "%s %.0f dB", e.heard ? "zu hören" : "still", std::max(e.level, 0.f)); st = b; c = e.heard ? col::accent : col::dim; }
                ImGui::PushStyleColor(ImGuiCol_Text, c); ImGui::TextUnformatted(st.c_str()); ImGui::PopStyleColor();
                ImGui::TableNextColumn();
                if (ImGui::SmallButton("hin")) go = i;
                if (ImGui::IsItemHovered()) ImGui::SetTooltip("SDR und Empfänger jetzt auf diesen Sender stellen");
                ImGui::SameLine();
                if (ImGui::SmallButton("x")) del = i;
                ImGui::PopID();
            }
            ImGui::EndTable();
        }
        if (go >= 0) switchOn(go, utcMinuteNow(nullptr), true);
        if (del >= 0) { es_.erase(es_.begin() + del); if (switched_ == del) switched_ = -1; else if (switched_ > del) switched_--; ch = true; }
        return ch;
    }
    void log(float h) {
        ui::heading("Meldungen");
        ImGui::BeginChild("##wlog", ImVec2(-1, h < 0 ? 0 : h), ImGuiChildFlags_Borders);
        if (alerts_.empty()) { ImGui::PushStyleColor(ImGuiCol_Text, col::faint); ImGui::TextUnformatted("noch keine"); ImGui::PopStyleColor(); }
        for (const Alert& a : alerts_) ImGui::Text("%s  %s  %s  ·  %s", a.time.c_str(), fmtKhz(a.khz).c_str(), a.name.c_str(), a.what.c_str());
        ImGui::EndChild();
    }

    // ------------------------------------------------ measuring: a smoothed spectrum of the band, the passband's strongest bin over the floor
    bool measure() {
        const double r = rate_.load();
        if (r <= 0) return false;
        int lg = 8;
        while ((1 << lg) < r / 100.0 && lg < 15) lg++;   // about 100 Hz per bin (capped)
        const int N = 1 << lg;
        if (N != fftN_) { fftN_ = N; re_.resize((size_t)N); im_.resize((size_t)N); sm_.assign((size_t)N, 0.f); w_.resize((size_t)N); avgN_ = 0;
            for (int i = 0; i < N; i++) w_[(size_t)i] = (float)(0.5 - 0.5 * std::cos(2 * kPi * i / (N - 1))); }
        const uint64_t end = pos_.load(std::memory_order_acquire), from = changePos_.load();
        if (end == lastPos_ || end < from + (uint64_t)N) return false;
        lastPos_ = end;
        if (metered_ != centre_.load()) { metered_ = centre_.load(); avgN_ = 0; }
        const uint64_t s0 = end - (uint64_t)N;
        for (int i = 0; i < N; i++) { const cf32 v = hist_[(size_t)((s0 + (uint64_t)i) & (kHist - 1))]; re_[(size_t)i] = v.real() * w_[(size_t)i]; im_[(size_t)i] = v.imag() * w_[(size_t)i]; }
        dect2::fftSplit(re_.data(), im_.data(), lg, false);
        const float a = avgN_ == 0 ? 1.f : 0.3f;
        for (int k = 0; k < N; k++) { const int src = (k + N / 2) & (N - 1); const float p = re_[(size_t)src] * re_[(size_t)src] + im_[(size_t)src] * im_[(size_t)src]; sm_[(size_t)k] += a * (p - sm_[(size_t)k]); }
        avgN_++;
        std::vector<float> tmp(sm_.begin() + N / 20, sm_.end() - N / 20);
        std::nth_element(tmp.begin(), tmp.begin() + (long)tmp.size() / 2, tmp.end());
        floor_ = std::max(tmp[tmp.size() / 2], 1e-30f);
        return true;
    }
    float level(const Entry& e) const {
        const double c = centre_.load(), r = rate_.load(), f = e.khz * 1e3;
        if (fftN_ == 0 || r <= 0) return -99.f;
        double lo, hi;
        switch (e.mode) {
        case 1: lo = f + 300; hi = f + 2700; break;
        case 2: lo = f - 2700; hi = f - 300; break;
        case 3: lo = f - 300; hi = f + 300; break;
        default: lo = f - 4000; hi = f + 4000; break;
        }
        const double bin = r / fftN_;
        const int k0 = (int)std::floor((lo - c) / bin) + fftN_ / 2, k1 = (int)std::ceil((hi - c) / bin) + fftN_ / 2;
        float mx = 0;
        for (int k = std::max(0, k0); k <= std::min(fftN_ - 1, k1); k++) mx = std::max(mx, sm_[(size_t)k]);
        return mx > 0 ? 10.f * std::log10(mx / floor_) : -99.f;
    }

    // processing side
    std::vector<cf32> hist_;
    std::atomic<uint64_t> pos_{0}, changePos_{0};
    std::atomic<double> centre_{0}, rate_{0}, myHz_{0}, upHz_{0};
    std::atomic<int> myMode_{-1};
    std::atomic<uint32_t> mySeq_{0};
    uint32_t lastUp_ = 0, lastMine_ = 0, outSeq_ = 0;
    double outHz_ = 0;
    int outMode_ = -1;
    // UI side
    float thrDb_ = 12.f;
    bool back_ = true;
    double prevCentre_ = 0, prevHz_ = 0, lastMarkHz_ = 0, metered_ = 0;
    std::vector<Alert> popup_;
    std::string msg_;
    int fftN_ = 0, avgN_ = 0;
    uint64_t lastPos_ = 0;
    std::vector<float> re_, im_, sm_, w_;
    float floor_ = 1e-30f;
};

}  // namespace

Module* makeWecker() { return new Wecker(); }
void weckerTestSet(Module* m, const std::string& entries, float thrDb) { auto* w = static_cast<Wecker*>(m); w->setEntries(entries); w->setThr(thrDb); }
void weckerTestTick(Module* m, double now, int utcMinute) { static_cast<Wecker*>(m)->tick(now, utcMinute); }
std::vector<std::string> weckerTestAlerts(Module* m) {
    std::vector<std::string> v;
    for (const auto& a : static_cast<Wecker*>(m)->alerts_) v.push_back(a.name + ": " + a.what);
    return v;
}
bool weckerTestInWindow(const std::string& times, int minute) { return inWindows(parseTimes(times, nullptr), minute); }

}  // namespace sw
