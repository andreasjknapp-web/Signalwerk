// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk stage 8: the frequency scanner. Sits in the IQ cable between the source and a receiver (SDR -> Scanner -> Empfänger) and
// goes through a channel list or a range: every channel inside the IQ band is measured at once from the spectrum; channels outside it
// are reached by retuning the SDR in front, one stretch of band after the other. A channel above the squelch stops the scan: the
// receiver behind is tuned to it (the same way a click in the spectrum explorer does), and the scan goes on when the channel has been
// quiet for the hang time, or at "Weiter". Every hit lands in a list with the time.
// The measuring runs on the UI thread (like the explorer): process() only copies the IQ into a ring and passes it on.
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
#include <deque>
#include <mutex>
#include <set>
#include <sstream>
#include <vector>

namespace sw {
namespace {

constexpr double kPi = 3.14159265358979323846;
const float kBw[] = {3000, 6000, 10000, 12500, 25000, 200000};
const char* const kBwNames[] = {"3 kHz", "6 kHz", "10 kHz", "12,5 kHz", "25 kHz", "200 kHz (UKW)"};
const char* const kListModes[] = {"Bereich", "Kanalliste"};

struct Channel { double hz; std::string name; };
struct Hit { std::string time; double hz; std::string name; float db; double seconds; int count; };

std::string fmtHz(double hz) {
    char b[48];
    if (hz >= 1e6) std::snprintf(b, sizeof b, "%.4f MHz", hz / 1e6);
    else std::snprintf(b, sizeof b, "%.2f kHz", hz / 1e3);
    std::string s = b;
    for (char& c : s) if (c == '.') c = ',';
    return s;
}
double parseNum(std::string s) { for (char& c : s) if (c == ',') c = '.'; return std::atof(s.c_str()); }

class Scanner : public Module {
public:
    static constexpr int kHist = 1 << 18;
    Scanner() : hist_(kHist, cf32(0, 0)) {}
    const char* typeId() const override { return "scanner"; }
    std::vector<PortDesc> inputs() const override { return {{"IQ", PortType::IQ}}; }
    std::vector<PortDesc> outputs() const override { return {{"IQ", PortType::IQ}}; }

    void process(const Signal* const* in, Signal* out) override {
        if (!in[0]) { out[0].iq.clear(); out[0].silent = true; return; }
        out[0].copyFrom(*in[0]);
        // the mark: a click upstream (explorer) wins when it is new, else the scanner's own
        const uint32_t up = in[0]->markSeq;
        if (up != 0 && up != lastUp_) { lastUp_ = up; outSeq_ = up; outHz_ = in[0]->markHz; outMode_ = in[0]->markMode; }
        const uint32_t mine = mySeq_.load(std::memory_order_acquire);
        if (mine != lastMine_) { lastMine_ = mine; outSeq_ = 0x40000000u + mine; outHz_ = myHz_.load(std::memory_order_relaxed); outMode_ = -1; }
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

    // ------------------------------------------------ the scan (UI thread)
    void tick(double now) {
        if (listDirty_) { buildList(); listDirty_ = false; plan_.clear(); win_ = -1; }
        const bool fresh = measure();
        if (!on_) { state_ = Idle; return; }
        if (chans_.empty()) { msg_ = "keine Kanäle"; return; }
        const double c = centre_.load(), r = rate_.load();
        if (r <= 0) { msg_ = "kein IQ-Signal"; return; }
        if (state_ == Idle) { state_ = Scan; win_ = -1; plan_.clear(); }

        if (state_ == Hold) {
            if (fresh) {
                const float lv = level(chans_[(size_t)holdCh_].hz);
                if (lv >= sqlDb_ - 3.f) lastAbove_ = now;
                if (!hits_.empty()) { hits_.front().db = std::max(hits_.front().db, lv); hits_.front().seconds = now - holdStart_; }
            }
            if (skipReq_ || now - lastAbove_ > hangS_) { skipped_.insert(holdCh_); skipReq_ = false; state_ = Scan; scanFrom_ = holdCh_ + 1; if (!plan_.empty()) nextWindow(now); }
            return;
        }
        if (state_ == Settle) {
            if (now < settleUntil_) return;
            const bool there = std::fabs(c - tuneHz_) <= 1 || now > settleUntil_ + 1.5;   // a source that rounds the frequency: after 1.5 s anyway
            if (!there || pos_.load() < changePos_.load() + (uint64_t)fftN_ * 4) return;
            state_ = Scan;
            avgN_ = 0;   // fresh measurement for this stretch
            return;
        }
        // Scan: which channels are in the band now
        const double half = r * 0.45;
        std::vector<int> inBand, outBand;
        for (int i = 0; i < (int)chans_.size(); i++) (std::fabs(chans_[(size_t)i].hz - c) <= half - bw() / 2 ? inBand : outBand).push_back(i);
        if (!outBand.empty() && plan_.empty()) makePlan(r);
        if (!outBand.empty() && win_ < 0 && !plan_.empty()) { nextWindow(now); return; }
        if (!fresh || avgN_ < 2) return;
        // in the current stretch: the strongest channel above the squelch
        int best = -1;
        float bestDb = -1e9f;
        for (int i : inBand) {
            if (locked_.count(key(i))) continue;
            const float lv = level(chans_[(size_t)i].hz);
            if (skipped_.count(i)) { if (lv < sqlDb_ - 3.f) skipped_.erase(i); continue; }
            if (lv >= sqlDb_ && lv > bestDb) { bestDb = lv; best = i; }
        }
        seen_ = (int)inBand.size();
        outside_ = plan_.empty() ? (int)outBand.size() : 0;
        if (best >= 0) { hold(best, bestDb, now); return; }
        if (!plan_.empty()) {   // this stretch is quiet: on to the next one (after a short look)
            if (now - windowAt_ > 0.12) nextWindow(now);
        }
        msg_.clear();
    }

    // ------------------------------------------------ settings
    bool drawSettings() override {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        bool ch = false;
        ui::label("Scan");
        if (ui::toggle("##on", &on_)) { ch = true; state_ = Idle; skipped_.clear(); }
        ImGui::SameLine();
        ImGui::BeginDisabled(state_ != Hold);
        if (ImGui::Button("Weiter")) skipReq_ = true;
        ImGui::SameLine();
        if (ImGui::Button("Kanal sperren") && state_ == Hold) { locked_.insert(key(holdCh_)); skipReq_ = true; ch = true; }
        ImGui::EndDisabled();
        if (!locked_.empty()) { ImGui::SameLine(); if (ImGui::SmallButton(("Sperren aufheben (" + std::to_string(locked_.size()) + ")").c_str())) { locked_.clear(); ch = true; } }

        if (ui::comboI("Kanäle", "##lm", &listMode_, kListModes, 2)) { listDirty_ = true; ch = true; }
        if (listMode_ == 0) {
            ui::label("von / bis / Schritt");
            const float w = (ImGui::GetContentRegionAvail().x - 2 * ImGui::GetStyle().ItemSpacing.x) / 3;
            ImGui::SetNextItemWidth(w);
            if (ImGui::InputDouble("##a", &startKHz_, 0, 0, "%.3f kHz") || ImGui::IsItemDeactivatedAfterEdit()) { listDirty_ = true; ch = true; }
            ImGui::SameLine(); ImGui::SetNextItemWidth(w);
            if (ImGui::InputDouble("##b", &stopKHz_, 0, 0, "%.3f kHz") || ImGui::IsItemDeactivatedAfterEdit()) { listDirty_ = true; ch = true; }
            ImGui::SameLine(); ImGui::SetNextItemWidth(w);
            if (ImGui::InputDouble("##s", &stepKHz_, 0, 0, "%.3f kHz") || ImGui::IsItemDeactivatedAfterEdit()) { listDirty_ = true; ch = true; }
        } else {
            ImGui::TextUnformatted("Eine Zeile je Kanal: Frequenz in kHz, dann ein Name (z. B. „145500 Anruf 2 m“)");
            static char buf[16384];
            if (listText_.size() < sizeof buf) { std::copy(listText_.begin(), listText_.end(), buf); buf[listText_.size()] = 0; }
            if (ImGui::InputTextMultiline("##list", buf, sizeof buf, ImVec2(-1, 120 * dpi))) { listText_ = buf; listDirty_ = true; ch = true; }
        }
        if (ui::comboI("Kanalbreite", "##bw", &bwIdx_, kBwNames, 6)) { ch = true; avgN_ = 0; }
        ch |= ui::sliderF("Rauschsperre", "##sql", &sqlDb_, 3.f, 40.f, "%.0f dB über Rauschen");
        ch |= ui::sliderF("Nachlaufzeit", "##hang", &hangS_, 0.f, 15.f, "%.1f s");
        ImGui::SameLine(); ui::help("So lange bleibt der Scanner auf einem Kanal, nachdem das Signal weg ist (für Antworten im Funkverkehr).");

        ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
        ImGui::TextWrapped("%s", status().c_str());
        if (outside_ > 0) ImGui::TextWrapped("%d Kanäle liegen außerhalb des IQ-Bands, und die Quelle lässt sich nicht verstellen.", outside_);
        ImGui::TextWrapped("Der Empfänger hinter dem Scanner wird auf jeden Treffer gestellt (\"Folgt Klicks\" muss an sein).");
        ImGui::PopStyleColor();

        ImGui::Spacing();
        ImGui::Text("Treffer: %d", (int)hits_.size());
        ImGui::SameLine();
        if (ImGui::SmallButton("Leeren")) hits_.clear();
        ImGui::SameLine();
        if (ImGui::SmallButton("Speichern")) saveMsg_ = saveDecoderText(hitsCsv(), "Scanner", "csv");
        if (!saveMsg_.empty()) { ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextWrapped("%s", saveMsg_.c_str()); ImGui::PopStyleColor(); }
        if (ImGui::BeginTable("##hits", 5, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingStretchProp, ImVec2(-1, 160 * dpi))) {
            ImGui::TableSetupColumn("Zeit"); ImGui::TableSetupColumn("Frequenz"); ImGui::TableSetupColumn("Name"); ImGui::TableSetupColumn("Pegel"); ImGui::TableSetupColumn("Dauer");
            ImGui::TableHeadersRow();
            for (const Hit& h : hits_) {
                ImGui::TableNextRow();
                ImGui::TableNextColumn(); ImGui::TextUnformatted(h.time.c_str());
                ImGui::TableNextColumn(); ImGui::TextUnformatted(fmtHz(h.hz).c_str());
                ImGui::TableNextColumn(); ImGui::TextUnformatted(h.name.c_str());
                ImGui::TableNextColumn(); ImGui::Text("%.0f dB", h.db);
                ImGui::TableNextColumn(); ImGui::Text("%.0f s", h.seconds);
            }
            ImGui::EndTable();
        }
        return ch;
    }
    void drawWindows() override { tick(std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count()); }
    std::string status() const override {
        if (!on_) return "aus";
        if (state_ == Hold && holdCh_ < (int)chans_.size()) {
            const Channel& k = chans_[(size_t)holdCh_];
            return "hält " + fmtHz(k.hz) + (k.name.empty() ? "" : "  " + k.name);
        }
        if (!msg_.empty()) return msg_;
        if (!plan_.empty()) return "scannt  ·  Abschnitt " + std::to_string(std::max(win_, 0) + 1) + "/" + std::to_string(plan_.size()) + "  ·  " + std::to_string(chans_.size()) + " Kanäle";
        return "scannt  ·  " + std::to_string(seen_) + " Kanäle";
    }

    std::vector<Field> fields() override {
        Field a{"von_khz", [this] { return std::to_string(startKHz_); }, [this](const std::string& v) { startKHz_ = parseNum(v); listDirty_ = true; }};
        Field b{"bis_khz", [this] { return std::to_string(stopKHz_); }, [this](const std::string& v) { stopKHz_ = parseNum(v); listDirty_ = true; }};
        Field s{"schritt_khz", [this] { return std::to_string(stepKHz_); }, [this](const std::string& v) { stepKHz_ = parseNum(v); listDirty_ = true; }};
        Field l{"liste", [this] { std::string e = listText_; for (char& c : e) if (c == '\n') c = '|'; return e; },
                [this](const std::string& v) { listText_ = v; for (char& c : listText_) if (c == '|') c = '\n'; listDirty_ = true; }};
        Field g{"gesperrt", [this] { std::string e; for (long long k : locked_) e += std::to_string(k) + ";"; return e; },
                [this](const std::string& v) { locked_.clear(); std::stringstream ss(v); std::string t; while (std::getline(ss, t, ';')) if (!t.empty()) locked_.insert(std::atoll(t.c_str())); }};
        return {fieldBool("an", on_), fieldInt("art", listMode_, 0, 1), a, b, s, l, fieldInt("breite", bwIdx_, 0, 5),
                fieldFloat("rauschsperre", sqlDb_, 3.f, 40.f), fieldFloat("nachlauf", hangS_, 0.f, 15.f), g};
    }

    // tests
    void testSet(int mode, double a, double b, double s, const std::string& list, int bw, float sql, float hang) {
        listMode_ = mode; startKHz_ = a; stopKHz_ = b; stepKHz_ = s; listText_ = list; bwIdx_ = bw; sqlDb_ = sql; hangS_ = hang; listDirty_ = true; on_ = true; state_ = Idle;
    }
    std::vector<Hit> hits_;   // newest first
    bool on_ = false;
    bool skipReq_ = false;

private:
    enum State { Idle, Scan, Settle, Hold };
    double bw() const { return kBw[std::clamp(bwIdx_, 0, 5)]; }
    long long key(int i) const { return std::llround(chans_[(size_t)i].hz); }

    void buildList() {
        chans_.clear();
        if (listMode_ == 0) {
            const double a = std::min(startKHz_, stopKHz_) * 1e3, b = std::max(startKHz_, stopKHz_) * 1e3, st = std::max(0.01, stepKHz_) * 1e3;
            for (double f = a; f <= b + 0.5 && chans_.size() < 20000; f += st) chans_.push_back({std::round(f), ""});
        } else {
            std::stringstream ss(listText_);
            std::string ln;
            while (std::getline(ss, ln)) {
                size_t i = 0;
                while (i < ln.size() && (ln[i] == ' ' || ln[i] == '\t')) i++;
                if (i >= ln.size() || ln[i] == '#') continue;
                size_t j = i;
                while (j < ln.size() && ln[j] != ' ' && ln[j] != '\t') j++;
                const double khz = parseNum(ln.substr(i, j - i));
                if (!(khz > 0)) continue;
                std::string name = j < ln.size() ? ln.substr(j) : "";
                while (!name.empty() && (name.front() == ' ' || name.front() == '\t')) name.erase(name.begin());
                while (!name.empty() && (name.back() == '\r' || name.back() == ' ')) name.pop_back();
                chans_.push_back({khz * 1e3, name});
            }
            std::sort(chans_.begin(), chans_.end(), [](const Channel& x, const Channel& y) { return x.hz < y.hz; });
        }
        skipped_.clear();
        state_ = Idle;
    }

    // stretches of band for a tunable source: channels only above the centre (the DC spike of the stick stays out of every channel)
    void makePlan(double rate) {
        plan_.clear();
        if (!iqTunableFor(id)) return;
        const double guard = std::max(bw(), rate * 0.02), reach = rate * 0.45 - bw() / 2;
        size_t i = 0;
        while (i < chans_.size()) {
            const double centre = chans_[i].hz - guard;
            size_t j = i;
            while (j < chans_.size() && chans_[j].hz <= centre + reach) j++;
            plan_.push_back(centre);
            i = j;
        }
    }
    void nextWindow(double now) {
        if (plan_.empty()) return;
        win_ = (win_ + 1) % (int)plan_.size();
        // resume after a hold: the stretch with the next channel
        if (scanFrom_ >= 0) {
            const double f = chans_[(size_t)std::min(scanFrom_, (int)chans_.size() - 1)].hz;
            for (int w = 0; w < (int)plan_.size(); w++) if (f >= plan_[(size_t)w]) win_ = w;
            if (scanFrom_ >= (int)chans_.size()) win_ = 0;
            scanFrom_ = -1;
        }
        tuneHz_ = plan_[(size_t)win_];
        windowAt_ = now;
        std::string why;
        IqTunable* t = iqTunableFor(id);
        if (std::fabs(centre_.load() - tuneHz_) < 1) { windowAt_ = now; return; }   // already there
        if (!t || !t->tuneTo(tuneHz_, 0, &why)) { plan_.clear(); msg_ = why.empty() ? "Quelle lässt sich nicht verstellen" : why; return; }
        state_ = Settle;
        settleUntil_ = now + 0.15;
    }
    void hold(int i, float db, double now) {
        state_ = Hold;
        holdCh_ = i;
        holdStart_ = lastAbove_ = now;
        myHz_.store(chans_[(size_t)i].hz, std::memory_order_relaxed);
        mySeq_.fetch_add(1, std::memory_order_release);
        // the hit list: the same channel again soon after -> counted, not a new line
        char t[16];
        const std::time_t tt = std::time(nullptr);
        std::tm tmv{};
#ifdef _WIN32
        localtime_s(&tmv, &tt);
#else
        localtime_r(&tt, &tmv);
#endif
        std::strftime(t, sizeof t, "%H:%M:%S", &tmv);
        hits_.insert(hits_.begin(), Hit{t, chans_[(size_t)i].hz, chans_[(size_t)i].name, db, 0, 1});
        if (hits_.size() > 500) hits_.pop_back();
        msg_.clear();
    }
    std::string hitsCsv() const {
        std::string s = "Zeit;Frequenz_Hz;Name;Pegel_dB;Dauer_s\n";
        for (auto it = hits_.rbegin(); it != hits_.rend(); ++it) {
            char b[256];
            std::snprintf(b, sizeof b, "%s;%.0f;%s;%.1f;%.0f\n", it->time.c_str(), it->hz, it->name.c_str(), it->db, it->seconds);
            s += b;
        }
        return hits_.empty() ? std::string() : s;
    }

    // the spectrum of the newest samples: up to 4 FFTs averaged, then smoothed over a few frames; true when there was new data
    bool measure() {
        const double r = rate_.load();
        if (r <= 0) return false;
        int lg = 8;
        while ((1 << lg) < r / (bw() / 4) && lg < 16) lg++;
        const int N = 1 << lg;
        if (N != fftN_) { fftN_ = N; re_.resize((size_t)N); im_.resize((size_t)N); pw_.assign((size_t)N, 0.f); sm_.assign((size_t)N, 0.f); win_w_.resize((size_t)N); avgN_ = 0;
            for (int i = 0; i < N; i++) win_w_[(size_t)i] = (float)(0.5 - 0.5 * std::cos(2 * kPi * i / (N - 1))); }
        const uint64_t end = pos_.load(std::memory_order_acquire), from = changePos_.load();
        if (end == lastPos_ || end < from + (uint64_t)N) return false;
        lastPos_ = end;
        if (meteredCentre_ != centre_.load()) { meteredCentre_ = centre_.load(); avgN_ = 0; }
        const int frames = (int)std::min<uint64_t>(4, (end - from) / (uint64_t)N);
        std::fill(pw_.begin(), pw_.end(), 0.f);
        for (int f = 0; f < frames; f++) {
            const uint64_t s0 = end - (uint64_t)(f + 1) * (uint64_t)N;
            for (int i = 0; i < N; i++) { const cf32 v = hist_[(size_t)((s0 + (uint64_t)i) & (kHist - 1))]; re_[(size_t)i] = v.real() * win_w_[(size_t)i]; im_[(size_t)i] = v.imag() * win_w_[(size_t)i]; }
            dect2::fftSplit(re_.data(), im_.data(), lg, false);
            for (int k = 0; k < N; k++) { const int src = (k + N / 2) & (N - 1); pw_[(size_t)k] += re_[(size_t)src] * re_[(size_t)src] + im_[(size_t)src] * im_[(size_t)src]; }
        }
        const float a = avgN_ == 0 ? 1.f : 0.5f;
        for (int k = 0; k < N; k++) sm_[(size_t)k] += a * (pw_[(size_t)k] / (float)frames - sm_[(size_t)k]);
        avgN_++;
        // the floor: a low percentile of the middle 90 %
        std::vector<float> tmp(sm_.begin() + N / 20, sm_.end() - N / 20);
        std::nth_element(tmp.begin(), tmp.begin() + (long)tmp.size() / 5, tmp.end());
        floor_ = std::max(tmp[tmp.size() / 5], 1e-30f);
        return true;
    }
    // the channel's level over the noise floor (strongest bin), dB
    float level(double hz) const {
        const double c = centre_.load(), r = rate_.load();
        if (fftN_ == 0 || r <= 0 || sm_.empty()) return -99.f;
        const double binHz = r / fftN_;
        const int k0 = (int)std::floor((hz - bw() / 2 - c) / binHz) + fftN_ / 2, k1 = (int)std::ceil((hz + bw() / 2 - c) / binHz) + fftN_ / 2;
        float mx = 0;
        for (int k = std::max(0, k0); k <= std::min(fftN_ - 1, k1); k++) mx = std::max(mx, sm_[(size_t)k]);
        return mx > 0 ? 10.f * std::log10(mx / floor_) : -99.f;
    }

    // processing side
    std::vector<cf32> hist_;
    std::atomic<uint64_t> pos_{0}, changePos_{0};
    std::atomic<double> centre_{0}, rate_{0};
    std::atomic<uint32_t> mySeq_{0};
    std::atomic<double> myHz_{0};
    uint32_t lastUp_ = 0, lastMine_ = 0, outSeq_ = 0;
    int outMode_ = -1;
    double outHz_ = 0;

    // UI side
    int listMode_ = 0, bwIdx_ = 3;
    double startKHz_ = 144000, stopKHz_ = 146000, stepKHz_ = 12.5;
    std::string listText_ = "145500 Anruf 2 m\n433500 Anruf 70 cm\n";
    float sqlDb_ = 10.f, hangS_ = 2.f;
    bool listDirty_ = true;
    std::vector<Channel> chans_;
    std::set<long long> locked_;
    std::set<int> skipped_;
    std::vector<double> plan_;
    int win_ = -1, scanFrom_ = -1, holdCh_ = 0, seen_ = 0, outside_ = 0;
    State state_ = Idle;
    double tuneHz_ = 0, settleUntil_ = 0, windowAt_ = 0, holdStart_ = 0, lastAbove_ = 0, meteredCentre_ = 0;
    std::string msg_, saveMsg_;
    int fftN_ = 0, avgN_ = 0;
    uint64_t lastPos_ = 0;
    std::vector<float> re_, im_, pw_, sm_, win_w_;
    float floor_ = 1e-30f;
};

}  // namespace

Module* makeScanner() { return new Scanner(); }
void scannerTestSet(Module* m, int mode, double startKHz, double stopKHz, double stepKHz, const std::string& list, int bwIdx, float sqlDb, float hangS) {
    static_cast<Scanner*>(m)->testSet(mode, startKHz, stopKHz, stepKHz, list, bwIdx, sqlDb, hangS);
}
void scannerTestTick(Module* m, double now) { static_cast<Scanner*>(m)->tick(now); }
void scannerTestSkip(Module* m) { static_cast<Scanner*>(m)->skipReq_ = true; }
std::vector<std::pair<double, std::string>> scannerTestHits(Module* m) {
    std::vector<std::pair<double, std::string>> r;
    for (const auto& h : static_cast<Scanner*>(m)->hits_) r.push_back({h.hz, h.name});
    return r;
}
std::string scannerTestStatus(Module* m) { return m->status(); }

}  // namespace sw
