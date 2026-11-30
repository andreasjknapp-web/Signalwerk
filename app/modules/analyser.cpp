// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk module: spectrum analyser. It takes a stick of its own and sweeps it over a wide range (rtl_power style, OnAir's
// sweep/sweep.cpp): hop by hop, FFT power averaged in fixed bins, the hops stitched into one trace, the noise floor measured and the
// signals above it listed (with OnAir's activity log). Shows the trace, a max-hold and an average, a waterfall of the sweeps, and the
// signal list; exports CSV. While it runs, no other module can use the same stick.
#include "modules.h"
#include "dect2/sweep/sweep.h"
#include "rtl-sdr.h"
#include "ui/texture_pool.h"
#include "core/sticks.h"
#include "ui/stick_ui.h"
#include "ui/widgets.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <mutex>
#include <random>
#include <thread>

namespace sw {
namespace {
namespace sp = dect2::sweep;
constexpr double kPi = 3.14159265358979323846;

// ---------------------------------------------------------------- the stick as a sweep source (synchronous reads on the sweep thread)
class RtlSweepSource : public sp::SweepSource {
public:
    ~RtlSweepSource() override { close(); }
    bool open(int index, double rate, int gainTenth, int ppm, bool bias, std::string& err) {
        close();
        const int count = (int)rtlsdr_get_device_count();
        if (count == 0) { err = "Kein RTL-SDR-Stick gefunden (unter Windows einmal Zadig, siehe LIESMICH)."; return false; }
        if (rtlsdr_open(&dev_, (uint32_t)std::clamp(index, 0, count - 1)) < 0 || !dev_) { dev_ = nullptr; err = "Der Stick lässt sich nicht öffnen – benutzt ihn gerade ein anderes Modul oder Programm?"; return false; }
        rate_ = rate;
        rtlsdr_set_sample_rate(dev_, (uint32_t)rate);
        if (ppm) rtlsdr_set_freq_correction(dev_, ppm);
        if (gainTenth < 0) rtlsdr_set_tuner_gain_mode(dev_, 0);
        else { rtlsdr_set_tuner_gain_mode(dev_, 1); rtlsdr_set_tuner_gain(dev_, gainTenth); }
        rtlsdr_set_bias_tee(dev_, bias ? 1 : 0);
        rtlsdr_reset_buffer(dev_);
        bias_ = bias;
        return true;
    }
    void close() { if (dev_) { if (bias_) rtlsdr_set_bias_tee(dev_, 0); rtlsdr_close(dev_); dev_ = nullptr; } }
    bool retune(double hz, std::string& err) override {
        if (!dev_ || rtlsdr_set_center_freq(dev_, (uint32_t)std::clamp(hz, 0.0, 4.29e9)) < 0) { err = "Abstimmen fehlgeschlagen"; return false; }
        return true;
    }
    size_t capture(cf32* out, size_t n) override {
        size_t done = 0;
        while (done < n && dev_) {
            const size_t want = std::min<size_t>(n - done, kChunk / 2);
            const int bytes = (int)((want * 2 + 511) / 512 * 512);
            int got = 0;
            if (rtlsdr_read_sync(dev_, buf_, bytes, &got) < 0 || got <= 0) break;
            const size_t m = std::min<size_t>((size_t)got / 2, want);
            for (size_t i = 0; i < m; i++) out[done + i] = cf32((buf_[2 * i] - 127.4f) / 128.f, (buf_[2 * i + 1] - 127.4f) / 128.f);
            done += m;
        }
        return done;
    }
    double sampleRate() const override { return rate_; }
    void discard(double seconds) override {
        size_t k = (size_t)(seconds * rate_);
        std::vector<cf32> d(4096);
        while (k) { const size_t m = std::min<size_t>(k, d.size()); if (capture(d.data(), m) == 0) break; k -= m; }
    }
private:
    static constexpr size_t kChunk = 1 << 18;
    rtlsdr_dev_t* dev_ = nullptr;
    uint8_t buf_[kChunk];
    double rate_ = 2.4e6;
    bool bias_ = false;
};

// ---------------------------------------------------------------- a synthetic band (tests, the preview): a few carriers in noise
class FakeSweepSource : public sp::SweepSource {
public:
    struct Tone { double hz, amp; };
    std::vector<Tone> tones = {{88.6e6, 0.05}, {91.2e6, 0.2}, {95.8e6, 0.02}, {99.1e6, 0.1}, {104.3e6, 0.3}, {106.0e6, 0.004}};
    bool retune(double hz, std::string&) override { fc_ = hz; return true; }
    size_t capture(cf32* out, size_t n) override {
        std::normal_distribution<float> g(0.f, 0.003f);
        for (size_t i = 0; i < n; i++, t_++) {
            float re = g(rng_), im = g(rng_);
            for (const Tone& tn : tones) {
                if (std::fabs(tn.hz - fc_) > 0.45 * rate_) continue;
                const double ph = 2 * kPi * std::fmod((tn.hz - fc_) * (double)t_ / rate_, 1.0);
                re += (float)(tn.amp * std::cos(ph)); im += (float)(tn.amp * std::sin(ph));
            }
            out[i] = cf32(re, im);
        }
        return n;
    }
    double sampleRate() const override { return rate_; }
private:
    double rate_ = 2.4e6, fc_ = 0;
    uint64_t t_ = 0;
    std::mt19937 rng_{7};
};

struct Preset { const char* name; double lo, hi; };
const Preset kPresets[] = {
    {"UKW-Rundfunk 87,5–108 MHz", 87.5e6, 108e6}, {"Flugfunk 118–137 MHz", 118e6, 137e6}, {"2 m 144–146 MHz", 144e6, 146e6},
    {"DAB+ 174–240 MHz", 174e6, 240e6}, {"70 cm 430–440 MHz", 430e6, 440e6}, {"ISM 433 MHz", 433.0e6, 434.8e6}, {"PMR 446 MHz", 446.0e6, 446.2e6},
    {"SRD 868 MHz", 863e6, 870e6}, {"Kurzwelle 0,5–30 MHz (V4 / Direktabtastung)", 0.5e6, 30e6}, {"alles 24–1766 MHz", 24e6, 1766e6}};
const double kBins[] = {1000, 2500, 5000, 10000, 25000, 100000};
const char* const kBinNames[] = {"1 kHz", "2,5 kHz", "5 kHz", "10 kHz", "25 kHz", "100 kHz"};
const double kDwells[] = {0.005, 0.01, 0.02, 0.05, 0.1};
const char* const kDwellNames[] = {"5 ms", "10 ms", "20 ms", "50 ms", "100 ms"};
constexpr int kTexW = 1024, kTexH = 256;

ImU32 heat(float t) {
    t = std::clamp(t, 0.f, 1.f);
    const float s[5][3] = {{12, 14, 20}, {20, 60, 120}, {56, 189, 172}, {240, 200, 60}, {255, 255, 255}};
    const float x = t * 4.f; const int i = std::min(3, (int)x); const float f = x - (float)i;
    return IM_COL32((int)(s[i][0] + f * (s[i + 1][0] - s[i][0])), (int)(s[i][1] + f * (s[i + 1][1] - s[i][1])), (int)(s[i][2] + f * (s[i + 1][2] - s[i][2])), 255);
}

class Analyser : public Module {
public:
    ~Analyser() override { doStop(); if (tex_) ui::releaseTexture(tex_); }
    const char* typeId() const override { return "spectrum_analyser"; }

    // the rack starts / stops the analyser; "an" says whether it sweeps (and holds its stick) meanwhile
    bool start(std::string* error) override {
        wantRun_ = true;
        startTried_ = true;
        if (!on_) { doStop(); return true; }
        return doStart(error);
    }
    void stop() override { wantRun_ = false; doStop(); }
    std::string who() const { return title.empty() ? std::string("Spektrum-Analysator") : title; }
    bool doStart(std::string* error) {
        doStop();
        sp::SweepConfig c;
        c.startHz = std::min(lo_, hi_); c.stopHz = std::max(lo_, hi_);
        c.binHz = kBins[std::clamp(binIdx_, 0, 5)];
        c.dwellSec = kDwells[std::clamp(dwellIdx_, 0, 4)];
        c.settleSec = 0.01;
        c.thresholdDb = thrDb_;
        std::string err;
        if (fake_) src_ = std::make_unique<FakeSweepSource>();
        else {
            const int count = (int)rtlsdr_get_device_count();
            const int idx = std::clamp(device_, 0, std::max(0, count - 1));
            std::string taker;
            if (count > 0 && !sticks::claim(idx, id, who(), &taker))
                err = "Der Stick „" + sticks::displayName(idx) + "“ wird gerade von „" + taker + "“ benutzt. Analysator ausschalten, einen anderen Stick wählen oder den Stick dort freigeben.";
            else {
                if (count > 0) migrate(idx);
                const sticks::Config sc = sticks::config(idx);
                auto r = std::make_unique<RtlSweepSource>();
                const int g = gainTenth_ == sticks::kGainStick ? sc.gainTenth : gainTenth_;
                if (r->open(idx, 2.4e6, g, sc.ppm, sc.bias, err)) { src_ = std::move(r); usedIdx_ = idx; claimed_ = true; }
                else if (count > 0) sticks::release(idx, id);
            }
            if (!src_) {
                std::lock_guard<std::mutex> lk(mu_); error_ = err;
                if (error) *error = err;
                return false;
            }
        }
        {
            std::lock_guard<std::mutex> lk(mu_);
            error_.clear();
            if (c.startHz != cfgLo_ || c.stopHz != cfgHi_ || c.binHz != cfgBin_) { cur_ = sp::Sweep(); max_.clear(); avg_.clear(); nAvg_ = 0; history_.clear(); log_.clear(); clearTex_ = true; }
            cfgLo_ = c.startHz; cfgHi_ = c.stopHz; cfgBin_ = c.binHz;
        }
        cfgVer_ = sticks::configVersion();
        cancel_.store(false);
        running_.store(true);
        thread_ = std::thread([this, c] {
            std::string e;
            sp::runSchedule(*src_, c, [this](const sp::Sweep& s) { took(s); return !cancel_.load(); }, e, &cancel_);
            if (!e.empty() && !cancel_.load()) {
                std::lock_guard<std::mutex> lk(mu_);
                error_ = e == "the source ended" ? "Der Stick liefert keine Daten mehr (abgezogen, oder ein anderes Programm stört). Analysator aus- und wieder einschalten." : e;
            }
            // the sweep is over (error or cancel): the stick is closed at once, so other modules can have it
            if (auto* r = dynamic_cast<RtlSweepSource*>(src_.get())) r->close();
            running_.store(false);
        });
        return true;
    }
    void doStop() {
        cancel_.store(true);
        if (thread_.joinable()) thread_.join();
        if (auto* r = dynamic_cast<RtlSweepSource*>(src_.get())) r->close();
        src_.reset();
        if (claimed_) { sticks::release(usedIdx_, id); claimed_ = false; }
        running_.store(false);
    }
    // an old chain kept ppm and bias-T in the module: they belong to the stick now
    void migrate(int idx) {
        if (ppm_ == 0 && !bias_) return;
        sticks::Config c = sticks::config(idx);
        if (c.ppm == 0 && ppm_ != 0) c.ppm = ppm_;
        if (bias_) c.bias = true;
        sticks::setConfig(idx, c);
        ppm_ = 0; bias_ = false;
    }
    // UI thread: switched off / on, the stick asked back, the stick's settings changed, a sweep that ended by itself
    void housekeeping() {
        if (fake_) return;
        if (claimed_ && sticks::releaseRequested(usedIdx_, id)) {
            on_ = false; doStop();
            std::lock_guard<std::mutex> lk(mu_); error_ = "Stick freigegeben (Einstellungen): der Analysator ist ausgeschaltet.";
            return;
        }
        if (!on_) { if (src_) doStop(); return; }
        if (src_ && !running_.load()) { doStop(); return; }                                  // ended by an error: let the stick go, keep the message
        if (wantRun_ && !src_ && !startTried_) { startTried_ = true; doStart(nullptr); }     // switched on again while the chain runs (one try)
        if (src_ && running_.load() && sticks::configVersion() != cfgVer_) doStart(nullptr);   // new ppm / gain / bias-T: sweep again with them
    }
    // a finished sweep (sweep thread)
    void took(const sp::Sweep& s) {
        std::lock_guard<std::mutex> lk(mu_);
        cur_ = s;
        if (max_.size() != s.db.size()) { max_ = s.db; avg_ = s.db; nAvg_ = 0; }
        for (size_t i = 0; i < s.db.size(); i++) {
            max_[i] = std::max(max_[i], s.db[i]);
            avg_[i] += (s.db[i] - avg_[i]) / (float)std::min(nAvg_ + 1, 20);
        }
        nAvg_++;
        log_.update(s);
        history_.push_back(s);
        if (history_.size() > 200) history_.pop_front();
        sweeps_++;
        newRows_++;
    }
    void process(const Signal* const*, Signal*) override {}

    // ------------------------------------------------ drawing
    void view(double& f0, double& f1) const {
        const double lo = cfgLo_ > 0 ? cfgLo_ : std::min(lo_, hi_), hi = cfgHi_ > 0 ? cfgHi_ : std::max(lo_, hi_);
        const double span = (hi - lo) / zoom_;
        const double c = std::clamp((lo + hi) / 2 + pan_, lo + span / 2, hi - span / 2);
        f0 = c - span / 2; f1 = c + span / 2;
    }
    static float binMax(const std::vector<float>& v, const sp::Sweep& s, double a, double b) {
        if (v.empty() || s.binHz <= 0) return -200.f;
        long k0 = (long)std::floor((a - s.startHz) / s.binHz + 0.5), k1 = (long)std::floor((b - s.startHz) / s.binHz + 0.5);
        k0 = std::clamp(k0, 0L, (long)v.size() - 1); k1 = std::clamp(k1, k0, (long)v.size() - 1);
        float m = -200.f;
        for (long k = k0; k <= k1; k++) m = std::max(m, v[(size_t)k]);
        return m;
    }
    void updateTexture() {
        if (!tex_) tex_ = ui::takeTexture(kTexW, kTexH);
        double f0, f1;
        view(f0, f1);
        std::lock_guard<std::mutex> lk(mu_);
        if (clearTex_ || f0 != texF0_ || f1 != texF1_) {   // a new range or view: draw the history again
            clearTex_ = false; texF0_ = f0; texF1_ = f1;
            std::memset(tex_->Pixels, 0, (size_t)tex_->GetSizeInBytes());
            rows_ = 0; head_ = 0;
            newRows_ = std::min<int>((int)history_.size(), kTexH);
            ui::queueTextureRows(tex_, 0, kTexH);
        }
        const float lo = cur_.floorOverallDb - 3.f, hi = lo + 55.f;
        for (; newRows_ > 0; newRows_--) {
            const sp::Sweep& s = history_[history_.size() - (size_t)newRows_];
            head_ = (head_ + kTexH - 1) % kTexH;
            auto* px = (uint32_t*)tex_->GetPixelsAt(0, head_);
            for (int c = 0; c < kTexW; c++) {
                const double a = f0 + (f1 - f0) * c / kTexW, b = f0 + (f1 - f0) * (c + 1) / kTexW;
                px[c] = heat((binMax(s.db, s, a, b) - lo) / (hi - lo));
            }
            ui::queueTextureRows(tex_, head_, 1);
            rows_ = std::min(rows_ + 1, kTexH);
        }
    }
    void plot(ImDrawList* dl, ImVec2 a, ImVec2 b, bool interactive, const char* id) {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        double f0, f1;
        view(f0, f1);
        const double span = f1 - f0;
        dl->AddRectFilled(a, b, col::rgb(19, 22, 27), 4 * dpi);
        std::lock_guard<std::mutex> lk(mu_);
        if (cur_.db.empty()) {
            dl->AddText(ImVec2(a.x + 10, a.y + 10), col::faint, running_.load() ? "erster Durchlauf läuft …" : "Start drücken: der Analysator läuft mit der Kette");
            if (interactive) interact(a, b, f0, f1, id);
            return;
        }
        float pk = -200.f; for (float v : max_) pk = std::max(pk, v);
        const float dbLo = cur_.floorOverallDb - 12.f, dbHi = std::max(cur_.floorOverallDb + 50.f, pk + 6.f);
        auto dy = [&](float d) { return b.y - (b.y - a.y) * (std::clamp(d, dbLo, dbHi) - dbLo) / (dbHi - dbLo); };
        auto fx = [&](double f) { return a.x + (float)((f - f0) / span) * (b.x - a.x); };
        dl->PushClipRect(a, b, true);
        if (interactive) {   // grid
            double step = 1;
            for (double m = 1; m < 1e10; m *= 10) { if (span / m < 10) { step = m; break; } if (span / (2 * m) < 10) { step = 2 * m; break; } if (span / (5 * m) < 10) { step = 5 * m; break; } }
            const int dec = step >= 1e6 ? 0 : step >= 1e5 ? 1 : step >= 1e4 ? 2 : 3;
            ImGui::PushFont(fonts().mono, 0.f);
            for (double f = std::ceil(f0 / step) * step; f <= f1; f += step) {
                const float x = fx(f);
                dl->AddLine(ImVec2(x, a.y), ImVec2(x, b.y), col::rgb(40, 45, 55));
                char t[32]; std::snprintf(t, sizeof t, "%.*f", dec, f / 1e6);
                dl->AddText(ImVec2(x + 3, b.y - ImGui::GetFontSize() - 2), col::faint, t);
            }
            for (float d = std::ceil(dbLo / 10.f) * 10.f; d <= dbHi; d += 10.f) {
                if ((int)d % 20) continue;
                dl->AddLine(ImVec2(a.x, dy(d)), ImVec2(b.x, dy(d)), col::rgb(34, 38, 47));
                char t[8]; std::snprintf(t, sizeof t, "%.0f", d);
                dl->AddText(ImVec2(a.x + 3, dy(d) - ImGui::GetFontSize()), col::faint, t);
            }
            ImGui::PopFont();
        }
        const int cols = std::max(2, (int)(b.x - a.x));
        std::vector<ImVec2> pc((size_t)cols), pm((size_t)cols), pa((size_t)cols);
        for (int c = 0; c < cols; c++) {
            const double fa = f0 + span * c / cols, fb = f0 + span * (c + 1) / cols;
            pc[(size_t)c] = ImVec2(a.x + (float)c, dy(binMax(cur_.db, cur_, fa, fb)));
            pm[(size_t)c] = ImVec2(a.x + (float)c, dy(binMax(max_, cur_, fa, fb)));
            pa[(size_t)c] = ImVec2(a.x + (float)c, dy(binMax(avg_, cur_, fa, fb)));
        }
        if (showMax_) dl->AddPolyline(pm.data(), cols, col::rgb(240, 200, 60, 150), 0, 1.0f * dpi);
        if (showAvg_) dl->AddPolyline(pa.data(), cols, col::rgb(160, 120, 240, 200), 0, 1.0f * dpi);
        dl->AddPolyline(pc.data(), cols, col::accent, 0, 1.4f * dpi);
        dl->AddLine(ImVec2(a.x, dy(cur_.floorOverallDb + (float)thrDb_)), ImVec2(b.x, dy(cur_.floorOverallDb + (float)thrDb_)), col::rgb(255, 255, 255, 30));
        for (const sp::Detection& d : cur_.signals) {
            if (d.freqHz < f0 || d.freqHz > f1) continue;
            const float x = fx(d.freqHz);
            dl->AddTriangleFilled(ImVec2(x - 4 * dpi, a.y + 2), ImVec2(x + 4 * dpi, a.y + 2), ImVec2(x, a.y + 9 * dpi), col::rgb(240, 200, 60));
        }
        dl->PopClipRect();
        if (interactive) interact(a, b, f0, f1, id);
    }
    void waterfall(ImDrawList* dl, ImVec2 a, ImVec2 b) {
        updateTexture();
        dl->AddRectFilled(a, b, col::rgb(12, 14, 20));
        if (rows_ <= 0) return;
        const float h = b.y - a.y, px = std::max(1.f, h / kTexH);
        const int fit = std::min(rows_, (int)(h / px)), first = std::min(fit, kTexH - head_);
        const float v0 = (float)head_ / kTexH;
        dl->AddImage(tex_->GetTexRef(), a, ImVec2(b.x, a.y + first * px), ImVec2(0, v0), ImVec2(1, v0 + (float)first / kTexH));
        if (fit > first) dl->AddImage(tex_->GetTexRef(), ImVec2(a.x, a.y + first * px), ImVec2(b.x, a.y + fit * px), ImVec2(0, 0), ImVec2(1, (float)(fit - first) / kTexH));
    }
    void interact(ImVec2 a, ImVec2 b, double f0, double f1, const char* id) {
        ImGui::SetCursorScreenPos(a);
        ImGui::InvisibleButton(id, ImVec2(std::max(1.f, b.x - a.x), std::max(1.f, b.y - a.y)), ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight);
        const ImGuiIO& io = ImGui::GetIO();
        const double fm = f0 + (f1 - f0) * std::clamp((io.MousePos.x - a.x) / (b.x - a.x), 0.f, 1.f);
        if (ImGui::IsItemHovered()) {
            float lvl;
            { std::lock_guard<std::mutex> lk(mu_); lvl = binMax(cur_.db, cur_, fm - (f1 - f0) / 500, fm + (f1 - f0) / 500); }
            ImGui::SetTooltip("%.4f MHz  %.0f dB\nKlick: Frequenz kopieren", fm / 1e6, lvl);
            ImGui::GetWindowDrawList()->AddLine(ImVec2(io.MousePos.x, a.y), ImVec2(io.MousePos.x, b.y), col::rgb(255, 255, 255, 60));
            if (io.MouseWheel != 0) {
                const double lo = std::min(lo_, hi_), hi = std::max(lo_, hi_), oldZ = zoom_;
                zoom_ = std::clamp(zoom_ * (io.MouseWheel > 0 ? 1.5 : 1 / 1.5), 1.0, 2000.0);
                const double rel = (fm - (f0 + f1) / 2) / (f1 - f0);
                pan_ = (fm - rel * (f1 - f0) * oldZ / zoom_) - (lo + hi) / 2;
            }
            if (ImGui::IsMouseClicked(ImGuiMouseButton_Left)) {
                char t[32]; std::snprintf(t, sizeof t, "%.0f", fm);
                ImGui::SetClipboardText(t);
                copied_ = fm; copiedAt_ = ImGui::GetTime();
            }
        }
        if (ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Right)) pan_ -= io.MouseDelta.x / (b.x - a.x) * (f1 - f0);
    }
    void signalTable(float height) {
        std::vector<sp::SignalRecord> rec;
        { std::lock_guard<std::mutex> lk(mu_); rec = log_.records(); }
        std::sort(rec.begin(), rec.end(), [](const auto& x, const auto& y) { return x.freqHz < y.freqHz; });
        ImGui::Text("%zu Signale gefunden", rec.size());
        if (rec.empty()) return;
        if (ImGui::BeginTable("##sig", 5, ImGuiTableFlags_RowBg | ImGuiTableFlags_ScrollY | ImGuiTableFlags_SizingStretchProp, ImVec2(0, height))) {
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableSetupColumn("Frequenz"); ImGui::TableSetupColumn("Breite"); ImGui::TableSetupColumn("Spitze"); ImGui::TableSetupColumn("über Rauschen"); ImGui::TableSetupColumn("gesehen");
            ImGui::TableHeadersRow();
            ImGui::PushFont(fonts().mono, 0.f);
            for (const auto& r : rec) {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0); ImGui::Text("%.4f MHz", r.freqHz / 1e6);
                ImGui::TableSetColumnIndex(1); ImGui::Text("%.1f kHz", r.bwHz / 1e3);
                ImGui::TableSetColumnIndex(2); ImGui::Text("%.0f dB", r.peakDb);
                ImGui::TableSetColumnIndex(3); ImGui::Text("%.0f dB (max %.0f)", r.snrDb, r.maxSnrDb);
                ImGui::TableSetColumnIndex(4); ImGui::Text("%d×", r.count);
            }
            ImGui::PopFont();
            ImGui::EndTable();
        }
    }

    bool drawSettings() override {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        bool ch = false;
        const ImVec2 a = ImGui::GetCursorScreenPos();
        const float w = ImGui::GetContentRegionAvail().x;
        plot(ImGui::GetWindowDrawList(), a, ImVec2(a.x + w, a.y + 170 * dpi), true, "##ap");
        const ImVec2 a2 = ImGui::GetCursorScreenPos();
        waterfall(ImGui::GetWindowDrawList(), a2, ImVec2(a2.x + w, a2.y + 110 * dpi));
        ImGui::SetCursorScreenPos(ImVec2(a2.x, a2.y + 110 * dpi + 4));
        statusLine();
        if (ImGui::Button(bigOpen_ ? "Großes Fenster schließen" : "Großes Fenster öffnen")) { bigOpen_ = !bigOpen_; ch = true; }
        ImGui::SameLine();
        if (ImGui::Button("Max zurücksetzen")) { std::lock_guard<std::mutex> lk(mu_); max_ = cur_.db; }
        ImGui::SameLine();
        if (ImGui::Button("ganzer Bereich")) { zoom_ = 1; pan_ = 0; }

        ui::heading("Bereich");
        ui::label("Vorlage");
        if (ImGui::BeginCombo("##pre", "wählen …")) {
            for (const Preset& p : kPresets) if (ImGui::Selectable(p.name)) { lo_ = p.lo; hi_ = p.hi; zoom_ = 1; pan_ = 0; ch = true; }
            ImGui::EndCombo();
        }
        double lo = lo_ / 1e6, hi = hi_ / 1e6;
        ui::label("von");
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        if (ImGui::InputDouble("##lo", &lo, 0, 0, "%.3f MHz", ImGuiInputTextFlags_EnterReturnsTrue) || ImGui::IsItemDeactivatedAfterEdit()) { lo_ = std::clamp(lo, 0.5, 1766.0) * 1e6; ch = true; }
        ui::label("bis");
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        if (ImGui::InputDouble("##hi", &hi, 0, 0, "%.3f MHz", ImGuiInputTextFlags_EnterReturnsTrue) || ImGui::IsItemDeactivatedAfterEdit()) { hi_ = std::clamp(hi, 0.5, 1766.0) * 1e6; ch = true; }
        ch |= ui::comboI("Auflösung", "##bin", &binIdx_, kBinNames, 6);
        ch |= ui::comboI("Verweilzeit", "##dw", &dwellIdx_, kDwellNames, 5);
        float t = (float)thrDb_;
        if (ui::sliderF("Signal ab", "##thr", &t, 3.f, 30.f, "%.0f dB über Rauschen")) { thrDb_ = t; ch = true; }
        if (ch && running_.load()) restartPending_ = true;
        if (restartPending_) {
            ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * dpi);
            if (ImGui::Button("Übernehmen (Durchlauf neu starten)")) { restartPending_ = false; doStart(nullptr); }
        }
        ui::heading("Anzeige");
        ui::label("Max-Halten");
        ch |= ui::toggle("##mx", &showMax_);
        ui::label("Mittelwert");
        ch |= ui::toggle("##av", &showAvg_);
        ui::heading("Stick");
        ui::label("Analysator an");
        if (ui::toggle("##on", &on_)) { ch = true; startTried_ = false; if (on_) { std::lock_guard<std::mutex> lk(mu_); error_.clear(); } }
        ImGui::SameLine(); ui::help("Aus: der Analysator läuft nicht mit und lässt den Stick frei – z. B. für das RTL-SDR-Modul.");
        {
            const auto& list = sticks::list();
            auto nameOf = [&](int i) {
                std::string t = std::to_string(i + 1) + "  " + sticks::displayName(i);
                const std::string u = sticks::userOf(i);
                if (!u.empty() && !(claimed_ && i == usedIdx_)) t += "  (benutzt von " + u + ")";
                return t;
            };
            ui::label("Stick");
            const std::string shown = list.empty() ? "kein Stick gefunden" : nameOf(std::clamp(device_, 0, (int)list.size() - 1));
            ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
            if (ImGui::BeginCombo("##dev", shown.c_str())) {
                for (const auto& x : list)
                    if (ImGui::Selectable(nameOf(x.index).c_str(), x.index == device_)) { device_ = x.index; ch = true; if (src_) doStart(nullptr); }
                ImGui::EndCombo();
            }
            const char* modes[] = {"wie Stick", "automatisch", "von Hand"};
            int mode = gainTenth_ == sticks::kGainStick ? 0 : gainTenth_ < 0 ? 1 : 2;
            ui::label("Verstärkung");
            ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
            if (ImGui::Combo("##gm", &mode, modes, 3)) { gainTenth_ = mode == 0 ? sticks::kGainStick : mode == 1 ? -1 : 300; ch = true; restartPending_ = running_.load(); }
            if (gainTenth_ >= 0) { float g = gainTenth_ / 10.f; if (ui::sliderF("Stufe", "##g", &g, 0.f, 49.6f, "%.1f dB")) { gainTenth_ = (int)std::lround(g * 10); ch = true; restartPending_ = running_.load(); } }
            if (!list.empty() && ImGui::CollapsingHeader("Einstellungen des Sticks (Korrektur, Bias-T, Verstärkung)")) {
                ImGui::Indent(8 * dpi);
                ui::stickPanel(std::clamp(device_, 0, (int)list.size() - 1));
                ImGui::Unindent(8 * dpi);
            }
        }
        ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
        ImGui::TextWrapped("Ein Stick kann nur von einem Modul benutzt werden. Läuft ein RTL-SDR-Modul auf demselben Stick, bekommt es ihn zuerst; "
                           "den Analysator dann ausschalten oder einen zweiten Stick wählen.");
        ImGui::PopStyleColor();
        ui::heading("Signale");
        signalTable(200 * dpi);
        if (gSaveDialog) {
            if (ImGui::Button("Signale als CSV …")) {
                const std::string p = gSaveDialog("Signalliste speichern", "Signale.csv", FileCsv);
                std::vector<sp::SignalRecord> rec; { std::lock_guard<std::mutex> lk(mu_); rec = log_.records(); }
                std::string e;
                if (!p.empty() && !sp::writeSignalsCsv(p, rec, e)) { std::lock_guard<std::mutex> lk(mu_); error_ = e; }
            }
            ImGui::SameLine();
            if (ImGui::Button("Durchläufe als CSV …")) {
                const std::string p = gSaveDialog("Durchläufe speichern", "Durchlaeufe.csv", FileCsv);
                std::vector<sp::Sweep> h; { std::lock_guard<std::mutex> lk(mu_); h.assign(history_.begin(), history_.end()); }
                std::string e;
                if (!p.empty() && !sp::writeCsv(p, h, e)) { std::lock_guard<std::mutex> lk(mu_); error_ = e; }
            }
        }
        if (ImGui::Button("Signalliste leeren")) { std::lock_guard<std::mutex> lk(mu_); log_.clear(); }
        return ch;
    }
    void statusLine() {
        std::lock_guard<std::mutex> lk(mu_);
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
        if (!cur_.db.empty())
            ImGui::TextWrapped("%d Durchläufe  ·  %.2f s je Durchlauf  ·  %d Sprünge  ·  Rauschboden %.0f dB  ·  %zu Signale", sweeps_, cur_.elapsedSec, cur_.hops,
                        cur_.floorOverallDb, cur_.signals.size());
        else ImGui::TextUnformatted(running_.load() ? "läuft …" : "steht");
        ImGui::PopStyleColor();
        if (ImGui::GetTime() - copiedAt_ < 2.0) ImGui::TextColored(col::v(col::accent), "%.4f MHz kopiert", copied_ / 1e6);
        if (!error_.empty()) ImGui::TextColored(col::v(col::bad), "%s", error_.c_str());
    }
    void drawWindows() override {
        housekeeping();
        if (!bigOpen_) return;
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        ImGui::SetNextWindowSize(ImVec2(1200 * dpi, 720 * dpi), ImGuiCond_FirstUseEver);
        char name[96]; std::snprintf(name, sizeof name, "%s###analyser%d", title.empty() ? "Spektrum-Analysator" : title.c_str(), id);
        if (ImGui::Begin(name, &bigOpen_, ImGuiWindowFlags_NoCollapse)) {
            const ImVec2 a = ImGui::GetCursorScreenPos(), av = ImGui::GetContentRegionAvail();
            const float hp = std::max(120.f, av.y * 0.45f), hw = std::max(60.f, av.y * 0.25f);
            plot(ImGui::GetWindowDrawList(), a, ImVec2(a.x + av.x, a.y + hp), true, "##apw");
            const ImVec2 a2 = ImGui::GetCursorScreenPos();
            waterfall(ImGui::GetWindowDrawList(), a2, ImVec2(a2.x + av.x, a2.y + hw));
            ImGui::SetCursorScreenPos(ImVec2(a2.x, a2.y + hw + 4));
            statusLine();
            signalTable(std::max(60.f, ImGui::GetContentRegionAvail().y - 4));
        }
        ImGui::End();
    }
    float boxViewHeight() const override { return 70.f; }
    void drawBox(void* d, float x0, float y0, float x1, float y1) override {
        auto* dl = static_cast<ImDrawList*>(d);
        const float mid = y0 + (y1 - y0) * 0.55f;
        plot(dl, ImVec2(x0, y0), ImVec2(x1, mid), false, nullptr);
        waterfall(dl, ImVec2(x0, mid + 1), ImVec2(x1, y1));
    }
    std::string status() const override {
        char t[96];
        std::snprintf(t, sizeof t, "%.1f–%.1f MHz%s", std::min(lo_, hi_) / 1e6, std::max(lo_, hi_) / 1e6, !on_ ? "  ·  aus (Stick frei)" : running_.load() ? "  ·  läuft" : "");
        return t;
    }
    bool hasProblem() const override { std::lock_guard<std::mutex> lk(mu_); return !error_.empty(); }
    std::vector<Field> fields() override {
        return {fieldDouble("von_hz", lo_), fieldDouble("bis_hz", hi_), fieldInt("aufloesung", binIdx_, 0, 5), fieldInt("verweilzeit", dwellIdx_, 0, 4),
                fieldDouble("schwelle_db", thrDb_), fieldBool("max_halten", showMax_), fieldBool("mittelwert", showAvg_), fieldInt("stick", device_, 0, 7),
                fieldInt("verstaerkung_zehntel_db", gainTenth_, -2, 600), fieldInt("ppm", ppm_, -200, 200), fieldBool("bias_t", bias_), fieldBool("grosses_fenster", bigOpen_),
                fieldBool("an", on_)};
    }
    static Field fieldDouble(const char* k, double& v) {
        return {k, [&v] { char t[32]; std::snprintf(t, sizeof t, "%.0f", v); return std::string(t); }, [&v](const std::string& s) { try { v = std::stod(s); } catch (...) {} }};
    }

    // tests and the preview: a synthetic band instead of the stick
    void useFake(double lo, double hi) { fake_ = true; lo_ = lo; hi_ = hi; }
    int sweeps() { std::lock_guard<std::mutex> lk(mu_); return sweeps_; }
    std::vector<sp::SignalRecord> signals() { std::lock_guard<std::mutex> lk(mu_); return log_.records(); }

private:
    std::unique_ptr<sp::SweepSource> src_;
    std::thread thread_;
    std::atomic<bool> cancel_{false}, running_{false};
    double lo_ = 87.5e6, hi_ = 108e6, thrDb_ = 8, cfgLo_ = 0, cfgHi_ = 0, cfgBin_ = 0;
    int binIdx_ = 3, dwellIdx_ = 1, device_ = 0, gainTenth_ = sticks::kGainStick, ppm_ = 0, usedIdx_ = 0;
    unsigned cfgVer_ = 0;
    bool on_ = true, wantRun_ = false, claimed_ = false, startTried_ = false;   // ppm_ / bias_: only from old chains (now the stick's)
    bool bias_ = false, showMax_ = true, showAvg_ = false, bigOpen_ = false, fake_ = false, restartPending_ = false;
    double zoom_ = 1, pan_ = 0, copied_ = 0, copiedAt_ = -10;
    mutable std::mutex mu_;
    sp::Sweep cur_;
    std::vector<float> max_, avg_;
    int nAvg_ = 0, sweeps_ = 0, newRows_ = 0;
    std::deque<sp::Sweep> history_;
    sp::SignalLog log_;
    std::string error_;
    ImTextureData* tex_ = nullptr;
    int head_ = 0, rows_ = 0;
    double texF0_ = 0, texF1_ = 0;
    bool clearTex_ = true;
};

}  // namespace

Module* makeAnalyser() { return new Analyser(); }
void analyserUseFake(Module* m, double lo, double hi) { static_cast<Analyser*>(m)->useFake(lo, hi); }
int analyserSweeps(Module* m) { return static_cast<Analyser*>(m)->sweeps(); }
std::vector<std::pair<double, double>> analyserSignals(Module* m) {
    std::vector<std::pair<double, double>> v;
    for (const auto& r : static_cast<Analyser*>(m)->signals()) v.push_back({r.freqHz, r.snrDb});
    return v;
}

}  // namespace sw
