// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk modules for IQ: a test source (a few synthetic stations, so a receiver chain can be tried without a stick), the noise
// blanker (OnAir's, IQ in and out), and the spectrum explorer (spectrum and waterfall of the IQ band; a click tunes the receivers
// after it, the wheel zooms, the right mouse button pans).
#include "modules.h"
#include "dect2/dsp/dsp_compat.h"
#include "dect2/general/noise_blanker.h"
#include "ui/widgets.h"
#include "ui/texture_pool.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

namespace sw {
namespace {

constexpr double kPi = 3.14159265358979323846;

// ================================================================ IQ test signal

const double kTestRates[] = {240000, 1024000, 2048000};
const char* const kTestRateNames[] = {"240 kS/s", "1,024 MS/s", "2,048 MS/s"};

struct Osc {   // a rotating phasor
    double re = 1, im = 0, sr = 1, si = 0; int k = 0;
    void set(double hz, double fs) { const double w = 2 * kPi * hz / fs; sr = std::cos(w); si = std::sin(w); }
    void step() { const double r = re * sr - im * si, i = re * si + im * sr; re = r; im = i; if (++k >= 1024) { k = 0; const double m = std::sqrt(re * re + im * im); re /= m; im /= m; } }
};

class IqTestSignal : public Module {
public:
    const char* typeId() const override { return "iq_test"; }
    std::vector<PortDesc> outputs() const override { return {{"IQ", PortType::IQ}}; }
    void process(const Signal* const*, Signal* out) override {
        Signal& o = out[0];
        const double fs = kTestRates[std::clamp(rateIdx_.load(), 0, 2)];
        if (fs != fs_) setup(fs);
        o.iqRate = fs;
        o.centreHz = centreHz_.load();
        o.markSeq = 0;
        const size_t n = (size_t)std::lround(fs / 100.0);
        o.iq.resize(n);
        const bool spikes = spikes_.load(std::memory_order_relaxed);
        const float noise = std::pow(10.f, noiseDb_.load(std::memory_order_relaxed) / 20.f);
        for (size_t i = 0; i < n; i++) {
            // AM at +50 kHz: 60 % with 1 kHz and 400 Hz
            const double am = 0.05 * (1 + 0.35 * t1k_.im + 0.25 * t400_.im);
            double re = am * amC_.re, im = am * amC_.im;
            // USB at -20 kHz: two tones, 800 and 1700 Hz above the suppressed carrier
            re += 0.02 * (usb1_.re + usb2_.re); im += 0.02 * (usb1_.im + usb2_.im);
            // CW at +10 kHz, 0.3 s on, 0.2 s off
            const bool key = std::fmod(t_, 0.5) < 0.3;
            if (key) { re += 0.03 * cw_.re; im += 0.03 * cw_.im; }
            // NFM at -60 kHz: 1 kHz tone, 2.5 kHz deviation
            fmPh_ += 2 * kPi * (-60000.0 + 2500.0 * t1k_.im) / fs;
            if (fmPh_ > kPi) fmPh_ -= 2 * kPi; else if (fmPh_ < -kPi) fmPh_ += 2 * kPi;
            if (fs > 130000) { re += 0.04 * std::cos(fmPh_); im += 0.04 * std::sin(fmPh_); }
            // noise (two uniforms per component) and, if wanted, ignition-like spikes every 20 ms
            re += noise * (rnd() + rnd() - 1.0); im += noise * (rnd() + rnd() - 1.0);
            if (spikes && std::fmod(t_, 0.02) < 3.0 / fs) { re += 0.6; im -= 0.4; }
            o.iq[i] = cf32((float)re, (float)im);
            amC_.step(); usb1_.step(); usb2_.step(); cw_.step(); t1k_.step(); t400_.step();
            t_ += 1.0 / fs;
        }
        o.silent = false;
    }
    void setup(double fs) {
        fs_ = fs;
        amC_.set(50000, fs); usb1_.set(-20000 + 800, fs); usb2_.set(-20000 + 1700, fs); cw_.set(10000, fs);
        t1k_.set(1000, fs); t400_.set(400, fs);
    }
    double rnd() { s_ ^= s_ << 13; s_ ^= s_ >> 7; s_ ^= s_ << 17; return (double)(s_ >> 11) * (1.0 / 9007199254740992.0); }
    bool drawSettings() override {
        bool ch = false;
        int r = rateIdx_.load();
        if (ui::comboI("Abtastrate", "##r", &r, kTestRateNames, 3)) { rateIdx_.store(r); ch = true; }
        double mhz = centreHz_.load() / 1e6;
        ui::label("Mitte");
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        if (ImGui::InputDouble("##c", &mhz, 0.01, 1.0, "%.6f MHz")) { centreHz_.store(mhz * 1e6); ch = true; }
        float nd = noiseDb_.load();
        if (ui::sliderF("Rauschen", "##n", &nd, -90.f, -20.f, "%.0f dBFS")) { noiseDb_.store(nd); ch = true; }
        ui::label("Zündfunken");
        bool sp = spikes_.load();
        if (ui::toggle("##sp", &sp)) { spikes_.store(sp); ch = true; }
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
        ImGui::TextWrapped("Sender relativ zur Mitte: AM +50 kHz (1 kHz und 400 Hz), USB −20 kHz (zwei Töne), CW +10 kHz, NFM −60 kHz "
                           "(1 kHz Ton; nicht bei 240 kS/s).");
        ImGui::PopStyleColor();
        return ch;
    }
    std::string status() const override { char t[48]; std::snprintf(t, sizeof t, "%.3f MHz  ·  %s", centreHz_.load() / 1e6, kTestRateNames[rateIdx_.load()]); return t; }
    std::vector<Field> fields() override {
        return {{"mitte_hz", [this] { char t[32]; std::snprintf(t, sizeof t, "%.0f", centreHz_.load()); return std::string(t); },
                 [this](const std::string& s) { try { centreHz_.store(std::stod(s)); } catch (...) {} }},
                {"rate", [this] { return std::to_string(rateIdx_.load()); }, [this](const std::string& s) { try { rateIdx_.store(std::clamp(std::stoi(s), 0, 2)); } catch (...) {} }},
                fieldAtomicFloat("rauschen_db", noiseDb_, -90.f, -20.f), fieldAtomicBool("zuendfunken", spikes_)};
    }
    void setupForTest(int rateIdx, double c) { rateIdx_.store(rateIdx); centreHz_.store(c); }
private:
    std::atomic<int> rateIdx_{1};
    std::atomic<double> centreHz_{7.1e6};
    std::atomic<float> noiseDb_{-60.f};
    std::atomic<bool> spikes_{false};
    double fs_ = 0, t_ = 0, fmPh_ = 0;
    Osc amC_, usb1_, usb2_, cw_, t1k_, t400_;
    uint64_t s_ = 0x9E3779B97F4A7C15ull;
};

// ================================================================ noise blanker

class IqNoiseBlanker : public Module {
public:
    const char* typeId() const override { return "iq_nb"; }
    std::vector<PortDesc> inputs() const override { return {{"IQ", PortType::IQ}}; }
    std::vector<PortDesc> outputs() const override { return {{"IQ", PortType::IQ}}; }
    void process(const Signal* const* in, Signal* out) override {
        if (!in[0]) { out[0].iq.clear(); out[0].silent = true; return; }
        out[0].copyFrom(*in[0]);
        if (in[0]->iq.empty() || in[0]->iqRate <= 0) return;
        nb_.setThresholdDb(thrDb_.load(std::memory_order_relaxed));
        n_ += out[0].iq.size();
        nb_.process(out[0].iq, in[0]->iqRate);
        if (n_ > (uint64_t)in[0]->iqRate) {   // share blanked over about a second
            const uint64_t b = nb_.blanked();
            pct_.store((float)(100.0 * (double)(b - lastB_) / (double)n_));
            lastB_ = b; n_ = 0;
        }
    }
    bool drawSettings() override {
        bool ch = false;
        float t = thrDb_.load();
        if (ui::sliderF("Schwelle", "##t", &t, 6.f, 30.f, "%.0f dB über Mittel")) { thrDb_.store(t); ch = true; }
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
        ImGui::TextWrapped("Blendet kurze Störspitzen (Zündfunken, Weidezaun, Schaltnetzteile) im ganzen IQ-Band aus, bevor ein Empfänger sie "
                           "hört. Niedrige Schwelle: greift öfter, kann bei starken Sendern im Band selbst stören.");
        ImGui::Text("ausgeblendet: %.2f %%", pct_.load());
        ImGui::PopStyleColor();
        return ch;
    }
    std::string status() const override { char t[48]; std::snprintf(t, sizeof t, "%.0f dB  ·  %.2f %% aus", thrDb_.load(), pct_.load()); return t; }
    std::vector<Field> fields() override { return {fieldAtomicFloat("schwelle_db", thrDb_, 6.f, 30.f)}; }
private:
    dect2::NoiseBlanker nb_;
    std::atomic<float> thrDb_{12.f}, pct_{0.f};
    uint64_t n_ = 0, lastB_ = 0;
};

// ================================================================ spectrum explorer

std::atomic<uint32_t> gMarkSeq{0};

constexpr int kTexW = 1024, kTexH = 256;

const int kFftSizes[] = {1024, 2048, 4096, 8192, 16384};
const char* const kFftNames[] = {"1024", "2048", "4096", "8192", "16384"};
const char* const kSnapNames[] = {"aus", "100 Hz", "1 kHz", "5 kHz", "9 kHz", "10 kHz", "12,5 kHz", "25 kHz"};
const double kSnaps[] = {1, 100, 1000, 5000, 9000, 10000, 12500, 25000};

ImU32 heat(float t) {   // 0..1 -> dark blue .. teal .. yellow .. white
    t = std::clamp(t, 0.f, 1.f);
    const float stops[5][3] = {{12, 14, 20}, {20, 60, 120}, {56, 189, 172}, {240, 200, 60}, {255, 255, 255}};
    const float x = t * 4.f; const int i = std::min(3, (int)x); const float f = x - (float)i;
    return IM_COL32((int)(stops[i][0] + f * (stops[i + 1][0] - stops[i][0])), (int)(stops[i][1] + f * (stops[i + 1][1] - stops[i][1])),
                    (int)(stops[i][2] + f * (stops[i + 1][2] - stops[i][2])), 255);
}

class IqExplorer : public Module {
public:
    static constexpr int kHist = 1 << 16;
    IqExplorer() : hist_(kHist, cf32(0, 0)) {}
    ~IqExplorer() override { if (tex_) ui::releaseTexture(tex_); }
    const char* typeId() const override { return "iq_explorer"; }
    std::vector<PortDesc> inputs() const override { return {{"IQ", PortType::IQ}}; }
    std::vector<PortDesc> outputs() const override { return {{"IQ", PortType::IQ}}; }

    void process(const Signal* const* in, Signal* out) override {
        if (!in[0]) { out[0].iq.clear(); out[0].silent = true; return; }
        out[0].copyFrom(*in[0]);
        const uint32_t seq = mySeq_.load(std::memory_order_acquire);
        if (seq > out[0].markSeq) { out[0].markSeq = seq; out[0].markHz = myHz_.load(std::memory_order_relaxed); out[0].markMode = -1; }
        if (in[0]->silent || in[0]->iq.empty()) return;
        centre_.store(in[0]->centreHz, std::memory_order_relaxed);
        rate_.store(in[0]->iqRate, std::memory_order_relaxed);
        uint64_t p = pos_.load(std::memory_order_relaxed);
        for (const cf32 v : in[0]->iq) hist_[(size_t)(p++ & (kHist - 1))] = v;
        pos_.store(p, std::memory_order_release);
    }

    // ------------------------------------------------ spectrum (UI thread, once per frame)
    void update() {
        const int frame = ImGui::GetFrameCount();
        if (frame == lastFrame_) return;
        lastFrame_ = frame;
        const uint64_t end = pos_.load(std::memory_order_acquire);
        const int N = kFftSizes[std::clamp(fftIdx_, 0, 4)];
        if ((int)db_.size() != N) { db_.assign((size_t)N, -150.f); sm_.assign((size_t)N, -150.f); re_.resize((size_t)N); im_.resize((size_t)N); win_.resize((size_t)N);
            double s = 0;
            for (int i = 0; i < N; i++) {   // Blackman-Harris
                const double x = 2 * kPi * i / (N - 1);
                win_[(size_t)i] = (float)(0.35875 - 0.48829 * std::cos(x) + 0.14128 * std::cos(2 * x) - 0.01168 * std::cos(3 * x));
                s += win_[(size_t)i];
            }
            winSum_ = (float)s;
        }
        if (end == lastPos_ || end < (uint64_t)N) return;
        lastPos_ = end;
        for (int i = 0; i < N; i++) { const cf32 v = hist_[(size_t)((end - (uint64_t)N + (uint64_t)i) & (kHist - 1))]; re_[(size_t)i] = v.real() * win_[(size_t)i]; im_[(size_t)i] = v.imag() * win_[(size_t)i]; }
        int lg = 0; while ((1 << lg) < N) lg++;
        dect2::fftSplit(re_.data(), im_.data(), lg, false);
        const float norm = 20.f * std::log10(winSum_);
        const float a = 1.f - avg_ * 0.9f;
        for (int k = 0; k < N; k++) {
            const int src = (k + N / 2) & (N - 1);   // index 0 = lowest frequency
            const float p = re_[(size_t)src] * re_[(size_t)src] + im_[(size_t)src] * im_[(size_t)src];
            const float d = (p > 0 ? 10.f * std::log10(p) : -200.f) - norm;
            db_[(size_t)k] = d;
            float& s = sm_[(size_t)k];
            s = s < -149.f ? d : s + a * (d - s);
        }
        // noise floor: a low percentile of the smoothed spectrum (for the automatic colours)
        std::vector<float> tmp(sm_);
        std::nth_element(tmp.begin(), tmp.begin() + (long)tmp.size() / 5, tmp.end());
        const float fl = tmp[tmp.size() / 5];
        floor_ = floor_ < -199.f ? fl : floor_ + 0.05f * (fl - floor_);
        const float pk = *std::max_element(sm_.begin(), sm_.end());
        peak_ = peak_ < -199.f ? pk : std::max(pk, peak_ - 0.05f);   // the top of the scale falls slowly
        pushRow();
    }
    // the visible part of the band
    void view(double& f0, double& f1) const {
        const double c = centre_.load(), r = rate_.load() > 0 ? rate_.load() : 1;
        const double span = r / zoom_;
        double vc = c + pan_;
        vc = std::clamp(vc, c - r / 2 + span / 2, c + r / 2 - span / 2);
        f0 = vc - span / 2; f1 = vc + span / 2;
    }
    float bandDb(double f0, double f1, bool smooth) const {   // the highest bin between two frequencies
        const int N = (int)db_.size();
        if (N == 0) return -150.f;
        const double c = centre_.load(), r = rate_.load() > 0 ? rate_.load() : 1;
        int k0 = (int)std::floor((f0 - (c - r / 2)) / r * N), k1 = (int)std::floor((f1 - (c - r / 2)) / r * N);
        k0 = std::clamp(k0, 0, N - 1); k1 = std::clamp(k1, k0, N - 1);
        const std::vector<float>& v = smooth ? sm_ : db_;
        float m = -200.f;
        for (int k = k0; k <= k1; k++) m = std::max(m, v[(size_t)k]);
        return m;
    }
    void colourRange(float& lo, float& hi) const {
        if (autoCol_) { lo = floor_ - 3.f; hi = floor_ + 55.f; }
        else { lo = wfLo_; hi = wfHi_; }
    }
    void pushRow() {
        const double now = ImGui::GetTime();
        if (now - lastRow_ < 1.0 / rowsPerSec_) return;
        lastRow_ = now;
        if (!tex_) tex_ = ui::takeTexture(kTexW, kTexH);
        double f0, f1;
        view(f0, f1);
        if (f0 != rowF0_ || f1 != rowF1_) {   // a new view: start the waterfall again
            rowF0_ = f0; rowF1_ = f1;
            std::memset(tex_->Pixels, 0, (size_t)tex_->GetSizeInBytes());
            ui::queueTextureRows(tex_, 0, tex_->Height);
            rows_ = 0;
        }
        head_ = (head_ + kTexH - 1) % kTexH;   // newest row on top
        float lo, hi;
        colourRange(lo, hi);
        auto* px = (uint32_t*)tex_->GetPixelsAt(0, head_);
        for (int c = 0; c < kTexW; c++) {
            const double a = f0 + (f1 - f0) * c / kTexW, b = f0 + (f1 - f0) * (c + 1) / kTexW;
            px[c] = heat((bandDb(a, b, false) - lo) / (hi - lo));
        }
        ui::queueTextureRows(tex_, head_, 1);
        rows_ = std::min(rows_ + 1, kTexH);
    }

    // ------------------------------------------------ drawing
    void axisTicks(ImDrawList* dl, ImVec2 a, ImVec2 b, double f0, double f1) {
        const double span = f1 - f0;
        double step = 1;
        for (double m = 1; m < 1e10; m *= 10) { if (span / m < 10) { step = m; break; } if (span / (2 * m) < 10) { step = 2 * m; break; } if (span / (5 * m) < 10) { step = 5 * m; break; } }
        const int dec = step >= 1e6 ? 1 : step >= 1e5 ? 1 : step >= 1e4 ? 2 : step >= 1e3 ? 3 : step >= 100 ? 4 : 6;
        ImGui::PushFont(fonts().mono, 0.f);
        for (double f = std::ceil(f0 / step) * step; f <= f1; f += step) {
            const float x = a.x + (float)((f - f0) / span) * (b.x - a.x);
            dl->AddLine(ImVec2(x, a.y), ImVec2(x, b.y), col::rgb(40, 45, 55));
            char t[32]; std::snprintf(t, sizeof t, "%.*f", dec, f / 1e6);
            dl->AddText(ImVec2(x + 3, b.y - ImGui::GetFontSize() - 2), col::faint, t);
        }
        ImGui::PopFont();
    }
    // the spectrum with the receivers' channels; interactive: click tunes, wheel zooms, right drag pans
    void spectrum(ImDrawList* dl, ImVec2 a, ImVec2 b, bool interactive, const char* id) {
        update();
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        double f0, f1;
        view(f0, f1);
        const double span = f1 - f0;
        dl->AddRectFilled(a, b, col::rgb(19, 22, 27), 4 * dpi);
        float lo, hi;
        colourRange(lo, hi);
        const float dbLo = autoCol_ ? floor_ - 12.f : lo - 10.f, dbHi = autoCol_ ? std::max(floor_ + 50.f, peak_ + 6.f) : hi + 10.f;
        auto dy = [&](float d) { return b.y - (b.y - a.y) * (std::clamp(d, dbLo, dbHi) - dbLo) / (dbHi - dbLo); };
        auto fx = [&](double f) { return a.x + (float)((f - f0) / span) * (b.x - a.x); };
        dl->PushClipRect(a, b, true);
        if (interactive) {
            axisTicks(dl, a, b, f0, f1);
            ImGui::PushFont(fonts().mono, 0.f);
            for (float d = std::ceil(dbLo / 10.f) * 10.f; d <= dbHi; d += 10.f) {
                if ((int)d % 20) continue;
                dl->AddLine(ImVec2(a.x, dy(d)), ImVec2(b.x, dy(d)), col::rgb(34, 38, 47));
                char t[8]; std::snprintf(t, sizeof t, "%.0f", d);
                dl->AddText(ImVec2(a.x + 3, dy(d) - ImGui::GetFontSize()), col::faint, t);
            }
            ImGui::PopFont();
        }
        // receivers
        for (const RxMark& m : rxMarks()) {
            if (m.hz + m.hi < f0 || m.hz + m.lo > f1) continue;
            const float x0 = fx(m.hz + m.lo), x1 = std::max(fx(m.hz + m.hi), x0 + 1.f), x = fx(m.hz);
            dl->AddRectFilled(ImVec2(x0, a.y), ImVec2(x1, b.y), col::rgb(56, 189, 172, 38));
            dl->AddLine(ImVec2(x, a.y), ImVec2(x, b.y), col::rgb(240, 200, 60, 200), 1.2f * dpi);
            if (interactive) {
                const float tw = ImGui::CalcTextSize(m.label.c_str()).x;
                dl->AddText(ImVec2(x + 4 + tw > b.x ? x - 4 - tw : x + 4, a.y + 2), col::rgb(240, 200, 60), m.label.c_str());
            }
        }
        // the line
        const int cols = std::max(2, (int)(b.x - a.x));
        pts_.resize((size_t)cols);
        for (int c = 0; c < cols; c++) {
            const double fa = f0 + span * c / cols, fb = f0 + span * (c + 1) / cols;
            pts_[(size_t)c] = ImVec2(a.x + (float)c, dy(bandDb(fa, fb, true)));
        }
        for (int c = 0; c < cols; c++)
            dl->AddRectFilledMultiColor(pts_[(size_t)c], ImVec2(pts_[(size_t)c].x + 1.f, b.y), col::rgb(56, 189, 172, 55), col::rgb(56, 189, 172, 55), col::rgb(56, 189, 172, 4), col::rgb(56, 189, 172, 4));
        dl->AddPolyline(pts_.data(), cols, col::accent, 0, 1.4f * dpi);
        dl->PopClipRect();
        if (interactive) interact(a, b, f0, f1, id);
    }
    void waterfall(ImDrawList* dl, ImVec2 a, ImVec2 b, bool interactive, const char* id) {
        update();
        dl->AddRectFilled(a, b, col::rgb(12, 14, 20));
        if (tex_ && rows_ > 0) {
            // rows head_ .. head_ + shown, wrapped around the texture
            const float h = b.y - a.y;
            const int shown = std::min(rows_, kTexH);
            const float pxPerRow = std::max(1.f, h / kTexH);
            const int fit = std::min(shown, (int)(h / pxPerRow));
            const int firstPart = std::min(fit, kTexH - head_);
            const float v0 = (float)head_ / kTexH;
            dl->AddImage(tex_->GetTexRef(), a, ImVec2(b.x, a.y + firstPart * pxPerRow), ImVec2(0, v0), ImVec2(1, v0 + (float)firstPart / kTexH));
            if (fit > firstPart)
                dl->AddImage(tex_->GetTexRef(), ImVec2(a.x, a.y + firstPart * pxPerRow), ImVec2(b.x, a.y + fit * pxPerRow), ImVec2(0, 0), ImVec2(1, (float)(fit - firstPart) / kTexH));
        }
        double f0, f1;
        view(f0, f1);
        for (const RxMark& m : rxMarks()) {
            if (m.hz < f0 || m.hz > f1) continue;
            const float x = a.x + (float)((m.hz - f0) / (f1 - f0)) * (b.x - a.x);
            dl->AddLine(ImVec2(x, a.y), ImVec2(x, b.y), col::rgb(240, 200, 60, 110));
        }
        if (interactive) interact(a, b, f0, f1, id);
    }
    void interact(ImVec2 a, ImVec2 b, double f0, double f1, const char* id) {
        ImGui::SetCursorScreenPos(a);   // the button covers the picture and moves the layout on below it
        ImGui::InvisibleButton(id, ImVec2(std::max(1.f, b.x - a.x), std::max(1.f, b.y - a.y)), ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight);
        const bool hov = ImGui::IsItemHovered();
        const ImGuiIO& io = ImGui::GetIO();
        const double fm = f0 + (f1 - f0) * std::clamp((io.MousePos.x - a.x) / (b.x - a.x), 0.f, 1.f);
        if (hov) {
            char t[64]; std::snprintf(t, sizeof t, "%.4f MHz  %.0f dB", snap(fm) / 1e6, bandDb(fm - (f1 - f0) / 400, fm + (f1 - f0) / 400, true));
            ImGui::SetTooltip("%s", t);
            ImGui::GetWindowDrawList()->AddLine(ImVec2(io.MousePos.x, a.y), ImVec2(io.MousePos.x, b.y), col::rgb(255, 255, 255, 60));
            if (io.MouseWheel != 0) {   // zoom around the mouse
                const double c = centre_.load(), oldZ = zoom_;
                zoom_ = std::clamp(zoom_ * (io.MouseWheel > 0 ? 1.5 : 1 / 1.5), 1.0, 512.0);
                const double vc = (f0 + f1) / 2, rel = (fm - vc) / (f1 - f0);
                const double newSpan = (f1 - f0) * oldZ / zoom_;
                pan_ = (fm - rel * newSpan) - c;
                changed_ = true;
            }
            if (ImGui::IsMouseClicked(ImGuiMouseButton_Left)) { click(snap(fm)); }
            if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) {   // the SDR in front: centre there
                std::string why;
                if (IqTunable* t = iqTunableFor(this->id)) { if (t->tuneTo(snap(fm), 0, &why)) { pan_ = 0; changed_ = true; tuneMsg_.clear(); } else tuneMsg_ = why; }
                else tuneMsg_ = "Doppelklick stellt ein SDR-Modul um – vor diesem Explorer hängt keins.";
            }
        }
        if (ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Right)) {
            pan_ -= io.MouseDelta.x / (b.x - a.x) * (f1 - f0);
            changed_ = true;
        }
    }
    double snap(double f) const { const double s = kSnaps[std::clamp(snapIdx_, 0, 7)]; return s <= 1 ? std::round(f) : std::round(f / s) * s; }
    void click(double hz) { myHz_.store(hz); mySeq_.store(++gMarkSeq, std::memory_order_release); }

    float boxViewHeight() const override { return 80.f; }
    void drawBox(void* d, float x0, float y0, float x1, float y1) override {
        auto* dl = static_cast<ImDrawList*>(d);
        const float mid = y0 + (y1 - y0) * 0.5f;
        spectrum(dl, ImVec2(x0, y0), ImVec2(x1, mid), false, nullptr);
        waterfall(dl, ImVec2(x0, mid + 1), ImVec2(x1, y1), false, nullptr);
    }
    std::string tuneMsg_;
    void settings(bool& ch) {
        if (!tuneMsg_.empty()) { ImGui::PushStyleColor(ImGuiCol_Text, col::warn); ImGui::TextWrapped("%s", tuneMsg_.c_str()); ImGui::PopStyleColor(); }
        if (ui::comboI("Auflösung", "##fft", &fftIdx_, kFftNames, 5)) ch = true;
        if (ui::percent("Mittelung", "##avg", &avg_)) ch = true;
        if (ui::comboI("Klick-Raster", "##snap", &snapIdx_, kSnapNames, 8)) ch = true;
        ui::label("Farben automatisch");
        if (ui::toggle("##ac", &autoCol_)) ch = true;
        if (!autoCol_) {
            ch |= ui::sliderF("Farbe ab", "##wlo", &wfLo_, -150.f, -40.f, "%.0f dB");
            ch |= ui::sliderF("Farbe bis", "##whi", &wfHi_, -100.f, 0.f, "%.0f dB");
            if (wfHi_ < wfLo_ + 10.f) wfHi_ = wfLo_ + 10.f;
        }
        ch |= ui::sliderF("Wasserfall", "##rps", &rowsPerSec_, 5.f, 50.f, "%.0f Zeilen/s");
        ui::label("Ausschnitt");
        char z[32]; std::snprintf(z, sizeof z, "Zoom %.1f×", zoom_);
        ImGui::TextUnformatted(z);
        ImGui::SameLine();
        if (ImGui::SmallButton("ganzes Band")) { zoom_ = 1; pan_ = 0; ch = true; }
    }
    bool hasStage() const override { return true; }
    bool drawStage(float w, float h) override {
        const ImVec2 a = ImGui::GetCursorScreenPos();
        const float hs = std::max(80.f, h * 0.42f);
        spectrum(ImGui::GetWindowDrawList(), a, ImVec2(a.x + w, a.y + hs), true, "##sps");
        const ImVec2 a2(a.x, a.y + hs + 4);
        waterfall(ImGui::GetWindowDrawList(), a2, ImVec2(a.x + w, a.y + h), true, "##wfs");
        if (changed_) { changed_ = false; return true; }
        return false;
    }
    bool drawSettings() override {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        bool ch = false;
        if (onStage) {
            ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
            ImGui::TextWrapped("Klick: Empfänger dahinter abstimmen  ·  Doppelklick: SDR dorthin  ·  Mausrad: zoomen  ·  rechte Maustaste ziehen: verschieben");
            ImGui::PopStyleColor();
            settings(ch);
            if (changed_) { changed_ = false; ch = true; }
            return ch;
        }
        const ImVec2 a = ImGui::GetCursorScreenPos();
        const float w = ImGui::GetContentRegionAvail().x, h = 170 * dpi, h2 = 150 * dpi;
        spectrum(ImGui::GetWindowDrawList(), a, ImVec2(a.x + w, a.y + h), true, "##spi");
        const ImVec2 a2 = ImGui::GetCursorScreenPos();
        waterfall(ImGui::GetWindowDrawList(), a2, ImVec2(a2.x + w, a2.y + h2), true, "##wfi");
        ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
        ImGui::TextWrapped("Klick: Empfänger dahinter abstimmen  ·  Mausrad: zoomen  ·  rechte Maustaste ziehen: verschieben");
        ImGui::PopStyleColor();
        if (ImGui::Button(bigOpen_ ? "Großes Fenster schließen" : "Großes Fenster öffnen")) { bigOpen_ = !bigOpen_; ch = true; }
        settings(ch);
        if (changed_) { changed_ = false; ch = true; }
        return ch;
    }
    void drawWindows() override {
        if (!bigOpen_) return;
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        ImGui::SetNextWindowSize(ImVec2(1100 * dpi, 640 * dpi), ImGuiCond_FirstUseEver);
        char name[96]; std::snprintf(name, sizeof name, "%s###explorer%d", title.empty() ? "Spektrum-Explorer" : title.c_str(), id);
        if (ImGui::Begin(name, &bigOpen_, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoCollapse)) {
            const ImVec2 a = ImGui::GetCursorScreenPos();
            const ImVec2 av = ImGui::GetContentRegionAvail();
            const float h = std::max(80.f, av.y * 0.42f);
            spectrum(ImGui::GetWindowDrawList(), a, ImVec2(a.x + av.x, a.y + h), true, "##spw");
            const ImVec2 a2 = ImGui::GetCursorScreenPos();
            waterfall(ImGui::GetWindowDrawList(), a2, ImVec2(a2.x + av.x, std::max(a2.y + 40.f, a.y + av.y)), true, "##wfw");
        }
        ImGui::End();
    }
    std::string status() const override {
        const double r = rate_.load();
        if (r <= 0) return "kein IQ";
        char t[64]; std::snprintf(t, sizeof t, "%.4f MHz  ±%.0f kHz", centre_.load() / 1e6, r / 2e3);
        return t;
    }
    std::vector<Field> fields() override {
        return {fieldInt("aufloesung", fftIdx_, 0, 4), fieldFloat("mittelung", avg_, 0.f, 1.f), fieldInt("raster", snapIdx_, 0, 7),
                fieldBool("farben_auto", autoCol_), fieldFloat("farbe_ab_db", wfLo_, -150.f, -40.f), fieldFloat("farbe_bis_db", wfHi_, -100.f, 0.f),
                fieldFloat("zeilen_pro_s", rowsPerSec_, 5.f, 50.f), fieldBool("grosses_fenster", bigOpen_)};
    }

private:
    std::vector<cf32> hist_;
    std::atomic<uint64_t> pos_{0};
    std::atomic<double> centre_{0}, rate_{0}, myHz_{0};
    std::atomic<uint32_t> mySeq_{0};
    uint64_t lastPos_ = ~0ull;
    int lastFrame_ = -1;
    std::vector<float> db_, sm_, re_, im_, win_;
    std::vector<ImVec2> pts_;
    float winSum_ = 1, floor_ = -200.f, peak_ = -200.f;
    int fftIdx_ = 3, snapIdx_ = 2;
    float avg_ = 0.5f, wfLo_ = -110.f, wfHi_ = -50.f, rowsPerSec_ = 20.f;
    bool autoCol_ = true, bigOpen_ = false, changed_ = false;
    double zoom_ = 1, pan_ = 0, lastRow_ = 0, rowF0_ = 0, rowF1_ = 0;
    ImTextureData* tex_ = nullptr;
    int head_ = 0, rows_ = 0;
};

}  // namespace

Module* makeIqTestSignal() { return new IqTestSignal(); }
Module* makeIqNoiseBlanker() { return new IqNoiseBlanker(); }
Module* makeIqExplorer() { return new IqExplorer(); }
void iqTestSetup(Module* m, int rateIdx, double centreHz) { static_cast<IqTestSignal*>(m)->setupForTest(rateIdx, centreHz); }
void explorerClick(Module* m, double hz) { static_cast<IqExplorer*>(m)->click(hz); }

}  // namespace sw
