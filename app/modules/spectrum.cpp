// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk module: spectrum and waterfall of the sound (a tool: it passes the sound on unchanged). A small picture in the box, a large
// one with the waterfall and the strongest line in the inspector. The waterfall is drawn as rectangles (runs of equal colour merged).
#include "modules.h"
#include "dect2/dsp/dsp_compat.h"
#include "ui/widgets.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <deque>
#include <vector>

namespace sw {
namespace {

class SpectrumModule : public Module {
public:
    static constexpr int kHist = 8192, kN = 4096, kBins = 512;
    SpectrumModule() : hist_(kHist, 0.f), sm_(kBins, -120.f), cur_(kBins, -120.f), re_(kN), im_(kN), win_(kN) {
        for (int i = 0; i < kN; i++) win_[(size_t)i] = (float)(0.5 - 0.5 * std::cos(2 * 3.14159265358979 * i / (kN - 1)));
    }
    const char* typeId() const override { return "spectrum"; }
    std::vector<PortDesc> inputs() const override { return {{"Audio", PortType::Audio}}; }
    std::vector<PortDesc> outputs() const override { return {{"Audio", PortType::Audio}}; }
    void process(const Signal* const* in, Signal* out) override {
        if (!in[0]) { std::fill(out[0].audio.begin(), out[0].audio.end(), 0.f); out[0].silent = true; }
        else { out[0].audio = in[0]->audio; out[0].silent = in[0]->silent; }
        uint64_t p = pos_.load(std::memory_order_relaxed);
        if (!in[0]) { for (int i = 0; i < kBlock; i++) hist_[(size_t)((p + (uint64_t)i) & (kHist - 1))] = 0.f; }
        else for (int i = 0; i < kBlock; i++) hist_[(size_t)((p + (uint64_t)i) & (kHist - 1))] = 0.5f * (in[0]->audio[(size_t)(2 * i)] + in[0]->audio[(size_t)(2 * i + 1)]);
        pos_.store(p + kBlock, std::memory_order_release);
    }
    // the spectrum is computed on the UI thread, once per frame
    void update() {
        const uint64_t end = pos_.load(std::memory_order_acquire);
        if (end == lastPos_) return;
        lastPos_ = end;
        for (int i = 0; i < kN; i++) { re_[(size_t)i] = hist_[(size_t)((end - kN + (uint64_t)i) & (kHist - 1))] * win_[(size_t)i]; im_[(size_t)i] = 0.f; }
        dect2::fftSplit(re_.data(), im_.data(), 12, false);
        for (int b = 0; b < kBins; b++) {
            const int k0 = 1 + b * (kN / 2 - 1) / kBins, k1 = std::max(k0 + 1, 1 + (b + 1) * (kN / 2 - 1) / kBins);
            float best = 0.f;
            for (int k = k0; k < k1; k++) best = std::max(best, re_[(size_t)k] * re_[(size_t)k] + im_[(size_t)k] * im_[(size_t)k]);
            const float db = best > 0 ? 10.f * std::log10(best) + 20.f * std::log10(4.f / kN) : -120.f;
            cur_[(size_t)b] = db;
            wfRow_[(size_t)b] = db;
            float& s = sm_[(size_t)b];
            s = db > s ? s + 0.6f * (db - s) : s + 0.15f * (db - s);
        }
    }
    void pushWaterfall() {
        // one row per 50 ms of sound (at most 400 rows kept)
        const uint64_t end = pos_.load(std::memory_order_acquire);
        if (end - wfPos_ < (uint64_t)(kRate / 20) && wfPos_ != 0) return;
        wfPos_ = end;
        wf_.push_front(wfRow_);
        if (wf_.size() > 400) wf_.pop_back();
    }
    static ImU32 heat(float t) {   // 0..1 -> dark blue .. teal .. yellow .. white
        t = std::clamp(t, 0.f, 1.f);
        const float stops[5][3] = {{15, 17, 21}, {20, 60, 110}, {56, 189, 172}, {240, 200, 60}, {255, 255, 255}};
        const float x = t * 4.f; const int i = std::min(3, (int)x); const float f = x - (float)i;
        return IM_COL32((int)(stops[i][0] + f * (stops[i + 1][0] - stops[i][0])), (int)(stops[i][1] + f * (stops[i + 1][1] - stops[i][1])), (int)(stops[i][2] + f * (stops[i + 1][2] - stops[i][2])), 255);
    }
    void waterfall(ImDrawList* dl, ImVec2 a, ImVec2 b) {
        dl->AddRectFilled(a, b, col::rgb(15, 17, 21));
        const int cols = std::max(2, (int)((b.x - a.x) / 2.f));            // 2-pixel columns
        const float rowH = 2.f * ImGui::GetStyle().FontScaleDpi;
        const int rows = std::min((int)wf_.size(), (int)((b.y - a.y) / rowH));
        const float binHz = (kRate * 0.5f) / kBins;
        std::vector<int> k0((size_t)cols), k1((size_t)cols);
        for (int c = 0; c < cols; c++) {
            const float f0 = fLo_ * std::pow(fHi_ / fLo_, (float)c / cols), f1 = fLo_ * std::pow(fHi_ / fLo_, (float)(c + 1) / cols);
            k0[(size_t)c] = std::clamp((int)(f0 / binHz), 0, kBins - 1); k1[(size_t)c] = std::clamp((int)(f1 / binHz), k0[(size_t)c], kBins - 1);
        }
        const float cw = (b.x - a.x) / cols;
        for (int r = 0; r < rows; r++) {
            const auto& row = wf_[(size_t)r];
            const float y0 = a.y + r * rowH;
            int runStart = 0; int runLevel = -1;
            for (int c = 0; c <= cols; c++) {
                int lvl = -2;
                if (c < cols) {
                    float m = -200.f;
                    for (int k = k0[(size_t)c]; k <= k1[(size_t)c]; k++) m = std::max(m, row[(size_t)k]);
                    lvl = (int)std::clamp((m - wfLo_) / (wfHi_ - wfLo_) * 31.f, 0.f, 31.f);
                }
                if (lvl != runLevel) {
                    if (runLevel > 0) dl->AddRectFilled(ImVec2(a.x + runStart * cw, y0), ImVec2(a.x + c * cw, y0 + rowH), heat(runLevel / 31.f));
                    runStart = c; runLevel = lvl;
                }
            }
        }
    }
    void plot(ImDrawList* dl, ImVec2 a, ImVec2 b, bool axes) {
        update();
        pushWaterfall();
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        dl->AddRectFilled(a, b, col::rgb(19, 22, 27), 5 * dpi);
        const float fLo = fLo_, fHi = fHi_, dbLo = -100.f, dbHi = 0.f;
        auto fx = [&](float f) { return a.x + (b.x - a.x) * std::log(f / fLo) / std::log(fHi / fLo); };
        auto dy = [&](float db) { return b.y - (b.y - a.y) * (std::clamp(db, dbLo, dbHi) - dbLo) / (dbHi - dbLo); };
        if (axes) {
            ImGui::PushFont(fonts().mono, 0.f);
            for (float db = -80.f; db <= -20.f; db += 20.f) {
                dl->AddLine(ImVec2(a.x, dy(db)), ImVec2(b.x, dy(db)), col::rgb(40, 45, 55));
                char t[8]; std::snprintf(t, sizeof t, "%.0f", db);
                dl->AddText(ImVec2(a.x + 3 * dpi, dy(db) - ImGui::GetFontSize()), col::faint, t);
            }
            const float marks[] = {100, 200, 500, 1000, 2000, 5000, 10000};
            const char* names[] = {"100", "200", "500", "1k", "2k", "5k", "10k"};
            for (int i = 0; i < 7; i++) {
                if (marks[i] < fLo || marks[i] > fHi) continue;
                const float x = fx(marks[i]);
                dl->AddLine(ImVec2(x, a.y), ImVec2(x, b.y), col::rgb(40, 45, 55));
                dl->AddText(ImVec2(x + 3 * dpi, b.y - ImGui::GetFontSize() - 2 * dpi), col::faint, names[i]);
            }
            ImGui::PopFont();
        }
        const int cols = std::max(2, (int)(b.x - a.x));
        std::vector<ImVec2> pts((size_t)cols);
        const float binHz = (kRate * 0.5f) / kBins;
        for (int c = 0; c < cols; c++) {
            const float f0 = fLo * std::pow(fHi / fLo, (float)c / cols), f1 = fLo * std::pow(fHi / fLo, (float)(c + 1) / cols);
            const int k0 = std::clamp((int)(f0 / binHz), 0, kBins - 1), k1 = std::clamp((int)(f1 / binHz), k0, kBins - 1);
            float m = -200.f;
            for (int k = k0; k <= k1; k++) m = std::max(m, sm_[(size_t)k]);
            pts[(size_t)c] = ImVec2(a.x + c, dy(m));
        }
        dl->PushClipRect(a, b, true);
        for (int c = 0; c < cols; c++)
            dl->AddRectFilledMultiColor(ImVec2(pts[(size_t)c].x, pts[(size_t)c].y), ImVec2(pts[(size_t)c].x + 1.f, b.y), col::rgb(56, 189, 172, 60), col::rgb(56, 189, 172, 60), col::rgb(56, 189, 172, 4), col::rgb(56, 189, 172, 4));
        dl->AddPolyline(pts.data(), cols, col::accent, 0, 1.6f * dpi);
        dl->PopClipRect();
    }
    float boxViewHeight() const override { return showWf_ ? 110.f : 70.f; }
    void drawBox(void* d, float x0, float y0, float x1, float y1) override {
        auto* dl = static_cast<ImDrawList*>(d);
        if (!showWf_) { plot(dl, ImVec2(x0, y0), ImVec2(x1, y1), false); return; }
        const float mid = y0 + (y1 - y0) * 0.45f;
        plot(dl, ImVec2(x0, y0), ImVec2(x1, mid), false);
        waterfall(dl, ImVec2(x0, mid + 2.f), ImVec2(x1, y1));
    }
    bool hasStage() const override { return true; }
    bool drawStage(float w, float h) override {
        const ImVec2 a = ImGui::GetCursorScreenPos();
        if (!showWf_) { plot(ImGui::GetWindowDrawList(), a, ImVec2(a.x + w, a.y + h), true); return false; }
        const float hs = h * 0.5f;
        plot(ImGui::GetWindowDrawList(), a, ImVec2(a.x + w, a.y + hs), true);
        waterfall(ImGui::GetWindowDrawList(), ImVec2(a.x, a.y + hs + 4), ImVec2(a.x + w, a.y + h));
        return false;
    }
    bool drawSettings() override {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        const ImVec2 a = ImGui::GetCursorScreenPos();
        const float w = ImGui::GetContentRegionAvail().x, h = 220 * dpi;
        bool ch = false;
        if (!onStage) { ImGui::Dummy(ImVec2(w, h)); plot(ImGui::GetWindowDrawList(), a, ImVec2(a.x + w, a.y + h), true); }
        if (showWf_ && !onStage) {
            const ImVec2 a2 = ImGui::GetCursorScreenPos();
            const float h2 = 200 * dpi;
            ImGui::Dummy(ImVec2(w, h2));
            waterfall(ImGui::GetWindowDrawList(), a2, ImVec2(a2.x + w, a2.y + h2));
        }
        ui::label("Wasserfall");
        if (ui::toggle("##wf", &showWf_)) ch = true;
        if (showWf_) {
            ch |= ui::sliderF("Farbe ab", "##wlo", &wfLo_, -120.f, -40.f, "%.0f dB");
            ch |= ui::sliderF("Farbe bis", "##whi", &wfHi_, -60.f, 0.f, "%.0f dB");
            if (wfHi_ < wfLo_ + 10.f) wfHi_ = wfLo_ + 10.f;
        }
        ch |= ui::sliderF("Von", "##lo", &fLo_, 20.f, 1000.f, "%.0f Hz", ImGuiSliderFlags_Logarithmic);
        ch |= ui::sliderF("Bis", "##hi", &fHi_, 2000.f, 24000.f, "%.0f Hz", ImGuiSliderFlags_Logarithmic);
        if (fHi_ < fLo_ * 4) fHi_ = fLo_ * 4;
        // strongest line
        int best = 0; for (int i = 1; i < kBins; i++) if (cur_[(size_t)i] > cur_[(size_t)best]) best = i;
        char t[96]; std::snprintf(t, sizeof t, "Stärkste Linie: %.0f Hz bei %.1f dB", (best + 0.5f) * (kRate * 0.5f) / kBins, cur_[(size_t)best]);
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextUnformatted(t); ImGui::PopStyleColor();
        return ch;
    }
    std::vector<Field> fields() override {
        return {fieldFloat("von_hz", fLo_, 20.f, 1000.f), fieldFloat("bis_hz", fHi_, 2000.f, 24000.f), fieldBool("wasserfall", showWf_),
                fieldFloat("farbe_ab_db", wfLo_, -120.f, -40.f), fieldFloat("farbe_bis_db", wfHi_, -60.f, 0.f)};
    }

private:
    std::vector<float> hist_;
    std::atomic<uint64_t> pos_{0};
    uint64_t lastPos_ = ~0ull;
    std::vector<float> sm_, cur_, re_, im_, win_;
    float fLo_ = 50.f, fHi_ = 16000.f;
    bool showWf_ = true;
    float wfLo_ = -95.f, wfHi_ = -30.f;
    std::vector<float> wfRow_ = std::vector<float>(kBins, -120.f);
    std::deque<std::vector<float>> wf_;
    uint64_t wfPos_ = 0;
};

}  // namespace

Module* makeSpectrum() { return new SpectrumModule(); }

}  // namespace sw
