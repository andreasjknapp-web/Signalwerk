// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk module: spectrum of the sound (a tool: it shows, it does not change anything). A small picture in the box, a large one
// with level readout in the inspector.
#include "modules.h"
#include "dect2/dsp/dsp_compat.h"
#include "ui/widgets.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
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
    void process(const Signal* const* in, Signal*) override {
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
            float& s = sm_[(size_t)b];
            s = db > s ? s + 0.6f * (db - s) : s + 0.15f * (db - s);
        }
    }
    void plot(ImDrawList* dl, ImVec2 a, ImVec2 b, bool axes) {
        update();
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
    float boxViewHeight() const override { return 70.f; }
    void drawBox(void* d, float x0, float y0, float x1, float y1) override { plot(static_cast<ImDrawList*>(d), ImVec2(x0, y0), ImVec2(x1, y1), false); }
    bool drawSettings() override {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        const ImVec2 a = ImGui::GetCursorScreenPos();
        const float w = ImGui::GetContentRegionAvail().x, h = 220 * dpi;
        ImGui::Dummy(ImVec2(w, h));
        plot(ImGui::GetWindowDrawList(), a, ImVec2(a.x + w, a.y + h), true);
        bool ch = false;
        ch |= ui::sliderF("Von", "##lo", &fLo_, 20.f, 1000.f, "%.0f Hz", ImGuiSliderFlags_Logarithmic);
        ch |= ui::sliderF("Bis", "##hi", &fHi_, 2000.f, 24000.f, "%.0f Hz", ImGuiSliderFlags_Logarithmic);
        if (fHi_ < fLo_ * 4) fHi_ = fLo_ * 4;
        // strongest line
        int best = 0; for (int i = 1; i < kBins; i++) if (cur_[(size_t)i] > cur_[(size_t)best]) best = i;
        char t[96]; std::snprintf(t, sizeof t, "Stärkste Linie: %.0f Hz bei %.1f dB", (best + 0.5f) * (kRate * 0.5f) / kBins, cur_[(size_t)best]);
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextUnformatted(t); ImGui::PopStyleColor();
        return ch;
    }
    std::vector<Field> fields() override { return {fieldFloat("von_hz", fLo_, 20.f, 1000.f), fieldFloat("bis_hz", fHi_, 2000.f, 24000.f)}; }

private:
    std::vector<float> hist_;
    std::atomic<uint64_t> pos_{0};
    uint64_t lastPos_ = ~0ull;
    std::vector<float> sm_, cur_, re_, im_, win_;
    float fLo_ = 50.f, fHi_ = 16000.f;
};

}  // namespace

Module* makeSpectrum() { return new SpectrumModule(); }

}  // namespace sw
