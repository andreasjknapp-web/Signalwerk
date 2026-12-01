// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk "Vorrang": the speech processor, the end of the sound chain after the noise reduction – no AI, little computing:
// first the noise out (DeepFilterNet, WDSP …), then the speech brought forward again, as broadcasters do:
//   1. a high-pass against rumble and hum (adjustable 60–300 Hz)
//   2. the presence lift: a gentle peak around 2 kHz, where the intelligibility sits (filters make speech dull)
//   3. "Pausen leiser": a downward expander under the noise floor; the floor is measured all the time (automatic), so it follows a
//      strong or a weak station by itself
//   4. the compressor: quiet syllables up, loud ones held (RMS, soft knee), with the make-up gain worked out
//   5. a limiter at -1 dBFS so nothing clips
#include "modules.h"
#include "ui/widgets.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <vector>

namespace sw {
namespace {

constexpr double kPi = 3.14159265358979323846;

struct Biquad {
    double b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1 = 0, z2 = 0;
    float run(float x) {
        const double y = b0 * x + z1;
        z1 = b1 * x - a1 * y + z2;
        z2 = b2 * x - a2 * y;
        return (float)y;
    }
    void highpass(double f, double q) {
        const double w = 2 * kPi * f / kRate, c = std::cos(w), al = std::sin(w) / (2 * q), a0 = 1 + al;
        b0 = (1 + c) / 2 / a0; b1 = -(1 + c) / a0; b2 = (1 + c) / 2 / a0; a1 = -2 * c / a0; a2 = (1 - al) / a0;
    }
    void peak(double f, double q, double db) {
        const double A = std::pow(10.0, db / 40.0), w = 2 * kPi * f / kRate, c = std::cos(w), al = std::sin(w) / (2 * q), a0 = 1 + al / A;
        b0 = (1 + al * A) / a0; b1 = -2 * c / a0; b2 = (1 - al * A) / a0; a1 = -2 * c / a0; a2 = (1 - al / A) / a0;
    }
};

float dbOf(float v) { return v > 1e-9f ? 20.f * std::log10(v) : -180.f; }

class SpeechProcessor : public Module {
public:
    const char* typeId() const override { return "sprachprozessor"; }
    std::vector<PortDesc> inputs() const override { return {{"Audio", PortType::Audio}}; }
    std::vector<PortDesc> outputs() const override { return {{"Audio", PortType::Audio}}; }

    void process(const Signal* const* in, Signal* out) override {
        if (!in[0]) { std::fill(out[0].audio.begin(), out[0].audio.end(), 0.f); out[0].silent = true; return; }
        out[0].copyFrom(*in[0]);
        if (in[0]->silent) return;
        if (dirty_.exchange(false)) { hp_.highpass(hpHz_, 0.707); pres_.peak(2000.0, 0.9, presenceDb_); }
        const auto& x = in[0]->audio;
        auto& o = out[0].audio;
        // time constants per sample
        const float aRms = 1.f - std::exp(-1.f / (0.010f * kRate));   // 10 ms level
        const float aAtt = 1.f - std::exp(-1.f / (0.005f * kRate)), aRel = 1.f - std::exp(-1.f / (0.150f * kRate));
        const float aLimRel = 1.f - std::exp(-1.f / (0.050f * kRate));
        const float ratio = std::max(1.f, ratio_), thr = thresholdDb_;
        const float makeup = (thr - thr / ratio) * 0.6f;   // most of what the compressor takes away at the threshold, given back
        const float outG = std::pow(10.f, outDb_ / 20.f);
        float blockMin = 1e9f, grMax = 0, pk = 0;
        for (int i = 0; i < kBlock; i++) {
            float s = 0.5f * (x[(size_t)(2 * i)] + x[(size_t)(2 * i + 1)]);
            s = hp_.run(s);
            s = pres_.run(s);
            ms_ += aRms * (s * s - ms_);
            const float lev = 10.f * std::log10(ms_ + 1e-12f);
            blockMin = std::min(blockMin, lev);
            // the gain this sample wants (dB): expander below the floor, compressor above the threshold (6 dB soft knee)
            float g = 0;
            if (rangeDb_ > 0 && lev < gateDb_) g -= std::min(rangeDb_, (gateDb_ - lev) * 1.0f);   // 1:2 expansion, at most rangeDb_
            const float over = lev - thr;
            if (ratio > 1.f) {
                if (over > 3.f) g -= over * (1.f - 1.f / ratio);
                else if (over > -3.f) g -= (over + 3.f) * (over + 3.f) / 12.f * (1.f - 1.f / ratio);
            }
            g += makeup;
            env_ += (g < env_ ? aAtt : aRel) * (g - env_);
            grMax = std::max(grMax, makeup - env_);
            float y = s * std::pow(10.f, env_ / 20.f) * outG;
            // the limiter at -1 dBFS: instant down, back in 50 ms
            const float lim = 0.891f, a = std::fabs(y) * limG_;
            if (a > lim) limG_ = lim / std::fabs(y);
            else limG_ += aLimRel * (1.f - limG_);
            y = std::clamp(y * limG_, -1.f, 1.f);
            o[(size_t)(2 * i)] = o[(size_t)(2 * i + 1)] = y;
            pk = std::max(pk, std::fabs(y));
        }
        // the noise floor: the quietest block of the last 2 seconds (there is a pause in speech within that) – so it follows the station
        if (warm_ < 5) warm_++;
        else {
            hist_[histPos_] = blockMin;
            histPos_ = (histPos_ + 1) % hist_.size();
            if (histN_ < hist_.size()) histN_++;
            float mn = 1e9f;
            for (size_t i = 0; i < histN_; i++) mn = std::min(mn, hist_[i]);
            floorDb_ = mn;
        }
        if (autoGate_) gateDb_ = floorDb_ + 6.f;
        else gateDb_ = gateFixDb_;
        floor_.store(floorDb_);
        gr_.store(grMax);
        peak_.store(std::max(pk, peak_.load() * 0.95f));
    }

    bool drawSettings() override {
        bool ch = false;
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
        ImGui::Text("Rauschboden %.0f dBFS  ·  Regelung %.0f dB  ·  Ausgang %.0f dBFS", floor_.load(), gr_.load(), dbOf(peak_.load()));
        ImGui::PopStyleColor();
        ch |= ui::sliderF("Präsenz (2 kHz)", "##pres", &presenceDb_, 0.f, 10.f, "%+.1f dB");
        ImGui::SameLine(); ui::help("Hebt den Bereich um 2 kHz an, in dem die Verständlichkeit sitzt. Gleicht aus, dass Rauschfilter die Sprache dumpf machen.");
        ch |= ui::sliderF("Tiefen weg unter", "##hp", &hpHz_, 60.f, 300.f, "%.0f Hz");
        ImGui::SameLine(); ui::help("Hochpass gegen Brummen und Rumpeln. Für SSB 200–300 Hz, für AM-Rundfunk 80–120 Hz.");
        ch |= ui::sliderF("Verdichtung", "##ratio", &ratio_, 1.f, 8.f, ratio_ < 1.05f ? "aus" : "%.1f : 1");
        ImGui::SameLine(); ui::help("Hebt leise Silben an und hält laute zurück, so bleibt die Stimme gleich laut. 2–4 : 1 für Sprache.");
        ch |= ui::sliderF("ab Pegel", "##thr", &thresholdDb_, -50.f, -6.f, "%.0f dBFS");
        ch |= ui::sliderF("Pausen leiser", "##range", &rangeDb_, 0.f, 20.f, rangeDb_ < 0.5f ? "aus" : "um bis %.0f dB");
        ImGui::SameLine(); ui::help("Senkt das Rauschen zwischen den Worten, unterhalb des gemessenen Rauschbodens.");
        if (rangeDb_ > 0.5f) {
            ui::label("Schwelle automatisch");
            ch |= ui::toggle("##ag", &autoGate_);
            ImGui::SameLine(); ui::help("Die Schwelle folgt dem laufend gemessenen Rauschboden (6 dB darüber) – passt sich jedem Sender von selbst an.");
            if (!autoGate_) ch |= ui::sliderF("Schwelle", "##gfix", &gateFixDb_, -80.f, -20.f, "%.0f dBFS");
        }
        ch |= ui::sliderF("Ausgang", "##out", &outDb_, -20.f, 20.f, "%+.0f dB");
        if (ch) dirty_.store(true);
        return ch;
    }
    std::string status() const override {
        char b[64];
        std::snprintf(b, sizeof b, "Präsenz %+.0f dB  ·  %.1f:1", presenceDb_, ratio_);
        return b;
    }
    std::vector<Field> fields() override {
        return {fieldFloat("praesenz_db", presenceDb_, 0.f, 10.f), fieldFloat("hochpass_hz", hpHz_, 60.f, 300.f), fieldFloat("verdichtung", ratio_, 1.f, 8.f),
                fieldFloat("schwelle_db", thresholdDb_, -50.f, -6.f), fieldFloat("pausen_db", rangeDb_, 0.f, 20.f), fieldBool("schwelle_auto", autoGate_),
                fieldFloat("schwelle_fest_db", gateFixDb_, -80.f, -20.f), fieldFloat("ausgang_db", outDb_, -20.f, 20.f)};
    }
    void applySettings() override { dirty_.store(true); }

    float presenceDb_ = 4.f, hpHz_ = 150.f, ratio_ = 3.f, thresholdDb_ = -26.f, rangeDb_ = 8.f, gateFixDb_ = -55.f, outDb_ = 0.f;
    bool autoGate_ = true;
    std::atomic<float> floor_{-120.f}, gr_{0.f}, peak_{0.f};

private:
    std::atomic<bool> dirty_{true};
    Biquad hp_, pres_;
    float ms_ = 0, env_ = 0, limG_ = 1, floorDb_ = -60.f, gateDb_ = -54.f;
    std::vector<float> hist_ = std::vector<float>(200, 0.f);
    size_t histPos_ = 0, histN_ = 0;
    int warm_ = 0;
};

}  // namespace

Module* makeSpeechProcessor() { return new SpeechProcessor(); }
float speechTestFloor(Module* m) { return static_cast<SpeechProcessor*>(m)->floor_.load(); }

}  // namespace sw
