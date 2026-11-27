// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk module: test signal generator, to try a chain without a radio (a tool and a source).
#include "modules.h"
#include "ui/widgets.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>

namespace sw {
namespace {

class TestSignal : public Module {
public:
    const char* typeId() const override { return "test_signal"; }
    std::vector<PortDesc> outputs() const override { return {{"Audio", PortType::Audio}}; }
    void process(const Signal* const*, Signal* out) override {
        const int kind = kind_.load(std::memory_order_relaxed);
        const double f = freq_.load(std::memory_order_relaxed);
        const double amp = std::pow(10.0, level_.load(std::memory_order_relaxed) / 20.0);
        const double noise = std::pow(10.0, noiseDb_.load(std::memory_order_relaxed) / 20.0);
        const double pi2 = 2 * 3.14159265358979323846;
        for (int i = 0; i < kBlock; i++, t_ += 1.0 / kRate) {
            double v = 0;
            switch (kind) {
            case 0: ph_ += pi2 * f / kRate; v = std::sin(ph_); break;                                    // sine
            case 1: ph_ += pi2 * f / kRate; ph2_ += pi2 * (f * 1.6) / kRate; v = 0.5 * (std::sin(ph_) + std::sin(ph2_)); break;   // two tones
            case 2: {                                                                                   // sweep 100 Hz .. 10 kHz in 5 s
                const double sw = 100.0 * std::pow(100.0, std::fmod(t_, 5.0) / 5.0);
                ph_ += pi2 * sw / kRate; v = std::sin(ph_); break;
            }
            case 3: v = 0; break;                                                                       // noise only
            default: {                                                                                  // speech-like + whistle + hum
                const double f0 = 125 + 25 * std::sin(pi2 * 0.6 * t_);
                ph_ += pi2 * f0 / kRate;
                for (int h = 1; h <= 24 && h * f0 < 3400; h++) {
                    const double fh = h * f0;
                    v += (std::exp(-std::pow((fh - 600) / 250, 2)) + 0.7 * std::exp(-std::pow((fh - 1700) / 350, 2)) + 0.3 * std::exp(-std::pow((fh - 2600) / 300, 2))) * std::sin(h * ph_);
                }
                v *= 1.2 * std::max(0.0, std::sin(pi2 * 1.6 * t_));
                ph2_ += pi2 * 1234.0 / kRate;
                v += 0.25 * std::sin(ph2_) + 0.08 * std::sin(pi2 * 50 * t_);
                break;
            }
            }
            const float x = (float)(amp * v + noise * nd_(rng_));
            out[0].audio[(size_t)(2 * i)] = out[0].audio[(size_t)(2 * i + 1)] = x;
        }
        ph_ = std::fmod(ph_, pi2 * 1000.0); ph2_ = std::fmod(ph2_, pi2 * 1000.0);
        out[0].silent = false;
    }
    bool drawSettings() override {
        static const char* kinds[] = {"Sinuston", "Zweiton", "Wobbelton 100 Hz – 10 kHz", "Nur Rauschen", "Sprachähnlich mit Pfeifton und Brummen"};
        bool ch = false;
        int k = kind_.load();
        if (ui::comboI("Signal", "##k", &k, kinds, 5)) { kind_.store(k); ch = true; }
        float f = freq_.load(), l = level_.load(), n = noiseDb_.load();
        if (k <= 1) { if (ui::sliderF("Frequenz", "##f", &f, 50.f, 10000.f, "%.0f Hz", ImGuiSliderFlags_Logarithmic)) { freq_.store(f); ch = true; } }
        if (ui::sliderF("Pegel", "##l", &l, -60.f, 0.f, "%.0f dBFS")) { level_.store(l); ch = true; }
        if (ui::sliderF("Rauschen", "##n", &n, -100.f, -10.f, n <= -99.f ? "aus" : "%.0f dBFS")) { noiseDb_.store(n); ch = true; }
        return ch;
    }
    std::string status() const override {
        static const char* kinds[] = {"Sinuston", "Zweiton", "Wobbelton", "Rauschen", "Sprache + Störungen"};
        char t[64]; std::snprintf(t, sizeof t, "%s · %.0f dBFS", kinds[std::clamp(kind_.load(), 0, 4)], level_.load());
        return t;
    }
    std::vector<Field> fields() override {
        return {{"art", [this] { return std::to_string(kind_.load()); }, [this](const std::string& s) { try { kind_.store(std::clamp(std::stoi(s), 0, 4)); } catch (...) {} }},
                fieldAtomicFloat("frequenz_hz", freq_, 50.f, 10000.f), fieldAtomicFloat("pegel_db", level_, -60.f, 0.f), fieldAtomicFloat("rauschen_db", noiseDb_, -100.f, -10.f)};
    }

private:
    std::atomic<int> kind_{4};
    std::atomic<float> freq_{1000.f}, level_{-20.f}, noiseDb_{-40.f};
    double ph_ = 0, ph2_ = 0, t_ = 0;
    std::mt19937 rng_{7};
    std::normal_distribution<double> nd_{0.0, 1.0};
};

}  // namespace

Module* makeTestSignal() { return new TestSignal(); }

}  // namespace sw
