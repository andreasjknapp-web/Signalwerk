// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: tests of the stage-3 IQ chain with the IQ test signal (AM +50 kHz with 1 kHz and 400 Hz, USB -20 kHz with 800 and
// 1700 Hz, CW +10 kHz, NFM -60 kHz with 1 kHz): each mode of the general receiver must give the expected tones, a click in the
// spectrum explorer must retune the receiver, the noise blanker must catch spikes, and the chain must survive odd block sizes.
#include "core/rack.h"
#include "modules/modules.h"
#include <cmath>
#include <cstdio>
#include <memory>
#include <vector>

using namespace sw;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)
static constexpr double kPi = 3.14159265358979323846;
static constexpr double kCentre = 7.1e6;

static Signal iqSignal() { Signal s; s.type = PortType::IQ; s.audio.assign((size_t)kBlock * 2, 0.f); s.iq.reserve(kIqMax); return s; }
static Signal audioSignal() { Signal s; s.audio.assign((size_t)kBlock * 2, 0.f); return s; }

// power of one frequency in the audio (Goertzel), relative to the total
static double tonePart(const std::vector<float>& x, double hz) {
    const double w = 2 * kPi * hz / kRate, c = 2 * std::cos(w);
    double s1 = 0, s2 = 0, tot = 0;
    for (float v : x) { const double s = v + c * s1 - s2; s2 = s1; s1 = s; tot += (double)v * v; }
    const double p = s1 * s1 + s2 * s2 - c * s1 * s2;
    return tot > 0 ? 2 * p / ((double)x.size() * tot) : 0;
}

struct Chain {
    std::unique_ptr<Module> src{makeIqTestSignal()}, nb{makeIqNoiseBlanker()}, ex{makeIqExplorer()}, rx{makeReceiver()};
    Signal a = iqSignal(), b = iqSignal(), c = iqSignal(), o = audioSignal();
    bool useNb = false;
    explicit Chain(int rateIdx) { iqTestSetup(src.get(), rateIdx, kCentre); rx->applySettings(); }
    // runs for seconds, returns the sound after the first skip seconds
    std::vector<float> run(double seconds, double skip = 0.6) {
        std::vector<float> y;
        const int blocks = (int)(seconds * 100);
        for (int i = 0; i < blocks; i++) {
            src->process(nullptr, &a);
            const Signal* p = &a;
            if (useNb) { const Signal* in[1] = {&a}; nb->process(in, &b); p = &b; }
            { const Signal* in[1] = {p}; ex->process(in, &c); }
            { const Signal* in[1] = {&c}; rx->process(in, &o); }
            if (i >= (int)(skip * 100)) for (int k = 0; k < kBlock; k++) y.push_back(o.audio[(size_t)(2 * k)]);
        }
        return y;
    }
};

static double rms(const std::vector<float>& x) { double s = 0; for (float v : x) s += (double)v * v; return x.empty() ? 0 : std::sqrt(s / x.size()); }

int main() {
    for (int rateIdx : {0, 1, 2}) {
        const char* rn[] = {"240k", "1.024M", "2.048M"};
        // AM through the AM processor: 1 kHz and 400 Hz
        {
            Chain ch(rateIdx);
            receiverSetForTest(ch.rx.get(), 0, kCentre + 50000);
            const auto y = ch.run(3.0, 1.5);
            const double p1 = tonePart(y, 1000), p4 = tonePart(y, 400);
            std::printf("%s AM: rms %.3f, 1 kHz %.2f, 400 Hz %.2f\n", rn[rateIdx], rms(y), p1, p4);
            CHECK(p1 + p4 > 0.6, "%s AM tones %.2f + %.2f", rn[rateIdx], p1, p4);
            CHECK(rms(y) > 0.02, "%s AM too quiet", rn[rateIdx]);
        }
        // USB: 800 and 1700 Hz
        {
            Chain ch(rateIdx);
            receiverSetForTest(ch.rx.get(), 1, kCentre - 20000);
            const auto y = ch.run(1.5);
            const double a = tonePart(y, 800), b = tonePart(y, 1700);
            std::printf("%s USB: 800 Hz %.2f, 1700 Hz %.2f\n", rn[rateIdx], a, b);
            CHECK(a > 0.3 && b > 0.3, "%s USB %.2f %.2f", rn[rateIdx], a, b);
        }
        // LSB 2.5 kHz above the USB carrier: the same tones mirrored (2500 - 800 = 1700, 2500 - 1700 = 800)
        {
            Chain ch(rateIdx);
            receiverSetForTest(ch.rx.get(), 2, kCentre - 20000 + 2500);
            const auto y = ch.run(1.5);
            const double a = tonePart(y, 800), b = tonePart(y, 1700);
            std::printf("%s LSB: 800 Hz %.2f, 1700 Hz %.2f\n", rn[rateIdx], a, b);
            CHECK(a > 0.3 && b > 0.3, "%s LSB %.2f %.2f", rn[rateIdx], a, b);
        }
        // CW: the 700 Hz note
        {
            Chain ch(rateIdx);
            receiverSetForTest(ch.rx.get(), 3, kCentre + 10000);
            const auto y = ch.run(2.0);
            const double p = tonePart(y, 700);
            std::printf("%s CW: 700 Hz %.2f\n", rn[rateIdx], p);
            CHECK(p > 0.5, "%s CW %.2f", rn[rateIdx], p);   // keyed: the AGC lifts the noise in the gaps
        }
        if (rateIdx == 0) continue;   // the NFM station lies outside 240 kS/s
        // NFM: 1 kHz
        {
            Chain ch(rateIdx);
            receiverSetForTest(ch.rx.get(), 4, kCentre - 60000);
            const auto y = ch.run(1.5);
            const double p = tonePart(y, 1000);
            std::printf("%s NFM: 1 kHz %.2f, rms %.3f\n", rn[rateIdx], p, rms(y));
            CHECK(p > 0.7, "%s NFM %.2f", rn[rateIdx], p);
        }
        // WFM: a broadcast-like station of its own (75 kHz deviation, 1 kHz) at +200 kHz, nothing else in its channel
        {
            std::unique_ptr<Module> rx{makeReceiver()};
            receiverSetForTest(rx.get(), 5, kCentre + 200000);
            const double fs = rateIdx == 1 ? 1024000 : 2048000;
            Signal a = iqSignal(), o = audioSignal();
            a.iqRate = fs; a.centreHz = kCentre; a.silent = false;
            double ph = 0, t = 0;
            std::vector<float> y;
            for (int b = 0; b < 200; b++) {
                a.iq.resize((size_t)(fs / 100));
                for (auto& v : a.iq) { ph += 2 * kPi * (200000 + 75000 * std::sin(2 * kPi * 1000 * t)) / fs; t += 1 / fs; v = cf32(0.3f * (float)std::cos(ph), 0.3f * (float)std::sin(ph)); }
                ph = std::fmod(ph, 2 * kPi);
                const Signal* in[1] = {&a};
                rx->process(in, &o);
                if (b >= 60) for (int k = 0; k < kBlock; k++) y.push_back(o.audio[(size_t)(2 * k)]);
            }
            const double p = tonePart(y, 1000);
            std::printf("%s WFM: 1 kHz %.2f, rms %.3f\n", rn[rateIdx], p, rms(y));
            CHECK(p > 0.8, "%s WFM %.2f", rn[rateIdx], p);
        }
    }
    // a click in the explorer retunes the receiver: tuned to nothing first, then to the CW station
    {
        Chain ch(1);
        receiverSetForTest(ch.rx.get(), 3, kCentre + 30000);
        const auto quiet = ch.run(1.0);
        explorerClick(ch.ex.get(), kCentre + 10000);
        const auto y = ch.run(2.0);
        const double p = tonePart(y, 700);
        std::printf("click: before rms %.4f, after 700 Hz %.2f\n", rms(quiet), p);
        CHECK(p > 0.5, "click-to-tune %.2f", p);
    }
    // the noise blanker catches the spikes
    {
        Chain ch(1);
        ch.useNb = true;
        receiverSetForTest(ch.rx.get(), 1, kCentre - 20000);
        ch.src->fields();   // (fields exist)
        for (auto& f : ch.src->fields()) if (f.key == "zuendfunken") f.set("1");
        ch.run(1.5);
        const std::string st = ch.nb->status();
        std::printf("noise blanker: %s\n", st.c_str());
        CHECK(st.find(" 0.00 %") == std::string::npos, "nothing blanked: %s", st.c_str());
    }
    // the sound keeps flowing when the IQ blocks vary in size (as from the stick): no gaps after the start
    {
        std::unique_ptr<Module> src{makeIqTestSignal()}, rx{makeReceiver()};
        iqTestSetup(src.get(), 1, kCentre);
        receiverSetForTest(rx.get(), 3, kCentre + 10000);
        Signal a = iqSignal(), b = iqSignal(), o = audioSignal();
        int silentBlocks = 0;
        std::vector<cf32> carry;
        for (int i = 0; i < 600; i++) {
            src->process(nullptr, &a);
            carry.insert(carry.end(), a.iq.begin(), a.iq.end());
            const size_t want = 10240 + (size_t)((i % 7) - 3) * 400;   // +-12 %
            const size_t n = std::min(want, carry.size());
            b.iq.assign(carry.begin(), carry.begin() + (long)n);
            carry.erase(carry.begin(), carry.begin() + (long)n);
            b.iqRate = a.iqRate; b.centreHz = a.centreHz; b.silent = false;
            const Signal* in[1] = {&b};
            rx->process(in, &o);
            if (i > 100 && o.silent) silentBlocks++;
        }
        std::printf("uneven blocks: %d silent blocks\n", silentBlocks);
        CHECK(silentBlocks == 0, "%d gaps", silentBlocks);
    }
    std::printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
