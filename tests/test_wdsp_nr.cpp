// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk stage 8: the WDSP noise reduction module on the sound a short-wave receiver gives.
//  - NR2: a "voice" (three harmonics, on and off every half second) in white noise: in the pauses the noise drops a lot, the voice stays;
//  - the automatic notch: a steady whistle in noise is taken out;
//  - the AGC: a weak signal (-40 dBFS) comes out at a listening level.
#include "core/module.h"
#include "modules/modules.h"
#include <cmath>
#include <cstdio>
#include <functional>
#include <memory>
#include <random>
#include <vector>

using namespace sw;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)
static constexpr double kPi = 3.14159265358979323846;

// runs `sec` seconds through the module; gen gives the input sample at time t, take sees (t, output)
static void run(Module* m, double sec, const std::function<float(double)>& gen, const std::function<void(double, float)>& take) {
    Signal in, out;
    in.audio.assign((size_t)kBlock * 2, 0.f); out.audio.assign((size_t)kBlock * 2, 0.f);
    in.silent = false;
    double t = 0;
    for (int b = 0; b < (int)(sec * 100); b++) {
        for (int i = 0; i < kBlock; i++) in.audio[(size_t)(2 * i)] = in.audio[(size_t)(2 * i + 1)] = gen(t + i / (double)kRate);
        const Signal* ins[1] = {&in};
        m->process(ins, &out);
        for (int i = 0; i < kBlock; i++) take(t + i / (double)kRate, out.audio[(size_t)(2 * i)]);
        t += kBlock / (double)kRate;
    }
}
static double dB(double p) { return 10 * std::log10(std::max(p, 1e-20)); }
// the power of one frequency in a block of samples (Goertzel, normalised to a sine's power)
static double tonePower(const std::vector<float>& x, double f) {
    const double w = 2 * kPi * f / kRate, c = 2 * std::cos(w);
    double s1 = 0, s2 = 0;
    for (float v : x) { const double s = v + c * s1 - s2; s2 = s1; s1 = s; }
    const double p = s1 * s1 + s2 * s2 - c * s1 * s2;
    return 2 * p / ((double)x.size() * x.size());
}

int main() {
    std::mt19937 rng(9);
    std::normal_distribution<float> nz(0.f, 1.f);
    {   // NR2 on a "voice" in noise; the AGC off so the levels compare
        std::unique_ptr<Module> m{makeWdspNr()};
        wdspTestSet(m.get(), true, false, false, 0);
        auto voiceOn = [](double t) { return std::fmod(t, 1.0) < 0.5; };
        auto voice = [&](double t) { return voiceOn(t) ? (float)(0.05 * (std::sin(2 * kPi * 300 * t) + 0.7 * std::sin(2 * kPi * 600 * t) + 0.5 * std::sin(2 * kPi * 900 * t))) : 0.f; };
        double inPause = 0, outPause = 0, inVoice = 0, outVoice = 0; long nP = 0, nV = 0;
        std::vector<double> inBuf;
        // a pause or a voice part is measured in its middle (away from the edges), after 4 s for the noise estimate to settle
        auto middle = [](double t) { const double ph = std::fmod(t, 0.5); return ph > 0.15 && ph < 0.35; };
        std::vector<float> outVoiceSamples, inVoiceSamples;
        double lastIn = 0;
        run(m.get(), 10, [&](double t) { lastIn = voice(t) + 0.02f * nz(rng); return (float)lastIn; }, [&](double t, float y) {
            const double td = t - 0.12;   // NR2 delays the sound (FFT 4096, overlap): compare with the input of that time
            if (td < 4 || !middle(td)) return;
            if (voiceOn(td)) { outVoice += y * y; nV++; } else { outPause += y * y; nP++; }
        });
        // the input levels, computed the same way
        for (int i = 0; i < 48000; i++) { const double t = i / 48000.0; const float v = voice(t); inVoice += v * v; }
        inVoice /= 24000;   // the voice is on half the time
        inPause = 0.02 * 0.02;
        outPause /= std::max(1L, nP); outVoice /= std::max(1L, nV);
        const double noiseDrop = dB(inPause) - dB(outPause), voiceLoss = dB(inVoice + inPause) - dB(outVoice);
        std::printf("NR2: noise in the pauses %.1f dB lower, voice %.1f dB lower\n", noiseDrop, voiceLoss);
        CHECK(noiseDrop > 10, "NR2 took only %.1f dB off the noise", noiseDrop);
        CHECK(voiceLoss < 4, "NR2 took %.1f dB off the voice", voiceLoss);
    }
    {   // the notch: a steady 1500 Hz whistle in noise
        std::unique_ptr<Module> m{makeWdspNr()};
        wdspTestSet(m.get(), false, false, true, 0);
        std::vector<float> early, late, inLate;
        run(m.get(), 6, [&](double t) { return (float)(0.1 * std::sin(2 * kPi * 1500 * t) + 0.01 * nz(rng)); }, [&](double t, float y) {
            if (t > 0.2 && t < 0.6) early.push_back(y);
            if (t > 5.0) late.push_back(y);
        });
        const double before = dB(0.1 * 0.1 / 2), after = dB(tonePower(late, 1500));
        double rest = 0; for (float v : late) rest += v * v; rest /= late.size();
        std::printf("notch: the 1500 Hz whistle %.1f dB lower after 5 s, the rest at %.1f dB (noise in: %.1f dB)\n", before - after, dB(rest), dB(0.01 * 0.01));
        CHECK(dB(rest) > dB(0.01 * 0.01) - 10, "the notch took everything away (%.1f dB left)", dB(rest));
        CHECK(before - after > 15, "the notch took only %.1f dB off the whistle", before - after);
    }
    {   // the AGC: a weak tone comes up
        std::unique_ptr<Module> m{makeWdspNr()};
        wdspTestSet(m.get(), false, false, false, 3);   // medium
        double p = 0; long n = 0;
        run(m.get(), 4, [&](double t) { return (float)(0.01 * std::sin(2 * kPi * 800 * t)); }, [&](double t, float y) { if (t > 2) { p += y * y; n++; } });
        const double lvl = dB(p / n * 2);   // the sine's peak in dBFS
        std::printf("AGC: a -40 dBFS tone comes out at %.1f dBFS\n", lvl);
        CHECK(lvl > -15 && lvl < 0.5, "AGC output %.1f dBFS", lvl);
    }
    std::printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
