// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk "Vorrang": the speech chain – the speech processor (floor tracking, presence lift, limiter), the before/after key in the
// rack, and DeepFilterNet when its library is there (in the Windows build it is; elsewhere the test says it skipped it).
#include "core/rack.h"
#include "modules/modules.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <random>
#include <string>
#include <vector>

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)
using namespace sw;

static float rmsDb(const std::vector<float>& v) { double s = 0; for (float x : v) s += (double)x * x; return (float)(10 * std::log10(s / v.size() + 1e-20)); }

// runs a module over a generated signal; returns the output (mono) of the last 'keep' seconds
template <class Gen>
static std::vector<float> run(Module* m, double seconds, double keep, Gen gen) {
    Signal in, out;
    in.type = out.type = PortType::Audio;
    in.audio.assign((size_t)kBlock * 2, 0.f);
    out.audio.assign((size_t)kBlock * 2, 0.f);
    std::vector<float> got;
    const int blocks = (int)(seconds * kRate / kBlock), from = (int)((seconds - keep) * kRate / kBlock);
    long n = 0;
    for (int b = 0; b < blocks; b++) {
        for (int i = 0; i < kBlock; i++, n++) { const float x = gen(n); in.audio[(size_t)(2 * i)] = in.audio[(size_t)(2 * i + 1)] = x; }
        in.silent = false;
        const Signal* ins[] = {&in};
        m->process(ins, &out);
        if (b >= from) for (int i = 0; i < kBlock; i++) got.push_back(out.audio[(size_t)(2 * i)]);
    }
    return got;
}

int main() {
    std::mt19937 g(7);
    std::normal_distribution<float> nd(0.f, 1.f);
    const float noise = std::pow(10.f, -40.f / 20.f);
    // ---- the speech processor
    {
        Module* sp = makeSpeechProcessor();
        sp->prepare();
        run(sp, 3.0, 0.1, [&](long) { return noise * nd(g); });
        const float fl = speechTestFloor(sp);
        CHECK(fl > -47.f && fl < -37.f, "noise floor %.1f dBFS for noise at -40 dBFS RMS", fl);
        // the presence lift: 2 kHz against 500 Hz, compressor and expander off
        for (auto& f : sp->fields()) {
            if (f.key == "verdichtung") f.set("1");
            if (f.key == "pausen_db") f.set("0");
            if (f.key == "praesenz_db") f.set("6");
        }
        sp->applySettings();
        const float lv = 0.1f;
        const float o2k = rmsDb(run(sp, 1.0, 0.5, [&](long n) { return lv * (float)std::sin(2 * 3.14159265 * 2000 * n / kRate); }));
        const float o500 = rmsDb(run(sp, 1.0, 0.5, [&](long n) { return lv * (float)std::sin(2 * 3.14159265 * 500 * n / kRate); }));
        CHECK(o2k - o500 > 4.5f && o2k - o500 < 7.f, "presence lift %.1f dB (want about 6)", o2k - o500);
        // the limiter: far too loud in, no sample over -1 dBFS (a little slack for the release)
        for (auto& f : sp->fields()) if (f.key == "ausgang_db") f.set("18");
        const auto loud = run(sp, 1.0, 0.5, [&](long n) { return 0.9f * (float)std::sin(2 * 3.14159265 * 300 * n / kRate); });
        float pk = 0;
        for (float x : loud) pk = std::max(pk, std::fabs(x));
        CHECK(pk <= 0.95f, "limiter peak %.3f", pk);
        delete sp;
    }
    // ---- the before/after key: a module with abBypass passes its input unchanged
    {
        Rack r;
        Module* src = r.add("test_signal", 0, 0);
        Module* sp = r.add("sprachprozessor", 200, 0);
        CHECK(src && sp, "modules");
        r.connect(src->id, 0, sp->id, 0, nullptr);
        for (auto& f : sp->fields()) if (f.key == "ausgang_db") f.set("-20");
        for (int i = 0; i < 50; i++) r.processBlock();
        const float with = r.outputPeakDb(sp->id, 0);
        sp->abBypass.store(true);
        for (int i = 0; i < 50; i++) r.processBlock();
        const float without = r.outputPeakDb(sp->id, 0), srcPk = r.outputPeakDb(src->id, 0);
        CHECK(without - with > 10.f, "before/after: with filters %.1f dB, without %.1f dB", with, without);
        CHECK(std::fabs(without - srcPk) < 0.5f, "without filters = the input (%.1f vs %.1f)", without, srcPk);
    }
    // ---- DeepFilterNet (when the library and the model are there)
    {
        Module* df = makeDeepFilter();
        std::string why;
        if (!deepFilterTestReady(df, 15000, &why)) {
            if (std::getenv("SW_DFN_REQUIRED")) CHECK(false, "DeepFilterNet missing: %s", why.c_str());
            else std::printf("test_speech_chain: DeepFilterNet übersprungen (%s)\n", why.c_str());
        } else {
            deepFilterTestSet(df, false, 100.f);
            const float in = rmsDb(run(df, 0.1, 0.1, [&](long) { return 0.05f * nd(g); }));
            const auto out = run(df, 3.0, 1.0, [&](long) { return 0.05f * nd(g); });
            const float o = rmsDb(out);
            CHECK(in - o > 15.f, "DeepFilterNet takes white noise down by %.1f dB (want > 15)", in - o);
            // the attenuation limit holds: at most about 12 dB less
            deepFilterTestSet(df, false, 12.f);
            const float o12 = rmsDb(run(df, 3.0, 1.0, [&](long) { return 0.05f * nd(g); }));
            CHECK(in - o12 < 16.f && in - o12 > 6.f, "with a 12 dB limit: %.1f dB less", in - o12);
            std::printf("test_speech_chain: DeepFilterNet %.1f dB (unbegrenzt), %.1f dB (Grenze 12 dB)\n", in - o, in - o12);
        }
        delete df;
    }
    std::printf(fails ? "test_speech_chain: %d FAIL\n" : "test_speech_chain: ok\n", fails);
    return fails ? 1 : 0;
}
