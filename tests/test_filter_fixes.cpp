// SPDX-License-Identifier: GPL-3.0-or-later
// Filter: tests for the fixes made to the filters taken from OnAir, and for the noise blanker taken out of the general receiver.
//  1. CTCSS: every standard tone against itself and its neighbours (OnAir opened on the neighbour)
//  2. clarifier: the mirror image of a shifted tone (OnAir: only 5..13 dB down below 500 Hz)
//  3. auto notch of the audio control chain leaves speech alone and still removes a whistle
//  4. cleanup chain: switching on and off never mixes the delayed and undelayed sound
//  5. cleanup chain: after a mono stretch the right channel plays no old sound
//  6. noise blanker: impulses go, the signal stays
#include "dect2/audio/audio_cleanup.h"
#include "dect2/audio/audio_control.h"
#include "dect2/general/noise_blanker.h"
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdio>
#include <random>
#include <vector>

using namespace dect2;
using namespace dect2::actl;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { printf("FAIL %s:%d: ", __FILE__, __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)
static constexpr double kPi = 3.14159265358979323846;
static constexpr int R = 48000;

// level of a tone in dB (amplitude 1 = 0 dB) over x[from..]
static float toneDb(const std::vector<float>& x, double hz, size_t from) {
    double re = 0, im = 0; size_t n = 0;
    for (size_t i = from; i < x.size(); i++, n++) { const double w = 0.5 - 0.5 * std::cos(2 * kPi * (double)n / (double)(x.size() - from)); re += w * x[i] * std::cos(2 * kPi * hz * i / R); im -= w * x[i] * std::sin(2 * kPi * hz * i / R); }
    return (float)(20 * std::log10(std::max(4.0 * std::sqrt(re * re + im * im) / (double)n, 1e-12)));
}
template <class Chain> static std::vector<float> run(Chain& c, const std::vector<float>& st) {   // interleaved stereo in and out
    std::vector<float> out(st.size()), sc(Chain::kMaxChunk * 2);
    for (size_t i = 0; i < st.size() / 2; i += 480) {
        const int n = (int)std::min<size_t>(480, st.size() / 2 - i);
        const float* o = c.process(&st[2 * i], n, sc.data());
        std::copy(o, o + 2 * n, out.begin() + (long)(2 * i));
    }
    return out;
}
static std::vector<float> chan(const std::vector<float>& st, int c) { std::vector<float> o(st.size() / 2); for (size_t i = 0; i < o.size(); i++) o[i] = st[2 * i + c]; return o; }

int main() {
    // 1. CTCSS: each tone against itself and its table neighbours, in noise as in OnAir's own test
    {
        int wrongOpen = 0, missed = 0; float worstLatency = 0;
        for (int w = 0; w < 50; w++) {
            for (int d = -1; d <= 1; d++) {
                const int t = w + d;
                if (t < 0 || t >= 50) continue;
                std::mt19937 rng(100 + w * 3 + d); std::normal_distribution<float> nd(0.f, 0.1f);
                ToneDetector det; det.prepare(R, kCtcssHz[w]);
                std::vector<float> x((size_t)R * 2);
                for (size_t i = 0; i < x.size(); i++) x[i] = nd(rng) + 0.05f * (float)std::sin(2 * kPi * kCtcssHz[t] * i / R);
                int firstOn = -1, onBlocks = 0, blocks = 0;
                for (size_t i = 0; i < x.size(); i += 480) {
                    const bool p = det.process(&x[i], 480);
                    if (i >= (size_t)R) { blocks++; onBlocks += p; }   // after the window has filled
                    if (p && firstOn < 0) firstOn = (int)i;
                }
                if (d == 0) { if (onBlocks < blocks) { missed++; printf("  missed %.1f Hz (%d of %d)\n", kCtcssHz[w], onBlocks, blocks); } if (firstOn >= 0) worstLatency = std::max(worstLatency, (float)firstOn / R); }
                else if (firstOn >= 0) { wrongOpen++; printf("  %.1f Hz set, opened on %.1f Hz\n", kCtcssHz[w], kCtcssHz[t]); }
            }
        }
        printf("ctcss: %d wrong opens on neighbours, %d missed, slowest open %.2f s\n", wrongOpen, missed, worstLatency);
        CHECK(wrongOpen == 0, "ctcss opened on a neighbouring tone %d times", wrongOpen);
        CHECK(missed == 0, "ctcss missed its own tone %d times", missed);
        CHECK(worstLatency <= 1.01f, "ctcss opens within 1 s (%.2f)", worstLatency);
    }
    // 2. clarifier: mirror image of a tone shifted by +200 Hz (image at |f - 200|... i.e. at f_in - 2 * ... measured at 200 - f mirrored)
    {
        for (double f : {300.0, 500.0, 700.0, 1000.0, 2000.0}) {
            AudioControlConfig cfg; AudioControl ac; ac.setConfig(&cfg); ac.prepare(R);
            AudioControlSettings s; s.on = true; s.shiftHz = 200; cfg.set(s);
            std::vector<float> in((size_t)R * 2 * 1);
            for (size_t i = 0; i < in.size() / 2; i++) in[2 * i] = in[2 * i + 1] = 0.4f * (float)std::sin(2 * kPi * f * i / R);
            const auto o = chan(run(ac, in), 0);
            const float want = toneDb(o, f + 200, 12000), image = toneDb(o, std::fabs(f - 200), 12000);
            printf("clarifier %4.0f -> %4.0f Hz: wanted %.1f dB, mirror at %.0f Hz %.1f dB below\n", f, f + 200, want, std::fabs(f - 200), want - image);
            CHECK(want - image >= 40.f, "clarifier mirror of %.0f Hz only %.1f dB down", f, want - image);
        }
    }
    // 3. auto notch of the control chain: speech-like sound untouched, a whistle in it removed
    {
        std::vector<float> sp((size_t)R * 6 * 2), wh = sp;
        double ph = 0, pw = 0;
        for (size_t i = 0; i < sp.size() / 2; i++) {
            const double t = (double)i / R, f0 = 120 + 30 * std::sin(2 * kPi * 0.7 * t) + 15 * std::sin(2 * kPi * 3.1 * t);
            ph += 2 * kPi * f0 / R;
            double v = 0;
            for (int h = 1; h <= 25 && h * f0 < 3500; h++) {
                const double fh = h * f0;
                v += (std::exp(-std::pow((fh - 500 - 200 * std::sin(2 * kPi * 2 * t)) / 250, 2)) + 0.6 * std::exp(-std::pow((fh - 1500) / 300, 2))) * std::sin(h * ph);
            }
            v *= 0.2 * std::max(0.0, std::sin(2 * kPi * 4 * t));
            pw += 2 * kPi * 1234.0 / R;
            sp[2 * i] = sp[2 * i + 1] = (float)v;
            wh[2 * i] = wh[2 * i + 1] = (float)(v + 0.1 * std::sin(pw));
        }
        AudioControlConfig cfg; AudioControl ac; ac.setConfig(&cfg); ac.prepare(R);
        AudioControlSettings s; s.on = true; s.autoNotch = true; cfg.set(s);
        const auto o = run(ac, sp);
        double e = 0, p = 0; for (size_t i = (size_t)R; i < sp.size() / 2; i++) { const double d = o[2 * i] - sp[2 * i]; e += d * d; p += (double)sp[2 * i] * sp[2 * i]; }
        const double spDb = 10 * std::log10(p / std::max(e, 1e-30));
        printf("auto notch on speech: change %.1f dB below the speech\n", spDb);
        CHECK(spDb > 30.0, "auto notch changes speech (only %.1f dB below it)", spDb);
        AudioControl ac2; ac2.setConfig(&cfg); ac2.prepare(R);
        const auto o2 = chan(run(ac2, wh), 0), w2 = chan(wh, 0);
        const float depth = toneDb(w2, 1234, 2 * R) - toneDb(o2, 1234, 2 * R);
        printf("auto notch on speech + whistle: whistle %.1f dB down\n", depth);
        CHECK(depth > 20.f, "whistle in speech only %.1f dB down", depth);
    }
    // 4. cleanup chain switched on and off: how long the output is neither the plain input nor the chain's (delayed) output.
    //    OnAir crossfaded the two with a 10 ms one-pole ramp after an empty delay line: tens of ms of comb filtering each time.
    {
        AudioCleanupConfig cfg; AudioCleanup ac; ac.setConfig(&cfg); ac.prepare(R);
        std::vector<float> sc(AudioCleanup::kMaxChunk * 2), blk(960), hist;
        float peak = 0; int frames = 0; long mixed = 0; const int lag = ac.latencySamples();
        for (int b = 0; b < 400; b++) {
            AudioCleanupSettings s; s.master = (b / 25) % 2 == 1; cfg.set(s);   // toggles every 0.25 s: 15 switches
            for (int i = 0; i < 480; i++) { const float v = 0.5f * (float)std::sin(2 * kPi * 2900.0 * (frames + i) / R); blk[2 * i] = blk[2 * i + 1] = v; hist.push_back(v); }
            const float* o = ac.process(blk.data(), 480, sc.data());
            for (int i = 0; i < 480; i++) {
                const int n = frames + i; const float y = o[2 * i], now = hist[(size_t)n], late = n >= lag ? hist[(size_t)(n - lag)] : 0.f;
                peak = std::max(peak, std::fabs(y));
                if (std::fabs(y - now) > 0.01f && std::fabs(y - late) > 0.01f) mixed++;
            }
            frames += 480;
        }
        printf("cleanup on/off 15 times: %.1f ms of transition per switch, output peak %.3f (input 0.500)\n", 1000.0 * mixed / 15 / R, peak);
        CHECK(peak <= 0.5001f, "switching made the sound louder (peak %.3f)", peak);
        CHECK(mixed / 15 <= (long)(0.007 * R), "each switch takes %.1f ms", 1000.0 * mixed / 15 / R);
    }
    // 5. cleanup chain: stereo, then mono, then stereo again: the right channel must not replay the first stereo stretch
    {
        AudioCleanupConfig cfg; AudioCleanup ac; ac.setConfig(&cfg); ac.prepare(R);
        AudioCleanupSettings s; s.master = true; cfg.set(s);
        std::vector<float> st((size_t)R * 2 * 2);
        const size_t a = R / 2, b = R, c = (size_t)(R * 1.05);
        for (size_t i = 0; i < st.size() / 2; i++) {
            float l = 0.2f * (float)std::sin(2 * kPi * 500.0 * i / R), r = l;
            if (i < a) r = 0.4f * (float)std::sin(2 * kPi * 3000.0 * i / R);   // first stereo stretch: 3 kHz on the right
            else if (i >= c) r = 0.9f * l;                                     // stereo again
            if (i >= a && i < b) { r = l; }                                    // mono stretch
            st[2 * i] = l; st[2 * i + 1] = r;
        }
        (void)b;
        const auto o = run(ac, st);
        // the right output must be the right input, one NR window (latencySamples) late, right from the switch back to stereo
        const size_t lag = (size_t)ac.latencySamples();
        double e = 0, p = 0;
        for (size_t i = c; i < c + lag + 4800; i++) { const double d = o[2 * i + 1] - st[2 * (i - lag) + 1]; e += d * d; p += (double)st[2 * (i - lag) + 1] * st[2 * (i - lag) + 1]; }
        const double lvl = 10 * std::log10(p / std::max(e, 1e-30));
        printf("after mono -> stereo: right channel matches its input %.1f dB (old sound would spoil this)\n", lvl);
        CHECK(lvl > 60.0, "the right channel replays old sound (match only %.1f dB)", lvl);
    }
    // 6. noise blanker: AM-like carrier with clicks
    {
        const double fs = 48000;
        std::vector<cf32> clean((size_t)fs), x;
        for (size_t i = 0; i < clean.size(); i++) { const double m = 1 + 0.5 * std::sin(2 * kPi * 400 * i / fs); clean[i] = cf32((float)(0.1 * m), 0.f); }
        x = clean;
        std::mt19937 rng(4);
        int clicks = 0;
        for (size_t i = 2000; i < x.size(); i += 997 + rng() % 500) { x[i] += cf32(3.f, -2.f); x[i + 1] += cf32(-2.f, 2.f); clicks++; }
        NoiseBlanker nb; nb.setThresholdDb(12);
        std::vector<cf32> y = x;
        for (size_t i = 0; i < y.size(); i += 480) { std::vector<cf32> blk(y.begin() + (long)i, y.begin() + (long)std::min(i + 480, y.size())); nb.process(blk, fs); std::copy(blk.begin(), blk.end(), y.begin() + (long)i); }
        double eIn = 0, eOut = 0, ps = 0;
        for (size_t i = 1000; i < x.size(); i++) { eIn += std::norm(x[i] - clean[i]); eOut += std::norm(y[i] - clean[i]); ps += std::norm(clean[i]); }
        printf("noise blanker: %d clicks, error %.1f dB below the signal before, %.1f dB after, %llu samples blanked\n", clicks, 10 * std::log10(ps / eIn), 10 * std::log10(ps / eOut), (unsigned long long)nb.blanked());
        CHECK(10 * std::log10(ps / eOut) > 40.0, "noise blanker left %.1f dB", 10 * std::log10(ps / eOut));
        CHECK(nb.blanked() < (uint64_t)clicks * 12, "noise blanker blanked too much (%llu)", (unsigned long long)nb.blanked());
    }
    if (fails) { printf("filter fixes: %d FAILED\n", fails); return 1; }
    printf("filter fixes: all passed\n");
    return 0;
}
