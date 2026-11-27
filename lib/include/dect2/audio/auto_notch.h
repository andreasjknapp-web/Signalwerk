// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Filter: the automatic notch of OnAir's audio cleanup chain (core/src/audio/audio_cleanup.cpp), moved into a header so the audio
// control chain can use it too. It finds steady narrow tones (whistles, carriers, heterodynes), up to 4, in a spectrum every ~10 ms; a
// tone must stand 18 dB over its surroundings and stay steady for about 0.25 s before it is cut, so speech harmonics are left alone.
// The cut is a band-pass subtracted from the sound (trapezoidal state-variable filter, A. Simper / Cytomic) that follows the tone.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <utility>
#include <vector>

namespace dect2 {
namespace an {

constexpr float kPi = 3.14159265358979f;
constexpr float kTiny = 1e-25f;   // keeps recursive filters out of the denormal range
inline float onePole(float tauSec, float rate) { return 1.f - std::exp(-1.f / std::max(1e-6f, tauSec * rate)); }

struct Fft {   // radix-2, in place, forward (e^-j); the inverse is run(im, re) / n
    int n = 0, lg = 0;
    std::vector<float> wr, wi;
    std::vector<uint16_t> rev;
    void init(int size) {
        n = size; lg = 0; while ((1 << lg) < n) lg++;
        wr.resize(n / 2); wi.resize(n / 2); rev.resize(n);
        for (int i = 0; i < n / 2; i++) { wr[i] = std::cos(2 * kPi * i / n); wi[i] = -std::sin(2 * kPi * i / n); }
        for (int i = 0; i < n; i++) { int r = 0; for (int b = 0; b < lg; b++) if (i & (1 << b)) r |= 1 << (lg - 1 - b); rev[i] = (uint16_t)r; }
    }
    void run(float* re, float* im) const {
        for (int i = 0; i < n; i++) { const int j = rev[i]; if (j > i) { std::swap(re[i], re[j]); std::swap(im[i], im[j]); } }
        for (int len = 2; len <= n; len <<= 1) {
            const int half = len / 2, step = n / len;
            for (int s = 0; s < n; s += len)
                for (int k = 0; k < half; k++) {
                    const float cr = wr[k * step], ci = wi[k * step];
                    const int a = s + k, b = a + half;
                    const float tr = re[b] * cr - im[b] * ci, ti = re[b] * ci + im[b] * cr;
                    re[b] = re[a] - tr; im[b] = im[a] - ti; re[a] += tr; im[a] += ti;
                }
        }
    }
};

struct Svf {   // trapezoidal SVF: band-pass with peak gain 1/k; stable while its frequency moves
    float ic1 = 0, ic2 = 0, a1 = 0, a2 = 0, a3 = 0, k = 1;
    void set(float f, float q, float rate) {
        const float g = std::tan(kPi * std::min(f, 0.45f * rate) / rate);
        k = 1.f / q; a1 = 1.f / (1.f + g * (g + k)); a2 = g * a1; a3 = g * a2;
    }
    float bp(float v0) {   // unity-peak band-pass
        const float v3 = v0 - ic2, v1 = a1 * ic1 + a2 * v3, v2 = ic2 + a2 * ic1 + a3 * v3;
        ic1 = 2 * v1 - ic1 + kTiny; ic2 = 2 * v2 - ic2;
        return k * v1;
    }
    void reset() { ic1 = ic2 = 0; }
};

struct AutoNotch {
    static constexpr int S = 4;
    // Filter fix: a track survives kMissKeep analysis frames (about 0.25 s) without its tone. In OnAir it was 5 frames (50 ms), so a
    // whistle inside speech was lost at every syllable (speech harmonics around it hide it from the 18 dB test) and was never cut. The
    // tone still needs 22 hits at a steady level to be confirmed, and the notch stays on through the syllables.
    static constexpr int kMissKeep = 24;
    int M = 0, hopA = 0;
    Fft fft;
    std::vector<float> win, ring, re, im, mag;
    int wr = 0, cnt = 0;
    float rate = 48000;
    struct Track { bool used = false; float hz = 0, lvlDb = 0, dev = 0; int age = 0, miss = 0; bool confirmed = false; };
    Track tr[S];
    Svf svf[S];
    float f[S] = {}, g[S] = {}, fTarget[S] = {}, gTarget[S] = {};
    float cAtk = 0, cRel = 0;

    void init(int m, float r) {
        M = m; hopA = m / 2; rate = r; fft.init(m);
        win.resize(m); for (int i = 0; i < m; i++) win[i] = 0.5f - 0.5f * std::cos(2 * kPi * i / m);
        ring.assign(m, 0.f); re.assign(m, 0.f); im.assign(m, 0.f); mag.assign(m / 2 + 1, 0.f);
        cAtk = onePole(0.020f, r / 32.f); cRel = onePole(0.350f, r / 32.f);   // per control step (32 samples)
        reset();
    }
    void reset() {
        std::fill(ring.begin(), ring.end(), 0.f); wr = cnt = 0;
        for (int i = 0; i < S; i++) { tr[i] = Track(); svf[i].reset(); f[i] = fTarget[i] = 0; g[i] = gTarget[i] = 0; }
    }
    void analyse() {
        for (int i = 0; i < M; i++) { re[i] = ring[(wr + i) % M] * win[i]; im[i] = 0; }
        fft.run(re.data(), im.data());
        const int K = M / 2 + 1;
        const float sc = 4.f / M;   // Hann: a sinusoid of amplitude A reads A * M / 4
        for (int k = 0; k < K; k++) mag[k] = std::sqrt(re[k] * re[k] + im[k] * im[k]) * sc;
        const float binHz = rate / M;
        struct Cand { float hz, db; } cand[S]; int nc = 0;
        // candidates: local maxima well above their surroundings (a tone: narrow, the neighbours at +-4..10 bins are far lower)
        for (int k = 6; k < K - 6; k++) {
            const float m = mag[k];
            if (m < 0.0025f || m < mag[k - 1] || m < mag[k + 1] || m < mag[k - 2] || m < mag[k + 2]) continue;
            float fl = 0; int c = 0;
            for (int d = 4; d <= 10; d++) { if (k - d >= 1) { fl += mag[k - d] * mag[k - d]; c++; } if (k + d < K) { fl += mag[k + d] * mag[k + d]; c++; } }
            fl = std::sqrt(fl / std::max(1, c)) + 1e-9f;
            if (m < 8.f * fl) continue;   // 18 dB above the floor around it
            const float la = std::log(mag[k - 1] + 1e-12f), lb = std::log(m + 1e-12f), lc = std::log(mag[k + 1] + 1e-12f);
            const float den = la - 2 * lb + lc, off = den < -1e-9f ? 0.5f * (la - lc) / den : 0.f;
            Cand cd{(k + std::max(-0.5f, std::min(0.5f, off))) * binHz, 20.f * std::log10(m)};
            if (nc < S) cand[nc++] = cd;
            else { int w = 0; for (int i = 1; i < S; i++) if (cand[i].db < cand[w].db) w = i; if (cd.db > cand[w].db) cand[w] = cd; }
        }
        bool matched[S] = {};
        for (int t = 0; t < S; t++) {
            if (!tr[t].used) continue;
            int best = -1; float bd = 2.2f * binHz;
            for (int c = 0; c < nc; c++) { if (matched[c]) continue; const float d = std::fabs(cand[c].hz - tr[t].hz); if (d < bd) { bd = d; best = c; } }
            if (best >= 0) {
                matched[best] = true;
                Track& T = tr[t];
                T.hz += 0.6f * (cand[best].hz - T.hz);
                const float prev = T.lvlDb;
                T.lvlDb += 0.25f * (cand[best].db - T.lvlDb);
                T.dev += 0.2f * (std::fabs(cand[best].db - prev) - T.dev);
                T.age++; T.miss = 0;
                if (T.age >= 22 && T.dev < 2.5f) T.confirmed = true;   // about 0.25 s of a steady narrow tone at 48 kHz
            } else if (++tr[t].miss > kMissKeep) { tr[t] = Track(); }
        }
        for (int c = 0; c < nc; c++) {
            if (matched[c]) continue;
            for (int t = 0; t < S; t++) if (!tr[t].used) { tr[t].used = true; tr[t].hz = cand[c].hz; tr[t].lvlDb = cand[c].db; tr[t].dev = 0; tr[t].age = 1; tr[t].miss = 0; tr[t].confirmed = false; break; }
        }
        for (int t = 0; t < S; t++) {
            const bool on = tr[t].used && tr[t].confirmed && tr[t].miss <= kMissKeep;
            gTarget[t] = on ? 1.f : 0.f;
            if (tr[t].used) fTarget[t] = tr[t].hz;
            if (on && f[t] == 0) f[t] = fTarget[t];
        }
    }
    // in place on x[0..n); enable: the switch. Segments of 32 samples: the analysis sees the sound before the notch.
    void process(float* x, int n, bool enable) {
        for (int i0 = 0; i0 < n; i0 += 32) {
            const int m = std::min(32, n - i0);
            for (int j = 0; j < m; j++) {
                ring[wr] = x[i0 + j]; wr = (wr + 1) % M;
                if (++cnt >= hopA) { cnt = 0; if (enable) analyse(); else for (int t = 0; t < S; t++) gTarget[t] = 0; }
            }
            for (int t = 0; t < S; t++) {
                g[t] += (gTarget[t] - g[t]) * (gTarget[t] > g[t] ? cAtk : cRel);
                if (f[t] > 0 && fTarget[t] > 0) f[t] += (fTarget[t] - f[t]) * 0.35f;
                if (g[t] <= 1e-3f && gTarget[t] == 0.f) { g[t] = 0.f; svf[t].reset(); continue; }
                if (f[t] <= 0) continue;
                svf[t].set(f[t], std::max(8.f, std::min(60.f, f[t] / 25.f + 8.f)), rate);
                for (int j = 0; j < m; j++) x[i0 + j] -= g[t] * svf[t].bp(x[i0 + j]);
            }
        }
    }
    float slotHz(int t) const { return (tr[t].used && tr[t].confirmed && g[t] > 0.05f) ? tr[t].hz : 0.f; }
};

}  // namespace an
}  // namespace dect2
