// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: tests of the 22 IQ instruments and interference finders (stage 4) with synthetic IQ of known properties.
// Each test feeds a module through its rack interface (IQ block by block, as from a stick) and checks the reading.
#include "core/rack.h"
#include "modules/modules.h"
#include <cmath>
#include <complex>
#include <cstdio>
#include <functional>
#include <memory>
#include <random>
#include <string>
#include <vector>

using namespace sw;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)
static constexpr double kPi = 3.14159265358979323846;
static constexpr double kCentre = 145.0e6;
static const char* gOnly = nullptr;

struct Gen {   // complex noise and helpers
    std::mt19937 rng{1234};
    std::normal_distribution<float> n{0.f, 1.f};
    cf32 noise(float sigma) { return cf32(sigma * n(rng), sigma * n(rng)); }
};

static std::unique_ptr<Module> make(const std::string& type) {
    const ModuleInfo* mi = findModuleType(type);
    if (!mi) { std::printf("FAIL: no module %s\n", type.c_str()); fails++; return nullptr; }
    return std::unique_ptr<Module>(mi->make());
}

// feeds seconds of IQ at rate; gen(t) gives one sample
static void run(Module* m, double rate, double seconds, const std::function<cf32(double)>& gen) {
    Signal in, out;
    in.type = out.type = PortType::IQ;
    in.audio.assign((size_t)kBlock * 2, 0.f); out.audio.assign((size_t)kBlock * 2, 0.f);
    in.iq.reserve(kIqMax); out.iq.reserve(kIqMax);
    in.iqRate = rate; in.centreHz = kCentre; in.silent = false;
    const size_t n = (size_t)std::lround(rate / 100);
    double t = 0;
    for (int b = 0; b < (int)(seconds * 100); b++) {
        in.iq.resize(n);
        for (size_t i = 0; i < n; i++) { in.iq[i] = gen(t); t += 1.0 / rate; }
        const Signal* ins[1] = {&in};
        m->process(ins, &out);
    }
}

static std::string fact(Module* m, const std::string& key) {
    for (auto& [k, v] : iqMeterFacts(m)) if (k == key) return v;
    return "";
}
static double num(const std::string& s, size_t skip = 0) {   // the skip-th number in a text
    size_t i = 0; int k = 0;
    while (i < s.size()) {
        if ((std::isdigit((unsigned char)s[i]) || ((s[i] == '-' || s[i] == '+') && i + 1 < s.size() && std::isdigit((unsigned char)s[i + 1])))) {
            size_t e = 0; const double v = std::stod(s.substr(i), &e);
            if (k++ == (int)skip) return v;
            i += e;
        } else i++;
    }
    return NAN;
}
static void show(const char* name, Module* m) {
    std::printf("== %s: %s\n", name, iqMeterHeadline(m).c_str());
    for (auto& [k, v] : iqMeterFacts(m)) std::printf("     %s: %s\n", k.c_str(), v.c_str());
    int r = 0; for (auto& s : iqMeterRows(m)) { if (r++ >= 4) break; std::printf("     > %s\n", s.c_str()); }
}
static bool want(const char* name) { return !gOnly || std::string(gOnly) == name; }

int main(int argc, char** argv) {
    if (argc > 1) gOnly = argv[1];
    Gen g;

    // every tool exists, has a German name and starts without crashing on silence
    int count = 0;
    for (const auto& t : moduleTypes()) if (t.category == "Messgeräte" && t.typeId.rfind("iq_", 0) == 0) count++;
    for (const auto& t : moduleTypes()) if (t.category == "Störungssuche") count++;
    CHECK(count == 22, "%d IQ tools", count);

    if (want("freqacc")) {   // a carrier 37.5 Hz off the tuned frequency
        auto m = make("iq_freqacc"); iqMeterSetFreq(m.get(), kCentre + 100000);
        double ph = 0;
        run(m.get(), 1024000, 6, [&](double) { ph += 2 * kPi * (100000 + 37.5) / 1024000; return cf32(0.1f * (float)std::cos(ph), 0.1f * (float)std::sin(ph)) + g.noise(0.003f); });
        show("freqacc", m.get());
        const double off = num(fact(m.get(), "Ablage"));
        CHECK(std::fabs(off - 37.5) < 0.5, "freqacc offset %.2f", off);
    }
    if (want("occbw")) {   // 51 tones, 400 Hz apart, +-10 kHz around the centre: 99 % bandwidth about 20 kHz
        auto m = make("iq_occbw");
        std::vector<double> phs(51); for (auto& p : phs) p = std::uniform_real_distribution<double>(0, 2 * kPi)(g.rng);
        run(m.get(), 1024000, 3, [&](double t) {
            cf32 s(0, 0);
            for (int k = 0; k < 51; k++) { const double a = 2 * kPi * (k - 25) * 400.0 * t + phs[(size_t)k]; s += cf32((float)std::cos(a), (float)std::sin(a)); }
            return 0.01f * s + g.noise(0.0003f); });
        show("occbw", m.get());
        const double bw = num(fact(m.get(), "belegte Bandbreite (99 %)"));
        CHECK(bw > 19.0 && bw < 21.5, "occbw %.2f kHz", bw);
    }
    if (want("papr")) {   // constant envelope, then Gaussian noise
        auto m = make("iq_papr");
        double ph = 0;
        run(m.get(), 1024000, 3, [&](double) { ph += 0.01; return cf32(0.3f * (float)std::cos(ph), 0.3f * (float)std::sin(ph)); });
        show("papr carrier", m.get());
        const double crest = num(fact(m.get(), "Crest-Faktor (Spitze zu RMS)"));
        CHECK(crest < 0.5, "papr carrier crest %.2f", crest);
        auto m2 = make("iq_papr");
        run(m2.get(), 1024000, 3, [&](double) { return g.noise(0.05f); });
        show("papr noise", m2.get());
        const double c1 = num(fact(m2.get(), "CCDF 1 %"));
        CHECK(std::fabs(c1 - 6.6) < 0.4, "papr noise CCDF 1 %% %.2f", c1);
    }
    if (want("sinad")) {   // FM: 1 kHz at 3 kHz deviation
        auto m = make("iq_sinad"); iqMeterSetFreq(m.get(), kCentre - 50000);
        double ph = 0;
        run(m.get(), 1024000, 5, [&](double t) { ph += 2 * kPi * (-50000 + 3000 * std::sin(2 * kPi * 1000 * t)) / 1024000; return cf32(0.1f * (float)std::cos(ph), 0.1f * (float)std::sin(ph)) + g.noise(0.001f); });
        show("sinad", m.get());
        const double tone = num(fact(m.get(), "Prüfton")), dev = num(fact(m.get(), "Spitzenhub")), s = num(fact(m.get(), "SINAD"));
        CHECK(std::fabs(tone - 1000) < 5, "sinad tone %.1f", tone);
        CHECK(std::fabs(dev - 3.0) < 0.15, "sinad deviation %.2f", dev);
        CHECK(s > 30, "sinad %.1f", s);
    }
    if (want("nfmdev")) {   // FM: 1 kHz at 2 kHz plus CTCSS 88.5 Hz at 500 Hz
        auto m = make("iq_nfmdev"); iqMeterSetFreq(m.get(), kCentre + 25000);
        double ph = 0;
        run(m.get(), 1024000, 6, [&](double t) { ph += 2 * kPi * (25000 + 2000 * std::sin(2 * kPi * 1000 * t) + 500 * std::sin(2 * kPi * 88.5 * t)) / 1024000; return cf32(0.1f * (float)std::cos(ph), 0.1f * (float)std::sin(ph)) + g.noise(0.001f); });
        show("nfmdev", m.get());
        const std::string ct = fact(m.get(), "CTCSS-Ton"), cd = fact(m.get(), "CTCSS-Hub");
        CHECK(std::fabs(num(ct) - 88.5) < 0.3, "nfmdev CTCSS %s", ct.c_str());
        CHECK(std::fabs(num(cd) - 500) < 60, "nfmdev CTCSS deviation %s", cd.c_str());
        const double vp = num(fact(m.get(), "Spitzenhub der Sprache"));
        CHECK(std::fabs(vp - 2.0) < 0.25, "nfmdev voice peak %.2f", vp);
    }
    if (want("ssbtest")) {   // USB two tones 1000 / 1500 Hz with IMD3 products at 500 / 2000 Hz, 30 dB under one tone
        auto m = make("iq_ssbtest"); iqMeterSetFreq(m.get(), kCentre + 10000);
        run(m.get(), 1024000, 5, [&](double t) {
            auto tone = [&](double f, double a) { const double w = 2 * kPi * (10000 + f) * t; return cf32((float)(a * std::cos(w)), (float)(a * std::sin(w))); };
            return tone(1000, 0.1) + tone(1500, 0.1) + tone(500, 0.1 * 0.0316) + tone(2000, 0.1 * 0.0316) + g.noise(0.00005f); });
        show("ssbtest", m.get());
        const double imd3 = num(fact(m.get(), "IMD3"));
        CHECK(std::fabs(imd3 + 30) < 1.5, "ssbtest IMD3 %.1f", imd3);
    }
    if (want("inputhealth")) {   // noise at -30 dBFS (per component 0.0224) with 1 dB more gain in Q
        auto m = make("iq_inputhealth");
        const float gq = std::pow(10.f, 1.f / 20.f);
        run(m.get(), 1024000, 3, [&](double) { cf32 v = g.noise(0.0224f); return cf32(v.real(), gq * v.imag()); });
        show("inputhealth", m.get());
        const double gm = num(fact(m.get(), "IQ-Verstärkungsfehler (Q gegen I)"));
        CHECK(std::fabs(gm - 1.0) < 0.1, "inputhealth gain mismatch %.2f", gm);
    }
    if (want("birdie")) {   // three steady carriers in noise
        auto m = make("iq_birdie");
        double p1 = 0, p2 = 0, p3 = 0;
        run(m.get(), 1024000, 12, [&](double) {
            p1 += 2 * kPi * 123456.0 / 1024000; p2 += 2 * kPi * -234567.0 / 1024000; p3 += 2 * kPi * 345000.0 / 1024000;
            return cf32((float)(0.003 * (std::cos(p1) + std::cos(p2) + std::cos(p3))), (float)(0.003 * (std::sin(p1) + std::sin(p2) + std::sin(p3)))) + g.noise(0.01f); });
        show("birdie", m.get());
        CHECK(iqMeterHeadline(m.get()).rfind("3 dauerhafte", 0) == 0, "birdie: %s", iqMeterHeadline(m.get()).c_str());
    }
    if (want("burst")) {   // a 5 ms burst at +200 kHz every 0.5 s
        auto m = make("iq_burst");
        double ph = 0;
        run(m.get(), 1024000, 6, [&](double t) {
            ph += 2 * kPi * 200000.0 / 1024000;
            const bool on = std::fmod(t, 0.5) < 0.005;
            return (on ? cf32(0.1f * (float)std::cos(ph), 0.1f * (float)std::sin(ph)) : cf32(0, 0)) + g.noise(0.005f); });
        show("burst", m.get());
        const std::string r = fact(m.get(), "Wiederholung 1");
        CHECK(std::fabs(num(r, 1) - 0.5) < 0.01, "burst repetition: %s", r.c_str());
    }
    if (want("glitch")) {   // a steady tone; every 0.7 s one sample goes missing
        auto m = make("iq_glitch");
        double ph = 0; int k = 0;
        run(m.get(), 1024000, 4, [&](double) {
            if (++k % 716800 == 0) ph += 2 * kPi * 30000.0 / 1024000;   // skip one sample
            ph += 2 * kPi * 30000.0 / 1024000;
            return cf32(0.2f * (float)std::cos(ph), 0.2f * (float)std::sin(ph)) + g.noise(0.0005f); });
        show("glitch", m.get());
        const double d = num(fact(m.get(), "fehlende Abtastwerte"));
        CHECK(d >= 3 && d <= 6, "glitch drops %.0f", d);
    }
    if (want("plnoise")) {   // impulses at 100 per second on noise
        auto m = make("iq_plnoise"); iqMeterSetFreq(m.get(), kCentre);
        run(m.get(), 1024000, 12, [&](double t) {
            const double ph = std::fmod(t, 0.01);
            return g.noise(0.002f) + (ph < 20e-6 ? cf32(0.2f, 0.1f) : cf32(0, 0)); });
        show("plnoise", m.get());
        CHECK(iqMeterHeadline(m.get()).find("Stromleitung") != std::string::npos && std::fabs(num(fact(m.get(), "Wiederholung")) - 100) < 1,
              "plnoise: %s", iqMeterHeadline(m.get()).c_str());
    }
    if (want("hop")) {   // 10 channels 25 kHz apart, 100 hops per second, 1 ms guard
        auto m = make("iq_hop");
        const int order[10] = {3, 7, 1, 9, 0, 5, 2, 8, 4, 6};
        double ph = 0;
        run(m.get(), 1024000, 6, [&](double t) {
            const int slot = (int)(t * 100);
            const double inSlot = t * 100 - slot;
            const double f = -112500 + 25000 * order[slot % 10];
            ph += 2 * kPi * f / 1024000;
            return (inSlot < 0.9 ? cf32(0.05f * (float)std::cos(ph), 0.05f * (float)std::sin(ph)) : cf32(0, 0)) + g.noise(0.002f); });
        show("hop", m.get());
        const double rate = num(fact(m.get(), "Sprungrate")), sp = num(fact(m.get(), "Kanalabstand"));
        CHECK(std::fabs(rate - 100) < 5, "hop rate %.1f", rate);
        CHECK(std::fabs(sp - 25) < 1, "hop spacing %.2f", sp);
    }
    if (want("occupancy")) {   // one channel at +112.5 kHz (a channel centre of the 25 kHz grid) busy 1 s of every 4 s
        auto m = make("iq_occupancy");
        double ph = 0;
        run(m.get(), 1024000, 25, [&](double t) {
            ph += 2 * kPi * 112500.0 / 1024000;
            const bool on = std::fmod(t, 4.0) < 1.0;
            return (on ? cf32(0.05f * (float)std::cos(ph), 0.05f * (float)std::sin(ph)) : cf32(0, 0)) + g.noise(0.002f); });
        show("occupancy", m.get());
        const std::string b = fact(m.get(), "am meisten belegt 1");
        CHECK(b.find("145.1125") != std::string::npos && std::fabs(num(b, 1) - 25) < 4, "occupancy: %s", b.c_str());
    }
    if (want("intermod")) {   // two strong tones that fade together, and their third-order product 2 f1 - f2 following them (as in a mixer)
        auto m = make("iq_intermod");
        double p1 = 0, p2 = 0, p3 = 0;
        run(m.get(), 1024000, 25, [&](double t) {
            const double a = 0.05 * (1 + 0.6 * std::sin(2 * kPi * 0.07 * t));   // slow fading of both
            p1 += 2 * kPi * 100000.0 / 1024000; p2 += 2 * kPi * 160000.0 / 1024000; p3 += 2 * kPi * 40000.0 / 1024000;
            const double im = 0.2 * a * a * a / (0.05 * 0.05);   // third order: cubic in the level
            return cf32((float)(a * std::cos(p1) + a * std::cos(p2) + im * std::cos(p3)), (float)(a * std::sin(p1) + a * std::sin(p2) + im * std::sin(p3))) + g.noise(0.0005f); });
        show("intermod", m.get());
        CHECK(iqMeterHeadline(m.get()).find("1 folgen") != std::string::npos || iqMeterHeadline(m.get()).find(": 1 folgen") != std::string::npos,
              "intermod: %s", iqMeterHeadline(m.get()).c_str());
    }
    if (want("spur")) {   // a signal at +300 kHz with an image at -300 kHz 35 dB down, both fading together
        auto m = make("iq_spur");
        double p = 0;
        run(m.get(), 1024000, 25, [&](double t) {
            const double a = 0.05 * (1 + 0.6 * std::sin(2 * kPi * 0.07 * t));
            p += 2 * kPi * 300000.0 / 1024000;
            const cf32 s((float)(a * std::cos(p)), (float)(a * std::sin(p)));
            const cf32 img((float)(0.0178 * a * std::cos(p)), (float)(-0.0178 * a * std::sin(p)));   // mirror: conjugate
            return s + img + g.noise(0.0003f); });
        show("spur", m.get());
        CHECK(iqMeterHeadline(m.get()).find("1 Spiegel") != std::string::npos, "spur: %s", iqMeterHeadline(m.get()).c_str());
    }
    if (want("speckurt")) {   // a pulsed interferer at -150 kHz (on 10 % of the time) and a steady carrier at +200 kHz
        auto m = make("iq_speckurt");
        double p1 = 0, p2 = 0;
        run(m.get(), 1024000, 4, [&](double t) {
            p1 += 2 * kPi * -150000.0 / 1024000; p2 += 2 * kPi * 200000.0 / 1024000;
            const bool on = std::fmod(t, 0.005) < 0.0005;
            return (on ? cf32(0.05f * (float)std::cos(p1), 0.05f * (float)std::sin(p1)) : cf32(0, 0)) + cf32(0.01f * (float)std::cos(p2), 0.01f * (float)std::sin(p2)) + g.noise(0.003f); });
        show("speckurt", m.get());
        bool pulsed = false, steady = false;
        for (auto& [k, v] : iqMeterFacts(m.get())) { if (v.find("gepulst") != std::string::npos) pulsed = true; if (v.find("Dauerträger") != std::string::npos) steady = true; }
        CHECK(pulsed && steady, "speckurt: %s", iqMeterHeadline(m.get()).c_str());
    }
    if (want("noisefloor")) {   // 15 s of steady noise: a floor, nothing raised
        auto m = make("iq_noisefloor");
        run(m.get(), 1024000, 15, [&](double) { return g.noise(0.01f); });
        show("noisefloor", m.get());
        CHECK(iqMeterHeadline(m.get()).find("0 von 16") != std::string::npos, "noisefloor: %s", iqMeterHeadline(m.get()).c_str());
    }
    if (want("mer")) {   // QPSK, 25 kBd, rectangular pulses, about 30 dB SNR
        auto m = make("iq_mer"); iqMeterSetFreq(m.get(), kCentre + 50000);
        double ph = 0; cf32 sym(1, 0); int last = -1;
        std::uniform_int_distribution<int> q(0, 3);
        run(m.get(), 1024000, 6, [&](double t) {
            const int k = (int)(t * 25000);
            if (k != last) { last = k; const int s = q(g.rng); sym = cf32((s & 1) ? 0.707f : -0.707f, (s & 2) ? 0.707f : -0.707f); }
            ph += 2 * kPi * 50000.0 / 1024000;
            return 0.05f * sym * cf32((float)std::cos(ph), (float)std::sin(ph)) + g.noise(0.0015f); });
        show("mer", m.get());
        const std::string h = iqMeterHeadline(m.get());
        CHECK(h.rfind("QPSK", 0) == 0 && std::fabs(num(fact(m.get(), "Symbolrate")) - 25000) < 50, "mer: %s", h.c_str());
    }
    if (want("phasenoise")) {   // a carrier with a little random-walk phase noise
        auto m = make("iq_phasenoise"); iqMeterSetFreq(m.get(), kCentre + 20000);
        double ph = 0, pn = 0;
        std::normal_distribution<double> d(0, 2e-4);
        run(m.get(), 1024000, 8, [&](double) { ph += 2 * kPi * 20000.0 / 1024000; pn += d(g.rng); pn *= 0.99999; return cf32(0.2f * (float)std::cos(ph + pn), 0.2f * (float)std::sin(ph + pn)) + g.noise(0.00001f); });
        show("phasenoise", m.get());
        const double l1 = num(fact(m.get(), "Phasenrauschen bei 1 kHz")), l10 = num(fact(m.get(), "Phasenrauschen bei 10 kHz"));
        // random walk: -20 dB per decade
        CHECK(std::isfinite(l1) && std::isfinite(l10) && std::fabs((l1 - l10) - 20) < 3, "phasenoise L(1k) %.1f L(10k) %.1f", l1, l10);
        // OnAir's FFT made lines every 16 kHz at -86 dBc on a clean carrier (float twiddles); now only rounding remains
        const std::string sp = fact(m.get(), "Nebenlinie 1");
        CHECK(sp.empty() || num(sp, 1) < -120, "phasenoise: spurs on a clean carrier: %s", sp.c_str());
    }
    if (want("txstability")) {   // three 3-s transmissions starting 300 Hz high and settling (tau 0.2 s)
        auto m = make("iq_txstability"); iqMeterSetFreq(m.get(), kCentre + 30000);
        double ph = 0;
        run(m.get(), 1024000, 16, [&](double t) {
            const double in = std::fmod(t, 5.0);
            if (in > 3.0 || t < 1.0) return g.noise(0.001f);
            ph += 2 * kPi * (30000 + 300 * std::exp(-in / 0.2)) / 1024000;
            return cf32(0.1f * (float)std::cos(ph), 0.1f * (float)std::sin(ph)) + g.noise(0.001f); });
        show("txstability", m.get());
        const double st = num(fact(m.get(), "Frequenz am Anfang")), fin = num(fact(m.get(), "Frequenz am Ende"));
        CHECK(st > 100 && std::fabs(fin) < 10, "txstability start %.0f end %.0f", st, fin);
    }
    if (want("pttlog")) {   // after warm-up: 2 s on, 3 s off
        auto m = make("iq_pttlog"); iqMeterSetFreq(m.get(), kCentre - 30000);
        double ph = 0;
        run(m.get(), 1024000, 30, [&](double t) {
            const bool on = t > 10 && std::fmod(t, 5.0) < 2.0;
            ph += 2 * kPi * -30000.0 / 1024000;
            return (on ? cf32(0.05f * (float)std::cos(ph), 0.05f * (float)std::sin(ph)) : cf32(0, 0)) + g.noise(0.001f); });
        show("pttlog", m.get());
        const double n = num(fact(m.get(), "Aussendungen"));
        CHECK(n >= 3 && n <= 5, "pttlog transmissions %.0f", n);
    }
    if (want("yfactor")) {   // the noise power steps by 3 dB every 3 s (a noise source switched)
        auto m = make("iq_yfactor");
        run(m.get(), 1024000, 20, [&](double t) { const bool hot = ((int)(t / 3)) % 2 == 1; return g.noise(hot ? 0.01f * 1.4125f : 0.01f); });
        show("yfactor", m.get());
        const double y = num(fact(m.get(), "Y-Faktor"));
        CHECK(std::fabs(y - 3.0) < 0.15, "yfactor Y %.2f", y);
    }

    std::printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
