// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk, stage 6a: each decoder module gets the sound a short-wave receiver would give (48 kHz, as from the line input) made by
// OnAir's own test generators, and must read it: RTTY, Olivia, PSK31 (two signals at once), CW (two senders at once), NAVTEX, weather fax.
#include "core/rack.h"
#include "modules/modules.h"
#include "dect2/cw/cw_gen.h"
#include "dect2/dsp/iq_dsp.h"
#include "dect2/hfdig/hfdig_gen.h"
#include "dect2/hfdig/hfdig_kbd.h"
#include "dect2/hfdig/hfdig_rtty.h"
#include "dect2/marine/marine_fax.h"
#include "dect2/marine/marine_navtex.h"
#include "dect2/psk/psk_gen.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <memory>
#include <random>
#include <string>

using namespace sw;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)
static constexpr double kPi = 3.14159265358979323846;
static const char* gOnly = nullptr;
static bool want(const char* n) { return !gOnly || std::string(gOnly) == n; }

// feeds seconds of mono 48 kHz audio from gen through the module
static void run(Module* m, double seconds, const std::function<void(float*, int)>& gen) {
    Signal in, out;
    in.audio.assign((size_t)kBlock * 2, 0.f); out.audio.assign((size_t)kBlock * 2, 0.f);
    in.silent = false;
    float buf[kBlock];
    for (int b = 0; b < (int)(seconds * 100); b++) {
        gen(buf, kBlock);
        for (int i = 0; i < kBlock; i++) in.audio[(size_t)(2 * i)] = in.audio[(size_t)(2 * i + 1)] = buf[i];
        const Signal* ins[1] = {&in};
        m->process(ins, &out);
    }
}
// 8 kHz test audio up to 48 kHz (zeros between, low-pass)
struct Up6 {
    std::unique_ptr<dect2::HfdigTestAudio> src;
    dect2::iq::RealFir lp;
    float s8[80];
    std::mt19937 rng{5};
    std::normal_distribution<float> n{0.f, 1.f};
    float noise;
    explicit Up6(std::unique_ptr<dect2::HfdigTestAudio> a, float noiseSigma = 0.02f) : src(std::move(a)), noise(noiseSigma) { lp.design(121, 3800.0 / 48000.0, 1); }
    void operator()(float* out, int len) {   // len = 480 = 80 * 6
        src->generate(s8, 80);
        for (int i = 0; i < 80; i++) for (int k = 0; k < 6; k++) { float y; lp.push(k == 0 ? 6.f * s8[i] : 0.f, y); out[i * 6 + k] = y + noise * n(rng); }
        (void)len;
    }
};
static bool has(const std::string& s, const char* what) { return s.find(what) != std::string::npos; }
static std::string tail(const std::string& s, size_t n = 160) { std::string t = s.size() > n ? s.substr(s.size() - n) : s; for (char& c : t) if (c == '\n' || c == '\r') c = ' '; return t; }

int main(int argc, char** argv) {
    if (argc > 1) gOnly = argv[1];

    if (want("rtty")) {   // 45.45 Bd, 170 Hz, tones 1500 / 1670 Hz, automatic search
        std::unique_ptr<Module> m{makeRtty()};
        std::string text;
        for (int i = 0; i < 6; i++) text += dect2::kRttyTestText;
        Up6 g(dect2::makeRttyTxAudio(text, 0, 0, false, 1500), 0.03f);
        run(m.get(), 40, [&](float* o, int n) { g(o, n); });
        const std::string t = decoderText(m.get());
        std::printf("RTTY: %s\n  ...%s\n", m->status().c_str(), tail(t).c_str());
        CHECK(has(t, "QUICK BROWN FOX"), "RTTY text missing");
    }
    if (want("rtty_dwd")) {   // DWD Pinneberg: 50 Bd, 450 Hz, tones 1275 / 1725 Hz – automatic search, nothing set by hand
        std::unique_ptr<Module> m{makeRtty()};
        std::string text;
        for (int i = 0; i < 6; i++) text += dect2::kRttyTestText;
        Up6 g(dect2::makeRttyTxAudio(text, 1, 3, false, 1275), 0.03f);
        run(m.get(), 40, [&](float* o, int n) { g(o, n); });
        const std::string t = decoderText(m.get());
        std::printf("RTTY DWD: %s\n  ...%s\n", m->status().c_str(), tail(t).c_str());
        CHECK(has(t, "QUICK BROWN FOX"), "RTTY 50 Bd / 450 Hz text missing");
    }
    if (want("rtty_rev")) {   // 45.45 Bd / 170 Hz with the tones the other way round (LSB instead of USB)
        std::unique_ptr<Module> m{makeRtty()};
        std::string text;
        for (int i = 0; i < 6; i++) text += dect2::kRttyTestText;
        Up6 g(dect2::makeRttyTxAudio(text, 0, 0, true, 1500), 0.03f);
        run(m.get(), 40, [&](float* o, int n) { g(o, n); });
        const std::string t = decoderText(m.get());
        std::printf("RTTY umgekehrt: %s\n  ...%s\n", m->status().c_str(), tail(t).c_str());
        CHECK(has(t, "QUICK BROWN FOX"), "RTTY reversed text missing");
    }
    if (want("olivia")) {   // Olivia 8 / 250 at 1500 Hz
        std::unique_ptr<Module> m{makeKbd()};
        kbdTestSet(m.get(), dect2::KbdOlivia, 2, 1, 1500);
        dect2::KbdTxConfig c;
        c.cfg.family = dect2::KbdOlivia; c.cfg.tones = 8; c.cfg.bandwidth = 250; c.cfg.centreHz = 1500;
        c.text = "CQ CQ DE DL0SW DL0SW THE QUICK BROWN FOX JUMPS OVER THE LAZY DOG ";
        Up6 g(dect2::makeKbdTx(c), 0.03f);
        run(m.get(), 40, [&](float* o, int n) { g(o, n); });
        const std::string t = decoderText(m.get());
        std::printf("Olivia: %s\n  ...%s\n", m->status().c_str(), tail(t).c_str());
        CHECK(has(t, "QUICK BROWN"), "Olivia text missing");
    }
    if (want("psk")) {   // two BPSK31 signals at 900 and 1500 Hz, read at once
        std::unique_ptr<Module> m{makePsk()};
        dect2::PskGenConfig c;
        c.rate = 48000; c.noiseSigma = 0.01;
        dect2::PskGenSignal a, b;
        a.offsetHz = 900; a.text = "CQ CQ DE DL1AAA DL1AAA PSE K\n"; a.snrDb = 20;
        b.offsetHz = 1500; b.text = "CQ CQ DE OE2BBB OE2BBB PSE K\n"; b.snrDb = 18;
        c.signals = {a, b};
        dect2::PskGenerator gen(c);
        std::vector<cf32> iq(kBlock);
        run(m.get(), 30, [&](float* o, int n) { gen.generate(iq.data(), (size_t)n); for (int i = 0; i < n; i++) o[i] = iq[(size_t)i].real(); });
        const std::string t = decoderText(m.get());
        std::printf("PSK: %s\n%s", m->status().c_str(), t.c_str());
        CHECK(has(t, "DL1AAA") && has(t, "OE2BBB"), "PSK: not both signals read");
    }
    if (want("cw")) {   // two senders: 20 WpM at 700 Hz, 28 WpM at 1100 Hz
        std::unique_ptr<Module> m{makeCwDecoder()};
        dect2::CwGenConfig c;
        c.rate = 48000; c.noiseSigma = 0.01;
        dect2::CwGenSignal a, b;
        a.offsetHz = 700; a.wpm = 20; a.text = "CQ CQ DE DL2CCC DL2CCC K"; a.snrDb = 20;
        b.offsetHz = 1100; b.wpm = 28; b.text = "CQ TEST DE OK1DDD OK1DDD TEST"; b.snrDb = 18;
        c.signals = {a, b};
        dect2::CwGenerator gen(c);
        std::vector<cf32> iq(kBlock);
        run(m.get(), 40, [&](float* o, int n) { gen.generate(iq.data(), (size_t)n); for (int i = 0; i < n; i++) o[i] = iq[(size_t)i].real(); });
        const std::string t = decoderText(m.get());
        std::printf("CW: %s\n%s", m->status().c_str(), t.c_str());
        CHECK(has(t, "DL2CCC") && has(t, "OK1DDD"), "CW: not both senders read");
    }
    if (want("cw")) {   // narrow CW filter (500 Hz around 700 Hz): the silent rest of the band must not make the filtered noise look like signals
        std::unique_ptr<Module> m{makeCwDecoder()};
        dect2::CwGenConfig c;
        c.rate = 48000; c.noiseSigma = 0.02;
        dect2::CwGenSignal a;
        a.offsetHz = 700; a.wpm = 22; a.text = "CQ CQ DE DL3EEE DL3EEE K"; a.snrDb = 20;
        c.signals = {a};
        dect2::CwGenerator gen(c);
        std::vector<cf32> iq(kBlock);
        dect2::iq::RealFir lpI, lpQ;
        lpI.design(511, 250.0 / 48000.0, 1); lpQ.design(511, 250.0 / 48000.0, 1);
        double ph = 0;
        run(m.get(), 30, [&](float* o, int n) {
            gen.generate(iq.data(), (size_t)n);
            for (int i = 0; i < n; i++) {   // the band 450 .. 950 Hz: 700 Hz down to 0, low-pass 250 Hz, back up
                ph += 2 * kPi * 700 / 48000;
                const cf32 lo((float)std::cos(ph), (float)-std::sin(ph));
                const cf32 z = iq[(size_t)i] * lo;
                float re = 0, im = 0;
                lpI.push(z.real(), re); lpQ.push(z.imag(), im);
                o[i] = (cf32(re, im) * std::conj(lo)).real();
            }
        });
        const std::string t = decoderText(m.get());
        std::printf("CW, 500 Hz filter: %s\n%s", m->status().c_str(), t.c_str());
        CHECK(has(t, "DL3EEE"), "CW narrow: sender not read");
        int n = 0;
        for (char ch : t) if (ch == '|') n++;
        CHECK(n <= 2, "CW narrow: %d signals (noise taken for signals)", n);
    }
    if (want("navtex")) {   // SITOR-B, 100 Bd, tones 1615 / 1785 Hz (USB, 1.7 kHz under 518 kHz), twice
        std::unique_ptr<Module> m{makeNavtex()};
        std::vector<int> tok(60, -1);
        for (uint8_t c : dect2::marine::navtexEncode("ZCZC EA07\r\n281800 UTC NOV 26\r\nSTURMWARNUNG DEUTSCHE BUCHT 9 BFT\r\nTEST SIGNALWERK\r\nNNNN\r\n")) tok.push_back(c);
        for (int i = 0; i < 12; i++) tok.push_back(-1);
        const auto bits = dect2::marine::codesToBits(dect2::marine::sitorBSlots(tok));
        std::mt19937 rng(3);
        std::normal_distribution<float> nz(0.f, 0.05f);
        double ph = 0, t = 0;
        size_t bi = 0;
        int pass = 0;
        run(m.get(), 2 * (double)bits.size() / 100.0 + 2, [&](float* o, int n) {
            for (int i = 0; i < n; i++) {
                const int bit = pass < 2 ? bits[bi] : 0;
                ph += 2 * kPi * (1700 + (bit ? 85 : -85)) / 48000;
                o[i] = 0.3f * (float)std::sin(ph) + nz(rng);
                t += 1.0 / 48000;
                if (t >= 0.01) { t -= 0.01; if (++bi >= bits.size()) { bi = 0; pass++; } }
            }
        });
        const std::string s = decoderText(m.get());
        std::printf("NAVTEX: %s\n%s", m->status().c_str(), s.c_str());
        CHECK(has(s, "EA07") && has(s, "STURMWARNUNG DEUTSCHE BUCHT"), "NAVTEX message missing");
    }
    if (want("fax")) {   // IOC 576, 120 lines a minute, 240 picture lines; the finished picture lands as a PNG in the (temporary) documents folder
        namespace fs = std::filesystem;
        const fs::path home = fs::temp_directory_path() / "signalwerk_test_home";
        fs::remove_all(home);
        fs::create_directories(home / "Documents");
#ifdef _WIN32
        _putenv_s("USERPROFILE", home.string().c_str());
        const fs::path faxDir = home / "Documents" / "Signalwerk" / "Wetterfax";
#else
        setenv("HOME", home.string().c_str(), 1);
        const fs::path faxDir = home / "Signalwerk" / "Wetterfax";
#endif
        std::unique_ptr<Module> m{makeFax()};
        dect2::FaxAudioSource src(48000.0, 576, 120, 240, 9);
        src.setTiming(5, 10, 5, 2);
        std::mt19937 rng(4);
        std::normal_distribution<float> nz(0.f, 0.02f);
        int state = 0, lines = 0, width = 0, maxState = 0;
        for (int sec = 0; sec < 150; sec++) {
            run(m.get(), 1, [&](float* o, int n) { src.generate(o, (size_t)n); for (int i = 0; i < n; i++) o[i] += nz(rng); });
            faxTestImage(m.get(), &state, &lines, &width);
            maxState = std::max(maxState, state);
        }
        std::printf("Fax: %s, %d lines, width %d\n", m->status().c_str(), lines, width);
        CHECK(maxState >= 2 && lines >= 220 && width == 1809, "fax: state %d, %d lines, width %d", maxState, lines, width);
        int pngs = 0;
        std::error_code ec;
        for (auto& e : fs::directory_iterator(faxDir, ec)) if (e.path().extension() == ".png" && e.file_size() > 1000) { pngs++; std::printf("  saved %s (%ju bytes)\n", e.path().filename().string().c_str(), (uintmax_t)e.file_size()); }
        CHECK(pngs >= 1, "fax: no PNG saved");
    }
    std::printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
