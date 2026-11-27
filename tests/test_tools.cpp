// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: tests of the stage-2 tools with generated signals of known properties:
//   CW keyed at 20 WpM (PARIS), RTTY 45.45 Bd / 170 Hz and 50 Bd / 450 Hz, Bell 202 AFSK bursts with -3 dB twist, the level meter,
//   and a recording played back by the file player.
#include "core/rack.h"
#include "modules/modules.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <random>
#include <string>
#include <thread>

using namespace sw;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)
static constexpr double kPi = 3.14159265358979323846;

// feeds mono samples (both channels) through a module, block by block
static void feed(Module* m, const std::vector<float>& x) {
    Signal in, out;
    in.audio.assign((size_t)kBlock * 2, 0.f); out.audio = in.audio; in.silent = false;
    const Signal* ins[1] = {&in};
    for (size_t b = 0; b + kBlock <= x.size(); b += kBlock) {
        for (int i = 0; i < kBlock; i++) in.audio[(size_t)(2 * i)] = in.audio[(size_t)(2 * i + 1)] = x[b + (size_t)i];
        m->process(ins, &out);
    }
}
static float after(const std::string& s, const char* key) {
    const size_t p = s.find(key);
    return p == std::string::npos ? NAN : std::strtof(s.c_str() + p + std::strlen(key), nullptr);
}

// Morse for PARIS: . -- .-  .-.  ..  ...
static std::vector<float> cwParis(double wpm, int words, double toneHz, std::mt19937& rng) {
    const double dit = 1.2 / wpm;
    const char* code[] = {".--.", ".-", ".-.", "..", "..."};
    std::vector<std::pair<bool, double>> el;   // key down?, seconds
    el.push_back({false, 0.5});
    for (int w = 0; w < words; w++) {
        for (int c = 0; c < 5; c++) {
            for (const char* p = code[c]; *p; p++) { el.push_back({true, *p == '.' ? dit : 3 * dit}); if (p[1]) el.push_back({false, dit}); }
            el.push_back({false, c < 4 ? 3 * dit : 7 * dit});
        }
    }
    std::normal_distribution<float> nd(0.f, 0.01f);
    std::vector<float> x;
    double ph = 0;
    const double edge = 0.005;
    for (auto [on, len] : el) {
        const int n = (int)std::lround(len * kRate);
        for (int i = 0; i < n; i++) {
            const double t = (double)i / kRate;
            double env = 0;
            if (on) env = t < edge ? 0.5 - 0.5 * std::cos(kPi * t / edge) : (len - t < edge ? 0.5 - 0.5 * std::cos(kPi * (len - t) / edge) : 1.0);
            ph += 2 * kPi * toneHz / kRate;
            x.push_back((float)(0.3 * env * std::sin(ph)) + nd(rng));
        }
    }
    return x;
}

static std::vector<float> fsk(double baud, double shift, double centre, double seconds, std::mt19937& rng) {
    std::vector<float> x;
    std::normal_distribution<float> nd(0.f, 0.02f);
    std::uniform_int_distribution<int> bit(0, 1);
    double ph = 0, t = 0, nextSym = 0; int b = 0;
    for (int i = 0; i < (int)(seconds * kRate); i++, t += 1.0 / kRate) {
        if (t >= nextSym) { b = bit(rng); nextSym += 1.0 / baud; }
        ph += 2 * kPi * (centre + (b ? 0.5 : -0.5) * shift) / kRate;
        x.push_back((float)(0.3 * std::sin(ph)) + nd(rng));
    }
    return x;
}

static std::vector<float> afsk(double twistDb, int bursts, std::mt19937& rng) {
    std::vector<float> x;
    std::normal_distribution<float> nd(0.f, 0.003f);
    std::uniform_int_distribution<int> bit(0, 1);
    const double gs = std::pow(10.0, twistDb / 20.0);
    double ph = 0;
    for (int k = 0; k < bursts; k++) {
        for (int i = 0; i < kRate; i++) x.push_back(nd(rng));                 // 1 s quiet
        const int n = (int)(0.6 * kRate); double t = 0, next = 0; bool mark = true;
        for (int i = 0; i < n; i++, t += 1.0 / kRate) {
            if (t >= next) { if (bit(rng)) mark = !mark; next += 1.0 / 1200.0; }   // NRZI-like: random tone changes per bit
            ph += 2 * kPi * (mark ? 1200.0 : 2200.0) / kRate;
            x.push_back((float)(0.25 * (mark ? 1.0 : gs) * std::sin(ph)) + nd(rng));
        }
    }
    for (int i = 0; i < kRate; i++) x.push_back(nd(rng));
    return x;
}

int main() {
    std::mt19937 rng(11);
    // 1. CW keying quality at 20 WpM, ideal timing
    {
        Module* m = makeCwKeying();
        for (auto& f : m->fields()) if (f.key == "mitte_hz") f.set("800");
        feed(m, cwParis(20, 14, 750, rng));
        const std::string h = meterHeadline(m);
        std::printf("CW: %s\n", h.c_str());
        const float wpm = after(h, ""), dah = after(h, "Strich "), cg = after(h, "Zeichenpause "), wg = after(h, "Wortpause ");
        CHECK(std::fabs(wpm - 20.f) < 1.0f, "speed %.1f WpM (20 expected)", wpm);
        CHECK(std::fabs(dah - 3.f) < 0.25f, "dah/dit %.2f (3 expected)", dah);
        CHECK(std::fabs(cg - 3.f) < 0.4f, "character gap %.2f (3 expected; OnAir never computed it)", cg);
        CHECK(std::fabs(wg - 7.f) < 0.8f, "word gap %.2f (7 expected; OnAir never computed it)", wg);
        delete m;
    }
    // 2. FSK around 1500 Hz in the audio: amateur RTTY 45.45 Bd / 170 Hz, DWD weather RTTY 50 Bd / 450 Hz, 100 Bd / 850 Hz, 300 Bd / 200 Hz
    for (auto [baud, shift] : {std::pair<double, double>{45.45, 170}, {50, 450}, {100, 850}, {300, 200}}) {
        Module* m = makeFskAnalysis();
        feed(m, fsk(baud, shift, 1500, 26, rng));
        const std::string h = meterHeadline(m);
        std::printf("FSK %.2f Bd / %.0f Hz: %s\n", baud, shift, h.c_str());
        const float b = after(h, "2-FSK "), s = after(h, "Shift ");
        CHECK(std::fabs(b - baud) < 1.0, "symbol rate %.2f (%.2f expected)", b, baud);
        CHECK(std::fabs(s - shift) < 0.08 * shift, "shift %.0f Hz (%.0f expected)", s, shift);
        delete m;
    }
    // 3. AFSK (Bell 202) bursts with the space tone 3 dB under the mark tone
    {
        Module* m = makeAfskAnalysis();
        feed(m, afsk(-3.0, 4, rng));
        const std::string h = meterHeadline(m);
        std::printf("AFSK: %s\n", h.c_str());
        const float mk = after(h, "Mark "), sp = after(h, "Space "), tw = after(h, "Twist ");
        CHECK(std::fabs(mk - 1200.f) < 25.f, "mark %.0f Hz", mk);
        CHECK(std::fabs(sp - 2200.f) < 30.f, "space %.0f Hz", sp);
        CHECK(std::fabs(tw + 3.f) < 1.2f, "twist %.1f dB (-3 expected)", tw);
        delete m;
    }
    // 4. level meter: a sine of amplitude 0.5 reads -6.0 dBFS peak
    {
        Module* m = makeLevelMeter();
        std::vector<float> x((size_t)kRate);
        for (size_t i = 0; i < x.size(); i++) x[i] = 0.5f * (float)std::sin(2 * kPi * 1000.0 * (double)i / kRate);
        feed(m, x);
        const std::string s = m->status();
        const float l = after(s, "L ");
        std::printf("level meter: %s\n", s.c_str());
        CHECK(std::fabs(l + 6.02f) < 0.3f, "peak %.2f dBFS (-6.02 expected)", l);
        delete m;
    }
    // 5. a recording (16 bit) played back by the file player matches the sound that was recorded
    {
        const std::string dir = (std::filesystem::temp_directory_path() / "signalwerk_test_rec").string();
        std::filesystem::remove_all(dir);
        Module* rec = makeRecorder();
        std::string file;
        CHECK(recorderStart(rec, dir, 0, false, &file), "recording did not start");
        std::vector<float> x((size_t)kRate);
        for (size_t i = 0; i < x.size(); i++) x[i] = 0.4f * (float)std::sin(2 * kPi * 440.0 * (double)i / kRate);
        feed(rec, x);
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        recorderStop(rec);
        delete rec;
        const auto size = std::filesystem::exists(file) ? std::filesystem::file_size(file) : 0;
        std::printf("recording: %s, %llu bytes\n", file.c_str(), (unsigned long long)size);
        CHECK(size == 44 + (size_t)kRate * 4, "file size %llu (%d expected)", (unsigned long long)size, 44 + kRate * 4);
        Module* pl = makeFilePlayer();
        CHECK(filePlayerLoad(pl, file, false), "file player could not open the recording");
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        Signal out; out.audio.assign((size_t)kBlock * 2, 0.f);
        double err = 0; size_t n = 0;
        for (int b = 0; b < kRate / kBlock; b++) {
            pl->process(nullptr, &out);
            for (int i = 0; i < kBlock; i++, n++) err = std::max(err, (double)std::fabs(out.audio[(size_t)(2 * i)] - x[n]));
            if (b % 10 == 9) std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
        std::printf("playback: largest difference %.6f (16-bit step 0.00003)\n", err);
        CHECK(err < 1e-4, "played back sound differs (%.6f)", err);
        delete pl;
        std::filesystem::remove_all(dir);
    }
    if (fails) { std::printf("tools: %d FAILED\n", fails); return 1; }
    std::printf("tools: all passed\n");
    return 0;
}
