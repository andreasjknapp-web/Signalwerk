// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: stage 4, second package. The spectrum analyser on a synthetic band must find its carriers; the signal workbench must open
// a recording, measure the symbol rate of a 2-FSK signal and recover its bits, and take a snapshot from its IQ input.
#include "core/rack.h"
#include "modules/modules.h"
#include "dect2/wb/wb_gen.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <thread>

using namespace sw;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)

int main() {
    namespace fs = std::filesystem;
    // ---- spectrum analyser over 86 - 108 MHz with the synthetic band (carriers at 88.6, 91.2, 95.8, 99.1, 104.3, 106.0 MHz)
    {
        std::unique_ptr<Module> a{makeAnalyser()};
        analyserUseFake(a.get(), 86e6, 108e6);
        std::string err;
        CHECK(a->start(&err), "start: %s", err.c_str());
        for (int i = 0; i < 400 && analyserSweeps(a.get()) < 3; i++) std::this_thread::sleep_for(std::chrono::milliseconds(50));
        a->stop();
        const auto sig = analyserSignals(a.get());
        std::printf("analyser: %d sweeps, %zu signals:", analyserSweeps(a.get()), sig.size());
        for (auto& [f, s] : sig) std::printf(" %.3f MHz (%.0f dB)", f / 1e6, s);
        std::printf("\n");
        for (double want : {88.6e6, 91.2e6, 95.8e6, 99.1e6, 104.3e6}) {
            bool found = false;
            for (auto& [f, s] : sig) if (std::fabs(f - want) < 20e3) found = true;
            CHECK(found, "carrier at %.1f MHz not found", want / 1e6);
        }
        CHECK(analyserSweeps(a.get()) >= 3, "%d sweeps", analyserSweeps(a.get()));
    }
    // ---- workbench: a 2-FSK recording, 1200 Bd
    const fs::path dir = fs::temp_directory_path() / "signalwerk_wb_test";
    fs::create_directories(dir);
    {
        dect2::wb::GenSpec g;
        g.kind = dect2::wb::KFsk2; g.rate = 48000; g.baud = 1200; g.nbits = 3000; g.snrDb = 25; g.leadSec = 0.1; g.tailSec = 0.1;
        const auto r = dect2::wb::generate(g);
        const fs::path file = dir / "fsk_48ksps.cf32";
        { FILE* f = std::fopen(file.string().c_str(), "wb"); std::fwrite(r.x.data(), sizeof(cf32), r.x.size(), f); std::fclose(f); }
        std::unique_ptr<Module> w{makeWorkbench()};
        CHECK(workbenchOpen(w.get(), file.string()), "open");
        workbenchSelect(w.get(), r.signalStart, r.signalEnd, 0, 0);
        double obw = 0, baud = 0;
        const std::string m = workbenchMeasureText(w.get(), &obw, &baud);
        std::printf("workbench measure: %s, 99 %% bandwidth %.0f Hz, symbol rate %.1f Bd\n", m.c_str(), obw, baud);
        CHECK(std::fabs(baud - 1200) < 20, "symbol rate %.1f", baud);
        std::vector<uint8_t> bits;
        const size_t n = workbenchDemodBits(w.get(), dect2::wb::KFsk2, 1200, &bits);
        // compare with what was sent, at the best shift, either polarity
        size_t best = (size_t)-1;
        for (int s = -64; s <= 64; s++) for (int inv = 0; inv < 2; inv++) {
            size_t e = 0, c = 0;
            for (size_t i = 40; i + 40 < r.bits.size(); i++) { const long j = (long)i + s; if (j < 0 || j >= (long)bits.size()) continue; c++; e += ((r.bits[i] ^ bits[(size_t)j] ^ inv) & 1); }
            if (c > r.bits.size() / 2) best = std::min(best, e);
        }
        std::printf("workbench demod: %zu bits, %zu errors of %zu\n", n, best, r.bits.size());
        CHECK(n > 2500 && best < 10, "%zu bits, %zu errors", n, best);
    }
    // ---- snapshot from the IQ input
    {
        std::unique_ptr<Module> src{makeIqTestSignal()}, w{makeWorkbench()};
        iqTestSetup(src.get(), 0, 7.1e6);   // 240 kS/s
        Signal a, o;
        a.type = PortType::IQ; a.audio.assign((size_t)kBlock * 2, 0.f); a.iq.reserve(kIqMax);
        o.audio.assign((size_t)kBlock * 2, 0.f);
        for (int b = 0; b < 300; b++) { src->process(nullptr, &a); const Signal* in[1] = {&a}; w->process(in, &o); }
        CHECK(workbenchSnapshot(w.get()), "snapshot");
        CHECK(w->status().find("Schnappschuss") != std::string::npos && w->status().find("3.0 s") != std::string::npos, "status %s", w->status().c_str());
        double obw = 0;
        workbenchSelect(w.get(), 0, 0, 40000, 60000);   // the AM station at +50 kHz
        const std::string m = workbenchMeasureText(w.get(), &obw, nullptr);
        std::printf("snapshot: %s; AM station 99 %% bandwidth %.0f Hz\n", w->status().c_str(), obw);
        CHECK(m == "ok" && obw > 1500 && obw < 3500, "AM bandwidth %.0f (%s)", obw, m.c_str());
    }
    fs::remove_all(dir);
    std::printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
