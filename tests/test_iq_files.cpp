// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: IQ recording and playback round trip. The IQ test signal is recorded as SigMF and as IQ WAV, played back with the IQ file
// module, and must come back with the same samples (WAV: within 16-bit rounding), rate and centre frequency.
#include "core/rack.h"
#include "modules/modules.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <memory>
#include <thread>
#include <vector>

using namespace sw;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)

static Signal iqSignal() { Signal s; s.type = PortType::IQ; s.audio.assign((size_t)kBlock * 2, 0.f); s.iq.reserve(kIqMax); return s; }

int main() {
    namespace fs = std::filesystem;
    const fs::path dir = fs::temp_directory_path() / "signalwerk_iq_test";
    fs::remove_all(dir);
    for (int format : {0, 1}) {
        std::unique_ptr<Module> src{makeIqTestSignal()}, rec{makeIqRecorder()};
        iqTestSetup(src.get(), 1, 145.5e6);   // 1.024 MS/s
        iqRecorderSetup(rec.get(), dir.string(), format);
        Signal a = iqSignal();
        std::vector<cf32> sent;
        src->process(nullptr, &a);
        { const Signal* in[1] = {&a}; rec->process(in, nullptr); }   // the recorder learns rate and centre
        CHECK(iqRecorderStart(rec.get()), "start");
        for (int b = 0; b < 150; b++) {
            src->process(nullptr, &a);
            const Signal* in[1] = {&a};
            rec->process(in, nullptr);
            sent.insert(sent.end(), a.iq.begin(), a.iq.end());
        }
        const std::string file = iqRecorderStop(rec.get());
        std::printf("format %d: %s (%.1f MB)\n", format, file.c_str(), (double)fs::file_size(fs::path(std::u8string(file.begin(), file.end()))) / 1e6);
        CHECK(file.find("145500000Hz") != std::string::npos && file.find("1024ksps") != std::string::npos, "name %s", file.c_str());

        // play it back
        std::unique_ptr<Module> play{makeIqFilePlayer()};
        CHECK(iqFileLoad(play.get(), file), "load %s", file.c_str());
        Signal o = iqSignal();
        std::vector<cf32> got;
        double rate = 0, centre = 0;
        for (int b = 0; b < 2000 && got.size() < sent.size(); b++) {
            play->process(nullptr, &o);
            if (o.iq.empty()) { std::this_thread::sleep_for(std::chrono::milliseconds(2)); continue; }
            rate = o.iqRate; centre = o.centreHz;
            got.insert(got.end(), o.iq.begin(), o.iq.end());
        }
        CHECK(rate == 1024000, "rate %.0f", rate);
        CHECK(std::fabs(centre - 145.5e6) < 1, "centre %.0f", centre);
        CHECK(got.size() >= sent.size(), "%zu of %zu samples back", got.size(), sent.size());
        double maxErr = 0;
        for (size_t i = 0; i < std::min(got.size(), sent.size()); i++) maxErr = std::max(maxErr, (double)std::abs(got[i] - sent[i]));
        std::printf("  %zu samples back, largest difference %.2e\n", got.size(), maxErr);
        CHECK(maxErr < (format == 0 ? 1e-7 : 5e-5), "difference %.2e", maxErr);
    }
    fs::remove_all(dir);
    std::printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
