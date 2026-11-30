// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk stage 8: the frequency scanner on the IQ test signal (AM +50 kHz, USB -20 kHz, CW +10 kHz keyed, NFM -60 kHz around the
// centre): it stops on the stations, never on the empty channels, the receiver behind takes the hit over, "Weiter" moves on, and a
// station that stays on air keeps it.
#include "modules/modules.h"
#include "core/module.h"
#include "core/rigctl.h"
#include <cmath>
#include <cstdio>
#include <set>
#include <string>

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)
using namespace sw;

int main() {
    const double C = 7100000;
    Module* src = makeIqTestSignal();
    iqTestSetup(src, 1, C);   // 1.024 MS/s
    Module* sc = makeScanner();
    Module* rx = makeReceiver();
    // channel list: two stations, two empty channels
    char list[512];
    std::snprintf(list, sizeof list, "%.3f Leer A\n%.3f NFM-Station\n%.3f Leer B\n%.3f AM-Station\n# Kommentar\n", (C - 150000) / 1e3, (C - 60000) / 1e3, (C + 120000) / 1e3, (C + 50000) / 1e3);
    scannerTestSet(sc, 1, 0, 0, 0, list, 1 /* 6 kHz */, 10.f, 0.5f);
    src->prepare(); sc->prepare(); rx->prepare();
    Signal s0, s1, s2;
    s0.type = s1.type = PortType::IQ; s2.type = PortType::Audio;
    s0.iq.reserve(kIqMax); s1.iq.reserve(kIqMax); s2.audio.resize(kBlock * 2);
    double t = 0;
    auto run = [&](double seconds, bool skipEachHold) {
        for (double e = 0; e < seconds; e += 0.01) {
            src->process(nullptr, &s0);
            const Signal* in1[] = {&s0};
            sc->process(in1, &s1);
            const Signal* in2[] = {&s1};
            rx->process(in2, &s2);
            t += 0.01;
            if (std::fmod(t, 0.02) < 0.011) scannerTestTick(sc, t);   // the UI: 50 frames a second
            if (skipEachHold && scannerTestStatus(sc).rfind("hält", 0) == 0) scannerTestSkip(sc);
        }
    };
    run(1.0, false);
    auto hits = scannerTestHits(sc);
    CHECK(!hits.empty(), "no hit after 1 s (%s)", scannerTestStatus(sc).c_str());
    if (!hits.empty()) {
        CHECK(hits.front().second == "NFM-Station" || hits.front().second == "AM-Station", "first hit %s", hits.front().second.c_str());
        CHECK(scannerTestStatus(sc).rfind("hält", 0) == 0, "status %s", scannerTestStatus(sc).c_str());
        // the receiver behind follows
        RigTarget* r = dynamic_cast<RigTarget*>(rx);
        CHECK(r && std::fabs(r->rigFreq() - hits.front().first) < 1, "receiver at %.0f, hit %.0f", r ? r->rigFreq() : 0, hits.front().first);
    }
    // both stations stay on air: the scanner holds; with "Weiter" every time it goes round both, never an empty channel
    run(3.0, true);
    hits = scannerTestHits(sc);
    std::set<std::string> names;
    for (auto& h : hits) names.insert(h.second);
    CHECK(names.count("NFM-Station") && names.count("AM-Station"), "both stations (%zu hits)", hits.size());
    CHECK(!names.count("Leer A") && !names.count("Leer B"), "an empty channel was a hit");
    // range mode around the AM station (50 kHz above centre), 10 kHz steps: only that channel
    scannerTestSet(sc, 0, (C + 20000) / 1e3, (C + 80000) / 1e3, 10, "", 1, 10.f, 0.5f);
    run(1.0, false);
    hits = scannerTestHits(sc);
    CHECK(!hits.empty() && std::fabs(hits.front().first - (C + 50000)) < 1, "range hit %.0f", hits.empty() ? 0 : hits.front().first);
    delete rx; delete sc; delete src;
    std::printf(fails ? "test_scanner: %d FAIL\n" : "test_scanner: ok\n", fails);
    return fails ? 1 : 0;
}
