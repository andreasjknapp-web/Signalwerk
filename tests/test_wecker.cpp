// SPDX-License-Identifier: GPL-3.0-or-later
// Paket 10a: the station alarm – time windows, the alarm when a station appears (once per appearance), switching on at a set time
// with the receiver's mode carried along the mark, and switching back.
#include "core/rack.h"
#include "modules/modules.h"
#include <cmath>
#include <cstdio>
#include <random>
#include <string>
#include <vector>

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)
using namespace sw;

int main() {
    // time windows (UTC minutes)
    CHECK(weckerTestInWindow("", 123), "empty = always");
    CHECK(weckerTestInWindow("05:10-05:25", 5 * 60 + 10) && !weckerTestInWindow("05:10-05:25", 5 * 60 + 25), "window edges");
    CHECK(weckerTestInWindow("23:30-00:30", 10) && weckerTestInWindow("23:30-00:30", 23 * 60 + 45) && !weckerTestInWindow("23:30-00:30", 60), "over midnight");
    CHECK(weckerTestInWindow("01:00-02:00, 18:30-19:15", 19 * 60), "second window");

    Module* w = makeWecker();
    // a 240 kHz band at 7,000 MHz; a station at 7,011 MHz (inside the USB passband of a receiver at 7010 kHz) that comes and goes
    const double rate = 240000, centre = 7.0e6;
    std::mt19937 g(3);
    std::normal_distribution<float> nd(0.f, 1.f);
    Signal in, out;
    in.type = out.type = PortType::IQ;
    in.iqRate = rate; in.centreHz = centre;
    const int per = (int)(rate * kBlock / kRate);
    in.iq.resize((size_t)per);
    out.iq.reserve(8192);
    long n = 0;
    auto feed = [&](double seconds, bool on) {
        const int blocks = (int)(seconds * kRate / kBlock);
        for (int b = 0; b < blocks; b++) {
            for (int i = 0; i < per; i++, n++) {
                const double ph = 2 * 3.14159265358979 * 11000.0 * n / rate;
                cf32 v(0.01f * nd(g), 0.01f * nd(g));
                if (on) v += cf32(0.2f * (float)std::cos(ph), 0.2f * (float)std::sin(ph));
                in.iq[(size_t)i] = v;
            }
            in.silent = false;
            const Signal* ins[] = {&in};
            w->process(ins, &out);
        }
    };
    weckerTestSet(w, "Testsender~7010~1~0~~1|Anderer~7050~1~0~~1|Weit weg~9000~1~0~~1|", 12.f);
    double t = 0;
    auto run = [&](double seconds, bool on, int utcMin) {
        for (double s = 0; s < seconds; s += 0.1) { feed(0.1, on); t += 0.1; weckerTestTick(w, t, utcMin); }
    };
    run(3, false, 600);
    CHECK(weckerTestAlerts(w).empty(), "no alarm while quiet (%d)", (int)weckerTestAlerts(w).size());
    run(4, true, 600);
    auto a = weckerTestAlerts(w);
    CHECK(a.size() == 1 && a[0].find("Testsender") == 0, "one alarm for the station (%d)", (int)a.size());
    run(20, false, 600);
    run(4, true, 600);
    CHECK(weckerTestAlerts(w).size() == 1, "no second alarm after a short pause (%d)", (int)weckerTestAlerts(w).size());
    run(65, false, 600);
    run(4, true, 600);
    CHECK(weckerTestAlerts(w).size() == 2, "a new alarm after a minute of quiet (%d)", (int)weckerTestAlerts(w).size());
    // outside the time window: no alarm
    weckerTestSet(w, "Testsender~7010~1~0~10:00-10:30~1|", 12.f);
    const size_t had = weckerTestAlerts(w).size();
    run(70, false, 700);
    run(4, true, 700);
    CHECK(weckerTestAlerts(w).size() == had, "no alarm outside the window");

    // switching on at a set time: the mark carries frequency and mode (CW = 3) to the receiver behind
    weckerTestSet(w, "Fax~7060~3~1~10:00-10:15~1|", 12.f);
    run(1, false, 599);
    const uint32_t before = out.markSeq;
    run(1, false, 600);
    CHECK(out.markSeq != before && std::fabs(out.markHz - 7.06e6) < 1 && out.markMode == 3, "switched on: seq %u hz %.0f mode %d", out.markSeq, out.markHz, out.markMode);
    // a receiver behind takes the mode over
    {
        Rack r;
        Module* rx = r.add("receiver", 0, 0);
        Signal o2;
        o2.audio.assign((size_t)kBlock * 2, 0.f);
        const Signal* ins[] = {&out};
        rx->process(ins, &o2);
        rx->drawWindows();
        bool cw = false;
        for (auto& f : rx->fields()) if (f.key == "art") cw = f.get() == "3";
        CHECK(cw, "receiver mode is CW");
    }
    // the time is over: back to the frequency the receiver had before (none known here: only the message)
    run(1, false, 615);
    a = weckerTestAlerts(w);
    CHECK(!a.empty() && a[0].find("zurück") != std::string::npos, "switched back (%s)", a.empty() ? "-" : a[0].c_str());
    delete w;
    std::printf(fails ? "test_wecker: %d FAIL\n" : "test_wecker: ok\n", fails);
    return fails ? 1 : 0;
}
