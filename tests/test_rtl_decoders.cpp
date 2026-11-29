// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk, stage 6b: each RTL-SDR decoder module gets an IQ band as the stick would give it (with the centre frequency set like a real
// tuning), made by OnAir's own test transmitters, and must read it: ADS-B aircraft with call sign and position, AIS ships, APRS frames,
// a POCSAG page with German umlauts, 433-MHz weather sensors.
#include "core/rack.h"
#include "modules/modules.h"
#include "dect2/adsb/adsb_encode.h"
#include "dect2/adsb/adsb_gen.h"
#include "dect2/ais/ais_gen.h"
#include "dect2/ism/ism_gen.h"
#include "dect2/packet/packet_gen.h"
#include "dect2/pager/pager_gen.h"
#include "dect2/pager/pager_tel.h"
#include <cmath>
#include <cstdio>
#include <functional>
#include <memory>
#include <string>

using namespace sw;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)
static const char* gOnly = nullptr;
static bool want(const char* n) { return !gOnly || std::string(gOnly) == n; }
static bool has(const std::string& s, const char* what) { return s.find(what) != std::string::npos; }
static int lines(const std::string& s) { int n = 0; for (char c : s) n += c == '\n'; return n; }

// seconds of IQ at rate, centred on centreHz, in the rack's 10 ms blocks
static void run(Module* m, double seconds, double rate, double centreHz, const std::function<void(cf32*, size_t)>& gen) {
    Signal in, out;
    in.type = out.type = PortType::IQ;
    in.iq.reserve(kIqMax); out.iq.reserve(kIqMax);
    in.iqRate = rate; in.centreHz = centreHz; in.silent = false;
    const size_t n = (size_t)std::lround(rate / 100);
    in.iq.resize(n);
    for (int b = 0; b < (int)std::lround(seconds * 100); b++) {
        gen(in.iq.data(), n);
        const Signal* ins[1] = {&in};
        m->process(ins, &out);
        if (b % 50 == 49) rtlDecoderSync(m);   // keep the ring from overflowing (a test runs faster than real time)
    }
    rtlDecoderSync(m);
}

int main(int argc, char** argv) {
    if (argc > 1) gOnly = argv[1];

    if (want("adsb")) {   // two aircraft: identification, even / odd positions, velocity; 2.4 MS/s on 1090 MHz with noise
        std::unique_ptr<Module> m{makeAdsb()};
        const double rate = 2.4e6;
        dect2::AdsbMixer mix(rate, 2.0);
        dect2::AdsbNoise noise(rate, 2.0, 18, 0.1, 7);
        struct Ac { uint32_t icao; const char* call; int alt; double lat, lon; };
        const Ac acs[2] = {{0x3C6586, "DLH4AB", 36000, 50.10, 8.60}, {0x4B1815, "SWR12K", 24000, 49.70, 9.10}};
        double t = 0.05;
        for (int k = 0; k < 40; k++)
            for (const Ac& a : acs) {
                dect2::AdsbTx tx;
                tx.amp = 0.1f;
                const int kind = k % 4;
                if (kind == 0) tx.frame = dect2::adsb::encodeIdentification(a.icao, 5, 4, 3, a.call);
                else if (kind == 3) tx.frame = dect2::adsb::encodeVelocity(a.icao, 5, 450, 270, -640, false, 0);
                else tx.frame = dect2::adsb::encodeAirbornePosition(a.icao, 5, 11, a.alt, false, kind == 2, a.lat + k * 1e-4, a.lon);
                tx.t = t;
                mix.add(tx);
                t += 0.037;
            }
        run(m.get(), t + 0.2, rate, 1090e6, [&](cf32* x, size_t n) { mix.render(x, n); noise.add(x, n); });
        const std::string s = rtlDecoderText(m.get());
        std::printf("ADS-B: %s\n%s", m->status().c_str(), s.c_str());
        CHECK(has(s, "3C6586|DLH4AB|36000|1|50.1") && has(s, "4B1815|SWR12K|24000|1|49.7"), "ADS-B: aircraft not decoded with call sign, altitude and position");
        // with the own position (Frankfurt): distance and direction, the track for the map, the range statistics
        std::unique_ptr<Module> r{makeAdsb()};
        adsbTestReference(r.get(), 50.03, 8.57);
        dect2::AdsbMixer mix2(rate, 2.0);
        dect2::AdsbNoise noise2(rate, 2.0, 18, 0.1, 8);
        double t2 = 0.05;
        for (int k = 0; k < 60; k++) {
            dect2::AdsbTx tx;
            tx.amp = 0.1f;
            const int kind = k % 4;
            if (kind == 0) tx.frame = dect2::adsb::encodeIdentification(0x3C6586, 5, 4, 3, "DLH4AB");
            else if (kind == 3) tx.frame = dect2::adsb::encodeVelocity(0x3C6586, 5, 450, 90, 0, false, 0);
            else tx.frame = dect2::adsb::encodeAirbornePosition(0x3C6586, 5, 11, 36000, false, kind == 2, 50.10, 8.60 + k * 0.004);   // flying east
            tx.t = t2; mix2.add(tx); t2 += 0.25;
        }
        run(r.get(), t2 + 0.2, rate, 1090e6, [&](cf32* x, size_t n) { mix2.render(x, n); noise2.add(x, n); });
        double dist = 0, brg = 0; int trk = 0; unsigned long long pos = 0;
        CHECK(adsbTestInfo(r.get(), 0x3C6586, &dist, &brg, &trk, &pos), "ADS-B with reference: aircraft missing");
        // the last position about 50.10 N, 8.83 E; from 50.03 N, 8.57 E that is about 20 km to the east-north-east (67 degrees)
        std::printf("  with reference: %.1f km at %.0f deg, %d track points, %llu positions counted\n", dist, brg, trk, pos);
        CHECK(dist > 17 && dist < 23 && brg > 60 && brg < 75, "ADS-B: distance %.1f km / bearing %.0f deg wrong", dist, brg);
        CHECK(trk >= 2 && pos >= 10, "ADS-B: track %d points, %llu positions counted", trk, pos);
        // the stick on the wrong frequency is shown as a problem
        std::unique_ptr<Module> w{makeAdsb()};
        run(w.get(), 0.1, rate, 1000e6, [&](cf32* x, size_t n) { for (size_t i = 0; i < n; i++) x[i] = cf32(); });
        CHECK(w->hasProblem() && w->status().find("1090") != std::string::npos, "ADS-B: wrong tuning not flagged (%s)", w->status().c_str());
    }
    if (want("ais")) {   // OnAir's AIS scene: several ships and a base station on both channels, the stick on 162.000 MHz
        std::unique_ptr<Module> m{makeAis()};
        const double rate = 1.024e6;
        dect2::SynthConfig c;
        c.snrDb = 25;
        auto syn = dect2::makeAisSynth(c, rate);
        run(m.get(), 40, rate, 162.0e6, [&](cf32* x, size_t n) { syn->generate(x, n); });
        const std::string s = rtlDecoderText(m.get());
        std::printf("AIS: %s\n%s", m->status().c_str(), s.c_str());
        int named = 0, placed = 0;
        for (size_t p = 0, q; (q = s.find('\n', p)) != std::string::npos; p = q + 1) {
            const std::string l = s.substr(p, q - p);
            const size_t a = l.find('|'), b = l.find('|', a + 1);
            if (b > a + 1) named++;
            if (l.compare(b + 1, 1, "1") == 0) placed++;
        }
        CHECK(lines(s) >= 5 && named >= 3 && placed >= 5, "AIS: %d stations, %d with a name, %d with a position", lines(s), named, placed);
        // and the stick 1 MHz away: flagged
        std::unique_ptr<Module> w{makeAis()};
        run(w.get(), 0.1, rate, 163.0e6, [&](cf32* x, size_t n) { for (size_t i = 0; i < n; i++) x[i] = cf32(); });
        CHECK(w->hasProblem(), "AIS: channel outside the band not flagged");
    }
    if (want("aprs")) {   // OnAir's APRS cycle on 144.800 MHz, the stick 50 kHz above
        std::unique_ptr<Module> m{makeAprs()};
        const double rate = 1.024e6;
        dect2::SynthConfig c;
        c.snrDb = 25;
        auto syn = dect2::makePacketSynth(c, rate);
        const double sec = std::min(60.0, dect2::packetGenCycleSec(0) + 2);
        run(m.get(), sec, rate, 144.800e6 + 50e3, [&](cf32* x, size_t n) { syn->generate(x, n); });
        const std::string s = rtlDecoderText(m.get());
        std::printf("APRS (%.0f s): %s\n%s", sec, m->status().c_str(), s.c_str());
        int sent = 0, got = 0;
        for (const auto& f : dect2::packetGenCycle(0)) {
            sent++;
            if (has(s, (f.frame.from.str() + ">" + f.frame.to.str() + ":").c_str())) got++;
        }
        CHECK(got >= 3 && got * 10 >= sent * 8, "APRS: %d of %d frames read", got, sent);
    }
    if (want("pocsag")) {   // one alphanumeric page, POCSAG 1200, with the German characters of the paging networks
        std::unique_ptr<Module> m{makePager()};
        const double rate = 1.024e6;
        dect2::SynthConfig c;
        c.snrDb = 25;
        auto syn = dect2::makePagerSynthPage(c, rate, dect2::kPocsag1200, 1234567, 3, dect2::kPagerAlpha, "Gr}~e aus dem Signalwerk, sch|n");
        run(m.get(), 6, rate, 439.9875e6 + 50e3, [&](cf32* x, size_t n) { syn->generate(x, n); });
        const std::string s = rtlDecoderText(m.get());
        std::printf("POCSAG: %s\n%s", m->status().c_str(), s.c_str());
        CHECK(has(s, "1234567|Grüße aus dem Signalwerk, schön"), "POCSAG page not read");
    }
    if (want("ism")) {   // three sensors on 433.92 MHz: Nexus, LaCrosse TX141, Bresser 6-in-1; the stick 250 kHz above
        std::unique_ptr<Module> m{makeIsm()};
        ismTestRealtime(m.get(), false);   // the test may run faster than real time: nothing is dropped
        const double rate = 1.024e6;
        dect2::IsmGenConfig c;
        c.rate = rate; c.dialOffsetHz = -250e3; c.snrDb = 25;
        for (auto [p, off] : {std::pair{dect2::IsmTx::Nexus, -30e3}, {dect2::IsmTx::Tx141th, 20e3}, {dect2::IsmTx::Bresser6in1, 60e3}}) {
            dect2::IsmGenDevice d; d.proto = p; d.offsetHz = off; d.period = 3; d.phase = 0.3 + 0.9 * (double)c.devs.size();
            c.devs.push_back(d);
        }
        dect2::IsmGenerator gen(c);
        run(m.get(), 8, rate, 433.92e6 + 250e3, [&](cf32* x, size_t n) { gen.generate(x, n); });
        const std::string s = rtlDecoderText(m.get());
        std::printf("ISM: %s\n%s", m->status().c_str(), s.c_str());
        CHECK(has(s, "Nexus") && has(s, "LaCrosse") && has(s, "Bresser") && has(s, "Temperatur"), "ISM: not all three sensors read");
    }
    std::printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
