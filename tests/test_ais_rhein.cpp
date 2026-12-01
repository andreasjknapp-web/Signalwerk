// SPDX-License-Identifier: GPL-3.0-or-later
// Paket 10c: AIS on the Rhine – Inland AIS (DAC 200 FI 10: ENI, ERI type, length, draught, loaded, blue cones) in the module, the
// direction (upstream / downstream) from the course and the river's flow, the ship logbook and its evaluation, the PEGELONLINE answer.
#include "dect2/ais/ais_gen.h"
#include "dect2/ais/ais_proto.h"
#include "modules/ais_log.h"
#include "modules/modules.h"
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>

using namespace sw;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)

static dect2::ais::Bits posReport(uint32_t mmsi, double lat, double lon, double sogKn, double cog) {
    using namespace dect2::ais;
    Bits b;
    putU(b, 0, 6, 1); putU(b, 6, 2, 0); putU(b, 8, 30, mmsi); putU(b, 38, 4, 0); putS(b, 42, 8, -128);
    putU(b, 50, 10, (uint32_t)std::lround(sogKn * 10)); putU(b, 60, 1, 1);
    putS(b, 61, 28, (int32_t)std::lround(lon * 600000)); putS(b, 89, 27, (int32_t)std::lround(lat * 600000));
    putU(b, 116, 12, (uint32_t)std::lround(cog * 10)); putU(b, 128, 9, 511); putU(b, 137, 6, 10); putU(b, 143, 2, 0); putU(b, 145, 3, 0); putU(b, 148, 1, 0); putU(b, 149, 19, 0);
    return b;
}
static dect2::ais::Bits inland(uint32_t mmsi, const char* eni, int lenDm, int beamDm, int eri, int cones, int draughtCm, int load) {
    using namespace dect2::ais;
    Bits b;
    putU(b, 0, 6, 8); putU(b, 6, 2, 0); putU(b, 8, 30, mmsi); putU(b, 38, 2, 0); putU(b, 40, 10, 200); putU(b, 50, 6, 10);
    putText(b, 56, 48, eni); putU(b, 104, 13, (uint32_t)lenDm); putU(b, 117, 10, (uint32_t)beamDm); putU(b, 127, 14, (uint32_t)eri);
    putU(b, 141, 3, (uint32_t)cones); putU(b, 144, 11, (uint32_t)draughtCm); putU(b, 155, 2, (uint32_t)load); putU(b, 157, 1, 1); putU(b, 158, 1, 1); putU(b, 159, 1, 1); putU(b, 160, 8, 0);
    return b;
}

int main() {
    namespace fs = std::filesystem;
    const fs::path dir = fs::temp_directory_path() / "sw_ais_rhein";
    { std::error_code ec; fs::remove_all(dir, ec); }
    aislog::setDir(dir.string());

    CHECK(aislog::directionOf(180, 0) == 1 && aislog::directionOf(10, 0) == -1 && aislog::directionOf(90, 0) == 0, "directions");
    CHECK(aislog::directionOf(130, 315) == 1 && aislog::directionOf(300, 315) == -1, "directions Mittelrhein");

    // two barges on the Rhine at Karlsruhe (flow about north): one loaded with 2 blue cones going upstream (course 185), one empty downstream
    {
        Module* m = makeAis();
        for (auto& f : m->fields()) if (f.key == "fliessrichtung") f.set("5");
        m->applySettings();
        const double rate = 1.024e6;
        std::vector<dect2::AisBurstSpec> bursts;
        double t = 0.1;
        for (int k = 0; k < 6; k++) {
            bursts.push_back({posReport(211234560, 49.035 - k * 0.001, 8.30, 9.5, 185), 'A', t}); t += 0.4;
            bursts.push_back({inland(211234560, "04801230", 1350, 114, 8020, 2, 280, 2), 'B', t}); t += 0.4;
            bursts.push_back({posReport(244660001, 49.020 + k * 0.002, 8.302, 12.0, 3), 'B', t}); t += 0.4;
            bursts.push_back({inland(244660001, "02331234", 1100, 114, 8010, 0, 120, 1), 'A', t}); t += 0.4;
        }
        dect2::AisRenderConfig rc;
        rc.rate = rate; rc.durationSec = t + 0.5; rc.snrDb = 30;
        const auto iq = dect2::renderAisBursts(bursts, rc);
        Signal in, out;
        in.type = out.type = PortType::IQ;
        in.iq.reserve(kIqMax); out.iq.reserve(kIqMax);
        in.iqRate = rate; in.centreHz = 162.0e6; in.silent = false;
        const size_t n = (size_t)std::lround(rate / 100);
        for (size_t p = 0, b = 0; p + n <= iq.size(); p += n, b++) {
            in.iq.assign(iq.begin() + (long)p, iq.begin() + (long)(p + n));
            const Signal* ins[1] = {&in};
            m->process(ins, &out);
            if (b % 20 == 19) rtlDecoderSync(m);
        }
        rtlDecoderSync(m);
        const std::string s = rtlDecoderText(m);
        std::printf("%s%s\n", s.c_str(), m->status().c_str());
        CHECK(s.find("211234560|") != std::string::npos && s.find("Motortankschiff|beladen|2 blaue Kegel|04801230") != std::string::npos, "tanker: %s", s.c_str());
        CHECK(s.find("244660001|") != std::string::npos && s.find("Motorgüterschiff|leer|kein Gefahrgut|02331234") != std::string::npos, "freighter");
        CHECK(m->status().find("2 Binnenschiffe") != std::string::npos, "status %s", m->status().c_str());
        auto open = aislog::openVisits();
        int up = 0, down = 0;
        for (const auto& v : open) { if (v.mmsi == 211234560 && v.dir == 1 && v.loaded == 1 && v.cones == 2 && std::fabs(v.draughtM - 2.8f) < 0.01f) up++; if (v.mmsi == 244660001 && v.dir == -1 && v.loaded == 0) down++; }
        CHECK(up == 1 && down == 1, "open visits: up %d down %d (of %d)", up, down, (int)open.size());
        delete m;   // closes the visits into the month file
    }
    // the logbook and the evaluation
    {
        const int64_t now = (int64_t)std::time(nullptr);
        auto v = aislog::visits(now - 86400, now + 60);
        CHECK(v.size() == 2, "2 visits in the file (%d)", (int)v.size());
        aislog::Obs o; o.mmsi = 211234560; o.name = "TANKER"; o.lengthM = 135; o.sogKn = 9; o.cogDeg = 185;
        for (int i = 0; i < 3; i++) aislog::update(now + 7200 + i * 30, o);    // the tanker comes back two hours later
        aislog::tick(now + 7200 + 3000);                                     // ... and is gone 20 minutes after
        v = aislog::visits(now - 86400, now + 86400);
        const auto r = aislog::report(v);
        CHECK(r.visits == 3 && r.ships == 2 && r.up == 2 && r.down == 1 && r.loaded == 1 && r.empty == 1 && r.hazard == 1, "report: %d visits %d ships up %d down %d loaded %d empty %d hazard %d",
              r.visits, r.ships, r.up, r.down, r.loaded, r.empty, r.hazard);
        CHECK(!r.regulars.empty() && r.regulars[0].second == 2 && r.regulars[0].first.find("211234560") != std::string::npos, "regular: %s", r.regulars.empty() ? "-" : r.regulars[0].first.c_str());
        CHECK(std::fabs(r.longest.lengthM - 135) < 0.1f && std::fabs(r.deepest.draughtM - 2.8f) < 0.01f, "records %.0f %.2f", r.longest.lengthM, r.deepest.draughtM);
        const auto ships = aislog::ships();
        CHECK(ships.size() == 2, "ship list %d", (int)ships.size());
    }
    // PEGELONLINE's answer
    {
        const std::string js = R"([{"uuid":"a1","number":"25900700","shortname":"KAUB","longname":"KAUB","km":546.23,"agency":"BINGEN","longitude":7.76,"latitude":50.08,
            "water":{"shortname":"RHEIN","longname":"RHEIN"},"timeseries":[{"shortname":"W","longname":"WASSERSTAND ROHDATEN","unit":"cm","equidistance":15,
            "currentMeasurement":{"timestamp":"2026-12-01T16:15:00+01:00","value":182.0,"stateMnwMhw":"low","stateNswHsw":"normal"},"gaugeZero":{"unit":"m. ü. NN","value":67.66,"validFrom":"2019-11-01"}}]},
            {"uuid":"b2","shortname":"MAXAU","km":362.327,"longitude":8.3,"latitude":49.04,"timeseries":[{"shortname":"W","currentMeasurement":{"timestamp":"2026-12-01T16:15:00+01:00","value":412}}]}])";
        std::vector<aislog::Gauge> g;
        CHECK(aislog::parseGauges(js, g) && g.size() == 2 && g[0].name == "MAXAU" && std::fabs(g[1].levelCm - 182) < 0.1 && g[1].time.rfind("2026-12-01T16:15", 0) == 0, "gauges");
        CHECK(!aislog::parseGauges("{kaputt", g), "bad answer");
    }
    { std::error_code ec; fs::remove_all(dir, ec); }
    std::printf(fails ? "test_ais_rhein: %d FAIL\n" : "test_ais_rhein: ok\n", fails);
    return fails ? 1 : 0;
}
