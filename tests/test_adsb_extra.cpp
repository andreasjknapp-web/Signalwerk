// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk paket 9b: the tar1090 parts of ADS-B: database (gzip file as tar1090-db ships it), military marks, aircraft kinds,
// altitude colours, flags, the position history on disk.
#include "modules/adsb_extra.h"
#include "modules/adsb_stats.h"
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <filesystem>
#include <string>

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)
using namespace sw::adsbx;
namespace fs = std::filesystem;

int main() {
    const fs::path dir = fs::temp_directory_path() / "sw_adsb_extra_test";
    fs::remove_all(dir);
    fs::create_directories(dir);
    // the database: lines as in tar1090-db's aircraft.csv.gz, compressed with gzip
    const std::string csv = "3C6586;D-AIBF;A319;00;AIRBUS A-319;2010;Lufthansa;\n3F8A12;54+01;A400;10;AIRBUS A-400M;;Luftwaffe;\n"
                            "A00001;N1;;0001;;;;\nAE1234;;H60;10;SIKORSKY UH-60;;US Army;\n";
    // gzip by hand (no gzip program on Windows): header, one stored deflate block, CRC (not checked by the reader) and size
    std::vector<unsigned char> gz = {0x1f, 0x8b, 8, 0, 0, 0, 0, 0, 0, 255, 1};
    const uint16_t len = (uint16_t)csv.size(), nlen = (uint16_t)~len;
    gz.push_back(len & 255); gz.push_back(len >> 8); gz.push_back(nlen & 255); gz.push_back(nlen >> 8);
    gz.insert(gz.end(), csv.begin(), csv.end());
    for (int i = 0; i < 4; i++) gz.push_back(0);
    for (int i = 0; i < 4; i++) gz.push_back((unsigned char)(csv.size() >> (8 * i)));
    std::string err;
    CHECK(db::loadGzip(gz, &err), "loadGzip: %s", err.c_str());
    CHECK(db::count() == 4, "count %d", db::count());
    DbInfo d;
    CHECK(db::lookup(0x3C6586, d) && d.reg == "D-AIBF" && d.type == "A319" && d.owner == "Lufthansa" && !d.military && d.year == "2010", "lufthansa: %s %s %s", d.reg.c_str(), d.type.c_str(), d.owner.c_str());
    CHECK(db::lookup(0x3F8A12, d) && d.military && d.reg == "54+01", "luftwaffe");
    CHECK(db::lookup(0xA00001, d) && d.ladd && !d.military, "ladd");
    CHECK(!db::lookup(0x123456, d), "unknown address");
    CHECK(db::state().find("4 Flugzeuge") == 0, "state '%s'", db::state().c_str());
    std::vector<unsigned char> bad(100, 7);
    CHECK(!db::loadGzip(bad, &err) && !err.empty(), "bad gzip refused");
    CHECK(db::count() == 4, "a bad file keeps the old database");
    // military
    CHECK(militaryRange(0x3F8A12) && !militaryRange(0x3C6586), "german military block");
    DbInfo civ; civ.military = false;
    CHECK(isMilitary(0xAE1234, nullptr), "US military block");
    CHECK(!isMilitary(0x1000000 | 0x3F8A12, nullptr), "anonymous address is no military mark");
    // kinds: from the type when known, else from the class sent
    CHECK(kindOf("A3", "A319") == Kind::Jet && kindOf("", "H60") == Kind::Heli && kindOf("A3", "B748") == Kind::Heavy, "types");
    CHECK(kindOf("A7", "") == Kind::Heli && kindOf("B1", "") == Kind::Glider && kindOf("A1", "") == Kind::Light && kindOf("", "") == Kind::Unknown, "classes");
    CHECK(kindOf("", "C172") == Kind::Light && kindOf("A6", "EUFI") == Kind::Fighter, "light and fighter");
    // altitude colours: ground grey, low orange-red, high violet (tar1090)
    const ImU32 g = altColour(true, 0, true), lo = altColour(true, 500, false), hi = altColour(true, 40000, false);
    auto R = [](ImU32 c) { return (int)(c & 0xFF); };
    auto B = [](ImU32 c) { return (int)((c >> 16) & 0xFF); };
    CHECK(R(g) == B(g), "ground grey");
    CHECK(R(lo) > B(lo) + 100, "low is red/orange %08X", lo);
    CHECK(B(hi) > 150 && R(hi) > 100, "high is violet %08X", hi);
    // flags
    CHECK(hasFlag("DE") && hasFlag("us") && hasFlag("GB") && !hasFlag("QQ") && !hasFlag(""), "flags");
    // history: thinned, written per day, read back in order
    hist::setDir((dir / "hist").string());
    hist::setOn(true);
    const uint32_t t0 = 1764547200;   // 2025-12-01 00:00 UTC
    for (int i = 0; i < 60; i++) hist::record(t0 - 30 + i, 0x3C6586, 50.0 + i * 0.001, 8.0, true, 30000, false);   // 1 s apart, 110 m: thinned
    hist::record(t0 + 40, 0x3F8A12, 51.0, 9.0, false, 0, true);
    hist::flush();
    auto v = hist::load(t0 - 100, t0 + 100);
    CHECK(v.size() >= 6 && v.size() <= 8, "thinned to one per 10 s: %zu", v.size());
    bool sorted = true;
    for (size_t i = 1; i < v.size(); i++) sorted &= v[i - 1].t <= v[i].t;
    CHECK(sorted, "sorted");
    CHECK(!v.empty() && v.back().icao == 0x3F8A12 && v.back().alt == kHistGround, "ground record");
    CHECK(fs::exists(dir / "hist" / "2025-11-30.pos") && fs::exists(dir / "hist" / "2025-12-01.pos"), "one file per day (UTC)");
    CHECK(hist::load(t0 + 1000, t0 + 2000).empty(), "nothing later");
    // visits: one per aircraft while heard, a new one after 5 minutes of silence; the report from them
    hist::setOn(true);
    const uint32_t v0 = t0 + 3600;
    for (int i = 0; i < 20; i++) hist::seen(v0 + i * 10, 0x3C6586, "DLH4AB", "A3", 10 + i, 80.f - i, true, 36000, -20.f);
    hist::seen(v0 + 1000, 0x3C6586, "DLH4AB", "A3", 40, 30.f, true, 12000, -10.f);   // after 800 s silence: a second visit
    for (int i = 0; i < 5; i++) hist::seen(v0 + i * 10, 0x3F8A12, "GAF681", "A5", 3 + i, 150.f, true, 22000, -30.f);
    hist::closeAll();
    auto vis = hist::loadVisits(v0 - 10, v0 + 2000);
    CHECK(vis.size() == 3, "visits %zu", vis.size());
    // positions with a level, for the antenna: north 100 km and east 200 km of the own place
    for (int i = 0; i < 10; i++) hist::record(v0 + i * 20, 0x3C6586, 50.0 + 0.9, 8.0, true, 36000, false, -25.f);
    for (int i = 0; i < 10; i++) hist::record(v0 + i * 20, 0x3F8A12, 50.0, 8.0 + 2.8, true, 5000, false, -35.f);
    hist::flush();
    ReportInput in;
    in.from = v0 - 10; in.to = v0 + 2000;
    in.visits = vis;
    in.firstSeen = hist::firstSeenAll();
    in.haveRef = true; in.refLat = 50.0; in.refLon = 8.0;
    in.lookup = [](uint32_t icao, DbInfo& o) { return db::lookup(icao, o); };
    in.country = [](uint32_t, std::string& iso, std::string& name) { iso = "DE"; name = "Deutschland"; };
    in.eachRec = [&](const std::function<void(const HistRec&)>& f) { hist::forEach(in.from, in.to, f); };
    const Report rep = makeReport(in);
    CHECK(rep.aircraft == 2 && rep.visits == 3 && rep.military == 1, "report counts %d %d %d", rep.aircraft, rep.visits, rep.military);
    CHECK(rep.positions == 20, "positions %zu", rep.positions);
    CHECK(rep.log.size() == 2 && rep.log[0].visits + rep.log[1].visits == 3, "log");
    CHECK(rep.farKm > 149 && rep.farWho.find("GAF681") == 0, "farthest '%s' %.0f", rep.farWho.c_str(), rep.farKm);
    CHECK(rep.highFt == 36000, "highest");
    CHECK(rep.newCount == 2, "new %d", rep.newCount);
    CHECK(!rep.airlines.empty() && rep.airlines[0].label.find("Lufthansa") == 0, "airline '%s'", rep.airlines.empty() ? "" : rep.airlines[0].label.c_str());
    CHECK(!rep.types.empty() && rep.types[0].label.find("A") == 0, "types");
    CHECK(rep.sector[0][0] > 95 && rep.sector[0][0] < 105, "north sector %.0f km", rep.sector[0][0]);
    const float east = std::max(rep.sector[0][8], rep.sector[0][9]);   // the great circle leaves a little north of east
    CHECK(east > 190 && east < 210, "east sector %.0f km", east);
    CHECK(rep.band[0][3][0] > 95 && std::max(rep.band[0][0][8], rep.band[0][0][9]) > 190, "height bands");
    CHECK(rep.meanN[10] == 10 && std::fabs(rep.meanDb[10] + 25.f) < 0.2f, "signal over distance");
    CHECK(airlineName("EWG7AB") == "Eurowings" && airlineName("DEABC").empty(), "airline names");
    hist::setOn(false);
    hist::record(t0 + 500, 0x111111, 1, 1, true, 1000, false);
    hist::flush();
    CHECK(hist::load(t0 + 400, t0 + 600).empty(), "off: nothing recorded");
    fs::remove_all(dir);
    std::printf(fails ? "test_adsb_extra: %d FAIL\n" : "test_adsb_extra: ok\n", fails);
    return fails ? 1 : 0;
}
