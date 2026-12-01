// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk paket 9b: the tar1090 parts of ADS-B: database (gzip file as tar1090-db ships it), military marks, aircraft kinds,
// altitude colours, flags, the position history on disk.
#include "modules/adsb_extra.h"
#include <cstdio>
#include <cstdlib>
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
    CHECK(fs::exists(dir / "hist" / "2025-11-30.bin") && fs::exists(dir / "hist" / "2025-12-01.bin"), "one file per day (UTC)");
    CHECK(hist::load(t0 + 1000, t0 + 2000).empty(), "nothing later");
    hist::setOn(false);
    hist::record(t0 + 500, 0x111111, 1, 1, true, 1000, false);
    hist::flush();
    CHECK(hist::load(t0 + 400, t0 + 600).empty(), "off: nothing recorded");
    fs::remove_all(dir);
    std::printf(fails ? "test_adsb_extra: %d FAIL\n" : "test_adsb_extra: ok\n", fails);
    return fails ? 1 : 0;
}
