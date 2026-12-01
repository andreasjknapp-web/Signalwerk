// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk Paket 10c: AIS on the Rhine. The ship logbook (every visit of a ship: when, which way – upstream or downstream –, draught,
// loaded or empty, blue cones), its evaluation (regulars, busy hours, records) and the water level from PEGELONLINE (the federal
// waterways' gauges, free and open data).
#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace sw::aislog {

struct Obs {
    uint32_t mmsi = 0;
    std::string name, callsign, type, eni;   // type: German text (ERI or AIS type)
    float lengthM = 0, beamM = 0, draughtM = 0, sogKn = -1, cogDeg = -1;
    int loaded = -1;             // 1 loaded, 0 empty, -1 unknown
    int cones = -1;              // 0..3 blue cones, 4 B-flag, -1 unknown
    bool hasPos = false;
    double lat = 0, lon = 0;
};
struct Visit {
    uint32_t mmsi = 0;
    int64_t start = 0, end = 0;
    std::string name, type;
    float lengthM = 0, draughtM = 0, maxSogKn = 0;
    int loaded = -1, cones = -1;
    int dir = 0;                 // 1 upstream (zu Berg), -1 downstream (zu Tal), 0 unknown
    float minDistKm = -1;
    // while open: the direction votes
    float dirSum = 0;
};
struct Ship { uint32_t mmsi = 0; std::string name, type; int64_t first = 0, last = 0; uint32_t visits = 0; float lengthM = 0; };

void setDir(const std::string& dir);         // default <app data>/Schiffe
std::string dir();
void setFlow(float deg);                     // where the river flows here (degrees, 0 = north)
void setHome(bool on, double lat, double lon);
void update(int64_t now, const Obs& o);      // thread-safe
void tick(int64_t now);                      // closes visits not heard for 20 minutes (written to the month file)
void closeAll(int64_t now);
std::vector<Visit> visits(int64_t from, int64_t to);   // closed ones from the files and the open ones
std::vector<Visit> openVisits();
std::vector<Ship> ships();
int directionOf(float cogDeg, float flowDeg);   // 1 upstream, -1 downstream, 0 across

struct Report {
    int visits = 0, ships = 0, up = 0, down = 0, loaded = 0, empty = 0, hazard = 0;
    std::array<int, 24> hours{};
    std::array<int, 7> weekdays{};   // Monday first
    std::vector<std::pair<std::string, int>> regulars;   // name (MMSI), visits – the 10 most frequent
    Visit longest, deepest, fastest;
};
Report report(const std::vector<Visit>& v);

// a German name for an ERI inland ship type code (8010 ...), empty when not known
std::string eriDe(int code);

// ---- the water level (PEGELONLINE)
struct Gauge { std::string uuid, name; double km = 0, lat = 0, lon = 0, levelCm = -1; std::string time; int trendCmH = 0; bool trendKnown = false; };
// the Rhine gauges with their current level (blocking, call it in the background); false with err
bool fetchGauges(std::vector<Gauge>& out, std::string& err);
// the trend of one gauge over the last 3 hours (cm per hour)
bool fetchTrend(const std::string& uuid, int& cmPerHour, std::string& err);
bool parseGauges(const std::string& json, std::vector<Gauge>& out);   // tests

}  // namespace sw::aislog
