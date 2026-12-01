// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk paket 9c: the ADS-B evaluations, worked out from the history (positions and visits) for a time range:
// the log of sightings, statistics with charts, top lists, and the antenna check (range per direction and height, against the range
// before; signal over distance). Pure computation, run in the background; the window draws the result.
#pragma once
#include "adsb_extra.h"
#include <array>
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace sw::adsbx {

struct LogRow {
    uint32_t icao = 0;
    std::string call, reg, type, desc, owner, iso, country;
    bool mil = false;
    uint32_t first = 0, last = 0;
    int visits = 0;
    float minKm = -1;
    int32_t maxAlt = kHistNoAlt;
    float bestDb = -99;
};
struct TopEntry { std::string label, iso; int n = 0; };

constexpr int kSectors = 36, kBands = 5, kDistBins = 45, kLevelBins = 50;   // 10° sectors; 10 km steps up to 450 km; 1 dB steps -50..0 dBFS

struct Report {
    uint32_t from = 0, to = 0;
    int aircraft = 0, visits = 0, military = 0, newCount = 0;
    size_t positions = 0;
    std::array<float, 24> perHour{};                     // aircraft heard in each hour of the day (local time), averaged over the days
    std::vector<std::pair<uint32_t, int>> perDay;         // local midnight, aircraft that day
    // records
    float farKm = -1; std::string farWho; uint32_t farT = 0;
    int32_t highFt = kHistNoAlt; std::string highWho; uint32_t highT = 0;
    int busiestDayN = 0; uint32_t busiestDay = 0;
    // lists
    std::vector<LogRow> log;                             // one row per aircraft, newest first
    std::vector<TopEntry> types, owners, airlines, countries;
    std::vector<LogRow> militaryRows, newRows;
    // the antenna: farthest position per 10° sector, all heights and per height band, now (0) and the range before (1)
    bool haveRef = false;
    float sector[2][kSectors]{}, band[2][kBands][kSectors]{};
    size_t posBefore = 0;
    // signal over distance: counts per (distance, level) cell, and the mean level per distance
    std::vector<int> scatter = std::vector<int>(kDistBins * kLevelBins, 0);
    std::array<float, kDistBins> meanDb{};
    std::array<int, kDistBins> meanN{};
};

struct ReportInput {
    uint32_t from = 0, to = 0;
    std::vector<Visit> visits;
    // the positions in the range and in the same length before it, streamed (a month of positions does not fit in memory comfortably)
    std::function<void(const std::function<void(const HistRec&)>&)> eachRec, eachRecBefore;
    std::vector<std::pair<uint32_t, uint32_t>> firstSeen;   // all addresses ever heard with their first time, sorted
    bool haveRef = false;
    double refLat = 0, refLon = 0;
    std::function<bool(uint32_t, DbInfo&)> lookup;     // the aircraft database (may be empty)
    std::function<void(uint32_t, std::string&, std::string&)> country;   // address -> iso, name
};
Report makeReport(const ReportInput& in);

std::string airlineName(const std::string& callsign);   // "DLH4AB" -> "Lufthansa" (common ICAO codes), else ""
double distanceKm(double lat1, double lon1, double lat2, double lon2);
double bearingDeg(double lat1, double lon1, double lat2, double lon2);
int altBand(int32_t ft);                                 // the bands of the range tab: below 3000 m, 3000-6000, 6000-9000, 9000-12000, above

}  // namespace sw::adsbx
