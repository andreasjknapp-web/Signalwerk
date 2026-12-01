// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk paket 9b: ADS-B after the model of tar1090 (github.com/wiedehopf/tar1090), the parts chosen for one stick at one place:
//   flags of the country of the address, aircraft symbols by kind, tar1090's altitude colours, the aircraft database (registration,
//   type, operator; tar1090-db by Mictronics, fetched on request and kept on this computer), military / PIA / LADD marks,
//   the position history on disk (replay, heatmap).
#pragma once
#include "imgui.h"
#include <cstdint>
#include <string>
#include <vector>

namespace sw::adsbx {

// ---------------------------------------------------------------- flags (flag-icons, MIT), drawn from an atlas
bool hasFlag(const char* iso);
// a 4:3 flag of height h at 'at' (top left); false (nothing drawn) when there is none for that code
bool drawFlag(ImDrawList* dl, ImVec2 at, float h, const char* iso);
// as an item in the layout (with the country as tooltip); keeps the place when there is no flag
void flagItem(const char* iso, const std::string& tooltip, float h);

// ---------------------------------------------------------------- tar1090's altitude colours
ImU32 altColour(bool hasAlt, int ft, bool ground, int alpha = 255);
void altLegend(ImDrawList* dl, ImVec2 at, float w);   // the colour bar with its feet marks (about 28 px high)

// ---------------------------------------------------------------- what kind of aircraft (for the symbol)
enum class Kind { Unknown, Light, Jet, Heavy, Fighter, Heli, Glider, Balloon, Drone, Ground, Ultralight };
Kind kindOf(const std::string& category, const std::string& typeCode);
const char* kindDe(Kind k);
// the symbol, nose along heading (degrees, 0 = north); scale 1 = a medium jet about 22 px long at dpi 1
void drawSymbol(ImDrawList* dl, ImVec2 c, float headingDeg, bool hasHeading, Kind k, ImU32 fill, ImU32 outline, float scale);

// ---------------------------------------------------------------- the aircraft database
struct DbInfo {
    std::string reg, type, desc, owner, year;
    bool military = false, interesting = false, pia = false, ladd = false;
};
namespace db {
void setDir(const std::string& dir);          // where flugzeuge.csv.gz is kept (default: the app data folder)
std::string path();
void loadAsync();                             // reads the file in the background when it is there
void downloadAsync();                         // fetches the current file (≈9 MB) from GitHub, then loads it
bool lookup(uint32_t icao, DbInfo& out);
int count();                                  // aircraft in the loaded database (0: none)
std::string state();                          // "1 234 567 Flugzeuge, Stand 01.12.2026" / "lädt …" / "nicht geladen"
bool busy();
// tests: a database from text (the CSV lines, not compressed) / from gzip bytes
bool loadText(const std::string& csv);
bool loadGzip(const std::vector<unsigned char>& gz, std::string* err);
}  // namespace db
bool militaryRange(uint32_t icao);            // the address blocks tar1090 marks as military
bool isMilitary(uint32_t icao, const DbInfo* info);

// ---------------------------------------------------------------- the position history (one file per day, UTC)
struct HistRec { uint32_t t; uint32_t icao; float lat, lon; int32_t alt; };   // alt: feet, kHistGround on ground, kHistNoAlt unknown
constexpr int32_t kHistGround = -100000, kHistNoAlt = -200000;
namespace hist {
void setDir(const std::string& dir);          // default: <app data>/ADS-B-Verlauf
std::string dir();
void setOn(bool on);
bool on();
// one position seen now (unix seconds); thinned to one per aircraft every 10 s (or 2 km), written in batches
void record(uint32_t t, uint32_t icao, double lat, double lon, bool hasAlt, int altFt, bool ground);
void flush();
// the records between two times, sorted by time (reads the day files; done in the background by the caller)
std::vector<HistRec> load(uint32_t from, uint32_t to);
uint64_t bytesOnDisk();
}  // namespace hist

}  // namespace sw::adsbx
