// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk Paket 10b (9e): the sensor logbook. Every reading of a 433/868/315 MHz sensor – from the stick on this computer or from
// rtl_433 on the Pi – is written down (one small record per reading, a file per UTC day in <app data>/Sensoren), with a list of every
// sensor ever heard. The analysis groups them (always there, new, now and then, gone), finds the send rhythm, the hours of the day
// they are active, whether they stand still or move (a car's tyre sensors driving past), a rough distance from the signal strength and,
// heard by both the Pi and the stick, on which side they are.
#pragma once
#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace sw::sensorlog {

struct Obs {
    int64_t wall = 0;            // Unix time
    std::string model, kind, id, channel;   // kind: Weather, Thermo, TPMS, Remote, Energy, Meter or empty
    std::string values;          // the reading in one line (shown as "last values")
    float snrDb = -200;          // over the noise floor (-200: unknown)
    int source = 0;              // 0 the stick here, 1.. network receivers (the Pi)
};
struct Sensor {
    int idx = 0;
    std::string model, kind, id, channel, user, values;
    int64_t first = 0, last = 0;
    uint64_t count = 0;
    std::string name() const;    // the user's name, else the automatic one
};
enum Group { AlwaysThere = 0, New = 1, NowAndThen = 2, Gone = 3 };
struct Analysis {
    int idx = 0;
    Group group = NowAndThen;
    double intervalS = 0;        // median time between transmissions (0: not enough)
    std::array<int, 24> hours{}; // readings per hour of the day (local time)
    std::array<uint8_t, 30> days{};   // heard on the day (0 = today, 29 = 29 days ago, local time)
    int distance = -1;           // 0 very near, 1 neighbourhood, 2 far away, -1 unknown
    bool moving = false;         // short visits with a changing level
    int side = 0;                // heard by both: 1 nearer the network receiver (Pi), -1 nearer the stick, 2 about the same, 0 unknown
    float snrStick = -200, snrNet = -200;   // medians
    uint64_t readings = 0;       // in the period
    std::vector<std::pair<int64_t, float>> course;   // (time, SNR) for the signal course, at most 400 points
};
struct Unknown { int64_t wall = 0; double freqHz = 0; bool fsk = false; int pulses = 0; float snrDb = 0; std::string code; };

void setDir(const std::string& dir);         // default <app data>/Sensoren
std::string dir();
int record(const Obs& o);                     // thread-safe; returns the sensor's index
void recordUnknown(const Unknown& u);
void rename(int idx, const std::string& name);
std::vector<Sensor> sensors();                // a copy of the list
void flush();                                 // the list file (also every minute by record)
std::vector<Analysis> analyse(int64_t now, int days);   // reads the day files: in the background
std::vector<Unknown> unknowns(int64_t now, int days);
// a readable name from the maker and the kind: "Wetterstation Bresser", "Reifendrucksensor Renault"
std::string autoName(const std::string& model, const std::string& kind);
// the kind of a network reading (rtl_433 has no kind field): from its type and fields
std::string kindOf(const std::string& type, const std::vector<std::string>& fieldKeys);
const char* groupDe(Group g);
const char* distanceDe(int d);
std::string rhythmDe(double intervalS, const std::string& kind);   // "funkt etwa alle 31 s – typisch für Thermometer"

}  // namespace sw::sensorlog
