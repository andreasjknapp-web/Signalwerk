// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: the RTL-SDR sticks in one place.
//  - which sticks are plugged in (name, serial number),
//  - what belongs to the stick rather than to a module: frequency correction (ppm), bias-T (power for an active antenna),
//    a default gain and an own name; kept per serial number in %APPDATA%\Signalwerk\sticks.ini,
//  - who is using a stick right now: one module at a time (the RTL-SDR source, the spectrum analyser); a module that finds its stick
//    taken says by whom, and the settings can ask the user of a stick to let it go.
#pragma once
#include <string>
#include <vector>

namespace sw::sticks {

struct Info {
    int index = 0;
    std::string name;     // maker and product, as the stick reports them
    std::string serial;   // may be empty or the same on several cheap sticks
    std::string key;      // what the settings are kept under: the serial, else "Stick <n>"
};
struct Config {
    std::string label;    // the user's own name for the stick ("Dachantenne")
    int ppm = 0;          // frequency correction
    int gainTenth = -1;   // default gain in tenths of a dB, -1 automatic
    bool bias = false;    // bias-T on (5 V on the antenna socket)
};
constexpr int kGainStick = -2;   // a module's gain setting "as set for the stick"

const std::vector<Info>& list(bool rescan = false);   // rescans at most once a second unless asked
std::string keyOf(int index);
std::string displayName(int index);                    // the own name, else the product name
Config config(int index);
void setConfig(int index, const Config& c);            // saved at once; the user of the stick applies it
unsigned configVersion();                              // goes up with every change (users re-apply ppm, bias, gain)
const std::vector<int>& standardGains();               // R820T/R860 steps in tenths of a dB

// use: one module per stick
bool claim(int index, int moduleId, const std::string& title, std::string* takenBy);
void release(int index, int moduleId);
std::string userOf(int index);                         // the module's title, empty: free
void requestRelease(int index);                        // from the settings: the user should let the stick go
bool releaseRequested(int index, int moduleId);        // the user polls this (and clears it by releasing)

void setStoreDir(const std::string& dir);              // tests
}  // namespace sw::sticks
