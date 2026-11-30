// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: the stick manager. Settings per stick survive a restart (sticks.ini), one module per stick (the second learns who has it),
// a release asked for from the settings reaches only the module that holds the stick.
#include "core/sticks.h"
#include <cstdio>
#include <filesystem>
#include <string>

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)
using namespace sw;

int main() {
    namespace fs = std::filesystem;
    const fs::path dir = fs::temp_directory_path() / "signalwerk_test_sticks";
    fs::remove_all(dir);
    fs::create_directories(dir);
    sticks::setStoreDir(dir.string());
    // settings: saved at once, read back after a "restart"
    const unsigned v0 = sticks::configVersion();
    sticks::Config c;
    c.label = "Dachantenne"; c.ppm = -3; c.gainTenth = 297; c.bias = true;
    sticks::setConfig(0, c);
    CHECK(sticks::configVersion() > v0, "the version did not move");
    sticks::Config d; d.ppm = 12;
    sticks::setConfig(1, d);
    sticks::setStoreDir(dir.string());   // forget and read the file again
    const auto r0 = sticks::config(0), r1 = sticks::config(1), r2 = sticks::config(2);
    CHECK(r0.label == "Dachantenne" && r0.ppm == -3 && r0.gainTenth == 297 && r0.bias, "stick 1 read back: %s %d %d %d", r0.label.c_str(), r0.ppm, r0.gainTenth, r0.bias);
    CHECK(r1.ppm == 12 && r1.gainTenth == -1 && !r1.bias && r1.label.empty(), "stick 2 read back");
    CHECK(r2.ppm == 0 && r2.gainTenth == -1 && !r2.bias, "an unknown stick has the defaults");
    CHECK(sticks::displayName(0) == "Dachantenne", "own name shown: %s", sticks::displayName(0).c_str());
    CHECK(fs::exists(dir / "sticks.ini"), "sticks.ini missing");
    // one module per stick
    std::string by;
    CHECK(sticks::claim(0, 11, "RTL-SDR", &by), "first claim refused");
    CHECK(sticks::claim(0, 11, "RTL-SDR", &by), "the same module again refused");
    CHECK(!sticks::claim(0, 22, "Spektrum-Analysator", &by) && by == "RTL-SDR", "second module got the stick (taken by '%s')", by.c_str());
    CHECK(sticks::claim(1, 22, "Spektrum-Analysator", &by), "another stick refused");
    sticks::release(0, 22);   // not its stick: nothing happens
    CHECK(sticks::userOf(0) == "RTL-SDR", "a stranger released the stick");
    // a release asked for in the settings: only the holder sees it
    sticks::requestRelease(0);
    CHECK(sticks::releaseRequested(0, 11) && !sticks::releaseRequested(0, 22) && !sticks::releaseRequested(1, 22), "release request reached the wrong module");
    sticks::release(0, 11);
    CHECK(sticks::userOf(0).empty() && !sticks::releaseRequested(0, 11), "stick not free after release");
    CHECK(sticks::claim(0, 22, "Spektrum-Analysator", &by) && !sticks::releaseRequested(0, 22), "the stick could not be taken over (or the old request stuck)");
    sticks::release(0, 22); sticks::release(1, 22);
    fs::remove_all(dir);
    std::printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
