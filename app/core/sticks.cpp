// SPDX-License-Identifier: GPL-3.0-or-later
#include "core/sticks.h"
#include "rtl-sdr.h"
#include <chrono>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>

namespace sw {
std::string appDataDir();
}

namespace sw::sticks {
namespace {
namespace fs = std::filesystem;
std::mutex mu;
std::vector<Info> infos;
std::chrono::steady_clock::time_point lastScan{};
bool scanned = false;
std::map<std::string, Config> configs;
bool loaded = false;
unsigned version = 1;
struct User { int id = 0; std::string title; bool releaseAsked = false; };
std::map<int, User> users;
std::string storeDir;

fs::path storePath() { return fs::path(storeDir.empty() ? appDataDir() : storeDir) / "sticks.ini"; }

void load() {
    if (loaded) return;
    loaded = true;
    std::ifstream in(storePath());
    std::string line, cur;
    while (std::getline(in, line)) {
        while (!line.empty() && (line.back() == '\r' || line.back() == ' ')) line.pop_back();
        if (line.size() > 2 && line.front() == '[' && line.back() == ']') { cur = line.substr(1, line.size() - 2); configs[cur]; continue; }
        const size_t eq = line.find('=');
        if (cur.empty() || eq == std::string::npos) continue;
        std::string k = line.substr(0, eq), v = line.substr(eq + 1);
        while (!k.empty() && k.back() == ' ') k.pop_back();
        while (!v.empty() && v.front() == ' ') v.erase(v.begin());
        Config& c = configs[cur];
        try {
            if (k == "name") c.label = v;
            else if (k == "ppm") c.ppm = std::stoi(v);
            else if (k == "verstaerkung_zehntel_db") c.gainTenth = std::stoi(v);
            else if (k == "bias_t") c.bias = v == "1";
        } catch (...) {}
    }
}
void save() {
    std::ofstream out(storePath(), std::ios::trunc);
    out << "# Signalwerk - RTL-SDR-Sticks (je Seriennummer)\n";
    for (const auto& [k, c] : configs)
        out << "\n[" << k << "]\nname = " << c.label << "\nppm = " << c.ppm << "\nverstaerkung_zehntel_db = " << c.gainTenth << "\nbias_t = " << (c.bias ? 1 : 0) << "\n";
}
void scanLocked() {
    infos.clear();
    const uint32_t n = rtlsdr_get_device_count();
    for (uint32_t i = 0; i < n; i++) {
        char m[256] = {0}, p[256] = {0}, s[256] = {0};
        Info x;
        x.index = (int)i;
        if (rtlsdr_get_device_usb_strings(i, m, p, s) == 0 && (m[0] || p[0])) x.name = std::string(m) + (m[0] && p[0] ? " " : "") + p;
        else if (const char* nm = rtlsdr_get_device_name(i)) x.name = nm;
        x.serial = s;
        infos.push_back(x);
    }
    // the key: the serial, unless missing or shared with another stick (many cheap sticks all say "00000001")
    for (auto& x : infos) {
        int same = 0;
        for (const auto& y : infos) same += !x.serial.empty() && y.serial == x.serial;
        x.key = !x.serial.empty() && same == 1 ? x.serial : "Stick " + std::to_string(x.index + 1);
    }
    scanned = true;
    lastScan = std::chrono::steady_clock::now();
}
const Info* infoLocked(int index) {
    if (!scanned) scanLocked();
    for (const auto& x : infos) if (x.index == index) return &x;
    return nullptr;
}
}  // namespace

const std::vector<Info>& list(bool rescan) {
    std::lock_guard<std::mutex> lk(mu);
    if (rescan || !scanned || std::chrono::steady_clock::now() - lastScan > std::chrono::seconds(1)) scanLocked();
    return infos;
}
std::string keyOf(int index) { std::lock_guard<std::mutex> lk(mu); const Info* x = infoLocked(index); return x ? x->key : "Stick " + std::to_string(index + 1); }
std::string displayName(int index) {
    std::lock_guard<std::mutex> lk(mu);
    load();
    const Info* x = infoLocked(index);
    const std::string key = x ? x->key : "Stick " + std::to_string(index + 1);
    auto it = configs.find(key);
    if (it != configs.end() && !it->second.label.empty()) return it->second.label;
    return x && !x->name.empty() ? x->name : key;
}
Config config(int index) {
    std::lock_guard<std::mutex> lk(mu);
    load();
    const Info* x = infoLocked(index);
    auto it = configs.find(x ? x->key : "Stick " + std::to_string(index + 1));
    return it != configs.end() ? it->second : Config();
}
void setConfig(int index, const Config& c) {
    std::lock_guard<std::mutex> lk(mu);
    load();
    const Info* x = infoLocked(index);
    configs[x ? x->key : "Stick " + std::to_string(index + 1)] = c;
    save();
    version++;
}
unsigned configVersion() { std::lock_guard<std::mutex> lk(mu); return version; }
const std::vector<int>& standardGains() {
    static const std::vector<int> g = {0, 9, 14, 27, 37, 77, 87, 125, 144, 157, 166, 197, 207, 229, 254, 280, 297, 328, 338, 364, 372, 386, 402, 421, 434, 439, 445, 480, 496};
    return g;
}
bool claim(int index, int moduleId, const std::string& title, std::string* takenBy) {
    std::lock_guard<std::mutex> lk(mu);
    auto it = users.find(index);
    if (it != users.end() && it->second.id != moduleId) { if (takenBy) *takenBy = it->second.title; return false; }
    users[index] = User{moduleId, title, false};
    return true;
}
void release(int index, int moduleId) {
    std::lock_guard<std::mutex> lk(mu);
    auto it = users.find(index);
    if (it != users.end() && it->second.id == moduleId) users.erase(it);
}
std::string userOf(int index) { std::lock_guard<std::mutex> lk(mu); auto it = users.find(index); return it != users.end() ? it->second.title : std::string(); }
void requestRelease(int index) { std::lock_guard<std::mutex> lk(mu); auto it = users.find(index); if (it != users.end()) it->second.releaseAsked = true; }
bool releaseRequested(int index, int moduleId) {
    std::lock_guard<std::mutex> lk(mu);
    auto it = users.find(index);
    return it != users.end() && it->second.id == moduleId && it->second.releaseAsked;
}
void setStoreDir(const std::string& dir) { std::lock_guard<std::mutex> lk(mu); storeDir = dir; loaded = false; configs.clear(); version++; }

}  // namespace sw::sticks
