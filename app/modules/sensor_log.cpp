// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk Paket 10b: see sensor_log.h.
#include "sensor_log.h"
#include "decoder_util.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <functional>
#include <map>
#include <mutex>
#include <sstream>

namespace sw {
std::string appDataDir();
}

namespace sw::sensorlog {

namespace {
#pragma pack(push, 1)
struct Ev { uint32_t t; uint16_t idx; int16_t snr10; uint8_t src; uint8_t pad; };   // 10 bytes
#pragma pack(pop)
static_assert(sizeof(Ev) == 10, "Ev");

std::mutex mu;
std::string dirOverride;
bool loaded = false;
std::vector<Sensor> list;
std::map<std::string, int> byKey;
int64_t lastSave = 0;
bool dirty = false;
std::string openDay;
FILE* evFile = nullptr;

std::string key(const std::string& m, const std::string& id, const std::string& ch) { return m + "|" + id + "|" + ch; }
std::string clean(std::string s) { for (char& c : s) if (c == '\t' || c == '\n' || c == '\r') c = ' '; return s; }
std::string dayName(int64_t t) {
    const std::time_t tt = (std::time_t)t;
    std::tm g{};
#ifdef _WIN32
    gmtime_s(&g, &tt);
#else
    gmtime_r(&tt, &g);
#endif
    char b[16]; std::strftime(b, sizeof b, "%Y-%m-%d", &g);
    return b;
}
int localHour(int64_t t, int* yday = nullptr, int* year = nullptr) {
    const std::time_t tt = (std::time_t)t;
    std::tm l{};
#ifdef _WIN32
    localtime_s(&l, &tt);
#else
    localtime_r(&tt, &l);
#endif
    if (yday) *yday = l.tm_yday;
    if (year) *year = l.tm_year;
    return l.tm_hour;
}
std::string listPath() { return pathUtf8(utf8Path(dir()) / "sensoren.tsv"); }

void loadList() {
    if (loaded) return;
    loaded = true;
    FILE* f = openUtf8(listPath(), "rb");
    if (!f) return;
    std::string all;
    char buf[65536];
    size_t n;
    while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) all.append(buf, n);
    std::fclose(f);
    std::stringstream ss(all);
    std::string ln;
    while (std::getline(ss, ln)) {
        if (ln.empty() || ln[0] == '#') continue;
        std::vector<std::string> c;
        std::stringstream ls(ln);
        std::string x;
        while (std::getline(ls, x, '\t')) c.push_back(x);
        if (c.size() < 10) continue;
        Sensor s;
        s.idx = std::atoi(c[0].c_str()); s.model = c[1]; s.kind = c[2]; s.id = c[3]; s.channel = c[4];
        s.first = std::atoll(c[5].c_str()); s.last = std::atoll(c[6].c_str()); s.count = std::strtoull(c[7].c_str(), nullptr, 10);
        s.user = c[8]; s.values = c[9];
        if (s.idx != (int)list.size()) continue;   // the file is written in order; a damaged line is left out
        byKey[key(s.model, s.id, s.channel)] = s.idx;
        list.push_back(s);
    }
}
void saveList() {
    std::error_code ec;
    fs::create_directories(utf8Path(dir()), ec);
    const std::string tmp = listPath() + ".neu";
    FILE* f = openUtf8(tmp, "wb");
    if (!f) return;
    std::fputs("# Signalwerk Sensor-Logbuch: Nr, Modell, Art, Kennung, Kanal, erstes Mal, letztes Mal, Meldungen, eigener Name, letzte Werte\n", f);
    for (const Sensor& s : list)
        std::fprintf(f, "%d\t%s\t%s\t%s\t%s\t%lld\t%lld\t%llu\t%s\t%s\n", s.idx, clean(s.model).c_str(), clean(s.kind).c_str(), clean(s.id).c_str(), clean(s.channel).c_str(),
                     (long long)s.first, (long long)s.last, (unsigned long long)s.count, clean(s.user).c_str(), clean(s.values).c_str());
    std::fclose(f);
    fs::rename(utf8Path(tmp), utf8Path(listPath()), ec);
    dirty = false;
}
void forEachEv(int64_t from, int64_t to, const std::function<void(const Ev&)>& fn) {
    for (int64_t d = from - 86400; d <= to + 86400; d += 86400) {
        const std::string p = pathUtf8(utf8Path(dir()) / (dayName(d) + ".sen"));
        FILE* f = openUtf8(p, "rb");
        if (!f) continue;
        Ev buf[4096];
        size_t n;
        while ((n = std::fread(buf, sizeof(Ev), 4096, f)) > 0)
            for (size_t i = 0; i < n; i++) if ((int64_t)buf[i].t >= from && (int64_t)buf[i].t <= to) fn(buf[i]);
        std::fclose(f);
    }
}
float median(std::vector<float> v) {
    if (v.empty()) return -200.f;
    std::nth_element(v.begin(), v.begin() + (long)v.size() / 2, v.end());
    return v[v.size() / 2];
}
}  // namespace

std::string Sensor::name() const { return user.empty() ? autoName(model, kind) : user; }

void setDir(const std::string& d) {
    std::lock_guard<std::mutex> lk(mu);
    if (evFile) { std::fclose(evFile); evFile = nullptr; openDay.clear(); }
    if (dirty) saveList();
    dirOverride = d;
    loaded = false; list.clear(); byKey.clear();
}
std::string dir() { return dirOverride.empty() ? pathUtf8(utf8Path(sw::appDataDir()) / "Sensoren") : dirOverride; }

int record(const Obs& o) {
    std::lock_guard<std::mutex> lk(mu);
    loadList();
    const std::string k = key(o.model, o.id, o.channel);
    auto it = byKey.find(k);
    int idx;
    if (it == byKey.end()) {
        if (list.size() >= 65000) return -1;
        Sensor s;
        s.idx = idx = (int)list.size();
        s.model = o.model; s.kind = o.kind; s.id = o.id; s.channel = o.channel; s.first = o.wall;
        list.push_back(s);
        byKey[k] = idx;
    } else idx = it->second;
    Sensor& s = list[(size_t)idx];
    s.last = std::max(s.last, o.wall);
    s.first = std::min(s.first, o.wall);
    s.count++;
    if (!o.values.empty()) s.values = o.values;
    if (s.kind.empty()) s.kind = o.kind;
    dirty = true;
    // the event
    std::error_code ec;
    const std::string day = dayName(o.wall);
    if (day != openDay || !evFile) {
        if (evFile) std::fclose(evFile);
        fs::create_directories(utf8Path(dir()), ec);
        evFile = openUtf8(pathUtf8(utf8Path(dir()) / (day + ".sen")), "ab");
        openDay = day;
    }
    if (evFile) {
        Ev e{(uint32_t)o.wall, (uint16_t)idx, (int16_t)std::clamp((int)std::lround(o.snrDb * 10), -2000, 2000), (uint8_t)std::clamp(o.source, 0, 255), 0};
        std::fwrite(&e, sizeof e, 1, evFile);
    }
    if (o.wall - lastSave >= 60) {
        lastSave = o.wall;
        if (evFile) std::fflush(evFile);
        saveList();
    }
    return idx;
}
void recordUnknown(const Unknown& u) {
    std::lock_guard<std::mutex> lk(mu);
    std::error_code ec;
    fs::create_directories(utf8Path(dir()), ec);
    FILE* f = openUtf8(pathUtf8(utf8Path(dir()) / ("unbekannt_" + dayName(u.wall) + ".tsv")), "ab");
    if (!f) return;
    std::fprintf(f, "%lld\t%.0f\t%d\t%d\t%.1f\t%s\n", (long long)u.wall, u.freqHz, u.fsk ? 1 : 0, u.pulses, u.snrDb, clean(u.code).c_str());
    std::fclose(f);
}
void rename(int idx, const std::string& name) {
    std::lock_guard<std::mutex> lk(mu);
    loadList();
    if (idx < 0 || idx >= (int)list.size()) return;
    list[(size_t)idx].user = name;
    saveList();
}
std::vector<Sensor> sensors() { std::lock_guard<std::mutex> lk(mu); loadList(); return list; }
void flush() {
    std::lock_guard<std::mutex> lk(mu);
    if (evFile) std::fflush(evFile);
    if (dirty) saveList();
}

std::vector<Analysis> analyse(int64_t now, int days) {
    std::vector<Sensor> ss;
    { std::lock_guard<std::mutex> lk(mu); loadList(); if (evFile) std::fflush(evFile); ss = list; }
    const int64_t from = now - (int64_t)days * 86400;
    struct Acc { std::vector<int64_t> t; std::vector<float> snrS, snrN; std::vector<std::pair<int64_t, float>> course; };
    std::vector<Acc> acc(ss.size());
    std::vector<Analysis> out(ss.size());
    int todayY = 0, todayYr = 0;
    localHour(now, &todayY, &todayYr);
    forEachEv(from, now, [&](const Ev& e) {
        if (e.idx >= ss.size()) return;
        Acc& a = acc[e.idx];
        Analysis& r = out[e.idx];
        a.t.push_back(e.t);
        const float snr = e.snr10 / 10.f;
        if (snr > -150) { (e.src == 0 ? a.snrS : a.snrN).push_back(snr); a.course.push_back({(int64_t)e.t, snr}); }
        int yd = 0, yr = 0;
        r.hours[(size_t)localHour(e.t, &yd, &yr)]++;
        const int back = yr == todayYr ? todayY - yd : (int)((now - (int64_t)e.t) / 86400);
        if (back >= 0 && back < 30) r.days[(size_t)back] = 1;
        r.readings++;
    });
    for (size_t i = 0; i < ss.size(); i++) {
        Analysis& r = out[i];
        Acc& a = acc[i];
        const Sensor& s = ss[i];
        r.idx = (int)i;
        std::sort(a.t.begin(), a.t.end());
        // the rhythm: the gaps between transmissions (repeats within 2 s count once), up to 6 hours
        std::vector<float> gaps;
        int64_t longest = 0;   // the longest pause in the period (a car that comes morning and evening: half a day)
        for (size_t k = 1; k < a.t.size(); k++) { const int64_t g = a.t[k] - a.t[k - 1]; longest = std::max(longest, g); if (g > 2 && g < 6 * 3600) gaps.push_back((float)g); }
        r.intervalS = gaps.size() >= 3 ? median(gaps) : 0;
        r.snrStick = median(a.snrS);
        r.snrNet = median(a.snrN);
        const float snr = r.snrStick > -150 ? r.snrStick : r.snrNet;
        r.distance = snr < -150 ? -1 : snr >= 25 ? 0 : snr >= 12 ? 1 : 2;
        if (a.snrS.size() >= 3 && a.snrN.size() >= 3) {
            const float d = r.snrNet - r.snrStick;
            r.side = d > 4 ? 1 : d < -4 ? -1 : 2;
        }
        // moving: the last visit (readings without a gap over 10 min) was short and its level changed by 6 dB or more
        if (!a.course.empty()) {
            std::sort(a.course.begin(), a.course.end());
            size_t b = a.course.size() - 1;
            while (b > 0 && a.course[b].first - a.course[b - 1].first < 600) b--;
            float lo = 1e9f, hi = -1e9f;
            for (size_t k = b; k < a.course.size(); k++) { lo = std::min(lo, a.course[k].second); hi = std::max(hi, a.course[k].second); }
            const int64_t span = a.course.back().first - a.course[b].first;
            r.moving = span < 900 && a.course.size() - b >= 2 && hi - lo >= 6.f && (a.t.empty() || a.t.back() - a.t.front() < 6 * 3600 || s.kind == "TPMS");
            const size_t step = std::max<size_t>(1, a.course.size() / 400);
            for (size_t k = 0; k < a.course.size(); k += step) r.course.push_back(a.course[k]);
        }
        // the group
        int seenDays = 0, spanDays = (int)std::min<int64_t>(days, std::max<int64_t>(1, (now - std::max(s.first, from)) / 86400 + 1));
        for (int d = 0; d < std::min(30, spanDays); d++) seenDays += r.days[(size_t)d];
        const double quiet = (double)(now - s.last);
        // gone: quiet for longer than it ever was before, and at least two hours (a thermometer that sends every minute) –
        // a sensor that comes and goes (a car, a door bell) is gone only after twice its longest pause and at least two days
        double gone = std::max(7200.0, 30.0 * (r.intervalS > 0 ? r.intervalS : 600));
        if (longest > 6 * 3600) gone = std::max(gone, std::max(2.0 * 86400, 2.0 * (double)longest));
        if (now - s.first < 86400) r.group = New;
        else if (quiet > gone && (s.count >= 10 || seenDays >= 2)) r.group = Gone;
        else if (spanDays >= 2 && seenDays >= (int)std::ceil(0.8 * std::min(30, spanDays)) && quiet < gone) r.group = AlwaysThere;
        else r.group = NowAndThen;
    }
    return out;
}

std::vector<Unknown> unknowns(int64_t now, int days) {
    std::vector<Unknown> v;
    for (int64_t d = now - (int64_t)days * 86400; d <= now + 86400; d += 86400) {
        FILE* f = openUtf8(pathUtf8(utf8Path(dir()) / ("unbekannt_" + dayName(d) + ".tsv")), "rb");
        if (!f) continue;
        char ln[1024];
        while (std::fgets(ln, sizeof ln, f)) {
            Unknown u;
            long long t = 0;
            int fsk = 0;
            char code[600] = "";
            if (std::sscanf(ln, "%lld\t%lf\t%d\t%d\t%f\t%599[^\n]", &t, &u.freqHz, &fsk, &u.pulses, &u.snrDb, code) >= 5) {
                u.wall = t; u.fsk = fsk != 0; u.code = code;
                if (u.wall >= now - (int64_t)days * 86400) v.push_back(u);
            }
        }
        std::fclose(f);
    }
    std::sort(v.begin(), v.end(), [](const Unknown& a, const Unknown& b) { return a.wall > b.wall; });
    return v;
}

std::string autoName(const std::string& model, const std::string& kind) {
    std::string maker = model;
    const size_t cut = maker.find_first_of("-_ ");
    if (cut != std::string::npos && cut > 0) maker = maker.substr(0, cut);
    if (maker == "Generic" || maker == "EV1527" || maker == "PT2262") maker = "";
    auto with = [&](const char* what) { return maker.empty() ? std::string(what) + " (" + model + ")" : std::string(what) + " " + maker; };
    if (kind == "TPMS") return with("Reifendrucksensor");
    if (kind == "Weather") return with("Wetterstation");
    if (kind == "Thermo") return with("Thermometer");
    if (kind == "Remote") return with("Funkschalter");
    if (kind == "Energy") return with("Energiemonitor");
    if (kind == "Meter") return with("Zähler");
    return model;
}
std::string kindOf(const std::string& type, const std::vector<std::string>& keys) {
    if (type == "TPMS") return "TPMS";
    auto has = [&](const char* p) { for (const auto& k : keys) if (k.rfind(p, 0) == 0) return true; return false; };
    if (has("pressure_kPa") || has("pressure_PSI")) return "TPMS";
    if (has("wind") || has("rain")) return "Weather";
    if (has("temperature") || has("humidity") || has("moisture")) return "Thermo";
    if (has("power") || has("energy") || has("current")) return "Energy";
    if (has("consumption") || has("volume") || has("counter")) return "Meter";
    if (has("button") || has("cmd") || has("state") || has("code") || has("data")) return "Remote";
    return "";
}
const char* groupDe(Group g) {
    switch (g) {
    case AlwaysThere: return "immer da";
    case New: return "neu";
    case Gone: return "verschwunden";
    default: return "kommt ab und zu";
    }
}
const char* distanceDe(int d) { return d == 0 ? "sehr nah" : d == 1 ? "Nachbarschaft" : d == 2 ? "weit weg" : "–"; }
std::string rhythmDe(double s, const std::string& kind) {
    if (s <= 0) return "zu wenige Meldungen";
    char b[96];
    if (s < 120) std::snprintf(b, sizeof b, "funkt etwa alle %.0f s", s);
    else if (s < 7200) std::snprintf(b, sizeof b, "funkt etwa alle %.0f min", s / 60);
    else std::snprintf(b, sizeof b, "funkt selten (etwa alle %.0f h)", s / 3600);
    std::string t = b;
    if (kind == "TPMS") t += " – Reifendruck: nur wenn das Auto fährt";
    else if (kind == "Remote") t += " – Taster/Fernbedienung: nur bei Betätigung";
    else if (s >= 10 && s <= 90) t += " – typisch für Thermometer und Wetterstationen";
    else if (s > 90 && s <= 900) t += " – typisch für Zähler und Energiemonitore";
    return t;
}

}  // namespace sw::sensorlog
