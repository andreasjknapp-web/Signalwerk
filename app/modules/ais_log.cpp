// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk Paket 10c: see ais_log.h.
#include "ais_log.h"
#include "core/http.h"
#include "core/json_lite.h"
#include "decoder_util.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <map>
#include <mutex>
#include <sstream>

namespace sw {
std::string appDataDir();
}

namespace sw::aislog {

namespace {
std::mutex mu;
std::string dirOverride;
float flowDeg = 0;
bool homeOn = false;
double homeLat = 0, homeLon = 0;
std::map<uint32_t, Visit> open;
std::map<uint32_t, Ship> shipList;
bool shipsLoaded = false, shipsDirty = false;
int64_t lastSave = 0;

std::string clean(std::string s) { for (char& c : s) if (c == '\t' || c == '\n' || c == '\r') c = ' '; return s; }
std::string monthName(int64_t t) {
    const std::time_t tt = (std::time_t)t;
    std::tm g{};
#ifdef _WIN32
    gmtime_s(&g, &tt);
#else
    gmtime_r(&tt, &g);
#endif
    char b[16]; std::strftime(b, sizeof b, "%Y-%m", &g);
    return b;
}
double distKm(double la1, double lo1, double la2, double lo2) {
    const double r = 6371.0, k = 3.14159265358979323846 / 180;
    const double a = std::sin((la2 - la1) * k / 2), b = std::sin((lo2 - lo1) * k / 2);
    const double h = a * a + std::cos(la1 * k) * std::cos(la2 * k) * b * b;
    return 2 * r * std::asin(std::min(1.0, std::sqrt(h)));
}
std::string shipsPath() { return pathUtf8(utf8Path(dir()) / "schiffe.tsv"); }
void loadShips() {
    if (shipsLoaded) return;
    shipsLoaded = true;
    FILE* f = openUtf8(shipsPath(), "rb");
    if (!f) return;
    char ln[1024];
    while (std::fgets(ln, sizeof ln, f)) {
        if (ln[0] == '#') continue;
        std::vector<std::string> c;
        std::stringstream ss(ln);
        std::string x;
        while (std::getline(ss, x, '\t')) c.push_back(x);
        if (c.size() < 7) continue;
        Ship s;
        s.mmsi = (uint32_t)std::strtoul(c[0].c_str(), nullptr, 10); s.name = c[1]; s.type = c[2];
        s.first = std::atoll(c[3].c_str()); s.last = std::atoll(c[4].c_str()); s.visits = (uint32_t)std::atoi(c[5].c_str()); s.lengthM = (float)std::atof(c[6].c_str());
        if (s.mmsi) shipList[s.mmsi] = s;
    }
    std::fclose(f);
}
void saveShips() {
    std::error_code ec;
    fs::create_directories(utf8Path(dir()), ec);
    const std::string tmp = shipsPath() + ".neu";
    FILE* f = openUtf8(tmp, "wb");
    if (!f) return;
    std::fputs("# Signalwerk Schiffe: MMSI, Name, Art, erstes Mal, letztes Mal, Besuche, Länge m\n", f);
    for (const auto& kv : shipList) {
        const Ship& s = kv.second;
        std::fprintf(f, "%u\t%s\t%s\t%lld\t%lld\t%u\t%.1f\n", s.mmsi, clean(s.name).c_str(), clean(s.type).c_str(), (long long)s.first, (long long)s.last, s.visits, s.lengthM);
    }
    std::fclose(f);
    fs::rename(utf8Path(tmp), utf8Path(shipsPath()), ec);
    shipsDirty = false;
}
void writeVisit(const Visit& v) {
    std::error_code ec;
    fs::create_directories(utf8Path(dir()), ec);
    FILE* f = openUtf8(pathUtf8(utf8Path(dir()) / ("besuche_" + monthName(v.start) + ".tsv")), "ab");
    if (!f) return;
    std::fprintf(f, "%u\t%lld\t%lld\t%s\t%s\t%.1f\t%.2f\t%.1f\t%d\t%d\t%d\t%.2f\n", v.mmsi, (long long)v.start, (long long)v.end, clean(v.name).c_str(), clean(v.type).c_str(),
                 v.lengthM, v.draughtM, v.maxSogKn, v.loaded, v.cones, v.dir, v.minDistKm);
    std::fclose(f);
}
void close(Visit& v) {
    v.dir = v.dirSum > 1.5f ? 1 : v.dirSum < -1.5f ? -1 : 0;
    writeVisit(v);
    loadShips();
    Ship& s = shipList[v.mmsi];
    s.mmsi = v.mmsi;
    if (!v.name.empty()) s.name = v.name;
    if (!v.type.empty()) s.type = v.type;
    if (!s.first || v.start < s.first) s.first = v.start;
    s.last = std::max(s.last, v.end);
    s.visits++;
    if (v.lengthM > 0) s.lengthM = v.lengthM;
    shipsDirty = true;
}
}  // namespace

void setDir(const std::string& d) { std::lock_guard<std::mutex> lk(mu); if (shipsDirty) saveShips(); dirOverride = d; shipList.clear(); shipsLoaded = false; open.clear(); }
std::string dir() { return dirOverride.empty() ? pathUtf8(utf8Path(sw::appDataDir()) / "Schiffe") : dirOverride; }
void setFlow(float deg) { std::lock_guard<std::mutex> lk(mu); flowDeg = deg; }
void setHome(bool on, double lat, double lon) { std::lock_guard<std::mutex> lk(mu); homeOn = on; homeLat = lat; homeLon = lon; }

int directionOf(float cog, float flow) {
    const double d = std::cos((cog - flow) * 3.14159265358979323846 / 180.0);
    return d > 0.5 ? -1 : d < -0.5 ? 1 : 0;   // with the flow: downstream (zu Tal)
}

void update(int64_t now, const Obs& o) {
    if (!o.mmsi) return;
    std::lock_guard<std::mutex> lk(mu);
    auto it = open.find(o.mmsi);
    if (it == open.end()) { Visit v; v.mmsi = o.mmsi; v.start = now; it = open.emplace(o.mmsi, v).first; }
    Visit& v = it->second;
    v.end = now;
    if (!o.name.empty()) v.name = o.name;
    if (!o.type.empty()) v.type = o.type;
    if (o.lengthM > 0) v.lengthM = o.lengthM;
    if (o.draughtM > 0) v.draughtM = o.draughtM;
    if (o.sogKn >= 0) v.maxSogKn = std::max(v.maxSogKn, o.sogKn);
    if (o.loaded >= 0) v.loaded = o.loaded;
    if (o.cones >= 0) v.cones = o.cones;
    if (o.sogKn >= 1.0f && o.cogDeg >= 0) v.dirSum += (float)directionOf(o.cogDeg, flowDeg);
    v.dir = v.dirSum > 1.5f ? 1 : v.dirSum < -1.5f ? -1 : 0;
    if (homeOn && o.hasPos) {
        const float d = (float)distKm(homeLat, homeLon, o.lat, o.lon);
        if (v.minDistKm < 0 || d < v.minDistKm) v.minDistKm = d;
    }
}
void tick(int64_t now) {
    std::lock_guard<std::mutex> lk(mu);
    for (auto it = open.begin(); it != open.end();) {
        if (now - it->second.end > 1200) { close(it->second); it = open.erase(it); }
        else ++it;
    }
    if (shipsDirty && now - lastSave > 60) { lastSave = now; saveShips(); }
}
void closeAll(int64_t now) {
    std::lock_guard<std::mutex> lk(mu);
    (void)now;
    for (auto& kv : open) close(kv.second);
    open.clear();
    if (shipsDirty) saveShips();
}
std::vector<Visit> openVisits() { std::lock_guard<std::mutex> lk(mu); std::vector<Visit> v; for (auto& kv : open) v.push_back(kv.second); return v; }
std::vector<Ship> ships() { std::lock_guard<std::mutex> lk(mu); loadShips(); std::vector<Ship> v; for (auto& kv : shipList) v.push_back(kv.second); return v; }

std::vector<Visit> visits(int64_t from, int64_t to) {
    std::vector<Visit> out;
    std::error_code ec;
    std::vector<std::string> files;
    for (fs::directory_iterator it(utf8Path(dir()), ec), end; !ec && it != end; it.increment(ec)) {
        const std::string n = pathUtf8(it->path().filename());
        if (n.rfind("besuche_", 0) == 0) files.push_back(pathUtf8(it->path()));
    }
    for (const std::string& p : files) {
        FILE* f = openUtf8(p, "rb");
        if (!f) continue;
        char ln[1024];
        while (std::fgets(ln, sizeof ln, f)) {
            std::vector<std::string> c;
            std::stringstream ss(ln);
            std::string x;
            while (std::getline(ss, x, '\t')) c.push_back(x);
            if (c.size() < 12) continue;
            Visit v;
            v.mmsi = (uint32_t)std::strtoul(c[0].c_str(), nullptr, 10); v.start = std::atoll(c[1].c_str()); v.end = std::atoll(c[2].c_str());
            v.name = c[3]; v.type = c[4]; v.lengthM = (float)std::atof(c[5].c_str()); v.draughtM = (float)std::atof(c[6].c_str()); v.maxSogKn = (float)std::atof(c[7].c_str());
            v.loaded = std::atoi(c[8].c_str()); v.cones = std::atoi(c[9].c_str()); v.dir = std::atoi(c[10].c_str()); v.minDistKm = (float)std::atof(c[11].c_str());
            if (v.end >= from && v.start <= to) out.push_back(v);
        }
        std::fclose(f);
    }
    for (const Visit& v : openVisits()) if (v.end >= from && v.start <= to) out.push_back(v);
    std::sort(out.begin(), out.end(), [](const Visit& a, const Visit& b) { return a.start > b.start; });
    return out;
}

Report report(const std::vector<Visit>& vs) {
    Report r;
    std::map<uint32_t, std::pair<std::string, int>> per;
    for (const Visit& v : vs) {
        r.visits++;
        if (v.dir == 1) r.up++; else if (v.dir == -1) r.down++;
        if (v.loaded == 1) r.loaded++; else if (v.loaded == 0) r.empty++;
        if (v.cones > 0 && v.cones <= 3) r.hazard++;
        const std::time_t tt = (std::time_t)v.start;
        std::tm l{};
#ifdef _WIN32
        localtime_s(&l, &tt);
#else
        localtime_r(&tt, &l);
#endif
        r.hours[(size_t)l.tm_hour]++;
        r.weekdays[(size_t)((l.tm_wday + 6) % 7)]++;
        auto& p = per[v.mmsi];
        if (!v.name.empty()) p.first = v.name;
        p.second++;
        if (v.lengthM > r.longest.lengthM) r.longest = v;
        if (v.draughtM > r.deepest.draughtM) r.deepest = v;
        if (v.maxSogKn > r.fastest.maxSogKn && v.maxSogKn < 40) r.fastest = v;   // over 40 kn: a bad report
    }
    r.ships = (int)per.size();
    for (const auto& kv : per) r.regulars.push_back({(kv.second.first.empty() ? std::string("MMSI ") : kv.second.first + " · ") + std::to_string(kv.first), kv.second.second});
    std::sort(r.regulars.begin(), r.regulars.end(), [](const auto& a, const auto& b) { return a.second > b.second; });
    if (r.regulars.size() > 10) r.regulars.resize(10);
    return r;
}

std::string eriDe(int c) {
    switch (c) {
    case 8000: return "Binnenschiff, Art unbekannt"; case 8010: return "Motorgüterschiff"; case 8020: return "Motortankschiff";
    case 8021: return "Motortankschiff, Flüssiggut Typ N"; case 8022: return "Motortankschiff, Flüssiggut Typ C"; case 8023: return "Motortankschiff, Trockengut";
    case 8030: return "Containerschiff"; case 8040: return "Gastankschiff"; case 8050: return "Motorgüterschiff als Schlepper"; case 8060: return "Motortankschiff als Schlepper";
    case 8070: return "Motorgüterschiff mit Längsseitsverband"; case 8080: return "Motorgüterschiff mit Tankschiff"; case 8090: return "Motorgüterschiff schiebt Güterschiffe";
    case 8100: return "Motorgüterschiff schiebt Tankschiff"; case 8440: return "Fahrgastschiff"; case 8441: return "Fähre"; case 8442: return "Rotkreuzschiff";
    case 8443: return "Kabinenschiff"; case 8444: return "Fahrgastschiff ohne Kabinen"; case 8450: return "Dienstschiff (Polizei, Hafen)"; case 8460: return "Arbeitsschiff";
    case 8470: return "geschlepptes Objekt"; case 8480: return "Fischereifahrzeug"; case 8490: return "Bunkerschiff"; case 8500: return "Tankleichter, Chemikalien";
    case 8510: return "Objekt"; default: return "";
    }
}

// ---------------------------------------------------------------- PEGELONLINE
bool parseGauges(const std::string& text, std::vector<Gauge>& out) {
    json::Value v;
    if (!json::parse(text, v) || v.kind != json::Value::Arr) return false;
    out.clear();
    for (const json::Value& st : v.arr) {
        Gauge g;
        g.uuid = st.s("uuid"); g.name = st.s("shortname"); g.km = st.n("km"); g.lat = st.n("latitude"); g.lon = st.n("longitude");
        if (const json::Value* ts = st.get("timeseries"))
            for (const json::Value& t : ts->arr) {
                if (t.s("shortname") != "W") continue;
                if (const json::Value* m = t.get("currentMeasurement")) { g.levelCm = m->n("value", -1); g.time = m->s("timestamp"); }
            }
        if (!g.uuid.empty()) out.push_back(g);
    }
    std::sort(out.begin(), out.end(), [](const Gauge& a, const Gauge& b) { return a.km < b.km; });
    return !out.empty();
}
bool fetchGauges(std::vector<Gauge>& out, std::string& err) {
    std::vector<unsigned char> body;
    const int st = httpGet("https://www.pegelonline.wsv.de/webservices/rest-api/v2/stations.json?waters=RHEIN&includeTimeseries=true&includeCurrentMeasurement=true", body, 2u << 20, 15000);
    if (st != 200) { err = st == 0 ? "keine Verbindung zu PEGELONLINE" : "PEGELONLINE antwortet " + std::to_string(st); return false; }
    if (!parseGauges(std::string(body.begin(), body.end()), out)) { err = "Antwort von PEGELONLINE nicht lesbar"; return false; }
    return true;
}
bool fetchTrend(const std::string& uuid, int& cmPerHour, std::string& err) {
    std::vector<unsigned char> body;
    const int st = httpGet("https://www.pegelonline.wsv.de/webservices/rest-api/v2/stations/" + uuid + "/W/measurements.json?start=PT3H", body, 1u << 20, 15000);
    if (st != 200) { err = "Verlauf nicht abrufbar"; return false; }
    json::Value v;
    if (!json::parse(std::string(body.begin(), body.end()), v) || v.kind != json::Value::Arr || v.arr.size() < 2) { err = "Verlauf nicht lesbar"; return false; }
    const double first = v.arr.front().n("value"), last = v.arr.back().n("value");
    const double hours = std::max(0.5, (double)(v.arr.size() - 1) * 15.0 / 60.0);   // one value per 15 minutes
    cmPerHour = (int)std::lround((last - first) / hours);
    return true;
}

}  // namespace sw::aislog
