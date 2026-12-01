// SPDX-License-Identifier: GPL-3.0-or-later
#include "adsb_stats.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <ctime>
#include <map>
#include <set>
#include <unordered_map>

namespace sw::adsbx {

double distanceKm(double lat1, double lon1, double lat2, double lon2) {
    const double r = 3.14159265358979 / 180, dl = (lat2 - lat1) * r, dn = (lon2 - lon1) * r;
    const double a = std::sin(dl / 2) * std::sin(dl / 2) + std::cos(lat1 * r) * std::cos(lat2 * r) * std::sin(dn / 2) * std::sin(dn / 2);
    return 6371.0 * 2 * std::atan2(std::sqrt(a), std::sqrt(1 - a));
}
double bearingDeg(double lat1, double lon1, double lat2, double lon2) {
    const double r = 3.14159265358979 / 180, y = std::sin((lon2 - lon1) * r) * std::cos(lat2 * r);
    const double x = std::cos(lat1 * r) * std::sin(lat2 * r) - std::sin(lat1 * r) * std::cos(lat2 * r) * std::cos((lon2 - lon1) * r);
    return std::fmod(std::atan2(y, x) / r + 360.0, 360.0);
}
int altBand(int32_t ft) {
    if (ft <= kHistGround) return 0;
    const double m = ft * 0.3048;
    return m < 3000 ? 0 : m < 6000 ? 1 : m < 9000 ? 2 : m < 12000 ? 3 : 4;
}

std::string airlineName(const std::string& cs) {
    if (cs.size() < 4 || !std::isalpha((unsigned char)cs[0]) || !std::isalpha((unsigned char)cs[1]) || !std::isalpha((unsigned char)cs[2]) || !std::isdigit((unsigned char)cs[3])) return {};
    static const std::map<std::string, const char*> m = {
        {"DLH", "Lufthansa"}, {"CLH", "Lufthansa CityLine"}, {"LHX", "Lufthansa City Airlines"}, {"GEC", "Lufthansa Cargo"}, {"EWG", "Eurowings"}, {"EDW", "Edelweiss"},
        {"CFG", "Condor"}, {"TUI", "TUIfly"}, {"DCS", "DC Aviation"}, {"SWR", "Swiss"}, {"AUA", "Austrian"}, {"BEL", "Brussels Airlines"}, {"DLA", "Air Dolomiti"},
        {"RYR", "Ryanair"}, {"RUK", "Ryanair UK"}, {"LDM", "Lauda Europe"}, {"MAY", "Malta Air"}, {"EZY", "easyJet"}, {"EJU", "easyJet Europe"}, {"EZS", "easyJet Switzerland"},
        {"WZZ", "Wizz Air"}, {"WMT", "Wizz Air Malta"}, {"VLG", "Vueling"}, {"IBE", "Iberia"}, {"AEA", "Air Europa"}, {"TAP", "TAP Air Portugal"}, {"AFR", "Air France"},
        {"KLM", "KLM"}, {"TRA", "Transavia"}, {"TVF", "Transavia France"}, {"BAW", "British Airways"}, {"SHT", "British Airways Shuttle"}, {"VIR", "Virgin Atlantic"},
        {"EIN", "Aer Lingus"}, {"SAS", "SAS"}, {"FIN", "Finnair"}, {"NOZ", "Norwegian"}, {"NSZ", "Norwegian Sweden"}, {"LOT", "LOT"}, {"CSA", "Czech Airlines"},
        {"SXS", "SunExpress"}, {"THY", "Turkish Airlines"}, {"PGT", "Pegasus"}, {"AEE", "Aegean"}, {"ITY", "ITA Airways"}, {"ROT", "Tarom"}, {"BTI", "airBaltic"},
        {"UAE", "Emirates"}, {"QTR", "Qatar Airways"}, {"ETD", "Etihad"}, {"SVA", "Saudia"}, {"ELY", "El Al"}, {"MSR", "EgyptAir"}, {"RJA", "Royal Jordanian"},
        {"UAL", "United"}, {"DAL", "Delta"}, {"AAL", "American"}, {"ACA", "Air Canada"}, {"CCA", "Air China"}, {"CES", "China Eastern"}, {"CSN", "China Southern"},
        {"CPA", "Cathay Pacific"}, {"SIA", "Singapore Airlines"}, {"AIC", "Air India"}, {"KAL", "Korean Air"}, {"JAL", "Japan Airlines"}, {"ANA", "All Nippon"},
        {"ETH", "Ethiopian"}, {"BCS", "DHL (EAT Leipzig)"}, {"DHK", "DHL Air"}, {"BOX", "AeroLogic"}, {"UPS", "UPS"}, {"FDX", "FedEx"}, {"CLX", "Cargolux"},
        {"ABR", "ASL Airlines Ireland"}, {"GAF", "Luftwaffe"}, {"GAM", "Heer"}, {"GNY", "Marine"}, {"RCH", "US Air Force (Reach)"},
        {"CHX", "ADAC Luftrettung"}, {"DRF", "DRF Luftrettung"}, {"BPO", "Bundespolizei"}, {"FCK", "Flight Calibration"}, {"NJE", "NetJets Europe"},
        {"JFA", "Jetfly"}, {"VJT", "VistaJet"}, {"GXL", "XLAir"}, {"ENT", "Enter Air"}, {"TVS", "Smartwings"}};
    const auto it = m.find(cs.substr(0, 3));
    return it != m.end() ? it->second : std::string();
}

namespace {
uint32_t localMidnight(uint32_t t) {
    std::time_t tt = (std::time_t)t;
    std::tm l = *std::localtime(&tt);
    l.tm_hour = 0; l.tm_min = 0; l.tm_sec = 0; l.tm_isdst = -1;
    return (uint32_t)std::mktime(&l);
}
int localHour(uint32_t t) { std::time_t tt = (std::time_t)t; return std::localtime(&tt)->tm_hour; }

std::vector<TopEntry> top(const std::unordered_map<std::string, TopEntry>& m, size_t n) {
    std::vector<TopEntry> v;
    for (auto& [k, e] : m) v.push_back(e);
    std::sort(v.begin(), v.end(), [](const TopEntry& a, const TopEntry& b) { return a.n != b.n ? a.n > b.n : a.label < b.label; });
    if (v.size() > n) v.resize(n);
    return v;
}

void antenna(const std::function<void(const std::function<void(const HistRec&)>&)>& each, const ReportInput& in, float (&sec)[kSectors], float (&band)[kBands][kSectors],
             Report* r, size_t& count) {
    if (!each) return;
    each([&](const HistRec& p) {
        count++;
        if (!in.haveRef) return;
        const double d = distanceKm(in.refLat, in.refLon, p.lat, p.lon);
        if (d > 700) return;   // a wrong position
        const int s = std::clamp((int)(bearingDeg(in.refLat, in.refLon, p.lat, p.lon) / 10.0), 0, kSectors - 1);
        sec[s] = std::max(sec[s], (float)d);
        const int b = altBand(p.alt);
        band[b][s] = std::max(band[b][s], (float)d);
        if (r && p.level10 > -990) {   // signal over distance
            const float db = p.level10 / 10.f;
            const int di = std::clamp((int)(d / 10.0), 0, kDistBins - 1), li = std::clamp((int)(db + 50.f), 0, kLevelBins - 1);
            r->scatter[(size_t)di * kLevelBins + li]++;
            r->meanDb[(size_t)di] += db;
            r->meanN[(size_t)di]++;
        }
    });
}
}  // namespace

Report makeReport(const ReportInput& in) {
    Report r;
    r.from = in.from; r.to = in.to;
    r.visits = (int)in.visits.size();
    r.haveRef = in.haveRef;
    // one row per aircraft
    std::unordered_map<uint32_t, LogRow> rows;
    for (const Visit& v : in.visits) {
        LogRow& L = rows[v.icao];
        if (!L.icao) { L.icao = v.icao; L.first = v.first; }
        L.first = std::min(L.first, v.first);
        L.last = std::max(L.last, v.last);
        L.visits++;
        if (v.call[0]) L.call = std::string(v.call, strnlen(v.call, sizeof v.call));
        if (v.minKm >= 0) L.minKm = L.minKm < 0 ? v.minKm : std::min(L.minKm, v.minKm);
        L.maxAlt = std::max(L.maxAlt, v.maxAlt);
        L.bestDb = std::max(L.bestDb, v.bestDb);
        if (v.maxKm > r.farKm) { r.farKm = v.maxKm; r.farT = v.last; r.farWho = v.icao ? std::to_string(v.icao) : ""; }
        if (v.maxAlt > r.highFt) { r.highFt = v.maxAlt; r.highT = v.last; r.highWho = std::to_string(v.icao); }
    }
    std::unordered_map<std::string, TopEntry> types, owners, airlines, countries;
    for (auto& [icao, L] : rows) {
        DbInfo d;
        const bool known = (icao & 0x1000000) == 0 && in.lookup && in.lookup(icao, d);
        if (known) { L.reg = d.reg; L.type = d.type; L.desc = d.desc; L.owner = d.owner; }
        if (in.country) in.country(icao & 0xFFFFFF, L.iso, L.country);
        L.mil = isMilitary(icao, known ? &d : nullptr);
        if (!L.type.empty()) { auto& e = types[L.type]; e.label = L.type + (L.desc.empty() ? "" : "  " + L.desc); e.n++; }
        if (!L.owner.empty()) { auto& e = owners[L.owner]; e.label = L.owner; e.n++; }
        // the airline by the ICAO code at the start of the callsign ("DLH4AB"); registrations as callsigns ("DEABC") are left out
        const bool code = L.call.size() >= 4 && std::isalpha((unsigned char)L.call[0]) && std::isalpha((unsigned char)L.call[1]) && std::isalpha((unsigned char)L.call[2]) &&
                          std::isdigit((unsigned char)L.call[3]);
        if (code) {
            const std::string key = L.call.substr(0, 3), al = airlineName(L.call);
            auto& e = airlines[key];
            e.label = al.empty() ? key : al + " (" + key + ")";
            e.n++;
        }
        if (!L.country.empty()) { auto& e = countries[L.iso.empty() ? L.country : L.iso]; e.label = L.country; e.iso = L.iso; e.n++; }
        if (L.mil) { r.military++; r.militaryRows.push_back(L); }
    }
    r.types = top(types, 25); r.owners = top(owners, 25); r.airlines = top(airlines, 25); r.countries = top(countries, 40);
    // who the records are
    auto who = [&](const std::string& icaoStr) {
        if (icaoStr.empty()) return std::string();
        const uint32_t ic = (uint32_t)std::stoul(icaoStr);
        const LogRow& L = rows[ic];
        char hx[8]; std::snprintf(hx, sizeof hx, "%06X", ic & 0xFFFFFF);
        return !L.call.empty() ? L.call + (L.type.empty() ? "" : " (" + L.type + ")") : !L.reg.empty() ? L.reg : std::string(hx);
    };
    r.farWho = who(r.farWho);
    r.highWho = who(r.highWho);
    // new: first heard ever inside the range
    for (auto& [icao, L] : rows) {
        auto it = std::lower_bound(in.firstSeen.begin(), in.firstSeen.end(), std::make_pair(icao, 0u));
        if (it != in.firstSeen.end() && it->first == icao && it->second >= in.from && it->second <= in.to) r.newRows.push_back(L);
    }
    r.newCount = (int)r.newRows.size();
    std::sort(r.newRows.begin(), r.newRows.end(), [](const LogRow& a, const LogRow& b) { return a.first > b.first; });
    std::sort(r.militaryRows.begin(), r.militaryRows.end(), [](const LogRow& a, const LogRow& b) { return a.last > b.last; });
    for (auto& [k, L] : rows) r.log.push_back(L);
    std::sort(r.log.begin(), r.log.end(), [](const LogRow& a, const LogRow& b) { return a.last > b.last; });
    r.aircraft = (int)rows.size();
    // per day and per hour of the day: distinct aircraft
    std::map<uint32_t, std::set<uint32_t>> day;
    std::map<std::pair<uint32_t, int>, std::set<uint32_t>> hour;
    for (const Visit& v : in.visits) {
        const uint32_t a = std::max(v.first, in.from), b = std::min(v.last, in.to);
        for (uint32_t t = a - a % 3600; t <= b; t += 3600) {
            const uint32_t tt = std::max(t, a);
            day[localMidnight(tt)].insert(v.icao);
            hour[{localMidnight(tt), localHour(tt)}].insert(v.icao);
        }
    }
    for (auto& [d, s] : day) {
        r.perDay.push_back({d, (int)s.size()});
        if ((int)s.size() > r.busiestDayN) { r.busiestDayN = (int)s.size(); r.busiestDay = d; }
    }
    const float nDays = std::max<size_t>(1, day.size());
    for (auto& [k, s] : hour) r.perHour[(size_t)k.second] += (float)s.size() / nDays;
    // the antenna
    antenna(in.eachRec, in, r.sector[0], r.band[0], &r, r.positions);
    if (in.haveRef) antenna(in.eachRecBefore, in, r.sector[1], r.band[1], nullptr, r.posBefore);
    for (int i = 0; i < kDistBins; i++) if (r.meanN[(size_t)i]) r.meanDb[(size_t)i] /= (float)r.meanN[(size_t)i];
    return r;
}

}  // namespace sw::adsbx
