// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk Paket 10b: see ism_netin.h.
#include "../net/netcompat.h"   // first: winsock2.h before anything brings windows.h
#include "dect2/ism/ism_netin.h"
#include "dect2/adsb/adsb_feedin.h"   // adsbHostIsLan, adsbSplitHostPort
#include "../net/tcp_client.h"
#include "dect2/common/thread_name.h"
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <mutex>
#include <thread>

namespace dect2 {

namespace {
// a small reader for one flat JSON object: strings, numbers, true/false/null; nested arrays and objects are skipped
struct JVal { std::string key, s; double n = 0; int kind = 0; };   // kind 1 string, 2 number, 3 bool, 4 null
bool parseFlat(const std::string& t, std::vector<JVal>& out) {
    size_t i = 0;
    auto ws = [&] { while (i < t.size() && (t[i] == ' ' || t[i] == '\t' || t[i] == '\r' || t[i] == '\n')) i++; };
    auto str = [&](std::string& s) -> bool {
        if (i >= t.size() || t[i] != '"') return false;
        i++;
        while (i < t.size() && t[i] != '"') {
            if (t[i] == '\\' && i + 1 < t.size()) {
                const char c = t[++i];
                if (c == 'n') s += '\n'; else if (c == 't') s += '\t';
                else if (c == 'u' && i + 4 < t.size()) {   // \uXXXX: as UTF-8
                    const unsigned cp = (unsigned)std::strtoul(t.substr(i + 1, 4).c_str(), nullptr, 16);
                    if (cp < 0x80) s += (char)cp;
                    else if (cp < 0x800) { s += (char)(0xC0 | (cp >> 6)); s += (char)(0x80 | (cp & 63)); }
                    else { s += (char)(0xE0 | (cp >> 12)); s += (char)(0x80 | ((cp >> 6) & 63)); s += (char)(0x80 | (cp & 63)); }
                    i += 4;
                } else s += c;
                i++;
            } else s += t[i++];
        }
        if (i >= t.size()) return false;
        i++;
        return true;
    };
    ws();
    if (i >= t.size() || t[i] != '{') return false;
    i++;
    for (;;) {
        ws();
        if (i < t.size() && t[i] == '}') return true;
        JVal v;
        if (!str(v.key)) return false;
        ws();
        if (i >= t.size() || t[i] != ':') return false;
        i++;
        ws();
        if (i >= t.size()) return false;
        const char c = t[i];
        if (c == '"') { if (!str(v.s)) return false; v.kind = 1; }
        else if (c == '[' || c == '{') {   // skip, with nesting and strings inside
            int depth = 0;
            while (i < t.size()) {
                if (t[i] == '"') { std::string dummy; if (!str(dummy)) return false; continue; }
                if (t[i] == '[' || t[i] == '{') depth++;
                else if (t[i] == ']' || t[i] == '}') { depth--; if (depth == 0) { i++; break; } }
                i++;
            }
            v.kind = 0;
        } else if (t.compare(i, 4, "true") == 0) { v.kind = 3; v.n = 1; i += 4; }
        else if (t.compare(i, 5, "false") == 0) { v.kind = 3; v.n = 0; i += 5; }
        else if (t.compare(i, 4, "null") == 0) { v.kind = 4; i += 4; }
        else {
            char* e = nullptr;
            v.n = std::strtod(t.c_str() + i, &e);
            if (!e || e == t.c_str() + i) return false;
            i = (size_t)(e - t.c_str());
            v.kind = 2;
        }
        if (v.kind) out.push_back(std::move(v));
        ws();
        if (i < t.size() && t[i] == ',') { i++; continue; }
        if (i < t.size() && t[i] == '}') return true;
        return false;
    }
}
std::string numText(double v) {
    char b[32];
    if (v == std::floor(v) && std::fabs(v) < 1e15) std::snprintf(b, sizeof b, "%.0f", v);
    else std::snprintf(b, sizeof b, "%g", v);
    return b;
}
// rtl_433 keys -> a German name, unit and decimals; meta keys are not fields
struct KeyDe { const char* key; const char* name; const char* unit; int dec; double mul; };
const KeyDe kKeys[] = {
    {"temperature_C", "Temperatur", "°C", 1, 1}, {"temperature_F", "Temperatur", "°C", 1, -1}, {"temperature_1_C", "Temperatur 1", "°C", 1, 1},
    {"temperature_2_C", "Temperatur 2", "°C", 1, 1}, {"humidity", "Feuchte", "%", 0, 1}, {"moisture", "Bodenfeuchte", "%", 0, 1},
    {"pressure_kPa", "Druck", "kPa", 0, 1}, {"pressure_hPa", "Luftdruck", "hPa", 1, 1}, {"pressure_PSI", "Druck", "kPa", 0, 6.894757},
    {"wind_avg_km_h", "Wind", "km/h", 1, 1}, {"wind_avg_m_s", "Wind", "km/h", 1, 3.6}, {"wind_max_km_h", "Böen", "km/h", 1, 1},
    {"wind_max_m_s", "Böen", "km/h", 1, 3.6}, {"wind_dir_deg", "Windrichtung", "°", 0, 1}, {"rain_mm", "Regen", "mm", 1, 1},
    {"rain_rate_mm_h", "Regenrate", "mm/h", 1, 1}, {"uv", "UV-Index", "", 1, 1}, {"uvi", "UV-Index", "", 1, 1}, {"light_lux", "Helligkeit", "lx", 0, 1},
    {"power_W", "Leistung", "W", 0, 1}, {"power0_W", "Leistung", "W", 0, 1}, {"energy_kWh", "Energie", "kWh", 2, 1}, {"current_A", "Strom", "A", 2, 1},
    {"voltage_V", "Spannung", "V", 1, 1}, {"battery_V", "Batterie", "V", 2, 1}, {"battery_mV", "Batterie", "V", 2, 0.001},
    {"depth_cm", "Tiefe", "cm", 0, 1}, {"co2_ppm", "CO₂", "ppm", 0, 1}, {"pm2_5_ug_m3", "Feinstaub 2,5", "µg/m³", 0, 1}, {"pm10_ug_m3", "Feinstaub 10", "µg/m³", 0, 1},
};
const char* const kMeta[] = {"time", "model", "id", "channel", "rssi", "snr", "noise", "freq", "freq1", "freq2", "mic", "protocol", "mod", "type", "battery_ok", "subtype", "sequence_num"};
}  // namespace

bool ismParseRtl433Json(const std::string& line, IsmNetReading& r) {
    std::vector<JVal> v;
    if (!parseFlat(line, v)) return false;
    r = IsmNetReading();
    for (const JVal& x : v) {
        const std::string val = x.kind == 1 ? x.s : numText(x.n);
        if (x.key == "model") r.model = val;
        else if (x.key == "id") r.id = val;
        else if (x.key == "channel") r.channel = val;
        else if (x.key == "type") r.type = val;
        else if (x.key == "battery_ok") r.battery = x.n > 0.5 ? 1 : 0;
        else if (x.key == "rssi" && x.kind == 2) r.rssiDb = (float)x.n;
        else if (x.key == "snr" && x.kind == 2) r.snrDb = (float)x.n;
        else if (x.key == "noise" && x.kind == 2) r.noiseDb = (float)x.n;
        else if (x.key == "freq" && x.kind == 2) r.freqHz = x.n > 1e5 ? x.n : x.n * 1e6;   // rtl_433 gives MHz
        else if (x.key == "time") {
            if (x.kind == 2) r.wall = (int64_t)x.n;
            else if (!x.s.empty() && x.s.find_first_not_of("0123456789.") == std::string::npos) r.wall = (int64_t)std::atof(x.s.c_str());   // -M time:unix gives "1796137948"
            else {   // "2026-12-01 14:03:22" (UTC with -M time:utc, else local – taken as given)
                std::tm g{};
                if (std::sscanf(x.s.c_str(), "%d-%d-%d %d:%d:%d", &g.tm_year, &g.tm_mon, &g.tm_mday, &g.tm_hour, &g.tm_min, &g.tm_sec) == 6) {
                    g.tm_year -= 1900; g.tm_mon -= 1;
#ifdef _WIN32
                    r.wall = (int64_t)_mkgmtime(&g);
#else
                    r.wall = (int64_t)timegm(&g);
#endif
                }
            }
        } else {
            bool meta = false;
            for (const char* m : kMeta) if (x.key == m) meta = true;
            if (meta || x.kind == 4) continue;
            IsmNetField f;
            f.key = x.key;
            const KeyDe* k = nullptr;
            for (const KeyDe& kk : kKeys) if (x.key == kk.key) k = &kk;
            if (k && x.kind == 2) {
                f.name = k->name; f.unit = k->unit; f.decimals = k->dec;
                f.value = k->mul < 0 ? (x.n - 32.0) * 5.0 / 9.0 : x.n * k->mul;
            } else if (x.kind == 2 || x.kind == 3) { f.name = x.key; f.value = x.n; f.decimals = x.n == std::floor(x.n) ? 0 : 2; }
            else { f.name = x.key; f.text = x.s; }
            r.fields.push_back(std::move(f));
        }
    }
    if (r.model.empty()) return false;
    if (r.wall == 0) r.wall = (int64_t)std::time(nullptr);
    return true;
}

// ---------------------------------------------------------------- the connections

struct IsmNetIn::Impl {
    struct Src {
        std::string spec, host;
        int port = 0;
        std::atomic<bool> stop{false};
        std::atomic<int> state{0};
        std::atomic<uint64_t> lines{0};
        std::mutex mu;
        std::string error;
        std::thread th;
    };
    mutable std::mutex mu;
    std::vector<std::unique_ptr<Src>> src;
    std::function<void(const IsmNetReading&)> cb;

    void run(Src* s, int id) {
        std::string text;
        while (!s->stop) {
            std::string err;
            sock_t k = tcpConnect(s->host, s->port, 4000, err);
            if (k == kBadSock) {
                { std::lock_guard<std::mutex> lk(s->mu); s->error = err; }
                s->state = 0;
                for (int i = 0; i < 30 && !s->stop; i++) std::this_thread::sleep_for(std::chrono::milliseconds(100));
                continue;
            }
            sockRecvTimeout(k, 500);
            { std::lock_guard<std::mutex> lk(s->mu); s->error.clear(); }
            s->state = 1;
            text.clear();
            char buf[4096];
            while (!s->stop) {
                const long long n = sockRecv(k, buf, sizeof buf);
                if (n == 0) break;
                if (n < 0) {
#ifdef _WIN32
                    if (WSAGetLastError() == WSAETIMEDOUT) continue;
#else
                    if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) continue;
#endif
                    break;
                }
                text.append(buf, (size_t)n);
                if (text.size() > 1 << 20) text.clear();
                size_t a = 0, b;
                while ((b = text.find('\n', a)) != std::string::npos) {
                    const std::string line = text.substr(a, b - a);
                    a = b + 1;
                    IsmNetReading r;
                    if (ismParseRtl433Json(line, r)) {
                        s->lines++;
                        r.source = id;
                        std::function<void(const IsmNetReading&)> f;
                        { std::lock_guard<std::mutex> lk(mu); f = cb; }
                        if (f) f(r);
                    }
                }
                text.erase(0, a);
            }
            sockClose(k);
            s->state = 0;
            { std::lock_guard<std::mutex> lk(s->mu); s->error = "Verbindung verloren, neuer Versuch"; }
            for (int i = 0; i < 30 && !s->stop; i++) std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    }
};

IsmNetIn::IsmNetIn() : p_(std::make_unique<Impl>()) {}
IsmNetIn::~IsmNetIn() { stop(); }
void IsmNetIn::setCallback(std::function<void(const IsmNetReading&)> cb) { std::lock_guard<std::mutex> lk(p_->mu); p_->cb = std::move(cb); }
void IsmNetIn::stop() {
    std::vector<std::unique_ptr<Impl::Src>> v;
    { std::lock_guard<std::mutex> lk(p_->mu); v.swap(p_->src); }
    for (auto& s : v) s->stop = true;
    for (auto& s : v) if (s->th.joinable()) s->th.join();
}
void IsmNetIn::setSources(const std::vector<std::string>& specs, bool allowNonLan) {
    stop();
    std::vector<std::unique_ptr<Impl::Src>> next;
    for (const std::string& sp : specs) {
        auto s = std::make_unique<Impl::Src>();
        s->spec = sp;
        std::string err, hp = sp;
        if (hp.find(':') == std::string::npos) hp += ":30433";
        if (!adsbSplitHostPort(hp, s->host, s->port, err)) s->error = "Adresse nicht lesbar";
        else if (!allowNonLan && !adsbHostIsLan(s->host)) s->error = "nicht im Heimnetz (in den Einstellungen freigeben)";
        next.push_back(std::move(s));
    }
    for (size_t i = 0; i < next.size(); i++) {
        Impl::Src* s = next[i].get();
        if (s->error.empty()) s->th = dect2::namedThread("sw-ismnet", [this, s, i] { p_->run(s, (int)i + 1); });
    }
    std::lock_guard<std::mutex> lk(p_->mu);
    p_->src = std::move(next);
}
std::vector<IsmNetSourceInfo> IsmNetIn::info() const {
    std::vector<IsmNetSourceInfo> v;
    std::lock_guard<std::mutex> lk(p_->mu);
    for (const auto& s : p_->src) {
        IsmNetSourceInfo i;
        i.name = s->spec; i.state = s->state; i.lines = s->lines;
        { std::lock_guard<std::mutex> l2(s->mu); i.error = s->error; }
        v.push_back(std::move(i));
    }
    return v;
}

bool piHelperCommand(const std::string& hostPort, const std::string& cmd, std::string& reply, std::string& err, int timeoutMs) {
    std::string hp = hostPort, host;
    int port = 0;
    if (hp.find(':') == std::string::npos) hp += ":30100";
    if (!adsbSplitHostPort(hp, host, port, err)) return false;
    if (!adsbHostIsLan(host)) { err = "nicht im Heimnetz"; return false; }
    sock_t k = tcpConnect(host, port, timeoutMs, err);
    if (k == kBadSock) return false;
    sockRecvTimeout(k, timeoutMs);
    const std::string line = cmd + "\n";
    if (!sockSendAll(k, line.data(), line.size())) { sockClose(k); err = "senden ging nicht"; return false; }
    reply.clear();
    char c;
    const auto until = std::chrono::steady_clock::now() + std::chrono::milliseconds(timeoutMs * 4);   // switching takes a few seconds
    while (std::chrono::steady_clock::now() < until) {
        const long long n = sockRecv(k, &c, 1);
        if (n == 1) { if (c == '\n') break; if (c != '\r') reply += c; continue; }
        if (n == 0) break;
#ifdef _WIN32
        if (WSAGetLastError() == WSAETIMEDOUT) continue;
#else
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) continue;
#endif
        break;
    }
    sockClose(k);
    if (reply.empty()) { err = "keine Antwort"; return false; }
    return true;
}

} // namespace dect2
