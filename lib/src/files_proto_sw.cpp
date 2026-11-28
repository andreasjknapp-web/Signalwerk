// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: the SigMF and WAV pieces of OnAir's files_proto.h. OnAir has them in a Rust crate (onair_files); this is a plain C++
// version of the same behaviour, enough for the IQ file reader: the SigMF "global" and first "captures" entry, the WAV fmt chunk, and
// frequencies and rates in file names.
#include "dect2/files/files_proto.h"
#include "dect2/source/source.h"
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace dect2 {
namespace filesp {

namespace {
// the text after "key": (from position from); npos when absent
size_t valueAt(const std::string& t, const char* key, size_t from = 0, size_t to = std::string::npos) {
    const std::string k = std::string("\"") + key + "\"";
    size_t p = t.find(k, from);
    if (p == std::string::npos || (to != std::string::npos && p >= to)) return std::string::npos;
    p += k.size();
    while (p < t.size() && (std::isspace((unsigned char)t[p]) || t[p] == ':')) p++;
    return p;
}
bool str(const std::string& t, const char* key, std::string& out, size_t from = 0, size_t to = std::string::npos) {
    size_t p = valueAt(t, key, from, to);
    if (p == std::string::npos || p >= t.size() || t[p] != '"') return false;
    out.clear();
    for (p++; p < t.size() && t[p] != '"'; p++) {
        if (t[p] == '\\' && p + 1 < t.size()) {
            const char c = t[++p];
            out += c == 'n' ? '\n' : c == 't' ? '\t' : c;
        } else out += t[p];
    }
    return true;
}
bool num(const std::string& t, const char* key, double& out, size_t from = 0, size_t to = std::string::npos) {
    const size_t p = valueAt(t, key, from, to);
    if (p == std::string::npos) return false;
    char* e = nullptr;
    const double v = std::strtod(t.c_str() + p, &e);
    if (e == t.c_str() + p) return false;
    out = v;
    return true;
}
// the [ ... ] after "key", as positions of its brackets
bool arrayAt(const std::string& t, const char* key, size_t& a, size_t& b) {
    size_t p = valueAt(t, key);
    if (p == std::string::npos || p >= t.size() || t[p] != '[') return false;
    int depth = 0; bool inStr = false;
    for (size_t i = p; i < t.size(); i++) {
        const char c = t[i];
        if (inStr) { if (c == '\\') i++; else if (c == '"') inStr = false; continue; }
        if (c == '"') inStr = true;
        else if (c == '[' || c == '{') depth++;
        else if (c == ']' || c == '}') { if (--depth == 0) { a = p; b = i; return true; } }
    }
    return false;
}
std::string jsonEscape(const std::string& s) {
    std::string o;
    for (char c : s) {
        if (c == '"' || c == '\\') { o += '\\'; o += c; }
        else if ((unsigned char)c >= 0x20) o += c;
    }
    return o;
}
}  // namespace

SigmfMeta sigmfParse(const std::string& t) {
    SigmfMeta m;
    if (t.find('{') == std::string::npos) { m.status = 1; return m; }
    const size_t g = valueAt(t, "global");
    if (g == std::string::npos) { m.status = 2; return m; }
    if (!str(t, "core:datatype", m.datatype, g)) { m.status = 3; return m; }
    std::string dt = m.datatype;
    for (auto& c : dt) c = (char)std::tolower((unsigned char)c);
    m.bigEndian = dt.size() > 3 && dt.compare(dt.size() - 3, 3, "_be") == 0;
    const std::string base = dt.substr(0, dt.find('_'));
    if (base == "ci8") m.format = 0;
    else if (base == "cu8") m.format = 1;
    else if (base == "cf32") m.format = 2;
    else if (base == "ci16") m.format = 3;
    else if (base == "cu16") m.format = 4;
    else { m.status = 4; return m; }
    num(t, "core:sample_rate", m.sampleRate, g);
    str(t, "core:description", m.description, g);
    str(t, "core:dataset", m.dataset, g);
    double v = 0;
    if (num(t, "core:header_bytes", v)) m.headerBytes = (uint64_t)v;
    if (num(t, "core:trailing_bytes", v, g)) m.trailingBytes = (uint64_t)v;
    size_t a = 0, b = 0;
    if (arrayAt(t, "captures", a, b)) {
        if (num(t, "core:frequency", v, a, b)) m.centerHz = v;
        if (num(t, "core:sample_start", v, a, b)) m.sampleStart = (uint64_t)v;
        if (num(t, "core:header_bytes", v, a, b)) m.headerBytes = (uint64_t)v;
    }
    if (arrayAt(t, "annotations", a, b)) {
        for (size_t p = a; (p = t.find("core:sample_start", p)) != std::string::npos && p < b; p++) m.annotations++;
        if (m.centerHz == 0) {
            double lo = 0, hi = 0;
            if (num(t, "core:freq_lower_edge", lo, a, b) && num(t, "core:freq_upper_edge", hi, a, b)) m.centerHz = 0.5 * (lo + hi);
        }
    }
    return m;
}

std::string sigmfToolMeta(const std::string& dt, double rate, double center, uint64_t sampleStart, const std::string& desc) {
    char b[1024];
    std::snprintf(b, sizeof b,
                  "{\n  \"global\": {\n    \"core:datatype\": \"%s\",\n    \"core:sample_rate\": %.6f,\n    \"core:version\": \"1.0.0\",\n"
                  "    \"core:recorder\": \"Signalwerk\",\n    \"core:description\": \"%s\"\n  },\n"
                  "  \"captures\": [\n    {\n      \"core:sample_start\": %llu%s\n    }\n  ],\n  \"annotations\": []\n}\n",
                  dt.c_str(), rate, jsonEscape(desc).c_str(), (unsigned long long)sampleStart,
                  center > 0 && center < 1e18 ? (",\n      \"core:frequency\": " + std::to_string((long long)std::llround(center))).c_str() : "");
    return b;
}

std::string sigmfRecorderMeta(const std::string& dt, double rate, double center, const std::string& datetime, const std::string& dataset, uint64_t,
                              const std::string& description) {
    std::string s = sigmfToolMeta(dt, rate, center, 0, description);
    if (!datetime.empty()) {
        const size_t p = s.find("\"core:sample_start\"");
        s.insert(p, "\"core:datetime\": \"" + jsonEscape(datetime) + "\",\n      ");
    }
    if (!dataset.empty()) {
        const size_t p = s.find("\"core:version\"");
        s.insert(p, "\"core:dataset\": \"" + jsonEscape(dataset) + "\",\n    ");
    }
    return s;
}

WavFmt wavFmt(const uint8_t* body, size_t n, uint32_t len) {
    uint8_t b[40] = {0};
    std::memcpy(b, body, std::min<size_t>(n, sizeof b));
    auto u16 = [&](int o) { return (uint32_t)(b[o] | (b[o + 1] << 8)); };
    auto u32 = [&](int o) { return (uint32_t)b[o] | ((uint32_t)b[o + 1] << 8) | ((uint32_t)b[o + 2] << 16) | ((uint32_t)b[o + 3] << 24); };
    WavFmt f;
    f.tag = u16(0); f.channels = u16(2); f.rate = u32(4); f.bits = u16(14);
    if (f.tag == 0xFFFE && len >= 26) f.tag = u16(24);   // WAVE_FORMAT_EXTENSIBLE: the sub-format GUID starts with the tag
    return f;
}

int wavClassify(const WavFmt& f, int& format) {
    if (f.channels != 2) return 1;
    if (f.tag == 1 && f.bits == 8) { format = 1; return 0; }
    if (f.tag == 1 && f.bits == 16) { format = 3; return 0; }
    if (f.tag == 3 && f.bits == 32) { format = 2; return 0; }
    return 2;
}

uint64_t wavDataEnd(uint64_t offset, uint32_t len, uint64_t size) {
    if (len == 0 || len == 0xFFFFFFFFu) return 0;   // streaming writers leave it open
    const uint64_t e = offset + len;
    return e < size ? e : 0;
}

double wavCenterFromName(const std::string& name) { return guessCenterHz(name); }

}  // namespace filesp

// ---------------------------------------------------------------- names (source.h)

FileFormat guessFormat(const std::string& path) {
    std::string n = path;
    for (auto& c : n) c = (char)std::tolower((unsigned char)c);
    auto ends = [&](const char* e) { const size_t k = std::strlen(e); return n.size() >= k && n.compare(n.size() - k, k, e) == 0; };
    if (ends(".cs8") || ends(".ci8") || ends(".s8")) return FileFormat::CS8;
    if (ends(".cf32") || ends(".fc32") || ends(".raw32") || ends(".cfile")) return FileFormat::CF32;
    if (ends(".ci16") || ends(".cs16") || ends(".s16")) return FileFormat::CI16;
    if (ends(".cu16")) return FileFormat::CU16;
    return FileFormat::CU8;
}

// a number directly before one of the units (case ignored); the largest match wins
static double numberBefore(const std::string& path, const char* const* units, const double* scale, int count, double lo, double hi) {
    std::string n = path;
    const size_t slash = n.find_last_of("/\\");
    if (slash != std::string::npos) n = n.substr(slash + 1);
    for (auto& c : n) c = (char)std::tolower((unsigned char)c);
    for (int u = 0; u < count; u++) {
        const std::string unit = units[u];
        for (size_t p = n.find(unit); p != std::string::npos; p = n.find(unit, p + 1)) {
            if (p == 0) continue;
            // the unit must end the token (not "hzx")
            const size_t e = p + unit.size();
            if (e < n.size() && std::isalpha((unsigned char)n[e])) continue;
            size_t b = p;
            while (b > 0 && (std::isdigit((unsigned char)n[b - 1]) || n[b - 1] == '.' || n[b - 1] == ',')) b--;
            if (b == p) continue;
            std::string num = n.substr(b, p - b);
            std::replace(num.begin(), num.end(), ',', '.');
            const double v = std::atof(num.c_str()) * scale[u];
            if (v >= lo && v <= hi) return v;
        }
    }
    return 0;
}

double guessSampleRate(const std::string& path) {
    static const char* const units[] = {"msps", "ksps", "sps", "ms_s", "ks_s"};
    static const double scale[] = {1e6, 1e3, 1, 1e6, 1e3};
    return numberBefore(path, units, scale, 5, 1000, 200e6);
}

double guessCenterHz(const std::string& path) {
    static const char* const units[] = {"ghz", "mhz", "khz", "hz"};
    static const double scale[] = {1e9, 1e6, 1e3, 1};
    return numberBefore(path, units, scale, 4, 1000, 100e9);
}

}  // namespace dect2
