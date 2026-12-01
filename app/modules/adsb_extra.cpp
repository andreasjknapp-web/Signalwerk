// SPDX-License-Identifier: GPL-3.0-or-later
#include "adsb_extra.h"
#include "assets/flags_index.h"
#include "assets_embedded.h"
#include "core/http.h"
#include "ui/texture_pool.h"
#include "ui/widgets.h"
#include "stb_image.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <map>
#include <mutex>
#include <thread>
#include <unordered_map>

namespace sw {
std::string appDataDir();
}

namespace sw::adsbx {
namespace fs = std::filesystem;

// ================================================================ flags
namespace {
ImTextureData* gFlagTex = nullptr;
bool gFlagTried = false;
int flagIndex(const char* iso) {
    if (!iso || !iso[0] || !iso[1]) return -1;
    const char a = (char)std::tolower((unsigned char)iso[0]), b = (char)std::tolower((unsigned char)iso[1]);
    int lo = 0, hi = flags::kCount - 1;
    while (lo <= hi) {   // the codes are sorted
        const int mid = (lo + hi) / 2;
        const char* c = flags::kCodes[mid];
        const int d = c[0] != a ? c[0] - a : c[1] - b;
        if (d == 0) return mid;
        if (d < 0) lo = mid + 1; else hi = mid - 1;
    }
    return -1;
}
ImTextureData* flagTexture() {
    if (gFlagTex || gFlagTried) return gFlagTex;
    gFlagTried = true;
    int w = 0, h = 0, n = 0;
    unsigned char* px = stbi_load_from_memory(kFlagsPng, (int)kFlagsPngSize, &w, &h, &n, 4);
    if (!px) return nullptr;
    gFlagTex = ui::takeTexture(w, h);
    for (int y = 0; y < h; y++) std::memcpy(gFlagTex->GetPixelsAt(0, y), px + (size_t)y * w * 4, (size_t)w * 4);
    ui::queueTextureRows(gFlagTex, 0, h);
    stbi_image_free(px);
    return gFlagTex;
}
}  // namespace

bool hasFlag(const char* iso) { return flagIndex(iso) >= 0; }

bool drawFlag(ImDrawList* dl, ImVec2 at, float h, const char* iso) {
    // flag-icons has no flag of its own for some codes the address blocks use; the closest one
    std::string code = iso ? iso : "";
    if (code == "UK") code = "GB";
    const int i = flagIndex(code.c_str());
    if (i < 0) return false;
    ImTextureData* t = flagTexture();
    if (!t) return false;
    const float W = (float)t->Width, H = (float)t->Height;
    const int cx = i % flags::kCols, cy = i / flags::kCols;
    const ImVec2 uv0((cx * flags::kW + 0.5f) / W, (cy * flags::kH + 0.5f) / H), uv1(((cx + 1) * flags::kW - 0.5f) / W, ((cy + 1) * flags::kH - 0.5f) / H);
    const ImVec2 b(at.x + h * 4.f / 3.f, at.y + h);
    dl->AddImage(t->GetTexRef(), at, b, uv0, uv1);
    dl->AddRect(ImVec2(at.x - 0.5f, at.y - 0.5f), ImVec2(b.x + 0.5f, b.y + 0.5f), col::rgb(0, 0, 0, 90));
    return true;
}

void flagItem(const char* iso, const std::string& tooltip, float h) {
    const ImVec2 p = ImGui::GetCursorScreenPos();
    const float lh = ImGui::GetTextLineHeight();
    ImGui::Dummy(ImVec2(h * 4.f / 3.f, lh));
    drawFlag(ImGui::GetWindowDrawList(), ImVec2(p.x, p.y + (lh - h) * 0.5f), h, iso);
    if (!tooltip.empty() && ImGui::IsItemHovered()) ImGui::SetTooltip("%s", tooltip.c_str());
}

// ================================================================ altitude colours (tar1090's defaults in config.js)
namespace {
float interp(const float (*t)[2], int n, float x) {
    if (x <= t[0][0]) return t[0][1];
    for (int i = 1; i < n; i++)
        if (x <= t[i][0]) return t[i - 1][1] + (t[i][1] - t[i - 1][1]) * (x - t[i - 1][0]) / (t[i][0] - t[i - 1][0]);
    return t[n - 1][1];
}
ImU32 hsl(float h, float s, float l, int alpha) {
    h = std::fmod(h, 360.f) / 360.f; s /= 100.f; l /= 100.f;
    auto f = [&](float t) {
        const float q = l < 0.5f ? l * (1 + s) : l + s - l * s, p = 2 * l - q;
        if (t < 0) t += 1;
        if (t > 1) t -= 1;
        if (t < 1.f / 6) return p + (q - p) * 6 * t;
        if (t < 0.5f) return q;
        if (t < 2.f / 3) return p + (q - p) * (2.f / 3 - t) * 6;
        return p;
    };
    return col::rgb((int)std::lround(f(h + 1.f / 3) * 255), (int)std::lround(f(h) * 255), (int)std::lround(f(h - 1.f / 3) * 255), alpha);
}
const float kHue[][2] = {{0, 20}, {2000, 32.5f}, {4000, 43}, {6000, 54}, {8000, 72}, {9000, 85}, {11000, 140}, {40000, 300}};
const float kLight[][2] = {{0, 53}, {20, 50}, {32, 54}, {40, 52}, {46, 51}, {50, 46}, {60, 43}, {80, 41}, {100, 41}, {120, 41}, {140, 41}, {160, 40}, {180, 40},
                           {190, 44}, {198, 50}, {200, 58}, {220, 58}, {240, 58}, {255, 55}, {266, 55}, {270, 58}, {280, 58}, {290, 47}, {300, 43}, {310, 48},
                           {320, 48}, {340, 52}, {360, 53}};
}  // namespace

ImU32 altColour(bool hasAlt, int ft, bool ground, int alpha) {
    if (ground) return hsl(0, 0, 45, alpha);
    if (!hasAlt) return hsl(0, 0, 62, alpha);
    const float h = interp(kHue, 8, (float)std::clamp(ft, 0, 40000));
    return hsl(h, 88, interp(kLight, 28, h), alpha);
}

void altLegend(ImDrawList* dl, ImVec2 at, float w) {
    const int marks[] = {0, 2000, 4000, 6000, 8000, 10000, 20000, 30000, 40000};
    const char* lab[] = {"0", "2k", "4k", "6k", "8k", "10k", "20k", "30k", "40k ft"};
    const int n = 9;
    const float seg = w / (n - 1), bh = 8 * ImGui::GetStyle().FontScaleDpi;
    dl->AddRectFilled(ImVec2(at.x - 6, at.y - 4), ImVec2(at.x + w + 34, at.y + bh + ImGui::GetTextLineHeight() + 6), col::rgb(17, 18, 21, 200), 6);
    for (int i = 0; i + 1 < n; i++)
        for (int k = 0; k < 8; k++) {   // equal steps between the marks, as tar1090 draws its legend
            const float f0 = marks[i] + (marks[i + 1] - marks[i]) * k / 8.f, x0 = at.x + seg * (i + k / 8.f);
            dl->AddRectFilled(ImVec2(x0, at.y), ImVec2(x0 + seg / 8.f + 0.6f, at.y + bh), altColour(true, (int)f0, false));
        }
    ImGui::PushFont(nullptr, ImGui::GetStyle().FontSizeBase * 0.78f);
    for (int i = 0; i < n; i++) dl->AddText(ImVec2(at.x + seg * i - (i ? ImGui::CalcTextSize(lab[i]).x * 0.5f : 0), at.y + bh + 2), col::dim, lab[i]);
    ImGui::PopFont();
}

// ================================================================ kinds and symbols
Kind kindOf(const std::string& cat, const std::string& type) {
    static const char* const heli[] = {"EC20", "EC25", "EC30", "EC35", "EC45", "EC55", "EC75", "H120", "H125", "H130", "H135", "H145", "H155", "H160", "H175", "H215", "H225", "AS32",
                                       "AS50", "AS55", "AS65", "A109", "A119", "A139", "A149", "A169", "A189", "AW09", "B06", "B06T", "B105", "B212", "B222", "B230", "B407", "B412",
                                       "B427", "B429", "B430", "B505", "BK17", "R22", "R44", "R66", "S76", "S92", "H60", "S61", "NH90", "UH1", "UH1Y", "H47", "CH47", "EH10",
                                       "MI8", "MI17", "MI24", "KA32", "LYNX", "PUMA", "GAZL", "ALO3", "ALH", "TIGR", "H64", "MD52", "MD60", "MD90", "H500", "EXPL", "CABR", "G2CA"};
    static const char* const heavy[] = {"A124", "A225", "A306", "A30B", "A310", "A332", "A333", "A337", "A338", "A339", "A342", "A343", "A345", "A346", "A359", "A35K", "A388",
                                        "A400", "B741", "B742", "B743", "B744", "B748", "B74S", "B762", "B763", "B764", "B772", "B773", "B77L", "B77W", "B778", "B779", "B788",
                                        "B789", "B78X", "C5M", "C17", "IL76", "IL96", "K35R", "KC2", "MD11", "DC10", "A3ST", "BLCF", "C135", "E3TF", "E6", "R135", "B52"};
    static const char* const fighter[] = {"EUFI", "F16", "F15", "F18", "F18S", "F35", "F22", "TOR", "RFAL", "M2KC", "GRIF", "HAWK", "T38", "A10", "F5", "SB39", "M346", "L39",
                                          "PC21", "SU27", "SU30", "MG29", "AJET", "F2TH"};
    static const char* const glider[] = {"GLID", "AS21", "AS25", "AS28", "AS29", "AS31", "ASK13", "ASK21", "DG80", "DG1T", "DISC", "DUOD", "LS4", "LS8", "VENT", "ARCP", "NIMB"};
    auto in = [&](const char* const* l, size_t n) { for (size_t i = 0; i < n; i++) if (type == l[i]) return true; return false; };
    if (!type.empty()) {
        if (in(heli, std::size(heli))) return Kind::Heli;
        if (in(fighter, std::size(fighter)) && type != "F2TH") return Kind::Fighter;
        if (in(heavy, std::size(heavy))) return Kind::Heavy;
        if (in(glider, std::size(glider))) return Kind::Glider;
        if (type == "BALL") return Kind::Balloon;
    }
    if (cat == "A7") return Kind::Heli;
    if (cat == "A5") return Kind::Heavy;
    if (cat == "A6") return Kind::Fighter;
    if (cat == "A1") return Kind::Light;
    if (cat == "B1") return Kind::Glider;
    if (cat == "B2") return Kind::Balloon;
    if (cat == "B4" || cat == "B3") return Kind::Ultralight;
    if (cat == "B6") return Kind::Drone;
    if (cat == "C1" || cat == "C2" || cat == "C3") return Kind::Ground;
    if (cat == "A2" || cat == "A3" || cat == "A4") return Kind::Jet;
    // a type in the database but no class sent: light singles and twins by their usual codes
    if (!type.empty()) {
        static const char* const light[] = {"C150", "C152", "C162", "C172", "C177", "C182", "C206", "C210", "P28A", "P28B", "P28R", "PA18", "PA24", "PA32", "PA34", "PA44",
                                            "PA46", "SR20", "SR22", "DA20", "DA40", "DA42", "DA62", "BE33", "BE35", "BE36", "BE58", "M20P", "M20T", "TB10", "TB20", "DR40",
                                            "RV7", "RV8", "RV10", "AT3", "C42", "PC12", "TBM7", "TBM8", "TBM9", "P180", "BE20", "BE9L", "C208", "DHC6", "PC6", "D228"};
        if (in(light, std::size(light))) return Kind::Light;
        return Kind::Jet;
    }
    return Kind::Unknown;
}

const char* kindDe(Kind k) {
    switch (k) {
    case Kind::Light: return "Propeller / Kleinflugzeug";
    case Kind::Jet: return "Strahlflugzeug";
    case Kind::Heavy: return "Großraumflugzeug";
    case Kind::Fighter: return "Kampfjet / Trainer";
    case Kind::Heli: return "Hubschrauber";
    case Kind::Glider: return "Segelflugzeug";
    case Kind::Balloon: return "Ballon / Luftschiff";
    case Kind::Drone: return "Drohne";
    case Kind::Ground: return "Bodenfahrzeug";
    case Kind::Ultralight: return "Ultraleicht / Schirm";
    default: return "";
    }
}

void drawSymbol(ImDrawList* dl, ImVec2 c, float headingDeg, bool hasHeading, Kind k, ImU32 fill, ImU32 outline, float scale) {
    const float hd = (hasHeading ? headingDeg : 0) * 3.14159265f / 180.f, sn = std::sin(hd), cs = std::cos(hd);
    auto P = [&](float x, float y) { return ImVec2(c.x + (x * cs - y * sn) * scale, c.y + (x * sn + y * cs) * scale); };
    // a shape: convex pieces in a frame with the nose at -y; each piece mirrored when 'sym'
    auto poly = [&](std::initializer_list<ImVec2> pts, bool sym) {
        ImVec2 a[12], b[12];
        int n = 0;
        for (ImVec2 p : pts) { a[n] = P(p.x, p.y); b[n] = P(-p.x, p.y); n++; }
        dl->AddConvexPolyFilled(a, n, fill);
        dl->AddPolyline(a, n, outline, ImDrawFlags_Closed, 1.f);
        if (sym) { std::reverse(b, b + n); dl->AddConvexPolyFilled(b, n, fill); dl->AddPolyline(b, n, outline, ImDrawFlags_Closed, 1.f); }
    };
    if (!hasHeading && k != Kind::Balloon && k != Kind::Heli && k != Kind::Drone) {   // no direction known: a dot, as tar1090 does
        dl->AddCircleFilled(c, 5.f * scale, fill);
        dl->AddCircle(c, 5.f * scale, outline, 0, 1.f);
        return;
    }
    switch (k) {
    case Kind::Light:
        poly({{-10, -3.5f}, {10, -3.5f}, {10, -1}, {-10, -1}}, false);                       // straight wing
        poly({{-4, 6}, {4, 6}, {4, 8}, {-4, 8}}, false);                                     // tail plane
        poly({{0, -10}, {1.6f, -8}, {1.2f, 8.5f}, {-1.2f, 8.5f}, {-1.6f, -8}}, false);       // fuselage
        break;
    case Kind::Glider:
        poly({{-15, -2.2f}, {15, -2.2f}, {15, -1}, {-15, -1}}, false);
        poly({{-3.5f, 7}, {3.5f, 7}, {3.5f, 8}, {-3.5f, 8}}, false);
        poly({{0, -9}, {1.2f, -7}, {0.6f, 8.5f}, {-0.6f, 8.5f}, {-1.2f, -7}}, false);
        break;
    case Kind::Ultralight:
        poly({{-9, -1}, {0, -6}, {9, -1}, {0, -3}}, false);                                  // a wing like a paraglider / trike
        dl->AddCircleFilled(P(0, 2), 2.f * scale, fill);
        break;
    case Kind::Fighter:
        poly({{0, -11}, {0, 6}, {-8, 7}}, false);
        poly({{0, -11}, {8, 7}, {0, 6}}, false);
        poly({{-1.5f, 4}, {-4, 9}, {-1.5f, 8}}, true);
        break;
    case Kind::Heli: {
        const ImVec2 body = P(0, -1.5f);
        poly({{-0.8f, 1}, {0.8f, 1}, {0.8f, 9}, {-0.8f, 9}}, false);                        // tail boom
        poly({{-2.5f, 8}, {2.5f, 8}, {2.5f, 9.5f}, {-2.5f, 9.5f}}, false);
        dl->AddCircleFilled(body, 4.f * scale, fill);
        dl->AddCircle(body, 4.f * scale, outline, 0, 1.f);
        const ImU32 rot = (fill & 0x00FFFFFF) | 0xB0000000;
        dl->AddLine(P(-9, -10), P(9, 7), rot, 1.5f * std::max(1.f, scale * 0.8f));          // the main rotor
        dl->AddLine(P(9, -10), P(-9, 7), rot, 1.5f * std::max(1.f, scale * 0.8f));
        break;
    }
    case Kind::Balloon:
        dl->AddCircleFilled(ImVec2(c.x, c.y - 2 * scale), 6.f * scale, fill);
        dl->AddCircle(ImVec2(c.x, c.y - 2 * scale), 6.f * scale, outline, 0, 1.f);
        dl->AddRectFilled(ImVec2(c.x - 2 * scale, c.y + 5 * scale), ImVec2(c.x + 2 * scale, c.y + 8 * scale), fill);
        break;
    case Kind::Drone:
        dl->AddLine(P(-6, -6), P(6, 6), fill, 2.f * scale);
        dl->AddLine(P(6, -6), P(-6, 6), fill, 2.f * scale);
        for (ImVec2 q : {P(-6, -6), P(6, 6), P(6, -6), P(-6, 6)}) dl->AddCircle(q, 2.8f * scale, fill, 0, 1.2f);
        break;
    case Kind::Ground:
        poly({{-3, -5}, {3, -5}, {3, 5}, {-3, 5}}, false);
        break;
    case Kind::Heavy:
        poly({{-1.6f, -4}, {-16, 5}, {-16, 7}, {-1.6f, 2}}, false);                          // wings, swept
        poly({{1.6f, -4}, {1.6f, 2}, {16, 7}, {16, 5}}, false);
        poly({{-1.2f, 9}, {-6, 12.5f}, {-6, 13.5f}, {-1.2f, 12}}, false);
        poly({{1.2f, 9}, {1.2f, 12}, {6, 13.5f}, {6, 12.5f}}, false);
        poly({{0, -14}, {2.2f, -11}, {2, 12}, {-2, 12}, {-2.2f, -11}}, false);
        break;
    case Kind::Jet:
        poly({{-1.2f, -3}, {-11, 4}, {-11, 5.5f}, {-1.2f, 2}}, false);
        poly({{1.2f, -3}, {1.2f, 2}, {11, 5.5f}, {11, 4}}, false);
        poly({{-1, 7}, {-4.5f, 9.5f}, {-4.5f, 10.5f}, {-1, 9.5f}}, false);
        poly({{1, 7}, {1, 9.5f}, {4.5f, 10.5f}, {4.5f, 9.5f}}, false);
        poly({{0, -11}, {1.6f, -8.5f}, {1.5f, 9.5f}, {-1.5f, 9.5f}, {-1.6f, -8.5f}}, false);
        break;
    default:   // unknown: the arrow Signalwerk used before
        poly({{0, -11}, {-7, 7}, {0, 3.5f}}, false);
        poly({{0, -11}, {0, 3.5f}, {7, 7}}, false);
        break;
    }
}

// ================================================================ the database
namespace db {
namespace {
struct Index { uint32_t icao; uint32_t off; };
std::mutex mu;
std::string text;                 // the whole CSV, lines "icao;reg;type;flags;desc;year;owner;"
std::vector<Index> index;
std::string dirOverride, stamp, lastErr;
std::atomic<bool> working{false};
std::thread worker;
struct JoinAtExit { ~JoinAtExit() { if (worker.joinable()) worker.join(); } } joinAtExit;   // the program ends after a load or download

bool gunzip(const std::vector<unsigned char>& gz, std::string& out, std::string* err) {
    if (gz.size() < 18 || gz[0] != 0x1f || gz[1] != 0x8b || gz[2] != 8) { if (err) *err = "keine gzip-Datei"; return false; }
    const unsigned flg = gz[3];
    size_t p = 10;
    if (flg & 4) { if (p + 2 > gz.size()) return false; p += 2 + (gz[p] | (gz[p + 1] << 8)); }
    if (flg & 8) { while (p < gz.size() && gz[p]) p++; p++; }
    if (flg & 16) { while (p < gz.size() && gz[p]) p++; p++; }
    if (flg & 2) p += 2;
    if (p >= gz.size()) { if (err) *err = "gzip-Kopf kaputt"; return false; }
    int len = 0;
    char* raw = stbi_zlib_decode_noheader_malloc((const char*)gz.data() + p, (int)(gz.size() - p), &len);
    if (!raw) { if (err) *err = "gzip lässt sich nicht entpacken"; return false; }
    out.assign(raw, (size_t)len);
    free(raw);
    return true;
}
uint32_t hex6(const char* s) {
    uint32_t v = 0;
    for (int i = 0; i < 6; i++) {
        const char c = s[i];
        v <<= 4;
        if (c >= '0' && c <= '9') v |= (uint32_t)(c - '0');
        else if (c >= 'a' && c <= 'f') v |= (uint32_t)(c - 'a' + 10);
        else if (c >= 'A' && c <= 'F') v |= (uint32_t)(c - 'A' + 10);
        else return 0xFFFFFFFF;
    }
    return v;
}
bool build(std::string&& csv) {
    std::vector<Index> idx;
    idx.reserve(csv.size() / 40);
    size_t p = 0;
    while (p + 7 < csv.size()) {
        const size_t e = csv.find('\n', p);
        const size_t end = e == std::string::npos ? csv.size() : e;
        if (end - p > 7 && csv[p + 6] == ';') {
            const uint32_t ic = hex6(csv.data() + p);
            if (ic != 0xFFFFFFFF) idx.push_back({ic, (uint32_t)p});
        }
        p = end + 1;
    }
    std::sort(idx.begin(), idx.end(), [](const Index& a, const Index& b) { return a.icao < b.icao; });
    std::lock_guard<std::mutex> lk(mu);
    text = std::move(csv);
    index = std::move(idx);
    return !index.empty();
}
std::string fileDir() { return dirOverride.empty() ? sw::appDataDir() : dirOverride; }
void join() { if (worker.joinable()) worker.join(); }
}  // namespace

void setDir(const std::string& d) { dirOverride = d; }
std::string path() { return (fs::path(fileDir()) / "flugzeuge.csv.gz").string(); }

bool loadText(const std::string& csv) { std::string c = csv; return build(std::move(c)); }

bool loadGzip(const std::vector<unsigned char>& gz, std::string* err) {
    std::string csv;
    if (!gunzip(gz, csv, err)) return false;
    if (!build(std::move(csv))) { if (err) *err = "keine Flugzeuge in der Datei"; return false; }
    return true;
}

static bool loadFile(std::string* err) {
    std::ifstream in(fs::path(path()), std::ios::binary);
    if (!in) { if (err) err->clear(); return false; }
    std::vector<unsigned char> gz((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    if (!loadGzip(gz, err)) return false;
    std::error_code ec;
    const auto t = fs::last_write_time(fs::path(path()), ec);
    if (!ec) {
        const auto sys = std::chrono::time_point_cast<std::chrono::system_clock::duration>(t - fs::file_time_type::clock::now() + std::chrono::system_clock::now());
        const std::time_t tt = std::chrono::system_clock::to_time_t(sys);
        char b[32];
        std::strftime(b, sizeof b, "%d.%m.%Y", std::localtime(&tt));
        std::lock_guard<std::mutex> lk(mu);
        stamp = b;
    }
    return true;
}

void loadAsync() {
    if (working.exchange(true)) return;
    join();
    worker = std::thread([] { std::string e; loadFile(&e); { std::lock_guard<std::mutex> lk(mu); lastErr = e; } working.store(false); });
}

void downloadAsync() {
    if (working.exchange(true)) return;
    join();
    worker = std::thread([] {
        std::vector<unsigned char> body;
        std::string e;
        const int st = sw::httpGet("https://github.com/wiedehopf/tar1090-db/raw/refs/heads/csv/aircraft.csv.gz", body, 40u << 20, 60000);
        if (st != 200 || body.size() < 1000) e = st ? "Download fehlgeschlagen (HTTP " + std::to_string(st) + ")" : "keine Verbindung zu GitHub";
        else if (!loadGzip(body, &e)) {}
        else {
            std::error_code ec;
            fs::create_directories(fs::path(fileDir()), ec);
            std::ofstream out(fs::path(path()), std::ios::binary | std::ios::trunc);
            out.write((const char*)body.data(), (std::streamsize)body.size());
            const std::time_t tt = std::time(nullptr);
            char b[32];
            std::strftime(b, sizeof b, "%d.%m.%Y", std::localtime(&tt));
            std::lock_guard<std::mutex> lk(mu);
            stamp = b;
        }
        { std::lock_guard<std::mutex> lk(mu); lastErr = e; }
        working.store(false);
    });
}

bool lookup(uint32_t icao, DbInfo& o) {
    std::lock_guard<std::mutex> lk(mu);
    auto it = std::lower_bound(index.begin(), index.end(), icao & 0xFFFFFF, [](const Index& a, uint32_t v) { return a.icao < v; });
    if (it == index.end() || it->icao != (icao & 0xFFFFFF)) return false;
    const size_t p = it->off;
    const size_t e = text.find('\n', p);
    const std::string line = text.substr(p, (e == std::string::npos ? text.size() : e) - p);
    std::vector<std::string> f;
    size_t s = 0;
    for (size_t q; (q = line.find(';', s)) != std::string::npos; s = q + 1) f.push_back(line.substr(s, q - s));
    f.push_back(line.substr(s));
    while (f.size() < 7) f.emplace_back();
    o = DbInfo{};
    o.reg = f[1]; o.type = f[2]; o.desc = f[4]; o.year = f[5]; o.owner = f[6];
    const std::string& fl = f[3];   // readsb's dbFlags: military, interesting, PIA, LADD
    o.military = fl.size() > 0 && fl[0] == '1';
    o.interesting = fl.size() > 1 && fl[1] == '1';
    o.pia = fl.size() > 2 && fl[2] == '1';
    o.ladd = fl.size() > 3 && fl[3] == '1';
    return true;
}
int count() { std::lock_guard<std::mutex> lk(mu); return (int)index.size(); }
bool busy() { return working.load(); }
std::string state() {
    std::lock_guard<std::mutex> lk(mu);
    if (working.load()) return "lädt …";
    if (!lastErr.empty() && index.empty()) return lastErr;
    if (index.empty()) return "nicht geladen";
    std::string n = std::to_string(index.size()), g;
    for (size_t i = 0; i < n.size(); i++) { if (i && (n.size() - i) % 3 == 0) g += '.'; g += n[i]; }
    return g + " Flugzeuge" + (stamp.empty() ? "" : ", Stand " + stamp) + (lastErr.empty() ? "" : " (" + lastErr + ")");
}
}  // namespace db

// the military blocks of tar1090-db's ranges.json
bool militaryRange(uint32_t icao) {
    static const uint32_t r[][2] = {{0xadf7c8, 0xafffff}, {0x010070, 0x01008f}, {0x0a4000, 0x0a4fff}, {0x33ff00, 0x33ffff}, {0x350000, 0x37ffff}, {0x3aa000, 0x3affff},
                                    {0x3b7000, 0x3bffff}, {0x3ea000, 0x3ebfff}, {0x3f4000, 0x3fbfff}, {0x400000, 0x40003f}, {0x43c000, 0x43cfff}, {0x444000, 0x446fff},
                                    {0x44f000, 0x44ffff}, {0x457000, 0x457fff}, {0x45f400, 0x45f4ff}, {0x468000, 0x4683ff}, {0x473c00, 0x473c0f}, {0x478100, 0x4781ff},
                                    {0x480000, 0x480fff}, {0x48d800, 0x48d87f}, {0x497c00, 0x497cff}, {0x498420, 0x49842f}, {0x4b7000, 0x4b7fff}, {0x4b8200, 0x4b82ff},
                                    {0x70c070, 0x70c07f}, {0x710258, 0x71028f}, {0x710380, 0x71039f}, {0x738a00, 0x738aff}, {0x7cf800, 0x7cfaff}, {0x800200, 0x8002ff},
                                    {0xc20000, 0xc3ffff}, {0xe40000, 0xe41fff}};
    icao &= 0xFFFFFF;
    for (auto& x : r) if (icao >= x[0] && icao <= x[1]) return true;
    return false;
}
bool isMilitary(uint32_t icao, const DbInfo* info) { return (info && info->military) || ((icao & 0x1000000) == 0 && militaryRange(icao)); }

// ================================================================ history
namespace hist {
namespace {
std::mutex mu;
std::string dirOverride;
std::atomic<bool> enabled{true};
struct Last { uint32_t t; float lat, lon; };
std::unordered_map<uint32_t, Last> last;
std::vector<HistRec> pending;
std::unordered_map<uint32_t, Visit> open;
std::vector<Visit> closed;
uint32_t lastFlush = 0, lastSweep = 0;
int64_t since(uint32_t a, uint32_t b) { return (int64_t)a - (int64_t)b; }   // seconds from b to a (negative when a is earlier)
std::string dayFile(uint32_t t, const char* ext) {
    const std::time_t tt = (std::time_t)t;
    std::tm g{};
#ifdef _WIN32
    gmtime_s(&g, &tt);
#else
    gmtime_r(&tt, &g);
#endif
    char b[40];
    std::strftime(b, sizeof b, "%Y-%m-%d", &g);
    return (fs::path(dir()) / (std::string(b) + ext)).string();
}
template <class R>
void writeDays(std::vector<R>& v, uint32_t R::*tm, const char* ext) {   // mu held
    if (v.empty()) return;
    std::error_code ec;
    fs::create_directories(fs::path(dir()), ec);
    size_t i = 0;
    while (i < v.size()) {   // a batch can cross midnight
        const std::string f = dayFile(v[i].*tm, ext);
        size_t j = i;
        while (j < v.size() && dayFile(v[j].*tm, ext) == f) j++;
        std::ofstream out(fs::path(f), std::ios::binary | std::ios::app);
        out.write((const char*)(v.data() + i), (std::streamsize)((j - i) * sizeof(R)));
        i = j;
    }
    v.clear();
}
void writePending() { writeDays(pending, &HistRec::t, ".pos"); writeDays(closed, &Visit::first, ".vis"); }
void sweep(uint32_t t) {   // visits not heard for 5 minutes are over
    for (auto i = open.begin(); i != open.end();)
        if (since(t, i->second.last) > 300) { closed.push_back(i->second); i = open.erase(i); } else ++i;
}
}  // namespace
void setDir(const std::string& d) { std::lock_guard<std::mutex> lk(mu); dirOverride = d; }
std::string dir() { return dirOverride.empty() ? (fs::path(sw::appDataDir()) / "ADS-B-Verlauf").string() : dirOverride; }
void setOn(bool on) { enabled.store(on); }
bool on() { return enabled.load(); }

void record(uint32_t t, uint32_t icao, double lat, double lon, bool hasAlt, int altFt, bool ground, float levelDbfs) {
    if (!enabled.load()) return;
    std::lock_guard<std::mutex> lk(mu);
    auto it = last.find(icao);
    if (it != last.end()) {
        const double dy = (lat - it->second.lat) * 111.0, dx = (lon - it->second.lon) * 111.0 * std::cos(lat * 3.14159265 / 180.0);
        if (std::llabs(since(t, it->second.t)) < 10 && dx * dx + dy * dy < 4.0) return;
        if (t == it->second.t) return;
    }
    last[icao] = {t, (float)lat, (float)lon};
    HistRec r{t, icao, (float)lat, (float)lon, ground ? kHistGround : hasAlt ? altFt : kHistNoAlt, (int16_t)std::clamp((int)std::lround(levelDbfs * 10), -32000, 32000), 0};
    pending.push_back(r);
    if (since(t, lastFlush) >= 15 || pending.size() > 2000) { writePending(); lastFlush = t; }
    if (last.size() > 4000) for (auto i = last.begin(); i != last.end();) i = since(t, i->second.t) > 600 ? last.erase(i) : std::next(i);
}

void seen(uint32_t t, uint32_t icao, const std::string& call, const std::string& cat, uint32_t msgs, float distKm, bool hasAlt, int altFt, float levelDbfs) {
    if (!enabled.load()) return;
    std::lock_guard<std::mutex> lk(mu);
    auto it = open.find(icao);
    if (it != open.end() && std::llabs(since(t, it->second.last)) > 300) { closed.push_back(it->second); open.erase(it); it = open.end(); }
    if (it == open.end()) {
        Visit v;
        v.icao = icao; v.first = t; v.last = t;
        it = open.emplace(icao, v).first;
    }
    Visit& v = it->second;
    v.first = std::min(v.first, t);
    v.last = std::max(v.last, t);
    v.msgs = std::max(v.msgs, msgs);
    if (!call.empty()) std::snprintf(v.call, sizeof v.call, "%s", call.c_str());
    if (!cat.empty()) std::snprintf(v.cat, sizeof v.cat, "%s", cat.c_str());
    if (distKm >= 0) { v.minKm = v.minKm < 0 ? distKm : std::min(v.minKm, distKm); v.maxKm = std::max(v.maxKm, distKm); }
    if (hasAlt) v.maxAlt = std::max(v.maxAlt, (int32_t)altFt);
    v.bestDb = std::max(v.bestDb, levelDbfs);
    if (since(t, lastSweep) >= 30) { sweep(t); lastSweep = t; }
    if (since(t, lastFlush) >= 15 && closed.size() > 50) { writePending(); lastFlush = t; }
    else if (closed.size() > 500) writePending();
}

void flush() { std::lock_guard<std::mutex> lk(mu); writePending(); }
void closeAll() {
    std::lock_guard<std::mutex> lk(mu);
    for (auto& [k, v] : open) closed.push_back(v);
    open.clear();
    writePending();
}

std::vector<HistRec> load(uint32_t from, uint32_t to) {
    flush();
    std::vector<HistRec> v;
    for (uint64_t day = from - from % 86400; day <= to; day += 86400) {
        std::ifstream in(fs::path(dayFile((uint32_t)day, ".pos")), std::ios::binary);
        if (!in) continue;
        HistRec r;
        while (in.read((char*)&r, sizeof r))
            if (r.t >= from && r.t <= to) v.push_back(r);
    }
    std::stable_sort(v.begin(), v.end(), [](const HistRec& a, const HistRec& b) { return a.t < b.t; });
    return v;
}

void forEach(uint32_t from, uint32_t to, const std::function<void(const HistRec&)>& f) {
    flush();
    std::vector<HistRec> buf(4096);
    for (uint64_t day = from - from % 86400; day <= to; day += 86400) {
        std::ifstream in(fs::path(dayFile((uint32_t)day, ".pos")), std::ios::binary);
        while (in) {
            in.read((char*)buf.data(), (std::streamsize)(buf.size() * sizeof(HistRec)));
            const size_t n = (size_t)in.gcount() / sizeof(HistRec);
            for (size_t i = 0; i < n; i++) if (buf[i].t >= from && buf[i].t <= to) f(buf[i]);
        }
    }
}
uint32_t earliest() {
    uint32_t e = 0;
    std::error_code ec;
    for (auto& d : fs::directory_iterator(fs::path(dir()), ec)) {
        const std::string n = d.path().stem().string();   // YYYY-MM-DD
        std::tm g{};
        if (std::sscanf(n.c_str(), "%d-%d-%d", &g.tm_year, &g.tm_mon, &g.tm_mday) != 3) continue;
        g.tm_year -= 1900; g.tm_mon -= 1;
#ifdef _WIN32
        const uint32_t t = (uint32_t)_mkgmtime(&g);
#else
        const uint32_t t = (uint32_t)timegm(&g);
#endif
        if (!e || t < e) e = t;
    }
    return e;
}

std::vector<Visit> loadVisits(uint32_t from, uint32_t to) {
    flush();
    std::vector<Visit> v;
    const uint32_t start = from > 86400 ? from - 86400 : 0;   // a visit is filed under the day it began
    for (uint64_t day = start - start % 86400; day <= to; day += 86400) {
        std::ifstream in(fs::path(dayFile((uint32_t)day, ".vis")), std::ios::binary);
        if (!in) continue;
        Visit r;
        while (in.read((char*)&r, sizeof r))
            if (r.last >= from && r.first <= to) v.push_back(r);
    }
    {
        std::lock_guard<std::mutex> lk(mu);
        for (auto& [k, r] : open) if (r.last >= from && r.first <= to) v.push_back(r);
    }
    std::sort(v.begin(), v.end(), [](const Visit& a, const Visit& b) { return a.first < b.first; });
    return v;
}

std::vector<std::pair<uint32_t, uint32_t>> firstSeenAll() {
    flush();
    std::unordered_map<uint32_t, uint32_t> m;
    std::error_code ec;
    for (auto& e : fs::directory_iterator(fs::path(dir()), ec)) {
        if (e.path().extension() != ".vis") continue;
        std::ifstream in(e.path(), std::ios::binary);
        Visit r;
        while (in.read((char*)&r, sizeof r)) { auto it = m.find(r.icao); if (it == m.end() || r.first < it->second) m[r.icao] = r.first; }
    }
    {
        std::lock_guard<std::mutex> lk(mu);
        for (auto& [k, r] : open) { auto it = m.find(k); if (it == m.end() || r.first < it->second) m[k] = r.first; }
    }
    std::vector<std::pair<uint32_t, uint32_t>> v(m.begin(), m.end());
    std::sort(v.begin(), v.end());
    return v;
}

uint64_t bytesOnDisk() {
    uint64_t n = 0;
    std::error_code ec;
    for (auto& e : fs::directory_iterator(fs::path(dir()), ec)) if (e.is_regular_file(ec)) n += e.file_size(ec);
    return n;
}
}  // namespace hist

}  // namespace sw::adsbx
