// SPDX-License-Identifier: GPL-3.0-or-later
#include "ui/map_view.h"
#include "ui/texture_pool.h"
#include "ui/widgets.h"
#include "dect2/geo/worldlow.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <filesystem>
#include <map>
#include <mutex>
#include <set>
#include <thread>
#include <vector>

#define STB_IMAGE_IMPLEMENTATION
#define STBI_ONLY_PNG
#define STBI_NO_STDIO
#include "stb_image.h"

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <winhttp.h>
#endif

namespace sw::map {
namespace {
namespace fs = std::filesystem;
constexpr double kPi = 3.14159265358979323846;
constexpr int kTile = 256;
constexpr size_t kMaxTextures = 160;
constexpr int kWorkers = 2;
const char* const kUserAgent = "Signalwerk/1.0 (+https://github.com/andreasjknapp-web/Signalwerk)";

fs::path u8p(const std::string& s) { return fs::path(std::u8string(s.begin(), s.end())); }
std::string p8(const fs::path& p) { const auto u = p.u8string(); return std::string(u.begin(), u.end()); }

uint64_t key(int z, int x, int y) { return ((uint64_t)z << 48) | ((uint64_t)(uint32_t)x << 24) | (uint32_t)y; }

struct Decoded { uint64_t k; std::vector<unsigned char> rgba; };
struct Tex { ImTextureData* t = nullptr; int lastUsed = 0; };

std::mutex mu;
std::condition_variable cv;
std::deque<uint64_t> queue;           // wanted, not yet worked on
std::set<uint64_t> pending;           // queued or being worked on
std::set<uint64_t> failed;            // not on disk, could not be fetched (this session)
std::deque<Decoded> ready;            // decoded, waiting for a texture (UI thread)
std::map<uint64_t, Tex> textures;     // on the GPU (UI thread only)
std::vector<std::thread> workers;
bool quit = false;
std::atomic<bool> onlineFlag{true};
std::atomic<int> blocked{0};
std::atomic<int> downloads{0};
std::string cache;
int frameNo = 0;

std::string defaultCache() {
#ifdef _WIN32
    if (const wchar_t* la = _wgetenv(L"LOCALAPPDATA")) return p8(fs::path(la) / L"Signalwerk" / L"Kacheln");
#else
    if (const char* h = std::getenv("HOME")) return p8(fs::path(h) / ".cache" / "signalwerk" / "tiles");
#endif
    return p8(fs::temp_directory_path() / "signalwerk_tiles");
}

bool readFile(const std::string& path, std::vector<unsigned char>& out) {
    std::error_code ec;
    const auto n = fs::file_size(u8p(path), ec);
    if (ec || n < 64 || n > (8u << 20)) return false;
#ifdef _WIN32
    FILE* f = _wfopen(u8p(path).wstring().c_str(), L"rb");
#else
    FILE* f = std::fopen(path.c_str(), "rb");
#endif
    if (!f) return false;
    out.resize((size_t)n);
    const bool ok = std::fread(out.data(), 1, out.size(), f) == out.size();
    std::fclose(f);
    return ok;
}
bool writeFile(const std::string& path, const std::vector<unsigned char>& d) {
    std::error_code ec;
    fs::create_directories(u8p(path).parent_path(), ec);
    const std::string part = path + ".part";
#ifdef _WIN32
    FILE* f = _wfopen(u8p(part).wstring().c_str(), L"wb");
#else
    FILE* f = std::fopen(part.c_str(), "wb");
#endif
    if (!f) return false;
    const bool ok = std::fwrite(d.data(), 1, d.size(), f) == d.size();
    std::fclose(f);
    if (!ok) return false;
    fs::rename(u8p(part), u8p(path), ec);
    return !ec;
}

#ifdef _WIN32
// one tile from tile.openstreetmap.org; the HTTP status (0: no connection)
int httpGetTile(int z, int x, int y, std::vector<unsigned char>& body) {
    static HINTERNET session = nullptr;
    static std::once_flag once;
    std::call_once(once, [] {
        std::wstring ua(kUserAgent, kUserAgent + std::strlen(kUserAgent));
        session = WinHttpOpen(ua.c_str(), WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY, WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0);
        if (session) WinHttpSetTimeouts(session, 5000, 8000, 8000, 12000);
    });
    if (!session) return 0;
    int status = 0;
    HINTERNET con = WinHttpConnect(session, L"tile.openstreetmap.org", INTERNET_DEFAULT_HTTPS_PORT, 0);
    if (!con) return 0;
    wchar_t path[64];
    std::swprintf(path, 64, L"/%d/%d/%d.png", z, x, y);
    HINTERNET req = WinHttpOpenRequest(con, L"GET", path, nullptr, WINHTTP_NO_REFERER, WINHTTP_DEFAULT_ACCEPT_TYPES, WINHTTP_FLAG_SECURE);
    if (req && WinHttpSendRequest(req, WINHTTP_NO_ADDITIONAL_HEADERS, 0, WINHTTP_NO_REQUEST_DATA, 0, 0, 0) && WinHttpReceiveResponse(req, nullptr)) {
        DWORD st = 0, len = sizeof st;
        WinHttpQueryHeaders(req, WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER, WINHTTP_HEADER_NAME_BY_INDEX, &st, &len, WINHTTP_NO_HEADER_INDEX);
        status = (int)st;
        if (status == 200) {
            for (;;) {
                DWORD avail = 0;
                if (!WinHttpQueryDataAvailable(req, &avail) || avail == 0) break;
                const size_t at = body.size();
                body.resize(at + avail);
                DWORD got = 0;
                if (!WinHttpReadData(req, body.data() + at, avail, &got)) { status = 0; break; }
                body.resize(at + got);
                if (body.size() > (4u << 20)) { status = 0; break; }
            }
        }
    }
    if (req) WinHttpCloseHandle(req);
    WinHttpCloseHandle(con);
    return status;
}
#else
int httpGetTile(int, int, int, std::vector<unsigned char>&) { return 0; }   // Linux (tests, preview): the cache only
#endif

void work() {
    for (;;) {
        uint64_t k;
        {
            std::unique_lock<std::mutex> lk(mu);
            cv.wait(lk, [] { return quit || !queue.empty(); });
            if (quit) return;
            k = queue.back();   // newest first: what is on the screen now
            queue.pop_back();
        }
        const int z = (int)(k >> 48), x = (int)((k >> 24) & 0xFFFFFF), y = (int)(k & 0xFFFFFF);
        const std::string path = tilePath(z, x, y);
        std::vector<unsigned char> png;
        bool ok = readFile(path, png);
        if (!ok && onlineFlag.load() && !blocked.load()) {
            downloads++;
            const int st = httpGetTile(z, x, y, png);
            downloads--;
            if (st == 403 || st == 429) blocked.store(st);
            ok = st == 200 && png.size() > 64;
            if (ok) writeFile(path, png);
        }
        Decoded d{k, {}};
        if (ok) {
            int w = 0, h = 0, n = 0;
            unsigned char* px = stbi_load_from_memory(png.data(), (int)png.size(), &w, &h, &n, 4);
            if (px && w == kTile && h == kTile) d.rgba.assign(px, px + (size_t)kTile * kTile * 4);
            else ok = false;
            if (px) stbi_image_free(px);
        }
        std::lock_guard<std::mutex> lk(mu);
        pending.erase(k);
        if (ok) ready.push_back(std::move(d));
        else failed.insert(k);
    }
}
void startWorkers() {
    if (!workers.empty()) return;
    if (cache.empty()) cache = defaultCache();
    for (int i = 0; i < kWorkers; i++) workers.emplace_back(work);
}
void want(uint64_t k) {
    std::lock_guard<std::mutex> lk(mu);
    if (pending.count(k) || failed.count(k)) return;
    pending.insert(k);
    queue.push_back(k);
    while (queue.size() > 64) { pending.erase(queue.front()); queue.pop_front(); }   // scrolled past: forget the oldest wishes
    cv.notify_one();
}
// decoded tiles into textures (UI thread), a few per frame; the least recently drawn go when there are too many
void upload() {
    for (int i = 0; i < 6; i++) {
        Decoded d;
        {
            std::lock_guard<std::mutex> lk(mu);
            if (ready.empty()) break;
            d = std::move(ready.front());
            ready.pop_front();
        }
        Tex& t = textures[d.k];
        if (!t.t) t.t = ui::takeTexture(kTile, kTile);
        for (int y = 0; y < kTile; y++) std::memcpy(t.t->GetPixelsAt(0, y), d.rgba.data() + (size_t)y * kTile * 4, kTile * 4);
        ui::queueTextureRows(t.t, 0, kTile);
        t.lastUsed = frameNo;
    }
    while (textures.size() > kMaxTextures) {
        auto old = textures.begin();
        for (auto it = textures.begin(); it != textures.end(); ++it) if (it->second.lastUsed < old->second.lastUsed) old = it;
        if (old->second.lastUsed >= frameNo - 1) break;   // all on the screen
        ui::releaseTexture(old->second.t);
        textures.erase(old);
    }
}
}  // namespace

double lonToX(double lon, int z) { return (lon + 180.0) / 360.0 * kTile * std::ldexp(1.0, z); }
double latToY(double lat, int z) {
    const double l = std::clamp(lat, -85.05112878, 85.05112878) * kPi / 180.0;
    return (1.0 - std::log(std::tan(l) + 1.0 / std::cos(l)) / kPi) / 2.0 * kTile * std::ldexp(1.0, z);
}
double xToLon(double x, int z) { return x / (kTile * std::ldexp(1.0, z)) * 360.0 - 180.0; }
double yToLat(double y, int z) { const double n = kPi - 2.0 * kPi * y / (kTile * std::ldexp(1.0, z)); return 180.0 / kPi * std::atan(std::sinh(n)); }

ImVec2 Proj::operator()(double lat, double lon) const {
    return ImVec2((float)(p0.x + size.x * 0.5 + lonToX(lon, zoom) - cx), (float)(p0.y + size.y * 0.5 + latToY(lat, zoom) - cy));
}
void Proj::unproject(ImVec2 p, double& lat, double& lon) const {
    lon = xToLon(cx + (p.x - p0.x - size.x * 0.5), zoom);
    lat = yToLat(cy + (p.y - p0.y - size.y * 0.5), zoom);
}
float Proj::pxPerKm(double lat) const {
    const double worldKm = 40075.016686 * std::cos(lat * kPi / 180.0);
    return (float)(kTile * std::ldexp(1.0, zoom) / std::max(1.0, worldKm));
}

std::string tilePath(int z, int x, int y) {
    std::lock_guard<std::mutex> lk(mu);
    if (cache.empty()) cache = defaultCache();
    return p8(u8p(cache) / std::to_string(z) / std::to_string(x) / (std::to_string(y) + ".png"));
}
void setOnline(bool on) { onlineFlag.store(on); if (on) { std::lock_guard<std::mutex> lk(mu); failed.clear(); } }
bool online() { return onlineFlag.load(); }
int blockedCode() { return blocked.load(); }
std::string cacheDir() { std::lock_guard<std::mutex> lk(mu); if (cache.empty()) cache = defaultCache(); return cache; }
void setCacheDir(const std::string& d) { std::lock_guard<std::mutex> lk(mu); cache = d; failed.clear(); }
void shutdown() {
    { std::lock_guard<std::mutex> lk(mu); quit = true; }
    cv.notify_all();
    for (auto& w : workers) if (w.joinable()) w.join();
    workers.clear();
    std::lock_guard<std::mutex> lk(mu);
    quit = false;
    queue.clear(); pending.clear();
}
void requestTile(int z, int x, int y) { startWorkers(); want(key(z, x, y)); }
bool tileReady(int z, int x, int y) {
    const uint64_t k = key(z, x, y);
    std::lock_guard<std::mutex> lk(mu);
    for (const auto& d : ready) if (d.k == k) return true;
    return textures.count(k) > 0;
}

Result begin(const char* id, View& v, ImVec2 size) {
    startWorkers();
    frameNo++;
    upload();
    Result r;
    v.zoom = std::clamp(v.zoom, kMinZoom, kMaxZoom);
    const ImVec2 p0 = ImGui::GetCursorScreenPos();
    size.x = std::max(size.x, 80.f); size.y = std::max(size.y, 80.f);
    ImGui::InvisibleButton(id, size);
    r.hovered = ImGui::IsItemHovered();
    ImGuiIO& io = ImGui::GetIO();
    // drag: move; wheel: zoom around the pointer
    double cx = lonToX(v.lon, v.zoom), cy = latToY(v.lat, v.zoom);
    if (ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Left, 2.f)) {
        cx -= io.MouseDelta.x; cy -= io.MouseDelta.y;
        const double world = kTile * std::ldexp(1.0, v.zoom);
        cy = std::clamp(cy, 0.0, world);
        cx = std::fmod(std::fmod(cx, world) + world, world);
        v.lon = xToLon(cx, v.zoom); v.lat = yToLat(cy, v.zoom);
    }
    if (ImGui::IsItemDeactivated() && io.MouseDragMaxDistanceSqr[0] < 16.f && r.hovered) { r.clicked = true; r.clickPos = io.MouseClickedPos[0]; }
    if (r.hovered && io.MouseWheel != 0) {
        const int nz = std::clamp(v.zoom + (io.MouseWheel > 0 ? 1 : -1), kMinZoom, kMaxZoom);
        if (nz != v.zoom) {
            // keep the point under the pointer where it is
            const double mx = io.MousePos.x - p0.x - size.x * 0.5, my = io.MousePos.y - p0.y - size.y * 0.5;
            const double plon = xToLon(cx + mx, v.zoom), plat = yToLat(cy + my, v.zoom);
            v.zoom = nz;
            cx = lonToX(plon, nz) - mx; cy = latToY(plat, nz) - my;
            v.lon = xToLon(cx, nz); v.lat = yToLat(cy, nz);
        }
    }
    cx = lonToX(v.lon, v.zoom); cy = latToY(v.lat, v.zoom);
    r.proj.p0 = p0; r.proj.size = size; r.proj.cx = cx; r.proj.cy = cy; r.proj.zoom = v.zoom;

    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p1(p0.x + size.x, p0.y + size.y);
    dl->PushClipRect(p0, p1, true);
    dl->AddRectFilled(p0, p1, col::rgb(22, 30, 40));
    // the coarse outline: always under the tiles, what remains without them
    for (const auto& poly : dect2::worldOutline()) {
        std::vector<ImVec2> pts;
        pts.reserve(poly.size() + 1);
        for (const auto& [lon, lat] : poly) pts.push_back(r.proj(lat, lon));
        if (!pts.empty()) pts.push_back(pts.front());
        dl->AddPolyline(pts.data(), (int)pts.size(), col::rgb(70, 82, 96), 0, 1.2f);
    }
    // the tiles on the screen
    const int n = 1 << v.zoom;
    const int tx0 = (int)std::floor((cx - size.x * 0.5) / kTile), tx1 = (int)std::floor((cx + size.x * 0.5) / kTile);
    const int ty0 = std::max(0, (int)std::floor((cy - size.y * 0.5) / kTile)), ty1 = std::min(n - 1, (int)std::floor((cy + size.y * 0.5) / kTile));
    const ImU32 tint = col::rgb(165, 170, 180);   // a little darker: the marks stay readable on the bright OpenStreetMap style
    for (int ty = ty0; ty <= ty1; ty++)
        for (int tx = tx0; tx <= tx1; tx++) {
            const int wx = ((tx % n) + n) % n;
            const uint64_t k = key(v.zoom, wx, ty);
            const ImVec2 a((float)(p0.x + size.x * 0.5 + tx * kTile - cx), (float)(p0.y + size.y * 0.5 + ty * kTile - cy));
            auto it = textures.find(k);
            if (it != textures.end()) { it->second.lastUsed = frameNo; dl->AddImage(it->second.t->GetTexRef(), a, ImVec2(a.x + kTile, a.y + kTile), ImVec2(0, 0), ImVec2(1, 1), tint); }
            else want(k);
        }
    return r;
}

void end(const Result& r) {
    ImDrawList* dl = ImGui::GetWindowDrawList();
    const ImVec2 p0 = r.proj.p0, p1(p0.x + r.proj.size.x, p0.y + r.proj.size.y);
    const char* credit = "© OpenStreetMap-Mitwirkende";
    const ImVec2 ts = ImGui::CalcTextSize(credit);
    dl->AddRectFilled(ImVec2(p1.x - ts.x - 10, p1.y - ts.y - 6), p1, col::rgb(20, 23, 28, 200));
    dl->AddText(ImVec2(p1.x - ts.x - 5, p1.y - ts.y - 3), col::dim, credit);
    std::string state;
    if (blocked.load()) state = "Kartenserver lehnt ab (" + std::to_string(blocked.load()) + "): nur gespeicherte Kacheln";
    else if (!onlineFlag.load()) state = "Karte offline: nur gespeicherte Kacheln";
    else if (downloads.load() > 0) state = "lädt Kacheln …";
    if (!state.empty()) {
        const ImVec2 s2 = ImGui::CalcTextSize(state.c_str());
        dl->AddRectFilled(ImVec2(p0.x, p1.y - s2.y - 6), ImVec2(p0.x + s2.x + 10, p1.y), col::rgb(20, 23, 28, 200));
        dl->AddText(ImVec2(p0.x + 5, p1.y - s2.y - 3), col::dim, state.c_str());
    }
    dl->PopClipRect();
}

}  // namespace sw::map
