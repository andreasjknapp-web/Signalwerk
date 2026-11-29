// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: a map for the modules (ADS-B, later AIS and APRS). OpenStreetMap tiles in Web Mercator, fetched once and kept in a cache
// on this computer (Windows: %LOCALAPPDATA%\Signalwerk\Kacheln); without tiles (offline, or nothing fetched yet) a coarse world outline.
// Drag: move, mouse wheel: zoom around the pointer. The tile server sees only which tiles are asked for (the area looked at), never
// what the receiver hears. The OpenStreetMap tile usage policy is kept: a clear User-Agent, every tile from the cache when it is there,
// at most two downloads at a time, no bulk download, and after a 403 / 429 no more requests this session.
#pragma once
#include "imgui.h"
#include <string>

namespace sw::map {

constexpr int kMinZoom = 3, kMaxZoom = 15;

struct View {
    double lat = 51.0, lon = 10.0;   // the centre
    int zoom = 7;
};

// where things are on the screen for one drawn map
struct Proj {
    ImVec2 p0, size;
    double cx = 0, cy = 0;           // world pixels of the centre at this zoom
    int zoom = 7;
    ImVec2 operator()(double lat, double lon) const;
    void unproject(ImVec2 p, double& lat, double& lon) const;
    float pxPerKm(double lat) const;   // screen pixels per kilometre at a latitude
    bool inside(ImVec2 p, float margin = 0) const { return p.x >= p0.x - margin && p.y >= p0.y - margin && p.x <= p0.x + size.x + margin && p.y <= p0.y + size.y + margin; }
};

struct Result {
    Proj proj;
    bool clicked = false;            // clicked (not dragged)
    ImVec2 clickPos;
    bool hovered = false;
};

// draws the background (tiles or outline) into a child area of `size`, handles drag and zoom; the caller then draws its marks on
// ImGui::GetWindowDrawList() with the clip rect still set and calls end().
Result begin(const char* id, View& v, ImVec2 size);
void end(const Result& r);           // the credit line, the state of the tiles; pops the clip rect

void setOnline(bool on);             // fetch missing tiles from the tile server (else the cache only)
bool online();
int blockedCode();                   // 403 / 429 from the server this session (no more requests), else 0
std::string cacheDir();
void setCacheDir(const std::string& dir);   // tests
void shutdown();                     // stop the downloader (program end)

// pure helpers (tests)
double lonToX(double lon, int zoom);   // world pixels
double latToY(double lat, int zoom);
double xToLon(double x, int zoom);
double yToLat(double y, int zoom);
std::string tilePath(int z, int x, int y);   // in cacheDir()
bool tileReady(int z, int x, int y);         // tests: the tile is decoded and waiting for (or already in) a texture
void requestTile(int z, int x, int y);       // tests

}  // namespace sw::map
