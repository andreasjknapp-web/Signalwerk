// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: the map behind ADS-B. Web Mercator both ways (also at the edges and across zoom levels), the place of a tile in the cache,
// and a tile from the cache decoded without the network (the downloader is off: the cache only).
#include "ui/map_view.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <thread>
#include <vector>
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)
using namespace sw;

int main() {
    // Web Mercator: known points and the way back
    CHECK(std::fabs(map::lonToX(0, 0) - 128) < 1e-9 && std::fabs(map::latToY(0, 0) - 128) < 1e-9, "the equator / Greenwich at zoom 0");
    CHECK(std::fabs(map::lonToX(-180, 3)) < 1e-9 && std::fabs(map::lonToX(180, 3) - 2048) < 1e-9, "the date line");
    // Frankfurt is in tile 8/134/86 (as the OpenStreetMap tile calculators say)
    const int z = 8;
    CHECK((int)(map::lonToX(8.6821, z) / 256) == 134 && (int)(map::latToY(50.1109, z) / 256) == 86, "Frankfurt tile %d/%d", (int)(map::lonToX(8.6821, z) / 256), (int)(map::latToY(50.1109, z) / 256));
    for (double lat : {-80.0, -33.9, 0.0, 51.0, 70.5, 85.0})
        for (double lon : {-179.5, -73.9, 0.0, 10.0, 151.2})
            for (int zz : {3, 9, 15}) {
                const double la = map::yToLat(map::latToY(lat, zz), zz), lo = map::xToLon(map::lonToX(lon, zz), zz);
                CHECK(std::fabs(la - lat) < 1e-9 && std::fabs(lo - lon) < 1e-9, "round trip %.2f %.2f z%d", lat, lon, zz);
            }
    // a projection centred on Kassel: the centre in the middle, 100 km to the east at about 100 km * px/km
    map::Proj P;
    P.p0 = ImVec2(10, 20); P.size = ImVec2(800, 600); P.zoom = 9;
    P.cx = map::lonToX(9.5, 9); P.cy = map::latToY(51.3, 9);
    const ImVec2 c = P(51.3, 9.5);
    CHECK(std::fabs(c.x - 410) < 0.01 && std::fabs(c.y - 320) < 0.01, "centre at %.2f %.2f", c.x, c.y);
    const double dLon = 100.0 / (111.32 * std::cos(51.3 * 3.14159265358979 / 180));
    const ImVec2 e = P(51.3, 9.5 + dLon);
    CHECK(std::fabs((e.x - c.x) - 100 * P.pxPerKm(51.3)) < 1.0, "100 km east: %.1f px, expected %.1f", e.x - c.x, 100 * P.pxPerKm(51.3));
    double la, lo;
    P.unproject(e, la, lo);
    CHECK(std::fabs(la - 51.3) < 1e-6 && std::fabs(lo - (9.5 + dLon)) < 1e-6, "unproject");
    // a tile from the cache (the downloader off): written as PNG, read back and decoded
    namespace fs = std::filesystem;
    const fs::path dir = fs::temp_directory_path() / "signalwerk_test_tiles";
    fs::remove_all(dir);
    map::setCacheDir(dir.string());
    map::setOnline(false);
    const std::string p = map::tilePath(8, 134, 86);
    CHECK(p.find("8") != std::string::npos && p.find("134") != std::string::npos && p.size() > 4 && p.substr(p.size() - 6) == "86.png", "tile path %s", p.c_str());
    fs::create_directories(fs::path(p).parent_path());
    std::vector<unsigned char> px(256 * 256 * 3);
    for (int i = 0; i < 256 * 256; i++) { px[i * 3] = (unsigned char)(i % 256); px[i * 3 + 1] = (unsigned char)(i / 256); px[i * 3 + 2] = 128; }
    CHECK(stbi_write_png(p.c_str(), 256, 256, 3, px.data(), 256 * 3) != 0, "writing the test tile");
    map::requestTile(8, 134, 86);
    map::requestTile(8, 135, 86);   // not in the cache and offline: never ready
    bool ok = false;
    for (int i = 0; i < 300 && !ok; i++) { std::this_thread::sleep_for(std::chrono::milliseconds(10)); ok = map::tileReady(8, 134, 86); }
    CHECK(ok, "cached tile not decoded");
    CHECK(!map::tileReady(8, 135, 86), "a tile that is not there came out");
    map::shutdown();
    fs::remove_all(dir);
    std::printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
