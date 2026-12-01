// SPDX-License-Identifier: GPL-3.0-or-later
// Paket 10a: the weather fax gallery – the saved charts in time order, the film of one chart (same transmission time +-10 min).
#include "modules/modules.h"
#include <cstdio>
#include <filesystem>
#include <string>
#include <vector>

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)

int main() {
    namespace fs = std::filesystem;
    const fs::path d = fs::temp_directory_path() / "sw_fax_gallery";
    { std::error_code ec; fs::remove_all(d, ec); }
    fs::create_directories(d);
    for (const char* n : {"Wetterfax_2026-12-01_052312.png", "Wetterfax_2026-11-30_052401.png", "Wetterfax_2026-11-29_052250.png",
                          "Wetterfax_2026-11-30_184501.png", "Wetterfax_2026-12-01_184455.png", "Wetterfax_2026-12-02_000501.png",
                          "anderes.png", "Wetterfax_kaputt.png"}) {
        FILE* f = std::fopen((d / n).string().c_str(), "wb");
        if (f) std::fclose(f);
    }
    const std::string dir = d.string();
    auto all = sw::faxTestFilm(dir, -1, false);
    CHECK(all.size() == 6, "6 charts (%d)", (int)all.size());
    CHECK(!all.empty() && all.front() == "29.11.2026  05:22" && all.back() == "02.12.2026  00:05", "in time order: %s .. %s", all.empty() ? "" : all.front().c_str(), all.empty() ? "" : all.back().c_str());
    // the film of the 05:2x chart: three days
    auto film = sw::faxTestFilm(dir, 3, true);   // index 3 = 01.12. 05:23
    CHECK(film.size() == 3, "same chart on 3 days (%d)", (int)film.size());
    // the 18:45 chart: two days
    film = sw::faxTestFilm(dir, 2, true);        // index 2 = 30.11. 18:45
    CHECK(film.size() == 2, "18:45 chart on 2 days (%d)", (int)film.size());
    { std::error_code ec; fs::remove_all(d, ec); }
    std::printf(fails ? "test_fax_gallery: %d FAIL\n" : "test_fax_gallery: ok\n", fails);
    return fails ? 1 : 0;
}
