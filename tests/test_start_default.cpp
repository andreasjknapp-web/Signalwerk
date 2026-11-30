// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: the start. "Werkseinstellungen" on (the default): the standard chain, whatever was used last; the last session is kept as
// vorherige_sitzung.swk and loads back. Off: the last chain as before.
#include "core/rack.h"
#include "modules/modules.h"
#include "ui/rack_ui.h"
#include "imgui.h"
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)
using namespace sw;
namespace fs = std::filesystem;

static bool hasType(Rack& r, const char* t) { for (Module* m : r.modules()) if (std::string(m->typeId()) == t) return true; return false; }

int main() {
    const fs::path dir = fs::temp_directory_path() / "signalwerk_test_start";
    fs::remove_all(dir);
    fs::create_directories(dir);
#ifdef _WIN32
    _putenv_s("APPDATA", dir.string().c_str());
#else
    setenv("XDG_CONFIG_HOME", dir.string().c_str(), 1);
#endif
    ImGui::CreateContext();
    // the last session: an SDR and an ADS-B decoder
    {
        Rack r;
        Module* a = r.add("rtl_sdr", 0, 0);
        Module* b = r.add("adsb", 0, 0);
        r.connect(a->id, 0, b->id, 0, nullptr);
        CHECK(r.save((fs::path(appDataDir()) / "zuletzt.swk").string()), "saving the last session");
    }
    // the default: factory settings
    {
        AppSettings s;
        CHECK(s.startDefault, "the default is not factory settings");
        Rack r;
        RackUi ui{r, s};
        CHECK(hasType(r, "audio_in") && hasType(r, "speaker") && !hasType(r, "adsb"), "did not start with the standard chain");
        CHECK(fs::exists(fs::path(appDataDir()) / "vorherige_sitzung.swk"), "the last session was not kept");
        Rack back;
        std::string e;
        CHECK(back.load((fs::path(appDataDir()) / "vorherige_sitzung.swk").string(), &e) && hasType(back, "adsb"), "the kept session does not load: %s", e.c_str());
    }
    // the setting is remembered
    {
        AppSettings s;
        s.startDefault = false;
        CHECK(saveAppSettings(s), "saving the settings");
        AppSettings t;
        CHECK(loadAppSettings(t) && !t.startDefault, "the setting was not read back");
        Rack r;
        RackUi ui{r, t};
        CHECK(hasType(r, "adsb"), "off: the last chain did not load");
    }
    ImGui::DestroyContext();
    fs::remove_all(dir);
    std::printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
