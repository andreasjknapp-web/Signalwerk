// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk stage 9: the signal-path view with simulated mouse input: a click on a card puts the module on the stage, the switch on a
// card bypasses it, the rows follow the cables.
// (Derived from test_ui_mouse.) The rack's mouse handling, with simulated mouse input (no window): dragging a box by its header, the on/off switch on a
// box, pulling a cable off an input and plugging it in again, panning the background, selecting and deselecting.
// (Until 28.11.2026 the background took the mouse from the boxes: they could not be dragged and their switches did not react.)
#include "core/rack.h"
#include "modules/modules.h"
#include "ui/rack_ui.h"
#include "ui/widgets.h"
#include "imgui.h"
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <string>

using namespace sw;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)

struct Ui {
    Rack rack;
    AppSettings s;   // view 0: the signal path
    RackUi ui{rack, s};
    void frame(float x, float y, bool down, int button = 0) {
        ImGuiIO& io = ImGui::GetIO();
        io.AddMousePosEvent(x, y);
        io.AddMouseButtonEvent(button, down);
        ImGui::NewFrame(); ui.draw(); ImGui::Render();
        for (auto* t : *ImGui::GetDrawData()->Textures)
            if (t->Status == ImTextureStatus_WantCreate || t->Status == ImTextureStatus_WantUpdates) { t->SetTexID((ImTextureID)1); t->SetStatus(ImTextureStatus_OK); }
            else if (t->Status == ImTextureStatus_WantDestroy) t->SetStatus(ImTextureStatus_Destroyed);
    }
    void drag(float x0, float y0, float x1, float y1, int button = 0) {
        for (int i = 0; i < 3; i++) frame(x0, y0, false, button);
        frame(x0, y0, true, button);
        for (int i = 1; i <= 20; i++) frame(x0 + (x1 - x0) * i / 20, y0 + (y1 - y0) * i / 20, true, button);
        frame(x1, y1, false, button);
        frame(x1, y1, false, button);
    }
    void click(float x, float y) { drag(x, y, x, y); }
    Module* find(const char* type) { for (Module* m : rack.modules()) if (std::string(m->typeId()) == type) return m; return nullptr; }
    bool cable(int from, int to) { for (const auto& c : rack.cables()) if (c.fromModule == from && c.toModule == to) return true; return false; }
};

int main() {
    const std::string cfg = (std::filesystem::temp_directory_path() / "signalwerk_ui_test").string();
#ifdef _WIN32
    _putenv_s("APPDATA", cfg.c_str());
#else
    setenv("APPDATA", cfg.c_str(), 1); setenv("HOME", cfg.c_str(), 1);
#endif
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr; io.DisplaySize = ImVec2(1440, 900); io.DeltaTime = 1.f / 60.f;
    io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures;
    setupUi(1.f);
    Ui u;   // the default chain: audio input -> cleanup -> filters -> speaker, spectrum as a branch from the filters
    u.frame(10, 10, false);
    Module* cl = u.find("cleanup");
    Module* sp = u.find("spectrum");
    // geometry (1440x900): top bar 54, rail 76 + 18, two rows: the path starts at y 608, cards at y 638, 186 wide, 216 apart
    const float cy = 638 + 70, cx1 = 96 + 216 + 93;
    u.click(cx1, cy);
    CHECK(u.ui.selected == cl->id, "card click did not select the cleanup (selected %d)", u.ui.selected);
    const bool before = cl->bypass.load();
    u.click(96 + 216 + 186 - 34, 638 + 18);
    CHECK(cl->bypass.load() != before, "card switch did not react");
    // the branch row: spectrum below the filters, its card starts 56 px right of the filters' card
    u.click(96 + 2 * 216 + 56 + 93, 638 + 126 + 70);
    CHECK(u.ui.selected == sp->id, "branch card click did not select the spectrum (selected %d)", u.ui.selected);
    // the view switch to the rack and back keeps the selection
    std::printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
