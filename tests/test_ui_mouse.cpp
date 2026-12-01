// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: the rack's mouse handling, with simulated mouse input (no window): dragging a box by its header, the on/off switch on a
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
    AppSettings s = [] { AppSettings a; a.view = 1; return a; }();   // this test drives the rack view (boxes and cables)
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
    Ui u;   // the default chain: audio input (30,50) -> cleanup (275,50) -> filters (520,50) -> speaker (765,50), spectrum (765,200)
    u.frame(10, 10, false);
    Module* in = u.find("audio_in"); Module* cl = u.find("cleanup");
    const float top = 58;   // the canvas starts under the top bar

    // a box by its header
    u.drag(in->x + 50, top + in->y + 15, in->x + 150, top + in->y + 75);
    std::printf("box dragged to %.0f,%.0f, selected %d\n", in->x, in->y, u.ui.selected);
    CHECK(in->x > 100 && in->y > 90, "box did not move: %.0f,%.0f", in->x, in->y);
    CHECK(u.ui.selected == in->id, "box not selected");
    u.drag(in->x + 50, top + in->y + 15, in->x - 50, top + in->y - 45);   // back
    // its on/off switch (cleanup: the switch sits at the right end of the header)
    const bool was = cl->bypass.load();
    u.click(cl->x + 182, top + cl->y + 20);
    std::printf("cleanup switch: bypass %d -> %d\n", was, cl->bypass.load());
    CHECK(cl->bypass.load() != was, "switch did not react");
    u.click(cl->x + 182, top + cl->y + 20);
    // pull the cable off the cleanup input and drop it on the background: unplugged
    const float inY = top + cl->y + 64;
    CHECK(u.cable(in->id, cl->id), "default cable missing");
    u.drag(cl->x, inY, cl->x + 60, inY + 300);
    CHECK(!u.cable(in->id, cl->id), "cable still there after pulling it off");
    // plug it in again: from the audio input's output to the cleanup input
    u.drag(in->x + 210, inY, cl->x, inY);
    std::printf("cable after replug: %d\n", u.cable(in->id, cl->id));
    CHECK(u.cable(in->id, cl->id), "cable not plugged in again");
    // the background: a click deselects, a drag pans (the box then lies elsewhere on screen, its model position stays)
    u.click(700, 700);
    CHECK(u.ui.selected == 0, "click on the background did not deselect");
    const float bx = in->x, by = in->y;
    u.drag(700, 700, 800, 750);
    u.drag(in->x + 50 + 100, top + in->y + 15 + 50, in->x + 50 + 100, top + in->y + 15 + 50 + 40);   // the header, now shifted by the pan
    CHECK(in->x == bx && std::fabs(in->y - (by + 40)) < 25, "pan or drag after pan wrong: %.0f,%.0f", in->x, in->y);

    ImGui::DestroyContext();
    std::filesystem::remove_all(cfg);
    std::printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
