// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: draws the main window into a PNG without a screen (for checking the layout on a build machine). The default chain runs
// with the test signal in place of the audio input, so boxes, levels and the spectrum show real values.
// Usage: signalwerk_preview out.png [width height [selected-module-type]]
#include "core/rack.h"
#include "modules/modules.h"
#include "ui/rack_ui.h"
#include "ui/widgets.h"
#include "imgui.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <string>
#include <vector>
#include <thread>
#include <chrono>
#define STB_IMAGE_WRITE_IMPLEMENTATION
#include "stb_image_write.h"

namespace {
struct Tex { int w = 0, h = 0; std::vector<unsigned char> rgba; };
std::map<ImTextureID, Tex> g_tex;
ImTextureID g_next = 1;

void updateTextures(ImDrawData* dd) {
    if (!dd->Textures) return;
    for (ImTextureData* t : *dd->Textures) {
        if (t->Status == ImTextureStatus_WantCreate || t->Status == ImTextureStatus_WantUpdates) {
            if (t->Status == ImTextureStatus_WantCreate) t->SetTexID(g_next++);
            Tex& x = g_tex[t->GetTexID()];
            x.w = t->Width; x.h = t->Height; x.rgba.resize((size_t)x.w * x.h * 4);
            const unsigned char* src = (const unsigned char*)t->GetPixels();
            for (int i = 0; i < x.w * x.h; i++) {
                if (t->Format == ImTextureFormat_Alpha8) { x.rgba[(size_t)i * 4] = x.rgba[(size_t)i * 4 + 1] = x.rgba[(size_t)i * 4 + 2] = 255; x.rgba[(size_t)i * 4 + 3] = src[i]; }
                else std::memcpy(&x.rgba[(size_t)i * 4], &src[(size_t)i * 4], 4);
            }
            t->SetStatus(ImTextureStatus_OK);
        } else if (t->Status == ImTextureStatus_WantDestroy) {
            g_tex.erase(t->GetTexID()); t->SetTexID(ImTextureID_Invalid); t->SetStatus(ImTextureStatus_Destroyed);
        }
    }
}

void tri(std::vector<float>& img, int W, int H, const ImDrawVert& a, const ImDrawVert& b, const ImDrawVert& c, const Tex* tx, const ImVec4& clip) {
    const float x0 = std::max({clip.x, 0.f, std::min({a.pos.x, b.pos.x, c.pos.x})}), x1 = std::min({clip.z, (float)W, std::max({a.pos.x, b.pos.x, c.pos.x})});
    const float y0 = std::max({clip.y, 0.f, std::min({a.pos.y, b.pos.y, c.pos.y})}), y1 = std::min({clip.w, (float)H, std::max({a.pos.y, b.pos.y, c.pos.y})});
    if (x1 <= x0 || y1 <= y0) return;
    const float area = (b.pos.x - a.pos.x) * (c.pos.y - a.pos.y) - (b.pos.y - a.pos.y) * (c.pos.x - a.pos.x);
    if (std::fabs(area) < 1e-8f) return;
    auto colf = [](ImU32 u, int k) { return ((u >> (8 * k)) & 0xFF) / 255.f; };
    for (int y = (int)y0; y < (int)std::ceil(y1); y++)
        for (int x = (int)x0; x < (int)std::ceil(x1); x++) {
            const float px = x + 0.5f, py = y + 0.5f;
            const float w0 = ((b.pos.x - px) * (c.pos.y - py) - (b.pos.y - py) * (c.pos.x - px)) / area;
            const float w1 = ((c.pos.x - px) * (a.pos.y - py) - (c.pos.y - py) * (a.pos.x - px)) / area;
            const float w2 = 1.f - w0 - w1;
            if (w0 < -1e-4f || w1 < -1e-4f || w2 < -1e-4f) continue;
            float col[4];
            for (int k = 0; k < 4; k++) col[k] = w0 * colf(a.col, k) + w1 * colf(b.col, k) + w2 * colf(c.col, k);
            if (tx && tx->w > 0) {
                const float u = (w0 * a.uv.x + w1 * b.uv.x + w2 * c.uv.x) * tx->w - 0.5f, v = (w0 * a.uv.y + w1 * b.uv.y + w2 * c.uv.y) * tx->h - 0.5f;
                const int iu = (int)std::floor(u), iv = (int)std::floor(v);
                const float fu = u - iu, fv = v - iv;
                float s[4] = {0, 0, 0, 0};
                for (int dy = 0; dy < 2; dy++) for (int dx = 0; dx < 2; dx++) {
                    const int xx = std::clamp(iu + dx, 0, tx->w - 1), yy = std::clamp(iv + dy, 0, tx->h - 1);
                    const float wgt = (dx ? fu : 1 - fu) * (dy ? fv : 1 - fv);
                    for (int k = 0; k < 4; k++) s[k] += wgt * tx->rgba[((size_t)yy * tx->w + xx) * 4 + k] / 255.f;
                }
                for (int k = 0; k < 4; k++) col[k] *= s[k];
            }
            float* d = &img[((size_t)y * W + x) * 3];
            for (int k = 0; k < 3; k++) d[k] = d[k] * (1 - col[3]) + col[k] * col[3];
        }
}

void render(ImDrawData* dd, std::vector<float>& img, int W, int H) {
    for (int n = 0; n < dd->CmdListsCount; n++) {
        const ImDrawList* cl = dd->CmdLists[n];
        for (const ImDrawCmd& cmd : cl->CmdBuffer) {
            if (cmd.UserCallback) continue;
            auto it = g_tex.find(cmd.GetTexID());
            const Tex* tx = it == g_tex.end() ? nullptr : &it->second;
            for (unsigned i = 0; i + 2 < cmd.ElemCount; i += 3) {
                const ImDrawIdx* idx = &cl->IdxBuffer[(int)(cmd.IdxOffset + i)];
                tri(img, W, H, cl->VtxBuffer[(int)(cmd.VtxOffset + idx[0])], cl->VtxBuffer[(int)(cmd.VtxOffset + idx[1])], cl->VtxBuffer[(int)(cmd.VtxOffset + idx[2])], tx, cmd.ClipRect);
            }
        }
    }
}
}  // namespace

int main(int argc, char** argv) {
    const char* outPath = argc > 1 ? argv[1] : "preview.png";
    const int W = argc > 3 ? std::atoi(argv[2]) : 1440, H = argc > 3 ? std::atoi(argv[3]) : 900;
    const std::string sel = argc > 4 ? argv[4] : "cleanup";
    // a private settings folder, so the preview never touches real chains
    setenv("XDG_CONFIG_HOME", "/tmp/signalwerk_preview_cfg", 1);
    std::system("rm -rf /tmp/signalwerk_preview_cfg");

    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.IniFilename = nullptr;
    io.DisplaySize = ImVec2((float)W, (float)H);
    io.BackendFlags |= ImGuiBackendFlags_RendererHasTextures;
    io.DeltaTime = 1.f / 60.f;
    sw::setupUi(1.f);

    sw::Rack rack;
    sw::AppSettings s;
    s.chainName = "KW-Radio";
    sw::RackUi ui(rack, s);
    // the test signal instead of the audio input (no sound devices here)
    sw::Module* in = nullptr;
    for (sw::Module* m : rack.modules()) if (std::string(m->typeId()) == "audio_in") in = m;
    sw::Module* gen = rack.add("test_signal", 40, 300);
    if (in && gen) {
        for (const auto& c : rack.cables()) if (c.fromModule == in->id) rack.connect(gen->id, 0, c.toModule, c.toPort, nullptr);
        gen->x = in->x; gen->y = in->y + 150;
    }
    // stage 2: a level meter between the filters and the speaker
    {
        sw::Module *ctl = nullptr, *spk = nullptr;
        for (sw::Module* m : rack.modules()) { if (std::string(m->typeId()) == "control") ctl = m; if (std::string(m->typeId()) == "speaker") spk = m; }
        sw::Module* lm = rack.add("level_meter", 520, 330);
        if (ctl && spk && lm) { rack.connect(ctl->id, 0, lm->id, 0, nullptr); spk->y = 50; }
    }
    // stage 3: an IQ chain (test band -> noise blanker -> explorer -> receiver -> filters -> speaker)
    if (argc > 5 && std::string(argv[5]).rfind("iq", 0) == 0) {
        rack.clear();
        sw::Module* src = rack.add("iq_test", 30, 50);
        sw::Module* nb = rack.add("iq_nb", 30, 230);
        sw::Module* ex = rack.add("iq_explorer", 275, 50);
        sw::Module* rx = rack.add("receiver", 520, 50);
        sw::Module* cl = rack.add("cleanup", 520, 230);
        sw::Module* sp = rack.add("speaker", 765, 50);
        rack.connect(src->id, 0, nb->id, 0, nullptr);
        rack.connect(nb->id, 0, ex->id, 0, nullptr);
        rack.connect(ex->id, 0, rx->id, 0, nullptr);
        rack.connect(rx->id, 0, cl->id, 0, nullptr);
        rack.connect(cl->id, 0, sp->id, 0, nullptr);
        sw::receiverSetForTest(rx, 1, 7.1e6 - 20000);
        sw::explorerClick(ex, 7.1e6 + 50000);
        if (std::string(argv[5]) == "iqmeter") {   // stage 4: two instruments after the explorer
            sw::Module* fa = rack.add("iq_freqacc", 275, 300);
            sw::Module* bi = rack.add("iq_birdie", 520, 400);
            rack.connect(ex->id, 0, fa->id, 0, nullptr);
            rack.connect(nb->id, 0, bi->id, 0, nullptr);
            sw::iqMeterSetFreq(fa, 7.1e6 + 10000);
            for (auto& f : fa->fields()) if (f.key == "folgt_klicks") f.set("0");
        }
        if (std::string(argv[5]) == "iqbig") for (auto& f : ex->fields()) if (f.key == "grosses_fenster") f.set("1");
    }
    // stage 4, package 2: analyser (synthetic band) and workbench (a 2-FSK recording, measured and demodulated)
    sw::Module* analyser = nullptr;
    if (argc > 5 && std::string(argv[5]).rfind("analyser", 0) == 0) {
        analyser = rack.add("spectrum_analyser", 275, 420);
        sw::analyserUseFake(analyser, 86e6, 108e6);
        analyser->start(nullptr);
        for (int i = 0; i < 100 && sw::analyserSweeps(analyser) < 12; i++) std::this_thread::sleep_for(std::chrono::milliseconds(50));
        if (std::string(argv[5]) == "analyserbig") for (auto& f : analyser->fields()) if (f.key == "grosses_fenster") f.set("1");
    }
    if (argc > 6 && std::string(argv[5]) == "workbench") {
        sw::Module* w = rack.add("workbench", 275, 420);
        sw::workbenchOpen(w, argv[6]);
        sw::workbenchSelect(w, 4800, 4800 + 48000 * 2, 0, 0);
        double obw = 0, baud = 0;
        sw::workbenchMeasureText(w, &obw, &baud);
        sw::workbenchDemodBits(w, 6, 1200, nullptr);
        if (argc > 7) sw::workbenchShowTab(w, std::atoi(argv[7]));
        for (auto& f : w->fields()) if (f.key == "fenster") f.set("1");
    }
    for (sw::Module* m : rack.modules()) if (std::string(m->typeId()) == sel) ui.selected = m->id;
    for (int i = 0; i < (argc > 5 && std::string(argv[5]) == "iqmeter" ? 1500 : 400); i++) rack.processBlock();   // seconds of signal

    for (int f = 0; f < 140; f++) {   // enough frames for a waterfall
        io.MousePos = ImVec2(-1, -1);
        ImGui::NewFrame();
        ui.draw();
        ImGui::Render();
        updateTextures(ImGui::GetDrawData());
        for (int i = 0; i < 5; i++) rack.processBlock();
        if (f == 60 && argc > 5 && std::string(argv[5]) == "workbench") std::this_thread::sleep_for(std::chrono::milliseconds(800));   // the spectrogram thread
    }
    if (analyser) analyser->stop();
    std::vector<float> img((size_t)W * H * 3, 0.f);
    render(ImGui::GetDrawData(), img, W, H);
    std::vector<unsigned char> px(img.size());
    for (size_t i = 0; i < img.size(); i++) px[i] = (unsigned char)std::clamp(img[i] * 255.f + 0.5f, 0.f, 255.f);
    stbi_write_png(outPath, W, H, 3, px.data(), W * 3);
    std::printf("wrote %s (%dx%d)\n", outPath, W, H);
    ImGui::DestroyContext();
    return 0;
}
