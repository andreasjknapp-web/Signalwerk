// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: draws the main window into a PNG without a screen (for checking the layout on a build machine). The default chain runs
// with the test signal in place of the audio input, so boxes, levels and the spectrum show real values.
// Usage: signalwerk_preview out.png [width height [selected-module-type]]
#include "ui/map_view.h"
#include "core/rack.h"
#include "modules/modules.h"
#include "modules/adsb_extra.h"
#include "modules/sensor_log.h"
#include "modules/ais_log.h"
#include "dect2/ais/ais_proto.h"
#include "stb_image_write.h"
#include <filesystem>
#include <ctime>
#include "dect2/marine/marine_fax.h"
#include "dect2/psk/psk_gen.h"
#include "dect2/adsb/adsb_encode.h"
#include "dect2/adsb/adsb_gen.h"
#include "dect2/ais/ais_gen.h"
#include "dect2/ism/ism_gen.h"
#include "dect2/pager/pager_gen.h"
#include "dect2/pager/pager_tel.h"
#include <functional>
#include <random>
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
    if (const char* v = std::getenv("SW_VIEW")) s.view = std::string(v) == "rack" ? 1 : 0;   // stage 9: signal path (default) or rack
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
    // stage 6a: decoders after a short-wave receiver; PSK31 (three signals) and a weather fax fed by hand
    if (argc > 5 && std::string(argv[5]).rfind("decoders", 0) == 0) {
        rack.clear();
        sw::Module* ai = rack.add("audio_in", 30, 50);
        sw::Module* ps = rack.add("psk", 275, 50);
        sw::Module* cw = rack.add("cw_decoder", 275, 230);
        sw::Module* fx = rack.add("fax", 520, 50);
        sw::Module* nv = rack.add("navtex", 520, 230);
        sw::Module* sp = rack.add("speaker", 765, 50);
        rack.connect(ai->id, 0, ps->id, 0, nullptr);
        rack.connect(ps->id, 0, cw->id, 0, nullptr);
        rack.connect(ps->id, 0, fx->id, 0, nullptr);
        rack.connect(fx->id, 0, nv->id, 0, nullptr);
        rack.connect(ps->id, 0, sp->id, 0, nullptr);
        auto feed = [](sw::Module* m, double sec, const std::function<void(float*, int)>& gen) {
            sw::Signal in, out;
            in.audio.assign((size_t)sw::kBlock * 2, 0.f); out.audio.assign((size_t)sw::kBlock * 2, 0.f); in.silent = false;
            float b[sw::kBlock];
            for (int k = 0; k < (int)(sec * 100); k++) {
                gen(b, sw::kBlock);
                for (int i = 0; i < sw::kBlock; i++) in.audio[(size_t)(2 * i)] = in.audio[(size_t)(2 * i + 1)] = b[i];
                const sw::Signal* ins[1] = {&in};
                m->process(ins, &out);
            }
        };
        {
            dect2::PskGenConfig c;
            c.rate = 48000; c.noiseSigma = 0.01;
            const char* txt[3] = {"CQ CQ DE DL1AAA DL1AAA PSE K\n", "OE2BBB DE DK5XX GM OM TNX FER CALL UR RST 599 NAME ANDI QTH BADEN\n", "CQ DX DE F4CCC F4CCC K\n"};
            const double hz[3] = {820, 1240, 1710};
            for (int i = 0; i < 3; i++) { dect2::PskGenSignal g; g.offsetHz = hz[i]; g.text = txt[i]; g.snrDb = 16 + 3 * i; c.signals.push_back(g); }
            dect2::PskGenerator gen(c);
            std::vector<sw::cf32> iq(sw::kBlock);
            feed(ps, 40, [&](float* o, int n) { gen.generate(iq.data(), (size_t)n); for (int i = 0; i < n; i++) o[i] = iq[(size_t)i].real(); });
            sw::decoderText(ps);
        }
        for (auto& f : fx->fields()) if (f.key == "speichern") f.set("0");   // the preview writes no pictures
        {
            dect2::FaxAudioSource src(48000.0, 576, 120, 240, 9);
            src.setTiming(5, 10, 5, 2);
            std::mt19937 rng(4);
            std::normal_distribution<float> nz(0.f, 0.02f);
            feed(fx, 150, [&](float* o, int n) { src.generate(o, (size_t)n); for (int i = 0; i < n; i++) o[i] += nz(rng); });
        }
        if (std::string(argv[5]) == "decodersbig") for (auto& f : fx->fields()) if (f.key == "grosses_fenster") f.set("1");
    }
    // stage 6b: RTL-SDR decoders, each fed by hand with OnAir's test transmitters
    if (argc > 5 && std::string(argv[5]).rfind("rtl", 0) == 0) {
        rack.clear();
        sw::Module* st = rack.add("rtl_sdr", 30, 50);
        sw::Module* ad = rack.add("adsb", 275, 50);
        sw::Module* ai = rack.add("ais", 275, 230);
        sw::Module* pg = rack.add("pocsag", 520, 50);
        sw::Module* is = rack.add("ism", 520, 230);
        for (sw::Module* d : {ad, ai, pg, is}) rack.connect(st->id, 0, d->id, 0, nullptr);
        auto feed = [](sw::Module* m, double sec, double rate, double centre, const std::function<void(sw::cf32*, size_t)>& gen) {
            sw::Signal in, out;
            in.type = out.type = sw::PortType::IQ;
            in.iq.reserve(sw::kIqMax); out.iq.reserve(sw::kIqMax);
            in.iqRate = rate; in.centreHz = centre; in.silent = false;
            in.iq.resize((size_t)(rate / 100));
            for (int b = 0; b < (int)(sec * 100); b++) { gen(in.iq.data(), in.iq.size()); const sw::Signal* ins[1] = {&in}; m->process(ins, &out); if (b % 50 == 49) sw::rtlDecoderSync(m); }
            sw::rtlDecoderSync(m);
        };
        {   // a few aircraft over Frankfurt
            const double rate = 2.4e6;
            dect2::AdsbMixer mix(rate, 2.0);
            dect2::AdsbNoise noise(rate, 2.0, 20, 0.1, 7);
            struct Ac { uint32_t icao; const char* call; int alt; double lat, lon, spd, trk; int vr; };
            const Ac acs[] = {{0x3C6586, "DLH4AB", 36000, 50.10, 8.60, 452, 271, 0}, {0x4B1815, "SWR12K", 24000, 49.70, 9.10, 410, 320, -1280},
                              {0x3C4DC3, "DLH9TK", 7800, 50.02, 8.45, 250, 70, -960}, {0x400A2B, "EZY73GL", 38000, 50.40, 8.10, 470, 120, 0},
                              {0x3C66E9, "CFG5KW", 12500, 49.90, 8.85, 320, 250, 1920}};
            double t = 0.05;
            for (int k = 0; k < 24; k++)
                for (const Ac& a : acs) {
                    dect2::AdsbTx tx; tx.amp = 0.1f;
                    const int kind = k % 4;
                    if (kind == 0) tx.frame = dect2::adsb::encodeIdentification(a.icao, 5, 4, 3, a.call);
                    else if (kind == 3) tx.frame = dect2::adsb::encodeVelocity(a.icao, 5, a.spd, a.trk, a.vr, false, 0);
                    else tx.frame = dect2::adsb::encodeAirbornePosition(a.icao, 5, 11, a.alt, false, kind == 2, a.lat, a.lon);
                    tx.t = t; mix.add(tx); t += 0.011;
                }
            feed(ad, t + 0.1, rate, 1090e6, [&](sw::cf32* x, size_t n) { mix.render(x, n); noise.add(x, n); });
        }
        {
            dect2::SynthConfig c; c.snrDb = 25;
            auto syn = dect2::makeAisSynth(c, 1.024e6);
            feed(ai, 40, 1.024e6, 162.0e6, [&](sw::cf32* x, size_t n) { syn->generate(x, n); });
            auto pg1 = dect2::makePagerSynthPage(c, 1.024e6, dect2::kPocsag1200, 2504, 3, dect2::kPagerAlpha, "DAPNET: Rundspruch DL-Rundschau heute 20 Uhr auf 145,550 MHz");
            feed(pg, 4, 1.024e6, 439.9875e6 + 50e3, [&](sw::cf32* x, size_t n) { pg1->generate(x, n); });
        }
        {
            dect2::IsmGenConfig c;
            c.rate = 1.024e6; c.dialOffsetHz = -250e3; c.snrDb = 25;
            int i = 0;
            for (auto p : {dect2::IsmTx::Nexus, dect2::IsmTx::Tx141th, dect2::IsmTx::Bresser6in1, dect2::IsmTx::Schrader, dect2::IsmTx::Ev1527}) {
                dect2::IsmGenDevice d; d.proto = p; d.offsetHz = -60e3 + 30e3 * i; d.period = 3; d.phase = 0.2 + 0.5 * i++; c.devs.push_back(d);
            }
            dect2::IsmGenerator gen(c);
            sw::ismTestRealtime(is, false);
            feed(is, 7, c.rate, 433.92e6 + 250e3, [&](sw::cf32* x, size_t n) { gen.generate(x, n); });
        }
        if (std::string(argv[5]) == "rtlbig") for (auto& f : ai->fields()) if (f.key == "grosses_fenster") f.set("1");
    }
    // Paket 10: the new views (argv[6]: wecker, sensoren, ais, aisauswertung, fax)
    if (argc > 6 && std::string(argv[5]) == "neu") {
        const std::string what = argv[6];
        rack.clear();
        const int64_t now = (int64_t)std::time(nullptr);
        std::mt19937 g(5);
        std::uniform_real_distribution<double> u(0, 1);
        if (what == "wecker") {
            sw::Module* src = rack.add("iq_test", 30, 50);
            sw::Module* wk = rack.add("wecker", 275, 50);
            sw::Module* rx = rack.add("receiver", 520, 50);
            sw::Module* sp = rack.add("speaker", 765, 50);
            rack.connect(src->id, 0, wk->id, 0, nullptr);
            rack.connect(wk->id, 0, rx->id, 0, nullptr);
            rack.connect(rx->id, 0, sp->id, 0, nullptr);
            sw::weckerTestSet(wk, "The Buzzer (UVB-76)~4625~1~0~~1|Testsender im Band~7100~0~0~~1|DWD Sturmwarnungen RTTY englisch (DDK 9)~10099.3~1~1~00:00-00:20, 03:00-03:20, 06:00-06:20, 09:00-09:20, 12:00-12:20, 15:00-15:20, 18:00-18:20, 21:00-21:20~1|"
                                  "DWD Wetterfax 7880 kHz (DDK 3) Bodenvorhersage~7878.1~1~1~05:10-05:25, 07:15-07:30, 18:30-19:15~1|DWD Wetterfax 3855 kHz (DDH 3, nachts besser)~3853.1~1~1~05:10-05:25, 18:30-19:15~0|", 12.f);
        }
        if (what == "sensoren") {
            sw::Module* st = rack.add("rtl_sdr", 30, 50);
            sw::Module* is = rack.add("ism", 275, 50);
            rack.connect(st->id, 0, is->id, 0, nullptr);
            auto rec = [](int64_t t, const char* model, const char* id, const char* kind, float snr, int src, const char* vals) {
                sw::sensorlog::Obs o; o.wall = t; o.model = model; o.id = id; o.kind = kind; o.snrDb = snr; o.source = src; o.values = vals; sw::sensorlog::record(o);
            };
            for (int64_t t = now - 20 * 86400; t <= now; t += 61) rec(t, "Bresser-6in1", "4711", "Weather", 27 + 2 * (float)u(g), 1, "Temperatur 4,6 °C  ·  Feuchte 83 %  ·  Wind 7,2 km/h");
            for (int64_t t = now - 12 * 86400; t <= now; t += 56) rec(t, "Nexus-TH", "113", "Thermo", 30 + 2 * (float)u(g), 0, "Temperatur 21,4 °C  ·  Feuchte 46 %");
            for (int64_t t = now - 9 * 86400; t <= now; t += 50) { rec(t, "LaCrosse-TX141THBv2", "42", "Thermo", 11 + 2 * (float)u(g), 0, "Temperatur 3,9 °C  ·  Feuchte 88 %"); if (u(g) < 0.8) rec(t + 1, "LaCrosse-TX141THBv2", "42", "Thermo", 19 + 2 * (float)u(g), 1, "Temperatur 3,9 °C  ·  Feuchte 88 %"); }
            for (int64_t t = now - 30 * 86400; t <= now - 3 * 86400; t += 300) rec(t, "Acurite-Tower", "9120", "Thermo", 9 + (float)u(g), 1, "Temperatur 6,1 °C");
            for (int64_t t = now - 6 * 3600; t <= now; t += 33) rec(t, "Oregon-THGR810", "201", "Thermo", 14 + (float)u(g), 1, "Temperatur 5,2 °C  ·  Feuchte 79 %");
            for (int d = 0; d < 10; d++) for (int k = 0; k < 2; k++) {   // the neighbour's car, morning and evening
                const int64_t t0 = now - d * 86400 - (k ? 9 : 17) * 3600;
                for (int i = 0; i < 8; i++) rec(t0 + i * 20, "Renault", "0A41C2", "TPMS", 6 + i * 3.f, 0, "Druck 231 kPa  ·  Temperatur 9 °C");
            }
            for (int i = 0; i < 5; i++) rec(now - 2400 + i * 25, "Toyota", "F00B12", "TPMS", 7 + i * 4.f, 0, "Druck 245 kPa");
            for (int d = 0; d < 14; d++) if (d % 2 == 0) rec(now - d * 86400 - 5 * 3600, "Generic-Remote", "B3D1", "Remote", 22.f, 0, "Taste 1");
            for (int i = 0; i < 6; i++) { sw::sensorlog::Unknown un; un.wall = now - i * 2900; un.freqHz = 433.92e6 + i * 7e3; un.fsk = i == 4; un.pulses = 48 + i * 6; un.snrDb = 14;
                un.code = i % 2 ? "OOK PWM  kurz 410 µs, lang 1230 µs, Pause 4100 µs, 24 Bit" : "OOK PPM  kurz 500 µs, lang 1000 µs, Pause 9000 µs, 36 Bit"; sw::sensorlog::recordUnknown(un); }
            sw::sensorlog::flush();
            sw::ismTestView(is, 1, 2);
        }
        if (what == "ais" || what == "aisauswertung") {
            sw::Module* st = rack.add("rtl_sdr", 30, 50);
            sw::Module* ai = rack.add("ais", 275, 50);
            rack.connect(st->id, 0, ai->id, 0, nullptr);
            for (auto& f : ai->fields()) { if (f.key == "fliessrichtung") f.set("355"); if (f.key == "standort") f.set("1"); if (f.key == "breite") f.set("49.010"); if (f.key == "laenge") f.set("8.335"); }
            ai->applySettings();
            using namespace dect2::ais;
            auto pos = [](uint32_t mmsi, double lat, double lon, double sog, double cog) {
                Bits b; putU(b, 0, 6, 1); putU(b, 8, 30, mmsi); putS(b, 42, 8, -128); putU(b, 50, 10, (uint32_t)std::lround(sog * 10)); putU(b, 60, 1, 1);
                putS(b, 61, 28, (int32_t)std::lround(lon * 600000)); putS(b, 89, 27, (int32_t)std::lround(lat * 600000)); putU(b, 116, 12, (uint32_t)std::lround(cog * 10)); putU(b, 128, 9, (uint32_t)std::lround(cog)); putU(b, 137, 6, 10); putU(b, 149, 19, 0);
                return b; };
            auto inl = [](uint32_t mmsi, const char* eni, int len, int eri, int cones, int dr, int load) {
                Bits b; putU(b, 0, 6, 8); putU(b, 8, 30, mmsi); putU(b, 40, 10, 200); putU(b, 50, 6, 10); putText(b, 56, 48, eni); putU(b, 104, 13, (uint32_t)len); putU(b, 117, 10, 114);
                putU(b, 127, 14, (uint32_t)eri); putU(b, 141, 3, (uint32_t)cones); putU(b, 144, 11, (uint32_t)dr); putU(b, 155, 2, (uint32_t)load); putU(b, 157, 3, 7); putU(b, 160, 8, 0); return b; };
            auto stat = [](uint32_t mmsi, const char* name, const char* dest) {
                Bits b; b.resize(424); putU(b, 0, 6, 5); putU(b, 8, 30, mmsi); putU(b, 38, 2, 0); putText(b, 70, 42, "DA1234"); putText(b, 112, 120, name); putU(b, 232, 8, 79);
                putU(b, 240, 9, 80); putU(b, 249, 9, 30); putU(b, 258, 6, 6); putU(b, 264, 6, 5); putText(b, 302, 120, dest); return b; };
            struct Sh { uint32_t mmsi; const char* name; const char* dest; const char* eni; int len, eri, cones, dr, load; double lat, lon, sog, cog; };
            const Sh ships[] = {{211234560, "MARIA THERESA", "BASEL", "04801230", 1350, 8020, 2, 280, 2, 48.985, 8.333, 8.5, 178},
                                {244660001, "VERTROUWEN", "ROTTERDAM", "02331234", 1100, 8010, 0, 120, 1, 49.030, 8.318, 13.0, 352},
                                {211567890, "RHEINGOLD", "DUISBURG", "04806677", 1100, 8030, 0, 250, 2, 49.055, 8.306, 12.5, 348},
                                {269057001, "SWISS PEARL", "BASEL", "07001123", 1350, 8443, 0, 160, 0, 48.970, 8.338, 9.5, 182},
                                {244710222, "ANNA", "KARLSRUHE", "02335501", 860, 8010, 0, 210, 2, 49.018, 8.322, 0.0, 0},
                                {211998877, "GAS ONE", "LUDWIGSHAFEN", "04807788", 1100, 8040, 1, 290, 2, 49.090, 8.296, 10.5, 175}};
            std::vector<dect2::AisBurstSpec> bursts;
            double t = 0.1;
            for (int k = 0; k < 8; k++)
                for (const Sh& sh : ships) {
                    const double dl = sh.sog * 1.852 * k * 6 / 3600 / 111.2 * std::cos(sh.cog * 3.14159265 / 180);
                    bursts.push_back({pos(sh.mmsi, sh.lat + dl, sh.lon - dl * 0.3, sh.sog, sh.cog), (k & 1) ? 'A' : 'B', t}); t += 0.13;
                    if (k == 1) { bursts.push_back({inl(sh.mmsi, sh.eni, sh.len, sh.eri, sh.cones, sh.dr, sh.load), 'A', t}); t += 0.13; }
                    if (k == 2) { bursts.push_back({stat(sh.mmsi, sh.name, sh.dest), 'B', t}); t += 0.13; }
                }
            dect2::AisRenderConfig rc; rc.rate = 1.024e6; rc.durationSec = t + 0.5; rc.snrDb = 30;
            const auto iq = dect2::renderAisBursts(bursts, rc);
            sw::Signal in, out;
            in.type = out.type = sw::PortType::IQ; in.iq.reserve(sw::kIqMax); out.iq.reserve(sw::kIqMax);
            in.iqRate = rc.rate; in.centreHz = 162.0e6; in.silent = false;
            const size_t n = (size_t)(rc.rate / 100);
            for (size_t p = 0, b = 0; p + n <= iq.size(); p += n, b++) { in.iq.assign(iq.begin() + (long)p, iq.begin() + (long)(p + n)); const sw::Signal* ins[1] = {&in}; ai->process(ins, &out); if (b % 20 == 19) sw::rtlDecoderSync(ai); }
            sw::rtlDecoderSync(ai);
            // four weeks of visits for the evaluation
            static const char* const names[] = {"MARIA THERESA", "VERTROUWEN", "RHEINGOLD", "SWISS PEARL", "ANNA", "GAS ONE", "DETTMER TANK 92", "AMADEUS STAR", "JENNY", "HENDRIKA", "OCEANUS", "STOLT RHINE"};
            static const char* const types[] = {"Motortankschiff", "Motorgüterschiff", "Containerschiff", "Kabinenschiff", "Motorgüterschiff", "Gastankschiff", "Motortankschiff", "Kabinenschiff", "Motorgüterschiff", "Motorgüterschiff", "Containerschiff", "Motortankschiff"};
            for (int i = 0; i < 260; i++) {
                const int k = (int)(std::pow(u(g), 1.6) * 12);
                const double hr = 5 + 15 * u(g);
                const int64_t t0 = now - 86400 - (int64_t)(u(g) * 27 * 86400) - ((now % 86400) - (int64_t)(hr * 3600));
                sw::aislog::Obs o; o.mmsi = 211000000 + (uint32_t)k; o.name = names[k]; o.type = types[k]; o.lengthM = k == 3 || k == 7 ? 135 : 86 + (k * 7) % 50;
                o.draughtM = (float)(1.2 + u(g) * 1.9); o.loaded = u(g) < 0.6 ? 1 : 0; o.cones = k == 0 || k == 6 ? 1 + (int)(u(g) * 2) : k == 5 ? 1 : 0; o.sogKn = (float)(7 + u(g) * 6); o.cogDeg = u(g) < 0.5 ? 355 : 175;
                sw::aislog::update(t0, o); sw::aislog::update(t0 + 300, o); sw::aislog::update(t0 + 600, o);
                sw::aislog::tick(t0 + 3000);
            }
            sw::aisTestView(ai, what == "ais" ? 1 : 3, 211234560);
        }
        if (what == "fax") {
            sw::Module* ai = rack.add("audio_in", 30, 50);
            sw::Module* fx = rack.add("fax", 275, 50);
            rack.connect(ai->id, 0, fx->id, 0, nullptr);
            const std::string fd = (std::filesystem::temp_directory_path() / "sw_preview_fax").string();
            std::filesystem::remove_all(fd);
            std::filesystem::create_directories(fd);
            // made-up surface charts: isobars around a low that moves east day by day
            const int Wf = 900, Hf = 640;
            for (int day = 0; day < 6; day++) for (int slot = 0; slot < 2; slot++) {
                std::vector<unsigned char> im((size_t)Wf * Hf, 255);
                const double lx = 180 + day * 95 + slot * 40, ly = 260 + day * 18, hx = 760 - day * 10, hy = 470;
                for (int y = 0; y < Hf; y++) for (int x = 0; x < Wf; x++) {
                    const double p = 1013 - 34 * std::exp(-((x - lx) * (x - lx) + (y - ly) * (y - ly)) / 30000.0) + 22 * std::exp(-((x - hx) * (x - hx) + (y - hy) * (y - hy)) / 50000.0) + 0.012 * y;
                    const double f = std::fmod(p, 4.0);
                    if (f < 0.25 || f > 3.75) im[(size_t)y * Wf + x] = 30;
                    if ((x / 60 + y / 60) % 2 == 0 && x % 60 == 0) im[(size_t)y * Wf + x] = 170;
                    if (u(g) < 0.004) im[(size_t)y * Wf + x] = 90;
                }
                for (int y = 0; y < 40; y++) for (int x = 0; x < Wf; x++) im[(size_t)y * Wf + x] = y < 2 || y > 37 ? 0 : 255;
                std::time_t tt = (std::time_t)(now - (5 - day) * 86400);
                std::tm l{}; localtime_r(&tt, &l);
                char nm[96]; std::snprintf(nm, sizeof nm, "/Wetterfax_%04d-%02d-%02d_%s.png", l.tm_year + 1900, l.tm_mon + 1, l.tm_mday, slot ? "184512" : "052312");
                stbi_write_png((fd + nm).c_str(), Wf, Hf, 1, im.data(), Wf);
            }
            sw::faxTestGallery(fx, fd, -3);
        }
        for (sw::Module* m : rack.modules()) if (std::string(m->typeId()) == sel) ui.selected = m->id;
    }
    // ADS-B in detail: own position Frankfurt, aircraft moving for two minutes (tracks), one with squawk 7700; argv[6] = the tab
    if (argc > 5 && std::string(argv[5]) == "adsbmap") {
        rack.clear();
        sw::Module* st = rack.add("rtl_sdr", 30, 50);
        sw::Module* ad = rack.add("adsb", 275, 50);
        rack.connect(st->id, 0, ad->id, 0, nullptr);
        sw::adsbTestReference(ad, 50.03, 8.57);
        const double rate = 2.0e6;
        dect2::AdsbMixer mix(rate, 2.0);
        dect2::AdsbNoise noise(rate, 2.0, 22, 0.1, 7);
        struct Ac { uint32_t icao; const char* call; int alt, vr; double lat, lon, spd, trk; int sq; int cat = 0; };
        const Ac acs[] = {{0x3C6586, "DLH4AB", 36000, 0, 50.30, 7.90, 450, 100, 0},  {0x4B1815, "SWR12K", 24000, -1280, 49.60, 9.30, 410, 320, 0},
                          {0x3C4DC3, "DLH9TK", 7800, -960, 49.95, 8.20, 250, 75, 0},  {0x400A2B, "EZY73GL", 38000, 0, 50.60, 8.00, 470, 130, 0},
                          {0x3C66E9, "CFG5KW", 12500, 1920, 50.00, 8.70, 320, 250, 0}, {0x484C51, "KLM18T", 31000, 0, 50.70, 9.60, 440, 220, 7700},
                          {0x3C5EF8, "DLH2CW", 4200, -700, 50.12, 8.95, 200, 255, 0},  {0x440CE1, "AUA121", 33000, 0, 49.45, 7.70, 455, 40, 0},
                          {0xA1B2C3, "UAL926", 35000, 0, 50.95, 8.30, 480, 290, 0},   {0x3F8A12, "GAF681", 22000, 0, 50.45, 8.60, 330, 60, 0, 5},
                          {0x3DDC5A, "CHX29", 1500, 0, 50.08, 8.45, 110, 300, 0, 7}};
        const double T = 120;
        std::vector<dect2::AdsbTx> txs;
        int k = 0;
        for (double t = 0.05; t < T; t += 0.5) {
            for (const Ac& a : acs) {
                const double hd = a.trk * 3.14159265358979 / 180, d = a.spd * 1.852 * t / 3600;   // km flown
                const double lat = a.lat + d * std::cos(hd) / 111.2, lon = a.lon + d * std::sin(hd) / (111.2 * std::cos(a.lat * 3.14159265358979 / 180));
                const int alt = a.alt + (int)(a.vr * t / 60);
                dect2::AdsbTx tx; tx.amp = 0.1f;
                const int kind = k % 6;
                if (kind == 0) tx.frame = dect2::adsb::encodeIdentification(a.icao, 5, 4, a.cat ? a.cat : a.alt < 10000 ? 2 : 3, a.call);
                else if (kind == 3) tx.frame = dect2::adsb::encodeVelocity(a.icao, 5, a.spd, a.trk, a.vr, true, 175);
                else if (kind == 5) tx.frame = a.sq ? dect2::adsb::encodeAircraftStatus(a.icao, 5, 1, a.sq) : dect2::adsb::encodeTargetState(a.icao, 5, (alt / 1000) * 1000 + 1000, 1013.0, a.trk, 9);
                else tx.frame = dect2::adsb::encodeAirbornePosition(a.icao, 5, 11, alt, false, kind == 2 || kind == 4, lat, lon);
                tx.t = t + 0.011 * (&a - acs);
                txs.push_back(tx);
            }
            k++;
        }
        for (auto& tx : txs) mix.add(tx);
        sw::Signal in, out;
        in.type = out.type = sw::PortType::IQ;
        in.iq.reserve(sw::kIqMax); out.iq.reserve(sw::kIqMax);
        in.iqRate = rate; in.centreHz = 1090e6; in.silent = false;
        in.iq.resize((size_t)(rate / 100));
        for (int b = 0; b < (int)(T * 100); b++) { mix.render(in.iq.data(), in.iq.size()); noise.add(in.iq.data(), in.iq.size()); const sw::Signal* ins[1] = {&in}; ad->process(ins, &out); if (b % 50 == 49) sw::rtlDecoderSync(ad); }
        sw::rtlDecoderSync(ad);
        const int tab = argc > 6 ? std::atoi(argv[6]) : 1;
        // paket 9b: the aircraft database from a file (SW_ADSB_DB = aircraft.csv.gz of tar1090-db), a made-up history for the Verlauf tab
        if (const char* dbp = std::getenv("SW_ADSB_DB")) {
            std::FILE* f = std::fopen(dbp, "rb");
            std::vector<unsigned char> gz;
            if (f) { int c; while ((c = std::fgetc(f)) != EOF) gz.push_back((unsigned char)c); std::fclose(f); }
            std::string e;
            if (!sw::adsbx::db::loadGzip(gz, &e)) std::fprintf(stderr, "database: %s\n", e.c_str());
        }
        if (tab >= 5) {
            const std::string hd = (std::filesystem::temp_directory_path() / "sw_preview_hist").string();
            std::filesystem::remove_all(hd);
            sw::adsbx::hist::setDir(hd);
            std::mt19937 g(3);
            std::uniform_real_distribution<double> u(0, 1);
            const uint32_t now = (uint32_t)std::time(nullptr);
            static const char* const calls[] = {"DLH", "EWG", "RYR", "EZY", "CFG", "SWR", "AUA", "KLM", "AFR", "BAW", "THY", "UAE", "QTR", "WZZ", "BCS", "GEC", "CLH", "TUI"};
            const int days = tab == 5 ? 1 : 9, perDay = tab == 5 ? 260 : 140;
            // real addresses from the database when it is loaded (types, registrations); else made up ones
            std::vector<uint32_t> known = {0x3C6586, 0x3C4DC3, 0x3C66E9, 0x3C5EF8, 0x4B1815, 0x484C51, 0x440CE1, 0x400A2B, 0x3C4B21, 0x3C4B23, 0x3C4B24, 0x3F8A12, 0x3DDC5A,
                                           0x4CA7B6, 0x4CA2D1, 0x3C6744, 0x3C70C8, 0x3C49C2, 0x896440, 0x06A0B2, 0x4B19E1, 0x3C64F3, 0x471F87, 0x502D5E};
            for (int day = days - 1; day >= 0; day--)
                for (int fl = 0; fl < perDay; fl++) {   // airways through the area, approaches towards Frankfurt
                    const bool appr = fl % 3 == 0;
                    const double a0 = u(g) * 6.283, r0 = 1.6 + u(g) * 1.0 + (day < 3 ? 0.4 : 0.0);   // the last days a better antenna
                    double lat = 50.03 + r0 * std::cos(a0) * 0.8, lon = 8.57 + r0 * std::sin(a0) * 1.2;
                    const double tl = appr ? 50.03 + (u(g) - 0.5) * 0.05 : 50.03 - r0 * std::cos(a0 + 0.4) * 0.8, tn = appr ? 8.57 + (u(g) - 0.5) * 0.08 : 8.57 - r0 * std::sin(a0 + 0.4) * 1.2;
                    const double hourW = u(g);
                    const uint32_t t0 = now - (uint32_t)(day * 86400) - 8 * 3600 + (uint32_t)(hourW * hourW * 8 * 3600 + u(g) * 3600) - (day ? 0u : 0u);
                    if (t0 > now) continue;
                    const int alt0 = appr ? 12000 : 30000 + (int)(u(g) * 9000);
                    const uint32_t icao = fl < (int)known.size() * 2 ? known[(size_t)(fl % known.size())] : 0x3C0000 + (uint32_t)(fl + day * 1000);
                    char cs[12];
                    std::snprintf(cs, sizeof cs, "%s%d", calls[(size_t)(fl % 18)], 100 + (fl * 37) % 900);
                    for (int i = 0; i <= 90; i++) {
                        const double f = i / 90.0, la = lat + (tl - lat) * f, lo = lon + (tn - lon) * f;
                        const double dkm = std::hypot((la - 50.03) * 111.2, (lo - 8.57) * 71.5);
                        const float lv = (float)std::min(-3.0, -8 - dkm / 9.0 + (u(g) - 0.5) * 6);
                        const uint32_t t = t0 + (uint32_t)(i * 12);
                        if (t > now) break;
                        const int alt = appr ? (int)(alt0 * (1 - f)) : alt0;
                        sw::adsbx::hist::record(t, icao, la, lo, true, alt, false, lv);
                        sw::adsbx::hist::seen(t, icao, cs, "A3", (uint32_t)(i * 4), (float)dkm, true, alt, lv);
                    }
                }
            sw::adsbx::hist::closeAll();
        }
        sw::adsbTestSelect(ad, tab == 4 ? 0x484C51 : 0x3C6586, tab == 5 ? 7 : 8, tab);
        if (s.view == 1) for (auto& f : ad->fields()) if (f.key == "grosses_fenster") f.set("1");
        if (std::getenv("SW_HEAT")) for (auto& f : ad->fields()) if (f.key == "verlauf_ansicht") f.set("1");
        if (const char* rt = std::getenv("SW_REPTAB")) for (auto& f : ad->fields()) { if (f.key == "auswertung_reiter") f.set(rt); if (f.key == "auswertung_zeitraum") f.set("2"); }   // the signal path shows it on the stage
    }
    for (sw::Module* m : rack.modules()) if (std::string(m->typeId()) == sel) ui.selected = m->id;
    for (int i = 0; i < (argc > 5 && std::string(argv[5]) == "iqmeter" ? 1500 : 400); i++) rack.processBlock();   // seconds of signal

    const bool slow = std::getenv("SW_REPTAB") != nullptr;   // the evaluations are worked out in the background: give them time
    for (int f = 0; f < 140; f++) {   // enough frames for a waterfall
        if (slow) std::this_thread::sleep_for(std::chrono::milliseconds(40));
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
    sw::map::shutdown();   // the tile downloader
    ImGui::DestroyContext();
    return 0;
}
