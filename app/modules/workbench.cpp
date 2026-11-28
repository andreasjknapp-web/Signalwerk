// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk module: signal workbench (OnAir's wb_*: analysis of recordings). A recording comes from a file (IQ or audio) or as a
// snapshot of the last seconds at the IQ input. In its window: the spectrogram of the recording (zoom and scroll in time, a rectangle
// selects a time range and a band), then on the selection
//   Messen         – spectrum, peaks, bandwidths (-3 dB, -20 dB, 99 %), carrier, SNR, symbol rate, bursts,
//   Demodulieren   – AM, FM, USB, LSB, CW (sound to the audio output), ASK, 2/4-FSK, AFSK, BPSK, QPSK, 8PSK, MSK, GMSK with eye diagram,
//                    constellation and the recovered bits,
//   Bits           – line codes (invert, differential, NRZI, Manchester), bit order, hex / binary / text view, pattern search,
//   Export         – the selection as WAV / cf32 / SigMF (optionally only the band, moved to baseband), the sound, the bits, the peaks.
// The heavy work runs on a thread of its own; the spectrogram is computed by OnAir's SpecEngine in the background.
#include "modules.h"
#include "dect2/source/source.h"
#include "dect2/wb/wb_bits.h"
#include "dect2/wb/wb_demod.h"
#include "dect2/wb/wb_dsp.h"
#include "dect2/wb/wb_export.h"
#include "dect2/wb/wb_measure.h"
#include "dect2/wb/wb_source.h"
#include "dect2/wb/wb_view.h"
#include "ui/texture_pool.h"
#include "ui/widgets.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <functional>
#include <mutex>
#include <thread>

namespace sw {
namespace {
namespace wb = dect2::wb;

const double kSnapSecs[] = {2, 5, 10};
const char* const kSnapNames[] = {"2 s", "5 s", "10 s"};
const int kFfts[] = {256, 512, 1024, 2048, 4096, 8192};
const char* const kFftNames[] = {"256", "512", "1024", "2048", "4096", "8192"};
const char* const kManNames[] = {"aus", "IEEE 802.3 (01 = 1)", "G. E. Thomas (10 = 1)"};
const char* const kViewNames[] = {"hex", "binär", "Text (ASCII)"};
const char* const kExNames[] = {"WAV", "cf32", "SigMF"};

ImU32 heat(float t) {
    t = std::clamp(t, 0.f, 1.f);
    const float s[5][3] = {{12, 14, 20}, {20, 60, 120}, {56, 189, 172}, {240, 200, 60}, {255, 255, 255}};
    const float x = t * 4.f; const int i = std::min(3, (int)x); const float f = x - (float)i;
    return IM_COL32((int)(s[i][0] + f * (s[i + 1][0] - s[i][0])), (int)(s[i][1] + f * (s[i + 1][1] - s[i][1])), (int)(s[i][2] + f * (s[i + 1][2] - s[i][2])), 255);
}
std::string hz(double f) { char t[48]; std::snprintf(t, sizeof t, std::fabs(f) >= 1e6 ? "%.6f MHz" : std::fabs(f) >= 1e3 ? "%.3f kHz" : "%.1f Hz", std::fabs(f) >= 1e6 ? f / 1e6 : std::fabs(f) >= 1e3 ? f / 1e3 : f); return t; }

class Workbench : public Module {
public:
    Workbench() { snap_.assign(1u << 22, cf32(0, 0)); }
    ~Workbench() override { joinJob(); if (tex_) ui::releaseTexture(tex_); }
    const char* typeId() const override { return "workbench"; }
    std::vector<PortDesc> inputs() const override { return {{"IQ", PortType::IQ}}; }
    std::vector<PortDesc> outputs() const override { return {{"Ton", PortType::Audio}}; }

    // ------------------------------------------------ processing thread: snapshot buffer and the sound
    void process(const Signal* const* in, Signal* out) override {
        if (in[0] && !in[0]->silent && !in[0]->iq.empty() && in[0]->iqRate > 0) {
            if (in[0]->iqRate != snapRate_.load(std::memory_order_relaxed)) {   // another rate: the buffer starts again, sized for the longest snapshot
                const size_t want = std::min<size_t>((size_t)(in[0]->iqRate * kSnapSecs[2]), (size_t)1 << 24);   // at most 128 MB
                if (snapCap_ < want) { std::lock_guard<std::mutex> lk(snapMu_); size_t c = 1; while (c < want) c <<= 1; snap_.assign(c, cf32(0, 0)); snapCap_ = c; }
                snapRate_.store(in[0]->iqRate); snapW_ = 0; snapFill_ = 0;
            }
            std::lock_guard<std::mutex> lk(snapMu_);
            const size_t m = snap_.size() - 1;
            for (const cf32 v : in[0]->iq) snap_[(size_t)(snapW_++ & m)] = v;
            snapFill_ = std::min<uint64_t>(snapFill_ + in[0]->iq.size(), snap_.size());
            snapCentre_ = in[0]->centreHz;
        }
        float* o = out[0].audio.data();
        out[0].silent = true;
        std::fill(out[0].audio.begin(), out[0].audio.end(), 0.f);
        if (!playing_.load(std::memory_order_acquire)) return;
        std::lock_guard<std::mutex> lk(playMu_);
        for (int i = 0; i < kBlock; i++) {
            if (playPos_ >= play_.size()) { if (playLoop_) playPos_ = 0; else { playing_.store(false); break; } }
            if (play_.empty()) break;
            const float a = play_[playPos_++] * 0.7f;
            o[2 * i] = a; o[2 * i + 1] = a;
        }
        out[0].silent = false;
    }

    // ------------------------------------------------ the recording
    void setSource(std::shared_ptr<wb::Source> s) {
        joinJob();
        ov_.reset(); eng_.reset();
        src_ = std::move(s);
        if (!src_) return;
        ov_ = std::make_unique<wb::Overview>(src_);
        eng_ = std::make_unique<wb::SpecEngine>(src_);
        vt0_ = 0; vt1_ = src_->length();
        selT0_ = selT1_ = 0; selF0_ = selF1_ = 0;
        imgSeq_ = 0; img_ = wb::SpecImage();
        { std::lock_guard<std::mutex> lk(resMu_); meas_ = wb::Measurement(); demod_ = wb::DemodResult(); haveMeas_ = haveDemod_ = false; msg_.clear(); }
        playing_.store(false);
    }
    bool openFile(const std::string& path) {
        wb::LoadOptions o;
        o.stereoIq = stereoIq_;
        o.sampleRate = dect2::guessSampleRate(path) > 0 ? dect2::guessSampleRate(path) : rawRate_;   // a rate in the name wins
        std::string err;
        auto s = wb::Source::open(path, o, err);
        if (!s) { setMsg("Lässt sich nicht öffnen: " + err); return false; }
        if (s->centerHz() <= 0) s->setCenterHz(dect2::guessCenterHz(path));
        setSource(s);
        setMsg("");
        return true;
    }
    bool takeSnapshot() {
        const double rate = snapRate_.load();
        if (rate <= 0) { setMsg("Am IQ-Eingang kommt nichts an – Kette starten."); return false; }
        std::vector<cf32> x;
        double centre;
        {
            std::lock_guard<std::mutex> lk(snapMu_);
            const uint64_t n = std::min<uint64_t>(snapFill_, (uint64_t)(rate * kSnapSecs[std::clamp(snapIdx_, 0, 2)]));
            x.resize((size_t)n);
            const size_t m = snap_.size() - 1;
            for (uint64_t i = 0; i < n; i++) x[(size_t)i] = snap_[(size_t)((snapW_ - n + i) & m)];
            centre = snapCentre_;
        }
        if (x.size() < 4096) { setMsg("Noch zu wenig IQ für einen Schnappschuss."); return false; }
        setSource(wb::Source::fromSamples(std::move(x), rate, false, centre, "Schnappschuss"));
        setMsg("");
        return true;
    }
    void setMsg(const std::string& m) { std::lock_guard<std::mutex> lk(resMu_); msg_ = m; }

    // ------------------------------------------------ background jobs
    void joinJob() { if (job_.joinable()) job_.join(); }
    bool busy() const { return busy_.load(); }
    void runJob(std::function<void()> f) {
        if (busy_.load()) return;
        joinJob();
        busy_.store(true); progress_.store(0);
        job_ = std::thread([this, f] { f(); busy_.store(false); });
    }
    bool selection(uint64_t& t0, uint64_t& t1, double& f0, double& f1) const {
        if (!src_) return false;
        t0 = selT1_ > selT0_ ? selT0_ : 0; t1 = selT1_ > selT0_ ? selT1_ : src_->length();
        f0 = selF1_ > selF0_ ? selF0_ : 0; f1 = selF1_ > selF0_ ? selF1_ : 0;
        return t1 > t0;
    }
    void doMeasure() {
        uint64_t t0, t1; double f0, f1;
        if (!selection(t0, t1, f0, f1)) return;
        auto s = src_;
        runJob([this, s, t0, t1, f0, f1] {
            wb::Measurement m;
            wb::MeasureOptions o;
            const bool ok = wb::measure(*s, t0, t1, f0, f1, o, m, [this](double p) { progress_.store(p); return true; });
            std::lock_guard<std::mutex> lk(resMu_);
            meas_ = m; haveMeas_ = ok && m.valid;
            msg_ = haveMeas_ ? "" : "Messung nicht möglich: " + m.why;
            if (haveMeas_ && m.sym.baud > 0) dp_.baud = wb::snapBaud(m.sym.baud);
        });
    }
    void doDemod() {
        uint64_t t0, t1; double f0, f1;
        if (!selection(t0, t1, f0, f1)) return;
        wb::DemodParams p = dp_;
        p.centreHz = f1 > f0 ? 0.5 * (f0 + f1) : 0;
        p.bwHz = f1 > f0 ? f1 - f0 : 0;
        auto s = src_;
        runJob([this, s, t0, t1, p] {
            wb::DemodResult r = wb::demodulate(*s, t0, t1, p);
            std::lock_guard<std::mutex> lk(resMu_);
            demod_ = r; haveDemod_ = r.ok;
            msg_ = r.ok ? "" : "Demodulation nicht möglich: " + r.msg;
            bits_ = wb::applyBits(r.bits, bo_, &bitErr_);
            bitsText_ = wb::formatBits(bits_, view_, 16, false, 1u << 14);
        });
    }
    void refreshBits() {
        std::lock_guard<std::mutex> lk(resMu_);
        bits_ = wb::applyBits(demod_.bits, bo_, &bitErr_);
        bitsText_ = wb::formatBits(bits_, view_, 16, false, 1u << 14);
        hits_.clear();
        wb::Bits pat;
        if (pattern_[0] && wb::parsePattern(pattern_, pat)) hits_ = wb::findPattern(bits_, pat, true, 0, 1000);
    }

    // ------------------------------------------------ spectrogram
    void spectrogram(ImDrawList* dl, ImVec2 a, ImVec2 b) {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        dl->AddRectFilled(a, b, col::rgb(12, 14, 20));
        if (!src_) { dl->AddText(ImVec2(a.x + 10, a.y + 10), col::faint, "Keine Aufnahme: Datei öffnen oder Schnappschuss vom IQ-Eingang."); return; }
        const int cols = std::clamp((int)(b.x - a.x), 64, 2048);
        wb::SpecParams p;
        p.t0 = vt0_; p.t1 = vt1_; p.cols = cols; p.fftSize = kFfts[std::clamp(fftIdx_, 0, 5)]; p.maxRows = 512;
        if (!(p == lastReq_)) { eng_->request(p); lastReq_ = p; }
        wb::SpecImage im;
        if (eng_->poll(im, imgSeq_)) { img_ = std::move(im); imgSeq_ = img_.seq; upload(); }
        if (tex_ && img_.w > 0) dl->AddImage(tex_->GetTexRef(), a, b, ImVec2(0, 0), ImVec2((float)img_.w / texW_, (float)img_.h / texH_));
        if (eng_->busy()) dl->AddText(ImVec2(b.x - 90 * dpi, a.y + 4), col::faint, "rechnet …");
        // the selection
        if (selT1_ > selT0_ && img_.w > 0) {
            const float x0 = tx(selT0_, a, b), x1 = tx(selT1_, a, b);
            const float y0 = selF1_ > selF0_ ? fy(selF1_, a, b) : a.y, y1 = selF1_ > selF0_ ? fy(selF0_, a, b) : b.y;
            dl->AddRectFilled(ImVec2(x0, y0), ImVec2(x1, y1), col::rgb(240, 200, 60, 30));
            dl->AddRect(ImVec2(x0, y0), ImVec2(x1, y1), col::rgb(240, 200, 60), 0, 0, 1.5f * dpi);
        }
        // mouse: left drag selects, wheel zooms the time (Shift: back to everything), right drag pans
        ImGui::SetCursorScreenPos(a);
        ImGui::InvisibleButton("##spec", ImVec2(b.x - a.x, b.y - a.y), ImGuiButtonFlags_MouseButtonLeft | ImGuiButtonFlags_MouseButtonRight);
        const ImGuiIO& io = ImGui::GetIO();
        const uint64_t len = src_->length();
        if (ImGui::IsItemHovered() && img_.w > 0) {
            const uint64_t t = xt(io.MousePos.x, a, b);
            const double f = yf(io.MousePos.y, a, b);
            ImGui::SetTooltip("%.4f s\n%s%s", (double)t / src_->rate(), hz(f).c_str(), src_->centerHz() > 0 ? ("  (" + hz(src_->centerHz() + f) + ")").c_str() : "");
            if (io.MouseWheel != 0 && !io.KeyShift) {
                const double span = (double)(vt1_ - vt0_), ns = std::clamp(span * (io.MouseWheel > 0 ? 1 / 1.5 : 1.5), 256.0, (double)len);
                const double rel = (double)(t - vt0_) / span;
                const double s0 = std::clamp((double)t - rel * ns, 0.0, (double)len - ns);
                vt0_ = (uint64_t)s0; vt1_ = (uint64_t)(s0 + ns);
            } else if (io.MouseWheel != 0) { vt0_ = 0; vt1_ = len; }
            if (ImGui::IsMouseClicked(ImGuiMouseButton_Left)) { dragT_ = t; dragF_ = f; dragging_ = true; }
            if (ImGui::IsMouseDoubleClicked(ImGuiMouseButton_Left)) { selT0_ = selT1_ = 0; selF0_ = selF1_ = 0; dragging_ = false; }
        }
        if (dragging_ && ImGui::IsMouseDown(ImGuiMouseButton_Left) && img_.w > 0) {
            const uint64_t t = xt(io.MousePos.x, a, b);
            const double f = yf(std::clamp(io.MousePos.y, a.y, b.y), a, b);
            selT0_ = std::min(dragT_, t); selT1_ = std::max(dragT_, t);
            selF0_ = std::min(dragF_, f); selF1_ = std::max(dragF_, f);
            if (selF1_ - selF0_ < (img_.fHi - img_.fLo) * 0.005) { selF0_ = selF1_ = 0; }   // a flat drag: the whole band
        }
        if (!ImGui::IsMouseDown(ImGuiMouseButton_Left)) dragging_ = false;
        if (ImGui::IsItemActive() && ImGui::IsMouseDragging(ImGuiMouseButton_Right)) {
            const double span = (double)(vt1_ - vt0_), d = -io.MouseDelta.x / (b.x - a.x) * span;
            const double s0 = std::clamp((double)vt0_ + d, 0.0, (double)len - span);
            vt0_ = (uint64_t)s0; vt1_ = (uint64_t)(s0 + span);
        }
    }
    float tx(uint64_t t, ImVec2 a, ImVec2 b) const { return a.x + (float)((double)((int64_t)t - (int64_t)vt0_) / (double)(vt1_ - vt0_)) * (b.x - a.x); }
    uint64_t xt(float x, ImVec2 a, ImVec2 b) const { return vt0_ + (uint64_t)(std::clamp((x - a.x) / (b.x - a.x), 0.f, 1.f) * (double)(vt1_ - vt0_)); }
    float fy(double f, ImVec2 a, ImVec2 b) const { return a.y + (float)((img_.fHi - f) / (img_.fHi - img_.fLo)) * (b.y - a.y); }
    double yf(float y, ImVec2 a, ImVec2 b) const { return img_.fHi - (double)(y - a.y) / (b.y - a.y) * (img_.fHi - img_.fLo); }
    void upload() {
        if (img_.w <= 0 || img_.h <= 0) return;
        const int w = 2048, h = 512;
        if (!tex_) { tex_ = ui::takeTexture(w, h); texW_ = w; texH_ = h; }
        const float lo = img_.p5, hi = std::max(img_.p995, lo + 10.f);
        for (int y = 0; y < img_.h && y < h; y++) {
            auto* px = (uint32_t*)tex_->GetPixelsAt(0, y);
            for (int x = 0; x < img_.w && x < w; x++) px[x] = heat((img_.db[(size_t)y * img_.w + x] - lo) / (hi - lo));
        }
        ui::queueTextureRows(tex_, 0, std::min(img_.h, h));
    }

    // ------------------------------------------------ the panels
    void panelMeasure() {
        ImGui::BeginDisabled(busy());
        if (ImGui::Button("Auswahl messen")) doMeasure();
        ImGui::EndDisabled();
        std::lock_guard<std::mutex> lk(resMu_);
        if (!haveMeas_) return;
        const wb::Measurement& m = meas_;
        const double c = src_ ? src_->centerHz() : 0;
        auto row = [](const char* k, const std::string& v) { ImGui::TableNextRow(); ImGui::TableSetColumnIndex(0); ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextUnformatted(k); ImGui::PopStyleColor(); ImGui::TableSetColumnIndex(1); ImGui::TextWrapped("%s", v.c_str()); };
        if (ImGui::BeginTable("##m", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
            char t[160];
            std::snprintf(t, sizeof t, "%.4f s ab %.4f s", (double)(m.t1 - m.t0) / m.rate, (double)m.t0 / m.rate); row("Zeit", t);
            row("Band", m.f1 > m.f0 ? hz(m.f0) + " bis " + hz(m.f1) : std::string("ganz"));
            std::snprintf(t, sizeof t, "%.1f dBFS, Rauschabstand %.1f dB (Rauschboden %.1f dB je Linie)", m.bandPowerDb, m.snrDb, m.noiseFloorDb); row("Leistung", t);
            row("Bandbreite -3 dB", hz(m.bw3Hz));
            row("Bandbreite -20 dB", hz(m.bw20Hz) + (m.bw20Limited ? " (vom Rauschen begrenzt)" : ""));
            row("belegt (99 %)", hz(m.obwHz) + "  (" + hz(m.obwLoHz) + " bis " + hz(m.obwHiHz) + ")");
            row("Mitte", hz(m.centreHz) + (c > 0 ? "  = " + hz(c + m.centreHz) : ""));
            row("stärkste Linie", hz(m.carrierHz) + (c > 0 ? "  = " + hz(c + m.carrierHz) : ""));
            if (m.sym.baud > 0) { std::snprintf(t, sizeof t, "%.1f Bd (%s, %.0f dB über der Umgebung)", m.sym.baud, m.sym.method.c_str(), m.sym.strengthDb); row("Symbolrate", t); }
            else row("Symbolrate", "keine erkannt");
            std::snprintf(t, sizeof t, "%zu (Tastgrad %.0f %%)", m.bursts.size(), m.duty * 100); row("Bursts", t);
            ImGui::EndTable();
        }
        if (!m.peaks.empty() && ImGui::TreeNode("Spitzen")) {
            for (const auto& p : m.peaks) ImGui::Text("%s  %.1f dBFS  Breite %s", hz(p.freqHz).c_str(), p.levelDb, hz(p.widthHz).c_str());
            ImGui::TreePop();
        }
        if (!m.bursts.empty() && ImGui::TreeNode("Bursts")) {
            int k = 0;
            for (const auto& bu : m.bursts) { if (k++ > 100) break; ImGui::Text("%.4f s  Länge %.2f ms  Spitze %.1f dB", bu.startSec, bu.lenSec * 1000, bu.peakDb); }
            ImGui::TreePop();
        }
    }
    void panelDemod() {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        bool pch = false;
        const char* kinds[wb::KindCount];
        for (int k = 0; k < wb::KindCount; k++) kinds[k] = wb::kindName(k);
        pch |= ui::comboI("Art", "##kind", &dp_.kind, kinds, wb::KindCount);
        if (wb::kindHasBits(dp_.kind)) {
            float b = (float)dp_.baud;
            ui::label("Symbolrate");
            ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
            if (ImGui::InputFloat("##baud", &b, 0, 0, "%.2f Bd")) { dp_.baud = std::max(1.f, b); pch = true; }
            if (dp_.kind == wb::KAfsk) {
                float mk = (float)dp_.markHz, spc = (float)dp_.spaceHz;
                ui::label("Töne");
                ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x * 0.5f);
                if (ImGui::InputFloat("##mark", &mk, 0, 0, "%.0f Hz")) { dp_.markHz = mk; pch = true; }
                ImGui::SameLine(); ImGui::SetNextItemWidth(-1);
                if (ImGui::InputFloat("##space", &spc, 0, 0, "%.0f Hz")) { dp_.spaceHz = spc; pch = true; }
                ui::label("erst FM");
                pch |= ui::toggle("##fmf", &dp_.fmFirst);
            }
            if (wb::kindIsPsk(dp_.kind)) {
                float ro = (float)dp_.rolloff;
                if (ui::sliderF("Roll-off", "##ro", &ro, 0.f, 1.f, ro < 0.01f ? "Rechteck" : "%.2f")) { dp_.rolloff = ro; pch = true; }
                ui::label("differentiell");
                pch |= ui::toggle("##diff", &dp_.differential);
            }
            ui::label("Taktnachführung");
            bool g = dp_.clock == 1;
            if (ui::toggle("##clk", &g)) { dp_.clock = g ? 1 : 0; pch = true; }
        }
        if (dp_.kind == wb::KCw) { float p = (float)dp_.cwPitchHz; if (ui::sliderF("Tonhöhe", "##cwp", &p, 300.f, 1200.f, "%.0f Hz")) { dp_.cwPitchHz = p; pch = true; } }
        (void)pch;
        ImGui::BeginDisabled(busy());
        if (ImGui::Button("Auswahl demodulieren")) doDemod();
        ImGui::EndDisabled();
        std::lock_guard<std::mutex> lk(resMu_);
        if (!haveDemod_) return;
        const wb::DemodResult& r = demod_;
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
        ImGui::TextWrapped("%.0f S/s, %.2f Bd%s, %.1f Abtastwerte je Symbol, Rauschabstand %.1f dB%s", r.rate, r.baud, r.baud != dp_.baud ? " (nachgeführt)" : "", r.sps, r.snrDb,
                           wb::kindIsPsk(dp_.kind) ? (", Trägerablage " + hz(r.cfoHz)).c_str() : "");
        if (r.devHz > 0) ImGui::Text("Hub %s", hz(r.devHz).c_str());
        if (!r.bits.empty()) ImGui::Text("%zu Symbole, %zu Bits", r.symbols, r.bits.size());
        ImGui::PopStyleColor();
        if (!r.audio.empty()) {
            if (playing_.load()) { if (ImGui::Button("Ton anhalten")) playing_.store(false); }
            else if (ImGui::Button("Ton abspielen (Ausgang „Ton“)")) { std::lock_guard<std::mutex> pl(playMu_); play_ = r.audio; playPos_ = 0; playing_.store(true); }
            ImGui::SameLine(); ui::toggle("##loopp", &playLoop_); ImGui::SameLine(); ImGui::TextUnformatted("wiederholen");
        }
        // plots
        const float w = ImGui::GetContentRegionAvail().x, h = 120 * dpi;
        ImDrawList* dl = ImGui::GetWindowDrawList();
        if (!r.instFreq.empty()) {
            ImGui::TextUnformatted("Momentanfrequenz");
            const ImVec2 a = ImGui::GetCursorScreenPos(); ImGui::Dummy(ImVec2(w, h));
            linePlot(dl, a, ImVec2(a.x + w, a.y + h), r.instFreq);
        }
        if (r.eyeTraces > 0 && r.eyeLen > 1) {
            ImGui::TextUnformatted("Augendiagramm");
            const ImVec2 a = ImGui::GetCursorScreenPos(); ImGui::Dummy(ImVec2(w, h));
            dl->AddRectFilled(a, ImVec2(a.x + w, a.y + h), col::rgb(19, 22, 27), 4);
            for (int t = 0; t < std::min(r.eyeTraces, 300); t++) {
                std::vector<ImVec2> pts((size_t)r.eyeLen);
                for (int i = 0; i < r.eyeLen; i++) pts[(size_t)i] = ImVec2(a.x + w * i / (r.eyeLen - 1), a.y + h * 0.5f - h * 0.45f * std::clamp(r.eye[(size_t)t * r.eyeLen + i], -1.1f, 1.1f));
                dl->AddPolyline(pts.data(), r.eyeLen, col::rgb(56, 189, 172, 40), 0, 1.f);
            }
        }
        if (!r.constellation.empty()) {
            ImGui::TextUnformatted("Konstellation");
            const float s = std::min(w, 220 * dpi);
            const ImVec2 a = ImGui::GetCursorScreenPos(); ImGui::Dummy(ImVec2(s, s));
            dl->AddRectFilled(a, ImVec2(a.x + s, a.y + s), col::rgb(19, 22, 27), 4);
            const ImVec2 c(a.x + s / 2, a.y + s / 2);
            dl->AddLine(ImVec2(a.x, c.y), ImVec2(a.x + s, c.y), col::rgb(40, 45, 55)); dl->AddLine(ImVec2(c.x, a.y), ImVec2(c.x, a.y + s), col::rgb(40, 45, 55));
            int k = 0;
            for (const cf32 p : r.constellation) { if (k++ > 4000) break; dl->AddRectFilled(ImVec2(c.x + p.real() * s * 0.4f, c.y - p.imag() * s * 0.4f), ImVec2(c.x + p.real() * s * 0.4f + 2, c.y - p.imag() * s * 0.4f + 2), col::rgb(240, 200, 60, 120)); }
        }
    }
    static void linePlot(ImDrawList* dl, ImVec2 a, ImVec2 b, const std::vector<float>& v) {
        dl->AddRectFilled(a, b, col::rgb(19, 22, 27), 4);
        float lo = 1e30f, hi = -1e30f;
        for (float x : v) { lo = std::min(lo, x); hi = std::max(hi, x); }
        if (hi <= lo) hi = lo + 1;
        const int cols = std::max(2, (int)(b.x - a.x));
        std::vector<ImVec2> mn((size_t)cols), mx((size_t)cols);
        for (int c = 0; c < cols; c++) {
            const size_t i0 = v.size() * (size_t)c / (size_t)cols, i1 = std::max(i0 + 1, v.size() * (size_t)(c + 1) / (size_t)cols);
            float a0 = 1e30f, a1 = -1e30f;
            for (size_t i = i0; i < i1 && i < v.size(); i++) { a0 = std::min(a0, v[i]); a1 = std::max(a1, v[i]); }
            const float y0 = b.y - (b.y - a.y) * (a0 - lo) / (hi - lo), y1 = b.y - (b.y - a.y) * (a1 - lo) / (hi - lo);
            dl->AddLine(ImVec2(a.x + (float)c, y0), ImVec2(a.x + (float)c, y1 - 1), col::accent);
        }
        char t[64]; std::snprintf(t, sizeof t, "%.0f … %.0f", lo, hi);
        dl->AddText(ImVec2(a.x + 4, a.y + 2), col::faint, t);
    }
    void panelBits() {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        bool ch = false;
        ui::label("umkehren"); ch |= ui::toggle("##inv", &bo_.invert);
        ui::label("differentiell"); ch |= ui::toggle("##dif", &bo_.diffDecode);
        ui::label("NRZI"); ch |= ui::toggle("##nrzi", &bo_.nrzi);
        ch |= ui::comboI("Manchester", "##man", &bo_.manchester, kManNames, 3);
        if (bo_.manchester) { bool ph = bo_.manchesterPhase == 1; ui::label("Paar-Versatz"); if (ui::toggle("##mph", &ph)) { bo_.manchesterPhase = ph ? 1 : 0; ch = true; } }
        ui::label("Bitfolge LSB zuerst"); ch |= ui::toggle("##rev", &bo_.bitReverse);
        int skip = (int)bo_.skip;
        if (ui::sliderI("Bits überspringen", "##skip", &skip, 0, 15)) { bo_.skip = (size_t)skip; ch = true; }
        ch |= ui::comboI("Ansicht", "##view", &view_, kViewNames, 3);
        ui::label("Muster suchen");
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        if (ImGui::InputTextWithHint("##pat", "z. B. 0x7E oder 1011 0010", pattern_, sizeof pattern_)) ch = true;
        if (ch) refreshBits();
        std::lock_guard<std::mutex> lk(resMu_);
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
        ImGui::Text("%zu Bits%s", bits_.size(), bitErr_ ? (", " + std::to_string(bitErr_) + " Manchester-Fehler").c_str() : "");
        if (pattern_[0]) {
            std::string pos;
            for (size_t i = 0; i < hits_.size() && i < 12; i++) pos += (i ? ", " : "") + std::to_string(hits_[i]);
            ImGui::TextWrapped("Muster %zu-mal gefunden%s%s", hits_.size(), hits_.empty() ? "" : " bei Bit ", pos.c_str());
        }
        ImGui::PopStyleColor();
        ImGui::PushFont(fonts().mono, 0.f);
        ImGui::InputTextMultiline("##bits", bitsText_.data(), bitsText_.size() + 1, ImVec2(-1, 260 * dpi), ImGuiInputTextFlags_ReadOnly);
        ImGui::PopFont();
    }
    void panelExport() {
        uint64_t t0, t1; double f0, f1;
        const bool have = selection(t0, t1, f0, f1);
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
        ImGui::TextWrapped(selF1_ > selF0_ ? "Exportiert wird die Auswahl, nur das gewählte Band (auf 0 Hz gemischt, Rate verringert)." :
                           selT1_ > selT0_ ? "Exportiert wird der gewählte Zeitbereich, das ganze Band." : "Keine Auswahl: die ganze Aufnahme.");
        ImGui::PopStyleColor();
        ui::comboI("Format", "##exf", &exFmt_, kExNames, 3);
        if (!gSaveDialog) return;
        ImGui::BeginDisabled(!have || busy());
        if (ImGui::Button("Auswahl speichern …")) {
            const char* ext[] = {"Auswahl.wav", "Auswahl.cf32", "Auswahl.sigmf-data"};
            const std::string p = gSaveDialog("Auswahl speichern", ext[exFmt_], FileAny);
            if (!p.empty()) {
                auto s = src_; const int fmt = exFmt_;
                runJob([this, s, t0, t1, f0, f1, p, fmt] {
                    std::string e;
                    const bool ok = wb::exportSelection(*s, t0, t1, f0, f1, p, fmt, e, [this](double q) { progress_.store(q); return true; });
                    setMsg(ok ? "gespeichert: " + p : "Speichern fehlgeschlagen: " + e);
                });
            }
        }
        ImGui::EndDisabled();
        std::lock_guard<std::mutex> lk(resMu_);
        if (haveDemod_ && !demod_.audio.empty() && ImGui::Button("Ton als WAV …")) {
            const std::string p = gSaveDialog("Ton speichern", "Ton.wav", FileAudio);
            std::string e;
            if (!p.empty()) msg_ = wb::writeWavMono16(p, demod_.audio, dp_.audioRate, e) ? "gespeichert: " + p : "Fehler: " + e;
        }
        if (!bits_.empty()) {
            if (ImGui::Button("Bits als Text …")) { const std::string p = gSaveDialog("Bits speichern", "Bits.txt", FileAny); std::string e; if (!p.empty()) msg_ = wb::writeBitsText(p, bits_, e) ? "gespeichert: " + p : "Fehler: " + e; }
            ImGui::SameLine();
            if (ImGui::Button("Bits als Binärdatei …")) { const std::string p = gSaveDialog("Bits speichern", "Bits.bin", FileAny); std::string e; if (!p.empty()) msg_ = wb::writeBitsBin(p, bits_, bo_.bitReverse, e) ? "gespeichert: " + p : "Fehler: " + e; }
        }
        if (haveMeas_ && !meas_.peaks.empty() && ImGui::Button("Spitzen als CSV …")) {
            const std::string p = gSaveDialog("Spitzen speichern", "Spitzen.csv", FileCsv);
            std::string e;
            if (!p.empty()) msg_ = wb::writeTextFile(p, wb::peaksCsv(meas_, src_ ? src_->centerHz() : 0), e) ? "gespeichert: " + p : "Fehler: " + e;
        }
    }

    void sourceControls() {
        if (gFileDialog && ImGui::Button("Datei öffnen …")) { const std::string p = gFileDialog("Aufnahme öffnen", FileIq); if (!p.empty()) openFile(p); }
        ImGui::SameLine();
        ImGui::BeginDisabled(snapRate_.load() <= 0);
        if (ImGui::Button("Schnappschuss")) takeSnapshot();
        ImGui::EndDisabled();
        ImGui::SameLine(); ImGui::SetNextItemWidth(80 * ImGui::GetStyle().FontScaleDpi);
        ImGui::Combo("##snap", &snapIdx_, kSnapNames, 3);
        if (src_) {
            ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
            ImGui::TextWrapped("%s  ·  %.0f S/s  ·  %.2f s%s%s", src_->name().c_str(), src_->rate(), src_->seconds(), src_->real() ? "  ·  reelles Signal" : "",
                               src_->centerHz() > 0 ? ("  ·  Mitte " + hz(src_->centerHz())).c_str() : "");
            ImGui::PopStyleColor();
        }
    }
    bool drawSettings() override {
        bool ch = false;
        sourceControls();
        if (ImGui::Button(bigOpen_ ? "Werkbank schließen" : "Werkbank öffnen")) { bigOpen_ = !bigOpen_; ch = true; }
        ui::heading("Rohdateien");
        float rr = (float)rawRate_ / 1e3f;
        ui::label("Abtastrate");
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        if (ImGui::InputFloat("##rr", &rr, 0, 0, "%.0f kS/s")) { rawRate_ = std::max(1.f, rr) * 1e3; ch = true; }
        ui::label("Stereo als IQ");
        ch |= ui::toggle("##stiq", &stereoIq_);
        msgLine();
        return ch;
    }
    void msgLine() {
        if (busy()) ImGui::ProgressBar((float)progress_.load(), ImVec2(-1, 0), "rechnet …");
        std::lock_guard<std::mutex> lk(resMu_);
        if (!msg_.empty()) { ImGui::PushStyleColor(ImGuiCol_Text, msg_.rfind("gespeichert", 0) == 0 ? col::accent : col::warn); ImGui::TextWrapped("%s", msg_.c_str()); ImGui::PopStyleColor(); }
    }
    void drawWindows() override {
        if (!bigOpen_) return;
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        ImGui::SetNextWindowSize(ImVec2(1300 * dpi, 780 * dpi), ImGuiCond_FirstUseEver);
        char name[96]; std::snprintf(name, sizeof name, "%s###workbench%d", title.empty() ? "Signal-Werkbank" : title.c_str(), id);
        if (ImGui::Begin(name, &bigOpen_, ImGuiWindowFlags_NoCollapse)) {
            sourceControls();
            const ImVec2 av = ImGui::GetContentRegionAvail();
            const float side = std::min(460 * dpi, av.x * 0.4f);
            ImGui::BeginChild("##left", ImVec2(av.x - side - 8, av.y), 0, ImGuiWindowFlags_NoScrollbar | ImGuiWindowFlags_NoScrollWithMouse);
            {
                const ImVec2 a = ImGui::GetCursorScreenPos(), s = ImGui::GetContentRegionAvail();
                const float foot = ImGui::GetFrameHeightWithSpacing() + 4 * dpi;
                spectrogram(ImGui::GetWindowDrawList(), a, ImVec2(a.x + s.x, a.y + s.y - foot));
                ImGui::SetCursorScreenPos(ImVec2(a.x, a.y + s.y - foot + 4 * dpi));
                ImGui::SetNextItemWidth(90 * dpi);
                ImGui::Combo("FFT", &fftIdx_, kFftNames, 6);
                ImGui::SameLine();
                ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
                ImGui::TextUnformatted("Ziehen: Zeit und Band wählen  ·  Doppelklick: Auswahl weg  ·  Rad: Zeit zoomen  ·  Umschalt+Rad: alles  ·  rechts ziehen: verschieben");
                ImGui::PopStyleColor();
            }
            ImGui::EndChild();
            ImGui::SameLine();
            ImGui::BeginChild("##right", ImVec2(side, av.y));
            if (src_) {
                uint64_t t0, t1; double f0, f1;
                selection(t0, t1, f0, f1);
                ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
                ImGui::TextWrapped("Auswahl: %.4f – %.4f s%s", (double)t0 / src_->rate(), (double)t1 / src_->rate(), f1 > f0 ? (",  " + hz(f0) + " bis " + hz(f1)).c_str() : ",  ganzes Band");
                ImGui::PopStyleColor();
            }
            msgLine();
            if (ImGui::BeginTabBar("##tabs")) {
                auto fl = [this](int i) { return tabReq_ == i ? ImGuiTabItemFlags_SetSelected : 0; };
                if (ImGui::BeginTabItem("Messen", nullptr, fl(0))) { panelMeasure(); ImGui::EndTabItem(); }
                if (ImGui::BeginTabItem("Demodulieren", nullptr, fl(1))) { panelDemod(); ImGui::EndTabItem(); }
                if (ImGui::BeginTabItem("Bits", nullptr, fl(2))) { panelBits(); ImGui::EndTabItem(); }
                if (ImGui::BeginTabItem("Export", nullptr, fl(3))) { panelExport(); ImGui::EndTabItem(); }
                tabReq_ = -1;
                ImGui::EndTabBar();
            }
            ImGui::EndChild();
        }
        ImGui::End();
    }
    std::string status() const override {
        if (!src_) return "keine Aufnahme";
        char t[96]; std::snprintf(t, sizeof t, "%s  ·  %.1f s", src_->name().c_str(), src_->seconds());
        return t;
    }
    std::vector<Field> fields() override {
        return {fieldInt("schnappschuss", snapIdx_, 0, 2), fieldInt("fft", fftIdx_, 0, 5), fieldBool("stereo_iq", stereoIq_), fieldBool("fenster", bigOpen_)};
    }

    // tests
    void testSelect(uint64_t t0, uint64_t t1, double f0, double f1) { selT0_ = t0; selT1_ = t1; selF0_ = f0; selF1_ = f1; }
    void testParams(int kind, double baud) { dp_.kind = kind; dp_.baud = baud; }
    void showTab(int i) { tabReq_ = i; refreshBits(); }
    wb::Measurement testMeasure() { doMeasure(); joinJob(); std::lock_guard<std::mutex> lk(resMu_); return meas_; }
    wb::DemodResult testDemod() { doDemod(); joinJob(); std::lock_guard<std::mutex> lk(resMu_); return demod_; }

private:
    std::shared_ptr<wb::Source> src_;
    std::unique_ptr<wb::Overview> ov_;
    std::unique_ptr<wb::SpecEngine> eng_;
    wb::SpecParams lastReq_;
    wb::SpecImage img_;
    uint64_t imgSeq_ = 0;
    ImTextureData* tex_ = nullptr;
    int texW_ = 1, texH_ = 1;
    uint64_t vt0_ = 0, vt1_ = 1, selT0_ = 0, selT1_ = 0, dragT_ = 0;
    double selF0_ = 0, selF1_ = 0, dragF_ = 0;
    bool dragging_ = false, bigOpen_ = false, stereoIq_ = false, playLoop_ = false;
    int fftIdx_ = 2, snapIdx_ = 1, view_ = 0, exFmt_ = 2, tabReq_ = -1;
    double rawRate_ = 2048000;
    char pattern_[64] = "";
    // snapshot buffer
    std::mutex snapMu_;
    std::vector<cf32> snap_;
    size_t snapCap_ = 0;
    uint64_t snapW_ = 0, snapFill_ = 0;
    double snapCentre_ = 0;
    std::atomic<double> snapRate_{0};
    // jobs and results
    std::thread job_;
    std::atomic<bool> busy_{false};
    std::atomic<double> progress_{0};
    mutable std::mutex resMu_;
    wb::Measurement meas_;
    wb::DemodResult demod_;
    wb::DemodParams dp_;
    wb::BitOpts bo_;
    wb::Bits bits_;
    size_t bitErr_ = 0;
    std::string bitsText_, msg_;
    std::vector<size_t> hits_;
    bool haveMeas_ = false, haveDemod_ = false;
    // sound
    std::mutex playMu_;
    std::vector<float> play_;
    size_t playPos_ = 0;
    std::atomic<bool> playing_{false};
};

}  // namespace

Module* makeWorkbench() { return new Workbench(); }
bool workbenchOpen(Module* m, const std::string& path) { return static_cast<Workbench*>(m)->openFile(path); }
bool workbenchSnapshot(Module* m) { return static_cast<Workbench*>(m)->takeSnapshot(); }
void workbenchShowTab(Module* m, int tab) { static_cast<Workbench*>(m)->showTab(tab); }
void workbenchSelect(Module* m, uint64_t t0, uint64_t t1, double f0, double f1) { static_cast<Workbench*>(m)->testSelect(t0, t1, f0, f1); }
std::string workbenchMeasureText(Module* m, double* obw, double* baud) {
    const auto r = static_cast<Workbench*>(m)->testMeasure();
    if (obw) *obw = r.obwHz;
    if (baud) *baud = r.sym.baud;
    return r.valid ? "ok" : r.why;
}
size_t workbenchDemodBits(Module* m, int kind, double baud, std::vector<uint8_t>* bits) {
    auto* w = static_cast<Workbench*>(m);
    w->testParams(kind, baud);
    const auto r = w->testDemod();
    if (bits) *bits = r.bits;
    return r.ok ? r.bits.size() : 0;
}

}  // namespace sw
