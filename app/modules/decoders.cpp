// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk modules, stage 6a: decoders for the sound of a short-wave receiver (KW radio, ATS25, or the general receiver in USB).
// Each takes audio, passes it on unchanged (so a loudspeaker can follow) and feeds OnAir's decoder:
//   Wetterfax      FaxDecoder (start / stop tones, phasing, slant), after OnAir's marine front end and fax audio filter
//   NAVTEX         SITOR-B / CCIR 476 with OnAir's FSK finder and slicer, both polarities
//   RTTY           HfdigRtty (45.45 .. 100 Bd, 85 .. 850 Hz shift, automatic search) at 8 kHz
//   Olivia & Co.   HfdigKbd: Olivia, Contestia, MFSK, THOR, DominoEX, Hellschreiber at 8 kHz
//   PSK            PskReceiver: every BPSK / QPSK / 8PSK signal in the audio band at once
//   CW             CwReceiver: every CW signal in the audio band at once, speed learned per sender
// The audio is the upper sideband: the radio is tuned so the signal's tones fall at about 300 .. 3000 Hz.
#include "modules.h"
#include "audio_analytic.h"
#include "decoder_util.h"
#include "dect2/cw/cw_rx.h"
#include "dect2/cw/cw_tel.h"
#include "dect2/dsp/iq_dsp.h"
#include "dect2/hfdig/hfdig_kbd.h"
#include "dect2/hfdig/hfdig_rtty.h"
#include "dect2/marine/marine_dsp.h"
#include "dect2/marine/marine_fax.h"
#include "dect2/marine/marine_navtex.h"
#include "dect2/marine/marine_tel.h"
#include "dect2/psk/psk_rx.h"
#include "dect2/psk/psk_tel.h"
#include "ui/texture_pool.h"
#include "ui/widgets.h"
#include "stb_image.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <deque>
#include <chrono>
#include <filesystem>
#include <map>
#include <mutex>

namespace sw {
namespace {
// ---------------------------------------------------------------- a small PNG writer (grey, stored deflate blocks: no compression library)
uint32_t crc32(const uint8_t* d, size_t n, uint32_t c = 0) {
    static uint32_t t[256]; static bool init = false;
    if (!init) { for (uint32_t i = 0; i < 256; i++) { uint32_t x = i; for (int k = 0; k < 8; k++) x = x & 1 ? 0xEDB88320u ^ (x >> 1) : x >> 1; t[i] = x; } init = true; }
    c = ~c;
    for (size_t i = 0; i < n; i++) c = t[(c ^ d[i]) & 0xFF] ^ (c >> 8);
    return ~c;
}
bool writePngGray(const std::string& path, int w, int h, const uint8_t* pix) {
    std::vector<uint8_t> raw;
    raw.reserve((size_t)(w + 1) * h);
    for (int y = 0; y < h; y++) { raw.push_back(0); raw.insert(raw.end(), pix + (size_t)y * w, pix + (size_t)(y + 1) * w); }
    std::vector<uint8_t> z = {0x78, 0x01};
    uint32_t a = 1, b = 0;
    for (uint8_t v : raw) { a = (a + v) % 65521; b = (b + a) % 65521; }
    for (size_t p = 0; p < raw.size() || p == 0; p += 65535) {
        const size_t n = std::min<size_t>(65535, raw.size() - p);
        const bool last = p + n >= raw.size();
        z.push_back(last ? 1 : 0); z.push_back((uint8_t)n); z.push_back((uint8_t)(n >> 8)); z.push_back((uint8_t)~n); z.push_back((uint8_t)(~n >> 8));
        z.insert(z.end(), raw.begin() + (long)p, raw.begin() + (long)(p + n));
        if (last) break;
    }
    const uint32_t ad = (b << 16) | a;
    z.push_back((uint8_t)(ad >> 24)); z.push_back((uint8_t)(ad >> 16)); z.push_back((uint8_t)(ad >> 8)); z.push_back((uint8_t)ad);
    FILE* f = openUtf8(path, "wb");
    if (!f) return false;
    auto chunk = [&](const char* type, const std::vector<uint8_t>& d) {
        uint8_t len[4] = {(uint8_t)(d.size() >> 24), (uint8_t)(d.size() >> 16), (uint8_t)(d.size() >> 8), (uint8_t)d.size()};
        std::fwrite(len, 1, 4, f);
        std::vector<uint8_t> td(type, type + 4); td.insert(td.end(), d.begin(), d.end());
        std::fwrite(td.data(), 1, td.size(), f);
        const uint32_t c = crc32(td.data(), td.size());
        uint8_t cb[4] = {(uint8_t)(c >> 24), (uint8_t)(c >> 16), (uint8_t)(c >> 8), (uint8_t)c};
        std::fwrite(cb, 1, 4, f);
    };
    const uint8_t sig[8] = {0x89, 'P', 'N', 'G', 0x0D, 0x0A, 0x1A, 0x0A};
    std::fwrite(sig, 1, 8, f);
    std::vector<uint8_t> ih = {(uint8_t)(w >> 24), (uint8_t)(w >> 16), (uint8_t)(w >> 8), (uint8_t)w, (uint8_t)(h >> 24), (uint8_t)(h >> 16), (uint8_t)(h >> 8), (uint8_t)h, 8, 0, 0, 0, 0};
    chunk("IHDR", ih); chunk("IDAT", z); chunk("IEND", {});
    return std::fclose(f) == 0;
}

// ---------------------------------------------------------------- the common part: audio through, text log, window
class DecoderBase : public Module {
public:
    std::vector<PortDesc> inputs() const override { return {{"Audio", PortType::Audio}}; }
    std::vector<PortDesc> outputs() const override { return {{"Audio", PortType::Audio}}; }
    void process(const Signal* const* in, Signal* out) override {
        if (!in[0]) { std::fill(out[0].audio.begin(), out[0].audio.end(), 0.f); out[0].silent = true; return; }
        out[0].copyFrom(*in[0]);
        if (in[0]->silent) return;
        for (int i = 0; i < kBlock; i++) mono_[(size_t)i] = 0.5f * (in[0]->audio[(size_t)(2 * i)] + in[0]->audio[(size_t)(2 * i + 1)]);
        feed(mono_, kBlock);
        if (++tick_ >= 25) { tick_ = 0; poll(); }   // telemetry 4 times a second
    }
    virtual void feed(const float* x48k, int n) = 0;
    virtual void poll() {}
    virtual void settings(bool& ch) = 0;
    virtual void view(float height) = 0;           // the decoded text / picture
    virtual std::string saveText() { return {}; }  // the "save" button: what goes into a text file
    virtual void clearAll() {}
    virtual const char* fileTag() const { return "Text"; }

    bool hasStage() const override { return true; }
    bool drawStage(float w, float h) override {
        ImGui::BeginChild("##stageview", ImVec2(w, h), ImGuiChildFlags_None, ImGuiWindowFlags_NoScrollbar);
        view(h - 4);
        ImGui::EndChild();
        return false;
    }
    bool drawSettings() override {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        bool ch = false;
        if (!onStage) {   // on the stage the view stands large beside the settings
            view(240 * dpi);
            if (ImGui::Button(big_ ? "Fenster schließen" : "Großes Fenster")) { big_ = !big_; ch = true; }
            ImGui::SameLine();
        }
        if (ImGui::Button("Speichern")) save();
        ImGui::SameLine();
        if (ImGui::Button("Leeren")) clearAll();
        {
            std::lock_guard<std::mutex> lk(baseMu_);
            if (!saved_.empty()) { ImGui::PushStyleColor(ImGuiCol_Text, col::faint); ImGui::TextWrapped("%s", saved_.c_str()); ImGui::PopStyleColor(); }
        }
        settings(ch);
        return ch;
    }
    void save() {
        const std::string t = saveText();
        std::lock_guard<std::mutex> lk(baseMu_);
        if (t.empty()) { saved_ = "nichts zu speichern"; return; }
        std::error_code ec;
        const std::string dir = docsDir("Decoder");
        fs::create_directories(utf8Path(dir), ec);
        const std::string p = pathUtf8(utf8Path(dir) / (std::string(fileTag()) + "_" + stamp() + ".txt"));
        FILE* f = openUtf8(p, "wb");
        if (!f) { saved_ = "konnte nicht speichern: " + p; return; }
        std::fwrite(t.data(), 1, t.size(), f);
        std::fclose(f);
        saved_ = "gespeichert: " + p;
    }
    void drawWindows() override {
        if (!big_) return;
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        ImGui::SetNextWindowSize(ImVec2(900 * dpi, 620 * dpi), ImGuiCond_FirstUseEver);
        char name[96]; std::snprintf(name, sizeof name, "%s###dec%d", title.empty() ? typeId() : title.c_str(), id);
        if (ImGui::Begin(name, &big_, ImGuiWindowFlags_NoCollapse)) view(ImGui::GetContentRegionAvail().y - 4);
        ImGui::End();
    }
    // a scrolling text box that stays at the end while new text comes
    static void textBox(const char* id, const std::string& text, float h) {
        ImGui::PushStyleColor(ImGuiCol_ChildBg, col::v(col::rgb(19, 22, 27)));
        ImGui::BeginChild(id, ImVec2(-1, h), ImGuiChildFlags_Borders);
        ImGui::PushFont(fonts().mono, 0.f);
        const bool atEnd = ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 4;
        ImGui::TextWrapped("%s", text.empty() ? " " : text.c_str());
        if (atEnd) ImGui::SetScrollHereY(1.f);
        ImGui::PopFont();
        ImGui::EndChild();
        ImGui::PopStyleColor();
    }
    std::vector<Field> baseFields() { return {fieldBool("grosses_fenster", big_)}; }

protected:
    float mono_[kBlock] = {};
    int tick_ = 0;
    bool big_ = false;
    std::mutex baseMu_;
    std::string saved_;
};

// 48 kHz audio -> 8 kHz (OnAir's HF decoders)
class To8k {
public:
    To8k() { lp_.design(121, 3600.0 / 48000.0, 6); }
    template <class F> void run(const float* x, int n, F&& f) { for (int i = 0; i < n; i++) { float y; if (lp_.push(x[i], y)) { buf_[k_++] = y; if (k_ == 80) { f(buf_, 80); k_ = 0; } } } }
private:
    dect2::iq::RealFir lp_;
    float buf_[80] = {};
    int k_ = 0;
};

// ================================================================ weather fax

const char* const kLpmNames[] = {"automatisch", "60", "90", "120", "240"};
const int kLpm[] = {0, 60, 90, 120, 240};
const char* const kIocNames[] = {"aus dem Startton", "576", "288"};
const int kIoc[] = {0, 576, 288};
const char* const kFaxState[] = {"wartet auf den Startton", "Phasing (Zeilenanfang suchen)", "empfängt", "beendet"};

// the gallery: every saved chart, oldest first; the film plays the same chart day after day (same transmission time, +-10 min)
struct FaxPic { std::string path, label; int minute = 0; long long key = 0; };
std::vector<FaxPic> scanFaxFolder(const std::string& dir) {
    std::vector<FaxPic> v;
    std::error_code ec;
    for (fs::directory_iterator it(utf8Path(dir), ec), end; !ec && it != end; it.increment(ec)) {
        const std::string name = pathUtf8(it->path().filename());
        int Y, M, D, h, m, sec;
        if (name.size() < 10 || name.substr(name.size() - 4) != ".png") continue;
        if (std::sscanf(name.c_str(), "Wetterfax_%d-%d-%d_%2d%2d%2d", &Y, &M, &D, &h, &m, &sec) != 6) continue;
        FaxPic p;
        p.path = pathUtf8(it->path());
        p.minute = h * 60 + m;
        p.key = ((((long long)Y * 100 + M) * 100 + D) * 10000 + h * 100 + m) * 100 + sec;
        char b[48]; std::snprintf(b, sizeof b, "%02d.%02d.%04d  %02d:%02d", D, M, Y, h, m);
        p.label = b;
        v.push_back(p);
    }
    std::sort(v.begin(), v.end(), [](const FaxPic& a, const FaxPic& b) { return a.key < b.key; });
    return v;
}
std::vector<int> faxFilm(const std::vector<FaxPic>& v, int sel, bool sameSlot) {
    std::vector<int> f;
    for (int i = 0; i < (int)v.size(); i++) {
        if (sameSlot && sel >= 0 && sel < (int)v.size()) {
            int d = std::abs(v[(size_t)i].minute - v[(size_t)sel].minute);
            d = std::min(d, 1440 - d);
            if (d > 10) continue;
        }
        f.push_back(i);
    }
    return f;
}

class FaxModule : public DecoderBase {
public:
    FaxModule() { fax_.configure(12000.0); front_.configure(48000.0); front_.setOffsetHz(0); dir_ = docsDir("Wetterfax"); }
    ~FaxModule() override { if (tex_) ui::releaseTexture(tex_); if (gtex_) ui::releaseTexture(gtex_); }
    const char* typeId() const override { return "fax"; }
    const char* fileTag() const override { return "Wetterfax"; }
    void feed(const float* x, int n) override {
        if (dirty_.exchange(false)) {
            fax_.setLpm(kLpm[std::clamp(lpm_, 0, 4)]); fax_.setIoc(kIoc[std::clamp(ioc_, 0, 2)]);
            fax_.setAutoSlant(autoSlant_); fax_.setSlantPpm(slant_); fax_.setNoiseFilter(noiseFilter_);
        }
        if (resetReq_.exchange(false)) { fax_.reset(); front_.reset(); faxAudio_.reset(); }
        an_.resize((size_t)n);
        for (int i = 0; i < n; i++) an_[(size_t)i] = bb_.push(x[i]);
        base_.clear(); front_.process(an_.data(), an_.size(), base_);
        aud_.clear(); faxAudio_.process(base_.data(), base_.size(), aud_);
        if (!aud_.empty()) fax_.push(aud_.data(), aud_.size());
    }
    void poll() override {
        const dect2::FaxStatus st = fax_.status();
        dect2::FaxImage im;
        uint64_t seq = imgSeq_;
        const bool newImg = fax_.latestImage(im, seq);
        std::lock_guard<std::mutex> lk(mu_);
        // a picture that ended (or a new one started over an unsaved one): to the folder
        if (autoSave_ && prevState_ == 2 && st.state != 2 && img_.height > 50) saveImage(img_);
        prevState_ = st.state;
        st_ = st;
        if (newImg) { img_ = std::move(im); imgSeq_ = seq; texDirty_ = true; }
    }
    bool saveImage(const dect2::FaxImage& im) {
        std::error_code ec;
        fs::create_directories(utf8Path(dir_), ec);
        const std::string p = pathUtf8(utf8Path(dir_) / ("Wetterfax_" + stamp() + ".png"));
        const bool ok = writePngGray(p, im.width, im.height, im.pix.data());
        lastSaved_ = ok ? p : "konnte nicht speichern: " + p;
        galDirty_ = true;
        return ok;
    }
    std::string saveText() override {
        std::lock_guard<std::mutex> lk(mu_);
        if (img_.height <= 0) return {};
        saveImage(img_);
        { std::lock_guard<std::mutex> lb(baseMu_); saved_ = lastSaved_; }
        return {};
    }
    void clearAll() override { resetReq_.store(true); std::lock_guard<std::mutex> lk(mu_); img_ = dect2::FaxImage(); texDirty_ = true; }
    void view(float h) override {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        if (ImGui::RadioButton("Empfang", !gallery_)) gallery_ = false;
        ImGui::SameLine();
        if (ImGui::RadioButton("Galerie", gallery_)) { gallery_ = true; galDirty_ = true; }
        h -= ImGui::GetFrameHeightWithSpacing();
        if (gallery_) { galleryView(h); return; }
        std::lock_guard<std::mutex> lk(mu_);
        ImGui::PushStyleColor(ImGuiCol_Text, st_.state == 2 ? col::accent : col::dim);
        ImGui::TextWrapped("%s  ·  %d Zeilen  ·  %d U/min, IOC %d  ·  Ton %.0f Hz  ·  Schwarz bei %.0f Hz%s", kFaxState[std::clamp(st_.state, 0, 3)], st_.lines, st_.lpm, st_.ioc,
                           st_.toneHz, st_.blackHz, std::fabs(st_.blackHz - 1500) > 60 ? " (verstimmt?)" : "");
        ImGui::PopStyleColor();
        const ImVec2 a = ImGui::GetCursorScreenPos();
        const float w = ImGui::GetContentRegionAvail().x, hh = std::max(60.f, h - ImGui::GetTextLineHeightWithSpacing() * 2);
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->AddRectFilled(a, ImVec2(a.x + w, a.y + hh), col::rgb(19, 22, 27), 4 * dpi);
        if (img_.width > 0 && img_.height > 0) {
            if (!tex_) tex_ = ui::takeTexture(kTex, kTex);
            // the whole picture, scaled into the texture (aspect kept)
            const float sc = std::min((float)kTex / img_.width, (float)kTex / img_.height);
            tw_ = std::max(1, (int)(img_.width * sc)); th_ = std::max(1, (int)(img_.height * sc));
            if (texDirty_) {
                for (int y = 0; y < th_; y++) {
                    auto* px = (uint32_t*)tex_->GetPixelsAt(0, y);
                    const int sy = std::min(img_.height - 1, (int)(y / sc));
                    for (int x = 0; x < tw_; x++) { const uint8_t g = img_.pix[(size_t)sy * img_.width + std::min(img_.width - 1, (int)(x / sc))]; px[x] = IM_COL32(g, g, g, 255); }
                }
                ui::queueTextureRows(tex_, 0, th_);
                texDirty_ = false;
            }
            const float s2 = std::min(w / tw_, hh / th_);
            const ImVec2 b(a.x + tw_ * s2, a.y + th_ * s2);
            dl->AddImage(tex_->GetTexRef(), a, b, ImVec2(0, 0), ImVec2((float)tw_ / kTex, (float)th_ / kTex));
        } else dl->AddText(ImVec2(a.x + 8, a.y + 8), col::faint, "Noch kein Bild. Empfänger auf USB, Frequenz 1,9 kHz unter der Sendefrequenz (z. B. DWD Pinneberg 3853,1 / 7878,1 / 13880,6 kHz).");
        ImGui::Dummy(ImVec2(w, hh));
        if (!lastSaved_.empty()) { ImGui::PushStyleColor(ImGuiCol_Text, col::faint); ImGui::TextWrapped("%s", lastSaved_.c_str()); ImGui::PopStyleColor(); }
    }
    void settings(bool& ch) override {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        ImGui::SameLine();
        if (ImGui::Button("Neues Bild")) resetReq_.store(true);
        ui::heading("Einstellungen");
        if (ui::comboI("Umdrehungen/min", "##lpm", &lpm_, kLpmNames, 5)) { dirty_.store(true); ch = true; }
        if (ui::comboI("IOC", "##ioc", &ioc_, kIocNames, 3)) { dirty_.store(true); ch = true; }
        ui::label("Schräglauf automatisch");
        if (ui::toggle("##as", &autoSlant_)) { dirty_.store(true); ch = true; }
        float s = (float)slant_;
        if (ui::sliderF("Schräglauf von Hand", "##sl", &s, -300.f, 300.f, "%.0f ppm")) { slant_ = s; dirty_.store(true); ch = true; }
        ui::label("Rauschfilter");
        if (ui::toggle("##nf", &noiseFilter_)) { dirty_.store(true); ch = true; }
        ui::label("Bilder speichern");
        ch |= ui::toggle("##auto", &autoSave_);
        ImGui::SameLine(); ui::help("Jedes fertige Bild kommt als PNG in den Ordner.");
        ui::label("Ordner");
        ImGui::TextWrapped("%s", dir_.c_str());
        if (gOpenFolder) {
            ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * dpi);
            if (ImGui::Button("Ordner öffnen")) gOpenFolder(dir_);
        }
    }
    std::string status() const override {
        std::lock_guard<std::mutex> lk(mu_);
        char t[80]; std::snprintf(t, sizeof t, "%s  ·  %d Zeilen", kFaxState[std::clamp(st_.state, 0, 3)], st_.lines);
        return t;
    }
    std::vector<Field> fields() override {
        auto v = baseFields();
        v.push_back(fieldBool("galerie_gleiche_karte", sameSlot_));
        v.push_back(fieldFloat("galerie_bilder_s", fps_, 0.5f, 8.f));
        for (auto& f : {fieldInt("upm", lpm_, 0, 4), fieldInt("ioc", ioc_, 0, 2), fieldBool("schraeglauf_auto", autoSlant_), fieldBool("rauschfilter", noiseFilter_), fieldBool("speichern", autoSave_)}) v.push_back(f);
        return v;
    }
    void applySettings() override { dirty_.store(true); }
    // ------------------------------------------------ the gallery
    struct Small { int w = 0, h = 0; std::vector<uint8_t> pix; };
    const Small* picture(const std::string& path) {
        auto it = cache_.find(path);
        if (it != cache_.end()) return &it->second;
        if (cache_.size() > 150) cache_.clear();
        Small sm;
        FILE* f = openUtf8(path, "rb");
        if (f) {
            std::vector<unsigned char> bytes;
            unsigned char buf[65536];
            size_t n;
            while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) bytes.insert(bytes.end(), buf, buf + n);
            std::fclose(f);
            int w = 0, h = 0, c = 0;
            if (unsigned char* px = stbi_load_from_memory(bytes.data(), (int)bytes.size(), &w, &h, &c, 1)) {
                // down to the texture size (box average), so a long film stays small in memory
                const float sc = std::min(1.f, std::min((float)kTex / w, (float)kTex / h));
                sm.w = std::max(1, (int)(w * sc)); sm.h = std::max(1, (int)(h * sc));
                sm.pix.resize((size_t)sm.w * sm.h);
                for (int y = 0; y < sm.h; y++) {
                    const int y0 = (int)(y / sc), y1 = std::max(y0 + 1, std::min(h, (int)((y + 1) / sc)));
                    for (int x = 0; x < sm.w; x++) {
                        const int x0 = (int)(x / sc), x1 = std::max(x0 + 1, std::min(w, (int)((x + 1) / sc)));
                        unsigned sum = 0, k = 0;
                        for (int yy = y0; yy < y1; yy++) for (int xx = x0; xx < x1; xx++) { sum += px[(size_t)yy * w + xx]; k++; }
                        sm.pix[(size_t)y * sm.w + x] = (uint8_t)(sum / std::max(1u, k));
                    }
                }
                stbi_image_free(px);
            }
        }
        return &(cache_[path] = std::move(sm));
    }
    void galleryView(float h) {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        if (galDirty_) { galDirty_ = false; pics_ = scanFaxFolder(dir_); if (sel_ >= (int)pics_.size() || sel_ < 0) sel_ = (int)pics_.size() - 1; shown_ = ""; }
        if (pics_.empty()) {
            ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
            ImGui::TextWrapped("Noch keine gespeicherten Wetterkarten im Ordner %s. Jedes fertige Bild landet hier (\"Bilder speichern\" an).", dir_.c_str());
            ImGui::PopStyleColor();
            return;
        }
        // the film: the pictures of the same chart (same transmission time) one after the other
        const std::vector<int> film = faxFilm(pics_, sel_, sameSlot_);
        if (ImGui::Button(playing_ ? "Anhalten" : "Film abspielen")) { playing_ = !playing_; nextAt_ = 0; if (playing_ && !film.empty() && (film.back() == sel_)) sel_ = film.front(); }
        ImGui::SameLine();
        ImGui::Checkbox("nur dieselbe Karte", &sameSlot_);
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("Nur die Bilder mit derselben Sendezeit (±10 min) – das ist jeden Tag dieselbe Karte, so sieht man die Zugbahn der Tiefs.");
        ImGui::SameLine();
        ImGui::SetNextItemWidth(110 * dpi);
        ImGui::SliderFloat("##fps", &fps_, 0.5f, 8.f, "%.1f Bilder/s");
        ImGui::SameLine();
        ImGui::Text("%d Bilder", (int)film.size());
        if (playing_ && !film.empty()) {
            const double now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
            if (now >= nextAt_) {
                nextAt_ = now + 1.0 / std::max(0.5f, fps_);
                auto it = std::find(film.begin(), film.end(), sel_);
                sel_ = (it == film.end() || it + 1 == film.end()) ? film.front() : *(it + 1);
            }
        }
        const float listW = 190 * dpi, hh = std::max(80.f, h - ImGui::GetFrameHeightWithSpacing());
        ImGui::BeginChild("##galist", ImVec2(listW, hh), ImGuiChildFlags_Borders);
        for (int i = (int)pics_.size() - 1; i >= 0; i--) {
            const bool inFilm = std::find(film.begin(), film.end(), i) != film.end();
            if (!inFilm) ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
            if (ImGui::Selectable((pics_[(size_t)i].label + "##" + std::to_string(i)).c_str(), i == sel_)) { sel_ = i; playing_ = false; }
            if (!inFilm) ImGui::PopStyleColor();
        }
        ImGui::EndChild();
        ImGui::SameLine();
        const ImVec2 a = ImGui::GetCursorScreenPos();
        const float w = ImGui::GetContentRegionAvail().x;
        ImDrawList* dl = ImGui::GetWindowDrawList();
        dl->AddRectFilled(a, ImVec2(a.x + w, a.y + hh), col::rgb(19, 22, 27), 4 * dpi);
        if (sel_ >= 0 && sel_ < (int)pics_.size()) {
            const Small* p = picture(pics_[(size_t)sel_].path);
            if (p && p->w > 0) {
                if (!gtex_) gtex_ = ui::takeTexture(kTex, kTex);
                if (shown_ != pics_[(size_t)sel_].path) {
                    shown_ = pics_[(size_t)sel_].path;
                    for (int y = 0; y < p->h; y++) {
                        auto* px = (uint32_t*)gtex_->GetPixelsAt(0, y);
                        for (int x = 0; x < p->w; x++) { const uint8_t g = p->pix[(size_t)y * p->w + x]; px[x] = IM_COL32(g, g, g, 255); }
                    }
                    ui::queueTextureRows(gtex_, 0, p->h);
                }
                const float s2 = std::min(w / p->w, (hh - 20 * dpi) / p->h);
                dl->AddImage(gtex_->GetTexRef(), a, ImVec2(a.x + p->w * s2, a.y + p->h * s2), ImVec2(0, 0), ImVec2((float)p->w / kTex, (float)p->h / kTex));
                dl->AddText(ImVec2(a.x + 6, a.y + hh - 18 * dpi), col::dim, pics_[(size_t)sel_].label.c_str());
            } else dl->AddText(ImVec2(a.x + 8, a.y + 8), col::warn, "Bild nicht lesbar");
        }
        ImGui::Dummy(ImVec2(w, hh));
    }

    void testGallery(const std::string& d, int sel) { dir_ = d; gallery_ = true; galDirty_ = true; pics_ = scanFaxFolder(dir_); galDirty_ = false; sel_ = sel < 0 ? (int)pics_.size() + sel : sel; shown_.clear(); }
    // tests
    dect2::FaxStatus testStatus() { std::lock_guard<std::mutex> lk(mu_); return st_; }
    dect2::FaxImage testImage() { std::lock_guard<std::mutex> lk(mu_); return img_; }

private:
    static constexpr int kTex = 1024;
    AudioToBaseband bb_;
    dect2::marine::Front front_;
    dect2::marine::FaxAudio faxAudio_;
    dect2::FaxDecoder fax_;
    std::vector<cf32> an_, base_;
    std::vector<float> aud_;
    std::atomic<bool> dirty_{true}, resetReq_{false};
    int lpm_ = 0, ioc_ = 0, prevState_ = 0, tw_ = 1, th_ = 1;
    double slant_ = 0;
    bool autoSlant_ = true, noiseFilter_ = true, autoSave_ = true, texDirty_ = false;
    mutable std::mutex mu_;
    dect2::FaxStatus st_;
    dect2::FaxImage img_;
    uint64_t imgSeq_ = 0;
    std::string dir_, lastSaved_;
    ImTextureData* tex_ = nullptr;
    // the gallery
    bool gallery_ = false, galDirty_ = true, playing_ = false, sameSlot_ = true;
    float fps_ = 2.f;
    double nextAt_ = 0;
    int sel_ = -1;
    std::vector<FaxPic> pics_;
    std::map<std::string, Small> cache_;
    std::string shown_;
    ImTextureData* gtex_ = nullptr;
};

// ================================================================ NAVTEX

class NavtexModule : public DecoderBase {
public:
    NavtexModule() {
        front_.configure(48000.0);
        for (auto& d : nav_) d.setCallback([this](const dect2::NavtexMessage& m) { onMsg(m); });
        nav_[0].setCharCallback([this](int c, bool) { onChar(0, c); });
        nav_[1].setCharCallback([this](int c, bool) { onChar(1, c); });
    }
    const char* typeId() const override { return "navtex"; }
    const char* fileTag() const override { return "NAVTEX"; }
    void feed(const float* x, int n) override {
        const double c = centre_.load(std::memory_order_relaxed);
        if (c != usedCentre_) { usedCentre_ = c; front_.setOffsetHz(c); fsk_.reset(); spec_.reset(); }
        an_.resize((size_t)n);
        for (int i = 0; i < n; i++) an_[(size_t)i] = bb_.push(x[i]);
        base_.clear(); front_.process(an_.data(), an_.size(), base_);
        if (base_.empty()) return;
        if (spec_.push(base_.data(), base_.size())) {
            info_ = spec_.findFsk(170.0, 600.0);
            if (info_.found) fsk_.setCentreHz(info_.centreHz);
        }
        fsk_.process(base_.data(), base_.size(), [&](float v) { nav_[0].pushBit(v); nav_[1].pushBit(v); });
        t_ += (double)n / kRate;
    }
    void onChar(int which, int c) {   // the live line of the polarity that is locked
        if (!nav_[which].locked() || c <= 0) return;
        std::lock_guard<std::mutex> lk(mu_);
        if (c == '\r') return;
        live_ += (char)c;
        if (live_.size() > 3000) live_.erase(0, live_.size() - 3000);
    }
    void onMsg(const dect2::NavtexMessage& m) {
        std::lock_guard<std::mutex> lk(mu_);
        for (auto& o : msgs_) if (o.m.header == m.header && o.m.text == m.text) { o.repeats++; return; }   // heard again (the other polarity, or a repeat)
        Msg x{m, stamp("%d.%m. %H:%M")};
        msgs_.push_back(x);
        if (msgs_.size() > 200) msgs_.erase(msgs_.begin());
        live_.clear();
    }
    void poll() override {
        std::lock_guard<std::mutex> lk(mu_);
        locked_ = nav_[0].locked() || nav_[1].locked();
        fskFound_ = info_.found; fskHz_ = info_.centreHz + usedCentre_; fskSnr_ = info_.snrDb;
    }
    void view(float h) override {
        std::lock_guard<std::mutex> lk(mu_);
        ImGui::PushStyleColor(ImGuiCol_Text, locked_ ? col::accent : col::dim);
        if (fskFound_) ImGui::Text("%s  ·  Töne um %.0f Hz, %.0f dB", locked_ ? "eingerastet" : "Signal gefunden", fskHz_, fskSnr_);
        else ImGui::TextUnformatted("sucht ein NAVTEX-Signal (FSK 170 Hz)");
        ImGui::PopStyleColor();
        ImGui::PushStyleColor(ImGuiCol_ChildBg, col::v(col::rgb(19, 22, 27)));
        ImGui::BeginChild("##msgs", ImVec2(-1, h), ImGuiChildFlags_Borders);
        const bool atEnd = ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 4;
        for (const Msg& m : msgs_) {
            ImGui::PushFont(fonts().bold, 0.f);
            ImGui::TextColored(col::v(m.m.subject == 'B' || m.m.subject == 'D' || m.m.subject == 'L' || m.m.subject == 'A' ? col::warn : col::accent), "%s  %s  %s", m.when.c_str(), m.m.header.c_str(), m.m.subjectName.c_str());
            ImGui::PopFont();
            ImGui::SameLine();
            ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
            ImGui::Text("Sender %c%s%s, %.0f %% Fehler", m.m.station, m.m.complete ? "" : ", unvollständig", m.repeats > 1 ? (", " + std::to_string(m.repeats) + "× gehört").c_str() : "", m.m.cer * 100);
            ImGui::PopStyleColor();
            ImGui::PushFont(fonts().mono, 0.f); ImGui::TextWrapped("%s", m.m.text.c_str()); ImGui::PopFont();
            ImGui::Separator();
        }
        if (!live_.empty()) { ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::PushFont(fonts().mono, 0.f); ImGui::TextWrapped("%s", live_.c_str()); ImGui::PopFont(); ImGui::PopStyleColor(); }
        if (msgs_.empty() && live_.empty()) { ImGui::PushStyleColor(ImGuiCol_Text, col::faint); ImGui::TextWrapped("Noch keine Meldung. 518 kHz (international, englisch) oder 490 kHz (national, deutsch) in USB, 1,7 kHz tiefer eingestellt: 516,3 bzw. 488,3 kHz."); ImGui::PopStyleColor(); }
        if (atEnd) ImGui::SetScrollHereY(1.f);
        ImGui::EndChild();
        ImGui::PopStyleColor();
    }
    void settings(bool& ch) override {
        ui::heading("Einstellungen");
        float c = (float)centre_.load();
        if (ui::sliderF("Tonmitte", "##c", &c, 800.f, 2600.f, "%.0f Hz")) { centre_.store(c); ch = true; }
        ImGui::SameLine(); ui::help("Wo im Ton die beiden NAVTEX-Töne ungefähr liegen; gesucht wird ±600 Hz darum.");
    }
    std::string saveText() override {
        std::lock_guard<std::mutex> lk(mu_);
        std::string s;
        for (const Msg& m : msgs_) s += m.when + "  " + m.m.header + "  " + m.m.subjectName + "\n" + m.m.text + "\n\n";
        return s;
    }
    void clearAll() override { std::lock_guard<std::mutex> lk(mu_); msgs_.clear(); live_.clear(); }
    std::string status() const override {
        std::lock_guard<std::mutex> lk(mu_);
        char t[64]; std::snprintf(t, sizeof t, "%s  ·  %zu Meldungen", locked_ ? "eingerastet" : "sucht", msgs_.size());
        return t;
    }
    std::vector<Field> fields() override {
        auto v = baseFields();
        v.push_back(fieldAtomicDouble("tonmitte_hz", centre_));
        return v;
    }
    static Field fieldAtomicDouble(const char* k, std::atomic<double>& a) {
        return {k, [&a] { char t[32]; std::snprintf(t, sizeof t, "%.0f", a.load()); return std::string(t); }, [&a](const std::string& s) { try { a.store(std::stod(s)); } catch (...) {} }};
    }
    // tests
    std::vector<dect2::NavtexMessage> testMessages() { std::lock_guard<std::mutex> lk(mu_); std::vector<dect2::NavtexMessage> v; for (auto& m : msgs_) v.push_back(m.m); return v; }
    void setCentre(double hz) { centre_.store(hz); }

private:
    struct Msg { dect2::NavtexMessage m; std::string when; int repeats = 1; };
    AudioToBaseband bb_;
    dect2::marine::Front front_;
    dect2::marine::Spectrum spec_;
    dect2::marine::FskSlicer fsk_;
    dect2::marine::Spectrum::Fsk info_;
    dect2::marine::NavtexDecoder nav_[2] = {dect2::marine::NavtexDecoder(false), dect2::marine::NavtexDecoder(true)};
    std::vector<cf32> an_, base_;
    std::atomic<double> centre_{1700.0};
    double usedCentre_ = -1, t_ = 0, fskHz_ = 0;
    float fskSnr_ = 0;
    bool locked_ = false, fskFound_ = false;
    mutable std::mutex mu_;
    std::vector<Msg> msgs_;
    std::string live_;
};

// ================================================================ RTTY

const char* const kBaudNames[] = {"45,45 Bd", "50 Bd", "75 Bd", "100 Bd"};
const char* const kShiftNames[] = {"170 Hz", "200 Hz", "425 Hz", "450 Hz", "850 Hz", "85 Hz"};
const char* const kRttyState[] = {"sucht ein Signal", "Töne gefunden", "empfängt"};

class RttyModule : public DecoderBase {
public:
    RttyModule() { dirty_.store(true); }
    const char* typeId() const override { return "rtty"; }
    const char* fileTag() const override { return "RTTY"; }
    void feed(const float* x, int n) override {
        if (dirty_.exchange(false)) {
            std::lock_guard<std::mutex> lk(cfgMu_);
            // the hand settings switch the decoder's automatic off – so they go in first, automatic last (fix 10a: before, "Automatisch"
            // never ran and only 45,45 Bd / 170 Hz was read)
            if (!auto_) { dec_.setBaudIndex(baud_); dec_.setShiftIndex(shift_); dec_.setReverse(reverse_); }
            dec_.setUnshiftOnSpace(uos_);
            dec_.setAuto(auto_);
        }
        if (lockReq_.exchange(false)) dec_.autoLock();
        if (clearReq_.exchange(false)) dec_.clearText();
        d8_.run(x, n, [&](const float* y, int m) { dec_.feedAudio(y, (size_t)m); });
    }
    void poll() override { dect2::HfdigRttyTelemetry t; dec_.telemetry(t); std::lock_guard<std::mutex> lk(mu_); tel_ = std::move(t); }
    void view(float h) override {
        std::lock_guard<std::mutex> lk(mu_);
        ImGui::PushStyleColor(ImGuiCol_Text, tel_.state == 2 ? col::accent : col::dim);
        if (tel_.markHz > 0) ImGui::Text("%s  ·  %.2f Bd, Shift %.0f Hz%s  ·  Töne %.0f / %.0f Hz  ·  Güte %.0f %%", kRttyState[std::clamp(tel_.state, 0, 2)], tel_.baud, tel_.shiftHz,
                                         tel_.reverse ? ", umgekehrt" : "", tel_.markHz, tel_.spaceHz, tel_.quality * 100);
        else ImGui::TextUnformatted(kRttyState[std::clamp(tel_.state, 0, 2)]);
        ImGui::PopStyleColor();
        textBox("##txt", tel_.text, h);
    }
    void settings(bool& ch) override {
        ui::heading("Einstellungen");
        std::lock_guard<std::mutex> lk(cfgMu_);
        bool c = false;
        ui::label("Automatisch");
        c |= ui::toggle("##auto", &auto_);
        ImGui::SameLine();
        if (ImGui::SmallButton("jetzt einrasten")) lockReq_.store(true);
        ImGui::SameLine(); ui::help("Sucht Geschwindigkeit, Shift und Polarität aus den letzten Sekunden (braucht etwa 6 s Signal).");
        // by hand: a choice here switches the automatic off (it would overwrite the choice)
        bool hand = ui::comboI("Geschwindigkeit", "##baud", &baud_, kBaudNames, 4);
        hand |= ui::comboI("Shift", "##shift", &shift_, kShiftNames, 6);
        ui::label("umgekehrt"); hand |= ui::toggle("##rev", &reverse_);
        if (hand) { auto_ = false; c = true; }
        ui::label("Leerzeichen → Buchstaben"); c |= ui::toggle("##uos", &uos_);
        ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
        ImGui::TextWrapped("Wetter: DWD Pinneberg 147,3 kHz (50 Bd, 85 Hz), 4583 / 7646 / 10100,8 kHz (50 Bd, 450 Hz). Amateurfunk: 45,45 Bd, 170 Hz, z. B. um 14,080 MHz.");
        ImGui::PopStyleColor();
        if (c) { dirty_.store(true); ch = true; }
    }
    std::string saveText() override { std::lock_guard<std::mutex> lk(mu_); return tel_.text; }
    void clearAll() override { clearReq_.store(true); }
    std::string status() const override { std::lock_guard<std::mutex> lk(mu_); char t[64]; std::snprintf(t, sizeof t, "%s  ·  %llu Zeichen", kRttyState[std::clamp(tel_.state, 0, 2)], (unsigned long long)tel_.chars); return t; }
    std::vector<Field> fields() override {
        auto v = baseFields();
        for (auto& f : {fieldBool("automatisch", auto_), fieldInt("baud", baud_, 0, 3), fieldInt("shift", shift_, 0, 5), fieldBool("umgekehrt", reverse_), fieldBool("leer_buchstaben", uos_)}) v.push_back(f);
        return v;
    }
    void applySettings() override { dirty_.store(true); }
    std::string testText() { std::lock_guard<std::mutex> lk(mu_); return tel_.text; }
    void testSet(int baud, int shift, bool aut) { std::lock_guard<std::mutex> lk(cfgMu_); baud_ = baud; shift_ = shift; auto_ = aut; dirty_.store(true); }
private:
    To8k d8_;
    dect2::HfdigRtty dec_;
    std::atomic<bool> dirty_{false}, lockReq_{false}, clearReq_{false};
    std::mutex cfgMu_;
    bool auto_ = true, reverse_ = false, uos_ = true;
    int baud_ = 0, shift_ = 0;
    mutable std::mutex mu_;
    dect2::HfdigRttyTelemetry tel_;
};

// ================================================================ Olivia, Contestia, MFSK, THOR, DominoEX, Hell

const char* const kFamNames[] = {"Olivia", "Contestia", "MFSK", "THOR", "DominoEX", "Hellschreiber"};
const char* const kTonesNames[] = {"2", "4", "8", "16", "32", "64", "128", "256"};
const char* const kBwNames[] = {"125 Hz", "250 Hz", "500 Hz", "1000 Hz", "2000 Hz"};

class KbdModule : public DecoderBase {
public:
    KbdModule() { apply(); }
    const char* typeId() const override { return "olivia"; }
    const char* fileTag() const override { return kFamNames[std::clamp(fam_, 0, 5)]; }
    void apply() {
        dect2::KbdConfig c;
        c.family = fam_; c.tones = dect2::kKbdTonesList[std::clamp(tonesIdx_, 0, 7)]; c.bandwidth = dect2::kKbdBwList[std::clamp(bwIdx_, 0, 4)];
        c.variant = variant_; c.centreHz = centre_; c.autoCentre = autoCentre_; c.autoParams = autoParams_;
        dec_.setConfig(c);
    }
    void feed(const float* x, int n) override {
        if (clearReq_.exchange(false)) dec_.clearText();
        d8_.run(x, n, [&](const float* y, int m) { dec_.feedAudio(y, (size_t)m); });
    }
    void poll() override { dect2::HfdigKbdTelemetry t; dec_.telemetry(t); std::lock_guard<std::mutex> lk(mu_); tel_ = std::move(t); }
    void view(float h) override {
        std::lock_guard<std::mutex> lk(mu_);
        ImGui::PushStyleColor(ImGuiCol_Text, tel_.state == 1 ? col::accent : col::dim);
        ImGui::Text("%s  ·  Mitte %.0f Hz%s  ·  Rauschabstand %.0f dB%s", tel_.state == 1 ? "empfängt" : "sucht", tel_.centreHz,
                    tel_.offsetHz != 0 ? (" (" + std::to_string((int)tel_.offsetHz) + " Hz daneben)").c_str() : "", tel_.snr,
                    tel_.autoLocked ? (fam_ <= 1 ? ("  ·  gefunden: " + std::to_string(tel_.autoTones) + "/" + std::to_string(tel_.autoBandwidth)).c_str() : "  ·  automatisch gefunden") : "");
        ImGui::PopStyleColor();
        if (fam_ == dect2::KbdHell && tel_.hellCols > 0) {   // the Hell strip: the newest columns
            const float dpi = ImGui::GetStyle().FontScaleDpi, px = 2.f * dpi;
            const float w = ImGui::GetContentRegionAvail().x;
            const int cols = std::min(tel_.hellCols, (int)(w / px));
            const ImVec2 a = ImGui::GetCursorScreenPos();
            ImDrawList* dl = ImGui::GetWindowDrawList();
            dl->AddRectFilled(a, ImVec2(a.x + w, a.y + dect2::kKbdHellRows * px * 2), col::rgb(240, 240, 235));
            for (int c = 0; c < cols; c++) {
                const int src = tel_.hellCols - cols + c;
                for (int r = 0; r < dect2::kKbdHellRows; r++) {
                    const uint8_t v = tel_.hell[(size_t)src * dect2::kKbdHellRows + r];
                    if (v < 128) continue;
                    const ImU32 cl = IM_COL32(20, 22, 27, v);
                    for (int k = 0; k < 2; k++)   // twice, one above the other: Hell is read on a double print
                        dl->AddRectFilled(ImVec2(a.x + c * px, a.y + (k * dect2::kKbdHellRows + dect2::kKbdHellRows - 1 - r) * px), ImVec2(a.x + (c + 1) * px, a.y + (k * dect2::kKbdHellRows + dect2::kKbdHellRows - r) * px), cl);
                }
            }
            ImGui::Dummy(ImVec2(w, dect2::kKbdHellRows * px * 2 + 4));
            return;
        }
        textBox("##txt", tel_.text, h);
    }
    void settings(bool& ch) override {
        ui::heading("Einstellungen");
        bool c = false;
        if (ui::comboI("Betriebsart", "##fam", &fam_, kFamNames, 6)) { variant_ = -1; c = true; }
        if (fam_ <= 1) {
            c |= ui::comboI("Töne", "##tones", &tonesIdx_, kTonesNames, 8);
            c |= ui::comboI("Bandbreite", "##bw", &bwIdx_, kBwNames, 5);
        } else {
            const int nv = dect2::kbdVariantCount(fam_);
            std::vector<const char*> names;
            for (int i = 0; i < nv; i++) names.push_back(dect2::kbdVariantName(fam_, i));
            int v = variant_ < 0 ? dect2::kbdDefaultVariant(fam_) : variant_;
            if (nv > 0 && ui::comboI("Variante", "##var", &v, names.data(), nv)) { variant_ = v; c = true; }
        }
        float ce = (float)centre_;
        if (ui::sliderF("Tonmitte", "##ce", &ce, 500.f, 2500.f, "%.0f Hz")) { centre_ = ce; c = true; }
        ui::label("Signal suchen"); c |= ui::toggle("##ac", &autoCentre_);
        ui::label("Einstellung erkennen"); c |= ui::toggle("##ap", &autoParams_);
        ImGui::SameLine(); ui::help("Findet Töne und Bandbreite (Olivia, Contestia) bzw. die Variante aus dem Signal.");
        ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
        ImGui::TextWrapped("Olivia meist 8/250 oder 16/500, oft um 7,072 / 10,141 / 14,072 MHz; Contestia ähnlich. MFSK16 und THOR für Text, MFSK auch mit Bildern.");
        ImGui::PopStyleColor();
        if (c) { apply(); ch = true; }
    }
    std::string saveText() override { std::lock_guard<std::mutex> lk(mu_); return tel_.text; }
    void clearAll() override { clearReq_.store(true); }
    std::string status() const override { std::lock_guard<std::mutex> lk(mu_); char t[64]; std::snprintf(t, sizeof t, "%s  ·  %s", kFamNames[std::clamp(fam_, 0, 5)], tel_.state == 1 ? "empfängt" : "sucht"); return t; }
    std::vector<Field> fields() override {
        auto v = baseFields();
        for (auto& f : {fieldInt("art", fam_, 0, 5), fieldInt("toene", tonesIdx_, 0, 7), fieldInt("bandbreite", bwIdx_, 0, 4), fieldInt("variante", variant_, -1, 20),
                        fieldBool("suchen", autoCentre_), fieldBool("erkennen", autoParams_)}) v.push_back(f);
        v.push_back({"mitte_hz", [this] { return std::to_string((int)centre_); }, [this](const std::string& s) { try { centre_ = std::stod(s); } catch (...) {} }});
        return v;
    }
    void applySettings() override { apply(); }
    std::string testText() { std::lock_guard<std::mutex> lk(mu_); return tel_.text; }
    void testSet(int fam, int tonesIdx, int bwIdx, double centre) { fam_ = fam; tonesIdx_ = tonesIdx; bwIdx_ = bwIdx; centre_ = centre; apply(); }
private:
    To8k d8_;
    dect2::HfdigKbd dec_;
    std::atomic<bool> clearReq_{false};
    int fam_ = 0, tonesIdx_ = 2, bwIdx_ = 1, variant_ = -1;
    double centre_ = 1500;
    bool autoCentre_ = true, autoParams_ = false;
    mutable std::mutex mu_;
    dect2::HfdigKbdTelemetry tel_;
};

// ================================================================ PSK and CW skimmers: every signal in the audio band

const char* const kPskNames[] = {"BPSK31", "BPSK63", "QPSK31", "QPSK63", "BPSK125", "BPSK250", "QPSK125", "8PSK125", "8PSK250"};

template <class Rx, class Tel, class Sig>
class SkimBase : public DecoderBase {
public:
    SkimBase() { rx_.configure(48000.0); rx_.setSignalOffset(0); rx_.setSilent(true); }
    void feed(const float* x, int n) override {
        const double f = focusReq_.exchange(-1);
        if (f >= 0) rx_.setFocusHz(f);
        if (clearReq_.exchange(false)) rx_.clearSignals();
        an_.resize((size_t)n);
        for (int i = 0; i < n; i++) an_[(size_t)i] = bb_.push(x[i]);
        rx_.feed(an_.data(), an_.size());
    }
    void poll() override { Tel t; if (rx_.telemetry(t, seq_)) { seq_ = t.seq; std::lock_guard<std::mutex> lk(mu_); tel_ = std::move(t); } }
    void clearAll() override { clearReq_.store(true); std::lock_guard<std::mutex> lk(mu_); tel_.signals.clear(); }
    virtual std::string sigLine(const Sig& s) const = 0;
    void view(float h) override {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        std::lock_guard<std::mutex> lk(mu_);
        // the signals: one row each (click: the big text below follows it), then the focused one's text
        const float listH = std::min(h * 0.45f, (float)(std::max<size_t>(1, tel_.signals.size()) + 1) * ImGui::GetTextLineHeightWithSpacing() + 8 * dpi);
        ImGui::PushStyleColor(ImGuiCol_ChildBg, col::v(col::rgb(19, 22, 27)));
        ImGui::BeginChild("##sigs", ImVec2(-1, listH), ImGuiChildFlags_Borders);
        if (tel_.signals.empty()) { ImGui::PushStyleColor(ImGuiCol_Text, col::faint); ImGui::TextUnformatted("noch keine Signale im Ton"); ImGui::PopStyleColor(); }
        ImGui::PushFont(fonts().mono, 0.f);
        for (const auto& s : tel_.signals) {
            const bool foc = s.id == tel_.focusId;
            std::string tail = s.text.size() > 70 ? s.text.substr(s.text.size() - 70) : s.text;
            for (char& c : tail) if (c == '\n' || c == '\r') c = ' ';
            const std::string row = sigLine(s) + "  " + tail;
            ImGui::PushID(s.id);
            if (ImGui::Selectable(row.c_str(), foc)) focusReq_.store(s.offsetHz);
            ImGui::PopID();
        }
        ImGui::PopFont();
        ImGui::EndChild();
        ImGui::PopStyleColor();
        // the focused signal; none picked yet: the one with the most text
        const typename std::remove_reference<decltype(tel_.signals)>::type::value_type* f = nullptr;
        for (const auto& s : tel_.signals) if (s.id == tel_.focusId) f = &s;
        if (!f) for (const auto& s : tel_.signals) if (!f || s.text.size() > f->text.size()) f = &s;
        if (f) { char hdr[64]; std::snprintf(hdr, sizeof hdr, "%.0f Hz", f->offsetHz); ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextUnformatted(hdr); ImGui::PopStyleColor(); }
        const std::string text = f ? f->text : std::string();
        textBox("##focus", text, std::max(40.f, h - listH - ImGui::GetTextLineHeightWithSpacing() - 6 * dpi));
    }
    std::string saveText() override {
        std::lock_guard<std::mutex> lk(mu_);
        std::string s;
        for (const auto& g : tel_.signals) { char hdr[48]; std::snprintf(hdr, sizeof hdr, "--- %.0f Hz ---\n", g.offsetHz); s += hdr + g.text + "\n\n"; }
        return s;
    }
    std::string status() const override {
        std::lock_guard<std::mutex> lk(mu_);
        int dec = 0;
        for (const auto& s : tel_.signals) if (sigDecoding(s)) dec++;
        char t[64]; std::snprintf(t, sizeof t, "%zu Signale, %d mit Text", tel_.signals.size(), dec);
        return t;
    }
    virtual bool sigDecoding(const Sig& s) const = 0;
    std::vector<std::pair<double, std::string>> testSignals() { std::lock_guard<std::mutex> lk(mu_); std::vector<std::pair<double, std::string>> v; for (auto& s : tel_.signals) v.push_back({s.offsetHz, s.text}); return v; }
protected:
    AudioToBaseband bb_;
    Rx rx_;
    std::vector<cf32> an_;
    std::atomic<double> focusReq_{-1};
    std::atomic<bool> clearReq_{false};
    uint64_t seq_ = 0;
    mutable std::mutex mu_;
    Tel tel_;
};

class PskModule : public SkimBase<dect2::PskReceiver, dect2::PskTelemetry, dect2::PskSignal> {
public:
    PskModule() { rx_.setMode(mode_); rx_.setThresholdDb(thr_); }
    const char* typeId() const override { return "psk"; }
    const char* fileTag() const override { return "PSK"; }
    std::string sigLine(const dect2::PskSignal& s) const override { char t[64]; std::snprintf(t, sizeof t, "%5.0f Hz %3.0f dB %s", s.offsetHz, s.snrDb, s.dcd ? "●" : " "); return t; }
    bool sigDecoding(const dect2::PskSignal& s) const override { return s.dcd; }
    void settings(bool& ch) override {
        ui::heading("Einstellungen");
        if (ui::comboI("Betriebsart", "##m", &mode_, kPskNames, 9)) { rx_.setMode(mode_); ch = true; }
        ui::label("automatisch"); if (ui::toggle("##a", &auto_)) { rx_.setAuto(auto_); ch = true; }
        ImGui::SameLine(); ui::help("Erkennt die Betriebsart (BPSK31 bis QPSK125) aus dem Signal.");
        float t = thr_;
        if (ui::sliderF("Signal ab", "##t", &t, 3.f, 20.f, "%.0f dB über Rauschen")) { thr_ = t; rx_.setThresholdDb(thr_); ch = true; }
        ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
        ImGui::TextWrapped("Alle PSK-Signale im Ton werden gleichzeitig gelesen. Ein Klick auf eine Zeile zeigt ihren Text unten groß. PSK31 meist um 3,580 / 7,040 / 14,070 MHz (USB).");
        ImGui::PopStyleColor();
    }
    std::vector<Field> fields() override {
        auto v = baseFields();
        v.push_back(fieldInt("art", mode_, 0, 8)); v.push_back(fieldBool("automatisch", auto_)); v.push_back(fieldFloat("schwelle_db", thr_, 3.f, 20.f));
        return v;
    }
    void applySettings() override { rx_.setMode(mode_); rx_.setAuto(auto_); rx_.setThresholdDb(thr_); }
private:
    int mode_ = 0;
    bool auto_ = false;
    float thr_ = 8.f;
};

class CwModule : public SkimBase<dect2::CwReceiver, dect2::CwTelemetry, dect2::CwSignal> {
public:
    CwModule() { rx_.setThresholdDb(thr_); rx_.setFloorBandHz(300, 2700); }   // the passband of a receiver's CW / SSB sound
    const char* typeId() const override { return "cw_decoder"; }
    const char* fileTag() const override { return "CW"; }
    std::string sigLine(const dect2::CwSignal& s) const override { char t[64]; std::snprintf(t, sizeof t, "%5.0f Hz %3.0f dB %4.1f WpM %s", s.offsetHz, s.snrDb, s.wpm, s.key ? "●" : " "); return t; }
    bool sigDecoding(const dect2::CwSignal& s) const override { return s.locked; }
    void settings(bool& ch) override {
        ui::heading("Einstellungen");
        float t = thr_;
        if (ui::sliderF("Signal ab", "##t", &t, 4.f, 25.f, "%.0f dB über Rauschen")) { thr_ = t; rx_.setThresholdDb(thr_); ch = true; }
        ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
        ImGui::TextWrapped("Alle CW-Signale im Ton werden gleichzeitig gelesen; das Tempo lernt der Decoder je Sender. Am besten mit schmalem Filter (500 Hz) oder mit SSB-Bandbreite für mehrere Signale.");
        ImGui::PopStyleColor();
    }
    std::vector<Field> fields() override { auto v = baseFields(); v.push_back(fieldFloat("schwelle_db", thr_, 4.f, 25.f)); return v; }
    void applySettings() override { rx_.setThresholdDb(thr_); }
private:
    float thr_ = 10.f;
};

}  // namespace

Module* makeFax() { return new FaxModule(); }
void faxTestGallery(Module* m, const std::string& dir, int sel) { static_cast<FaxModule*>(m)->testGallery(dir, sel); }
std::vector<std::string> faxTestFilm(const std::string& dir, int sel, bool sameSlot) {
    const auto v = scanFaxFolder(dir);
    std::vector<std::string> r;
    for (int i : faxFilm(v, sel < 0 ? (int)v.size() + sel : sel, sameSlot)) r.push_back(v[(size_t)i].label);
    return r;
}
Module* makeNavtex() { return new NavtexModule(); }
Module* makeRtty() { return new RttyModule(); }
Module* makeKbd() { return new KbdModule(); }
Module* makePsk() { return new PskModule(); }
Module* makeCwDecoder() { return new CwModule(); }

// tests
std::string decoderText(Module* m) {
    if (auto* r = dynamic_cast<RttyModule*>(m)) return r->testText();
    if (auto* k = dynamic_cast<KbdModule*>(m)) return k->testText();
    if (auto* n = dynamic_cast<NavtexModule*>(m)) { std::string s; for (auto& x : n->testMessages()) s += x.header + "|" + x.text + "\n"; return s; }
    if (auto* p = dynamic_cast<PskModule*>(m)) { std::string s; for (auto& [f, t] : p->testSignals()) s += std::to_string((int)f) + "|" + t + "\n"; return s; }
    if (auto* c = dynamic_cast<CwModule*>(m)) { std::string s; for (auto& [f, t] : c->testSignals()) s += std::to_string((int)f) + "|" + t + "\n"; return s; }
    return {};
}
void rttyTestSet(Module* m, int baud, int shift, bool aut) { static_cast<RttyModule*>(m)->testSet(baud, shift, aut); }
void kbdTestSet(Module* m, int fam, int tonesIdx, int bwIdx, double centre) { static_cast<KbdModule*>(m)->testSet(fam, tonesIdx, bwIdx, centre); }
void navtexTestCentre(Module* m, double hz) { static_cast<NavtexModule*>(m)->setCentre(hz); }
bool faxTestImage(Module* m, int* state, int* lines, int* width) {
    auto* f = static_cast<FaxModule*>(m);
    const auto st = f->testStatus();
    const auto im = f->testImage();
    if (state) *state = st.state;
    if (lines) *lines = st.lines;
    if (width) *width = im.width;
    return im.height > 0;
}

}  // namespace sw
