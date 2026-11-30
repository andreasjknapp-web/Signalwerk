// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk modules: level meter, recorder (WAV) and file player (WAV, FLAC, MP3). File access runs on threads of their own, so the
// processing thread never waits for a disk.
#include "modules.h"
#include "miniaudio.h"
#include "ui/widgets.h"
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <thread>
#ifdef _WIN32
#include <windows.h>
#endif

namespace sw {

FileDialogFn gFileDialog = nullptr;
SaveDialogFn gSaveDialog = nullptr;
OpenFolderFn gOpenFolder = nullptr;
std::function<Module*(int)> gIqSourceOf;
IqTunable* iqTunableFor(int moduleId) { Module* m = gIqSourceOf ? gIqSourceOf(moduleId) : nullptr; return m ? dynamic_cast<IqTunable*>(m) : nullptr; }

namespace {
namespace fs = std::filesystem;

fs::path utf8Path(const std::string& s) { return fs::path(std::u8string(s.begin(), s.end())); }
std::string pathUtf8(const fs::path& p) { const auto u = p.u8string(); return std::string(u.begin(), u.end()); }

std::string defaultRecordDir() {
    fs::path d;
#ifdef _WIN32
    if (const char* up = std::getenv("USERPROFILE")) d = fs::path(up) / "Music" / "Signalwerk";
#else
    if (const char* h = std::getenv("HOME")) d = fs::path(h) / "Signalwerk";
#endif
    if (d.empty()) d = fs::current_path() / "Aufnahmen";
    return pathUtf8(d);
}

// single producer, single consumer ring of floats (no waiting on either side)
class FloatRing {
public:
    explicit FloatRing(size_t cap) { size_t c = 1; while (c < cap) c <<= 1; buf_.assign(c, 0.f); mask_ = c - 1; }
    size_t size() const { return (size_t)(w_.load(std::memory_order_acquire) - r_.load(std::memory_order_acquire)); }
    size_t space() const { return buf_.size() - size(); }
    bool push(const float* x, size_t n) {
        if (space() < n) return false;
        uint64_t w = w_.load(std::memory_order_relaxed);
        for (size_t i = 0; i < n; i++) buf_[(size_t)((w + i) & mask_)] = x[i];
        w_.store(w + n, std::memory_order_release);
        return true;
    }
    size_t pop(float* x, size_t n) {
        n = std::min(n, size());
        uint64_t r = r_.load(std::memory_order_relaxed);
        for (size_t i = 0; i < n; i++) x[i] = buf_[(size_t)((r + i) & mask_)];
        r_.store(r + n, std::memory_order_release);
        return n;
    }
    void clear() { r_.store(w_.load()); }
private:
    std::vector<float> buf_;
    size_t mask_ = 0;
    std::atomic<uint64_t> w_{0}, r_{0};
};

float db(double v) { return v > 1e-9 ? (float)(20.0 * std::log10(v)) : -120.f; }

// ---------------------------------------------------------------- Pegelmesser

class LevelMeter : public Module {
public:
    const char* typeId() const override { return "level_meter"; }
    std::vector<PortDesc> inputs() const override { return {{"Audio", PortType::Audio}}; }
    std::vector<PortDesc> outputs() const override { return {{"Audio", PortType::Audio}}; }
    void process(const Signal* const* in, Signal* out) override {
        if (!in[0]) { std::fill(out[0].audio.begin(), out[0].audio.end(), 0.f); out[0].silent = true; }
        else { out[0].audio = in[0]->audio; out[0].silent = in[0]->silent; }
        if (reset_.exchange(false)) { for (int c = 0; c < 2; c++) { maxPk_[c] = 0; clips_[c] = 0; } }
        const double a = 1.0 - std::exp(-1.0 / (0.3 * kRate)), dcA = 1.0 - std::exp(-1.0 / (2.0 * kRate));
        for (int c = 0; c < 2; c++) {
            float pk = 0.f;
            for (int i = 0; i < kBlock; i++) {
                const float x = out[0].audio[(size_t)(2 * i + c)];
                pk = std::max(pk, std::fabs(x));
                ms_[c] += ((double)x * x - ms_[c]) * a;
                dc_[c] += ((double)x - dc_[c]) * dcA;
                if (std::fabs(x) >= 0.999f) clips_[c]++;
            }
            holdT_[c] += (double)kBlock / kRate;
            if (pk >= hold_[c] || holdT_[c] > 2.0) { hold_[c] = pk; holdT_[c] = 0; }
            maxPk_[c] = std::max(maxPk_[c], pk);
            st_[c].peak.store(db(pk)); st_[c].hold.store(db(hold_[c])); st_[c].rms.store(db(std::sqrt(ms_[c])));
            st_[c].max.store(db(maxPk_[c])); st_[c].dc.store((float)dc_[c]); st_[c].clips.store(clips_[c]);
        }
    }
    float boxViewHeight() const override { return 26.f; }
    void drawBox(void* d, float x0, float y0, float x1, float y1) override {
        auto* dl = static_cast<ImDrawList*>(d);
        const float h = (y1 - y0 - 4.f) / 2.f;
        for (int c = 0; c < 2; c++) bar(dl, ImVec2(x0, y0 + c * (h + 4.f)), ImVec2(x1, y0 + c * (h + 4.f) + h), c);
    }
    bool drawSettings() override {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        for (int c = 0; c < 2; c++) {
            ui::heading(c == 0 ? "Links" : "Rechts");
            const ImVec2 a = ImGui::GetCursorScreenPos();
            const float w = ImGui::GetContentRegionAvail().x;
            ImGui::Dummy(ImVec2(w, 16 * dpi));
            bar(ImGui::GetWindowDrawList(), a, ImVec2(a.x + w, a.y + 16 * dpi), c);
            char t[160];
            const float rms = st_[c].rms.load(), hold = st_[c].hold.load();
            std::snprintf(t, sizeof t, "Spitze %5.1f dBFS  ·  RMS %5.1f dBFS  ·  Crest %4.1f dB\nHöchste Spitze %5.1f dBFS  ·  Übersteuert %u  ·  Gleichanteil %+.4f",
                          hold, rms, std::max(0.f, hold - rms), st_[c].max.load(), st_[c].clips.load(), st_[c].dc.load());
            ImGui::PushFont(fonts().mono, 0.f); ImGui::TextUnformatted(t); ImGui::PopFont();
            ImGui::Spacing();
        }
        if (ImGui::Button("Höchstwerte zurücksetzen")) reset_.store(true);
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
        ImGui::TextWrapped("dBFS: 0 = Vollaussteuerung. Die Spitze hält 2 s, RMS mittelt über 0,3 s. Übersteuert zählt Abtastwerte am Anschlag.");
        ImGui::PopStyleColor();
        return false;
    }
    std::string status() const override {
        char t[64]; std::snprintf(t, sizeof t, "L %.0f / R %.0f dBFS%s", st_[0].hold.load(), st_[1].hold.load(), st_[0].clips.load() + st_[1].clips.load() ? " · übersteuert!" : "");
        return t;
    }
    bool hasProblem() const override { return st_[0].hold.load() > -0.5f || st_[1].hold.load() > -0.5f; }

private:
    void bar(ImDrawList* dl, ImVec2 a, ImVec2 b, int c) const {
        dl->AddRectFilled(a, b, col::rgb(37, 42, 52), 3.f);
        auto px = [&](float v) { return a.x + (b.x - a.x) * (std::clamp(v, -60.f, 0.f) + 60.f) / 60.f; };
        const float r = px(st_[c].rms.load()), p = px(st_[c].peak.load()), h = px(st_[c].hold.load());
        dl->AddRectFilled(a, ImVec2(p, b.y), col::rgb(76, 201, 120, 90), 3.f);
        dl->AddRectFilled(a, ImVec2(r, b.y), col::good, 3.f);
        const float y6 = px(-6.f), y18 = px(-18.f);
        if (p > y18) dl->AddRectFilled(ImVec2(y18, a.y), ImVec2(std::min(p, y6), b.y), col::rgb(240, 180, 60, 140));
        if (p > y6) dl->AddRectFilled(ImVec2(y6, a.y), ImVec2(p, b.y), col::rgb(235, 87, 87, 170));
        dl->AddRectFilled(ImVec2(h - 1.5f, a.y), ImVec2(h + 1.5f, b.y), st_[c].hold.load() > -0.5f ? col::bad : col::text);
    }
    struct Stat { std::atomic<float> peak{-120}, hold{-120}, rms{-120}, max{-120}, dc{0}; std::atomic<uint32_t> clips{0}; };
    Stat st_[2];
    double ms_[2] = {0, 0}, dc_[2] = {0, 0}, holdT_[2] = {0, 0};
    float hold_[2] = {0, 0}, maxPk_[2] = {0, 0};
    uint32_t clips_[2] = {0, 0};
    std::atomic<bool> reset_{false};
};

// ---------------------------------------------------------------- Aufnahme

class Recorder : public Module {
public:
    Recorder() : ring_((size_t)kRate * 2 * 4) { folder_ = defaultRecordDir(); }
    ~Recorder() override { stopRecording(); }
    const char* typeId() const override { return "recorder"; }
    std::vector<PortDesc> inputs() const override { return {{"Audio", PortType::Audio}}; }
    std::vector<PortDesc> outputs() const override { return {{"Audio", PortType::Audio}}; }
    void process(const Signal* const* in, Signal* out) override {
        if (!in[0]) { std::fill(out[0].audio.begin(), out[0].audio.end(), 0.f); out[0].silent = true; }
        else { out[0].audio = in[0]->audio; out[0].silent = in[0]->silent; }
        if (recording_.load(std::memory_order_acquire)) {
            if (!ring_.push(out[0].audio.data(), (size_t)kBlock * 2)) lost_.fetch_add(kBlock, std::memory_order_relaxed);
        }
    }
    void stop() override { stopRecording(); running_.store(false); }   // the rack stops: close the file properly

    bool startRecording(std::string* err) {
        stopRecording();
        std::error_code ec;
        fs::create_directories(utf8Path(folder_), ec);
        char name[64];
        const std::time_t t = std::time(nullptr);
        std::tm tm{};
#ifdef _WIN32
        localtime_s(&tm, &t);
#else
        localtime_r(&t, &tm);
#endif
        std::strftime(name, sizeof name, "Signalwerk %Y-%m-%d %H-%M-%S.wav", &tm);
        const fs::path p = utf8Path(folder_) / name;
        file_.open(p, std::ios::binary | std::ios::trunc);
        if (!file_) { if (err) *err = "Datei lässt sich nicht anlegen: " + pathUtf8(p); return false; }
        current_ = pathUtf8(p);
        bits_ = format_ == 0 ? 16 : 32;
        channels_ = mono_ ? 1 : 2;
        frames_.store(0); lost_.store(0);
        writeHeader(0);
        ring_.clear();
        quit_.store(false);
        recording_.store(true, std::memory_order_release);
        thread_ = std::thread([this] { writer(); });
        return true;
    }
    void stopRecording() {
        if (!recording_.load()) return;
        recording_.store(false, std::memory_order_release);
        quit_.store(true);
        if (thread_.joinable()) thread_.join();
        file_.seekp(0);
        writeHeader(frames_.load());
        file_.close();
        lastFile_ = current_;
    }

    bool drawSettings() override {
        bool ch = false;
        const bool rec = recording_.load();
        ImGui::BeginDisabled(rec);
        ui::label("Ordner");
        char buf[512]; std::snprintf(buf, sizeof buf, "%s", folder_.c_str());
        if (ImGui::InputText("##dir", buf, sizeof buf)) { folder_ = buf; ch = true; }
        static const char* fmts[] = {"WAV 16 Bit", "WAV 32 Bit Gleitkomma"};
        ch |= ui::comboI("Format", "##fmt", &format_, fmts, 2);
        ui::label("Nur Mono");
        if (ui::toggle("##mono", &mono_)) ch = true;
        ImGui::EndDisabled();
        ImGui::Spacing();
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * ImGui::GetStyle().FontScaleDpi);
        ImGui::PushStyleColor(ImGuiCol_Button, rec ? col::rgb(70, 40, 44) : col::rgb(150, 50, 55));
        ImGui::PushStyleColor(ImGuiCol_ButtonHovered, rec ? col::rgb(95, 50, 55) : col::rgb(180, 60, 65));
        if (ImGui::Button(rec ? "Aufnahme beenden" : "Aufnahme starten")) {
            if (rec) stopRecording();
            else { std::string e; if (!startRecording(&e)) error_ = e; else error_.clear(); }
        }
        ImGui::PopStyleColor(2);
        if (gOpenFolder) { ImGui::SameLine(); if (ImGui::Button("Ordner öffnen")) gOpenFolder(folder_); }
        if (rec) {
            const double sec = (double)frames_.load() / kRate;
            const double mb = (double)frames_.load() * channels_ * (bits_ / 8) / 1e6;
            ImGui::TextColored(col::v(col::bad), "● Aufnahme läuft  %02d:%02d  ·  %.1f MB", (int)sec / 60, (int)sec % 60, mb);
            ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextWrapped("%s", pathUtf8(utf8Path(current_).filename()).c_str()); ImGui::PopStyleColor();
            if (!running_.load()) ImGui::TextColored(col::v(col::warn), "Das Rack ist gestoppt: es kommt kein Ton an.");
        } else if (!lastFile_.empty()) {
            ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextWrapped("Zuletzt gespeichert: %s", lastFile_.c_str()); ImGui::PopStyleColor();
        }
        if (lost_.load()) ImGui::TextColored(col::v(col::warn), "%u Abtastwerte verloren (Festplatte zu langsam)", lost_.load());
        if (!error_.empty()) ImGui::TextColored(col::v(col::bad), "%s", error_.c_str());
        return ch;
    }
    std::string status() const override {
        if (!recording_.load()) return "bereit";
        const double sec = (double)frames_.load() / kRate;
        char t[64]; std::snprintf(t, sizeof t, "● Aufnahme %02d:%02d", (int)sec / 60, (int)sec % 60);
        return t;
    }
    bool hasProblem() const override { return recording_.load(); }   // red edge while recording
    bool start(std::string*) override { running_.store(true); return true; }
    std::vector<Field> fields() override { return {fieldString("ordner", folder_), fieldInt("format", format_, 0, 1), fieldBool("mono", mono_)}; }

    // for tests
    void setFolder(const std::string& f) { folder_ = f; }
    std::string currentFile() const { return current_; }
    void setFormat(int f, bool mono) { format_ = f; mono_ = mono; }

private:
    void writer() {
        std::vector<float> in((size_t)kBlock * 2 * 8);
        std::vector<char> out;
        while (true) {
            const bool last = quit_.load();
            size_t n;
            while ((n = ring_.pop(in.data(), in.size())) > 0) {
                const size_t frames = n / 2;
                out.resize(frames * channels_ * (bits_ / 8));
                char* o = out.data();
                for (size_t i = 0; i < frames; i++) {
                    for (int c = 0; c < channels_; c++) {
                        const float x = channels_ == 1 ? 0.5f * (in[2 * i] + in[2 * i + 1]) : in[2 * i + (size_t)c];
                        if (bits_ == 16) { const int16_t v = (int16_t)std::lround(std::clamp(x, -1.f, 1.f) * 32767.f); std::memcpy(o, &v, 2); o += 2; }
                        else { std::memcpy(o, &x, 4); o += 4; }
                    }
                }
                file_.write(out.data(), (std::streamsize)out.size());
                frames_.fetch_add((uint32_t)frames);
            }
            if (last) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        file_.flush();
    }
    void writeHeader(uint32_t frames) {
        auto u32 = [&](uint32_t v) { file_.write(reinterpret_cast<const char*>(&v), 4); };
        auto u16 = [&](uint16_t v) { file_.write(reinterpret_cast<const char*>(&v), 2); };
        const uint32_t bps = (uint32_t)(bits_ / 8), data = frames * (uint32_t)channels_ * bps;
        file_.write("RIFF", 4); u32(36 + data); file_.write("WAVE", 4);
        file_.write("fmt ", 4); u32(16); u16(bits_ == 16 ? 1 : 3); u16((uint16_t)channels_); u32(kRate); u32(kRate * (uint32_t)channels_ * bps); u16((uint16_t)(channels_ * bps)); u16((uint16_t)bits_);
        file_.write("data", 4); u32(data);
    }

    std::string folder_, current_, lastFile_, error_;
    int format_ = 0, bits_ = 16, channels_ = 2;
    bool mono_ = false;
    FloatRing ring_;
    std::ofstream file_;
    std::thread thread_;
    std::atomic<bool> recording_{false}, quit_{false}, running_{false};
    std::atomic<uint32_t> frames_{0}, lost_{0};
};

// ---------------------------------------------------------------- Datei abspielen

class FilePlayer : public Module {
public:
    FilePlayer() : ring_((size_t)kRate * 2 * 2) {}
    ~FilePlayer() override { closeFile(); }
    const char* typeId() const override { return "file_in"; }
    std::vector<PortDesc> outputs() const override { return {{"Audio", PortType::Audio}}; }

    void process(const Signal* const*, Signal* out) override {
        float* o = out[0].audio.data();
        if (!playing_.load(std::memory_order_relaxed) || !open_.load(std::memory_order_acquire)) {
            std::fill(out[0].audio.begin(), out[0].audio.end(), 0.f); out[0].silent = true; return;
        }
        const size_t got = ring_.pop(o, (size_t)kBlock * 2);
        if (got < (size_t)kBlock * 2) std::fill(o + got, o + (size_t)kBlock * 2, 0.f);
        const float g = gain_.load(std::memory_order_relaxed);
        if (g != 1.f) for (int i = 0; i < kBlock * 2; i++) o[i] *= g;
        pos_.fetch_add((uint64_t)(got / 2), std::memory_order_relaxed);
        out[0].silent = got == 0;
        if (got == 0 && atEnd_.load()) playing_.store(false);
    }

    bool openFile(const std::string& path, std::string* err) {
        closeFile();
        auto* d = new ma_decoder;
        ma_decoder_config c = ma_decoder_config_init(ma_format_f32, 2, kRate);
        ma_result r;
#ifdef _WIN32
        const int n = MultiByteToWideChar(CP_UTF8, 0, path.c_str(), -1, nullptr, 0);
        std::wstring w((size_t)std::max(0, n - 1), L'\0');
        MultiByteToWideChar(CP_UTF8, 0, path.c_str(), -1, w.data(), n);
        r = ma_decoder_init_file_w(w.c_str(), &c, d);
#else
        r = ma_decoder_init_file(path.c_str(), &c, d);
#endif
        if (r != MA_SUCCESS) { delete d; if (err) *err = "Datei lässt sich nicht lesen (WAV, FLAC oder MP3)"; return false; }
        ma_uint64 len = 0;
        ma_decoder_get_length_in_pcm_frames(d, &len);
        dec_ = d; length_ = (uint64_t)len; pos_.store(0); atEnd_.store(false);
        ring_.clear();
        quit_.store(false);
        thread_ = std::thread([this] { reader(); });
        open_.store(true, std::memory_order_release);
        path_ = path;
        return true;
    }
    void closeFile() {
        open_.store(false, std::memory_order_release);
        quit_.store(true);
        if (thread_.joinable()) thread_.join();
        if (dec_) { ma_decoder_uninit(dec_); delete dec_; dec_ = nullptr; }
    }

    bool drawSettings() override {
        bool ch = false;
        ui::label("Datei");
        char buf[768]; std::snprintf(buf, sizeof buf, "%s", path_.c_str());
        const float bw = gFileDialog ? 110.f * ImGui::GetStyle().FontScaleDpi : 0.f;
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - bw);
        if (ImGui::InputText("##path", buf, sizeof buf, ImGuiInputTextFlags_EnterReturnsTrue)) { load(buf); ch = true; }
        if (gFileDialog) {
            ImGui::SameLine();
            if (ImGui::Button("Wählen …", ImVec2(-1, 0))) { const std::string p = gFileDialog("Audiodatei öffnen", FileAudio); if (!p.empty()) { load(p); ch = true; } }
        }
        const bool open = open_.load();
        ImGui::BeginDisabled(!open);
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * ImGui::GetStyle().FontScaleDpi);
        const bool pl = playing_.load();
        if (ImGui::Button(pl ? "Pause" : "Abspielen")) { if (!pl && atEnd_.load() && ring_.size() == 0) seekReq_.store(0); playing_.store(!pl); }
        ImGui::SameLine();
        if (ImGui::Button("Zum Anfang")) seekReq_.store(0);
        // position
        const double total = (double)length_ / kRate, now = (double)pos_.load() / kRate;
        float frac = total > 0 ? (float)(now / total) : 0.f;
        char t[64]; std::snprintf(t, sizeof t, "%02d:%02d / %02d:%02d", (int)now / 60, (int)now % 60, (int)total / 60, (int)total % 60);
        ui::label("Position");
        if (ImGui::SliderFloat("##pos", &frac, 0.f, 1.f, t, ImGuiSliderFlags_AlwaysClamp) && length_ > 0) seekReq_.store((int64_t)(frac * (double)length_));
        ImGui::EndDisabled();
        ui::label("Endlos");
        bool lp = loop_.load();
        if (ui::toggle("##loop", &lp)) { loop_.store(lp); ch = true; }
        float g = 20.f * std::log10(std::max(gain_.load(), 1e-6f));
        if (ui::sliderF("Pegel", "##g", &g, -30.f, 20.f, "%+.0f dB")) { gain_.store(std::pow(10.f, g / 20.f)); ch = true; }
        if (!error_.empty()) ImGui::TextColored(col::v(col::bad), "%s", error_.c_str());
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
        ImGui::TextWrapped("Spielt WAV-, FLAC- oder MP3-Dateien ab (umgerechnet auf 48 kHz Stereo) – z. B. eigene Aufnahmen, um Filter oder Messgeräte "
                           "in Ruhe auszuprobieren.");
        ImGui::PopStyleColor();
        return ch;
    }
    std::string status() const override {
        if (!error_.empty()) return error_;
        if (!open_.load()) return "keine Datei";
        const std::string n = pathUtf8(utf8Path(path_).filename());
        return (playing_.load() ? "▶ " : "❚❚ ") + n;
    }
    bool hasProblem() const override { return !error_.empty(); }
    std::vector<Field> fields() override {
        return {fieldString("datei", path_), fieldAtomicBool("endlos", loop_), fieldAtomicFloat("pegel", gain_, 0.f, 10.f)};
    }
    void applySettings() override { if (!path_.empty()) load(path_); }

    // for tests
    bool load(const std::string& p) { std::string e; const bool ok = openFile(p, &e); error_ = ok ? "" : e; if (ok) playing_.store(true); return ok; }
    bool atEnd() const { return atEnd_.load() && ring_.size() == 0; }

private:
    void reader() {
        std::vector<float> tmp((size_t)kBlock * 2 * 4);
        while (!quit_.load()) {
            const int64_t seek = seekReq_.exchange(-1);
            if (seek >= 0) { ma_decoder_seek_to_pcm_frame(dec_, (ma_uint64)seek); ring_.clear(); pos_.store((uint64_t)seek); atEnd_.store(false); }
            if (ring_.space() >= tmp.size() && !atEnd_.load()) {
                ma_uint64 got = 0;
                ma_decoder_read_pcm_frames(dec_, tmp.data(), tmp.size() / 2, &got);
                if (got > 0) ring_.push(tmp.data(), (size_t)got * 2);
                if (got < tmp.size() / 2) {
                    if (loop_.load()) { ma_decoder_seek_to_pcm_frame(dec_, 0); pos_.store(0); }
                    else atEnd_.store(true);
                }
                continue;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
    }
    std::string path_, error_;
    ma_decoder* dec_ = nullptr;
    uint64_t length_ = 0;
    FloatRing ring_;
    std::thread thread_;
    std::atomic<bool> open_{false}, playing_{false}, quit_{false}, atEnd_{false}, loop_{true};
    std::atomic<int64_t> seekReq_{-1};
    std::atomic<uint64_t> pos_{0};
    std::atomic<float> gain_{1.f};
};

}  // namespace

Module* makeLevelMeter() { return new LevelMeter(); }
Module* makeRecorder() { return new Recorder(); }
Module* makeFilePlayer() { return new FilePlayer(); }

bool recorderStart(Module* m, const std::string& folder, int format, bool mono, std::string* file) {
    auto* r = dynamic_cast<Recorder*>(m);
    if (!r) return false;
    r->setFolder(folder); r->setFormat(format, mono);
    std::string e;
    const bool ok = r->startRecording(&e);
    if (file) *file = r->currentFile();
    return ok;
}
void recorderStop(Module* m) { if (auto* r = dynamic_cast<Recorder*>(m)) r->stopRecording(); }
bool filePlayerLoad(Module* m, const std::string& path, bool loop) {
    auto* f = dynamic_cast<FilePlayer*>(m);
    if (!f) return false;
    for (auto& fl : f->fields()) if (fl.key == "endlos") fl.set(loop ? "1" : "0");
    return f->load(path);
}
bool filePlayerAtEnd(Module* m) { auto* f = dynamic_cast<FilePlayer*>(m); return f && f->atEnd(); }

}  // namespace sw
