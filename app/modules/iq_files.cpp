// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk modules: IQ recording (IQ in, files out) and IQ file playback (files in, IQ out).
//  - IQ-Aufnahme writes SigMF (cf32, with a .sigmf-meta beside it: rate, frequency, time) or a 16-bit IQ WAV with the "auxi" chunk SDR#
//    and HDSDR read (centre frequency), the name carries the frequency and rate either way. A writer thread does the disk work.
//  - IQ-Datei plays what OnAir's workbench source opens: SigMF, IQ WAV (8 / 16 bit, float), raw cu8 / cs8 / cs16 / cu16 / cf32 (rate from
//    the name or set here), and mono / stereo audio (stereo as I and Q when wanted). A reader thread reads ahead; the processing thread
//    takes rate / 100 samples per block, so the file plays in real time.
#include "modules.h"
#include "dect2/files/files_proto.h"
#include "dect2/source/source.h"
#include "dect2/wb/wb_source.h"
#include "ui/widgets.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <mutex>
#include <thread>

namespace sw {
namespace {
namespace fs = std::filesystem;
fs::path utf8Path(const std::string& s) { return fs::path(std::u8string(s.begin(), s.end())); }
std::string pathUtf8(const fs::path& p) { const auto u = p.u8string(); return std::string(u.begin(), u.end()); }

std::string defaultIqDir() {
    fs::path d;
#ifdef _WIN32
    if (const char* up = std::getenv("USERPROFILE")) d = fs::path(up) / "Documents" / "Signalwerk" / "IQ";
#else
    if (const char* h = std::getenv("HOME")) d = fs::path(h) / "Signalwerk" / "IQ";
#endif
    if (d.empty()) d = fs::current_path() / "IQ";
    return pathUtf8(d);
}

FILE* openUtf8(const std::string& path, const char* mode) {
#ifdef _WIN32
    const fs::path p = utf8Path(path);
    std::wstring m(mode, mode + std::strlen(mode));
    return _wfopen(p.wstring().c_str(), m.c_str());
#else
    return std::fopen(path.c_str(), mode);
#endif
}

// single producer, single consumer ring of IQ samples
class CfRing {
public:
    explicit CfRing(size_t pow2) : buf_(pow2), mask_(pow2 - 1) {}
    size_t fill() const { return (size_t)(w_.load(std::memory_order_acquire) - r_.load(std::memory_order_acquire)); }
    size_t space() const { return buf_.size() - fill(); }
    size_t write(const cf32* x, size_t n) {
        const uint64_t w = w_.load(std::memory_order_relaxed);
        n = std::min(n, space());
        for (size_t i = 0; i < n; i++) buf_[(size_t)((w + i) & mask_)] = x[i];
        w_.store(w + n, std::memory_order_release);
        return n;
    }
    size_t read(cf32* o, size_t n) {
        const uint64_t r = r_.load(std::memory_order_relaxed);
        n = std::min(n, fill());
        for (size_t i = 0; i < n; i++) o[i] = buf_[(size_t)((r + i) & mask_)];
        r_.store(r + n, std::memory_order_release);
        return n;
    }
    void clear() { r_.store(w_.load()); }
private:
    std::vector<cf32> buf_;
    size_t mask_;
    std::atomic<uint64_t> w_{0}, r_{0};
};

// ================================================================ recording

const char* const kFormats[] = {"SigMF (cf32, 8 Byte je Abtastwert)", "IQ-WAV 16 Bit (SDR#, HDSDR)"};

class IqRecorder : public Module {
public:
    IqRecorder() : ring_(1u << 23) { folder_ = defaultIqDir(); }
    ~IqRecorder() override { stopRec(); }
    const char* typeId() const override { return "iq_recorder"; }
    std::vector<PortDesc> inputs() const override { return {{"IQ", PortType::IQ}}; }

    void process(const Signal* const* in, Signal*) override {
        if (!in[0] || in[0]->silent || in[0]->iq.empty()) return;
        rate_.store(in[0]->iqRate, std::memory_order_relaxed);
        centre_.store(in[0]->centreHz, std::memory_order_relaxed);
        if (!rec_.load(std::memory_order_acquire)) return;
        if (in[0]->iqRate != recRate_.load(std::memory_order_relaxed) && recRate_.load() > 0) { rateChanged_.store(true); return; }
        const size_t n = ring_.write(in[0]->iq.data(), in[0]->iq.size());
        if (n < in[0]->iq.size()) lost_.fetch_add(in[0]->iq.size() - n);
    }

    bool startRec() {
        stopRec();
        const double rate = rate_.load(), centre = centre_.load();
        if (rate <= 0) { std::lock_guard<std::mutex> lk(mu_); error_ = "Noch kein IQ am Eingang – erst die Kette starten."; return false; }
        std::error_code ec;
        fs::create_directories(utf8Path(folder_), ec);
        char stamp[32];
        const std::time_t now = std::time(nullptr);
        std::tm tmv{};
#ifdef _WIN32
        gmtime_s(&tmv, &now);
#else
        gmtime_r(&now, &tmv);
#endif
        std::strftime(stamp, sizeof stamp, "%Y%m%d_%H%M%SZ", &tmv);
        char iso[32]; std::strftime(iso, sizeof iso, "%Y-%m-%dT%H:%M:%SZ", &tmv);
        char name[160];
        std::snprintf(name, sizeof name, "IQ_%s_%.0fHz_%.0fksps", stamp, centre, rate / 1000);
        const fs::path base = utf8Path(folder_) / name;
        fmtNow_ = format_;
        path_ = pathUtf8(base) + (fmtNow_ == 0 ? ".sigmf-data" : "_IQ.wav");
        f_ = openUtf8(path_, "wb");
        if (!f_) { std::lock_guard<std::mutex> lk(mu_); error_ = "Datei lässt sich nicht anlegen: " + path_; return false; }
        if (fmtNow_ == 1) writeWavHeader(0, rate, centre);
        else {
            const std::string meta = dect2::filesp::sigmfRecorderMeta("cf32_le", rate, centre, iso, "", 0, "Signalwerk IQ-Aufnahme");
            if (FILE* m = openUtf8(pathUtf8(base) + ".sigmf-meta", "wb")) { std::fwrite(meta.data(), 1, meta.size(), m); std::fclose(m); }
        }
        { std::lock_guard<std::mutex> lk(mu_); error_.clear(); current_ = path_; }
        written_.store(0); lost_.store(0); rateChanged_.store(false);
        recRate_.store(rate); recCentre_ = centre;
        ring_.clear();
        quit_.store(false);
        rec_.store(true, std::memory_order_release);
        started_ = std::chrono::steady_clock::now();
        thread_ = std::thread([this] { writer(); });
        return true;
    }
    void stopRec() {
        if (!rec_.exchange(false) && !thread_.joinable()) return;
        quit_.store(true);
        if (thread_.joinable()) thread_.join();
        if (f_) {
            if (fmtNow_ == 1) { std::fseek(f_, 0, SEEK_SET); writeWavHeader(written_.load(), recRate_.load(), recCentre_); }
            std::fclose(f_);
            f_ = nullptr;
        }
        recRate_.store(0);
        std::lock_guard<std::mutex> lk(mu_);
        if (!current_.empty()) last_ = current_;
        current_.clear();
    }
    void writer() {
        std::vector<cf32> buf(1 << 16);
        std::vector<int16_t> s16(buf.size() * 2);
        for (;;) {
            const size_t n = ring_.read(buf.data(), buf.size());
            if (n == 0) {
                if (quit_.load()) break;
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
                continue;
            }
            size_t ok;
            if (fmtNow_ == 0) ok = std::fwrite(buf.data(), sizeof(cf32), n, f_);
            else {
                for (size_t i = 0; i < n; i++) {
                    s16[2 * i] = (int16_t)std::lround(std::clamp(buf[i].real(), -1.f, 1.f) * 32767.f);
                    s16[2 * i + 1] = (int16_t)std::lround(std::clamp(buf[i].imag(), -1.f, 1.f) * 32767.f);
                }
                ok = std::fwrite(s16.data(), 4, n, f_);
            }
            written_.fetch_add(ok);
            if (ok < n) { std::lock_guard<std::mutex> lk(mu_); error_ = "Schreiben fehlgeschlagen (Platte voll?)"; rec_.store(false); break; }
            if (fmtNow_ == 1 && written_.load() > 0x3FFFFFF0ull / 4) { std::lock_guard<std::mutex> lk(mu_); error_ = "WAV-Grenze von 4 GB erreicht – Aufnahme beendet (SigMF hat keine Grenze)."; rec_.store(false); break; }
        }
    }
    // 16-bit stereo PCM with the "auxi" chunk (SYSTEMTIME start and stop, then the centre frequency as uint32 Hz)
    void writeWavHeader(uint64_t frames, double rate, double centre) {
        uint8_t h[44 + 8 + 164] = {0};
        auto put32 = [&](int o, uint32_t v) { h[o] = (uint8_t)v; h[o + 1] = (uint8_t)(v >> 8); h[o + 2] = (uint8_t)(v >> 16); h[o + 3] = (uint8_t)(v >> 24); };
        auto put16 = [&](int o, uint32_t v) { h[o] = (uint8_t)v; h[o + 1] = (uint8_t)(v >> 8); };
        const uint32_t data = (uint32_t)std::min<uint64_t>(frames * 4, 0xFFFFFFF0ull);
        std::memcpy(h, "RIFF", 4); put32(4, (uint32_t)(sizeof h - 8 + data)); std::memcpy(h + 8, "WAVE", 4);
        std::memcpy(h + 12, "fmt ", 4); put32(16, 16); put16(20, 1); put16(22, 2); put32(24, (uint32_t)rate); put32(28, (uint32_t)rate * 4); put16(32, 4); put16(34, 16);
        std::memcpy(h + 36, "auxi", 4); put32(40, 164);
        put32(44 + 32, (uint32_t)std::clamp(centre, 0.0, 4.29e9));   // centre frequency
        put32(44 + 36, (uint32_t)rate);                                 // AD frequency
        std::memcpy(h + 44 + 164, "data", 4); put32(44 + 164 + 4, data);
        std::fwrite(h, 1, sizeof h, f_);
    }

    bool drawSettings() override {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        bool ch = false;
        const bool on = rec_.load();
        if (on) { if (ImGui::Button("  Aufnahme beenden  ")) stopRec(); }
        else if (ImGui::Button("  Aufnahme starten  ")) startRec();
        ImGui::SameLine();
        if (on) {
            const double s = (double)written_.load() / std::max(1.0, recRate_.load());
            const double mb = (double)written_.load() * (fmtNow_ == 0 ? 8 : 4) / 1e6;
            ImGui::TextColored(col::v(col::bad), "● %02d:%02d  %.0f MB", (int)s / 60, (int)s % 60, mb);
        } else {
            const double r = rate_.load();
            ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
            if (r > 0) ImGui::Text("%.0f kS/s ≈ %.0f MB je Minute", r / 1e3, r * 60 * (format_ == 0 ? 8 : 4) / 1e6);
            else ImGui::TextUnformatted("wartet auf IQ");
            ImGui::PopStyleColor();
        }
        if (lost_.load()) ImGui::TextColored(col::v(col::warn), "%llu Abtastwerte verloren (Platte zu langsam)", (unsigned long long)lost_.load());
        if (rateChanged_.load()) ImGui::TextColored(col::v(col::warn), "Die Abtastrate hat sich geändert – Aufnahme neu starten.");
        ImGui::BeginDisabled(on);
        ch |= ui::comboI("Format", "##fmt", &format_, kFormats, 2);
        ui::label("Ordner");
        char buf[512]; std::snprintf(buf, sizeof buf, "%s", folder_.c_str());
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        if (ImGui::InputText("##dir", buf, sizeof buf)) { folder_ = buf; ch = true; }
        ImGui::EndDisabled();
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * dpi);
        if (gOpenFolder && ImGui::Button("Ordner öffnen")) gOpenFolder(folder_);
        std::lock_guard<std::mutex> lk(mu_);
        ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
        if (!current_.empty()) ImGui::TextWrapped("%s", current_.c_str());
        else if (!last_.empty()) ImGui::TextWrapped("zuletzt: %s", last_.c_str());
        ImGui::PopStyleColor();
        if (!error_.empty()) ImGui::TextColored(col::v(col::bad), "%s", error_.c_str());
        return ch;
    }
    std::string status() const override {
        if (!rec_.load()) return "bereit";
        const double s = (double)written_.load() / std::max(1.0, recRate_.load());
        char t[48]; std::snprintf(t, sizeof t, "nimmt auf  %02d:%02d", (int)s / 60, (int)s % 60);
        return t;
    }
    bool hasProblem() const override { std::lock_guard<std::mutex> lk(mu_); return !error_.empty(); }
    std::vector<Field> fields() override { return {fieldString("ordner", folder_), fieldInt("format", format_, 0, 1)}; }
    void stop() override { stopRec(); }

    // tests
    void setFolder(const std::string& f) { folder_ = f; }
    void setFormat(int f) { format_ = f; }
    std::string lastFile() { std::lock_guard<std::mutex> lk(mu_); return last_; }

private:
    CfRing ring_;
    std::string folder_, path_;
    int format_ = 0, fmtNow_ = 0;
    FILE* f_ = nullptr;
    std::thread thread_;
    std::atomic<bool> rec_{false}, quit_{false}, rateChanged_{false};
    std::atomic<double> rate_{0}, centre_{0}, recRate_{0};
    double recCentre_ = 0;
    std::atomic<uint64_t> written_{0}, lost_{0};
    std::chrono::steady_clock::time_point started_;
    mutable std::mutex mu_;
    std::string error_, current_, last_;
};

// ================================================================ playback

const double kRawRates[] = {250000, 1024000, 1200000, 1800000, 2048000, 2400000, 2560000, 3200000, 48000, 96000, 192000};
const char* const kRawRateNames[] = {"250 kS/s", "1,024 MS/s", "1,2 MS/s", "1,8 MS/s", "2,048 MS/s", "2,4 MS/s", "2,56 MS/s", "3,2 MS/s", "48 kS/s", "96 kS/s", "192 kS/s"};
constexpr int kRawRateCount = 11;
constexpr double kMaxRate = kIqMax * 100.0 * 0.95;   // what one 10-ms block can carry

class IqFilePlayer : public Module {
public:
    IqFilePlayer() : ring_(1u << 22) {}
    ~IqFilePlayer() override { closeFile(); }
    const char* typeId() const override { return "iq_file"; }
    std::vector<PortDesc> outputs() const override { return {{"IQ", PortType::IQ}}; }

    bool load(const std::string& path) {
        closeFile();
        dect2::wb::LoadOptions o;
        o.sampleRate = kRawRates[std::clamp(rawRate_, 0, kRawRateCount - 1)];
        if (dect2::guessSampleRate(path) > 0) o.sampleRate = dect2::guessSampleRate(path);
        o.stereoIq = stereoIq_;
        std::string err;
        auto s = dect2::wb::Source::open(path, o, err);
        if (!s) { std::lock_guard<std::mutex> lk(mu_); error_ = "Lässt sich nicht öffnen: " + err; return false; }
        if (s->rate() > kMaxRate) { std::lock_guard<std::mutex> lk(mu_); error_ = "Abtastrate zu hoch (höchstens 4,5 MS/s)"; return false; }
        if (s->centerHz() <= 0) s->setCenterHz(dect2::guessCenterHz(path));
        {
            std::lock_guard<std::mutex> lk(mu_);
            error_.clear();
            src_ = s;
            path_ = path;
            info_ = s->description().empty() ? s->name() : s->description();
        }
        rate_ = s->rate();
        length_ = s->length();
        centre_.store(s->centerHz() > 0 ? s->centerHz() : centreSet_);
        readPos_.store(0); playPos_.store(0); atEnd_.store(false);
        ring_.clear();
        quit_.store(false);
        thread_ = std::thread([this] { reader(); });
        playing_.store(true);
        return true;
    }
    void closeFile() {
        playing_.store(false);
        quit_.store(true);
        if (thread_.joinable()) thread_.join();
        std::lock_guard<std::mutex> lk(mu_);
        src_.reset();
    }
    void reader() {
        std::shared_ptr<dect2::wb::Source> s;
        { std::lock_guard<std::mutex> lk(mu_); s = src_; }
        std::vector<cf32> buf(1 << 15);
        while (!quit_.load()) {
            const int64_t seek = seekTo_.exchange(-1);
            if (seek >= 0) { readPos_.store((uint64_t)seek); flush_.store(true); while (flush_.load() && !quit_.load()) std::this_thread::sleep_for(std::chrono::milliseconds(2)); }
            if (ring_.space() < buf.size() || !playing_.load()) { std::this_thread::sleep_for(std::chrono::milliseconds(10)); continue; }
            uint64_t p = readPos_.load();
            if (p >= length_) {
                if (loop_.load()) { readPos_.store(0); continue; }
                atEnd_.store(true);
                std::this_thread::sleep_for(std::chrono::milliseconds(20));
                continue;
            }
            const size_t n = s->read(p, std::min<uint64_t>(buf.size(), length_ - p), buf.data());
            if (n == 0) { atEnd_.store(true); std::this_thread::sleep_for(std::chrono::milliseconds(20)); continue; }
            ring_.write(buf.data(), n);
            readPos_.store(p + n);
        }
    }

    void process(const Signal* const*, Signal* out) override {
        Signal& o = out[0];
        o.iq.clear();
        o.markSeq = 0;
        if (flush_.load()) { ring_.clear(); playPos_.store(readPos_.load()); flush_.store(false); }
        if (!playing_.load() || rate_ <= 0) { o.silent = true; return; }
        o.iqRate = rate_;
        o.centreHz = centre_.load(std::memory_order_relaxed);
        acc_ += rate_ * (double)kBlock / kRate;
        const size_t want = std::min<size_t>((size_t)acc_, kIqMax);
        acc_ -= (double)want;
        o.iq.resize(want);
        const size_t got = ring_.read(o.iq.data(), want);
        o.iq.resize(got);
        playPos_.fetch_add(got);
        if (playPos_.load() >= length_ && loop_.load()) playPos_.store(playPos_.load() - length_);
        o.silent = got == 0;
        if (got == 0 && atEnd_.load()) playing_.store(false);
    }

    bool drawSettings() override {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        bool ch = false;
        std::string shown;
        { std::lock_guard<std::mutex> lk(mu_); shown = path_.empty() ? "keine Datei" : pathUtf8(utf8Path(path_).filename()); }
        ui::label("Datei");
        ImGui::TextWrapped("%s", shown.c_str());
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * dpi);
        if (gFileDialog && ImGui::Button("Wählen …")) { const std::string p = gFileDialog("IQ-Aufnahme öffnen", FileIq); if (!p.empty()) { load(p); ch = true; } }
        bool hasFile;
        { std::lock_guard<std::mutex> lk(mu_); hasFile = src_ != nullptr; }
        if (hasFile) {
            ImGui::SameLine();
            if (playing_.load()) { if (ImGui::Button("Pause")) playing_.store(false); }
            else if (ImGui::Button("Abspielen")) { if (atEnd_.load()) { seekTo_.store(0); atEnd_.store(false); } playing_.store(true); }
            const double len = (double)length_ / std::max(1.0, rate_), pos = (double)std::min(playPos_.load(), length_) / std::max(1.0, rate_);
            float p = (float)pos;
            ui::label("Stelle");
            ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
            char fmt[48]; std::snprintf(fmt, sizeof fmt, "%02d:%02d / %02d:%02d", (int)pos / 60, (int)pos % 60, (int)len / 60, (int)len % 60);
            if (ImGui::SliderFloat("##pos", &p, 0.f, (float)len, fmt)) seekTo_.store((int64_t)(p * rate_));
            ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
            std::string info; { std::lock_guard<std::mutex> lk(mu_); info = info_; }
            ImGui::TextWrapped("%.0f kS/s  ·  %s", rate_ / 1e3, info.c_str());
            ImGui::PopStyleColor();
        }
        ui::label("Wiederholen");
        bool lp = loop_.load();
        if (ui::toggle("##loop", &lp)) { loop_.store(lp); loopSave_ = lp; ch = true; }
        double mhz = centre_.load() / 1e6;
        ui::label("Mittenfrequenz");
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        if (ImGui::InputDouble("##c", &mhz, 0, 0, "%.6f MHz", ImGuiInputTextFlags_EnterReturnsTrue) || ImGui::IsItemDeactivatedAfterEdit()) { centre_.store(mhz * 1e6); centreSet_ = mhz * 1e6; ch = true; }
        ui::heading("Rohdateien (cu8, cs8, cs16, cf32)");
        ch |= ui::comboI("Abtastrate", "##raw", &rawRate_, kRawRateNames, kRawRateCount);
        ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
        ImGui::TextWrapped("Gilt nur, wenn weder Datei noch Name die Rate nennen (z. B. „…_2048ksps.cu8“). Mittenfrequenz ebenso aus dem Namen („…_145000000Hz…“), aus SigMF oder dem WAV-auxi-Block.");
        ImGui::PopStyleColor();
        ui::label("Stereo-Audio als IQ");
        ch |= ui::toggle("##stiq", &stereoIq_);
        std::lock_guard<std::mutex> lk(mu_);
        if (!error_.empty()) ImGui::TextColored(col::v(col::bad), "%s", error_.c_str());
        return ch;
    }
    std::string status() const override {
        std::lock_guard<std::mutex> lk(mu_);
        if (!src_) return error_.empty() ? "keine Datei" : "Fehler";
        const double pos = (double)playPos_.load() / std::max(1.0, rate_);
        char t[64]; std::snprintf(t, sizeof t, "%s %02d:%02d  ·  %.3f MHz", playing_.load() ? "spielt" : "Pause", (int)pos / 60, (int)pos % 60, centre_.load() / 1e6);
        return t;
    }
    bool hasProblem() const override { std::lock_guard<std::mutex> lk(mu_); return !error_.empty(); }
    std::vector<Field> fields() override {
        return {fieldString("datei", path_), fieldBool("wiederholen", loopSave_), fieldInt("rohrate", rawRate_, 0, kRawRateCount - 1), fieldBool("stereo_iq", stereoIq_)};
    }
    void applySettings() override {
        loop_.store(loopSave_);
        const std::string p = path_;
        if (!p.empty()) load(p);
    }
    // tests
    bool atEnd() const { return atEnd_.load() && ring_.fill() == 0; }

private:
    CfRing ring_;
    std::shared_ptr<dect2::wb::Source> src_;
    std::thread thread_;
    std::atomic<bool> quit_{false}, playing_{false}, atEnd_{false}, loop_{false}, flush_{false};
    std::atomic<int64_t> seekTo_{-1};
    std::atomic<uint64_t> readPos_{0}, playPos_{0};
    std::atomic<double> centre_{0};
    double rate_ = 0, acc_ = 0, centreSet_ = 0;
    uint64_t length_ = 0;
    int rawRate_ = 4;
    bool stereoIq_ = false, loopSave_ = false;
    mutable std::mutex mu_;
    std::string path_, info_, error_;
};

}  // namespace

Module* makeIqRecorder() { return new IqRecorder(); }
Module* makeIqFilePlayer() { return new IqFilePlayer(); }
void iqRecorderSetup(Module* m, const std::string& folder, int format) { auto* r = static_cast<IqRecorder*>(m); r->setFolder(folder); r->setFormat(format); }
bool iqRecorderStart(Module* m) { return static_cast<IqRecorder*>(m)->startRec(); }
std::string iqRecorderStop(Module* m) { auto* r = static_cast<IqRecorder*>(m); r->stopRec(); return r->lastFile(); }
bool iqFileLoad(Module* m, const std::string& path) { return static_cast<IqFilePlayer*>(m)->load(path); }
bool iqFileAtEnd(Module* m) { return static_cast<IqFilePlayer*>(m)->atEnd(); }

}  // namespace sw
