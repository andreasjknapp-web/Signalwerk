// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk "Vorrang": DeepFilterNet 3 (Hendrik Schröter, MIT/Apache-2.0, github.com/Rikorose/DeepFilterNet) as a module for the sound:
// a neural network that takes the noise out and keeps (rebuilds) the speech, instead of only cutting bands away like the classic filters.
// It works at 48 kHz in frames of 10 ms – exactly the rack's block.
//   - the library (df.dll, its C API) and the model (DeepFilterNet3_onnx.tar.gz) come with Signalwerk; they are loaded when the module is
//     first used, in the background (the model takes a moment), until then the sound passes unchanged
//   - "Höchste Dämpfung": how much noise may be taken out at most; less keeps a little noise and sounds more natural
//   - "automatisch" (the automatic filter strength): DeepFilterNet reports the signal-to-noise ratio of every frame; a strong station
//     gets little filtering, a weak one the full amount – never more than needed
//   - "Nachfilter": DeepFilterNet's post filter, lowers what is left between the syllables
#include "modules.h"
#include "ui/widgets.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <mutex>
#include <string>
#include <thread>
#include <vector>
#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <dlfcn.h>
#include <unistd.h>
#endif

namespace sw {
namespace {
namespace fs = std::filesystem;

// ---------------------------------------------------------------- the library, loaded once
struct DfApi {
    void* (*create)(const char* path, float attenLim, const char* logLevel) = nullptr;
    size_t (*frameLength)(void* st) = nullptr;
    void (*setAttenLim)(void* st, float db) = nullptr;
    void (*setPostFilterBeta)(void* st, float beta) = nullptr;
    float (*processFrame)(void* st, float* in, float* out) = nullptr;
    void (*free)(void* st) = nullptr;
    bool ok = false;
    std::string why, model;
};

fs::path exeDir() {
#ifdef _WIN32
    wchar_t b[MAX_PATH];
    const DWORD n = GetModuleFileNameW(nullptr, b, MAX_PATH);
    return fs::path(std::wstring(b, n)).parent_path();
#else
    char b[4096];
    const ssize_t n = readlink("/proc/self/exe", b, sizeof b - 1);
    return n > 0 ? fs::path(std::string(b, (size_t)n)).parent_path() : fs::current_path();
#endif
}

const DfApi& api() {
    static DfApi a;
    static std::once_flag once;
    std::call_once(once, [] {
        std::vector<fs::path> dirs;
        if (const char* d = std::getenv("SW_DFN_DIR")) dirs.emplace_back(d);
        dirs.push_back(exeDir());
        dirs.push_back(exeDir() / "DeepFilterNet");
#ifdef _WIN32
        const char* libName = "df.dll";
#else
        const char* libName = "libdf.so";
#endif
        void* h = nullptr;
        for (const auto& d : dirs) {
            const fs::path p = d / libName;
            std::error_code ec;
            if (!fs::exists(p, ec)) continue;
#ifdef _WIN32
            h = (void*)LoadLibraryW(p.wstring().c_str());
#else
            h = dlopen(p.string().c_str(), RTLD_NOW | RTLD_LOCAL);
#endif
            if (h) break;
        }
        if (!h) { a.why = std::string("Die KI-Bibliothek (") + libName + ") fehlt neben Signalwerk.exe."; return; }
        auto sym = [&](const char* n) -> void* {
#ifdef _WIN32
            return (void*)GetProcAddress((HMODULE)h, n);
#else
            return dlsym(h, n);
#endif
        };
        a.create = (decltype(a.create))sym("df_create");
        a.frameLength = (decltype(a.frameLength))sym("df_get_frame_length");
        a.setAttenLim = (decltype(a.setAttenLim))sym("df_set_atten_lim");
        a.setPostFilterBeta = (decltype(a.setPostFilterBeta))sym("df_set_post_filter_beta");
        a.processFrame = (decltype(a.processFrame))sym("df_process_frame");
        a.free = (decltype(a.free))sym("df_free");
        if (!a.create || !a.frameLength || !a.setAttenLim || !a.processFrame || !a.free) { a.why = "Die KI-Bibliothek passt nicht (Funktionen fehlen)."; return; }
        std::vector<fs::path> models;
        if (const char* m = std::getenv("SW_DFN_MODEL")) models.emplace_back(m);
        for (const auto& d : dirs) models.push_back(d / "DeepFilterNet3_onnx.tar.gz");
        for (const auto& m : models) { std::error_code ec; if (fs::exists(m, ec)) { a.model = m.string(); break; } }
        if (a.model.empty()) { a.why = "Das KI-Modell (DeepFilterNet3_onnx.tar.gz) fehlt neben Signalwerk.exe."; return; }
        a.ok = true;
    });
    return a;
}

class DeepFilterModule : public Module {
public:
    DeepFilterModule() { in_.assign((size_t)kBlock, 0.f); out_.assign((size_t)kBlock, 0.f); }
    ~DeepFilterModule() override {
        if (loader_.joinable()) loader_.join();
        if (st_ && api().free) api().free(st_);
    }
    const char* typeId() const override { return "deepfilter"; }
    std::vector<PortDesc> inputs() const override { return {{"Audio", PortType::Audio}}; }
    std::vector<PortDesc> outputs() const override { return {{"Audio", PortType::Audio}}; }

    // the model is read in the background; the sound passes until it is there
    void startLoad() {
        if (loadStarted_.exchange(true)) return;
        loader_ = std::thread([this] {
            const DfApi& a = api();
            if (!a.ok) { std::lock_guard<std::mutex> lk(msgMu_); msg_ = a.why; return; }
            void* st = a.create(a.model.c_str(), 100.f, nullptr);
            if (!st) { std::lock_guard<std::mutex> lk(msgMu_); msg_ = "Das KI-Modell ließ sich nicht laden."; return; }
            if (a.frameLength(st) != (size_t)kBlock) {
                a.free(st);
                std::lock_guard<std::mutex> lk(msgMu_);
                msg_ = "Das KI-Modell erwartet eine andere Blockgröße.";
                return;
            }
            st_ = st;
            ready_.store(true, std::memory_order_release);
        });
    }
    void prepare() override { startLoad(); }

    void process(const Signal* const* in, Signal* out) override {
        if (!in[0]) { std::fill(out[0].audio.begin(), out[0].audio.end(), 0.f); out[0].silent = true; return; }
        out[0].copyFrom(*in[0]);
        startLoad();
        if (in[0]->silent || !ready_.load(std::memory_order_acquire)) return;
        const DfApi& a = api();
        const auto& x = in[0]->audio;
        for (int i = 0; i < kBlock; i++) in_[(size_t)i] = 0.5f * (x[(size_t)(2 * i)] + x[(size_t)(2 * i + 1)]);
        // the strength: fixed, or following the measured signal-to-noise ratio
        float lim = strengthDb_;
        if (auto_) {
            const float s = snrSmooth_;   // >= 25 dB: 6 dB; <= 5 dB: the maximum
            const float f = std::clamp((25.f - s) / 20.f, 0.f, 1.f);
            lim = 6.f + (strengthDb_ - 6.f) * f;
        }
        if (std::fabs(lim - limSet_) > 0.5f) { a.setAttenLim(st_, lim >= 99.f ? 100.f : lim); limSet_ = lim; }
        const float beta = post_ ? 0.02f : 0.f;
        if (beta != betaSet_ && a.setPostFilterBeta) { a.setPostFilterBeta(st_, beta); betaSet_ = beta; }
        const auto t0 = std::chrono::steady_clock::now();
        const float snr = a.processFrame(st_, in_.data(), out_.data());
        const double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
        if (std::isfinite(snr)) snrSmooth_ += 0.02f * (snr - snrSmooth_);   // about half a second
        auto& o = out[0].audio;
        const float g = std::pow(10.f, outDb_ / 20.f);
        for (int i = 0; i < kBlock; i++) {
            const float y = std::clamp(out_[(size_t)i] * g, -1.f, 1.f);
            o[(size_t)(2 * i)] = o[(size_t)(2 * i + 1)] = y;
        }
        snr_.store(snrSmooth_);
        lim_.store(lim);
        cpu_.store(cpu_.load() * 0.95f + (float)(ms / 10.0 * 100.0) * 0.05f);
    }

    bool drawSettings() override {
        bool ch = false;
        {
            std::lock_guard<std::mutex> lk(msgMu_);
            if (!msg_.empty()) { ImGui::TextColored(col::v(col::warn), "%s", msg_.c_str()); return false; }
        }
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
        if (!ready_.load()) ImGui::TextUnformatted("lädt das KI-Modell …");
        else ImGui::Text("Signal/Rauschen %.0f dB  ·  Dämpfung bis %.0f dB  ·  Rechenzeit %.0f %%", snr_.load(), lim_.load(), cpu_.load());
        ImGui::PopStyleColor();
        ui::label("automatisch");
        ch |= ui::toggle("##auto", &auto_);
        ImGui::SameLine(); ui::help("Misst laufend, wie stark das Rauschen ist, und filtert nur so viel wie nötig: einen starken Sender kaum, "
                                    "einen schwachen kräftig. So bleibt die Sprache so natürlich wie möglich.");
        ch |= ui::sliderF(auto_ ? "Höchste Dämpfung" : "Dämpfung", "##lim", &strengthDb_, 6.f, 100.f, strengthDb_ >= 99.f ? "unbegrenzt" : "%.0f dB");
        ImGui::SameLine(); ui::help("Wie viel Rauschen höchstens weggenommen wird. Weniger lässt ein leises Rauschen stehen – das Ohr verzeiht "
                                    "etwas Rauschen eher als verfärbte Sprache. 20–30 dB sind ein guter Anfang.");
        ui::label("Nachfilter");
        ch |= ui::toggle("##pf", &post_);
        ImGui::SameLine(); ui::help("Dämpft die Reste zwischen den Silben etwas stärker.");
        ch |= ui::sliderF("Ausgang", "##out", &outDb_, -20.f, 20.f, "%+.0f dB");
        return ch;
    }
    std::string status() const override {
        {
            std::lock_guard<std::mutex> lk(msgMu_);
            if (!msg_.empty()) return "nicht verfügbar";
        }
        if (!ready_.load()) return "lädt …";
        char b[64];
        std::snprintf(b, sizeof b, "%.0f dB SNR  ·  bis %.0f dB", snr_.load(), lim_.load());
        return b;
    }
    bool hasProblem() const override { std::lock_guard<std::mutex> lk(msgMu_); return !msg_.empty(); }
    std::vector<Field> fields() override {
        return {fieldBool("automatisch", auto_), fieldFloat("daempfung", strengthDb_, 6.f, 100.f), fieldBool("nachfilter", post_), fieldFloat("ausgang_db", outDb_, -20.f, 20.f)};
    }
    // tests
    bool waitReady(int ms) {
        startLoad();
        for (int i = 0; i < ms / 10 && !ready_.load(); i++) { std::this_thread::sleep_for(std::chrono::milliseconds(10)); std::lock_guard<std::mutex> lk(msgMu_); if (!msg_.empty()) return false; }
        return ready_.load();
    }
    std::string message() const { std::lock_guard<std::mutex> lk(msgMu_); return msg_; }
    void set(bool a, float lim) { auto_ = a; strengthDb_ = lim; }

private:
    std::vector<float> in_, out_;
    void* st_ = nullptr;
    std::thread loader_;
    std::atomic<bool> loadStarted_{false}, ready_{false};
    mutable std::mutex msgMu_;
    std::string msg_;
    bool auto_ = true, post_ = false;
    float strengthDb_ = 30.f, outDb_ = 0.f;
    float limSet_ = -1.f, betaSet_ = -1.f, snrSmooth_ = 10.f;
    std::atomic<float> snr_{0.f}, lim_{0.f}, cpu_{0.f};
};

}  // namespace

Module* makeDeepFilter() { return new DeepFilterModule(); }
bool deepFilterTestReady(Module* m, int ms, std::string* why) {
    auto* d = static_cast<DeepFilterModule*>(m);
    const bool ok = d->waitReady(ms);
    if (!ok && why) *why = d->message();
    return ok;
}
void deepFilterTestSet(Module* m, bool automatic, float limDb) { static_cast<DeepFilterModule*>(m)->set(automatic, limDb); }

}  // namespace sw
