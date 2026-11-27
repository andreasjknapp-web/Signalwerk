// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk modules: sound in (a capture device such as line-in, or what a playback device plays: loopback) and sound out.
#include "modules.h"
#include "core/devices.h"
#include "ui/widgets.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <mutex>

namespace sw {
namespace {

bool deviceCombo(const char* lbl, const char* id, std::string& sel, const std::vector<DeviceInfo>& list) {
    ui::label(lbl);
    const std::string shown = sel.empty() ? "Systemstandard" : sel;
    bool ch = false;
    if (ImGui::BeginCombo(id, shown.c_str(), ImGuiComboFlags_HeightLarge)) {
        if (ImGui::Selectable("Systemstandard", sel.empty())) { sel.clear(); ch = true; }
        for (const auto& d : list) {
            const std::string n = d.isDefault ? d.name + "  (Standard)" : d.name;
            if (ImGui::Selectable(n.c_str(), sel == d.name)) { sel = d.name; ch = true; }
        }
        if (list.empty()) { ImGui::BeginDisabled(); ImGui::Selectable("keine Geräte gefunden"); ImGui::EndDisabled(); }
        ImGui::EndCombo();
    }
    return ch;
}

// ---------------------------------------------------------------- sound in

class AudioIn : public Module {
public:
    explicit AudioIn(bool loopback) : loopback_(loopback) { ring_.init(kRate * 2); }
    ~AudioIn() override { stop(); }
    const char* typeId() const override { return loopback_ ? "loopback_in" : "audio_in"; }
    std::vector<PortDesc> outputs() const override { return {{"Audio", PortType::Audio}}; }

    bool start(std::string* error) override {
        stop();
        ring_.reset();
        std::string e;
        dev_ = Devices::get().open(loopback_ ? 2 : 0, device_, &AudioIn::cb, this, &e);
        { std::lock_guard<std::mutex> lk(errMu_); error_ = dev_ ? "" : e; }
        if (!dev_ && error) *error = e;
        open_.store(dev_ != nullptr);
        return dev_ != nullptr;
    }
    void stop() override {
        open_.store(false);
        if (dev_) { Devices::get().close(dev_); dev_ = nullptr; }
    }
    void process(const Signal* const*, Signal* out) override {
        ring_.read(out[0].audio.data(), kBlock, Devices::get().bufferMs.load(std::memory_order_relaxed) * kRate / 1000);
        out[0].silent = !open_.load(std::memory_order_relaxed);
    }
    bool drawSettings() override {
        Devices& d = Devices::get();
        bool ch = false;
        if (loopback_) {
            ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
            ImGui::TextWrapped("Nimmt auf, was ein Ausgabegerät gerade abspielt. Lass dein SDR-Programm auf ein sonst ungenutztes Gerät "
                               "ausgeben (z. B. HDMI oder ein Headset) und wähle dieses Gerät hier.");
            ImGui::PopStyleColor();
            if (!d.loopbackSupported()) ImGui::TextColored(col::v(col::warn), "Abgreifen geht nur unter Windows.");
            ch |= deviceCombo("Abgreifen von", "##dev", device_, d.playback());
        } else {
            ch |= deviceCombo("Eingang", "##dev", device_, d.capture());
        }
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * ImGui::GetStyle().FontScaleDpi);
        if (ImGui::Button("Geräte neu suchen")) d.refresh();
        if (ch && dev_) start(nullptr);   // switch while running
        char t[96];
        std::snprintf(t, sizeof t, "Puffer %d ms  ·  Aussetzer %u", ring_.fill() * 1000 / kRate, ring_.underruns.load());
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextUnformatted(t); ImGui::PopStyleColor();
        std::lock_guard<std::mutex> lk(errMu_);
        if (!error_.empty()) ImGui::TextColored(col::v(col::bad), "%s", error_.c_str());
        return ch;
    }
    std::string status() const override {
        std::lock_guard<std::mutex> lk(errMu_);
        if (!error_.empty()) return error_;
        return device_.empty() ? "Systemstandard" : device_;
    }
    bool hasProblem() const override { std::lock_guard<std::mutex> lk(errMu_); return !error_.empty(); }
    std::vector<Field> fields() override { return {fieldString("geraet", device_)}; }
    const std::string& device() const { return device_; }

private:
    static void cb(void* u, float*, const float* in, uint32_t n) { static_cast<AudioIn*>(u)->ring_.write(in, (int)n); }
    bool loopback_;
    std::string device_;
    ma_device* dev_ = nullptr;
    std::atomic<bool> open_{false};
    AudioRing ring_;
    mutable std::mutex errMu_;
    std::string error_;
};

// ---------------------------------------------------------------- sound out

class Speaker : public Module {
public:
    Speaker() { ring_.init(kRate * 2); }
    ~Speaker() override { stop(); }
    const char* typeId() const override { return "speaker"; }
    std::vector<PortDesc> inputs() const override { return {{"Audio", PortType::Audio}}; }

    bool start(std::string* error) override {
        stop();
        ring_.reset();
        std::string e;
        dev_ = Devices::get().open(1, device_, &Speaker::cb, this, &e);
        { std::lock_guard<std::mutex> lk(errMu_); error_ = dev_ ? "" : e; }
        if (!dev_ && error) *error = e;
        open_.store(dev_ != nullptr);
        return dev_ != nullptr;
    }
    void stop() override { open_.store(false); if (dev_) { Devices::get().close(dev_); dev_ = nullptr; } }
    void process(const Signal* const* in, Signal*) override {
        const float v = muted_.load(std::memory_order_relaxed) ? 0.f : volume_.load(std::memory_order_relaxed);
        if (!in[0]) { for (int i = 0; i < kBlock * 2; i++) buf_[i] = 0.f; }
        else for (int i = 0; i < kBlock * 2; i++) buf_[i] = in[0]->audio[(size_t)i] * v;
        if (open_.load(std::memory_order_relaxed)) ring_.write(buf_, kBlock);
    }
    bool drawSettings() override {
        Devices& d = Devices::get();
        bool ch = deviceCombo("Ausgang", "##dev", device_, d.playback());
        if (ch && dev_) start(nullptr);
        float pct = volume_.load() * 100.f;
        ui::label("Lautstärke");
        if (ImGui::SliderFloat("##vol", &pct, 0.f, 200.f, "%.0f %%", ImGuiSliderFlags_AlwaysClamp)) { volume_.store(pct / 100.f); ch = true; }
        bool m = muted_.load();
        ui::label("Stumm");
        if (ui::toggle("##mute", &m)) { muted_.store(m); ch = true; }
        char t[96];
        std::snprintf(t, sizeof t, "Puffer %d ms  ·  Aussetzer %u", ring_.fill() * 1000 / kRate, ring_.underruns.load());
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextUnformatted(t); ImGui::PopStyleColor();
        std::lock_guard<std::mutex> lk(errMu_);
        if (!error_.empty()) ImGui::TextColored(col::v(col::bad), "%s", error_.c_str());
        return ch;
    }
    std::string status() const override {
        std::lock_guard<std::mutex> lk(errMu_);
        if (!error_.empty()) return error_;
        char t[64];
        if (muted_.load()) return "stumm";
        std::snprintf(t, sizeof t, "%.0f %%", volume_.load() * 100.f);
        return (device_.empty() ? std::string("Systemstandard") : device_) + " · " + t;
    }
    bool hasProblem() const override { std::lock_guard<std::mutex> lk(errMu_); return !error_.empty(); }
    std::vector<Field> fields() override { return {fieldString("geraet", device_), fieldAtomicFloat("lautstaerke", volume_, 0.f, 2.f), fieldAtomicBool("stumm", muted_)}; }
    const std::string& device() const { return device_; }

private:
    static void cb(void* u, float* out, const float*, uint32_t n) {
        auto* s = static_cast<Speaker*>(u);
        s->ring_.read(out, (int)n, Devices::get().bufferMs.load(std::memory_order_relaxed) * kRate / 1000);
    }
    std::string device_;
    std::atomic<float> volume_{1.f};
    std::atomic<bool> muted_{false};
    ma_device* dev_ = nullptr;
    std::atomic<bool> open_{false};
    AudioRing ring_;
    float buf_[kBlock * 2] = {};
    mutable std::mutex errMu_;
    std::string error_;
};

}  // namespace

Module* makeAudioIn() { return new AudioIn(false); }
Module* makeLoopbackIn() { return new AudioIn(true); }
Module* makeSpeaker() { return new Speaker(); }

std::string deviceOfModule(Module* m) {
    if (auto* a = dynamic_cast<AudioIn*>(m)) return a->device();
    if (auto* s = dynamic_cast<Speaker*>(m)) return s->device();
    return {};
}

}  // namespace sw
