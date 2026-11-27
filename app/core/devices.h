// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: sound devices (miniaudio) and the ring buffer between a device's clock and the rack's clock.
#pragma once
#include <atomic>
#include <cstdint>
#include <string>
#include <vector>

struct ma_device;

namespace sw {

struct DeviceInfo {
    std::string name;
    bool isDefault = false;
};

// The one audio context of the program; device lists are read on the UI thread.
class Devices {
public:
    static Devices& get();
    void refresh();
    const std::vector<DeviceInfo>& capture() const { return capture_; }
    const std::vector<DeviceInfo>& playback() const { return playback_; }
    bool ok() const { return ok_; }
    bool loopbackSupported() const;   // Windows (WASAPI) only

    // open a device: kind 0 = capture, 1 = playback, 2 = loopback of a playback device. name "" = system default.
    // The callback gets interleaved stereo float at the rack's rate. Returns nullptr and *error on failure.
    using Callback = void (*)(void* user, float* out, const float* in, uint32_t frames);
    ma_device* open(int kind, const std::string& name, Callback cb, void* user, std::string* error);
    void close(ma_device* d);

    std::atomic<int> bufferMs{40};   // target delay of every device ring (Einstellungen)

private:
    Devices();
    ~Devices();
    struct Impl;
    Impl* p_;
    bool ok_ = false;
    std::vector<DeviceInfo> capture_, playback_;
};

// Single producer, single consumer ring of stereo frames between two clocks. The reader keeps the fill near the target: it waits
// until the target is reached before it starts (silence meanwhile), drops the surplus when the writer runs fast, and starts over
// when it ran dry.
class AudioRing {
public:
    void init(int capacityFrames);
    void reset();
    void write(const float* st, int frames);
    void read(float* st, int frames, int targetFrames);   // always fills `frames`, with silence where nothing was there
    int fill() const;
    std::atomic<uint32_t> underruns{0}, dropped{0};
    bool running() const { return primed_.load(std::memory_order_relaxed); }

private:
    std::vector<float> buf_;
    uint32_t mask_ = 0;
    std::atomic<uint64_t> wr_{0}, rd_{0};
    std::atomic<bool> primed_{false};
};

}  // namespace sw
