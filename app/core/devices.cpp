// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: sound devices and device rings (see devices.h).
#include "devices.h"
#include "module.h"
#include "miniaudio.h"
#include <algorithm>
#include <cstring>

namespace sw {

struct Devices::Impl {
    ma_context ctx{};
    std::vector<ma_device_id> capIds, playIds;
};

struct DevUser {
    Devices::Callback cb;
    void* user;
};

static void maCallback(ma_device* d, void* out, const void* in, ma_uint32 n) {
    auto* u = static_cast<DevUser*>(d->pUserData);
    u->cb(u->user, static_cast<float*>(out), static_cast<const float*>(in), n);
}

Devices& Devices::get() { static Devices d; return d; }

Devices::Devices() : p_(new Impl) {
    ok_ = ma_context_init(nullptr, 0, nullptr, &p_->ctx) == MA_SUCCESS;
    refresh();
}
Devices::~Devices() {
    if (ok_) ma_context_uninit(&p_->ctx);
    delete p_;
}

void Devices::refresh() {
    capture_.clear(); playback_.clear(); p_->capIds.clear(); p_->playIds.clear();
    if (!ok_) return;
    ma_device_info *pi = nullptr, *ci = nullptr;
    ma_uint32 pn = 0, cn = 0;
    if (ma_context_get_devices(&p_->ctx, &pi, &pn, &ci, &cn) != MA_SUCCESS) return;
    for (ma_uint32 i = 0; i < cn; i++) { capture_.push_back({ci[i].name, ci[i].isDefault != 0}); p_->capIds.push_back(ci[i].id); }
    for (ma_uint32 i = 0; i < pn; i++) { playback_.push_back({pi[i].name, pi[i].isDefault != 0}); p_->playIds.push_back(pi[i].id); }
}

bool Devices::loopbackSupported() const { return ok_ && p_->ctx.backend == ma_backend_wasapi; }

ma_device* Devices::open(int kind, const std::string& name, Callback cb, void* user, std::string* error) {
    if (!ok_) { if (error) *error = "Audiosystem nicht verfügbar"; return nullptr; }
    if (kind == 2 && !loopbackSupported()) { if (error) *error = "Abgreifen geht nur unter Windows"; return nullptr; }
    const ma_device_type type = kind == 0 ? ma_device_type_capture : kind == 1 ? ma_device_type_playback : ma_device_type_loopback;
    ma_device_config c = ma_device_config_init(type);
    c.sampleRate = kRate;
    c.periodSizeInMilliseconds = 10;
    c.dataCallback = maCallback;
    auto* u = new DevUser{cb, user};
    c.pUserData = u;
    const std::vector<DeviceInfo>& list = kind == 0 ? capture_ : playback_;
    const std::vector<ma_device_id>& ids = kind == 0 ? p_->capIds : p_->playIds;
    const ma_device_id* id = nullptr;
    if (!name.empty()) {
        for (size_t i = 0; i < list.size(); i++) if (list[i].name == name) id = &ids[i];
        if (!id) { if (error) *error = "Gerät nicht gefunden: " + name; delete u; return nullptr; }
    }
    if (type == ma_device_type_playback) { c.playback.format = ma_format_f32; c.playback.channels = 2; c.playback.pDeviceID = id; }
    else { c.capture.format = ma_format_f32; c.capture.channels = 2; c.capture.pDeviceID = id; }   // loopback: the playback device's id
    auto* d = new ma_device;
    if (ma_device_init(&p_->ctx, &c, d) != MA_SUCCESS) {
        if (error) *error = kind == 1 ? "Ausgang lässt sich nicht öffnen" : "Eingang lässt sich nicht öffnen";
        delete d; delete u; return nullptr;
    }
    if (ma_device_start(d) != MA_SUCCESS) {
        if (error) *error = "Gerät lässt sich nicht starten";
        ma_device_uninit(d); delete d; delete u; return nullptr;
    }
    return d;
}

void Devices::close(ma_device* d) {
    if (!d) return;
    auto* u = static_cast<DevUser*>(d->pUserData);
    ma_device_uninit(d);
    delete d;
    delete u;
}

// ---------------------------------------------------------------- ring

void AudioRing::init(int capacityFrames) {
    uint32_t cap = 1;
    while ((int)cap < capacityFrames) cap <<= 1;
    buf_.assign((size_t)cap * 2, 0.f);
    mask_ = cap - 1;
    reset();
}

void AudioRing::reset() { wr_.store(0); rd_.store(0); primed_.store(false); }

int AudioRing::fill() const { return (int)(wr_.load(std::memory_order_acquire) - rd_.load(std::memory_order_acquire)); }

void AudioRing::write(const float* st, int frames) {
    const uint64_t w = wr_.load(std::memory_order_relaxed), r = rd_.load(std::memory_order_acquire);
    if (w - r + (uint64_t)frames > (uint64_t)mask_ + 1) { dropped.fetch_add((uint32_t)frames, std::memory_order_relaxed); return; }
    for (int i = 0; i < frames; i++) {
        const size_t k = (size_t)((w + (uint64_t)i) & mask_) * 2;
        buf_[k] = st[2 * i]; buf_[k + 1] = st[2 * i + 1];
    }
    wr_.store(w + (uint64_t)frames, std::memory_order_release);
}

void AudioRing::read(float* st, int frames, int targetFrames) {
    uint64_t r = rd_.load(std::memory_order_relaxed);
    const uint64_t w = wr_.load(std::memory_order_acquire);
    uint64_t avail = w - r;
    const uint64_t target = (uint64_t)std::max(targetFrames, frames);
    if (!primed_.load(std::memory_order_relaxed)) {
        if (avail < target) { std::memset(st, 0, (size_t)frames * 2 * sizeof(float)); return; }
        primed_.store(true, std::memory_order_relaxed);
    }
    const uint64_t slack = std::max<uint64_t>(target, (uint64_t)kRate / 50);
    if (avail > target + slack) {   // the writer's clock runs fast: drop the surplus
        const uint64_t drop = avail - target;
        r += drop; avail -= drop;
        dropped.fetch_add((uint32_t)drop, std::memory_order_relaxed);
    }
    const int n = (int)std::min<uint64_t>(avail, (uint64_t)frames);
    for (int i = 0; i < n; i++) {
        const size_t k = (size_t)((r + (uint64_t)i) & mask_) * 2;
        st[2 * i] = buf_[k]; st[2 * i + 1] = buf_[k + 1];
    }
    rd_.store(r + (uint64_t)n, std::memory_order_release);
    if (n < frames) {   // ran dry: silence, and wait for the target again
        std::memset(st + 2 * n, 0, (size_t)(frames - n) * 2 * sizeof(float));
        underruns.fetch_add(1, std::memory_order_relaxed);
        primed_.store(false, std::memory_order_relaxed);
    }
}

}  // namespace sw
