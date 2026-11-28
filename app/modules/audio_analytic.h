// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: real audio (a radio's loudspeaker output) as a complex baseband: Hilbert filter (383 taps, Kaiser beta 5) for the
// analytic signal, then mixed down by setCenter(). With centre 0 the audio band 0 .. 24 kHz becomes positive frequencies, as the
// output of an upper-sideband receiver - what OnAir's decoders expect from an IQ input.
#pragma once
#include "core/module.h"
#include "dect2/common/window.h"
#include <cmath>

namespace sw {

class AudioToBaseband {
public:
    static constexpr int kTaps = 383;
    AudioToBaseband() {
        for (int i = 0; i < kTaps; i++) {
            const int k = i - kTaps / 2;
            const double t = 2.0 * i / (kTaps - 1) - 1.0;
            const double w = dect2::window::besselI0(5.0 * std::sqrt(std::max(0.0, 1.0 - t * t))) / dect2::window::besselI0(5.0);
            h_[i] = (k % 2 != 0) ? (float)(2.0 / (3.14159265358979323846 * k) * w) : 0.f;
        }
    }
    void setCenter(double hz) { step_ = -2 * 3.14159265358979323846 * hz / kRate; }
    cf32 push(float x) {
        buf_[pos_] = buf_[pos_ + kTaps] = x;
        const float* b = &buf_[pos_ + 1];   // oldest first: b[0] .. b[kTaps-1] (newest)
        float q = 0.f;
        for (int k = 0; k < kTaps; k += 2) q += h_[k] * b[kTaps - 1 - k];
        const float i = b[kTaps - 1 - kTaps / 2];
        pos_ = (pos_ + 1) % kTaps;
        ph_ += step_;
        if (ph_ < -3.14159265358979323846) ph_ += 2 * 3.14159265358979323846;
        if (ph_ > 3.14159265358979323846) ph_ -= 2 * 3.14159265358979323846;
        return cf32(i, q) * cf32((float)std::cos(ph_), (float)std::sin(ph_));
    }
private:
    float h_[kTaps] = {};
    float buf_[2 * kTaps] = {};
    int pos_ = 0;
    double ph_ = 0, step_ = 0;
};


}  // namespace sw
