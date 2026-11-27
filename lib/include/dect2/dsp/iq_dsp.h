// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors; Signalwerk changes 2026
// IQ building blocks taken from OnAir (qo100_dsp: Nco, Decimator; dmr_dsp: lowpassTaps), without the QO-100 specifics.
#pragma once
#include "dect2/common/ring.h"
#include <complex>
#include <cstddef>
#include <vector>

namespace dect2 {
namespace iq {

// Kaiser-windowed low-pass with unity gain at DC (pass and stop edge in Hz at rate fs)
std::vector<float> lowpassTaps(double fpass, double fstop, double fs, double attenDb = 60, int minTaps = 9, int maxTaps = 1501);

// Moves the frequency hz down to 0 Hz (rotating phasor, renormalised now and then)
class Nco {
public:
    void set(double hz, double fs);
    void reset() { rot_ = std::complex<double>(1, 0); k_ = 0; }
    cf32 mix(cf32 x) {
        const double a = x.real(), b = x.imag(), c = rot_.real(), d = rot_.imag();
        const double yr = a * c - b * d, yi = a * d + b * c;
        const double s = step_.real(), t = step_.imag();
        rot_ = std::complex<double>(c * s - d * t, c * t + d * s);
        if (++k_ >= 4096) { k_ = 0; rot_ /= std::abs(rot_); }
        return cf32((float)yr, (float)yi);
    }
    double hz() const { return hz_; }
private:
    std::complex<double> rot_{1, 0}, step_{1, 0};
    double hz_ = 0;
    int k_ = 0;
};

// Halving stages (70 dB) while the rate stays at or above minOutRate and above 2.2 times the pass band
class Decimator {
public:
    void configure(double inRate, double passHz, double minOutRate);
    void reset();
    void process(const cf32* x, size_t n, std::vector<cf32>& out);   // appends
    double outRate() const { return out_; }
    int factor() const { return 1 << (int)st_.size(); }
private:
    struct Stage { std::vector<float> h; std::vector<cf32> hist; int ph = 0; };
    std::vector<Stage> st_;
    std::vector<cf32> a_, b_, ext_;
    double out_ = 0;
};

// Complex FIR (a band-pass made by shifting a low-pass), streaming
class ComplexFir {
public:
    void design(const std::vector<double>& lowpass, double centreHz, double rate);
    void reset();
    cf32 push(cf32 v);
    bool empty() const { return taps_.empty(); }
private:
    std::vector<cf32> taps_, hist_;
    int pos_ = 0;
};

// Real FIR with decimation (audio low-pass)
class RealFir {
public:
    void design(int n, double fc, int decim);   // fc in cycles per sample
    void reset();
    bool push(float x, float& y);
private:
    std::vector<float> h_, hist_;
    int pos_ = 0, d_ = 1, ph_ = 0;
};

// Kaiser low-pass in double, n taps, cut-off fc in cycles per sample (hfdig::lowpass)
std::vector<double> kaiserLowpass(int n, double fc, double beta);

}  // namespace iq
}  // namespace dect2
