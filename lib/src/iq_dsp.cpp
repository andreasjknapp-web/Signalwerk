// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors; Signalwerk changes 2026
#include "dect2/dsp/iq_dsp.h"
#include <algorithm>
#include <cmath>

namespace dect2 {
namespace iq {

static constexpr double kPi = 3.14159265358979323846;

static double i0(double x) {
    double s = 1, t = 1;
    for (int k = 1; k < 60; k++) { t *= (x / (2 * k)) * (x / (2 * k)); s += t; if (t < 1e-14 * s) break; }
    return s;
}

std::vector<float> lowpassTaps(double fpass, double fstop, double fs, double attenDb, int minTaps, int maxTaps) {
    fstop = std::min(fstop, fs * 0.5 * 0.999);
    const double fc = 0.5 * (fpass + fstop) / fs;
    const double df = std::max((fstop - fpass) / fs, 1e-4);
    int n = (int)std::ceil((attenDb - 7.95) / (14.36 * df)) + 1;
    n = std::min(maxTaps, std::max(minTaps, n)) | 1;
    const double beta = attenDb > 50 ? 0.1102 * (attenDb - 8.7) : 0.5842 * std::pow(attenDb - 21, 0.4) + 0.07886 * (attenDb - 21);
    std::vector<float> h((size_t)n);
    const int m = n / 2;
    double sum = 0;
    std::vector<double> hd((size_t)n);
    for (int i = 0; i < n; i++) {
        const double x = i - m;
        const double sinc = x == 0 ? 2 * fc : std::sin(2 * kPi * fc * x) / (kPi * x);
        const double r = x / (m + 0.5);
        hd[(size_t)i] = sinc * i0(beta * std::sqrt(std::max(0.0, 1 - r * r))) / i0(beta);
        sum += hd[(size_t)i];
    }
    for (int i = 0; i < n; i++) h[(size_t)i] = (float)(hd[(size_t)i] / sum);
    return h;
}

std::vector<double> kaiserLowpass(int n, double fc, double beta) {
    std::vector<double> h((size_t)n);
    const double c = (n - 1) * 0.5;
    double sum = 0;
    for (int k = 0; k < n; k++) {
        const double t = k - c;
        const double sinc = t == 0 ? 2 * fc : std::sin(2 * kPi * fc * t) / (kPi * t);
        const double r = c > 0 ? t / c : 0;
        h[(size_t)k] = sinc * i0(beta * std::sqrt(std::max(0.0, 1 - r * r))) / i0(beta);
        sum += h[(size_t)k];
    }
    for (auto& v : h) v /= sum;
    return h;
}

void Nco::set(double hz, double fs) {
    hz_ = hz;
    const double w = fs > 0 ? -2.0 * kPi * hz / fs : 0.0;
    step_ = std::complex<double>(std::cos(w), std::sin(w));
}

void Decimator::configure(double inRate, double passHz, double minOutRate) {
    st_.clear();
    double r = inRate;
    while (r / 2 >= minOutRate && r / 2 > 2.2 * passHz) {
        Stage s;
        s.h = lowpassTaps(passHz, r / 2 - passHz, r, 70, 9, 255);
        s.hist.assign(s.h.size() - 1, cf32(0, 0));
        st_.push_back(std::move(s));
        r /= 2;
    }
    out_ = r;
}

void Decimator::reset() {
    for (Stage& s : st_) { std::fill(s.hist.begin(), s.hist.end(), cf32(0, 0)); s.ph = 0; }
}

void Decimator::process(const cf32* x, size_t n, std::vector<cf32>& out) {
    if (st_.empty()) { out.insert(out.end(), x, x + n); return; }
    a_.assign(x, x + n);
    for (size_t si = 0; si < st_.size(); si++) {
        Stage& s = st_[si];
        const size_t T = s.h.size(), m = a_.size();
        const bool last = si + 1 == st_.size();
        std::vector<cf32>& dst = last ? out : b_;
        if (!last) b_.clear();
        ext_.resize(T - 1 + m);
        std::copy(s.hist.begin(), s.hist.end(), ext_.begin());
        std::copy(a_.begin(), a_.end(), ext_.begin() + (std::ptrdiff_t)(T - 1));
        const size_t first = s.ph == 0 ? 1 : 0;   // an output after every second input
        const size_t nOut = m > first ? (m - first + 1) / 2 : 0;
        const size_t base = dst.size();
        dst.resize(base + nOut);
        const float* h = s.h.data();
        size_t o = 0;
        for (; o + 4 <= nOut; o += 4) {
            const cf32* e = &ext_[first + 2 * o];
            float ar[4] = {0, 0, 0, 0}, ai[4] = {0, 0, 0, 0};
            for (size_t k = 0; k < T; k++) {
                const float hk = h[k];
                for (int q = 0; q < 4; q++) { ar[q] += hk * e[k + (size_t)(2 * q)].real(); ai[q] += hk * e[k + (size_t)(2 * q)].imag(); }
            }
            for (int q = 0; q < 4; q++) dst[base + o + (size_t)q] = cf32(ar[q], ai[q]);
        }
        for (; o < nOut; o++) {
            const cf32* e = &ext_[first + 2 * o];
            float ar = 0, ai = 0;
            for (size_t k = 0; k < T; k++) { ar += h[k] * e[k].real(); ai += h[k] * e[k].imag(); }
            dst[base + o] = cf32(ar, ai);
        }
        std::copy(ext_.end() - (std::ptrdiff_t)(T - 1), ext_.end(), s.hist.begin());
        s.ph = (int)((s.ph + m) & 1);
        if (!last) a_.swap(b_);
    }
}

void ComplexFir::design(const std::vector<double>& lp, double centreHz, double rate) {
    const int T = (int)lp.size();
    const double w0 = 2 * kPi * centreHz / rate, c = (T - 1) * 0.5;
    taps_.assign((size_t)T, cf32(0, 0));
    for (int k = 0; k < T; k++)
        taps_[(size_t)(T - 1 - k)] = cf32((float)(lp[(size_t)k] * std::cos(w0 * (k - c))), (float)(lp[(size_t)k] * std::sin(w0 * (k - c))));
    hist_.assign(2 * (size_t)T, cf32(0, 0));
    pos_ = 0;
}

void ComplexFir::reset() { std::fill(hist_.begin(), hist_.end(), cf32(0, 0)); pos_ = 0; }

cf32 ComplexFir::push(cf32 v) {
    const int T = (int)taps_.size();
    if (T == 0) return v;
    hist_[(size_t)pos_] = v; hist_[(size_t)(pos_ + T)] = v;
    if (++pos_ >= T) pos_ = 0;
    const cf32* w = &hist_[(size_t)pos_];
    float ar = 0, ai = 0;
    for (int k = 0; k < T; k++) {
        const cf32 h = taps_[(size_t)k], s = w[k];
        ar += h.real() * s.real() - h.imag() * s.imag();
        ai += h.real() * s.imag() + h.imag() * s.real();
    }
    return cf32(ar, ai);
}

void RealFir::design(int n, double fc, int decim) {
    const auto h = kaiserLowpass(n, fc, 7.0);
    h_.resize(h.size());
    for (size_t i = 0; i < h.size(); i++) h_[i] = (float)h[h.size() - 1 - i];   // reversed: the history runs oldest first
    d_ = std::max(1, decim);
    hist_.assign(2 * h_.size(), 0.f);
    pos_ = 0; ph_ = 0;
}

void RealFir::reset() { std::fill(hist_.begin(), hist_.end(), 0.f); pos_ = 0; ph_ = 0; }

bool RealFir::push(float x, float& y) {
    const int T = (int)h_.size();
    if (T == 0) { y = x; return true; }
    hist_[(size_t)pos_] = x; hist_[(size_t)(pos_ + T)] = x;
    if (++pos_ >= T) pos_ = 0;
    if (++ph_ < d_) return false;
    ph_ = 0;
    const float* w = &hist_[(size_t)pos_];
    float s = 0;
    for (int k = 0; k < T; k++) s += h_[(size_t)k] * w[k];
    y = s;
    return true;
}

}  // namespace iq
}  // namespace dect2
