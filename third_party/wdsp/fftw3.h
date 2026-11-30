// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: the part of the FFTW 3 single-precision interface that WDSP's spectral noise reduction (EMNR) uses, on a small FFT of our own,
// so the Windows build needs no FFTW library. Plans of any length: radix 2 when the length is a power of two (EMNR: 4096), otherwise a
// plain DFT. fftwf_plan_dft_1d is offered too (the other WDSP headers name it) and works the same way. Unnormalised, as FFTW: a forward
// transform followed by a backward one gives n times the input.
#pragma once
#include <cmath>
#include <complex>
#include <vector>

typedef float fftwf_complex[2];
#define FFTW_FORWARD (-1)
#define FFTW_BACKWARD (+1)
#define FFTW_ESTIMATE (1U << 6)
#define FFTW_MEASURE (0U)
#define FFTW_PATIENT (1U << 5)

struct fftwf_plan_s {
    enum Kind { C2C, R2C, C2R } kind;
    int n = 0, sign = -1;
    float* rin = nullptr;              // R2C input
    fftwf_complex* cin = nullptr;      // C2C / C2R input
    float* rout = nullptr;             // C2R output
    fftwf_complex* cout = nullptr;     // C2C / R2C output
    std::vector<std::complex<double>> buf, tw;
};
typedef fftwf_plan_s* fftwf_plan;

namespace sw_fftw {
inline bool pow2(int n) { return n > 0 && (n & (n - 1)) == 0; }
inline void prepare(fftwf_plan p) {
    p->buf.assign((size_t)p->n, {0, 0});
    p->tw.resize((size_t)p->n);
    const double s = p->sign < 0 ? -1.0 : 1.0;
    for (int k = 0; k < p->n; k++) p->tw[(size_t)k] = std::polar(1.0, s * 2 * M_PI * k / p->n);
}
// in place over p->buf
inline void transform(fftwf_plan p) {
    const int n = p->n;
    auto& a = p->buf;
    if (pow2(n)) {
        for (int i = 1, j = 0; i < n; i++) {
            int bit = n >> 1;
            for (; j & bit; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) std::swap(a[(size_t)i], a[(size_t)j]);
        }
        for (int len = 2; len <= n; len <<= 1) {
            const int step = n / len;
            for (int i = 0; i < n; i += len)
                for (int k = 0; k < len / 2; k++) {
                    const std::complex<double> u = a[(size_t)(i + k)], v = a[(size_t)(i + k + len / 2)] * p->tw[(size_t)(k * step)];
                    a[(size_t)(i + k)] = u + v;
                    a[(size_t)(i + k + len / 2)] = u - v;
                }
        }
        return;
    }
    std::vector<std::complex<double>> o((size_t)n);
    for (int k = 0; k < n; k++) {
        std::complex<double> s = 0;
        for (int t = 0; t < n; t++) s += a[(size_t)t] * p->tw[(size_t)(((long long)k * t) % n)];
        o[(size_t)k] = s;
    }
    a.swap(o);
}
}  // namespace sw_fftw

inline fftwf_plan fftwf_plan_dft_1d(int n, fftwf_complex* in, fftwf_complex* out, int sign, unsigned) {
    auto* p = new fftwf_plan_s{fftwf_plan_s::C2C};
    p->n = n; p->sign = sign; p->cin = in; p->cout = out;
    sw_fftw::prepare(p);
    return p;
}
inline fftwf_plan fftwf_plan_dft_r2c_1d(int n, float* in, fftwf_complex* out, unsigned) {
    auto* p = new fftwf_plan_s{fftwf_plan_s::R2C};
    p->n = n; p->sign = FFTW_FORWARD; p->rin = in; p->cout = out;
    sw_fftw::prepare(p);
    return p;
}
inline fftwf_plan fftwf_plan_dft_c2r_1d(int n, fftwf_complex* in, float* out, unsigned) {
    auto* p = new fftwf_plan_s{fftwf_plan_s::C2R};
    p->n = n; p->sign = FFTW_BACKWARD; p->cin = in; p->rout = out;
    sw_fftw::prepare(p);
    return p;
}
inline void fftwf_execute(const fftwf_plan p) {
    const int n = p->n;
    auto& a = p->buf;
    switch (p->kind) {
    case fftwf_plan_s::C2C:
        for (int i = 0; i < n; i++) a[(size_t)i] = {p->cin[i][0], p->cin[i][1]};
        sw_fftw::transform(p);
        for (int i = 0; i < n; i++) { p->cout[i][0] = (float)a[(size_t)i].real(); p->cout[i][1] = (float)a[(size_t)i].imag(); }
        break;
    case fftwf_plan_s::R2C:   // n real in, n/2+1 complex out
        for (int i = 0; i < n; i++) a[(size_t)i] = {p->rin[i], 0};
        sw_fftw::transform(p);
        for (int i = 0; i <= n / 2; i++) { p->cout[i][0] = (float)a[(size_t)i].real(); p->cout[i][1] = (float)a[(size_t)i].imag(); }
        break;
    case fftwf_plan_s::C2R:   // n/2+1 complex in (Hermitian), n real out
        for (int i = 0; i <= n / 2; i++) a[(size_t)i] = {p->cin[i][0], p->cin[i][1]};
        for (int i = n / 2 + 1; i < n; i++) a[(size_t)i] = std::conj(a[(size_t)(n - i)]);
        sw_fftw::transform(p);
        for (int i = 0; i < n; i++) p->rout[i] = (float)a[(size_t)i].real();
        break;
    }
}
inline void fftwf_destroy_plan(fftwf_plan p) { delete p; }
