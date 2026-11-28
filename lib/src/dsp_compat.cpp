// SPDX-License-Identifier: GPL-3.0-or-later
// Filter: portable implementation of the one kernel of OnAir's dsp_compat.h the extracted filters use (fftSplit).
// Radix-2 decimation in time on split arrays, twiddles cached per size. Forward exp(-j), inverse exp(+j), not normalised.
#include "dect2/dsp/dsp_compat.h"
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <utility>
#include <vector>

namespace dect2 {
namespace {
struct Plan {
    int n;
    std::vector<uint32_t> rev;
    std::vector<float> wr, wi;
    explicit Plan(int log2n) : n(1 << log2n), rev((size_t)n), wr((size_t)n / 2), wi((size_t)n / 2) {
        for (int i = 0; i < n; i++) {
            uint32_t r = 0;
            for (int b = 0; b < log2n; b++) if (i & (1 << b)) r |= 1u << (log2n - 1 - b);
            rev[(size_t)i] = r;
        }
        for (int k = 0; k < n / 2; k++) {
            const double a = -2.0 * 3.14159265358979323846 * k / n;
            wr[(size_t)k] = (float)std::cos(a); wi[(size_t)k] = (float)std::sin(a);
        }
    }
};
const Plan& plan(int log2n) {
    static std::unique_ptr<Plan> plans[31];
    static std::mutex mu;
    std::lock_guard<std::mutex> lk(mu);
    if (!plans[log2n]) plans[log2n] = std::make_unique<Plan>(log2n);
    return *plans[log2n];
}
void forward(float* re, float* im, int log2n) {
    const Plan& p = plan(log2n);
    const int n = p.n;
    for (int i = 0; i < n; i++) {
        const int j = (int)p.rev[(size_t)i];
        if (j > i) { std::swap(re[i], re[j]); std::swap(im[i], im[j]); }
    }
    for (int len = 2; len <= n; len <<= 1) {
        const int half = len / 2, step = n / len;
        for (int s = 0; s < n; s += len)
            for (int k = 0; k < half; k++) {
                const float cr = p.wr[(size_t)(k * step)], ci = p.wi[(size_t)(k * step)];
                const int a = s + k, b = a + half;
                const float tr = re[b] * cr - im[b] * ci, ti = re[b] * ci + im[b] * cr;
                re[b] = re[a] - tr; im[b] = im[a] - ti; re[a] += tr; im[a] += ti;
            }
    }
}
}  // namespace

void fftSplit(float* re, float* im, int log2n, bool inverse) {
    if (log2n < 1) return;
    if (inverse) forward(im, re, log2n);   // ifft(x) = swap(fft(swap(x))), unnormalised
    else forward(re, im, log2n);
}

}  // namespace dect2

namespace dect2 {
// OnAir's portable desamp (vDSP_desamp): c[i] = sum_k f[k] * a[i * decim + k], for the workbench's band extractor
void desamp(const float* a, int decim, const float* f, float* c, int n, int p) {
    for (int i = 0; i < n; i++) {
        float acc[8] = {0, 0, 0, 0, 0, 0, 0, 0};
        const float* x = a + (size_t)i * decim;
        int k = 0;
        for (; k + 8 <= p; k += 8) for (int l = 0; l < 8; l++) acc[l] += f[k + l] * x[k + l];
        float s = ((acc[0] + acc[4]) + (acc[1] + acc[5])) + ((acc[2] + acc[6]) + (acc[3] + acc[7]));
        for (; k < p; k++) s += f[k] * x[k];
        c[i] = s;
    }
}
}  // namespace dect2
