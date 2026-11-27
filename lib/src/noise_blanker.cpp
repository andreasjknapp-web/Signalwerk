// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Filter: noise blanker from OnAir's general receiver (GeneralRx::Impl::blank), unchanged in behaviour.
#include "dect2/general/noise_blanker.h"
#include <algorithm>
#include <cmath>

namespace dect2 {

void NoiseBlanker::reset() { mean_ = -1; hold_ = 0; g1_ = fill_ = cf32(0, 0); blanked_ = 0; run_ = -1; }

void NoiseBlanker::process(std::vector<cf32>& v, double rate) {
    const double thr = std::pow(10.0, thrDb_ / 10.0), a = 1.0 / (0.1 * rate);
    run_ = hold_ > 0 ? 0 : -1;
    for (size_t i = 0; i < v.size(); i++) {
        const double p = std::norm(v[i]);
        if (mean_ < 0) mean_ = p;
        const bool imp = mean_ > 0 && p > thr * mean_;
        // the mean is fed with every sample clipped to the threshold: it follows a rising signal instead of taking it all for impulses
        mean_ += (std::min(p, thr * std::max(mean_, 1e-30)) - mean_) * a;
        if (mean_ <= 0) mean_ = p;
        if (imp) {
            if (hold_ == 0) {   // the samples before it go too (the channel filter rings ahead of an impulse as well)
                const size_t back = std::min<size_t>(i, 3);
                fill_ = i > back ? v[i - back - 1] : g1_;
                for (size_t k = i - back; k < i; k++) v[k] = fill_;
                run_ = (long)(i - back);
            }
            hold_ = 4;
        }
        if (hold_ > 0) {
            v[i] = fill_; hold_--; blanked_++;
        } else {
            if (run_ >= 0) {   // close the gap with a straight line from the last good sample to this one
                const long s = run_, len = (long)i - s;
                for (long k = 0; k < len; k++) v[(size_t)(s + k)] = fill_ + (v[i] - fill_) * (float)(k + 1) / (float)(len + 1);
                run_ = -1;
            }
            g1_ = v[i];
        }
    }
}

}  // namespace dect2
