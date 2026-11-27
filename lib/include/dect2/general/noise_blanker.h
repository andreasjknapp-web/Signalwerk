// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Filter: the noise blanker of OnAir's general receiver (core/src/general/general_rx.cpp), taken out into its own class.
//
// Works on complex baseband (IQ) before the channel filter, where an impulse is still short: a sample whose power is more than
// thresholdDb above the running mean (0.1 s, impulses clipped out of it) is an impulse. It and the 3 samples before it are blanked,
// held for 4 samples, and the gap is closed with a straight line from the last good sample to the next good one.
#pragma once
#include "dect2/common/ring.h"
#include <cstdint>
#include <vector>

namespace dect2 {

class NoiseBlanker {
public:
    void setThresholdDb(double db) { thrDb_ = db; }   // 6 .. 30 dB above the mean; OnAir's default is 12
    double thresholdDb() const { return thrDb_; }
    void reset();
    void process(std::vector<cf32>& v, double rate);   // in place
    uint64_t blanked() const { return blanked_; }      // samples blanked since reset

private:
    double thrDb_ = 12;
    double mean_ = -1;
    int hold_ = 0;
    cf32 g1_{0, 0}, fill_{0, 0};
    uint64_t blanked_ = 0;
    long run_ = -1;
};

}  // namespace dect2
