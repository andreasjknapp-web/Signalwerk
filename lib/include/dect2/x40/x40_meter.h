// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Kristijonas Adomaitis and OnAir contributors
// Signalwerk: the public part of OnAir's x40 decoder interface (taken out of core/src/x40/x40_int.h), for the measuring modules.
// A decoder is fed complex baseband at the rate given to configure(); it reports readings through fill() and rows through its Sink.
#pragma once
#include "dect2/common/ring.h"
#include "dect2/x40/x40_tel.h"
#include <cstddef>
#include <memory>
#include <string>

namespace dect2::x40 {

// What a decoder reports to the receiver
struct Sink {
    virtual ~Sink() = default;
    virtual void row(const char* kind, const std::string& id, const std::string& text, float levelDb) = 0;
    virtual void good(float snrDb = 0, double cfoHz = 0) = 0;
    virtual void bad() = 0;
    virtual void energy() = 0;               // something is on the channel
    virtual double now() const = 0;
};

class Decoder {
public:
    virtual ~Decoder() = default;
    virtual bool configure(double fs) = 0;
    virtual void reset() = 0;
    virtual void feed(const cf32* x, size_t n) = 0;
    virtual void fill(X40Telemetry& t) const = 0;      // headline and facts
    virtual void setCenterHz(double) {}
    void attach(Sink* s) { out = s; }
protected:
    Sink* out = nullptr;
};

// The three meters Signalwerk uses (Signalwerk: their readouts translated to German, see CHANGES.md)
std::unique_ptr<Decoder> makeCwKeying();
// minBaud / blockSec: OnAir's analyser looks for 100 Bd and up in 2 s blocks (RF use); for audio (RTTY 45 Bd) Signalwerk passes 30 Bd and 8 s.
std::unique_ptr<Decoder> makeFskAnalyser(double minBaud = 100, double blockSec = 2.0);
// audioInput: Signalwerk feeds demodulated audio (real part of x, full scale 1.0) instead of FM-demodulating complex baseband;
// the "peak deviation" is then the peak audio level.
std::unique_ptr<Decoder> makeAfsk(bool audioInput = false);

}  // namespace dect2::x40
