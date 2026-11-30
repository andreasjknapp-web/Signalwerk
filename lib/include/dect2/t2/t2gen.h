// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: OnAir's DVB-T2 generator is not part of Signalwerk. dect2/source/source.h names its parameter block in the synthetic-signal
// settings (SynthConfig::tx), which no Signalwerk code fills: an empty stand-in.
#pragma once
namespace dect2 {
struct TxParams {};
}  // namespace dect2
