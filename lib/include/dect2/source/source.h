// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: the part of OnAir's source.h that the IQ file reader and the signal workbench use (sample formats and name guessing).
#pragma once
#include <string>

namespace dect2 {

// OnAir's test-signal settings, only the part the HF decoders' test generators read (modeOpt / modeVal)
struct SynthConfig {
    double snrDb = 30, cfoHz = 0, sroPpm = 0, pace = 1.0;
    int mode = 0;
    int modeOpt[12] = {};
    double modeVal[4] = {};
};

enum class FileFormat { CS8, CU8, CF32, CI16, CU16 };   // CI16 / CU16 come from SigMF and WAV files only
// By the extension (.cu8, .cs8, .cf32 / .fc32 / .raw32, .ci16 / .cs16, .cu16); CU8 when it does not say
FileFormat guessFormat(const std::string& path);
// Sample rate in Hz from a file name such as "capture_2.048Msps.cu8", "x_250ksps.cs16" or "x_2048000sps.cf32"; 0 when the name does not say
double guessSampleRate(const std::string& path);
// Centre frequency from a file name: SDR# / HDSDR / SDR++ style "..._145000000Hz_...", "_7100kHz_", "_100.5MHz"; 0 when there is none
double guessCenterHz(const std::string& path);

}  // namespace dect2
