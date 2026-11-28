// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: whole audio files into memory with miniaudio (WAV, FLAC, MP3), at their own rate and channel count (1 or 2).
// The signal workbench opens audio recordings through it (dect2::wb::gDecodeAudioFile).
#pragma once
#include <string>
#include <vector>

namespace sw {
bool decodeAudioFile(const std::string& path, std::vector<float>& data, int& channels, double& rate, std::string& err);
}
