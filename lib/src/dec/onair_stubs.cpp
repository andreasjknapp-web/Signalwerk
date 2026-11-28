// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: what OnAir's decoders call outside themselves and Signalwerk does differently.
//  - AudioOut: the decoders' own sound output (CW sidetone, PSK listen). Signalwerk's decoder modules run them silent; this is a mute stand-in.
//  - PskReporter: the upload of heard stations to pskreporter.info. Not taken over (no network in Signalwerk's decoders yet).
//  - diag: OnAir's diagnostics log. The lines are dropped.
//  - files_proto container functions: OnAir's results files (save / load of decoded text). Signalwerk saves its own way.
#include "dect2/audio/audioout.h"
#include "dect2/common/diag.h"
#include "dect2/files/files_proto.h"
#include "dect2/net/pskreporter.h"
#include <chrono>
#include <cstring>

namespace dect2 {

struct AudioOut::Impl {};
AudioOut::AudioOut() = default;
AudioOut::~AudioOut() = default;
std::vector<std::string> AudioOut::devices() { return {}; }
void AudioOut::setDefaultDevice(const std::string&) {}
std::string AudioOut::defaultDevice() { return {}; }
int AudioOut::msSinceModeWrite() { return 1 << 30; }
bool AudioOut::start(int sampleRate, int channels) { rate_ = sampleRate; ch_ = channels; running_ = false; return false; }
void AudioOut::stop() {}
int AudioOut::deviceChannels(const std::string&) { return 2; }
int AudioOut::write(const float*, int frames) { return frames; }
bool AudioOut::startBitstream(int, int, int, const std::string&, std::string* err) { if (err) *err = "nicht verfügbar"; return false; }
int AudioOut::writeIec(const int16_t*, int frames) { return frames; }
void AudioOut::flush() {}
int AudioOut::bufferedFrames() const { return 0; }
uint64_t AudioOut::writtenFrames() const { return 0; }
uint64_t AudioOut::playedFrames() const { return 0; }
void AudioOut::setVolume(float) {}
void AudioOut::setMuted(bool) {}
bool AudioOut::playing() const { return false; }
void AudioOut::setStartThreshold(int) {}
void AudioOut::bitstreamStop(Impl*) {}

struct PskReporter::Impl {};
PskReporter::PskReporter() = default;
PskReporter::~PskReporter() = default;
PskReporter& PskReporter::get() { static PskReporter r; return r; }
void PskReporter::spot(const char*, double, float, const std::string&, const std::string&, double) {}
namespace pskr {
bool sendsInText(const std::string& text, const std::string& call) {   // OnAir net/pskreporter.cpp
    const std::string k = "DE " + call;
    for (size_t p = text.find(k); p != std::string::npos; p = text.find(k, p + 1)) {
        const size_t e = p + k.size();
        if ((p == 0 || text[p - 1] == ' ' || text[p - 1] == '\n') && (e == text.size() || text[e] == ' ' || text[e] == '\n' || text[e] == '\r')) return true;
    }
    return false;
}
}

namespace diag {
std::atomic<bool>& debugFlag() { static std::atomic<bool> f{false}; return f; }
void emit(Level, int, const char*, ...) {}
bool due(std::atomic<int64_t>& last, double seconds) {
    const int64_t now = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now().time_since_epoch()).count();
    int64_t l = last.load();
    if (now - l < (int64_t)(seconds * 1000)) return false;
    return last.compare_exchange_strong(l, now);
}
}

namespace filesp {
uint64_t signatureHash(const std::string& s) { uint64_t h = 1469598103934665603ull; for (unsigned char c : s) { h ^= c; h *= 1099511628211ull; } return h ^ 0x5357u; }
std::string containerHeader(uint64_t hash) { std::string h(16, '\0'); std::memcpy(&h[0], "SWRES001", 8); std::memcpy(&h[8], &hash, 8); return h; }
size_t containerCheck(const std::string& blob, uint64_t hash) { return blob.size() >= 16 && blob.compare(0, 8, "SWRES001") == 0 && std::memcmp(&blob[8], &hash, 8) == 0 ? 16 : 0; }
}

}  // namespace dect2
