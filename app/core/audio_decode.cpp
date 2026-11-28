// SPDX-License-Identifier: GPL-3.0-or-later
#include "core/audio_decode.h"
#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#endif
#include "miniaudio.h"
#include <algorithm>

namespace sw {

bool decodeAudioFile(const std::string& path, std::vector<float>& data, int& channels, double& rate, std::string& err) {
    ma_decoder d;
    ma_decoder_config c = ma_decoder_config_init(ma_format_f32, 0, 0);   // the file's own channels and rate
    ma_result r;
#ifdef _WIN32
    const int n = MultiByteToWideChar(CP_UTF8, 0, path.c_str(), -1, nullptr, 0);
    std::wstring w((size_t)std::max(0, n - 1), L'\0');
    MultiByteToWideChar(CP_UTF8, 0, path.c_str(), -1, w.data(), n);
    r = ma_decoder_init_file_w(w.c_str(), &c, &d);
#else
    r = ma_decoder_init_file(path.c_str(), &c, &d);
#endif
    if (r != MA_SUCCESS) { err = "not an audio file miniaudio can read (WAV, FLAC, MP3)"; return false; }
    const int chIn = (int)d.outputChannels;
    rate = (double)d.outputSampleRate;
    channels = chIn >= 2 ? 2 : 1;
    data.clear();
    std::vector<float> buf((size_t)4096 * (size_t)chIn);
    for (;;) {
        ma_uint64 got = 0;
        if (ma_decoder_read_pcm_frames(&d, buf.data(), 4096, &got) != MA_SUCCESS && got == 0) break;
        if (got == 0) break;
        for (ma_uint64 i = 0; i < got; i++)
            for (int k = 0; k < channels; k++) data.push_back(buf[(size_t)(i * (ma_uint64)chIn + (ma_uint64)k)]);
    }
    ma_decoder_uninit(&d);
    if (data.empty()) { err = "the file holds no audio"; return false; }
    return true;
}

}  // namespace sw
