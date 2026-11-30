// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: one HTTP(S) GET (Windows: WinHTTP; elsewhere: none, returns 0). For the map tiles and the list of public KiwiSDR receivers.
#pragma once
#include <string>
#include <vector>

namespace sw {
// the HTTP status (200 = body filled), 0 when there was no answer; at most maxBytes are read
int httpGet(const std::string& url, std::vector<unsigned char>& body, size_t maxBytes = 4u << 20, int timeoutMs = 8000);
}  // namespace sw
