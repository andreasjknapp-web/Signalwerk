// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: small helpers the decoder modules share (files in the documents folder, time stamps).
#pragma once
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <filesystem>
#include <string>

namespace sw {
inline namespace decutil {
namespace fs = std::filesystem;
inline fs::path utf8Path(const std::string& s) { return fs::path(std::u8string(s.begin(), s.end())); }
inline std::string pathUtf8(const fs::path& p) { const auto u = p.u8string(); return std::string(u.begin(), u.end()); }
inline FILE* openUtf8(const std::string& path, const char* mode) {
#ifdef _WIN32
    std::wstring m(mode, mode + std::strlen(mode));
    return _wfopen(utf8Path(path).wstring().c_str(), m.c_str());
#else
    return std::fopen(path.c_str(), mode);
#endif
}
inline std::string docsDir(const char* sub) {
    fs::path d;
#ifdef _WIN32
    if (const char* up = std::getenv("USERPROFILE")) d = fs::path(up) / "Documents" / "Signalwerk" / sub;
#else
    if (const char* h = std::getenv("HOME")) d = fs::path(h) / "Signalwerk" / sub;
#endif
    if (d.empty()) d = fs::current_path() / sub;
    return pathUtf8(d);
}
inline std::string stamp(const char* fmt = "%Y-%m-%d_%H%M%S") {
    char t[40]; const std::time_t now = std::time(nullptr); std::tm tmv{};
#ifdef _WIN32
    localtime_s(&tmv, &now);
#else
    localtime_r(&now, &tmv);
#endif
    std::strftime(t, sizeof t, fmt, &tmv);
    return t;
}
// writes text to Dokumente\Signalwerk\Decoder\<tag>_<time>.<ext>; returns what to show ("gespeichert: ..." or the problem)
inline std::string saveDecoderText(const std::string& text, const char* tag, const char* ext = "txt") {
    if (text.empty()) return "nichts zu speichern";
    std::error_code ec;
    const std::string dir = docsDir("Decoder");
    fs::create_directories(utf8Path(dir), ec);
    const std::string p = pathUtf8(utf8Path(dir) / (std::string(tag) + "_" + stamp() + "." + ext));
    FILE* f = openUtf8(p, "wb");
    if (!f) return "konnte nicht speichern: " + p;
    std::fwrite(text.data(), 1, text.size(), f);
    std::fclose(f);
    return "gespeichert: " + p;
}
}  // namespace decutil
}  // namespace sw
