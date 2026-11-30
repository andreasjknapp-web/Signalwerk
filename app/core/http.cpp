// SPDX-License-Identifier: GPL-3.0-or-later
#include "core/http.h"
#include <cstring>
#include <mutex>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#include <winhttp.h>
#endif

namespace sw {

#ifdef _WIN32
int httpGet(const std::string& url, std::vector<unsigned char>& body, size_t maxBytes, int timeoutMs) {
    static const char* const kUserAgent = "Signalwerk/1.0 (+https://github.com/andreasjknapp-web/Signalwerk)";
    static HINTERNET session = nullptr;
    static std::once_flag once;
    std::call_once(once, [] {
        std::wstring ua(kUserAgent, kUserAgent + std::strlen(kUserAgent));
        session = WinHttpOpen(ua.c_str(), WINHTTP_ACCESS_TYPE_AUTOMATIC_PROXY, WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0);
    });
    if (!session) return 0;
    std::wstring wurl(url.begin(), url.end());
    URL_COMPONENTS uc{};
    uc.dwStructSize = sizeof uc;
    wchar_t host[256] = {0}, path[2048] = {0};
    uc.lpszHostName = host; uc.dwHostNameLength = 255;
    uc.lpszUrlPath = path; uc.dwUrlPathLength = 2047;
    if (!WinHttpCrackUrl(wurl.c_str(), 0, 0, &uc)) return 0;
    WinHttpSetTimeouts(session, timeoutMs, timeoutMs, timeoutMs, timeoutMs);
    int status = 0;
    HINTERNET con = WinHttpConnect(session, host, uc.nPort, 0);
    if (!con) return 0;
    HINTERNET req = WinHttpOpenRequest(con, L"GET", path, nullptr, WINHTTP_NO_REFERER, WINHTTP_DEFAULT_ACCEPT_TYPES, uc.nScheme == INTERNET_SCHEME_HTTPS ? WINHTTP_FLAG_SECURE : 0);
    if (req && WinHttpSendRequest(req, WINHTTP_NO_ADDITIONAL_HEADERS, 0, WINHTTP_NO_REQUEST_DATA, 0, 0, 0) && WinHttpReceiveResponse(req, nullptr)) {
        DWORD st = 0, len = sizeof st;
        WinHttpQueryHeaders(req, WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER, WINHTTP_HEADER_NAME_BY_INDEX, &st, &len, WINHTTP_NO_HEADER_INDEX);
        status = (int)st;
        if (status == 200) {
            for (;;) {
                DWORD avail = 0;
                if (!WinHttpQueryDataAvailable(req, &avail) || avail == 0) break;
                const size_t at = body.size();
                body.resize(at + avail);
                DWORD got = 0;
                if (!WinHttpReadData(req, body.data() + at, avail, &got)) { status = 0; break; }
                body.resize(at + got);
                if (body.size() > maxBytes) { status = 0; break; }
            }
        }
    }
    if (req) WinHttpCloseHandle(req);
    WinHttpCloseHandle(con);
    return status;
}
#else
int httpGet(const std::string&, std::vector<unsigned char>&, size_t, int) { return 0; }
#endif

}  // namespace sw
