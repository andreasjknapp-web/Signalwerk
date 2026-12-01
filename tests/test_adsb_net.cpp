// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: ADS-B from a receiver on the network (a Raspberry Pi with readsb): a local server sends Beast frames, the receiver
// takes them without any IQ (its clock follows the computer), the aircraft appears with callsign, position and the Beast signal level.
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
typedef SOCKET sock_t;
#define CLOSE closesocket
#else
#include <csignal>
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
typedef int sock_t;
#define CLOSE ::close
#endif
#include "dect2/adsb/adsb_encode.h"
#include "dect2/adsb/adsb_rx.h"
#include "dect2/adsb/adsb_tel.h"
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <thread>
#include <vector>

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)

static void beast(std::vector<uint8_t>& out, const dect2::adsb::Frame& f, uint8_t signal) {
    std::vector<uint8_t> body = {0, 0, 0, 0, 0, 1, signal};
    body.insert(body.end(), f.b, f.b + f.bits / 8);
    out.push_back(0x1a);
    out.push_back(f.bits == 112 ? '3' : '2');
    for (uint8_t b : body) { out.push_back(b); if (b == 0x1a) out.push_back(0x1a); }
}

int main() {
#ifdef _WIN32
    WSADATA w; WSAStartup(MAKEWORD(2, 2), &w);
#else
    std::signal(SIGPIPE, SIG_IGN);   // the receiver hangs up while the test server still sends
#endif
    sock_t ls = socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in a{}; a.sin_family = AF_INET; a.sin_addr.s_addr = htonl(INADDR_LOOPBACK); a.sin_port = 0;
    int one = 1; setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, (const char*)&one, sizeof one);
    CHECK(bind(ls, (sockaddr*)&a, sizeof a) == 0 && listen(ls, 1) == 0, "listen");
    socklen_t al = sizeof a; getsockname(ls, (sockaddr*)&a, &al);
    const int port = ntohs(a.sin_port);
    std::atomic<bool> stop{false};
    std::thread server([&] {
        sock_t c = accept(ls, nullptr, nullptr);
        const uint32_t icao = 0x3C6586;
        const uint8_t sig = 64;   // 64/255: -12 dBFS
        for (int i = 0; i < 40 && !stop.load(); i++) {
            std::vector<uint8_t> buf;
            beast(buf, dect2::adsb::encodeIdentification(icao, 5, 4, 3, "DLH4AB"), sig);
            beast(buf, dect2::adsb::encodeAirbornePosition(icao, 5, 11, 36000, false, i % 2 == 1, 50.10, 8.60), sig);
            beast(buf, dect2::adsb::encodeVelocity(icao, 5, 450, 90, 0, false, 0), sig);
            send(c, (const char*)buf.data(), (int)buf.size(), 0);
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        CLOSE(c);
    });
    dect2::AdsbReceiver rx;
    rx.setReference(50.03, 8.57);
    rx.setExternalSources({"127.0.0.1:" + std::to_string(port)}, false);
    dect2::AdsbTelemetry t;
    uint64_t seq = 0;
    bool found = false;
    for (int i = 0; i < 25; i++) {   // 2.5 s
        rx.idleTick();
        if (rx.telemetry(t, seq)) {
            seq = t.seq;
            for (const auto& ac : t.aircraft)
                if (ac.icao == 0x3C6586 && ac.callsign == "DLH4AB" && ac.hasPos) {
                    found = true;
                    CHECK(std::fabs(ac.lat - 50.10) < 0.01 && std::fabs(ac.lon - 8.60) < 0.01, "position %.3f %.3f", ac.lat, ac.lon);
                    CHECK(ac.altFt == 36000, "altitude %d", ac.altFt);
                    CHECK(ac.levelDbfs > -13 && ac.levelDbfs < -11, "Beast level %.1f dBFS", ac.levelDbfs);
                }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    CHECK(found, "aircraft from the network did not show (%zu aircraft)", t.aircraft.size());
    CHECK(t.sources.size() == 2 && t.sources[1].state == 1 && t.sources[1].msgs > 10, "source state %zu", t.sources.size());
    CHECK(t.timeSec > 1.0, "the clock runs without IQ: %.2f", t.timeSec);
    // a host on the internet is refused unless allowed
    rx.setExternalSources({"8.8.8.8:30005"}, false);
    std::this_thread::sleep_for(std::chrono::milliseconds(300));
    rx.idleTick();
    rx.telemetry(t, 0);
    CHECK(t.sources.size() == 2 && !t.sources[1].error.empty(), "non-LAN refused");
    rx.setExternalSources({}, false);
    stop = true;
    server.join();
    CLOSE(ls);
    std::printf(fails ? "test_adsb_net: %d FAIL\n" : "test_adsb_net: ok\n", fails);
    return fails ? 1 : 0;
}
