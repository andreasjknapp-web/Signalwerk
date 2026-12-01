// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk stage 8: the rigctl server. Commands straight (handle) and over a real TCP connection as WSJT-X would send them,
// with the set commands carried out on the "UI thread" (service()).
#include "core/rigctl.h"
#include "modules/modules.h"
#include "core/rack.h"
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstring>
#include <string>
#include <thread>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
typedef SOCKET sock_t;
#define CLOSE closesocket
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
typedef int sock_t;
#define CLOSE ::close
#endif

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)
using namespace sw;

static std::string ask(sock_t s, const std::string& cmd, int lines) {
    send(s, cmd.data(), (int)cmd.size(), 0);
    std::string got;
    char b[4096];
    auto until = std::chrono::steady_clock::now() + std::chrono::seconds(3);
    while (std::chrono::steady_clock::now() < until) {
        int nl = 0; for (char c : got) nl += c == '\n';
        if (nl >= lines) break;
        const int n = recv(s, b, sizeof b, 0);
        if (n <= 0) break;
        got.append(b, (size_t)n);
    }
    return got;
}

int main(int argc, char** argv) {
    Module* rx = makeReceiver();
    receiverSetForTest(rx, 1, 14074000);   // USB, 20 m FT8
    RigTarget* t = dynamic_cast<RigTarget*>(rx);
    CHECK(t, "receiver is no rig target");
    rigctl::setTarget(t, "Empfänger");
    // "--halten 45321 20": a real server for 20 s for other test programs (tools/funkbude: SW_RIGCTL_PORT=45321 python -m unittest ...)
    if (argc > 3 && std::string(argv[1]) == "--halten") {
        std::string err;
        if (!rigctl::start(std::atoi(argv[2]), false, &err)) { std::printf("%s\n", err.c_str()); return 1; }
        const auto until = std::chrono::steady_clock::now() + std::chrono::seconds(std::atoi(argv[3]));
        while (std::chrono::steady_clock::now() < until) { rigctl::service(); std::this_thread::sleep_for(std::chrono::milliseconds(5)); }
        rigctl::stop();
        return 0;
    }

    // straight
    CHECK(rigctl::handle("f") == "14074000\n", "f: %s", rigctl::handle("f").c_str());
    CHECK(rigctl::handle("m") == "USB\n2700\n", "m: %s", rigctl::handle("m").c_str());
    CHECK(rigctl::handle("F 7074000") == "RPRT 0\n", "F");
    CHECK(rigctl::handle("f") == "7074000\n", "f after F: %s", rigctl::handle("f").c_str());
    CHECK(rigctl::handle("M LSB 2700") == "RPRT 0\n", "M");
    CHECK(rigctl::handle("m") == "LSB\n2700\n", "m after M: %s", rigctl::handle("m").c_str());
    CHECK(rigctl::handle("M PKTUSB 3000") == "RPRT 0\n" && rigctl::handle("m") == "USB\n3000\n", "PKTUSB");
    CHECK(rigctl::handle("M XYZ 0") == "RPRT -1\n", "bad mode");
    CHECK(rigctl::handle("t") == "0\n" && rigctl::handle("T 1") == "RPRT 0\n" && rigctl::handle("t") == "0\n", "ptt stays off");
    CHECK(rigctl::handle("v") == "VFOA\n", "v");
    CHECK(rigctl::handle("\\chk_vfo") == "0\n", "chk_vfo");
    CHECK(rigctl::handle("\\get_powerstat") == "1\n", "powerstat");
    CHECK(rigctl::handle("\\nonsense") == "RPRT -11\n", "unknown");
    CHECK(rigctl::handle("F abc") == "RPRT -1\n", "bad freq");
    const std::string ds = rigctl::handle("\\dump_state");
    int dsl = 0; for (char c : ds) dsl += c == '\n';
    CHECK(ds.rfind("0\n2\n2\n", 0) == 0 && dsl > 20, "dump_state (%d lines)", dsl);
    rigctl::setTarget(nullptr, "");
    CHECK(rigctl::handle("f") == "RPRT -11\n", "no target");
    rigctl::setTarget(t, "Empfänger");

    // over TCP (port 45320, so a running rigctld does not disturb)
    std::string err;
    CHECK(rigctl::start(45320, false, &err), "start: %s", err.c_str());
    std::string err2;
    // the same port twice: an error, not a crash (in a second server we cannot make, so try a raw bind)
    std::atomic<bool> stopUi{false};
    std::thread uiThread([&] { while (!stopUi.load()) { rigctl::service(); std::this_thread::sleep_for(std::chrono::milliseconds(5)); } });
    sock_t s = socket(AF_INET, SOCK_STREAM, 0);
    sockaddr_in a{}; a.sin_family = AF_INET; a.sin_port = htons(45320); a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    CHECK(connect(s, (sockaddr*)&a, sizeof a) == 0, "connect");
    CHECK(ask(s, "F 14074000\n", 1) == "RPRT 0\n", "tcp F");
    CHECK(ask(s, "f\n", 1) == "14074000\n", "tcp f");
    CHECK(ask(s, "M USB 2400\n", 1) == "RPRT 0\n", "tcp M");
    CHECK(ask(s, "m\n", 2) == "USB\n2400\n", "tcp m");
    // WSJT-X style: several commands in one packet
    CHECK(ask(s, "f\nv\n", 2) == "14074000\nVFOA\n", "two in one");
    const std::string ds2 = ask(s, "\\dump_state\n", dsl);
    CHECK(ds2 == ds, "tcp dump_state");
    CHECK(rigctl::clients() == 1, "clients %d", rigctl::clients());
    CHECK(rigctl::lastCommand() == "\\dump_state", "last %s", rigctl::lastCommand().c_str());
    ask(s, "q\n", 0);
    CLOSE(s);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    CHECK(rigctl::clients() == 0, "client gone %d", rigctl::clients());
    // port taken
    sock_t b2 = socket(AF_INET, SOCK_STREAM, 0);
    CHECK(bind(b2, (sockaddr*)&a, sizeof a) != 0, "port should be taken");
    CLOSE(b2);
    rigctl::stop();
    stopUi.store(true);
    uiThread.join();
    CHECK(!rigctl::running(), "stopped");
    // after stop the port is free again: restart works
    CHECK(rigctl::start(45320, false, &err2), "restart: %s", err2.c_str());
    rigctl::stop();
    delete rx;
    std::printf(fails ? "test_rigctl: %d FAIL\n" : "test_rigctl: ok\n", fails);
    return fails ? 1 : 0;
}
