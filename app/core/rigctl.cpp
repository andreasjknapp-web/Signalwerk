// SPDX-License-Identifier: GPL-3.0-or-later
#include "core/rigctl.h"
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <future>
#include <mutex>
#include <thread>
#include <vector>
#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <winsock2.h>
#include <ws2tcpip.h>
typedef SOCKET sock_t;
static const sock_t kBad = INVALID_SOCKET;
static void closeSock(sock_t s) { closesocket(s); }
#else
#include <arpa/inet.h>
#include <netinet/tcp.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
typedef int sock_t;
static const sock_t kBad = -1;
static void closeSock(sock_t s) { ::close(s); }
#endif

namespace sw::rigctl {
namespace {
std::mutex mu;
RigTarget* target = nullptr;
std::string targetNm;
std::string lastCmd;
struct Job { std::string line; std::promise<std::string> reply; };
std::deque<Job*> jobs;
std::atomic<bool> quit{false}, on{false};
std::atomic<int> nClients{0};
sock_t listener = kBad;
std::thread acceptor;
std::vector<std::thread> workers;
std::mutex workMu;

// Hamlib's dump_state for NET rigctl (protocol 0), the form gqrx and SDR++ answer: one receive range 0 .. 10 GHz, every mode, no transmitter
const char* kDumpState =
    "0\n2\n2\n"
    "150000.000000 10000000000.000000 0x1ff -1 -1 0x10000003 0x3\n"
    "0 0 0 0 0 0 0\n"
    "0 0 0 0 0 0 0\n"
    "0x1ff 1\n0x1ff 0\n0 0\n"
    "0x1e 2400\n0x2 500\n0x1 8000\n0x1 2400\n0x20 15000\n0x20 8000\n0x40 230000\n0 0\n"
    "9990\n9990\n10000\n0\n10 \n10 20 30 \n"
    "0x3effffff\n0x3effffff\n0x7fffffff\n0x7fffffff\n0x7fffffff\n0x7fffffff\n";

std::string trim(std::string s) {
    while (!s.empty() && (s.back() == '\r' || s.back() == '\n' || s.back() == ' ')) s.pop_back();
    while (!s.empty() && s.front() == ' ') s.erase(s.begin());
    return s;
}
bool is(const std::string& c, const char* shortName, const char* longName) { return c == shortName || c == longName; }
std::string rprt(int e) { return "RPRT " + std::to_string(e) + "\n"; }

// a command that changes something: on the UI thread when the server runs, else at once (tests)
std::string viaUi(const std::string& line) {
    if (!on.load()) return handle(line);
    auto* j = new Job{line, {}};
    auto f = j->reply.get_future();
    { std::lock_guard<std::mutex> lk(mu); jobs.push_back(j); }
    if (f.wait_for(std::chrono::seconds(2)) != std::future_status::ready) return rprt(-5);   // timeout (the window hangs)
    return f.get();
}

void client(sock_t c) {
    nClients++;
    std::string buf;
    char tmp[512];
    while (!quit.load()) {
        const int n = recv(c, tmp, sizeof tmp, 0);
        if (n <= 0) break;
        buf.append(tmp, (size_t)n);
        size_t p;
        bool close = false;
        while ((p = buf.find('\n')) != std::string::npos) {
            const std::string line = trim(buf.substr(0, p));
            buf.erase(0, p + 1);
            if (line.empty()) continue;
            if (line == "q" || line == "Q" || line == "\\quit") { close = true; break; }
            const char c0 = line[0];
            const bool changes = c0 == 'F' || c0 == 'M' || line.rfind("\\set_", 0) == 0 || line.rfind("set_", 0) == 0;
            const std::string ans = changes ? viaUi(line) : handle(line);
            if (!ans.empty() && send(c, ans.data(), (int)ans.size(), 0) <= 0) { close = true; break; }
        }
        if (close) break;
    }
    closeSock(c);
    nClients--;
}
}  // namespace

std::string handle(const std::string& raw) {
    std::string line = trim(raw);
    if (!line.empty() && (line[0] == '+' || line[0] == ';' || line[0] == '|')) line.erase(0, 1);   // extended protocol: answered plainly
    std::string cmd = line, arg;
    const size_t sp = line.find(' ');
    if (sp != std::string::npos) { cmd = line.substr(0, sp); arg = trim(line.substr(sp + 1)); }
    std::lock_guard<std::mutex> lk(mu);
    { lastCmd = line; }
    if (cmd == "\\dump_state" || cmd == "dump_state") return kDumpState;
    if (cmd == "\\chk_vfo" || cmd == "chk_vfo") return "0\n";
    if (cmd == "\\get_powerstat" || cmd == "get_powerstat") return "1\n";
    if (cmd == "\\set_powerstat" || cmd == "set_powerstat") return rprt(0);
    if (is(cmd, "v", "\\get_vfo") || cmd == "get_vfo") return "VFOA\n";
    if (is(cmd, "V", "\\set_vfo") || cmd == "set_vfo") return rprt(0);
    if (is(cmd, "t", "\\get_ptt") || cmd == "get_ptt") return "0\n";
    if (is(cmd, "T", "\\set_ptt") || cmd == "set_ptt") return rprt(0);   // accepted, never sent: Signalwerk only receives
    if (is(cmd, "s", "\\get_split_vfo") || cmd == "get_split_vfo") return "0\nVFOA\n";
    if (is(cmd, "S", "\\set_split_vfo") || cmd == "set_split_vfo") return rprt(0);
    if (is(cmd, "l", "\\get_level") || cmd == "get_level") return "0\n";
    if (is(cmd, "L", "\\set_level") || cmd == "set_level" || is(cmd, "U", "\\set_func") || cmd == "set_func") return rprt(0);
    if (is(cmd, "u", "\\get_func") || cmd == "get_func") return "0\n";
    if (is(cmd, "f", "\\get_freq") || cmd == "get_freq") {
        if (!target) return rprt(-11);
        char b[48]; std::snprintf(b, sizeof b, "%.0f\n", target->rigFreq()); return b;
    }
    if (is(cmd, "F", "\\set_freq") || cmd == "set_freq") {
        if (!target) return rprt(-11);
        const double hz = std::atof(arg.c_str());
        if (!(hz > 0)) return rprt(-1);
        std::string why;
        return rprt(target->rigSetFreq(hz, &why) ? 0 : -1);
    }
    if (is(cmd, "m", "\\get_mode") || cmd == "get_mode") {
        if (!target) return rprt(-11);
        return target->rigMode() + "\n" + std::to_string(target->rigPassband()) + "\n";
    }
    if (is(cmd, "M", "\\set_mode") || cmd == "set_mode") {
        if (!target) return rprt(-11);
        std::string mode = arg, pb;
        const size_t s2 = arg.find(' ');
        if (s2 != std::string::npos) { mode = arg.substr(0, s2); pb = arg.substr(s2 + 1); }
        if (mode == "?") return "USB LSB CW AM FM WFM\n";
        return rprt(target->rigSetMode(mode, std::atoi(pb.c_str())) ? 0 : -1);
    }
    return rprt(-11);   // not implemented
}

bool start(int port, bool anyInterface, std::string* err) {
    stop();
#ifdef _WIN32
    static const bool wsa = [] { WSADATA w; return WSAStartup(MAKEWORD(2, 2), &w) == 0; }();
    (void)wsa;
#endif
    listener = socket(AF_INET, SOCK_STREAM, 0);
    if (listener == kBad) { if (err) *err = "kein Netzwerk"; return false; }
    int yes = 1;
    setsockopt(listener, SOL_SOCKET, SO_REUSEADDR, (const char*)&yes, sizeof yes);
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_addr.s_addr = htonl(anyInterface ? INADDR_ANY : INADDR_LOOPBACK);
    a.sin_port = htons((unsigned short)port);
    if (bind(listener, (sockaddr*)&a, sizeof a) != 0 || listen(listener, 4) != 0) {
        closeSock(listener); listener = kBad;
        if (err) *err = "Port " + std::to_string(port) + " ist schon belegt (läuft rigctld oder ein anderes SDR-Programm?)";
        return false;
    }
    quit.store(false);
    on.store(true);
    acceptor = std::thread([] {
        while (!quit.load()) {
            sock_t c = accept(listener, nullptr, nullptr);
            if (c == kBad) break;
            if (quit.load()) { closeSock(c); break; }
            int one = 1;
            setsockopt(c, IPPROTO_TCP, TCP_NODELAY, (const char*)&one, sizeof one);
            std::lock_guard<std::mutex> lk(workMu);
            workers.emplace_back(client, c);
        }
    });
    return true;
}
void stop() {
    if (!on.load() && listener == kBad) return;
    quit.store(true);
    on.store(false);
    if (listener != kBad) {
#ifdef _WIN32
        shutdown(listener, SD_BOTH);
#else
        shutdown(listener, SHUT_RDWR);
#endif
        closeSock(listener);
        listener = kBad;
    }
    if (acceptor.joinable()) acceptor.join();
    // clients: they end at their next read (closed when the peer goes); do not wait for a program that keeps its connection
    std::lock_guard<std::mutex> lk(workMu);
    for (auto& w : workers) if (w.joinable()) w.detach();
    workers.clear();
    std::lock_guard<std::mutex> lj(mu);
    for (Job* j : jobs) { j->reply.set_value(rprt(-5)); delete j; }
    jobs.clear();
}
bool running() { return on.load(); }
int clients() { return nClients.load(); }
std::string lastCommand() { std::lock_guard<std::mutex> lk(mu); return lastCmd; }
void setTarget(RigTarget* t, const std::string& name) { std::lock_guard<std::mutex> lk(mu); target = t; targetNm = name; }
std::string targetName() { std::lock_guard<std::mutex> lk(mu); return targetNm; }
void service() {
    for (int i = 0; i < 16; i++) {
        Job* j;
        { std::lock_guard<std::mutex> lk(mu); if (jobs.empty()) return; j = jobs.front(); jobs.pop_front(); }
        j->reply.set_value(handle(j->line));
        delete j;
    }
}

}  // namespace sw::rigctl
