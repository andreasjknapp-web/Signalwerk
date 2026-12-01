// SPDX-License-Identifier: GPL-3.0-or-later
// Paket 10b: sensors from the Pi (rtl_433 JSON over TCP), the Pi helper's control line, and the sensor logbook's analysis
// (groups, rhythm, distance, moving, the side when two receivers hear a sensor).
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
#include "dect2/ism/ism_netin.h"
#include "modules/modules.h"
#include "modules/sensor_log.h"
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <string>
#include <thread>

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)
using namespace sw;

static const char* kLine = "{\"time\" : \"1796137948\", \"model\" : \"Bresser-6in1\", \"id\" : 42, \"channel\" : 1, \"battery_ok\" : 1, \"temperature_C\" : 4.5, "
                           "\"humidity\" : 81, \"wind_avg_m_s\" : 2.0, \"codes\" : [\"{25}1a2b\", \"x\"], \"rssi\" : -8.1, \"snr\" : 21.3, \"noise\" : -29.4, \"freq\" : 868.3}";

// a server on a free local port that runs f on the first connection
struct Server {
    sock_t ls;
    int port = 0;
    std::thread th;
    template <class F> explicit Server(F f) {
        ls = socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in a{}; a.sin_family = AF_INET; a.sin_addr.s_addr = htonl(INADDR_LOOPBACK); a.sin_port = 0;
        int one = 1; setsockopt(ls, SOL_SOCKET, SO_REUSEADDR, (const char*)&one, sizeof one);
        bind(ls, (sockaddr*)&a, sizeof a); listen(ls, 2);
        socklen_t al = sizeof a; getsockname(ls, (sockaddr*)&a, &al);
        port = ntohs(a.sin_port);
        th = std::thread([this, f] { sock_t c = accept(ls, nullptr, nullptr); f(c); CLOSE(c); });
    }
    ~Server() { if (th.joinable()) th.join(); CLOSE(ls); }
};

int main() {
#ifdef _WIN32
    WSADATA w; WSAStartup(MAKEWORD(2, 2), &w);
#else
    std::signal(SIGPIPE, SIG_IGN);
#endif
    namespace fs = std::filesystem;
    const fs::path dir = fs::temp_directory_path() / "sw_sensor_test";
    { std::error_code ec; fs::remove_all(dir, ec); }
    sensorlog::setDir(dir.string());

    // ---- one rtl_433 line
    {
        dect2::IsmNetReading r;
        CHECK(dect2::ismParseRtl433Json(kLine, r), "parse");
        CHECK(r.model == "Bresser-6in1" && r.id == "42" && r.channel == "1" && r.battery == 1, "ids %s %s %s", r.model.c_str(), r.id.c_str(), r.channel.c_str());
        CHECK(r.wall == 1796137948 && std::fabs(r.snrDb - 21.3f) < 0.01f && std::fabs(r.freqHz - 868.3e6) < 1, "time %lld snr %.1f freq %.0f", (long long)r.wall, r.snrDb, r.freqHz);
        bool t = false, wnd = false;
        for (auto& f : r.fields) { if (f.name == "Temperatur" && std::fabs(f.value - 4.5) < 1e-6) t = true; if (f.name == "Wind" && std::fabs(f.value - 7.2) < 1e-6 && f.unit == "km/h") wnd = true; }
        CHECK(t && wnd && r.fields.size() == 3, "fields (%d)", (int)r.fields.size());
        CHECK(!dect2::ismParseRtl433Json("{\"time\" : \"x\"}", r) && !dect2::ismParseRtl433Json("kein json", r), "not readings");
        std::vector<std::string> keys;
        CHECK(sensorlog::kindOf("", {"temperature_C", "wind_avg_m_s"}) == "Weather" && sensorlog::kindOf("TPMS", keys) == "TPMS" && sensorlog::kindOf("", {"temperature_C"}) == "Thermo", "kinds");
        CHECK(sensorlog::autoName("Bresser-6in1", "Weather") == "Wetterstation Bresser" && sensorlog::autoName("Renault", "TPMS") == "Reifendrucksensor Renault", "names");
    }
    // ---- the sensor module reads the Pi
    {
        Server srv([](sock_t c) {
            for (int i = 0; i < 5; i++) { std::string l = std::string(kLine) + "\n"; send(c, l.data(), (int)l.size(), 0); std::this_thread::sleep_for(std::chrono::milliseconds(50)); }
            std::this_thread::sleep_for(std::chrono::milliseconds(400));
        });
        Module* m = makeIsm();
        for (auto& f : m->fields()) if (f.key == "netz_empfaenger") f.set("127.0.0.1:" + std::to_string(srv.port));
        m->applySettings();
        std::string t;
        for (int i = 0; i < 100 && t.find("net:Bresser") == std::string::npos; i++) { std::this_thread::sleep_for(std::chrono::milliseconds(20)); t = rtlDecoderText(m); }
        CHECK(t.find("net:Bresser-6in1|42|") != std::string::npos && t.find("Temperatur 4,5") != std::string::npos, "module text: %s", t.c_str());
        CHECK(m->status().find("1 aus dem Netz") != std::string::npos, "status %s", m->status().c_str());
        bool found = false;
        for (int i = 0; i < 100 && !found; i++) {
            for (const auto& s : sensorlog::sensors()) if (s.model == "Bresser-6in1" && s.count == 5) found = true;
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
        }
        delete m;
        CHECK(found, "the logbook has the sensor with 5 readings");
    }
    // ---- the Pi helper's control line
    {
        Server srv([](sock_t c) {
            char b[64] = {0};
            int n = recv(c, b, sizeof b - 1, 0);
            const std::string got(b, n > 0 ? (size_t)n : 0);
            const std::string r = got == "MODE ism\n" ? "MODE ism running\n" : "ERR\n";
            send(c, r.data(), (int)r.size(), 0);
        });
        std::string reply, err;
        CHECK(dect2::piHelperCommand("127.0.0.1:" + std::to_string(srv.port), "MODE ism", reply, err) && reply == "MODE ism running", "pi command: %s %s", reply.c_str(), err.c_str());
        CHECK(!dect2::piHelperCommand("8.8.8.8:30100", "STATUS", reply, err), "only the home network");
    }
    // ---- the analysis
    {
        sensorlog::setDir((dir / "x").string());   // closes the open day file first (Windows cannot delete an open file)
        std::error_code ec;
        fs::remove_all(dir, ec);
        sensorlog::setDir(dir.string());
        const int64_t now = 1796137948;
        auto rec = [](int64_t t, const char* model, const char* id, const char* kind, float snr, int src) {
            sensorlog::Obs o; o.wall = t; o.model = model; o.id = id; o.kind = kind; o.snrDb = snr; o.source = src; o.values = "x";
            sensorlog::record(o);
        };
        for (int64_t t = now - 3 * 86400; t <= now; t += 60) rec(t, "Nexus-TH", "1", "Thermo", 30.f, 0);          // always there, very near
        for (int64_t t = now - 7200; t <= now; t += 45) rec(t, "Bresser-6in1", "2", "Weather", 15.f, 0);         // new
        for (int64_t t = now - 6 * 86400; t <= now - 4 * 86400; t += 300) rec(t, "Acurite-Tower", "3", "Thermo", 8.f, 0);   // gone, far
        for (int i = 0; i < 6; i++) rec(now - 3600 + i * 30, "Renault", "4", "TPMS", 8.f + i * 3.f, 0);        // a car driving past
        for (int64_t t = now - 86400; t <= now; t += 120) { rec(t, "LaCrosse-TX29IT", "5", "Thermo", 10.f, 0); rec(t + 1, "LaCrosse-TX29IT", "5", "Thermo", 22.f, 1); }   // both hear it
        sensorlog::flush();
        const auto a = sensorlog::analyse(now, 30);
        const auto s = sensorlog::sensors();
        CHECK(a.size() == 5 && s.size() == 5, "5 sensors (%d)", (int)a.size());
        if (a.size() == 5) {
            CHECK(a[0].group == sensorlog::AlwaysThere && std::fabs(a[0].intervalS - 60) < 1 && a[0].distance == 0, "Nexus: group %d interval %.0f dist %d", a[0].group, a[0].intervalS, a[0].distance);
            CHECK(a[1].group == sensorlog::New && std::fabs(a[1].intervalS - 45) < 1 && a[1].distance == 1, "Bresser: group %d interval %.0f dist %d", a[1].group, a[1].intervalS, a[1].distance);
            CHECK(a[2].group == sensorlog::Gone && a[2].distance == 2, "Acurite: group %d dist %d", a[2].group, a[2].distance);
            CHECK(a[3].moving, "Renault TPMS moving");
            CHECK(a[4].side == 1 && !a[4].moving, "LaCrosse nearer the Pi (side %d)", a[4].side);
            CHECK(!a[0].moving && a[0].side == 0, "Nexus fixed");
            int sumH = 0; for (int h : a[0].hours) sumH += h;
            CHECK(sumH == (int)a[0].readings && a[0].days[0] && a[0].days[3], "hours %d / %llu, days", sumH, (unsigned long long)a[0].readings);
        }
        sensorlog::rename(1, "Wetterstation Garten");
        sensorlog::setDir(dir.string());   // read again from the file
        const auto s2 = sensorlog::sensors();
        CHECK(s2.size() == 5 && s2[1].name() == "Wetterstation Garten" && s2[0].count == s[0].count, "the list file keeps names and counts");
        sensorlog::Unknown u; u.wall = now - 10; u.freqHz = 433.92e6; u.pulses = 48; u.code = "OOK PWM";
        sensorlog::recordUnknown(u);
        const auto un = sensorlog::unknowns(now, 7);
        CHECK(un.size() == 1 && un[0].pulses == 48 && un[0].code == "OOK PWM", "unknown signals (%d)", (int)un.size());
    }
    sensorlog::setDir((dir / "x").string());
    std::error_code ec;
    fs::remove_all(dir, ec);
    std::printf(fails ? "test_sensors: %d FAIL\n" : "test_sensors: ok\n", fails);
    return fails ? 1 : 0;
}
