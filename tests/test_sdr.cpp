// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk stage 7: the SDR module.
//  - tuning from behind: an ADS-B decoder two modules after the SDR finds it along the IQ cables and puts it on 1090 MHz at 2.4 MS/s;
//    a KiwiSDR refuses 1090 MHz and says why;
//  - a network radio: a small rtl_tcp server on this computer (greeting, then 8-bit IQ with a tone) feeds the module; the module's IQ comes out
//    at the asked rate, the server gets the frequency, a retune reaches it;
//  - OnAir's automatic gain on a simulated stick (noise and a strong carrier, clipping at full scale): "once" ends with a gain that leaves headroom.
#include "core/rack.h"
#include "modules/modules.h"
#include "dect2/source/autogain.h"
#include "dect2/source/gain_meter.h"
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <random>
#include <thread>
#include <vector>
#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
typedef SOCKET sock_t;
#define CLOSESOCK closesocket
#else
#include <arpa/inet.h>
#include <csignal>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
typedef int sock_t;
#define CLOSESOCK close
#endif

using namespace sw;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)
static constexpr double kPi = 3.14159265358979323846;

// a minimal rtl_tcp server: "RTL0", tuner type, gain count; then IQ (u8, a tone a quarter of the rate up); records the commands
struct FakeRtlTcp {
    sock_t ls = (sock_t)-1;
    int port = 0;
    std::thread th;
    std::atomic<bool> quit{false};
    std::mutex mu;
    std::vector<std::pair<int, uint32_t>> cmds;
    bool start() {
#ifdef _WIN32
        WSADATA w; WSAStartup(MAKEWORD(2, 2), &w);
#endif
        ls = socket(AF_INET, SOCK_STREAM, 0);
        sockaddr_in a{}; a.sin_family = AF_INET; a.sin_addr.s_addr = htonl(INADDR_LOOPBACK); a.sin_port = 0;
        if (bind(ls, (sockaddr*)&a, sizeof a) != 0 || listen(ls, 1) != 0) return false;
        socklen_t l = sizeof a;
        getsockname(ls, (sockaddr*)&a, &l);
        port = ntohs(a.sin_port);
        th = std::thread([this] {
            sock_t c = accept(ls, nullptr, nullptr);
            if (c == (sock_t)-1) return;
            unsigned char hello[12] = {'R', 'T', 'L', '0', 0, 0, 0, 5, 0, 0, 0, 29};
            send(c, (const char*)hello, 12, 0);
            std::vector<unsigned char> buf(16384);
            double ph = 0;
            std::vector<unsigned char> cmd;
            while (!quit.load()) {
                for (size_t i = 0; i < buf.size() / 2; i++) { ph += kPi / 2; buf[2 * i] = (unsigned char)(127.5 + 60 * std::cos(ph)); buf[2 * i + 1] = (unsigned char)(127.5 + 60 * std::sin(ph)); }
                if (send(c, (const char*)buf.data(), (int)buf.size(), 0) <= 0) break;
                // commands (5 bytes each), without blocking
                fd_set rs; FD_ZERO(&rs); FD_SET(c, &rs);
                timeval tv{0, 0};
                while (select((int)c + 1, &rs, nullptr, nullptr, &tv) > 0) {
                    unsigned char b[64];
                    const int n = recv(c, (char*)b, sizeof b, 0);
                    if (n <= 0) { quit.store(true); break; }
                    cmd.insert(cmd.end(), b, b + n);
                    while (cmd.size() >= 5) {
                        std::lock_guard<std::mutex> lk(mu);
                        cmds.push_back({cmd[0], (uint32_t)cmd[1] << 24 | (uint32_t)cmd[2] << 16 | (uint32_t)cmd[3] << 8 | cmd[4]});
                        cmd.erase(cmd.begin(), cmd.begin() + 5);
                    }
                    FD_ZERO(&rs); FD_SET(c, &rs);
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(4));   // about 2 MS/s
            }
            CLOSESOCK(c);
        });
        return true;
    }
    bool sawFreq(uint32_t hz) { std::lock_guard<std::mutex> lk(mu); for (auto& [c, v] : cmds) if (c == 1 && v == hz) return true; return false; }
    bool saw(int cmd, uint32_t v) { std::lock_guard<std::mutex> lk(mu); for (auto& [c, x] : cmds) if (c == cmd && x == v) return true; return false; }
    ~FakeRtlTcp() { quit.store(true); if (ls != (sock_t)-1) CLOSESOCK(ls); if (th.joinable()) th.join(); }
};

int main() {
#ifndef _WIN32
    std::signal(SIGPIPE, SIG_IGN);   // the fake server may still write after the module hung up
#endif
    // ---------------------------------------------------------------- tuning from behind, through another IQ module
    {
        Rack rack;
        Module* sdr = rack.add("rtl_sdr", 0, 0);
        Module* ex = rack.add("iq_explorer", 0, 0);
        Module* ad = rack.add("adsb", 0, 0);
        CHECK(sdr && ex && ad, "modules missing");
        rack.connect(sdr->id, 0, ex->id, 0, nullptr);
        rack.connect(ex->id, 0, ad->id, 0, nullptr);
        gIqSourceOf = [&rack](int id) -> Module* {
            Module* m = rack.feederOf(id, 0);
            for (int i = 0; m && i < 16; i++) { if (dynamic_cast<IqTunable*>(m)) return m; m = rack.feederOf(m->id, 0); }
            return nullptr;
        };
        IqTunable* t = iqTunableFor(ad->id);
        CHECK(t != nullptr, "the decoder does not find the SDR through the explorer");
        std::string why;
        CHECK(t && t->tuneTo(1090e6, 2.4e6, &why), "tuning refused: %s", why.c_str());   // what the ADS-B button asks for
        CHECK(std::fabs(sdrTestFreq(sdr) - 1090e6) < 1 && std::fabs(sdrTestRate(sdr) - 2.4e6) < 1, "SDR at %.0f Hz, %.0f S/s", sdrTestFreq(sdr), sdrTestRate(sdr));
        CHECK(iqTunableFor(sdr->id) == nullptr, "the SDR found something in front of itself");
        // a KiwiSDR: short wave only
        sdrTestSetSource(sdr, 1, "kiwi.example", 8073);
        why.clear();
        CHECK(!sdrTestTune(sdr, 1090e6, 2.0e6, &why) && why.find("30 MHz") != std::string::npos, "Kiwi accepted 1090 MHz (%s)", why.c_str());
        CHECK(sdrTestTune(sdr, 7.074e6, 0, &why) && std::fabs(sdrTestFreq(sdr) - 7.074e6) < 1, "Kiwi refused 7.074 MHz");
        gIqSourceOf = nullptr;
    }
    // ---------------------------------------------------------------- rtl_tcp on this computer
    {
        FakeRtlTcp srv;
        CHECK(srv.start(), "fake rtl_tcp server did not start");
        std::unique_ptr<Module> m{makeRtlSdr()};
        sdrTestSetSource(m.get(), 2, "127.0.0.1", srv.port);
        std::string why;
        sdrTestTune(m.get(), 100e6, 0, &why);   // 100 MHz at the module's own rate (2.048 MS/s)
        std::string err;
        const bool ok = m->start(&err);
        CHECK(ok, "rtl_tcp start: %s", err.c_str());
        Signal out;
        out.iq.reserve(kIqMax);
        size_t got = 0;
        double sumPhase = 0; int nPh = 0;
        for (int b = 0; b < 300 && ok; b++) {
            m->process(nullptr, &out);
            got += out.iq.size();
            for (size_t i = 1; i < out.iq.size(); i++) { sumPhase += std::arg(out.iq[i] * std::conj(out.iq[i - 1])); nPh++; }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        std::printf("rtl_tcp: %zu samples in 3 s at %.0f S/s, mean phase step %.3f rad\n", got, sdrTestLiveRate(m.get()), nPh ? sumPhase / nPh : 0.0);
        CHECK(got > 1.0e6 && std::fabs(sdrTestLiveRate(m.get()) - 2.048e6) < 1,   // the fake server is paced by sleeps (coarse on Windows)
              "rtl_tcp: %zu samples, rate %.0f", got, sdrTestLiveRate(m.get()));
        CHECK(nPh && std::fabs(sumPhase / nPh - kPi / 2) < 0.05, "the tone is not where the server put it (phase step %.3f)", nPh ? sumPhase / nPh : 0.0);
        CHECK(srv.sawFreq(100000000), "the server did not get 100 MHz");
        sdrTestTune(m.get(), 145.8e6, 0, &why);
        std::this_thread::sleep_for(std::chrono::milliseconds(300));
        CHECK(srv.sawFreq(145800000), "the retune did not reach the server");
        m->stop();
    }
    // ---------------------------------------------------------------- the Radio-Pi: bias-T, HF input, correction, 0.25 MS/s reach rtl_tcp
    {
        FakeRtlTcp srv;
        CHECK(srv.start(), "fake rtl_tcp server did not start");
        std::unique_ptr<Module> m{makeRtlSdr()};
        sdrTestSetSource(m.get(), 2, "127.0.0.1", srv.port);
        for (auto& f : m->fields()) {
            if (f.key == "netz_bias_t") f.set("1");
            if (f.key == "netz_kw") f.set("2");
            if (f.key == "netz_ppm") f.set("-7");
            if (f.key == "rate") f.set("0");
        }
        std::string why;
        sdrTestTune(m.get(), 6.07e6, 0, &why);
        std::string err;
        const bool ok = m->start(&err);
        CHECK(ok, "rtl_tcp start: %s", err.c_str());
        for (int b = 0; b < 40 && ok; b++) { Signal out; out.iq.reserve(kIqMax); m->process(nullptr, &out); std::this_thread::sleep_for(std::chrono::milliseconds(10)); }
        CHECK(srv.saw(0x0e, 1), "bias-T not sent");
        CHECK(srv.saw(0x09, 2), "direct sampling Q not sent");
        CHECK(srv.saw(0x05, (uint32_t)-7), "ppm -7 not sent");
        CHECK(srv.saw(0x02, 250000), "0.25 MS/s not sent");
        CHECK(srv.sawFreq(6070000), "6070 kHz not sent");
        m->stop();
    }
    // ---------------------------------------------------------------- automatic gain on a simulated stick
    {
        using namespace dect2::ag;
        const RadioProfile* p = radioProfileById("rtl-r820t");
        CHECK(p != nullptr, "no RTL profile");
        if (p) {
            const double rate = 1.024e6;
            ModeTarget tg = modeTargetFor(-1, rate * 0.8, rate, 100e6);
            AgSettings s; s.mode = AgMode::Once;
            AutoGainController c;
            c.configure(*p, tg, s);
            GainMeter meter;
            meter.configure(rate, 8);
            double gain = 49.6, t = 0;
            c.start(0, gain, false);
            std::mt19937 rng(3);
            std::normal_distribution<float> nz(0.f, 1.f);
            std::vector<std::complex<float>> blk(10240);
            double ph = 0;
            int ticks = 0;
            while (c.active() && t < 120) {
                const float g = (float)std::pow(10.0, gain / 20.0);
                for (auto& v : blk) {   // antenna: noise and a strong carrier; the ADC clips at full scale and has 8 bits
                    ph += 0.3;
                    // the antenna's noise and the carrier grow with the gain; the stick's own noise after the tuner (about half an LSB) does not
                    std::complex<float> x = g * (std::complex<float>(3e-4f * nz(rng), 3e-4f * nz(rng)) + 0.003f * std::complex<float>((float)std::cos(ph), (float)std::sin(ph)))
                                          + std::complex<float>(0.004f * nz(rng), 0.004f * nz(rng));
                    auto q = [](float a) { return std::round(std::clamp(a, -1.f, 1.f) * 127.f) / 127.f; };
                    v = {q(x.real()), q(x.imag())};
                }
                meter.process(blk.data(), blk.size());
                t += blk.size() / rate;
                BlockStats adc; std::vector<float> spec;
                if (!meter.take(adc, spec)) continue;
                AgInput in; in.now = t; in.adc = adc; in.spectrum = spec.empty() ? nullptr : &spec; in.rateHz = rate; in.chanBwHz = rate * 0.8;
                AgCommand cmd;
                if (c.tick(in, cmd)) gain = cmd.plan.totalDb;
                ticks++;
            }
            const double peak = std::pow(10.0, gain / 20.0) * (0.003 + 3 * 3e-4 * 1.41);
            std::printf("auto-gain: %s after %.1f s, %.1f dB, peak %.2f of full scale (%d measurements)\n", c.phase() == Phase::Done ? "done" : "NOT done", t, gain, peak, ticks);
            CHECK(c.phase() == Phase::Done, "auto-gain did not finish");
            CHECK(peak < 0.8 && peak > 0.05, "auto-gain left %.2f of full scale (gain %.1f dB)", peak, gain);
        }
    }
    std::printf(fails ? "%d FAILED\n" : "all passed\n", fails);
    return fails ? 1 : 0;
}
