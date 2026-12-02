// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: the SDR module (stage 7). One IQ source for the rack, from
//   - an RTL-SDR stick on USB (the RTL-SDR Blog driver; the stick manager in core/sticks.h: own name, ppm, bias-T, one module per stick),
//   - a KiwiSDR on the internet (OnAir's source_kiwisdr: short wave 10 kHz .. 30 MHz, 12 kHz wide, interpolated to 252 kHz; a list of the public ones),
//   - rtl_tcp or SpyServer on the network (OnAir's source_rtltcp / source_spyserver: a stick at another computer),
// with OnAir's automatic gain (source/autogain*.cpp: measures headroom, clipping and the noise floor; once, or all the time, remembered per band)
// and a way for others to tune it (IqTunable: the decoders' "SDR hierher stellen", a double click in the spectrum explorer).
// The type id stays "rtl_sdr": chains saved with the old RTL-SDR module load as an SDR module on its USB stick.
#include "modules.h"
#include "core/http.h"
#include "core/rigctl.h"
#include "core/sticks.h"
#include "dect2/common/ring.h"
#include "dect2/net/kiwisdr.h"
#include "dect2/source/autogain.h"
#include "dect2/source/gain_meter.h"
#include "dect2/source/net_sources.h"
#include "ui/stick_ui.h"
#include "ui/widgets.h"
#include "rtl-sdr.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace sw {
std::string appDataDir();
namespace {

class IqRing {
public:
    void init(size_t pow2) { buf_.assign(pow2, cf32(0, 0)); mask_ = pow2 - 1; reset(); }
    void reset() { w_.store(0); r_.store(0); }
    size_t fill() const { return (size_t)(w_.load(std::memory_order_acquire) - r_.load(std::memory_order_acquire)); }
    void write(const uint8_t* b, size_t n) {   // n complex samples, unsigned 8 bit I/Q
        uint64_t w = w_.load(std::memory_order_relaxed);
        const uint64_t r = r_.load(std::memory_order_acquire);
        if (w - r + n > buf_.size()) { overflows.fetch_add(1); return; }   // the rack is stopped or far behind: drop this transfer
        for (size_t i = 0; i < n; i++) buf_[(size_t)((w + i) & mask_)] = cf32((b[2 * i] - 127.4f) * (1.f / 128.f), (b[2 * i + 1] - 127.4f) * (1.f / 128.f));
        w_.store(w + n, std::memory_order_release);
    }
    size_t read(cf32* o, size_t n) {
        const uint64_t r = r_.load(std::memory_order_relaxed);
        n = std::min(n, fill());
        for (size_t i = 0; i < n; i++) o[i] = buf_[(size_t)((r + i) & mask_)];
        r_.store(r + n, std::memory_order_release);
        return n;
    }
    void skip(size_t n) { r_.store(r_.load() + std::min(n, fill()), std::memory_order_release); }
    std::atomic<uint32_t> overflows{0};
private:
    std::vector<cf32> buf_;
    size_t mask_ = 0;
    std::atomic<uint64_t> w_{0}, r_{0};
};

const uint32_t kRates[] = {250000, 1024000, 1400000, 1800000, 2048000, 2400000, 2560000, 3200000};
const char* const kRateNames[] = {"0,25 MS/s", "1,024 MS/s", "1,4 MS/s", "1,8 MS/s", "2,048 MS/s", "2,4 MS/s", "2,56 MS/s", "3,2 MS/s (kann Lücken haben)"};
constexpr int kRateCount = 8;
const char* const kHfNames[] = {"Automatisch", "Direktabtastung I-Zweig", "Direktabtastung Q-Zweig"};

struct Band { const char* name; double hz; };
const Band kBands[] = {{"MW 999 kHz", 999e3}, {"49 m 6,0 MHz", 6.0e6}, {"40 m 7,1 MHz", 7.1e6}, {"31 m 9,6 MHz", 9.6e6}, {"20 m 14,2 MHz", 14.2e6},
                       {"CB 27,0 MHz", 27.0e6}, {"UKW 100 MHz", 100.0e6}, {"Flugfunk 127 MHz", 127.0e6}, {"2 m 145 MHz", 145.0e6},
                       {"70 cm 433,5 MHz", 433.5e6}, {"PMR 446 MHz", 446.05e6}};


enum Kind { kUsb = 0, kKiwi = 1, kRtlTcp = 2, kSpy = 3 };
const char* const kKindNames[] = {"RTL-SDR-Stick (USB)", "KiwiSDR (Internet, Kurzwelle)", "rtl_tcp (Stick an einem anderen Rechner)", "SpyServer (Netz)"};
const char* const kAgNames[] = {"aus", "einmal einmessen", "laufend nachführen"};
constexpr double kKiwiRate = 252000;   // 21 x 12 kHz (source_kiwisdr.cpp, without a tune offset)
const char* kKiwiListUrl = "http://rx.linkfanel.net/kiwisdr_com.js";   // the list the public KiwiSDR map uses (as in OnAir)

double nowSec() { return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count(); }

// the gains auto-gain found, per radio and band (OnAir's GainMemory), in %APPDATA%\Signalwerk\verstaerkung.txt
dect2::ag::GainMemory& gainMemory() {
    static dect2::ag::GainMemory m;
    static bool loaded = false;
    if (!loaded) {
        loaded = true;
        std::ifstream in(std::filesystem::path(appDataDir()) / "verstaerkung.txt");
        std::stringstream ss; ss << in.rdbuf();
        m.parse(ss.str());
    }
    return m;
}
void saveGainMemory() { std::ofstream out(std::filesystem::path(appDataDir()) / "verstaerkung.txt", std::ios::trunc); out << gainMemory().serialise(); }

// the public KiwiSDR list, fetched once in the background
struct KiwiList {
    std::mutex mu;
    std::vector<dect2::KiwiServer> list;
    std::atomic<bool> busy{false};
    std::string err;
    double fetchedAt = 0;
    void fetch(double lat, double lon) {
        if (busy.exchange(true)) return;
        std::thread([this, lat, lon] {
            std::vector<unsigned char> body;
            const int st = httpGet(kKiwiListUrl, body, 32u << 20, 15000);
            std::vector<dect2::KiwiServer> v;
            if (st == 200) { v = dect2::parseKiwiList(std::string(body.begin(), body.end())); dect2::kiwiSortByDistance(v, lat, lon); }
            std::lock_guard<std::mutex> lk(mu);
            if (st == 200 && !v.empty()) { list = std::move(v); err.clear(); }
            else err = st == 0 ? "Keine Verbindung zur KiwiSDR-Liste (Internet?)" : "Die KiwiSDR-Liste kam nicht (HTTP " + std::to_string(st) + ")";
            fetchedAt = nowSec();
            busy.store(false);
        }).detach();
    }
};
KiwiList& kiwiList() { static KiwiList k; return k; }

class SdrModule : public Module, public IqTunable, public RigTarget {
public:
    SdrModule() { ring_.init(1u << 21); }
    ~SdrModule() override { stop(); }
    const char* typeId() const override { return "rtl_sdr"; }
    std::vector<PortDesc> outputs() const override { return {{"IQ", PortType::IQ}}; }
    int startOrder() const override { return -1; }   // before a spectrum analyser that might want the same stick
    std::string who() const { return title.empty() ? std::string("SDR") : title; }
    std::string tunableName() const override { return who(); }
    // rigctl: the SDR's centre (when no receiver is chosen)
    double rigFreq() const override { return freqHz_.load(); }
    bool rigSetFreq(double hz, std::string* why) override { return tuneTo(hz, 0, why); }

    // ---------------------------------------------------------------- open / close
    bool start(std::string* error) override {
        stop();
        ring_.reset(); primed_ = false; acc_ = 0;
        std::string e;
        const bool ok = kind_ == kUsb ? openUsb(e) : openNet(e);
        { std::lock_guard<std::mutex> lk(mu_); error_ = ok ? std::string() : e; }
        if (!ok) { if (error) *error = e; return false; }
        open_.store(true);
        meter_.configure(rate_.load(), kind_ == kKiwi ? 14 : 8);
        if (agMode_ != 0) agStart();
        return true;
    }
    void stop() override {
        open_.store(false);
        agActive_ = false;
        if (dev_) {
            if (thread_.joinable()) { rtlsdr_cancel_async(dev_); thread_.join(); }
            if (biasOn_) rtlsdr_set_bias_tee(dev_, 0);
            rtlsdr_close(dev_);
            dev_ = nullptr;
            sticks::release(usedIdx_, id);
        }
        if (net_) { net_->stop(); net_.reset(); }
        netRing_.reset();
    }

    bool openUsb(std::string& e) {
        const int count = (int)rtlsdr_get_device_count();
        if (count == 0) { e = "Kein RTL-SDR-Stick gefunden. Unter Windows braucht der Stick einmal den WinUSB-Treiber (mit Zadig, siehe LIESMICH)."; return false; }
        const int idx = std::clamp(device_, 0, count - 1);
        std::string taker;
        if (!sticks::claim(idx, id, who(), &taker)) {
            e = "Der Stick „" + sticks::displayName(idx) + "“ wird gerade von „" + taker + "“ benutzt. Dort ausschalten, einen anderen Stick wählen oder unter Einstellungen → RTL-SDR-Sticks freigeben.";
            return false;
        }
        if (rtlsdr_open(&dev_, (uint32_t)idx) < 0 || !dev_) {
            dev_ = nullptr;
            sticks::release(idx, id);
            e = "Der Stick lässt sich nicht öffnen: Treiber mit Zadig auf WinUSB stellen, oder ein anderes Programm benutzt ihn gerade.";
            return false;
        }
        usedIdx_ = idx;
        migrate(idx);
        char m[256] = {0}, p[256] = {0}, s[256] = {0};
        rtlsdr_get_usb_strings(dev_, m, p, s);
        const char* tuners[] = {"unbekannt", "E4000", "FC0012", "FC0013", "FC2580", "R820T/R860", "R828D"};
        const int tt = (int)rtlsdr_get_tuner_type(dev_);
        std::string model = std::string(m) + " " + p, prof = "rtl-r820t";
        if (std::strstr(p, "Blog V4")) { model = "RTL-SDR Blog V4"; prof = "rtl-blog-v4"; }
        else if (std::strstr(m, "RTLSDRBlog")) { model = "RTL-SDR Blog V3"; prof = "rtl-blog-v3"; }
        else if (std::strstr(m, "Nooelec") || std::strstr(p, "NESDR")) model = std::string("Nooelec ") + p;
        if (tt == RTLSDR_TUNER_E4000) prof = "rtl-e4000";
        else if (tt == RTLSDR_TUNER_R828D && prof == "rtl-r820t") prof = "rtl-r828d";
        const int ng = rtlsdr_get_tuner_gains(dev_, nullptr);
        std::vector<int> g(ng > 0 ? (size_t)ng : 0);
        if (ng > 0) rtlsdr_get_tuner_gains(dev_, g.data());
        {
            std::lock_guard<std::mutex> lk(mu_);
            model_ = model; tuner_ = tuners[std::clamp(tt, 0, 6)]; gains_ = g; profileId_ = prof;
            radioKey_ = "usb:" + sticks::keyOf(idx);
        }
        rate_ = kRates[std::clamp(rateIdx_, 0, kRateCount - 1)];
        rtlsdr_set_sample_rate(dev_, (uint32_t)rate_.load());
        rtlsdr_set_direct_sampling(dev_, std::clamp(hfMode_, 0, 2));
        const sticks::Config sc = sticks::config(usedIdx_);
        if (sc.ppm != 0) rtlsdr_set_freq_correction(dev_, sc.ppm);
        applyTuning();
        applyGain();
        rtlsdr_set_bias_tee(dev_, sc.bias ? 1 : 0);
        biasOn_ = sc.bias;
        cfgVer_ = sticks::configVersion();
        rtlsdr_reset_buffer(dev_);
        const uint32_t bufLen = std::max<uint32_t>(16384, (uint32_t)std::lround(rate_.load() * 2 * 0.02 / 16384.0) * 16384);
        thread_ = std::thread([this, bufLen] { rtlsdr_read_async(dev_, &SdrModule::cb, this, 12, bufLen); });
        return true;
    }
    bool openNet(std::string& e) {
        std::string host = kind_ == kKiwi ? kiwiHost_ : netHost_;
        int port = kind_ == kKiwi ? 8073 : netPort_ > 0 ? netPort_ : (kind_ == kRtlTcp ? 1234 : 5555);
        const size_t c = host.rfind(':');
        if (c != std::string::npos && host.find(']') == std::string::npos && host.find(':') == c) { port = std::atoi(host.c_str() + c + 1); host = host.substr(0, c); }
        if (host.empty()) { e = kind_ == kKiwi ? "Noch kein KiwiSDR gewählt: „Liste laden“ und einen Empfänger auswählen." : "Rechner (Adresse) des Servers eintragen."; return false; }
        dect2::DeviceInfo d = kind_ == kKiwi ? dect2::native::kiwiSdrDevice(host, port) : kind_ == kRtlTcp ? dect2::native::rtlTcpDevice(host, port) : dect2::native::spyServerDevice(host, port);
        net_ = kind_ == kKiwi ? dect2::native::makeKiwiSdr(d) : kind_ == kRtlTcp ? dect2::native::makeRtlTcp(d) : dect2::native::makeSpyServer(d);
        netRing_ = std::make_unique<dect2::IqRing>(1u << 22);
        ts_ = dect2::TuneSettings();
        ts_.centerHz = freqHz_.load();
        ts_.sampleRate = kind_ == kKiwi ? kKiwiRate : kRates[std::clamp(rateIdx_, 0, kRateCount - 1)];
        ts_.bandwidthMhz = ts_.sampleRate / 1e6;
        ts_.rateChosen = true;
        if (kind_ == kRtlTcp) {   // the Radio-Pi: power for an active antenna, the HF input of sticks without upconverter, the correction
            ts_.biasTee = netBias_;
            ts_.radio["ds"] = netHf_ == 1 ? "i" : netHf_ == 2 ? "q" : "auto";
            ts_.radio["ppm"] = std::to_string(netPpm_);
        }
        netGainToTs();
        std::string err;
        if (!net_->start(ts_, *netRing_, err)) {
            net_.reset(); netRing_.reset();
            e = (kind_ == kKiwi ? "KiwiSDR " : kind_ == kRtlTcp ? "rtl_tcp " : "SpyServer ") + host + ":" + std::to_string(port) + ": " + (err.empty() ? "keine Verbindung" : err);
            return false;
        }
        rate_ = net_->sampleRate() > 0 ? net_->sampleRate() : ts_.sampleRate;
        std::lock_guard<std::mutex> lk(mu_);
        model_ = kind_ == kKiwi ? (kiwiName_.empty() ? "KiwiSDR " + host : kiwiName_) : std::string(kind_ == kRtlTcp ? "rtl_tcp " : "SpyServer ") + host + ":" + std::to_string(port);
        tuner_.clear(); gains_.clear();
        profileId_ = kind_ == kKiwi ? "kiwisdr" : kind_ == kRtlTcp ? "rtltcp" : "spyserver";
        radioKey_ = profileId_ + ":" + host;
        netAddr_ = d.nativeArgs;
        return true;
    }
    void netGainToTs() {
        if (kind_ == kKiwi) { ts_.radio["agc"] = kiwiAgc_ ? "auto" : "manual"; ts_.gainDb = kiwiGain_; ts_.radio["passband"] = "5900"; return; }
        const int g = gainNow();
        ts_.gainDb = g < 0 ? (kind_ == kSpy ? 10 : 30) : g / 10.0;
        ts_.radio["agc"] = g < 0 ? "1" : "0";
    }
    // an old chain kept ppm and bias-T in the module: they belong to the stick now
    void migrate(int idx) {
        if (ppm_ == 0 && !biasTee_) return;
        sticks::Config c = sticks::config(idx);
        if (c.ppm == 0 && ppm_ != 0) c.ppm = ppm_;
        if (biasTee_) c.bias = true;
        sticks::setConfig(idx, c);
        ppm_ = 0; biasTee_ = false;
    }
    static void cb(unsigned char* buf, uint32_t len, void* ctx) {
        auto* self = static_cast<SdrModule*>(ctx);
        self->ring_.write(buf, len / 2);
    }

    // ---------------------------------------------------------------- the rack thread
    size_t fillNow() const { return netRing_ ? netRing_->available() : ring_.fill(); }
    void process(const Signal* const*, Signal* out) override {
        Signal& o = out[0];
        o.iq.clear();
        o.centreHz = freqHz_.load(std::memory_order_relaxed);
        const double rate = rate_.load(std::memory_order_relaxed);
        o.iqRate = rate;
        o.markSeq = 0;
        if (!open_.load(std::memory_order_relaxed)) { o.silent = true; return; }
        acc_ += rate * (double)kBlock / kRate;
        const size_t want = (size_t)acc_;
        acc_ -= (double)want;
        size_t fill = fillNow();
        if (!primed_) {
            if (fill < want * 4) { o.silent = true; return; }
            primed_ = true;
        }
        if (fill > want * 30) {   // a long stall: start again near 40 ms
            if (netRing_) netRing_->skipToNewest(want * 4); else ring_.skip(fill - want * 4);
            dropped_.fetch_add(1);
        }
        const long err = (long)fillNow() - (long)(want * 4);
        long n = (long)want + std::clamp(err / 64, -(long)want / 20, (long)want / 20);
        n = std::clamp(n, 0L, (long)kIqMax);
        o.iq.resize((size_t)n);
        const size_t got = netRing_ ? netRing_->read(o.iq.data(), (size_t)n) : ring_.read(o.iq.data(), (size_t)n);
        o.iq.resize(got);
        if (got < want) { underruns_.fetch_add(1); primed_ = false; }
        o.silent = got == 0;
        if (got && agMode_ != 0) meter_.process(o.iq.data(), got);
    }

    // ---------------------------------------------------------------- tuning, gain
    int gainNow() const { return gainTenth_ == sticks::kGainStick ? (kind_ == kUsb ? sticks::config(usedIdx_).gainTenth : -1) : gainTenth_; }
    void applyTuning() {
        const double f = freqHz_.load();
        if (dev_) rtlsdr_set_center_freq(dev_, (uint32_t)std::clamp(f, 0.0, 4.29e9));
        if (net_) { ts_.centerHz = f; std::string e; if (!net_->retune(ts_, e) && !e.empty()) { std::lock_guard<std::mutex> lk(mu_); error_ = e; } }
        if (agActive_ && agMode_ == 2) ag_.notifyRetune("retune");
    }
    void applyGain() {
        if (dev_) {
            const int g = agActive_ ? (int)std::lround(agGainDb_ * 10) : gainNow();
            if (g < 0) rtlsdr_set_tuner_gain_mode(dev_, 0);
            else { rtlsdr_set_tuner_gain_mode(dev_, 1); rtlsdr_set_tuner_gain(dev_, g); }
            rtlsdr_set_agc_mode(dev_, rtlAgc_ ? 1 : 0);
        }
        if (net_) {
            netGainToTs();
            if (agActive_ && kind_ != kKiwi) { ts_.gainDb = agGainDb_; ts_.radio["agc"] = "0"; }
            std::string e;
            net_->retune(ts_, e);
        }
    }
    void setFreq(double hz) { freqHz_.store(hz); applyTuning(); }

    // others tune the SDR (decoders, the explorer); UI thread
    bool tuneTo(double centreHz, double minRateHz, std::string* why) override {
        auto fail = [&](const std::string& w) { if (why) *why = w; return false; };
        if (kind_ == kKiwi) {
            if (centreHz > 30e6) return fail("Ein KiwiSDR empfängt nur Lang-, Mittel- und Kurzwelle (bis 30 MHz). Für " + std::to_string((int)std::lround(centreHz / 1e6)) + " MHz im SDR-Modul den USB-Stick wählen.");
            if (minRateHz > kKiwiRate) return fail("Ein KiwiSDR liefert nur 12 kHz Bandbreite – zu schmal hierfür.");
            setFreq(centreHz);
            return true;
        }
        if (kind_ == kSpy && minRateHz > rate_.load() + 1) return fail("Der SpyServer liefert nur " + std::to_string((int)(rate_.load() / 1000)) + " kHz – zu wenig hierfür.");
        if (minRateHz > 0 && kRates[std::clamp(rateIdx_, 0, kRateCount - 1)] + 1 < minRateHz && kind_ != kSpy) {
            int best = -1;
            for (int i = 0; i < kRateCount - 1; i++) if (kRates[i] + 1 >= minRateHz) { best = i; break; }   // not 3.2 MS/s (gaps)
            if (best < 0) return fail("So viel Bandbreite schafft der Stick nicht.");
            if (best == 4 && minRateHz > 2.0e6 - 1) best = 5;   // 2.4 MS/s: the usual rate
            rateIdx_ = best;
            freqHz_.store(centreHz);
            if (open_.load()) start(nullptr);
            return true;
        }
        setFreq(centreHz);
        return true;
    }

    // ---------------------------------------------------------------- automatic gain (OnAir), UI thread
    bool agPossible() const { return kind_ == kUsb || kind_ == kRtlTcp; }
    void agStart() {
        if (!agPossible() || !open_.load()) { agActive_ = false; return; }
        std::string pid; { std::lock_guard<std::mutex> lk(mu_); pid = profileId_; }
        const dect2::ag::RadioProfile* p = dect2::ag::radioProfileById(pid);
        if (!p) p = dect2::ag::radioProfileById("rtl-r820t");
        if (!p) { agActive_ = false; return; }
        profile_ = *p;
        const double rate = rate_.load();
        target_ = dect2::ag::modeTargetFor(-1, rate * 0.8, rate, freqHz_.load());
        dect2::ag::AgSettings s;
        s.mode = agMode_ == 1 ? dect2::ag::AgMode::Once : dect2::ag::AgMode::Auto;
        ag_ = dect2::ag::AutoGainController();
        ag_.configure(profile_, target_, s);
        const int g = gainNow();
        double startDb = g >= 0 ? g / 10.0 : 30.0;
        if (agMode_ == 2) {
            const auto* mem = gainMemory().find(memKey());
            if (mem) { startDb = mem->plan.totalDb; }
        }
        agGainDb_ = startDb;
        meter_.configure(rate, 8);
        ag_.start(nowSec(), startDb, false);
        if (agMode_ == 2) if (const auto* mem = gainMemory().find(memKey())) ag_.setPrior(mem->plan);
        agActive_ = true;
        agResult_.clear();
        applyGain();
    }
    std::string memKey() const { std::lock_guard<std::mutex> lk(mu_); return dect2::ag::GainMemory::key(radioKey_, -1, freqHz_.load() / 1e6); }
    void agTick() {
        if (!agActive_ || !open_.load()) return;
        dect2::ag::BlockStats adc;
        std::vector<float> spec;
        if (!meter_.take(adc, spec)) return;
        dect2::ag::AgInput in;
        in.now = nowSec(); in.adc = adc; in.spectrum = spec.empty() ? nullptr : &spec;
        in.rateHz = rate_.load(); in.chanBwHz = in.rateHz * 0.8; in.offsetHz = 0;
        dect2::ag::AgCommand cmd;
        if (ag_.tick(in, cmd)) { agGainDb_ = cmd.plan.totalDb; applyGain(); }
        if (!ag_.active()) {   // "once" is done (or failed): keep what it found as the module's own gain
            const bool ok = ag_.phase() == dect2::ag::Phase::Done;
            agActive_ = false;
            if (ok) {
                agGainDb_ = ag_.current().totalDb;
                gainTenth_ = (int)std::lround(agGainDb_ * 10);
                dect2::ag::GainMemoryEntry e; e.plan = ag_.current(); e.when = (int64_t)std::time(nullptr);
                gainMemory().put(memKey(), e); saveGainMemory();
                char t[120]; std::snprintf(t, sizeof t, "eingemessen: %.1f dB (Reserve bis zur Übersteuerung %.0f dB)", agGainDb_, ag_.meters().headroomDb);
                agResult_ = t;
            } else agResult_ = "Einmessen ohne Ergebnis – Verstärkung zurückgesetzt.";
            agMode_ = 0;
            applyGain();
        } else if (agMode_ == 2 && ag_.phase() == dect2::ag::Phase::Tracking && nowSec() - agSavedAt_ > 30) {   // remember the settled gain for this band
            agSavedAt_ = nowSec();
            dect2::ag::GainMemoryEntry e; e.plan = ag_.current(); e.when = (int64_t)std::time(nullptr);
            gainMemory().put(memKey(), e); saveGainMemory();
        }
    }
    static const char* phaseDe(dect2::ag::Phase p) {
        switch (p) {
        case dect2::ag::Phase::Settling: return "wartet, bis der Pegel steht";
        case dect2::ag::Phase::Tracking: return "führt nach";
        case dect2::ag::Phase::Frozen: return "hält";
        case dect2::ag::Phase::Sweeping: return "probiert Stufen durch";
        case dect2::ag::Phase::Refining: return "verfeinert";
        case dect2::ag::Phase::Ramping: return "erhöht schrittweise";
        case dect2::ag::Phase::Done: return "fertig";
        case dect2::ag::Phase::Failed: return "ohne Ergebnis";
        default: return "";
        }
    }

    // ---------------------------------------------------------------- UI thread every frame
    void drawWindows() override {
        agTick();
        if (!dev_) return;
        if (sticks::releaseRequested(usedIdx_, id)) {
            stop();
            std::lock_guard<std::mutex> lk(mu_);
            error_ = "Stick freigegeben (Einstellungen). „Neu verbinden“ holt ihn zurück.";
            return;
        }
        const unsigned v = sticks::configVersion();
        if (v != cfgVer_) {
            cfgVer_ = v;
            const sticks::Config sc = sticks::config(usedIdx_);
            rtlsdr_set_freq_correction(dev_, sc.ppm);
            rtlsdr_set_bias_tee(dev_, sc.bias ? 1 : 0);
            biasOn_ = sc.bias;
            applyGain();
        }
    }

    // ---------------------------------------------------------------- settings
    bool drawSettings() override {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        bool ch = false;
        ui::label("Quelle");
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        if (ImGui::Combo("##kind", &kind_, kKindNames, 4)) { ch = true; if (open_.load() || dev_) { stop(); start(nullptr); } }
        if (kind_ == kUsb) ch |= usbSource();
        else if (kind_ == kKiwi) ch |= kiwiSource();
        else ch |= netSource();
        {
            std::lock_guard<std::mutex> lk(mu_);
            if (!model_.empty() && open_.load()) {
                ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
                ImGui::TextWrapped("%s%s%s  ·  %.0f kS/s", model_.c_str(), tuner_.empty() ? "" : "  ·  Tuner ", tuner_.c_str(), rate_.load() / 1e3);
                ImGui::PopStyleColor();
            }
        }
        if (!open_.load()) { ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * dpi); if (ImGui::Button("Verbinden")) { start(nullptr); ch = true; } }
        // frequency
        ui::heading("Frequenz");
        double mhz = freqHz_.load() / 1e6;
        ui::label("Mitte");
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        if (ImGui::InputDouble("##f", &mhz, 0.001, 0.1, "%.6f MHz", ImGuiInputTextFlags_EnterReturnsTrue) || ImGui::IsItemDeactivatedAfterEdit()) {
            setFreq(std::clamp(mhz, 0.01, 1766.0) * 1e6); ch = true;
        }
        ui::label("Band");
        if (ImGui::BeginCombo("##band", "springen zu ...")) {
            for (const Band& b : kBands) if (ImGui::Selectable(b.name)) { setFreq(b.hz); ch = true; }
            ImGui::EndCombo();
        }
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * dpi);
        const double steps[] = {-1e6, -100e3, -10e3, 10e3, 100e3, 1e6};
        const char* sn[] = {"-1M", "-100k", "-10k", "+10k", "+100k", "+1M"};
        for (int i = 0; i < 6; i++) {
            if (i) ImGui::SameLine(0, 4 * dpi);
            ImGui::PushID(i);
            if (ImGui::SmallButton(sn[i])) { setFreq(std::max(10e3, freqHz_.load() + steps[i])); ch = true; }
            ImGui::PopID();
        }
        ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
        ImGui::TextWrapped("Doppelklick in einen Spektrum-Explorer hinter diesem Modul stellt die Mitte dorthin; die Decoder haben einen Knopf „SDR hierher stellen“.");
        ImGui::PopStyleColor();
        // gain
        ui::heading("Verstärkung");
        ch |= gainUi();
        // health
        char t[160];
        std::snprintf(t, sizeof t, "Puffer %.0f ms  ·  Aussetzer %u  ·  verworfen %u", fillNow() * 1000.0 / std::max(1.0, rate_.load()), underruns_.load(), ring_.overflows.load() + dropped_.load());
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextUnformatted(t); ImGui::PopStyleColor();
        if (net_ && kind_ == kKiwi) {
            const auto st = dect2::kiwiStatus(netAddr_);
            if (!st.message.empty()) ImGui::TextColored(col::v(col::warn), "%s", st.message.c_str());
            else if (st.connected) { ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::Text("Signal %.0f dBm%s", st.rssiDbm, st.adcOverload ? "  ·  der Kiwi übersteuert" : ""); ImGui::PopStyleColor(); }
        } else if (net_) {
            const std::string n = net_->statusNote();
            if (!n.empty()) ImGui::TextColored(col::v(col::warn), "%s", n.c_str());
        }
        std::lock_guard<std::mutex> lk(mu_);
        if (!error_.empty()) ImGui::TextColored(col::v(col::bad), "%s", error_.c_str());
        return ch;
    }
    bool usbSource() {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        bool ch = false;
        ui::label("Stick");
        const auto& list = sticks::list();
        auto nameOf = [&](int i) {
            std::string t = std::to_string(i + 1) + "  " + sticks::displayName(i);
            const std::string u = sticks::userOf(i);
            if (!u.empty() && !(dev_ && i == usedIdx_)) t += "  (benutzt von " + u + ")";
            return t;
        };
        const std::string shown = list.empty() ? "kein Stick gefunden" : nameOf(std::clamp(device_, 0, (int)list.size() - 1));
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        if (ImGui::BeginCombo("##dev", shown.c_str())) {
            for (const auto& x : list)
                if (ImGui::Selectable(nameOf(x.index).c_str(), x.index == device_)) { device_ = x.index; ch = true; if (dev_) start(nullptr); }
            ImGui::EndCombo();
        }
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * dpi);
        if (ImGui::Button("Sticks neu suchen")) sticks::list(true);
        if (!list.empty() && ImGui::CollapsingHeader("Einstellungen des Sticks (Korrektur, Bias-T, Verstärkung)")) {
            ImGui::Indent(8 * dpi);
            ui::stickPanel(std::clamp(device_, 0, (int)list.size() - 1));
            ImGui::Unindent(8 * dpi);
        }
        if (ui::comboI("Abtastrate", "##rate", &rateIdx_, kRateNames, kRateCount)) { ch = true; if (open_.load()) start(nullptr); }
        if (ui::comboI("Kurzwelle", "##hf", &hfMode_, kHfNames, 3)) { ch = true; if (dev_) { rtlsdr_set_direct_sampling(dev_, hfMode_); applyTuning(); } }
        return ch;
    }
    bool netSource() {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        bool ch = false;
        ui::label("Rechner");
        char b[128]; std::snprintf(b, sizeof b, "%s", netHost_.c_str());
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        if (ImGui::InputTextWithHint("##host", "z. B. 192.168.1.20", b, sizeof b, ImGuiInputTextFlags_EnterReturnsTrue) || ImGui::IsItemDeactivatedAfterEdit()) { netHost_ = b; ch = true; }
        ui::label("Port");
        ImGui::SetNextItemWidth(120 * dpi);
        int p = netPort_ > 0 ? netPort_ : (kind_ == kRtlTcp ? 1234 : 5555);
        if (ImGui::InputInt("##port", &p, 0)) { netPort_ = std::clamp(p, 1, 65535); ch = true; }
        if (kind_ == kRtlTcp) {
            ch |= ui::comboI("Abtastrate", "##rate", &rateIdx_, kRateNames, kRateCount);
            static const char* const hf[] = {"automatisch (RTL-SDR Blog V4)", "direkt, Eingang I", "direkt, Eingang Q (V3, Nooelec)"};
            ch |= ui::comboI("Kurzwelle < 24 MHz", "##nhf", &netHf_, hf, 3);
            ui::label("Bias-T");
            ch |= ui::toggle("##nbias", &netBias_);
            ImGui::SameLine(); ui::help("Schickt 4,5 V über das Antennenkabel – für eine aktive Antenne (z. B. eine aktive Loop auf dem Dachboden) oder einen Vorverstärker. "
                                        "Nur einschalten, wenn die Antenne das braucht; geht mit dem rtl_tcp der RTL-SDR-Blog-Treiber (V3/V4).");
            float pp = (float)netPpm_;
            if (ui::sliderF("Frequenzkorrektur", "##nppm", &pp, -100.f, 100.f, "%.0f ppm")) { netPpm_ = (int)std::lround(pp); ch = true; }
            if (netHost_.empty()) {
                ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * dpi);
                if (ImGui::SmallButton("Radio-Pi eintragen (radio-pi.local:1234)")) { netHost_ = "radio-pi.local"; netPort_ = 1234; ch = true; }
            }
        }
        ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
        ImGui::TextWrapped(kind_ == kRtlTcp ? "Am anderen Rechner läuft „rtl_tcp -a 0.0.0.0“ mit dem Stick (Port 1234). Die Verbindung ist nicht verschlüsselt: nur im eigenen Netz."
                                           : "Ein SpyServer (Airspy oder RTL-SDR, Port 5555) im eigenen Netz oder im Internet. Die Bandbreite gibt der Server vor.");
        ImGui::PopStyleColor();
        if (ch && open_.load()) start(nullptr);
        return ch;
    }
    bool kiwiSource() {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        bool ch = false;
        KiwiList& kl = kiwiList();
        ui::label("Empfänger");
        ImGui::TextWrapped("%s", kiwiHost_.empty() ? "noch keiner gewählt" : (kiwiName_.empty() ? kiwiHost_ : kiwiName_ + "  (" + kiwiHost_ + ")").c_str());
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * dpi);
        if (ImGui::Button(kl.busy.load() ? "lädt …" : "Liste laden")) kl.fetch(lat_, lon_);
        ImGui::SameLine();
        ImGui::SetNextItemWidth(std::max(80.f, ImGui::GetContentRegionAvail().x));
        char flt[64]; std::snprintf(flt, sizeof flt, "%s", filter_.c_str());
        if (ImGui::InputTextWithHint("##flt", "suchen (Ort, Name)", flt, sizeof flt)) filter_ = flt;
        std::lock_guard<std::mutex> lk(kl.mu);
        if (!kl.err.empty()) ImGui::TextColored(col::v(col::warn), "%s", kl.err.c_str());
        if (!kl.list.empty() && ImGui::BeginTable("##kiwi", 5, ImGuiTableFlags_ScrollY | ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingFixedFit | ImGuiTableFlags_ScrollX, ImVec2(-1, 200 * dpi))) {
            for (const char* c : {"Empfänger", "Ort", "Entfernung", "Hörer", "SNR"}) ImGui::TableSetupColumn(c);
            ImGui::TableSetupScrollFreeze(0, 1);
            ImGui::TableHeadersRow();
            auto lower = [](std::string s) { for (char& c : s) c = (char)std::tolower((unsigned char)c); return s; };
            const std::string f = lower(filter_);
            int shown = 0;
            for (const auto& k : kl.list) {
                if (k.offline) continue;
                if (!f.empty() && lower(k.name + " " + k.location).find(f) == std::string::npos) continue;
                if (++shown > 300) break;
                ImGui::TableNextRow();
                ImGui::TableNextColumn();
                const std::string hp = k.host + ":" + std::to_string(k.port);
                ImGui::PushID(hp.c_str());
                if (k.full()) ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
                if (ImGui::Selectable(k.name.empty() ? hp.c_str() : k.name.c_str(), hp == kiwiHost_, ImGuiSelectableFlags_SpanAllColumns)) {
                    kiwiHost_ = hp; kiwiName_ = k.name; ch = true;
                    if (open_.load() || kind_ == kKiwi) { mu_.lock(); error_.clear(); mu_.unlock(); start(nullptr); }
                }
                if (k.full()) ImGui::PopStyleColor();
                ImGui::PopID();
                ImGui::TableNextColumn(); ImGui::TextUnformatted(k.location.c_str());
                ImGui::TableNextColumn(); if (k.distanceKm >= 0) ImGui::Text("%.0f km", k.distanceKm); else ImGui::TextUnformatted("–");
                ImGui::TableNextColumn(); ImGui::Text("%d/%d", k.users, k.usersMax);
                ImGui::TableNextColumn(); if (k.snr > 0) ImGui::Text("%.0f dB", k.snr); else ImGui::TextUnformatted("–");
            }
            ImGui::EndTable();
        }
        ui::label("Standort");
        ImGui::SetNextItemWidth(90 * dpi);
        ImGui::InputDouble("##lat", &lat_, 0, 0, "%.2f°"); ImGui::SameLine(); ImGui::SetNextItemWidth(90 * dpi);
        ImGui::InputDouble("##lon", &lon_, 0, 0, "%.2f°");
        ImGui::SameLine(); ui::help("Breite und Länge: die Liste wird nach der Entfernung von hier sortiert (beim nächsten Laden).");
        ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
        ImGui::TextWrapped("KiwiSDR sind Kurzwellen-Empfänger von Funkamateuren in aller Welt (10 kHz bis 30 MHz, 12 kHz breit). Sie sind geteilt: "
                           "bitte nicht stundenlang belegen. Signalwerk meldet sich dort als „Signalwerk“.");
        ImGui::PopStyleColor();
        return ch;
    }
    bool gainUi() {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        bool ch = false;
        if (kind_ == kKiwi) {
            ui::label("AGC des Kiwi");
            if (ui::toggle("##kagc", &kiwiAgc_)) { applyGain(); ch = true; }
            if (!kiwiAgc_) { float g = (float)kiwiGain_; if (ui::sliderF("Verstärkung", "##kg", &g, 0.f, 120.f, "%.0f")) { kiwiGain_ = g; applyGain(); ch = true; } }
            return ch;
        }
        if (agPossible()) {
            int m = agMode_;
            if (ui::comboI("Automatik", "##ag", &m, kAgNames, 3)) {
                agMode_ = m; ch = true;
                if (agMode_ == 0) { agActive_ = false; applyGain(); } else agStart();
            }
            ImGui::SameLine(); ui::help("OnAirs automatische Verstärkung: misst Reserve bis zur Übersteuerung und den Rauschboden und stellt die Verstärkung so hoch wie sinnvoll. "
                                        "„Einmal einmessen“ sucht einmal und behält das Ergebnis; „laufend“ führt nach und merkt sich die Verstärkung je Frequenzbereich.");
            if (agActive_) {
                const auto& mt = ag_.meters();
                ImGui::PushStyleColor(ImGuiCol_Text, col::accent);
                ImGui::TextWrapped("%s  ·  %.1f dB%s", phaseDe(ag_.phase()), agGainDb_, mt.valid ? ("  ·  Reserve " + std::to_string((int)std::lround(mt.headroomDb)) + " dB").c_str() : "");
                ImGui::PopStyleColor();
                if (agMode_ == 1) ImGui::ProgressBar((float)ag_.progress(), ImVec2(-1, 4 * dpi), "");
            }
            if (!agResult_.empty()) { ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextWrapped("%s", agResult_.c_str()); ImGui::PopStyleColor(); }
        }
        ImGui::BeginDisabled(agActive_);
        std::vector<int> gains;
        { std::lock_guard<std::mutex> lk(mu_); gains = gains_; }
        if (gains.empty()) gains = sticks::standardGains();
        const char* modes[] = {"wie Stick", "automatisch", "von Hand"};
        int mode = gainTenth_ == sticks::kGainStick ? 0 : gainTenth_ < 0 ? 1 : 2;
        ui::label("Verstärkung");
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        if (ImGui::Combo("##gm", &mode, modes, kind_ == kUsb ? 3 : 3)) {
            gainTenth_ = mode == 0 ? sticks::kGainStick : mode == 1 ? -1 : gains[gains.size() * 2 / 3];
            applyGain(); ch = true;
        }
        if (gainTenth_ == sticks::kGainStick && kind_ == kUsb) {
            const int g = gainNow();
            ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * dpi);
            ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
            if (g < 0) ImGui::TextUnformatted("Stick: automatisch"); else ImGui::Text("Stick: %.1f dB", g / 10.0);
            ImGui::PopStyleColor();
        }
        if (gainTenth_ >= 0) {
            int gi = 0;
            for (int i = 0; i < (int)gains.size(); i++) if (std::abs(gains[(size_t)i] - gainTenth_) < std::abs(gains[(size_t)gi] - gainTenth_)) gi = i;
            ui::label("Stufe");
            ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
            char fmt[32]; std::snprintf(fmt, sizeof fmt, "%.1f dB", gains[(size_t)gi] / 10.0);
            if (ImGui::SliderInt("##g", &gi, 0, (int)gains.size() - 1, fmt)) { gainTenth_ = gains[(size_t)gi]; applyGain(); ch = true; }
        }
        if (kind_ == kUsb) {
            ui::label("RTL-AGC");
            if (ui::toggle("##ragc", &rtlAgc_)) { applyGain(); ch = true; }
            ImGui::SameLine(); ui::help("Die automatische Regelung im RTL2832U-Chip selbst. Hilft manchmal bei Direktabtastung auf Kurzwelle.");
        }
        ImGui::EndDisabled();
        return ch;
    }

    std::string status() const override {
        char t[96];
        const double f = freqHz_.load();
        if (f >= 1e6) std::snprintf(t, sizeof t, "%.4f MHz", f / 1e6); else std::snprintf(t, sizeof t, "%.1f kHz", f / 1e3);
        std::string s = t;
        if (kind_ == kKiwi) s += "  ·  KiwiSDR";
        else if (kind_ == kRtlTcp) s += "  ·  rtl_tcp";
        else if (kind_ == kSpy) s += "  ·  SpyServer";
        if (!open_.load()) s += "  ·  aus";
        else if (agActive_) s += "  ·  Auto-Verst.";
        return s;
    }
    bool hasProblem() const override { std::lock_guard<std::mutex> lk(mu_); return !error_.empty(); }
    std::vector<Field> fields() override {
        auto str = [](const char* k, std::string& v) { return Field{k, [&v] { return v; }, [&v](const std::string& s) { v = s; }}; };
        auto dbl = [](const char* k, double& v) { return Field{k, [&v] { char t[32]; std::snprintf(t, sizeof t, "%.6f", v); return std::string(t); }, [&v](const std::string& s) { try { v = std::stod(s); } catch (...) {} }}; };
        return {fieldInt("quelle", kind_, 0, 3), fieldInt("stick", device_, 0, 15), fieldAtomicDouble("frequenz_hz", freqHz_), fieldInt("rate", rateIdx_, 0, kRateCount - 1),
                fieldInt("kurzwelle", hfMode_, 0, 2), fieldInt("verstaerkung_zehntel_db", gainTenth_, -2, 600), fieldBool("rtl_agc", rtlAgc_),
                fieldInt("ppm", ppm_, -200, 200), fieldBool("bias_t", biasTee_), fieldBool("netz_bias_t", netBias_), fieldInt("netz_kw", netHf_, 0, 2), fieldInt("netz_ppm", netPpm_, -200, 200), fieldInt("automatik", agMode_, 0, 2),
                str("netz_rechner", netHost_), fieldInt("netz_port", netPort_, 0, 65535), str("kiwi", kiwiHost_), str("kiwi_name", kiwiName_),
                fieldBool("kiwi_agc", kiwiAgc_), dbl("kiwi_verstaerkung", kiwiGain_), dbl("breite", lat_), dbl("laenge", lon_)};
    }
    static Field fieldAtomicDouble(const char* k, std::atomic<double>& v) {
        return {k, [&v] { char t[32]; std::snprintf(t, sizeof t, "%.0f", v.load()); return std::string(t); },
                [&v](const std::string& s) { try { v.store(std::stod(s)); } catch (...) {} }};
    }
    // tests
    void testSetKind(int k, const std::string& host, int port) { kind_ = k; if (k == kKiwi) kiwiHost_ = host + ":" + std::to_string(port); else { netHost_ = host; netPort_ = port; } }
    double testFreq() const { return freqHz_.load(); }
    double testRate() const { return kRates[std::clamp(rateIdx_, 0, kRateCount - 1)]; }
    double testLiveRate() const { return rate_.load(); }

private:
    rtlsdr_dev_t* dev_ = nullptr;
    std::thread thread_;
    IqRing ring_;
    std::unique_ptr<dect2::IqSource> net_;
    std::unique_ptr<dect2::IqRing> netRing_;
    dect2::TuneSettings ts_;
    std::atomic<bool> open_{false};
    std::atomic<double> freqHz_{100.0e6};
    std::atomic<double> rate_{2048000};
    double acc_ = 0;
    bool primed_ = false;
    std::atomic<uint32_t> underruns_{0}, dropped_{0};
    int kind_ = kUsb, device_ = 0, rateIdx_ = 4, hfMode_ = 0, gainTenth_ = sticks::kGainStick, ppm_ = 0, usedIdx_ = 0, netPort_ = 0, agMode_ = 0;
    bool rtlAgc_ = false, biasTee_ = false, biasOn_ = false, kiwiAgc_ = true, netBias_ = false;
    int netHf_ = 0, netPpm_ = 0;   // rtl_tcp: HF input (0 auto, 1 I, 2 Q), correction   // ppm_ / biasTee_: only from old chains (now the stick's)
    double kiwiGain_ = 50, lat_ = 51.0, lon_ = 10.0;
    std::string netHost_, kiwiHost_, kiwiName_, filter_, netAddr_;
    unsigned cfgVer_ = 0;
    mutable std::mutex mu_;
    std::string error_, model_, tuner_, profileId_, radioKey_;
    std::vector<int> gains_;
    // automatic gain
    dect2::ag::GainMeter meter_;
    dect2::ag::AutoGainController ag_;
    dect2::ag::RadioProfile profile_;
    dect2::ag::ModeTarget target_;
    bool agActive_ = false;
    double agGainDb_ = 30, agSavedAt_ = 0;
    std::string agResult_;
};

}  // namespace

Module* makeRtlSdr() { return new SdrModule(); }
void sdrTestSetSource(Module* m, int kind, const std::string& host, int port) { if (auto* s = dynamic_cast<SdrModule*>(m)) s->testSetKind(kind, host, port); }
bool sdrTestTune(Module* m, double centre, double minRate, std::string* why) { auto* s = dynamic_cast<SdrModule*>(m); return s && s->tuneTo(centre, minRate, why); }
double sdrTestFreq(Module* m) { auto* s = dynamic_cast<SdrModule*>(m); return s ? s->testFreq() : 0; }
double sdrTestRate(Module* m) { auto* s = dynamic_cast<SdrModule*>(m); return s ? s->testRate() : 0; }
double sdrTestLiveRate(Module* m) { auto* s = dynamic_cast<SdrModule*>(m); return s ? s->testLiveRate() : 0; }

}  // namespace sw
