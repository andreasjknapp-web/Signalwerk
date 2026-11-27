// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk module: RTL-SDR stick as IQ source (RTL-SDR Blog V3 and V4, Nooelec NESDR SMArt v5 and other RTL2832U sticks).
// The RTL-SDR Blog driver is built in (V4: its upconverter for short wave; V3 / NESDR: direct sampling below 24 MHz on its own).
// A USB thread fills a lock-free ring; process() takes about rate / 100 samples per block and keeps the ring near 40 ms, so the
// stick's clock and the PC's clock may differ without the ring running empty or full.
#include "modules.h"
#include "ui/widgets.h"
#include "rtl-sdr.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace sw {
namespace {

// single producer (USB thread), single consumer (processing thread)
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

class RtlSdrModule : public Module {
public:
    RtlSdrModule() { ring_.init(1u << 21); scan(); }
    ~RtlSdrModule() override { stop(); }
    const char* typeId() const override { return "rtl_sdr"; }
    std::vector<PortDesc> outputs() const override { return {{"IQ", PortType::IQ}}; }

    void scan() {
        names_.clear();
        const uint32_t n = rtlsdr_get_device_count();
        for (uint32_t i = 0; i < n; i++) {
            char m[256] = {0}, p[256] = {0}, s[256] = {0};
            rtlsdr_get_device_usb_strings(i, m, p, s);
            std::string t = std::string(m) + " " + p;
            if (s[0]) t += std::string("  (") + s + ")";
            if (!m[0] && !p[0]) t = rtlsdr_get_device_name(i);
            names_.push_back(t);
        }
    }

    bool start(std::string* error) override {
        stop();
        ring_.reset(); primed_ = false; acc_ = 0;
        std::string e;
        const int count = (int)rtlsdr_get_device_count();
        if (count == 0) e = "Kein RTL-SDR-Stick gefunden. Unter Windows braucht der Stick einmal den WinUSB-Treiber (mit Zadig, siehe LIESMICH).";
        else {
            const int idx = std::clamp(device_, 0, count - 1);
            if (rtlsdr_open(&dev_, (uint32_t)idx) < 0 || !dev_) {
                dev_ = nullptr;
                e = "Der Stick lässt sich nicht öffnen: Treiber mit Zadig auf WinUSB stellen, oder ein anderes Programm benutzt ihn gerade.";
            }
        }
        if (!dev_) {
            { std::lock_guard<std::mutex> lk(mu_); error_ = e; }
            if (error) *error = e;
            return false;
        }
        char m[256] = {0}, p[256] = {0}, s[256] = {0};
        rtlsdr_get_usb_strings(dev_, m, p, s);
        const char* tuners[] = {"unbekannt", "E4000", "FC0012", "FC0013", "FC2580", "R820T/R860", "R828D"};
        const int tt = (int)rtlsdr_get_tuner_type(dev_);
        std::string model = std::string(m) + " " + p;
        if (std::strstr(p, "Blog V4")) model = "RTL-SDR Blog V4";
        else if (std::strstr(m, "RTLSDRBlog")) model = "RTL-SDR Blog V3";
        else if (std::strstr(m, "Nooelec") || std::strstr(p, "NESDR")) model = std::string("Nooelec ") + p;
        const int ng = rtlsdr_get_tuner_gains(dev_, nullptr);
        std::vector<int> g(ng > 0 ? (size_t)ng : 0);
        if (ng > 0) rtlsdr_get_tuner_gains(dev_, g.data());
        {
            std::lock_guard<std::mutex> lk(mu_);
            error_.clear();
            model_ = model;
            tuner_ = tuners[std::clamp(tt, 0, 6)];
            gains_ = g;
        }
        rate_ = kRates[std::clamp(rateIdx_, 0, kRateCount - 1)];
        rtlsdr_set_sample_rate(dev_, rate_);
        rtlsdr_set_direct_sampling(dev_, std::clamp(hfMode_, 0, 2));
        if (ppm_ != 0) rtlsdr_set_freq_correction(dev_, ppm_);
        applyTuning();
        applyGain();
        rtlsdr_set_bias_tee(dev_, biasTee_ ? 1 : 0);
        rtlsdr_reset_buffer(dev_);
        running_.store(true);
        const uint32_t bufLen = std::max<uint32_t>(16384, (uint32_t)std::lround(rate_ * 2 * 0.02 / 16384.0) * 16384);
        thread_ = std::thread([this, bufLen] { rtlsdr_read_async(dev_, &RtlSdrModule::cb, this, 12, bufLen); running_.store(false); });
        open_.store(true);
        return true;
    }
    void stop() override {
        open_.store(false);
        if (dev_) {
            if (thread_.joinable()) { rtlsdr_cancel_async(dev_); thread_.join(); }
            if (biasTee_) rtlsdr_set_bias_tee(dev_, 0);
            rtlsdr_close(dev_);
            dev_ = nullptr;
        }
    }
    static void cb(unsigned char* buf, uint32_t len, void* ctx) {
        auto* self = static_cast<RtlSdrModule*>(ctx);
        self->ring_.write(buf, len / 2);
        self->received_.fetch_add(len / 2, std::memory_order_relaxed);
    }

    void process(const Signal* const*, Signal* out) override {
        Signal& o = out[0];
        o.iq.clear();
        o.centreHz = freqHz_.load(std::memory_order_relaxed);
        o.iqRate = rate_;
        o.markSeq = 0;
        if (!open_.load(std::memory_order_relaxed)) { o.silent = true; return; }
        acc_ += rate_ * (double)kBlock / kRate;
        const size_t want = (size_t)acc_;
        acc_ -= (double)want;
        const size_t fill = ring_.fill();
        if (!primed_) {
            if (fill < want * 4) { o.silent = true; return; }
            primed_ = true;
        }
        if (fill > want * 30) { ring_.skip(fill - want * 4); dropped_.fetch_add(1); }   // a long stall: start again near 40 ms
        // take a little more or less to hold about 4 blocks (40 ms) in the ring
        const long err = (long)ring_.fill() - (long)(want * 4);
        long n = (long)want + std::clamp(err / 64, -(long)want / 20, (long)want / 20);
        n = std::clamp(n, 0L, (long)kIqMax);
        o.iq.resize((size_t)n);
        const size_t got = ring_.read(o.iq.data(), (size_t)n);
        o.iq.resize(got);
        if (got < want) { underruns_.fetch_add(1); primed_ = false; }
        o.silent = got == 0;
    }

    void applyTuning() {
        if (!dev_) return;
        const double f = freqHz_.load();
        rtlsdr_set_center_freq(dev_, (uint32_t)std::clamp(f, 0.0, 4.29e9));
    }
    void applyGain() {
        if (!dev_) return;
        if (gainTenth_ < 0) rtlsdr_set_tuner_gain_mode(dev_, 0);
        else { rtlsdr_set_tuner_gain_mode(dev_, 1); rtlsdr_set_tuner_gain(dev_, gainTenth_); }
        rtlsdr_set_agc_mode(dev_, rtlAgc_ ? 1 : 0);
    }

    bool drawSettings() override {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        bool ch = false;
        // device
        ui::label("Stick");
        const std::string shown = names_.empty() ? "kein Stick gefunden" : names_[(size_t)std::clamp(device_, 0, (int)names_.size() - 1)];
        if (ImGui::BeginCombo("##dev", shown.c_str())) {
            for (int i = 0; i < (int)names_.size(); i++)
                if (ImGui::Selectable(names_[(size_t)i].c_str(), i == device_)) { device_ = i; ch = true; if (dev_) start(nullptr); }
            ImGui::EndCombo();
        }
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * dpi);
        if (ImGui::Button("Sticks neu suchen")) scan();
        {
            std::lock_guard<std::mutex> lk(mu_);
            if (!model_.empty() && dev_) {
                ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
                ImGui::Text("%s  ·  Tuner %s", model_.c_str(), tuner_.c_str());
                ImGui::PopStyleColor();
            }
        }
        // frequency
        ui::heading("Frequenz");
        double mhz = freqHz_.load() / 1e6;
        ui::label("Mitte");
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        if (ImGui::InputDouble("##f", &mhz, 0.001, 0.1, "%.6f MHz", ImGuiInputTextFlags_EnterReturnsTrue) || ImGui::IsItemDeactivatedAfterEdit()) {
            setFreq(std::clamp(mhz, 0.024, 1766.0) * 1e6); ch = true;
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
            if (ImGui::SmallButton(sn[i])) { setFreq(std::max(24e3, freqHz_.load() + steps[i])); ch = true; }
            ImGui::PopID();
        }
        ImGui::PushStyleColor(ImGuiCol_Text, col::faint);
        ImGui::TextWrapped("Kurzwelle: der V4 empfängt sie über seinen eingebauten Aufwärtsmischer, V3 und NESDR v5 schalten unter 24 MHz "
                           "von selbst auf Direktabtastung (Antenne dann am Q-Zweig, beim V3 über den normalen Anschluss).");
        ImGui::PopStyleColor();
        // rate and HF
        ui::heading("Empfang");
        if (ui::comboI("Abtastrate", "##rate", &rateIdx_, kRateNames, kRateCount)) { ch = true; if (dev_) start(nullptr); }
        if (ui::comboI("Kurzwelle", "##hf", &hfMode_, kHfNames, 3)) { ch = true; if (dev_) { rtlsdr_set_direct_sampling(dev_, hfMode_); applyTuning(); } }
        // gain
        std::vector<int> gains;
        { std::lock_guard<std::mutex> lk(mu_); gains = gains_; }
        ui::label("Verstärkung");
        bool autoG = gainTenth_ < 0;
        if (ui::toggle("##ga", &autoG)) { gainTenth_ = autoG ? -1 : (gains.empty() ? 297 : gains[gains.size() * 2 / 3]); applyGain(); ch = true; }
        ImGui::SameLine(); ImGui::TextUnformatted(autoG ? "automatisch" : "von Hand");
        if (!autoG) {
            int gi = 0;
            for (int i = 0; i < (int)gains.size(); i++) if (std::abs(gains[(size_t)i] - gainTenth_) < std::abs(gains[(size_t)gi] - gainTenth_)) gi = i;
            ui::label("Stufe");
            ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
            char fmt[32]; std::snprintf(fmt, sizeof fmt, "%.1f dB", gains.empty() ? gainTenth_ / 10.0 : gains[(size_t)gi] / 10.0);
            if (gains.empty()) { float g = gainTenth_ / 10.f; if (ImGui::SliderFloat("##g", &g, 0.f, 49.6f, "%.1f dB")) { gainTenth_ = (int)std::lround(g * 10); applyGain(); ch = true; } }
            else if (ImGui::SliderInt("##g", &gi, 0, (int)gains.size() - 1, fmt)) { gainTenth_ = gains[(size_t)gi]; applyGain(); ch = true; }
        }
        ui::label("RTL-AGC");
        if (ui::toggle("##ragc", &rtlAgc_)) { applyGain(); ch = true; }
        ImGui::SameLine(); ui::help("Die automatische Regelung im RTL2832U-Chip selbst. Hilft manchmal bei Direktabtastung auf Kurzwelle.");
        ui::label("Korrektur");
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        if (ImGui::SliderInt("##ppm", &ppm_, -100, 100, "%d ppm")) { if (dev_) rtlsdr_set_freq_correction(dev_, ppm_); ch = true; }
        ui::label("Bias-T (5 V)");
        if (ui::toggle("##bias", &biasTee_)) { if (dev_) rtlsdr_set_bias_tee(dev_, biasTee_ ? 1 : 0); ch = true; }
        ImGui::SameLine(); ui::help("Speist einen aktiven Antennenverstärker über das Antennenkabel. Nur einschalten, wenn einer dran ist.");
        // health
        char t[160];
        std::snprintf(t, sizeof t, "Puffer %.0f ms  ·  Aussetzer %u  ·  verworfen %u", ring_.fill() * 1000.0 / std::max<uint32_t>(1, rate_),
                      underruns_.load(), ring_.overflows.load() + dropped_.load());
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextUnformatted(t); ImGui::PopStyleColor();
        std::lock_guard<std::mutex> lk(mu_);
        if (!error_.empty()) ImGui::TextColored(col::v(col::bad), "%s", error_.c_str());
        return ch;
    }
    void setFreq(double hz) { freqHz_.store(hz); applyTuning(); }

    std::string status() const override {
        char t[96];
        const double f = freqHz_.load();
        if (f >= 1e6) std::snprintf(t, sizeof t, "%.4f MHz", f / 1e6); else std::snprintf(t, sizeof t, "%.1f kHz", f / 1e3);
        std::string s = t;
        if (!open_.load()) s += "  ·  aus";
        return s;
    }
    bool hasProblem() const override { std::lock_guard<std::mutex> lk(mu_); return !error_.empty(); }
    std::vector<Field> fields() override {
        return {fieldInt("stick", device_, 0, 15), fieldAtomicDouble("frequenz_hz", freqHz_), fieldInt("rate", rateIdx_, 0, kRateCount - 1),
                fieldInt("kurzwelle", hfMode_, 0, 2), fieldInt("verstaerkung_zehntel_db", gainTenth_, -1, 600), fieldBool("rtl_agc", rtlAgc_),
                fieldInt("ppm", ppm_, -200, 200), fieldBool("bias_t", biasTee_)};
    }
    static Field fieldAtomicDouble(const char* k, std::atomic<double>& v) {
        return {k, [&v] { char t[32]; std::snprintf(t, sizeof t, "%.0f", v.load()); return std::string(t); },
                [&v](const std::string& s) { try { v.store(std::stod(s)); } catch (...) {} }};
    }

private:
    rtlsdr_dev_t* dev_ = nullptr;
    std::thread thread_;
    IqRing ring_;
    std::atomic<bool> open_{false}, running_{false};
    std::atomic<double> freqHz_{100.0e6};
    std::atomic<uint32_t> rate_{2048000};
    double acc_ = 0;
    bool primed_ = false;
    std::atomic<uint32_t> underruns_{0}, dropped_{0};
    std::atomic<uint64_t> received_{0};
    int device_ = 0, rateIdx_ = 4, hfMode_ = 0, gainTenth_ = -1, ppm_ = 0;
    bool rtlAgc_ = false, biasTee_ = false;
    std::vector<std::string> names_;
    mutable std::mutex mu_;
    std::string error_, model_, tuner_;
    std::vector<int> gains_;
};

}  // namespace

Module* makeRtlSdr() { return new RtlSdrModule(); }

}  // namespace sw
