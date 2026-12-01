// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk module: general receiver (IQ in, sound out). AM through OnAir's AM processor; USB, LSB, CW, NFM and WFM after OnAir's
// general receiver: mix the channel to 0 Hz, halve the rate in steps, resample to the channel rate, a shifted low-pass as the
// channel filter, demodulate. The sound goes through a small buffer whose fill steers the resampler a little (the IQ source's
// clock and the PC's clock may differ).
#include "modules.h"
#include "core/rigctl.h"
#include "dect2/dsp/exact_resampler.h"
#include "dect2/dsp/iq_dsp.h"
#include "dect2/general/am_proc.h"
#include "dect2/general/noise_blanker.h"
#include "ui/widgets.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <map>
#include <mutex>
#include <vector>

namespace sw {

// ---------------------------------------------------------------- receivers show where they listen (spectrum explorers draw it)

namespace {
std::mutex gMarkMu;
std::map<int, RxMark> gMarks;
}
void publishRxMark(const RxMark& m) { std::lock_guard<std::mutex> lk(gMarkMu); gMarks[m.id] = m; }
void dropRxMark(int id) { std::lock_guard<std::mutex> lk(gMarkMu); gMarks.erase(id); }
std::vector<RxMark> rxMarks() {
    std::lock_guard<std::mutex> lk(gMarkMu);
    std::vector<RxMark> v;
    for (auto& [k, m] : gMarks) v.push_back(m);
    return v;
}

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr float kOutLevel = 0.5f;

enum Mode { MAm = 0, MUsb, MLsb, MCw, MNfm, MWfm, MCount };
const char* const kModeNames[] = {"AM", "USB", "LSB", "CW", "NFM", "WFM (UKW-Rundfunk)"};
const char* const kModeShort[] = {"AM", "USB", "LSB", "CW", "NFM", "WFM"};
// channel widths per mode (Hz); OnAir's presets
const int kSsbW[] = {1800, 2400, 2700, 3000};
const char* const kSsbWn[] = {"1,8 kHz", "2,4 kHz", "2,7 kHz", "3,0 kHz"};
const int kCwW[] = {200, 500, 1000};
const char* const kCwWn[] = {"200 Hz", "500 Hz", "1 kHz"};
const int kNfmW[] = {6250, 12500, 25000};
const char* const kNfmWn[] = {"6,25 kHz", "12,5 kHz", "25 kHz"};
const char* const kDetNames[] = {"automatisch", "Hüllkurve", "Synchron (beide Seitenbänder)", "Synchron oberes", "Synchron unteres"};
const char* const kStepNames[] = {"10 Hz", "100 Hz", "1 kHz", "5 kHz", "9 kHz", "10 kHz", "12,5 kHz", "25 kHz", "100 kHz"};
const double kSteps[] = {10, 100, 1000, 5000, 9000, 10000, 12500, 25000, 100000};

struct Cfg {
    int mode = MAm, ssbW = 2, cwW = 1, nfmW = 1, pitch = 700;
    bool agc = true, sqOn = false, nb = false, follow = true;
    float gainDb = 20, sqDb = -60, nbDb = 12;
    // AM processor
    bool amAuto = true; int amDet = 0, amBw = 0, amNr = -1, amNotch = -1; bool amEnhance = false;
};

class Receiver : public Module, public RigTarget {
public:
    Receiver() { fifo_.assign(1 << 15, 0.f); }
    ~Receiver() override { dropRxMark(id); }
    const char* typeId() const override { return "receiver"; }
    std::vector<PortDesc> inputs() const override { return {{"IQ", PortType::IQ}}; }
    std::vector<PortDesc> outputs() const override { return {{"Audio", PortType::Audio}}; }

    // ------------------------------------------------ the channel edges (Hz, relative to the tuned frequency)
    static void edges(const Cfg& c, double& lo, double& hi) {
        switch (c.mode) {
        case MAm: lo = -4500; hi = 4500; break;
        case MUsb: lo = 300; hi = 300 + kSsbW[c.ssbW]; break;
        case MLsb: lo = -300 - kSsbW[c.ssbW]; hi = -300; break;
        case MCw: lo = -kCwW[c.cwW] / 2.0; hi = kCwW[c.cwW] / 2.0; break;
        case MNfm: lo = -kNfmW[c.nfmW] / 2.0; hi = kNfmW[c.nfmW] / 2.0; break;
        default: lo = -90000; hi = 90000; break;
        }
    }

    void build(double inRate) {
        built_ = false;
        curRate_ = inRate;
        if (inRate <= 0) return;
        const bool wide = cfg_.mode == MWfm;
        demodRate_ = wide ? 240000.0 : 48000.0;
        if (inRate < demodRate_) demodRate_ = wide ? inRate : 48000.0;
        const double pass = wide ? 115000.0 : 26000.0;
        dec_.configure(inRate, std::min(pass, 0.45 * inRate), demodRate_ * (wide ? 1.0 : 2.0));
        if (!rs_.configure(dec_.outRate(), demodRate_)) return;
        nominalStep_ = rs_.step();
        design();
        if (wide) audLp_.design(121, 15000.0 / demodRate_, (int)std::lround(demodRate_ / kRate));
        else audLp_.design(127, 3000.0 / demodRate_, 1);   // NFM: speech band (OnAir 4.0)
        carK_ = 1 - std::exp(-1.0 / (0.05 * demodRate_));
        relEnv_ = 1 - std::exp(-1.0 / (0.5 * demodRate_));
        deAl_ = (float)(1 - std::exp(-1.0 / (kRate * 50e-6)));   // 50 µs de-emphasis (Europe), at 48 kHz
        amp_.configure(48000.0);
        nco_.reset(); dec_.reset(); rs_.reset(); chan_.reset(); meter_.reset(); audLp_.reset(); amp_.reset(); nb_.reset();
        prev_ = cf32(0, 0); car_ = 0; carInit_ = false; env_ = 0; bfoPh_ = 0; dcX_ = dcY_ = deY_ = 0;
        mixHz_ = 1e300;
        built_ = true;
    }
    void design() {
        double lo, hi;
        edges(cfg_, lo, hi);
        const double w = hi - lo;
        const bool wide = cfg_.mode == MWfm;
        const int T = wide ? 63 : w < 1500 ? 511 : 255;
        chan_.design(dect2::iq::kaiserLowpass(T, 0.5 * w / demodRate_, 7.0), 0.5 * (lo + hi), demodRate_);
        // the level meter and the squelch look at the channel (AM: +-4.5 kHz; the AM processor filters on its own)
        meter_.design(dect2::iq::kaiserLowpass(wide ? 63 : 255, 0.5 * w / demodRate_, 7.0), 0.5 * (lo + hi), demodRate_);
        chanLo_.store(lo); chanHi_.store(hi);
    }

    void process(const Signal* const* in, Signal* out) override {
        float* o = out[0].audio.data();
        const Signal* s = in[0];
        if (cfgDirty_.exchange(false)) {
            std::lock_guard<std::mutex> lk(cfgMu_);
            const Cfg old = cfg_;
            cfg_ = cfgSet_;
            if (cfg_.mode != old.mode) built_ = false;
            else if (built_) design();
            dect2::AmProcConfig ac;
            ac.autoQuality = cfg_.amAuto; ac.detector = cfg_.amDet - 1; ac.bandwidthHz = cfg_.amBw; ac.nr = cfg_.amNr; ac.notch = cfg_.amNotch; ac.enhance = cfg_.amEnhance;
            ac.agc = cfg_.agc; ac.gainDb = cfg_.gainDb;
            amp_.setConfig(ac);
            nb_.setThresholdDb(cfg_.nbDb);
            gLin_ = std::pow(10.0, cfg_.gainDb / 20.0);
        }
        if (!s || s->silent || s->iqRate <= 0) {
            std::fill(out[0].audio.begin(), out[0].audio.end(), 0.f);
            out[0].silent = true;
            inRange_.store(s != nullptr && !s->silent);
            return;
        }
        // a click in a spectrum explorer further up
        if (s->markSeq != 0 && s->markSeq != lastMark_) {
            lastMark_ = s->markSeq;
            if (follow_.load(std::memory_order_relaxed)) {
                freqHz_.store(s->markHz);
                if (s->markMode >= 0 && s->markMode < (int)MCount) pendingMode_.store(s->markMode);   // the UI thread takes it over (drawWindows)
            }
        }
        centreHz_.store(s->centreHz);
        rateIn_.store(s->iqRate);
        if (!built_ || s->iqRate != curRate_) build(s->iqRate);
        if (!built_) { std::fill(out[0].audio.begin(), out[0].audio.end(), 0.f); out[0].silent = true; return; }
        const double off = freqHz_.load(std::memory_order_relaxed) - s->centreHz;
        const bool inside = std::fabs(off) < 0.5 * s->iqRate * 0.95;
        inRange_.store(inside);
        if (off != mixHz_) { mixHz_ = off; nco_.set(off, curRate_); }
        // mix, decimate, (blank), resample
        mixed_.resize(s->iq.size());
        for (size_t i = 0; i < s->iq.size(); i++) {
            cf32 v = s->iq[i];
            if (!std::isfinite(v.real()) || !std::isfinite(v.imag())) v = cf32(0, 0);
            mixed_[i] = nco_.mix(v);
        }
        decd_.clear();
        dec_.process(mixed_.data(), mixed_.size(), decd_);
        if (cfg_.nb && cfg_.mode != MAm) nb_.process(decd_, dec_.outRate());
        base_.clear();
        rs_.process(decd_.data(), decd_.size(), base_);
        // level of the channel
        double pw = 0;
        for (const cf32 v : base_) { const cf32 z = meter_.push(v); pw += std::norm(z); }
        if (!base_.empty()) {
            const float db = (float)(10.0 * std::log10(pw / (double)base_.size() + 1e-20));
            levelDb_ = levelDb_ < -190.f ? db : levelDb_ + 0.3f * (db - levelDb_);
            levelOut_.store(levelDb_);
        }
        // squelch (hysteresis 3 dB)
        if (!cfg_.sqOn || !inside) sqOpen_ = inside;
        else if (levelDb_ > cfg_.sqDb) { sqOpen_ = true; hang_ = cfg_.mode == MCw ? 50 : 25; }
        else if (levelDb_ < cfg_.sqDb - 3.f) { if (hang_ > 0) hang_--; else sqOpen_ = false; }
        sqOut_.store(sqOpen_);
        // demodulate into the sound buffer
        if (cfg_.mode == MAm) {
            amOut_.clear();
            amp_.process(base_.data(), base_.size(), amOut_);
            for (float a : amOut_) emit(a);
            if (++statTick_ >= 20) {
                statTick_ = 0;
                std::lock_guard<std::mutex> lk(statMu_);
                amStat_ = amp_.status();
            }
        } else {
            for (const cf32 v : base_) demod(chan_.push(v));
        }
        // the sound buffer: about 40 ms; its fill steers the resampler a little
        const long fill = (long)(fw_ - fr_);
        const long target = 4 * kBlock;
        if (!primed_ && fill >= target) primed_ = true;
        if (fill > 25 * kBlock) { fr_ = fw_ - (uint64_t)target; }
        if (primed_ && fill >= kBlock) {
            for (int i = 0; i < kBlock; i++) { const float a = fifo_[(size_t)(fr_++ & (fifo_.size() - 1))]; o[2 * i] = a; o[2 * i + 1] = a; }
            out[0].silent = false;
        } else {
            std::fill(out[0].audio.begin(), out[0].audio.end(), 0.f);
            out[0].silent = !primed_;
            if (primed_) { primed_ = false; underruns_.fetch_add(1); }
        }
        // only a lasting difference counts (dead band 1.5 blocks), and the pitch moves by at most 0.1 %: the IQ source already
        // follows the PC clock, this only takes up what is left
        fillSm_ += 0.02 * ((double)(fw_ - fr_) - fillSm_);
        const double dev = fillSm_ - target, band = 1.5 * kBlock;
        const double e = std::fabs(dev) <= band ? 0.0 : std::clamp((dev - std::copysign(band, dev)) / target * 0.002, -0.001, 0.001);
        if (!rs_.passthrough()) rs_.setStep(nominalStep_ * (1.0 + e));
    }

    void put(float a) {
        fifo_[(size_t)(fw_++ & (fifo_.size() - 1))] = a;
        if (fw_ - fr_ > fifo_.size()) fr_ = fw_ - fifo_.size();
    }
    void emit(float a) {
        ramp_ += std::clamp((sqOpen_ ? 1.f : 0.f) - ramp_, -1.f / 240, 1.f / 240);   // 5 ms
        put(std::clamp(a * ramp_, -1.f, 1.f));
    }
    // one channel sample at the channel rate
    void demod(cf32 z) {
        switch (cfg_.mode) {
        case MNfm: case MWfm: {
            const cf32 d = z * std::conj(prev_);
            prev_ = z;
            const double f = std::atan2((double)d.imag(), (double)d.real()) * demodRate_ / (2 * kPi);
            float y;
            if (!audLp_.push((float)(f / (cfg_.mode == MNfm ? 5000.0 : 75000.0) * kOutLevel), y)) return;
            const float hp = y - dcX_ + (float)(1 - 2 * kPi * 20 / kRate) * dcY_;   // DC (a station off the channel)
            dcX_ = y; dcY_ = hp;
            float a = hp;
            if (cfg_.mode == MWfm) { deY_ += deAl_ * (hp - deY_); a = deY_; }
            emit(a * (float)(cfg_.agc ? 1.0 : gLin_ / 10.0));
            return;
        }
        default: {   // USB, LSB, CW: the real part (CW moved up by the pitch)
            cf32 v = z;
            if (cfg_.mode == MCw) {
                v *= cf32((float)std::cos(bfoPh_), (float)std::sin(bfoPh_));
                bfoPh_ += 2 * kPi * cfg_.pitch / demodRate_;
                if (bfoPh_ > 2 * kPi) bfoPh_ -= 2 * kPi;
            }
            const double m = std::abs(z);
            env_ += (m > env_ ? 0.05 : relEnv_) * (m - env_);
            emit((float)(cfg_.agc ? v.real() * kOutLevel / (env_ + 1e-6) : v.real() * gLin_));
            return;
        }
        }
    }

    // ------------------------------------------------ UI
    void changed() { std::lock_guard<std::mutex> lk(cfgMu_); cfgSet_ = ui_; cfgDirty_.store(true); }
    void applySettings() override { changed(); }

    void freqLine(bool big) {
        const double f = freqHz_.load();
        char t[48];
        const long long hz = std::llround(f);
        std::snprintf(t, sizeof t, "%lld.%03lld.%03lld", hz / 1000000, (hz / 1000) % 1000, hz % 1000);
        ImGui::PushFont(fonts().mono, big ? ImGui::GetFontSize() * 1.6f : 0.f);
        ImGui::TextColored(col::v(inRange_.load() ? col::accent : col::warn), "%s Hz", t);
        ImGui::PopFont();
    }
    bool drawSettings() override {
        const float dpi = ImGui::GetStyle().FontScaleDpi;
        bool ch = false;
        if (!onStage) freqLine(true);   // on the stage the frequency stands large above
        if (!inRange_.load()) {
            ImGui::PushStyleColor(ImGuiCol_Text, col::warn);
            ImGui::TextWrapped("Die Frequenz liegt außerhalb dessen, was die IQ-Quelle gerade liefert (Mitte %.4f MHz, Breite %.0f kHz).",
                               centreHz_.load() / 1e6, rateIn_.load() / 1e3);
            ImGui::PopStyleColor();
        }
        double khz = freqHz_.load() / 1e3;
        ui::label("Frequenz");
        ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x);
        if (ImGui::InputDouble("##f", &khz, 0, 0, "%.3f kHz", ImGuiInputTextFlags_EnterReturnsTrue) || ImGui::IsItemDeactivatedAfterEdit()) { freqHz_.store(khz * 1e3); ch = true; }
        ch |= ui::comboI("Raster", "##step", &step_, kStepNames, 9);
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * dpi);
        if (ImGui::Button("  <  ")) { tune(-1); ch = true; }
        ImGui::SameLine();
        if (ImGui::Button("  >  ")) { tune(+1); ch = true; }
        ImGui::SameLine();
        if (ImGui::Button("auf Mitte")) { freqHz_.store(centreHz_.load()); ch = true; }
        ui::label("Folgt Klicks");
        bool fol = follow_.load();
        if (ui::toggle("##fol", &fol)) { follow_.store(fol); ch = true; }
        ImGui::SameLine(); ui::help("Ein Klick in einen Spektrum-Explorer vor diesem Empfänger stimmt ihn ab.");

        ui::heading("Betriebsart");
        bool cfgCh = ui::comboI("Art", "##mode", &ui_.mode, kModeNames, MCount);
        if (ui_.mode == MUsb || ui_.mode == MLsb) cfgCh |= ui::comboI("Breite", "##ssbw", &ui_.ssbW, kSsbWn, 4);
        if (ui_.mode == MCw) {
            cfgCh |= ui::comboI("Breite", "##cww", &ui_.cwW, kCwWn, 3);
            float p = (float)ui_.pitch;
            if (ui::sliderF("Tonhöhe", "##pitch", &p, 300.f, 1200.f, "%.0f Hz")) { ui_.pitch = (int)p; cfgCh = true; }
        }
        if (ui_.mode == MNfm) cfgCh |= ui::comboI("Breite", "##nfmw", &ui_.nfmW, kNfmWn, 3);
        if (ui_.mode == MAm) {
            ui::label("Automatik");
            cfgCh |= ui::toggle("##amauto", &ui_.amAuto);
            ImGui::SameLine(); ui::help("Der AM-Prozessor wählt Demodulator, Seitenband, Bandbreite, Rauschminderung und Kerben selbst.");
            if (!ui_.amAuto) {
                cfgCh |= ui::comboI("Demodulator", "##amdet", &ui_.amDet, kDetNames, 5);
                float bw = (float)ui_.amBw;
                if (ui::sliderF("NF-Bandbreite", "##ambw", &bw, 0.f, 10000.f, bw < 1 ? "automatisch" : "%.0f Hz")) { ui_.amBw = bw < 2500 ? 0 : (int)bw; cfgCh = true; }
                float nr = (float)ui_.amNr;
                if (ui::sliderF("Rauschminderung", "##amnr", &nr, -1.f, 100.f, nr < 0 ? "automatisch" : nr < 1 ? "aus" : "%.0f")) { ui_.amNr = (int)nr; cfgCh = true; }
            }
            ui::label("Pfeiftöne");
            bool notch = ui_.amNotch != 0;
            if (ui::toggle("##amnotch", &notch)) { ui_.amNotch = notch ? -1 : 0; cfgCh = true; }
            ImGui::SameLine(); ui::help("Kerbt Pfeiftöne (Überlagerungen benachbarter Sender) und Netzbrummen automatisch weg. Aus: auch gewollte Dauertöne bleiben.");
            ui::label("Höhen ergänzen");
            cfgCh |= ui::toggle("##amenh", &ui_.amEnhance);
        }
        ui::heading("Pegel");
        ui::label("AGC");
        cfgCh |= ui::toggle("##agc", &ui_.agc);
        if (!ui_.agc) cfgCh |= ui::sliderF("Verstärkung", "##gain", &ui_.gainDb, -20.f, 60.f, "%.0f dB");
        ui::label("Rauschsperre");
        cfgCh |= ui::toggle("##sq", &ui_.sqOn);
        if (ui_.sqOn) cfgCh |= ui::sliderF("öffnet ab", "##sqdb", &ui_.sqDb, -120.f, 0.f, "%.0f dBFS");
        if (ui_.mode != MAm) {
            ui::label("Störaustaster");
            cfgCh |= ui::toggle("##nb", &ui_.nb);
            if (ui_.nb) cfgCh |= ui::sliderF("Schwelle", "##nbdb", &ui_.nbDb, 6.f, 30.f, "%.0f dB");
        }
        if (cfgCh) { changed(); ch = true; }
        // meters
        char t[160];
        std::snprintf(t, sizeof t, "Kanalpegel %.1f dBFS  ·  Sperre %s  ·  Aussetzer %u", levelOut_.load(), sqOut_.load() ? "offen" : "zu", underruns_.load());
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextUnformatted(t); ImGui::PopStyleColor();
        if (ui_.mode == MAm) {
            dect2::AmProcStatus st;
            { std::lock_guard<std::mutex> lk(statMu_); st = amStat_; }
            const char* det[] = {"Hüllkurve", "synchron", "synchron oberes SB", "synchron unteres SB"};
            std::snprintf(t, sizeof t, "Träger %s%s  ·  %s  ·  NF %.0f Hz  ·  Rauschabstand %.0f dB", st.carrier ? "da" : "fehlt",
                          st.locked ? " (eingerastet)" : "", det[std::clamp(st.detector, 0, 3)], st.bandwidthHz, st.snrDb);
            ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextWrapped("%s", t); ImGui::PopStyleColor();
            if (!st.text.empty()) { ImGui::PushStyleColor(ImGuiCol_Text, col::faint); ImGui::TextWrapped("%s", st.text.c_str()); ImGui::PopStyleColor(); }
        }
        return ch;
    }
    void tune(int dir) {
        const double st = kSteps[std::clamp(step_, 0, 8)];
        const double f = freqHz_.load();
        freqHz_.store(dir > 0 ? (std::floor(f / st + 1e-9) + 1) * st : (std::ceil(f / st - 1e-9) - 1) * st);
    }
    void drawWindows() override {
        const int pm = pendingMode_.exchange(-1);
        if (pm >= 0 && pm != ui_.mode) { ui_.mode = pm; changed(); }
        RxMark m;
        m.id = id; m.hz = freqHz_.load(); m.lo = chanLo_.load(); m.hi = chanHi_.load();
        m.label = title.empty() ? kModeShort[ui_.mode] : title + " · " + kModeShort[ui_.mode];
        publishRxMark(m);
    }
    float boxViewHeight() const override { return 22.f; }
    void drawBox(void* d, float x0, float y0, float x1, float y1) override {
        auto* dl = static_cast<ImDrawList*>(d);
        dl->AddRectFilled(ImVec2(x0, y0), ImVec2(x1, y1), col::rgb(19, 22, 27), 4);
        const float t = std::clamp((levelOut_.load() + 120.f) / 120.f, 0.f, 1.f);
        dl->AddRectFilled(ImVec2(x0 + 2, y1 - 5), ImVec2(x0 + 2 + (x1 - x0 - 4) * t, y1 - 2), sqOut_.load() ? col::accent : col::faint, 2);
        char s[48];
        const long long hz = std::llround(freqHz_.load());
        std::snprintf(s, sizeof s, "%lld.%03lld.%03lld  %s", hz / 1000000, (hz / 1000) % 1000, hz % 1000, kModeShort[ui_.mode]);
        dl->AddText(fonts().mono, 0.f, ImVec2(x0 + 4, y0 + 1), inRange_.load() ? col::text : col::warn, s);
    }
    std::string status() const override {
        char t[64]; std::snprintf(t, sizeof t, "%.1f dBFS%s", levelOut_.load(), ui_.sqOn && !sqOut_.load() ? "  ·  Sperre zu" : "");
        return t;
    }
    std::vector<Field> fields() override {
        return {{"frequenz_hz", [this] { char t[32]; std::snprintf(t, sizeof t, "%.0f", freqHz_.load()); return std::string(t); },
                 [this](const std::string& s) { try { freqHz_.store(std::stod(s)); } catch (...) {} }},
                fieldInt("art", ui_.mode, 0, MCount - 1), fieldInt("ssb_breite", ui_.ssbW, 0, 3), fieldInt("cw_breite", ui_.cwW, 0, 2),
                fieldInt("nfm_breite", ui_.nfmW, 0, 2), fieldInt("cw_ton_hz", ui_.pitch, 300, 1200), fieldBool("agc", ui_.agc),
                fieldFloat("verstaerkung_db", ui_.gainDb, -20.f, 60.f), fieldBool("sperre", ui_.sqOn), fieldFloat("sperre_db", ui_.sqDb, -120.f, 0.f),
                fieldBool("stoeraustaster", ui_.nb), fieldFloat("stoeraustaster_db", ui_.nbDb, 6.f, 30.f), fieldBool("am_automatik", ui_.amAuto),
                fieldInt("am_demodulator", ui_.amDet, 0, 4), fieldInt("am_bandbreite", ui_.amBw, 0, 10000), fieldInt("am_rauschminderung", ui_.amNr, -1, 100), fieldInt("am_kerben", ui_.amNotch, -1, 0),
                fieldBool("am_hoehen", ui_.amEnhance), fieldInt("raster", step_, 0, 8), fieldAtomicBool("folgt_klicks", follow_)};
    }

    // for tests
    // rigctl (WSJT-X, fldigi ...): the dial is the receiver's frequency; outside the IQ band the SDR in front is moved along
    double rigFreq() const override { return freqHz_.load(); }
    bool rigSetFreq(double hz, std::string* why) override {
        freqHz_.store(hz);
        const double c = centreHz_.load(), half = rateIn_.load() * 0.45;
        if (c > 0 && half > 0 && std::fabs(hz - c) > half - 15e3)
            if (IqTunable* t = iqTunableFor(id)) return t->tuneTo(hz + std::min(100e3, half * 0.5), 0, why);   // the signal a little off the middle (the spike)
        return true;
    }
    std::string rigMode() const override {
        static const char* const m[] = {"AM", "USB", "LSB", "CW", "FM", "WFM"};
        return m[std::clamp(ui_.mode, 0, (int)MCount - 1)];
    }
    int rigPassband() const override {
        switch (ui_.mode) {
        case MUsb: case MLsb: return kSsbW[std::clamp(ui_.ssbW, 0, 3)];
        case MCw: return (int)kCwW[std::clamp(ui_.cwW, 0, 2)];
        case MAm: return 6000;
        case MNfm: return 12500;
        default: return 200000;
        }
    }
    bool rigSetMode(const std::string& mode, int passband) override {
        int m = -1;
        if (mode == "AM" || mode == "SAM" || mode == "AMS") m = MAm;
        else if (mode == "USB" || mode == "PKTUSB" || mode == "DIGU") m = MUsb;
        else if (mode == "LSB" || mode == "PKTLSB" || mode == "DIGL") m = MLsb;
        else if (mode == "CW" || mode == "CWR") m = MCw;
        else if (mode == "FM" || mode == "PKTFM") m = MNfm;
        else if (mode == "WFM") m = MWfm;
        if (m < 0) return false;
        ui_.mode = m;
        if ((m == MUsb || m == MLsb) && passband > 0) { int best = 0; for (int i = 0; i < 4; i++) if (std::abs(kSsbW[i] - passband) < std::abs(kSsbW[best] - passband)) best = i; ui_.ssbW = best; }
        changed();
        return true;
    }
    void setForTest(int mode, double hz) { ui_.mode = mode; ui_.amNotch = 0; freqHz_.store(hz); changed(); }

private:
    Cfg ui_, cfgSet_, cfg_;
    std::mutex cfgMu_;
    std::atomic<bool> cfgDirty_{true};
    std::atomic<double> freqHz_{7100000.0}, centreHz_{0}, rateIn_{0}, chanLo_{-4500}, chanHi_{4500};
    std::atomic<bool> follow_{true}, inRange_{false}, sqOut_{false};
    std::atomic<int> pendingMode_{-1};
    std::atomic<float> levelOut_{-200.f};
    std::atomic<uint32_t> underruns_{0};
    int step_ = 2;
    uint32_t lastMark_ = 0;
    // processing
    bool built_ = false;
    double curRate_ = 0, demodRate_ = 48000, mixHz_ = 1e300, nominalStep_ = 1, fillSm_ = 0;
    dect2::iq::Nco nco_;
    dect2::iq::Decimator dec_;
    dect2::ExactResampler rs_;
    dect2::iq::ComplexFir chan_, meter_;
    dect2::iq::RealFir audLp_;
    dect2::NoiseBlanker nb_;
    dect2::AmProcessor amp_;
    std::vector<cf32> mixed_, decd_, base_;
    std::vector<float> amOut_;
    cf32 prev_{0, 0};
    double car_ = 0, carK_ = 0, env_ = 0, relEnv_ = 0, bfoPh_ = 0, gLin_ = 10;
    bool carInit_ = false;
    float dcX_ = 0, dcY_ = 0, deY_ = 0, deAl_ = 1, ramp_ = 0, levelDb_ = -200.f;
    bool sqOpen_ = true, primed_ = false;
    int hang_ = 0, statTick_ = 0;
    std::vector<float> fifo_;
    uint64_t fw_ = 0, fr_ = 0;
    std::mutex statMu_;
    dect2::AmProcStatus amStat_;
};

}  // namespace

Module* makeReceiver() { return new Receiver(); }
void receiverSetForTest(Module* m, int mode, double hz) { static_cast<Receiver*>(m)->setForTest(mode, hz); }

}  // namespace sw
