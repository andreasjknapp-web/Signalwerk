// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk modules: three measuring instruments from OnAir's tool family, for sound from a receiver:
//   CW-Tastqualität  – speed, dot/dash ratio, gaps, weight, rise and fall times, chirp of a keyed CW tone
//   FSK-Analyse      – symbol rate, shift, levels and modulation index of an FSK signal in the audio (e.g. RTTY on SSB)
//   AFSK-Analyse     – mark and space tones, twist and level of 1200-baud packet (Bell 202) bursts in FM audio
// OnAir's meters take complex baseband from an SDR. Here the audio is turned into it: CW and FSK get the analytic signal (Hilbert filter)
// shifted down by the chosen centre frequency, so a tone at the centre lands at 0 Hz; AFSK takes the audio itself (OnAir's meter
// FM-demodulates first; Signalwerk's copy has an audio mode for this).
// All three pass the sound on unchanged: they can sit anywhere in a chain.
#include "modules.h"
#include "dect2/common/window.h"
#include "dect2/x40/x40_meter.h"
#include "ui/widgets.h"
#include "x40_int.h"
#include <cmath>
#include <cstdio>
#include <deque>
#include <mutex>

namespace sw {
namespace {
using dect2::cf32;

// real audio -> analytic signal shifted down by fc (Hilbert FIR, Kaiser window, as the clarifier fix of the audio control chain)
class AudioToBaseband {
public:
    static constexpr int kTaps = 383;
    AudioToBaseband() {
        for (int i = 0; i < kTaps; i++) {
            const int k = i - kTaps / 2;
            const double t = 2.0 * i / (kTaps - 1) - 1.0;
            const double w = dect2::window::besselI0(5.0 * std::sqrt(std::max(0.0, 1.0 - t * t))) / dect2::window::besselI0(5.0);
            h_[i] = (k % 2 != 0) ? (float)(2.0 / (3.14159265358979323846 * k) * w) : 0.f;
        }
    }
    void setCenter(double hz) { step_ = -2 * 3.14159265358979323846 * hz / kRate; }
    cf32 push(float x) {
        buf_[pos_] = buf_[pos_ + kTaps] = x;
        const float* b = &buf_[pos_ + 1];   // oldest first: b[0] .. b[kTaps-1] (newest)
        float q = 0.f;
        for (int k = 0; k < kTaps; k += 2) q += h_[k] * b[kTaps - 1 - k];
        const float i = b[kTaps - 1 - kTaps / 2];
        pos_ = (pos_ + 1) % kTaps;
        ph_ += step_;
        if (ph_ < -3.14159265358979323846) ph_ += 2 * 3.14159265358979323846;
        if (ph_ > 3.14159265358979323846) ph_ -= 2 * 3.14159265358979323846;
        return cf32(i, q) * cf32((float)std::cos(ph_), (float)std::sin(ph_));
    }
private:
    float h_[kTaps] = {};
    float buf_[2 * kTaps] = {};
    int pos_ = 0;
    double ph_ = 0, step_ = 0;
};

class MeterModule : public Module, public dect2::x40::Sink {
public:
    enum Kind { Cw, Fsk, Afsk };
    explicit MeterModule(Kind k) : kind_(k) {
        center_.store(k == Cw ? 800.f : 1500.f);
        build();
    }
    const char* typeId() const override { return kind_ == Cw ? "cw_keying" : kind_ == Fsk ? "fsk_analysis" : "afsk_analysis"; }
    std::vector<PortDesc> inputs() const override { return {{"Audio", PortType::Audio}}; }
    std::vector<PortDesc> outputs() const override { return {{"Audio", PortType::Audio}}; }

    void process(const Signal* const* in, Signal* out) override {
        if (!in[0]) { std::fill(out[0].audio.begin(), out[0].audio.end(), 0.f); out[0].silent = true; }
        else { out[0].audio = in[0]->audio; out[0].silent = in[0]->silent; }
        if (resetReq_.exchange(false)) { dec_->reset(); clearRows(); }
        const float fc = center_.load(std::memory_order_relaxed);
        if (fc != usedCenter_) { usedCenter_ = fc; bb_.setCenter(fc); }
        for (int i = 0; i < kBlock; i++) {
            const float x = 0.5f * (out[0].audio[(size_t)(2 * i)] + out[0].audio[(size_t)(2 * i + 1)]);
            if (kind_ == Afsk) { work_[(size_t)i] = cf32(x, 0.f); continue; }
            work_[(size_t)i] = bb_.push(x);
        }
        if (kind_ == Fsk) {
            nOut_ = 0;
            pre_.process(work_.data(), kBlock, [&](cf32 a) { dec4_[(size_t)nOut_++] = a; });
            dec_->feed(dec4_.data(), (size_t)nOut_);
        } else {
            dec_->feed(work_.data(), kBlock);
        }
        t_ += (double)kBlock / kRate;
        if (t_ - lastFill_ >= 0.25) {   // readings for the display, taken here where the decoder lives
            lastFill_ = t_;
            dect2::X40Telemetry tel;
            dec_->fill(tel);
            std::lock_guard<std::mutex> lk(mu_);
            headline_ = tel.headline;
            facts_ = tel.facts;
        }
    }

    // Sink (processing thread)
    void row(const char* kind, const std::string& id, const std::string& text, float) override {
        std::lock_guard<std::mutex> lk(mu_);
        char t[32]; const int s = (int)t_;
        std::snprintf(t, sizeof t, "%02d:%02d:%02d", s / 3600, (s / 60) % 60, s % 60);
        rows_.push_front({t, std::string(kind) + " " + id, text});
        if (rows_.size() > 40) rows_.pop_back();
    }
    void good(float, double) override {}
    void bad() override {}
    void energy() override {}
    double now() const override { return t_; }

    bool drawSettings() override {
        bool ch = false;
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
        if (kind_ == Cw) ImGui::TextWrapped("Misst, wie eine CW-Aussendung getastet ist: Tempo, Verhältnis von Strich zu Punkt, Pausen, Gewicht, "
                                            "Flankensteilheit und Chirp. Gesucht wird ein Ton im Bereich ±1,5 kHz um die Mittenfrequenz.");
        if (kind_ == Fsk) ImGui::TextWrapped("Bestimmt Schrittrate, Shift, Zahl der Stufen und Modulationsindex einer FSK-Aussendung im Ton – "
                                             "z. B. RTTY (45,45 Bd, 170 Hz) oder Wetter-RTTY (50 Bd, 450 Hz) im SSB-Empfang. Neue Werte alle 8 s.");
        if (kind_ == Afsk) ImGui::TextWrapped("Für 1200-Baud-Packet (APRS, AX.25) im FM-Ton: misst Mark- und Space-Ton (1200 / 2200 Hz), den "
                                              "Twist und den Pegel jeder Aussendung – z. B. zum Einstellen eines TNC.");
        ImGui::PopStyleColor();
        if (kind_ != Afsk) {
            float c = center_.load();
            if (ui::sliderF("Mittenfrequenz", "##fc", &c, 300.f, 3000.f, "%.0f Hz")) { center_.store(c); ch = true; }
        }
        ImGui::SetCursorPosX(ImGui::GetCursorPosX() + ui::kLabelW * ImGui::GetStyle().FontScaleDpi);
        if (ImGui::Button("Messung neu beginnen")) resetReq_.store(true);
        ImGui::Spacing();
        std::lock_guard<std::mutex> lk(mu_);
        ImGui::PushFont(fonts().bold, 0.f);
        ImGui::TextWrapped("%s", headline_.empty() ? "wartet auf Daten" : headline_.c_str());
        ImGui::PopFont();
        if (!facts_.empty() && ImGui::BeginTable("##facts", 2, ImGuiTableFlags_RowBg | ImGuiTableFlags_SizingStretchProp)) {
            ImGui::TableSetupColumn("a", ImGuiTableColumnFlags_WidthStretch, 0.38f);
            ImGui::TableSetupColumn("b", ImGuiTableColumnFlags_WidthStretch, 0.62f);
            for (const auto& [k, v] : facts_) {
                ImGui::TableNextRow();
                ImGui::TableSetColumnIndex(0); ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextWrapped("%s", k.c_str()); ImGui::PopStyleColor();
                ImGui::TableSetColumnIndex(1); ImGui::TextWrapped("%s", v.c_str());
            }
            ImGui::EndTable();
        }
        if (!rows_.empty()) {
            ImGui::Spacing();
            ui::heading("Verlauf");
            ImGui::PushFont(fonts().mono, 0.f);
            for (const auto& r : rows_) {
                ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextUnformatted(r.time.c_str()); ImGui::PopStyleColor();
                ImGui::SameLine(); ImGui::TextUnformatted(r.what.c_str());
                ImGui::PushStyleColor(ImGuiCol_Text, col::dim); ImGui::TextWrapped("%s", r.text.c_str()); ImGui::PopStyleColor();
            }
            ImGui::PopFont();
        }
        return ch;
    }
    std::string status() const override { std::lock_guard<std::mutex> lk(mu_); return headline_.empty() ? "wartet auf Daten" : headline_; }
    std::vector<Field> fields() override { return {fieldAtomicFloat("mitte_hz", center_, 300.f, 3000.f)}; }

    // for tests
    std::string headline() const { std::lock_guard<std::mutex> lk(mu_); return headline_; }
    std::vector<std::pair<std::string, std::string>> facts() const { std::lock_guard<std::mutex> lk(mu_); return facts_; }

private:
    struct Row { std::string time, what, text; };
    void build() {
        if (kind_ == Cw) { dec_ = dect2::x40::makeCwKeying(); dec_->configure(kRate); }
        if (kind_ == Fsk) { pre_.configure(kRate, 12, 1500); dec_ = dect2::x40::makeFskAnalyser(30, 8.0); dec_->configure(kRate / 12.0); }
        if (kind_ == Afsk) { dec_ = dect2::x40::makeAfsk(true); dec_->configure(kRate); }
        dec_->attach(this);
        work_.assign(kBlock, cf32());
        dec4_.assign(kBlock, cf32());
    }
    void clearRows() { std::lock_guard<std::mutex> lk(mu_); rows_.clear(); headline_.clear(); facts_.clear(); }

    Kind kind_;
    std::unique_ptr<dect2::x40::Decoder> dec_;
    AudioToBaseband bb_;
    dect2::x40::Decimator pre_;
    std::vector<cf32> work_, dec4_;
    int nOut_ = 0;
    std::atomic<float> center_{1000.f};
    float usedCenter_ = -1.f;
    std::atomic<bool> resetReq_{false};
    double t_ = 0, lastFill_ = -1;
    mutable std::mutex mu_;
    std::string headline_;
    std::vector<std::pair<std::string, std::string>> facts_;
    std::deque<Row> rows_;
};

}  // namespace

Module* makeCwKeying() { return new MeterModule(MeterModule::Cw); }
Module* makeFskAnalysis() { return new MeterModule(MeterModule::Fsk); }
Module* makeAfskAnalysis() { return new MeterModule(MeterModule::Afsk); }

std::string meterHeadline(Module* m) {
    if (auto* x = dynamic_cast<MeterModule*>(m)) return x->headline();
    return {};
}
std::vector<std::pair<std::string, std::string>> meterFacts(Module* m) {
    if (auto* x = dynamic_cast<MeterModule*>(m)) return x->facts();
    return {};
}

}  // namespace sw
