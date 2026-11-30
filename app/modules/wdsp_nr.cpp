// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk stage 8: noise reduction from WDSP (Warren Pratt NR0V, OpenHPSDR; the C++ adaptation in SDRangel by F4EXB), for the sound of a
// short-wave receiver (SSB, AM, CW):
//   NR2  EMNR: spectral noise reduction (a gain per frequency bin from the estimated noise), with the artefact filter against "musical noise"
//   NR1  ANR: an adaptive LMS filter that keeps what is predictable (speech, tones) and drops the hiss
//   Kerbe ANF: the adaptive notch: removes steady whistles (a carrier beside the voice)
//   AGC  WCPAGC: the receiver's automatic gain with hang time (long / slow / medium / fast), top gain settable
// The order is WDSP's own (RXA): notch, NR1, NR2, then the AGC. The sound runs as WDSP's complex buffer with the audio in I.
#include "modules.h"
#include "ui/widgets.h"
#include "anf.hpp"
#include "anr.hpp"
#include "emnr.hpp"
#include "wcpAGC.hpp"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <memory>
#include <vector>

namespace sw {
namespace {

const char* const kAgcNames[] = {"aus", "lang", "langsam", "mittel", "schnell"};
const char* const kNpeNames[] = {"Standard (OSMS)", "MMSE (folgt schneller)"};
const char* const kGainNames[] = {"linear", "logarithmisch", "Gamma (Standard)"};

class WdspNrModule : public Module {
public:
    WdspNrModule() { build(); }
    const char* typeId() const override { return "wdsp_nr"; }
    std::vector<PortDesc> inputs() const override { return {{"Audio", PortType::Audio}}; }
    std::vector<PortDesc> outputs() const override { return {{"Audio", PortType::Audio}}; }

    void build() {
        buf_.assign((size_t)kBlock * 2, 0.f);
        float* b = buf_.data();
        anf_ = std::make_unique<WDSP::ANF>(0, 0, kBlock, b, b, WDSP::ANF::ANF_DLINE_SIZE, 64, 16, 0.0001, 0.1, 1.0, 0.0, 200.0, 6.25e-12, 6.25e-10, 1.0, 3.0);
        anr_ = std::make_unique<WDSP::ANR>(0, 0, kBlock, b, b, WDSP::ANR::ANR_DLINE_SIZE, 64, 16, 0.0001, 0.1, 120.0, 120.0, 200.0, 0.001, 6.25e-10, 1.0, 3.0);
        emnr_ = std::make_unique<WDSP::EMNR>(0, 0, kBlock, b, b, 4096, 4, (int)kRate, 0, 1.0, 2, 0, 1);
        agc_ = std::make_unique<WDSP::WCPAGC>(1, 3, 1, b, b, kBlock, (int)kRate, 0.001, 0.250, 4, 10000.0, 1.5, 1000.0, 1.0, 1.0, 0.250, 0.005, 5.0, 1, 0.500, 0.250, 0.250, 0.100);
        dirty_.store(true);
    }
    // the settings into the WDSP parts (rack thread, before a block)
    void apply() {
        anf_->run = anf_on_ ? 1 : 0;
        anr_->run = nr1_ ? 1 : 0;
        anr_->setGain(0.0001 * std::pow(10.0, nr1Strength_ / 10.0));   // 0 dB: WDSP's default step size; more = faster, stronger
        emnr_->run = nr2_ ? 1 : 0;
        emnr_->setGainMethod(std::clamp(nr2Gain_, 0, 2));
        emnr_->setNpeMethod(std::clamp(nr2Npe_, 0, 1));
        emnr_->setAeRun(nr2Ae_ ? 1 : 0);
        const int m = std::clamp(agcMode_, 0, 4);
        agc_->setTop(agcTop_);
        if (m == 0) { agc_->setMode(0); agc_->setFixed(0.0); }
        else {
            static const int hang[] = {0, 2000, 1000, 0, 0}, decay[] = {0, 2000, 500, 250, 50};
            agc_->setMode(m);
            agc_->setAttack(2);
            agc_->setHang(hang[m]);
            agc_->setDecay(decay[m]);
            agc_->setHangThreshold(agcHangThr_);
        }
    }
    void process(const Signal* const* in, Signal* out) override {
        if (!in[0]) { std::fill(out[0].audio.begin(), out[0].audio.end(), 0.f); out[0].silent = true; return; }
        out[0].copyFrom(*in[0]);
        if (in[0]->silent) return;
        if (dirty_.exchange(false)) apply();
        if (flush_.exchange(false)) { anf_->flush(); anr_->flush(); emnr_->flush(); agc_->flush(); }
        const auto& a = in[0]->audio;
        float peakIn = 0, peakOut = 0;
        for (int i = 0; i < kBlock; i++) {
            const float x = 0.5f * (a[(size_t)(2 * i)] + a[(size_t)(2 * i + 1)]);
            buf_[(size_t)(2 * i)] = x; buf_[(size_t)(2 * i + 1)] = 0.f;
            peakIn = std::max(peakIn, std::fabs(x));
        }
        anf_->execute(0);
        anr_->execute(0);
        emnr_->execute(0);
        agc_->execute();
        auto& o = out[0].audio;
        const float g = std::pow(10.f, outDb_ / 20.f);
        for (int i = 0; i < kBlock; i++) {
            const float y = std::clamp(buf_[(size_t)(2 * i)] * g, -1.f, 1.f);
            o[(size_t)(2 * i)] = o[(size_t)(2 * i + 1)] = y;
            peakOut = std::max(peakOut, std::fabs(y));
        }
        levelIn_.store(std::max(peakIn, levelIn_.load() * 0.97f));
        levelOut_.store(std::max(peakOut, levelOut_.load() * 0.97f));
    }

    bool drawSettings() override {
        bool ch = false;
        auto db = [](float v) { return v > 1e-6f ? 20.f * std::log10(v) : -120.f; };
        ImGui::PushStyleColor(ImGuiCol_Text, col::dim);
        ImGui::Text("Eingang %.0f dBFS  ·  Ausgang %.0f dBFS", db(levelIn_.load()), db(levelOut_.load()));
        ImGui::PopStyleColor();
        ui::heading("Rauschminderung");
        ui::label("NR2 (spektral)");
        ch |= ui::toggle("##nr2", &nr2_);
        ImGui::SameLine(); ui::help("Schätzt das Rauschen in jedem Frequenzband und dämpft es – die stärkste Rauschminderung, gut für SSB und AM. "
                                    "Die Sprache kommt etwa 0,1 s später.");
        if (nr2_) {
            ui::label("Nachfilter");
            ch |= ui::toggle("##ae", &nr2Ae_);
            ImGui::SameLine(); ui::help("Glättet das „Blubbern“ (musical noise), das spektrale Rauschminderung sonst hinterlässt.");
            ch |= ui::comboI("Rauschschätzung", "##npe", &nr2Npe_, kNpeNames, 2);
            ch |= ui::comboI("Kennlinie", "##gm", &nr2Gain_, kGainNames, 3);
        }
        ui::label("NR1 (adaptiv)");
        ch |= ui::toggle("##nr1", &nr1_);
        ImGui::SameLine(); ui::help("Ein lernender Filter: behält, was sich vorhersagen lässt (Sprache, Töne), und lässt das Rauschen weg. Milder als NR2; gut für CW.");
        if (nr1_) ch |= ui::sliderF("Stärke", "##nr1s", &nr1Strength_, -10.f, 10.f, "%+.0f dB");
        ui::label("Kerbe automatisch");
        ch |= ui::toggle("##anf", &anf_on_);
        ImGui::SameLine(); ui::help("Findet gleichbleibende Pfeiftöne (ein Träger neben der Sprache) und entfernt sie. Nicht für CW – dort ist der Ton das Signal.");
        ui::heading("Regelung (AGC)");
        ch |= ui::comboI("AGC", "##agc", &agcMode_, kAgcNames, 5);
        ImGui::SameLine(); ui::help("Hält die Lautstärke gleich. „lang“ und „langsam“ mit Haltezeit für SSB, „mittel“ für AM, „schnell“ für CW.");
        if (agcMode_ > 0) {
            ch |= ui::sliderF("Höchstverstärkung", "##top", &agcTop_, 0.f, 120.f, "%.0f dB");
            ImGui::SameLine(); ui::help("Wie weit die AGC leise Signale anhebt. Weniger: in Pausen bleibt das Rauschen leiser.");
            ch |= ui::sliderI("Haltschwelle", "##hthr", &agcHangThr_, 0, 100, "%d");
        }
        ch |= ui::sliderF("Ausgang", "##out", &outDb_, -20.f, 20.f, "%+.0f dB");
        if (ImGui::Button("Zurücksetzen")) flush_.store(true);
        if (ch) dirty_.store(true);
        return ch;
    }
    std::string status() const override {
        std::string s;
        if (nr2_) s += "NR2 ";
        if (nr1_) s += "NR1 ";
        if (anf_on_) s += "Kerbe ";
        if (agcMode_ > 0) s += std::string("AGC ") + kAgcNames[std::clamp(agcMode_, 0, 4)];
        return s.empty() ? "alles aus" : s;
    }
    std::vector<Field> fields() override {
        return {fieldBool("nr2", nr2_), fieldBool("nr2_nachfilter", nr2Ae_), fieldInt("nr2_schaetzung", nr2Npe_, 0, 1), fieldInt("nr2_kennlinie", nr2Gain_, 0, 2),
                fieldBool("nr1", nr1_), fieldFloat("nr1_staerke", nr1Strength_, -10.f, 10.f), fieldBool("kerbe", anf_on_), fieldInt("agc", agcMode_, 0, 4),
                fieldFloat("agc_hoechst", agcTop_, 0.f, 120.f), fieldInt("agc_haltschwelle", agcHangThr_, 0, 100), fieldFloat("ausgang_db", outDb_, -20.f, 20.f)};
    }
    void applySettings() override { dirty_.store(true); }
    // tests
    void testSet(bool nr2, bool nr1, bool anf, int agc) { nr2_ = nr2; nr1_ = nr1; anf_on_ = anf; agcMode_ = agc; dirty_.store(true); }

private:
    std::vector<float> buf_;
    std::unique_ptr<WDSP::ANF> anf_;
    std::unique_ptr<WDSP::ANR> anr_;
    std::unique_ptr<WDSP::EMNR> emnr_;
    std::unique_ptr<WDSP::WCPAGC> agc_;
    std::atomic<bool> dirty_{true}, flush_{false};
    std::atomic<float> levelIn_{0}, levelOut_{0};
    bool nr2_ = true, nr2Ae_ = true, nr1_ = false, anf_on_ = false;
    int nr2Npe_ = 0, nr2Gain_ = 2, agcMode_ = 2, agcHangThr_ = 0;
    float nr1Strength_ = 0, agcTop_ = 80, outDb_ = 0;
};

}  // namespace

Module* makeWdspNr() { return new WdspNrModule(); }
void wdspTestSet(Module* m, bool nr2, bool nr1, bool anf, int agc) { if (auto* w = dynamic_cast<WdspNrModule*>(m)) w->testSet(nr2, nr1, anf, agc); }

}  // namespace sw
