// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: the module interface. A module is one box in the rack: it has typed inputs and outputs, settings, and a card in the
// inspector. The rack calls process() once per block (kBlock frames) on its processing thread, in signal order.
//
// Rules for process(): no allocation, no locks that the UI can hold for long, no waiting. Settings the UI changes are read through
// atomics (or the lock-free configs of the filter library).
#pragma once
#include <atomic>
#include <complex>
#include <cstdint>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace sw {

constexpr int kRate = 48000;     // the rack's sample rate (audio)
constexpr int kBlock = 480;      // frames per processing block: 10 ms
constexpr int kIqMax = 48000;    // most IQ samples one block can carry (3.2 MS/s for 10 ms, with room for catching up)
using cf32 = std::complex<float>;

enum class PortType { Audio = 0, IQ, Text, Image };
const char* portTypeName(PortType t);

struct PortDesc {
    std::string name;
    PortType type = PortType::Audio;
};

// One block of signal on an output.
// Audio: interleaved stereo float, kBlock frames.
// IQ: complex baseband, as many samples as the source delivered in these 10 ms (about rate / 100; the count varies a little because
// the radio's clock is not the PC's). iqRate is the sample rate, centreHz the radio frequency at 0 Hz.
struct Signal {
    PortType type = PortType::Audio;
    std::vector<float> audio;      // kBlock * 2
    bool silent = true;            // nothing was produced this block (unconnected / stopped source)
    std::vector<cf32> iq;          // reserved kIqMax; size() is this block's count
    double iqRate = 0;
    double centreHz = 0;
    // a frequency picked by clicking in a spectrum explorer: receivers further down take it over when markSeq changes
    double markHz = 0;
    uint32_t markSeq = 0;
    int markMode = -1;             // with the mark: the receiver's mode (0 AM, 1 USB, 2 LSB, 3 CW, 4 NFM, 5 WFM), -1 = keep
    void copyFrom(const Signal& s);   // without allocating
};

// A setting as text, for saving chains: the module lists its fields once, the rack reads and writes them.
struct Field {
    std::string key;
    std::function<std::string()> get;
    std::function<void(const std::string&)> set;
};
Field fieldBool(const char* key, bool& v);
Field fieldInt(const char* key, int& v, int lo, int hi);
Field fieldFloat(const char* key, float& v, float lo, float hi);
Field fieldString(const char* key, std::string& v);
Field fieldAtomicBool(const char* key, std::atomic<bool>& v);
Field fieldAtomicFloat(const char* key, std::atomic<float>& v, float lo, float hi);

class Module {
public:
    virtual ~Module() = default;

    // identity
    virtual const char* typeId() const = 0;          // stable, saved in chain files ("audio_in")
    std::string title;                               // shown on the box; the user may rename it

    // ports: fixed for a module type
    virtual std::vector<PortDesc> inputs() const { return {}; }
    virtual std::vector<PortDesc> outputs() const { return {}; }

    // processing (processing thread). in[i] is the signal on input i, or nullptr when nothing is plugged in.
    virtual void prepare() {}
    virtual void process(const Signal* const* in, Signal* out) = 0;

    // devices: called on the UI thread when the rack starts / stops (sources and sinks open their sound devices here)
    virtual bool start(std::string* error) { (void)error; return true; }
    virtual void stop() {}
    virtual int startOrder() const { return 0; }   // smaller starts first (the RTL-SDR source before modules that may want its stick)

    // the inspector card (UI thread); return true when a setting changed (the chain is then marked unsaved)
    virtual bool drawSettings() { return false; }
    // a one-line status under the box title (UI thread), e.g. "Squelch zu"
    virtual std::string status() const { return {}; }
    // free windows of the module (UI thread, every frame, also when the module is not selected), e.g. a large spectrum
    virtual void drawWindows() {}
    // stage 9: the big view on the stage of the signal-path window (spectrum, map ...); the settings go beside it.
    // onStage is set while drawSettings() runs there, so a module can leave out its small preview.
    virtual bool hasStage() const { return false; }
    virtual bool drawStage(float w, float h) { (void)w; (void)h; return false; }
    bool onStage = false;
    // optional picture inside the box on the canvas (UI thread): height in pixels at 96 dpi, and the drawing (an ImDrawList*)
    virtual float boxViewHeight() const { return 0.f; }
    virtual void drawBox(void* drawList, float x0, float y0, float x1, float y1) { (void)drawList; (void)x0; (void)y0; (void)x1; (void)y1; }
    // true while the module wants attention (device error, feedback): the box gets a red edge
    virtual bool hasProblem() const { return false; }

    // settings for chain files (UI thread)
    virtual std::vector<Field> fields() { return {}; }
    // after load(): push the loaded values to wherever process() reads them
    virtual void applySettings() {}

    // bypass: the rack passes input 0 straight to output 0 (modules with a matching audio in and out)
    std::atomic<bool> bypass{false};
    std::atomic<bool> abBypass{false};   // the before/after key (stage 9e): the sound filters off for a moment; not saved
    bool canBypass() const;

    // position of the box on the canvas (UI)
    float x = 40, y = 40;
    int id = 0;   // unique within a rack, given by the rack
};

// ---------------------------------------------------------------- the list of module types

struct ModuleInfo {
    std::string typeId;
    std::string name;          // shown in "Modul hinzufügen"
    std::string category;      // "Quellen", "Signalbearbeitung", "Werkzeuge", "Ziele"
    std::string description;
    std::function<Module*()> make;
};

const std::vector<ModuleInfo>& moduleTypes();
const ModuleInfo* findModuleType(const std::string& typeId);

}  // namespace sw
