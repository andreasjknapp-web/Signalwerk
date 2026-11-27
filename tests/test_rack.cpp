// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: tests of the rack (signal order, cables, bypass, chain files) and of the device ring.
#include "core/devices.h"
#include "core/rack.h"
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <chrono>
#include <thread>

using namespace sw;
static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)

// a source that writes a counter, and a probe that keeps what it got
struct Counter : Module {
    float n = 0;
    const char* typeId() const override { return "t_counter"; }
    std::vector<PortDesc> outputs() const override { return {{"Audio", PortType::Audio}}; }
    void process(const Signal* const*, Signal* out) override { n += 1; for (auto& v : out[0].audio) v = n; out[0].silent = false; }
};
struct Probe : Module {
    float got = -1; bool hadInput = false;
    const char* typeId() const override { return "t_probe"; }
    std::vector<PortDesc> inputs() const override { return {{"Audio", PortType::Audio}}; }
    std::vector<PortDesc> outputs() const override { return {{"Audio", PortType::Audio}}; }
    void process(const Signal* const* in, Signal* out) override {
        hadInput = in[0] != nullptr;
        got = in[0] ? in[0]->audio[0] : -1;
        for (auto& v : out[0].audio) v = got * 2;
    }
};
struct IqSink : Module {
    const char* typeId() const override { return "t_iq"; }
    std::vector<PortDesc> inputs() const override { return {{"IQ", PortType::IQ}}; }
    void process(const Signal* const*, Signal*) override {}
};

int main() {
    // 1. signal order: modules added downstream-first still see this block's signal (no extra block of delay)
    {
        Rack r;
        auto* p2 = static_cast<Probe*>(r.adopt(new Probe, 0, 0));
        auto* p1 = static_cast<Probe*>(r.adopt(new Probe, 0, 0));
        auto* c = static_cast<Counter*>(r.adopt(new Counter, 0, 0));
        CHECK(r.connect(c->id, 0, p1->id, 0, nullptr), "connect counter -> probe1");
        CHECK(r.connect(p1->id, 0, p2->id, 0, nullptr), "connect probe1 -> probe2");
        r.processBlock(); r.processBlock();
        std::printf("order: counter %.0f, probe1 got %.0f, probe2 got %.0f\n", c->n, p1->got, p2->got);
        CHECK(p1->got == c->n && p2->got == 2 * c->n, "a module ran before its source");
        // 2. a loop is refused, and so is a cable between different types
        std::string why;
        CHECK(!r.connect(p2->id, 0, p1->id, 0, &why), "loop accepted");
        std::printf("loop refused: %s\n", why.c_str());
        auto* iq = r.adopt(new IqSink, 0, 0);
        CHECK(!r.connect(c->id, 0, iq->id, 0, &why), "audio into IQ accepted");
        std::printf("type refused: %s\n", why.c_str());
        // 3. bypass: probe1 passes its input straight through
        p1->bypass.store(true);
        r.processBlock();
        CHECK(p2->got == c->n, "bypass did not pass the signal through (%.0f vs %.0f)", p2->got, c->n);
        // 4. unplugging and removing
        r.disconnectInput(p2->id, 0);
        r.processBlock();
        CHECK(!p2->hadInput, "input still connected");
        r.remove(c->id);
        for (const auto& cb : r.cables()) CHECK(cb.fromModule != c->id && cb.toModule != c->id, "cable of a removed module left");
        r.processBlock();
    }
    // 5. chain file: modules, titles, settings, bypass and cables come back
    {
        const std::string path = (std::filesystem::temp_directory_path() / "signalwerk_test.swk").string();
        Rack a;
        a.makeDefaultChain();
        auto mods = a.modules();
        CHECK(mods.size() == 5 && a.cables().size() == 4, "default chain has %zu modules, %zu cables", mods.size(), a.cables().size());
        for (Module* m : mods) if (std::string(m->typeId()) == "control") { m->title = "Meine Filter"; m->bypass.store(true); for (auto& f : m->fields()) if (f.key == "tiefpass_hz") f.set("2700"); }
        CHECK(a.save(path), "save");
        Rack b;
        std::string err;
        CHECK(b.load(path, &err), "load: %s", err.c_str());
        int found = 0;
        for (Module* m : b.modules()) if (std::string(m->typeId()) == "control") {
            found++;
            CHECK(m->title == "Meine Filter" && m->bypass.load(), "title / bypass lost");
            for (auto& f : m->fields()) if (f.key == "tiefpass_hz") CHECK(f.get() == "2700", "setting lost (%s)", f.get().c_str());
        }
        CHECK(found == 1 && b.modules().size() == 5 && b.cables().size() == 4, "chain differs after loading");
        std::filesystem::remove(path);
        std::printf("chain file: round trip ok\n");
    }
    // 6. the default chain runs with the test signal in place of the audio input
    {
        Rack r;
        r.makeDefaultChain();
        Module* in = nullptr; int cleanup = 0, control = 0;
        for (Module* m : r.modules()) {
            if (std::string(m->typeId()) == "audio_in") in = m;
            if (std::string(m->typeId()) == "cleanup") cleanup = m->id;
            if (std::string(m->typeId()) == "control") control = m->id;
        }
        Module* gen = r.add("test_signal", 0, 0);
        CHECK(gen && in, "modules missing");
        r.connect(gen->id, 0, cleanup, 0, nullptr);
        for (int i = 0; i < 300; i++) r.processBlock();
        const float a = r.outputPeakDb(gen->id, 0), b = r.outputPeakDb(control, 0);
        std::printf("default chain with test signal: source %.1f dBFS, after the filters %.1f dBFS\n", a, b);
        CHECK(a > -40.f && b > -60.f, "no signal through the chain");
    }
    // 7. the processing thread runs blocks in real time and stops cleanly
    {
        Rack r;
        auto* c = static_cast<Counter*>(r.adopt(new Counter, 0, 0));
        Module* sp = r.add("spectrum", 0, 0);
        r.connect(c->id, 0, sp->id, 0, nullptr);
        std::string err;
        CHECK(r.start(&err), "start: %s", err.c_str());
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        r.add("cleanup", 0, 0);   // changing the structure while it runs
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
        r.stop();
        std::printf("processing thread: %.0f blocks in 1 s (100 expected), load %.1f %%\n", c->n, r.loadPercent.load());
        CHECK(c->n >= 90 && c->n <= 110, "blocks per second off (%.0f)", c->n);
    }
    // 8. the device ring keeps its fill near the target between two clocks
    for (double ratio : {0.995, 1.0, 1.005}) {
        AudioRing ring; ring.init(kRate * 2);
        std::vector<float> w(480 * 2, 0.1f), rd(441 * 2);
        double acc = 0; int maxFill = 0;
        for (int step = 0; step < 4000; step++) {
            acc += 441.0 * ratio;
            while (acc >= 480) { ring.write(w.data(), 480); acc -= 480; }
            ring.read(rd.data(), 441, 40 * kRate / 1000);
            if (step > 500) maxFill = std::max(maxFill, ring.fill());
        }
        std::printf("ring, clock ratio %.3f: max fill %d ms, dropouts %u, dropped %u frames\n", ratio, maxFill * 1000 / kRate, ring.underruns.load(), ring.dropped.load());
        CHECK(maxFill * 1000 / kRate <= 40 + 40 + 25, "ring runs away");
        if (ratio >= 1.0) CHECK(ring.underruns.load() <= 1, "dropouts with a fast or equal writer clock");
    }
    if (fails) { std::printf("rack: %d FAILED\n", fails); return 1; }
    std::printf("rack: all passed\n");
    return 0;
}
