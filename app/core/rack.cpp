// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: the rack (see rack.h).
#include "rack.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#ifdef _WIN32
#include <windows.h>
#include <timeapi.h>
#endif

namespace sw {

const char* portTypeName(PortType t) {
    switch (t) { case PortType::Audio: return "Audio"; case PortType::IQ: return "IQ"; case PortType::Text: return "Text"; case PortType::Image: return "Bild"; }
    return "?";
}

Field fieldBool(const char* k, bool& v) { return {k, [&v] { return std::string(v ? "1" : "0"); }, [&v](const std::string& s) { v = s == "1" || s == "true"; }}; }
Field fieldInt(const char* k, int& v, int lo, int hi) {
    return {k, [&v] { return std::to_string(v); }, [&v, lo, hi](const std::string& s) { try { v = std::clamp(std::stoi(s), lo, hi); } catch (...) {} }};
}
Field fieldFloat(const char* k, float& v, float lo, float hi) {
    return {k, [&v] { std::ostringstream o; o << v; return o.str(); }, [&v, lo, hi](const std::string& s) { try { v = std::clamp(std::stof(s), lo, hi); } catch (...) {} }};
}
Field fieldString(const char* k, std::string& v) { return {k, [&v] { return v; }, [&v](const std::string& s) { v = s; }}; }
Field fieldAtomicBool(const char* k, std::atomic<bool>& v) { return {k, [&v] { return std::string(v.load() ? "1" : "0"); }, [&v](const std::string& s) { v.store(s == "1" || s == "true"); }}; }
Field fieldAtomicFloat(const char* k, std::atomic<float>& v, float lo, float hi) {
    return {k, [&v] { std::ostringstream o; o << v.load(); return o.str(); }, [&v, lo, hi](const std::string& s) { try { v.store(std::clamp(std::stof(s), lo, hi)); } catch (...) {} }};
}

bool Module::canBypass() const {
    const auto i = inputs(), o = outputs();
    return !i.empty() && !o.empty() && i[0].type == o[0].type;
}

// ---------------------------------------------------------------- nodes

struct Rack::Node {
    std::unique_ptr<Module> mod;
    std::vector<Signal> outs;
    std::vector<const Signal*> in;      // per input: the connected output, or nullptr
    std::unique_ptr<std::atomic<float>[]> peak;   // per output, dBFS
    size_t nOut = 0;
    bool started = false;
};

void Signal::copyFrom(const Signal& s) {
    if (audio.size() == s.audio.size()) std::memcpy(audio.data(), s.audio.data(), sizeof(float) * audio.size());
    iq.assign(s.iq.begin(), s.iq.end());   // within the reserved capacity: no allocation
    silent = s.silent; iqRate = s.iqRate; centreHz = s.centreHz; markHz = s.markHz; markSeq = s.markSeq; markMode = s.markMode;
}

Rack::Rack() { silence_.audio.assign((size_t)kBlock * 2, 0.f); }
Rack::~Rack() { stop(); }

Rack::Node* Rack::node(int id) const {
    for (const auto& n : nodes_) if (n->mod->id == id) return n.get();
    return nullptr;
}
Module* Rack::feederOf(int id, int port) const {
    std::lock_guard<std::mutex> lk(mu_);
    for (const auto& c : cables_) if (c.toModule == id && c.toPort == port) { Node* n = node(c.fromModule); return n ? n->mod.get() : nullptr; }
    return nullptr;
}
Module* Rack::find(int id) const { std::lock_guard<std::mutex> lk(mu_); Node* n = node(id); return n ? n->mod.get() : nullptr; }

std::vector<Module*> Rack::modules() const {
    std::lock_guard<std::mutex> lk(mu_);
    std::vector<Module*> v;
    for (const auto& n : nodes_) v.push_back(n->mod.get());
    return v;
}
std::vector<Cable> Rack::cables() const { std::lock_guard<std::mutex> lk(mu_); return cables_; }

bool Rack::inputConnected(int module, int port) const {
    std::lock_guard<std::mutex> lk(mu_);
    for (const auto& c : cables_) if (c.toModule == module && c.toPort == port) return true;
    return false;
}

Module* Rack::add(const std::string& typeId, float x, float y, int id) {
    const ModuleInfo* info = findModuleType(typeId);
    if (!info) return nullptr;
    Module* m = info->make();
    m->title = info->name;
    return adopt(m, x, y, id);
}

Module* Rack::adopt(Module* mod, float x, float y, int id) {
    auto n = std::make_unique<Node>();
    n->mod.reset(mod);
    Module* m = n->mod.get();
    m->x = x; m->y = y;
    const auto outs = m->outputs();
    n->nOut = outs.size();
    n->outs.resize(outs.size());
    for (size_t i = 0; i < outs.size(); i++) {
        n->outs[i].type = outs[i].type;
        n->outs[i].audio.assign((size_t)kBlock * 2, 0.f);
        if (outs[i].type == PortType::IQ) n->outs[i].iq.reserve(kIqMax);
    }
    n->in.assign(m->inputs().size(), nullptr);
    n->peak.reset(new std::atomic<float>[std::max<size_t>(1, outs.size())]);
    for (size_t i = 0; i < std::max<size_t>(1, outs.size()); i++) n->peak[i].store(-120.f);
    m->prepare();
    std::string err;
    if (running_.load()) n->started = m->start(&err);
    {
        std::lock_guard<std::mutex> lk(mu_);
        m->id = id > 0 ? id : nextId_;
        nextId_ = std::max(nextId_, m->id + 1);
        nodes_.push_back(std::move(n));
        sortLocked();
    }
    changed.store(true);
    return m;
}

void Rack::remove(int id) {
    std::unique_ptr<Node> gone;
    {
        std::lock_guard<std::mutex> lk(mu_);
        cables_.erase(std::remove_if(cables_.begin(), cables_.end(), [id](const Cable& c) { return c.fromModule == id || c.toModule == id; }), cables_.end());
        for (auto it = nodes_.begin(); it != nodes_.end(); ++it)
            if ((*it)->mod->id == id) { gone = std::move(*it); nodes_.erase(it); break; }
        sortLocked();
    }
    if (gone && gone->started) gone->mod->stop();   // outside the lock: closing a device waits for its callback
    changed.store(true);
}

bool Rack::wouldCycle(int from, int to) const {
    // is `from` reachable from `to` along the existing cables?
    std::vector<int> stack{to};
    std::vector<int> seen;
    while (!stack.empty()) {
        const int m = stack.back(); stack.pop_back();
        if (m == from) return true;
        if (std::find(seen.begin(), seen.end(), m) != seen.end()) continue;
        seen.push_back(m);
        for (const auto& c : cables_) if (c.fromModule == m) stack.push_back(c.toModule);
    }
    return false;
}

bool Rack::connect(int fm, int fp, int tm, int tp, std::string* why) {
    std::lock_guard<std::mutex> lk(mu_);
    Node *a = node(fm), *b = node(tm);
    if (!a || !b) { if (why) *why = "Modul fehlt"; return false; }
    const auto outs = a->mod->outputs(), ins = b->mod->inputs();
    if (fp < 0 || fp >= (int)outs.size() || tp < 0 || tp >= (int)ins.size()) { if (why) *why = "Anschluss fehlt"; return false; }
    if (outs[(size_t)fp].type != ins[(size_t)tp].type) {
        if (why) *why = std::string("Passt nicht: ") + portTypeName(outs[(size_t)fp].type) + " an " + portTypeName(ins[(size_t)tp].type);
        return false;
    }
    if (fm == tm || wouldCycle(fm, tm)) { if (why) *why = "Das gäbe eine Schleife"; return false; }
    cables_.erase(std::remove_if(cables_.begin(), cables_.end(), [&](const Cable& c) { return c.toModule == tm && c.toPort == tp; }), cables_.end());
    cables_.push_back({fm, fp, tm, tp});
    sortLocked();
    changed.store(true);
    return true;
}

void Rack::disconnectInput(int tm, int tp) {
    std::lock_guard<std::mutex> lk(mu_);
    cables_.erase(std::remove_if(cables_.begin(), cables_.end(), [&](const Cable& c) { return c.toModule == tm && c.toPort == tp; }), cables_.end());
    sortLocked();
    changed.store(true);
}

void Rack::clear() {
    std::vector<std::unique_ptr<Node>> gone;
    {
        std::lock_guard<std::mutex> lk(mu_);
        gone.swap(nodes_);
        cables_.clear();
        order_.clear();
        nextId_ = 1;
    }
    for (auto& n : gone) if (n->started) n->mod->stop();
    changed.store(true);
}

// signal order (Kahn), and each input's pointer to the output that feeds it
void Rack::sortLocked() {
    for (auto& n : nodes_) std::fill(n->in.begin(), n->in.end(), nullptr);
    for (const auto& c : cables_) {
        Node *a = node(c.fromModule), *b = node(c.toModule);
        if (a && b && c.fromPort < (int)a->outs.size() && c.toPort < (int)b->in.size()) b->in[(size_t)c.toPort] = &a->outs[(size_t)c.fromPort];
    }
    order_.clear();
    std::map<int, int> indeg;
    for (auto& n : nodes_) indeg[n->mod->id] = 0;
    for (const auto& c : cables_) indeg[c.toModule]++;
    std::vector<Node*> ready;
    for (auto& n : nodes_) if (indeg[n->mod->id] == 0) ready.push_back(n.get());
    while (!ready.empty()) {
        Node* n = ready.front(); ready.erase(ready.begin());
        order_.push_back(n);
        for (const auto& c : cables_)
            if (c.fromModule == n->mod->id && --indeg[c.toModule] == 0) ready.push_back(node(c.toModule));
    }
}

// ---------------------------------------------------------------- processing

void Rack::processBlock() {
    std::lock_guard<std::mutex> lk(mu_);
    for (Node* n : order_) {
        Module* m = n->mod.get();
        if ((m->bypass.load(std::memory_order_relaxed) || m->abBypass.load(std::memory_order_relaxed)) && m->canBypass() && n->nOut > 0) {
            const Signal* s = n->in.empty() || !n->in[0] ? &silence_ : n->in[0];
            n->outs[0].copyFrom(*s);
            for (size_t o = 1; o < n->nOut; o++) { std::fill(n->outs[o].audio.begin(), n->outs[o].audio.end(), 0.f); n->outs[o].iq.clear(); n->outs[o].silent = true; }
        } else {
            m->process(n->in.data(), n->outs.data());
        }
        for (size_t o = 0; o < n->nOut; o++) {
            float pk = 0.f;
            if (n->outs[o].type == PortType::Audio) for (float v : n->outs[o].audio) pk = std::max(pk, std::fabs(v));
            else if (n->outs[o].type == PortType::IQ) for (const cf32& v : n->outs[o].iq) pk = std::max(pk, std::max(std::fabs(v.real()), std::fabs(v.imag())));
            const float db = pk > 1e-6f ? 20.f * std::log10(pk) : -120.f;
            const float prev = n->peak[o].load(std::memory_order_relaxed);
            n->peak[o].store(std::max(db, prev - 0.2f), std::memory_order_relaxed);   // falls 20 dB per second
        }
    }
}

float Rack::outputPeakDb(int module, int port) const {
    std::lock_guard<std::mutex> lk(mu_);
    Node* n = node(module);
    if (!n || port < 0 || (size_t)port >= std::max<size_t>(1, n->nOut)) return -120.f;
    return n->peak[(size_t)port].load(std::memory_order_relaxed);
}

void Rack::threadMain() {
#ifdef _WIN32
    timeBeginPeriod(1);
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
#endif
    using clk = std::chrono::steady_clock;
    const auto period = std::chrono::microseconds(1000000LL * kBlock / kRate);
    auto next = clk::now();
    while (!quit_.load(std::memory_order_acquire)) {
        int done = 0;
        while (clk::now() >= next && done < 10) {
            const auto t0 = clk::now();
            processBlock();
            const double us = (double)std::chrono::duration_cast<std::chrono::microseconds>(clk::now() - t0).count();
            loadPercent.store((float)(0.9 * loadPercent.load() + 0.1 * 100.0 * us / (double)period.count()), std::memory_order_relaxed);
            next += period;
            done++;
        }
        if (done == 10 && clk::now() > next + period * 4) {   // far behind (the PC was busy): give up the backlog
            lateBlocks.fetch_add(1, std::memory_order_relaxed);
            next = clk::now();
        }
        std::this_thread::sleep_until(next);
    }
#ifdef _WIN32
    timeEndPeriod(1);
#endif
}

bool Rack::start(std::string* error) {
    if (running_.load()) return true;
    std::string firstErr;
    auto mods = modules();
    std::stable_sort(mods.begin(), mods.end(), [](Module* a, Module* b) { return a->startOrder() < b->startOrder(); });
    for (Module* m : mods) {
        Node* n;
        { std::lock_guard<std::mutex> lk(mu_); n = node(m->id); }
        std::string e;
        n->started = m->start(&e);
        if (!n->started && firstErr.empty()) firstErr = m->title + ": " + e;
    }
    quit_.store(false);
    running_.store(true, std::memory_order_release);
    thread_ = std::thread([this] { threadMain(); });
    if (error) *error = firstErr;
    return firstErr.empty();
}

void Rack::stop() {
    if (!running_.load()) return;
    quit_.store(true, std::memory_order_release);
    if (thread_.joinable()) thread_.join();
    running_.store(false, std::memory_order_release);
    std::vector<Node*> ns;
    { std::lock_guard<std::mutex> lk(mu_); for (auto& n : nodes_) ns.push_back(n.get()); }
    for (Node* n : ns) if (n->started) { n->mod->stop(); n->started = false; }
}

// ---------------------------------------------------------------- chain files

bool Rack::save(const std::string& path) const {
    std::ofstream out(path, std::ios::trunc);
    if (!out) return false;
    out << "# Signalwerk-Kette\n";
    std::lock_guard<std::mutex> lk(mu_);
    for (const auto& n : nodes_) {
        Module* m = n->mod.get();
        out << "\n[modul]\nid = " << m->id << "\ntyp = " << m->typeId() << "\ntitel = " << m->title << "\nx = " << m->x << "\ny = " << m->y
            << "\numgehen = " << (m->bypass.load() ? 1 : 0) << "\n";
        for (auto& f : m->fields()) out << "set." << f.key << " = " << f.get() << "\n";
    }
    for (const auto& c : cables_) out << "\n[kabel]\nvon = " << c.fromModule << ":" << c.fromPort << "\nnach = " << c.toModule << ":" << c.toPort << "\n";
    const_cast<Rack*>(this)->changed.store(false);
    return (bool)out;
}

bool Rack::load(const std::string& path, std::string* error) {
    std::ifstream in(path);
    if (!in) { if (error) *error = "Datei lässt sich nicht öffnen"; return false; }
    struct Sec { std::string kind; std::vector<std::pair<std::string, std::string>> kv; };
    std::vector<Sec> secs;
    std::string line;
    auto trim = [](std::string t) { const size_t a = t.find_first_not_of(" \t\r"), b = t.find_last_not_of(" \t\r"); return a == std::string::npos ? std::string() : t.substr(a, b - a + 1); };
    while (std::getline(in, line)) {
        line = trim(line);
        if (line.empty() || line[0] == '#') continue;
        if (line.front() == '[' && line.back() == ']') { secs.push_back({line.substr(1, line.size() - 2), {}}); continue; }
        const size_t eq = line.find('=');
        if (eq == std::string::npos || secs.empty()) continue;
        secs.back().kv.push_back({trim(line.substr(0, eq)), trim(line.substr(eq + 1))});
    }
    const bool wasRunning = running_.load();
    if (wasRunning) stop();
    clear();
    std::string unknown;
    for (const auto& s : secs) {
        if (s.kind != "modul") continue;
        std::map<std::string, std::string> kv(s.kv.begin(), s.kv.end());
        int id = 0; float x = 40, y = 40;
        try { id = std::stoi(kv["id"]); x = std::stof(kv["x"]); y = std::stof(kv["y"]); } catch (...) {}
        Module* m = add(kv["typ"], x, y, id);
        if (!m) { unknown += (unknown.empty() ? "" : ", ") + kv["typ"]; continue; }
        if (!kv["titel"].empty()) m->title = kv["titel"];
        m->bypass.store(kv["umgehen"] == "1");
        for (auto& f : m->fields()) { auto it = kv.find("set." + f.key); if (it != kv.end()) f.set(it->second); }
        m->applySettings();
    }
    for (const auto& s : secs) {
        if (s.kind != "kabel") continue;
        std::map<std::string, std::string> kv(s.kv.begin(), s.kv.end());
        int a = 0, ap = 0, b = 0, bp = 0;
        if (std::sscanf(kv["von"].c_str(), "%d:%d", &a, &ap) == 2 && std::sscanf(kv["nach"].c_str(), "%d:%d", &b, &bp) == 2) connect(a, ap, b, bp, nullptr);
    }
    changed.store(false);
    if (wasRunning) start(nullptr);
    if (!unknown.empty() && error) *error = "Unbekannte Module übersprungen: " + unknown;
    return true;
}

void Rack::makeDefaultChain() {
    clear();
    Module* a = add("audio_in", 30, 50);
    Module* b = add("cleanup", 275, 50);
    Module* c = add("control", 520, 50);
    Module* d = add("speaker", 765, 50);
    Module* e = add("spectrum", 765, 200);
    if (a && b && c && d && e) {
        connect(a->id, 0, b->id, 0, nullptr);
        connect(b->id, 0, c->id, 0, nullptr);
        connect(c->id, 0, d->id, 0, nullptr);
        connect(c->id, 0, e->id, 0, nullptr);
    }
    changed.store(false);
}

}  // namespace sw
