// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk: the rack. It owns the modules and the cables between them, runs them in signal order on a processing thread
// (one block of 10 ms at a time, paced by the clock), and saves and loads chains.
//
// Threads: the UI thread changes the structure (add, remove, connect) under mutex(); the processing thread takes the same lock
// for each block. Module settings do not need the lock (modules read them through atomics).
#pragma once
#include "module.h"
#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace sw {

struct Cable {
    int fromModule = 0, fromPort = 0, toModule = 0, toPort = 0;
};

class Rack {
public:
    Rack();
    ~Rack();
    Rack(const Rack&) = delete;
    Rack& operator=(const Rack&) = delete;

    // structure (UI thread)
    Module* add(const std::string& typeId, float x, float y, int id = 0);   // nullptr for an unknown type
    Module* adopt(Module* m, float x, float y, int id = 0);                // takes ownership (tests, and add())
    void remove(int id);
    bool connect(int fromModule, int fromPort, int toModule, int toPort, std::string* why);   // replaces a cable already on that input
    void disconnectInput(int toModule, int toPort);
    void clear();
    Module* find(int id) const;
    Module* feederOf(int id, int port = 0) const;   // the module whose output is cabled into that input, or null
    std::vector<Module*> modules() const;     // in the order they were added
    std::vector<Cable> cables() const;
    bool inputConnected(int module, int port) const;

    // running
    bool start(std::string* error);           // opens the devices of every module, starts the processing thread
    void stop();
    bool running() const { return running_.load(std::memory_order_acquire); }
    void processBlock();                      // one block, in signal order (the processing thread calls it; tests call it directly)

    // measurements (any thread)
    float outputPeakDb(int module, int port) const;
    std::atomic<uint32_t> lateBlocks{0};      // blocks the processing thread could not do in time
    std::atomic<float> loadPercent{0.f};      // processing time per block / 10 ms

    // chains
    bool save(const std::string& path) const;
    bool load(const std::string& path, std::string* error);
    void makeDefaultChain();
    std::atomic<bool> changed{false};         // unsaved changes since the last save / load

    std::mutex& mutex() { return mu_; }

private:
    struct Node;
    Node* node(int id) const;
    void sortLocked();
    bool wouldCycle(int from, int to) const;
    void threadMain();

    std::vector<std::unique_ptr<Node>> nodes_;
    std::vector<Node*> order_;
    std::vector<Cable> cables_;
    int nextId_ = 1;
    mutable std::mutex mu_;
    std::thread thread_;
    std::atomic<bool> running_{false}, quit_{false};
    Signal silence_;
};

}  // namespace sw
