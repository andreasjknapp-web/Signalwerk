// SPDX-License-Identifier: GPL-3.0-or-later
#include "chain.h"
#include <algorithm>
#include <functional>
#include <set>

namespace sw {
namespace {
// cables out of a module into input 0 of another, in the order the targets were added (that is the lane order)
std::vector<Cable> feeds(const Rack& r, const std::vector<Cable>& cs, const std::vector<Module*>& mods, int id) {
    std::vector<Cable> v;
    for (const Cable& c : cs) if (c.fromModule == id && c.toPort == 0) v.push_back(c);
    auto rank = [&](int m) { for (size_t i = 0; i < mods.size(); i++) if (mods[i]->id == m) return (int)i; return 1 << 30; };
    std::sort(v.begin(), v.end(), [&](const Cable& a, const Cable& b) { return a.fromPort != b.fromPort ? a.fromPort < b.fromPort : rank(a.toModule) < rank(b.toModule); });
    (void)r;
    return v;
}
const Cable* cableInto(const std::vector<Cable>& cs, int id, int port) {
    for (const Cable& c : cs) if (c.toModule == id && c.toPort == port) return &c;
    return nullptr;
}
}  // namespace

std::vector<Lane> layoutLanes(const Rack& rack) {
    const auto mods = rack.modules();
    const auto cs = rack.cables();
    std::vector<Lane> lanes;
    std::set<int> seen;
    // how far the signal goes on behind a module (the lane follows the longest way; ties: the module added first)
    std::function<int(int, int)> depth = [&](int id, int guard) -> int {
        if (guard > 64) return 0;
        int d = 0;
        for (const Cable& c : feeds(rack, cs, mods, id)) d = std::max(d, 1 + depth(c.toModule, guard + 1));
        return d;
    };
    std::function<void(int, int, int, int)> run = [&](int start, int parent, int parentLane, int parentIndex) {
        if (seen.count(start)) return;
        const int laneIdx = (int)lanes.size();
        Lane L;
        L.parent = parent; L.parentLane = parentLane; L.parentIndex = parentIndex;
        lanes.push_back(L);
        struct B { int id, from, idx; };
        std::vector<B> branches;
        int cur = start;
        while (cur && !seen.count(cur)) {
            seen.insert(cur);
            lanes[(size_t)laneIdx].ids.push_back(cur);
            const int idx = (int)lanes[(size_t)laneIdx].ids.size() - 1;
            int next = 0, best = -1;
            std::vector<int> kids;
            for (const Cable& c : feeds(rack, cs, mods, cur)) if (!seen.count(c.toModule) && std::find(kids.begin(), kids.end(), c.toModule) == kids.end()) kids.push_back(c.toModule);
            for (int k : kids) { const int d = depth(k, 0); if (d > best) { best = d; next = k; } }
            for (int k : kids) if (k != next) branches.push_back({k, cur, idx});
            cur = next;
        }
        for (const B& b : branches) run(b.id, b.from, laneIdx, b.idx);   // branches right below their lane
    };
    for (Module* m : mods) if (!cableInto(cs, m->id, 0)) run(m->id, 0, -1, -1);
    for (Module* m : mods) if (!seen.count(m->id)) run(m->id, 0, -1, -1);   // left over (a loop): a lane each
    return lanes;
}

int laneSuccessor(const std::vector<Lane>& lanes, int id) {
    for (const Lane& l : lanes)
        for (size_t i = 0; i < l.ids.size(); i++) if (l.ids[i] == id) return i + 1 < l.ids.size() ? l.ids[i + 1] : 0;
    return 0;
}

Module* insertAfter(Rack& rack, int after, const std::string& typeId, std::string* note) {
    Module* a = after ? rack.find(after) : nullptr;
    float x = 40.f, y = 40.f;
    if (a) { x = a->x + 245.f; y = a->y; }
    else { for (Module* m : rack.modules()) y = std::max(y, m->y + 260.f); }
    Module* m = rack.add(typeId, x, y);
    if (!m) return nullptr;
    rack.changed.store(true);
    if (!a || m->inputs().empty() || a->outputs().empty()) return m;
    const auto lanes = layoutLanes(rack);
    const int next = laneSuccessor(lanes, after);
    int nextPort = -1;
    if (next) for (const Cable& c : rack.cables()) if (c.fromModule == after && c.toModule == next && c.toPort == 0) nextPort = c.fromPort;
    // the anchor's output that fits the new module's input
    std::string why;
    bool ok = false;
    for (int p = 0; p < (int)a->outputs().size() && !ok; p++) ok = rack.connect(after, p, m->id, 0, &why);
    if (!ok) { if (note) *note = why; return m; }
    if (next && nextPort >= 0 && !m->outputs().empty()) {
        std::string w2;
        bool ok2 = false;
        for (int p = 0; p < (int)m->outputs().size() && !ok2; p++) ok2 = rack.connect(m->id, p, next, 0, &w2);
        (void)ok2;   // else the new module is a branch and the lane goes on as before
    }
    return m;
}

void removeHealed(Rack& rack, int id) {
    const auto cs = rack.cables();
    const Cable* in = nullptr;
    for (const Cable& c : cs) if (c.toModule == id && c.toPort == 0) in = &c;
    std::vector<Cable> outs;
    for (const Cable& c : cs) if (c.fromModule == id) outs.push_back(c);
    const int from = in ? in->fromModule : 0, fromPort = in ? in->fromPort : 0;
    rack.remove(id);
    if (!from) return;
    for (const Cable& o : outs) {
        std::string why;
        if (!rack.connect(from, fromPort, o.toModule, o.toPort, &why)) {
            Module* f = rack.find(from);
            for (int p = 0; f && p < (int)f->outputs().size(); p++) if (p != fromPort && rack.connect(from, p, o.toModule, o.toPort, &why)) break;
        }
    }
    rack.changed.store(true);
}

bool moveInLane(Rack& rack, int id, int dir) {
    // swapping a and b (a feeds b): feeder(a) -> b -> a -> successor(b)
    const auto lanes = layoutLanes(rack);
    int a = 0, b = 0;
    for (const Lane& l : lanes)
        for (size_t i = 0; i < l.ids.size(); i++) if (l.ids[i] == id) {
            if (dir < 0 && i > 0) { a = l.ids[i - 1]; b = id; }
            if (dir > 0 && i + 1 < l.ids.size()) { a = id; b = l.ids[i + 1]; }
        }
    if (!a || !b) return false;
    Module* ma = rack.find(a); Module* mb = rack.find(b);
    if (!ma || !mb || ma->inputs().empty() || mb->outputs().empty()) return false;
    const auto cs = rack.cables();
    const Cable* into = nullptr;
    for (const Cable& c : cs) if (c.toModule == a && c.toPort == 0) into = &c;
    std::vector<Cable> after;
    for (const Cable& c : cs) if (c.fromModule == b) after.push_back(c);
    int abPort = 0;
    for (const Cable& c : cs) if (c.fromModule == a && c.toModule == b && c.toPort == 0) abPort = c.fromPort;
    const Cable keepInto = into ? *into : Cable{};
    // the types must fit both ways round, else nothing changes
    if (ma->inputs()[0].type != mb->inputs()[0].type || ma->outputs()[(size_t)abPort].type != mb->outputs()[0].type) return false;
    std::string why;
    rack.disconnectInput(b, 0);
    for (const Cable& c : after) rack.disconnectInput(c.toModule, c.toPort);
    if (into) rack.connect(keepInto.fromModule, keepInto.fromPort, b, 0, &why); else rack.disconnectInput(a, 0);
    rack.connect(b, 0, a, 0, &why);
    for (const Cable& c : after) rack.connect(a, abPort, c.toModule, c.toPort, &why);
    std::swap(ma->x, mb->x); std::swap(ma->y, mb->y);
    rack.changed.store(true);
    return true;
}

}  // namespace sw
