// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk stage 9: the signal-path view's chain logic: rows and branches from the cables, insert behind a module, remove and
// close the gap, move inside a row.
#include "core/chain.h"
#include "core/rack.h"
#include "modules/modules.h"
#include <cstdio>
#include <string>

static int fails = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("FAIL %s:%d: ", __FILE__, __LINE__); std::printf(__VA_ARGS__); std::printf("\n"); fails++; } } while (0)
using namespace sw;

static std::string types(Rack& r, const Lane& l) {
    std::string s;
    for (int id : l.ids) { if (!s.empty()) s += ">"; s += r.find(id)->typeId(); }
    return s;
}

int main() {
    Rack r;
    r.makeDefaultChain();   // audio_in > cleanup > control > speaker, control > spectrum
    auto lanes = layoutLanes(r);
    CHECK(lanes.size() == 2, "default: %zu lanes", lanes.size());
    CHECK(types(r, lanes[0]) == "audio_in>cleanup>control>speaker", "lane 0: %s", types(r, lanes[0]).c_str());
    CHECK(lanes.size() > 1 && types(r, lanes[1]) == "spectrum" && lanes[1].parentLane == 0 && r.find(lanes[1].parent)->typeId() == std::string("control"), "branch");

    // insert a filter chain behind cleanup: it lands between cleanup and control
    const int cleanup = lanes[0].ids[1], control = lanes[0].ids[2];
    std::string note;
    Module* lv = insertAfter(r, cleanup, "level_meter", &note);
    CHECK(lv, "insert");
    lanes = layoutLanes(r);
    CHECK(types(r, lanes[0]) == "audio_in>cleanup>level_meter>control>speaker", "after insert: %s", types(r, lanes[0]).c_str());
    // a decoder passes the sound on: it goes into the lane
    Module* rt = insertAfter(r, control, "rtty", &note);
    CHECK(rt, "rtty");
    lanes = layoutLanes(r);
    CHECK(types(r, lanes[0]) == "audio_in>cleanup>level_meter>control>rtty>speaker", "rtty in lane: %s", types(r, lanes[0]).c_str());
    removeHealed(r, rt->id);
    // a second speaker (no output) behind control: a branch, the lane stays
    Module* sp2 = insertAfter(r, control, "speaker", &note);
    CHECK(sp2, "speaker 2");
    lanes = layoutLanes(r);
    CHECK(types(r, lanes[0]) == "audio_in>cleanup>level_meter>control>speaker", "lane kept: %s", types(r, lanes[0]).c_str());
    CHECK(lanes.size() == 3, "lanes now %zu", lanes.size());
    // remove level: cleanup feeds control again
    removeHealed(r, lv->id);
    lanes = layoutLanes(r);
    CHECK(types(r, lanes[0]) == "audio_in>cleanup>control>speaker", "healed: %s", types(r, lanes[0]).c_str());
    // move cleanup to the right: audio_in > control > cleanup > speaker, branches stay on what was cleanup's successor's place
    CHECK(moveInLane(r, cleanup, +1), "move");
    lanes = layoutLanes(r);
    CHECK(types(r, lanes[0]) == "audio_in>control>cleanup>speaker", "moved: %s", types(r, lanes[0]).c_str());
    CHECK(!moveInLane(r, lanes[0].ids[0], -1), "nothing left of the source");
    // a source added on its own: a new lane
    Module* src = insertAfter(r, 0, "test_signal", &note);
    CHECK(src, "source");
    lanes = layoutLanes(r);
    CHECK(types(r, lanes.back()) == "test_signal", "own lane: %s", types(r, lanes.back()).c_str());
    // IQ chain: sdr > receiver; inserting the explorer between them
    Rack q;
    Module* sdr = q.add("iq_test", 0, 0);
    Module* rx = q.add("receiver", 200, 0);
    q.connect(sdr->id, 0, rx->id, 0, nullptr);
    Module* ex = insertAfter(q, sdr->id, "iq_explorer", &note);
    lanes = layoutLanes(q);
    CHECK(ex && types(q, lanes[0]) == "iq_test>iq_explorer>receiver", "iq: %s", types(q, lanes[0]).c_str());
    // an audio module behind an IQ module: no cable fits, the module stands alone
    Module* sp = insertAfter(q, ex->id, "speaker", &note);
    CHECK(sp && !q.inputConnected(sp->id, 0) && !note.empty(), "type mismatch note '%s'", note.c_str());
    std::printf(fails ? "test_chain: %d FAIL\n" : "test_chain: ok\n", fails);
    return fails ? 1 : 0;
}
