// SPDX-License-Identifier: GPL-3.0-or-later
// Signalwerk stage 9: the rack seen as a signal path. The cables into input 0 make a tree: each module follows the one that feeds it.
// layoutLanes() lays it out in rows ("lanes"): a lane runs on through the first module fed, every further one starts a branch lane
// below. insertAfter() and removeHealed() change the chain the way the signal-path view needs it (no cables to draw by hand).
#pragma once
#include "rack.h"
#include <string>
#include <vector>

namespace sw {

struct Lane {
    std::vector<int> ids;     // modules left to right
    int parent = 0;           // the module this branch comes from (0: a lane of its own, starting at a source)
    int parentLane = -1, parentIndex = -1;
};
std::vector<Lane> layoutLanes(const Rack& rack);
int laneSuccessor(const std::vector<Lane>& lanes, int id);   // the next module in the same lane, or 0

// a new module of that type behind 'after': fed from it, and when it has an output of the right kind it takes over feeding what
// followed in the lane (else it becomes a branch). after = 0 or a module without inputs: a new lane. Returns the new module.
Module* insertAfter(Rack& rack, int after, const std::string& typeId, std::string* note);
// removes a module and closes the gap: what it fed is fed from its own feeder again (where the kinds fit)
void removeHealed(Rack& rack, int id);
// moves a module one place to the left (-1) or right (+1) inside its lane
bool moveInLane(Rack& rack, int id, int dir);

}  // namespace sw
