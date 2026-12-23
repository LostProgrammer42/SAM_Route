// Repair.hpp
// A supply pad or a signal pin that found no room after the routing: take the li and met1 wires off, place the missing
// pad / pin first on the bare layout, then route the wires again around it. Kept only if it is really better.
// How you'd explain it: "if there is no room left, clear the wires, put the pad down first, and let the router go round it."
#pragma once
#include "Power.hpp"
#include "RipUp.hpp"
#include "Router.hpp"
using namespace std;

// How many supply pads and pins are still missing (pads that were not placed + ports without a pin).
inline int missingPadsAndPins() {
    int n = 0;
    for (const PowerResult& r : powerResults) if (!r.placed) ++n;
    for (const PinResult& r : pinResults) if (r.state == 2) ++n;
    return n;
}

inline int nets_stuck(CornerStitch* planeRoots[3], unordered_map<int, vector<RectRecord>>& rects) {
    return (int)stuckNets(L_POLY, planeRoots, rects).size() + (int)stuckNets(mainMetalAttr, planeRoots, rects).size();
}

// Returns true when the repaired layout was kept. supplyPads / newPins are updated to the repaired counts.
inline bool repairMissing(CornerStitch* planeRoots[3], CornerStitch* bloatedRoots[3], unordered_map<int, vector<RectRecord>>& rects,
                          int maxIters, int& supplyPads, int& newPins) {
    static const bool off = getenv("SAM_NO_REPAIR") != nullptr;
    const int before = missingPadsAndPins();
    if (off || before == 0 || mainMetalAttr != L_LI) return false;

    rebuildRectsByLayer(planeRoots, rects);
    Snapshot snap = takeSnapshot(planeRoots, rects);
    const vector<PowerResult> powerBefore = powerResults;
    const vector<PinResult> pinsBefore = pinResults;
    const int padsBefore = supplyPads, newPinsBefore = newPins;
    const long unroutedBefore = runStats.unrouted;

    // 1. clear every wire on li and met1 (pads, vias and diffusion contacts stay)
    for (int attr : {(int)L_LI, (int)L_M1})
        for (unsigned int net : netsWithWires(attr)) ripUpNet(attr, net, planeRoots);
    rebuildRectsByLayer(planeRoots, rects);

    // 2. the missing pads and pins first, while the layers are bare
    supplyPads = addSupplyPads(planeRoots, rects);
    newPins = addSignalPins(planeRoots, bloatedRoots, rects);
    const int missingNow = missingPadsAndPins();
    for (const PowerResult& r : powerResults) if (!r.placed) DBG(D_SUMMARY) << "repair: " << r.net << " still has no pad on the bare layer (" << r.why << ")\n";

    // 3. route again around them
    for (int it = 1; it <= maxIters; ++it) {
        routeLayer(mainMetalAttr, planeRoots, bloatedRoots, rects, it);
        if (stuckNets(mainMetalAttr, planeRoots, rects).empty()) break;
    }
    const size_t stuckNow = stuckNets(mainMetalAttr, planeRoots, rects).size();
    DBG(D_SUMMARY) << "repair: missing pads/pins " << before << " -> " << missingNow << ", stuck nets " << stuckNow
                   << ((missingNow < before && stuckNow == 0) ? " (kept)\n" : " (taken back)\n");
    if (missingNow < before && stuckNow == 0) { dropSnapshot(snap); return true; }

    restoreSnapshot(snap, planeRoots, rects);
    rebuildRectsByLayer(planeRoots, rects);
    powerResults = powerBefore; pinResults = pinsBefore; supplyPads = padsBefore; newPins = newPinsBefore;
    runStats.unrouted = unroutedBefore;
    return false;
}
