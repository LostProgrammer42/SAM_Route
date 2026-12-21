// Gate stubs: the poly end-cap that sticks out past a transistor on the side away from the channel.
//
// In the input a gate looks like this (bottom to top, n row):
//     stub  `#`   <- end-cap, unlabelled
//     transistor `#`
//     lead-in  A  <- the only part carrying the gate net
// So the router could only leave the gate through the lead-in, which is often walled in by its neighbours.
//
// Fix: before the shapes go into the planes, give the transistor and its stub the gate net, so
// lead-in + transistor + stub are one connected piece. Two things follow:
//   * the stub's far end becomes a port of the net (a second way out of the gate), and
//   * the stub is never asked to route to its own lead-in, because they are already one piece.
// The output file writes transistors back as `#` (see exportRect); the stub keeps the gate net, which is what it is.
//
// Depends on Layers.hpp only.
#pragma once
#include <bits/stdc++.h>
#include "Layers.hpp"
using namespace std;

struct RectLine { string net, layer; long x0, y0, x1, y1; };

inline bool isTransistorLayer(const string& layer) { return layer == "ntransistor" || layer == "ptransistor"; }

// Same x-range and the two shapes share a horizontal edge: `above` sits directly on top of `below`.
inline bool stackedOn(const RectLine& above, const RectLine& below) {
    return above.x0 == below.x0 && above.x1 == below.x1 && above.y0 == below.y1;
}

// For every transistor that has a labelled poly lead-in on one side, label the transistor and the
// unlabelled poly on its other side with the same net.
// How you'd explain it: "the gate is one strip of poly; only one end was named, so name the whole strip."
inline void giveGateNetToStubs(vector<RectLine>& rects) {
    for (RectLine& t : rects) {
        if (!isTransistorLayer(t.layer) || t.net != "#") continue;
        const RectLine* leadIn = nullptr;
        const RectLine* below = nullptr; const RectLine* above = nullptr;
        for (const RectLine& p : rects) {
            if (p.layer != "polysilicon") continue;
            if (stackedOn(t, p)) below = &p;
            if (stackedOn(p, t)) above = &p;
        }
        if (below && below->net != "#" && (!above || above->net == "#")) leadIn = below;
        else if (above && above->net != "#" && (!below || below->net == "#")) leadIn = above;
        if (!leadIn) continue;                                   // gate with no single named side: leave as is
        const RectLine* stub = (leadIn == below) ? above : below;
        string gateNet = leadIn->net;
        t.net = gateNet;
        if (stub && stub->net == "#") for (RectLine& r : rects) if (&r == stub) r.net = gateNet;
    }
}
