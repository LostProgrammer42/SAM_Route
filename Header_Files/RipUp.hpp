// RipUp.hpp
// Rip-up and re-route. When a layer ends with nets that could not be connected, find the net whose wires are most in
// the way, remove ITS wires (not its pins, pads or vias), route the stuck net first, and let the removed net route again.
//
// To remove a wire we must know which tiles it is: every wire the router commits is logged (WireRec). After
// coalescing the wire may be part of a bigger tile, so removal first splits the tiles along the wire's edges.
#pragma once
#include "Layers.hpp"
#include "Corner_Stitch.hpp"
using namespace std;

struct WireRec {
    int plane;
    long lx, ly, wx, wy;
    unsigned int net, attr;
    bool alive = true;
    bool exact = false;                    // parts is known: removal takes out only what the wire added (SAM_OLD_WIRE_REMOVAL=1: everything of the net inside its box)
    vector<array<long,4>> parts;           // x, y, w, h: the parts of the wire's box that were empty before it was drawn
};

inline vector<WireRec> wireLog;                      // every wire rectangle the router has committed
inline unordered_set<unsigned int> routeFirst;       // nets that must be tried before the others (the ones just freed up for)
inline unordered_map<unsigned int, int> ripCount;    // how often each net has been ripped (a net is ripped at most twice)

// One committed route (a pair of ports joined by one path): its length, bends and the straight distance between its ports.
// Kept so that a route can be taken back out of the run statistics when its net is ripped up, and so that
// routes much longer than their ports are apart can be found.
struct RouteRec {
    int plane;
    unsigned int net;
    long len, bends, ideal;
    long srcX, srcY, dstX, dstY;
    bool alive = true;
};
inline vector<RouteRec> routeLog;

inline void logRoute(int plane, unsigned int net, long len, long bends, long ideal, long sx, long sy, long dx, long dy) {
    routeLog.push_back({plane, net, len, bends, ideal, sx, sy, dx, dy, true});
}

inline void logWire(int plane, long lx, long ly, unsigned long wx, unsigned long wy, unsigned int net, unsigned int attr,
                    const vector<array<long,4>>* addedParts = nullptr) {
    WireRec w{plane, lx, ly, (long)wx, (long)wy, net, attr, true};
    if (addedParts) { w.exact = true; w.parts = *addedParts; }
    wireLog.push_back(w);
}

// Remove the metal of one logged wire. Only tiles of the same net and layer inside the rectangle are cleared.
// How you'd explain it: a wire is drawn a little into the metal at each end (the pin it joins). Taking the wire out must not
// take that bit of pin with it, so the wire remembers the parts it really added and only those are removed.
inline void removeWire(CornerStitch*& root, const WireRec& w) {
    static const bool oldRemoval = getenv("SAM_OLD_WIRE_REMOVAL") != nullptr;
    if (w.exact && !oldRemoval) {
        for (auto& q : w.parts) deleteRectExactly(root, q[0], q[1], q[2], q[3]);
        coalesce(root, 20);
        return;
    }
    splitHorizontalEdge(root, w.ly, w.lx + 0.1, w.lx + w.wx - 0.1);
    splitHorizontalEdge(root, w.ly + w.wy, w.lx + 0.1, w.lx + w.wx - 0.1);
    splitVerticalEdge(root, w.lx, w.ly + 0.1, w.ly + w.wy - 0.1);
    splitVerticalEdge(root, w.lx + w.wx, w.ly + 0.1, w.ly + w.wy - 0.1);
    for (CornerStitch* t : tilesInRect(root, w.lx, w.ly, w.wx, w.wy)) {
        if (!t || t->isSpace()) continue;
        bool inside = t->getllx() >= w.lx && t->getlly() >= w.ly && t->geturx() <= w.lx + w.wx && t->getury() <= w.ly + w.wy;
        if (inside && t->getNet() == w.net && t->getAttr() == w.attr) { t->setVirt(0); t->setSpace(1); }
    }
    coalesce(root, 20);
}

// ---- snapshot of a plane: a full copy of the tile graph, so a failed rip-up can be taken back ----
inline vector<CornerStitch*> allTiles(CornerStitch* root) {
    vector<CornerStitch*> out;
    if (!root) return out;
    unordered_set<CornerStitch*> seen{root};
    deque<CornerStitch*> dq{root};
    while (!dq.empty()) {
        CornerStitch* t = dq.front(); dq.pop_front(); out.push_back(t);
        for (CornerStitch* n : {t->left(), t->right(), t->bottom(), t->top(), t->getContactBrother_1(), t->getContactBrother_2()})
            if (n && seen.insert(n).second) dq.push_back(n);
    }
    return out;
}

inline CornerStitch* cloneGraph(CornerStitch* root) {
    vector<CornerStitch*> old = allTiles(root);
    unordered_map<CornerStitch*, CornerStitch*> copy;
    for (CornerStitch* t : old) { CornerStitch* c = new CornerStitch(); c->copyState(*t); copy[t] = c; }
    auto m = [&](CornerStitch* p) -> CornerStitch* { return p ? copy[p] : nullptr; };
    for (CornerStitch* t : old) {
        CornerStitch* c = copy[t];
        c->setLeft(m(t->left())); c->setRight(m(t->right())); c->setBottom(m(t->bottom())); c->setTop(m(t->top()));
        c->setContactBrother_1(m(t->getContactBrother_1())); c->setContactBrother_2(m(t->getContactBrother_2()));
    }
    return root ? copy[root] : nullptr;
}

inline void freeGraph(CornerStitch* root) { for (CornerStitch* t : allTiles(root)) delete t; }

struct Snapshot {
    CornerStitch* planes[3] = {nullptr, nullptr, nullptr};
    vector<WireRec> wires;
    vector<ViaRecord> vias;
    unordered_map<int, unordered_set<unsigned int>> fullyRouted;
    unordered_map<int, vector<RectRecord>> rects;
    vector<RouteRec> routes;
    RunStats stats;
};

inline Snapshot takeSnapshot(CornerStitch* planeRoots[3], const unordered_map<int, vector<RectRecord>>& rects) {
    Snapshot s;
    for (int i = 0; i < 3; ++i) s.planes[i] = cloneGraph(planeRoots[i]);
    s.wires = wireLog; s.routes = routeLog; s.vias = viaRecords; s.fullyRouted = fullyRoutedNetsByAttr; s.rects = rects; s.stats = runStats;
    return s;
}

inline void restoreSnapshot(Snapshot& s, CornerStitch* planeRoots[3], unordered_map<int, vector<RectRecord>>& rects) {
    for (int i = 0; i < 3; ++i) { freeGraph(planeRoots[i]); planeRoots[i] = s.planes[i]; s.planes[i] = nullptr; }
    wireLog = s.wires; routeLog = s.routes; viaRecords = s.vias; fullyRoutedNetsByAttr = s.fullyRouted; rects = s.rects;
    for (int i = 0; i < 3; ++i) { runStats.length[i] = s.stats.length[i]; runStats.bends[i] = s.stats.bends[i]; runStats.routes[i] = s.stats.routes[i]; }   // routes that were taken back do not count
}

inline void dropSnapshot(Snapshot& s) { for (int i = 0; i < 3; ++i) { freeGraph(s.planes[i]); s.planes[i] = nullptr; } }

// Nets on this layer that are in more than one piece.
inline vector<unsigned int> stuckNets(int layerAttr, CornerStitch* planeRoots[3], unordered_map<int, vector<RectRecord>>& rects,
                                      long* bx0 = nullptr, long* by0 = nullptr, long* bx1 = nullptr, long* by1 = nullptr) {
    unordered_map<unsigned int, vector<CornerStitch*>> byNet;
    rebuildLayerByNet(layerAttr, planeRoots, byNet, rects);
    vector<unsigned int> stuck;
    if (bx0) { *bx0 = LONG_MAX; *by0 = LONG_MAX; *bx1 = LONG_MIN; *by1 = LONG_MIN; }
    for (auto& kv : byNet) {
        if (kv.first == getNetId("#") || kv.second.size() < 2 || WholeNetElectricallyConnected(kv.second)) continue;
        stuck.push_back(kv.first);
        if (bx0) for (CornerStitch* t : kv.second) {
            *bx0 = min(*bx0, t->getllx()); *by0 = min(*by0, t->getlly());
            *bx1 = max(*bx1, t->geturx()); *by1 = max(*by1, t->getury());
        }
    }
    return stuck;
}

// Nets whose wires cover most of the box around the stuck nets, best candidate first. A net already ripped twice is left out.
inline vector<unsigned int> rankVictims(int layerAttr, CornerStitch* planeRoots[3], unordered_map<int, vector<RectRecord>>& rects,
                                        vector<unsigned int>& stuck) {
    int plane = layerNameToPlane(attrToLayerName(layerAttr));
    long bx0, by0, bx1, by1;
    stuck = stuckNets(layerAttr, planeRoots, rects, &bx0, &by0, &bx1, &by1);
    vector<unsigned int> order;
    if (stuck.empty() || plane < 0) return order;
    const long MARGIN = 6;
    bx0 -= MARGIN; by0 -= MARGIN; bx1 += MARGIN; by1 += MARGIN;
    unordered_map<unsigned int, long> inTheWay;
    for (const WireRec& w : wireLog) {
        if (!w.alive || w.plane != plane || w.net == getNetId("#")) continue;
        if (find(stuck.begin(), stuck.end(), w.net) != stuck.end()) continue;
        long ox = max(0L, min(bx1, w.lx + w.wx) - max(bx0, w.lx)), oy = max(0L, min(by1, w.ly + w.wy) - max(by0, w.ly));
        if (ox * oy > 0) inTheWay[w.net] += ox * oy;
    }
    vector<pair<long, unsigned int>> ranked;
    for (auto& kv : inTheWay) if (ripCount[kv.first] < 2) ranked.push_back({-kv.second, kv.first});
    sort(ranked.begin(), ranked.end());
    for (auto& r : ranked) order.push_back(r.second);
    return order;
}

// How you'd explain it: a wire that was drawn over one of the net's pads takes the part of the pad under it with
// it when the wire is removed. So afterwards we draw the net's pads on this layer again, filling in only the
// cells that are empty now. The pads are the diffusion contact pads and the pads of the net's vias.
inline void restoreNetPadsOnPlane(CornerStitch*& root, int layerAttr, unsigned int net) {
    auto fill = [&](long x, long y, long w, long h) {
        for (long cx = x; cx < x + w; ++cx)
            for (long cy = y; cy < y + h; ++cy) {
                CornerStitch* t = findTileContaining(root, cx + 0.5, cy + 0.5);
                if (t && t->isSpace()) insertTileRect(root, cx, cy, 1, 1, layerAttr, net, 0);
            }
    };
    if (layerAttr == mainMetalAttr)
        for (const DiffusionContact& d : diffusionContacts)
            if (d.net == net) fill(d.x, d.y, d.w, d.h);
    for (const ViaRecord& v : viaRecords) {
        if (v.net != net) continue;
        vector<unsigned int> layers = viaLayers(v.stack);
        for (size_t i = 0; i < layers.size(); ++i)
            if (layers[i] == layerAttr) {
                PadRect pr = padOnLayer(viaRule(v.stack), i, v.x, v.y);
                fill(pr.x, pr.y, pr.w, pr.h);
            }
    }
    coalesce(root, 20);
}
inline void restoreNetPads(int layerAttr, unsigned int net, CornerStitch* planeRoots[3]) {
    restoreNetPadsOnPlane(planeRoots[layerNameToPlane(attrToLayerName(layerAttr))], layerAttr, net);
}

// Take all wires of one net off the layer's plane.
inline void ripUpNet(int layerAttr, unsigned int net, CornerStitch* planeRoots[3]) {
    int plane = layerNameToPlane(attrToLayerName(layerAttr));
    for (WireRec& w : wireLog)
        if (w.alive && w.plane == plane && w.net == net) { removeWire(planeRoots[plane], w); w.alive = false; }
    for (RouteRec& r : routeLog)                                        // its routes no longer count in the statistics
        if (r.alive && r.plane == plane && r.net == net) {
            runStats.length[plane] -= r.len; runStats.bends[plane] -= r.bends; runStats.routes[plane]--; r.alive = false;
        }
    restoreNetPads(layerAttr, net, planeRoots);
    ripCount[net]++;
    fullyRoutedNetsByAttr[layerAttr].erase(net);
}
