// Router.hpp
// The router proper: turns "these tiles of a net are not connected yet" into inserted wire tiles.
//
// Flow (driven by SAM_Route.cpp, one layer at a time, several iterations per layer):
//   routeLayer          : finds unconnected nets on a layer, asks generateRoutePairs for
//                         pairs of tiles to join, and calls attemptRoutePair on each.
//   generateRoutePairs  : chooses the pairs; iteration 1 = same-X tiles, 2 = same-Y tiles,
//                         3+ = nearest-neighbour spanning, taking a different candidate
//                         each iteration so a stuck pair gets retried differently.
//   attemptRoutePair    : rebuilds the bloated planes, picks ports on both tiles, walks
//                         from both ends through free tiles until the two fronts meet,
//                         and inserts the wire as virt==1 tiles. If the route is too long
//                         or no port pair works, it falls back to switch routing.
//
// The two switch-routing functions are only DECLARED here: they hop to LI through a via and
// call back into attemptRoutePair. Their definitions live in the via headers, so any program
// that includes Router.hpp must also include those, or linking fails with "undefined reference".
#pragma once
#include <bits/stdc++.h>
#include "Switch_Routing.hpp"
#include "Search.hpp"
#include "RipUp.hpp"
using namespace std;

// Given a layerByNet map and current iteration number produce route pairs. This function is generic for any layer -> returns vector<RoutePair>.
vector<RoutePair> generateRoutePairs(
    const unordered_map<unsigned int, vector<CornerStitch*>> &layerByNet,
    int iter
) {
    vector<RoutePair> routePairs;

    for (auto &kv : layerByNet) {
        unsigned int net = kv.first;
        const auto &layers = kv.second;
        if (net == getNetId("#")) continue;
        if (layers.size() < 2) continue;
        // ---------- ITERATION 1 : SAME-X (VERTICAL FINGERS) ----------
        if (iter == 1) {
            auto tmp = layers;
            sort(tmp.begin(), tmp.end(),
            [](CornerStitch* a, CornerStitch* b) {
                float cxa = (a->getllx()+a->geturx())*0.5f;
                float cxb = (b->getllx()+b->geturx())*0.5f;
                float cya = (a->getlly()+a->getury())*0.5f;
                float cyb = (b->getlly()+b->getury())*0.5f;
                if (abs(cxa-cxb) > 0.1) 
                    return cxa < cxb;
                return cya < cyb;
            });

            for (size_t i = 0; i < tmp.size(); i++) {
                for (size_t j = i + 1; j < tmp.size(); j++) {
                    float a = (tmp[i]->getllx()+tmp[i]->geturx())*0.5f;
                    float b = (tmp[j]->getllx()+tmp[j]->geturx())*0.5f;
                    if (abs(a-b) < 0.1) {
                        routePairs.push_back({tmp[i]->getllx(), tmp[i]->getlly(), tmp[j]->getllx(), tmp[j]->getlly(), net});
                    }
                }
            }

            continue;
        }
        // ---------- ITERATION 2 : SAME-Y (HORIZONTAL MERGE) ----------
        if (iter == 2) {
            auto tmp = layers;
            sort(tmp.begin(), tmp.end(),
            [](CornerStitch* a, CornerStitch* b) {
                    float cxa = (a->getllx()+a->geturx())*0.5f;
                    float cxb = (b->getllx()+b->geturx())*0.5f;
                    float cya = (a->getlly()+a->getury())*0.5f;
                    float cyb = (b->getlly()+b->getury())*0.5f;
                    if (abs(cya-cyb) > 0.1) 
                        return cya < cyb;
                    return cxa < cxb;
            });

            for (size_t i = 0; i < tmp.size(); i++) {
                    for (size_t j = i + 1; j < tmp.size(); j++) {
                        float a = (tmp[i]->getlly()+tmp[i]->getury())*0.5f;
                        float b = (tmp[j]->getlly()+tmp[j]->getury())*0.5f;
                        if (abs(a-b) < 0.1) {
                            routePairs.push_back({tmp[i]->getllx(), tmp[i]->getlly(), tmp[j]->getllx(), tmp[j]->getlly(), net});
                        }
                    }
            }

            continue;
        }

        // ---------- ITERATION >= 3 : CENTER-BASED CONNECT ----------
        vector<CornerStitch*> connected;
        vector<CornerStitch*> unconnected = layers;

        // anchor = leftmost poly
        auto anchor = *min_element(unconnected.begin(), unconnected.end(),
            [](CornerStitch* a, CornerStitch* b) {
                return a->getllx() < b->getllx();
            });

        connected.push_back(anchor);
        unconnected.erase(remove(unconnected.begin(), unconnected.end(), anchor), unconnected.end());
        struct CandidatePair {
            CornerStitch* s;
            CornerStitch* d;
            float cost;
            CandidatePair(CornerStitch* s_, CornerStitch* d_, float c_): s(s_), d(d_), cost(c_) {}
        };
        vector<CandidatePair> Candidates;

        while (!unconnected.empty()) {
            Candidates.clear();
            CornerStitch* bestSrc = nullptr;
            CornerStitch* bestDst = nullptr;
            long bestCost = LONG_MAX;

            for (auto* s : connected) {
                for (auto* d : unconnected) {
                    if(!s || !d) continue;
                    float cx1 = (s->getllx() + s->geturx())*0.5;
                    float cy1 = (s->getlly() + s->getury())*0.5;
                    float cx2 = (d->getllx() + d->geturx())*0.5;
                    float cy2 = (d->getlly() + d->getury())*0.5;

                    float cost = llabs(cx1 - cx2) + llabs(cy1 - cy2);

                    if (cost < bestCost) {
                        bestCost = cost;
                        bestSrc = s;
                        bestDst = d;
                    }
                    if(iter > 3){
                        Candidates.push_back({s, d, cost});
                    }
                }
            }
            if(iter > 3){
                if (Candidates.empty()) break;
                sort(Candidates.begin(), Candidates.end(), [](const CandidatePair& a, const CandidatePair& b) {
                    return a.cost < b.cost;
                });
                int idx = 0;
                idx = min((int)Candidates.size() - 1, iter - 3); 
                DBG(D_PAIRS) << "ig I should try a new route pair, trying idx: " << idx << "\n";
                bestSrc = Candidates[idx].s;
                bestDst = Candidates[idx].d;
            }
            if (!bestSrc || !bestDst) break;

            routePairs.push_back({bestSrc->getllx(), bestSrc->getlly(), bestDst->getllx(), bestDst->getlly(), net});
            connected.push_back(bestDst);
            unconnected.erase(remove(unconnected.begin(), unconnected.end(), bestDst), unconnected.end());
        }
    }
    sort(routePairs.begin(), routePairs.end(),
    [](RoutePair& a, RoutePair& b) {
            long cost_a = llabs(a.src_x-a.dst_x) + llabs(a.src_y-a.dst_y);
            long cost_b = llabs(b.src_x-b.dst_x) + llabs(b.src_y-b.dst_y);                         
            return cost_a < cost_b;
    });

    return routePairs;
}

// The first move out of a port: a straight stub of P = ceil(W/2) so the first bend is at least half a
// width off the tile edge. Gives the stub's tip, and false if foreign bloat or an obstacle is in front
// of the port (no room to leave). Depends only on the port, the bloated plane and the net.
inline bool portPushOut(const Port& port, CornerStitch* bloatedRoot, CornerStitch* src, Point& tip, long& P) {
    long W = routeWidth(src->getAttr());
    P = (W + 1) / 2;
    tip = {port.x, port.y};
    switch (port.normal) {          // the centre line runs straight out of the port for P
        case RIGHT: tip.x += P; break;
        case LEFT:  tip.x -= P; break;
        case UP:    tip.y += P; break;
        case DOWN:  tip.y -= P; break;
        default: return false;
    }
    auto passable = [&](CornerStitch* t) {
        bool isContact = (t->getAttr() == L_POLYCON || t->getAttr() == L_LIBRDRCON || t->getAttr() == L_MCON);
        bool own = (t->getNet() == src->getNet() && (t->getAttr() == src->getAttr() || isContact));
        return t->isSpace() || own;                      // foreign bloat/obstacle in the way = not passable
    };
    return centreLineClear(bloatedRoot, Point{port.x, port.y}, tip, passable);
}

// The head of a route can be a detour: it leaves one port, goes round, and comes back past another port of the same
// shape (a pad whose wire leaves sideways, drops under the pad and runs on below it). Here we try leaving by each OTHER
// port of the start shape and joining the route straight onto a later run of it, and keep that if it is shorter.
// Call it on the reversed path (and the other end's ports) to do the same for the far end.
// How you'd explain it: "if the wire passes right under where it started, start there instead."
inline vector<Point> shortcutHead(const vector<Point>& path, const vector<Port>& ports, CornerStitch* bloatedRoot,
                                  CornerStitch* srcRef, long bendCost) {
    auto score = [&](const vector<Point>& p) { return polyLength(p) + bendCost * polyBends(p); };
    vector<Point> best = path;
    for (const Port& port : ports) {
        Point start{port.x, port.y};
        if (start == path.front()) continue;
        Point tip; long P;
        if (!portPushOut(port, bloatedRoot, srcRef, tip, P)) continue;
        for (size_t k = 2; k < path.size(); ++k) {                    // a later run a-b of the route
            Point a = path[k - 1], b = path[k];
            bool horizontal = (a.y == b.y);
            // where the stub straight out of the tip meets that run (only if the run really passes by the tip)
            Point join = horizontal ? Point{tip.x, a.y} : Point{a.x, tip.y};
            bool onRun = horizontal ? (join.x >= min(a.x, b.x) && join.x <= max(a.x, b.x))
                                    : (join.y >= min(a.y, b.y) && join.y <= max(a.y, b.y));
            bool straight = horizontal ? (port.normal == UP || port.normal == DOWN) : (port.normal == LEFT || port.normal == RIGHT);
            if (!onRun || !straight || !lineIsFree(bloatedRoot, srcRef, tip, join)) continue;
            vector<Point> cand = {start, tip, join};
            cand.insert(cand.end(), path.begin() + k, path.end());
            cand = tidyPolyline(cand);
            if (score(cand) + 4 < score(best)) {                      // clearly shorter, not just different
                best = cand;
                DBG(D_SEARCH) << "  head cut: leave by port (" << port.x << "," << port.y << "), join at (" << join.x << "," << join.y << ")\n";
            }
        }
    }
    return best;
}

// The bloated plane keeps only ONE net's keep-out where two overlap (a wire's own net passes through its own keep-out),
// so a path can pass a spot that is too close to another net's metal. Here the finished wire is checked against the
// REAL plane: no metal of another named net within the layer's spacing of the wire. False = too close.
// How you'd explain it: "before drawing, make sure the wire really keeps its distance from everyone else."
inline bool wireKeepsSpacing(const vector<Point>& path, CornerStitch* realRoot, CornerStitch* src) {
    const long W = routeWidth(src->getAttr()), lo = W / 2, hi = W - lo;
    const long sp = (long)layerBloat(attrToLayerName(src->getAttr())) - (W + 1) / 2;
    const unsigned int unnamed = getNetId("#");
    auto sameConductor = [&](unsigned int a) { return a == src->getAttr() || a == L_POLYCON || a == L_LIBRDRCON || a == L_MCON; };
    for (size_t i = 1; i < path.size(); ++i) {
        const Point &a = path[i - 1], &b = path[i];
        long lx = min(a.x, b.x) - lo - sp, ux = max(a.x, b.x) + hi + sp;
        long ly = min(a.y, b.y) - lo - sp, uy = max(a.y, b.y) + hi + sp;
        for (auto* t : tilesInRect(realRoot, lx, ly, ux - lx, uy - ly))
            if (t && !t->isSpace() && sameConductor(t->getAttr()) && t->getNet() != src->getNet() && t->getNet() != unnamed) {
                DBG(D_SEARCH) << "  too close: segment (" << a.x << "," << a.y << ")-(" << b.x << "," << b.y << ") to net " << t->getNet() << " tile ("
                              << t->getllx() << "," << t->getlly() << ")-(" << t->geturx() << "," << t->getury() << ") attr " << t->getAttr() << " spacing " << sp << "\n";
                return false;
            }
    }
    return true;
}

// Extra room (in cells) kept around the shapes of nets that are still unrouted, so that a wire does not seal off
// their ports. Set by routeLayer for the first try of a pair; 0 = off. Env SAM_RESERVE=n.
inline long portReserve = 0;

// ---- Choosing better ends for a long route -------------------------------------------------------------
// A net's shapes are often several tiles that are already joined (a gate's top stub, the poly between the
// transistors, the bottom stub). The pair generator picks the two tiles whose CENTRES are closest, but the
// cheapest wire may run between two other tiles of the same shapes (e.g. bottom stub to bottom stub, round
// the bottom of the cell). So when a route comes out much longer than the straight distance, we try the
// other tile pairs and keep the cheapest.
inline bool searchingEnds = false;    // so the search does not start another search

// All tiles of the net on this layer that are already joined to `t` (t included).
vector<CornerStitch*> tilesJoinedTo(CornerStitch* t, int plane, CornerStitch* planeRoots[3],
                                    unordered_map<int, vector<RectRecord>>& rects) {
    vector<CornerStitch*> out;
    for (auto& r : rects[t->getAttr()]) {
        if (r.net != t->getNet()) continue;
        CornerStitch* c = findTileContaining(planeRoots[plane], r.lx + 0.1, r.ly + 0.1);
        if (c && !c->isSpace() && electricallyAdjacent(t, c) && find(out.begin(), out.end(), c) == out.end()) out.push_back(c);
    }
    return out;
}

// Looks for two other tiles (one joined to each end) whose route is clearly cheaper than `currentCost`.
// Gives true and fills `better` if it finds one.
bool findCheaperEnds(const RoutePair& rpair, unsigned long currentCost, int routePlane, CornerStitch* planeRoots[3],
                     CornerStitch* bloatedRoots[3], unordered_map<int, vector<RectRecord>>& rects,
                     int iter, bool bloat_src, RoutePair& better);

// Remove every wire logged from index `from` on (the pieces of a path that could not be finished).
inline void takeBackWires(CornerStitch*& root, size_t from) {
    set<pair<unsigned int, unsigned int>> touched;      // (layer, net) whose pads may have lost a piece under a wire
    for (size_t i = from; i < wireLog.size(); ++i)
        if (wireLog[i].alive) { removeWire(root, wireLog[i]); wireLog[i].alive = false; touched.insert({wireLog[i].attr, wireLog[i].net}); }
    for (auto& [attr, net] : touched) restoreNetPadsOnPlane(root, attr, net);
}

// attemptRoutePair: route a single RoutePair on the specified plane only
// Default values of some args given in function decalration in Switch_Routing.hpp
// A hop (two vias and a wire on the other layer) is taken when the direct route is long. But the hop's own wire can be
// just as long: then it only adds two vias. So the hop is tried for real, and kept only if its wire plus the price of
// its vias beats the direct route we already had. Otherwise everything the hop did is taken back and the caller
// goes on with the direct route. SAM_HOP_ALWAYS=1 keeps every hop that works (the old behaviour).
// How you'd explain it: "don't pay for two vias unless they save wire."
inline bool hopIfItPaysOff(const RoutePair& rpair, int iter, int anchorPlane, CornerStitch* planeRoots[3], CornerStitch* bloatedRoots[3],
                           unordered_map<int, vector<RectRecord>>& rects, long directCost) {
    static const bool always = getenv("SAM_HOP_ALWAYS") != nullptr;
    if (always) return attemptSwitchRouting(rpair, iter, anchorPlane, planeRoots, bloatedRoots, rects);
    const long VIA_COST = 10, MARGIN = 4;                                 // two vias = 20 = HOP_WORTH_LENGTH
    auto wireNow = [&]() { return runStats.length[0] + runStats.length[1] + runStats.length[2]; };
    Snapshot before = takeSnapshot(planeRoots, rects);
    vector<DiffusionContact> contactsBefore = diffusionContacts;
    const long wireBefore = wireNow();
    const size_t viasBefore = viaRecords.size();
    if (!attemptSwitchRouting(rpair, iter, anchorPlane, planeRoots, bloatedRoots, rects)) { dropSnapshot(before); return false; }
    long hopCost = (wireNow() - wireBefore) + VIA_COST * (long)(viaRecords.size() - viasBefore);
    if (hopCost + MARGIN <= directCost) { dropSnapshot(before); return true; }
    DBG(D_SUMMARY) << "hop for net " << netList[rpair.net] << " not worth it: hop " << hopCost << " vs direct " << directCost << " (taken back)\n";
    restoreSnapshot(before, planeRoots, rects);
    diffusionContacts = contactsBefore;
    rebuildRectsByLayer(planeRoots, rects);
    return false;
}

// The empty parts of a rectangle as x, y, w, h boxes (what a wire drawn there really adds).
inline vector<array<long,4>> emptyPartsAsBoxes(CornerStitch* root, long x, long y, long w, long h) {
    vector<array<long,4>> out;
    for (const PadRect& q : emptyPartsOf(root, PadRect{x, y, w, h})) out.push_back({q.x, q.y, q.w, q.h});
    return out;
}

bool attemptRoutePair(
    const RoutePair &rpair,
    int routePlane,
    CornerStitch* planeRoots[3],
    CornerStitch* bloatedRoots[3],
    unordered_map<int, vector<RectRecord>> &rectsByLayer,
    int iter,
    bool try_switch,
    bool bloat_src,
    bool advance_routepair,
    bool attemptedMetalSwitch
) {
    // Find src/dst tiles strictly on the routePlane
    CornerStitch* src = findTileContaining(planeRoots[routePlane], rpair.src_x, rpair.src_y);
    CornerStitch* dst = findTileContaining(planeRoots[routePlane], rpair.dst_x, rpair.dst_y);
    if (!src || !dst) { DBG(D_SEARCH) << "pair skipped: tile not found\n"; return false; }
    if (src->isSpace() || dst->isSpace() || src->getNet() != rpair.net || dst->getNet() != rpair.net) {
        DBG(D_SEARCH) << "pair skipped: the shape this pair was made for has moved\n";
        return false;
    }
    if (electricallyAdjacent(src, dst)) {
        DBG(D_CONN) << "Not routing Electrically Adjacent Tiles\n";
        return false;
    }
    // Reset bloated roots and re-insert all rects
    for (int p = 0; p < 3; ++p) {
        deleteRect(bloatedRoots[p], -20, -20, 200, 200);
    }
    for (auto &kv : rectsByLayer) {
        for (auto &r : kv.second) {
            insertTileRect(bloatedRoots[r.plane], r.lx, r.ly, r.wx, r.wy, r.attr, r.net, r.virt);
        }
    }
    for (int p = 0; p < 3; ++p) addBoundaryFrame(bloatedRoots[p]);      // the wall round the cell (Boundary.hpp)
    
    // Bloating (per-plane)
    vector<string> allLayers = {"ndiff","pdiff","ntransistor","ptransistor","polysilicon","m1", "li"};
    CornerStitch* src_in_bloated_plane = findTileContaining(bloatedRoots[routePlane], (src->getllx())+0.1, (src->getlly())+0.1);
    CornerStitch* dst_in_bloated_plane = findTileContaining(bloatedRoots[routePlane], (dst->getllx())+0.1, (dst->getlly())+0.1);

    for (const auto &layer : allLayers) {
        int a = layerNameToAttr(layer);
        int plane = layerNameToPlane(layer);
        unsigned long b = layerBloat(layer);
        auto it = rectsByLayer.find(a);
        if (it != rectsByLayer.end()){
            auto& vec = it->second;
            std::stable_partition(
                vec.begin(), vec.end(),
                [&](const RectRecord& r){
                    // keep these FIRST
                    return (r.net != src->getNet());
                }
            );
        }
        for (const auto &r : rectsByLayer[a]) {
            CornerStitch* t = findTileContaining(bloatedRoots[plane], r.lx + (long)r.wx*0.5, r.ly + (long)r.wy*0.5);
            if (!t) continue;
            if(!bloat_src){
                if (t == src_in_bloated_plane || t == dst_in_bloated_plane) continue;
            }
            unsigned long bb = b;
            if (portReserve > 0 && a == (int)src->getAttr() && r.net != src->getNet() && r.net != getNetId("#") &&
                !(fullyRoutedNetsByAttr.count(a) && fullyRoutedNetsByAttr[a].count(r.net)))
                bb = b + portReserve;                          // an unrouted net: leave room for its ports
            unsigned long drop = b - layerBloatHigh(layer);          // odd wire width: one less on the right and top
            bool ok1 = bloatByRect(t, bb - drop, bb, bb, bb - drop);
            if (!ok1) { 
                DBG(D_SEARCH) << "Bloating Failed " << plane << "\n"; 
            }
        }
    }
   

    // Ports: use bloated plane corresponding to routePlane
    bool useExtraPorts = (iter > 2);
    auto srcPorts = getPorts(src, bloatedRoots[routePlane], useExtraPorts);
    auto dstPorts = getPorts(dst, bloatedRoots[routePlane], useExtraPorts);
    if(advance_routepair){
        srcPorts = getPortsForNet(src, bloatedRoots[routePlane], useExtraPorts);
        dstPorts = getPortsForNet(dst, bloatedRoots[routePlane], useExtraPorts);
    }
    DBG(D_PORTS) << "\n=== SRC PORTS === (plane " << routePlane << ")\n";
    for (size_t i = 0; i < srcPorts.size(); ++i) {
        DBG(D_PORTS) << "S" << i << ": (" << srcPorts[i].x << "," << srcPorts[i].y <<")" << " , Normal: " << srcPorts[i].normal<<"\n";
    }
    DBG(D_PORTS) << "\n=== DST PORTS === (plane " << routePlane << ")\n";
    for (size_t i = 0; i < dstPorts.size(); ++i) {
        DBG(D_PORTS) << "D" << i << ": (" << dstPorts[i].x << "," << dstPorts[i].y << ")" << " , Normal: " << dstPorts[i].normal<<"\n";
    }

    if (srcPorts.empty() || dstPorts.empty()) {
        DBG(D_SEARCH) << "pair skipped: no ports, " << rpair.src_x << "," << rpair.src_y << " to " << rpair.dst_x << "," << rpair.dst_y << "\n";
        // a pad that is walled in on the main metal can still leave through the other metal
        if (try_switch && !attemptedMetalSwitch && routePlane == mainMetalPlane() && attemptSwitchRouting(rpair, iter, routePlane, planeRoots, bloatedRoots, rectsByLayer)) return true;
        return false;
    }
    // Drop ports with no room to leave, once, instead of finding that out pair by pair in the loop below.
    // (No early return if nothing is left: the loop must still reach the metal-switch fallback.)
    auto noRoom = [&](const Port& p) { Point tip; long P; return !portPushOut(p, bloatedRoots[routePlane], src, tip, P); };
    srcPorts.erase(remove_if(srcPorts.begin(), srcPorts.end(), noRoom), srcPorts.end());
    dstPorts.erase(remove_if(dstPorts.begin(), dstPorts.end(), noRoom), dstPorts.end());

    // Ports whose search front ran out of room: remember every tile it could reach.
    // Any port pair whose other end lies outside that region cannot succeed, so skip it.
    vector<pair<Port, unordered_set<CornerStitch*>>> deadSrcRegions, deadDstRegions;
    vector<pair<Port, Port>> failedRoutes;
    bool routed = false;
    vector<vector<Point>> pathPiecesG;
    vector<unsigned long> routeCostsG;
    bool noRoute = false;
    while (true) {
        Port bestSrc, bestDst;
        long bestCost = LONG_MAX;
        for (auto s : srcPorts) {
            for (auto d : dstPorts) {
                if (count(failedRoutes.begin(), failedRoutes.end(), make_pair(s, d)) > 0) continue;
                // a port facing away must U-turn: about two wire widths plus spacing
                const long PEN = 2 * ((long)routeWidth(src->getAttr()) + (long)layerBloat(attrToLayerName(src->getAttr())));
                const long BONUS = 2;   // small reward for a port that points at the other end
                long cost = llabs(s.x - d.x) + llabs(s.y - d.y) + facingCost(s, d, PEN, BONUS) + facingCost(d, s, PEN, BONUS);
                if (cost < bestCost) {
                    bestCost = cost;
                    bestSrc = s;
                    bestDst = d;
                }
            }
        }
        if (failedRoutes.size() == srcPorts.size() * dstPorts.size() || bestCost == LONG_MAX) {
            if (!attemptedMetalSwitch && (routePlane == mainMetalPlane() || routePlane == 0)) {
                // the layer is trapped (no route at all): hop to the layer above (poly -> li, or the main metal -> the other metal).
                // If that connects the pair we are done.
                if (attemptSwitchRouting(rpair, iter, routePlane, planeRoots, bloatedRoots, rectsByLayer)) return true;
                attemptedMetalSwitch = true;   // do not repeat it in the bloat_src=false retry below
                noRoute = true;
            }
            break;
        }
        if (count(failedRoutes.begin(), failedRoutes.end(), make_pair(bestSrc, bestDst)) > 0) continue;

        CornerStitch* start = src_in_bloated_plane;
        CornerStitch* end = dst_in_bloated_plane;                
        CornerStitch* curS;
        switch(bestSrc.normal){
            case LEFT:  curS = findTileContaining(bloatedRoots[routePlane], bestSrc.x-0.1,bestSrc.y); break;
            case RIGHT: curS = findTileContaining(bloatedRoots[routePlane], bestSrc.x+0.1,bestSrc.y); break;
            case UP:    curS = findTileContaining(bloatedRoots[routePlane], bestSrc.x,bestSrc.y+0.1); break;
            case DOWN:  curS = findTileContaining(bloatedRoots[routePlane], bestSrc.x,bestSrc.y-0.1); break;
            default: break;
        }
        CornerStitch* curD;
        switch(bestDst.normal){
            case LEFT:  curD = findTileContaining(bloatedRoots[routePlane], bestDst.x-0.1,bestDst.y); break;
            case RIGHT: curD = findTileContaining(bloatedRoots[routePlane], bestDst.x+0.1,bestDst.y); break;
            case UP:    curD = findTileContaining(bloatedRoots[routePlane], bestDst.x,bestDst.y+0.1); break;
            case DOWN:  curD = findTileContaining(bloatedRoots[routePlane], bestDst.x,bestDst.y-0.1); break;
            default: break;
        }
        if(!start || !curS || !curD){
            failedRoutes.push_back(make_pair(bestSrc,bestDst));
            continue;
        }
        bool unreachable = false;
        for (auto& dr : deadSrcRegions) if (dr.first == bestSrc && !dr.second.count(curD)) { unreachable = true; break; }
        if (!unreachable)
            for (auto& dr : deadDstRegions) if (dr.first == bestDst && !dr.second.count(curS)) { unreachable = true; break; }
        if (unreachable) { DBG(D_SEARCH) << "port pair skipped: other end outside the region this port can reach\n"; failedRoutes.push_back(make_pair(bestSrc, bestDst)); continue; }
        

        // ---------- BIDIRECTIONAL ROUTING ATTEMPT ----------
        pathPiecesG.clear();
        routeCostsG.clear();

        // SRC front
        Point curPointS = {bestSrc.x, bestSrc.y};
        vector<vector<Point>> pathPiecesS;
        vector<CornerStitch*> pathTilesS;
        vector<CornerStitch*> visitedTilesS;
        vector<unsigned long> routeCostsS;
        pathTilesS.push_back(curS);
        visitedTilesS.push_back(start);

        // DST front
        Point curPointD = {bestDst.x, bestDst.y};
        vector<vector<Point>> pathPiecesD;
        vector<CornerStitch*> pathTilesD;
        vector<CornerStitch*> visitedTilesD;
        vector<unsigned long> routeCostsD;
        pathTilesD.push_back(curD);
        visitedTilesD.push_back(end);

        int route_ittr = 0;
        bool meet = false;
        int deadFront = 0;   // 1 = src front ran out of room, 2 = dst front

        auto advanceOneStep = [&](CornerStitch*& cur, Point& curPoint, const Point& targetPoint,
            vector<unsigned long>& routeCosts, vector<vector<Point>>& pathPieces, vector<CornerStitch*>& pathTiles,
            vector<CornerStitch*>& visitedTiles, bool isSrc, int firstNormal = -1) -> bool{

            long MAX_TRIES = 1000;
            long i = 0;
            while(cur && i++<1000){
                vector<CornerStitch*> rightTiles  = rightNeighbors(cur);
                vector<CornerStitch*> topTiles    = topNeighbors(cur);
                vector<CornerStitch*> leftTiles   = leftNeighbors(cur);
                vector<CornerStitch*> bottomTiles = bottomNeighbors(cur);
                CornerStitch* next = nullptr;
                CornerStitch* prev = pathTiles.back();
                Point exit;
                long bestCost = LONG_MAX;
                bool isFirstStep = pathPieces.empty();

                 for (auto& [nbrs, dir] : vector<pair<vector<CornerStitch*>, int>>{
                        {rightTiles,  RIGHT},
                        {topTiles,    UP},
                        {leftTiles,   LEFT},
                        {bottomTiles, DOWN}
                    }) {
                    // Enforce normal direction on first step only
                    if (isFirstStep && firstNormal != -1 && dir != firstNormal) continue;

                    for (auto nbr : nbrs) {
                        if(nbr == pathTiles.back() && nbr == visitedTiles.back()) continue;
                        if(count(visitedTiles.begin(),visitedTiles.end(),nbr) > 0 && count(pathTiles.begin(),pathTiles.end(),nbr) == 0 ) continue;
                        if(cur->isBloat()){
                            if(pathTiles.size()==2 || (prev && prev->isBloat())){
                                if(nbr->isBloat()) continue;
                                else if(!(nbr->isSpace() || (nbr->getAttr()==src->getAttr() && nbr->getNet()==src->getNet()))) continue;
                            }
                            else if(!(!nbr->isBloat() && cur->getAttr()==nbr->getAttr() && cur->getNet()==nbr->getNet())) continue;
                        }
                        else if(!(nbr->isSpace() || (nbr->getAttr()==src->getAttr() && nbr->getNet()==src->getNet()))) continue;
                        

                        Point candidate = findClosestPoint(nbr, targetPoint);
                        long cost = llabs(candidate.x - targetPoint.x) +
                                    llabs(candidate.y - targetPoint.y);
                        
                        if (cost < bestCost) {
                            bestCost = cost;
                            next = nbr;
                        }
                    }
                }

                if(!next || bestCost==LONG_MAX){
                    if (pathPieces.empty()) { deadFront = isSrc ? 1 : 2; return false; }
                    curPoint = pathPieces.back().front();
                    pathPieces.pop_back();
                    routeCosts.pop_back();
                    next = pathTiles.back();
                    pathTiles.pop_back();
                    visitedTiles.pop_back();
                    visitedTiles.push_back(cur);
                    cur = next;
                    continue;
                }
                if(count(pathTiles.begin(),pathTiles.end(),next) > 0){
                    while(cur != next){
                        cur = pathTiles.back();
                        curPoint = pathPieces.back().front();
                        pathTiles.pop_back();
                        pathPieces.pop_back();
                        routeCosts.pop_back();
                    }
                    continue;
                }
                if(next->getNet() == start->getNet() && !next->isBloat()){
                    CornerStitch* origin = isSrc ? start : end;
                    // CornerStitch* check = findTileContaining(planeRoots[layerToPlane(attrToLayer(next->getAttr()))],next->getllx()+0.1)
                    if(electricallyAdjacent(next,origin)){
                        cur = next;
                        curPoint = findClosestPoint(next,targetPoint);
                        routeCosts.clear(); pathTiles.clear(); pathPieces.clear();
                        pathTiles.push_back(cur);
                        visitedTiles.push_back(cur);
                    }
                }
                
                exit = findClosestPoint(next, curPoint); 
                bool defaultH = (firstNormal == LEFT || firstNormal == RIGHT);
                bool dir  = inferPreferHorizontal(pathPieces, defaultH);
                pathPieces.push_back(pathInTile(cur, curPoint, exit, dir));
                pathTiles.push_back(cur);
                visitedTiles.push_back(cur);
                unsigned long pathCost = llabs(curPoint.x - exit.x) + llabs(curPoint.y - exit.y);
                routeCosts.push_back(pathCost);

                cur = next;
                curPoint = exit;
                return true;
            }
            return false;
        };
        // Push straight out of the port by P = ceil(W/2) so the first bend is at least
        // half a width off the tile edge. Returns false if there's no room in front.
        auto advanceStepOne = [&](const Port& port, CornerStitch* bloatedRoot, CornerStitch* src,
                            CornerStitch*& cur, Point& curPoint,
                            vector<vector<Point>>& pieces, vector<unsigned long>& costs,
                            vector<CornerStitch*>& tiles, vector<CornerStitch*>& visited) -> bool{
            Point tip; long P;
            if (!portPushOut(port, bloatedRoot, src, tip, P)) return false;
            pieces.push_back({curPoint, tip});
            costs.push_back(P);
            tiles.push_back(cur);       // keep tiles/pieces in step, like advanceOneStep
            visited.push_back(cur);
            curPoint = tip;             // cur stays: the stub lies inside the first (band) tile
            return true;
        };

        if (!advanceStepOne(bestSrc, bloatedRoots[routePlane], src, curS, curPointS, pathPiecesS, routeCostsS, pathTilesS, visitedTilesS) ||
            !advanceStepOne(bestDst, bloatedRoots[routePlane], src, curD, curPointD, pathPiecesD, routeCostsD, pathTilesD, visitedTilesD)) {
            DBG(D_SEARCH) << "port pair skipped: no room to push out\n";
            failedRoutes.push_back(make_pair(bestSrc, bestDst));   // no room to push out of one of the ports
            continue;
        }
        if (curS == curD || curS->containsPointAllEdges(curPointD.x, curPointD.y) || curD->containsPointAllEdges(curPointS.x, curPointS.y)) 
            meet = true;
        // -------- A* search (new) --------
        static const bool useOldSearch = getenv("SAM_OLD_SEARCH") != nullptr;
        if (!meet && !useOldSearch) {
            static const long BEND_COST = getenv("SAM_BEND") ? atol(getenv("SAM_BEND")) : 4;
            SearchTask task{curS, curPointS, bestSrc.normal, curD, curPointD, src, start, end, BEND_COST, bestDst.normal};
            static const int DEPTH = getenv("SAM_DEPTH") ? atoi(getenv("SAM_DEPTH")) : 0;   // 0 = search everything
            static const int TMODE = getenv("SAM_TARGET") ? atoi(getenv("SAM_TARGET")) : 1;
            static const int COMMIT = getenv("SAM_COMMIT") ? atoi(getenv("SAM_COMMIT")) : 1;
            static const bool INTERVAL = getenv("SAM_INTERVAL") != nullptr;
            SearchResult res = DEPTH > 0 ? searchLookahead(task, DEPTH, TMODE, COMMIT) : (INTERVAL ? searchIntervalPath(task) : searchPath(task));
            // The look-ahead can lose a route: backtracking marks a tile dead when it only looked dead from where the
            // front stood. Before we believe "no way through" (and skip other port pairs because of it), ask the
            // complete search. How you'd explain it: "look-ahead first; A* only settles whether a route exists at all."
            static const bool noFallback = getenv("SAM_NO_FALLBACK") != nullptr;
            bool askedFullSearch = false;
            if (DEPTH > 0 && !res.found && !noFallback) {
                res = searchPath(task);
                askedFullSearch = true;
                DBG(D_SUMMARY) << "lookahead fallback: complete search " << (res.found ? "found a route" : "found none") << "\n";
            }
            if (!res.found) {
                if (DEPTH > 0 && !askedFullSearch) {
                    if (res.dstBoxedIn) { visitedTilesD = res.visited; deadFront = 2; }
                    else if (res.srcBoxedIn) { visitedTilesS = res.visited; deadFront = 1; }
                } else if (res.exhausted) { visitedTilesS = res.visited; deadFront = 1; }
            } else {
                if (res.restarted) { pathPiecesS.clear(); routeCostsS.clear(); }   // the wire leaves from other metal of the net
                for (size_t i = 0; i < res.pieces.size(); ++i) { pathPiecesS.push_back(res.pieces[i]); routeCostsS.push_back(res.costs[i]); }
                if (!res.endedAtGoalPoint) { pathPiecesD.clear(); routeCostsD.clear(); curPointD = pathPiecesS.back().back(); }
                else curPointD = res.pieces.empty() ? curPointS : res.pieces.back().back();
                curPointS = curPointD;
                curS = curD;     // the merge below adds a zero-length piece
                meet = true;
            }
        }
        // -------- alternating SRC → DST → SRC → DST (old search) --------
        while (!meet && curS && curD && useOldSearch && route_ittr++ < 50) {
            // Step 1
            if (route_ittr == 1){
               
            }
            
            // SRC advances toward DST
            if (!advanceOneStep(curS, curPointS, curPointD, routeCostsS, pathPiecesS, pathTilesS, visitedTilesS, true, bestSrc.normal)) break;
            if (curS == curD ||
                curS->containsPointAllEdges(curPointD.x, curPointD.y)) {
                meet = true;
                break;
            }

            // DST advances toward SRC
            if (!advanceOneStep(curD, curPointD, curPointS, routeCostsD, pathPiecesD, pathTilesD, visitedTilesD, false, bestDst.normal)) break;
            if (curD == curS ||
                curD->containsPointAllEdges(curPointS.x, curPointS.y)) {
                meet = true;
                break;
            }
        }
        // -------- merge paths if meeting occurred --------

        if (meet) {
            bool dir = inferPreferHorizontal(pathPiecesS, true);
            pathPiecesS.push_back(pathInTile(curS, curPointS, curPointD, dir));
            routeCostsS.push_back(llabs(curPointS.x - curPointD.x) + llabs(curPointS.y - curPointD.y));

            reverse(pathPiecesD.begin(), pathPiecesD.end());
            reverse(routeCostsD.begin(), routeCostsD.end());
            for (auto& piece : pathPiecesD) {
                reverse(piece.begin(), piece.end());
                pathPiecesS.push_back(piece);
            }
            for (auto& cost : routeCostsD) {
                routeCostsS.push_back(cost);
            }

            pathPiecesG = pathPiecesS;
            routeCostsG = routeCostsS;
            static const bool noSmooth = getenv("SAM_NO_SMOOTH") != nullptr;
            if (!noSmooth) {
                vector<Point> whole;
                for (auto& piece : pathPiecesG) whole.insert(whole.end(), piece.begin(), piece.end());
                long W = routeWidth(src->getAttr());
                static const long SMOOTH_BEND = getenv("SAM_BEND") ? atol(getenv("SAM_BEND")) : 4;
                whole = straightenPath(whole, bloatedRoots[routePlane], src, W, SMOOTH_BEND);
                static const bool noHeadCut = getenv("SAM_NO_HEAD_CUT") != nullptr;
                if (!noHeadCut) {   // start (and end) by another port if the route passes right by it
                    whole = shortcutHead(whole, srcPorts, bloatedRoots[routePlane], src, SMOOTH_BEND);
                    reverse(whole.begin(), whole.end());
                    whole = shortcutHead(whole, dstPorts, bloatedRoots[routePlane], src, SMOOTH_BEND);
                    reverse(whole.begin(), whole.end());
                }
                pathPiecesG = {whole};
                routeCostsG = {(unsigned long)polyLength(whole)};
            }
            {   // never accept a path that is too close to another net's metal on the real plane
                vector<Point> w;
                for (auto& piece : pathPiecesG) w.insert(w.end(), piece.begin(), piece.end());
                static const bool noSpacingCheck = getenv("SAM_NO_SPACING_CHECK") != nullptr;
                if (!noSpacingCheck && !wireKeepsSpacing(w, planeRoots[routePlane], src)) {
                    DBG(D_SEARCH) << "path rejected: too close to another net's metal\n";
                    failedRoutes.push_back(make_pair(bestSrc, bestDst));
                    pathPiecesG.clear(); routeCostsG.clear();
                    continue;
                }
            }
            routed = true;
        }
        
        if (routed) {
            unsigned long totalCost = 0;
            for (auto &c : routeCostsG) totalCost += c;
            if (dryRunRoute) { dryRunCost = totalCost; return true; }   // only asked for the price

            // ideal = Manhattan distance between the two ports actually used; the path starts and ends there
            long ideal = llabs(bestSrc.x - bestDst.x) + llabs(bestSrc.y - bestDst.y);

            // tuning params: require BOTH an additive and multiplicative exceed to trigger switch
            const unsigned long OVERHEAD_ADD = 12;   // absolute extra allowed
            const double OVERHEAD_FACTOR = 1.2;      // multiplicative factor

            bool excessive = false;
            bool excessive_m = false;

            if (ideal > 0) {
                excessive = (totalCost > ideal + OVERHEAD_ADD) && ((double)totalCost > OVERHEAD_FACTOR * (double)ideal);
                // A layer hop costs two vias. Take it when the detour is longer than that is worth: about 20 grid units
                // (10 per via). Measured on the 38 cells: 24 leaves visible U-turns, 16 adds ~70 % more vias for 5 % less wire.
                static const long HOP_WORTH_LENGTH = getenv("SAM_HOP_ADD") ? atol(getenv("SAM_HOP_ADD")) : 20;
                excessive_m = totalCost > ideal + HOP_WORTH_LENGTH;

            } else {
                excessive = false;
                excessive_m = false;
            }
            // Much longer than straight? Maybe two other tiles of the same shapes are cheaper to join.
            if (!dryRunRoute && !searchingEnds && try_switch && (routePlane == 0 ? excessive : (excessive_m && routePlane == mainMetalPlane()))) {
                RoutePair better;
                if (findCheaperEnds(rpair, totalCost, routePlane, planeRoots, bloatedRoots, rectsByLayer, iter, bloat_src, better)) {
                    DBG(D_SEARCH) << "Cheaper ends found for net " << rpair.net << " (was " << totalCost << ")\n";
                    searchingEnds = true;
                    bool ok = attemptRoutePair(better, routePlane, planeRoots, bloatedRoots, rectsByLayer, iter, try_switch, bloat_src, advance_routepair, attemptedMetalSwitch);
                    searchingEnds = false;
                    return ok;
                }
            }
            if (excessive && try_switch && routePlane == 0) {
                DBG(D_SEARCH) << "Route found but cost " << totalCost << " >> ideal " << ideal
                    << " ; shoudld do switch routing for net " << rpair.net << "\n";
                if (hopIfItPaysOff(rpair, iter, 0, planeRoots, bloatedRoots, rectsByLayer, (long)totalCost)) return true;
                // The attempt moved tiles around, so the tile pointers held here may be stale: start the pair again, without switch routing.
                return attemptRoutePair(rpair, routePlane, planeRoots, bloatedRoots, rectsByLayer, iter, false, bloat_src, advance_routepair, attemptedMetalSwitch);

            }
            if (excessive_m && try_switch && routePlane == mainMetalPlane()) {
                DBG(D_SEARCH) << "Route found but cost " << totalCost << " >> ideal " << ideal
                    << " ; shoudld do switch routing for net " << rpair.net << "\n";
                if (hopIfItPaysOff(rpair, iter, routePlane, planeRoots, bloatedRoots, rectsByLayer, (long)totalCost)) return true;
                // The attempt moved tiles around, so the tile pointers held here may be stale: start the pair again, without switch routing.
                return attemptRoutePair(rpair, routePlane, planeRoots, bloatedRoots, rectsByLayer, iter, false, bloat_src, advance_routepair, attemptedMetalSwitch);

            }
            // Resolve src/dst on the REAL plane once, before the insertion loop
            CornerStitch* realSrc = findTileContaining(planeRoots[routePlane], rpair.src_x, rpair.src_y);
            CornerStitch* realDst = findTileContaining(planeRoots[routePlane], rpair.dst_x, rpair.dst_y);

            {   // end both ends of the wire on the middle of the metal they join, not on its corner
                static const bool noLand = getenv("SAM_NO_LAND") != nullptr;
                vector<Point> whole;
                for (auto& piece : pathPiecesG) whole.insert(whole.end(), piece.begin(), piece.end());
                whole = tidyPolyline(whole);
                long Wl = routeWidth(src->getAttr());
                static const bool noSlide = getenv("SAM_NO_SLIDE") != nullptr;
                if (!noSlide) {
                    slidePortToStraighten(whole, false, planeRoots[routePlane], bloatedRoots[routePlane], src, Wl);
                    slidePortToStraighten(whole, true,  planeRoots[routePlane], bloatedRoots[routePlane], src, Wl);
                    if (!getenv("SAM_NO_TOWARDS")) {
                        slidePortTowardsRun(whole, false, planeRoots[routePlane], bloatedRoots[routePlane], src, Wl);
                        slidePortTowardsRun(whole, true,  planeRoots[routePlane], bloatedRoots[routePlane], src, Wl);
                    }
                }
                if (!getenv("SAM_NO_FLATTEN")) {
                    flattenPushOut(whole, false, bloatedRoots[routePlane], src);
                    flattenPushOut(whole, true,  bloatedRoots[routePlane], src);
                }
                static const bool noArm = getenv("SAM_NO_ARM") != nullptr;
                if (!noArm) {
                    slideArmOntoPad(whole, false, planeRoots[routePlane], bloatedRoots[routePlane], src, Wl);
                    slideArmOntoPad(whole, true,  planeRoots[routePlane], bloatedRoots[routePlane], src, Wl);
                }
                if (!noLand) {
                    landWholeWidth(whole, false, planeRoots[routePlane], bloatedRoots[routePlane], src, Wl);
                    landWholeWidth(whole, true,  planeRoots[routePlane], bloatedRoots[routePlane], src, Wl);
                    pathPiecesG = {whole};
                }
                static const bool noTrim = getenv("SAM_NO_TRIM_END") != nullptr;
                if (!noTrim) {
                    if (!getenv("SAM_NO_JOG")) cutJogOffStub(whole, false, planeRoots[routePlane], src, Wl);
                    if (!getenv("SAM_NO_JOG")) cutJogOffStub(whole, true,  planeRoots[routePlane], src, Wl);
                    trimOverhangAtEnd(whole, false, planeRoots[routePlane], src, Wl);
                    trimOverhangAtEnd(whole, true,  planeRoots[routePlane], src, Wl);
                    pathPiecesG = {whole};
                }
            }
            Point current = pathPiecesG.front().front();   // the port, or where the wire left the net's metal
            // statistics for the run summary
            long len, nb; pathStats(pathPiecesG, len, nb);
            runStats.length[routePlane] += len; runStats.bends[routePlane] += nb; runStats.routes[routePlane]++;
            logRoute(routePlane, src->getNet(), len, nb, ideal, bestSrc.x, bestSrc.y, bestDst.x, bestDst.y);

            DBG(D_SEARCH) << bestSrc.x << "," << bestSrc.y << " " << bestDst.x << "," << bestDst.y << " : Routed \n";
            for (size_t i = 0; i < pathPiecesG.size(); i++) {
                DBG(D_SEARCH) << "PathPiece " << i << ": ";
                for (size_t j = 0; j < pathPiecesG[i].size(); j++) {
                    DBG(D_SEARCH) << "(" << pathPiecesG[i][j].x << ", " << pathPiecesG[i][j].y << ") ";
                }
                DBG(D_SEARCH) << endl;
            }

            const size_t logStart = wireLog.size();   // wires drawn for this path start here, so a failed path can be taken back
            const unsigned int srcAttr = src->getAttr(), srcNet = src->getNet();   // read them now: drawing a wire can merge tiles and free src
            for (auto &pathPiece : pathPiecesG) {
                for (auto &point : pathPiece) {
                    if (point.x == current.x && point.y == current.y) continue;
                    const float W = routeWidth(srcAttr);
                    long halfW = (long)(W / 2.0f);  // floor: for W=3, halfW=1
                    bool ok = false;
                    if (point.x == current.x) {
                        long y = point.y > current.y ? current.y : point.y;
                        long h = llabs(point.y - current.y) + W;
                        const vector<array<long,4>> parts = emptyPartsAsBoxes(planeRoots[routePlane], point.x - halfW, y - halfW, W, h);
                        ok = insertTileRect(planeRoots[routePlane], point.x - halfW, y - halfW, W, h, srcAttr, srcNet, 1);
                        if (ok) logWire(routePlane, point.x - halfW, y - halfW, W, h, srcNet, srcAttr, &parts);
                        if (!ok) DBG(D_SEARCH) << "Insertion failed" << " attr: " << srcAttr <<  endl;
                    } else {
                        long x = point.x > current.x ? current.x : point.x;
                        long w = llabs(point.x - current.x) + 2;
                        const vector<array<long,4>> parts = emptyPartsAsBoxes(planeRoots[routePlane], x - halfW, point.y - halfW, w, W);
                        ok = insertTileRect(planeRoots[routePlane], x - halfW, point.y - halfW, w, W, srcAttr, srcNet, 1);
                        if (ok) logWire(routePlane, x - halfW, point.y - halfW, w, W, srcNet, srcAttr, &parts);
                        if (!ok) DBG(D_SEARCH) << "Insertion failed" << " attr: " << srcAttr <<  endl;

                    }
                    if (!ok) {   // a piece could not be drawn: take back the pieces already drawn, they would only be a dead-end stub
                        takeBackWires(planeRoots[routePlane], logStart);
                        return false;
                    }
                    current = point;

                    // // Re-resolve on real plane after each insertion (tiles may have merged via coalesce)
                    realSrc = findTileContaining(planeRoots[routePlane], rpair.src_x, rpair.src_y);
                    realDst = findTileContaining(planeRoots[routePlane], rpair.dst_x, rpair.dst_y);
                    if (ok && realSrc && realDst && electricallyAdjacent(realSrc, realDst)) {
                        DBG(D_CONN) << "Elec - genuinely connected on real plane\n";
                        return true;
                    }
                }
            }
            return true;
        } 
        else {
            if (deadFront) runStats.deadFronts++;
            if (deadFront == 1) deadSrcRegions.push_back({bestSrc, unordered_set<CornerStitch*>(visitedTilesS.begin(), visitedTilesS.end())});
            if (deadFront == 2) deadDstRegions.push_back({bestDst, unordered_set<CornerStitch*>(visitedTilesD.begin(), visitedTilesD.end())});
            failedRoutes.push_back(make_pair(bestSrc, bestDst));
            DBG(D_SEARCH) << "Routing between " << bestSrc.x << "," << bestSrc.y << " and "
                 << bestDst.x << "," << bestDst.y << " : fail\n";
        }
    }
    if (!routed && noRoute) {
        // All port pairs failed - net is trapped!
        if (try_switch && routePlane == 1) {  // For M1 plane
            DBG(D_SEARCH) << "All routes failed for net " << rpair.net 
                << " on M1 - attempting switch to LI\n";
            // if (ok) return true;
        }
    }
    if (!routed && bloat_src) {
        DBG(D_SEARCH) << "Retrying with bloat_src=false for net " << rpair.net << "\n";
        return attemptRoutePair(rpair, routePlane, planeRoots, bloatedRoots, rectsByLayer, iter, try_switch, false, advance_routepair, attemptedMetalSwitch);
    }
    return false;
}

bool findCheaperEnds(const RoutePair& rpair, unsigned long currentCost, int routePlane, CornerStitch* planeRoots[3],
                     CornerStitch* bloatedRoots[3], unordered_map<int, vector<RectRecord>>& rects,
                     int iter, bool bloat_src, RoutePair& better)
{
    CornerStitch* src = findTileContaining(planeRoots[routePlane], rpair.src_x, rpair.src_y);
    CornerStitch* dst = findTileContaining(planeRoots[routePlane], rpair.dst_x, rpair.dst_y);
    if (!src || !dst) return false;
    vector<CornerStitch*> srcSide = tilesJoinedTo(src, routePlane, planeRoots, rects);
    vector<CornerStitch*> dstSide = tilesJoinedTo(dst, routePlane, planeRoots, rects);

    struct Candidate { CornerStitch *s, *d; long centreGap; };
    vector<Candidate> all;
    auto centre = [](CornerStitch* t, long& cx, long& cy) { cx = (t->getllx() + t->geturx()) / 2; cy = (t->getlly() + t->getury()) / 2; };
    for (auto* s : srcSide) for (auto* d : dstSide) {
        if (s == src && d == dst) continue;
        long sx, sy, dx, dy; centre(s, sx, sy); centre(d, dx, dy);
        all.push_back({s, d, labs(sx - dx) + labs(sy - dy)});
    }
    sort(all.begin(), all.end(), [](const Candidate& a, const Candidate& b) { return a.centreGap < b.centreGap; });
    if (all.size() > 4) all.resize(4);          // a few tries are enough, each one is a full search

    unsigned long bestCost = currentCost;
    bool found = false;
    for (auto& c : all) {
        RoutePair alt = { c.s->getllx(), c.s->getlly(), c.d->getllx(), c.d->getlly(), rpair.net };
        dryRunRoute = true; dryRunCost = -1;
        bool ok = attemptRoutePair(alt, routePlane, planeRoots, bloatedRoots, rects, iter, false, bloat_src, false, true);
        dryRunRoute = false;
        if (ok && dryRunCost >= 0 && (unsigned long)dryRunCost + 6 < bestCost) {   // clearly cheaper, not just different
            bestCost = dryRunCost; better = alt; found = true;
        }
    }
    return found;
}

// Route one layer (layerAttr) for a single iteration. This function will rebuild the per-net lists,
// filter already connected nets and try to route routePairs for that layer.
void routeLayer(
    int layerAttr,
    CornerStitch* planeRoots[3],
    CornerStitch* bloatedRoots[3],
    unordered_map<int, vector<RectRecord>> &rectsByLayer,
    int iter
) {
    // Rebuild layer-by-net for requested layer (tiles on that layer/attr)
    unordered_map<unsigned int, vector<CornerStitch*>> layerByNet;
    rebuildLayerByNet(layerAttr, planeRoots, layerByNet, rectsByLayer);
    
    // Remove nets already recorded as fully routed for this attribute
    if (fullyRoutedNetsByAttr.count(layerAttr)) {
        for (auto netId : fullyRoutedNetsByAttr[layerAttr]) {
            layerByNet.erase(netId);
        }
    }

    // Find nets already fully electrically connected and record them permanently
    unordered_map<unsigned int, vector<unsigned int>> toErase;
    for (auto &kv : layerByNet) {
        unsigned int net = kv.first;
        if (net == getNetId("#")) continue;
        if (WholeNetElectricallyConnected(kv.second)) { 
            DBG(D_SUMMARY) << "Net: " << net << " fully routed on attr " << layerAttr << "\n";
            fullyRoutedNetsByAttr[layerAttr].insert(net);
            toErase[kv.second[0]->getAttr()].push_back(net);
        }
    }
    for (auto &kv : toErase) {
        for (unsigned int net : kv.second) {
            layerByNet.erase(net);
        }
    }
    bool allTrivial = true;
    for (auto &kv : layerByNet) {
        if (kv.second.size() > 1) {
            allTrivial = false;
            break;
        }
    }
    if (allTrivial) return;

    // Generate route pairs for this layer
    vector<RoutePair> routePairs = generateRoutePairs(layerByNet, iter);
    stable_partition(routePairs.begin(), routePairs.end(), [](const RoutePair& p) { return routeFirst.count(p.net) > 0; });   // nets just freed up for go first

    // Determine which plane corresponds to this attribute and route only on that plane
    int routePlane = layerNameToPlane(attrToLayerName(layerAttr));
    if (routePlane < 0) return;
    
    // For each route pair attempt routing (on routePlane only)
    rebuildRectsByLayer(planeRoots, rectsByLayer);
    for (auto rpair : routePairs) {
        static const long RESERVE = getenv("SAM_RESERVE") ? atol(getenv("SAM_RESERVE")) : 0;
        portReserve = RESERVE;
        bool done = attemptRoutePair(rpair, routePlane, planeRoots, bloatedRoots, rectsByLayer, iter);
        if (!done && RESERVE > 0) {              // no way through with the extra room: try again with the normal bloat
            portReserve = 0;
            attemptRoutePair(rpair, routePlane, planeRoots, bloatedRoots, rectsByLayer, iter);
        }
        portReserve = 0;
        rebuildRectsByLayer(planeRoots, rectsByLayer);
    }
    commitInsertedTile(planeRoots[routePlane]);
    rebuildRectsByLayer(planeRoots, rectsByLayer);
}

// Every net that has a wire on this layer's plane (used to "start the layer over").
inline vector<unsigned int> netsWithWires(int layerAttr) {
    int plane = layerNameToPlane(attrToLayerName(layerAttr));
    set<unsigned int> nets;
    for (const WireRec& w : wireLog)
        if (w.alive && w.plane == plane && w.net != getNetId("#")) nets.insert(w.net);
    return vector<unsigned int>(nets.begin(), nets.end());
}

// Which nets to rip up, in the order to try them: every victim alone (best first, at most 6), then pairs of the best four.
// How you'd explain it: "first try pulling out one net at a time; if that is not enough, pull out two together."
inline vector<vector<unsigned int>> ripUpCandidates(const vector<unsigned int>& victims) {
    vector<vector<unsigned int>> groups;
    for (size_t i = 0; i < victims.size() && i < 6; ++i) groups.push_back({victims[i]});
    for (size_t i = 0; i < victims.size() && i < 4; ++i)
        for (size_t j = i + 1; j < victims.size() && j < 4; ++j) groups.push_back({victims[i], victims[j]});
    return groups;
}

// Rip-up and re-route for a layer the main loop gave up on. Up to `maxTrials` (over the whole run) of these, one candidate net each:
//   1. copy the planes,  2. remove the candidate's wires,  3. route the stuck nets first, then the removed net again,
//   4. keep the result only if fewer nets are stuck than before; otherwise put the copy back and try the next candidate.
// So a rip-up can never leave the layout worse than it was. Returns true if something was kept.
inline bool ripUpAndReroute(int layer, CornerStitch* planeRoots[3], CornerStitch* bloatedRoots[3],
                            unordered_map<int, vector<RectRecord>>& rectsByLayer, int maxIters, int maxTrials) {
    static int trials = 0;
    vector<unsigned int> stuck;
    vector<unsigned int> victims = rankVictims(layer, planeRoots, rectsByLayer, stuck);
    size_t before = stuck.size();
    vector<vector<unsigned int>> candidates = ripUpCandidates(victims);
    candidates.push_back(netsWithWires(layer));   // last resort: start the layer over with the stuck nets first
    for (auto& group : candidates) {
        if (trials >= maxTrials) break;
        ++trials;
        Snapshot snap = takeSnapshot(planeRoots, rectsByLayer);
        for (unsigned int v : group) ripUpNet(layer, v, planeRoots);
        rebuildRectsByLayer(planeRoots, rectsByLayer);
        routeFirst.clear();
        routeFirst.insert(stuck.begin(), stuck.end());
        for (int it = 1; it <= maxIters; ++it) {
            routeLayer(layer, planeRoots, bloatedRoots, rectsByLayer, it);
            if (stuckNets(layer, planeRoots, rectsByLayer).empty()) break;
        }
        routeFirst.clear();
        size_t after = stuckNets(layer, planeRoots, rectsByLayer).size();
        runStats.ripups++;
        DBG(D_SUMMARY) << "rip-up: " << group.size() << " net(s) starting with " << group[0] << ": stuck nets " << before << " -> " << after << (after < before ? " (kept)\n" : " (taken back)\n");
        if (after < before) { dropSnapshot(snap); return true; }
        restoreSnapshot(snap, planeRoots, rectsByLayer);
        rebuildRectsByLayer(planeRoots, rectsByLayer);
    }
    return false;
}


// ---------------------------------------------------------------------------------------------
// Last-resort rip-up: also take a net's poly via out. Used only when the usual rip-up (wires only) did not help.
// A poly via is planned before routing, right next to its gate stub; its pad and bridge can wall in a neighbour
// (the neighbour has no way round the stub). So: take the via and the net's poly wires out, route the stuck nets
// first, then put the via back as close as it now fits, and route again.
// How you'd explain it: "the via stays out of the way until the stuck net has gone past, then it comes back."

// Take the planned poly vias of one net out: exactly the pads they added, and their records.
inline int takePlannedViasOut(unsigned int net, CornerStitch* planeRoots[3]) {
    int n = 0;
    for (size_t i = 0; i < viaRecords.size();) {
        if (viaRecords[i].net == net && viaRecords[i].planned) {
            for (auto& [plane, q] : viaRecords[i].added) deleteRectExactly(planeRoots[plane], q.x, q.y, q.w, q.h);
            viaRecords.erase(viaRecords.begin() + i); ++n;
        } else ++i;
    }
    return n;
}

// Nets (not stuck themselves) with a planned poly via close to the stuck nets, the nearest first.
inline vector<unsigned int> viaVictims(int layer, const vector<unsigned int>& stuck, CornerStitch* planeRoots[3],
                                       unordered_map<int, vector<RectRecord>>& rects) {
    long bx0, by0, bx1, by1;
    stuckNets(layer, planeRoots, rects, &bx0, &by0, &bx1, &by1);
    const long MARGIN = 8;
    bx0 -= MARGIN; by0 -= MARGIN; bx1 += MARGIN; by1 += MARGIN;
    vector<pair<long, unsigned int>> ranked;
    for (const ViaRecord& v : viaRecords) {
        if (!v.planned || find(stuck.begin(), stuck.end(), v.net) != stuck.end()) continue;
        ViaRule r = viaRule(v.stack);
        if (v.x + r.padW <= bx0 || v.x >= bx1 || v.y + r.padH <= by0 || v.y >= by1) continue;
        long cx = v.x + r.padW / 2, cy = v.y + r.padH / 2;
        ranked.push_back({labs(cx - (bx0 + bx1) / 2) + labs(cy - (by0 + by1) / 2), v.net});
    }
    sort(ranked.begin(), ranked.end());
    vector<unsigned int> out;
    for (auto& r : ranked) if (find(out.begin(), out.end(), r.second) == out.end()) out.push_back(r.second);
    return out;
}

// The room straight out from each gate stub of the stuck nets (the side away from the transistor), a few units deep.
// How you'd explain it: "a stuck net leaves its gate through the end of the stub, so nobody may build there."
inline vector<array<long,4>> roomInFrontOfStubs(const vector<unsigned int>& stuck, unordered_map<unsigned int, vector<CornerStitch*>>& polyByNet) {
    const long DEPTH = 8;
    auto isTrans = [](CornerStitch* t) { return t && (t->getAttr() == L_NTRANS || t->getAttr() == L_PTRANS); };
    vector<array<long,4>> out;
    for (unsigned int net : stuck) {
        if (!polyByNet.count(net)) continue;
        for (CornerStitch* t : polyByNet[net]) {
            if (isTrans(t->top()))    out.push_back({t->getllx(), t->getlly() - DEPTH, t->geturx(), t->getlly()});   // stub under a transistor: leaves downwards
            if (isTrans(t->bottom())) out.push_back({t->getllx(), t->getury(), t->geturx(), t->getury() + DEPTH});   // stub over a transistor: leaves upwards
        }
    }
    return out;
}

inline bool ripUpViasAndReroute(int layer, CornerStitch* planeRoots[3], CornerStitch* bloatedRoots[3],
                                unordered_map<int, vector<RectRecord>>& rectsByLayer, int maxIters) {
    static int viaTrials = 0;
    static const int MAX_TRIALS = getenv("SAM_VIA_RIPUP") ? atoi(getenv("SAM_VIA_RIPUP")) : 6;   // per run; 0 = off
    if (layer != L_POLY || mainMetalAttr != L_LI) return false;      // poly vias are planned up front only with li first
    vector<unsigned int> stuck = stuckNets(layer, planeRoots, rectsByLayer);
    if (stuck.empty()) return false;
    const size_t before = stuck.size();
    vector<unsigned int> victims = viaVictims(layer, stuck, planeRoots, rectsByLayer);
    auto routeAgain = [&]() {
        for (int it = 1; it <= maxIters; ++it) {
            routeLayer(layer, planeRoots, bloatedRoots, rectsByLayer, it);
            if (stuckNets(layer, planeRoots, rectsByLayer).empty()) break;
        }
    };
    // For each neighbour, two attempts. 0: its via stays out until the stuck nets are through, then comes back. 1: the via comes
    // back first, but keeps clear of the room in front of the stuck nets' gate stubs (so it does not wall them in again).
    for (size_t k = 0; k < victims.size() && k < 3; ++k) {
        const unsigned int net = victims[k];
        for (int attempt = 0; attempt < 2; ++attempt) {
            if (viaTrials >= MAX_TRIALS) return false;
            ++viaTrials;
            Snapshot snap = takeSnapshot(planeRoots, rectsByLayer);
            takePlannedViasOut(net, planeRoots);
            ripUpNet(layer, net, planeRoots);
            rebuildRectsByLayer(planeRoots, rectsByLayer);
            bool back = true;
            unordered_map<unsigned int, vector<CornerStitch*>> byNet;
            if (attempt == 1) {
                rebuildLayerByNet(L_POLY, planeRoots, byNet, rectsByLayer);
                viaKeepOut = roomInFrontOfStubs(stuck, byNet);
                back = byNet.count(net) && placePolyViaForNet(net, byNet[net][0], planeRoots, bloatedRoots, rectsByLayer);
                viaKeepOut.clear();
                rebuildRectsByLayer(planeRoots, rectsByLayer);
            }
            routeFirst.clear(); routeFirst.insert(stuck.begin(), stuck.end());
            routeAgain();                                // the stuck nets go first
            routeFirst.clear();
            if (attempt == 0) {                          // the via comes back after them
                rebuildLayerByNet(L_POLY, planeRoots, byNet, rectsByLayer);
                back = byNet.count(net) && placePolyViaForNet(net, byNet[net][0], planeRoots, bloatedRoots, rectsByLayer);
                rebuildRectsByLayer(planeRoots, rectsByLayer);
                routeAgain();
            }
            const size_t after = stuckNets(layer, planeRoots, rectsByLayer).size();
            runStats.ripups++;
            DBG(D_SUMMARY) << "via rip-up: net " << netList[net] << " attempt " << attempt << ": stuck nets " << before << " -> " << after
                           << (back ? "" : ", via could not go back") << ((back && after < before) ? " (kept)\n" : " (taken back)\n");
            if (back && after < before) { dropSnapshot(snap); return true; }
            restoreSnapshot(snap, planeRoots, rectsByLayer);
            rebuildRectsByLayer(planeRoots, rectsByLayer);
        }
    }
    return false;
}

// ---------------------------------------------------------------------------------------------
// Quality pass: routes that are much longer than the distance between their ports are usually walled in by another
// net's wire that was laid first. For each such route, try taking out the net and the wire that is in the way,
// route the detoured net first, then the other one again. Keep it only if everything is still connected and the layer
// got shorter (length + a price per bend). Otherwise the planes are put back exactly as they were.
// How you'd explain it: "if a wire goes the long way round because another wire is in its way, let it go first."

// What is on one plane, as one number: length plus a price per bend of every live route.
inline long routeScore(int plane) {
    const long BEND_PRICE = 4;
    long s = 0;
    for (const RouteRec& r : routeLog) if (r.alive && r.plane == plane) s += r.len + BEND_PRICE * r.bends;
    return s;
}

// A net that has vias (it hopped layers) is left alone: its wires on the other layers depend on this one.
// li first: the poly contacts are planned before routing and stay put when li wires are ripped, so they do not count.
inline bool netHasVias(unsigned int net, unsigned int layer) {
    for (const ViaRecord& v : viaRecords)
        if (v.net == net && !(layer == L_LI && v.stack == VIA_POLY_LI)) return true;
    return false;
}

inline int improveDetours(int layer, CornerStitch* planeRoots[3], CornerStitch* bloatedRoots[3],
                          unordered_map<int, vector<RectRecord>>& rectsByLayer, int maxIters, int maxTrials) {
    static const long WORTH = getenv("SAM_QUALITY_WORTH") ? atol(getenv("SAM_QUALITY_WORTH")) : 8;            // a detour must be this much longer than the straight distance to be worth a try
    const long MARGIN = 4;           // and the result must be at least this much better
    static const long VIA_PRICE = getenv("SAM_QUALITY_VIA") ? atol(getenv("SAM_QUALITY_VIA")) : 20;   // a via costs as much as a layer hop is worth (HOP_WORTH_LENGTH)
    int plane = layerNameToPlane(attrToLayerName(layer));
    if (plane < 0) return 0;
    int trials = 0, kept = 0;
    for (int pass = 0; pass < 3 && trials < maxTrials; ++pass) {
        // the worst detours first
        vector<pair<long, RouteRec>> bad;
        for (const RouteRec& r : routeLog)
            if (r.alive && r.plane == plane && r.len - r.ideal > WORTH) bad.push_back({-(r.len - r.ideal), r});
        sort(bad.begin(), bad.end(), [](const pair<long, RouteRec>& a, const pair<long, RouteRec>& b) { return a.first < b.first; });
        bool changed = false;
        for (auto& entry : bad) {
            const RouteRec& route = entry.second;
            if (trials >= maxTrials) break;
            if (ripCount[route.net] >= 2 || netHasVias(route.net, layer)) continue;
            // the nets whose wires lie in the box between the two ports (where the straight route would go)
            long bx0 = min(route.srcX, route.dstX) - 2, bx1 = max(route.srcX, route.dstX) + 2;
            long by0 = min(route.srcY, route.dstY) - 2, by1 = max(route.srcY, route.dstY) + 2;
            unordered_map<unsigned int, long> inTheWay;
            for (const WireRec& w : wireLog) {
                if (!w.alive || w.plane != plane || w.net == route.net || w.net == getNetId("#")) continue;
                long ox = max(0L, min(bx1, w.lx + w.wx) - max(bx0, w.lx)), oy = max(0L, min(by1, w.ly + w.wy) - max(by0, w.ly));
                if (ox * oy > 0) inTheWay[w.net] += ox * oy;
            }
            vector<pair<long, unsigned int>> ranked;
            for (auto& kv : inTheWay) if (ripCount[kv.first] < 2 && !netHasVias(kv.first, layer)) ranked.push_back({-kv.second, kv.first});
            sort(ranked.begin(), ranked.end());
            for (size_t k = 0; k < ranked.size() && k < 3 && trials < maxTrials; ++k) {
                ++trials;
                unsigned int blocker = ranked[k].second;
                Snapshot snap = takeSnapshot(planeRoots, rectsByLayer);
                long before = routeScore(plane) + VIA_PRICE * (long)viaRecords.size();
                ripUpNet(layer, route.net, planeRoots);
                ripUpNet(layer, blocker, planeRoots);
                rebuildRectsByLayer(planeRoots, rectsByLayer);
                routeFirst.clear(); routeFirst.insert(route.net);
                for (int it = 1; it <= maxIters; ++it) {
                    routeLayer(layer, planeRoots, bloatedRoots, rectsByLayer, it);
                    if (stuckNets(layer, planeRoots, rectsByLayer).empty()) break;
                }
                routeFirst.clear();
                bool connected = stuckNets(layer, planeRoots, rectsByLayer).empty();
                long after = routeScore(plane) + VIA_PRICE * (long)viaRecords.size();
                DBG(D_SUMMARY) << "quality: net " << netList[route.net] << " (detour " << route.len - route.ideal << ") with net " << netList[blocker]
                               << " out of the way: score " << before << " -> " << after << (connected ? "" : ", not connected")
                               << ((connected && after + MARGIN <= before) ? " (kept)\n" : " (taken back)\n");
                if (connected && after + MARGIN <= before) { dropSnapshot(snap); ++kept; changed = true; runStats.ripups++; break; }
                restoreSnapshot(snap, planeRoots, rectsByLayer);
                rebuildRectsByLayer(planeRoots, rectsByLayer);
            }
            if (changed) break;          // the list of detours is out of date: start the pass again
        }
        if (!changed) break;
    }
    return kept;
}

// ---------------------------------------------------------------------------------------------
// Order pass: a net that hopped layers (it has vias) cannot be ripped out alone, but the layer can be routed again from
// its start with that net FIRST. The start of the layer is remembered, and for each net with a long detour (on any
// layer) the layer is redone with the net at the front of the queue. Kept only if everything is connected and the
// whole thing (length + bends + vias) got better, otherwise the finished layer is put back exactly.
// How you'd explain it: "the net that took the long way round did so because someone else got there first, so let it
// go first and see whether the total is better."

// Length + bends of every live route on every plane, plus a price per via.
inline long wholeScore() {
    long s = 0;
    for (int p = 0; p < 3; ++p) s += routeScore(p);
    static const long VIA_PRICE = getenv("SAM_QUALITY_VIA") ? atol(getenv("SAM_QUALITY_VIA")) : 20;
    return s + VIA_PRICE * (long)viaRecords.size();
}

// A copy of a snapshot, so that the original can be restored again for the next trial.
inline Snapshot copySnapshot(const Snapshot& s) {
    Snapshot c = s;
    for (int i = 0; i < 3; ++i) c.planes[i] = cloneGraph(s.planes[i]);
    return c;
}

inline int improveByOrder(int layer, const Snapshot& layerStart, const vector<DiffusionContact>& contactsAtStart,
                          CornerStitch* planeRoots[3], CornerStitch* bloatedRoots[3],
                          unordered_map<int, vector<RectRecord>>& rectsByLayer, int maxIters, int maxTrials) {
    static const long WORTH = getenv("SAM_ORDER_WORTH") ? atol(getenv("SAM_ORDER_WORTH")) : 16;
    const long MARGIN = 4;
    int trials = 0, kept = 0;
    unordered_set<unsigned int> tried;
    for (int pass = 0; pass < 3 && trials < maxTrials; ++pass) {
        vector<pair<long, unsigned int>> victims;                          // (-detour, net): worst first, one entry per net
        unordered_map<unsigned int, long> worst;
        for (const RouteRec& r : routeLog)
            if (r.alive && r.len - r.ideal > WORTH && !tried.count(r.net)) worst[r.net] = max(worst[r.net], r.len - r.ideal);
        for (auto& kv : worst) victims.push_back({-kv.second, kv.first});
        sort(victims.begin(), victims.end());
        bool changed = false;
        for (auto& v : victims) {
            if (trials >= maxTrials) break;
            ++trials; tried.insert(v.second);
            Snapshot finished = takeSnapshot(planeRoots, rectsByLayer);
            vector<DiffusionContact> contactsFinished = diffusionContacts;
            long before = wholeScore();
            Snapshot start = copySnapshot(layerStart);
            restoreSnapshot(start, planeRoots, rectsByLayer);
            diffusionContacts = contactsAtStart;
            rebuildRectsByLayer(planeRoots, rectsByLayer);
            routeFirst.clear(); routeFirst.insert(v.second);
            for (int it = 1; it <= maxIters; ++it) {
                routeLayer(layer, planeRoots, bloatedRoots, rectsByLayer, it);
                if (stuckNets(layer, planeRoots, rectsByLayer).empty()) break;
            }
            routeFirst.clear();
            bool connected = stuckNets(layer, planeRoots, rectsByLayer).empty();
            long after = wholeScore();
            bool keep = connected && after + MARGIN <= before;
            DBG(D_SUMMARY) << "order: net " << netList[v.second] << " first (detour " << -v.first << "): score " << before << " -> " << after
                           << (connected ? "" : ", not connected") << (keep ? " (kept)\n" : " (taken back)\n");
            if (keep) { dropSnapshot(finished); ++kept; changed = true; runStats.ripups++; break; }
            restoreSnapshot(finished, planeRoots, rectsByLayer);
            diffusionContacts = contactsFinished;
            rebuildRectsByLayer(planeRoots, rectsByLayer);
        }
        if (!changed) break;
    }
    return kept;
}
