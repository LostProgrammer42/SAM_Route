// Power.hpp
// The step after routing that makes a cell usable by the power router (PWRoute): every supply net gets one
// li-met1 contact (mcon) with a met1 pad of at least 8 x 8 on it, labelled with the net and clear of other met1.
// It only adds shapes; nothing that was routed is moved. SAM_NO_POWER=1 switches it off.
//
// How you'd explain it:
//   1. For each supply net (names from prs2net.conf) look at its li shapes.
//   2. Try spots where a small li square (4 x 4, with the mcon in it) touches that li, and an 8 x 8 met1 pad
//      round the mcon. A spot is allowed when the li square keeps its spacing from other nets' li, the mcon stays off
//      every licon, and the met1 pad keeps its spacing from other nets' met1.
//   3. Take the best spot: close to the top or bottom edge of the cell (so the supply can drop in), on the 8-grid
//      if possible, little new metal outside the cell.
//   4. Put the squares into the planes and remember the via, so finalizeVias cuts the mcon.
//
// Depends on Layers.hpp, Corner_Stitch.hpp, Layout_Connectivity.hpp, Boundary.hpp. Li-first technologies only
// (with met1 first the supply is already on met1).
#pragma once
#include <bits/stdc++.h>
#include "Layers.hpp"
#include "Corner_Stitch.hpp"
#include "Layout_Connectivity.hpp"
#include "Boundary.hpp"
#include "Switch_Routing.hpp"      // emptyPartsOf
#include "RipUp.hpp"              // Snapshot
using namespace std;

struct Box { long x0, y0, x1, y1; };

// What the pass did, per supply net (printed in the summary and used by the tests).
struct PowerResult { string net; bool placed = false, reused = false; long padX = 0, padY = 0; string why; };   // why: the reason counts when nothing fitted
inline vector<PowerResult> powerResults;

// Gap test used for every spacing check: a violation when the boxes are closer than `space` in BOTH directions.
// (Two boxes that are far apart in x or in y cannot violate the rule.)
inline bool tooClose(const Box& a, const Box& b, long space) {
    long dx = max(a.x0 - b.x1, b.x0 - a.x1), dy = max(a.y0 - b.y1, b.y0 - a.y1);
    return dx < space && dy < space;
}

inline bool overlapsWithArea(const Box& a, const Box& b) {
    return min(a.x1, b.x1) > max(a.x0, b.x0) && min(a.y1, b.y1) > max(a.y0, b.y0);
}

// Are the boxes one clean piece of metal: they share a piece of edge at least `len` long, or they overlap by at least `len`
// in both directions? (A smaller overlap would leave a thin corner of metal, narrower than the minimum width.)
inline bool joinedMetal(const Box& a, const Box& b, long len) {
    long ox = min(a.x1, b.x1) - max(a.x0, b.x0), oy = min(a.y1, b.y1) - max(a.y0, b.y0);
    if (ox >= len && oy >= len) return true;
    if (ox >= len && (a.y1 == b.y0 || b.y1 == a.y0)) return true;
    if (oy >= len && (a.x1 == b.x0 || b.x1 == a.x0)) return true;
    return false;
}

// All boxes of one layer from the rectangle cache, split into the net's own and the others'.
struct LayerBoxes { vector<Box> own, others; };
inline LayerBoxes boxesOfLayer(unordered_map<int, vector<RectRecord>>& rects, unsigned int attr, unsigned int net) {
    LayerBoxes out;
    for (const RectRecord& r : rects[attr]) {
        if (r.net == NET_NONE) continue;
        Box b{r.lx, r.ly, r.lx + (long)r.wx, r.ly + (long)r.wy};
        (r.net == net ? out.own : out.others).push_back(b);
    }
    return out;
}

// Every licon (diffusion and poly contact) cut square, so the mcon is never put on top of one.
inline vector<Box> liconCuts() {
    vector<Box> cuts;
    for (const DiffusionContact& d : diffusionContacts) {
        const CutRule* c = techRules.viaAbove(d.onNdiff ? "ndiffusion" : "pdiffusion");
        if (!c) continue;
        long cx = d.x + (d.w - c->width) / 2, cy = d.y + (d.h - c->width) / 2;
        cuts.push_back({cx, cy, cx + c->width, cy + c->width});
    }
    for (const ViaRecord& v : viaRecords) {
        if (v.stack == VIA_LI_M1) continue;                 // mcons are listed by mconCuts()
        ViaRule r = viaRule(v.stack);
        long cx = v.x + r.offX(), cy = v.y + r.offY();
        cuts.push_back({cx, cy, cx + r.contactSize, cy + r.contactSize});
    }
    return cuts;
}

// The mcon cut squares that exist already (from li-met1 hops), with the net of each.
struct NetCut { Box cut; unsigned int net; };
inline vector<NetCut> mconCuts() {
    vector<NetCut> cuts;
    for (const ViaRecord& v : viaRecords) {
        if (v.stack != VIA_LI_M1) continue;
        ViaRule r = viaRule(v.stack);
        long cx = v.x + r.offX(), cy = v.y + r.offY();
        cuts.push_back({{cx, cy, cx + r.contactSize, cy + r.contactSize}, v.net});
    }
    return cuts;
}

// The sizes this pass works with, all from the technology files (nothing PDK specific is written here).
struct PowerSizes {
    long cut;          // mcon square
    long liPad;        // li square the mcon sits on (at least the li width and big enough for the li minimum area)
    long metPad;       // met1 pad PWRoute needs (8 x 8 in sky130l)
    long cutSpace;     // spacing between two mcons
    long liSpace, metSpace;
};
inline PowerSizes powerSizes() {
    PowerSizes s;
    const ViaRule v = viaRule(VIA_LI_M1);
    s.cut = v.contactSize;
    const MetalRule* li = techRules.metalByLef(roleLiLef);
    const MetalRule* m1 = techRules.metalByLef(roleM1Lef);
    long liMin = max(li->width, s.cut);
    while (liMin * liMin < li->minArea) ++liMin;
    s.liPad = max(liMin, s.cut + (li->width > s.cut ? 0 : 1));    // 4 x 4 in sky130l: area 16 >= 10 and one unit of margin round the cut
    s.metPad = getenv("SAM_PAD") ? atol(getenv("SAM_PAD")) : 8;
    s.cutSpace = max(v.cutSpacing, 1L);
    s.liSpace = li->spacing;
    s.metSpace = m1->spacing;
    return s;
}

// How good a spot is (smaller is better): near the top or bottom edge, on the 8-grid, inside the cell.
inline long spotCost(const Box& met, const Box& cellBox) {
    long toBottom = labs(met.y0 - cellBox.y0), toTop = labs(cellBox.y1 - met.y1);
    long cost = min(toBottom, toTop);
    if (met.x0 % 8 != 0) cost += 2;
    if (met.y0 % 4 != 0) cost += 1;
    if (met.x0 < cellBox.x0 || met.x1 > cellBox.x1 || met.y0 < cellBox.y0 || met.y1 > cellBox.y1) cost += 20;   // sticks out of the cell
    return cost;
}

// A li strip (3 wide) that joins box `pad` to box `t` across a gap of 1 or more units, when they face each other
// with at least 3 units of common width. Returns false when they do not.
inline bool connectorBetween(const Box& pad, const Box& t, long width, Box& out, long& gap) {
    long xo0 = max(pad.x0, t.x0), xo1 = min(pad.x1, t.x1), yo0 = max(pad.y0, t.y0), yo1 = min(pad.y1, t.y1);
    if (xo1 - xo0 >= width) {                                    // one above the other
        if (pad.y0 > t.y1)  { out = {xo0, t.y1, xo0 + width, pad.y0}; gap = pad.y0 - t.y1; return true; }
        if (pad.y1 < t.y0)  { out = {xo0, pad.y1, xo0 + width, t.y0}; gap = t.y0 - pad.y1; return true; }
    }
    if (yo1 - yo0 >= width) {                                    // side by side
        if (pad.x0 > t.x1)  { out = {t.x1, yo0, pad.x0, yo0 + width}; gap = pad.x0 - t.x1; return true; }
        if (pad.x1 < t.x0)  { out = {pad.x1, yo0, t.x0, yo0 + width}; gap = t.x0 - pad.x1; return true; }
    }
    return false;
}

// Put several rectangles into the planes, all or none. Where a rectangle lands on metal that is there already, only the empty
// parts are ours to take out again if a later one does not fit.
struct PlaneBox { unsigned int attr; Box b; };
inline bool insertAllOrNothing(CornerStitch* planeRoots[3], const vector<PlaneBox>& boxes, unsigned int net) {
    vector<pair<int, PadRect>> added;
    for (const PlaneBox& pb : boxes) {
        int plane = attrToPlane(pb.attr);
        PadRect r{pb.b.x0, pb.b.y0, pb.b.x1 - pb.b.x0, pb.b.y1 - pb.b.y0};
        vector<PadRect> empty = emptyPartsOf(planeRoots[plane], r);
        if (!insertTileRect(planeRoots[plane], r.x, r.y, r.w, r.h, pb.attr, net)) {
            for (auto& [pl, q] : added) deleteRectExactly(planeRoots[pl], q.x, q.y, q.w, q.h);
            return false;
        }
        for (const PadRect& q : empty) added.push_back({plane, q});
    }
    for (int p = 0; p < 3; ++p) coalesce(planeRoots[p], 10);
    return true;
}

// PWRoute drops its own met1-met2 via (6 x 6 landing) inside the pad, centred on a met2 track. Seen on the real flow (27 base cells):
// every supply pad whose left edge is 3 mod 4 failed ("POWER1" / "GROUND1"), pads at 0, 1 or 2 mod 4 passed. That fits met2 tracks
// 4 apart with a centre at 1 mod 4 (cell coordinates), so a pad is only used when such a landing fits inside it.
inline bool v1CanLand(long padX, long padW) {
    for (long c = padX + 3; c + 3 <= padX + padW; ++c) if (((c % 4) + 4) % 4 == 1) return true;
    return false;
}

// Two supply pads whose met2 columns (PWRoute's v1 landing + the met2 wire it builds up or down to the rail) come too close.
// Seen on the real flow: gcelem3x0 had Vdd below GND with the landings 4 apart and PWRoute failed the GND; every other base cell
// with Vdd below GND kept its landings 8 or more apart. This fits Vdd's rail on top and GND's on the bottom: the Vdd wire runs up
// past the GND pad, the GND wire down past the Vdd pad. So when Vdd is below GND their landing columns must be 8 or more apart.
inline long landingColumn(long padX, long padW) {
    for (long c = padX + 3; c + 3 <= padX + padW; ++c) if (((c % 4) + 4) % 4 == 1) return c;
    return -1;
}
inline bool padStrictCross = true;                                 // false: the second try, when no pad fits with the rule
inline bool crossClash(const string& netName, long px, long py, long padW) {
    if (!padStrictCross) return false;
    const bool isVdd = netName == techRules.vddName;
    const string other = isVdd ? techRules.gndName : techRules.vddName;
    for (const PowerResult& r : powerResults) {
        if (r.net != other || !r.placed) continue;
        const long vddY = isVdd ? py : r.padY, gndY = isVdd ? r.padY : py;
        if (vddY >= gndY) return false;                              // Vdd above GND: the wires go away from each other
        const long a = landingColumn(px, padW), b = landingColumn(r.padX, padW);
        return a >= 0 && b >= 0 && labs(a - b) < 8;
    }
    return false;
}

// One supply net: find the best spot and put the li square, the met1 pad and the via record in.
inline bool addPadForNet(const string& netName, CornerStitch* planeRoots[3], unordered_map<int, vector<RectRecord>>& rects, const vector<Box>& licons, const vector<NetCut>& mcons, const Box& cellBox) {
    PowerResult res; res.net = netName;
    unsigned int net = getNetId(netName);
    const PowerSizes sz = powerSizes();
    LayerBoxes li = boxesOfLayer(rects, L_LI, net);
    LayerBoxes met = boxesOfLayer(rects, L_M1, net);
    if (li.own.empty()) { powerResults.push_back(res); return false; }       // the net has no li at all (nothing to join)

    // 1. The net already has an mcon (a hop made it): only the met1 around it has to grow to the pad size. No new cut.
    for (const NetCut& nc : mcons) {
        if (nc.net != net) continue;
        vector<pair<long, pair<long,long>>> pads;                       // cost, pad origin
        for (long px = nc.cut.x1 + 1 - sz.metPad; px <= nc.cut.x0 - 1; ++px)         // the pad covers the cut with a unit to spare
            for (long py = nc.cut.y1 + 1 - sz.metPad; py <= nc.cut.y0 - 1; ++py) {
                Box pad{px, py, px + sz.metPad, py + sz.metPad};
                bool ok = v1CanLand(px, sz.metPad) && !crossClash(netName, px, py, sz.metPad);
                for (const Box& o : met.others) if (tooClose(pad, o, sz.metSpace)) { ok = false; break; }
                if (ok) pads.push_back({spotCost(pad, cellBox), {px, py}});
            }
        sort(pads.begin(), pads.end());
        for (auto& [cost, o] : pads) {
            CornerStitch*& metRoot = planeRoots[attrToPlane(L_M1)];
            if (!insertTileRect(metRoot, o.first, o.second, sz.metPad, sz.metPad, L_M1, net)) continue;
            coalesce(metRoot, 10);
            res.placed = true; res.padX = o.first; res.padY = o.second; res.reused = true;
            powerResults.push_back(res);
            return true;
        }
    }

    // 2. A new mcon: a li square that joins the net's li, with the met1 pad round it.
    struct Spot { long cost; long cx, cy; bool hasLink; Box link; long ox, oy; };   // ox, oy: how far the cut sits from the pad's left / bottom edge
    long nTouch = 0, nLi = 0, nMet = 0, nLicon = 0, nMcon = 0;       // why spots were turned down (for the message when none fits)
    vector<Spot> spots;
    // First with the cut in the middle of the pad; only if nothing fits, with the cut nearer one edge of the pad.
    for (int pass = 0; pass < 2 && spots.empty(); ++pass) {
    set<pair<long,long>> seen;
    const long REACH = 8;                         // how far from the net's li a pad (with a short li strip) may sit
    const MetalRule* liRule = techRules.metalByLef(roleLiLef);
    for (const Box& t : li.own)
        for (long cx = t.x0 - sz.liPad - REACH; cx <= t.x1 + REACH; ++cx)
            for (long cy = t.y0 - sz.liPad - REACH; cy <= t.y1 + REACH; ++cy) {
                if (!seen.insert({cx, cy}).second) continue;
                Box liBox{cx, cy, cx + sz.liPad, cy + sz.liPad};
                Box link{0, 0, 0, 0}; long linkGap = 0; bool hasLink = false;
                if (!joinedMetal(liBox, t, 3)) {                                      // the li square must join the net's li, directly or by a short strip
                    if (!connectorBetween(liBox, t, liRule->width, link, linkGap)) { ++nTouch; continue; }
                    hasLink = true;
                }
                Box cut{cx, cy, cx + sz.cut, cy + sz.cut};
                bool okLi = true;
                for (const Box& o : li.others)  if (tooClose(liBox, o, sz.liSpace))  { okLi = false; ++nLi; break; }
                if (okLi && hasLink) for (const Box& o : li.others) if (tooClose(link, o, sz.liSpace)) { okLi = false; ++nLi; break; }
                if (okLi) for (const Box& c : licons)     if (overlapsWithArea(cut, c) || tooClose(cut, c, 1)) { okLi = false; ++nLicon; break; }
                if (okLi) for (const NetCut& m : mcons)  if (tooClose(cut, m.cut, sz.cutSpace)) { okLi = false; ++nMcon; break; }
                if (!okLi) continue;
                // the cut is in the middle of the pad if it can be; if the room is tight it may sit nearer one edge (met1 surround 1 at least)
                const long mid = (sz.metPad - sz.cut) / 2, slack = sz.metPad - sz.cut - 1;
                for (long ox = (pass == 0 ? mid : 1); ox <= (pass == 0 ? mid : slack); ++ox) for (long oy = (pass == 0 ? mid : 1); oy <= (pass == 0 ? mid : slack); ++oy) {
                    Box pad{cx - ox, cy - oy, cx - ox + sz.metPad, cy - oy + sz.metPad};
                    if (!v1CanLand(pad.x0, sz.metPad) || crossClash(netName, pad.x0, pad.y0, sz.metPad)) continue;
                    bool clear = true;
                    for (const Box& o : met.others) if (tooClose(pad, o, sz.metSpace)) { clear = false; ++nMet; break; }
                    if (!clear) continue;
                    spots.push_back({spotCost(pad, cellBox) + 2 * linkGap + 3 * (labs(ox - mid) + labs(oy - mid)), cx, cy, hasLink, link, ox, oy});
                }
            }
    }
    sort(spots.begin(), spots.end(), [](const Spot& a, const Spot& b) { return tie(a.cost, a.cy, a.cx, a.ox, a.oy) < tie(b.cost, b.cy, b.cx, b.ox, b.oy); });

    for (const Spot& s : spots) {
        vector<PlaneBox> boxes = {{L_LI, {s.cx, s.cy, s.cx + sz.liPad, s.cy + sz.liPad}},
                                  {L_M1, {s.cx - s.ox, s.cy - s.oy, s.cx - s.ox + sz.metPad, s.cy - s.oy + sz.metPad}}};
        if (s.hasLink) boxes.push_back({L_LI, s.link});
        if (!insertAllOrNothing(planeRoots, boxes, net)) continue;
        const ViaRule v = viaRule(VIA_LI_M1);
        viaRecords.push_back({VIA_LI_M1, s.cx - v.offX(), s.cy - v.offY(), net, {}, false});   // finalizeVias cuts the mcon at (cx, cy)
        res.placed = true; res.padX = s.cx - s.ox; res.padY = s.cy - s.oy;
        powerResults.push_back(res);
        return true;
    }
    res.why = "li does not join " + to_string(nTouch) + ", li spacing " + to_string(nLi) + ", met1 spacing " + to_string(nMet) + ", licon " + to_string(nLicon) + ", mcon " + to_string(nMcon);
    powerResults.push_back(res);
    return false;
}

// The whole step. Returns the number of supply nets that got a pad.
inline int addSupplyPads(CornerStitch* planeRoots[3], unordered_map<int, vector<RectRecord>>& rects) {
    powerResults.clear();
    static const bool off = getenv("SAM_NO_POWER") != nullptr;
    if (off || mainMetalAttr != L_LI) return 0;
    rebuildRectsByLayer(planeRoots, rects);
    Box cellBox{0, 0, 0, 0};
    if (inputHasBBox) cellBox = {inputBBox[0], inputBBox[1], inputBBox[2], inputBBox[3]};
    else { cellBox = {LONG_MAX, LONG_MAX, LONG_MIN, LONG_MIN};
           for (auto& kv : rects) for (const RectRecord& r : kv.second) { cellBox.x0 = min(cellBox.x0, r.lx); cellBox.y0 = min(cellBox.y0, r.ly); cellBox.x1 = max(cellBox.x1, r.lx + (long)r.wx); cellBox.y1 = max(cellBox.y1, r.ly + (long)r.wy); } }
    const vector<Box> licons = liconCuts();
    int placed = 0;
    for (const string& name : {techRules.vddName, techRules.gndName}) {
        if (!netMap.count(name)) continue;                                   // this cell does not use that supply
        padStrictCross = true;
        bool got = addPadForNet(name, planeRoots, rects, licons, mconCuts(), cellBox);
        if (!got) {                                                          // nothing fits with the column rule: better a pad than none
            powerResults.pop_back(); padStrictCross = false;
            got = addPadForNet(name, planeRoots, rects, licons, mconCuts(), cellBox);
        }
        padStrictCross = true;
        if (got) ++placed;
        rebuildRectsByLayer(planeRoots, rects);                              // the next net must see what this one added
    }
    return placed;
}

// ---- Signal pins -----------------------------------------------------------------------------------------------
// A port (a net the input marked inrect / outrect) must be a metal shape the outside tools can reach. li is enough for a signal.
// Most ports already are (their net has li from the routing). A net that is only poly (a gate input) gets a poly contact with a li
// pad, placed next to one of its gate stubs by the same code that places the other poly vias.
struct PinResult { string net, kind; int state = 0;   long cost = 0;   // poly the pin added, in length units (a long bridge means a bad spot)
                   array<long,4> pad = {0, 0, 0, 0};   // where its pad went (x0, y0, x1, y1)
};
inline map<string, vector<array<long,4>>> bannedPads;      // pad spots a port must not use in this run (they took room another port needed)        // state: 0 had metal already, 1 contact added, 2 could not get metal
inline vector<PinResult> pinResults;

inline bool netHasMetal(unordered_map<int, vector<RectRecord>>& rects, unsigned int net) {
    for (unsigned int attr : {(unsigned int)L_LI, (unsigned int)L_M1})
        for (const RectRecord& r : rects[attr]) if (r.net == net) return true;
    return false;
}

// How you'd explain it: after the pin is built, look at the poly of this net on a one-unit grid and ask the poly rules.
// Width: every poly cell must sit in some 2 x 2 block of poly. Active: no poly cell may touch diffusion that is not its own gate.
// Spacing: no cell of another net's poly within the poly spacing (3). Returns false at the first break and says where.
inline bool polyOfNetIsClean(unordered_map<int, vector<RectRecord>>& rects, unsigned int net, long* badX = nullptr, long* badY = nullptr, set<pair<long,long>>* allBad = nullptr) {
    map<pair<long,long>, int> cell;                                   // 1 own poly, 2 other poly, 3 diffusion / gate of another net, 4 gate of this net
    auto paint = [&](unsigned int attr, int kind, int who) {          // who: 0 every net, 1 only this net, 2 only the other nets
        for (const RectRecord& r : rects[attr]) {
            if (who == 1 && r.net != net) continue;
            if (who == 2 && r.net == net) continue;
            for (long x = r.lx; x < r.lx + (long)r.wx; ++x) for (long y = r.ly; y < r.ly + (long)r.wy; ++y) cell[{x, y}] = kind;
        }
    };
    paint(L_POLY, 2, 2);  paint(L_POLY, 1, 1);
    for (unsigned int a : {(unsigned int)L_NDIFF, (unsigned int)L_PDIFF}) paint(a, 3, 2);
    for (unsigned int a : {(unsigned int)L_NTRANS, (unsigned int)L_PTRANS}) { paint(a, 5, 2); paint(a, 4, 1); }   // 5: another net's gate
    auto at = [&](long x, long y) { auto it = cell.find({x, y}); return it == cell.end() ? 0 : it->second; };
    auto isPoly = [&](long x, long y) { int k = at(x, y); return k == 1 || k == 4; };   // the gate counts as poly of the net
    map<pair<long,long>, int> piece;                              // which connected piece of the net's own poly (and gates) a cell is in
    int pieces = 0;
    for (auto& [c, kind] : cell) {
        if ((kind != 1 && kind != 4) || piece.count(c)) continue;
        vector<pair<long,long>> todo{c}; piece[c] = ++pieces;
        while (!todo.empty()) {
            auto [cx, cy] = todo.back(); todo.pop_back();
            for (auto [nx, ny] : {pair<long,long>{cx + 1, cy}, {cx - 1, cy}, {cx, cy + 1}, {cx, cy - 1}})
                if (isPoly(nx, ny) && !piece.count({nx, ny})) { piece[{nx, ny}] = pieces; todo.push_back({nx, ny}); }
        }
    }
    for (auto& [c, kind] : cell) {
        if (kind != 1) continue;
        const long x = c.first, y = c.second;
        bool wide = false;                                            // is the cell in a 2 x 2 block of poly?
        for (long bx = x - 1; bx <= x && !wide; ++bx) for (long by = y - 1; by <= y && !wide; ++by)
            wide = isPoly(bx, by) && isPoly(bx + 1, by) && isPoly(bx, by + 1) && isPoly(bx + 1, by + 1);
        bool bad = !wide;
        for (long dx = -3; dx <= 3 && !bad; ++dx) for (long dy = -3; dy <= 3 && !bad; ++dy) {
            const int k = at(x + dx, y + dy);
            if ((k == 3 || k == 5) && labs(dx) <= 1 && labs(dy) <= 1 && (dx == 0 || dy == 0)) bad = true;   // sides touch diffusion that is not this net's gate (a corner only is fine, as in the input)
            if (k == 2 || k == 5) bad = true;                                      // another net's poly closer than 3
            if ((k == 1 || k == 4) && piece[{x + dx, y + dy}] != piece[c]) bad = true;   // two separate pieces of the same net too close
            // the same net's poly across a corner notch: the two cells are diagonal and the cells beside both are empty
            if ((k == 1 || k == 4) && dx != 0 && dy != 0 && at(x + dx, y) == 0 && at(x, y + dy) == 0) {
                bool joined = false;                                    // own poly on the straight line between the two cells: they are one shape, not a notch
                const long n = max(labs(dx), labs(dy));
                for (long t = 1; t < n; ++t) {
                    const long mx = x + (dx * t + (dx > 0 ? n / 2 : -(n / 2))) / n, my = y + (dy * t + (dy > 0 ? n / 2 : -(n / 2))) / n;
                    const int m = at(mx, my);
                    if (m == 1 || m == 4) joined = true;
                }
                if (!joined) bad = true;
            }
            // a narrow gap inside the net's own poly (1-2 cells wide) gets filled by the cleanup, and the fill can be thinner than the width rule
            if ((dx == 0) != (dy == 0) && (k == 1 || k == 4) && max(labs(dx), labs(dy)) >= 2) {
                const long sx = dx == 0 ? 0 : (dx > 0 ? 1 : -1), sy = dy == 0 ? 0 : (dy > 0 ? 1 : -1);
                bool allEmpty = true;
                for (long t = 1; t < max(labs(dx), labs(dy)); ++t) if (at(x + sx * t, y + sy * t) != 0) allEmpty = false;
                if (allEmpty) bad = true;
            }
        }
        if (bad) {
            if (badX) *badX = x; if (badY) *badY = y;
            if (!allBad) return false;
            allBad->insert({x, y});          // the caller wants every bad cell, to tell old breaks from new ones
        }
    }
    return allBad ? allBad->empty() : true;
}

// How you'd explain it: poly area of one net divided by the poly width (2) = roughly how much wire it has.
inline long polyLengthOfNet(unordered_map<int, vector<RectRecord>>& rects, unsigned int net) {
    long area = 0;
    for (auto& r : rects[L_POLY]) if (r.net == net) area += (long)r.wx * (long)r.wy;
    return area / 2;
}

// One pass over the ports in the given order. Returns how many pins it added; pinResults says what happened to each port.
inline int addSignalPinsInOrder(const vector<string>& names, CornerStitch* planeRoots[3], CornerStitch* bloatedRoots[3], unordered_map<int, vector<RectRecord>>& rects) {
    pinResults.clear();
    int added = 0;
    for (const string& name : names) {
        if (name == techRules.vddName || name == techRules.gndName) continue;     // supplies are made by addSupplyPads (met1)
        if (!netMap.count(name)) continue;
        unsigned int net = netMap[name];
        PinResult res; res.net = name; res.kind = portHints[name].kind;
        rebuildRectsByLayer(planeRoots, rects);
        if (!netHasMetal(rects, net)) {
            unordered_map<unsigned int, vector<CornerStitch*>> polyByNet;
            rebuildLayerByNet(L_POLY, planeRoots, polyByNet, rects);
            const long polyBefore = polyLengthOfNet(rects, net);
            set<pair<long,long>> breaksBefore;                         // poly rule breaks the net already has (the input or the routing made them): the pin is not blamed for those
            if (!getenv("SAM_NO_BASE")) polyOfNetIsClean(rects, net, nullptr, nullptr, &breaksBefore);
            bool ok = false, wide = false;                                // wide: look further and try more spots (last resort)
            viaKeepOut = bannedPads[name];                               // spots a retry told this port to stay off
            // Try to build the pin; if its poly breaks a rule, take it back, keep clear of that pad and try another spot.
            for (int attempt = 0; attempt < 16 && !ok && polyByNet.count(net); ++attempt) {
                Snapshot snap = takeSnapshot(planeRoots, rects);
                bool placed = placePolyViaForNet(net, polyByNet[net][0], planeRoots, bloatedRoots, rects, wide);
                rebuildRectsByLayer(planeRoots, rects);
                long bx = -1, by = -1;
                bool pinIsClean = false;
                if (placed) {
                    set<pair<long,long>> breaksNow;
                    polyOfNetIsClean(rects, net, &bx, &by, &breaksNow);
                    pinIsClean = true;
                    for (auto& c : breaksNow) if (!breaksBefore.count(c)) { pinIsClean = false; bx = c.first; by = c.second; break; }
                }
                if (pinIsClean) {
                    const ViaRecord& v = viaRecords.back(); const ViaRule rule = viaRule(v.stack);
                    res.pad = {v.x, v.y, v.x + (long)rule.padW, v.y + (long)rule.padH};
                    dropSnapshot(snap); ok = true; break;
                }
                if (placed) DBG(D_SUMMARY) << "pin: " << name << " attempt " << attempt << " pad at (" << viaRecords.back().x << "," << viaRecords.back().y << ") poly rule broken near (" << bx << "," << by << ")\n";
                if (placed && getenv("SAM_PIN_TRACE")) for (auto& r : rects[L_POLY]) if (r.net == net) cerr << "  poly " << r.lx << " " << r.ly << " " << r.lx + (long)r.wx << " " << r.ly + (long)r.wy << "\n";
                if (placed) {                                              // remember where the bad pad was, then undo everything
                    const ViaRecord& v = viaRecords.back();
                    const ViaRule rule = viaRule(v.stack);
                    const long sp = layerBloat("polysilicon");           // the filter adds this margin again: shrink, so only spots that overlap the bad pad itself are dropped
                    viaKeepOut.push_back({v.x + sp, v.y + sp, v.x + (long)rule.padW - sp, v.y + (long)rule.padH - sp});
                }
                restoreSnapshot(snap, planeRoots, rects);
                rebuildRectsByLayer(planeRoots, rects);
                polyByNet.clear();                                         // the old tile pointers died with the snapshot restore
                rebuildLayerByNet(L_POLY, planeRoots, polyByNet, rects);
                if (!placed) { if (wide) break; wide = true; }
            }
            viaKeepOut.clear();
            res.state = ok ? 1 : 2;
            if (ok) res.cost = polyLengthOfNet(rects, net) - polyBefore;
            if (ok) ++added;
        }
        pinResults.push_back(res);
    }
    return added;
}

// How you'd explain it: the ports are done in alphabetical order, and an early port can take the room a later one needs. So if a
// port got no pin, or got one with a long poly bridge (more than longBridge), take everything back and run again with those ports
// first. Keep whichever run is better: fewer ports without a pin first, then less poly added by the pins.
inline int addSignalPins(CornerStitch* planeRoots[3], CornerStitch* bloatedRoots[3], unordered_map<int, vector<RectRecord>>& rects) {
    pinResults.clear();
    static const bool off = getenv("SAM_NO_POWER") != nullptr;
    if (off || mainMetalAttr != L_LI) return 0;
    const long longBridge = 30;
    vector<string> names;
    for (auto& kv : portHints) names.push_back(kv.first);
    sort(names.begin(), names.end());                                   // a fixed order: the result must not depend on the hash map
    auto troubled = [&]() { vector<string> f; for (const PinResult& r : pinResults) if (r.state == 2 || r.cost > longBridge) f.push_back(r.net); return f; };
    auto pinsAllPlaced = [&]() { for (const PinResult& r : pinResults) if (r.state == 2) return false; return true; };
    auto score = [&]() { long sc = 0; for (const PinResult& r : pinResults) sc += (r.state == 2 ? 1000 : r.cost); return sc; };

    Snapshot start = takeSnapshot(planeRoots, rects);
    int added = addSignalPinsInOrder(names, planeRoots, bloatedRoots, rects);
    vector<string> bad = troubled();
    if (bad.empty()) { dropSnapshot(start); return added; }

    Snapshot firstTry = takeSnapshot(planeRoots, rects);
    vector<PinResult> firstResults = pinResults;
    const long firstScore = score();
    if (getenv("SAM_PIN_TRACE")) for (const PinResult& r : pinResults) cerr << "first run: " << r.net << " state " << r.state << " cost " << r.cost << "\n";
    restoreSnapshot(start, planeRoots, rects);
    rebuildRectsByLayer(planeRoots, rects);
    start = takeSnapshot(planeRoots, rects);                            // a restore uses the copy up: keep a fresh one of the same state
    vector<string> reordered;                                           // ports with no pin first, then the long-bridge ones, then the rest in the old order
    for (const PinResult& r : firstResults) if (r.state == 2) reordered.push_back(r.net);
    for (const PinResult& r : firstResults) if (r.state != 2 && r.cost > longBridge) reordered.push_back(r.net);
    for (const string& n : names) if (find(reordered.begin(), reordered.end(), n) == reordered.end()) reordered.push_back(n);
    int added2 = addSignalPinsInOrder(reordered, planeRoots, bloatedRoots, rects);
    // Still a port without a pin: its neighbour took the spot it needed. Ban the pads that were placed and run again (up to 6 times),
    // keeping the best run seen.
    bannedPads.clear();
    Snapshot best = takeSnapshot(planeRoots, rects);
    vector<PinResult> bestResults = pinResults;
    long bestScore = score();
    int bestAdded = added2;
    for (int round = 0; round < 6 && !pinsAllPlaced(); ++round) {
        for (const PinResult& r : pinResults) if (r.state == 1) bannedPads[r.net].push_back(r.pad);
        vector<string> order;                                          // the ports that failed in the last run first
        for (const PinResult& r : pinResults) if (r.state == 2) order.push_back(r.net);
        for (const string& n : reordered) if (find(order.begin(), order.end(), n) == order.end()) order.push_back(n);
        restoreSnapshot(start, planeRoots, rects);
        rebuildRectsByLayer(planeRoots, rects);
        start = takeSnapshot(planeRoots, rects);
        const int addedNow = addSignalPinsInOrder(order, planeRoots, bloatedRoots, rects);
        if (score() < bestScore) {
            dropSnapshot(best); best = takeSnapshot(planeRoots, rects);
            bestResults = pinResults; bestScore = score(); bestAdded = addedNow;
        }
    }
    restoreSnapshot(best, planeRoots, rects);
    rebuildRectsByLayer(planeRoots, rects);
    pinResults = bestResults; added2 = bestAdded;
    bannedPads.clear();
    if (score() < firstScore) { dropSnapshot(firstTry); dropSnapshot(start); return added2; }
    restoreSnapshot(firstTry, planeRoots, rects);                       // no better: keep the first result
    rebuildRectsByLayer(planeRoots, rects);
    pinResults = firstResults;
    dropSnapshot(start);
    return added;
}
