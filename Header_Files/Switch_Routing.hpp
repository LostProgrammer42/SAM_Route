// Switch_Routing.hpp
// Vias and contacts, and the routing hops built on them.
//
// Building blocks (bottom to top):
//   insertViaPads / removeViaPads / carveViaContacts : put pads down, take them out, cut contacts
//   findViaSites                                     : ranked list of legal pad spots near an anchor
//   findViaAnchors                                   : what a via can attach to (poly gate tab, M1 tile)
//   placeViaStack                                    : one anchor: try the sites, bridge, carve, undo on failure
//   placeVia (+ ViaOptions)                          : the one entry point every caller uses
//   undoVia                                          : take a via we created back out
//
// Callers:
//   attemptSwitchRouting : router fallback. When a direct route on poly or M1 fails or is too long,
//                          put a via at each end, route LI between them (poly->LI->poly, M1->LI->M1).
//   placeInterlayerVias  : once M1 is routed, build a poly-LI-M1 via stack per net; the M1 pad is
//                          a seed that the M1 router connects afterwards.
//   placeContactSquare   : puts a contact pad (diffPadW x diffPadH: 5x5 on met1, licon-sized on li) on a diffusion tile (near the top for
//                          pdiff, near the bottom for ndiff). Separate job, no via involved.
//
// These functions call back into attemptRoutePair (Router.hpp), which in turn calls
// attemptSwitchRouting, so the two headers must be used together: include this file,
// never Router.hpp alone.
#pragma once
#include <bits/stdc++.h>
#include "Ports_Paths.hpp"
#include "Boundary.hpp"
using namespace std;

// Cache of every filled tile as a RectRecord, grouped by layer (attr). Rebuilt by
// rebuildRectsByLayer after tiles change; attemptRoutePair uses it to rebuild the bloated planes.
inline unordered_map<int, vector<RectRecord>> rectsByLayer;

// Nets already known to be fully connected on a layer (attr -> net ids), so routeLayer can
// skip them. Clearing a net here forces it to be routed again (the old rip-up of blocking LI did this).
inline unordered_map<int, unordered_set<unsigned int>> fullyRoutedNetsByAttr;

// attemptRoutePair: route a single RoutePair on the specified plane only
// Body of function in Router.hpp
bool attemptRoutePair(
    const RoutePair &rpair,
    int routePlane,
    CornerStitch* planeRoots[3],
    CornerStitch* bloatedRoots[3],
    unordered_map<int, vector<RectRecord>> &rectsByLayer,
    int iter,
    bool try_switch = true,
    bool bloat_src = true,
    bool advance_routepair = false,
    bool attemptedMetalSwitch = false
);

// Dry run: attemptRoutePair only finds the path and stores its cost in dryRunCost; it draws nothing.
inline bool dryRunRoute = false;
inline long dryRunCost = -1;

// Set only while the final poly-to-li vias are placed: by then gate stubs carry their net name.
inline bool gateStubsAreNamed = false;

// Rectangles (x0, y0, x1, y1) that a via pad must keep clear of, spacing included. Only the via rip-up sets this: it is the room
// in front of the gate stubs of the nets that are stuck, so that the via does not wall them in again.
inline vector<array<long,4>> viaKeepOut;

// A legal pad position and how far it is from the anchor.
struct ViaSite { long x, y; long gap; long outside; long cdist; long tgap; };

// Is the whole pad free on every layer of the stack (bloated planes)? Own net is allowed.
// Does the poly contact cut of a pad at (x,y) keep its distance from diffusion? layout.conf asks for
// 3 to n-diffusion and 4 to p-diffusion (the transistor counts as diffusion). Measured on the real
// plane, not the bloated one. Stacks without a poly cut have nothing to check.
bool polyCutClearOfDiffusion(CornerStitch* planeRoots[3], ViaStack stack, long x, long y) {
    if (stack == VIA_LI_M1 || !planeRoots) return true;
    ViaRule rule = viaRule(stack);
    long cx = x + rule.offX(), cy = y + rule.offY(), cs = rule.contactSize;
    const long reach = max(cachePolyCutToNdiff, cachePolyCutToPdiff);
    for (auto* t : tilesInRect(planeRoots[0], cx - reach, cy - reach, cs + 2 * reach, cs + 2 * reach)) {
        if (!t || t->isSpace()) continue;
        unsigned int a = t->getAttr();
        long need = (a == L_NDIFF || a == L_NTRANS) ? cachePolyCutToNdiff
                  : (a == L_PDIFF || a == L_PTRANS) ? cachePolyCutToPdiff : 0;
        if (need == 0) continue;
        // gap between the cut and this tile, per axis (negative = overlap); too close when both are under `need`
        long gx = max(t->getllx() - (cx + cs), cx - t->geturx());
        long gy = max(t->getlly() - (cy + cs), cy - t->getury());
        if (gx < need && gy < need) return false;
    }
    return true;
}

// A via cut must not sit on or too close to the licon cut of a diffusion pad (magic paints one contact over the
// other, which erased half of the diffusion cut). Only the cuts recorded by recordDiffusionContact (li first).
bool viaCutClearOfDiffusionCuts(ViaStack stack, long x, long y) {
    if (diffusionContacts.empty()) return true;
    ViaRule rule = viaRule(stack);
    long cx = x + rule.offX(), cy = y + rule.offY(), cs = rule.contactSize;
    for (const DiffusionContact& d : diffusionContacts) {
        const CutRule* dc = techRules.viaAbove(d.onNdiff ? "ndiffusion" : "pdiffusion");
        if (!dc) continue;
        long dx = d.x + (d.w - dc->width) / 2, dy = d.y + (d.h - dc->width) / 2;
        if (cx == dx && cy == dy && cs == dc->width) continue;     // exactly on top of it: one stacked contact, magic accepts that
        long gx = max(dx - (cx + cs), cx - (dx + dc->width));      // gap per axis, negative = overlap
        long gy = max(dy - (cy + cs), cy - (dy + dc->width));
        if (gx < dc->spacing && gy < dc->spacing) return false;
    }
    return true;
}

// How you'd explain it: two via cuts may sit exactly on top of each other (one stacked contact) or keep the cut
// spacing between them. Anything in between (overlapping part way, or too close) is wrong. This checks a new via
// against every via placed so far, whatever net it belongs to.
bool viaCutClearOfOtherVias(ViaStack stack, long x, long y) {
    const ViaRule rule = viaRule(stack);
    const long cx = x + rule.offX(), cy = y + rule.offY(), cs = rule.contactSize;
    for (const ViaRecord& v : viaRecords) {
        const ViaRule r2 = viaRule(v.stack);
        const long dx = v.x + r2.offX(), dy = v.y + r2.offY(), ds = r2.contactSize;
        if (cx == dx && cy == dy && cs == ds) continue;                          // exactly stacked
        const long gx = max(dx - (cx + cs), cx - (dx + ds));                     // gap per axis, negative = overlap
        const long gy = max(dy - (cy + cs), cy - (dy + ds));
        const long sp = max(rule.cutSpacing, r2.cutSpacing);
        if (gx < sp && gy < sp) return false;
    }
    return true;
}

bool padFreeBloated(CornerStitch* bloatedRoots[3], ViaStack stack, long x, long y, unsigned int net,
                    CornerStitch* planeRoots[3] = nullptr) {
    if (!polyCutClearOfDiffusion(planeRoots, stack, x, y)) return false;
    if (!viaCutClearOfDiffusionCuts(stack, x, y)) return false;
    if (!viaCutClearOfOtherVias(stack, x, y)) return false;
    ViaRule rule = viaRule(stack);
    vector<unsigned int> layers = viaLayers(stack);
    for (size_t li = 0; li < layers.size(); ++li) {
        unsigned int attr = layers[li];
        int plane = attrToPlane(attr);
        PadRect pr = padOnLayer(rule, li, x, y);
        const bool metal = (attr == L_LI || attr == L_M1);
        if (metal && planeRoots) {
            // A pad is a shape, not a wire centre line: it only has to keep the layer's spacing from other nets' shapes
            // (the bloated plane adds half a wire width on top, which walled pads in on li).
            long sp = (long)layerBloat(attrToLayerName(attr)) - ((long)routeWidth(attr) + 1) / 2;
            for (auto* t : tilesInRect(planeRoots[plane], pr.x - sp, pr.y - sp, pr.w + 2 * sp, pr.h + 2 * sp))
                if (t && !t->isSpace() && t->getNet() != net) return false;
            continue;
        }
        for (auto* t : tilesInRect(bloatedRoots[plane], pr.x, pr.y, pr.w, pr.h))
            if (t && !t->isSpace() && t->getNet() != net) return false;
        if (attr == L_POLY && planeRoots) {
            // Where two nets' bloat overlap the bloated plane keeps only one of them, so a pad can slip in next to
            // another net's poly. Check the real poly against the layer's spacing as well.
            long sp = (long)layerBloat("polysilicon") - ((long)routeWidth(attr) + 1) / 2;
            for (auto* t : tilesInRect(planeRoots[plane], pr.x - sp, pr.y - sp, pr.w + 2 * sp, pr.h + 2 * sp))
                if (t && !t->isSpace() && t->getAttr() == L_POLY && t->getNet() != net) return false;
        }
    }
    return true;
}

// Candidate pad positions near the anchor rect [alx,aurx) x [aly,aury), nearest first.
// radius = how far (in gap) from the anchor we are willing to look.
vector<ViaSite> findViaSites(CornerStitch* bloatedRoots[3], ViaStack stack, unsigned int net,
                             long alx, long aly, long aurx, long aury,
                             int maxSites = 8, long radius = 12,
                             const vector<array<long,4>>* targets = nullptr,
                             CornerStitch* planeRoots[3] = nullptr) {
    ViaRule rule = viaRule(stack);
    vector<ViaSite> all;
    for (long x = alx - rule.padW - radius; x <= aurx + radius; ++x)
        for (long y = aly - rule.padH - radius; y <= aury + radius; ++y) {
            long gx = max(0L, max(x - aurx, alx - (x + rule.padW)));
            long gy = max(0L, max(y - aury, aly - (y + rule.padH)));
            if (gx + gy > radius) continue;
            long cx2 = (2*x + rule.padW) - (alx + aurx);   // 2x centre offsets, stays integer
            long cy2 = (2*y + rule.padH) - (aly + aury);
            long ox = max(0L, min(x + rule.padW, aurx) - max(x, alx));
            long oy = max(0L, min(y + rule.padH, aury) - max(y, aly));
            long outside = rule.padW * rule.padH - ox * oy;     // new metal the pad adds beyond the anchor
            long tgap = 0;                       // gap to the nearest "target" rect (e.g. the net's other M1)
            if (targets && !targets->empty()) {
                tgap = LONG_MAX;
                for (auto& t : *targets) {
                    long tx = max(0L, max(x - t[2], t[0] - (x + rule.padW)));
                    long ty = max(0L, max(y - t[3], t[1] - (y + rule.padH)));
                    tgap = min(tgap, tx + ty);
                }
            }
            all.push_back({x, y, gx + gy, outside, labs(cx2) + labs(cy2), tgap});
        }
    sort(all.begin(), all.end(), [](const ViaSite& a, const ViaSite& b) {
        long ca = a.gap + a.tgap, cb = b.gap + b.tgap;
        return tie(ca, a.outside, a.cdist, a.y, a.x) < tie(cb, b.outside, b.cdist, b.y, b.x);
    });
    vector<ViaSite> out;
    for (auto& s : all) {                       // test lazily, stop at maxSites
        if (padFreeBloated(bloatedRoots, stack, s.x, s.y, net, planeRoots)) out.push_back(s);
        if ((int)out.size() >= maxSites) break;
    }
    return out;
}

// What inserting one pad really added: the parts of the pad area that were empty before. If the pad landed
// on metal that was already there, only the empty parts are ours to take out again.
struct PadUndo { int plane; PadRect pad; bool wasEmpty; vector<PadRect> added; };   // wasEmpty: nothing was in the pad area before

// The empty parts of the rectangle (x, y, w, h) on this plane, as rectangles.
inline bool oldViaLink() { static const bool v = getenv("SAM_OLD_VIA_LINK") != nullptr; return v; }

vector<PadRect> emptyPartsOf(CornerStitch* root, const PadRect& pr) {
    vector<PadRect> out;
    for (auto* t : tilesInRect(root, pr.x, pr.y, pr.w, pr.h)) {
        if (!t || !t->isSpace()) continue;
        long lx = max(t->getllx(), pr.x), ly = max(t->getlly(), pr.y);
        long rx = min(t->geturx(), pr.x + (long)pr.w), ry = min(t->getury(), pr.y + (long)pr.h);
        if (rx > lx && ry > ly) { PadRect q = pr; q.x = lx; q.y = ly; q.w = rx - lx; q.h = ry - ly; out.push_back(q); }
    }
    return out;
}

// Take back what insertViaPads added. Default: exactly that, also where the pad overlapped metal that was already
// there and where it has merged with a neighbouring tile of the same net (deleteRect alone leaves such pads behind).
// SAM_KEEP_TEST_PADS=1: the older behaviour. A pad is only removed from a plane that was empty before, and a pad that
// merged with its neighbour stays. Those left-over pads are stray metal, but the router reuses them: routes come out
// about 1.5 % shorter. Kept as an option until the reuse is planned on purpose.
inline void undoPads(CornerStitch* planeRoots[3], const vector<PadUndo>& done) {
    static const bool keepTestPads = getenv("SAM_KEEP_TEST_PADS") != nullptr;
    for (auto& d : done) {
        if (keepTestPads) { if (d.wasEmpty) deleteRect(planeRoots[d.plane], d.pad.x, d.pad.y, d.pad.w, d.pad.h); }
        else for (auto& q : d.added) deleteRectExactly(planeRoots[d.plane], q.x, q.y, q.w, q.h);
    }
}

// Insert one pad per layer of `stack` at (x,y). All-or-nothing: if a plane refuses, what this call
// added is taken out again. Anything that was already there before is left alone.
bool insertViaPads(CornerStitch* planeRoots[3], long x, long y, unsigned int net, ViaStack stack, vector<PadUndo>* placedOut = nullptr) {
    ViaRule rule = viaRule(stack);
    vector<PadUndo> done;

    vector<unsigned int> layers = viaLayers(stack);
    for (size_t li = 0; li < layers.size(); ++li) {
        unsigned int attr = layers[li];
        int plane = attrToPlane(attr);
        CornerStitch*& root = planeRoots[plane];       // reference: coalesce may replace the anchor
        PadRect pr = padOnLayer(rule, li, x, y);

        vector<PadRect> added = emptyPartsOf(root, pr);
        long emptyArea = 0;  for (auto& q : added) emptyArea += q.w * q.h;
        bool wasEmpty = (emptyArea == pr.w * pr.h);

        if (!insertTileRect(root, pr.x, pr.y, pr.w, pr.h, attr, net)) {
            undoPads(planeRoots, done);
            return false;
        }
        coalesce(root, 10);
        done.push_back({plane, pr, wasEmpty, added});
    }
    if (placedOut) *placedOut = done;
    return true;
}

// Undo a successful insertViaPads (see undoPads for what exactly is taken out).
void removeViaPads(CornerStitch* planeRoots[3], long x, long y, ViaStack stack, const vector<PadUndo>& placed) {
    (void)x; (void)y; (void)stack;
    undoPads(planeRoots, placed);
}

// Turn the centre of each pad into a contact tile and link the contacts across planes.
// Call after insertViaPads, at whatever point the caller wants the contacts to appear.
bool carveViaContacts(CornerStitch* planeRoots[3], long x, long y, ViaStack stack) {
    ViaRule rule = viaRule(stack);
    vector<unsigned int> layers = viaLayers(stack);
    long cx = x + rule.offX(), cy = y + rule.offY();

    vector<CornerStitch*> contacts;
    for (unsigned int attr : layers) {
        CornerStitch*& root = planeRoots[attrToPlane(attr)];
        if (!changeAttrRect(root, cx, cy, rule.contactSize, rule.contactSize, contactAttrOf(attr)))
            return false;
        contacts.push_back(findTileContaining(root, cx + 0.1, cy + 0.1));
    }
    for (size_t i = 0; i + 1 < layers.size(); ++i) {
        CornerStitch *lo = contacts[i], *hi = contacts[i + 1];
        if (!lo || !hi) return false;
        if (layers[i] == L_POLY) { lo->setContactBrother_1(hi); hi->setContactBrother_1(lo); }
        else                     { lo->setContactBrother_2(hi); hi->setContactBrother_2(lo); }
    }
    return true;
}

// What the via attaches to. `tile` is on `plane`; `claim` are tiles that get relabelled with the
// net while we try (the poly gate tab + its transistor), and restored if nothing works.
struct ViaAnchor {
    int plane;
    CornerStitch* tile;
    vector<CornerStitch*> claim;
    int dir = 0;                 // poly only: which side of the gate the tab is on
};

vector<ViaAnchor> findViaAnchors(CornerStitch* planeRoots[3], int anchorPlane, CornerStitch* tile, int avoidDir)
{
    vector<ViaAnchor> out;
    const int polyPlane = layerNameToPlane("polysilicon");

    // metal: the tile itself is the anchor
    if (anchorPlane != polyPlane) {                 
        out.push_back({ anchorPlane, tile, {}, 0 });
        return out;
    }

    // poly: gate extrusions whose far side is already on this net.
    // An extrusion is the poly past a transistor. It is labelled '#' in the input, but since the gate stubs
    // (Gate_Stubs.hpp) it carries the gate net itself, so both count.
    auto isTrans = [](CornerStitch* t) {
        return t && (t->getAttr() == L_NTRANS || t->getAttr() == L_PTRANS);
    };
    const unsigned int HASH_NET = getNetId("#");

    unordered_set<CornerStitch*> seen;
    deque<CornerStitch*> dq;
    dq.push_back(planeRoots[polyPlane]);
    seen.insert(planeRoots[polyPlane]);
    while (!dq.empty()) {
        CornerStitch* ext = dq.front(); dq.pop_front();
        if (!ext) continue;
        CornerStitch* nbrs[4] = { ext->left(), ext->right(), ext->bottom(), ext->top() };
        for (auto nb : nbrs) if (nb && seen.insert(nb).second) dq.push_back(nb);

        if (ext->getAttr() != tile->getAttr()) continue;
        if (ext->getNet() != HASH_NET && ext->getNet() != tile->getNet()) continue;   // unlabelled, or already carrying this gate's net

        int Dir = 0; CornerStitch* trans = nullptr;
        if (isTrans(ext->bottom()))   { Dir = -1; trans = ext->bottom(); }
        else if (isTrans(ext->top())) { Dir =  1; trans = ext->top(); }
        if (Dir == 0 || Dir == avoidDir) continue;

        CornerStitch* farPoly = (Dir == 1) ? trans->top() : trans->bottom();
        if (!farPoly || !electricallyAdjacent(farPoly, tile)) continue;

        out.push_back({ polyPlane, ext, { ext, trans }, Dir });
    }
    return out;
}

// Rebuild the bloated planes from the real ones: refresh the rect cache, copy every rect in, then
// bloat each layer by its spacing rule. Call it before searching for via sites, because sites are
// checked against the bloated planes and they go stale as soon as anything is placed.
void rebuildBloatedPlanes(CornerStitch* planeRoots[3], CornerStitch* bloatedRoots[3],
                          unordered_map<int, vector<RectRecord>>& rectsByLayer) {
    rebuildRectsByLayer(planeRoots, rectsByLayer);
    for (int p = 0; p < 3; ++p) deleteRect(bloatedRoots[p], -20, -20, 200, 200);
    for (auto& kv : rectsByLayer)
        for (auto& r : kv.second)
            insertTileRect(bloatedRoots[r.plane], r.lx, r.ly, r.wx, r.wy, r.attr, r.net, r.virt);
    for (int p = 0; p < 3; ++p) addBoundaryFrame(bloatedRoots[p]);      // the wall round the cell (Boundary.hpp)

    static const vector<string> allLayers = {"ndiff","pdiff","ntransistor","ptransistor","polysilicon","m1","li"};
    for (const auto& layer : allLayers) {
        int a = layerNameToAttr(layer);
        int plane = layerNameToPlane(layer);
        unsigned long b = layerBloat(layer);
        for (const auto& r : rectsByLayer[a]) {
            CornerStitch* t = findTileContaining(bloatedRoots[plane], r.lx + (long)r.wx * 0.5, r.ly + (long)r.wy * 0.5);
            if (!t) continue;
            unsigned long drop = b - layerBloatHigh(layer);          // odd wire width: one less on the right and top
            if (!bloatByRect(t, b - drop, b, b, b - drop)) DBG(D_SEARCH) << "Bloating Failed " << plane << "\n";
        }
    }
}

// One placed (or reused) via: everything needed to undo it again.
struct PlacedVia {
    CornerStitch* li = nullptr;                          // LI pad tile (the thing LI routes to)
    int dir = 0;                                         // poly only: which side of the gate the tab was on
    bool fresh = false;                                  // true = we created it (so we may undo it); false = reused
    ViaStack stack = VIA_POLY_LI;
    long x = 0, y = 0;                                   // pad lower-left
    vector<PadUndo> placed;                              // from insertViaPads: what each pad added
    vector<pair<CornerStitch*, unsigned int>> claimed;   // tiles we relabelled, with their old nets
    explicit operator bool() const { return li != nullptr; }
};

// What a caller wants from placeVia. Defaults are the plain behaviour.
// How you'd explain it: a pad that sits right at the end of a stub (touching it edge to edge) has to be at
// least as wide as the stub there (or sit completely inside its edge), or a thin ear of poly is left.
bool padCoversStubWidth(ViaStack stack, long x, long y, CornerStitch* stub) {
    const ViaRule rule = viaRule(stack);
    const long px0 = x, px1 = x + rule.padW, py0 = y, py1 = y + rule.padH;
    auto nested = [](long a0, long a1, long b0, long b1) { return (a0 >= b0 && a1 <= b1) || (a0 <= b0 && a1 >= b1); };
    const bool shareTopOrBottom = (py1 == stub->getlly() || py0 == stub->getury()) && px0 < stub->geturx() && px1 > stub->getllx();
    const bool shareSide = (px1 == stub->getllx() || px0 == stub->geturx()) && py0 < stub->getury() && py1 > stub->getlly();
    if (shareTopOrBottom) return nested(px0, px1, stub->getllx(), stub->geturx());   // one span lies inside the other: no ear
    if (shareSide)        return nested(py0, py1, stub->getlly(), stub->getury());
    return false;           // only a corner, or overlapping: not a clean edge to edge join
}

struct ViaOptions {
    bool reuseExisting = false;   // reuse an LI via this net's M1 already has instead of placing a new one
    bool preferNearM1  = false;   // rank sites near the net's other M1 (the M1 pad is joined to it later)
    int  avoidDir      = 0;       // poly: skip gate tabs on this side (-1 below, +1 above)
    int  maxSites      = 8;       // how many ranked sites to try before giving up
    bool flushOnly     = false;   // poly: only pads that sit flush on the gate stub (no bridge, no notch); fail if none
    long radius        = 18;      // how far from the anchor to look (12 was too short once poly contacts had to keep 3-4 away from diffusion)
};

// How you'd explain it: a pad that is close to the anchor on the map can still be far to reach, if other
// wires are in between (the poly then goes the long way round). So for the first few sites we put the pad
// in for a moment, ask the router what the bridge would cost (without drawing it), take the pad out again,
// and try the sites cheapest first. Sites that cannot be bridged at all go to the back.
void sortSitesByBridgeCost(vector<ViaSite>& sites, CornerStitch* planeRoots[3], CornerStitch* bloatedRoots[3],
                           unordered_map<int, vector<RectRecord>>& rects, ViaStack stack, unsigned int net,
                           const ViaAnchor& anchor, long anchorX, long anchorY)
{
    const size_t tries = min<size_t>(sites.size(), 6);
    vector<pair<long, size_t>> ranked;
    for (size_t i = 0; i < sites.size(); ++i) {
        long cost = LONG_MAX;
        if (i < tries) {
            const ViaSite& s = sites[i];
            vector<PadUndo> placed;
            if (insertViaPads(planeRoots, s.x, s.y, net, stack, &placed)) {
                viaRecords.push_back({stack, s.x, s.y, net});
                rebuildRectsByLayer(planeRoots, rects);
                CornerStitch* a = findTileContaining(planeRoots[anchor.plane], anchorX + 0.1, anchorY + 0.1);
                const ViaRule rule = viaRule(stack);
                CornerStitch* pad = findTileContaining(planeRoots[anchor.plane], s.x + rule.padW / 2.0, s.y + rule.padH / 2.0);
                if (a && pad && electricallyAdjacent(pad, a)) cost = 0;           // touches already: no bridge needed
                else if (a) {
                    RoutePair link = { a->getllx(), a->getlly(), (pad && !oldViaLink()) ? pad->getllx() : s.x, (pad && !oldViaLink()) ? pad->getlly() : s.y, net };   // aim at the pad tile itself: its footprint corner can be outside the li pad (SAM_OLD_VIA_LINK=1: the old corner)
                    dryRunRoute = true; dryRunCost = -1;
                    bool ok = attemptRoutePair(link, anchor.plane, planeRoots, bloatedRoots, rects, 0, false, false, true, true);
                    dryRunRoute = false;
                    if (ok && dryRunCost >= 0) cost = dryRunCost;
                }
                viaRecords.pop_back();
                removeViaPads(planeRoots, s.x, s.y, stack, placed);
                rebuildRectsByLayer(planeRoots, rects);
            }
        }
        ranked.push_back({cost, i});
    }
    stable_sort(ranked.begin(), ranked.end(), [](auto& a, auto& b) { return a.first < b.first; });
    vector<ViaSite> sorted;
    for (auto& [cost, i] : ranked) sorted.push_back(sites[i]);
    sites = sorted;
}

bool placeViaStack(CornerStitch* planeRoots[3], CornerStitch* bloatedRoots[3],
                   unordered_map<int, vector<RectRecord>>& rectsByLayer,
                   ViaStack stack, unsigned int net, const ViaAnchor& anchor,
                   PlacedVia& out, const ViaOptions& opt = ViaOptions())
{
    vector<pair<CornerStitch*, unsigned int>> oldNets;
    for (auto* t : anchor.claim) { oldNets.push_back({t, t->getNet()}); t->setNet(net); }
    auto restoreNets = [&]() { for (auto& [t, n] : oldNets) t->setNet(n); };

    CornerStitch* a = anchor.tile;
    const long anchorX = a->getllx(), anchorY = a->getlly();   // tiles may merge or vanish while we work: find the anchor again by position
    // preferNearM1: the stack's M1 pad will have to be joined to the net's other M1 later, so rank
    // sites by how close they are to it as well as to the anchor.
    vector<array<long,4>> m1Targets;
    if (opt.preferNearM1)
        for (auto& r : rectsByLayer[mainMetalAttr])
            if (r.net == net) m1Targets.push_back({r.lx, r.ly, r.lx + (long)r.wx, r.ly + (long)r.wy});

    auto sites = findViaSites(bloatedRoots, stack, net,
                              a->getllx(), a->getlly(), a->geturx(), a->getury(), (opt.flushOnly || !viaKeepOut.empty()) ? 400 : opt.maxSites, opt.flushOnly ? 6 : opt.radius,
                              m1Targets.empty() ? nullptr : &m1Targets, planeRoots);
    if (!viaKeepOut.empty()) {
        const ViaRule rule = viaRule(stack);
        const long sp = layerBloat("polysilicon");
        sites.erase(remove_if(sites.begin(), sites.end(), [&](const ViaSite& st) {
            for (auto& k : viaKeepOut)
                if (st.x - sp < k[2] && st.x + rule.padW + sp > k[0] && st.y - sp < k[3] && st.y + rule.padH + sp > k[1]) return true;
            return false;
        }), sites.end());
        if ((int)sites.size() > opt.maxSites) sites.resize(opt.maxSites);
    }
    if (opt.flushOnly) {        // keep the pads that sit directly on the stub and cover its full width
        vector<ViaSite> flush;
        for (auto& st : sites) if (st.gap == 0 && padCoversStubWidth(stack, st.x, st.y, a)) flush.push_back(st);
        sites = flush;
    } else
        sortSitesByBridgeCost(sites, planeRoots, bloatedRoots, rectsByLayer, stack, net, anchor, anchorX, anchorY);
    for (auto& s : sites) {
        vector<PadUndo> placed;
        if (!insertViaPads(planeRoots, s.x, s.y, net, stack, &placed)) continue;
        viaRecords.push_back({stack, s.x, s.y, net});
        rebuildRectsByLayer(planeRoots, rectsByLayer);
        a = findTileContaining(planeRoots[anchor.plane], anchorX + 0.1, anchorY + 0.1);   // inserting the pads may have changed the tile
        if (!a) { viaRecords.pop_back(); removeViaPads(planeRoots, s.x, s.y, stack, placed); rebuildRectsByLayer(planeRoots, rectsByLayer); continue; }

        // Touching / overlapping the anchor already? Otherwise bridge on the anchor's plane.
        const ViaRule padRule = viaRule(stack);   // look at the middle of the pad: its lowest layer can be smaller than the footprint
        CornerStitch* pad = findTileContaining(planeRoots[anchor.plane], s.x + padRule.padW / 2.0, s.y + padRule.padH / 2.0);
        if (pad && anchor.plane == layerNameToPlane("polysilicon") && geomTouch(pad, a) && !padCoversStubWidth(stack, s.x, s.y, a)) {
            // meets the stub only part way (or at a corner): that leaves a thin ear of poly. Next site.
            viaRecords.pop_back();
            removeViaPads(planeRoots, s.x, s.y, stack, placed);
            rebuildRectsByLayer(planeRoots, rectsByLayer);
            continue;
        }
        if (!pad || !electricallyAdjacent(pad, a)) {
            RoutePair link = { a->getllx(), a->getlly(), (pad && !oldViaLink()) ? pad->getllx() : s.x, (pad && !oldViaLink()) ? pad->getlly() : s.y, net };   // aim at the pad tile itself: its footprint corner can be outside the li pad (SAM_OLD_VIA_LINK=1: the old corner)
            if (!attemptRoutePair(link, anchor.plane, planeRoots, bloatedRoots, rectsByLayer, 0, false, false, true, true)) {
                DBG(D_VIA) << "Via bridge failed at (" << s.x << "," << s.y << "), trying next site\n";
                viaRecords.pop_back();
                removeViaPads(planeRoots, s.x, s.y, stack, placed);
                rebuildRectsByLayer(planeRoots, rectsByLayer);
                continue;
            }
        }

        rebuildRectsByLayer(planeRoots, rectsByLayer);
        out.fresh = true; out.stack = stack; out.x = s.x; out.y = s.y;
        out.placed = placed; out.claimed = oldNets;
        for (auto& d : placed) for (auto& q : d.added) viaRecords.back().added.push_back({d.plane, q});   // the record of this via remembers its pads
        return true;
    }
    restoreNets();
    return false;
}

// Does this net's shape on the main metal (every same-net tile reachable from `tile`) already sit over a via
// that reaches the other metal (`hopPlane`)? If so return the pad tile of that via on `hopPlane`,
// so callers reuse it instead of stacking a new one.
CornerStitch* findExposedLI(CornerStitch* planeRoots[3], CornerStitch* tile, int hopPlane) {
    const unsigned int hopAttr = metalAttrOfPlane(hopPlane);
    const unsigned int net = tile->getNet();

    unordered_set<CornerStitch*> visited;
    deque<CornerStitch*> bfs;
    bfs.push_back(tile); visited.insert(tile);
    while (!bfs.empty()) {
        CornerStitch* cur = bfs.front(); bfs.pop_front();

        // Is this tile over the pad of a same-net via that has an LI layer?
        for (const auto& v : viaRecords) {
            if (v.net != net) continue;
            vector<unsigned int> layers = viaLayers(v.stack);
            if (find(layers.begin(), layers.end(), hopAttr) == layers.end()) continue;
            ViaRule rule = viaRule(v.stack);
            if (cur->geturx() <= v.x || cur->getllx() >= v.x + rule.padW ||
                cur->getury() <= v.y || cur->getlly() >= v.y + rule.padH) continue;
            return findTileContaining(planeRoots[hopPlane], v.x + rule.padW / 2.0, v.y + rule.padH / 2.0);
        }

        // Otherwise keep walking the net's shape.
        vector<CornerStitch*> nbrs;
        for (auto* t : rightNeighbors(cur))  nbrs.push_back(t);
        for (auto* t : leftNeighbors(cur))   nbrs.push_back(t);
        for (auto* t : topNeighbors(cur))    nbrs.push_back(t);
        for (auto* t : bottomNeighbors(cur)) nbrs.push_back(t);
        for (auto* nb : nbrs)
            if (nb && !visited.count(nb) && nb->getNet() == net && !nb->isSpace()) { visited.insert(nb); bfs.push_back(nb); }
    }
    return nullptr;
}

// How you'd explain it: a net can start its via from several anchors (every gate stub). The first anchor in
// the list is not always the one with a good spot for the pad nearby, and a bad one means a long bridge.
// So rank the anchors by how good their best pad site is (close to the anchor, close to the net's metal)
// and try the best one first.
void sortAnchorsByBestSite(vector<ViaAnchor>& anchors, CornerStitch* planeRoots[3], CornerStitch* bloatedRoots[3],
                           unordered_map<int, vector<RectRecord>>& rects, ViaStack stack, unsigned int net, const ViaOptions& opt)
{
    if (anchors.size() < 2) return;
    vector<array<long,4>> metal;
    if (opt.preferNearM1)
        for (auto& r : rects[mainMetalAttr])
            if (r.net == net) metal.push_back({r.lx, r.ly, r.lx + (long)r.wx, r.ly + (long)r.wy});
    vector<pair<long, size_t>> ranked;
    for (size_t i = 0; i < anchors.size(); ++i) {
        CornerStitch* t = anchors[i].tile;
        auto sites = findViaSites(bloatedRoots, stack, net, t->getllx(), t->getlly(), t->geturx(), t->getury(),
                                  1, opt.radius, metal.empty() ? nullptr : &metal, planeRoots);
        long cost = sites.empty() ? LONG_MAX : sites[0].gap + sites[0].tgap;
        ranked.push_back({cost, i});
    }
    stable_sort(ranked.begin(), ranked.end(), [](auto& a, auto& b) { return a.first < b.first; });
    vector<ViaAnchor> sorted;
    for (auto& [cost, i] : ranked) sorted.push_back(anchors[i]);
    anchors = sorted;
}

PlacedVia placeVia(CornerStitch* planeRoots[3], CornerStitch* bloatedRoots[3],
                   unordered_map<int, vector<RectRecord>>& rectsByLayer,
                   ViaStack stack, int anchorPlane, CornerStitch* tile,
                   const ViaOptions& opt = ViaOptions())
{
    if (!tile || tile->isSpace()) return {};
    // the plane on the far side of the via: li above poly, otherwise the metal that is not the anchor's
    const int hopPlane = (anchorPlane == layerNameToPlane("polysilicon")) ? layerNameToPlane("li") : otherMetalPlane(anchorPlane);
    const unsigned int net = tile->getNet();

    if (opt.reuseExisting)
        if (CornerStitch* li = findExposedLI(planeRoots, tile, hopPlane)) {
            DBG(D_VIA) << "placeVia: net " << net << " already exposed to LI\n";
            PlacedVia reused; reused.li = li; reused.stack = stack;   // fresh = false: nothing to undo
            return reused;
        }

    vector<ViaAnchor> anchors = findViaAnchors(planeRoots, anchorPlane, tile, opt.avoidDir);
    sortAnchorsByBestSite(anchors, planeRoots, bloatedRoots, rectsByLayer, stack, net, opt);
    for (auto& anchor : anchors) {
        PlacedVia pv;
        if (!placeViaStack(planeRoots, bloatedRoots, rectsByLayer, stack, net, anchor, pv, opt)) continue;
        pv.li  = findTileContaining(planeRoots[hopPlane], pv.x + viaRule(stack).padW / 2.0, pv.y + viaRule(stack).padH / 2.0);
        pv.dir = anchor.dir;
        return pv;
    }
    return {};
}

// Take a via we created back out. Reused vias are left alone.
void undoVia(CornerStitch* planeRoots[3], unordered_map<int, vector<RectRecord>>& rectsByLayer,
             const PlacedVia& v) {
    if (!v.li || !v.fresh) return;
    ViaRule rule = viaRule(v.stack);
    long cx = v.x + rule.offX(), cy = v.y + rule.offY();
    vector<unsigned int> layers = viaLayers(v.stack);

    for (auto it = viaRecords.begin(); it != viaRecords.end(); ++it)
        if (it->stack == v.stack && it->x == v.x && it->y == v.y) { viaRecords.erase(it); break; }
    //remove pads on planes we filled ourselves
    removeViaPads(planeRoots, v.x, v.y, v.stack, v.placed);
    //give relabelled tiles (gate tab + transistor) their old nets back
    for (auto& [t, n] : v.claimed) t->setNet(n);
    for (int p = 0; p < 3; ++p) if (planeRoots[p]) coalesce(planeRoots[p], 10);
    rebuildRectsByLayer(planeRoots, rectsByLayer);
}

void finalizeVias(CornerStitch* planeRoots[3]) {
    for (const auto& v : viaRecords)
        if (!carveViaContacts(planeRoots, v.x, v.y, v.stack))
            cout << "finalizeVias: contact carve failed at (" << v.x << "," << v.y << ") net " << v.net << "\n";
}

// ---- Where a diffusion contact may go -----------------------------------------------------------------------
// How you'd explain it: the cut needs diffusion of its own type all round it (the layout.conf surround, 1 in
// sky130l), and that also keeps it clear of the gate next to it. The diffusion around the cut may belong to a
// neighbouring tile with another label (e.g. a '#' strip beside the net's tile), only the cut itself must be on the
// net's own diffusion or on the unlabelled ('#') diffusion joined to it. So we list the pad positions whose cut passes that test, closest to the preferred spot first.
inline bool allDiffusionOfType(CornerStitch* substrateRoot, long x0, long y0, long x1, long y1,
                               unsigned int attr, bool needNet, unsigned int net) {
    for (auto* t : tilesInRect(substrateRoot, x0, y0, x1 - x0, y1 - y0)) {
        if (!t || t->isSpace() || t->getAttr() != attr) return false;
        if (needNet && t->getNet() != net && t->getNet() != getNetId("#")) return false;   // the net's own diffusion, or the unlabelled strip joined to it
    }
    // tilesInRect also returns tiles that merely touch the box; make sure the whole box is covered
    long covered = 0;
    for (auto* t : tilesInRect(substrateRoot, x0, y0, x1 - x0, y1 - y0)) {
        long w = min(t->geturx(), x1) - max(t->getllx(), x0), h = min(t->getury(), y1) - max(t->getlly(), y0);
        if (w > 0 && h > 0) covered += w * h;
    }
    return covered == (x1 - x0) * (y1 - y0);
}

vector<pair<long,long>> diffusionPadOrigins(CornerStitch* substrateRoot, const vector<CornerStitch*>& homeTiles,
                                            long preferredX, long preferredY)
{
    vector<pair<long,long>> out;
    if (homeTiles.empty()) return out;
    const unsigned int attr = homeTiles[0]->getAttr(), net = homeTiles[0]->getNet();
    const CutRule* cut = techRules.viaAbove(attr == L_NDIFF ? "ndiffusion" : "pdiffusion");
    const long cutW = cut ? cut->width : 3;
    const long surround = cut ? max(cut->dnSurround, 1L) : 1;
    const long offX = (diffPadW - cutW) / 2, offY = (diffPadH - cutW) / 2;
    long bx0 = LONG_MAX, by0 = LONG_MAX, bx1 = LONG_MIN, by1 = LONG_MIN;
    for (auto* t : homeTiles) { bx0 = min(bx0, t->getllx()); by0 = min(by0, t->getlly()); bx1 = max(bx1, t->geturx()); by1 = max(by1, t->getury()); }
    const long REACH = 4;          // the unlabelled strip next to the net's tile may be the only place with room
    bx0 -= REACH; by0 -= REACH; bx1 += REACH; by1 += REACH;
    vector<tuple<long,long,long>> ranked;                       // distance, pad x, pad y
    for (long cx = bx0; cx + cutW <= bx1; ++cx)
        for (long cy = by0; cy + cutW <= by1; ++cy) {
            if (!allDiffusionOfType(substrateRoot, cx, cy, cx + cutW, cy + cutW, attr, true, net)) continue;
            if (!allDiffusionOfType(substrateRoot, cx - surround, cy - surround, cx + cutW + surround, cy + cutW + surround, attr, false, net)) continue;
            long px = cx - offX, py = cy - offY;
            ranked.push_back({labs(px - preferredX) + labs(py - preferredY), px, py});
        }
    sort(ranked.begin(), ranked.end());
    for (auto& [d, px, py] : ranked) { out.push_back({px, py}); if (out.size() >= 30) break; }
    return out;
}

bool placeContactSquare(
    CornerStitch* substrateRoot,
    CornerStitch* squareRoot,
    unsigned int squareAttr,
    int side,
    CornerStitch* substrateTile,
    unsigned int net = 0
) {
    if (!substrateTile || !squareRoot) return false;

    long lx = substrateTile->getllx();
    long rx = substrateTile->geturx();
    long ly = substrateTile->getlly();
    long ry = substrateTile->getury();

    const long SQW = diffPadW, SQH = diffPadH;   // pad size on the main metal (Layers.hpp)
    const long MIN_MARGIN = 1;

    long tileWidth  = rx - lx;
    long tileHeight = ry - ly;
    long MARGIN = (tileWidth - SQW) / 2;

    long square_lx = lx + MARGIN;
    long square_ly;
    if (side == 0) {
        square_ly = ry - MARGIN - SQH;
    } else {
        square_ly = ly + MARGIN;
    }

    // the preferred spot first, but only where the cut has diffusion all round it; otherwise the nearest spot that has
    bool ok = false;
    for (auto& [px, py] : diffusionPadOrigins(substrateRoot, {substrateTile}, square_lx, square_ly)) {
        if (insertTileRect(squareRoot, px, py, SQW, SQH, squareAttr, substrateTile->getNet())) { square_lx = px; square_ly = py; ok = true; break; }
    }
    if (!ok)   // no spot has diffusion all round it (the tile is too small): keep the connection, use the old spot
        ok = insertTileRect(squareRoot, square_lx, square_ly, SQW, SQH, squareAttr, substrateTile->getNet());
    if (!ok) return false;

    recordDiffusionContact(square_lx, square_ly, SQW, SQH, substrateTile->getNet(), substrateTile->getAttr());
    coalesce(squareRoot, 10);
    return true;
}

// Switch routing: hop to local interconnect when a direct route on the anchor layer failed or is
// too long. Put a via at each end (reusing one if the net already has it), route LI between them,
// and take back whatever we created if the hop does not work out.
//   anchorPlane = poly plane -> poly -> LI -> poly       anchorPlane = main metal -> main -> other metal -> main
//   (li first: li -> met1 -> li;  met1 first: met1 -> li -> met1)
bool attemptSwitchRouting(
    const RoutePair &rpair,
    int iter,
    int anchorPlane,
    CornerStitch* planeRoots[],
    CornerStitch* bloatedRoots[],
    unordered_map<int, vector<RectRecord>>& rectsByLayer
) {
    const int  polyPlane = layerNameToPlane("polysilicon");
    const bool onPoly    = (anchorPlane == polyPlane);
    // the layer the hop runs on: li above poly, otherwise the metal that is not the anchor's
    const int  hopPlane  = onPoly ? layerNameToPlane("li") : otherMetalPlane(anchorPlane);
    const ViaStack stack = onPoly ? VIA_POLY_LI : VIA_LI_M1;

    if (rpair.src_x == rpair.dst_x && rpair.src_y == rpair.dst_y) return false;

    CornerStitch* srcTile = findTileContaining(planeRoots[anchorPlane], rpair.src_x, rpair.src_y);
    CornerStitch* dstTile = findTileContaining(planeRoots[anchorPlane], rpair.dst_x, rpair.dst_y);
    if (!srcTile || srcTile->isSpace() || !dstTile || dstTile->isSpace()) {
        DBG(D_SWITCH) << "Switch: src/dst not on the anchor layer for net " << rpair.net << "\n";
        return false;
    }

    // --- via at each end ---
    // metal: reuse an LI via the net already has. poly: no reuse (a used gate tab is gone anyway).
    ViaOptions opt;
    opt.reuseExisting = !onPoly;

    PlacedVia v1 = placeVia(planeRoots, bloatedRoots, rectsByLayer, stack, anchorPlane, srcTile, opt);
    if (!v1) { DBG(D_SWITCH) << "Switch: src via placement failed for net " << rpair.net << "\n"; return false; }

    // poly: keep the second end off the gate side the first end used
    opt.avoidDir = onPoly ? -v1.dir : 0;
    // the first via may have merged or deleted tiles, so find the target tile again instead of trusting the old pointer
    dstTile = findTileContaining(planeRoots[anchorPlane], rpair.dst_x, rpair.dst_y);
    PlacedVia v2 = placeVia(planeRoots, bloatedRoots, rectsByLayer, stack, anchorPlane, dstTile, opt);
    if (!v2) {
        DBG(D_SWITCH) << "Switch: dst via placement failed for net " << rpair.net << "\n";
        undoVia(planeRoots, rectsByLayer, v1);
        return false;
    }

    // Both ends already sit on one LI shape (e.g. reused vias): the hop is already made.
    if (v1.li == v2.li || electricallyAdjacent(v1.li, v2.li)) {
        DBG(D_SWITCH) << "Switch: vias already connected for net " << rpair.net << "\n";
        return true;
    }

    // --- LI between the two pads ---
    // advance_routepair = true: ports come from the whole LI shape each pad belongs to, not just
    // the pad tile, so a reused via that already has LI wire on it is routed from that wire.
    RoutePair liRoute = { v1.li->getllx(), v1.li->getlly(), v2.li->getllx(), v2.li->getlly(), rpair.net };
    bool ok = attemptRoutePair(liRoute, hopPlane, planeRoots, bloatedRoots, rectsByLayer, iter,
                               /*try_switch*/ false, /*bloat_src*/ false, /*advance_routepair*/ true);
    if (!ok) {
        DBG(D_SWITCH) << "Switch: LI routing failed for net " << rpair.net << "\n";
        undoVia(planeRoots, rectsByLayer, v2);
        undoVia(planeRoots, rectsByLayer, v1);
        return false;
    }

    DBG(D_SUMMARY) << "Switch routing succeeded for net " << rpair.net << "\n";
    return true;
}

// How you'd explain it: build the poly via of ONE net next to one of its gate stubs. First choice is a pad sitting flat on
// the stub (nothing to bridge); if there is none, accept a pad with a bridge. Used for every net at the start, and again
// when a via rip-up has taken a net's via out and wants it back further away.
bool placePolyViaForNet(unsigned int net, CornerStitch* polyTile,
                        CornerStitch* planeRoots[3], CornerStitch* bloatedRoots[3],
                        unordered_map<int, vector<RectRecord>>& rectsByLayer, bool wideSearch = false)
{
    const int polyPlane = layerNameToPlane("polysilicon");
    const ViaStack stack = (mainMetalAttr == L_LI) ? VIA_POLY_LI : VIA_POLY_LI_M1;
    DBG(D_VIA) << "Inter-layer via for net " << net << "\n";
    rebuildBloatedPlanes(planeRoots, bloatedRoots, rectsByLayer);

    gateStubsAreNamed = true;
    ViaOptions opt;
    opt.preferNearM1 = true;      // the M1 pad is joined to the net's M1 later
    opt.flushOnly = true;          // first choice: a pad right on a gate stub, nothing to bridge
    if (wideSearch) { opt.radius = 30; opt.maxSites = 40; }   // last resort for the pins: look further and try more spots
    PlacedVia v = placeVia(planeRoots, bloatedRoots, rectsByLayer, stack, polyPlane, polyTile, opt);
    if (!v) {                      // none free: accept a bridge
        opt.flushOnly = false;
        v = placeVia(planeRoots, bloatedRoots, rectsByLayer, stack, polyPlane, polyTile, opt);
    }
    gateStubsAreNamed = false;
    if (!v) DBG(D_VIA) << "  No via stack placed for net " << net << "\n";
    else    DBG(D_VIA) << "  Via stack placed at (" << v.x << "," << v.y << ") for net " << net << "\n";
    if (v && !viaRecords.empty()) viaRecords.back().planned = true;   // the record placeViaStack just made
    return (bool)v;
}

// Once the main metal is routed: for each net that has both poly and main metal, build a via stack next to a
// gate extrusion (poly-LI with li first, poly-LI-M1 with met1 first). The metal pad is left as a separate
// seed; the router connects it afterwards.
void placeInterlayerVias(
    CornerStitch* planeRoots[3],
    CornerStitch* bloatedRoots[3],
    unordered_map<int, vector<RectRecord>>& rectsByLayer
) {
    unordered_map<unsigned int, vector<CornerStitch*>> localPolyByNet, localM1ByNet;
    rebuildLayerByNet(L_POLY, planeRoots, localPolyByNet, rectsByLayer);
    rebuildLayerByNet(mainMetalAttr, planeRoots, localM1ByNet, rectsByLayer);

    for (auto& [net, polyTiles] : localPolyByNet) {
        if (net == getNetId("#")) continue;
        if (!localM1ByNet.count(net)) continue;
        placePolyViaForNet(net, polyTiles[0], planeRoots, bloatedRoots, rectsByLayer);
    }
    rebuildRectsByLayer(planeRoots, rectsByLayer);
}