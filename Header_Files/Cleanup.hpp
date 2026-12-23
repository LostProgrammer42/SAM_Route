// Cleanup.hpp
// Last geometry step before the layout is written. The router lays down wires and pads one piece at a
// time, which leaves two kinds of small defects that design-rule checkers flag:
//   notch : two pieces of the SAME net with a gap narrower than the spacing rule between them
//   step  : a short exposed edge (shorter than the minimum width) where a wire meets a pad or jogs,
//           i.e. an "ear" or tab that sticks out by less than the minimum width
// Both are repaired by adding metal (or poly) of the same net into empty cells, only where that keeps
// the spacing rule to every other net. Nothing is ever removed or moved.
// Works on a 1-lambda raster of each layer. Rule numbers come from Rules (through the caches in Layers.hpp).
#pragma once
#include "Layers.hpp"
#include "Corner_Stitch.hpp"

namespace cleanup {

using Cell = pair<long, long>;
const int NO_NET = -2;       // empty cell
const int DEVICE = -1;       // transistor gate: counts as material for edges, never extended

// One layer's cells. `own` = what the router produced, `added` = what this pass adds.
struct Grid {
    map<Cell, int> own, added;
    set<Cell> keep;                      // cells we may never add to (too close to diffusion for poly)
    map<Cell, int> gateNet;              // the net a gate cell belongs to (a gate is no obstacle to its own net)
    set<Cell> pushed;                    // cells the edge step added: the next row of the same push is allowed without asking again
    long w = 0, s = 0;                   // minimum width and spacing of the layer
    bool pocketRule = false;             // poly only: also push an end edge exactly minimum-wide when it ends at a wall
    bool fillSlots = false;              // also fill a gap exactly as wide as the spacing when it is a slot (magic flags that on li only)

    int at(const Cell& c) const {
        auto a = added.find(c);
        if (a != added.end()) return a->second;
        auto o = own.find(c);
        return o == own.end() ? NO_NET : o->second;
    }
    bool occupied(const Cell& c) const { return own.count(c) || added.count(c); }

    // Is cell c something of another net? A gate counts as another net's only if it is not this net's own gate.
    bool foreign(const Cell& c, int net) const {
        int m = at(c);
        if (m == NO_NET || m == net) return false;
        if (m == DEVICE) { auto g = gateNet.find(c); return g == gateNet.end() || g->second != net; }
        return true;
    }

    // Can `net` not be put in cell c? True if c is taken, kept free, or any other net is within spacing.
    bool conflict(const Cell& c, int net) const {
        if (occupied(c) || keep.count(c)) return true;
        for (long dx = -s; dx <= s; ++dx)
            for (long dy = -s; dy <= s; ++dy) {
                if (foreign({c.first + dx, c.second + dy}, net)) return true;
            }
        return false;
    }

    // A slot: the gap cells all have the same net on one side (above or below, or left or right) of the whole run.
    // Magic flags such a slot even though its width equals the spacing.
    bool closedOnOneSide(const vector<Cell>& gapCells, const Cell& dir, int net) const {
        for (int side = -1; side <= 1; side += 2) {
            bool all = true;
            for (const Cell& m : gapCells) if (at({m.first + side * dir.second, m.second + side * dir.first}) != net) { all = false; break; }
            if (all) return true;
        }
        return false;
    }

    // Fill gaps of 1..s-1 empty cells between two cells of the same net (in a row or a column),
    // as long as no other net is near the gap. Returns how many cells were added.
    long fillNotches() {
        long added_n = 0;
        for (Cell d : {Cell{1, 0}, Cell{0, 1}}) {
            vector<Cell> snapshot;
            for (auto& kv : own) snapshot.push_back(kv.first);
            for (auto& kv : added) snapshot.push_back(kv.first);
            for (const Cell& p : snapshot) {
                int net = at(p);
                if (net == DEVICE || net == NO_NET) continue;
                for (long gap = 1; gap <= s; ++gap) {
                    Cell q = {p.first + d.first * (gap + 1), p.second + d.second * (gap + 1)};
                    if (at(q) != net) continue;
                    vector<Cell> mid;
                    for (long k = 1; k <= gap; ++k) mid.push_back({p.first + d.first * k, p.second + d.second * k});
                    bool ok = true;
                    for (const Cell& m : mid) {
                        if (occupied(m) || keep.count(m)) { ok = false; break; }
                        for (long a = -s; a <= s && ok; ++a)
                            for (long b = -s; b <= s && ok; ++b) {
                                if (foreign({m.first + a, m.second + b}, net)) ok = false;
                            }
                    }
                    if (!ok) continue;
                    if (gap == s && !(fillSlots && closedOnOneSide(mid, d, net))) continue;   // a gap as wide as the spacing is fine (on li, unless it is a slot)
                    for (const Cell& m : mid) added[m] = net;
                    added_n += (long)mid.size();
                }
            }
        }
        return added_n;
    }

    // An edge that is itself made of cells the edge step added is the next row of a push that has already begun.
    template <class PairAt>
    bool allPushed(long st, long en, PairAt pairAt) const {
        for (long pos = st; pos <= en; ++pos) if (!pushed.count(pairAt(pos).first)) return false;
        return true;
    }

    // How you'd explain it: magic only complains about a short exposed edge when it is the END of a long thin
    // piece, e.g. a wire that sticks out a unit past the pad it runs into. A short edge on the SIDE of a fat pad,
    // where a wire leaves it (a legal tab), is fine and must not be filled.
    // Told apart by looking at the material behind the edge: how deep it goes (away from the edge) and how wide it
    // is (along the edge). Deeper than wide = the end of a run. Wider than deep = the side of a pad.
    template <class PairAt>
    bool isEndOfRun(long st, PairAt pairAt) const {
        pair<Cell, Cell> pr = pairAt(st);
        const Cell m = pr.first;
        const long dx = m.first - pr.second.first, dy = m.second - pr.second.second;   // one step inward
        auto solid = [&](const Cell& c) { int v = at(c); return v != NO_NET; };       // material of any net counts as a body
        const int net = at(m);
        auto same = [&](const Cell& c) { int v = at(c); return v == net || v == DEVICE; };
        long depth = 0;                                      // cells behind the edge, going inward
        for (Cell c = m; same(c) && depth < 60; c = {c.first + dx, c.second + dy}) ++depth;
        long wide = 1;                                       // cells along the edge line, both ways
        for (int dir = -1; dir <= 1; dir += 2)
            for (Cell c = {m.first + dir * dy, m.second + dir * dx}; at(c) == net && wide < 60; c = {c.first + dir * dy, c.second + dir * dx}) ++wide;   // the wire's own net only: a transistor under the stub is not a wall to be wide against
        (void)solid;
        return depth > wide;
    }

    // How you'd explain it: a wire end that is exactly minimum wide and runs alongside a wall of its own net is only a
    // problem when it joins that wall over a seam shorter than the minimum width (a 1-cell jog): magic flags the pocket
    // beside it. The seam is how far the wall runs back along the body from the edge.
    template <class PairAt>
    bool hasThinSeam(long st, long en, PairAt pairAt, int net) const {
        for (long pos : {st - 1, en + 1}) {
            pair<Cell, Cell> pr = pairAt(pos);
            if (at(pr.second) != net) continue;                              // no wall of this net at this end
            const long dx = pr.first.first - pr.second.first, dy = pr.first.second - pr.second.second;   // one step inward
            long seam = 0;
            for (Cell c = {pr.second.first + dx, pr.second.second + dy}; at(c) == net && seam < w; c = {c.first + dx, c.second + dy}) ++seam;
            if (seam < w) return true;
        }
        return false;
    }

    // Find exposed edges shorter than the minimum width. If one ends at a concave corner (a wall of
    // material next to the end), push the edge outward by one row. Repeated passes keep pushing until the
    // edge merges with the neighbouring shape. Returns how many cells were added.
    long extendShortEdges() {
        long added_n = 0;
        set<Cell> cells;
        for (auto& kv : own) cells.insert(kv.first);
        for (auto& kv : added) cells.insert(kv.first);

        // exposed edge positions, keyed by (side, line): side T/B are horizontal edges, R/L vertical ones
        map<pair<char, long>, vector<long>> segs;
        for (const Cell& c : cells) {
            long x = c.first, y = c.second;
            if (!cells.count({x, y + 1})) segs[{'T', y + 1}].push_back(x);
            if (!cells.count({x, y - 1})) segs[{'B', y}].push_back(x);
            if (!cells.count({x + 1, y})) segs[{'R', x + 1}].push_back(y);
            if (!cells.count({x - 1, y})) segs[{'L', x}].push_back(y);
        }
        for (auto& kv : segs) {
            char side = kv.first.first;
            long line = kv.first.second;
            vector<long>& v = kv.second;
            sort(v.begin(), v.end());
            // (material cell, cell just outside it) for position pos along this edge
            auto pairAt = [&](long pos) -> pair<Cell, Cell> {
                if (side == 'T') return {{pos, line - 1}, {pos, line}};
                if (side == 'B') return {{pos, line}, {pos, line - 1}};
                if (side == 'R') return {{line - 1, pos}, {line, pos}};
                return {{line, pos}, {line - 1, pos}};
            };
            size_t i = 0;
            while (i < v.size()) {
                size_t j = i;
                while (j + 1 < v.size() && v[j + 1] == v[j] + 1) ++j;
                long st = v[i], en = v[j], len = en - st + 1;
                i = j + 1;
                if (len > w) continue;

                set<int> nets;
                vector<Cell> outs;
                for (long pos = st; pos <= en; ++pos) {
                    auto pr = pairAt(pos);
                    nets.insert(at(pr.first));
                    outs.push_back(pr.second);
                }
                if (nets.size() != 1 || *nets.begin() == DEVICE || *nets.begin() == NO_NET) continue;
                int net = *nets.begin();
                if (!allPushed(st, en, pairAt) && !isEndOfRun(st, pairAt)) continue;   // the short edge on the side of a pad is a legal tab: leave it
                bool concave = at(pairAt(st - 1).second) != NO_NET || at(pairAt(en + 1).second) != NO_NET;
                if (!concave) continue;                     // a free-standing tip: not handled here
                if (len == w && !(pocketRule && hasThinSeam(st, en, pairAt, net))) continue;   // exactly minimum wide: only a thin seam needs the push
                bool ok = true;
                for (const Cell& o : outs) if (conflict(o, net)) { ok = false; break; }
                if (!ok) continue;
                for (const Cell& o : outs) { added[o] = net; pushed.insert(o); }
                added_n += (long)outs.size();
            }
        }
        return added_n;
    }
};

// What one pass of the layer cleanup needs to know.
struct LayerSpec {
    int plane;                       // plane the layer lives on
    unsigned int attr;               // the conductor attr the added cells get
    vector<unsigned int> material;   // tile attrs that count as this layer (a contact tile is its conductor too)
    long width, spacing;
    bool isPoly;
};

// Every filled tile of a plane (breadth-first walk, same as the exporter).
inline vector<CornerStitch*> filledTiles(CornerStitch* root) {
    vector<CornerStitch*> tiles;
    if (!root) return tiles;
    unordered_set<CornerStitch*> seen;
    deque<CornerStitch*> dq;
    dq.push_back(root);
    seen.insert(root);
    while (!dq.empty()) {
        CornerStitch* t = dq.front(); dq.pop_front();
        if (!t->isSpace()) tiles.push_back(t);
        CornerStitch* nb[4] = {t->left(), t->right(), t->bottom(), t->top()};
        for (auto n : nb) if (n && seen.insert(n).second) dq.push_back(n);
    }
    return tiles;
}

struct Stats { long notch[3] = {0, 0, 0}; long edge[3] = {0, 0, 0}; };

// Cleans one layer and writes the added cells back into its plane as same-net rectangles.
inline void cleanLayer(CornerStitch* planeRoots[3], const LayerSpec& spec, long& notchAdded, long& edgeAdded) {
    Grid g;
    g.w = spec.width;  g.s = spec.spacing;  g.fillSlots = (spec.attr == L_LI);  g.pocketRule = spec.isPoly;
    auto fill = [&](CornerStitch* t, map<Cell, int>& into, int net) {
        for (long x = t->getllx(); x < t->geturx(); ++x)
            for (long y = t->getlly(); y < t->getury(); ++y) into[{x, y}] = net;
    };
    for (CornerStitch* t : filledTiles(planeRoots[spec.plane])) {
        unsigned int a = t->getAttr();
        if (find(spec.material.begin(), spec.material.end(), a) != spec.material.end())
            fill(t, g.own, (int)t->getNet());
        else if (spec.isPoly && (a == L_NTRANS || a == L_PTRANS))
        { fill(t, g.own, DEVICE);                                       // gates: material for edges only
          for (long x = t->getllx(); x < t->geturx(); ++x)
              for (long y = t->getlly(); y < t->getury(); ++y) g.gateNet[{x, y}] = (int)t->getNet(); }
    }
    if (spec.isPoly) {
        // poly may not come closer than the poly-to-diffusion spacing to diffusion or a gate
        const long margin = techRules.ndiff.polySpacing;
        for (CornerStitch* t : filledTiles(planeRoots[spec.plane])) {
            unsigned int a = t->getAttr();
            if (a != L_NDIFF && a != L_PDIFF && a != L_NTRANS && a != L_PTRANS) continue;
            for (long x = t->getllx() - margin; x < t->geturx() + margin; ++x)
                for (long y = t->getlly() - margin; y < t->getury() + margin; ++y) g.keep.insert({x, y});
        }
    }
    if (g.own.empty()) return;

    for (int round = 0; round < 40; ++round) {
        long a = g.fillNotches();
        long b = g.extendShortEdges();
        notchAdded += a;  edgeAdded += b;
        if (a + b == 0) break;
    }

    // write the added cells back as horizontal runs
    map<pair<long, int>, vector<long>> rows;                              // (y, net) -> xs
    for (auto& kv : g.added) rows[{kv.first.second, kv.second}].push_back(kv.first.first);
    for (auto& kv : rows) {
        vector<long>& xs = kv.second;
        sort(xs.begin(), xs.end());
        size_t i = 0;
        while (i < xs.size()) {
            size_t j = i;
            while (j + 1 < xs.size() && xs[j + 1] == xs[j] + 1) ++j;
            bool ok = insertTileRect(planeRoots[spec.plane], xs[i], kv.first.first, xs[j] - xs[i] + 1, 1,
                                     spec.attr, (unsigned int)kv.first.second);
            if (!ok) DBG(D_SUMMARY) << "cleanup: could not add " << xs[i] << ".." << xs[j] << " row " << kv.first.first << "\n";
            i = j + 1;
        }
    }
    coalesce(planeRoots[spec.plane], 10);
}

}  // namespace cleanup

// Last tidy before export: the router leaves a few filled tiles marked "inserted, not yet committed"
// (virt = 1). They are real metal by now, but the flag stops equal neighbours from merging, so
// clear it and coalesce every plane. Returns how many tiles were still flagged.
inline long commitAndCoalesce(CornerStitch* planeRoots[3]) {
    long flagged = 0;
    for (int pl = 0; pl < 3; ++pl) {
        for (CornerStitch* t : cleanup::filledTiles(planeRoots[pl]))
            if (t->getVirt() != 0) { t->setVirt(0); ++flagged; }
        coalesce(planeRoots[pl], 20);
    }
    return flagged;
}

// Cleans poly, li and met1 and reports how much was added (cells) when D_SUMMARY is on.
inline void cleanupGeometry(CornerStitch* planeRoots[3]) {
    using namespace cleanup;
    const MetalRule* li = techRules.metalByLef(roleLiLef);
    const MetalRule* m1 = techRules.metalByLef(roleM1Lef);
    vector<LayerSpec> specs = {
        {attrToPlane(L_POLY), L_POLY, {L_POLY, L_POLYCON},   techRules.poly.width, techRules.poly.spacing, true},
        {attrToPlane(L_LI),   L_LI,   {L_LI, L_LIBRDRCON},   li->width,            li->spacing,            false},
        {attrToPlane(L_M1),   L_M1,   {L_M1, L_MCON},        m1->width,            m1->spacing,            false},
    };
    const char* names[3] = {"poly", "li", "m1"};
    for (int i = 0; i < 3; ++i) {
        long n = 0, e = 0;
        cleanLayer(planeRoots, specs[i], n, e);
        DBG(D_SUMMARY) << "cleanup " << names[i] << ": notch cells " << n << ", edge cells " << e << "\n";
    }
}

// Both steps in order: add the missing metal, then commit and merge everything.
inline void finishGeometry(CornerStitch* planeRoots[3], bool doCleanup) {
    if (doCleanup) cleanupGeometry(planeRoots);
    long n = commitAndCoalesce(planeRoots);
    DBG(D_SUMMARY) << "finish: " << n << " tiles were still marked virtual\n";
}
