// Ports_Paths.hpp
// Where a wire can leave a tile (ports) and how it runs inside a tile (paths).
//   Dir, Point, Port        : small geometry types
//   getPorts, getPortsForNet: candidate exit points of one tile / of a whole connected group
//   pathInTile, inferPreferHorizontal, findClosestPoint : Manhattan path pieces within one tile
// Depends on Layers.hpp, Corner_Stitch.hpp and Layout_Connectivity.hpp (electricallyAdjacent).
// The search that chooses between ports lives in Modular_Route.
#pragma once
#include <bits/stdc++.h>
#include "Layout_Connectivity.hpp"
using namespace std;

enum Dir { LEFT=0, RIGHT, UP, DOWN };
struct Point {
    long x, y;
    bool operator==(const Point& other) const {
        return x == other.x &&
               y == other.y;    }
};

// Is the centre line a-b (axis parallel) clear of the INSIDE of every tile the wire may not enter?
// The bloated plane already holds spacing + half the wire width around every foreign shape, so the centre line
// is allowed to run exactly along a bloat edge. Only crossing into the inside of a tile is a problem.
// (Testing a whole cell or the whole wire width here would count the half width twice.)
// How you'd explain it: "the bloat is the keep-out zone for the centre of the wire; touching its edge is fine."
template <class Passable>
inline bool centreLineClear(CornerStitch* bloatedRoot, Point a, Point b, Passable passable) {
    long x0 = min(a.x, b.x), x1 = max(a.x, b.x), y0 = min(a.y, b.y), y1 = max(a.y, b.y);
    vector<CornerStitch*> blocked;
    for (CornerStitch* t : tilesInRect(bloatedRoot, x0 - 1, y0 - 1, (x1 - x0) + 2, (y1 - y0) + 2)) {
        if (!t) return false;
        if (passable(t)) continue;
        // A bloat tile only keeps the centre line out of its inside (its edge is exactly the legal distance).
        // A real shape blocks its whole area, edge included: a centre line on its edge would overlap it.
        bool realShape = !t->isBloat() && !t->isSpace();
        auto crosses = [&](long lo, long hi, long tlo, long thi) {      // does the segment [lo,hi] meet the tile's span [tlo,thi]?
            if (realShape) return tlo <= hi && thi >= lo;
            return (lo == hi) ? (tlo < lo && lo < thi) : (tlo < hi && thi > lo);
        };
        if (crosses(x0, x1, t->getllx(), t->geturx()) && crosses(y0, y1, t->getlly(), t->getury())) return false;
        blocked.push_back(t);
    }
    // One obstacle is often stored as several touching tiles. A line along the seam between two of them (same net)
    // is inside the obstacle, even though it is only on the edge of each tile.
    for (CornerStitch* t : blocked)
        for (CornerStitch* u : blocked) {
            if (t == u || t->getNet() != u->getNet()) continue;
            if (y0 == y1 && x0 < x1 && t->getury() == y0 && u->getlly() == y0 &&
                min({t->geturx(), u->geturx(), x1}) > max({t->getllx(), u->getllx(), x0})) return false;
            if (x0 == x1 && y0 < y1 && t->geturx() == x0 && u->getllx() == x0 &&
                min({t->getury(), u->getury(), y1}) > max({t->getlly(), u->getlly(), y0})) return false;
        }
    return true;
}


struct Port {
    long x, y;
    Dir normal;

    bool operator==(const Port& other) const {
        return x == other.x &&
               y == other.y &&
               normal == other.normal;
    }
};

struct RoutePair {
    long src_x, src_y;
    long dst_x, dst_y;
    unsigned int net;
};

vector<Port> getPorts(
    CornerStitch* t,              // NORMAL plane tile
    CornerStitch* bloatedRoot ,     // BLOATED plane root
    bool multiSample 
) {
    vector<Port> ports;
    vector<Port> result;

    long lx = t->getllx();
    long rx = t->geturx();
    long ly = t->getlly();
    long ry = t->getury();
    
    long cx = (lx + rx) / 2;
    long cy = (ly + ry) / 2;

    // Is there room to leave the tile from (px,py) one unit in direction (nx,ny)? Touching a bloat edge is fine.
    auto freeOut = [&](long px, long py, int nx, int ny) {
        return centreLineClear(bloatedRoot, Point{px, py}, Point{px + nx, py + ny},
                               [&](CornerStitch* b) { return b->isSpace() || b->getNet() == t->getNet(); });   // same-net adjacency is allowed
    };

    // Can a wire with its centre line at c leave through the edge [lo, hi)? It is drawn from c - W/2 to c - W/2 + W
    // (integer division), so for W = 3 on a 3-wide pad the centre must be lo + 1. (The old 0.45 * W test lost that port.)
    const long W = (long)routeWidth(t->getAttr());
    auto wireFits = [&](long c, long lo, long hi) { return c - W / 2 >= lo && c - W / 2 + W <= hi; };

    if (wireFits(cy, ly, ry)) {
        // LEFT port
        if (freeOut(lx, cy, -1, 0))
            ports.push_back({lx, cy, LEFT});
        // RIGHT port
        if (freeOut(rx, cy, 1, 0))
            ports.push_back({rx, cy, RIGHT});
    }
    if (wireFits(cx, lx, rx)) {
        // BOTTOM port
        if (freeOut(cx, ly, 0, -1))
            ports.push_back({cx, ly, DOWN});
        // TOP port
        if (freeOut(cx, ry, 0, 1))
            ports.push_back({cx, ry, UP});
    }
    if(multiSample){
        long w = rx - lx;
        long h = ry - ly;

        // Conservative sample count
        int NSx = max(1L, min(w / 4, 4L));
        int NSy = max(1L, min(h / 4, 4L));

        // LEFT / RIGHT edges (sample Y)
        for (int i = 1; i <= NSy; i++) {
            long y = ly + (i * h) / (NSy + 1);

            if (!wireFits(y, ly, ry)) continue;
            if (freeOut(lx, y, -1, 0))
                ports.push_back({lx, y, LEFT});
            if (freeOut(rx, y, 1, 0))
                ports.push_back({rx, y, RIGHT});
        }

        // TOP / BOTTOM edges (sample X)
        for (int i = 1; i <= NSx; i++) {
            long x = lx + (i * w) / (NSx + 1);

            if (!wireFits(x, lx, rx)) continue;
            if (freeOut(x, ly, 0, -1))
                ports.push_back({x, ly, DOWN});
            if (freeOut(x, ry, 0, 1))
                ports.push_back({x, ry, UP});
        }
    }
    for(auto port : ports) if(port.normal<0 || port.normal > 3) DBG(D_PORTS) << LEFT;
    return ports;
}

vector<Port> getPortsForNet(
    CornerStitch* seedTile,
    CornerStitch* bloatedRoot,
    bool useExtraPorts
) {
    if (!seedTile) return {};

    unordered_set<CornerStitch*> visited;
    deque<CornerStitch*> q;
    vector<Port> ports;

    q.push_back(seedTile);
    visited.insert(seedTile);

    while (!q.empty()) {
        CornerStitch* cur = q.front();
        q.pop_front();

        auto tilePorts = getPorts(cur, bloatedRoot, useExtraPorts);
        ports.insert(ports.end(), tilePorts.begin(), tilePorts.end());

        vector<vector<CornerStitch*>> neighborGroups = {
            rightNeighbors(cur),
            topNeighbors(cur),
            leftNeighbors(cur),
            bottomNeighbors(cur)
        };

        for (auto& group : neighborGroups) {
            for (auto* nb : group) {
                if (!nb) continue;
                if (visited.count(nb)) continue;
                if (electricallyAdjacent(cur, nb)) {
                    visited.insert(nb);
                    q.push_back(nb);
                }
            }
        }
    }

    // --- Collapse ports on the same line into one center port ---
    // LEFT/RIGHT ports share the same x → group by (x, normal)
    // UP/DOWN   ports share the same y → group by (y, normal)

    // Key: (coord, normal) where coord = x for LEFT/RIGHT, y for UP/DOWN
    map<pair<long,int>, vector<Port*>> lineGroups;
    for (auto& p : ports) {
        long key_coord = (p.normal == LEFT || p.normal == RIGHT) ? p.x : p.y;
        lineGroups[{key_coord, p.normal}].push_back(&p);
    }

    vector<Port> result;
    for (auto& [key, group] : lineGroups) {
        if (group.size() == 1) {
            result.push_back(*group[0]);
        } else {
            // Compute center along the perpendicular axis
            if (group[0]->normal == LEFT || group[0]->normal == RIGHT) {
                // Same x, varying y → center y
                long minY = LONG_MAX, maxY = LONG_MIN;
                for (auto* p : group) { minY = min(minY, p->y); maxY = max(maxY, p->y); }
                Port center = *group[0];
                center.y = (minY + maxY) / 2;
                result.push_back(center);
            } else {
                // Same y, varying x → center x
                long minX = LONG_MAX, maxX = LONG_MIN;
                for (auto* p : group) { minX = min(minX, p->x); maxX = max(maxX, p->x); }
                Port center = *group[0];
                center.x = (minX + maxX) / 2;
                result.push_back(center);
            }
        }
    }

    return result;
}

// Length and number of bends of a route given as path pieces (consecutive points are joined).
inline void pathStats(const vector<vector<Point>>& pieces, long& len, long& bends) {
    vector<Point> pts;
    for (auto& pc : pieces)
        for (auto& p : pc)
            if (pts.empty() || !(pts.back() == p)) pts.push_back(p);
    len = 0; bends = 0;
    int prev = -1;                                   // 0 = horizontal, 1 = vertical
    for (size_t i = 1; i < pts.size(); ++i) {
        long dx = pts[i].x - pts[i-1].x, dy = pts[i].y - pts[i-1].y;
        len += llabs(dx) + llabs(dy);
        int d = (dy == 0) ? 0 : 1;
        if (prev != -1 && d != prev) ++bends;
        prev = d;
    }
}

// How good is it to leave port p when the wire has to reach q?
//   facing q   : the port points toward q     -> small bonus (negative cost)
//   away from q: the port points away from q  -> penalty (the wire has to U-turn)
//   otherwise (sideways, or q is level with p) -> 0
inline long facingCost(const Port& p, const Port& q, long awayPen, long towardBonus) {
    bool toward = (p.normal == LEFT  && q.x < p.x) || (p.normal == RIGHT && q.x > p.x) ||
                  (p.normal == UP    && q.y > p.y) || (p.normal == DOWN  && q.y < p.y);
    bool away   = (p.normal == LEFT  && q.x > p.x) || (p.normal == RIGHT && q.x < p.x) ||
                  (p.normal == UP    && q.y < p.y) || (p.normal == DOWN  && q.y > p.y);
    return away ? awayPen : (toward ? -towardBonus : 0);
}

bool inferPreferHorizontal(const vector<vector<Point>>& pieces, bool defaultDir) {
    for (int i = (int)pieces.size() - 1; i >= 0; --i)
        for (int j = (int)pieces[i].size() - 1; j >= 1; --j) {
            const Point &a = pieces[i][j-1], &b = pieces[i][j];
            if (a.y == b.y && a.x != b.x) return true;   // horizontal segment
            if (a.x == b.x && a.y != b.y) return false;  // vertical segment
        }
    return defaultDir;
}


vector<Point> pathInTile(CornerStitch* t, Point entry, Point exit, bool preferHorizontal)
{
    vector<Point> result;
    if (!t) return result;

    long x1 = entry.x, y1 = entry.y;
    long x2 = exit.x,  y2 = exit.y;

    result.push_back({x1, y1});

    // Trivial cases
    if (x1 == x2 && y1 == y2) return result;
    if (x1 == x2 || y1 == y2) {
        result.push_back({x2, y2});
        return result;
    }

    // Determine possible bend points
    Point hFirst = {x2, y1};  // horizontal → vertical
    Point vFirst = {x1, y2};  // vertical → horizontal

    auto insideTile = [&](Point p) {
    return p.x >= t->getllx() && p.x < t->geturx() &&
           p.y >= t->getlly() && p.y < t->getury();
    };

    // Prefer continuing direction if valid
    if (preferHorizontal && insideTile(hFirst)) {
        result.push_back(hFirst);
    }
    else if (!preferHorizontal && insideTile(vFirst)) {
        result.push_back(vFirst);
    }
    else if (insideTile(hFirst)) {
        result.push_back(hFirst);
    }
    else if (insideTile(vFirst)) {
        result.push_back(vFirst);
    }
    else {
        // Fallback: midpoint (should be rare)
        bool leavingSideways = (x2 == t->getllx() || x2 == t->geturx());
        if (leavingSideways) {                      // jog is vertical, at mid-x
            long cx = (x1 + x2) / 2;
            result.push_back({cx, y1});
            result.push_back({cx, y2});
        } else {                                    // jog is horizontal, at mid-y
            long cy = (y1 + y2) / 2;
            result.push_back({x1, cy});
            result.push_back({x2, cy});
        }
    }

    result.push_back({x2, y2});
    return result;
}

Point findClosestPoint(CornerStitch* t, Point dest){
    if(!t) return dest;
    if(t->containsPointAllEdges(dest.x,dest.y)) return dest;
    if(t->getllx()<=dest.x && dest.x<t->geturx()){
        if(llabs(dest.y-t->getlly()) > llabs(dest.y-t->getury())) return {dest.x,t->getury()};
        else return {dest.x,t->getlly()};
    }
    if(t->getlly()<=dest.y && dest.y<t->getury()){
        if(llabs(dest.x-t->getllx()) > llabs(dest.x-t->geturx())) return {t->geturx(),dest.y};
        else return {t->getllx(),dest.y};
    }
    long x,y;
    if(llabs(dest.y-t->getlly()) > llabs(dest.y-t->getury())) y = t->getury();
    else y = t->getlly();
    if(llabs(dest.x-t->getllx()) > llabs(dest.x-t->geturx())) x = t->geturx();
    else x = t->getllx();
    return {x,y};
}