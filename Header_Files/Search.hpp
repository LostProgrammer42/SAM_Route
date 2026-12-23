// Search.hpp
// Finds the cheapest way from one point to another through free tiles of a bloated plane (A* search).
//
// The old search walked tile to tile, always taking the neighbour that looked closest to the target, and
// backed up when it got stuck. It found *a* path, often a long and wiggly one. This one looks at all the
// ways forward and returns the cheapest: length plus a small price for every bend.
//
// A search node is (tile, direction we entered it). The point where the wire enters a tile is the point of
// the tile closest to where it left the previous one, so a wire keeps going straight while it can.
#pragma once
#include "Ports_Paths.hpp"
#include "Layout_Connectivity.hpp"
using namespace std;

struct SearchTask {
    CornerStitch* startTile;     // tile the wire is in after leaving its first port
    Point         startPoint;
    int           firstNormal;   // first move must go this way (LEFT/RIGHT/UP/DOWN)
    CornerStitch* goalTile;      // tile in front of the other port
    Point         goalPoint;
    CornerStitch* srcRef;        // the source shape (decides which tiles are "ours")
    CornerStitch* srcOrigin;     // same shape on the bloated plane: metal joined to it is also a place to start from
    CornerStitch* dstOrigin;     // the target on the bloated plane: reaching metal joined to it finishes the route
    long          bendCost;
    int           goalNormal = -1; // the other port's normal (its front must also leave that way first)
};

struct SearchResult {
    bool found = false;
    bool restarted = false;                   // true: the wire starts from other metal of the source net, not the first port
    bool srcBoxedIn = false, dstBoxedIn = false;   // which front ran out of room (lookahead search)
    bool exhausted = true;                    // a failed search looked at everything reachable (false = gave up at the step limit)
    bool endedAtGoalPoint = false;            // false: ended on metal that is already joined to the target
    vector<vector<Point>> pieces;             // straight/L pieces from startPoint to the end
    vector<unsigned long> costs;
    vector<CornerStitch*> visited;            // every tile looked at (used to learn "this port is boxed in")
};

// May the wire step onto tile n? Free space, or metal/bloat of our own net and layer.
inline bool wireMayEnter(CornerStitch* n, CornerStitch* srcRef) {
    if (n->isSpace()) return true;
    return n->getAttr() == srcRef->getAttr() && n->getNet() == srcRef->getNet();
}

// How you'd explain it: a port points one way (LEFT, RIGHT, ...) and the wire must first step into the tile that way.
// But that tile can be a huge empty one running to the edge of the plane, with no neighbour in that direction at all.
// Then "go that way first" has no move and the port looked boxed in. In that case the wire may leave in any direction.
inline SearchTask withUsableFirstMove(SearchTask t) {
    if (t.firstNormal == -1 || !t.startTile) return t;
    const vector<CornerStitch*> nbrs = t.firstNormal == LEFT ? leftNeighbors(t.startTile) : t.firstNormal == RIGHT ? rightNeighbors(t.startTile)
                                     : t.firstNormal == UP ? topNeighbors(t.startTile) : bottomNeighbors(t.startTile);
    for (CornerStitch* n : nbrs) if (n && wireMayEnter(n, t.srcRef)) return t;
    t.firstNormal = -1;
    return t;
}

struct SearchResult;
inline SearchResult searchOnce(const SearchTask& task, const set<CornerStitch*>& restartedAt, CornerStitch*& restartTile, Point& restartPoint);
inline SearchResult searchPath(const SearchTask& first) {
    SearchTask task = withUsableFirstMove(first);
    set<CornerStitch*> restartedAt;
    bool wasRestarted = false;
    vector<CornerStitch*> allVisited;            // tiles looked at in every attempt: together they are the region the port can reach
    for (int attempt = 0; attempt < 30; ++attempt) {
        CornerStitch* restartTile = nullptr; Point restartPoint{0, 0};
        SearchResult r = searchOnce(task, restartedAt, restartTile, restartPoint);
        r.visited.insert(r.visited.end(), allVisited.begin(), allVisited.end());
        if (!restartTile) { r.restarted = wasRestarted; return r; }
        allVisited = r.visited;
        restartedAt.insert(restartTile);
        task.startTile = restartTile; task.startPoint = restartPoint; task.firstNormal = -1;
        wasRestarted = true;
    }
    return SearchResult();
}

// One search. If it meets metal of the source net that is joined to the source, it stops and says where,
// so searchPath can start again from there (that metal is part of the net, so the wire can leave from it).
inline SearchResult searchOnce(const SearchTask& task, const set<CornerStitch*>& restartedAt, CornerStitch*& restartTile, Point& restartPoint) {
    SearchResult res;
    struct Node { CornerStitch* tile; int dir; };
    struct Info { long g; Point enter; CornerStitch* prevTile; int prevDir; bool done; };
    auto key = [](CornerStitch* t, int d) { return make_pair(t, d); };
    map<pair<CornerStitch*, int>, Info> info;
    using QItem = tuple<long, long, long, CornerStitch*, int>;           // f, g, order found, tile, dir (equal f and g: the one found first goes first, not the lower memory address)
    priority_queue<QItem, vector<QItem>, greater<QItem>> open;
    long found = 0;
    auto h = [&](Point p) { return llabs(p.x - task.goalPoint.x) + llabs(p.y - task.goalPoint.y); };

    const int NODIR = 4;                                                 // "no move made yet"
    info[key(task.startTile, NODIR)] = {0, task.startPoint, nullptr, NODIR, false};
    open.push({h(task.startPoint), 0, found++, task.startTile, NODIR});
    unordered_set<CornerStitch*> seen;

    auto reached = [&](CornerStitch* t, bool& atPoint) {
        if (t == task.goalTile || t->containsPointAllEdges(task.goalPoint.x, task.goalPoint.y)) { atPoint = true; return true; }
        atPoint = false;
        return !t->isSpace() && !t->isBloat() && t->getNet() == task.srcRef->getNet() &&
               t->getAttr() == task.srcRef->getAttr() && t != task.startTile && electricallyAdjacent(t, task.dstOrigin);
    };

    pair<CornerStitch*, int> endKey{nullptr, 0};
    bool endAtPoint = false;
    while (!open.empty()) {
        auto [f, g, order, tile, dir] = open.top(); open.pop();
        Info& cur = info[key(tile, dir)];
        if (cur.done || g > cur.g) continue;
        cur.done = true;
        seen.insert(tile);
        bool atPoint;
        if (dir != NODIR && tile != task.startTile && !restartedAt.count(tile) && !tile->isSpace() && !tile->isBloat() &&
            tile->getNet() == task.srcRef->getNet() && tile->getAttr() == task.srcRef->getAttr() &&
            electricallyAdjacent(tile, task.srcOrigin)) {
            restartTile = tile; restartPoint = cur.enter; return res;
        }
        if (dir != NODIR && reached(tile, atPoint)) { endKey = key(tile, dir); endAtPoint = atPoint; break; }
        if (dir == NODIR && tile == task.goalTile) { endKey = key(tile, dir); endAtPoint = true; break; }

        const pair<vector<CornerStitch*>, int> moves[4] = {
            {rightNeighbors(tile), RIGHT}, {topNeighbors(tile), UP}, {leftNeighbors(tile), LEFT}, {bottomNeighbors(tile), DOWN}};
        for (const auto& [nbrs, d] : moves) {
            if (dir == NODIR && task.firstNormal != -1 && d != task.firstNormal) continue;
            for (CornerStitch* n : nbrs) {
                if (!n || !wireMayEnter(n, task.srcRef)) continue;
                Point enter = findClosestPoint(n, cur.enter);
                long step = llabs(enter.x - cur.enter.x) + llabs(enter.y - cur.enter.y);
                long ng = g + step + ((dir != NODIR && d != dir) ? task.bendCost : 0);
                auto k = key(n, d);
                auto it = info.find(k);
                if (it != info.end() && it->second.g <= ng) continue;
                info[k] = {ng, enter, tile, dir, false};
                open.push({ng + h(enter), ng, found++, n, d});
            }
        }
    }
    res.visited.assign(seen.begin(), seen.end());
    if (!endKey.first) return res;

    // walk back, collecting (tile, entry point) pairs
    vector<pair<CornerStitch*, Point>> chain;
    pair<CornerStitch*, int> k = endKey;
    while (k.first) {
        const Info& in = info[k];
        chain.push_back({k.first, in.enter});
        k = in.prevTile ? key(in.prevTile, in.prevDir) : key(nullptr, 0);
        if (chain.size() > info.size()) {   // the "came from" links loop back on themselves: no sensible path, give up on this search
            DBG(D_SEARCH) << "search: came-from links form a loop, treating the route as not found\n";
            return res;
        }
    }
    reverse(chain.begin(), chain.end());

    // one piece per tile: from where we entered it to where we enter the next one
    for (size_t i = 0; i + 1 < chain.size(); ++i) {
        bool horiz = inferPreferHorizontal(res.pieces, task.firstNormal == LEFT || task.firstNormal == RIGHT);
        res.pieces.push_back(pathInTile(chain[i].first, chain[i].second, chain[i + 1].second, horiz));
        res.costs.push_back(llabs(chain[i].second.x - chain[i + 1].second.x) + llabs(chain[i].second.y - chain[i + 1].second.y));
    }
    // the last tile: go to the goal point, or stop where we touched joined metal
    if (endAtPoint) {
        bool horiz = inferPreferHorizontal(res.pieces, task.firstNormal == LEFT || task.firstNormal == RIGHT);
        res.pieces.push_back(pathInTile(chain.back().first, chain.back().second, task.goalPoint, horiz));
        res.costs.push_back(llabs(chain.back().second.x - task.goalPoint.x) + llabs(chain.back().second.y - task.goalPoint.y));
    }
    res.found = true;
    res.endedAtGoalPoint = endAtPoint;
    return res;
}

// ---------------------------------------------------------------------------------------------
// Straightening. The tile search leaves small staircases and wiggles, because inside every tile the wire
// just heads for the nearest point. Here we look at the finished path and, wherever a straight line or a
// single L-turn between two of its corners is free, use that instead.

// The same for the usual question: may a wire of this net run along a-b?
inline bool lineIsFree(CornerStitch* bloatedRoot, CornerStitch* srcRef, Point a, Point b) {
    return centreLineClear(bloatedRoot, a, b, [&](CornerStitch* t) { return wireMayEnter(t, srcRef); });
}

inline long polyLength(const vector<Point>& p) {
    long n = 0;
    for (size_t i = 1; i < p.size(); ++i) n += llabs(p[i].x - p[i-1].x) + llabs(p[i].y - p[i-1].y);
    return n;
}

inline int polyBends(const vector<Point>& p) {
    int n = 0;
    for (size_t i = 2; i < p.size(); ++i) {
        bool h1 = p[i-1].y == p[i-2].y, h2 = p[i].y == p[i-1].y;
        if (h1 != h2) ++n;
    }
    return n;
}

// Remove repeated points and the middle point of three collinear ones.
inline vector<Point> tidyPolyline(const vector<Point>& in) {
    vector<Point> p;
    for (const Point& q : in) if (p.empty() || !(p.back() == q)) p.push_back(q);
    bool changed = true;
    while (changed) {
        changed = false;
        for (size_t i = 1; i + 1 < p.size(); ++i) {
            bool sameX = p[i-1].x == p[i].x && p[i].x == p[i+1].x, sameY = p[i-1].y == p[i].y && p[i].y == p[i+1].y;
            if (sameX || sameY) { p.erase(p.begin() + i); changed = true; break; }
        }
    }
    return p;
}

// Length of the shortest run that has a bend at both ends (the first and last run, which touch the ports, do not count).
inline long shortestInnerLeg(const vector<Point>& p) {
    long best = LONG_MAX;
    for (size_t i = 2; i + 1 < p.size(); ++i) best = min(best, (long)(llabs(p[i].x - p[i-1].x) + llabs(p[i].y - p[i-1].y)));
    return best;
}

// path = the whole route, port to port. The first and the last segment (the straight push-out from each
// port) are never touched. minLeg = shortest allowed straight run next to a bend (avoids tiny jogs).
inline vector<Point> straightenPath(vector<Point> path, CornerStitch* bloatedRoot, CornerStitch* srcRef,
                                    long minLeg, long bendCost) {
    path = tidyPolyline(path);
    auto score = [&](const vector<Point>& p) { return polyLength(p) + bendCost * polyBends(p); };
    bool improved = true;
    int guard = 0;
    while (improved && guard++ < 200) {
        improved = false;
        int n = (int)path.size();
        for (int i = 1; i + 3 < n && !improved; ++i) {                 // corners i..j, j-i >= 2
            for (int j = n - 2; j >= i + 2 && !improved; --j) {
                Point a = path[i], b = path[j];
                vector<vector<Point>> options;
                if (a.x == b.x || a.y == b.y) options.push_back({a, b});
                else {
                    Point c1{b.x, a.y}, c2{a.x, b.y};                  // horizontal first, or vertical first
                    options.push_back({a, c1, b}); options.push_back({a, c2, b});     // short legs are judged on the finished path below
                }
                vector<Point> before(path.begin() + i - 1, path.begin() + j + 2);      // include the neighbours for bend counting
                for (auto& opt : options) {
                    bool free = true;
                    for (size_t k = 1; k < opt.size() && free; ++k) free = lineIsFree(bloatedRoot, srcRef, opt[k-1], opt[k]);
                    if (!free) continue;
                    vector<Point> cand(path.begin(), path.begin() + i);
                    cand.insert(cand.end(), opt.begin(), opt.end());
                    cand.insert(cand.end(), path.begin() + j + 1, path.end());
                    cand = tidyPolyline(cand);
                    if (cand.size() < 2 || !(cand.front() == path.front()) || !(cand.back() == path.back())) continue;
                    // No new jog shorter than minLeg. Judged on the finished path: a staircase's tiny step (a jog of 1 or 2)
                    // disappears when the arms are joined, so the short piece of the L may be short as long as it merges away.
                    if (shortestInnerLeg(cand) < min(minLeg, shortestInnerLeg(path))) continue;
                    if (score(cand) < score(path)) { path = cand; improved = true; break; }
                }
            }
        }
    }
    return path;
}


// ---------------------------------------------------------------------------------------------
// Flatten the push-out. The search moves between tile edge midpoints, so inside a tall empty tile the first
// step out of a port runs up to the middle of that tile, goes across, and comes back down: a U. The straightening
// pass above never touches the first and last runs, so it cannot fix that. Here, if the path is out-across-down
// (4 corners) we try the plain L instead: across at the port's own level, then down.
// How you'd explain it: "don't climb to the middle of the tile if you can go straight across at the stub's height."

// atEnd = false looks at the start of the path, true at its end.
inline void flattenPushOut(vector<Point>& path, bool atEnd, CornerStitch* bloatedRoot, CornerStitch* srcRef) {
    if (atEnd) reverse(path.begin(), path.end());
    path = tidyPolyline(path);
    if (path.size() >= 4) {
        Point p0 = path[0], p1 = path[1], p2 = path[2], p3 = path[3];
        bool firstVertical = p0.x == p1.x && p1.y == p2.y && p2.x == p3.x;       // out, across, then the same direction as out
        bool firstHorizontal = p0.y == p1.y && p1.x == p2.x && p2.y == p3.y;
        Point corner = firstVertical ? Point{p2.x, p0.y} : Point{p0.x, p2.y};
        if (firstVertical || firstHorizontal) {
            vector<Point> cand{p0, corner};
            cand.insert(cand.end(), path.begin() + 3, path.end());
            cand = tidyPolyline(cand);
            bool free = lineIsFree(bloatedRoot, srcRef, p0, corner) && lineIsFree(bloatedRoot, srcRef, corner, p3);
            if (free && polyLength(cand) < polyLength(path)) path = cand;
        }
    }
    if (atEnd) reverse(path.begin(), path.end());
}

// ---------------------------------------------------------------------------------------------
// Landing on metal. Where a path starts or ends on metal of its own net (a port, a stub, an earlier wire),
// the search only knows the nearest point of that tile, which can be its very corner. A wire centred on the
// corner hangs half off the metal and leaves a thin jog. Here the last straight run is slid sideways so the
// wire lands with its whole width on the metal.
// How you'd explain it: "end the wire on the middle of the stub, not on its corner."

// atEnd = false looks at the start of the path, true at its end. Does nothing if the slide is not free
// or the metal is narrower than the wire.
inline void landWholeWidth(vector<Point>& path, bool atEnd, CornerStitch* realRoot, CornerStitch* bloatedRoot,
                           CornerStitch* srcRef, long W) {
    int n = (int)path.size();
    if (n < 3) return;
    int ie = atEnd ? n - 1 : 0, ip = atEnd ? n - 2 : 1, iq = atEnd ? n - 3 : 2;   // end, its neighbour, the neighbour's neighbour
    Point e = path[ie], p = path[ip];
    bool vertical = (e.x == p.x), horizontal = (e.y == p.y);
    if (vertical == horizontal) return;                                          // not a straight last run
    double dx = (double)((e.x > p.x) - (e.x < p.x)) * 0.1, dy = (double)((e.y > p.y) - (e.y < p.y)) * 0.1;
    CornerStitch* metal = nullptr;                                               // the metal just beyond the end point
    for (double side : {0.1, -0.1}) {                                            // the end may sit exactly on a tile edge: look to both sides
        CornerStitch* t = findTileContaining(realRoot, e.x + dx + (vertical ? side : 0), e.y + dy + (vertical ? 0 : side));
        if (t && !t->isSpace() && t->getNet() == srcRef->getNet() && t->getAttr() == srcRef->getAttr()) { metal = t; break; }
    }
    if (!metal) return;
    long lo = W / 2, hi = W - lo;
    long from = vertical ? metal->getllx() + lo : metal->getlly() + lo;
    long to   = vertical ? metal->geturx() - hi : metal->getury() - hi;
    long now  = vertical ? e.x : e.y;
    if (from > to || (now >= from && now <= to)) return;
    long target = max(from, min(to, now));
    Point e2 = e, p2 = p;
    if (vertical) { e2.x = p2.x = target; } else { e2.y = p2.y = target; }
    // only the new bits need checking: the run up to the metal, and the few cells the neighbouring run grows by
    if (!lineIsFree(bloatedRoot, srcRef, p2, e2) || !lineIsFree(bloatedRoot, srcRef, p, p2)) return;
    path[ie] = e2; path[ip] = p2;
    path = tidyPolyline(path);
}

// A wire that runs along beside its own metal and stops at the metal's corner can hang one unit past it, leaving a thin
// "ear" (INVX8: the wire joins the gap between two gate stubs but starts 1 left of them; ginvx5: the wire runs under two stubs and
// starts 1 left of the first). If same-net metal beside the last run (on one side or both) begins/ends inside the wire's end, pull the end back so the wire stops exactly at the metal's edge.
// Shortening a wire never needs a space check.
// How you'd explain it: "stop the wire where the stub stops, do not poke out past it."
inline void trimOverhangAtEnd(vector<Point>& path, bool atEnd, CornerStitch* realRoot, CornerStitch* srcRef, long W) {
    int n = (int)path.size();
    if (n < 2) return;
    int ie = atEnd ? n - 1 : 0, ip = atEnd ? n - 2 : 1;
    Point e = path[ie], p = path[ip];
    const bool horizontal = (e.y == p.y && e.x != p.x), vertical = (e.x == p.x && e.y != p.y);
    if (horizontal == vertical) return;
    const long lo = W / 2, hi = W - lo;
    const long dir = horizontal ? (e.x > p.x ? 1 : -1) : (e.y > p.y ? 1 : -1);          // which way the run points at its end
    long limit = dir > 0 ? LONG_MAX : LONG_MIN;                                         // how far the wire may reach (the metal beside it)
    bool found = false;
    for (double side : {-(lo + 0.1), hi + 0.1}) {                                       // the metal on each side of the run
        CornerStitch* t = findTileContaining(realRoot, e.x + (horizontal ? 0.0 : side), e.y + (horizontal ? side : 0));
        if (!t || t->isSpace() || t->getNet() != srcRef->getNet() || t->getAttr() != srcRef->getAttr()) continue;  // no own metal on this side
        const long edge = horizontal ? (dir > 0 ? t->geturx() : t->getllx()) : (dir > 0 ? t->getury() : t->getlly());
        limit = dir > 0 ? min(limit, edge) : max(limit, edge);
        found = true;
    }
    if (!found) return;
    const long reach = horizontal ? e.x + (dir > 0 ? hi : -lo) : e.y + (dir > 0 ? hi : -lo);   // the wire's outer edge now
    if ((dir > 0 && reach <= limit) || (dir < 0 && reach >= limit)) return;                    // no overhang
    long newEnd = dir > 0 ? limit - hi : limit + lo;
    const long pv = horizontal ? p.x : p.y;
    if ((dir > 0 && newEnd < pv) || (dir < 0 && newEnd > pv)) return;                          // would shorten the run to nothing
    if (horizontal) path[ie].x = newEnd; else path[ie].y = newEnd;
}

// A wire often starts with a one-step jog inside its own stub: it starts on the stub's middle, steps sideways, then runs
// off along the stub's axis. When the sideways step leaves the wire hanging half off the stub, the part that hangs off
// is a thin ear (poly over the diffusion edge beside a gate, var__one__bit_3f_4__mx pin wt). Fix: drop the jog and start the
// wire where it just leaves the stub, so it only touches the stub's end.
// How you'd explain it: "do not step sideways inside the stub, start where the stub ends."
inline void cutJogOffStub(vector<Point>& path, bool atEnd, CornerStitch* realRoot, CornerStitch* srcRef, long W) {
    int n = (int)path.size();
    if (n < 3 || srcRef->getAttr() != L_POLY) return;                                 // poly only: on li/met1 the thin overlap breaks the width rule
    if (atEnd) reverse(path.begin(), path.end());
    auto undo = [&]() { if (atEnd) reverse(path.begin(), path.end()); };
    Point e = path[0], p = path[1], q = path[2];
    const bool jogH = (e.y == p.y && e.x != p.x && p.x == q.x && p.y != q.y);          // step sideways, then along y
    const bool jogV = (e.x == p.x && e.y != p.y && p.y == q.y && p.x != q.x);          // step along y, then sideways
    if ((!jogH && !jogV) || (jogH ? llabs(e.x - p.x) : llabs(e.y - p.y)) > W) { undo(); return; }
    CornerStitch* t = nullptr;                                                        // the stub the wire starts on
    for (double dx : {0.1, -0.1}) for (double dy : {0.1, -0.1}) {
        CornerStitch* c = findTileContaining(realRoot, e.x + dx, e.y + dy);
        if (c && !c->isSpace() && c->getNet() == srcRef->getNet() && c->getAttr() == srcRef->getAttr()) { t = c; break; }
        if (t) break;
    }
    if (!t) { undo(); return; }
    const long lo = W / 2, hi = W - lo;
    // across = the direction of the jog, along = the direction the wire then runs
    const long across = jogH ? p.x : p.y, along = jogH ? p.y : p.x;
    const long a0 = jogH ? t->getllx() : t->getlly(), a1 = jogH ? t->geturx() : t->getury();      // stub extent across
    const long l0 = jogH ? t->getlly() : t->getllx(), l1 = jogH ? t->getury() : t->geturx();      // stub extent along
    const long qAlong = jogH ? q.y : q.x;
    if (across - lo >= a0 && across + hi <= a1) { undo(); return; }                  // the wire sits wholly on the stub: nothing hangs off
    if (min(a1, across + hi) - max(a0, across - lo) < 1) { undo(); return; }         // it would not touch the stub at all
    if (along <= l0 || along >= l1) { undo(); return; }                                // the jog is not inside the stub
    const long dir = qAlong > along ? 1 : -1;
    const long newAlong = dir > 0 ? l1 + lo : l0 - hi;                                 // the wire's near edge meets the stub's end
    if ((dir > 0 && newAlong >= qAlong) || (dir < 0 && newAlong <= qAlong)) { undo(); return; }
    Point np = p;
    if (jogH) np.y = newAlong; else np.x = newAlong;
    path.erase(path.begin());
    path[0] = np;
    undo();
}

// Sliding a bent arm onto a pad. A wire often ends like this: it runs along, turns, and after a short jog goes
// into the pad sideways:
//      r ---------- q                 r ---------- q'
//                   |                              |
//                 p-+-- e (pad)         ==>      e'(on the pad)
// The arm q-p can slide sideways onto the pad (so it comes down on the pad instead of running past it and jogging in).
// The two bends of the jog p/e turn into the one bend at q'. The arm lands with its whole width on the pad.
// Only done when the pad is wide enough, the new runs are free, and length + 4 per bend gets smaller.
// How you'd explain it: "come down on the pad, don't run past it and step in."
inline void slideArmOntoPad(vector<Point>& path, bool atEnd, CornerStitch* realRoot, CornerStitch* bloatedRoot,
                            CornerStitch* srcRef, long W) {
    int n = (int)path.size();
    if (n < 4) return;
    if (atEnd) reverse(path.begin(), path.end());                       // work on the start of the path, turn back at the end
    auto undo = [&]() { if (atEnd) reverse(path.begin(), path.end()); };
    Point e = path[0], p = path[1], q = path[2], r = path[3];
    bool jogH = (e.y == p.y && e.x != p.x), armV = (p.x == q.x && p.y != q.y), runH = (q.y == r.y && q.x != r.x);
    bool jogV = (e.x == p.x && e.y != p.y), armH = (p.y == q.y && p.x != q.x), runV = (q.x == r.x && q.y != r.y);
    bool horizontalJog = jogH && armV && runH, verticalJog = jogV && armH && runV;
    if (!horizontalJog && !verticalJog) { undo(); return; }
    long jog = horizontalJog ? llabs(e.x - p.x) : llabs(e.y - p.y);
    if (jog > W + 2) { undo(); return; }                                 // a real run, not a small step
    CornerStitch* metal = nullptr;                                       // the end point may sit exactly on the pad's edge: look all round it
    for (double dx : {0.1, -0.1}) for (double dy : {0.1, -0.1}) {
        CornerStitch* t = findTileContaining(realRoot, e.x + dx, e.y + dy);
        if (t && !t->isSpace() && t->getNet() == srcRef->getNet() && t->getAttr() == srcRef->getAttr()) { metal = t; break; }
        if (metal) break;
    }
    if (!metal) { undo(); return; }
    long lo = W / 2, hi = W - lo;
    // where may the arm sit so its whole width is on the pad? (across the jog direction)
    long from = horizontalJog ? metal->getllx() + lo : metal->getlly() + lo;
    long to   = horizontalJog ? metal->geturx() - hi : metal->getury() - hi;
    if (from > to) { undo(); return; }
    long now = horizontalJog ? p.x : p.y;
    long X = max(from, min(to, horizontalJog ? e.x : e.y));              // nearest legal place to where the pad was entered
    if (X == now) { undo(); return; }
    Point q2 = horizontalJog ? Point{X, q.y} : Point{q.x, X};
    Point e2 = horizontalJog ? Point{X, e.y} : Point{e.x, X};
    // the run r-q must still go the same way, and the wire must not get longer
    long runDirOld = horizontalJog ? (q.x > r.x) - (q.x < r.x) : (q.y > r.y) - (q.y < r.y);
    long runDirNew = horizontalJog ? (q2.x > r.x) - (q2.x < r.x) : (q2.y > r.y) - (q2.y < r.y);
    vector<Point> cand = {e2, q2, r};
    cand.insert(cand.end(), path.begin() + 4, path.end());
    vector<Point> old(path);
    cand = tidyPolyline(cand);
    if (runDirNew != runDirOld || polyLength(cand) + 4 * polyBends(cand) >= polyLength(old) + 4 * polyBends(old) ||
        !lineIsFree(bloatedRoot, srcRef, r, q2) || !lineIsFree(bloatedRoot, srcRef, q2, e2)) { undo(); return; }
    path = cand;
    undo();
}

// Sliding a port along its pad. A wire may leave a pad anywhere along the pad's edge, but the search starts it from
// one fixed port (usually the middle). If the wire then steps over to another height straight away, the first step
// and the jog are only there because of where the port happened to be:
//        port --1--+                 port ------------------ ...
//                  |4        ==>
//                  +------- ...
// Here the port slides along the edge to the height of the long run, when the pad's edge reaches that far and the short
// piece in between is free. A Z with a jog turns into a straight line.
// How you'd explain it: "leave the pad at the height where the wire is going, not at the middle of the pad."
inline void slidePortToStraighten(vector<Point>& path, bool atEnd, CornerStitch* realRoot, CornerStitch* bloatedRoot,
                                  CornerStitch* srcRef, long W) {
    int n = (int)path.size();
    if (n < 4) return;
    int ie = atEnd ? n - 1 : 0, ip = atEnd ? n - 2 : 1, iq = atEnd ? n - 3 : 2, ir = atEnd ? n - 4 : 3;
    Point e = path[ie], p = path[ip], q = path[iq], r = path[ir];
    bool endHorizontal = (e.y == p.y), endVertical = (e.x == p.x);
    if (endHorizontal == endVertical) return;
    // p->q must turn (perpendicular to the end leg) and q->r must carry on in the original direction.
    bool turns = endHorizontal ? (p.x == q.x && p.y != q.y) : (p.y == q.y && p.x != q.x);
    bool carriesOn = endHorizontal ? (q.y == r.y && (long)((r.x > q.x) - (r.x < q.x)) == (long)((p.x > e.x) - (p.x < e.x)))
                                   : (q.x == r.x && (long)((r.y > q.y) - (r.y < q.y)) == (long)((p.y > e.y) - (p.y < e.y)));
    if (!turns || !carriesOn) return;
    double dx = (double)((e.x > p.x) - (e.x < p.x)) * 0.1, dy = (double)((e.y > p.y) - (e.y < p.y)) * 0.1;
    CornerStitch* metal = nullptr;
    for (double side : {0.1, -0.1}) {
        CornerStitch* t = findTileContaining(realRoot, e.x + dx + (endHorizontal ? 0 : side), e.y + dy + (endHorizontal ? side : 0));
        if (t && !t->isSpace() && t->getNet() == srcRef->getNet() && t->getAttr() == srcRef->getAttr()) { metal = t; break; }
    }
    if (!metal) return;
    long lo = W / 2, hi = W - lo;
    long from = endHorizontal ? metal->getlly() + lo : metal->getllx() + lo;      // where the wire centre may sit along this edge
    long to   = endHorizontal ? metal->getury() - hi : metal->geturx() - hi;
    long target = endHorizontal ? q.y : q.x;
    if (target < from || target > to) return;                                     // the pad's edge does not reach that far
    Point e2 = e; if (endHorizontal) e2.y = target; else e2.x = target;
    if (!lineIsFree(bloatedRoot, srcRef, e2, q)) return;
    path[ie] = e2;
    path.erase(path.begin() + ip);                                                // p is gone: e2 -> q -> r is now one straight run
    path = tidyPolyline(path);
}

// A wire leaves a wide stub from its middle (the fixed port), goes out, then turns back along the stub's own edge:
//      +--------stub--------+            +--------stub--------+
//      |  port              |   ==>      |                port|
//      +----+---------------+            +--------------------+---- ...
//           |   (pocket)                                      |
//           +------------------- ...                          +--- ...
// The pocket between the stub, the leg and the run gets filled by the cleanup, and the result is a fat block of poly.
// Here the port slides along the edge towards where the run is heading, as far as the stub reaches (the free check is
// the same as for the Z case above). Needs three points: the end, the corner and the run.
// How you'd explain it: "leave the stub from the end that faces the run, so the wire does not double back over the stub."
inline void slidePortTowardsRun(vector<Point>& path, bool atEnd, CornerStitch* realRoot, CornerStitch* bloatedRoot,
                                CornerStitch* srcRef, long W) {
    int n = (int)path.size();
    if (n < 3) return;
    int ie = atEnd ? n - 1 : 0, ip = atEnd ? n - 2 : 1, iq = atEnd ? n - 3 : 2;
    Point e = path[ie], p = path[ip], q = path[iq];
    const bool endHorizontal = (e.y == p.y && e.x != p.x), endVertical = (e.x == p.x && e.y != p.y);
    if (endHorizontal == endVertical) return;
    const bool turns = endHorizontal ? (p.x == q.x && p.y != q.y) : (p.y == q.y && p.x != q.x);
    if (!turns) return;
    double dx = (double)((e.x > p.x) - (e.x < p.x)) * 0.1, dy = (double)((e.y > p.y) - (e.y < p.y)) * 0.1;
    CornerStitch* metal = nullptr;
    for (double side : {0.1, -0.1}) {
        CornerStitch* t = findTileContaining(realRoot, e.x + dx + (endHorizontal ? 0 : side), e.y + dy + (endHorizontal ? side : 0));
        if (t && !t->isSpace() && t->getNet() == srcRef->getNet() && t->getAttr() == srcRef->getAttr()) { metal = t; break; }
    }
    if (!metal) return;
    const long lo = W / 2, hi = W - lo;
    // across the leg: the run q->(beyond) heads along the edge; its direction is given by where the path goes next (q's neighbour), else by q itself
    const long here = endHorizontal ? e.y : e.x;                                    // the port's position along the edge now
    const long wanted = endHorizontal ? q.y : q.x;                                  // where the run is (along the same axis)
    const long from = endHorizontal ? metal->getlly() + lo : metal->getllx() + lo;
    const long to   = endHorizontal ? metal->getury() - hi : metal->geturx() - hi;
    long target = max(from, min(to, wanted));
    if (target == here) return;
    if ((target > here) != (wanted > here)) return;                                 // only ever towards the run
    Point e2 = e, p2 = p;
    if (endHorizontal) { e2.y = target; p2.y = target; } else { e2.x = target; p2.x = target; }
    if (!lineIsFree(bloatedRoot, srcRef, e2, p2) || !lineIsFree(bloatedRoot, srcRef, p2, q)) return;
    path[ie] = e2; path[ip] = p2;
    path = tidyPolyline(path);
}

// ---------------------------------------------------------------------------------------------
// Look-ahead search: two fronts (one from each port) take turns. A front does not just pick the next tile that
// looks closest to the other end. It looks `depth` moves ahead, scores every way of making those moves
// (cost so far + bend prices + distance still to go from the last tile), and commits only the FIRST move of the
// best one. depth 1 = the old greedy walk, depth large = searches everything (like searchPath).
// A front that has no move left backs up one tile and never tries that tile again.

struct FNode { CornerStitch* tile; int dir; Point enter; long g; };

struct Front {
    vector<FNode> path;                      // committed tiles, start first
    unordered_set<CornerStitch*> dead;       // backed out of: never again
    unordered_set<CornerStitch*> onPath;
    CornerStitch* origin = nullptr;          // this port's shape on the bloated plane
    int firstNormal = -1;
    bool exhausted = false;                  // really boxed in (not just out of steps)
    bool restarted = false;                  // the wire now starts from other metal of the net
    long steps = 0;

    void start(CornerStitch* tile, Point p, CornerStitch* org, int normal) {
        path = {{tile, 4, p, 0}}; onPath = {tile}; origin = org; firstNormal = normal;
    }
    const FNode& top() const { return path.back(); }
    void restartAt(const FNode& n) { path = {{n.tile, 4, n.enter, 0}}; onPath = {n.tile}; firstNormal = -1; restarted = true; }
    unordered_set<CornerStitch*> reachedTiles() const {
        unordered_set<CornerStitch*> s(dead);
        for (auto& n : path) s.insert(n.tile);
        return s;
    }
};

struct LookMove { CornerStitch* tile; int dir; Point enter; long g; };

struct LookBest {
    bool have = false;
    long score = 0; int bends = 0;
    vector<LookMove> seq;                    // the best sequence of moves found
};

// Depth-first over all move sequences of length <= depth from `tile`; remembers the best whole sequence.
inline void lookDfs(const Front& f, const SearchTask& task, Point target, CornerStitch* tile, int dir, Point at, long g,
                    int bends, int remaining, vector<LookMove>& cur, bool atStart, LookBest& best, long& budget) {
    if (budget <= 0) return;
    const pair<vector<CornerStitch*>, int> moves[4] = {
        {rightNeighbors(tile), RIGHT}, {topNeighbors(tile), UP}, {leftNeighbors(tile), LEFT}, {bottomNeighbors(tile), DOWN}};
    for (const auto& [nbrs, d] : moves) {
        if (atStart && f.firstNormal != -1 && d != f.firstNormal) continue;
        for (CornerStitch* n : nbrs) {
            if (!n || --budget <= 0) { if (budget <= 0) return; continue; }
            if (!wireMayEnter(n, task.srcRef) || f.dead.count(n) || f.onPath.count(n)) continue;
            bool repeated = false;
            for (const LookMove& m : cur) if (m.tile == n) { repeated = true; break; }
            if (repeated) continue;
            Point enter = findClosestPoint(n, at);
            long ng = g + llabs(enter.x - at.x) + llabs(enter.y - at.y);
            int nb = bends + ((dir != 4 && d != dir) ? 1 : 0);
            cur.push_back({n, d, enter, ng});
            bool arrived = n->containsPointAllEdges(target.x, target.y);
            if (remaining == 1 || arrived) {
                long score = ng + task.bendCost * nb + llabs(enter.x - target.x) + llabs(enter.y - target.y);
                if (!best.have || score < best.score || (score == best.score && nb < best.bends)) {
                    best.have = true; best.score = score; best.bends = nb; best.seq = cur;
                }
            } else {
                lookDfs(f, task, target, n, d, enter, ng, nb, remaining - 1, cur, false, best, budget);
            }
            cur.pop_back();
        }
    }
}

// Take the chosen move: step onto the tile. Returns true if the wire now restarts from other metal of the net.
inline bool commitMove(Front& f, const SearchTask& task, const LookMove& m) {
    f.path.push_back({m.tile, m.dir, m.enter, m.g});
    f.onPath.insert(m.tile);
    CornerStitch* t = m.tile;     // metal of our own net joined to this port's shape: the wire may start from there instead
    if (!t->isSpace() && !t->isBloat() && t->getNet() == task.srcRef->getNet() && t->getAttr() == task.srcRef->getAttr() &&
        electricallyAdjacent(t, f.origin)) { f.restartAt(f.top()); return true; }
    return false;
}

// One decision of one front: look `depth` moves ahead, then commit the first `commit` moves of the best sequence.
// Returns false only when the front can do nothing more (boxed in).
inline bool frontStep(Front& f, const SearchTask& task, Point target, int depth, int commit) {
    for (int guard = 0; guard < 4000; ++guard) {
        if (++f.steps > 3000) return false;
        const FNode cur = f.top();
        LookBest best;
        vector<LookMove> seq;
        long budget = 40000;
        lookDfs(f, task, target, cur.tile, cur.dir, cur.enter, cur.g, 0, depth, seq, f.path.size() == 1, best, budget);
        if (best.have) {
            size_t n = min((size_t)commit, best.seq.size());
            for (size_t i = 0; i < n; ++i) {
                if (commitMove(f, task, best.seq[i])) break;                                  // restarted: the rest of the plan no longer applies
                if (best.seq[i].tile->containsPointAllEdges(target.x, target.y)) break;
            }
            return true;
        }
        if (f.path.size() == 1) { f.exhausted = true; return false; }
        f.dead.insert(cur.tile);                      // back up one tile
        f.onPath.erase(cur.tile);
        f.path.pop_back();
    }
    return false;
}

// Pieces for tiles k0..k1-1 of a chain (each piece runs inside one tile, from where we entered it to where we enter the next).
inline void chainPieces(const vector<FNode>& chain, bool horizDefault, vector<vector<Point>>& pieces, vector<unsigned long>& costs) {
    for (size_t i = 0; i + 1 < chain.size(); ++i) {
        bool horiz = inferPreferHorizontal(pieces, horizDefault);
        pieces.push_back(pathInTile(chain[i].tile, chain[i].enter, chain[i + 1].enter, horiz));
        costs.push_back(llabs(chain[i].enter.x - chain[i + 1].enter.x) + llabs(chain[i].enter.y - chain[i + 1].enter.y));
    }
}

// targetMode 0: each front aims at the other front's CURRENT point (a moving target).
//            1: each front aims at the other port's FIXED push-out tip.
// commit: how many moves of the best sequence are taken before looking again (1 = only the first).
inline SearchResult searchLookahead(const SearchTask& taskIn, int depth, int targetMode = 0, int commit = 1) {
    const SearchTask task = withUsableFirstMove(taskIn);
    SearchResult res;
    Front S, D;
    S.start(task.startTile, task.startPoint, task.srcOrigin, task.firstNormal);
    D.start(task.goalTile, task.goalPoint, task.dstOrigin, task.goalNormal);
    bool horizDefault = task.firstNormal == LEFT || task.firstNormal == RIGHT;
    bool dropSrcStub = false, dropDstStub = false;

    auto ownJoined = [&](CornerStitch* t, CornerStitch* origin) {
        return !t->isSpace() && !t->isBloat() && t->getNet() == task.srcRef->getNet() &&
               t->getAttr() == task.srcRef->getAttr() && electricallyAdjacent(t, origin);
    };
    auto finish = [&](int how) {                       // 0 = fronts met, 1 = S reached metal joined to dst, 2 = D reached metal joined to src
        vector<FNode> s = S.path, d = D.path;
        if (how == 0) {
            Point pS = s.back().enter, pD = d.back().enter;
            CornerStitch* joinTile = s.back().tile->containsPointAllEdges(pD.x, pD.y) ? s.back().tile : d.back().tile;
            chainPieces(s, horizDefault, res.pieces, res.costs);
            bool h = inferPreferHorizontal(res.pieces, horizDefault);
            res.pieces.push_back(pathInTile(joinTile, pS, pD, h));
            res.costs.push_back(llabs(pS.x - pD.x) + llabs(pS.y - pD.y));
            vector<vector<Point>> dp; vector<unsigned long> dc;
            chainPieces(d, horizDefault, dp, dc);
            for (int i = (int)dp.size() - 1; i >= 0; --i) { reverse(dp[i].begin(), dp[i].end()); res.pieces.push_back(dp[i]); res.costs.push_back(dc[i]); }
        } else if (how == 1) {
            chainPieces(s, horizDefault, res.pieces, res.costs);
            dropDstStub = true;
        } else {
            vector<vector<Point>> dp; vector<unsigned long> dc;
            chainPieces(d, horizDefault, dp, dc);
            for (int i = (int)dp.size() - 1; i >= 0; --i) { reverse(dp[i].begin(), dp[i].end()); res.pieces.push_back(dp[i]); res.costs.push_back(dc[i]); }
            dropSrcStub = true;
        }
        if (how != 2) dropSrcStub = dropSrcStub || S.restarted;
        if (how != 1) dropDstStub = dropDstStub || D.restarted;
        if (how == 1) dropSrcStub = S.restarted;
        res.found = true;
        res.restarted = dropSrcStub;
        res.endedAtGoalPoint = !dropDstStub;
    };

    for (int round = 0; round < 400; ++round) {
        if (!frontStep(S, task, targetMode == 1 ? task.goalPoint : D.top().enter, depth, commit)) { DBG(D_SEARCH) << "  lookahead: src front stopped (round " << round << ", steps " << S.steps << ", boxed in " << S.exhausted << ")\n"; res.visited.assign(S.reachedTiles().begin(), S.reachedTiles().end()); res.srcBoxedIn = S.exhausted; return res; }
        { const FNode& s = S.top(); const FNode& d = D.top();
          if (s.tile == d.tile || s.tile->containsPointAllEdges(d.enter.x, d.enter.y)) { finish(0); return res; }
          if (s.dir != 4 && ownJoined(s.tile, task.dstOrigin)) { finish(1); return res; } }
        if (!frontStep(D, task, targetMode == 1 ? task.startPoint : S.top().enter, depth, commit)) { DBG(D_SEARCH) << "  lookahead: dst front stopped (round " << round << ", steps " << D.steps << ", boxed in " << D.exhausted << ")\n"; auto r = D.reachedTiles(); res.visited.assign(r.begin(), r.end()); res.dstBoxedIn = D.exhausted; return res; }
        { const FNode& s = S.top(); const FNode& d = D.top();
          if (s.tile == d.tile || d.tile->containsPointAllEdges(s.enter.x, s.enter.y)) { finish(0); return res; }
          if (d.dir != 4 && ownJoined(d.tile, task.srcOrigin)) { finish(2); return res; } }
    }
    DBG(D_SEARCH) << "  lookahead: gave up after 400 rounds\n";
    return res;
}

// ---------------------------------------------------------------------------------------------
// Edge-interval search. The plain search (searchPath) lets a wire enter a tile at one point only: the point
// nearest to where it left the last tile. That is why it makes staircases. Here the wire may cross into a
// neighbour at several places along the shared edge: straight ahead, lined up with the target, or at either end
// of the edge. The state is (tile, entry point, orientation of the last wire segment), and a bend is counted
// when the wire really turns, so the bend price means what it says.

enum Orient { O_NONE = 0, O_H = 1, O_V = 2 };

struct Legs {                       // how to get from p to q when the last leg must run along `last`
    long length = 0; int bends = 0; int finalOrient = O_NONE;
    bool hasCorner = false; Point corner{0, 0};
};

inline Legs connectLegs(Point p, int orient, Point q, int last) {
    Legs r;
    long dx = llabs(q.x - p.x), dy = llabs(q.y - p.y);
    r.length = dx + dy;
    int perp = last == O_H ? O_V : O_H;
    long Lc = last == O_H ? dx : dy, Lp = last == O_H ? dy : dx;
    if (Lc == 0 && Lp == 0) { r.finalOrient = orient; return r; }
    if (Lp == 0) { r.bends = (orient != O_NONE && orient != last); r.finalOrient = last; return r; }
    if (Lc == 0) { r.bends = (orient != O_NONE && orient != perp); r.finalOrient = perp; return r; }
    r.hasCorner = true;
    r.corner = last == O_H ? Point{p.x, q.y} : Point{q.x, p.y};      // first the leg across, then the leg that enters
    r.bends = (orient != O_NONE && orient != perp) + 1;
    r.finalOrient = last;
    return r;
}

inline SearchResult searchIntervalOnce(const SearchTask& task, const set<CornerStitch*>& restartedAt,
                                       CornerStitch*& restartTile, Point& restartPoint, int& restartOrient) {
    SearchResult res;
    using Key = tuple<CornerStitch*, long, long, int>;
    struct Info { long g; Key prev; bool hasPrev; bool hasCorner; Point corner; bool done; };
    map<Key, Info> info;
    using QItem = tuple<long, long, long, Key>;                          // f, g, order found, key (ties: first found, not lowest address)
    priority_queue<QItem, vector<QItem>, greater<QItem>> open;
    long found = 0;
    auto h = [&](Point p) { return llabs(p.x - task.goalPoint.x) + llabs(p.y - task.goalPoint.y); };
    int goalOrient = (task.goalNormal == LEFT || task.goalNormal == RIGHT) ? O_H : O_V;
    int startOrient = task.firstNormal == -1 ? O_NONE : ((task.firstNormal == LEFT || task.firstNormal == RIGHT) ? O_H : O_V);
    if (restartOrient != -2) startOrient = restartOrient;

    Key startKey{task.startTile, task.startPoint.x, task.startPoint.y, startOrient};
    info[startKey] = {0, startKey, false, false, {0, 0}, false};
    open.push({h(task.startPoint), 0, found++, startKey});
    unordered_set<CornerStitch*> seen;
    long expansions = 0;

    // terminal "node": reached the end; stored under a key with orient 9
    Key endKey{nullptr, 0, 0, 9};
    long endG = LONG_MAX; Key endFrom = startKey; Legs endLegs; bool endAtPoint = false;

    while (!open.empty()) {
        auto [f, g, order, key] = open.top(); open.pop();
        if (f >= endG) break;                                    // nothing left can beat the best end found
        Info& cur = info[key];
        if (cur.done || g > cur.g) continue;
        cur.done = true;
        if (++expansions > 150000) { res.exhausted = false; break; }
        CornerStitch* tile = get<0>(key);
        Point p{get<1>(key), get<2>(key)};
        int orient = get<3>(key);
        seen.insert(tile);
        bool isStart = (key == startKey);

        if (!isStart && !restartedAt.count(tile) && !tile->isSpace() && !tile->isBloat() &&
            tile->getNet() == task.srcRef->getNet() && tile->getAttr() == task.srcRef->getAttr() &&
            electricallyAdjacent(tile, task.srcOrigin)) {
            restartTile = tile; restartPoint = p; restartOrient = orient; return res;
        }
        // end 1: this tile holds the goal point
        if (tile == task.goalTile || tile->containsPointAllEdges(task.goalPoint.x, task.goalPoint.y)) {
            Legs l = connectLegs(p, orient, task.goalPoint, goalOrient);
            long tot = g + l.length + task.bendCost * l.bends;
            if (tot < endG) { endG = tot; endFrom = key; endLegs = l; endAtPoint = true; }
        }
        // end 2: metal of our net that is already joined to the target
        if (!isStart && !tile->isSpace() && !tile->isBloat() && tile->getNet() == task.srcRef->getNet() &&
            tile->getAttr() == task.srcRef->getAttr() && electricallyAdjacent(tile, task.dstOrigin)) {
            if (g < endG) { endG = g; endFrom = key; endLegs = Legs(); endAtPoint = false; }
        }

        const pair<vector<CornerStitch*>, int> moves[4] = {
            {rightNeighbors(tile), RIGHT}, {topNeighbors(tile), UP}, {leftNeighbors(tile), LEFT}, {bottomNeighbors(tile), DOWN}};
        for (const auto& [nbrs, d] : moves) {
            if (isStart && task.firstNormal != -1 && d != task.firstNormal) continue;
            bool horizontalMove = (d == LEFT || d == RIGHT);
            int crossOrient = horizontalMove ? O_H : O_V;
            for (CornerStitch* n : nbrs) {
                if (!n || !wireMayEnter(n, task.srcRef)) continue;
                // the shared edge, as a range of cells along it
                long lo, hi, fixedCoord;
                if (horizontalMove) {
                    lo = max(tile->getlly(), n->getlly()); hi = min(tile->getury(), n->getury()) - 1;
                    fixedCoord = d == RIGHT ? n->getllx() : n->geturx() - 1;
                } else {
                    lo = max(tile->getllx(), n->getllx()); hi = min(tile->geturx(), n->geturx()) - 1;
                    fixedCoord = d == UP ? n->getlly() : n->getury() - 1;
                }
                if (hi < lo) continue;
                long along[4] = {horizontalMove ? p.y : p.x, horizontalMove ? task.goalPoint.y : task.goalPoint.x, lo, hi};
                set<long> tried;
                const long FAR = 1000000;                 // the plane's outer tiles run to "infinity": ignore their far ends
                for (int idx = 0; idx < 4; ++idx) {
                    long a = along[idx];
                    if (idx >= 2 && (a > FAR || a < -FAR)) continue;
                    a = min(max(a, lo), hi);
                    if (!tried.insert(a).second) continue;
                    Point q = horizontalMove ? Point{fixedCoord, a} : Point{a, fixedCoord};
                    Legs l = connectLegs(p, orient, q, crossOrient);
                    long ng = g + l.length + task.bendCost * l.bends;
                    Key nk{n, q.x, q.y, l.finalOrient};
                    auto it = info.find(nk);
                    if (it != info.end() && it->second.g <= ng) continue;
                    info[nk] = {ng, key, true, l.hasCorner, l.corner, false};
                    open.push({ng + h(q), ng, found++, nk});
                }
            }
        }
    }
    res.visited.assign(seen.begin(), seen.end());
    if (endG == LONG_MAX) return res;

    // walk back: list of (key) from start to the end state
    vector<Key> chain;
    for (Key k = endFrom;; k = info[k].prev) { chain.push_back(k); if (!info[k].hasPrev) break; }
    reverse(chain.begin(), chain.end());
    for (size_t i = 1; i < chain.size(); ++i) {
        const Info& in = info[chain[i]];
        Point a{get<1>(chain[i-1]), get<2>(chain[i-1])}, b{get<1>(chain[i]), get<2>(chain[i])};
        vector<Point> piece{a};
        if (in.hasCorner) piece.push_back(in.corner);
        piece.push_back(b);
        res.pieces.push_back(piece);
        res.costs.push_back(llabs(a.x - b.x) + llabs(a.y - b.y));
    }
    if (endAtPoint) {
        Point a{get<1>(endFrom), get<2>(endFrom)};
        vector<Point> piece{a};
        if (endLegs.hasCorner) piece.push_back(endLegs.corner);
        piece.push_back(task.goalPoint);
        res.pieces.push_back(piece);
        res.costs.push_back(endLegs.length);
    }
    res.found = true;
    res.endedAtGoalPoint = endAtPoint;
    return res;
}

inline SearchResult searchIntervalPath(const SearchTask& first) {
    SearchTask task = withUsableFirstMove(first);
    set<CornerStitch*> restartedAt;
    bool wasRestarted = false;
    int restartOrient = -2;
    vector<CornerStitch*> allVisited;
    for (int attempt = 0; attempt < 30; ++attempt) {
        CornerStitch* restartTile = nullptr; Point restartPoint{0, 0};
        SearchResult r = searchIntervalOnce(task, restartedAt, restartTile, restartPoint, restartOrient);
        r.visited.insert(r.visited.end(), allVisited.begin(), allVisited.end());
        if (!restartTile) { r.restarted = wasRestarted; return r; }
        allVisited = r.visited;
        restartedAt.insert(restartTile);
        task.startTile = restartTile; task.startPoint = restartPoint; task.firstNormal = -1;
        wasRestarted = true;
    }
    return SearchResult();
}
