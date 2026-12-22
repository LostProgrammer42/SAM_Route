// Boundary.hpp
// The cell outline. A routed cell must stay inside the `bbox` line of the unrouted cell (ACT needs the outline to stay
// the same), so no wire or pad may be placed outside it. Without this the router happily ran wires round the outside of
// the cell (11 units below it in XNOR2X1), walling in the pads inside.
//
// How it is done: in the BLOATED planes (the ones the searches and the via-site finders look at) a frame of "keep out"
// tiles is laid round the outline, once the shapes are in. A wire's centre line may run along the inner edge of the frame,
// so the frame's inner edge is `inset` inside the outline: with a centre line at least 3 from the outline a 3 wide wire
// has 2 to spare on one side and 1 on the other.
// How you'd explain it: "a wall round the cell that the wire centres may not cross."
#pragma once
#include "Layers.hpp"
#include "Corner_Stitch.hpp"
using namespace std;

inline bool inputHasBBox = false;                       // the unrouted cell has a `bbox x0 y0 x1 y1` line
inline long inputBBox[4] = {0, 0, 0, 0};

inline bool boundaryOn = false;                         // is there a wall at all
inline long boundaryBox[4] = {0, 0, 0, 0};              // the outline: x0 y0 x1 y1
inline long boundaryInset() { static const long v = getenv("SAM_BOUNDARY_INSET") ? atol(getenv("SAM_BOUNDARY_INSET")) : 3; return v; }

// Decide the outline once the unrouted cell is loaded. With a bbox line that is the outline; without one it is the box
// around all shapes, grown by `grow` (SAM_BOUNDARY_GROW, default 4). Off by default, SAM_BOUNDARY=1 turns it on (see Changes/Batch_25.md for why).
inline void setCellBoundary(long shapeMinX, long shapeMinY, long shapeMaxX, long shapeMaxY) {
    if (!getenv("SAM_BOUNDARY")) { boundaryOn = false; return; }      // experimental: off unless SAM_BOUNDARY=1
    boundaryOn = true;
    if (inputHasBBox) { copy(inputBBox, inputBBox + 4, boundaryBox); return; }
    static const long grow = getenv("SAM_BOUNDARY_GROW") ? atol(getenv("SAM_BOUNDARY_GROW")) : 4;
    boundaryBox[0] = shapeMinX - grow; boundaryBox[1] = shapeMinY - grow;
    boundaryBox[2] = shapeMaxX + grow; boundaryBox[3] = shapeMaxY + grow;
}

// Lay the wall into the empty parts of one bloated plane (shapes that already stand there are left alone).
inline void addBoundaryFrame(CornerStitch* root) {
    if (!boundaryOn || !root) return;
    const long in = boundaryInset(), thick = 4 + max(0L, -boundaryInset());            // the wall is `thick` deep outside the inner edge
    const long x0 = boundaryBox[0] + in, y0 = boundaryBox[1] + in, x1 = boundaryBox[2] - in, y1 = boundaryBox[3] - in;
    const long ox0 = boundaryBox[0] - thick, oy0 = boundaryBox[1] - thick, ox1 = boundaryBox[2] + thick, oy1 = boundaryBox[3] + thick;
    const long rects[4][4] = {{ox0, oy0, x0, oy1}, {x1, oy0, ox1, oy1}, {x0, oy0, x1, y0}, {x0, y1, x1, oy1}};   // left, right, bottom, top
    const unsigned int unnamed = getNetId("#");
    for (const auto& r : rects) {
        long lx = r[0], ly = r[1], w = r[2] - r[0], h = r[3] - r[1];
        if (w <= 0 || h <= 0) continue;
        vector<array<long, 4>> parts;                       // the empty parts of this strip
        for (auto* t : tilesInRect(root, lx, ly, w, h)) {
            if (!t || !t->isSpace()) continue;
            long a = max(t->getllx(), lx), b = max(t->getlly(), ly), c = min(t->geturx(), lx + w), d = min(t->getury(), ly + h);
            if (c > a && d > b) parts.push_back({a, b, c - a, d - b});
        }
        for (auto& p : parts) insertTileRect(root, p[0], p[1], p[2], p[3], L_POLY, unnamed, 2);
    }
    coalesce(root, 20);
}
