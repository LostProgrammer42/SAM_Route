// Boundary.hpp
// The `bbox x0 y0 x1 y1` line of the unrouted cell. A routed cell keeps the same outline (ACT needs it), so the loader
// remembers it here; the output writer shifts it with the cell and Power.hpp keeps the supply pads inside it.
// (An experiment that walled the router in with this box made routing worse and was removed, see Changes/Batch_25.md.)
#pragma once

inline bool inputHasBBox = false;                       // the unrouted cell has a `bbox x0 y0 x1 y1` line
inline long inputBBox[4] = {0, 0, 0, 0};
