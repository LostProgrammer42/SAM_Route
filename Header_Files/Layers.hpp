// Layers.hpp
// Layer IDs, layer-name lookups, per-layer rule values, and the net-name <-> net-ID registry.
// Depends on nothing else in the project.
#pragma once
#include <bits/stdc++.h>
#include "Debug.hpp"
#include "Rules.hpp"

// ---------------- Layer IDs ("attr" stored in each tile) ----------------
// Must fit in 6 bits (CornerStitch::attr). L_NONE = 0 means "no layer".
enum LayerType {
    L_NONE = 0,
    L_NDIFF,
    L_PDIFF,
    L_NTRANS,
    L_PTRANS,
    L_POLY,
    L_LI,
    L_M1,
    L_M2,
    L_POLYCON,
    L_LIBRDRCON,
    L_MCON,

    // Debug-only markers. Tagging a tile with one of these makes the visualizer
    // highlight it as a left/right/top/bottom stitch neighbour. Not used by the router.
    L_PTR_LEFT   = 50,
    L_PTR_RIGHT  = 51,
    L_PTR_TOP    = 52,
    L_PTR_BOTTOM = 53
};

// Plane index of each layer. Plane 0: diffusion/transistors/poly, 1: li, 2: m1.
// Returns -1 for unknown names.
inline int layerNameToPlane(const std::string& layer) {
    if (layer == "ndiff" || layer == "pdiff" || layer == "ndiffusion" || layer == "pdiffusion" ||
        layer == "ntransistor" || layer == "ptransistor")
        return 0; // diffusion, transistors

    if (layer == "polysilicon")
        return 0; // poly

    if (layer == "li")
        return 1; // local interconnect

    if (layer == "m1" || layer == "mcon")
        return 2; // metal1

    if (layer == "m2")
        return 3; // metal2 (no plane is allocated for this yet)

    if (layer == "polycon")
        return 0;
    if (layer == "librdrcon")
        return 1;

    return -1;
}

inline unsigned int layerNameToAttr(const std::string& layer) {
    if (layer == "ndiff" || layer == "ndiffusion") return L_NDIFF;
    if (layer == "pdiff" || layer == "pdiffusion") return L_PDIFF;
    if (layer == "ntransistor")  return L_NTRANS;
    if (layer == "ptransistor")  return L_PTRANS;
    if (layer == "polysilicon")  return L_POLY;
    if (layer == "li")           return L_LI;
    if (layer == "m1")           return L_M1;
    if (layer == "m2")           return L_M2;
    if (layer == "polycon")      return L_POLYCON;
    if (layer == "librdrcon")    return L_LIBRDRCON;
    if (layer == "mcon")         return L_MCON;

    return L_NONE;
}

inline std::string attrToLayerName(unsigned int attr) {
    switch (attr) {
        case L_NDIFF:       return "ndiff";
        case L_PDIFF:       return "pdiff";
        case L_NTRANS:      return "ntransistor";
        case L_PTRANS:      return "ptransistor";
        case L_POLY:        return "polysilicon";
        case L_LI:          return "li";
        case L_M1:          return "m1";
        case L_M2:          return "m2";
        case L_POLYCON:     return "polycon";
        case L_LIBRDRCON:   return "librdrcon";
        case L_MCON:        return "mcon";
        case L_PTR_LEFT:    return "left";
        case L_PTR_RIGHT:   return "right";
        case L_PTR_TOP:     return "top";
        case L_PTR_BOTTOM:  return "bottom";
        default:            return "none";
    }
}

// Clearance (in tile units) to keep around shapes on each layer when bloating.
// A shape is grown by this much before searching, so the wire's centre line stays that far from it.
// For a routed layer it equals  spacing + ceil(wire width / 2): the gap the rule asks for, plus the half
// of the wire that sticks out on the near side. Values are cached by initTech().
inline long cachePolyCutToNdiff = 0, cachePolyCutToPdiff = 0;   // poly contact (cut) to unrelated n / p diffusion, from layout.conf
inline long cacheBloatPoly = 0, cacheBloatLi = 0, cacheBloatM1 = 0, cacheBloatDiff = 0;
inline unsigned long layerBloat(const std::string& layer) {
    if (layer == "ndiff" || layer == "pdiff" || layer == "ndiffusion" || layer == "pdiffusion") return cacheBloatDiff;
    if (layer == "ntransistor" || layer == "ptransistor") return 0;   // the gate is flanked by diffusion and its own poly, which are bloated
    if (layer == "polysilicon") return cacheBloatPoly;
    if (layer == "li") return cacheBloatLi;
    if (layer == "m1") return cacheBloatM1;
    if (layer == "m2") return 0;
    return 0;
}

// ---------------- Technology rules (loaded once at startup) ----------------
// techRules holds everything read from layout.conf. The router asks for numbers through the small
// functions below (routeWidth, viaRule), which read a cache filled by initTech().
inline Rules techRules;

// Which ACT metal plays which role in the router (by LEF name). In sky130l the router's "li" plane is
// LEF li and its "m1" plane is LEF met1. A new PDK without li changes these two names.
inline std::string roleLiLef = "li", roleM1Lef = "met1";

inline long cacheWidthLi = 0, cacheWidthPoly = 0, cacheWidthM1 = 0;   // wire widths, filled by initTech()

// A wire of odd width W is drawn from c - W/2 to c - W/2 + W around its centre line c (integer division), so it
// reaches one unit further on its high side (right / top). An obstacle therefore needs one unit LESS bloat on its
// right and top (a wire passing there sticks out only W/2 on that side) than on its left and bottom.
// layerBloat is the bigger value; this is the one for right and top. With an even width both are the same.
inline unsigned long layerBloatHigh(const std::string& layer) {
    unsigned long b = layerBloat(layer);
    long w = (layer == "polysilicon") ? cacheWidthPoly : (layer == "li") ? cacheWidthLi : (layer == "m1") ? cacheWidthM1 : 0;
    return (w % 2 != 0 && b > 0) ? b - 1 : b;
}


// Wire width used when the router inserts a path segment on this layer.
// Anything that is not li or poly gets the met1 width (this is what the old constant 2 did).
inline unsigned long routeWidth(unsigned int attr) {
    if (attr == L_LI)   return cacheWidthLi;
    if (attr == L_POLY) return cacheWidthPoly;
    return cacheWidthM1;
}

// ---------------- Nets ----------------
// Net 0 is reserved for "no net" ("#" in .rect files). IDs must fit in 6 bits (max 63).
constexpr unsigned int NET_NONE = 0;

inline std::unordered_map<std::string, std::string> ioMap;     // net name -> "rect"/"inrect"/"outrect"
// The nets the input marks as ports of the cell (`inrect` / `outrect` lines): they must be reachable from outside the cell.
// The marker boxes themselves are not routed (ACT puts them near the top and bottom edge only as placeholders).
struct PortHint { std::string kind; long x0, y0, x1, y1; };      // kind: "inrect" or "outrect"
inline std::unordered_map<std::string, PortHint> portHints;      // net name -> hint (the last one wins)
inline std::unordered_map<std::string, unsigned int> netMap;    // net name -> id
inline std::vector<std::string> netList = {"#"};                // id -> net name
inline unsigned int nextNetId = 1;

// Returns the id for a net name, creating a new id the first time a name is seen.
inline unsigned int getNetId(const std::string& net) {
    if (net == "#") return NET_NONE;
    if (netMap.count(net)) return netMap[net];
    netMap[net] = nextNetId;
    netList.push_back(net);
    return nextNetId++;
}

// ---------------- Stuff for Contacts and via stacks ----------------
inline bool isContactAttr(unsigned int a) {
    return a == L_POLYCON || a == L_LIBRDRCON || a == L_MCON;
}

// The contact tile that sits on a given conductor layer (L_NONE if the layer has none).
inline unsigned int contactAttrOf(unsigned int layerAttr) {
    switch (layerAttr) {
        case L_POLY: return L_POLYCON;
        case L_LI:   return L_LIBRDRCON;
        case L_M1:   return L_MCON;
        default:     return L_NONE;
    }
}

// Plane index of a tile attr (-1 for markers/unknown).
inline int attrToPlane(unsigned int attr) {
    return layerNameToPlane(attrToLayerName(attr));
}

// Which metal is the main routing layer. The other one is the escape layer: a net hops onto it (two vias)
// only when the main layer is blocked or the detour is long. li first (default) keeps met1 free for the routers
// that run above the cells; SAM_MET1_FIRST=1 gives the older met1-first behaviour. Set once in main.
inline unsigned int mainMetalAttr = L_LI;
inline unsigned int escapeMetalAttr() { return mainMetalAttr == L_LI ? L_M1 : L_LI; }
inline int mainMetalPlane()   { return attrToPlane(mainMetalAttr); }
inline int escapeMetalPlane() { return attrToPlane(escapeMetalAttr()); }
// The metal plane that is not `plane`.
inline int otherMetalPlane(int plane) { return plane == attrToPlane(L_LI) ? attrToPlane(L_M1) : attrToPlane(L_LI); }
inline unsigned int metalAttrOfPlane(int plane) { return plane == attrToPlane(L_LI) ? L_LI : L_M1; }

// Diffusion contacts: where the router put a li pad on a diffusion tile. The output gets a licon cut (ndc / pdc)
// in the middle of each pad (3 x 3 in sky130l; the pad is 3 x 5 so li reaches 1 past the cut on two sides).
// Only li first records them: with met1 first the diffusion contact would also need li and an mcon.
struct DiffusionContact { long x, y, w, h; unsigned int net; bool onNdiff; };
inline vector<DiffusionContact> diffusionContacts;
inline void recordDiffusionContact(long x, long y, long w, long h, unsigned int net, unsigned int diffusionAttr) {
    if (mainMetalAttr == L_LI) diffusionContacts.push_back({x, y, w, h, net, diffusionAttr == L_NDIFF});
}

// Which conductor layers a via connects.
enum ViaStack { VIA_POLY_LI, VIA_LI_M1, VIA_POLY_LI_M1 };

// Bottom to top. Each layer in the stack gets a pad; each pad gets a contact.
inline std::vector<unsigned int> viaLayers(ViaStack s) {
    switch (s) {
        case VIA_POLY_LI:    return {L_POLY, L_LI};
        case VIA_LI_M1:      return {L_LI, L_M1};
        case VIA_POLY_LI_M1: return {L_POLY, L_LI, L_M1};
    }
    return {};
}

inline unsigned int baseLayerAttr(unsigned int a) {   // contact tile counts as the layer it sits on
    if (a == L_POLYCON)   return L_POLY;
    if (a == L_LIBRDRCON) return L_LI;
    if (a == L_MCON)      return L_M1;
    return a;
}

// Pad and contact sizes per stack, derived from the technology rules by initTech().
// The contact is centred in the pad: offset = (pad - contact) / 2.
struct ViaRule {
    long padW, padH;       // pad rectangle on every plane of the stack (the footprint of the whole via)
    long contactSize;      // square contact carved in the middle
    long lowW = 0, lowH = 0;   // the pad on the LOWEST layer of the stack if it is smaller than the footprint (0 = same)
    long topW = 0, topH = 0;   // the same for the TOP layer (the li pad of a poly contact: only the licon's li surround)
    int  layerCount = 2;       // layers in the stack, so the top one can be told apart
    long cutSpacing = 0;       // spacing between two cuts of this stack's (bottom) cut layer
    long offX() const { return (padW - contactSize) / 2; }
    long offY() const { return (padH - contactSize) / 2; }
};

// One pad of a via: lower-left corner and size (centred in the footprint).
struct PadRect { long x, y, w, h; };


// Size of the metal pad that marks a diffusion contact (the source / drain connection) on the main metal.
// li first: the licon plus the li surround from layout.conf (3 wide, 5 tall in sky130l: licon 3, li reaches 1 past it on one axis).
// met1 first: the older 5 x 5 square.
inline long diffPadW = 5, diffPadH = 5;           // the pad in use (set by main from the two pairs below)
inline long diffLiPadW = 5, diffLiPadH = 5;         // li-first pad, filled by initTech()

inline ViaRule viaTable[3];                    // indexed by ViaStack, filled by initTech()
inline ViaRule viaRule(ViaStack s) { return viaTable[s]; }

// The pad this via puts on `layer`, given the footprint's lower-left corner (x,y). Usually the whole footprint;
// the lowest layer may need less (mcon on li: li reaches 0 past the cut, so its pad is only as wide as a li wire,
// which avoids 1-unit "ears" where a wire meets the pad).
inline PadRect padOnLayer(const ViaRule& r, size_t layerIndex, long x, long y) {
    if (layerIndex == 0 && r.lowW != 0)
        return {x + (r.padW - r.lowW) / 2, y + (r.padH - r.lowH) / 2, r.lowW, r.lowH};
    if (layerIndex + 1 == (size_t)r.layerCount && r.topW != 0)
        return {x + (r.padW - r.topW) / 2, y + (r.padH - r.topH) / 2, r.topW, r.topH};
    return {x, y, r.padW, r.padH};
}



// Builds the pad/contact size of one stack. A pad is the contact plus the largest surround any layer
// of the stack needs on every side. (The one-axis "asym" surround of licon is smaller than that
// and does not change the pad.)
inline ViaRule deriveViaRule(const CutRule& bottomCut, const CutRule* upperCut) {
    long sur = std::max(bottomCut.upSurround, bottomCut.dnSurround);
    if (upperCut) sur = std::max(sur, std::max(upperCut->upSurround, upperCut->dnSurround));
    long side = bottomCut.width + 2 * sur;
    return {side, side, bottomCut.width};
}

// ---------------- Layer names in .rect files ----------------
// Files use the names from layout.conf: ACT numbers the metals from the bottom, so for sky130l
// m1 = li, m2 = met1; the cuts are pc / ndc / pdc / mcon / v1. Inside the router the layers keep their
// own names (L_LI, L_M1, ...). These two tables translate at the file boundary; initTech() fills them.
inline std::unordered_map<std::string, unsigned int> fileNameToAttr;
inline std::unordered_map<unsigned int, std::vector<std::string>> attrToFileNames;
inline std::string fileNameLi, fileNameM1;            // e.g. "m1", "m2" (for messages and the CLI)

// Router layer for a name found in a .rect file or on the command line; L_NONE if the router has no
// layer for it (cut layers such as pc or mcon land here too, they are re-created on output).
inline unsigned int fileLayerToAttr(const std::string& name) {
    auto it = fileNameToAttr.find(name);
    return it == fileNameToAttr.end() ? (unsigned int)L_NONE : it->second;
}

// The .rect layers one tile is written as. A contact tile is the conductor it sits in plus its cut, so
// that the shape under the cut is not lost. Empty for markers the router never writes.
inline const std::vector<std::string>& attrToFileLayers(unsigned int attr) {
    static const std::vector<std::string> none;
    auto it = attrToFileNames.find(attr);
    return it == attrToFileNames.end() ? none : it->second;
}

// Loads the technology and fills the caches. Call once, first thing in main.
// layout.conf is required; prs2net.conf is optional but gives directions and cell folders.
// Returns false (and prints why) when something is missing.
inline bool initTech(const std::string& tech = "sky130l", const std::string& confDir = "") {
    if (!confDir.empty() && !std::ifstream(confDir + "/layout.conf")) {
        std::cerr << "Error: no layout.conf in the folder given with -c: " << confDir << "\n";
        return false;
    }
    std::string layoutPath = findConf("layout.conf", tech, confDir);
    if (layoutPath.empty()) {
        std::cerr << "Error: layout.conf not found in -c, the current folder or $ACT_HOME/conf/" << tech << "/\n";
        return false;
    }
    std::string prs2netPath = findConf("prs2net.conf", tech, confDir);
    std::string err;
    if (!techRules.load(layoutPath, prs2netPath, err)) { std::cerr << "Error: " << err << "\n"; return false; }
    if (prs2netPath.empty()) std::cerr << "Warning: prs2net.conf not found, metal directions unknown\n";

    const MetalRule* li = techRules.metalByLef(roleLiLef);
    const MetalRule* m1 = techRules.metalByLef(roleM1Lef);
    const CutRule* polyCut = techRules.viaAbove("polysilicon");                       // licon on poly
    const CutRule* liCut   = li ? techRules.viaAbove("m" + std::to_string(li->index)) : nullptr;   // mcon
    if (!li || !m1 || !polyCut || !liCut) {
        std::cerr << "Error: technology has no '" << roleLiLef << "' / '" << roleM1Lef
                  << "' metal or its contacts (see roleLiLef / roleM1Lef in Layers.hpp)\n";
        return false;
    }
    if (const CutRule* diffCut = techRules.viaAbove("ndiffusion")) {      // licon on diffusion
        diffLiPadW = diffCut->width + 2 * diffCut->upSurround;
        diffLiPadH = diffCut->width + 2 * (diffCut->upSurround + diffCut->upAsym);
        diffLiPadW = std::max(diffLiPadW, li->width);                       // never thinner than a li wire
    }
    cacheWidthLi = li->width;  cacheWidthM1 = m1->width;  cacheWidthPoly = techRules.poly.width;

    // bloat = spacing + ceil(wire width / 2). Diffusion is only an obstacle to poly wires, so it uses the
    // poly-to-diffusion spacing and the poly wire width.
    auto halfUp = [](long w) { return (w + 1) / 2; };
    cacheBloatLi   = li->spacing + halfUp(cacheWidthLi);
    cacheBloatM1   = m1->spacing + halfUp(cacheWidthM1);
    cacheBloatPoly = techRules.poly.spacing + halfUp(cacheWidthPoly);
    cacheBloatDiff = techRules.ndiff.polySpacing + halfUp(cacheWidthPoly);
    cachePolyCutToNdiff = techRules.poly.contactToNdiff;
    cachePolyCutToPdiff = techRules.poly.contactToPdiff;

    viaTable[VIA_POLY_LI]    = deriveViaRule(*polyCut, nullptr);
    viaTable[VIA_LI_M1]      = deriveViaRule(*liCut, nullptr);
    {   // the li pad of an mcon only needs the li surround of that cut (0 in sky130l), but never less than a li wire
        ViaRule& r = viaTable[VIA_LI_M1];
        r.lowW = std::max(liCut->width + 2 * liCut->dnSurround, li->width);
        r.lowH = std::max(liCut->width + 2 * liCut->dnSurround, li->width);
        if (r.lowW >= r.padW && r.lowH >= r.padH) r.lowW = r.lowH = 0;
    }
    viaTable[VIA_POLY_LI_M1] = deriveViaRule(*polyCut, liCut);
    viaTable[VIA_POLY_LI].cutSpacing = polyCut->spacing;  viaTable[VIA_LI_M1].cutSpacing = liCut->spacing;  viaTable[VIA_POLY_LI_M1].cutSpacing = polyCut->spacing;
    viaTable[VIA_POLY_LI].layerCount = 2;  viaTable[VIA_LI_M1].layerCount = 2;  viaTable[VIA_POLY_LI_M1].layerCount = 3;
    {   // li-first: the li on a poly contact needs only the licon's li surround (3 x 5), like a diffusion contact
        ViaRule& r = viaTable[VIA_POLY_LI];
        if (diffLiPadW <= r.padW && diffLiPadH <= r.padH && (diffLiPadW < r.padW || diffLiPadH < r.padH)) { r.topW = diffLiPadW; r.topH = diffLiPadH; }
    }

    // File-name tables (see above).
    fileNameLi = "m" + std::to_string(li->index);
    fileNameM1 = "m" + std::to_string(m1->index);
    const std::string& polyCutName = polyCut->name;                // pc
    const std::string& liCutName   = liCut->name;                  // mcon
    fileNameToAttr.clear();  attrToFileNames.clear();
    auto both = [](unsigned int attr, const std::string& name) { fileNameToAttr[name] = attr; };
    both(L_NDIFF, techRules.ndiffName);   both(L_PDIFF, techRules.pdiffName);
    both(L_NTRANS, techRules.nfetName);   both(L_PTRANS, techRules.pfetName);
    both(L_POLY, "polysilicon");          both(L_LI, fileNameLi);      both(L_M1, fileNameM1);
    fileNameToAttr["ndiff"] = L_NDIFF;    fileNameToAttr["pdiff"] = L_PDIFF;   // short names used in older files
    attrToFileNames[L_NDIFF]  = {techRules.ndiffName};   attrToFileNames[L_PDIFF]  = {techRules.pdiffName};
    attrToFileNames[L_NTRANS] = {techRules.nfetName};    attrToFileNames[L_PTRANS] = {techRules.pfetName};
    attrToFileNames[L_POLY]   = {"polysilicon"};
    attrToFileNames[L_LI]     = {fileNameLi};
    attrToFileNames[L_M1]     = {fileNameM1};
    attrToFileNames[L_POLYCON]   = {"polysilicon", polyCutName};   // licon on poly: the poly under it + the cut
    attrToFileNames[L_LIBRDRCON] = {fileNameLi};                    // li under a cut (the cut itself comes from the other plane)
    attrToFileNames[L_MCON]      = {fileNameM1, liCutName};         // met1 over the mcon + the cut
    return true;
}
