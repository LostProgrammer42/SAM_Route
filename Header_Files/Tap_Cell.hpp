// Tap_Cell.hpp
// Well-tap cells (ACT's welltap_svt). A tap cell has no transistors and no poly, so there is nothing to route: it only has two tap
// diffusions (ppdiff tied to GND, nndiff tied to Vdd) and two pin hints. For the outside tools (PWRoute) each tap needs
//     tap contact (psc / nsc)  ->  li pad  ->  mcon  ->  8 x 8 met1 pad
// the same pad PWRoute needs on a normal cell. The tap diffusion is widened where the contact needs it.
// Every number comes from layout.conf (contact width and surrounds, the pad size is the same SAM_PAD as for supply pads).
//
// How you'd explain it: "a tap cell has nothing to route, so we only drop a contact, an li pad, an mcon and a met1 pad on each tap."
#pragma once
#include "Layers.hpp"
#include "Power.hpp"          // v1CanLand: where PWRoute can drop its via inside a pad

using namespace std;

struct TapBox { string net, layer; long x0 = 0, y0 = 0, x1 = 0, y1 = 0; };

struct TapInput {
    vector<string> keptLines;        // everything we copy unchanged (bbox, ...)
    vector<TapBox> taps;             // ppdiff / nndiff shapes
    vector<TapBox> pinHints;         // inrect / outrect boxes (where ACT wants the pin)
    bool hasDevices = false;         // poly, transistors or normal diffusion: then it is not a tap cell
};

inline bool isTapLayer(const string& layer) {
    return (layer == "ppdiff" || layer == "nndiff") && techRules.viaAbove(layer) != nullptr;
}

inline bool isDeviceLayer(const string& layer) {
    return layer == "polysilicon" || layer == "ntransistor" || layer == "ptransistor" ||
           layer == techRules.ndiffName || layer == techRules.pdiffName;
}

// Reads the file into the pieces above.
inline TapInput readTapInput(const string& file) {
    TapInput in;
    ifstream f(file);
    string line;
    while (getline(f, line)) {
        istringstream ss(line);
        string kind;
        if (!(ss >> kind)) continue;
        TapBox b;
        bool isBox = (kind == "rect" || kind == "inrect" || kind == "outrect") && (ss >> b.net >> b.layer >> b.x0 >> b.y0 >> b.x1 >> b.y1);
        if (!isBox) { in.keptLines.push_back(line); continue; }
        if (kind != "rect") { in.pinHints.push_back(b); continue; }        // the router never writes inrect / outrect lines
        if (isTapLayer(b.layer)) in.taps.push_back(b);
        else { in.keptLines.push_back(line); if (isDeviceLayer(b.layer)) in.hasDevices = true; }
    }
    return in;
}

// True for a cell made only of tap diffusions (no devices).
inline bool isTapCell(const string& file) {
    TapInput in = readTapInput(file);
    return !in.taps.empty() && !in.hasDevices;
}

inline long clampLong(long v, long lo, long hi) { return max(lo, min(v, hi)); }

// The pin hint of this net that lies on a li / met1 layer, if any.
inline const TapBox* hintOfNet(const TapInput& in, const string& net) {
    for (auto& h : in.pinHints) if (h.net == net) return &h;
    return nullptr;
}

inline void writeBox(ostream& out, const string& net, const string& layer, long x0, long y0, long x1, long y1) {
    out << "rect " << net << " " << layer << " " << x0 << " " << y0 << " " << x1 << " " << y1 << "\n";
}

// One tap: widen the diffusion if the contact does not fit, put the contact on it as near the pin hint as possible, then li, mcon, met1.
inline void writeTapStack(ostream& out, const TapInput& in, TapBox tap) {
    const CutRule* cut = techRules.viaAbove(tap.layer);                       // psc / nsc
    const CutRule* mcon = techRules.viaAbove(fileNameLi);                     // li -> met1
    const long w = cut->width, dn = cut->dnSurround, up = cut->upSurround;
    tap.x1 = max(tap.x1, tap.x0 + w + 2 * dn);                                // the contact has to fit with its surround
    tap.y1 = max(tap.y1, tap.y0 + w + 2 * dn);
    const TapBox* hint = hintOfNet(in, tap.net);
    const long wantY = hint ? (hint->y0 + hint->y1) / 2 - w / 2 : (tap.y0 + tap.y1) / 2 - w / 2;
    const long cx = tap.x0 + dn, cy = clampLong(wantY, tap.y0 + dn, tap.y1 - dn - w);          // contact lower-left corner
    long lx0 = cx - up, ly0 = cy - up, lx1 = cx + w + up, ly1 = cy + w + up;                    // li pad: contact plus its surround
    if (hint) { lx0 = min(lx0, hint->x0); ly0 = min(ly0, hint->y0); lx1 = max(lx1, hint->x1); ly1 = max(ly1, hint->y1); }   // and the pin box
    const long pad = getenv("SAM_PAD") ? atol(getenv("SAM_PAD")) : 8;                           // met1 pad, same size as the supply pads
    const long py = cy + w / 2 - pad / 2;
    long px = cx + w / 2 - pad / 2;
    for (long shift : {0L, 1L, -1L, 2L, -2L}) {                                                  // PWRoute needs a met2 track inside the pad
        const long x = cx + w / 2 - pad / 2 + shift;
        if (x <= cx - 1 && x + pad >= cx + w + 1 && v1CanLand(x, pad)) { px = x; break; }          // the mcon stays inside the pad with 1 to spare
    }
    writeBox(out, tap.net, tap.layer, tap.x0, tap.y0, tap.x1, tap.y1);
    writeBox(out, tap.net, cut->name, cx, cy, cx + w, cy + w);
    writeBox(out, tap.net, fileNameLi, lx0, ly0, lx1, ly1);
    writeBox(out, tap.net, mcon->name, cx, cy, cx + w, cy + w);                                // mcon stacked on the tap contact
    writeBox(out, tap.net, fileNameM1, px, py, px + pad, py + pad);
}

// Writes the routed tap cell; returns the process exit code.
inline int routeTapCell(const string& inputFile, const string& outputFile) {
    TapInput in = readTapInput(inputFile);
    ofstream out(outputFile);
    if (!out) { cerr << "cannot write " << outputFile << "\n"; return 1; }
    for (auto& l : in.keptLines) out << l << "\n";
    for (auto& t : in.taps) writeTapStack(out, in, t);
    out.close();
    const string cell = filesystem::path(inputFile).stem().string();
    cout << "STATS cell=" << cell << " len(poly/li/m1)=0/0/0 bends=0 vias(poly-li/li-m1/stack)=0/0/0 deadFronts=0 ripups=0 unrouted=0 detour=0 pads="
         << in.taps.size() << "/" << in.taps.size() << " pins=0/0 missing=0 maxpin=0\n";
    cout << "Routed " << inputFile << " -> " << outputFile << " (tap cell: " << in.taps.size() << " taps)\n";
    return 0;
}
