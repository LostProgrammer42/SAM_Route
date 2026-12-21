// Layout_Files.hpp
// Reading and writing layout files.
//   Input  .rect : parseRectLine, loadRectsFromFile -> fills the planes and rectsByLayer
//   Output .rect : exportRect  -> routed layout, same format as the input
//   Output .sam  : exportTiles -> raw tile dump of one plane, read by Visualize_Tiles.py
// Depends on Layers.hpp, Corner_Stitch.hpp and Layout_Connectivity.hpp (for RectRecord).
#pragma once
#include <bits/stdc++.h>
#include "Layout_Connectivity.hpp"
#include "Gate_Stubs.hpp"
using namespace std;

// Dumps every tile reachable from `anchor` as a list of Python-style dict literals
// (True/False, not true/false) because Visualize_Tiles.py reads it with ast.literal_eval.
// Infinite sentinel bounds are clamped to +-100 for plotting.
void exportTiles(CornerStitch* &anchor, const string& filename) {
    if (!anchor) { cout << "[]\n"; return; }

    const long VIS_MIN = -100;   // visualization clamp
    const long VIS_MAX =  100;

    unordered_set<CornerStitch*> seen;
    deque<CornerStitch*> dq;
    vector<CornerStitch*> tiles;

    dq.push_back(anchor);
    seen.insert(anchor);
    while (!dq.empty()) {
        CornerStitch* t = dq.front(); dq.pop_front();

        tiles.push_back(t);

        CornerStitch* nbrs[4] = { t->left(), t->right(), t->bottom(), t->top() };
        for (auto nb : nbrs) {
            if (!nb) continue;
            if (seen.insert(nb).second) dq.push_back(nb);
        }
    }
    ofstream fout(filename);
    if (!fout) return;

    fout << "[\n";
    for (size_t i = 0; i < tiles.size(); i++) {
        CornerStitch* t = tiles[i];

        long llx = t->getllx();
        long lly = t->getlly();
        long urx = t->geturx();
        long ury = t->getury();

        // ---- CLAMP INFINITE BOUNDS TO FINITE VALUES ----
        if (llx == MIN_VALUE) llx = VIS_MIN;
        if (lly == MIN_VALUE) lly = VIS_MIN;
        if (urx == MAX_VALUE) urx = VIS_MAX;
        if (ury == MAX_VALUE) ury = VIS_MAX;

        long wx = urx - llx;
        long wy = ury - lly;

        bool filled = !t->isSpace();

        fout << "  {"
             << "\"name\":\"T" << i << "\","
             << "\"llx\":" << llx << ","
             << "\"lly\":" << lly << ","
             << "\"wx\":" << wx << ","
             << "\"wy\":" << wy << ","
             << "\"filled\":" << (filled ? "True" : "False") << ","
             << "\"net\":" << t->getNet() << ","
             << "\"layer\":\"" << attrToLayerName(t->getAttr()) << "\""
             << "}";

        if (i + 1 < tiles.size()) fout << ",";
        fout << "\n";
    }
    fout << "]\n";
}

// Parses one line of a .rect file:  <kind> <net> <layer> x1 y1 x2 y2   (kind = rect|inrect|outrect)
// Anything after the 6th number (position labels like "right"/"center") is ignored.
// Returns false for comments (#), other kinds, malformed lines and zero-size rectangles.
// Output is the lower-left corner plus width/height.
bool parseRectLine(
    const string& line,
    string& inout,
    string& net,
    string& layer,
    long& lx, long& ly,
    unsigned long& wx, unsigned long& wy
) {
    if (line.empty() || line[0] == '#')
        return false;

    string kind;
    long x1, y1, x2, y2;

    stringstream ss(line);
    ss >> kind;

    if (kind != "rect" && kind != "inrect" && kind != "outrect")
        return false;
    inout = kind;
    ss >> net >> layer >> x1 >> y1 >> x2 >> y2;
    if (!ss) return false;

    lx = x1;
    ly = y1;
    wx = x2 - x1;
    wy = y2 - y1;

    if (wx <= 0 || wy <= 0)
        return false;

    return true;
}

// The `bbox x0 y0 x1 y1` line of the input cell, if it has one. The routed file gets the same box
// (ACT needs the cell outline to stay the same); without one it gets the box around all shapes.
inline bool inputHasBBox = false;
inline long inputBBox[4] = {0, 0, 0, 0};

// Reads a .rect file. Each `rect` line is inserted into its plane in BOTH the real planes
// (planeRoots) and the bloated planes (bloatedRoots), and logged in rectsByLayer.
// Skipped: inrect/outrect lines, and layers with no plane. A failed insert (e.g. overlapping
// shapes) is reported and loading carries on.
// NOTE: because inrect/outrect are skipped above, ioMap only ever receives "rect".
void loadRectsFromFile(
    const string &filename,
    CornerStitch* planeRoots[3],
    CornerStitch* bloatedRoots[3],
    unordered_map<int, vector<RectRecord>> &rectsByLayer
) {
    ifstream fin(filename);
    if (!fin) {
        cerr << "Error: cannot open " << filename << "\n";
        return;
    }

    // Pass 1: read every usable line.
    vector<RectLine> shapes; vector<string> lineText; vector<int> lineNumbers;
    string line;
    int lineNo = 0;
    while (getline(fin, line)) {
        lineNo++;
        string net, layer, inout;
        long lx, ly;
        unsigned long wx, wy;
        {   // the cell outline
            istringstream bs(line); string word; long b[4];
            if (bs >> word && word == "bbox" && bs >> b[0] >> b[1] >> b[2] >> b[3]) {
                inputHasBBox = true; copy(b, b + 4, inputBBox);
                continue;
            }
        }
        if (!parseRectLine(line, inout, net, layer, lx, ly, wx, wy)) continue;
        if (inout == "inrect" || inout == "outrect") continue;
        ioMap[net] = inout;
        shapes.push_back({net, layer, lx, ly, lx + (long)wx, ly + (long)wy});
        lineText.push_back(line); lineNumbers.push_back(lineNo);
    }
    if (!getenv("SAM_NO_GATE_STUBS")) giveGateNetToStubs(shapes);

    // Pass 2: put them into the planes.
    for (size_t k = 0; k < shapes.size(); ++k) {
        const RectLine& r = shapes[k];
        string net = r.net, layer = r.layer;
        long lx = r.x0, ly = r.y0;
        unsigned long wx = r.x1 - r.x0, wy = r.y1 - r.y0;
        const string& line = lineText[k];
        int lineNo = lineNumbers[k];
        unsigned int attr = fileLayerToAttr(layer);        // file name (layout.conf) -> router layer
        if (attr == L_NONE) continue;                      // a layer the router has no plane for (e.g. a cut)
        int plane = attrToPlane(attr);
        if (plane < 0) continue;

        unsigned int netId = getNetId(net);

        bool ok = insertTileRect(planeRoots[plane], lx, ly, wx, wy, attr, netId);
        bool ok1 = insertTileRect(bloatedRoots[plane], lx, ly, wx, wy, attr, netId);

        if (!ok || !ok1) {
            cout << "Insert failed at line " << lineNo
                 << " (plane " << plane << "): "
                 << line << "\n";
        }

        rectsByLayer[attr].push_back({
            plane,
            attrToLayerName(attr),
            attr,
            netId,
            lx, ly, wx, wy,
            0
        });
    }
}

// Writes the routed layout as a .rect file: the `bbox` line of the input (or the box around all shapes), then every filled
// tile of the three planes as `rect <net> <layer> llx lly urx ury`, using the layer names from
// layout.conf (m1 = li, m2 = met1, cuts pc / mcon). A contact tile writes two lines: its conductor and its cut.
void exportRect(CornerStitch* anchors[3], const string& filename) {
    const long VIS_MIN = -100;   // an infinite bound (should not happen on a filled tile) is clamped to this
    const long VIS_MAX =  100;
    ofstream fout(filename);
    if (!fout) { cerr << "Error: cannot write " << filename << "\n"; return; }
    ostringstream body;           // the shapes are written first so the box around them is known
    long minX = MAX_VALUE, minY = MAX_VALUE, maxX = MIN_VALUE, maxY = MIN_VALUE;
    for(int i=0; i<3; i++){
        if (!anchors[i]) continue;

        unordered_set<CornerStitch*> seen;
        deque<CornerStitch*> dq;
        vector<CornerStitch*> tiles;

        dq.push_back(anchors[i]);
        seen.insert(anchors[i]);
        while (!dq.empty()) {
            CornerStitch* t = dq.front(); dq.pop_front();
            if(!t->isSpace()) tiles.push_back(t);

            CornerStitch* nbrs[4] = { t->left(), t->right(), t->bottom(), t->top() };
            for (auto nb : nbrs) {
                if (!nb) continue;
                if (seen.insert(nb).second) dq.push_back(nb);
            }
        }

        for (size_t i = 0; i < tiles.size(); i++) {
            CornerStitch* t = tiles[i];
            if(t->isSpace()) continue;
            long llx = t->getllx();
            long lly = t->getlly();
            long urx = t->geturx();
            long ury = t->getury();

            // ---- CLAMP INFINITE BOUNDS TO FINITE VALUES ----
            if (llx == MIN_VALUE) llx = VIS_MIN;
            if (lly == MIN_VALUE) lly = VIS_MIN;
            if (urx == MAX_VALUE) urx = VIS_MAX;
            if (ury == MAX_VALUE) ury = VIS_MAX;

            string net = netList[t->getNet()];
            if (t->getAttr() == L_NTRANS || t->getAttr() == L_PTRANS) net = "#";   // a gate is not a net of its own in the file
            // One line per file layer of this tile (a contact tile also writes its cut layer).
            minX = min(minX, llx); minY = min(minY, lly); maxX = max(maxX, urx); maxY = max(maxY, ury);
            for (const string& layerName : attrToFileLayers(t->getAttr()))
                body << "rect " << net << " " << layerName << " "
                     << llx << " " << lly << " " << urx << " " << ury << "\n";

        }
    }
    for (const DiffusionContact& d : diffusionContacts) {            // the licon cut of every diffusion pad
        const CutRule* cut = techRules.viaAbove(d.onNdiff ? "ndiffusion" : "pdiffusion");
        if (!cut) continue;
        long cx = d.x + (d.w - cut->width) / 2, cy = d.y + (d.h - cut->width) / 2;
        body << "rect " << netList[d.net] << " " << cut->name << " " << cx << " " << cy << " " << cx + cut->width << " " << cy + cut->width << "\n";
    }
    if (inputHasBBox) fout << "bbox " << inputBBox[0] << " " << inputBBox[1] << " " << inputBBox[2] << " " << inputBBox[3] << "\n";
    else if (minX <= maxX) fout << "bbox " << minX << " " << minY << " " << maxX << " " << maxY << "\n";
    fout << body.str();
}