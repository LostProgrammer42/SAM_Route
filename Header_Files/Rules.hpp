// Rules.hpp
// Design rules of one technology, in lambda units, read from layout.conf (+ a few things from prs2net.conf).
// This is the only place that knows how those files are laid out. The router asks Rules for numbers
// and never reads a conf file itself, so a new PDK means a new conf file, not new router code.
// Depends on Conf.hpp only.
#pragma once
#include "Conf.hpp"
using namespace std;

// A routing metal as ACT numbers it: index 1 is the lowest (sky130: li), 2 is the next (met1), ...
struct MetalRule {
    int  index = 0;            // ACT number, 1-based
    std::string block;         // name of its block in layout.conf, e.g. "LI", "M1"
    std::string lefName;       // name in LEF, e.g. "li", "met1"
    long width = 0, spacing = 0, pitch = 0, lefWidth = 0, minArea = 0;
    bool horizontal = false;   // preferred direction (from prs2net.conf), not from layout.conf
};

// A contact/via cut (named CutRule because the router already has a ViaRule for pad sizes). Named after the layer it sits on top of ("the via above m1 is mcon").
struct CutRule {
    std::string lower;         // layer it connects upward from: "polysilicon", "ndiffusion", "m1", "m2", ...
    std::string block;         // block in layout.conf: "licon", "ct", "via1", ...
    std::string name;          // name used in .rect files: "pc", "ndc", "mcon", "v1", ...
    long width = 0, spacing = 0, lefWidth = 0;
    long upSurround = 0, upAsym = 0;   // how far the layer above must extend past the cut (asym = extra on one axis)
    long dnSurround = 0, dnAsym = 0;   // same for the layer below
};

struct DiffRule {              // ndiffusion or pdiffusion
    long width = 0, spacing = 0, oppSpacing = 0, minArea = 0;
    long polySpacing = 0;      // gap to unrelated poly
    long overhang = 0;         // source/drain length past the gate
    long contactEdge = 0;      // diffusion surround of a contact
    long contactToGate = 0;    // contact to gate distance
};

struct PolyRule {
    long width = 0, spacing = 0, minArea = 0;
    long endcap = 0;           // poly past the diffusion
    long contactToNdiff = 0, contactToPdiff = 0;   // poly contact to unrelated diffusion
};

struct Rules {
    std::string tech;
    // Device layer names as written in .rect files (layout.conf [diff] block).
    std::string ndiffName = "ndiffusion", pdiffName = "pdiffusion";
    std::string nfetName = "ntransistor", pfetName = "ptransistor";
    long scaleNm = 0;                      // nanometres per lambda
    std::vector<MetalRule> metals;         // metals[0] is ACT m1
    std::vector<CutRule>   vias;
    DiffRule ndiff, pdiff;
    PolyRule poly;

    // From prs2net.conf [lefdef]; empty/default if that file is not given.
    std::string rectInPath, rectInitDir;   // where ACT looks for routed cells / writes unrouted ones
    long metalAlignX = 0, metalAlignY = 0; // cell width / height must be a multiple of these (in pitches)
    bool pinOnFirstMetal = true;
    std::string vddName = "Vdd", gndName = "GND";   // the supply nets (prs2net.conf: global_vdd / global_gnd)
    std::vector<std::string> unreadLayoutKeys;   // layout.conf settings Rules does not use (possible unmodelled rules)

    // Lookups -------------------------------------------------------------
    const MetalRule* metalByIndex(int i) const {
        return (i >= 1 && i <= (int)metals.size()) ? &metals[i - 1] : nullptr;
    }
    const MetalRule* metalByLef(const std::string& lef) const {
        for (auto& m : metals) if (m.lefName == lef) return &m;
        return nullptr;
    }
    const CutRule* viaAbove(const std::string& lowerLayer) const {
        for (auto& v : vias) if (v.lower == lowerLayer) return &v;
        return nullptr;
    }
    const CutRule* viaByName(const std::string& name) const {
        for (auto& v : vias) if (v.name == name) return &v;
        return nullptr;
    }

    // Reads layout.conf (required) and prs2net.conf (optional, pass "" to skip).
    // Returns false and fills err if layout.conf is missing or has no metals.
    bool load(const std::string& layoutConf, const std::string& prs2netConf, std::string& err) {
        ConfFile lc;
        if (!lc.load(layoutConf)) { err = "cannot open " + layoutConf; return false; }
        tech    = lc.getStr("info.name");
        scaleNm = lc.getInt("general.scale", 0);   // written as "real scale 75"; stol stops at the dot, fine
        ndiffName = lc.getStr("diff.ntype", ndiffName);  pdiffName = lc.getStr("diff.ptype", pdiffName);
        nfetName  = lc.getStr("diff.nfet", nfetName);    pfetName  = lc.getStr("diff.pfet", pfetName);
        readDiff(lc, "ndiffusion", ndiff);
        readDiff(lc, "pdiffusion", pdiff);
        readPoly(lc);
        readMetals(lc);
        readVias(lc);
        if (metals.empty()) { err = "no metals found in " + layoutConf; return false; }
        unreadLayoutKeys = lc.unreadPaths();

        if (!prs2netConf.empty()) {
            ConfFile pc;
            if (!pc.load(prs2netConf)) { err = "cannot open " + prs2netConf; return false; }
            rectInPath  = pc.getStr("lefdef.rect_inpath");
            rectInitDir = pc.getStr("lefdef.rect_outinitdir");
            metalAlignX = pc.getInt("lefdef.metal_align.x_dim", 0);
            metalAlignY = pc.getInt("lefdef.metal_align.y_dim", 0);
            pinOnFirstMetal = pc.getInt("lefdef.pin_layer", 1) == 1;
            vddName = pc.getStr("net.global_vdd", vddName);
            gndName = pc.getStr("net.global_gnd", gndName);
            // horiz_metal 0: even ACT metals (m2, m4, ...) are horizontal. 1: odd ones are.
            int horizOdd = (int)pc.getInt("lefdef.horiz_metal", 0);
            for (auto& m : metals) m.horizontal = ((m.index % 2) == 1) == (horizOdd == 1);
        }
        return true;
    }

    // Human-readable table of everything loaded (used by the dump tool).
    void print(std::ostream& os) const {
        os << "tech " << tech << "  lambda " << scaleNm << " nm\n";
        os << "poly  w" << poly.width << " s" << poly.spacing << " area" << poly.minArea
           << " endcap" << poly.endcap << " contact-to-ndiff" << poly.contactToNdiff
           << " contact-to-pdiff" << poly.contactToPdiff << "\n";
        for (auto* d : {&ndiff, &pdiff})
            os << (d == &ndiff ? "ndiff" : "pdiff") << " w" << d->width << " s" << d->spacing
               << " opp" << d->oppSpacing << " area" << d->minArea << " poly-gap" << d->polySpacing
               << " overhang" << d->overhang << " contact-edge" << d->contactEdge
               << " contact-to-gate" << d->contactToGate << "\n";
        for (auto& m : metals)
            os << "m" << m.index << " (" << m.block << "/" << m.lefName << ") w" << m.width
               << " s" << m.spacing << " pitch" << m.pitch << " lefw" << m.lefWidth
               << " area" << m.minArea << (m.horizontal ? " horiz" : " vert") << "\n";
        for (auto& v : vias)
            os << "via " << v.name << " above " << v.lower << " (" << v.block << ") w" << v.width
               << " s" << v.spacing << " up" << v.upSurround << "+" << v.upAsym
               << " dn" << v.dnSurround << "+" << v.dnAsym << "\n";
        if (!unreadLayoutKeys.empty()) {
            os << "layout.conf settings not used by Rules (" << unreadLayoutKeys.size() << "):";
            for (auto& k : unreadLayoutKeys) os << " " << k;
            os << "\n";
        }
        os << "rect_inpath " << rectInPath << "\nrect_outinitdir " << rectInitDir
           << "\nmetal_align " << metalAlignX << "," << metalAlignY << "\n";
    }

private:
    static void readDiff(const ConfFile& c, const std::string& n, DiffRule& d) {
        std::string p = "materials." + n + ".";
        d.width = c.getInt(p + "width", 0);           d.spacing = c.getInt(p + "spacing", 0);
        d.oppSpacing = c.getInt(p + "oppspacing", 0); d.minArea = c.getInt(p + "minarea", 0);
        d.polySpacing = c.getInt(p + "polyspacing", 0);
        d.overhang = c.getInt(p + "overhang", 0);
        d.contactEdge = c.getInt(p + "via.edge", 0);  d.contactToGate = c.getInt(p + "via.fet", 0);
    }
    void readPoly(const ConfFile& c) {
        const std::string p = "materials.polysilicon.";
        poly.width = c.getInt(p + "width", 0);        poly.spacing = c.getInt(p + "spacing", 0);
        poly.minArea = c.getInt(p + "minarea", 0);    poly.endcap = c.getInt(p + "overhang", 0);
        poly.contactToNdiff = c.getInt(p + "via.nspacing", 0);
        poly.contactToPdiff = c.getInt(p + "via.pspacing", 0);
    }
    // ACT metal i is described by: string m<i> "<block>", string m<i>_lefname "<lef name>".
    void readMetals(const ConfFile& c) {
        for (int i = 1; i <= 16; i++) {
            std::string key = "materials.metal.m" + std::to_string(i);
            if (!c.has(key)) break;
            MetalRule m;
            m.index = i;
            m.block = c.getStr(key);
            m.lefName = c.getStr(key + "_lefname");
            std::string p = "materials.metal." + m.block + ".";
            m.width = c.getInt(p + "width", 0);     m.spacing = c.getInt(p + "spacing", 0);
            m.pitch = c.getInt(p + "pitch", 0);     m.lefWidth = c.getInt(p + "lef_width", 0);
            m.minArea = c.getInt(p + "minarea", 0);
            metals.push_back(m);
        }
    }
    // The mapping strings in [vias] say which via block sits on which layer and what it is called:
    //   string <lower layer> "<block>"      string <lower layer>_name "<name>"
    void readVias(const ConfFile& c) {
        std::vector<std::string> lowers = {"polysilicon", "ndiffusion", "pdiffusion",
                                           "nwell", "pwell", "nndiff", "ppdiff"};
        for (auto& m : metals) lowers.push_back("m" + std::to_string(m.index));
        for (auto& lower : lowers) {
            std::string blk = c.getStr("vias." + lower);
            if (blk.empty()) continue;
            CutRule v;
            v.lower = lower;  v.block = blk;  v.name = c.getStr("vias." + lower + "_name");
            std::string p = "vias." + blk + ".";
            v.width = c.getInt(p + "width", 0);  v.spacing = c.getInt(p + "spacing", 0);
            v.lefWidth = c.getInt(p + "lef_width", 0);
            v.upSurround = c.getInt(p + "surround.up", 0);  v.upAsym = c.getInt(p + "surround.asym_up", 0);
            v.dnSurround = c.getInt(p + "surround.dn", 0);  v.dnAsym = c.getInt(p + "surround.asym_dn", 0);
            vias.push_back(v);
        }
    }
};
