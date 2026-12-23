#!/usr/bin/env python3
"""Power / pin audit of ROUTED .rect cells (read-only: it changes nothing).
It answers, per cell, the questions the future power step has to solve:
  1. Supply nets (Vdd, GND): which layers do they have, is there already a met1 pad of at least PADxPAD with an mcon on it,
     and is the pad clear of other nets' met1?   (PWRoute needs: mcon + met1 pad >= 8x8, labelled, clear of other met1)
  2. Signal nets: does every named net have a metal shape (li or met1)?  (LEF pins = every metal shape of the net,
     so a net that only exists as poly/diffusion has no pin at all)
usage:  power_audit.py <routed.rect | folder> [--supply Vdd,GND] [--pad 8] [--spacing 2]
Layer names are the file names: m1 = li, m2 = met1, mcon = li-met1 via; change the constants below for another PDK."""
import sys, os, glob, argparse

LI, MET1, MCON = "m1", "m2", "mcon"              # file layer names (sky130l): li, met1, li-met1 cut

def load(path):
    shapes = []
    for l in open(path):
        w = l.split()
        if len(w) >= 7 and w[0] in ("rect", "inrect", "outrect") and w[1] != "#":
            shapes.append((w[1], w[2], *map(int, w[3:7])))
    return shapes

def ports_of(path):
    """The nets the input marks as ports (inrect / outrect lines)."""
    out = set()
    for l in open(path):
        w = l.split()
        if len(w) >= 7 and w[0] in ("inrect", "outrect") and w[1] != "#": out.add(w[1])
    return out

def gap(a, b):
    """Distance between two boxes (0 = touching or overlapping)."""
    dx = max(a[0] - b[2], b[0] - a[2], 0); dy = max(a[1] - b[3], b[1] - a[3], 0)
    return max(dx, dy)

def merge_touching(boxes):
    """Boxes that touch or overlap become one group; returns the bounding box and size of each group."""
    groups = []
    for b in boxes:
        hit = [g for g in groups if any(gap(b, x) == 0 for x in g)]
        merged = [b] + [x for g in hit for x in g]
        groups = [g for g in groups if g not in hit] + [merged]
    return groups

def covered(boxes, x0, y0, x1, y1):
    """Is every unit cell of the square [x0,x1) x [y0,y1) inside one of the boxes?"""
    for x in range(x0, x1):
        for y in range(y0, y1):
            if not any(b[0] <= x and x + 1 <= b[2] and b[1] <= y and y + 1 <= b[3] for b in boxes): return False
    return True

def pad_square(group, cuts, pad):
    """An pad x pad square covered by the group's boxes and covering at least one mcon cut (None if there is none)."""
    bx = (min(b[0] for b in group), min(b[1] for b in group), max(b[2] for b in group), max(b[3] for b in group))
    for x0 in range(bx[0], bx[2] - pad + 1):
        for y0 in range(bx[1], bx[3] - pad + 1):
            sq = (x0, y0, x0 + pad, y0 + pad)
            if cuts and not any(m[0] >= sq[0] and m[1] >= sq[1] and m[2] <= sq[2] and m[3] <= sq[3] for m in cuts): continue
            if covered(group, *sq): return sq
    return None

def audit_cell(path, supplies, pad, spacing):
    sh = load(path)
    nets = sorted({s[0] for s in sh})
    out = {"cell": os.path.basename(path)[:-5], "supply": {}, "no_metal": []}
    for net in nets:
        mine = [s for s in sh if s[0] == net]
        layers = sorted({s[1] for s in mine})
        has_metal = any(s[1] in (LI, MET1) for s in mine)
        if net in supplies:
            met1 = [s[2:] for s in mine if s[1] == MET1]
            mcons = [s[2:] for s in mine if s[1] == MCON]
            others = [s[2:] for s in sh if s[1] == MET1 and s[0] != net]
            best = None
            for g in merge_touching(met1):
                bx = (min(b[0] for b in g), min(b[1] for b in g), max(b[2] for b in g), max(b[3] for b in g))
                cuts = [m for m in mcons if gap(bx, m) == 0]
                sq = pad_square(g, cuts, pad)           # an 8x8 square fully covered by the group (tiles of one pad are split in the file)
                if sq and cuts:
                    clear = all(gap(sq, o) >= spacing for o in others)
                    best = ("ok" if clear else "pad too close to other met1", sq)
                    break
                if sq and not best: best = ("big met1 but no mcon", sq)
                if cuts and not best: best = (f"mcon but met1 smaller than {pad}x{pad}", g[0])
            out["supply"][net] = {"layers": layers, "ready": best[0] if best else ("no met1" if not met1 else f"met1 smaller than {pad}x{pad}"),
                                  "pad": best[1] if best else None, "has_li": any(s[1] == LI for s in mine)}
        elif not has_metal:
            out["no_metal"].append((net, layers))
    return out

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("path"); ap.add_argument("--supply", default="Vdd,GND")
    ap.add_argument("--orig", default=None, help="folder (or file) with the unrouted input: only its inrect/outrect nets are asked to have a pin")
    ap.add_argument("--pad", type=int, default=8); ap.add_argument("--spacing", type=int, default=2)
    a = ap.parse_args()
    files = sorted(glob.glob(os.path.join(a.path, "*.rect"))) if os.path.isdir(a.path) else [a.path]
    supplies = set(a.supply.split(","))
    ready = total = 0; nometal = 0; reasons = {}
    for f in files:
        r = audit_cell(f, supplies, a.pad, a.spacing)
        line = []
        for net, d in r["supply"].items():
            total += 1
            if d["ready"] == "ok": ready += 1
            reasons[d["ready"]] = reasons.get(d["ready"], 0) + 1
            line.append(f"{net}: {d['ready']}")
        nm = [n for n, _ in r["no_metal"]]
        if a.orig:
            src = os.path.join(a.orig, os.path.basename(f)) if os.path.isdir(a.orig) else a.orig
            ports = ports_of(src) if os.path.exists(src) else set()
            nm = [n for n in nm if n in ports]                  # only a port has to be reachable from outside
        nometal += len(nm)
        print(f"{r['cell']:<40} " + "; ".join(line) + (f"   | nets with no metal: {','.join(nm)}" if nm else ""))
    print(f"\nsupply nets ready for PWRoute (met1 pad >= {a.pad}x{a.pad} + mcon, clear): {ready} of {total}")
    for k, v in sorted(reasons.items(), key=lambda kv: -kv[1]): print(f"   {v:3d}  {k}")
    print(f"{'port' if a.orig else 'signal'} nets with no li/met1 shape at all (no LEF pin): {nometal}")

main()
