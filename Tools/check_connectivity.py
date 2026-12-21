#!/usr/bin/env python3
"""Connectivity + short check of a routed .rect file.   usage: check_connectivity.py routed.rect [original.rect]
Open  : a named net that ends up in more than one piece.
Net open : a named net whose conducting shapes (poly, diffusion, li, met1, joined through all cuts) form more than one piece.
         (Needs the diffusion cuts ndc / pdc, which the router now writes with li first. With met1 first they are missing,
         so this count is only meaningful for li first.)
Short : two different named nets touching on the same conducting layer.
Pieces are built from shapes that overlap or share an edge on one layer; a gate strip (poly - transistor - poly)
is one piece; cuts (pc, ndc, pdc, mcon) join the layers they sit between.
With the original file given, also checks that every original net name is still present."""
import sys, collections
GATE = {'ntransistor', 'ptransistor'}
CUT = {'pc': ('polysilicon', 'm1'), 'ndc': ('ndiffusion', 'm1'), 'pdc': ('pdiffusion', 'm1'), 'mcon': ('m1', 'm2')}
COND = {'polysilicon', 'ndiffusion', 'pdiffusion', 'm1', 'm2'}

def read(path):
    out = []
    for l in open(path):
        t = l.split()
        if len(t) >= 7 and t[0] == 'rect':
            out.append((t[1], t[2], *map(int, t[3:7])))
    return out

def touch(a, b):   # overlap or shared edge of positive length
    return a[2] <= b[4] and b[2] <= a[4] and a[3] <= b[5] and b[3] <= a[5] and \
           (min(a[4], b[4]) - max(a[2], b[2]) > 0 or min(a[5], b[5]) - max(a[3], b[3]) > 0 or
            (a[2] < b[4] and b[2] < a[4] and a[3] < b[5] and b[3] < a[5]))

def overlap(a, b):
    return a[2] < b[4] and b[2] < a[4] and a[3] < b[5] and b[3] < a[5]

def main():
    rs = read(sys.argv[1]); n = len(rs); par = list(range(n))
    def f(i):
        while par[i] != i: par[i] = par[par[i]]; i = par[i]
        return i
    def u(i, j): par[f(i)] = f(j)
    for i in range(n):
        for j in range(i + 1, n):
            a, b = rs[i], rs[j]
            if a[1] == b[1] and a[1] in COND and a[0] == b[0] and touch(a, b): u(i, j)
            elif {a[1], b[1]} == {'polysilicon'} | (GATE & {a[1], b[1]}) and a[1] != b[1] and touch(a, b): u(i, j)   # poly <-> gate
            elif a[1] in CUT and b[1] in CUT[a[1]] and overlap(a, b): u(i, j)
            elif b[1] in CUT and a[1] in CUT[b[1]] and overlap(a, b): u(i, j)
    # a cut also joins the two conductors it sits between, even when their labels differ only by '#'
    gateNets = {r[0] for r in rs if r[1] == 'polysilicon' and r[0] != '#'}   # only poly pieces are counted: diffusion pieces of the same net need contacts the router does not place yet
    opens = []; byNet = collections.defaultdict(set)
    for i, r in enumerate(rs):
        if r[0] in gateNets and r[1] == 'polysilicon': byNet[r[0]].add(f(i))
    for net, comps in byNet.items():
        if len(comps) > 1: opens.append((net, len(comps)))
    netPieces = collections.defaultdict(set)
    for i, r in enumerate(rs):
        if r[1] in COND and r[0] != '#': netPieces[r[0]].add(f(i))
    netOpens = [(net, len(c)) for net, c in netPieces.items() if len(c) > 1]
    shorts = set()
    for i in range(n):
        for j in range(i + 1, n):
            a, b = rs[i], rs[j]
            if a[1] == b[1] and a[1] in COND and a[0] != b[0] and '#' not in (a[0], b[0]) and touch(a, b):
                shorts.add((a[0], b[0], a[1]))
    missing = []
    if len(sys.argv) > 2:
        orig = {r[0] for r in read(sys.argv[2]) if r[0] != '#'}
        missing = sorted(orig - {r[0] for r in rs})
    print("opens=%d shorts=%d missingNets=%d netOpens=%d %s %s %s %s" % (len(opens), len(shorts), len(missing), len(netOpens),
          opens[:4], list(shorts)[:3], missing[:3], netOpens[:4]))
main()
