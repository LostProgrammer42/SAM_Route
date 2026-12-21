#!/usr/bin/env python3
"""Placement pre-pass, level 2: re-chain the transistors of a row (Euler-path order), splice-style.
A row is rebuilt from a transistor list with the generator's drawing rules (read off the existing cells).
A row is only touched if rebuilding it in its ORIGINAL order reproduces the original geometry exactly (round trip).
usage: euler_reorder.py in.rect out.rect"""
import sys, itertools, random
from collections import defaultdict
sys.path.insert(0, __file__.rsplit('/', 1)[0])
import reorder as R

LEAD = 2                                   # poly lead-in and stub length
NODE_PIN, NODE_ANON = 5, 3                 # diffusion node widths: with a net label / unlabeled series node
def other(row): return 'p' if row == 'n' else 'n'

class Tr:                                  # one transistor
    def __init__(s, gate, W, L, a, b): s.gate, s.W, s.L, s.a, s.b = gate, W, L, a, b
    def flipped(s): return Tr(s.gate, s.W, s.L, s.b, s.a)
    def key(s): return (s.gate, s.W, s.L, tuple(sorted((s.a, s.b))))

def row_layers(row): return ('ndiffusion', 'ntransistor') if row == 'n' else ('pdiffusion', 'ptransistor')

def extract(rects, row):
    """-> (list of chains, each a list of Tr in x order; base y; chain start xs) or None if the row is not understood"""
    dif, dev = row_layers(row)
    T = sorted((r for r in rects if r[1] == dev), key=lambda r: r[2])
    D = [r for r in rects if r[1] == dif]
    if not T: return None
    # diffusion nodes = connected diffusion tiles
    par = list(range(len(D)))
    def find(i):
        while par[i] != i: par[i] = par[par[i]]; i = par[i]
        return i
    for i in range(len(D)):
        for j in range(i + 1, len(D)):
            if R.touch(D[i], D[j]): par[find(i)] = find(j)
    label = {}
    for i, d in enumerate(D):
        c = find(i)
        if d[0] != '#': label[c] = d[0]
    def node_of(t, side):
        for i, d in enumerate(D):
            if (side == 'l' and d[4] == t[2]) or (side == 'r' and d[2] == t[4]):
                if d[3] < t[5] and t[3] < d[5]: return label.get(find(i), 'anon%d' % find(i)), find(i)
        return None
    base = max(t[5] for t in T) if row == 'n' else min(t[3] for t in T)
    out = []
    for t in T:
        gate = [r for r in rects if r[1] == 'polysilicon' and r[0] != '#' and R.touch(t, r) and r[2] == t[2] and r[4] == t[4]]
        if len(gate) != 1: return None
        a, b = node_of(t, 'l'), node_of(t, 'r')
        if a is None or b is None: return None
        out.append((t[2], Tr(gate[0][0], t[5] - t[3], t[4] - t[2], a[0], b[0]), a[1], b[1]))
    # chains: consecutive transistors that touch the same diffusion node
    chains = []; cur = []; last_comp = None
    for x, tr, ca, cb in out:
        if cur and last_comp == ca:
            cur.append((x, tr))
        else:
            if cur: chains.append(cur)
            cur = [(x, tr)]
        last_comp = cb
    chains.append(cur)
    return chains, base

def build_chain(row, base, x0, trs):
    """rect lines (label, layer, x0, y0, x1, y1, hint) for one chain of transistors starting at x0; returns rects, end x"""
    dif, dev = row_layers(row)
    rs = []; x = x0
    def span(h): return (base - h, base) if row == 'n' else (base, base + h)
    nodes = [trs[0].a] + [t.b for t in trs]
    for i, t in enumerate(trs):
        # node before transistor i
        h = max(t.W, trs[i - 1].W) if i > 0 else t.W
        w = NODE_ANON if nodes[i].startswith('anon') else NODE_PIN
        y0, y1 = span(h)
        rs.append(['#' if nodes[i].startswith('anon') else nodes[i], dif, x, y0, x + w, y1])
        x += w
        y0, y1 = span(t.W)
        rs.append(['#', dev, x, y0, x + t.L, y1])
        if row == 'n':
            rs.append([t.gate, 'polysilicon', x, y1, x + t.L, y1 + LEAD]); rs.append(['#', 'polysilicon', x, y0 - LEAD, x + t.L, y0])
        else:
            rs.append([t.gate, 'polysilicon', x, y0 - LEAD, x + t.L, y0]); rs.append(['#', 'polysilicon', x, y1, x + t.L, y1 + LEAD])
        x += t.L
    h = trs[-1].W; w = NODE_ANON if nodes[-1].startswith('anon') else NODE_PIN
    y0, y1 = span(h)
    rs.append(['#' if nodes[-1].startswith('anon') else nodes[-1], dif, x, y0, x + w, y1]); x += w
    return rs, x

def sig(rs):  # comparable form of a row's rectangles
    return sorted((r[1], r[2], r[3], r[4], r[5], r[0]) for r in rs)

def euler_layouts(trs, limit=4000):
    """all orderings/orientations whose neighbours share a net, as lists of chains; fewest chains first"""
    n = len(trs); best = []; seen = set()
    def dfs(chains, used):
        if len(best) >= limit: return
        if len(used) == n:
            best.append([list(c) for c in chains]); return
        for i in range(n):
            if i in used: continue
            for fl in (False, True):
                t = trs[i].flipped() if fl else trs[i]
                # extend current chain
                if chains and chains[-1][-1].b == t.a:
                    chains[-1].append(t); used.add(i); dfs(chains, used); used.discard(i); chains[-1].pop()
                # or start a new chain
                if not chains or True:
                    chains.append([t]); used.add(i); dfs(chains, used); used.discard(i); chains.pop()
    dfs([], set())
    # keep layouts with the fewest chains
    m = min(len(c) for c in best)
    out, keys = [], set()
    for c in best:
        if len(c) == m:
            k = tuple(tuple((t.gate, t.a, t.b, t.W) for t in ch) for ch in c)
            if k not in keys: keys.add(k); out.append(c)
    return out

def build_row(row, base, X0, chains, gap):
    rs = []; x = X0
    for ch in chains:
        r, x = build_chain(row, base, x, ch); rs += r; x += gap
    return rs, x - gap

def layout_cost(rowrects):
    """same cost as reorder.py, from real rect positions"""
    xs = defaultdict(list); poly = set(); side = defaultdict(lambda: {'n': [], 'p': []})
    for row, rs in rowrects.items():
        for r in rs:
            if r[0] in R.SUPPLY: continue
            if r[1] == 'polysilicon' or r[1] in R.DEV:
                x = (r[2] + r[4]) / 2.0; xs[r[0]].append(x)
                if r[1] == 'polysilicon': poly.add(r[0]); side[r[0]][row].append(x)
    tot = sum((max(v) - min(v)) * (2 if n in poly else 1) for n, v in xs.items() if len(v) > 1)
    ends = [(sum(d['n']) / len(d['n']), sum(d['p']) / len(d['p'])) for d in side.values() if d['n'] and d['p']]
    for i in range(len(ends)):
        for j in range(i + 1, len(ends)):
            if (ends[i][0] - ends[j][0]) * (ends[i][1] - ends[j][1]) < 0: tot += R.CROSS
    # a gate whose n and p transistors are not in the same column cannot be joined by a short poly link (the channel is 3 high)
    cols = {r: {(x[0], x[2]) for x in rs if x[1] == 'polysilicon' and x[0] not in R.SUPPLY} for r, rs in rowrects.items()}
    if len(cols) == 2:
        tot += 500 * len(cols['n'] ^ cols['p'])
    return tot

def main():
    src, dst = sys.argv[1], sys.argv[2]
    head, rects = R.load(src)
    rows = {}; keep = []
    for row in 'np':
        ex = extract(rects, row)
        if ex is None: rows[row] = None; continue
        chains, base = ex
        gaps = [b[0][0] - (a[-1][0] + a[-1][1].L) for a, b in zip(chains, chains[1:])]
        X0 = min(c[0][0] for c in chains) - NODE_PIN
        # round trip: rebuild at the original chain positions and compare with the original geometry
        dif, dev = row_layers(row)
        orig = [r for r in rects if r[1] in (dif, dev) or (r[1] == 'polysilicon' and any(R.touch(r, t) for t in rects if t[1] == dev))]
        rebuilt = []
        for ch in chains:
            first = ch[0]; node_w = NODE_ANON if first[1].a.startswith('anon') else NODE_PIN
            rebuilt += build_chain(row, base, first[0] - node_w, [t for _, t in ch])[0]
        rows[row] = {'chains': chains, 'base': base, 'X0': X0, 'ok': sig(rebuilt) == sig(orig), 'orig': orig, 'gap': (min(gaps) if gaps else 6)}
    ok = [r for r in 'np' if rows[r] and rows[r]['ok']]
    name = src.split('/')[-1]
    if not ok:
        open(dst, 'w').write(open(src).read()); print('%s: skipped (rows not reproduced by the rebuild: %s)' % (name, {r: (None if rows[r] is None else rows[r]['ok']) for r in 'np'})); return
    random.seed(1)
    cur = {r: [[t for _, t in ch] for ch in rows[r]['chains']] for r in ok}
    def rowrects(r, chains):
        return build_row(r, rows[r]['base'], rows[r]['X0'], chains, rows[r]['gap'])[0]
    fixed = {r: [x for x in rects if x in rows[r]['orig']] for r in 'np' if rows[r] and not rows[r]['ok']}
    def total(cfg):
        rr = {r: rowrects(r, cfg[r]) for r in ok}
        for r in 'np':
            if r not in rr: rr[r] = [x for x in rects if x[1] in row_layers(r) + ('polysilicon',) and ((r == 'n') == (x[3] < 22 or x[1] in ('ndiffusion', 'ntransistor')))]
        return layout_cost(rr)
    base_cost = total(cur)
    for _ in range(2):
        for r in ok:
            alltr = [t for ch in cur[r] for t in ch]
            cands = euler_layouts(alltr)
            random.shuffle(cands)
            for c in cands[:1500]:
                trial = dict(cur); trial[r] = c
                v = total(trial)
                if v < base_cost: base_cost, cur = v, trial
    new_cost = base_cost
    newrects = [x for x in rects if not any(x in rows[r]['orig'] for r in ok)]
    for r in ok:
        newrects += rowrects(r, cur[r])
    with open(dst, 'w') as f:
        for h in head: f.write(h + '\n')
        for x in newrects: f.write('rect %s %s %d %d %d %d\n' % (x[0], x[1], x[2], x[3], x[4], x[5]))
    # same transistors?
    def keys(rr): return sorted(t.key() for r in ok for ch in rr[r] for t in ch)
    orig_cfg = {r: [[t for _, t in ch] for ch in rows[r]['chains']] for r in ok}
    print('%s: rows rebuilt %s, chains now %s, cost %d -> %d, same transistors: %s' % (
        name, ok, {r: len(cur[r]) for r in ok}, total(orig_cfg), new_cost, keys(orig_cfg) == keys(cur)))

if __name__ == '__main__': main()
