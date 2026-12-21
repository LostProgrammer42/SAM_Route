#!/usr/bin/env python3
"""Placement pre-pass study: reorder / mirror the transistor chains of an unrouted .rect cell.
Only whole chains move (rigidly, with their labels), so the transistor list does not change.
usage: reorder.py in.rect out.rect [--report]"""
import sys, itertools, random
from collections import defaultdict

DEV = {'ndiffusion': 'n', 'ntransistor': 'n', 'pdiffusion': 'p', 'ptransistor': 'p'}
LAYERS = set(DEV) | {'polysilicon'}
SUPPLY = {'Vdd', 'GND', '#'}
GAP_RULE = 6                          # diffusion spacing (layout.conf); kept as the smallest gap between chains

def load(path):
    head, rects = [], []
    for l in open(path):
        t = l.split()
        if t and t[0] == 'rect':
            rects.append([t[1], t[2]] + [int(v) for v in t[3:7]] + t[7:])
        else:
            head.append(l.rstrip('\n'))
    return head, rects

def touch(a, b):
    return a[2] <= b[4] and b[2] <= a[4] and a[3] <= b[5] and b[3] <= a[5]

def chains(rects):
    idx = [i for i, r in enumerate(rects) if r[1] in LAYERS]
    par = {i: i for i in idx}
    def find(i):
        while par[i] != i: par[i] = par[par[i]]; i = par[i]
        return i
    for a in range(len(idx)):
        for b in range(a + 1, len(idx)):
            if touch(rects[idx[a]], rects[idx[b]]):
                par[find(idx[a])] = find(idx[b])
    comp = defaultdict(list)
    for i in idx: comp[find(i)].append(i)
    out = []
    for members in comp.values():
        rows = {DEV[rects[i][1]] for i in members if rects[i][1] in DEV}
        out.append({'ids': members, 'row': rows.pop() if len(rows) == 1 else ('both' if rows else '?')})
    for c in out:
        rs = [rects[i] for i in c['ids']]
        c['x0'] = min(r[2] for r in rs); c['x1'] = max(r[4] for r in rs)
        # pins that matter for routing: labelled poly pieces and labelled diffusion (not supplies)
        c['pins'] = [(r[0], (r[2] + r[4]) / 2.0 - c['x0'], r[1] == 'polysilicon') for r in rs
                     if r[0] not in SUPPLY and (r[1] == 'polysilicon' or r[1] in DEV)]
    return out

CROSS = 40                                   # price of two gate (poly) nets that cross between the rows (poly cannot cross poly)

def cost(chs, pos, flip):
    """sum over nets of the x-extent of all pins (gate nets count double) + a price per crossing of gate nets"""
    xs = defaultdict(list); poly = set(); side = defaultdict(lambda: {'n': [], 'p': []})
    for k, c in enumerate(chs):
        w = c['x1'] - c['x0']
        for net, off, isp in c['pins']:
            x = pos[k] + (w - off if flip[k] else off)
            xs[net].append(x)
            if isp: poly.add(net); side[net][c['row']].append(x)
    total = sum((max(v) - min(v)) * (2 if n in poly else 1) for n, v in xs.items() if len(v) > 1)
    ends = [(sum(d['n']) / len(d['n']), sum(d['p']) / len(d['p'])) for d in side.values() if d['n'] and d['p']]
    for i in range(len(ends)):
        for j in range(i + 1, len(ends)):
            if (ends[i][0] - ends[j][0]) * (ends[i][1] - ends[j][1]) < 0: total += CROSS
    return total

def place(chs, order_n, order_p, flip, X0, X1, gap):
    """left-justified compact placement of each row, then slide chains to line pins up (coordinate descent)"""
    pos = [0] * len(chs); rows = [order_n, order_p]
    for row in rows:
        x = X0
        for k in row:
            pos[k] = x; x += chs[k]['x1'] - chs[k]['x0'] + gap
    for _ in range(6):
        changed = False
        for row in rows:
            for p, k in enumerate(row):
                w = chs[k]['x1'] - chs[k]['x0']
                lo = X0 if p == 0 else pos[row[p-1]] + chs[row[p-1]]['x1'] - chs[row[p-1]]['x0'] + gap
                hi = (X1 - w) if p == len(row) - 1 else pos[row[p+1]] - w - gap
                if hi < lo: continue
                cands = {pos[k], lo, hi}
                for j, o in enumerate(chs):
                    if j == k or j in row: continue
                    for _, off, _ in o['pins']:
                        for _, off2, _ in chs[k]['pins']:
                            cands.add(int(round(pos[j] + (o['x1']-o['x0']-off if flip[j] else off) - (w-off2 if flip[k] else off2))))
                best = min((c for c in cands if lo <= c <= hi), key=lambda c: (cost_with(chs, pos, flip, k, c), abs(c - pos[k])))
                if best != pos[k]: pos[k] = best; changed = True
        if not changed: break
    return pos

def cost_with(chs, pos, flip, k, c):
    old = pos[k]; pos[k] = c; v = cost(chs, pos, flip); pos[k] = old; return v

def optimise(chs, X0, X1, gap, seed=1):
    random.seed(seed)
    n_ids = [i for i, c in enumerate(chs) if c['row'] == 'n']; p_ids = [i for i, c in enumerate(chs) if c['row'] == 'p']
    flip = [False] * len(chs)
    def run(on, op, fl):
        pos = place(chs, on, op, fl, X0, X1, gap); return cost(chs, pos, fl), pos
    def orig_order(ids): return sorted(ids, key=lambda i: chs[i]['x0'])
    best = (run(orig_order(n_ids), orig_order(p_ids), flip))
    cur_n, cur_p, cur = orig_order(n_ids), orig_order(p_ids), best
    base = cur[0]
    def perms(ids):
        if len(ids) <= 5: return list(itertools.permutations(ids))
        out = {tuple(ids)}
        while len(out) < 150:
            l = list(ids); random.shuffle(l); out.add(tuple(l))
        return list(out)
    for _ in range(3):
        for which in (0, 1):
            ids = n_ids if which == 0 else p_ids
            for pm in perms(ids):
                for fl in ([False] * len(chs), ):
                    on, op = (list(pm), cur_p) if which == 0 else (cur_n, list(pm))
                    r = run(on, op, flip)
                    if r[0] < cur[0]: cur, cur_n, cur_p = r, on, op
        for k in range(len(chs)):                       # mirror a chain if it helps
            flip[k] = not flip[k]
            r = run(cur_n, cur_p, flip)
            if r[0] < cur[0]: cur = r
            else: flip[k] = not flip[k]
    return base, cur[0], cur[1], flip

def write(head, rects, chs, pos, flip, out):
    new = [list(r) for r in rects]
    for k, c in enumerate(chs):
        dx = pos[k] - c['x0']
        for i in c['ids']:
            r = new[i]
            if flip[k]:
                x0, x1 = r[2], r[4]
                r[2] = c['x0'] + c['x1'] - x1; r[4] = c['x0'] + c['x1'] - x0
            r[2] += dx; r[4] += dx
            if len(r) > 6 and r[6] in ('left', 'right') and flip[k]:
                r[6] = 'right' if r[6] == 'left' else 'left'
    with open(out, 'w') as f:
        for h in head: f.write(h + '\n')
        for r in new: f.write('rect %s %s %d %d %d %d%s\n' % (r[0], r[1], r[2], r[3], r[4], r[5], (' ' + ' '.join(r[6:])) if len(r) > 6 else ''))

def main():
    src, dst = sys.argv[1], sys.argv[2]
    head, rects = load(src)
    chs = chains(rects)
    if any(c['row'] not in ('n', 'p') for c in chs):
        open(dst, 'w').write(open(src).read()); print('%s: skipped (chain touching both rows or unknown)' % src); return
    X0 = min(c['x0'] for c in chs); X1 = max(c['x1'] for c in chs)
    gaps = []
    for row in 'np':
        rc = sorted((c for c in chs if c['row'] == row), key=lambda c: c['x0'])
        gaps += [b['x0'] - a['x1'] for a, b in zip(rc, rc[1:])]
    gap = max(GAP_RULE, min(gaps)) if gaps else GAP_RULE
    base, new, pos, flip = optimise(chs, X0, X1, gap)
    write(head, rects, chs, pos, flip, dst)
    print('%s: chains n=%d p=%d  cost %d -> %d' % (src.split('/')[-1], sum(c['row']=='n' for c in chs), sum(c['row']=='p' for c in chs), base, new))

if __name__ == '__main__': main()
