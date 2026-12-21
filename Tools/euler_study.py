#!/usr/bin/env python3
"""Study: how much could re-ordering the gates INSIDE a diffusion chain (Euler-path layout) save?
Idealised model: every transistor takes one slot of PITCH cells, a diffusion break costs BREAK extra cells.
Cost = same as reorder.py (net x-extent, gate nets x2, +CROSS per crossing of gate nets between the rows).
usage: euler_study.py cell.rect [...]"""
import sys, itertools
from collections import defaultdict
sys.path.insert(0, __file__.rsplit('/', 1)[0])
import reorder as R

PITCH, BREAK = 7, 6

def row_transistors(rects, row):
    dev = 'ntransistor' if row == 'n' else 'ptransistor'
    dif = 'ndiffusion' if row == 'n' else 'pdiffusion'
    ts = []
    for t in sorted((r for r in rects if r[1] == dev), key=lambda r: r[2]):
        gate = [r[0] for r in rects if r[1] == 'polysilicon' and r[0] != '#' and R.touch(t, r)]
        left = [r[0] for r in rects if r[1] == dif and r[4] == t[2] and r[3] < t[5] and t[3] < r[5]]
        right = [r[0] for r in rects if r[1] == dif and r[2] == t[4] and r[3] < t[5] and t[3] < r[5]]
        ts.append({'gate': gate[0] if gate else '#', 'l': left[0] if left else '?', 'r': right[0] if right else '?', 'w': t[5] - t[3]})
    return ts

def layouts(ts):
    """all orderings/orientations as lists of (gate, leftnet, rightnet, break_before)"""
    out = []; n = len(ts)
    def dfs(seq, used):
        if len(seq) == n: out.append(list(seq)); return
        if len(out) > 20000: return
        for i in range(n):
            if i in used: continue
            for flip in (False, True):
                l, r = (ts[i]['r'], ts[i]['l']) if flip else (ts[i]['l'], ts[i]['r'])
                brk = not (seq and seq[-1][2] == l)
                seq.append((ts[i]['gate'], l, r, brk)); used.add(i)
                dfs(seq, used)
                seq.pop(); used.discard(i)
    dfs([], set()); return out

def xs_of(seq):
    x = 0; res = []
    for gate, l, r, brk in seq:
        if brk and res: x += BREAK
        res.append((gate, l, r, x)); x += PITCH
    return res

def cost_rows(nseq, pseq):
    xs = defaultdict(list); poly = set(); side = defaultdict(lambda: {'n': [], 'p': []})
    for row, seq in (('n', nseq), ('p', pseq)):
        for gate, l, r, x in xs_of(seq):
            for net, off, isg in ((gate, 3, True), (l, 0, False), (r, 6, False)):
                if net in R.SUPPLY or net == '?': continue
                xs[net].append(x + off)
                if isg: poly.add(net); side[net][row].append(x + off)
    tot = sum((max(v) - min(v)) * (2 if n in poly else 1) for n, v in xs.items() if len(v) > 1)
    ends = [(sum(d['n']) / len(d['n']), sum(d['p']) / len(d['p'])) for d in side.values() if d['n'] and d['p']]
    for i in range(len(ends)):
        for j in range(i + 1, len(ends)):
            if (ends[i][0] - ends[j][0]) * (ends[i][1] - ends[j][1]) < 0: tot += R.CROSS
    return tot

def study(path):
    head, rects = R.load(path)
    tn, tp = row_transistors(rects, 'n'), row_transistors(rects, 'p')
    cur_n = [(t['gate'], t['l'], t['r'], i > 0 and tn[i-1]['r'] != t['l']) for i, t in enumerate(tn)]
    cur_p = [(t['gate'], t['l'], t['r'], i > 0 and tp[i-1]['r'] != t['l']) for i, t in enumerate(tp)]
    base = cost_rows(cur_n, cur_p)
    if len(tn) > 7 or len(tp) > 7: return '%s: n=%d p=%d too many transistors for brute force' % (path.split('/')[-1], len(tn), len(tp))
    Ln, Lp = layouts(tn), layouts(tp)
    # keep only layouts with as few breaks as the best one (extra breaks cost area)
    def minbreaks(L): m = min(sum(s[3] for s in x) for x in L); return [x for x in L if sum(s[3] for s in x) == m], m
    Ln, mbn = minbreaks(Ln); Lp, mbp = minbreaks(Lp)
    best = min((cost_rows(a, b), i, j) for i, a in enumerate(Ln) for j, b in enumerate(Lp)) if len(Ln) * len(Lp) < 400000 else (base, 0, 0)
    return '%s: n=%d p=%d  breaks now %d/%d (min %d/%d)  cost %d -> %d' % (path.split('/')[-1], len(tn), len(tp),
            sum(s[3] for s in cur_n), sum(s[3] for s in cur_p), mbn, mbp, base, best[0])

if __name__ == '__main__':
    for p in sys.argv[1:]: print(study(p))
