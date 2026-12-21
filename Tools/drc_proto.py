# Throwaway prototype DRC: rasterises each layer at 1-lambda cells and checks width, spacing, minarea.
# usage: drc_proto.py <dir of .rect> [layout.conf-derived rules are hard-coded below for sky130l]
import sys,glob,os,collections
RULES={'poly':dict(w=2,s=3,a=4),'li':dict(w=3,s=3,a=10),'m1':dict(w=2,s=2,a=15)}
CLS={'polysilicon':'poly','ntransistor':'poly','ptransistor':'poly','li':'li','m1':'m1'}
def grid(rects):
    g={}
    for net,x1,y1,x2,y2 in rects:
        for x in range(x1,x2):
            for y in range(y1,y2): g[(x,y)]=net
    return g
def check(f):
    R=collections.defaultdict(list)
    for l in open(f):
        t=l.split()
        if len(t)>=7 and t[0] in('rect','inrect','outrect') and t[2] in CLS:
            R[CLS[t[2]]].append((t[1],*map(int,t[3:7])))
    res={}
    for c,rects in R.items():
        r=RULES[c]; g=grid(rects)
        # width: a filled cell is thin if both its horizontal and vertical runs are shorter than w
        def run(p,dx,dy):
            n=1;q=(p[0]+dx,p[1]+dy)
            while q in g: n+=1;q=(q[0]+dx,q[1]+dy)
            q=(p[0]-dx,p[1]-dy)
            while q in g: n+=1;q=(q[0]-dx,q[1]-dy)
            return n
        thin={p for p in g if max(run(p,1,0),run(p,0,1))<r['w']}
        # spacing: different nets (ignore '#' unlabeled gate cells) closer than s in both axes (chebyshev)
        sp=set()
        for p,n in g.items():
            if n=='#': continue
            for dx in range(-r['s'],r['s']+1):
                for dy in range(-r['s'],r['s']+1):
                    q=(p[0]+dx,p[1]+dy)
                    if q in g and g[q]!=n and g[q]!='#': sp.add(frozenset((p,q)))
        # minarea per connected same-net component
        seen=set(); small=[]
        for p in g:
            if p in seen: continue
            st=[p]; seen.add(p); comp=[p]
            while st:
                a=st.pop()
                for dx,dy in((1,0),(-1,0),(0,1),(0,-1)):
                    q=(a[0]+dx,a[1]+dy)
                    if q in g and q not in seen and g[q]==g[p]: seen.add(q); st.append(q); comp.append(q)
            if len(comp)<r['a'] and g[p]!='#': small.append((g[p],len(comp),min(comp)))
        res[c]=(len(thin),len(sp),small)
    return res
tot=collections.Counter(); cellsbad=collections.defaultdict(list)
for f in sorted(glob.glob(sys.argv[1]+'/*.rect')):
    n=os.path.basename(f)[:-5]
    for c,(th,sp,small) in check(f).items():
        if th: tot[c+' thin cells']+=th; cellsbad[c+' thin'].append(n)
        if sp: tot[c+' spacing pairs']+=sp; cellsbad[c+' spacing'].append(n)
        if small: tot[c+' small comps']+=len(small); cellsbad[c+' area'].append((n,small[:2]))
for k,v in sorted(tot.items()): print(k,v)
for k,v in cellsbad.items(): print(k,'->',len(v),'cells:',v[:6])
