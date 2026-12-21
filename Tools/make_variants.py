#!/usr/bin/env python3
"""Makes test variants of unrouted cells: mirrored left-right inside the cell (x -> xmax - x) and shifted by (1,1).
The router must treat these as equally good cells, so they test for hidden grid or direction assumptions.
  python3 Tools/make_variants.py Test_Cells out_folder
Writes <cell>__mx.rect (mirrored) and <cell>__sh.rect (shifted) for every cell."""
import sys, os, glob

def convert(lines, fx, fy):
    out = []
    for l in lines:
        w = l.split()
        if len(w) >= 7 and w[0] in ("rect", "inrect", "outrect"):
            x0, y0, x1, y1 = map(int, w[3:7])
            nx0, nx1 = sorted((fx(x0), fx(x1))); ny0, ny1 = sorted((fy(y0), fy(y1)))
            out.append(" ".join(w[:3] + [str(nx0), str(ny0), str(nx1), str(ny1)] + w[7:]))
        elif len(w) == 5 and w[0] == "bbox":
            x0, y0, x1, y1 = map(int, w[1:])
            nx0, nx1 = sorted((fx(x0), fx(x1))); ny0, ny1 = sorted((fy(y0), fy(y1)))
            out.append(f"bbox {nx0} {ny0} {nx1} {ny1}")
        else:
            out.append(l.rstrip("\n"))
    return "\n".join(out) + "\n"

src, dst = sys.argv[1], sys.argv[2]
os.makedirs(dst, exist_ok=True)
for f in sorted(glob.glob(os.path.join(src, "*.rect"))):
    name = os.path.basename(f)[:-5]
    lines = open(f).read().splitlines()
    xmax = max([int(l.split()[5]) for l in lines if l.split()[:1] in (["rect"], ["inrect"], ["outrect"])] + [int(l.split()[3]) for l in lines if l.split()[:1] == ["bbox"]])
    open(os.path.join(dst, name + "__mx.rect"), "w").write(convert(lines, lambda x: xmax - x, lambda y: y))
    open(os.path.join(dst, name + "__sh.rect"), "w").write(convert(lines, lambda x: x + 1, lambda y: y + 1))
