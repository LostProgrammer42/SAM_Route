#!/usr/bin/env python3
"""
gen_design.py: make a test design that instantiates every cell found in a folder of .rect files,
so the P&R flow (phyDB -> Dali -> PWRoute -> SPRoute) has to use exactly those cells.

usage: gen_design.py <rect_dir> <cells.act> <out.act> [--variant mx|sh] [--only NAME,NAME]
  - base run: every <name>.rect (files with __<tag> in the name are variants and are skipped)
  - --variant mx: only cells that have <name>__mx.rect (the caller copies those as <name>.rect)
  - each cell input gets its own top-level input port, each output its own top-level output
    port, so every pin is a real net and nothing is left floating

Cell names come from the rect file names (ACT mangling: _0_0 = ::, __ = _, _3 = <, _4 = >).
Port lists: cell:: from <cells.act>; syn:: from $ACT_HOME/act/std/cells.act (syn = std::cells);
std::buf_arbiter from std/arb.act; syn::var_one_bit<...> from syn/qdi/var.act.
"""
import os, re, sys

def demangle(fname):
    s = fname[:-5] if fname.endswith(".rect") else fname
    out, i = "", 0
    while i < len(s):
        if s.startswith("_0_0", i): out += "::"; i += 4
        elif s.startswith("__", i): out += "_"; i += 2
        elif s.startswith("_3", i): out += "<"; i += 2
        elif s.startswith("_4", i): out += ">"; i += 2
        else: out += s[i]; i += 1
    return out.lstrip(":")

def strip_comments(t):
    t = re.sub(r"/\*.*?\*/", "", t, flags=re.S)
    return re.sub(r"//[^\n]*", "", t)

SIG = re.compile(r"def(?:cell|proc)\s+(\w+)\s*(?:<:\s*(\w+)\s*(?:<[^>]*>)?\s*\(\s*\)|\(([^)]*)\))")

def parse_sigs(path):
    """name -> list of (dir, port, width); follows 'X <: base<..>()' to the base's ports."""
    sigs, alias = {}, {}
    if not os.path.exists(path):
        return sigs
    for m in SIG.finditer(strip_comments(open(path).read())):
        name, base, ports = m.group(1), m.group(2), m.group(3)
        if base:
            alias[name] = base
            continue
        lst = []
        for grp in ports.split(";"):
            g = grp.strip()
            mm = re.match(r"bool\s*([?!]?)\s*(.*)", g)
            if not mm:
                continue
            d = {"?": "in", "!": "out", "": "inout"}[mm.group(1)]
            for p in mm.group(2).split(","):
                p = p.strip()
                if not p:
                    continue
                am = re.match(r"(\w+)\s*\[(\d+)\]", p)
                lst.append((d, am.group(1), int(am.group(2))) if am else (d, p, 0))
        sigs[name] = lst
    for a, b in alias.items():
        while b in alias:
            b = alias[b]
        if b in sigs:
            sigs[a] = sigs[b]
    return sigs

def main():
    a = sys.argv[1:]
    if len(a) < 3:
        print(__doc__); sys.exit(1)
    rect_dir, cells_act, out = a[0], a[1], a[2]
    variant = a[a.index("--variant") + 1] if "--variant" in a else None
    only = set(a[a.index("--only") + 1].split(",")) if "--only" in a else None
    ah = os.environ.get("ACT_HOME", "")
    lib = {
        "cell": parse_sigs(cells_act),
        "syn": parse_sigs(os.path.join(ah, "act/std/cells.act")),
        "std": parse_sigs(os.path.join(ah, "act/std/arb.act")),
    }
    lib["syn"].update({k: v for k, v in parse_sigs(os.path.join(ah, "act/syn/qdi/var.act")).items()
                       if k == "var_one_bit"})

    files = sorted(f for f in os.listdir(rect_dir) if f.endswith(".rect"))
    if variant:
        names = [f.replace("__" + variant + ".rect", ".rect") for f in files if f.endswith("__" + variant + ".rect")]
    else:
        names = [f for f in files if not re.search(r"__[a-z]{2}\.rect$", f)]
    used, skipped, wrappers = [], [], set()
    lines_in, lines_body = [], []
    nin = nout = 0
    for f in names:
        full = demangle(f)                       # e.g. cell::gac1x0, syn::var_one_bit<f>
        if only and f[:-5] not in only and full not in only:
            continue
        if "::" not in full: continue      # e.g. welltap_svt: Dali places it, not the design
        ns, rest = full.split("::", 1)
        base = re.sub(r"<.*", "", rest)
        targs = re.search(r"<(.*)>", rest)
        if ns not in lib or base not in lib[ns]:
            skipped.append(f"{f}  ({full}: no port list found)"); continue
        t = full
        if targs:
            args = ",".join({"f": "false", "t": "true"}.get(x, x) for x in targs.group(1).split(","))
            t = f"{ns}::{base}<{args}>"
        if ns == "syn" and base == "var_one_bit":   # not exported from syn: use a wrapper (see below)
            t = "syn::vob_wrap_" + ("t" if "true" in t else "f"); wrappers.add(t)
        inst = "u%d" % len(used)
        lines_body.append(f"  {t} {inst};   /* {f} */")
        for d, p, w in lib[ns][base]:
            for k in (range(w) if w else [None]):
                pin = f"{inst}.{p}" + (f"[{k}]" if k is not None else "")
                if d == "out":
                    lines_body.append(f"  {pin} = o[{nout}];"); nout += 1
                else:
                    lines_body.append(f"  {pin} = i[{nin}];"); nin += 1
        used.append(f)
    if not used:
        print("no cells found"); sys.exit(1)
    with open(out, "w") as fh:
        fh.write("/* generated by gen_design.py: one instance of each routed cell */\n")
        fh.write('import "cells.act";\nimport "syn/bdopt/_all_.act";\nimport std;\n\n')
        for w in sorted(wrappers):
            v = "true" if w.endswith("t") else "false"
            fh.write("/* syn::var_one_bit is not exported: re-open namespace syn and export a wrapper */\n")
            fh.write(f"namespace syn {{\nexport defproc {w.split('::')[1]} (bool? wt, wf; bool! dt, df; bool? Reset)\n"
                     f"{{ var_one_bit<{v}> b(.wt=wt, .wf=wf, .dt=dt, .df=df, .Reset=Reset); }}\n}}\n\n")
        fh.write(f"defproc cell_test (bool? i[{max(nin,1)}]; bool! o[{max(nout,1)}])\n{{\n")
        fh.write("\n".join(lines_body) + "\n}\n")
    print(f"{out}: {len(used)} cells, {nin} inputs, {nout} outputs")
    for s in skipped:
        print("  SKIPPED", s)

if __name__ == "__main__":
    main()
