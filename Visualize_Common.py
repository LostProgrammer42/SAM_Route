# Visualize_Common.py
# Drawing code shared by Visualize_Tiles.py (draws the router's tile planes) and Visualize_Rect.py (draws a .rect file).
# Colours follow the original Visualize_Tiles.py; the extra layers (well taps, diffusion contacts, wells) are added here.
#
# How you'd explain it: every input is turned into a list of Box (layer, net, rectangle, plane). One function draws boxes,
# outlines and net labels, one fits the axes, one saves / shows / opens the PDF. The two scripts only read their input.

import os
import subprocess
import sys
from dataclasses import dataclass


# ---------- BOXES ----------
@dataclass
class Box:
    layer: str          # canonical layer key, see STYLE
    net: str            # net label ("" = none)
    x0: float
    y0: float
    x1: float
    y1: float
    plane: int = 0      # 0 = poly / diffusion level, 1 = li, 2 = met1 (decides alpha and drawing order)
    name: str = ""      # tile name (Visualize_Tiles.py --names)


# ---------- COLOURS ----------
# key: (colour, hatch, plane override or None, text in the legend)
# Colours of the first group are the ones of the old Visualize_Tiles.py.
STYLE = {
    "ndiff":     ("green",    None,   None, "ndiffusion"),
    "pdiff":     ("blue",     None,   None, "pdiffusion"),
    "ntrans":    ("#006400",  None,   None, "ntransistor"),
    "ptrans":    ("#00008B",  None,   None, "ptransistor"),
    "poly":      ("red",      None,   None, "polysilicon"),
    "li":        ("#ECBA6F",  None,   1,    "li"),
    "met1":      ("purple",   None,   2,    "met1"),
    "polycon":   ("#12A7BB",  "xxxx", None, "poly contact (pc)"),
    "mcon":      ("#6D2483",  "xxxx", 2,    "mcon"),
    "left":      ("orange",   None,   None, "left"),
    "right":     ("cyan",     None,   None, "right"),
    "top":       ("pink",     None,   None, "top"),
    "bottom":    ("black",    None,   None, "bottom"),
    # new: diffusion contacts, well taps, wells
    "ndc":       ("#2E7D32",  "xxxx", None, "n diffusion contact (ndc)"),
    "pdc":       ("#3949AB",  "xxxx", None, "p diffusion contact (pdc)"),
    "ptap":      ("#8DB6FF",  "////", None, "p+ tap (ppdiff)"),
    "ntap":      ("#9BE29B",  "\\\\\\\\", None, "n+ tap (nndiff)"),
    "ptapcon":   ("#1A237E",  "xxxx", None, "p tap contact (psc)"),
    "ntapcon":   ("#1B5E20",  "xxxx", None, "n tap contact (nsc)"),
    "nwell":     ("#FFE9A8",  None,   None, "nwell"),
    "pwell":     ("#F4C6D7",  None,   None, "pwell"),
    "librdrcon": ("#B8860B",  "xx",   1,    "li under a cut"),
    "other":     ("gray",     None,   None, "other"),
}
CUTS = ("ndc", "pdc", "ptapcon", "ntapcon")     # cuts that the tile planes do not hold; Visualize_Tiles.py takes them from the .rect
PLANE_ALPHA = {0: 0.60, 1: 0.45, 2: 0.30}
WELLS = ("nwell", "pwell")

# .rect layer names -> canonical keys. The names are the ones of sky130l (layout.conf): m1 is li and m2 is met1.
# For another PDK edit this table (or the first two lines).
RECT_LAYERS = {
    "ndiffusion": "ndiff", "pdiffusion": "pdiff", "ntransistor": "ntrans", "ptransistor": "ptrans",
    "polysilicon": "poly", "ppdiff": "ptap", "nndiff": "ntap",
    "pc": "polycon", "ndc": "ndc", "pdc": "pdc", "psc": "ptapcon", "nsc": "ntapcon", "mcon": "mcon",
    "m1": "li", "m2": "met1", "nwell": "nwell", "pwell": "pwell",
}

def tile_layer(name):
    """Canonical key of a layer name in the tile planes."""
    n = name.lower()
    if n in ("ndiff", "pdiff", "li", "polycon", "mcon", "librdrcon", "left", "right", "top", "bottom"):
        return n
    if n == "ntransistor": return "ntrans"
    if n == "ptransistor": return "ptrans"
    if n == "polysilicon": return "poly"
    if n.startswith("m"): return "met1"          # m1, m2 ... of the tile planes (li is called "li" there)
    return "other"

def rect_layer(name):
    return RECT_LAYERS.get(name, "other")

def plane_of(layer):
    override = STYLE[layer][2]
    return 0 if override is None else override


# ---------- DRAWING ----------
def use_backend(show):
    """Call before anything imports pyplot: a window only when --show is asked for, otherwise a file-only backend."""
    import matplotlib
    if not show:
        matplotlib.use("Agg")

def draw_boxes(ax, boxes, opts):
    from matplotlib.patches import Rectangle
    for b in boxes:
        color, hatch, _, _ = STYLE[b.layer]
        wells = b.layer in WELLS
        cut = b.layer in CUTS
        alpha = 0.35 if wells else (0.85 if cut else PLANE_ALPHA[b.plane])
        dim = opts.get("highlight") and b.net != opts["highlight"] and b.layer in ("li", "met1", "mcon")
        ax.add_patch(Rectangle(
            (b.x0, b.y0), b.x1 - b.x0, b.y1 - b.y0,
            linewidth=0.5,
            edgecolor="black" if opts.get("boundaries") else (color if opts.get("edge_color", True) else "none"),
            facecolor=color, hatch=hatch, alpha=0.12 if dim else alpha,
            zorder=-5 if wells else (18 if cut else 10 + b.plane)))
        if opts.get("names") and b.name:
            ax.text((b.x0 + b.x1) / 2, (b.y0 + b.y1) / 2, b.name, ha="center", va="center", fontsize=7, zorder=30)

# A shape is drawn as several boxes (tiles). To draw it as one shape we put every unit square of one (plane, layer, net)
# in a set, find the groups of squares that touch, draw the line where a square of the group meets one that is not in it,
# and write the net label once per group.
def shape_cells(boxes):
    cells = {}
    for b in boxes:
        if b.layer in WELLS:
            continue
        c = cells.setdefault((b.plane, b.layer, b.net), set())
        for x in range(int(round(b.x0)), int(round(b.x1))):
            for y in range(int(round(b.y0)), int(round(b.y1))):
                c.add((x, y))
    return cells

def split_into_shapes(cells):
    shapes, seen = [], set()
    for start in cells:
        if start in seen:
            continue
        shape, stack = set(), [start]
        seen.add(start)
        while stack:
            x, y = stack.pop()
            shape.add((x, y))
            for n in ((x + 1, y), (x - 1, y), (x, y + 1), (x, y - 1)):
                if n in cells and n not in seen:
                    seen.add(n)
                    stack.append(n)
        shapes.append(shape)
    return shapes

def outline_segments(shape):
    """Unit edges where the shape ends, joined into straight runs."""
    horiz, vert = {}, {}
    for (x, y) in shape:
        if (x, y - 1) not in shape: horiz.setdefault(y, []).append(x)
        if (x, y + 1) not in shape: horiz.setdefault(y + 1, []).append(x)
        if (x - 1, y) not in shape: vert.setdefault(x, []).append(y)
        if (x + 1, y) not in shape: vert.setdefault(x + 1, []).append(y)
    segs = []
    for fixed, vals, is_h in [(k, v, True) for k, v in horiz.items()] + [(k, v, False) for k, v in vert.items()]:
        vals = sorted(vals)
        start = prev = vals[0]
        for v in vals[1:] + [None]:
            if v is None or v != prev + 1:
                segs.append(((start, fixed), (prev + 1, fixed)) if is_h else ((fixed, start), (fixed, prev + 1)))
                if v is not None: start = v
            if v is not None: prev = v
    return segs

def label_spot(shape):
    """A point inside the shape, near the middle of its box."""
    xs = [c[0] for c in shape]; ys = [c[1] for c in shape]
    mx, my = (min(xs) + max(xs) + 1) / 2, (min(ys) + max(ys) + 1) / 2
    x, y = min(shape, key=lambda c: (c[0] + 0.5 - mx) ** 2 + (c[1] + 0.5 - my) ** 2)
    return x + 0.5, y + 0.5

def draw_outlines_and_labels(ax, boxes, opts):
    """Thin outline round every shape, and the net name once per shape. A name is not repeated where the same name is already
    written close by (the pad, its li and its diffusion all carry the same net), and contacts get no name."""
    want_outline, want_label = opts.get("outlines", True), opts.get("nets", True) and opts.get("label_once", True)
    if not (want_outline or want_label):
        return
    written = []                                                       # (text, x, y) of the labels already placed
    items = sorted(shape_cells(boxes).items(), key=lambda kv: -kv[0][0])   # top plane first: its label wins
    for (plane, layer, net), cells in items:
        is_cut = layer in CUTS or layer in ("mcon", "polycon", "librdrcon")
        for shape in split_into_shapes(cells):
            if want_outline:
                for (a, b) in outline_segments(shape):
                    ax.plot([a[0], b[0]], [a[1], b[1]], color="black", linewidth=0.5, alpha=0.7,
                            solid_capstyle="butt", zorder=(19 if layer in CUTS else 15 + plane))
            if want_label and net not in ("", "0") and not is_cut:
                lx, ly = label_spot(shape)
                if any(t == net and abs(x - lx) < 4 and abs(y - ly) < 4 for t, x, y in written):
                    continue
                written.append((net, lx, ly))
                ax.text(lx, ly, net, ha="center", va="center", fontsize=8, color="black", zorder=25)

def draw_bbox(ax, bbox):
    from matplotlib.patches import Rectangle
    if bbox:
        x0, y0, x1, y1 = bbox
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, edgecolor="black", linestyle="--", linewidth=0.8, zorder=40))

def fit_axes(ax, boxes, bbox=None, margin=5):
    ax.set_aspect("equal", adjustable="box")
    ax.set_xlabel("x")
    ax.set_ylabel("y")
    pts = [b for b in boxes if b.layer not in WELLS] or boxes
    xs = [b.x0 for b in pts] + [b.x1 for b in pts]
    ys = [b.y0 for b in pts] + [b.y1 for b in pts]
    if bbox:
        xs += [bbox[0], bbox[2]]; ys += [bbox[1], bbox[3]]
    ax.set_xlim(min(xs) - margin, max(xs) + margin)
    ax.set_ylim(min(ys) - margin, max(ys) + margin)

def draw_legend(ax, boxes):
    from matplotlib.patches import Patch
    present = []
    for b in boxes:
        if b.layer not in present:
            present.append(b.layer)
    handles = [Patch(facecolor=STYLE[l][0], hatch=STYLE[l][1], alpha=PLANE_ALPHA[plane_of(l)],
                     edgecolor=(0, 0, 0, 0.3) if STYLE[l][1] else (0, 0, 0, 0), linewidth=0, label=STYLE[l][3]) for l in present]
    ax.legend(handles=handles, title="Layers", loc="upper left", bbox_to_anchor=(1.02, 1), fontsize=11, title_fontsize=13,
              handlelength=2.2, handleheight=1.3, handletextpad=0.8, borderpad=1.2, labelspacing=0.8, frameon=True)


# ---------- OUTPUT ----------
def output_path(arg, default_pdf):
    """Same naming as the old script: nothing -> default_pdf, 'name' -> Visuals/name.pdf, 'dir/x.pdf' -> exactly that."""
    if arg is None:
        path = default_pdf
    elif arg.endswith(".pdf"):
        path = arg
    else:
        path = os.path.join("Visuals", arg + ".pdf")
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    return path

def open_in_viewer(path):
    """The default PDF viewer of the system (xdg-open / open / start)."""
    try:
        if sys.platform.startswith("win"):
            os.startfile(path)                                   # type: ignore[attr-defined]
        else:
            subprocess.Popen(["open" if sys.platform == "darwin" else "xdg-open", path],
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    except Exception as e:
        print(f"could not open {path}: {e}")

def finish(fig, path, args):
    """Save the PDF (unless --no-pdf), then show a window (--show) and/or open the file in the viewer (--open)."""
    import matplotlib.pyplot as plt
    if not args.no_pdf:
        fig.savefig(path, bbox_inches="tight", facecolor="white", format="pdf")
        print("wrote", path)
    if args.open and not args.no_pdf:
        open_in_viewer(path)
    if args.show:
        plt.show()

def add_common_arguments(p):
    p.add_argument("out", nargs="?", help="nothing: default name; 'name': Visuals/name.pdf; 'dir/x.pdf': exactly there")
    p.add_argument("--show", action="store_true", help="open a window (matplotlib) after saving")
    p.add_argument("--open", action="store_true", help="open the saved PDF in the system's PDF viewer")
    p.add_argument("--no-pdf", action="store_true", help="do not write a PDF (use with --show)")
    p.add_argument("--legend", action="store_true", help="add a layer legend")
    p.add_argument("--no-outlines", action="store_true", help="no thin outline round each shape")
    p.add_argument("--no-nets", action="store_true", help="no net labels")
    p.add_argument("--boundaries", action="store_true", help="draw every box with a black edge")
