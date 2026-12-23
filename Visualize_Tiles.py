# ---------- USAGE ----------
#   python3 Visualize_Tiles.py [out] [options]
#
#   no 'out'          -> layout.pdf in the current directory
#   out = name        -> Visuals/<name>.pdf
#   out = dir/x.pdf   -> exactly there (the folder is created). The router's -p option uses this.
#
# Options (they replace commenting / uncommenting lines in the script):
#   --show            open a window (matplotlib) after saving         (this was the commented-out plt.show())
#   --open            open the saved PDF in the system's PDF viewer
#   --no-pdf          do not write a PDF (use together with --show)
#   --legend          add a layer legend
#   --names           write the tile names
#   --all-labels      a net label on every tile (default: once per shape)
#   --no-nets         no net labels at all
#   --no-outlines     no thin outline round each shape
#   --boundaries      black edge on every tile
#   --planes DIR      where plane0_routed.sam .. plane2_routed.sam are (default SAM_Files)
#   --rect FILE       routed .rect file to take the diffusion contacts (ndc, pdc, psc, nsc) from. The tile planes do not hold
#                     them. Default: the .rect with the same name as the PDF, if it exists. --no-rect switches this off.
#
# Example:
#   python3 Visualize_Tiles.py out/cell.pdf --legend --open
# ----------------------------------------------------------------------

import argparse
import ast
import os

import Visualize_Common as vc


def load_tile_boxes(planes_dir, names):
    boxes = []
    for plane in range(3):
        with open(os.path.join(planes_dir, f"plane{plane}_routed.sam")) as f:
            for t in ast.literal_eval(f.read()):
                if not t["filled"] or t["layer"].lower() == "none":
                    continue
                net = str(t["net"]) if t["net"] != 0 else ""
                boxes.append(vc.Box(vc.tile_layer(t["layer"]), net, t["llx"], t["lly"], t["llx"] + t["wx"], t["lly"] + t["wy"],
                                    plane, t["name"] if names else ""))
    return boxes


# ---------- diffusion contacts from the routed .rect ----------
def read_rect_boxes(path):
    out, bbox = [], None
    with open(path) as f:
        for line in f:
            p = line.split()
            if len(p) >= 7 and p[0] == "rect":
                out.append((p[1], p[2], *map(int, p[3:7])))
    return out

def find_shift(tile_boxes, rect_rows):
    """The router dumps its planes before it moves the cell into the first quadrant, so the .rect can be shifted against the tiles.
    Match the mcons (else the poly contacts) of both to find the shift (dx, dy): rect = tile + shift."""
    for tile_layer, rect_layer in (("mcon", "mcon"), ("polycon", "pc")):
        tiles = {(b.x0, b.y0, b.x1, b.y1) for b in tile_boxes if b.layer == tile_layer}
        rects = {(r[2], r[3], r[4], r[5]) for r in rect_rows if r[1] == rect_layer}
        if not tiles or not rects:
            continue
        t0 = next(iter(sorted(tiles)))
        best = None
        for r in rects:
            dx, dy = r[0] - t0[0], r[1] - t0[1]
            score = sum((t[0] + dx, t[1] + dy, t[2] + dx, t[3] + dy) in rects for t in tiles)
            if best is None or score > best[0]:
                best = (score, dx, dy)
        if best and best[0] >= max(1, len(tiles) // 2):
            return best[1], best[2]
    return None

def contact_boxes(tile_boxes, rect_path):
    rows = read_rect_boxes(rect_path)
    shift = find_shift(tile_boxes, rows)
    if shift is None:
        print("note: could not line up", rect_path, "with the tile planes; diffusion contacts not drawn")
        return []
    dx, dy = shift
    cuts = []
    for net, layer, x0, y0, x1, y1 in rows:
        key = vc.rect_layer(layer)
        if key in vc.CUTS:
            cuts.append(vc.Box(key, net, x0 - dx, y0 - dy, x1 - dx, y1 - dy, 1))
    return cuts


def main():
    p = argparse.ArgumentParser(description="Draw the three tile planes of the last router run.")
    vc.add_common_arguments(p)
    p.add_argument("--planes", default="SAM_Files", help="folder with plane0_routed.sam .. plane2_routed.sam")
    p.add_argument("--rect", help="routed .rect to take the diffusion contacts from")
    p.add_argument("--no-rect", action="store_true", help="do not draw the diffusion contacts")
    p.add_argument("--names", action="store_true", help="write the tile names")
    p.add_argument("--all-labels", action="store_true", help="a net label on every tile, not once per shape")
    args = p.parse_args()

    vc.use_backend(args.show)
    import matplotlib.pyplot as plt

    path = vc.output_path(args.out, "layout.pdf")
    boxes = load_tile_boxes(args.planes, args.names)
    rect_path = args.rect or os.path.splitext(path)[0] + ".rect"
    if not args.no_rect and os.path.exists(rect_path):
        cuts = contact_boxes(boxes, rect_path)
        if cuts:
            boxes = [b for b in boxes if b.layer != "librdrcon"] + cuts          # exact cuts replace the "li under a cut" tiles
    opts = dict(boundaries=args.boundaries, names=args.names, outlines=not args.no_outlines,
                nets=not args.no_nets, label_once=not args.all_labels)

    fig, ax = plt.subplots(figsize=(12, 9))
    vc.draw_boxes(ax, boxes, opts)
    vc.draw_outlines_and_labels(ax, boxes, opts)
    vc.fit_axes(ax, boxes)
    ax.set_title("Corner Stitch Layout (3 planes)")
    if args.legend:
        vc.draw_legend(ax, boxes)
    vc.finish(fig, path, args)


if __name__ == "__main__":
    main()
