# ---------- USAGE ----------
#   python3 Visualize_Rect.py cell.rect [out] [options]
#
# Draws a .rect file (unrouted or routed) the way Visualize_Tiles.py draws the tile planes, with the same colours, and with every
# contact (pc, ndc, pdc, psc, nsc, mcon) and the well-tap layers. It needs nothing but the file.
#
#   no 'out'          -> <cell>_rect.pdf next to the .rect (the router's own picture is <cell>.pdf)
#   out = name        -> Visuals/<name>.pdf
#   out = dir/x.pdf   -> exactly there (the folder is created)
#
# Options:
#   --show            open a window (matplotlib) after saving
#   --open            open the saved PDF in the system's PDF viewer
#   --no-pdf          do not write a PDF (use together with --show)
#   --legend          add a layer legend
#   --net NAME        highlight one net: the li / met1 of other nets are faded
#   --no-nets         no net labels
#   --no-outlines     no thin outline round each shape
#   --boundaries      black edge on every box
#   --no-bbox         do not draw the cell outline (the `bbox` line, dashed)
#
# Layer names: sky130l ones (m1 = li, m2 = met1). For another PDK edit RECT_LAYERS in Visualize_Common.py.
# Example:
#   python3 Visualize_Rect.py Output_Rects/welltap_svt.rect --legend --open
# ----------------------------------------------------------------------

import argparse
import os

import Visualize_Common as vc


def load_rect(path):
    """Boxes of every `rect` line, and the `bbox` line (or None). inrect / outrect pin hints are not drawn."""
    boxes, bbox, unknown = [], None, set()
    with open(path) as f:
        for line in f:
            p = line.split()
            if not p:
                continue
            if p[0] == "bbox" and len(p) >= 5:
                bbox = tuple(map(int, p[1:5]))
            elif p[0] == "rect" and len(p) >= 7:
                layer = vc.rect_layer(p[2])
                if layer == "other":
                    unknown.add(p[2])
                net = "" if p[1] == "#" else p[1]
                boxes.append(vc.Box(layer, net, *map(int, p[3:7]), vc.plane_of(layer)))
    if unknown:
        print("note: layers drawn gray (not in RECT_LAYERS):", ", ".join(sorted(unknown)))
    return boxes, bbox


def main():
    p = argparse.ArgumentParser(description="Draw a .rect file.")
    p.add_argument("rect", help="the .rect file")
    vc.add_common_arguments(p)
    p.add_argument("--net", help="highlight one net")
    p.add_argument("--no-bbox", action="store_true", help="do not draw the cell outline")
    args = p.parse_args()

    vc.use_backend(args.show)
    import matplotlib.pyplot as plt

    path = vc.output_path(args.out, os.path.splitext(args.rect)[0] + "_rect.pdf")
    boxes, bbox = load_rect(args.rect)
    if not boxes:
        raise SystemExit(f"no rect lines in {args.rect}")
    opts = dict(boundaries=args.boundaries, outlines=not args.no_outlines, nets=not args.no_nets, highlight=args.net)

    fig, ax = plt.subplots(figsize=(12, 9))
    vc.draw_boxes(ax, boxes, opts)
    vc.draw_outlines_and_labels(ax, boxes, opts)
    if not args.no_bbox:
        vc.draw_bbox(ax, bbox)
    vc.fit_axes(ax, boxes, bbox)
    ax.set_title(os.path.basename(args.rect))
    if args.legend:
        vc.draw_legend(ax, boxes)
    vc.finish(fig, path, args)


if __name__ == "__main__":
    main()
