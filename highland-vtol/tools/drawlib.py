"""Small drawing library: views are projected from the CAD solid (hidden lines removed), so the drawing matches the model.
Units mm. Sheet A3 landscape 420 x 297. First-angle projection."""
import math, os, textwrap
import numpy as np
import cadquery as cq
import ezdxf
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from OCP.HLRBRep import HLRBRep_Algo, HLRBRep_HLRToShape
from OCP.HLRAlgo import HLRAlgo_Projector
from OCP.gp import gp_Ax2, gp_Pnt, gp_Dir
from OCP.BRepAdaptor import BRepAdaptor_Surface, BRepAdaptor_Curve
from OCP.GeomAbs import GeomAbs_Cylinder, GeomAbs_Plane, GeomAbs_Circle
from OCP.GCPnts import GCPnts_TangentialDeflection
V = cq.Vector
PT = 72 / 25.4                                     # points per mm
STY = {"VIS": dict(c="#111111", lw=0.5, ls="-"), "HID": dict(c="#777777", lw=0.25, ls=(0, (3, 2))), "DIM": dict(c="#1f4e8c", lw=0.18, ls="-"),
       "THIN": dict(c="#111111", lw=0.18, ls="-"), "BORDER": dict(c="#111111", lw=0.7, ls="-"), "RED": dict(c="#b3261e", lw=0.35, ls="-"),
       "CL": dict(c="#777777", lw=0.18, ls=(0, (8, 2, 1, 2)))}
DXF_LAYERS = {"VIS": (7, "CONTINUOUS"), "HID": (8, "HIDDEN"), "DIM": (5, "CONTINUOUS"), "THIN": (7, "CONTINUOUS"), "BORDER": (7, "CONTINUOUS"),
              "TEXT": (7, "CONTINUOUS"), "RED": (1, "CONTINUOUS"), "CL": (8, "CENTER")}


class Sheet:
    def __init__(self, w=420.0, h=297.0):
        self.w, self.h = w, h; self.items = []

    def line(self, pts, layer="VIS"):
        if len(pts) >= 2: self.items.append(("L", [tuple(map(float, p)) for p in pts], layer))

    def rect(self, x0, y0, x1, y1, layer="THIN", fill=None):
        self.items.append(("R", (x0, y0, x1, y1), layer, fill))

    def circle(self, x, y, r, layer="VIS", fill=None):
        self.items.append(("C", (x, y, r), layer, fill))

    def text(self, x, y, s, size=2.5, ha="left", va="baseline", bold=False, layer="TEXT", rot=0.0, color="#111111"):
        self.items.append(("T", (x, y), str(s), size, ha, va, bold, layer, rot, color))

    def poly(self, pts, layer="VIS", fill=None):
        self.items.append(("P", [tuple(map(float, p)) for p in pts], layer, fill))

    # ---------------------------------------------------------------- output
    def draw_mpl(self, fig):
        ax = fig.add_axes([0, 0, 1, 1]); ax.set_xlim(0, self.w); ax.set_ylim(0, self.h); ax.set_aspect("equal"); ax.axis("off")
        for it in self.items:
            k = it[0]
            if k == "L":
                st = STY.get(it[2], STY["VIS"]); xs, ys = zip(*it[1]); ax.plot(xs, ys, color=st["c"], lw=st["lw"] * PT, ls=st["ls"], solid_capstyle="round")
            elif k == "R":
                x0, y0, x1, y1 = it[1]; st = STY.get(it[2], STY["THIN"])
                ax.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0, fill=it[3] is not None, fc=it[3] or "none", ec=st["c"], lw=st["lw"] * PT))
            elif k == "C":
                x, y, r = it[1]; st = STY.get(it[2], STY["VIS"])
                ax.add_patch(plt.Circle((x, y), r, fill=it[3] is not None, fc=it[3] or "none", ec=st["c"], lw=st["lw"] * PT))
            elif k == "P":
                st = STY.get(it[2], STY["VIS"]); ax.add_patch(plt.Polygon(it[1], closed=True, fill=it[3] is not None, fc=it[3] or "none", ec=st["c"], lw=st["lw"] * PT))
            elif k == "T":
                (x, y), s, size, ha, va, bold, layer, rot, color = it[1:]
                ax.text(x, y, s, fontsize=size * PT / 0.72 * 0.72, ha=ha, va=va, fontweight="bold" if bold else "normal", rotation=rot, color=color, family="DejaVu Sans")

    def save_pdf(self, path=None, pages=None):
        fig = plt.figure(figsize=(self.w / 25.4, self.h / 25.4)); self.draw_mpl(fig)
        if pages is not None: pages.savefig(fig)
        if path: fig.savefig(path)
        plt.close(fig)

    def save_dxf(self, path):
        d = ezdxf.new("R2010", setup=True); d.units = ezdxf.units.MM
        for n, (c, lt) in DXF_LAYERS.items():
            if n not in d.layers: d.layers.add(n, color=c, linetype=lt)
        m = d.modelspace()
        for it in self.items:
            k = it[0]
            if k == "L": m.add_lwpolyline(it[1], dxfattribs={"layer": it[2]})
            elif k == "R":
                x0, y0, x1, y1 = it[1]; m.add_lwpolyline([(x0, y0), (x1, y0), (x1, y1), (x0, y1)], close=True, dxfattribs={"layer": it[2]})
            elif k == "C": m.add_circle(it[1][:2], it[1][2], dxfattribs={"layer": it[2]})
            elif k == "P": m.add_lwpolyline(it[1], close=True, dxfattribs={"layer": it[2]})
            elif k == "T":
                (x, y), s, size, ha, va, bold, layer, rot, color = it[1:]
                al = {("left", "baseline"): "LEFT", ("center", "baseline"): "CENTER", ("right", "baseline"): "RIGHT"}.get((ha, va), None)
                for j, ln in enumerate(s.split("\n")):
                    t = m.add_text(ln, dxfattribs={"layer": "TEXT", "height": size, "rotation": rot})
                    yy = y - j * size * 1.5
                    if va == "center": yy -= size * 0.35
                    if va == "top": yy -= size
                    t.set_placement((x, yy), align=ezdxf.enums.TextEntityAlignment[al or ("LEFT" if ha == "left" else "CENTER" if ha == "center" else "RIGHT")])
        d.saveas(path)
VIEWS = {"front": ((0, -1, 0), (1, 0, 0)), "top": ((0, 0, 1), (1, 0, 0)), "left": ((-1, 0, 0), (0, -1, 0)),
         "iso": ((1, -1, 1), (1, 1, 0))}


def _disc(e):
    ad = BRepAdaptor_Curve(e.wrapped)
    try:
        d = GCPnts_TangentialDeflection(ad, 0.2, 0.15)
        pts = [(d.Value(i).X(), d.Value(i).Y()) for i in range(1, d.NbPoints() + 1)]
    except Exception:
        pts = [tuple(e.positionAt(t).toTuple()[:2]) for t in np.linspace(0, 1, 16)]
    return pts


def hlr(shape, view, hidden=True):
    d, xd = VIEWS[view]
    d = np.array(d, float) / np.linalg.norm(d); xd = np.array(xd, float) / np.linalg.norm(xd)
    a = HLRBRep_Algo(); a.Add(shape.wrapped)
    a.Projector(HLRAlgo_Projector(gp_Ax2(gp_Pnt(0, 0, 0), gp_Dir(*d), gp_Dir(*xd)))); a.Update(); a.Hide()
    h = HLRBRep_HLRToShape(a); out = {"vis": [], "hid": []}
    groups = [("vis", h.VCompound()), ("vis", h.OutLineVCompound())] + ([("hid", h.HCompound())] if hidden else [])
    for nm, comp in groups:
        if comp.IsNull(): continue
        for e in cq.Shape.cast(comp).Edges():
            p = _disc(e)
            if len(p) >= 2: out[nm].append(p)
    return out


def bbox2(segs):
    pts = np.array([p for s in segs["vis"] + segs["hid"] for p in s]) if (segs["vis"] or segs["hid"]) else np.zeros((1, 2))
    return pts.min(0), pts.max(0)
STD_SCALES = [1, 2, 2.5, 5, 10, 20, 25, 50, 100]


def dim_h(sh, xa, xb, y, yref_a, yref_b, label, size=2.2):
    sh.line([(xa, yref_a), (xa, y - 1.5)], "DIM"); sh.line([(xb, yref_b), (xb, y - 1.5)], "DIM"); sh.line([(xa, y), (xb, y)], "DIM")
    for x, s in ((xa, 1), (xb, -1)): sh.poly([(x, y), (x + s * 2.2, y + 0.6), (x + s * 2.2, y - 0.6)], "DIM", fill="#1f4e8c")
    sh.text((xa + xb) / 2, y + 0.8, label, size, ha="center", color="#1f4e8c")


def dim_v(sh, ya, yb, x, xref_a, xref_b, label, size=2.2):
    sh.line([(xref_a, ya), (x - 1.5, ya)], "DIM"); sh.line([(xref_b, yb), (x - 1.5, yb)], "DIM"); sh.line([(x, ya), (x, yb)], "DIM")
    for y, s in ((ya, 1), (yb, -1)): sh.poly([(x, y), (x + 0.6, y + s * 2.2), (x - 0.6, y + s * 2.2)], "DIM", fill="#1f4e8c")
    sh.text(x - 0.8, (ya + yb) / 2, label, size, ha="center", va="center", rot=90, color="#1f4e8c")


def place(sh, segs, scale, cx, cy, hidden=True):
    """draw projected segments centred at (cx, cy) on the sheet; return sheet transform"""
    lo, hi = bbox2(segs); mid = (lo + hi) / 2
    T = lambda p: (cx + (p[0] - mid[0]) / scale, cy + (p[1] - mid[1]) / scale)
    for s in segs["vis"]: sh.line([T(p) for p in s], "VIS")
    if hidden:
        for s in segs["hid"]: sh.line([T(p) for p in s], "HID")
    return T, lo, hi


def table(sh, x, y, cols, rows, widths, size=1.8, head_fill="#e8edf2", max_rows=None, wrap=None):
    """simple ruled table; returns the y below it. wrap: per-column char widths for wrapping."""
    rows = rows[:max_rows] if max_rows else rows
    lh = size * 1.45
    def cell_lines(r):
        return [textwrap.wrap(str(c), wrap[i]) if wrap and wrap[i] else [str(c)] for i, c in enumerate(r)]
    hl = cell_lines(cols); hh = max(len(c) for c in hl) * lh + 1.2
    sh.rect(x, y - hh, x + sum(widths), y, "THIN", fill=head_fill); xx = x
    for i, c in enumerate(hl):
        for j, ln in enumerate(c): sh.text(xx + 0.8, y - 1.2 - size - j * lh + 0.4, ln, size, bold=True)
        xx += widths[i]
    y -= hh
    for r in rows:
        cl = cell_lines(r); rh = max(1, max(len(c) for c in cl)) * lh + 1.0
        sh.rect(x, y - rh, x + sum(widths), y, "THIN"); xx = x
        for i, c in enumerate(cl):
            for j, ln in enumerate(c): sh.text(xx + 0.8, y - 1.0 - size - j * lh + 0.4, ln, size)
            if i: sh.line([(xx, y), (xx, y - rh)], "THIN")
            xx += widths[i]
        y -= rh
    return y
