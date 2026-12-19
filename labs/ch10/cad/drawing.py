"""TechDraw drawing of RD-2's motor mount: three views, dimensions, ISO title block (Chapter 10).

Needs the FreeCAD window (PDF/SVG export is a GUI function):
    tools/freecad/fc.sh freecad labs/ch10/cad/drawing.py        after motor_mount.py has run
or in FreeCAD: open results/motor_mount.FCStd, then Macro > Macros... > drawing.py > Execute.
Writes results/motor_mount_drawing.pdf and .svg, and adds the page to motor_mount.FCStd.

Dimensions are attached to geometry found by position (hole centres, outer edges), not by fixed
edge numbers, so they survive a change in Params as long as the features stay.
"""
import os

import FreeCAD as App
import FreeCADGui as Gui
from PySide import QtCore

HERE = os.path.dirname(os.path.abspath(__file__))
FCSTD = os.path.join(HERE, "results", "motor_mount.FCStd")
OUT = os.path.join(HERE, "results", "motor_mount_drawing")
TPL = "Mod/TechDraw/Templates/ISO/A4_Landscape_ISO5457_minimal.svg"
TITLE = {"title": "RD-2 motor mount", "drawing_number": "RD2-MM-01", "revision_index": "B",
         "date_of_issue": "2026-12-16", "scale": "2 : 1", "sheet_number": "1/1",
         "creator": "DroneTech, Ch 10", "approval_person": "-", "part_material": "PA12-CF, printed, 4 off",
         "general_tolerances": "ISO 2768-m", "legal_owner_1": "DroneTech book",
         "legal_owner_2": "RD-2 frame", "legal_owner_3": "", "legal_owner_4": "",
         "language_code": "en", "document_type": "Part drawing"}


def edges(view):
    out, i = [], 0
    while True:
        try:
            out.append((i, view.getEdgeByIndex(i)))
        except Exception:
            return out
        i += 1


def vertices(view):
    out, i = [], 0
    while True:
        try:
            out.append((i, view.getVertexByIndex(i).Point))
        except Exception:
            return out
        i += 1


def circles(view, r):
    return [(i, e.Curve.Center) for i, e in edges(view)
            if hasattr(e.Curve, "Radius") and abs(e.Curve.Radius - r) < 0.05 and e.isClosed()]


def vertex_at(view, p, tol=0.05):
    for i, q in vertices(view):
        if abs(q.x - p.x) < tol and abs(q.y - p.y) < tol:
            return f"Vertex{i}"
    raise LookupError(f"no vertex at {p}")


def lines(view, vertical):
    out = []
    for i, e in edges(view):
        if type(e.Curve).__name__ != "Line":
            continue
        a, b = e.Vertexes[0].Point, e.Vertexes[-1].Point
        if vertical and abs(a.x - b.x) < 1e-6:
            out.append((i, a.x, abs(a.y - b.y)))
        if not vertical and abs(a.y - b.y) < 1e-6:
            out.append((i, a.y, abs(a.x - b.x)))
    return out


def dim(doc, page, view, kind, refs, x, y, fmt=None):
    d = doc.addObject("TechDraw::DrawViewDimension", "Dim")
    d.Type = kind
    d.References2D = [(view, r) for r in refs]
    if fmt:
        d.FormatSpec = fmt
    d.Arbitrary = False
    page.addView(d)
    d.X, d.Y = x, y
    return d


def build():
    doc = App.openDocument(FCSTD)
    order = {"TechDraw::DrawPage": 2, "TechDraw::DrawSVGTemplate": 3, "TechDraw::DrawViewPart": 1}
    old = sorted((o for o in doc.Objects if o.TypeId.startswith("TechDraw::")),
                 key=lambda o: order.get(o.TypeId, 0))   # rerun-safe: dimensions, views, page, template
    for name in [o.Name for o in old]:
        if doc.getObject(name) is not None:
            doc.removeObject(name)
    body = doc.getObject("MotorMount")
    page = doc.addObject("TechDraw::DrawPage", "Drawing")
    tpl = doc.addObject("TechDraw::DrawSVGTemplate", "Template")
    tpl.Template = App.getResourceDir() + TPL
    page.Template = tpl
    tpl.EditableTexts = {**tpl.EditableTexts, **TITLE}

    def view(name, direction, xdir, x, y, hidden):
        v = doc.addObject("TechDraw::DrawViewPart", name)
        page.addView(v)
        v.Source = [body]
        v.Direction, v.XDirection = App.Vector(*direction), App.Vector(*xdir)
        v.ScaleType, v.Scale = "Custom", 2.0
        v.X, v.Y = x, y                                  # page mm from the bottom-left corner
        v.HardHidden = hidden                            # hidden edges as dashed lines
        return v

    # First-angle projection (BIS SP 46 / ISO method E): the plan goes BELOW the front view and the
    # view from the left goes on the RIGHT. Direction points from the part towards the viewer.
    # The front view looks along the arm (at the bore), so the long side shows in plan and side view.
    front = view("Front", (-1, 0, 0), (0, -1, 0), 70, 160, False)   # along the arm: bore, socket, plate
    top = view("Plan", (0, 0, 1), (0, -1, 0), 70, 76, False)        # from above: motor holes
    side = view("Side", (0, 1, 0), (-1, 0, 0), 205, 160, True)      # from the left: socket length
    doc.recompute()
    return doc, page, (top, front, side)


def ready(views):
    """In the FreeCAD window the views' hidden lines are computed in a background thread."""
    return all(len(edges(v)) > 4 for v in views)


def dimension(doc, page, views):
    top, front, side = views
    ref = []                                             # dims that get a horizontal leader label

    # plan (motor end up): motor screw pattern, holes, overall length. Offsets: page mm from view centre.
    m3 = circles(top, 1.6)
    along = sorted([c for c in m3 if abs(c[1].x) < 0.05], key=lambda c: c[1].y)    # along the arm
    across = sorted([c for c in m3 if abs(c[1].x) > 1], key=lambda c: c[1].x)
    dim(doc, page, top, "DistanceY", [vertex_at(top, along[0][1]), vertex_at(top, along[-1][1])], 42, 13, "%.0f")
    dim(doc, page, top, "DistanceX", [vertex_at(top, across[0][1]), vertex_at(top, across[-1][1])], 0, -55,
        "%.0f")
    h = sorted(lines(top, False), key=lambda t: t[1])
    dim(doc, page, top, "DistanceY", [f"Edge{h[0][0]}", f"Edge{h[-1][0]}"], -46, 0, "%.0f")
    ref.append(dim(doc, page, top, "Diameter", [f"Edge{across[-1][0]}"], 58, 40, "4× ⌀%.1f"))
    big = circles(top, 4.0)
    ref.append(dim(doc, page, top, "Diameter", [f"Edge{big[0][0]}"], 58, 26, "⌀%.0f"))
    light = sorted(circles(top, 3.0), key=lambda c: (c[1].y, c[1].x))
    ref.append(dim(doc, page, top, "Diameter", [f"Edge{light[-1][0]}"], 58, 54, "4× ⌀%.0f"))

    # front (looking along the arm): plate width, overall height, plate thickness, bore, socket
    fh = sorted(lines(front, False), key=lambda t: t[1])
    fv = sorted(lines(front, True), key=lambda t: t[1])
    dim(doc, page, front, "DistanceX", [f"Edge{fv[0][0]}", f"Edge{fv[-1][0]}"], 0, 36, "%.0f")
    bore = circles(front, 10.0)
    dim(doc, page, front, "DistanceY", [f"Edge{fh[-1][0]}", vertex_at(front, bore[0][1])], -46, 0, "%.0f")
    ys = sorted({round(t[1], 2) for t in fh})
    under = [t for t in fh if abs(t[1] - ys[-2]) < 0.01]       # plate underside, seen between socket and rib
    if under and ys[-1] - ys[-2] < 4:
        dim(doc, page, front, "DistanceY", [f"Edge{fh[-1][0]}", f"Edge{under[-1][0]}"], 44, 24, "%.0f")
    ref.append(dim(doc, page, front, "Diameter", [f"Edge{bore[0][0]}"], 60, -4, "⌀%.0f"))
    outer = [(i, e) for i, e in edges(front) if hasattr(e.Curve, "Radius") and abs(e.Curve.Radius - 13) < 0.05]
    if outer:
        ref.append(dim(doc, page, front, "Radius", [f"Edge{outer[0][0]}"], 60, -16, "R%.0f"))

    # side: overall length and socket length
    sv = sorted([t for t in lines(side, True) if t[2] > 5], key=lambda t: t[1])
    dim(doc, page, side, "DistanceX", [f"Edge{sv[0][0]}", f"Edge{sv[-1][0]}"], 0, 36, "%.0f")
    sock_end = min(sv[:-1], key=lambda t: abs(t[1] - (sv[-1][1] - 16)))
    dim(doc, page, side, "DistanceX", [f"Edge{sock_end[0]}", f"Edge{sv[-1][0]}"], 31, -36, "%.0f")
    sh_ = sorted(lines(side, False), key=lambda t: t[1])
    dim(doc, page, side, "DistanceY", [f"Edge{sh_[0][0]}", f"Edge{sh_[-1][0]}"], 58, 0, "%.0f")
    for d in ref:
        d.ViewObject.StandardAndStyle = "ISO Referencing"

    note = doc.addObject("TechDraw::DrawViewAnnotation", "Notes")
    page.addView(note)
    note.Text = ["NOTES",
                 "1  Print flat on the plate face: 0.2 mm layers,",
                 "    4 perimeters, 50 % gyroid infill.",
                 "2  Bore: slide fit on the 20 mm CF arm tube;",
                 "    bond with epoxy, add one M3 cross pin.",
                 "3  Lightening holes on a 23 mm square.",
                 "4  Plate corners R3. Break sharp edges 0.5.",
                 "5  First-angle projection. Dimensions in mm."]
    note.TextSize = 3.5
    note.X, note.Y = 212, 92
    doc.recompute()


def export(doc, page):
    import TechDrawGui
    page.ViewObject.doubleClicked()                      # open the page so it is drawn
    Gui.updateGui()
    TechDrawGui.exportPageAsPdf(page, OUT + ".pdf")
    TechDrawGui.exportPageAsSvg(page, OUT + ".svg")
    doc.save()
    print("written", OUT + ".pdf and .svg")


def run():
    doc, page, views = build()
    wait(doc, page, views, 0)


def wait(doc, page, views, n):
    Gui.updateGui()
    if not ready(views) and n < 60:
        QtCore.QTimer.singleShot(500, lambda: wait(doc, page, views, n + 1))
        return
    dimension(doc, page, views)
    QtCore.QTimer.singleShot(1500, lambda: finish(doc, page))


def finish(doc, page):
    export(doc, page)
    if os.environ.get("KEEP_OPEN") != "1":
        App.closeDocument(doc.Name)
        Gui.getMainWindow().close()


QtCore.QTimer.singleShot(2500, run)
