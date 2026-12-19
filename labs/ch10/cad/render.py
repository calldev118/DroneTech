"""Renders and screenshots of RD-2 for the book (Chapter 10). Runs inside the FreeCAD window.

    tools/freecad/fc.sh freecad labs/ch10/cad/render.py         (needs a display; the book used Xvfb :98)
or in FreeCAD: Macro > Macros... > render.py > Execute (after rd2_frame.py has written results/).

Writes PNGs to images/ch10/renders/ and images/ch10/screens/. Set RENDER=iso,exploded,... to
choose; the default makes them all. FreeCAD closes itself when done.
"""
import os
import sys
import time

sys.dont_write_bytecode = True       # FreeCAD's Python ignores PYTHONDONTWRITEBYTECODE

import FreeCAD as App
import FreeCADGui as Gui
from PySide import QtCore

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
REND = os.path.join(ROOT, "images", "ch10", "renders")
SCR = os.path.join(ROOT, "images", "ch10", "screens")
FCSTD = os.path.join(HERE, "results", "rd2_frame.FCStd")
WHAT = os.environ.get("RENDER", "iso,exploded,top,side,window,mount,partdesign,sketch,sheet,fea").split(",")
W, H = 3600, 2400

App.ParamGet("User parameter:BaseApp/Preferences/View").SetBool("ShowNaviCube", False)
App.ParamGet("User parameter:BaseApp/Preferences/View").SetBool("CornerCoordSystem", False)
App.ParamGet("User parameter:BaseApp/Preferences/Mod/Start").SetBool("ShowOnStartup", False)


def style(doc):
    for o in doc.Objects:
        if o.TypeId != "Part::Feature":
            continue
        vo = o.ViewObject
        col = tuple(float(c) for c in o.BookColor.split(","))
        vo.ShapeAppearance = [App.Material(DiffuseColor=col, AmbientColor=tuple(c * 0.6 for c in col),
                                           SpecularColor=(0.25, 0.25, 0.25), Shininess=0.25)]
        vo.DisplayMode = "Flat Lines"
        vo.LineWidth = 1.0
        vo.LineColor = (0.12, 0.12, 0.12) if sum(col) > 0.9 else (0.35, 0.35, 0.38)


def view(direction, up=(0, 0, 1)):
    v = Gui.ActiveDocument.mdiViewsOfType("Gui::View3DInventor")[0]
    v.setCameraType("Orthographic")
    v.setCameraOrientation(look_rotation(direction, up))
    v.fitAll()
    Gui.updateGui()
    return v


def look_rotation(direction, up):
    """Camera orientation (quaternion x, y, z, w) looking along `direction` with `up` up on the screen."""
    d = App.Vector(*direction).normalize()
    u = App.Vector(*up)
    right = d.cross(u).normalize()
    up2 = right.cross(d).normalize()
    m = App.Matrix(right.x, up2.x, -d.x, 0, right.y, up2.y, -d.y, 0, right.z, up2.z, -d.z, 0, 0, 0, 0, 1)
    return App.Rotation(m).Q


def save(v, path, w=W, h=H):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    # the off-screen image reuses the near/far clipping planes of the last on-screen frame:
    # draw the window first, or a camera saved in the file can slice through the part
    for _ in range(3):
        v.redraw()
        Gui.updateGui()
        QtCore.QCoreApplication.processEvents()
        time.sleep(0.05)
    v.saveImage(path, w, h, "White")
    print("saved", os.path.relpath(path, ROOT))


EXPLODE = [  # (name starts with, dz, radial mm along the arm)
    ("top plate", 75, 0), ("receiver", 105, 0), ("GNSS mast base", 110, 0), ("GNSS mast", 115, 0),
    ("GNSS receiver", 125, 0), ("arm clamp", 38, 0), ("standoff", 20, 0),
    ("arm tube", 0, 55), ("motor mount", 0, 90), ("motor", 25, 90), ("propeller", 55, 90),
    ("ESC", -25, 55), ("leg clamp", -18, 55), ("leg", -45, 55), ("foot", -60, 55),
    ("rail clamp", -18, 0), ("rail", -38, 0), ("battery tray", -58, 0), ("battery", -90, 0),
    ("gimbal plate", -58, 0), ("camera", -90, 0), ("FC board", 10, 0), ("FC electronics", 22, 0),
    ("grommet", 4, 0), ("bottom plate", 0, 0)]


def explode(doc):
    import math
    import sys
    sys.path.insert(0, os.path.join(HERE, "..", "layout"))
    import rd2_geometry as G
    for o in doc.Objects:
        if o.TypeId != "Part::Feature":
            continue
        lab = o.Label
        for key, dz, dr in EXPLODE:
            if lab.startswith(key):
                if lab.startswith("arm clamp") and lab.endswith("lower"):
                    dz = 0
                v = App.Vector(0, 0, dz)
                if dr:
                    i = int([w for w in lab.split() if w.isdigit()][0])
                    c, s = G.arm_dir(i)
                    v += App.Vector(dr * c, dr * s, 0)
                o.Placement.Base = o.Placement.Base + v
                break
    doc.recompute()


def run():
    doc = App.openDocument(FCSTD)
    Gui.ActiveDocument = Gui.getDocument(doc.Name)
    style(doc)
    Gui.updateGui()
    if "iso" in WHAT:
        save(view((-1.0, 0.75, -0.62)), os.path.join(REND, "rd2-iso.png"))
    if "top" in WHAT:
        save(view((0, 0, -1), up=(1, 0, 0)), os.path.join(REND, "rd2-top.png"))
    if "side" in WHAT:
        save(view((0, 1, 0)), os.path.join(REND, "rd2-side.png"))
    if "window" in WHAT:
        mw = Gui.getMainWindow()
        mw.resize(1500, 940)
        Gui.ActiveDocument.toggleTreeItem(doc.getObjectsByLabel("Frame")[0], 2)    # 2 = expand
        frame(view((-1.0, 0.75, -0.62)), (0, 0, -40), 560, 0.0)
        Gui.Selection.addSelection(doc.Name, doc.getObjectsByLabel("motor mount 3")[0].Name)
        docks("Tasks", False)                     # nothing is being edited: the panel is empty
        Gui.updateGui()
        grab("fc-assembly.png")
        docks("Tasks", True)
        Gui.Selection.clearSelection()
    if "exploded" in WHAT:
        explode(doc)
        save(view((-1.0, 0.18, -0.55)), os.path.join(REND, "rd2-exploded.png"))
    App.closeDocument(doc.Name)
    later(mount_steps())


# ---- the Part Design motor mount (results/motor_mount.FCStd from motor_mount.py) ----
MOUNT = os.path.join(HERE, "results", "motor_mount.FCStd")


def grab(name):
    os.makedirs(SCR, exist_ok=True)
    Gui.updateGui()
    Gui.getMainWindow().grab().save(os.path.join(SCR, name))
    print("saved images/ch10/screens/" + name)


def later(steps, gap=1800):
    """Run the steps one by one with a pause between them, so the window can redraw."""
    steps = list(steps)
    if not steps:
        Gui.getMainWindow().close()
        return
    first, rest = steps[0], steps[1:]

    def go():
        first()
        QtCore.QTimer.singleShot(gap, lambda: later(rest, gap))
    QtCore.QTimer.singleShot(gap, go)


def frame(v, centre, height, dx_frac):
    """Aim the orthographic camera at `centre` (world mm) with `height` mm visible top to bottom,
    shifted so the point sits dx_frac of the view's width left of the middle (to clear the task
    panel). Edits the Open Inventor camera text, which works without the pivy bindings."""
    import re
    cam = v.getCamera()
    pos = App.Vector(*(float(t) for t in re.search(r"position\s+(\S+)\s+(\S+)\s+(\S+)", cam).groups()))
    d = v.getViewDirection()
    up = App.Vector(0, 1, 0) if abs(d.z) > 0.9 else App.Vector(0, 0, 1)
    right = d.cross(up)
    right.normalize()                                    # screen right = view direction x up
    w = height * v.getSize()[0] / v.getSize()[1]         # visible width, mm
    along = (pos - App.Vector(*centre)).dot(d)           # keep the camera's distance along the view
    p = App.Vector(*centre) + d * along + right * (dx_frac * w)
    cam = re.sub(r"position\s+\S+\s+\S+\s+\S+", f"position {p.x} {p.y} {p.z}", cam)
    cam = re.sub(r"height\s+\S+", f"height {height}", cam)
    v.setCamera(cam)


def docks(title, show):
    """Show or hide a docked panel (e.g. 'Tasks') of the FreeCAD window."""
    try:
        from PySide import QtWidgets
    except ImportError:
        from PySide import QtGui as QtWidgets
    mw = Gui.getMainWindow()
    for dw in mw.findChildren(QtWidgets.QDockWidget):
        if dw.windowTitle() == title:
            dw.setVisible(show)
    for w in mw.findChildren(QtWidgets.QWidget):          # FreeCAD 1.x 'overlay' panel strip on the right
        if w.objectName() in ("OverlayRight", "OverlayRightProxy"):
            w.setVisible(show)


def mount_steps():
    if not ({"partdesign", "sketch", "sheet", "mount"} & set(WHAT)) or not os.path.exists(MOUNT):
        return fea_steps()
    st = {}

    def open_mount():
        doc = App.openDocument(MOUNT)
        st["doc"] = doc
        Gui.activateWorkbench("PartDesignWorkbench")
        Gui.ActiveDocument = Gui.getDocument(doc.Name)
        body = doc.getObject("MotorMount")
        col = (0.85, 0.45, 0.10)
        body.ViewObject.ShapeAppearance = [App.Material(DiffuseColor=col, AmbientColor=tuple(c * 0.6 for c in col),
                                                        SpecularColor=(0.2, 0.2, 0.2), Shininess=0.2)]
        body.ViewObject.LineColor = (0.15, 0.15, 0.15)
        for o in doc.Objects:                         # no drawing page tab in these shots
            if o.TypeId == "TechDraw::DrawPage":
                o.ViewObject.Visibility = False
        for o in body.Group + [body.Origin]:          # show only the finished part (the Tip)
            o.ViewObject.Visibility = o is body.Tip
        Gui.getMainWindow().resize(1500, 940)
        Gui.ActiveDocument.mdiViewsOfType("Gui::View3DInventor")[0].setActiveObject("pdbody", body)
        Gui.ActiveDocument.toggleTreeItem(body, 2)
        view((-1.0, 0.85, -0.75))

    def shot_mount():
        if "mount" in WHAT:
            save(view((-1.0, 0.85, -0.75)), os.path.join(REND, "motor-mount-iso.png"), 2400, 1800)
            save(view((1.0, 0.85, 0.75), up=(0, 0, -1)), os.path.join(REND, "motor-mount-under.png"), 2400, 1800)
            view((-1.0, 0.85, -0.75))
        if "partdesign" in WHAT:
            docks("Tasks", False)                     # the empty 'Start Part' panel adds nothing here
            grab("fc-partdesign.png")
            docks("Tasks", True)
            Gui.Selection.clearSelection()

    def edit_sketch():
        if "sketch" in WHAT:
            ribs = Gui.ActiveDocument.getObject("Ribs")              # the plate under the sketch, pale
            ribs.ShapeAppearance = [App.Material(DiffuseColor=(0.93, 0.88, 0.78), AmbientColor=(0.6, 0.55, 0.5))]
            ribs.Visibility = True
            Gui.ActiveDocument.setEdit("HolesSketch")

    def shot_sketch():
        if "sketch" in WHAT:
            v = Gui.ActiveDocument.mdiViewsOfType("Gui::View3DInventor")[0]
            v.setCameraType("Orthographic")              # sketch editing may switch to perspective
            Gui.updateGui()
            frame(v, (-6.5, 0, 16), 60, 0.2)             # plate centre; clear of the task panel
            grab("fc-sketch.png")
            Gui.ActiveDocument.resetEdit()

    def open_sheet():
        if "sheet" in WHAT:
            Gui.ActiveDocument.setEdit("Params")

    def shot_sheet():
        if "sheet" in WHAT:
            grab("fc-spreadsheet.png")
        App.closeDocument(st["doc"].Name)

    return [open_mount, shot_mount, edit_sketch, shot_sketch, open_sheet, shot_sheet] + fea_steps()


FEA = os.path.join(HERE, "..", "fea", "results", "mount_fem_B.FCStd")


def fea_steps():
    """The CalculiX result of fea/mount_fem.py shown as FreeCAD shows it: von Mises colour map."""
    if "fea" not in WHAT or not os.path.exists(FEA):
        return []
    st = {}

    def open_fea():
        import ObjectsFem
        doc = App.openDocument(FEA)
        st["doc"] = doc
        Gui.activateWorkbench("FemWorkbench")
        Gui.ActiveDocument = Gui.getDocument(doc.Name)
        res = [o for o in doc.Objects if o.isDerivedFrom("Fem::FemResultObject")][0]
        pipe = ObjectsFem.makePostVtkResult(doc, [res])
        doc.getObject("Analysis").addObject(pipe)
        doc.recompute()
        for o in doc.Objects:
            if o.ViewObject is not None and o is not pipe:
                o.ViewObject.Visibility = False
        pipe.ViewObject.DisplayMode = "Surface"
        pipe.ViewObject.Field = "von Mises Stress"
        pipe.ViewObject.Visibility = True
        Gui.getMainWindow().resize(1500, 940)
        Gui.ActiveDocument.toggleTreeItem(doc.getObject("Analysis"), 2)
        Gui.Selection.clearSelection()
        view((-0.55, -1.0, 0.65))

    def shot_fea():
        save(view((-0.55, -1.0, 0.65)), os.path.join(REND, "fea-mount-B.png"), 2400, 1800)
        view((-0.55, -1.0, 0.65))
        grab("fc-fea.png")
        App.closeDocument(st["doc"].Name)

    return [open_fea, shot_fea]


QtCore.QTimer.singleShot(2500, run)
