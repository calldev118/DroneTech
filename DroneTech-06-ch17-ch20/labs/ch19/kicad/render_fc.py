"""3D renders of the PM-19 board for the book (Chapter 19). Runs inside the FreeCAD window.

    tools/kicad/kicad.sh kicad-cli pcb export step --subst-models --include-tracks \
        --include-pads --include-zones --include-silkscreen --include-soldermask \
        -f -o labs/ch19/kicad/out/pm19.step labs/ch19/kicad/pm19/pm19.kicad_pcb
    tools/freecad/fc.sh freecad labs/ch19/kicad/render_fc.py     (needs a display; Xvfb is fine)

KiCad's own 3D view needs its model plugins installed system-wide, so the book
renders KiCad's STEP export in FreeCAD instead. Writes images/ch19/renders/*.png.
"""
import os
import sys
import time

sys.dont_write_bytecode = True

import FreeCAD as App
import FreeCADGui as Gui
import ImportGui
from PySide import QtCore

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
STEP = os.path.join(HERE, "out", "pm19.step")
OUT = os.path.join(ROOT, "images", "ch19", "renders")

App.ParamGet("User parameter:BaseApp/Preferences/View").SetBool("ShowNaviCube", False)
App.ParamGet("User parameter:BaseApp/Preferences/View").SetBool("CornerCoordSystem", False)
App.ParamGet("User parameter:BaseApp/Preferences/Mod/Start").SetBool("ShowOnStartup", False)

COLOURS = {   # stand-in bodies carry no colour in STEP: paint them here
    "xt60": (0.93, 0.76, 0.10), "shunt": (0.78, 0.47, 0.30), "srp7028": (0.13, 0.13, 0.14),
}


def look_rotation(direction, up):
    d = App.Vector(*direction).normalize()
    u = App.Vector(*up)
    right = d.cross(u).normalize()
    up2 = right.cross(d).normalize()
    m = App.Matrix(right.x, up2.x, -d.x, 0, right.y, up2.y, -d.y, 0,
                   right.z, up2.z, -d.z, 0, 0, 0, 0, 1)
    return App.Rotation(m).Q


def shot(name, direction, up, persp=False, w=3200, h=2300):
    v = Gui.ActiveDocument.mdiViewsOfType("Gui::View3DInventor")[0]
    v.setCameraType("Perspective" if persp else "Orthographic")
    v.setCameraOrientation(look_rotation(direction, up))
    v.fitAll()          # white margins are trimmed later by make_ch19.py
    for _ in range(3):
        v.redraw()
        Gui.updateGui()
        QtCore.QCoreApplication.processEvents()
        time.sleep(0.05)
    os.makedirs(OUT, exist_ok=True)
    path = os.path.join(OUT, name)
    v.saveImage(path, w, h, "White")
    print("saved", os.path.relpath(path, ROOT))


def main():
    try:
        render()
    finally:
        Gui.getMainWindow().close()


def render():
    doc = App.newDocument("pm19")
    ImportGui.insert(STEP, doc.Name)
    Gui.updateGui()
    for o in doc.Objects:
        if not hasattr(o, "ViewObject") or o.ViewObject is None:
            continue
        lab = o.Label.lower()
        for key, col in COLOURS.items():
            if lab.startswith(key) and hasattr(o.ViewObject, "ShapeAppearance"):
                o.ViewObject.ShapeAppearance = [App.Material(
                    DiffuseColor=col, AmbientColor=tuple(c * 0.5 for c in col),
                    SpecularColor=(0.3, 0.3, 0.3), Shininess=0.3)]
        if hasattr(o.ViewObject, "DisplayMode") and "Shaded" in o.ViewObject.getEnumerationsOfProperty("DisplayMode"):
            o.ViewObject.DisplayMode = "Shaded"
    print("objects:", sorted({o.Label for o in doc.Objects})[:60])
    shot("pm19_iso.png", (0.42, 0.62, -0.66), (0, 0, 1), persp=True)
    shot("pm19_top.png", (0, 0, -1), (0, 1, 0))
    shot("pm19_side.png", (0.0, 1.0, -0.12), (0, 0, 1), w=3200, h=1200)
    App.closeDocument(doc.Name)


QtCore.QTimer.singleShot(500, main)
