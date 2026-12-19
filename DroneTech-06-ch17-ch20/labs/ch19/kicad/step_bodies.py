"""Write the stand-in bodies of bodies.py as STEP files, for KiCad's STEP export.

    tools/freecad/fc.sh freecadcmd labs/ch19/kicad/step_bodies.py

KiCad's --subst-models option then uses pm19/3d/xt60m.step in place of xt60m.wrl.
STEP keeps no colours here; render_fc.py colours the parts by name instead.
"""
import os
import sys

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import Part  # noqa: E402
import FreeCAD as App  # noqa: E402
from bodies import BODIES  # noqa: E402

out = os.path.join(HERE, "pm19", "3d")
os.makedirs(out, exist_ok=True)
for name, boxes in BODIES.items():
    solids = []
    for x1, y1, z1, x2, y2, z2, _ in boxes:
        # model space is y-up: footprint y (down) becomes -y
        solids.append(Part.makeBox(x2 - x1, y2 - y1, z2 - z1, App.Vector(x1, -y2, z1)))
    Part.makeCompound(solids).exportStep(os.path.join(out, name.replace(".wrl", ".step")))
    print("wrote", name.replace(".wrl", ".step"))
