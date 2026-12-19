"""Dump the PM-19 board geometry to out/pm19_geom.json for the book's figures.

    tools/kicad/kicad.sh python3 labs/ch19/kicad/export_geom.py

Zone fills, tracks, pads, vias, holes, outline and part labels, in mm with
y pointing down (as in KiCad). figures/src/ch19/make_ch19.py draws from it.
"""
import json
from pathlib import Path

import pcbnew
from pcbnew import ToMM

HERE = Path(__file__).resolve().parent
b = pcbnew.LoadBoard(str(HERE / "pm19" / "pm19.kicad_pcb"))
F, B = pcbnew.F_Cu, pcbnew.B_Cu


def polys(sps):
    out = []
    for i in range(sps.OutlineCount()):
        rings = [sps.Outline(i)] + [sps.Hole(i, j) for j in range(sps.HoleCount(i))]
        out.append([[[round(ToMM(r.CPoint(k).x), 3), round(ToMM(r.CPoint(k).y), 3)]
                     for k in range(r.PointCount())] for r in rings])
    return out


g = {"zones": [], "tracks": [], "pads": [], "vias": [], "holes": [], "edge": [], "parts": []}
for z in b.Zones():
    if z.GetIsRuleArea():
        bb = z.GetBoundingBox()
        g["holes"].append({"keepout": [ToMM(bb.Centre().x), ToMM(bb.Centre().y), ToMM(bb.GetWidth()) / 2]})
        continue
    for layer in (F, B):
        if z.IsOnLayer(layer):
            g["zones"].append({"net": z.GetNetname(), "layer": b.GetLayerName(layer),
                               "polys": polys(z.GetFilledPolysList(layer))})
for t in b.GetTracks():
    if t.GetClass() == "PCB_VIA":
        p = t.GetPosition()
        g["vias"].append([ToMM(p.x), ToMM(p.y), ToMM(t.GetWidth(F)), ToMM(t.GetDrillValue()), t.GetNetname()])
    else:
        s, e = t.GetStart(), t.GetEnd()
        g["tracks"].append([ToMM(s.x), ToMM(s.y), ToMM(e.x), ToMM(e.y), ToMM(t.GetWidth()),
                            b.GetLayerName(t.GetLayer()), t.GetNetname()])
for fp in b.GetFootprints():
    c = fp.GetPosition()
    cy = fp.GetCourtyard(F)
    bb = cy.BBox() if cy.OutlineCount() else fp.GetBoundingBox(False)
    g["parts"].append({"ref": fp.GetReference(), "value": fp.GetValue(), "x": ToMM(c.x), "y": ToMM(c.y),
                       "rot": fp.GetOrientationDegrees(),
                       "box": [ToMM(bb.GetLeft()), ToMM(bb.GetTop()), ToMM(bb.GetRight()), ToMM(bb.GetBottom())]})
    for pad in fp.Pads():
        poly = pcbnew.SHAPE_POLY_SET()
        pad.TransformShapeToPolygon(poly, F if pad.IsOnLayer(F) else B, 0, 5000,
                                    pcbnew.ERROR_INSIDE)
        d = pad.GetDrillSize()
        p = pad.GetPosition()
        g["pads"].append({"ref": fp.GetReference(), "num": pad.GetNumber(), "net": pad.GetNetname(),
                          "smd": d.x == 0, "x": ToMM(p.x), "y": ToMM(p.y),
                          "drill": ToMM(d.x), "drill_y": ToMM(d.y), "polys": polys(poly)})
for d in b.GetDrawings():
    if d.GetLayer() == pcbnew.Edge_Cuts:
        if d.GetShape() == pcbnew.SHAPE_T_ARC:
            pts = [d.GetStart(), d.GetArcMid(), d.GetEnd()]
        else:
            pts = [d.GetStart(), d.GetEnd()]
        g["edge"].append([[ToMM(q.x), ToMM(q.y)] for q in pts])
out = HERE / "out" / "pm19_geom.json"
out.parent.mkdir(exist_ok=True)
out.write_text(json.dumps(g, separators=(",", ":")))
print("wrote", out.name, {k: len(v) for k, v in g.items()})
