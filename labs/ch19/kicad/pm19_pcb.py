#!/usr/bin/env python3
"""Lay out the PM-19 power module board with KiCad's pcbnew Python API.

Run from the book folder:
    tools/kicad/kicad.sh python3 labs/ch19/kicad/pm19_pcb.py
Reads  pm19/pm19.net (exported from the schematic by run.sh)
Writes pm19/pm19.kicad_pcb and pm19/pm19.kicad_pro (rules), zones filled.

Board plan (64 x 50 mm, 2 layers, 2 oz copper, 1.6 mm FR-4):
    y 100-117  power strip: VBAT pour (left) | shunt R1 | BATT+ pour (right)
    y 117-124  GND strip: 60 A return path, copper on both layers
    y 124-150  electronics: buck (left), INA240 + LDO (middle), divider and FC
               connector (right). The bottom layer under them is solid GND.
Battery XT60 J1 sits on the right edge, the ESC/PDB XT60 J2 on the left edge.
"""
import math
import os
import sys
from pathlib import Path

import pcbnew
from pcbnew import VECTOR2I, FromMM, ToMM

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import sexp  # noqa: E402

PRJ = HERE / "pm19"
FPDIR = Path(os.environ["KICAD9_FOOTPRINT_DIR"])
F, B = pcbnew.F_Cu, pcbnew.B_Cu
X0, Y0, W, H = 100.0, 100.0, 64.0, 50.0  # board outline, mm
SPLIT = 116.9                            # power strip | GND strip boundary


def mm(x, y):
    return VECTOR2I(FromMM(x), FromMM(y))


# ---------------------------------------------------------------- netlist --
def read_netlist(path):
    """Components {ref: (value, footprint, uuid)} and nets {name: [(ref, pin)]}."""
    tree = sexp.loads(path.read_text())
    comps, nets = {}, {}
    for c in sexp.find(tree, "components")[1:]:
        ref = str(sexp.find(c, "ref")[1])
        ts = sexp.find(c, "tstamps")
        comps[ref] = (str(sexp.find(c, "value")[1]),
                      str(sexp.find(c, "footprint")[1]), str(ts[1]))
    for n in sexp.find(tree, "nets")[1:]:
        name = str(sexp.find(n, "name")[1])
        nets[name] = [(str(sexp.find(x, "ref")[1]), str(sexp.find(x, "pin")[1]))
                      for x in sexp.findall(n, "node")]
    return comps, nets


# ------------------------------------------------------------- placement --
# ref: (x, y, rotation in degrees). Footprint origin = pad 1 for the XT60s.
PLACE = {
    "J2": (113.5, 112.0, 90),     # XT60PW-F, to ESC/PDB, left edge
    "J1": (150.5, 112.0, -90),    # XT60PW-M, from battery, right edge
    "R1": (132.0, 112.85, 0),     # 0.5 mOhm four-terminal shunt
    "D1": (119.2, 116.9, -90),    # SMAJ20A TVS across VBAT-GND, by J2
    # buck converter (U2 pins 4-3-2-1 face up, 5-6-7-8 face down)
    "U2": (117.5, 141.0, 270),
    "C1": (118.77, 129.0, 0), "C2": (118.77, 132.4, 0), "C3": (118.77, 135.6, 0),
    "R8": (114.6, 130.6, 180), "R9": (112.2, 136.4, 180),
    "C4": (118.77, 146.4, 0), "C5": (115.6, 146.4, 180),
    "R2": (112.5, 141.6, 0), "R3": (112.5, 143.7, 180),
    "L1": (125.0, 143.7, 0),
    "C6": (131.8, 143.7, 270), "C7": (135.2, 143.7, 270),
    "C8": (138.6, 143.7, 270), "C9": (142.0, 143.7, 270),
    # current sense amplifier, LDO, voltage divider
    "U1": (132.0, 129.5, 0),
    "C10": (137.2, 131.0, 270), "R6": (135.7, 134.2, 270), "C12": (138.0, 137.4, 270),
    "U3": (141.6, 129.6, 180), "C13": (145.3, 130.55, 0), "C14": (140.463, 133.0, 270),
    "R4": (150.6, 126.6, 270), "R5": (150.6, 129.8, 270), "C11": (152.9, 129.8, 270),
    "R7": (134.6, 139.4, 0), "D2": (138.0, 140.1, 180),
    "J3": (150.0, 146.8, 0),      # JST-GH 6 to the flight controller
    # test points sit on their own nets
    "TP1": (146.5, 104.3, 0), "TP2": (131.2, 139.4, 0), "TP3": (142.6, 133.4, 0),
    "TP4": (154.4, 135.2, 0), "TP5": (146.4, 136.6, 0), "TP6": (125.6, 120.6, 0),
    "H1": (103.5, 103.5, 0), "H2": (160.5, 103.5, 0),
    "H3": (103.5, 146.5, 0), "H4": (160.5, 146.5, 0),
}
# reference text offsets (dx, dy) from the part centre; parts not listed hide it
REFPOS = {
    "R1": (0, -4.4), "D1": (-2.6, 0), "U2": (4.1, -2.6), "L1": (0, -4.4),
    "U1": (0, 3.6), "U3": (0, -2.6), "J3": (0, -4.6), "C1": (0, -2.4),
    "C2": (-3.4, 0), "C3": (2.6, 0), "C4": (0, 1.9), "C5": (0, 1.9),
    "R2": (-2.4, 0), "R3": (-2.4, 0), "R8": (-2.4, 0), "R9": (-0.4, -1.4),
    "C6": (0, 3.4), "C7": (0, 3.4), "C8": (0, 3.4), "C9": (0, 3.4),
    "C10": (1.3, 0, 90), "R6": (-1.3, 0, 90), "C12": (1.3, 0, 90), "C13": (0, 1.4),
    "C14": (-1.3, 0, 90), "R4": (-1.3, 0, 90), "R5": (-1.3, 0, 90),
    "C11": (1.3, 0, 90), "R7": (0, -1.4), "D2": (2.9, 0),
}
# silkscreen labels: (text, x, y, size mm)
SILK = [
    ("PM-19 power module", 132.0, 102.4, 1.1),
    ("60 A  3S-4S  rev A  DroneTech Ch 19", 132.0, 104.3, 0.8),
    ("J1 BATTERY", 156.0, 106.6, 1.0), ("J2 ESC / PDB", 108.2, 106.6, 1.0),
    ("VBAT", 110.6, 102.6, 0.9), ("BATT+", 153.2, 102.6, 0.9), ("GND", 135.6, 121.0, 0.9),
    ("BAT", 146.5, 106.4, 0.8), ("5V", 128.8, 139.4, 0.8), ("3V3", 142.6, 135.6, 0.8),
    ("VS", 156.6, 135.2, 0.8), ("IS", 146.4, 134.4, 0.8), ("GND", 125.6, 122.9, 0.8),
    ("TO FC", 156.2, 141.8, 0.8),
]


# --------------------------------------------------------------- helpers --
class Board:
    def __init__(self, path, comps, nets):
        self.b = pcbnew.NewBoard(str(path))
        self.nets, self.fps = {}, {}
        for name in nets:
            ni = pcbnew.NETINFO_ITEM(self.b, name)
            self.b.Add(ni)
            self.nets[name] = ni
        self.pin_net = {(r, p): n for n, nodes in nets.items() for r, p in nodes}
        self.comps = comps

    def net(self, name):
        return self.nets[name if name in self.nets else "/" + name]

    def place(self, ref, x, y, rot):
        value, fpid, uuid = self.comps[ref]
        lib, name = fpid.split(":")
        fp = pcbnew.FootprintLoad(str(FPDIR / f"{lib}.pretty"), name)
        fp.SetFPID(pcbnew.LIB_ID(pcbnew.UTF8(lib), pcbnew.UTF8(name)))
        fp.SetReference(ref)
        fp.SetValue(value)
        fp.SetPath(pcbnew.KIID_PATH("/" + uuid))
        fp.SetSheetname("Root")
        fp.SetSheetfile("pm19.kicad_sch")
        fp.SetPosition(mm(x, y))
        fp.SetOrientationDegrees(rot)
        self.b.Add(fp)
        for pad in fp.Pads():
            n = self.pin_net.get((ref, pad.GetNumber()))
            if n:
                pad.SetNet(self.nets[n])
        rt = fp.Reference()
        if ref in REFPOS:
            dx, dy, *ang = REFPOS[ref]
            rt.SetPosition(mm(x + dx, y + dy))
            rt.SetTextAngleDegrees(ang[0] if ang else 0)
            rt.SetTextSize(mm(0.8, 0.8))
            rt.SetTextThickness(FromMM(0.13))
        else:
            rt.SetVisible(False)
        fp.Value().SetVisible(False)
        if "0603" in fpid:   # small parts: thermal spokes, or reflow can tombstone them
            fp.SetLocalZoneConnection(pcbnew.ZONE_CONNECTION_THERMAL)
        self.fps[ref] = fp
        return fp

    def P(self, ref, num):
        """Centre of a pad, in mm."""
        for pad in self.fps[ref].Pads():
            if pad.GetNumber() == str(num):
                p = pad.GetPosition()
                return ToMM(p.x), ToMM(p.y)
        raise KeyError(f"{ref}.{num}")

    def track(self, net, width, *pts, layer=F):
        pts = [self.P(*p) if isinstance(p[0], str) else p for p in pts]
        for a, c in zip(pts, pts[1:]):
            t = pcbnew.PCB_TRACK(self.b)
            t.SetStart(mm(*a))
            t.SetEnd(mm(*c))
            t.SetWidth(FromMM(width))
            t.SetLayer(layer)
            t.SetNet(self.net(net))
            self.b.Add(t)

    def via(self, net, x, y, d=0.6, drill=0.3):
        v = pcbnew.PCB_VIA(self.b)
        v.SetPosition(mm(x, y))
        v.SetViaType(pcbnew.VIATYPE_THROUGH)
        v.SetLayerPair(F, B)
        v.SetWidth(F, FromMM(d))
        v.SetDrill(FromMM(drill))
        v.SetNet(self.net(net))
        self.b.Add(v)
        return v

    def zone(self, net, layer, pts, priority, clearance=0.3):
        z = pcbnew.ZONE(self.b)
        z.SetLayer(layer)
        z.SetNet(self.net(net))
        ol = z.Outline()
        ol.NewOutline()
        for x, y in pts:
            ol.Append(FromMM(x), FromMM(y))
        z.SetAssignedPriority(priority)
        z.SetLocalClearance(FromMM(clearance))
        z.SetMinThickness(FromMM(0.25))
        z.SetPadConnection(pcbnew.ZONE_CONNECTION_FULL)   # 60 A cannot flow through spokes
        z.SetThermalReliefGap(FromMM(0.3))
        z.SetThermalReliefSpokeWidth(FromMM(0.4))
        z.SetIslandRemovalMode(pcbnew.ISLAND_REMOVAL_MODE_ALWAYS)
        self.b.Add(z)
        return z

    def keepout(self, x, y, r):
        z = pcbnew.ZONE(self.b)
        z.SetIsRuleArea(True)
        ls = pcbnew.LSET()
        ls.AddLayer(F)
        ls.AddLayer(B)
        z.SetLayerSet(ls)
        z.SetDoNotAllowTracks(True)
        z.SetDoNotAllowVias(True)
        z.SetDoNotAllowCopperPour(True)
        z.SetDoNotAllowPads(False)
        z.SetDoNotAllowFootprints(False)
        ol = z.Outline()
        ol.NewOutline()
        for i in range(24):
            a = 2 * math.pi * i / 24
            ol.Append(FromMM(x + r * math.cos(a)), FromMM(y + r * math.sin(a)))
        self.b.Add(z)

    def line(self, layer, a, c, width=0.1):
        s = pcbnew.PCB_SHAPE(self.b)
        s.SetShape(pcbnew.SHAPE_T_SEGMENT)
        s.SetStart(mm(*a))
        s.SetEnd(mm(*c))
        s.SetLayer(layer)
        s.SetWidth(FromMM(width))
        self.b.Add(s)

    def arc(self, layer, a, mid, c, width=0.1):
        s = pcbnew.PCB_SHAPE(self.b)
        s.SetShape(pcbnew.SHAPE_T_ARC)
        s.SetArcGeometry(mm(*a), mm(*mid), mm(*c))
        s.SetLayer(layer)
        s.SetWidth(FromMM(width))
        self.b.Add(s)

    def text(self, s, x, y, size, layer=pcbnew.F_SilkS):
        t = pcbnew.PCB_TEXT(self.b)
        t.SetText(s)
        t.SetPosition(mm(x, y))
        t.SetLayer(layer)
        t.SetTextSize(mm(size, size))
        t.SetTextThickness(FromMM(max(0.12, size * 0.15)))
        t.SetHorizJustify(pcbnew.GR_TEXT_H_ALIGN_CENTER)
        self.b.Add(t)


# --------------------------------------------------- copper clearance map --
def copper_items(bd):
    """(net, kind, geometry) for every pad, track and via already placed."""
    items = []
    for fp in bd.b.GetFootprints():
        for pad in fp.Pads():
            bb = pad.GetBoundingBox()
            items.append((pad.GetNetname(), "box",
                          (ToMM(bb.GetLeft()), ToMM(bb.GetTop()),
                           ToMM(bb.GetRight()), ToMM(bb.GetBottom()))))
            if pad.GetDrillSize().x > 0:   # holes block vias on every net
                r = ToMM(pad.GetDrillSize().x) / 2
                c = pad.GetPosition()
                items.append(("#hole", "circ", (ToMM(c.x), ToMM(c.y), r)))
    for t in bd.b.GetTracks():
        if t.GetClass() == "PCB_VIA":
            c = t.GetPosition()
            items.append((t.GetNetname(), "circ",
                          (ToMM(c.x), ToMM(c.y), ToMM(t.GetWidth(F)) / 2)))
        else:
            s, e = t.GetStart(), t.GetEnd()
            items.append((t.GetNetname(), "seg",
                          (ToMM(s.x), ToMM(s.y), ToMM(e.x), ToMM(e.y),
                           ToMM(t.GetWidth()) / 2)))
    return items


def dist(px, py, kind, g):
    if kind == "box":
        dx = max(g[0] - px, 0, px - g[2])
        dy = max(g[1] - py, 0, py - g[3])
        return math.hypot(dx, dy)
    if kind == "circ":
        return math.hypot(px - g[0], py - g[1]) - g[2]
    x1, y1, x2, y2, hw = g
    vx, vy = x2 - x1, y2 - y1
    L2 = vx * vx + vy * vy
    u = 0 if L2 == 0 else max(0, min(1, ((px - x1) * vx + (py - y1) * vy) / L2))
    return math.hypot(px - x1 - u * vx, py - y1 - u * vy) - hw


def stitch(bd, net, region, pitch, d=0.6, drill=0.3, gap=0.45, avoid=()):
    """Drop vias of `net` on a grid inside region (x1, y1, x2, y2) wherever no
    copper of another net, hole, courtyard or keep-out circle is too close."""
    items = copper_items(bd)
    courts = []
    for fp in bd.b.GetFootprints():
        if fp.GetReference().startswith(("H", "TP")):
            continue
        cy = fp.GetCourtyard(F)
        if cy.OutlineCount():
            bb = cy.BBox()
            courts.append((ToMM(bb.GetLeft()), ToMM(bb.GetTop()),
                           ToMM(bb.GetRight()), ToMM(bb.GetBottom())))
    x1, y1, x2, y2 = region
    n, r = 0, d / 2
    y = y1
    while y <= y2 + 1e-6:
        x = x1
        while x <= x2 + 1e-6:
            ok = all(math.hypot(x - hx, y - hy) > hr + r + 0.2 for hx, hy, hr in avoid)
            ok = ok and not any(a <= x <= c and b <= y <= e for a, b, c, e in courts)
            if ok:
                for inet, kind, g in items:
                    lim = r + (0.35 if inet == "#hole" else gap)
                    if (inet != bd.net(net).GetNetname() or inet == "#hole") \
                            and dist(x, y, kind, g) < lim:
                        ok = False
                        break
                    if inet == bd.net(net).GetNetname() and kind == "circ" \
                            and dist(x, y, kind, g) < r + 0.3:
                        ok = False   # keep vias of one net apart too
                        break
            if ok:
                bd.via(net, x, y, d, drill)
                items.append((bd.net(net).GetNetname(), "circ", (x, y, r)))
                n += 1
            x += pitch
        y += pitch
    return n


# --------------------------------------------------------------- 3D bodies --
def vrml_box(x1, y1, z1, x2, y2, z2, rgb):
    """One coloured box for a KiCad .wrl model (1 unit = 0.1 inch, Y up)."""
    k = 1 / 2.54
    cx, cy, cz = (x1 + x2) / 2 * k, -(y1 + y2) / 2 * k, (z1 + z2) / 2 * k
    sx, sy, sz = abs(x2 - x1) * k, abs(y2 - y1) * k, abs(z2 - z1) * k
    return (f"Transform {{ translation {cx:.4f} {cy:.4f} {cz:.4f} children [ Shape {{\n"
            f"  appearance Appearance {{ material Material {{ diffuseColor {rgb} "
            f"specularColor 0.2 0.2 0.2 shininess 0.3 }} }}\n"
            f"  geometry Box {{ size {sx:.4f} {sy:.4f} {sz:.4f} }} }} ] }}\n")


from bodies import BODIES  # noqa: E402
MODEL_FOR = {"J1": "xt60m.wrl", "J2": "xt60f.wrl", "R1": "shunt.wrl", "L1": "srp7028.wrl"}


def write_bodies():
    d = PRJ / "3d"
    d.mkdir(exist_ok=True)
    for name, boxes in BODIES.items():
        (d / name).write_text("#VRML V2.0 utf8\n# simple stand-in body, DroneTech Ch 19\n"
                              + "".join(vrml_box(*b) for b in boxes))


# ------------------------------------------------------------------ build --
def build():
    comps, nets = read_netlist(PRJ / "pm19.net")
    bd = Board(PRJ / "pm19.kicad_pcb", comps, nets)
    b = bd.b
    for ref, (x, y, rot) in PLACE.items():
        bd.place(ref, x, y, rot)
    missing = set(comps) - set(PLACE)
    assert not missing, missing
    write_bodies()
    for ref, name in MODEL_FOR.items():
        fp = bd.fps[ref]
        fp.Models().clear()
        m = pcbnew.FP_3DMODEL()
        m.m_Filename = "${KIPRJMOD}/3d/" + name
        fp.Models().push_back(m)

    # outline with 2 mm corner radius
    r, x1, y1, x2, y2 = 2.0, X0, Y0, X0 + W, Y0 + H
    E, c = pcbnew.Edge_Cuts, r * (1 - math.sqrt(0.5))
    bd.line(E, (x1 + r, y1), (x2 - r, y1))
    bd.line(E, (x2, y1 + r), (x2, y2 - r))
    bd.line(E, (x2 - r, y2), (x1 + r, y2))
    bd.line(E, (x1, y2 - r), (x1, y1 + r))
    bd.arc(E, (x2 - r, y1), (x2 - c, y1 + c), (x2, y1 + r))
    bd.arc(E, (x2, y2 - r), (x2 - c, y2 - c), (x2 - r, y2))
    bd.arc(E, (x1 + r, y2), (x1 + c, y2 - c), (x1, y2 - r))
    bd.arc(E, (x1, y1 + r), (x1 + c, y1 + c), (x1 + r, y1))

    # ---- buck converter: hot loop first, as short as the parts allow
    bd.track("VBAT", 1.0, (117.295, SPLIT - 0.8), ("C1", 1), ("C2", 1), ("C3", 1))
    bd.track("VBAT", 0.6, ("C3", 1), ("U2", 2))
    bd.track("VBAT", 0.5, ("R8", 1), (117.295, 130.6))
    bd.track("GND", 1.0, ("C1", 2), ("C2", 2), ("C3", 2))
    bd.track("GND", 0.6, ("C3", 2), ("U2", 1), ("U2", 9))
    en = bd.P("R8", 2)
    bd.track("Net-(U2-EN)", 0.25, en, (en[0], 136.4), ("R9", 1))
    bd.track("Net-(U2-EN)", 0.25, (en[0], 136.4), (bd.P("U2", 3)[0], 136.4), ("U2", 3))
    bd.track("Net-(U2-BOOT)", 0.4, ("U2", 7), ("C4", 1))
    bd.track("SW", 0.6, ("U2", 8), ("C4", 2))
    bd.track("SW", 1.2, ("U2", 8), ("L1", 1))
    bd.track("Net-(U2-VCC)", 0.4, ("U2", 6), ("C5", 1))
    fb = bd.P("R2", 2)
    bd.track("Net-(U2-FB)", 0.25, ("U2", 5), ("R3", 1), (fb[0], bd.P("R3", 1)[1]), fb)
    # output sense for the divider, taken at L1 pin 2, runs along the bottom edge
    p1, l2 = bd.P("R2", 1), bd.P("L1", 2)
    bd.track("+5V2", 0.3, p1, (109.6, p1[1]), (109.6, 148.6), (l2[0], 148.6), l2)
    # +5V2 bus: L1 -> four 22 uF -> FC connector pins 1 and 2
    yb = bd.P("C6", 1)[1]
    bd.track("+5V2", 1.0, l2, (l2[0] + 1.4, yb), ("C6", 1), ("C7", 1), ("C8", 1),
             ("C9", 1), (bd.P("J3", 2)[0], yb))
    bd.track("+5V2", 0.6, (bd.P("J3", 1)[0], yb), ("J3", 1))
    bd.track("+5V2", 0.6, (bd.P("J3", 2)[0], yb), ("J3", 2))
    bd.track("+5V2", 0.4, ("TP2", 1), (bd.P("TP2", 1)[0], yb))
    bd.track("+5V2", 0.3, ("TP2", 1), ("R7", 1))
    bd.track("Net-(D2-A)", 0.25, ("R7", 2), ("D2", 2))

    # ---- Kelvin sense pair: from the inner edge of the sense pads, side by side
    sm, sp = bd.P("R1", 2), bd.P("R1", 3)
    xm, xp, yk = 131.6, 132.4, 125.6
    bd.track("SENSE-", 0.25, sm, (xm, sm[1]), (xm, yk), ("U1", 1))
    bd.track("SENSE+", 0.25, sp, (xp, sp[1]), (xp, yk), ("U1", 8))
    # INA240: GND, REF1, REF2 and the unused pin 4 to ground
    bd.track("GND", 0.4, ("U1", 2), ("U1", 4))
    g3 = bd.P("U1", 3)
    bd.track("GND", 0.4, g3, (g3[0] - 1.9, g3[1]))
    bd.via("GND", g3[0] - 1.9, g3[1])
    r1 = bd.P("U1", 7)
    bd.track("GND", 0.3, r1, (r1[0] + 1.9, r1[1]))
    bd.via("GND", r1[0] + 1.9, r1[1])
    bd.track("+3V3", 0.3, ("U1", 6), ("C10", 1), ("U3", 5), ("C14", 1), ("TP3", 1))
    o = bd.P("U1", 5)
    bd.track("Net-(R6-Pad1)", 0.25, o, (135.7, o[1]), ("R6", 1))
    yi = bd.P("C12", 1)[1]
    xi = bd.P("J3", 3)[0]
    bd.track("ISENSE", 0.25, ("R6", 2), (135.7, yi), ("C12", 1), ("TP5", 1), (xi, yi), ("J3", 3))
    # LDO: EN tied to VIN at C13; +5V2 hops under ISENSE on the bottom layer
    c13 = bd.P("C13", 1)
    bd.track("+5V2", 0.4, ("U3", 1), c13)
    bd.track("+5V2", 0.3, ("U3", 3), (c13[0], bd.P("U3", 3)[1]), c13)
    g2 = bd.P("U3", 2)
    bd.track("GND", 0.3, g2, (g2[0] + 0.85, g2[1]))
    bd.via("GND", g2[0] + 0.85, g2[1])
    ya, yc = yi - 1.2, yi + 1.2
    bd.track("+5V2", 0.4, c13, (c13[0], ya))
    bd.via("+5V2", c13[0], ya)
    bd.track("+5V2", 0.4, (c13[0], ya), (c13[0], yc), layer=B)
    bd.via("+5V2", c13[0], yc)
    bd.track("+5V2", 0.4, (c13[0], yc), (c13[0], yb))
    # voltage divider: BATT+ tap comes straight down from the BATT+ pour
    r4 = bd.P("R4", 1)
    bd.track("BATT+", 0.3, (146.0, SPLIT - 0.8), (146.0, 124.3), (r4[0], 124.3), r4)
    bd.track("VSENSE", 0.25, ("R4", 2), ("R5", 1), ("C11", 1), (154.4, bd.P("C11", 1)[1]),
             ("TP4", 1), (154.4, 141.4), (bd.P("J3", 4)[0], 141.4), ("J3", 4))
    # J3 ground pins
    bd.track("GND", 0.6, ("J3", 5), ("J3", 6))

    # ---- pours: power strip on both layers, GND below it on both layers
    lo, hi = SPLIT, Y0 + H
    for layer in (F, B):
        bd.zone("VBAT", layer, [(X0, Y0), (129.3, Y0), (129.3, SPLIT), (X0, SPLIT)], 2)
        bd.zone("BATT+", layer, [(134.7, Y0), (X0 + W, Y0), (X0 + W, SPLIT), (134.7, SPLIT)], 2)
        bd.zone("GND", layer, [(X0, lo), (X0 + W, lo), (X0 + W, hi), (X0, hi)], 1)
    holes = [(PLACE[h][0], PLACE[h][1], 3.0) for h in ("H1", "H2", "H3", "H4")]
    for x, y, rr in holes:
        bd.keepout(x, y, rr)

    # ---- vias: GND on the GND side of each part, then stitching grids
    for ref, num in [("C1", 2), ("C2", 2), ("C3", 2), ("C5", 2), ("R9", 2), ("R3", 2),
                     ("C6", 2), ("C7", 2), ("C8", 2), ("C9", 2), ("C10", 2), ("C12", 2),
                     ("C14", 2), ("C13", 2), ("R5", 2), ("C11", 2), ("D2", 1), ("TP6", 1)]:
        if ref == "TP6":
            continue
        x, y = bd.P(ref, num)           # step outwards, away from the part centre
        c = bd.fps[ref].GetPosition()
        ux, uy = x - ToMM(c.x), y - ToMM(c.y)
        k = (1.45 if ref in ("C1", "C2", "C6", "C7", "C8", "C9") else 1.15) / math.hypot(ux, uy)
        bd.via("GND", x + ux * k, y + uy * k)
    n_vbat = stitch(bd, "VBAT", (121.4, 109.4, 125.6, 115.6), 1.2, 0.8, 0.4)
    n_batt = stitch(bd, "BATT+", (138.4, 109.4, 142.6, 115.6), 1.2, 0.8, 0.4)
    n_vbat += stitch(bd, "VBAT", (102.0, 101.6, 128.0, 115.8), 2.6, 0.8, 0.4, avoid=holes)
    n_batt += stitch(bd, "BATT+", (136.0, 101.6, 162.0, 115.8), 2.6, 0.8, 0.4, avoid=holes)
    n_gnd = stitch(bd, "GND", (101.6, 118.2, 162.4, 148.6), 2.5, avoid=holes)

    for s, x, y, size in SILK:
        bd.text(s, x, y, size)

    # ---- rules (saved into pm19.kicad_pro) and 2 oz stack-up
    ds = b.GetDesignSettings()
    ds.m_MinClearance = FromMM(0.2)
    ds.m_TrackMinWidth = FromMM(0.2)
    ds.m_ViasMinSize = FromMM(0.5)
    ds.m_MinThroughDrill = FromMM(0.3)
    ds.m_ViasMinAnnularWidth = FromMM(0.13)
    ds.m_CopperEdgeClearance = FromMM(0.5)
    ds.m_HoleClearance = FromMM(0.25)
    ds.m_HoleToHoleMin = FromMM(0.25)
    ds.m_SilkClearance = FromMM(0.0)
    ds.SetBoardThickness(FromMM(1.6))
    nc = ds.m_NetSettings.GetDefaultNetclass()
    nc.SetClearance(FromMM(0.2))
    nc.SetTrackWidth(FromMM(0.25))
    nc.SetViaDiameter(FromMM(0.6))
    nc.SetViaDrill(FromMM(0.3))
    pcbnew.ZONE_FILLER(b).Fill(b.Zones())
    pcbnew.SaveBoard(str(PRJ / "pm19.kicad_pcb"), b)
    print(f"placed {len(PLACE)} parts, vias VBAT {n_vbat} BATT+ {n_batt} GND {n_gnd}")


if __name__ == "__main__":
    build()
