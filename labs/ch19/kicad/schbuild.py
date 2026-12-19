"""Write a KiCad 9 schematic (.kicad_sch) from Python.

Symbols come from KiCad's own libraries (KICAD9_SYMBOL_DIR), so pin numbers
and footprints are the stock ones. Positions are in millimetres, y downwards,
on the 1.27 mm (50 mil) grid that KiCad uses for wires.
"""
import copy
import math
import os
import uuid
from pathlib import Path

from sexp import Str as Q, Sym as S, dumps, find, findall, loads

NS = uuid.UUID("0f3c6a52-9d1e-4b7e-8a51-6d2b19c0a7e1")


def sym_dir():
    d = os.environ.get("KICAD9_SYMBOL_DIR")
    if d and Path(d).is_dir():
        return Path(d)
    for c in ("/usr/share/kicad/symbols", "C:/Program Files/KiCad/9.0/share/kicad/symbols"):
        if Path(c).is_dir():
            return Path(c)
    raise SystemExit("Set KICAD9_SYMBOL_DIR to KiCad's symbols folder")


class Library:
    """Loads stock symbols and flattens derived ones ("extends")."""

    def __init__(self):
        self.files = {}

    def _raw(self, lib, name):
        if lib not in self.files:
            self.files[lib] = loads((sym_dir() / f"{lib}.kicad_sym").read_text())
        for s in findall(self.files[lib], "symbol"):
            if s[1] == name:
                return s
        raise KeyError(f"{lib}:{name}")

    def get(self, lib_id):
        lib, name = lib_id.split(":")
        sym = self._raw(lib, name)
        ext = find(sym, "extends")
        if ext:
            parent = copy.deepcopy(self._raw(lib, ext[1]))
            own = {p[1]: p for p in findall(sym, "property")}
            body = []
            for n in parent[2:]:
                if isinstance(n, list) and n[0] == "property" and n[1] in own:
                    body.append(own.pop(n[1]))
                elif isinstance(n, list) and n[0] == "symbol":
                    n[1] = Q(n[1].replace(ext[1], name, 1))
                    body.append(n)
                else:
                    body.append(n)
            body[0:0] = list(own.values())
            sym = [S("symbol"), Q(name)] + body
        sym = copy.deepcopy(sym)
        sym[1] = Q(lib_id)
        return sym


def pins_of(sym):
    """{number: (x, y, angle)} of unit 1 in library coordinates (y up)."""
    out = {}
    for unit in findall(sym, "symbol"):
        u = unit[1].rsplit("_", 2)
        if len(u) == 3 and u[1] in ("0", "1") and u[2] in ("0", "1"):
            for p in findall(unit, "pin"):
                at = find(p, "at")
                num = find(p, "number")[1]
                out[str(num)] = (float(at[1]), float(at[2]), float(at[3]))
    return out


def _r(v):
    return round(v * 1e4) / 1e4


class Schematic:
    def __init__(self, project, title, paper="A3", rev="A", date="", company="", comments=()):
        self.project = project
        self.uuid = str(uuid.uuid5(NS, project))
        self.lib = Library()
        self.libsyms = {}
        self.items = []
        self.parts = {}
        self.n = {"#PWR": 0, "#FLG": 0}
        self.head = [S("kicad_sch"), [S("version"), S("20250114")], [S("generator"), Q("eeschema")],
                     [S("generator_version"), Q("9.0")], [S("uuid"), Q(self.uuid)], [S("paper"), Q(paper)]]
        tb = [S("title_block"), [S("title"), Q(title)], [S("date"), Q(date)], [S("rev"), Q(rev)],
              [S("company"), Q(company)]]
        for i, c in enumerate(comments, 1):
            tb.append([S("comment"), S(str(i)), Q(c)])
        self.head.append(tb)
        self.count = 0

    # ---------------------------------------------------------------- helpers
    def u(self, *names):
        self.count += 1
        return Q(str(uuid.uuid5(NS, f"{self.project}/{'/'.join(map(str, names))}/{self.count}")))

    @staticmethod
    def _effects(size=1.27, hide=False, justify=None, bold=False):
        font = [S("font"), [S("size"), size, size]]
        if bold:
            font.append([S("bold"), S("yes")])
        e = [S("effects"), font]
        if justify:
            e.append([S("justify")] + [S(j) for j in justify.split()])
        if hide:
            e.append([S("hide"), S("yes")])
        return e

    def _xf(self, part, px, py):
        """Library point -> sheet point for a placed part."""
        X, Y, rot, mirror = part["at"][0], part["at"][1], part["rot"], part["mirror"]
        if mirror == "y":
            px = -px
        c, s = round(math.cos(math.radians(rot))), round(math.sin(math.radians(rot)))
        rx, ry = px * c - py * s, px * s + py * c
        return (_r(X + rx), _r(Y - ry))

    def _dir(self, part, ang):
        """Outward direction (sheet degrees: 0 right, 90 up) of a pin."""
        a = (ang + 180) % 360
        if part["mirror"] == "y":
            a = (180 - a) % 360
        return (a + part["rot"]) % 360

    # ---------------------------------------------------------------- parts
    def add(self, ref, lib_id, value, at, rot=0, mirror=None, footprint=None,
            ref_at=None, val_at=None, fields=(), in_bom=True, on_board=True, hide_value=False):
        if lib_id not in self.libsyms:
            self.libsyms[lib_id] = self.lib.get(lib_id)
        sym = self.libsyms[lib_id]
        props = {p[1]: p[2] for p in findall(sym, "property")}
        fp = footprint if footprint is not None else props.get("Footprint", "")
        X, Y = at
        part = {"lib_id": lib_id, "at": (X, Y), "rot": rot, "mirror": mirror,
                "pins": pins_of(sym), "value": value, "footprint": fp}
        self.parts[ref] = part
        ref_at = ref_at or (X + 2.54, Y - 1.27)
        val_at = val_at or (X + 2.54, Y + 1.27)
        node = [S("symbol"), [S("lib_id"), Q(lib_id)], [S("at"), X, Y, rot]]
        if mirror:
            node.append([S("mirror"), S(mirror)])
        node += [[S("unit"), 1], [S("exclude_from_sim"), S("no")],
                 [S("in_bom"), S("yes" if in_bom else "no")],
                 [S("on_board"), S("yes" if on_board else "no")], [S("dnp"), S("no")],
                 [S("uuid"), self.u(ref)]]
        hidden_ref = ref.startswith("#")
        fa = 90 if rot in (90, 270) else 0        # field angles are relative to the symbol
        node.append([S("property"), Q("Reference"), Q(ref), [S("at"), ref_at[0], ref_at[1], fa],
                     self._effects(hide=hidden_ref, justify="left")])
        node.append([S("property"), Q("Value"), Q(value), [S("at"), val_at[0], val_at[1], fa],
                     self._effects(hide=hide_value, justify="left")])
        node.append([S("property"), Q("Footprint"), Q(fp), [S("at"), X, Y, 0], self._effects(hide=True)])
        node.append([S("property"), Q("Datasheet"), Q(props.get("Datasheet", "~")), [S("at"), X, Y, 0],
                     self._effects(hide=True)])
        node.append([S("property"), Q("Description"), Q(props.get("Description", "")), [S("at"), X, Y, 0],
                     self._effects(hide=True)])
        for k, v in fields:
            node.append([S("property"), Q(k), Q(v), [S("at"), X, Y, 0], self._effects(hide=True)])
        for num in part["pins"]:
            node.append([S("pin"), Q(num), [S("uuid"), self.u(ref, num)]])
        node.append([S("instances"), [S("project"), Q(self.project),
                     [S("path"), Q("/" + self.uuid), [S("reference"), Q(ref)], [S("unit"), 1]]]])
        self.items.append(node)
        return part

    def pin(self, ref, num):
        part = self.parts[ref]
        px, py, _ = part["pins"][str(num)]
        return self._xf(part, px, py)

    def pin_dir(self, ref, num):
        part = self.parts[ref]
        return self._dir(part, part["pins"][str(num)][2])

    # ---------------------------------------------------------------- wiring
    def wire(self, *pts):
        for a, b in zip(pts, pts[1:]):
            self.items.append([S("wire"), [S("pts"), [S("xy"), _r(a[0]), _r(a[1])], [S("xy"), _r(b[0]), _r(b[1])]],
                               [S("stroke"), [S("width"), 0], [S("type"), S("default")]], [S("uuid"), self.u("w")]])

    def label(self, name, at, angle=0):
        just = "left bottom" if angle in (0, 90) else "right bottom"
        self.items.append([S("label"), Q(name), [S("at"), _r(at[0]), _r(at[1]), angle],
                           self._effects(justify=just), [S("uuid"), self.u("l", name)]])

    def stub(self, ref, num, name, length=2.54):
        """Short wire out of a pin, ending in a net label."""
        x, y = self.pin(ref, num)
        d = self.pin_dir(ref, num)
        dx, dy = round(math.cos(math.radians(d))), -round(math.sin(math.radians(d)))
        end = (x + dx * length, y + dy * length)
        self.wire((x, y), end)
        self.label(name, end, d)
        return end

    def power(self, lib_id, at, rot=0, value=None):
        self.n["#PWR"] += 1
        ref = f"#PWR{self.n['#PWR']:02d}"
        val = value or lib_id.split(":")[1]
        dy = 3.81 if lib_id == "power:GND" else -3.81
        self.add(ref, lib_id, val, at, rot, in_bom=False, val_at=(at[0] - 1.27 * len(val) * 0.4, at[1] + dy))
        return ref

    def flag(self, at, rot=0):
        self.n["#FLG"] += 1
        ref = f"#FLG{self.n['#FLG']:02d}"
        self.add(ref, "power:PWR_FLAG", "PWR_FLAG", at, rot, in_bom=False, hide_value=True)
        return ref

    def nc(self, at):
        self.items.append([S("no_connect"), [S("at"), _r(at[0]), _r(at[1])], [S("uuid"), self.u("nc")]])

    def junction(self, at):
        self.items.append([S("junction"), [S("at"), _r(at[0]), _r(at[1])], [S("diameter"), 0],
                           [S("color"), 0, 0, 0, 0], [S("uuid"), self.u("j")]])

    def text(self, s, at, size=1.27, bold=False):
        self.items.append([S("text"), Q(s), [S("exclude_from_sim"), S("no")], [S("at"), at[0], at[1], 0],
                           self._effects(size=size, justify="left bottom", bold=bold), [S("uuid"), self.u("t")]])

    def box(self, x0, y0, x1, y1):
        self.items.append([S("rectangle"), [S("start"), x0, y0], [S("end"), x1, y1],
                           [S("stroke"), [S("width"), 0], [S("type"), S("dash")]],
                           [S("fill"), [S("type"), S("none")]], [S("uuid"), self.u("r")]])

    # ---------------------------------------------------------------- output
    def _split_wires(self):
        """KiCad joins wires only at their ends: cut every wire at each point
        (pin, junction, label, flag, other wire end) that lies inside it."""
        pts = set()
        for ref, part in self.parts.items():
            for num, (px, py, _) in part["pins"].items():
                pts.add(self._xf(part, px, py))
        wires = []
        for it in self.items:
            if it[0] == "wire":
                xy = find(it, "pts")
                wires.append((it, [(float(xy[1][1]), float(xy[1][2])), (float(xy[2][1]), float(xy[2][2]))]))
                pts.update(wires[-1][1])
            elif it[0] in ("junction", "label", "no_connect"):
                at = find(it, "at")
                pts.add((float(at[1]), float(at[2])))
        out = []
        for it in self.items:
            if it[0] != "wire":
                out.append(it)
                continue
            xy = find(it, "pts")
            a = (float(xy[1][1]), float(xy[1][2]))
            b = (float(xy[2][1]), float(xy[2][2]))
            inner = []
            for q in pts:
                cross = (b[0] - a[0]) * (q[1] - a[1]) - (b[1] - a[1]) * (q[0] - a[0])
                if abs(cross) > 1e-6:
                    continue
                t = ((q[0] - a[0]) * (b[0] - a[0]) + (q[1] - a[1]) * (b[1] - a[1])) / \
                    ((b[0] - a[0]) ** 2 + (b[1] - a[1]) ** 2 or 1)
                if 1e-6 < t < 1 - 1e-6:
                    inner.append((t, q))
            chain = [a] + [q for _, q in sorted(inner)] + [b]
            for p0, p1 in zip(chain, chain[1:]):
                out.append([S("wire"), [S("pts"), [S("xy"), p0[0], p0[1]], [S("xy"), p1[0], p1[1]]],
                            [S("stroke"), [S("width"), 0], [S("type"), S("default")]], [S("uuid"), self.u("w")]])
        self.items = out

    def save(self, path):
        self._split_wires()
        doc = list(self.head)
        doc.append([S("lib_symbols")] + list(self.libsyms.values()))
        doc += self.items
        doc.append([S("sheet_instances"), [S("path"), Q("/"), [S("page"), Q("1")]]])
        doc.append([S("embedded_fonts"), S("no")])
        Path(path).write_text(dumps(doc) + "\n")
