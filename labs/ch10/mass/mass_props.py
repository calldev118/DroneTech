"""RD-2 mass properties from the CAD model, against the Ch 1 budget and the Ch 5 estimate (Section 10.6).

Reads rd2_mass.json (and rd2_mass_v1.json if present), written by labs/ch10/cad/rd2_frame.py.
  1  mass by budget line: CAD vs the Ch 1 mass budget
  2  centre of gravity and inertia tensor about it, converted from CAD axes to body axes (FRD)
  3  compared with the Ch 5 hand estimate (labs/ch05/inertia)
  4  what the extra grams cost in hover power and flight time (P ~ m^1.5 at fixed rotor area)
  5  v1 (first CAD pass) vs v2 (lightened): where the grams came from

Run:  python labs/ch10/mass/mass_props.py
"""
import json
import pathlib

import numpy as np

HERE = pathlib.Path(__file__).resolve().parent
np.set_printoptions(precision=5, suppress=True)

BUDGET = {  # Ch 1 mass budget, g
    "frame + landing gear": 330, "motors": 220, "ESCs": 100, "propellers": 52, "battery": 520,
    "FC + GNSS + power module": 110, "receiver + telemetry": 40, "wiring": 90, "camera + gimbal": 300}
CH5 = dict(m=1.762, cg=(9.8, 0.0, 20.7),          # Ch 5 estimate, FRD, mm from the plate centre
           I=np.array([[0.01395, 0, -0.00148], [0, 0.01646, 0], [-0.00148, 0, 0.02312]]))
HOVER_W, ENDURANCE_MIN, M0 = 184.1, 19.3, 1.762    # Ch 6/7: hover electrical power and time at 1.762 kg


def budget_line(p):
    n = p["name"]
    if p["group"] == "Frame":
        return "frame + landing gear"
    for key, line in (("motor mount", "frame + landing gear"), ("motor", "motors"), ("ESC", "ESCs"),
                      ("propeller", "propellers"), ("battery tray", "frame + landing gear"),
                      ("battery", "battery"), ("wiring", "wiring"), ("receiver", "receiver + telemetry"),
                      ("camera", "camera + gimbal"), ("gimbal plate", "frame + landing gear")):
        if n.startswith(key):
            return line
    return "FC + GNSS + power module"


def load(name):
    path = HERE / name
    return json.loads(path.read_text()) if path.exists() else None


def totals(parts):
    m = sum(p["mass_g"] for p in parts) / 1000                            # kg
    c = sum(p["mass_g"] / 1000 * np.array(p["com_mm"]) for p in parts) / m   # mm, CAD axes
    I = np.zeros((3, 3))
    for p in parts:                                                       # parallel axis (Steiner)
        d = (np.array(p["com_mm"]) - c) / 1000
        I += np.array(p["inertia_kgm2"]) + p["mass_g"] / 1000 * (d @ d * np.eye(3) - np.outer(d, d))
    return m, c, I


def to_frd(c, I):
    """CAD axes (x forward, y left, z up) -> body axes FRD (x forward, y right, z down).
    The change is R = diag(1, -1, -1): c' = R c, I' = R I R^T, so Ixy and Ixz change sign."""
    R = np.diag([1.0, -1.0, -1.0])
    return R @ c, R @ I @ R.T


def main():
    v2 = load("rd2_mass.json")
    parts = v2["parts"]
    m, c, I = totals(parts)

    print("1  Mass by budget line (CAD v2 vs Ch 1 budget), g")
    lines = {k: 0.0 for k in BUDGET}
    for p in parts:
        lines[budget_line(p)] += p["mass_g"]
    for k, b in BUDGET.items():
        print(f"   {k:28s} {lines[k]:7.1f}  budget {b:4d}  {lines[k] - b:+6.1f}")
    print(f"   {'total':28s} {m * 1000:7.1f}  budget {sum(BUDGET.values()):4d}  {m * 1000 - 1762:+6.1f}")

    print("\n   The frame line, part by part (g):")
    frame = sorted((p for p in parts if budget_line(p) == "frame + landing gear"), key=lambda p: -p["mass_g"])
    kinds = {}
    for p in frame:
        key = " ".join(w for w in p["name"].split() if not w.isdigit())
        kinds.setdefault(key, [0, 0.0, p["material"]])
        kinds[key][0] += 1
        kinds[key][1] += p["mass_g"]
    for key, (n, g, mat) in sorted(kinds.items(), key=lambda kv: -kv[1][1]):
        print(f"   {n} x {key:24s} {g:6.1f}   {mat}")

    cf, If = to_frd(c, I)
    print("\n2  Centre of gravity and inertia (FRD body axes, about the CG)")
    print(f"   battery centre placed at x = {v2['battery_x_mm']:.1f} mm to bring the CG over the centre")
    print(f"   CG = ({cf[0]:+.1f}, {cf[1]:+.1f}, {cf[2]:+.1f}) mm   (z > 0 is BELOW the arm centre line)")
    print(f"   I (kg m^2) =\n{If}")
    w, V = np.linalg.eigh(If)
    k = int(np.argmax(np.abs(V[2])))
    tilt = np.degrees(np.arctan2(abs(V[0, k]), abs(V[2, k])))
    print(f"   principal moments {w}; principal yaw axis tilted {tilt:.1f} deg from body z")

    print("\n3  CAD vs the Ch 5 hand estimate")
    for lab, a, b in (("mass, kg", m, CH5["m"]), ("CG x, mm", cf[0], CH5["cg"][0]),
                      ("CG z, mm", cf[2], CH5["cg"][2]), ("Ixx", If[0, 0], CH5["I"][0, 0]),
                      ("Iyy", If[1, 1], CH5["I"][1, 1]), ("Izz", If[2, 2], CH5["I"][2, 2]),
                      ("Ixz (prod)", -If[0, 2], -CH5["I"][0, 2])):     # product = minus the matrix entry
        rel = f"{(a - b) / abs(b) * 100:+5.0f} %" if abs(b) > 1e-9 else ""
        print(f"   {lab:10s} CAD {a:9.5f}   Ch 5 {b:9.5f}   {rel}")
    print("   (Ch 5 put the battery at x = 0 and the camera at x = +70 mm; the CAD trims the battery")
    print("    to centre the CG, which is why CG x moves to 0)")

    print("\n4  What the extra mass costs (hover power ~ m^1.5 for the same propellers)")
    for mass in (M0, m, 2.0):
        P = HOVER_W * (mass / M0) ** 1.5
        t = ENDURANCE_MIN * (HOVER_W / P)
        print(f"   {mass * 1000:6.0f} g: hover {P:5.1f} W, flight time {t:4.1f} min ({t - ENDURANCE_MIN:+.1f})")
    dt_per_10g = ENDURANCE_MIN * (1 - (1 + 0.010 / M0) ** -1.5) * 60
    print(f"   rule of thumb for RD-2: every 10 g costs about {dt_per_10g:.0f} s of hover")

    v1 = load("rd2_mass_v1.json")
    if v1:
        print("\n5  v1 (first CAD pass) vs v2 (lightened), g")
        a = {p["name"]: p["mass_g"] for p in v1["parts"]}
        b = {p["name"]: p["mass_g"] for p in parts}
        diff = {}
        for n in a:
            key = " ".join(w for w in n.split() if not w.isdigit())
            diff.setdefault(key, 0.0)
            diff[key] += a[n] - b.get(n, 0.0)
        for key, d in sorted(diff.items(), key=lambda kv: -kv[1]):
            if abs(d) > 0.5:
                print(f"   {key:26s} -{d:5.1f}")
        print(f"   total {v1['total_mass_g']:.0f} -> {v2['total_mass_g']:.0f} g"
              f" ({v2['total_mass_g'] - v1['total_mass_g']:+.0f} g)")


if __name__ == "__main__":
    main()
