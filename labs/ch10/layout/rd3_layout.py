"""RD-3 layout: where everything sits in the fuselage, and the CG check (Section 10.2, RD-3 step 5).

Starts from Chapter 8's provisional parts list (labs/ch08/flight.py):
  1 battery position for the nominal CG (76 mm behind the wing's leading edge, R36)
  2 does it fit? Bays checked deck by deck: Ch 8's positions clash, so the layout is changed
    (two decks: camera below looking through a hatch, battery above it; autopilot forward)
  3 battery marks for each payload (camera fitted / removed) to keep the CG in the band
  4 tail volumes (R37) from the layout's real distances
x is measured backwards from the wing's leading edge, in metres.

Run:  python labs/ch10/layout/rd3_layout.py
"""
import pathlib
import sys

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parents[1] / "ch08"))
import flight as f  # noqa: E402

CG_NOM, CG_FWD, CG_AFT = 0.076, 0.064, 0.089        # m behind the leading edge (R36)
POD = (-0.455, 0.295)                               # fuselage pod: centre -0.08 m, 0.75 m long
BATTERY_L = 0.170                                   # 4S 10,000 mAh pack, m

# bays: item -> (length m, deck). One deck in Ch 8's first idea; two decks in the Ch 10 layout.
SIZES = {"motor, propeller, mount": 0.070, "ESC": 0.060, "autopilot, GPS, radio": 0.120,
         "mapping camera": 0.100}
CH8 = dict(parts=f.RD3_PARTS, deck={k: "main" for k in SIZES}, battery_deck="main")
CH10 = dict(parts=[(n, m, -0.115 if n.startswith("autopilot") else x, L) for n, m, x, L in f.RD3_PARTS],
            deck={"motor, propeller, mount": "main", "ESC": "main", "autopilot, GPS, radio": "upper",
                  "mapping camera": "lower"}, battery_deck="upper")


def battery_x(parts, cg=CG_NOM):
    m = sum(p[1] for p in parts) + f.RD3_BATTERY
    return (cg * m - sum(p[1] * p[2] for p in parts)) / f.RD3_BATTERY


def cg_of(parts, xb):
    m = sum(p[1] for p in parts) + f.RD3_BATTERY
    return (sum(p[1] * p[2] for p in parts) + f.RD3_BATTERY * xb) / m


def check(name, lay):
    xb = battery_x(lay["parts"])
    b0, b1 = xb - BATTERY_L / 2, xb + BATTERY_L / 2
    print(f"   {name}: battery centre {xb * 1000:+.0f} mm, occupying {b0 * 1000:+.0f} to {b1 * 1000:+.0f} mm"
          f" ({lay['battery_deck']} deck)")
    clashes = 0
    for n, m, x, _ in lay["parts"]:
        if n not in SIZES:
            continue
        a, b = x - SIZES[n] / 2, x + SIZES[n] / 2
        same = lay["deck"][n] in (lay["battery_deck"], "main") or lay["battery_deck"] == "main"
        clash = same and not (b <= b0 or a >= b1)
        clashes += clash
        print(f"      {n:24s} {a * 1000:+5.0f} to {b * 1000:+5.0f} mm, {lay['deck'][n]:5s} deck"
              f"  {'CLASH' if clash else 'clear'}")
    inside = POD[0] <= b0 and b1 <= POD[1]
    print(f"      battery inside the pod ({POD[0] * 1000:+.0f} to {POD[1] * 1000:+.0f} mm): {'yes' if inside else 'NO'};"
          f" {clashes} clash(es)")
    return xb


def main():
    print("1-2  Battery for a CG at 76 mm, and whether everything fits")
    check("Ch 8 first idea (one deck)", CH8)
    xb = check("Ch 10 layout (two decks, autopilot forward)", CH10)

    print("3  Battery marks for each payload (CG back to 76 mm)")
    parts = CH10["parts"]
    cam = next(p for p in parts if p[0] == "mapping camera")
    nocam = [p for p in parts if p is not cam]
    xb2 = battery_x(nocam)
    print(f"     camera fitted : {xb * 1000:+.0f} mm;  camera removed: {xb2 * 1000:+.0f} mm"
          f" (mark {abs(xb2 - xb) * 1000:.0f} mm {'forward' if xb2 < xb else 'back'})")
    forgot = cg_of(nocam, xb)
    print(f"     camera removed but battery not moved: CG {forgot * 1000:.0f} mm"
          f" ({'inside' if CG_FWD <= forgot <= CG_AFT else 'OUTSIDE'} the {CG_FWD * 1000:.0f}-{CG_AFT * 1000:.0f} mm band)")
    heavy = cg_of(parts + [("survey camera, heavier", 0.15, 0.05, 0.0)], xb)
    print(f"     a camera 150 g heavier, battery not moved: CG {heavy * 1000:.0f} mm"
          f" ({'inside' if CG_FWD <= heavy <= CG_AFT else 'OUTSIDE'})")

    vh = f.RD3_ST * f.RD3_LT / (f.RD3_S * f.RD3_C)
    vv = f.RD3_SV * f.RD3_LT / (f.RD3_S * f.RD3_B)
    print(f"4  Tail arm {f.RD3_LT:.2f} m: V_H = {vh:.2f} (R37 >= 0.40), V_V = {vv:.3f} (R37 >= 0.025);"
          f" tail aerodynamic centre at {(f.RD3_H_AC * f.RD3_C + f.RD3_LT) * 1000:+.0f} mm,"
          f" boom from {POD[1] * 1000:+.0f} mm")


if __name__ == "__main__":
    main()
