"""Kirchhoff's laws on RD-2's power path (Chapter 11, Section 11.1).

  1  where the volts go: KVL from the cells to one ESC, hover and full throttle
  2  KCL at the distribution board: four ESCs and the avionics
  3  sag and brown-out: the worst moment of a flight, and the 5 V supplies' headroom
  4  the 5 V budget: what the flight controller's supply must carry

Run:  python3 power_path.py
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import elec as E  # noqa: E402


def path_drops(i_batt):
    """Per-element voltage drop (V) and loss (W) with i_batt from the battery.

    Elements marked "esc" carry one ESC's share; losses for those are for all four ESCs."""
    i_esc = (i_batt - E.I_AVIONICS * 5.2 / 14.8) / 4
    rows = []
    for name, r, which in E.PATH:
        i = i_batt if which == "all" else i_esc
        n = 1 if which == "all" else 4
        rows.append((name, i * r, n * i * i * r))
    return rows


def v_at_esc(v_ocv, i_batt, cold=False):
    """Voltage at one ESC's input: open-circuit voltage minus every drop (KVL)."""
    rows = path_drops(i_batt)
    extra = E.R_PACK * i_batt if cold else 0.0       # a cold pack: about twice the resistance
    return v_ocv - sum(v for _, v, _ in rows) - extra


def main():
    print(__doc__.split("\n\n")[0])
    # 1 -------------------------------------------------------------------------------
    for label, i in (("hover", E.I_HOVER), ("full throttle", E.I_FULL)):
        rows = path_drops(i)
        outside = rows[1:]
        print(f"\n1  {label}: {i:.1f} A from the battery")
        for name, v, p in rows:
            print(f"   {name:34s} {v*1e3:6.1f} mV  {p:6.2f} W")
        vtot = sum(v for _, v, _ in rows)
        print(f"   total drop {vtot:.3f} V ({vtot/E.V_NOM*100:.1f} % of 14.8 V); "
              f"outside the cells {sum(v for _, v, _ in outside):.3f} V, "
              f"{sum(p for _, _, p in outside):.2f} W")
        pin = E.V_NOM * i
        print(f"   power drawn {pin:.0f} W; lost in wiring and contacts "
              f"{sum(p for _, _, p in outside)/pin*100:.2f} %")

    # 2 -------------------------------------------------------------------------------
    print("\n2  KCL at the PDB (hover): in = 4 ESCs + avionics supply")
    i_av = E.I_AVIONICS * 5.2 / (0.88 * 14.8)          # 5.2 V supply, 88 % efficient
    i_esc = (E.I_HOVER - i_av) / 4
    print(f"   avionics take {i_av:.3f} A from the pack; each ESC {i_esc:.2f} A; "
          f"sum {4*i_esc + i_av:.2f} A = {E.I_HOVER} A")

    # 3 -------------------------------------------------------------------------------
    print("\n3  Sag at the worst moment: land threshold, then a full-throttle punch")
    v_land = E.V_LAND                                  # 13.2 V under hover load (R14)
    v_ocv = v_land + E.R_PACK * E.I_HOVER              # what the pack would show at rest
    for cold in (False, True):
        v = v_at_esc(v_ocv, E.I_FULL, cold)
        print(f"   {'cold pack (2 x R)' if cold else 'warm pack':18s}: OCV {v_ocv:.2f} V, "
              f"at the ESC {v:.2f} V ({v/E.CELLS:.2f} V per cell)")
    print("   5.2 V buck needs about 5.2 + 0.8 = 6.0 V in: margin "
          f"{v_at_esc(v_ocv, E.I_FULL, True) - 6.0:.1f} V even cold")
    # A tiny 1S drone for comparison: its 3.3 V comes from an LDO that needs 3.3 + 0.2 V in
    for v_rest in (4.2, 3.7):
        v1 = v_rest - 10.0 * 0.060                     # 10 A punch, 60 milliohm cell + leads
        print(f"   1S drone (60 milliohm), {v_rest} V at rest, 10 A punch: {v1:.2f} V "
              f"-> 3.3 V LDO {'holds' if v1 >= 3.5 else 'BROWNS OUT (needs 3.5 V)'}")

    # 4 -------------------------------------------------------------------------------
    print("\n4  5 V budget (typical / peak, A)")
    typ = sum(a for _, a, _ in E.AVIONICS)
    peak = sum(b for _, _, b in E.AVIONICS)
    for name, a, b in E.AVIONICS:
        print(f"   {name:36s} {a:5.2f} {b:5.2f}")
    print(f"   {'total':36s} {typ:5.2f} {peak:5.2f}  -> {peak*5.2:.1f} W at 5.2 V")
    print(f"   power module supply 3 A: margin {3/peak:.1f} x at peak")
    print(f"   adding the camera ({E.CAMERA_5V} A) would give {peak + E.CAMERA_5V:.2f} A, "
          "above the flight controller's 1.5 A port limit: the camera gets its own BEC")


if __name__ == "__main__":
    main()
