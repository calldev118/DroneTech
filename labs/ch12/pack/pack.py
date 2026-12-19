"""Cells in series and parallel, the weakest cell, and balancing (Section 12.4).

  1. nSmP sums for the packs this chapter compares.
  2. A 4S pack with one tired cell, flown to R14's thresholds: the pack voltage looks fine
     while one cell is pushed far lower.
  3. Charging that pack: with no balance leads (one cell overcharged), with cell monitoring
     but no balancing (the pack never gets full), and with a balancing charger.
Each cell is its own equivalent circuit (ecm.py's model) and carries the same current.
Writes results/weak_cell.csv and results/balance.csv for the figures.

    python3 pack/pack.py
"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import battery as b  # noqa: E402

# Beyond the table the OCV of a lithium cell moves steeply: above 100 % is overcharge, below
# 0 % over-discharge (both damage the cell; these extensions are for the model only).
OVER_SOC = np.array([1.00, 1.02, 1.05, 1.10])
OVER_OCV = np.array([4.20, 4.26, 4.38, 4.60])
UNDER_SOC = np.array([-0.10, -0.05, -0.02, 0.0])
UNDER_OCV = np.array([1.50, 2.50, 3.00, 3.27])


def ocv(soc):
    soc = np.clip(soc, -0.10, 1.10)
    inside = b.lipo_ocv(soc)
    return np.where(soc > 1.0, np.interp(soc, OVER_SOC, OVER_OCV),
                    np.where(soc < 0.0, np.interp(soc, UNDER_SOC, UNDER_OCV), inside))


class String:
    """Cells in series, each with its own capacity, resistance and state of charge."""

    def __init__(self, q_ah, r_scale, soc0, cell=b.LIPO):
        self.q = np.asarray(q_ah, float)
        self.rs = np.asarray(r_scale, float)
        self.soc = np.asarray(soc0, float).copy()
        self.v1 = np.zeros_like(self.q)
        self.cell = cell

    def r(self):
        f = b.r_soc_factor(np.clip(self.soc, 0, 1)) * self.rs
        return self.cell["r0"] * f, self.cell["r1"] * f

    def volts(self, i):
        r0, _ = self.r()
        return ocv(self.soc) - self.v1 - i * r0          # i > 0 discharging, < 0 charging

    def step(self, i, dt, bleed=None):
        """Advance dt seconds with string current i; bleed: extra discharge current per cell."""
        cell_i = i + (bleed if bleed is not None else 0.0)
        _, r1 = self.r()
        a = math.exp(-dt / self.cell["tau1"])
        self.v1 = self.v1 * a + cell_i * r1 * (1 - a)
        self.soc = self.soc - cell_i * dt / (3600 * self.q)


def nsmp_table():
    rows = []
    for cell, s, p in [(b.LIPO, 4, 1), (b.LIPO, 4, 2), (b.P45B, 4, 1), (b.P45B, 4, 2),
                       (b.M50, 4, 2), (b.LIPO, 6, 1)]:
        k = b.pack(cell, s, p)
        rows.append((f"{s}S{p}P {cell['name']}", k))
    return rows


def weak_cell_flight(p_watts=b.RD2_P_HOVER, dt=1.0):
    """Hover on constant power until the pack average reaches R14's land threshold, 3.3 V."""
    st = String(q_ah=[5.0, 5.0, 4.95, 4.25], r_scale=[1, 1, 1.05, 1.6], soc0=[1, 1, 1, 1])
    out = []
    t, pack_rtl, cell_rtl = 0.0, None, None
    while t < 2400:
        e = float(np.sum(ocv(st.soc) - st.v1))
        r0 = float(np.sum(st.r()[0]))
        i = (e - math.sqrt(max(e * e - 4 * r0 * p_watts, 0))) / (2 * r0)
        v = st.volts(i)
        out.append([t, i, v.sum(), *v])
        if pack_rtl is None and v.sum() / 4 < b.RD2_RTL_V:
            pack_rtl = (t, v.copy(), st.soc.copy())
        if cell_rtl is None and v.min() < b.RD2_RTL_V:
            cell_rtl = (t, v.copy())
        if v.sum() / 4 < b.RD2_LAND_V:
            break
        st.step(i, dt)
        t += dt
    return np.array(out), pack_rtl, cell_rtl


def charge(st, i_cc, v_cell_max=4.20, mode="balance", bleed_a=0.3, i_end=None, dt=2.0,
           t_max=4 * 3600):
    """CC/CV charge of a series string.

    mode "pack":    charger sees only the pack voltage (no balance lead): CV at 4 x 4.20 V.
    mode "monitor": charger watches every cell, stops the CC phase when any cell reaches 4.20 V,
                    then holds that cell at 4.20 V (CV on the highest cell), no balancing.
    mode "balance": as "monitor", plus a bleed resistor across any cell more than 5 mV above the
                    lowest, carrying bleed_a (passive balancing).
    The charge ends when the current falls to i_end (default C/10) and, when balancing, the
    cells are within 10 mV.
    """
    n = len(st.q)
    i_end = i_end if i_end is not None else 0.1 * st.q.min()
    i = i_cc
    rows, t = [], 0.0
    while t < t_max:
        bleed = np.zeros(n)
        v_rest_like = st.volts(0.0)
        if mode == "balance":
            bleed = np.where(v_rest_like - v_rest_like.min() > 0.005, bleed_a, 0.0)
        r0, _ = st.r()
        if mode == "pack":
            v_pack_cc = float(np.sum(ocv(st.soc) - st.v1 + i_cc * r0))
            if v_pack_cc > n * v_cell_max:            # CV on the pack voltage
                i = float((n * v_cell_max - np.sum(ocv(st.soc) - st.v1)) / np.sum(r0))
            else:
                i = i_cc
        else:
            v_cc = ocv(st.soc) - st.v1 + i_cc * r0
            if v_cc.max() > v_cell_max:                # CV on the highest cell
                k = int(np.argmax(v_cc))
                i = float((v_cell_max - (ocv(st.soc[k]) - st.v1[k])) / r0[k])
            else:
                i = i_cc
        i = max(i, 0.0)
        v = st.volts(-i)
        rows.append([t, i, *v, *st.soc, *bleed])
        spread = v.max() - v.min()
        if i <= i_end and (mode != "balance" or spread < 0.010):
            break
        st.step(-i, dt, bleed=bleed)
        t += dt
    return np.array(rows)


def main():
    b.RESULTS.mkdir(exist_ok=True)
    print("1. Series and parallel: the sums")
    for name, k in nsmp_table():
        print(f"   {name:34s} {k['v']:5.1f} V {k['q']:5.2f} Ah {k['wh']:6.1f} Wh  "
              f"R {k['r'] * 1000:5.1f} mOhm  cells {k['cell_kg'] * 1000:4.0f} g")

    print("\n2. A 4S pack with one tired cell (4.25 Ah, 1.6 x resistance) in hover")
    data, pack_rtl, cell_rtl = weak_cell_flight()
    np.savetxt(b.RESULTS / "weak_cell.csv", data, delimiter=",",
               header="t_s,i_a,v_pack,v1,v2,v3,v4", comments="", fmt="%.4f")
    t, v, soc = pack_rtl
    print(f"   pack average reaches {b.RD2_RTL_V} V/cell at {t / 60:.1f} min: the cells are then "
          + ", ".join(f"{x:.2f}" for x in v) + " V, charge "
          + ", ".join(f"{max(x, 0):.0%}" for x in soc))
    t2, v2 = cell_rtl
    print(f"   but the tired cell reached {b.RD2_RTL_V} V at {t2 / 60:.1f} min, "
          f"{(t - t2) / 60:.1f} min earlier; when the pack average reaches {b.RD2_LAND_V} V "
          f"({data[-1, 0] / 60:.1f} min) it is at {data[-1, 6]:.2f} V under load")

    print("\n3. Charging that pack at 1C (5 A) after the flight")
    soc_after = [0.15, 0.15, 0.14, 0.03]
    with open(b.RESULTS / "balance.csv", "w") as fh:
        fh.write("mode,t_s,i_a,v1,v2,v3,v4\n")
        for mode in ("pack", "monitor", "balance"):
            st = String(q_ah=[5.0, 5.0, 4.95, 4.25], r_scale=[1, 1, 1.05, 1.6], soc0=soc_after)
            rows = charge(st, i_cc=5.0, mode=mode)
            vmax = rows[:, 2:6].max(axis=0)
            soc_end = rows[-1, 6:10]
            print(f"   {mode:8s}: {rows[-1, 0] / 60:5.1f} min, highest cell voltages "
                  + ", ".join(f"{x:.3f}" for x in vmax) + "; ends at SoC "
                  + ", ".join(f"{x:.0%}" for x in soc_end))
            for r_ in rows[::5]:
                fh.write(f"{mode}," + ",".join(f"{x:.4f}" for x in r_[:6]) + "\n")


if __name__ == "__main__":
    main()
