"""Lab 12.1: a discharge test, the sag, and the internal resistance of a real cell or pack.

You log voltage and current (and, if you can, temperature) once a second while the cell or pack
runs this schedule from full charge:
    10 times:  discharge at 1C for 6 minutes (10 % of the charge), rest 10 minutes,
               a 2C pulse for 10 seconds, rest 5 minutes
    then:      discharge at 1C to the cut-off (3.0 V per cell for LiPo, 2.5-3.0 V for Li-ion)
This program reads the log (CSV: t_s, v, i_a[, temp_c]) and finds:
  * capacity (Ah), energy (Wh) and average voltage,
  * the resting voltage at each 10 % step: your own OCV table,
  * R0 (the jump when a load stops), R1 and tau (the slow recovery that follows), at each step,
  * the resistance at 1 s and 10 s of each 2C pulse.
Then it compares them with the model in battery.py and writes results/lab121_*.csv.

    python3 lab/discharge_lab.py --make-example       writes lab/example_discharge.csv
    python3 lab/discharge_lab.py lab/example_discharge.csv 5.0 1
    python3 lab/discharge_lab.py my_log.csv <rated Ah> <cells in series>

example_discharge.csv is SIMULATED with ecm.py (one 5 Ah LiPo cell, with sensor noise added):
it is NOT a measurement. Replace it with your own log.
"""
import sys
from pathlib import Path

import numpy as np
from scipy.optimize import curve_fit

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "ecm"))
import battery as b  # noqa: E402
import ecm  # noqa: E402

EXAMPLE = HERE / "example_discharge.csv"


def schedule(c_ah):
    """The test schedule as (start time s, current A) points, and its total length."""
    pts, t = [], 0.0
    for _ in range(10):
        pts += [(t, 1.0 * c_ah), (t + 360, 0.0), (t + 960, 2.0 * c_ah), (t + 970, 0.0)]
        t += 1270
    pts.append((t, 1.0 * c_ah))
    return pts, t + 3600


def make_example():
    pts, t_end = schedule(b.LIPO["q_ah"])
    r = ecm.simulate(ecm.steps(pts), t_end, s=1, p=1, dt=0.1, v_stop=3.0, mass=b.LIPO["mass"],
                     area=b.PACK_AREA / 4, h=b.H_STILL)
    rng = np.random.default_rng(12)
    keep = np.isclose(r["t"] % 1.0, 0.0, atol=1e-6)            # log once a second
    t, v, i, temp = r["t"][keep], r["v"][keep], r["i"][keep], r["temp"][keep]
    v = v + rng.normal(0, 0.001, len(v))                         # 1 mV meter noise
    i = i + rng.normal(0, 0.02, len(i))                          # 20 mA noise
    with open(EXAMPLE, "w") as fh:
        fh.write("# SIMULATED with ecm.py (one 5 Ah LiPo cell, noise added): NOT a measurement\n")
        fh.write("t_s,v,i_a,temp_c\n")
        for row in zip(t, v, i, temp):
            fh.write(",".join(f"{x:.4f}" for x in row) + "\n")
    print(f"wrote {EXAMPLE.relative_to(HERE.parent)}: {len(t)} rows, {t[-1] / 3600:.2f} h")


def load(path):
    with open(path) as fh:                   # skip comment lines, then read the named columns
        d = np.genfromtxt([ln for ln in fh if not ln.startswith("#")], delimiter=",", names=True)
    return d["t_s"], d["v"], d["i_a"]


def edges(i, level):
    """Indices where the current falls from above level to near zero (a load stops)."""
    on = i > level
    return np.flatnonzero(on[:-1] & ~on[1:]) + 1


def relax(t, v, k0, i_before, n=600):
    """Fit v(t) = v_inf - a exp(-(t - t0) / tau) to the rest that starts at index k0."""
    seg = slice(k0, k0 + n)            # the whole 10 min rest (600 samples at 1 per second)
    tt, vv = t[seg] - t[k0], v[seg]
    v_load = v[k0 - 1]
    p, _ = curve_fit(lambda x, vinf, a, tau: vinf - a * np.exp(-x / tau), tt, vv,
                     p0=(vv[-1], vv[-1] - vv[0], 20.0), maxfev=20000)
    vinf, a, tau = p
    r0 = (vinf - a - v_load) / i_before                  # the jump at t0
    r1 = a / i_before                                    # the slow part
    return r0, r1, tau, vinf


def analyse(path, c_ah, cells):
    t, v, i = load(path)
    v = v / cells
    dt = np.diff(t, prepend=t[0])
    ah = np.cumsum(i * dt) / 3600
    wh = np.cumsum(i * v * dt) / 3600 * cells
    print(f"{path.name}: {t[-1] / 3600:.2f} h, {cells} cell(s) in series, rated {c_ah} Ah")
    print(f"  capacity {ah[-1]:.3f} Ah ({ah[-1] / c_ah:.0%} of rated), energy {wh[-1]:.2f} Wh, "
          f"average {wh[-1] / ah[-1] / cells:.3f} V per cell")
    stops = edges(i, 0.5 * c_ah)
    long_stops = [k for k in stops if i[k - 300:k].min() > 0.5 * c_ah]     # after a 6 min step
    pulse_stops = [k for k in stops if k not in long_stops]
    print("  step  SoC   OCV(V)  table(V)   R0(mOhm)  R1(mOhm)  tau(s)")
    rows = []
    for n, k in enumerate(long_stops, 1):
        i_b = np.median(i[k - 30:k - 2])
        r0, r1, tau, vinf = relax(t, v, k, i_b)
        soc = 1 - ah[k] / c_ah
        rows.append((soc, vinf, r0, r1, tau))
        print(f"  {n:4d} {soc:5.0%} {vinf:8.3f} {float(b.lipo_ocv(soc)):8.3f} {r0 * 1000:10.2f} "
              f"{r1 * 1000:9.2f} {tau:7.1f}")
    print("  2C pulses: resistance seen at 1 s and at 10 s")
    for n, k in enumerate(pulse_stops, 1):
        k_on = k - 10
        i_p = np.median(i[k_on + 1:k - 1])
        v_rest = v[k_on - 1]
        r1s, r10 = (v_rest - v[k_on + 1]) / i_p, (v_rest - v[k - 1]) / i_p
        print(f"   pulse {n:2d}: {r1s * 1000:5.2f} mOhm at 1 s, {r10 * 1000:5.2f} mOhm at 10 s")
    b.RESULTS.mkdir(exist_ok=True)
    np.savetxt(b.RESULTS / "lab121_steps.csv", np.array(rows), delimiter=",",
               header="soc,ocv,r0,r1,tau", comments="", fmt="%.5f")
    model = b.LIPO
    mid = [r for r in rows if 0.2 < r[0] < 0.8]
    if mid:
        r0m, r1m, taum = (np.mean([r[j] for r in mid]) for j in (2, 3, 4))
        print(f"  20-80 % average: R0 {r0m * 1000:.2f}, R1 {r1m * 1000:.2f} mOhm, tau {taum:.1f} s "
              f"(model: {model['r0'] * 1000:.2f}, {model['r1'] * 1000:.2f} mOhm, {model['tau1']:.0f} s)")


def main():
    if len(sys.argv) > 1 and sys.argv[1] == "--make-example":
        make_example()
        return
    path = Path(sys.argv[1]) if len(sys.argv) > 1 else EXAMPLE
    c_ah = float(sys.argv[2]) if len(sys.argv) > 2 else 5.0
    cells = int(sys.argv[3]) if len(sys.argv) > 3 else 1
    if not path.exists():
        make_example()
    analyse(path, c_ah, cells)


if __name__ == "__main__":
    main()
