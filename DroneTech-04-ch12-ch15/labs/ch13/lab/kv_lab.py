"""Lab 13.1: measure a motor's KV, resistance, no-load current and inductance; read its rpm.

Fill measurements.csv (columns below) from your own bench and run:
    python3 labs/ch13/lab/kv_lab.py labs/ch13/lab/measurements.csv
Without an argument it analyses example_kv.csv, which is SIMULATED: made by make_example()
from an "MN2212 KV780" whose true values are a little off its label, plus meter noise.
It is not a measurement of a real motor.

Rows (kind, a, b, c):
  drill,   rpm (tachometer),        V_rms line to line (meter AC),  f_e Hz (meter Hz, or blank)
  spin,    supply V at the ESC,     supply current A,               rpm (ESC telemetry)
  rpair,   pair (AB, BC or CA),     test current A,                 volts across the pair
  lpair,   pair,                    rotor angle deg,                inductance uH (LCR at 1 kHz)
"""
import csv
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import motor as M  # noqa: E402

K_RMS = 3 * math.sqrt(2) / math.pi      # 1.3505: DC-equivalent volts per line-to-line rms volt


def make_example(path=HERE / "example_kv.csv", seed=13):
    rng = np.random.default_rng(seed)
    kv, rm, io10, l_ll, pp = 768.0, 0.176, 0.41, 40e-6, 6        # "true" values of this motor
    rows = []
    for rpm in (1500, 2500, 3500, 4500):                          # cordless drill, 4 speeds
        r = rpm * (1 + rng.normal(0, 0.004))
        v = rpm / kv / K_RMS * (1 + rng.normal(0, 0.005))
        rows.append(("drill", f"{r:.0f}", f"{v:.3f}", f"{rpm*pp/60*(1+rng.normal(0,0.002)):.1f}"))
    for vs in (6.0, 8.0, 10.0, 12.0):                             # no-load spin, full throttle
        i0 = io10 * (vs / 10) ** 0.6 * (1 + rng.normal(0, 0.03))
        e = vs - i0 * (rm + M.R_ESC) - 0.03                       # small ESC and lead drop
        rpm = kv * e * (1 + rng.normal(0, 0.003))
        rows.append(("spin", f"{vs:.2f}", f"{i0:.3f}", f"{rpm:.0f}"))
    for pair, f in (("AB", 1.00), ("BC", 1.01), ("CA", 0.99)):
        rows.append(("rpair", pair, "1.000", f"{rm*f*(1+rng.normal(0,0.004)):.4f}"))
    for pair in ("AB", "BC", "CA"):
        for ang in (0, 15, 30):
            lv = l_ll * (1 + 0.08 * math.cos(math.radians(2 * pp * ang))) * 1e6
            rows.append(("lpair", pair, str(ang), f"{lv*(1+rng.normal(0,0.01)):.1f}"))
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["# SIMULATED example for Lab 13.1, made by kv_lab.py make_example(); "
                    "not a real measurement"])
        w.writerow(["kind", "a", "b", "c"])
        w.writerows(rows)
    return path


def read(path):
    rows = []
    for ln in Path(path).read_text().splitlines():
        if not ln or ln.startswith("#") or ln.startswith("kind"):
            continue
        rows.append(next(csv.reader([ln])))
    return rows


def analyse(path, label_kv=780, pp=6):
    rows = read(path)
    drill = np.array([[float(r[1]), float(r[2])] for r in rows if r[0] == "drill"])
    spin = np.array([[float(r[1]), float(r[2]), float(r[3])] for r in rows if r[0] == "spin"])
    rp = [(r[1], float(r[2]), float(r[3])) for r in rows if r[0] == "rpair"]
    lp = [(r[1], float(r[2]), float(r[3])) for r in rows if r[0] == "lpair"]
    out = {}
    # A. drill: slope of rpm against DC-equivalent volts through the origin
    x = drill[:, 1] * K_RMS
    kv_a = float(np.sum(x * drill[:, 0]) / np.sum(x * x))
    fe = [float(r[3]) for r in rows if r[0] == "drill" and r[3]]
    print(f"A. back-driven: KV = rpm / (1.3505 x V_rms) = {kv_a:.0f} rpm/V (label {label_kv})")
    if fe:
        print(f"   frequency check: f_e x 60 / rpm = {np.mean(np.array(fe)*60/drill[:,0]):.2f} "
              f"pole pairs")
    # C. resistance
    r_pairs = {p: v / i for p, i, v in rp}
    r_mean = float(np.mean(list(r_pairs.values())))
    spread = (max(r_pairs.values()) - min(r_pairs.values())) / r_mean * 100
    print("C. resistance " + ", ".join(f"{p} {v*1e3:.1f}" for p, v in r_pairs.items())
          + f" mOhm; mean {r_mean*1e3:.1f}, spread {spread:.1f} % "
          + ("(within 5 %: balanced)" if spread <= 5 else "(over 5 %: suspect a winding or joint)"))
    # B. no-load spin: KV from rpm / (V - I R), and Io
    e = spin[:, 0] - spin[:, 1] * (r_mean + M.R_ESC)
    kv_b = float(np.sum(e * spin[:, 2]) / np.sum(e * e))
    io10 = float(np.interp(10.0, spin[:, 0], spin[:, 1]))
    print(f"B. no-load spin: KV = rpm / (V - I R) = {kv_b:.0f} rpm/V; Io at 10 V = {io10:.2f} A")
    # D. inductance
    lv = np.array([v for _, _, v in lp])
    print(f"D. inductance {lv.mean():.1f} uH line to line (range {lv.min():.1f}-{lv.max():.1f} uH "
          f"as the rotor turns)")
    out.update(kv_a=kv_a, kv_b=kv_b, r=r_mean, io10=io10, l_ll=lv.mean() * 1e-6)
    print(f"Use in motor.py: Motor(kv={kv_b:.0f}, rm={r_mean:.3f}, io={io10:.2f}, "
          f"l_ll={lv.mean()*1e-6:.1e})")
    m_true = M.Motor(kv_b, r_mean, io10, l_ll=out["l_ll"])
    h = M.thrust_point(m_true, M.RD2_W / 4)
    print(f"RD-2 hover with the measured motor: {h['i_m']:.2f} A, duty {h['duty']:.3f}, "
          f"battery {4*h['p_batt']:.1f} W")
    M.RESULTS.mkdir(exist_ok=True)
    with open(M.RESULTS / "lab131.csv", "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["kind", "x", "y"])
        for a, b in drill:
            w.writerow(["drill", f"{b*K_RMS:.4f}", f"{a:.1f}"])
        for v, i, r in spin:
            w.writerow(["spin", f"{v - i*(r_mean+M.R_ESC):.4f}", f"{r:.1f}"])
        for v, i, r in spin:
            w.writerow(["io", f"{v:.3f}", f"{i:.4f}"])
        w.writerow(["fit", f"{kv_a:.2f}", f"{kv_b:.2f}"])
    return out


if __name__ == "__main__":
    if len(sys.argv) > 1:
        analyse(sys.argv[1])
    else:
        p = HERE / "example_kv.csv"
        if not p.exists():
            make_example(p)
        print("Analysing the SIMULATED example (see the file header)\n")
        analyse(p)
