"""The mixer and control allocation on RD-2, and on hex and octo frames (book Section 20.4).

    python labs/ch20/mixer/mixer_lab.py

1. RD-2's effectiveness matrix B and mixer B+.
2. Three saturation cases, each allocated four ways: plain B+, B+ then clip, and the PX4
   sequential desaturation with MC_AIRMODE 0 and 1.
3. What can each frame do at hover? Roll-pitch moment polygons (linear programming) for a
   quad, a hex and an octo built from RD-2's rotor; then the same with one rotor failed.
Writes labs/ch20/results/mixer.json and mixer_polygons.npz for the figures.
"""
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
import rd2model as RD  # noqa: E402
from quadsim import alloc as A  # noqa: E402

T_MAX = RD.K_T * RD.motor_steady(1.0) ** 2        # N per rotor at full duty (Section 20.3)
T_MIN = 0.05 * T_MAX                               # spinning slowly, never stopped in flight
W = RD.WEIGHT


def report(name, B, alloc, cmd):
    t = alloc(cmd)
    got = B @ t
    return dict(case=name, method=f"{alloc.method}{'' if alloc.method != 'px4' else alloc.airmode}",
                asked=list(cmd), got=[float(g) for g in got], thrusts=[float(x) for x in t])


def main():
    r, s = RD.rotor_positions()
    B = A.effectiveness(r, s, RD.C_YAW)
    mix = A.pinv(B)
    np.set_printoptions(precision=4, suppress=True)
    print(f"Rotor limits {T_MIN:.2f} .. {T_MAX:.2f} N, hover {W / 4:.2f} N each\n")
    print("B (rows T, Mx, My, Mz; columns motors 1-4):\n", B)
    print("\nMixer B+ (rows motors 1-4; columns T, Mx, My, Mz):\n", mix)
    out = dict(t_max=T_MAX, t_min=T_MIN, B=B.tolist(), mix=mix.tolist(), cases=[])
    # moments available at hover from the arm alone (each axis by itself)
    roll_max = A.max_moment(B, T_MIN, T_MAX, (1.0, 0.0), W)
    yaw_max = A.max_moment(B, T_MIN, T_MAX, (0.0, 0.0, 1.0), W)
    print(f"\nAt hover: roll alone up to {roll_max:.2f} N m, yaw alone up to {yaw_max:.3f} N m "
          f"(ratio {roll_max / yaw_max:.1f})")
    out.update(roll_max=roll_max, yaw_max=yaw_max)
    cases = [
        ("climb + roll", [0.92 * 4 * T_MAX, 1.2, 0.0, 0.0]),
        ("descend + roll", [0.30 * W, 0.9, 0.0, 0.0]),
        ("hover + roll + yaw", [W, 1.0, 0.0, 0.25]),
    ]
    methods = [A.Allocator(B, T_MIN, T_MAX, "pinv"), A.Allocator(B, T_MIN, T_MAX, "clip"),
               A.Allocator(B, T_MIN, T_MAX, "px4", 0), A.Allocator(B, T_MIN, T_MAX, "px4", 1)]
    for name, cmd in cases:
        print(f"\n{name}: asked T {cmd[0]:.2f} N, M = {cmd[1:]} N m")
        for m in methods:
            rep = report(name, B, m, np.array(cmd))
            out["cases"].append(rep)
            g = rep["got"]
            print(f"  {rep['method']:6s} thrusts {np.round(rep['thrusts'], 2)} -> T {g[0]:6.2f}"
                  f"  Mx {g[1]:+.3f}  My {g[2]:+.3f}  Mz {g[3]:+.4f}")
    # ---- frames: same rotor, same arm, each carrying the same 1,897.6 g drone
    polys, margins = {}, {}
    for fr in ("quadx", "hexx", "hexppnnpn", "octox"):
        rr, ss = A.frame(fr, RD.R_ARM)
        Bf = A.effectiveness(rr, ss, RD.C_YAW)
        n = len(ss)
        polys[fr] = np.array(A.attainable_polygon(Bf, T_MIN, T_MAX, W, n_dir=120))
        margins[fr] = dict(all=A.control_margin(Bf, T_MIN, T_MAX, W, n_dir=300))
        per = []
        for k in range(n):
            ok = np.ones(n, bool)
            ok[k] = False
            m = A.control_margin(Bf, T_MIN, T_MAX, W, ok=ok, n_dir=200)
            per.append(float(m))          # < 0: cannot even hover with zero moments
            if k == 0:
                polys[fr + "_fail"] = np.array(A.attainable_polygon(Bf, T_MIN, T_MAX, W, 120, ok=ok))
        margins[fr]["one_failed"] = per
        margins[fr]["controllable_failures"] = int(sum(m > 1e-6 for m in per))
        yaw = A.max_moment(Bf, T_MIN, T_MAX, (0.0, 0.0, 1.0), W)
        margins[fr]["yaw_max"] = yaw
        print(f"\n{fr:10s}: margin, all rotors {margins[fr]['all']:.3f} N m; yaw max {yaw:.3f} N m")
        print("            one rotor failed: " + ", ".join(
            f"#{k + 1} {'%.3f' % m if m > 1e-6 else 'NO'}" for k, m in enumerate(per)))
    out["margins"] = margins
    RD.RESULTS.mkdir(parents=True, exist_ok=True)
    (RD.RESULTS / "mixer.json").write_text(json.dumps(out, indent=1, default=float))
    np.savez(RD.RESULTS / "mixer_polygons.npz", **{k: v for k, v in polys.items()})


if __name__ == "__main__":
    main()
