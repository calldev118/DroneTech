"""Delays and time stamps (book Section 22.7).

    python labs/ch22/timing/delay.py          # about 1 minute; needs results/flightlog.npz

1. Sweep the GNSS delay the filter ASSUMES (the true one is 120 ms) and record the errors:
   the best setting is the true delay, and every 40 ms of mismatch costs accuracy.
2. The 'phantom' innovations of the slip scenario (ekf_slip.npz from ekf_nav.py): how big
   the velocity innovation becomes when each GNSS sample is fused 100 ms off its true time.
Saves results/delay.npz and results/delay.json.
"""
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent / "ekf"))
import est as E  # noqa: E402
import ekf_nav as N  # noqa: E402

DELAYS_MS = [0, 40, 80, 100, 120, 140, 160, 200, 250]


def main():
    L = dict(np.load(E.RESULTS / "flightlog.npz"))
    rows = []
    for d in DELAYS_MS:
        r = N.run(L, N.Config(gnss_delay=d / 1000.0))
        s = N.score(L, r)
        rows.append((d, s["tilt_rms"], s["vel_rms"], s["pos_rms"], s["gnss_rejected"]))
        print(f"assumed delay {d:3d} ms: tilt {s['tilt_rms']:.2f} deg, vel {s['vel_rms']:.3f} m/s,"
              f" pos {s['pos_rms']:.2f} m, GNSS refused {s['gnss_rejected']}")
    res = {"sweep": rows}
    out = {"sweep": np.array(rows, float)}
    for name in ("nominal", "slip"):
        p = E.RESULTS / f"ekf_{name}.npz"
        if p.exists():
            g = np.load(p)["innov_gnss"]
            vi = np.linalg.norm(g[:, 4:6], axis=1)            # horizontal velocity innovation
            after = g[:, 0] >= 30.0
            res[name] = dict(vinnov_rms_after30=E.rms(vi[after]), vinnov_max_after30=float(vi[after].max()),
                             vinnov_rms_before30=E.rms(vi[~after]))
            out[name + "_t"], out[name + "_vi"] = g[:, 0], vi
            print(name, res[name])
    np.savez_compressed(E.RESULTS / "delay.npz", **out)
    (E.RESULTS / "delay.json").write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
