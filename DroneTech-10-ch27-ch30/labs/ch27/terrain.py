"""Lab 27.2: the ground, the Fresnel zone and a tree line on RD-2's links.

    tools/venv/bin/python labs/ch27/terrain.py

Two rays over flat 'average ground' (eps_r 15, sigma 5 mS/m: ASSUMED), vertical
polarisation; a tree line treated as one knife edge (ITU-R P.526). Writes results/terrain.json.
"""
import json
from pathlib import Path

import numpy as np

import rf

HERE = Path(__file__).resolve().parent
RES = HERE / "results"
H_PILOT = 1.5        # handset antenna height, m
FREQS = {"866 MHz": 866e6, "2.44 GHz": 2.44e9, "5.8 GHz": 5.8e9}


def los_height(x, d, h1, h2):
    """Height of the straight line from (0, h1) to (d, h2) at x."""
    return h1 + (h2 - h1) * x / d


def tree_line(f, d=1000.0, h_drone=30.0, x_tree=300.0, h_tree=12.0):
    """Extra loss from a tree line x_tree from the pilot, as a knife edge."""
    clear = h_tree - los_height(x_tree, d, H_PILOT, h_drone)      # + means above the LOS
    v = float(rf.fresnel_v(clear, x_tree, d - x_tree, f))
    loss = float(rf.knife_edge_db(np.array([v]))[0])
    r1 = float(rf.fresnel_radius(x_tree, d - x_tree, f))
    # drone height that keeps 60 % of the first Fresnel zone clear above the trees
    need = h_tree + 0.6 * r1                                         # LOS height at the trees
    h_ok = H_PILOT + (need - H_PILOT) * d / x_tree
    return dict(edge_above_los=clear, v=v, loss_db=loss, r1_at_trees=r1,
                drone_height_for_60pc=h_ok)


def main():
    RES.mkdir(exist_ok=True)
    out = {"fresnel": {}, "two_ray": {}, "trees": {}, "curves": {}}
    print("First Fresnel zone at the middle of a 1 km path, and 60 % of it:")
    for name, f in FREQS.items():
        r = float(rf.fresnel_radius(500, 500, f))
        out["fresnel"][name] = dict(r1_mid=r, r60=0.6 * r, lam=rf.wavelength(f))
        print(f"  {name:8s}  lambda {rf.wavelength(f) * 100:5.1f} cm   r1 {r:5.2f} m"
              f"   60 % {0.6 * r:5.2f} m")

    bulge = float(rf.earth_bulge(500, 500))
    out["bulge_1km"] = bulge
    out["bulge_10km"] = float(rf.earth_bulge(5000, 5000))
    out["horizon_1p5_120"] = rf.radio_horizon(H_PILOT, 120.0)
    print(f"Earth bulge at mid-path: 1 km {bulge * 100:.1f} cm, 10 km "
          f"{out['bulge_10km']:.2f} m; radio horizon 1.5 m to 120 m: "
          f"{out['horizon_1p5_120'] / 1000:.1f} km")

    d = np.logspace(1, np.log10(5000), 1200)
    f = FREQS["2.44 GHz"]
    out["curves"]["d"] = d.tolist()
    out["curves"]["fspl"] = rf.fspl_db(d, f).tolist()
    print("\n2.44 GHz, pilot 1.5 m. Loss at 1 km and the break point 4 h1 h2 / lambda:")
    for h2 in (2.0, 30.0, 120.0):
        tr = rf.two_ray_ground_db(d, f, H_PILOT, h2)
        out["curves"][f"h{h2:g}"] = tr.tolist()
        at1k = float(rf.two_ray_ground_db(1000.0, f, H_PILOT, h2))
        fs1k = float(rf.fspl_db(1000.0, f))
        brk = 4 * H_PILOT * h2 / rf.wavelength(f)
        # deepest null from 100 m to 1 km, relative to free space
        m = (d >= 100) & (d <= 1000)
        worst = float(np.max(tr[m] - rf.fspl_db(d[m], f)))
        dw = float(d[m][np.argmax(tr[m] - rf.fspl_db(d[m], f))])
        out["two_ray"][f"{h2:g}"] = dict(loss_1km=at1k, extra_1km=at1k - fs1k,
                                         breakpoint=brk, worst_extra=worst, worst_at=dw)
        print(f"  drone {h2:5.0f} m: {at1k:6.1f} dB ({at1k - fs1k:+5.1f} vs free space),"
              f" break {brk / 1000:6.2f} km, deepest null {worst:+5.1f} dB at {dw:5.0f} m")

    print("\nA 12 m tree line 300 m out, drone at 30 m and 1 km:")
    for name, f in FREQS.items():
        t = tree_line(f)
        out["trees"][name] = t
        print(f"  {name:8s} edge {t['edge_above_los']:+5.2f} m above LOS, v {t['v']:5.2f},"
              f" loss {t['loss_db']:5.1f} dB; fly at {t['drone_height_for_60pc']:5.1f} m"
              f" for 60 % clearance")
    (RES / "terrain.json").write_text(json.dumps(out))


if __name__ == "__main__":
    main()
