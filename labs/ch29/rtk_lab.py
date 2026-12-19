"""Lab 29.3: standalone, DGPS and RTK on two real baselines, with RTKLIB 2.4.3.

    tools/venv/bin/python labs/ch29/rtk_lab.py              # about 6 min

1. Reference positions: 24 h of PPP (precise IGS rapid orbits and clocks, dual
   frequency, troposphere estimated) for each station. Checked two ways: the static
   RTK baseline must agree with the two PPP positions, and so must each half of the day.
2. SEYG (rover) against SEY2 (base), Seychelles: 5.7 km apart, 576 m of height
   difference, 4.7 degrees south of the equator. Single (GPS, GPS + Galileo), DGPS,
   RTK with the troposphere modelled or estimated, RTK on L1 only, static RTK.
3. TLSG against TLSE, Toulouse: 1.3 km, same settings.
Writes results/references.json, results/rtk.json and results/rtk_series.npz.
"""
import json
from pathlib import Path

import numpy as np

import gnss
import rtklib

HERE = Path(__file__).resolve().parent
RES, WORK = HERE / "results", HERE / "data" / "work"
STATIONS = ["IISC00IND", "SEY200SYC", "SEYG00SYC", "TLSE00FRA", "TLSG00FRA"]


def references():
    """24 h PPP positions, cached in results/references.json."""
    f = RES / "references.json"
    if f.exists():
        return {k: np.array(v["xyz"]) for k, v in json.loads(f.read_text()).items()}
    ref, out = {}, {}
    for s in STATIONS:
        _, xyz, q, _ = rtklib.run(WORK / f"ppp_{s}.pos", s, "ppp-static", "G", "l1+l2")
        halves = []                               # each half of the day alone
        for w in (("00:00:00", "11:59:30"), ("12:00:00", "23:59:30")):
            _, x2, _, _ = rtklib.run(WORK / f"ppp_{s}_{w[0][:2]}.pos", s, "ppp-static",
                                     "G", "l1+l2", window=w)
            halves.append(x2[-1])
        ref[s] = xyz[-1]
        lat, lon, h = gnss.ecef_to_geodetic(xyz[-1])
        d = gnss.ecef_to_enu(halves[1], halves[0])
        out[s] = dict(xyz=[round(v, 4) for v in xyz[-1]], quality=int(q[-1]),
                      lat=round(np.degrees(lat), 7), lon=round(np.degrees(lon), 7),
                      h=round(h, 4), halves_enu_mm=[round(1000 * v, 1) for v in d],
                      header_minus_ppp_enu=[round(v, 3) for v in gnss.ecef_to_enu(
                          gnss.rinex_approx(rtklib.obs(s)), xyz[-1])])
        print(f"PPP {s}: {out[s]['lat']:.6f} {out[s]['lon']:.6f} {h:.3f} m; halves "
              f"differ {np.round(1000 * d, 1)} mm")
    f.write_text(json.dumps(out, indent=1))
    return ref


def enu_stats(xyz, q, ref):
    d = gnss.ecef_to_enu(xyz, ref)
    h = np.hypot(d[:, 0], d[:, 1])
    r = dict(epochs=int(len(q)), hor_rms=float(np.sqrt((h ** 2).mean())),
             hor_p95=float(np.percentile(h, 95)), up_rms=float(np.sqrt((d[:, 2] ** 2).mean())),
             up_p95=float(np.percentile(np.abs(d[:, 2]), 95)),
             mean_enu=[float(v) for v in d.mean(0)], fix_pct=float(100 * (q == 1).mean()))
    if (q == 1).any():
        f = q == 1
        hf = h[f]
        r.update(fixed_hor_rms=float(np.sqrt((hf ** 2).mean())),
                 fixed_up_rms=float(np.sqrt((d[f, 2] ** 2).mean())),
                 fixed_hor_max=float(hf.max()))
    return r, d


def main():
    RES.mkdir(exist_ok=True)
    WORK.mkdir(parents=True, exist_ok=True)
    ref = references()
    res, series = {}, {}
    pairs = {"sey": ("SEYG00SYC", "SEY200SYC"), "tls": ("TLSG00FRA", "TLSE00FRA")}
    for tag, (rover, base) in pairs.items():
        b = ref[base]
        res[tag] = dict(baseline_m=float(np.linalg.norm(ref[rover] - b)),
                        height_diff_m=float(gnss.ecef_to_geodetic(b)[2]
                                            - gnss.ecef_to_geodetic(ref[rover])[2]))
        # the reference for the rover: static RTK over 24 h, troposphere estimated
        _, st, q, _ = rtklib.run(WORK / f"{tag}_static.pos", rover, "static", "GE",
                                 "l1+l2", base=base, base_xyz=b,
                                 **{"pos1-tropopt": "est-ztd"})
        rref = st[-1]
        _, st_saas, _, _ = rtklib.run(WORK / f"{tag}_static_saas.pos", rover, "static",
                                      "GE", "l1+l2", base=base, base_xyz=b)
        res[tag]["static_minus_ppp_mm"] = [round(1000 * v, 1) for v in
                                           gnss.ecef_to_enu(rref, ref[rover])]
        res[tag]["static_saas_minus_ppp_mm"] = [round(1000 * v, 1) for v in
                                                gnss.ecef_to_enu(st_saas[-1], ref[rover])]
        runs = {"single_G": dict(mode="single", systems="G", freq="l1"),
                "single_GE": dict(mode="single", systems="GE", freq="l1"),
                "dgps_GE": dict(mode="dgps", systems="GE", freq="l1"),
                "rtk_GE": dict(mode="kinematic", systems="GE", freq="l1+l2"),
                "rtk_GE_ztd": dict(mode="kinematic", systems="GE", freq="l1+l2",
                                   **{"pos1-tropopt": "est-ztd"}),
                "rtk_GE_L1": dict(mode="kinematic", systems="GE", freq="l1")}
        if tag == "tls":                          # Toulouse needs only the main cases
            runs = {k: runs[k] for k in ("single_G", "dgps_GE", "rtk_GE")}
        for name, kw in runs.items():
            kw = dict(kw)
            mode = kw.pop("mode")
            t, xyz, q, ns = rtklib.run(WORK / f"{tag}_{name}.pos", rover, mode,
                                       base=None if mode == "single" else base,
                                       base_xyz=b, **kw)
            st_, d = enu_stats(xyz, q, rref)
            st_["sats_mean"] = float(ns.mean())
            if "rtk" in name:
                hours = (t // 3600).astype(int)
                st_["fix_by_hour"] = [round(100 * float((q[hours == h] == 1).mean()), 1)
                                      for h in range(24)]
            res[tag][name] = st_
            series[f"{tag}_{name}_enu"] = d.astype(np.float32)
            series[f"{tag}_{name}_q"] = q.astype(np.int8)
            print(f"{tag} {name:11s}: hor rms {st_['hor_rms']:.3f} m, up rms "
                  f"{st_['up_rms']:.3f} m, fixed {st_['fix_pct']:.1f} %")
    (RES / "rtk.json").write_text(json.dumps(res, indent=1))
    np.savez_compressed(RES / "rtk_series.npz", **series)


if __name__ == "__main__":
    main()
