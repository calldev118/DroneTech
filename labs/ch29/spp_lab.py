"""Lab 29.2: where am I? Single-point positioning from Bangalore (IGS station IISC),
6 December 2026, with our own gnss.py and with RTKLIB 2.4.3.

    tools/venv/bin/python labs/ch29/spp_lab.py              # about 3 min

Needs results/references.json from rtk_lab.py (the 24 h PPP position of IISC).
Writes results/spp.json and results/spp_series.npz.
"""
import datetime as dt
import json
from pathlib import Path

import numpy as np

import gnss
import rtklib

HERE = Path(__file__).resolve().parent
RES, WORK = HERE / "results", HERE / "data" / "work"
STATION = "IISC00IND"


def count_in_view(path):
    """Satellites with a pseudorange in each epoch, per system letter."""
    counts, cur = [], None
    with open(path) as f:
        for l in f:
            if "END OF HEADER" in l:
                break
        for l in f:
            if l[0] == ">":
                cur = {}
                counts.append(cur)
            elif cur is not None and l[0] in "GREJCIS":
                cur[l[0]] = cur.get(l[0], 0) + 1
    return {s: float(np.mean([c.get(s, 0) for c in counts])) for s in "GREJCI"}


def sat_pco_z(atx, day=dt.datetime(2026, 12, 6)):
    """Ionosphere-free z offset (m) of each GPS satellite's antenna from its centre of
    mass (igs20.atx), valid on `day`. Broadcast orbits give the antenna, SP3 the mass."""
    out, cur = {}, None
    for l in open(atx):
        lab = l[60:].strip()
        if lab == "START OF ANTENNA":
            cur = dict(z={})
        elif cur is None:
            continue
        elif lab == "TYPE / SERIAL NO":
            cur["prn"] = l[20:23].strip()
        elif lab == "VALID FROM":
            v = [int(float(x)) for x in l[:43].split()]
            cur["from"] = dt.datetime(*v[:6])
        elif lab == "VALID UNTIL":
            v = [int(float(x)) for x in l[:43].split()]
            cur["until"] = dt.datetime(*v[:6])
        elif lab == "START OF FREQUENCY":
            cur["f"] = l[3:6].strip()
        elif lab == "NORTH / EAST / UP" and "f" in cur:
            cur["z"][cur["f"]] = float(l[20:30]) / 1000
        elif lab == "END OF ANTENNA":
            p = cur.get("prn", "")
            if p.startswith("G") and cur.get("from", day) <= day < cur.get("until", dt.datetime(2100, 1, 1)) \
                    and {"G01", "G02"} <= set(cur["z"]):
                f1, f2 = 1.57542e9 ** 2, 1.22760e9 ** 2
                out[p] = (f1 * cur["z"]["G01"] - f2 * cur["z"]["G02"]) / (f1 - f2)
            cur = None
    return out


def orbit_check(nav):
    """Broadcast GPS positions against the IGS rapid orbits (SP3, every 15 min)."""
    pco = sat_pco_z(rtklib.ATX)
    raw, fixed, t = [], [], None
    for l in open(rtklib.SP3):
        if l.startswith("*"):
            y, mo, d, hh, mi, ss = l[2:].split()[:6]
            t = gnss.tow((int(y), int(mo), int(d), int(hh), int(mi), float(ss)))
        elif l.startswith("PG") and t is not None:
            p = l[1:4]
            com = np.array([float(v) for v in l[4:46].split()]) * 1000
            e = gnss.select(nav.get(p, []), t)
            if e is None or p not in pco:
                continue
            brdc = gnss.sat_pos(e, t, "G")[0]
            apc = com - pco[p] * com / np.linalg.norm(com)   # z axis points to Earth
            raw.append(np.linalg.norm(brdc - com))
            fixed.append(np.linalg.norm(brdc - apc))
    raw, fixed = np.array(raw), np.array(fixed)
    return dict(n=int(len(raw)), raw_median=float(np.median(raw)),
                median=float(np.median(fixed)), p95=float(np.percentile(fixed, 95)),
                max=float(fixed.max()), rms=float(np.sqrt((fixed ** 2).mean())))


def main():
    RES.mkdir(exist_ok=True)
    WORK.mkdir(parents=True, exist_ok=True)
    ref = np.array(json.loads((RES / "references.json").read_text())[STATION]["xyz"])
    lat0, lon0, h0 = gnss.ecef_to_geodetic(ref)
    nav, alpha, beta = gnss.read_nav(rtklib.NAV, "GEI")
    obs = gnss.read_obs(rtklib.obs(STATION), every=30)
    out, ser = {"station": STATION, "epochs": len(obs), "klobuchar": [alpha, beta]}, {}

    # 1. our own GPS-only solution for every epoch
    enu, dops, nsat, t_ok, res_el = [], [], [], [], []
    for t, o in obs:
        s = gnss.spp(t, o, nav, alpha, beta, x0=None, systems="G")
        if s is None:
            continue
        enu.append(gnss.ecef_to_enu(s["xyz"], ref))
        dops.append([s["dop"][k] for k in "GPHVT"])
        nsat.append(len(s["used"]))
        t_ok.append(t % 86400)
    enu, dops = np.array(enu), np.array(dops)
    h = np.hypot(enu[:, 0], enu[:, 1])
    out["own_gps"] = dict(epochs=len(enu), hor_rms=float(np.sqrt((h ** 2).mean())),
                          hor_p95=float(np.percentile(h, 95)),
                          up_rms=float(np.sqrt((enu[:, 2] ** 2).mean())),
                          up_p95=float(np.percentile(np.abs(enu[:, 2]), 95)),
                          mean_enu=enu.mean(0).tolist(), sats_mean=float(np.mean(nsat)),
                          hdop_median=float(np.median(dops[:, 2])),
                          vdop_median=float(np.median(dops[:, 3])),
                          pdop_max=float(dops[:, 1].max()))
    ser.update(own_t=np.array(t_ok), own_enu=enu, own_dop=dops, own_n=np.array(nsat))
    print("own GPS:", {k: round(v, 2) if isinstance(v, float) else v
                       for k, v in out["own_gps"].items() if k != "mean_enu"})

    # 2. RTKLIB with the same settings, epoch by epoch, and with more systems
    out["rtklib"] = {}
    for name, systems in (("G", "G"), ("GE", "GE"), ("GECI", "GECI"), ("I", "I")):
        t, xyz, q, ns = rtklib.run(WORK / f"iisc_{name}.pos", STATION, "single", systems,
                                   "l1", **{"pos1-elmask": 10})
        d = gnss.ecef_to_enu(xyz, ref)
        hh = np.hypot(d[:, 0], d[:, 1])
        out["rtklib"][name] = dict(epochs=int(len(t)), sats_mean=float(ns.mean()),
                                   hor_rms=float(np.sqrt((hh ** 2).mean())),
                                   hor_p95=float(np.percentile(hh, 95)),
                                   up_rms=float(np.sqrt((d[:, 2] ** 2).mean())),
                                   up_p95=float(np.percentile(np.abs(d[:, 2]), 95)))
        ser[f"rtklib_{name}_t"], ser[f"rtklib_{name}_enu"] = t, d
        if name == "G":                                # the same epochs as ours
            mine = dict(zip(np.round(ser["own_t"]).astype(int), enu))
            diff = [np.linalg.norm(mine[int(round(tt))] - dd) for tt, dd in zip(t, d)
                    if int(round(tt)) in mine]
            out["own_vs_rtklib"] = dict(n=len(diff), median=float(np.median(diff)),
                                        p95=float(np.percentile(diff, 95)))
        print(f"RTKLIB {name:5s}: {out['rtklib'][name]['epochs']} epochs, "
              f"{ns.mean():.1f} sats, hor {out['rtklib'][name]['hor_rms']:.2f} m, "
              f"up {out['rtklib'][name]['up_rms']:.2f} m")
    print("own vs RTKLIB GPS:", out["own_vs_rtklib"])

    # the epoch where the two disagree most, and the satellite behind it
    rk = dict(zip(np.round(ser["rtklib_G_t"]).astype(int), ser["rtklib_G_enu"]))
    k = max((k for k in rk if k in mine), key=lambda k: np.linalg.norm(mine[k] - rk[k]))
    t_k, o = next((t, o) for t, o in obs if int(round(t)) == k)
    s = gnss.spp(t_k, o, nav, alpha, beta, systems="G")
    j = int(np.argmax(np.abs(s["residuals"])))
    p = s["used"][j]
    pos = gnss.sat_pos(gnss.select(nav[p], t_k), t_k - o[p][0] / gnss.C, "G")[0]
    els = {q: np.degrees(gnss.az_el(ref, gnss.sat_pos(gnss.select(nav[q], t_k),
                                                        t_k, "G")[0])[1]) for q in s["used"]}
    out["worst_epoch"] = dict(
        gpst=f"{k // 3600:02d}:{k % 3600 // 60:02d}:{k % 60:02d}", sats=len(s["used"]),
        own_enu=mine[k].tolist(), rtklib_enu=rk[k].tolist(), sat=p,
        el=float(np.degrees(gnss.az_el(ref, pos)[1])), cn0=o[p][1],
        residual=float(s["residuals"][j]),
        others_cn0_min=float(min(o[q][1] for q in s["used"] if q != p)),
        others_el_min=float(min(v for q, v in els.items() if q != p)))
    print("worst epoch:", out["worst_epoch"])

    # 3. elevation mask and delay models (every 5 min, our code)
    sub = obs[::10]
    out["mask"], out["models"] = [], []
    for mask in (0, 5, 10, 15, 20, 25, 30):
        e_, n_, p_, miss = [], [], [], 0
        for t, o in sub:
            s = gnss.spp(t, o, nav, alpha, beta, mask=np.radians(mask), systems="G")
            if s is None:                               # too few, or GDOP above 30
                miss += 1
                continue
            e_.append(gnss.ecef_to_enu(s["xyz"], ref))
            n_.append(len(s["used"]))
            p_.append(s["dop"]["P"])
        e_ = np.array(e_)
        hh = np.hypot(e_[:, 0], e_[:, 1])
        out["mask"].append(dict(mask=mask, epochs=len(e_), no_fix=miss, sats=float(np.mean(n_)),
                                pdop=float(np.median(p_)), pdop_max=float(np.max(p_)),
                                hor_median=float(np.median(hh)),
                                hor_p95=float(np.percentile(hh, 95)),
                                up_p95=float(np.percentile(np.abs(e_[:, 2]), 95))))
    for iono, tropo in ((False, False), (True, False), (False, True), (True, True)):
        e_ = np.array([gnss.ecef_to_enu(s["xyz"], ref) for s in
                       (gnss.spp(t, o, nav, alpha, beta, iono=iono, tropo=tropo,
                                 systems="G") for t, o in sub) if s])
        out["models"].append(dict(iono=iono, tropo=tropo,
                                  hor_rms=float(np.sqrt((e_[:, :2] ** 2).sum(1).mean())),
                                  up_rms=float(np.sqrt((e_[:, 2] ** 2).mean())),
                                  up_mean=float(e_[:, 2].mean())))
    print("mask:", [(m["mask"], m["no_fix"], round(m["sats"], 1), round(m["pdop_max"], 1),
                     round(m["hor_p95"], 2), round(m["up_p95"], 2)) for m in out["mask"]])
    print("models:", [(m["iono"], m["tropo"], round(m["hor_rms"], 2), round(m["up_rms"], 2),
                       round(m["up_mean"], 2)) for m in out["models"]])

    # 4. satellites in view, broadcast orbit accuracy
    out["in_view"] = count_in_view(rtklib.obs(STATION))
    out["orbits"] = orbit_check(nav)
    print("in view:", {k: round(v, 1) for k, v in out["in_view"].items()},
          "orbits:", {k: round(v, 2) for k, v in out["orbits"].items()})

    # 5. NavIC: where its satellites are, and the geometry seen from Bangalore
    tracks, sky, ndop = {}, {}, []
    for p in sorted(x for x in nav if x[0] == "I"):
        tr, sk = [], []
        for k in range(0, 86400, 600):
            t = k           # 6 Dec 2026 is a Sunday, day 1 of GPS week 2448
            e = gnss.select(nav[p], t)
            if e is None:
                continue
            pos = gnss.sat_pos(e, t, "I")[0]
            la, lo, hh = gnss.ecef_to_geodetic(pos)
            az, el = gnss.az_el(ref, pos)
            tr.append((k, np.degrees(la), np.degrees(lo), hh / 1000))
            sk.append((k, np.degrees(az), np.degrees(el)))
        tracks[p], sky[p] = tr, sk
    for k in range(0, 86400, 600):
        rows = []
        for p in tracks:
            e = gnss.select(nav[p], k)
            if e is None:
                continue
            pos = gnss.sat_pos(e, k, "I")[0]
            if gnss.az_el(ref, pos)[1] < np.radians(10):
                continue
            los = (pos - ref) / np.linalg.norm(pos - ref)
            rows.append(np.r_[-los, 1.0])
        if len(rows) >= 4:
            d = gnss.dop(np.array(rows), lat0, lon0)
            ndop.append((k, len(rows), d["H"], d["V"], d["P"]))
    ndop = np.array(ndop)
    out["navic"] = dict(
        prns={p: dict(points=len(tr), lat_range=[round(min(x[1] for x in tr), 2),
                                                 round(max(x[1] for x in tr), 2)],
                      lon_range=[round(min(x[2] for x in tr), 2), round(max(x[2] for x in tr), 2)],
                      height_km=round(float(np.mean([x[3] for x in tr])), 0),
                      el_range=[round(min(x[2] for x in sky[p]), 1),
                                round(max(x[2] for x in sky[p]), 1)])
              for p, tr in tracks.items() if tr},
        dop_epochs=int(len(ndop)), sats_median=float(np.median(ndop[:, 1])),
        hdop_median=float(np.median(ndop[:, 2])), vdop_median=float(np.median(ndop[:, 3])),
        pdop_median=float(np.median(ndop[:, 4])))
    print("NavIC:", json.dumps(out["navic"]))
    ser["navic_dop"] = ndop
    for p in sorted(x for x in nav if x[0] in "GE"):     # GPS and Galileo, for the sky plot
        sk = []
        for k in range(0, 86400, 300):
            e = gnss.select(nav[p], k)
            if e is not None:
                az, el = gnss.az_el(ref, gnss.sat_pos(e, k, p[0])[0])
                sk.append((k, np.degrees(az), np.degrees(el)))
        if sk:
            ser[f"sky_{p}"] = np.array(sk)
    for p in tracks:
        ser[f"track_{p}"] = np.array(tracks[p])
        ser[f"sky_{p}"] = np.array(sky[p])
    # 6. orbit sizes from the broadcast elements, and the Earth's turn during the flight
    full, _, _ = gnss.read_nav(rtklib.NAV, "GECIJ")
    mu = dict(gnss.MU, C=3.986004418e14, J=gnss.MU["G"])
    out["orbits_by_system"] = {}
    for sy in "GECIJ":
        rows = {p: (float(np.median([e["sqrta"] ** 2 for e in v])),
                    float(np.median([e["e"] for e in v])),
                    float(np.degrees(np.median([e["i0"] for e in v]))))
                for p, v in full.items() if p[0] == sy}
        a_med = float(np.median([r[0] for r in rows.values()]))
        out["orbits_by_system"][sy] = dict(
            sats=len(rows), altitude_km=round((a_med - gnss.A_WGS) / 1e3, 0),
            period_h=round(2 * np.pi * np.sqrt(a_med ** 3 / mu[sy]) / 3600, 3),
            inclination_deg=round(float(np.median([r[2] for r in rows.values()])), 1),
            odd={p: dict(altitude_km=round((r[0] - gnss.A_WGS) / 1e3, 0), e=round(r[1], 3),
                         inclination_deg=round(r[2], 1))
                 for p, r in rows.items() if abs(r[0] - a_med) > 1e6})
    # GLONASS broadcasts positions (km, PZ-90) every 30 min instead of orbit elements
    lines = open(rtklib.NAV).read().splitlines()
    i = next(k for k, l in enumerate(lines) if "END OF HEADER" in l) + 1
    radius = []
    while i < len(lines):
        if lines[i][0] == "R":
            xyz = [gnss._f(lines[i + k][4:23]) for k in (1, 2, 3)]
            radius.append(np.linalg.norm(xyz) * 1e3)
        i += 4 if lines[i][0] in "RS" else 8
    out["orbits_by_system"]["R"] = dict(records=len(radius), altitude_km=round(
        (float(np.median(radius)) - gnss.A_WGS) / 1e3, 0))
    shift = []
    for t, o in obs[::20]:
        s1 = gnss.spp(t, o, nav, alpha, beta, systems="G")
        s0 = gnss.spp(t, o, nav, alpha, beta, systems="G", sagnac=False)
        if s1 and s0:
            shift.append(gnss.ecef_to_enu(s0["xyz"], s1["xyz"]))
    shift = np.array(shift)
    out["sagnac_off_shift_enu"] = dict(n=len(shift), mean=shift.mean(0).tolist(),
                                       hor_mean=float(np.hypot(shift[:, 0], shift[:, 1]).mean()))
    print("orbits:", json.dumps(out["orbits_by_system"]))
    print("without the Earth's rotation:", out["sagnac_off_shift_enu"])
    (RES / "spp.json").write_text(json.dumps(out, indent=1))
    np.savez_compressed(RES / "spp_series.npz", **ser)


if __name__ == "__main__":
    main()
