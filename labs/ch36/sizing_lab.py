"""Lab 36.1: RD-3 version 2, from requirements to a sized aircraft.

    tools/sitl/venv/bin/python labs/ch36/sizing_lab.py      # a second or two

1. Mass budget v2: Chapter 8's provisional list with the wing of Chapter 9 (564 g)
   and the three-pack battery of Chapter 12 (924 g).
2. The three packs in the pod (R54, R65): where they go, the battery marks for every
   payload state, and the CG band (R36).
3. The constraint diagram: wing loading W/S against power loading P/W for stall,
   cruise at sea level and at 2,500 m, climb, a 45 deg turn and the 22 m/s dash.
4. Performance at the new mass: stall, best glide, best endurance, climb, endurance.
5. What RD-3 maps in one flight: GSD, footprint, line spacing, photo interval, the
   turn between lines, the share of time spent on the lines, and hectares per flight.
Writes results/sizing.json and results/sizing.npz (Figures 36.2, 36.6 and 36.10).
"""
import json
import math
from pathlib import Path

import numpy as np

import rd3

HERE = Path(__file__).resolve().parent
OUT = HERE / "results"
F, G = rd3.F, rd3.G
ETA_P, ETA_ME = F.RD3_ETA_P, F.RD3_ETA_ME     # 0.73 propeller, 0.85 motor + ESC (Ch 7)
P_SHAFT_MAX = F.RD3_P_SHAFT_MAX               # 226 W (Ch 7)
E_WH = 3 * 64.8                               # three 4S1P P45B packs (R65)
RESERVE = 0.20
K = F.RD3_K                                   # 0.0468 = 1 / (pi AR e)


def isa_rho(h):
    t = 288.15 - 0.0065 * h
    return 1.225 * (t / 288.15) ** 4.2559


# ------------------------------------------------------------------ 1 mass budget
def budget():
    old = [m for n, m, x, L in F.RD3_PARTS]          # same order as rd3.PARTS
    rows = [(name, a, m) for (name, m, *_), a in zip(rd3.PARTS, old)]
    rows.append((rd3.BATTERY[0], F.RD3_BATTERY, rd3.BATTERY[1]))
    return rows


# ------------------------------------------------------------------ 2 packs in the pod
PACK_PITCH = 0.075            # three 70 mm packs end to end, 5 mm apart, upper deck
AUTOPILOT = (-0.175, -0.055)  # upper deck (Ch 10)
POD_END = 0.295               # rear end of the pod (Ch 10)


def cg(parts, packs):
    m = sum(p[1] for p in parts) + sum(w for w, _ in packs)
    return (sum(p[1] * p[2] for p in parts) + sum(w * x for w, x in packs)) / m


def layout():
    pack = rd3.BATTERY[1] / 3
    no_cam = [p for p in rd3.PARTS if p[0] != "mapping camera"]
    heavy = [(n, m + 0.15 if n == "mapping camera" else m, *r) for n, m, *r in rd3.PARTS]
    states = {}
    for name, parts, n in (("camera, 3 packs", rd3.PARTS, 3), ("no camera, 3 packs", no_cam, 3),
                           ("camera, 2 packs", rd3.PARTS, 2)):
        m = sum(p[1] for p in parts) + n * pack
        xb = (rd3.CG_NOM * m - sum(p[1] * p[2] for p in parts)) / (n * pack)  # block centre
        lo = xb - (n - 1) * PACK_PITCH / 2 - 0.035
        hi = xb + (n - 1) * PACK_PITCH / 2 + 0.035
        states[name] = dict(mark_mm=round(xb * 1000, 1), block_mm=(round(lo * 1000), round(hi * 1000)),
                            fits=bool(lo > AUTOPILOT[1] and hi < POD_END), mass=round(m, 3))
    xb = states["camera, 3 packs"]["mark_mm"] / 1000
    three = [(pack, xb + (i - 1) * PACK_PITCH) for i in range(3)]
    mistakes = {
        "camera removed, mark not moved": cg(no_cam, three),
        "150 g heavier camera": cg(heavy, three),
        "rear pack left out": cg(rd3.PARTS, three[:2]),
        "front pack left out": cg(rd3.PARTS, three[1:]),
    }
    return states, {k: round(v * 1000, 1) for k, v in mistakes.items()}


# ------------------------------------------------------------------ 3 constraint diagram
def p_over_w(ws, v, rho=1.225, n=1.0, climb=0.0):
    """Shaft power per newton of weight (W/N) for level flight, turns and climbs."""
    q = 0.5 * rho * v * v
    return v / ETA_P * (q * F.RD3_CD0 / ws + K * n * n * ws / q + climb / v)


def constraints():
    ws = np.linspace(20, 120, 201)
    v_ias = 16.0
    rho_h = isa_rho(2500)
    v_tas_h = v_ias * math.sqrt(1.225 / rho_h)
    lines = {
        "cruise 16 m/s": p_over_w(ws, 16.0),
        "cruise 16 m/s IAS at 2,500 m": p_over_w(ws, v_tas_h, rho_h),
        "climb 2.5 m/s at 16 m/s": p_over_w(ws, 16.0, climb=2.5),
        "45 deg turn at 16 m/s": p_over_w(ws, 16.0, n=1 / math.cos(math.radians(45))),
        "dash 22 m/s": p_over_w(ws, 22.0),
    }
    ws_stall = 0.5 * 1.225 * 10.0 ** 2 * F.RD3_CLMAX       # R26: stall <= 10 m/s
    m = rd3.mass()
    pts = {"Ch 8 (3.50 kg)": (F.RD3_W / F.RD3_S, P_SHAFT_MAX / F.RD3_W),
           "v2 (%.2f kg)" % m: (m * G / rd3.S, P_SHAFT_MAX / (m * G))}
    need = {k: float(np.interp(pts["v2 (%.2f kg)" % m][0], ws, v)) for k, v in lines.items()}
    return ws, lines, ws_stall, pts, need, v_tas_h


# ------------------------------------------------------------------ 4 performance
def performance(m):
    w = m * G
    v = np.linspace(8.0, 28.0, 401)
    q = 0.5 * 1.225 * v * v
    cl = w / (q * rd3.S)
    d = q * rd3.S * (F.RD3_CD0 + K * cl * cl)
    p_air = d * v
    p_batt = p_air / (ETA_P * ETA_ME)
    vs = rd3.v_stall(m)
    ok = v >= 1.3 * vs                                  # R26: never slower than 1.3 V_s
    i_md = np.argmin(np.where(ok, d, np.inf))
    i_mp = np.argmin(np.where(ok, p_air, np.inf))
    p16 = float(np.interp(16.0, v, p_batt))
    endur = lambda p: (1 - RESERVE) * E_WH / p * 60     # min (Ch 12's rule)
    climb16 = (P_SHAFT_MAX * ETA_P - float(np.interp(16.0, v, p_air))) / w
    turn35 = 16.0 ** 2 / (G * math.tan(math.radians(35)))
    return dict(mass=round(m, 3), v_stall=round(vs, 2), v_min_cmd=round(1.3 * vs, 2),
                v_best_glide=round(float(v[i_md]), 2), ld_max=round(float(w / d[i_md]), 2),
                v_best_endurance=round(float(v[i_mp]), 2),
                p_batt_16=round(p16, 1), endurance_16_min=round(endur(p16), 1),
                endurance_best_min=round(endur(float(p_batt[i_mp])), 1),
                range_16_km=round(endur(p16) * 60 * 16 / 1000, 1),
                climb_16=round(climb16, 2), turn_r_35=round(turn35, 1),
                v_top=round(float(v[np.where(p_air <= P_SHAFT_MAX * ETA_P)[0].max()]), 1)), \
        (v, p_batt)


# ------------------------------------------------------------------ 5 survey coverage
CAM = dict(px_w=6000, px_h=4000, pitch=3.92e-6, f=0.020)     # 24 MP APS-C, 20 mm (ASSUMED)


def survey(endur_min, v=16.0, h=120.0, side=0.70, fwd=0.80, line=1000.0):
    gsd = CAM["pitch"] * h / CAM["f"]
    across, along = CAM["px_w"] * gsd, CAM["px_h"] * gsd
    spacing = across * (1 - side)
    trig = along * (1 - fwd)
    r35 = v * v / (G * math.tan(math.radians(35)))
    # a U-turn into the next line needs 2 R <= spacing; otherwise skip lines (racetrack)
    skip = math.ceil(2 * r35 / spacing)
    r_turn = skip * spacing / 2
    bank = math.degrees(math.atan(v * v / (G * r_turn)))
    t_survey = endur_min - 12.0                       # climb, transit, landing (ASSUMED)
    out = dict(gsd_cm=round(gsd * 100, 2), footprint_m=(round(across, 1), round(along, 1)),
               spacing_m=round(spacing, 1), trigger_m=round(trig, 1),
               photo_interval_s=round(trig / v, 2), blur_px_1000=round(v / 1000 / gsd, 2),
               turn_r_35=round(r35, 1), skip=skip, turn_r=round(r_turn, 1),
               turn_bank=round(bank, 1), cases={})
    for lead in (450.0, 150.0):
        eff = line / (line + lead + math.pi * r_turn)
        ha = t_survey * 60 * v * eff * spacing / 1e4
        out["cases"][int(lead)] = dict(efficiency=round(eff, 3), hectares=round(ha))
    wind = {}
    for w in (4.0, 8.0):
        crab = math.degrees(math.asin(w / v))
        wind[w] = dict(crab_deg=round(crab, 1), gs_down=v + w, gs_up=v - w,
                       interval_down_s=round(trig / (v + w), 2),
                       interval_up_s=round(trig / (v - w), 2),
                       interval_cross_s=round(trig / math.sqrt(v * v - w * w), 2))
    out["wind"] = wind
    return out


def main():
    OUT.mkdir(exist_ok=True)
    print("1 mass budget v2 (kg): part, Ch 8, v2")
    rows = budget()
    for n, a, b in rows:
        print(f"   {n:32s} {a:6.3f} {b:6.3f}")
    print(f"   total {sum(r[1] for r in rows):.3f} -> {sum(r[2] for r in rows):.3f} kg")
    ix, iy, iz = rd3.inertia()
    print(f"   inertia Ixx {ix:.3f}, Iyy {iy:.3f}, Izz {iz:.3f} kg m^2 (Ch 8 Iyy 0.270)")
    states, mistakes = layout()
    print("2 three packs on the upper deck:", states)
    print("   mistakes (CG in mm; band 64 to 89):", mistakes)
    ws, lines, ws_stall, pts, need, v_h = constraints()
    print(f"3 constraint diagram: stall line W/S <= {ws_stall:.1f} N/m^2; "
          f"16 m/s IAS at 2,500 m is {v_h:.1f} m/s true")
    print("   design points (W/S, P/W available):", {k: (round(a, 1), round(b, 2)) for k, (a, b) in pts.items()})
    print("   needed at v2's W/S (W/N):", {k: round(v, 2) for k, v in need.items()})
    perf_v2, (v, p2) = performance(rd3.mass())
    perf_old, (_, p1) = performance(F.RD3_MASS)
    perf_ch12, _ = performance(3.524)
    print("4 performance v2:", perf_v2)
    print("   at 3.50 kg:", perf_old)
    print("   at 3.524 kg (Ch 12's three packs):", perf_ch12["endurance_16_min"], "min")
    sv = survey(perf_v2["endurance_16_min"])
    print("5 survey:", sv)
    res = dict(budget=[(n, round(a, 3), round(b, 3)) for n, a, b in rows],
               mass=round(rd3.mass(), 3), inertia=[round(ix, 4), round(iy, 4), round(iz, 4)],
               layout=states, mistakes=mistakes, ws_stall=round(ws_stall, 1),
               points={k: (round(a, 1), round(b, 3)) for k, (a, b) in pts.items()},
               need={k: round(v_, 3) for k, v_ in need.items()}, v_tas_2500=round(v_h, 2),
               perf_v2=perf_v2, perf_350=perf_old, perf_3524=perf_ch12, survey=sv)
    (OUT / "sizing.json").write_text(json.dumps(res, indent=1))
    np.savez_compressed(OUT / "sizing.npz", ws=ws, names=np.array(list(lines)),
                        lines=np.array(list(lines.values())), v=v, p_v2=p2, p_350=p1)
    print("wrote results/sizing.json, sizing.npz")


if __name__ == "__main__":
    main()
