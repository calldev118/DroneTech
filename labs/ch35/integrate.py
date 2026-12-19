"""Lab 35.7: putting the SIYI ZT6 on RD-2: what changes everywhere else.

RD-2 was designed (Chapters 1, 10, 14) round a 300 g camera on a two-axis gimbal, an
80 x 70 x 80 mm block hung at x = 108 mm. Chapter 35 chooses the ZT6: 197 g with its
damping board, 73.5 x 75 x 131.5 mm (the 131.5 mm taken as the height, ASSUMED), 6.5 W
average and 15 W peak from 11 to 25.2 V. The lab works through:

  1  mass, hover power, flight time and thrust-to-weight (Chapter 14's model, with the
     Pi 5 of R181), for the old camera, the ZT6, and the ZT6 with a Livox Mid-360 too;
  2  the centre of gravity: where the battery must move;
  3  ground clearance and legs, and the tip-over angle (Chapter 10's CAD masses);
  4  propellers in the picture (Chapter 10's check, with the ZT6's wider lens);
  5  power and voltage: the pod on the battery directly;
  6  the compass and the gimbal's yaw motor (magnet strength ASSUMED).

Writes results/integrate.json (Figure 35.18).
Run: tools/venv/bin/python labs/ch35/integrate.py   (a few seconds)
"""
import contextlib
import io
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
for p in ("labs/ch14", "labs/ch10/layout", "labs/ch09/structures"):
    sys.path.insert(0, str(ROOT / p))
import payload as P                       # noqa: E402
import system as S                        # noqa: E402  Chapter 14
with contextlib.redirect_stdout(io.StringIO()):
    import layout as L                    # noqa: E402  Chapter 10

OUT = HERE / "results"
PI5_W, PI5_G = 4.0, 85.0                  # R181: Pi 5 installed (Lab 30.5)
ETA_5V = 0.90
OLD_CAM_W = 6.0                           # Chapter 14's camera, through the 5 V converter
LEG_EXTRA_MM = 40.0
LEG_G_PER_MM = 7.9 / 180                  # Chapter 10's 180 mm leg weighs 7.9 g
CABLES_G = 15.0                           # Ethernet and power leads to the pod (ASSUMED)
MID360_MOUNT_G = 25.0                     # (ASSUMED)
MAG_MOMENT = 0.05                         # A m^2, the yaw motor's magnets (ASSUMED)
B_H = 33.0                                # uT, horizontal field near Delhi (ASSUMED)


def flight(extra_g, p_extra):
    li = S.PACKS["liion2"]
    mass = S.drone_mass(li) + extra_g / 1000
    new = S.endurance(li, mass=mass, p_extra=p_extra)
    eol = S.endurance(li, mass=mass, p_extra=p_extra, q_scale=0.8, r_scale=1.5,
                      q_set=0.8 * li.q_ah)
    tw = S.thrust_to_weight(li, mass=mass)["tw"]
    return dict(mass_g=round(mass * 1000, 1), p_pack_w=round(new["p"], 1),
                t20_new_min=round(new["t20"], 2), t20_eol_min=round(eol["t20"], 2),
                tw=round(tw, 3), r1_margin_g=round((S.R1_MASS - mass) * 1000, 1))


def part1():
    legs = 4 * LEG_EXTRA_MM * LEG_G_PER_MM
    swap = -P.RD2_PAYLOAD_OLD * 1000 + P.ZT6_MASS * 1000 + legs + CABLES_G
    pi = PI5_G
    out = dict(
        old=flight(pi, (OLD_CAM_W + PI5_W) / ETA_5V),
        zt6=flight(pi + swap, P.ZT6_P_AVG + PI5_W / ETA_5V),
        zt6_peak=flight(pi + swap, P.ZT6_P_PEAK + PI5_W / ETA_5V),
        zt6_mid360=flight(pi + swap + P.MID360["mass"] * 1000 + MID360_MOUNT_G,
                          P.ZT6_P_AVG + P.MID360["power"] + PI5_W / ETA_5V))
    out["swap_g"] = round(swap, 1)
    out["legs_g"] = round(legs, 1)
    return out


def part2():
    """The pod is lighter at the same x: the CG moves back; the battery must move forward."""
    dm = P.RD2_PAYLOAD_OLD - P.ZT6_MASS
    m_batt = 0.641                                   # R72
    shift = dm * L.G.GIMBAL_X / m_batt
    m_all = 1.9826
    cg_move = -dm * L.G.GIMBAL_X / (m_all - dm)
    return dict(dm_g=round(dm * 1000, 1), cg_move_mm=round(cg_move, 1),
                battery_forward_mm=round(shift, 1))


def part3():
    cam = L.PARTS["camera + gimbal"]
    old_top = cam["com_mm"][2] + 40.0
    old_bottom = cam["com_mm"][2] - 40.0
    new_bottom = old_top - P.ZT6_SIZE[2] * 1000
    clear_old = old_bottom - L.GROUND_Z
    clear_new = new_bottom - L.GROUND_Z
    new_com_z = old_top - P.ZT6_SIZE[2] * 1000 / 2
    m0 = L.M
    m1 = m0 - 0.300 + P.ZT6_MASS
    cgz_old = L.CG[2]
    cgz_new = (m0 * cgz_old - 0.300 * cam["com_mm"][2] + P.ZT6_MASS * new_com_z) / m1
    d_edge = abs(L.PARTS["foot 1"]["com_mm"][0])
    rows = []
    for extra in (0.0, 20.0, 40.0):
        h = cgz_new - (L.GROUND_Z - extra)
        rows.append(dict(legs_mm=180 + extra, camera_clear_mm=round(clear_new + extra, 1),
                         cg_height_mm=round(h, 1),
                         tip_deg=round(math.degrees(math.atan2(d_edge, h)), 1)))
    h40 = cgz_new - (L.GROUND_Z - LEG_EXTRA_MM)
    need = h40 * math.tan(math.radians(30.0))
    return dict(clear_old_mm=round(clear_old, 1), clear_new_mm=round(clear_new, 1),
                cg_height_old_mm=round(cgz_old - L.GROUND_Z, 1),
                tip_old_deg=round(math.degrees(math.atan2(d_edge, cgz_old - L.GROUND_Z)), 1),
                legs=rows, foot_edge_mm=round(d_edge, 1), edge_needed_mm=round(need, 1),
                foot_radius_needed_mm=round(need * math.sqrt(2), 1),
                splay_deg=round(math.degrees(math.atan2((need - d_edge) * math.sqrt(2),
                                                        180 + LEG_EXTRA_MM)), 1),
                new_bottom_z=round(new_bottom, 1))


def part4():
    vfov = math.degrees(2 * math.atan(math.tan(P.VIS_HFOV / 2) * P.VIS_H / P.VIS_W))
    hfov = math.degrees(P.VIS_HFOV)
    with contextlib.redirect_stdout(io.StringIO()):
        old = L.camera_view()
        cam = L.PARTS["camera + gimbal"]
        old_top = cam["com_mm"][2] + 40.0
        lens_z = old_top - P.ZT6_SIZE[2] * 1000 + 40.0     # ball centre 40 mm up (ASSUMED)
        L.LENS = np.array([L.G.GIMBAL_X + 35.0, 0.0, lens_z])
        new = L.camera_view(hfov, vfov)
    q = 0.5 * 1.225 * L.CDA
    v_new = math.sqrt(math.tan(math.radians(new)) * L.M * L.g / q)
    return dict(hfov=round(hfov, 1), vfov=round(vfov, 1), dfov=round(math.degrees(
        2 * math.atan(math.hypot(math.tan(P.VIS_HFOV / 2), math.tan(math.radians(vfov / 2))))), 1),
        props_enter_old_deg=old, props_enter_new_deg=new, lens_z=round(lens_z, 1),
        speed_props_new=round(v_new, 1), zt6_pitch_max=25.0)


def part5():
    return dict(i_avg_at_crt_a=round(P.ZT6_P_AVG / 13.2, 3), i_peak_at_crt_a=round(P.ZT6_P_PEAK / 13.2, 3),
                vmin_margin_v=round(13.2 - P.ZT6_VIN[0], 1), vmax_margin_v=round(P.ZT6_VIN[1] - 16.8, 1),
                pct_of_hover=round(P.ZT6_P_AVG / P.RD2_HOVER_W * 100, 1))


def part6():
    """A dipole turning with the gimbal's yaw: the part the compass calibration cannot remove."""
    mast = np.array([L.G.GNSS_X, 0.0, 115.0])
    motor = np.array([L.G.GIMBAL_X, 0.0, -50.0])         # yaw motor at the top of the pod
    r = np.linalg.norm(mast - motor) / 1000
    b = 1e-7 * 2 * MAG_MOMENT / r ** 3 * 1e6               # uT, on the axis (largest)
    return dict(distance_m=round(r, 3), b_max_uT=round(b, 3),
                heading_err_deg=round(math.degrees(math.atan2(b, B_H)), 2))


def main():
    res = dict(part1=part1(), part2=part2(), part3=part3(), part4=part4(), part5=part5(),
               part6=part6(),
               assumed=dict(height_axis_mm=P.ZT6_SIZE[2] * 1000, cables_g=CABLES_G,
                            mag_moment=MAG_MOMENT, b_h_uT=B_H, lens_ball_mm=40.0))
    for k, v in res.items():
        print(k, v)
    OUT.mkdir(exist_ok=True)
    (OUT / "integrate.json").write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
