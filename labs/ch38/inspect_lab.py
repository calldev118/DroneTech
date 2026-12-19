"""Lab 38.3: planning inspections: how close, how many pictures, how long, how safe.

Run:  tools/venv/bin/python labs/ch38/inspect_lab.py        (about 2 s)

RD-2 carries the SIYI ZT6 (Chapter 35): a visible camera (3840 x 2160, f = 2,113 px) and
a thermal camera (640 x 512, 12 um pixels ASSUMED, 13 mm lens, 10 ms lag ASSUMED).
1. Cracks in concrete: the standoff at which a crack of a given width is (a) detectable,
   (b) measurable, with the visible camera and with a 30x zoom camera (ASSUMED).
2. A telecom tower 40 m tall: orbits for a 3-D model (a picture every 8 degrees, ASSUMED
   from common practice, and 70 % vertical overlap): pictures and flight time.
3. A 50 MW solar plant (2 ha per MW, as Chapter 35 ASSUMED): Chapter 35's screening pass
   (25 m, 5 m/s) for the whole plant, then the measuring pass (2 m/s) over the flagged
   rows; what RD-3Q (no slower than 13.6 m/s) would smear.
4. How far from a structure: the standoff that holds the drone clear when its position is
   off (GNSS or RTK), a gust pushes it, and it needs to stop.
Writes results/inspect.json (Worked examples 38.6 to 38.8, Figure 38.8).
"""

import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "ch35"))
import payload as P  # noqa: E402

OUT = HERE / "results"
ZOOM = 30.0                                    # ASSUMED zoom camera, same sensor at 30x
DETECT_FRAC = 0.25                             # crack visible if >= 1/4 pixel (ASSUMED)
MEASURE_PX = 2.0                               # width measurable over >= 2 pixels (ASSUMED)


def crack(width_mm):
    w = width_mm / 1000
    out = {}
    for name, f in (("ZT6 visible", P.VIS_FPX), ("30x zoom", P.VIS_FPX * ZOOM)):
        out[name] = dict(detect_m=round(w / DETECT_FRAC * f, 2),
                         measure_m=round(w / MEASURE_PX * f, 2))
    return out


def tower(height=40.0, radius=15.0, step_deg=8.0, overlap_v=0.70, v=2.0):
    """Orbits round a tower of height at radius; the camera's 2160-px side is vertical."""
    vfov = 2 * math.atan(P.VIS_H / 2 / P.VIS_FPX)
    h_cover = 2 * radius * math.tan(vfov / 2)               # height seen in one picture
    dz = (1 - overlap_v) * h_cover
    rings = math.ceil(height / dz) + 1
    per_ring = math.ceil(360 / step_deg)
    t = rings * (2 * math.pi * radius / v) + (rings - 1) * dz / 1.0 + 60
    return dict(vfov_deg=round(math.degrees(vfov), 1), h_cover=round(h_cover, 1),
                ring_step=round(dz, 1), rings=rings, per_ring=per_ring,
                photos=rings * per_ring, minutes=round(t / 60, 1),
                gsd_mm=round(radius / P.VIS_FPX * 1000, 1))


def solar(mw=50.0, ha_per_mw=2.0, flagged=0.03, window_h=5.0, t_flight=18.0):
    """Screening pass over the plant, measuring pass over the flagged fraction of rows."""
    area = mw * ha_per_mw * 1e4
    h = 25.0
    across = P.footprint(h, P.TH_W)
    spacing = 0.7 * across                                  # 30 % side overlap
    out = {}
    for name, v, frac in (("screening at 5 m/s", 5.0, 1.0),
                          ("measuring at 2 m/s", 2.0, flagged)):
        t = area * frac / (spacing * v) * 1.15              # 15 % for turns (Ch 35)
        out[name] = dict(hours=round(t / 3600, 2), flights=math.ceil(t / (t_flight * 60)),
                         smear_px=round(v * P.TH_TAU / P.gsd(h), 2))
    total = sum(x["hours"] for x in out.values())
    out["days"] = round(total / window_h, 1)
    out["area_ha"] = mw * ha_per_mw
    out["spacing_m"] = round(spacing, 1)
    out["rd3q_smear_px"] = round(13.6 * P.TH_TAU / P.gsd(h), 1)
    out["rd3q_smear_px_at_32m"] = round(13.6 * P.TH_TAU / P.gsd(32.5), 1)
    return out


def standoff(gnss95, gust=6.0, t_react=0.5, decel=3.0, drift_s=1.0, margin=1.0):
    """Clearance needed: position error (95 %) + drift in a gust before the controller
    catches it (ASSUMED 1 s at a quarter of the gust speed) + the distance to stop from
    the approach speed 1 m/s (reaction 0.5 s, 3 m/s^2) + a margin. All ASSUMED."""
    v = 1.0
    drift = 0.25 * gust * drift_s
    stop = v * t_react + v * v / (2 * decel)
    return round(gnss95 + drift + stop + margin, 2), dict(drift=round(drift, 2),
                                                          stop=round(stop, 2))


def main():
    OUT.mkdir(exist_ok=True)
    res = dict(
        crack={f"{w} mm": crack(w) for w in (0.2, 0.3, 1.0)},
        tower=tower(), tower_close=tower(radius=8.0),
        solar=solar(),
        standoff={k: standoff(e) for k, e in (("standalone GNSS", 2.5), ("SBAS", 1.5),
                                              ("RTK", 0.05))})
    (OUT / "inspect.json").write_text(json.dumps(res, indent=1))
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
