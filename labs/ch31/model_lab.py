"""Lab 31.1: is SITL's RD-2 the RD-2 of Chapters 8, 14 and 20?

    tools/sitl/venv/bin/python labs/ch31/model_lab.py          # about 4 minutes

Three runs of ArduCopter 4.7.3 SITL (sitl31.py), each under nice:
  1. Chapter 23's frame file: hover at 10 m, 20 s.  What current does SITL's RD-2 draw?
  2. The corrected frame (model/rd2_frame.py):
       a. lockstep: hover 15 s of simulated time at SIM_SPEEDUP 1, 5 and 10, timing the
          wall clock and the simulator's CPU time;
       b. level flight at 0 to 12 m/s (Guided velocity targets): lean and battery power,
          against Chapter 8's power curve (labs/ch08/performance/rd2_perf.py);
       c. a climb at 2.5 m/s: battery power against the hover.
  3. The corrected frame with its 8.4 Ah battery: hover until the battery failsafe
     returns RD-2 home (20 % left, R62), against Chapter 14's model (labs/ch14/system.py).
Writes results/model.json and results/model_series.npz.
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "model"))
sys.path.insert(0, str(ROOT / "labs" / "ch08"))
sys.path.insert(0, str(ROOT / "labs" / "ch08" / "performance"))
sys.path.insert(0, str(ROOT / "labs" / "ch14"))
import rd2_frame as F                            # noqa: E402
import sitl31 as S                               # noqa: E402

RES = HERE / "results"
SPEEDS = [0, 2, 4, 6, 8, 10, 12]
ALT = 20.0


def cpu_s(pid):
    """User + system CPU seconds used so far by one process (/proc/PID/stat)."""
    f = Path(f"/proc/{pid}/stat").read_text().rsplit(")", 1)[1].split()
    return (int(f[11]) + int(f[12])) / 100.0     # fields 14 and 15, clock ticks of 10 ms


def mean_of(s, t_from, keys=("amp", "volt", "roll", "pitch", "vn", "m1", "m2", "m3", "m4")):
    T = s.table(t_from)
    out = {k: float(np.mean(T[k])) for k in keys}
    out["power_w"] = float(np.mean(T["amp"] * T["volt"]))
    out["lean_deg"] = float(np.mean(np.hypot(T["roll"], T["pitch"])))
    out["out_mean"] = float(np.mean([T[f"m{i}"] for i in range(1, 5)]) - 1000) / 1000
    return out


def hover_old():
    with S.SITL("old", F.frame_json(corrected=False), speedup=10) as s:
        s.ready()
        s.takeoff(10)
        t = s.s["t"]
        s.run_for(20)
        r = mean_of(s, t)
        s.land_and_wait()
    return r


def lockstep(s):
    """Same 15 s of hover at three speeds: wall time and CPU time of the simulator."""
    out = []
    for sp in (1, 5, 10):
        s.set_param("SIM_SPEEDUP", sp)
        s.speedup = sp
        s.run_for(1.0)
        t0, w0, c0 = s.s["t"], time.time(), cpu_s(s.proc.pid)
        s.run_for(15.0)
        dt, dw, dc = s.s["t"] - t0, time.time() - w0, cpu_s(s.proc.pid) - c0
        out.append(dict(speedup=sp, sim_s=round(dt, 2), wall_s=round(dw, 2),
                        achieved=round(dt / dw, 2), cpu_s=round(dc, 2),
                        cpu_per_sim_s=round(dc / dt, 3), core_share=round(dc / dw, 2)))
        print("  lockstep", out[-1])
    s.set_param("SIM_SPEEDUP", 10)
    s.speedup = 10
    return out


def sweep(s):
    """Level flight at each speed: 12 s to settle, then 8 s of averages. The legs go
    north and south in turn, so that RD-2 stays inside its 470 m geofence (R146): the
    first version of this lab flew every leg north and the fence (rightly) sent RD-2
    home in the middle of the 10 m/s leg."""
    rows = []
    for k, v in enumerate(SPEEDS):
        sign = 1 if k % 2 == 0 else -1
        def step(_t, v=v, sign=sign):
            s.velocity(sign * v, 0.0, 0.0)
        s.run_for(12.0, step)
        t = s.s["t"]
        s.run_for(8.0, step)
        r = mean_of(s, t)
        r["v_set"] = v
        r["vn"] = sign * r["vn"]
        rows.append(r)
        print(f"  {v:2d} m/s  lean {r['lean_deg']:5.2f}  P {r['power_w']:6.1f} W  "
              f"v {r['vn']:5.2f}  mode {s.s['mode']}")
    s.run_for(10.0, lambda _t: s.velocity(0, 0, 0))     # stop
    return rows


def climb(s):
    s.run_for(5.0, lambda _t: s.velocity(0, 0, 0))
    t = s.s["t"]
    s.run_for(5.0, lambda _t: s.velocity(0, 0, 0))
    hov = mean_of(s, t)
    s.run_for(3.0, lambda _t: s.velocity(0, 0, -2.5))
    t = s.s["t"]
    s.run_for(6.0, lambda _t: s.velocity(0, 0, -2.5))
    up = mean_of(s, t)
    up["vd"] = float(np.mean(s.table(t)["vd"]))
    s.run_for(6.0, lambda _t: s.velocity(0, 0, 0))
    return dict(hover=hov, climb=up)


def endurance():
    """Hover from a full 8.4 Ah battery until the battery failsafe starts the return."""
    with S.SITL("endurance", F.frame_json(), speedup=10) as s:
        s.ready()
        s.takeoff(10)
        t_arm = next((t for t, x in s.texts if "Arming motors" in x), s.s["t"])
        hit = s.run_until(lambda st: st["mode"] == S.MODE_ID["RTL"], 45 * 60)
        t_rtl = s.s["t"]
        T = s.table()
        s.run_until(lambda st: not st["armed"], 120)
        texts = [x for x in s.texts if "atter" in x[1] or "ailsafe" in x[1]]
    keep = slice(None, None, 20)                   # one row a second is plenty
    return dict(rtl=hit, t_arm=t_arm, t_rtl=t_rtl, minutes=(t_rtl - t_arm) / 60,
                mah_at_rtl=float(T["mah"][-1]), texts=texts[:8],
                series=dict(t=(T["t"][keep] - t_arm) / 60, volt=T["volt"][keep],
                            amp=T["amp"][keep], mah=T["mah"][keep]))


def references():
    import rd2_perf as P
    import system as SYS
    q = P.Quad(mass=F.RD.MASS)
    curve = [q.power(v) for v in SPEEDS]
    p0 = curve[0]["p_el"]
    e = SYS.endurance(SYS.PACKS["liion2"], mass=F.RD.MASS)
    r = e["run"]
    keep = slice(None, None, max(1, len(r["t"]) // 400))
    return dict(ch8=[dict(v=c["v"], tilt=c["tilt"], p_el=c["p_el"], ratio=c["p_el"] / p0)
                     for c in curve],
                ch8_climb_ratio=q.power(0, 2.5)["p_el"] / p0,
                ch14=dict(p_w=e["p"], t20_min=e["t20"], t10_min=e["t10"],
                          t=r["t"][keep] / 60, v=r["v"][keep], ah=r["ah"][keep]))


def main():
    RES.mkdir(exist_ok=True)
    t_all = time.time()
    ref = references()
    print("Ch 8 ratios", [round(c["ratio"], 3) for c in ref["ch8"]], "Ch 14",
          round(ref["ch14"]["p_w"], 1), "W", round(ref["ch14"]["t20_min"], 2), "min")
    old = hover_old()
    print("Chapter 23 frame: hover", round(old["power_w"], 1), "W", round(old["amp"], 2), "A")
    with S.SITL("new", F.frame_json(), speedup=10) as s:
        s.ready()
        s.takeoff(ALT)
        t = s.s["t"]
        s.run_for(10.0)
        new = mean_of(s, t)
        print("corrected frame: hover", round(new["power_w"], 1), "W")
        ls = lockstep(s)
        sw = sweep(s)
        cl = climb(s)
        s.land_and_wait()
    en = endurance()
    print("endurance", round(en["minutes"], 2), "min to RTL;", en["texts"])
    p0 = sw[0]["power_w"]
    out = {
        "software": "ArduCopter 4.7.3 SITL; frames from labs/ch31/model/rd2_frame.py",
        "hover_ch23_frame": old, "hover_corrected": new,
        "power_ratio_ch23_vs_corrected": old["power_w"] / new["power_w"],
        "lockstep": ls,
        "sweep": [dict(v=r["v_set"], vn=r["vn"], lean_deg=r["lean_deg"], power_w=r["power_w"],
                       ratio=r["power_w"] / p0, out_mean=r["out_mean"]) for r in sw],
        "climb": dict(hover_w=cl["hover"]["power_w"], climb_w=cl["climb"]["power_w"],
                      climb_rate=-cl["climb"]["vd"],
                      ratio=cl["climb"]["power_w"] / cl["hover"]["power_w"],
                      ch8_ratio=ref["ch8_climb_ratio"]),
        "ch8": ref["ch8"],
        "endurance": {k: v for k, v in en.items() if k != "series"},
        "ch14": {k: v for k, v in ref["ch14"].items() if k in ("p_w", "t20_min", "t10_min")},
        "wall_s": round(time.time() - t_all, 1),
    }
    (RES / "model.json").write_text(json.dumps(out, indent=1, default=float))
    np.savez_compressed(RES / "model_series.npz",
                        sitl_t=en["series"]["t"], sitl_v=en["series"]["volt"],
                        sitl_a=en["series"]["amp"], sitl_mah=en["series"]["mah"],
                        ch14_t=ref["ch14"]["t"], ch14_v=ref["ch14"]["v"],
                        ch14_ah=ref["ch14"]["ah"])
    print("wall", out["wall_s"], "s")


if __name__ == "__main__":
    main()
