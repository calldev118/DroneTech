"""Read the Chapter 26 flight logs and write results/analysis.json for the figures.

PX4 ULogs (pyulog) from px4_lab.py and the ArduPilot log from ap_lab.py:
  lidar     RD-2's distance_sensor against SIH's own, rd2_watch rng/height/flags
  stop<v>   speed at the fence breach, predicted against flown overshoot, and a
            least-squares fit of the delay tau and braking a (Section 26.5)
  ap        the Lua mode's track, both rangefinders, script memory
    tools/sitl/venv/bin/python labs/ch26/sim/analyse.py
"""
import json
import math
from pathlib import Path

import numpy as np
from pyulog import ULog
from pymavlink import DFReader

HERE = Path(__file__).resolve().parent
RES = HERE.parent / "results"
LOGS = HERE.parents[2] / "tools/sitl/run-ch26/logs"
FENCE, LIMIT, TAU, ACC = 470.0, 500.0, 0.5, 2.5
OUR_ID = 9895997                                     # devtype 0x97, SERIAL bus 7


def topic(ulog, name, multi_id=0):
    for d in ulog.data_list:
        if d.name == name and d.multi_id == multi_id:
            return d.data
    return None


def lidar():
    u = ULog(str(LOGS / "px4_lidar.ulg"))
    t0 = u.start_timestamp
    out = {}
    for mid in range(3):
        d = topic(u, "distance_sensor", mid)
        if d is None:
            continue
        dev = int(d["device_id"][0])
        key = "rd2" if dev == OUR_ID else "sih"
        out[key + "_id"] = dev
        t = (d["timestamp"] - t0) / 1e6
        k = slice(None, None, 2)                     # about 50 Hz is plenty to plot
        out[key] = dict(t=t[k].round(3).tolist(),
                        d=d["current_distance"][k].round(3).tolist(),
                        q=d["signal_quality"][k].astype(int).tolist())
    w = topic(u, "rd2_watch")
    t = (w["timestamp"] - t0) / 1e6
    out["watch"] = dict(t=t.round(3).tolist(), rng=np.nan_to_num(w["rng"], nan=-1).round(3).tolist(),
                        height=w["height"].round(3).tolist(), flags=w["flags"].astype(int).tolist())
    ev = json.loads((RES / "px4_lidar.json").read_text())
    out["events"] = ev["events"]
    out["texts"] = [x for x in ev["texts"] if "RD2" in x[1] or "lab" in x[1]]
    # the log's clock against the lab's: both count from PX4's start
    return out


def stop_runs():
    rows = []
    for v in (5, 8, 10, 12):
        j = json.loads((RES / f"px4_stop{v}.json").read_text())
        u = ULog(str(LOGS / f"px4_stop{v}.ulg"))
        t0 = u.start_timestamp
        lp = topic(u, "vehicle_local_position")
        t = (lp["timestamp"] - t0) / 1e6
        x, y = lp["x"], lp["y"]
        d = np.hypot(x, y)
        vout = (x * lp["vx"] + y * lp["vy"]) / np.maximum(d, 1)
        i = int(np.argmax(d > FENCE))                # first sample past the fence
        imax = int(np.argmax(d))
        w = topic(u, "rd2_watch")
        tw = (w["timestamp"] - t0) / 1e6
        jw = int(np.argmin(abs(tw - t[i])))
        rows.append(dict(v_set=v, v_breach=float(vout[i]), t_breach=float(t[i]),
                         d_max=float(d[imax]), t_max=float(t[imax]),
                         overshoot=float(d[imax] - FENCE),
                         predicted=float(vout[i] * TAU + vout[i] ** 2 / (2 * ACC)),
                         watch_stop=float(w["stop_dist"][jw]),
                         warned=any("RD2" in x[1] for x in j["texts"]),
                         track_t=(t[::25] - t[i]).round(2).tolist(),
                         track_d=d[::25].round(2).tolist()))
    # least squares: overshoot = tau v + v^2 / (2 a)  ->  [v, v^2] [tau, 1/(2a)]
    A = np.array([[r["v_breach"], r["v_breach"] ** 2] for r in rows])
    b = np.array([r["overshoot"] for r in rows])
    (tau, c), *_ = np.linalg.lstsq(A, b, rcond=None)
    fit = dict(tau=float(tau), acc=float(1 / (2 * c)),
               rms=float(np.sqrt(np.mean((A @ [tau, c] - b) ** 2))))
    return dict(runs=rows, fit=fit)


def ap():
    log = DFReader.DFReader_binary(str(LOGS / "ap_lua.bin"))
    q, rf, scr, rd = [], {}, {}, []
    while True:
        m = log.recv_match(type=["QSRV", "RFND", "SCR", "RD2W"])
        if m is None:
            break
        k = m.get_type()
        if k == "QSRV":
            q.append((m.TimeUS / 1e6, m.N, m.E, m.TN, m.TE, m.Idx))
        elif k == "RFND":
            rf.setdefault(m.TimeUS, {})[m.Instance] = (m.Dist, m.Stat)
        elif k == "SCR":
            s = scr.setdefault(m.Name, dict(n=0, mem=0, total=0))
            s["n"] += 1
            s["mem"] = max(s["mem"], m.Run_mem)
            s["total"] = max(s["total"], m.Total_mem)
        else:
            rd.append(m.Flags)
    both = [(v[0][0], v[1][0]) for v in rf.values()
            if 0 in v and 1 in v and v[0][1] == 4 and v[1][1] == 4]
    diff = [a - b for a, b in both]
    j = json.loads((RES / "ap_lua.json").read_text())
    return dict(qsrv=dict(t=[r[0] for r in q], n=[r[1] for r in q], e=[r[2] for r in q],
                          idx=[r[5] for r in q], seconds=q[-1][0] - q[0][0]),
                rangefinders=dict(pairs=len(both), mean_diff=float(np.mean(diff)),
                                  max_abs_diff=float(np.max(np.abs(diff))),
                                  within_1cm=int(sum(abs(x) <= 0.0101 for x in diff))),
                scripts=scr, rd2w_rows=len(rd), rd2w_flags_set=sum(1 for f in rd if f),
                n_max=j["n_max"], marks=j["marks"])


if __name__ == "__main__":
    out = dict(lidar=lidar(), stop=stop_runs(), ap=ap())
    (RES / "analysis.json").write_text(json.dumps(out))
    s = out["stop"]
    for r in s["runs"]:
        print(f"v {r['v_set']:2d}: breach at {r['v_breach']:5.2f} m/s, overshoot "
              f"{r['overshoot']:5.1f} m, predicted {r['predicted']:5.1f} m, warned {r['warned']}")
    print("fit", {k: round(v, 3) for k, v in s["fit"].items()})
    a = out["ap"]
    print("ap", a["rangefinders"], a["scripts"], round(a["qsrv"]["seconds"], 1), a["rd2w_flags_set"])
    print("ids", out["lidar"].get("rd2_id"), out["lidar"].get("sih_id"))
