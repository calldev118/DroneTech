"""Lab 25.1 and 25.2: RD-2's set-up and failsafes in ArduPilot SITL and PX4 SIH.

    tools/sitl/venv/bin/python labs/ch25/sitl/failsafe_lab.py               # all, about 25 min
    tools/sitl/venv/bin/python labs/ch25/sitl/failsafe_lab.py ap rc gps      # one autopilot, some faults

Scenarios (sitl.py): base (no fault), rc, gcs, battery21, battery12, gps, fence, fence0. The base
run also reads every parameter back and checks RD-2's values arrived (results/params_*.json),
as you should after loading a parameter file into a real drone. For each run
the script keeps what a ground station saw (results/failsafe_<ap|px4>_<scenario>.npz), a
summary in results/failsafe.json, and a copy of the autopilot's own log in
tools/sitl/run-ch25/logs/ for Lab 25.3 (not kept in the book's repository: they are large).
"""
import json
import shutil
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import sitl as S  # noqa: E402

RES = HERE.parent / "results"
LOGS = S.RUN / "logs"
SCENARIOS = ["base", "rc", "gcs", "battery21", "battery12", "gps", "fence", "fence0"]


def audit(which, sim):
    """Read back every parameter and compare with what config/rd2_config.py asked for."""
    values, count = sim.dump_params()
    want = dict(S.CFG.ap_params(sitl_only=True)) if which == "ap" else \
        {**S.SIH_RD2, **S.PX4_GEOMETRY, **S.CFG.px4_params(sitl_only=True)}
    absent = sorted(k for k in want if k not in values)
    wrong = {k: [float(v), values[k]] for k, v in want.items()
             if k in values and abs(values[k] - float(v)) > 1e-4 * max(1.0, abs(float(v)))}
    out = dict(count=count, received=len(values), asked=len(want), absent=absent, wrong=wrong,
               values=values)
    (RES / f"params_{which}.json").write_text(json.dumps(out, indent=1, sort_keys=True))
    print(f"{which} parameters: {len(values)} of {count} read back; {len(want)} RD-2 values, "
          f"absent {absent}, different {wrong}", flush=True)


def summary(sim, t_inj):
    tr = {k: np.array(v) for k, v in sim.trace.items() if k != "mode"}
    modes = sim.trace["mode"]
    t = tr["t"]
    out = dict(t_inj=t_inj, texts=[x for x in sim.texts if t_inj is None or x[0] >= t_inj - 1])
    if len(t) == 0:
        return out
    flying = tr["alt"] > 0.5
    out["t_end"] = float(t[-1])
    out["max_dist"] = float(np.hypot(tr["n"], tr["e"]).max())
    out["land_n"], out["land_e"] = float(tr["n"][-1]), float(tr["e"][-1])
    out["land_dist"] = float(np.hypot(tr["n"][-1], tr["e"][-1]))
    out["batt_end"] = int(tr["batt"][-1])
    out["landed"] = bool(sim.landed())
    changes, last = [], None
    for ti, mo in zip(t, modes):
        if mo != last:
            changes.append((round(float(ti), 2), mo))
            last = mo
    out["modes"] = changes
    if t_inj is not None:
        after = [c for c in changes if c[0] > t_inj]
        out["first_mode_after"] = after[0] if after else None
        k = np.searchsorted(t, t_inj)
        out["pos_inj"] = [float(tr["n"][min(k, len(t) - 1)]), float(tr["e"][min(k, len(t) - 1)])]
        out["batt_inj"] = int(tr["batt"][min(k, len(t) - 1)])
    if len(tr["tn"]):
        out["true_land"] = [float(tr["tn"][-1]), float(tr["te"][-1])]
        out["true_land_dist"] = float(np.hypot(tr["tn"][-1], tr["te"][-1]))
    out["fly_time"] = float(t[flying][-1] - t[flying][0]) if flying.any() else 0.0
    return out


def run(which, scenario):
    S_cls = S.ArduPilotSITL if which == "ap" else S.PX4SIH
    params = {}
    if scenario == "fence0":    # the mission's far corner is 283 m out: a 250 m fence is crossed
        params = dict(FENCE_RADIUS=250) if which == "ap" else dict(GF_MAX_HOR_DIST=250)
    sim = S_cls(params)
    refused = None
    t0 = time.time()
    try:
        sim.start()
        if scenario == "base":
            sim.ready()
            audit(which, sim)
        try:
            t_inj = sim.fly(None if scenario in ("base", "fence0") else scenario)
        except RuntimeError as err:            # PX4 refuses a mission that leaves the fence
            t_inj, refused = None, str(err)
        sim.pump(3.0)                            # let the log close after disarming
    finally:
        sim.stop()
    out = summary(sim, t_inj)
    if refused:
        out["refused"] = refused
    out["wall_s"] = round(time.time() - t0, 1)
    arrays = {k: np.array(v) for k, v in sim.trace.items() if k != "mode"}
    arrays["mode"] = np.array(sim.trace["mode"], dtype="U12")
    np.savez_compressed(RES / f"failsafe_{which}_{scenario}.npz", **arrays)
    lf = sim.log_file()
    if lf is not None:
        LOGS.mkdir(parents=True, exist_ok=True)
        dst = LOGS / f"{which}_{scenario}{lf.suffix.lower()}"
        shutil.copy(lf, dst)
        out["log"] = str(dst.relative_to(S.ROOT))
        out["log_mb"] = round(dst.stat().st_size / 1e6, 2)
    fm = out.get("first_mode_after")
    print(f"{which:3s} {scenario:9s}: injected at {out.get('t_inj')}, then {fm}, flew "
          f"{out.get('fly_time', 0):5.1f} s, max {out.get('max_dist', 0):5.1f} m, landed "
          f"{out.get('land_dist', 0):5.1f} m from home, battery {out.get('batt_end')} %, "
          f"wall {out['wall_s']} s", flush=True)
    return out


def main():
    args = sys.argv[1:]
    whichs = [a for a in args if a in ("ap", "px4")] or ["ap", "px4"]
    scen = [a for a in args if a in SCENARIOS] or SCENARIOS
    f = RES / "failsafe.json"
    res = json.loads(f.read_text()) if f.exists() else {}
    for w in whichs:
        for s in scen:
            res[f"{w}_{s}"] = run(w, s)
            f.write_text(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
