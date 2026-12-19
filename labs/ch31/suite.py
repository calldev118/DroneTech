"""Lab 31.4: RD-2's requirement tests in SITL, run the way a CI job runs them.

    tools/sitl/venv/bin/python labs/ch31/suite.py               # all, about 4 minutes
    tools/sitl/venv/bin/python labs/ch31/suite.py mission fence # just these
    tools/sitl/venv/bin/python labs/ch31/suite.py --ch25 mission  # before Ch 31's fix

Each test starts a fresh ArduCopter 4.7.3 SITL (corrected RD-2 of Lab 31.1, speed-up 10,
one at a time), brings it to the state it needs, injects one fault with the simulator's
own parameters (SIM_*), and judges the result from the *true* state (SIMSTATE) and the
autopilot's messages. Every test names the requirement in design/reference-drones.md that
it checks. Results that earlier labs already measured are read from their files rather
than flown again. Writes results/suite.json and results/suite.xml (JUnit, which CI
servers such as GitHub Actions and Jenkins display) and exits with 1 if any test fails.
"""
import json
import math
import sys
import time
from pathlib import Path
from xml.sax.saxutils import escape

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "model"))
import rd2_frame as F                            # noqa: E402
import sitl31 as S                               # noqa: E402

MAV = S.MAV
RES = HERE / "results"
TESTS = {}
SPEED = 10
HOLD_M = 5.0     # a handled sensor fault may move RD-2 this far (R190: R128's 5 m allowance)
# Chapter 31's changes to Chapter 25's parameters (R189): the first run of this suite
# failed R32, descending at 1.6 m/s with WP_SPD_DN at exactly 1.5 (see the mission test);
# and Chapter 25 left PILOT_SPD_DN at 0, which means "use PILOT_SPD_UP" (2.5 m/s).
FIX = dict(WP_SPD_DN=1.3, PILOT_SPD_DN=1.3)


def test(name, req, what, xfail=None, **sim):
    """Register a test. `xfail`: the reason a FAIL is the expected answer (the test
    documents a limit; an unexpected PASS needs a look). `sim`: model, params, frame."""
    def deco(fn):
        TESTS[name] = (req, what, fn, xfail, sim)
        return fn
    return deco


def texts_after(s, t0, *words):
    return [(round(t - t0, 1), x) for t, x in s.texts
            if t >= t0 and (not words or any(w in x for w in words))]


def hover(s, alt=20.0, settle=10.0):
    s.ready()
    s.takeoff(alt)
    s.goto(s.s["en"], s.s["ee"], alt)
    s.run_for(settle)
    return s.s["n"], s.s["e"], s.s["t"]


def spin_pwm(spin, lo=1000, hi=2000):
    return lo + spin * (hi - lo)


# ------------------------------------------------------------------ arming
@test("prearm", "R11", "arming refused until the checks pass; motors idle when armed")
def t_prearm(s):
    s.run_for(3.0)
    t_try = s.s["t"]
    first = s.command(MAV.MAV_CMD_COMPONENT_ARM_DISARM, 1)
    s.run_for(2.0)
    refused = not s.s["armed"]
    pre = texts_after(s, t_try - 0.5, "PreArm", "Arm:")
    s.ready()
    s.mode("GUIDED")
    s.arm()
    s.run_for(3.0)
    pwm = s.servo[:4]
    idle = spin_pwm(0.10)                         # MOT_SPIN_ARM default
    ok_idle = all(abs(p - idle) <= 20 for p in pwm)
    ok = refused and bool(pre) and s.s["armed"] and ok_idle
    return ok, dict(first_answer=first, refused_at_s=round(t_try, 1),
                    messages=[x for _, x in pre[:3]], armed_later=bool(s.s["armed"]),
                    idle_pwm=pwm, expected_pwm=idle)


# ------------------------------------------------------------------ mission
def mission_items(link, home, legs, alt0=30.0):
    """MISSION_ITEM_INT list: home, take-off, waypoints (n, e, alt), RTL."""
    def item(seq, cmd, n=0.0, e=0.0, alt=0.0, frame=MAV.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT):
        lat = home[0] + math.degrees(n / 6378137.0)
        lon = home[1] + math.degrees(e / (6378137.0 * math.cos(math.radians(home[0]))))
        return link.mav.mission_item_int_encode(
            link.tsys, link.tcomp, seq, frame, cmd, 0, 1, 0, 0, 0, 0,
            int(lat * 1e7), int(lon * 1e7), alt, MAV.MAV_MISSION_TYPE_MISSION)
    out = [item(0, MAV.MAV_CMD_NAV_WAYPOINT, frame=MAV.MAV_FRAME_GLOBAL_INT),
           item(1, MAV.MAV_CMD_NAV_TAKEOFF, alt=alt0)]
    for n, e, alt in legs:
        out.append(item(len(out), MAV.MAV_CMD_NAV_WAYPOINT, n, e, alt))
    out.append(item(len(out), MAV.MAV_CMD_NAV_RETURN_TO_LAUNCH))
    return out


@test("mission", "R17, R32, R34",
      "baseline mission: no failsafe, speed <= 12.5 m/s, lean <= 30 deg, "
      "descent <= 1.5 m/s, lands at home")
def t_mission(s):
    import gcs
    s.ready()
    legs = [(300, 0, 30), (300, 200, 60), (0, 100, 60), (50, 0, 20)]
    up = gcs.upload(s.link, mission_items(s.link, S.HOME, legs))
    s.mode("GUIDED")
    s.arm()
    t0 = s.s["t"]
    s.mode("AUTO")
    s.command(MAV.MAV_CMD_MISSION_START, 0, 0)
    done = s.run_until(lambda st: not st["armed"], 400)
    T = s.table(t0)
    fly = T["armed"] > 0
    hs = float(np.max(np.hypot(T["vn"], T["ve"])[fly]))
    lean = float(np.max(np.hypot(T["roll"], T["pitch"])[fly]))
    vd = float(np.max(T["vd"][fly]))
    miss = float(math.hypot(T["n"][-1], T["e"][-1]))
    bad = texts_after(s, t0, "ailsafe", "Fence", "variance", "Crash", "Glitch", "lane")
    ok = (up["ok"] and done and hs <= 12.5 and lean <= 30.0 and vd <= 1.5 and miss <= 2.0
          and not bad)
    return ok, dict(upload=up["ack"], landed=done, flight_s=round(T["t"][-1] - t0, 1),
                    max_speed=round(hs, 2), max_lean=round(lean, 1), max_descent=round(vd, 2),
                    touchdown_from_home_m=round(miss, 2), alarms=bad)


@test("pilot_descent", "R32", "AltHold, throttle stick fully down: descent <= 1.5 m/s")
def t_pilot_descent(s):
    s.ready()
    s.takeoff(40.0)
    thr, nxt = [1500], [0.0]

    def stick(t):                               # RC override at 5 Hz, as a pilot's sticks
        if t >= nxt[0]:
            s.link.mav.rc_channels_override_send(1, 1, 1500, 1500, thr[0], 1500,
                                                 0, 0, 0, 0)
            nxt[0] = t + 0.2
    s.run_for(2.0, step=stick)
    s.mode("ALT_HOLD")
    s.run_for(3.0, step=stick)
    t0 = s.s["t"]
    thr[0] = 1000                                # stick fully down
    s.run_until(lambda st: -st["ed"] < 10.0, 60, step=stick)
    thr[0] = 1500
    s.run_for(3.0, step=stick)
    T = s.table(t0)
    vd = float(np.max(T["vd"]))
    ok = s.s["mode"] == S.MODE_ID["ALT_HOLD"] and vd <= 1.5
    return ok, dict(max_descent=round(vd, 2), from_m=40.0, to_m=10.0,
                    still=S.MODES.get(int(s.s["mode"])))


# ------------------------------------------------------------------ sensors
def imu_case(s, params):
    n0, e0, t0 = hover(s)
    for k, v in params.items():
        s.set_param(k, v)
    s.run_for(40.0)
    T = s.table(t0)
    err = float(np.max(np.hypot(T["n"] - n0, T["e"] - e0)))
    msg = texts_after(s, t0)
    ok = s.s["armed"] and s.s["mode"] == S.MODE_ID["GUIDED"] and err <= HOLD_M
    return ok, dict(max_error_m=round(err, 2), still=S.MODES.get(int(s.s["mode"])),
                    messages=[f"{t} s {x}" for t, x in msg[:6]])


@test("imu_dead", "R103", "IMU 1 stops (gyro and accelerometer): RD-2 holds on IMU 2")
def t_imu_dead(s):
    return imu_case(s, dict(SIM_GYR_FAIL_MSK=1, SIM_ACC_FAIL_MSK=1))


@test("imu_wrong", "R103", "accelerometer 1 reads 5 m/s^2 on every axis: RD-2 holds")
def t_imu_wrong(s):
    return imu_case(s, dict(SIM_ACCEL1_FAIL=5.0))


@test("gnss_loss", "R128, R180", "GNSS off at 20 m: failsafe within 15 s, then lands")
def t_gnss(s):
    n0, e0, t0 = hover(s)
    s.set_param("SIM_GPS1_ENABLE", 0, check=False)
    done = s.run_until(lambda st: not st["armed"], 150)
    fs = texts_after(s, t0, "EKF Failsafe")
    t_fs = fs[0][0] if fs else None
    ok = done and t_fs is not None and t_fs <= 15.0
    return ok, dict(failsafe_s=t_fs, landed=done, drift_m=round(
        math.hypot(s.s["n"] - n0, s.s["e"] - e0), 1),
        messages=[f"{t} s {x}" for t, x in texts_after(s, t0)[:5]])


@test("gps_glitch", "R179", "GNSS position jumps 56 m north: alarm, and how far RD-2 moves")
def t_glitch(s):
    n0, e0, t0 = hover(s)
    s.set_param("SIM_GPS1_GLTCH_X", 0.0005)        # degrees of latitude: 55.7 m
    s.run_for(40.0)
    s.set_param("SIM_GPS1_GLTCH_X", 0.0)
    s.run_for(30.0)
    T = s.table(t0)
    dn = T["n"] - n0
    alarm = texts_after(s, t0, "Glitch", "glitch", "reset", "EKF")
    ok = bool(alarm)
    return ok, dict(true_move_min_n=round(float(dn.min()), 1),
                    true_move_max_n=round(float(dn.max()), 1),
                    mode_end=S.MODES.get(int(s.s["mode"])),
                    messages=[f"{t} s {x}" for t, x in alarm[:6]])


@test("gps_jam", "R179", "GNSS jammed for 40 s: RD-2 alarms and lands")
def t_jam(s):
    n0, e0, t0 = hover(s)
    s.set_param("SIM_GPS1_JAM", 1)
    done = s.run_until(lambda st: not st["armed"], 120)
    T = s.table(t0)
    err = float(np.max(np.hypot(T["n"] - n0, T["e"] - e0)))
    modes = sorted({S.MODES.get(int(m), str(int(m))) for m in T["mode"]})
    ok = "LAND" in modes and done
    return ok, dict(modes=modes, landed=done, max_move_m=round(err, 1),
                    messages=[f"{t} s {x}" for t, x in texts_after(s, t0)[:6]])


# ------------------------------------------------------------------ motors
def motor_out(s, alt=30.0, hold=30.0, n=4):
    """Hover, stop motor 1 (SIM_ENGINE_FAIL bit 0, thrust x SIM_ENGINE_MUL 0), watch."""
    n0, e0, t0 = hover(s, alt=alt)
    for k, v in dict(SIM_ENGINE_MUL=0.0, SIM_ENGINE_FAIL=1).items():
        s.set_param(k, v)
    t1 = s.s["t"]
    s.run_until(lambda st: any("Hit ground" in x for t, x in s.texts if t >= t1), hold)
    T = s.table(t1)
    yaw = np.unwrap(np.radians(T["yaw"]))
    hit = texts_after(s, t1, "Hit ground")
    ev = dict(hit=hit[0] if hit else None,
              max_error_m=round(float(np.max(np.hypot(T["n"] - n0, T["e"] - e0))), 1),
              max_lean=round(float(np.max(np.hypot(T["troll"], T["tpitch"]))), 1),
              yaw_rate_max_dps=round(math.degrees(float(np.max(np.abs(
                  np.gradient(yaw, T["t"])))))) if len(yaw) > 3 else None,
              heading_change_deg=round(math.degrees(float(yaw[-1] - yaw[0])), 1),
              outputs=[int(v) for v in s.servo[:n]],
              messages=[f"{t} s {x}" for t, x in texts_after(s, t1)[:4]])
    ok = not hit and s.s["armed"] and ev["max_error_m"] <= HOLD_M
    if ok:
        ev["landed"] = s.land_and_wait(150)
        ok = ev["landed"]
    return ok, ev


@test("motor_quad", "R116, R140", "RD-2 (quad) loses motor 1 at 30 m",
      xfail="three rotors cannot balance roll, pitch and yaw (Ch 20, 24)")
def t_motor_quad(s):
    return motor_out(s)


@test("motor_hexa", "R140", "RD-2's parts as an ordinary hexa (PNPNPN) lose motor 1",
      xfail="PNPNPN keeps zero authority after a failure (Lab 24.3)",
      model="hexax", params=dict(FRAME_CLASS=2, FRAME_TYPE=1), frame=dict(num_motors=6))
def t_motor_hexa(s):
    return motor_out(s, n=6)


@test("motor_x8", "R140", "RD-2's parts as a coaxial X8 lose motor 1: it holds and lands",
      model="octa-quad", params=dict(FRAME_CLASS=4, FRAME_TYPE=1), frame=dict(num_motors=8))
def t_motor_x8(s):
    return motor_out(s, n=8)


# ------------------------------------------------------------------ links and limits
@test("rc_loss", "R8", "RC link lost 120 m out: RTL, lands at home")
def t_rc(s):
    s.ready()
    s.takeoff(30.0)
    s.goto(120.0, 0.0, 30.0)
    s.run_until(lambda st: st["n"] > 118, 60)
    s.run_for(3.0)
    t0 = s.s["t"]
    s.set_param("SIM_RC_FAIL", 1)
    done = s.run_until(lambda st: not st["armed"], 200)
    T = s.table(t0)
    modes = [S.MODES.get(int(m), str(int(m))) for m in T["mode"]]
    first = next((m for m in modes if m != "GUIDED"), None)
    miss = math.hypot(s.s["n"], s.s["e"])
    ok = first == "RTL" and done and miss <= 2.0
    return ok, dict(first_mode=first, landed=done, touchdown_from_home_m=round(miss, 2),
                    messages=[f"{t} s {x}" for t, x in texts_after(s, t0)[:4]])


@test("fence", "R13, R146",
      "a Guided target 560 m out is refused; pushed at 10 m/s past 470 m: RTL, overshoot")
def t_fence(s):
    s.ready()
    s.takeoff(30.0)
    t0 = s.s["t"]
    s.goto(560.0, 0.0, 30.0)                    # outside the fence: Guided refuses it
    s.run_for(10.0)
    refused = math.hypot(s.s["n"], s.s["e"]) < 2.0
    t1 = s.s["t"]
    nxt = [t1]

    def push(t):                                 # velocity setpoints at 5 Hz
        if t >= nxt[0] and s.s["mode"] == S.MODE_ID["GUIDED"]:
            s.velocity(10.0, 0.0)
            nxt[0] = t + 0.2
    s.run_until(lambda st: st["mode"] == S.MODE_ID["RTL"], 120, step=push)
    s.run_for(25.0)
    T = s.table(t1)
    far = float(np.max(np.hypot(T["n"], T["e"])))
    rtl = s.s["mode"] == S.MODE_ID["RTL"] or not s.s["armed"]
    ok = refused and rtl and far <= 500.0
    return ok, dict(target_refused=refused, max_distance_m=round(far, 1),
                    overshoot_m=round(far - 470.0, 1),
                    messages=[f"{t} s {x}" for t, x in texts_after(s, t0, "ence")[:3]])


# ------------------------------------------------------------------ from earlier labs
def from_file(path, fn):
    p = ROOT / path
    if not p.exists():
        return False, dict(missing=path)
    return fn(json.loads(p.read_text()))


@test("battery", "R62, R73", "RTL at 20 % left (Lab 31.1's endurance run)")
def t_batt(_):
    def f(d):
        e = d["endurance"]
        frac = e["mah_at_rtl"] / 8400
        return e["rtl"] and 0.78 <= frac <= 0.82, dict(
            minutes=round(e["minutes"], 2), used_fraction=round(frac, 3),
            source="labs/ch31/results/model.json")
    return from_file("labs/ch31/results/model.json", f)


@test("wind", "R5, R35", "8 m/s wind: holds, lean <= 10 deg, >= 40 % thrust left (Lab 31.2)")
def t_wind(_):
    def f(d):
        r = {x["name"]: x for x in d["runs"]}
        steady, gust = r["8 m/s, full strength"], r["8 m/s + Dryden gusts"]
        ok = (steady["lean_max_deg"] <= 10 and steady["reserve_min"] >= 0.4
              and steady["err_max_m"] <= 1.0)
        return ok, dict(steady_lean_max=round(steady["lean_max_deg"], 1),
                        steady_reserve=round(steady["reserve_min"], 2),
                        gusty_lean_max=round(gust["lean_max_deg"], 1),
                        gusty_reserve=round(gust["reserve_min"], 2),
                        source="labs/ch31/results/wind.json")
    return from_file("labs/ch31/results/wind.json", f)


# ------------------------------------------------------------------ runner
def run(name):
    req, what, fn, xfail, x = TESTS[name]
    t = time.time()
    if name in ("battery", "wind"):
        ok, ev = fn(None)
    else:
        frame = F.frame_json() | x.get("frame", {})
        params = ({} if CH25 else dict(FIX)) | x.get("params", {})
        with S.SITL(f"suite_{name}", frame, params=params, speedup=SPEED,
                    model=x.get("model", "x")) as s:
            try:
                ok, ev = fn(s)
            except Exception as e:                # a test that crashes is a failed test
                ok, ev = False, dict(error=repr(e))
    ev = json.loads(json.dumps(ev, default=lambda o: o.item() if hasattr(o, "item")
                               else str(o)))
    verdict = ("XPASS" if ok else "XFAIL") if xfail else ("PASS" if ok else "FAIL")
    r = dict(name=name, req=req, what=what, verdict=verdict, expected_failure=xfail,
             wall_s=round(time.time() - t, 1), evidence=ev)
    print(f"{r['verdict']:5s} {name:11s} {req:12s} {r['wall_s']:5.1f} s  "
          f"{json.dumps(ev)[:150]}")
    return r


def junit(results):
    fails = sum(r["verdict"] in ("FAIL", "XPASS") for r in results)
    rows = [f'<testsuite name="rd2-sitl" tests="{len(results)}" failures="{fails}">']
    for r in results:
        rows.append(f'  <testcase classname="{escape(r["req"])}" name="{r["name"]}" '
                    f'time="{r["wall_s"]}">')
        if r["verdict"] in ("FAIL", "XPASS"):
            rows.append(f'    <failure message="{escape(r["what"])}">'
                        f'{escape(json.dumps(r["evidence"]))}</failure>')
        elif r["verdict"] == "XFAIL":
            rows.append(f'    <skipped message="expected failure: '
                        f'{escape(r["expected_failure"])}"/>')
        rows.append("  </testcase>")
    rows.append("</testsuite>")
    return "\n".join(rows) + "\n"


CH25 = "--ch25" in sys.argv


def main():
    names = [a for a in sys.argv[1:] if not a.startswith("--")] or list(TESTS)
    RES.mkdir(exist_ok=True)
    stem = "suite_ch25" if CH25 else "suite"
    old = {}
    if (RES / f"{stem}.json").exists() and len(names) < len(TESTS):
        old = {r["name"]: r for r in json.loads((RES / f"{stem}.json").read_text())["tests"]}
    t = time.time()
    for n in names:
        old[n] = run(n)
    results = [old[n] for n in TESTS if n in old]
    out = dict(software="ArduCopter 4.7.3 SITL, corrected RD-2, speed-up 10",
               params="Chapter 25's" + ("" if CH25 else f" + {FIX}"),
               wall_s=round(time.time() - t, 1), tests=results)
    (RES / f"{stem}.json").write_text(json.dumps(out, indent=1))
    (RES / f"{stem}.xml").write_text(junit(results))
    fails = [r["name"] for r in results if r["verdict"] in ("FAIL", "XPASS")]
    xf = sum(r["verdict"] == "XFAIL" for r in results)
    print(f"{len(results) - len(fails) - xf} passed, {xf} failed as expected, "
          f"{len(fails)} failed: {fails}")
    return 1 if fails else 0


if __name__ == "__main__":
    sys.exit(main())
