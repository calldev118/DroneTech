"""Lab 39.3: flash, configure, read back and test RD-2's flight controller on the bench.

The "board" is ArduCopter 4.7 SITL with Chapter 23's RD-2 frame (the set-up of Lab 25.1),
started with its memory wiped, as a freshly flashed board is. The script does what a careful
builder does with the real Pixhawk 6C on the bench, props OFF:

  0  as found      boot with exactly what Chapter 25's wrapper loads and run the motor test
  1  cross-check   every "NAME value" the design log asks for (RD-2's rows up to R257, NAME
                   an ArduCopter parameter) against Chapter 25's decision table
                   (labs/ch25/config/rd2_config.py): agree, differ, or missing
  2  load + read   boot with the table, the frame and the bench file; read EVERY parameter
                   back and compare; then load an old file by mistake and catch it
  3  wrong module  copy another power module's scaling (PM02 V3: 18.182 V/V, 36.364 A/V) onto
                   a board whose module is different (SITL simulates a 3DR power brick,
                   10.1 V/V and 17 A/V) and calibrate the voltage against a "meter"
  4  motor test    MAV_CMD_DO_MOTOR_TEST, sequence A, B, C, D at 10 %: which output moves?
  5  failsafe      arm on the bench, switch the "transmitter" off (SIM_RC_FAIL): what happens?
  6  how much      fly Lab 25.1's survey square with the frame as found and as fixed

One simulator at a time, 5 times real time, under nice (about 8 minutes):

    nice -n 15 tools/sitl/venv/bin/python labs/ch39/bench_sitl.py

Writes results/bench_sitl.json and results/rd2_bench.parm (the bench file of step 2).
"""
import json
import math
import re
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"
sys.path.insert(0, str(ROOT / "labs" / "ch25" / "sitl"))
sys.path.insert(0, str(ROOT / "labs" / "ch25" / "config"))
import sitl as S25                      # noqa: E402  Chapter 25's simulator wrapper
import rd2_config as CFG                # noqa: E402  Chapter 25's decision table

S25.RUN = ROOT / "tools" / "sitl" / "run-ch39"
MAV = S25.MAV
LOG = ROOT / "design" / "reference-drones.md"
BLHELI = ROOT / "tools/sitl/ardupilot/libraries/AP_BLHeli/AP_BLHeli.cpp"
LOG_UPTO = 257                       # the design log as Chapter 38 left it

# The frame. The decision table marked it "not in SITL" (PX4's SIH cannot take SYS_AUTOSTART
# 4001), so Chapter 25's wrapper never loaded FRAME_CLASS/FRAME_TYPE for ArduPilot either and
# copter.parm's FRAME_TYPE 0 (plus) stayed. The table now loads the frame in ArduPilot's SITL
# (AP_FRAME_IN_SITL); step 0 switches that off to run the table as this chapter found it.
FRAME = dict(FRAME_CLASS=1, FRAME_TYPE=1)

# The bench file: every setting the design log decided for normal flights that the decision
# table does not carry yet (found by step 1), with its requirement. Loaded AFTER the table.
BENCH = dict(
    BATT_MONITOR=4,                                        # R57
    MOT_BAT_CURR_MAX=40,                                   # R69
    INS_HNTCH_ENABLE=1, INS_HNTCH_MODE=3, INS_HNTCH_REF=1,  # R68, R131: notch on ESC rpm
    INS_HNTCH_OPTS=2, INS_HNTCH_HMNCS=3, INS_HNTCH_FREQ=60, INS_HNTCH_BW=30, INS_HNTCH_ATT=40,
    AHRS_EKF_TYPE=3, EK3_SRC1_POSXY=3,                     # R123
    GPS1_DELAY_MS=0,                                       # R124
    EK3_GLITCH_RAD=25,                                     # R126
    EK3_RNG_USE_HGT=70, GND_EFFECT_COMP=1,                 # R127
    EK3_GPS_CHECK=31,                                      # R128
    MOT_SPIN_MIN=0.15, MOT_HOVER_LEARN=2,                  # R130
    INS_GYRO_FILTER=40,                                    # R131
    ATC_INPUT_TC=0.15,                                     # R132
    FLTMODE_CH=5, RC7_OPTION=4, RC8_OPTION=18,             # R133
)
HARDWARE_ONLY = dict(RNGFND1_TYPE=20)                      # R102: no LiDAR in this SITL
EXCLUDED = {                                               # deliberately NOT in a flight file
    "SID_AXIS": "R115: chirp flights only",
    "AUTOTUNE_AGGR": "R134: tuning flights only",
    "RC9_OPTION": "R133: AutoTune switch for tuning flights only",
}
CALIBRATIONS = {                                           # measured on each drone, never copied
    "BATT_VOLT_MULT": "R57, R75, R143: measured on this drone (Lab 39.5)",
    "BATT_AMP_PERVLT": "R57, R75, R143: measured on this drone (Lab 39.5)",
}
# A file from an older build, loaded by mistake (step 2)
OLD_FILE = dict(ATC_ANGLE_MAX=45, FS_THR_ENABLE=0, INS_HNTCH_ENABLE=0, WP_SPD=15)
PM02 = dict(BATT_VOLT_MULT=18.182, BATT_AMP_PERVLT=36.364)   # Holybro PM02 V3 datasheet
V_TRUE = 16.8                                                 # SIM_BATT_VOLTAGE: the "meter"


def rd2_rows(upto=LOG_UPTO):
    """(R number, requirement text) of RD-2's rows in the design log, up to R`upto`."""
    rows, inside = [], False
    for line in LOG.read_text().splitlines():
        if line.startswith("## "):
            inside = line.startswith("## RD-2")
        m = re.match(r"\|\s*R(\d+)\s*\|", line)
        if inside and m and int(m.group(1)) <= upto:
            rows.append((int(m.group(1)), line.split("|")[2]))
    return rows


def design_log_params(names, upto=LOG_UPTO):
    """Every 'NAME value' in RD-2's requirement rows whose NAME is an ArduCopter parameter.
    Values followed by % are skipped (BATT_LOW_MAH 20 % is a share, not a number of mAh);
    a later row overrides an earlier one (the log is append-only)."""
    found = {}
    pat = re.compile(r"\b([A-Z][A-Z0-9_]{3,})\s*=?\s*(-?\d+(?:\.\d+)?)(?!\s*%)(?![\d.])")
    for req, text in rd2_rows(upto):
        for name, val in pat.findall(text):
            if name in names:
                found.setdefault(name, []).append((req, float(val)))
    return {k: sorted(v) for k, v in found.items()}


def known_names(sitl_names):
    """ArduCopter names: SITL's list plus the BLHeli/DShot ones SITL does not build."""
    blh = BLHELI.read_text()
    extra = {f"SERVO_BLH_{g}" for g in re.findall(r'AP_GROUPINFO\("(\w+)"', blh)}
    return set(sitl_names) | extra


def crosscheck(names):
    table = CFG.ap_params(sitl_only=False)
    rows = []
    for name, hist in sorted(design_log_params(names).items()):
        req, val = hist[-1]
        t = table.get(name)
        if t is not None:
            same = abs(float(t) - val) <= 1e-4 * max(1, abs(val))
            state = "table, agrees" if same else "table, DIFFERS"
        elif name in BENCH or name in HARDWARE_ONLY:
            b = BENCH.get(name, HARDWARE_ONLY.get(name))
            state = "bench file" if abs(float(b) - val) < 1e-6 else "bench file, DIFFERS"
        elif name in EXCLUDED:
            state = "excluded: " + EXCLUDED[name]
        elif name in CALIBRATIONS:
            state = "calibration: " + CALIBRATIONS[name]
        else:
            state = "MISSING"
        rows.append(dict(name=name, req=f"R{req}", log=val, table=t, state=state,
                         history=[f"R{r}={v:g}" for r, v in hist]))
    return rows


def compare(want, got):
    absent = sorted(k for k in want if k not in got)
    diff = sorted(k for k in want if k in got and abs(float(got[k]) - float(want[k])) >
                  1e-4 * max(1.0, abs(float(want[k]))))
    return absent, diff


def wait_param(s, name, value, timeout=10):
    t0 = time.time()
    while time.time() - t0 < timeout:
        s.heartbeat()
        v = s.get_param(name, timeout=2)
        if v is not None and abs(v - value) < 1e-3 * max(1, abs(value)):
            return True
        s.set_param(name, value)
    return False


def battery_volts(s, seconds=3.0):
    vals, t0 = [], time.time()
    while time.time() - t0 < seconds:
        s.heartbeat()
        msg = s.m.recv_match(type="SYS_STATUS", blocking=True, timeout=1)
        if msg is not None and msg.get_srcSystem() == s.m.target_system:
            vals.append(msg.voltage_battery / 1000)
    return sum(vals[-3:]) / max(1, len(vals[-3:]))


def motor_test(s, seq, pct=10.0, secs=2.0):
    """Spin one motor in the test sequence; return the outputs that left their idle value."""
    s.interval(MAV.MAVLINK_MSG_ID_SERVO_OUTPUT_RAW, 25)
    s.command(MAV.MAV_CMD_DO_MOTOR_TEST, seq, 0, pct, secs, 1, 0)
    moved, peak, t0, ack, t_hb = set(), {}, time.time(), None, 0.0
    while time.time() - t0 < secs / S25.SPEEDUP + 1.5:
        if time.time() - t_hb > 0.2:                       # stay a live ground station
            s.heartbeat()
            t_hb = time.time()
        msg = s.m.recv_match(type=["SERVO_OUTPUT_RAW", "COMMAND_ACK", "STATUSTEXT"],
                             blocking=True, timeout=0.2)
        if msg is None or msg.get_srcSystem() != s.m.target_system:
            continue
        if msg.get_type() == "COMMAND_ACK" and msg.command == MAV.MAV_CMD_DO_MOTOR_TEST:
            ack = int(msg.result)
        elif msg.get_type() == "STATUSTEXT":
            s.texts.append((round(s.t_now, 2), msg.text.strip()))
        elif msg.get_type() == "SERVO_OUTPUT_RAW":
            for ch in range(1, 5):
                pwm = getattr(msg, f"servo{ch}_raw")
                peak[ch] = max(peak.get(ch, 0), pwm)
                if pwm > 1050:
                    moved.add(ch)
    s.pump(1.0 / S25.SPEEDUP + 0.3)                       # let the test time out
    return sorted(moved), peak, ack


def run_motor_tests(s):
    out = []
    for seq, letter in zip(range(1, 5), "ABCD"):
        moved, peak, ack = motor_test(s, seq)
        out.append(dict(letter=letter, seq=seq, outputs=moved, ack=ack,
                        peak={str(k): v for k, v in peak.items()}))
    return out


def track_error(tr):
    """Distance from the planned square (home, 200 m N, 200 m N 200 m E, 200 m E, home) for
    every sample at survey height (above 27 m)."""
    pts = [(0, 0)] + list(S25.SQUARE) + [(0, 0)]
    errs = []
    for n, e, alt in zip(tr["n"], tr["e"], tr["alt"]):
        if alt < 27.0:
            continue
        best = 1e9
        for (n1, e1), (n2, e2) in zip(pts[:-1], pts[1:]):
            dn, de = n2 - n1, e2 - e1
            u = max(0.0, min(1.0, ((n - n1) * dn + (e - e1) * de) / (dn * dn + de * de)))
            best = min(best, math.hypot(n - n1 - u * dn, e - e1 - u * de))
        errs.append(best)
    errs.sort()
    return dict(n=len(errs), rms=math.sqrt(sum(x * x for x in errs) / len(errs)),
                p95=errs[int(0.95 * (len(errs) - 1))], max=errs[-1])


def fly_square(params):
    s = S25.ArduPilotSITL(params=params)
    try:
        s.start()
        s.fly(None)
        tr = s.trace
        frame = s.get_param("FRAME_TYPE")
    finally:
        s.stop()
    err = track_error(tr)
    land = tr["t"][-1] if tr["t"] else float("nan")
    return dict(frame_type=frame, t_end=land, **err)


def main():
    RES.mkdir(exist_ok=True)
    out = {}
    # ---------------------------------------------------------------- 0 as found
    CFG.AP_FRAME_IN_SITL = False                         # the table as found
    s = S25.ArduPilotSITL(params={})
    try:
        s.start()
        s.ready()
        out["as_found"] = dict(frame_type=s.get_param("FRAME_TYPE"),
                               motor_test=run_motor_tests(s))
    finally:
        s.stop()
        CFG.AP_FRAME_IN_SITL = True
    # ---------------------------------------------------------------- 2 the fixed board
    load = dict(FRAME)
    load.update(BENCH)
    want = dict(CFG.ap_params(sitl_only=True))
    want.update(load)
    s = S25.ArduPilotSITL(params=load)
    try:
        s.start()                                        # wiped memory, files loaded at boot
        s.ready()
        got, count = s.dump_params()
        out["param_count"] = count
        (RES / "ap_names.json").write_text(json.dumps(sorted(got)))
        absent, diff = compare(want, got)
        out["readback"] = dict(asked=len(want), absent=absent, different=diff)
        for k, v in OLD_FILE.items():
            s.set_param(k, v)
        s.pump(1.0)
        got2, _ = s.dump_params()
        out["old_file"] = dict(loaded=OLD_FILE, different=compare(want, got2)[1])
        for k in out["old_file"]["different"]:            # put the right values back
            wait_param(s, k, want[k])
        got3, _ = s.dump_params()
        out["after_fix"] = dict(zip(("absent", "different"), compare(want, got3)))
        # ------------------------------------------------------------ 3 wrong module
        sitl_mult = got.get("BATT_VOLT_MULT")
        v0 = battery_volts(s)
        wait_param(s, "BATT_VOLT_MULT", PM02["BATT_VOLT_MULT"])
        wait_param(s, "BATT_AMP_PERVLT", PM02["BATT_AMP_PERVLT"])
        v_wrong = battery_volts(s)
        new_mult = PM02["BATT_VOLT_MULT"] * V_TRUE / v_wrong          # the calibration rule
        wait_param(s, "BATT_VOLT_MULT", round(new_mult, 3))
        v_fixed = battery_volts(s)
        wait_param(s, "BATT_AMP_PERVLT", got.get("BATT_AMP_PERVLT", 17.0))
        out["power_module"] = dict(sim_mult=sitl_mult, sim_amp=got.get("BATT_AMP_PERVLT"),
                                   v_before=v0, v_wrong=v_wrong, new_mult=new_mult,
                                   v_fixed=v_fixed, v_true=V_TRUE)
        # ------------------------------------------------------------ 4 motor test
        out["motor_test"] = run_motor_tests(s)
        # ------------------------------------------------------------ 5 RC failsafe
        s.texts.clear()
        s.arm()
        s.pump(1.0)
        armed_before = bool(getattr(s, "armed", False))
        s.set_param("SIM_RC_FAIL", 1)
        t0 = time.time()
        while time.time() - t0 < 6 and getattr(s, "armed", True):
            s.pump(0.3)
        s.pump(1.0)
        out["rc_failsafe"] = dict(armed_before=armed_before,
                                  armed_after=bool(getattr(s, "armed", True)),
                                  texts=[t for _, t in s.texts][-8:])
    finally:
        s.stop()
    # ---------------------------------------------------------------- 1 cross-check
    out["crosscheck"] = crosscheck(known_names(got))
    # ---------------------------------------------------------------- 6 how much
    CFG.AP_FRAME_IN_SITL = False                         # the + mixer, as found
    as_found = fly_square({})
    CFG.AP_FRAME_IN_SITL = True
    out["square"] = {"as found": as_found, "fixed": fly_square(load)}
    old = RES / "bench_sitl.json"                        # keep the "before" list: it was
    if old.exists():                                     # made against the design log as
        prev = json.loads(old.read_text())               # it stood before R261's fix and
        if "crosscheck_before" in prev:                  # cannot be made again
            out["crosscheck_before"] = prev["crosscheck_before"]
    (RES / "bench_sitl.json").write_text(json.dumps(out, indent=1, default=str))
    (RES / "rd2_bench.parm").write_text(
        "# RD-2 bench file (Lab 39.3): load AFTER labs/ch25/config/rd2_ardupilot.parm.\n"
        "# Settings the design log decided that the decision table does not carry yet.\n"
        "# BATT_VOLT_MULT / BATT_AMP_PERVLT / BATT_AMP_OFFSET: measured per drone (Lab 39.5).\n"
        + "".join(f"{k} {v}\n" for k, v in {**BENCH, **HARDWARE_ONLY}.items()))
    report(out)


def report(out):
    af = out["as_found"]
    print(f"0 as found: FRAME_TYPE {af['frame_type']:.0f}; motor test "
          + ", ".join(f"{t['letter']} -> {t['outputs']}" for t in af["motor_test"]))
    print(f"\n1 design log (RD-2 rows to R{LOG_UPTO}) against the decision table")
    for r in out["crosscheck"]:
        print(f"   {r['name']:18s} log {r['log']:<8g} {r['req']:5s} table {str(r['table']):6s}"
              f" {r['state']}")
    print(f"\n2 ArduCopter SITL: {out['param_count']} parameters; read-back: "
          f"{out['readback']['asked']} asked, absent {out['readback']['absent']}, "
          f"different {out['readback']['different']}")
    print(f"   old file loaded: different {out['old_file']['different']}; after the fix "
          f"{out['after_fix']}")
    pm = out["power_module"]
    print(f"\n3 power module: SITL's own {pm['sim_mult']:.3f} V/V reads {pm['v_before']:.2f} V; "
          f"with PM02's 18.182 it reads {pm['v_wrong']:.2f} V; calibrated {pm['new_mult']:.3f} "
          f"V/V reads {pm['v_fixed']:.2f} V (meter {pm['v_true']} V)")
    print("\n4 motor test, fixed frame (sequence -> outputs that moved)")
    for t in out["motor_test"]:
        print(f"   {t['letter']} (seq {t['seq']}): outputs {t['outputs']}  ack {t['ack']}")
    rc = out["rc_failsafe"]
    print(f"\n5 RC failsafe on the bench: armed {rc['armed_before']} -> {rc['armed_after']}")
    for t in rc["texts"]:
        print("   ", t)
    print("\n6 survey square, distance from the planned track at survey height")
    for k, v in out["square"].items():
        print(f"   {k:9s} FRAME_TYPE {v['frame_type']}: rms {v['rms']:.2f} m, 95 % "
              f"{v['p95']:.2f} m, max {v['max']:.2f} m, landed at {v['t_end']:.0f} s")


def crosscheck_only(which):
    """Re-run step 1 alone from the saved parameter names (after editing the table):
    `--crosscheck before` or `--crosscheck`."""
    out = json.loads((RES / "bench_sitl.json").read_text())
    names = json.loads((RES / "ap_names.json").read_text())
    key = "crosscheck_before" if which == "before" else "crosscheck"
    out[key] = crosscheck(known_names(names))
    (RES / "bench_sitl.json").write_text(json.dumps(out, indent=1, default=str))
    for r in out[key]:
        if not r["state"].startswith("table, agrees"):
            print(f"   {r['name']:18s} log {r['log']:<8g} {r['req']:5s} table "
                  f"{str(r['table']):6s} {r['state']}")


if __name__ == "__main__":
    if "--crosscheck" in sys.argv:
        crosscheck_only(sys.argv[-1])
    else:
        main()
