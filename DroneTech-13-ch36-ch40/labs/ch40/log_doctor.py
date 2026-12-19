"""Lab 40.3: the log doctor. Nine flights, eight of them sick; find out which and why.

Part 1 (the patients). RD-2 flies test card F-1 (fly40.test_card) nine times in ArduCopter
4.7.3 SITL. One flight is healthy; in each of the others ONE fault is injected, the way
the simulator allows it:

    vibration    a cracked prop: the motors shake the IMU 20 times harder
                 (SIM_VIB_MOT_MULT 20; every flight has SIM_VIB_MOT_MULT 1)
    oscillation  a bad tune: roll and pitch rate P and D at 3 times the default
    weak motor   motor 1 gives 75 % of its thrust (SIM_ENGINE_FAIL 1, SIM_ENGINE_MUL 0.75)
    compass      motor current magnetises the compass (SIM_MAG_MOT 6, 6, 12 mGauss/A)
    GPS glitch   the GPS position jumps 44 m north for 6 s on the leg out
    worn pack    the battery's resistance is 4 times RD-2's, its capacity 60 %
    baro drift   the barometer's altitude drifts down at 0.15 m/s from the first hover
    brown-out    the autopilot loses power 4 s into the leg out (the simulator is stopped)

The logs are copied to tools/sitl/run-ch40/doctor/<case>.BIN (not committed).

Part 2 (the doctor). Each log is given a letter in a shuffled order and examined BLIND:
the same measurements are taken from every log and compared with normal ranges (from
ArduPilot's log guide and RD-2's own healthy flight). Each finding is written like a
doctor's note: symptom, test, value, normal range, diagnosis, treatment. Then the truth is
revealed and the diagnoses are scored.

    nice -n 15 tools/sitl/venv/bin/python labs/ch40/log_doctor.py         # both parts
    nice -n 15 tools/sitl/venv/bin/python labs/ch40/log_doctor.py --read  # part 2 only

About 4 minutes of simulation (10 times real time); writes results/doctor.json and
results/doctor_series.npz (the traces behind Figure 40.5).
"""
import json
import math
import random
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import fly40                              # noqa: E402
import logread                            # noqa: E402

ROOT = HERE.parents[1]
RES = HERE / "results"
LOGDIR = ROOT / "tools" / "sitl" / "run-ch40" / "doctor"
R_PACK = 0.0281                           # ohm, RD-2's supply resistance (Chapter 20)
SEED = 40


def gps_glitch(f):
    t0 = f.s["t"]
    f.set(SIM_GPS1_GLTCH_X=0.0004)        # degrees of latitude: 44 m north

    def clear(t):
        if t - t0 > 6.0 and not getattr(f, "_cleared", False):
            f._cleared = True
            f.set_param("SIM_GPS1_GLTCH_X", 0.0, check=False)
    f.on_tick = clear


def baro_drift(f):
    f.set(SIM_BARO_DRIFT=-0.15)           # m/s: the baro reads lower and lower


CASES = [
    dict(key="healthy"),
    dict(key="vibration", params=dict(SIM_VIB_MOT_MULT=20)),
    dict(key="oscillation", params=dict(ATC_RAT_RLL_P=0.405, ATC_RAT_PIT_P=0.405,
                                        ATC_RAT_RLL_D=0.0108, ATC_RAT_PIT_D=0.0108)),
    dict(key="weak motor", params=dict(SIM_ENGINE_FAIL=1, SIM_ENGINE_MUL=0.75)),
    dict(key="compass", params=dict(SIM_MAG_MOT_X=6, SIM_MAG_MOT_Y=6, SIM_MAG_MOT_Z=12)),
    dict(key="GPS glitch", inject=gps_glitch, inject_at="leg"),
    dict(key="worn pack", frame=dict(refBatRes=round(4 * R_PACK, 4), battCapacityAh=5.04)),
    dict(key="baro drift", inject=baro_drift, inject_at="hover"),
    dict(key="brown-out", cut=4.0),
]


# ---------------------------------------------------------------- part 1: the patients
def fly_all():
    LOGDIR.mkdir(parents=True, exist_ok=True)
    marks = {}
    for c in CASES:
        name = c["key"].replace(" ", "_").replace("-", "_")
        f = fly40.Flight("doctor", params=c.get("params"), frame=c.get("frame"))
        try:
            f.start()
            fly40.test_card(f, inject=c.get("inject"), inject_at=c.get("inject_at", "hover"),
                            cut=c.get("cut"))
        finally:
            f.stop()
        f.keep_log(LOGDIR / f"{name}.BIN")
        marks[c["key"]] = f.marks
        print(f"flew {c['key']:12s} {f.marks[-1]}")
    return marks


# ---------------------------------------------------------------- part 2: the doctor
def lin_slope(t, y):
    if len(t) < 3:
        return float("nan")
    return float(np.polyfit(t - t[0], y, 1)[0])


def measure(L):
    """The same tests on every log, like a blood panel: numbers, not opinions."""
    m = {}
    ct = L["CTUN"]
    air = ct["Alt"] > 2.0
    t_air = ct["t"][air]
    m["t_log"] = round(L.t_end, 1)
    m["alt_at_end"] = round(float(ct["Alt"][-1]), 1)
    m["disarmed"] = any(e[2].startswith("Disarming") for e in L.events)
    up = np.nonzero(ct["Alt"] > 9.5)[0]
    t_hover = float(ct["t"][up[0]]) if len(up) else float(t_air[0])
    h0, h1 = t_hover + 2.0, t_hover + 12.0                 # the first hold, 10 s
    t_arm = float(L["RCOU"]["t"][0])
    m["t_hover"] = round(t_hover, 1)
    # 1 vibration: VIBE (m/s/s) and accelerometer clipping while flying
    v = L["VIBE"]
    va = (v["t"] >= t_air[0]) & (v["t"] <= t_air[-1])
    m["vibe_p95"] = round(max(float(np.percentile(v[a][va], 95))
                              for a in ("VibeX", "VibeY", "VibeZ")), 1)
    m["clips"] = int(v["Clip"][-1] - v["Clip"][0])
    # 2 oscillation: how far the roll and pitch rates stray from what was asked (deg/s)
    r = L["RATE"]
    w = (r["t"] >= h0) & (r["t"] <= h1)
    err = np.concatenate([r["R"][w] - r["RDes"][w], r["P"][w] - r["PDes"][w]])
    m["rate_err_rms"] = round(float(np.sqrt(np.mean(err ** 2))), 2)
    tt, x = r["t"][w], r["R"][w] - np.mean(r["R"][w])
    fs = 200.0
    tu = np.arange(tt[0], tt[-1], 1 / fs)
    xu = np.interp(tu, tt, x) * np.hanning(len(tu))
    spec = np.abs(np.fft.rfft(xu))
    fr = np.fft.rfftfreq(len(tu), 1 / fs)
    band = (fr > 1.0) & (fr < 40.0)
    m["roll_peak_hz"] = round(float(fr[band][np.argmax(spec[band])]), 1)
    # 3 motors: each output's share in the hover (outputs 1000-2000 us)
    o = L["RCOU"]
    w = (o["t"] >= h0) & (o["t"] <= h1)
    outs = np.array([np.mean(o[f"C{i}"][w]) - 1000 for i in range(1, 5)]) / 10
    m["motor_out_pct"] = [round(float(x), 1) for x in outs]
    dev = outs / outs.mean() - 1
    m["motor_dev_pct"] = [round(100 * float(x), 1) for x in dev]
    m["hover_out_pct"] = round(float(outs.mean()), 1)
    # 4 compass: field change between idle (armed, on the ground) and the hover
    g = L["MAG"]
    idle = (g["t"] >= t_arm) & (g["t"] <= t_arm + 1.5)
    hov = (g["t"] >= h0) & (g["t"] <= h1)
    b0 = np.array([np.mean(g[a][idle]) for a in ("MagX", "MagY", "MagZ")])
    b1 = np.array([np.mean(g[a][hov]) for a in ("MagX", "MagY", "MagZ")])
    b = L["BAT"]
    i_idle = float(np.mean(b["Curr"][(b["t"] >= t_arm) & (b["t"] <= t_arm + 1.5)]))
    i_hov = float(np.mean(b["Curr"][(b["t"] >= h0) & (b["t"] <= h1)]))
    m["mag_field_mG"] = round(float(np.linalg.norm(b0)), 0)
    m["mag_change_pct"] = round(100 * float(np.linalg.norm(b1 - b0) / np.linalg.norm(b0)), 1)
    m["mag_per_amp"] = round(float(np.linalg.norm(b1 - b0)) / max(0.1, i_hov - i_idle), 1)
    # 5 GPS: quality, and jumps the speed cannot explain
    p = L["GPS"]
    pa = (p["t"] >= t_air[0]) & (p["t"] <= t_air[-1])
    m["hdop_max"] = round(float(np.max(p["HDop"][pa])), 2)
    m["sats_min"] = int(np.min(p["NSats"][pa]))
    lat, lng = p["Lat"], p["Lng"]
    n = np.radians(lat - lat[0]) * 6378137.0
    e = np.radians(lng - lng[0]) * 6378137.0 * math.cos(math.radians(lat[0]))
    dt = np.diff(p["t"])
    gcrs = np.radians(p["GCrs"][1:])
    pred_n, pred_e = p["Spd"][1:] * np.cos(gcrs) * dt, p["Spd"][1:] * np.sin(gcrs) * dt
    jump = np.hypot(np.diff(n) - pred_n, np.diff(e) - pred_e)
    m["gps_jump_m"] = round(float(np.max(jump)), 1)
    # 6 battery: resistance from the voltage sag. Fit V = E - R I - k t to every armed
    # sample (idle on the ground, climb, hover, legs); k t is the slow fall of the charge.
    ba = (b["t"] >= t_air[0]) & (b["t"] <= t_air[-1])
    X = np.c_[np.ones(len(b["t"])), b["Curr"], b["t"] - b["t"][0]]
    coef = np.linalg.lstsq(X, b["Volt"], rcond=None)[0]
    m["pack_r_mohm"] = round(-1000 * float(coef[1]), 1)
    m["pack_r_ap_mohm"] = round(1000 * float(b["Res"][-1]), 1)     # ArduPilot's own estimate
    m["volt_min"] = round(float(np.min(b["Volt"][ba])), 2)
    m["volt_hover"] = round(float(np.mean(b["Volt"][(b["t"] >= h0) & (b["t"] <= h1)])), 2)
    m["amp_hover"] = round(i_hov, 2)
    # 7 barometer: does its altitude walk away from the GPS altitude?
    ga = p["Alt"] - p["Alt"][0]
    bal = np.interp(p["t"], ct["t"], ct["BAlt"])
    m["baro_gps_slope"] = round(lin_slope(p["t"][pa], (bal - ga)[pa]), 3)
    # 8 EKF health and the autopilot's own error list
    k = L["XKF4"]
    ka = (k["t"] >= t_air[0]) & (k["t"] <= t_air[-1])
    m["ekf_max"] = round(max(float(np.max(k[a][ka])) for a in ("SV", "SP", "SH", "SM")), 2)
    m["errors"] = sorted({ev[2] for ev in L.events if ev[1] == "ERR"})
    m["texts"] = [ev[2] for ev in L.events if ev[1] == "MSG" and any(
        w in ev[2] for w in ("Glitch", "glitch", "failsafe", "Failsafe", "Battery", "Vibration",
                             "Crash", "EKF", "yaw", "Yaw", "Potential", "Thrust"))][:8]
    m["modes"] = [ev[2] for ev in L.events if ev[1] == "MODE"]
    return m


# Normal ranges. Vibration, compass and GPS: ArduPilot's "Diagnosing problems using Logs";
# the rest from RD-2: its healthy flight (rate error, motor spread, baro) and Chapter 20
# (pack resistance 28.1 mOhm).
LIMITS = dict(vibe=30.0, vibe_bad=60.0, rate_err=5.0, motor_dev=7.0, mag=30.0, mag_bad=60.0,
              hdop=2.0, sats=12, jump=10.0, pack_r=2 * R_PACK * 1000, baro=0.05, ekf=0.8)


def diagnose(m):
    """Symptom -> test -> value -> normal -> diagnosis -> treatment, as a doctor writes it."""
    out = []

    def note(code, symptom, value, normal, diagnosis, treatment, ground=True):
        out.append(dict(code=code, symptom=symptom, value=value, normal=normal,
                        diagnosis=diagnosis, treatment=treatment, ground=ground))

    if not m["disarmed"] and m["alt_at_end"] > 2.0:
        note("brown-out", "the log stops in mid-air",
             f"last altitude {m['alt_at_end']} m, never disarmed", "ends on the ground, disarmed",
             "the flight controller lost power (or reset) in the air",
             "check the power module, the BEC and its connector, the battery plug; "
             "look at POWR.Vcc just before the end")
    if m["vibe_p95"] > LIMITS["vibe"] or m["clips"] > 0:
        bad = m["vibe_p95"] > LIMITS["vibe_bad"]
        note("vibration", "the IMU is shaken", f"VIBE {m['vibe_p95']} m/s/s, {m['clips']} clips",
             f"below {LIMITS['vibe']:.0f}, no clipping",
             "severe vibration" if bad else "high vibration",
             "check props for cracks and balance, motor bearings, the FC's mounting; "
             "re-fly and compare", ground=bad)
    if m["rate_err_rms"] > LIMITS["rate_err"]:
        note("oscillation", "the rates do not follow the commands",
             f"rate error {m['rate_err_rms']} deg/s rms, peak at {m['roll_peak_hz']} Hz",
             f"below {LIMITS['rate_err']} deg/s (RD-2's healthy flight)",
             "the attitude loops oscillate: gains too high (or a loose arm)",
             "lower ATC_RAT_RLL/PIT P and D by a third, check the arms, then AutoTune")
    worst = int(np.argmax(np.abs(m["motor_dev_pct"])))
    if abs(m["motor_dev_pct"][worst]) > LIMITS["motor_dev"]:
        note("weak motor", "one motor works harder than the others",
             f"output {worst + 1} at {m['motor_dev_pct'][worst]:+.1f} % of the average",
             f"within +/-{LIMITS['motor_dev']:.0f} %",
             f"motor {worst + 1}, its prop or its ESC gives too little thrust",
             f"swap prop {worst + 1}, motor-test it, feel the bearing, check the ESC; "
             "if two neighbours are high, check the centre of gravity instead")
    if m["mag_change_pct"] > LIMITS["mag"]:
        note("compass", "the compass field changes with the throttle",
             f"{m['mag_change_pct']} % of the field ({m['mag_per_amp']} mGauss/A)",
             f"below {LIMITS['mag']:.0f} %", "magnetic interference from the power wiring",
             "move the compass away from the power wires (GPS mast), twist the wires, "
             "run compass-motor calibration", ground=m["mag_change_pct"] > LIMITS["mag_bad"])
    if m["gps_jump_m"] > LIMITS["jump"] or m["hdop_max"] > LIMITS["hdop"] or \
            m["sats_min"] < LIMITS["sats"] or any("GPS: glitch" in x for x in m["errors"]):
        note("GPS glitch", "the GPS position jumps",
             f"jump {m['gps_jump_m']} m, HDop up to {m['hdop_max']}, {m['sats_min']} sats",
             "no jumps over 10 m, HDop below 2, 12+ sats",
             "a GPS glitch (multipath, interference or a bad fix)",
             "check the antenna's sky view and its distance from video and USB "
             "transmitters; read EKF's reaction (XKF4, ERR)", ground=False)
    if m["pack_r_mohm"] > LIMITS["pack_r"] or any("battery" in x for x in m["errors"]):
        note("worn pack", "the voltage sags under load",
             f"resistance {m['pack_r_mohm']} mOhm, lowest {m['volt_min']} V",
             f"about {R_PACK * 1000:.0f} mOhm for RD-2's pair",
             "a worn or damaged battery (high internal resistance)",
             "measure each cell's resistance, retire the pack, check the plug for heat")
    if abs(m["baro_gps_slope"]) > LIMITS["baro"]:
        note("baro drift", "the barometer and GPS altitudes walk apart",
             f"{m['baro_gps_slope']:+.3f} m/s", f"within +/-{LIMITS['baro']} m/s",
             "barometer drift (prop wash, sunlight, temperature)",
             "cover the baro with open-cell foam, shade it, check its temperature")
    if m["ekf_max"] > LIMITS["ekf"]:
        out.append(dict(code="EKF", symptom="the EKF distrusts a sensor",
                        value=f"variance ratio {m['ekf_max']}", normal="below 0.8",
                        diagnosis="see the sensor above", treatment="", ground=False))
    return out


def letters(n, seed=SEED):
    order = list(range(n))
    random.Random(seed).shuffle(order)
    return order


def read_all():
    order = letters(len(CASES))
    exams, series = [], {}
    for letter, idx in zip("ABCDEFGHI", order):
        c = CASES[idx]
        name = c["key"].replace(" ", "_").replace("-", "_")
        L = logread.read(LOGDIR / f"{name}.BIN")
        m = measure(L)
        found = diagnose(m)
        codes = [x["code"] for x in found if x["code"] != "EKF"]
        top = codes[0] if codes else "healthy"
        exams.append(dict(letter=letter, measured=m, findings=found, diagnosis=top,
                          all=codes, truth=c["key"], correct=top == c["key"]))
        series[letter] = keep_series(L, m)
        print(f"Log {letter}: {top:12s} (truth: {c['key']}) "
              + ("OK" if top == c["key"] else "WRONG") + f"  {codes}")
    return exams, series


def keep_series(L, m):
    """Small traces for the figure: 10 Hz, plus 3 s of RATE at full rate."""
    s = {}
    ct, v, b, o, g = L["CTUN"], L["VIBE"], L["BAT"], L["RCOU"], L["MAG"]
    s["ct_t"], s["alt"], s["balt"] = ct["t"], ct["Alt"], ct["BAlt"]
    s["vibe_t"] = v["t"]
    s["vibe"] = np.max(np.vstack([v["VibeX"], v["VibeY"], v["VibeZ"]]), axis=0)
    s["bat_t"], s["volt"], s["curr"] = b["t"], b["Volt"], b["Curr"]
    s["out_t"] = o["t"]
    s["outs"] = np.vstack([o[f"C{i}"] for i in range(1, 5)])
    s["mag_t"] = g["t"]
    s["mag"] = np.sqrt(g["MagX"] ** 2 + g["MagY"] ** 2 + g["MagZ"] ** 2)
    p = L["GPS"]
    s["gps_t"], s["gps_alt"] = p["t"], p["Alt"] - p["Alt"][0]
    lat = p["Lat"]
    s["gps_n"] = np.radians(lat - lat[0]) * 6378137.0
    r = L["RATE"]
    w = (r["t"] >= m["t_hover"] + 4) & (r["t"] <= m["t_hover"] + 7)
    s["rate_t"], s["rate_r"], s["rate_rdes"] = r["t"][w], r["R"][w], r["RDes"][w]
    return s


def main():
    RES.mkdir(exist_ok=True)
    marks = None if "--read" in sys.argv else fly_all()
    exams, series = read_all()
    flat = {f"{k}__{n}": a for k, d in series.items() for n, a in d.items()}
    np.savez_compressed(RES / "doctor_series.npz", **flat)
    score = sum(x["correct"] for x in exams)
    out = dict(limits=LIMITS, exams=exams, score=f"{score} of {len(exams)}")
    if marks:
        out["marks"] = marks
    elif (RES / "doctor.json").exists():
        out["marks"] = json.loads((RES / "doctor.json").read_text()).get("marks")
    (RES / "doctor.json").write_text(json.dumps(out, indent=1, default=float))
    print("score", out["score"])


if __name__ == "__main__":
    main()
