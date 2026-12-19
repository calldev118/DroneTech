"""Lab 25.3: one reader for both autopilots' logs, an inventory, the events and a review page.

    tools/sitl/venv/bin/python labs/ch25/logs/logtool.py                  # every log of Lab 25.2
    tools/sitl/venv/bin/python labs/ch25/logs/logtool.py path/to/log.bin  # your own log

ArduPilot writes DataFlash logs (.BIN): self-describing binary records, each message type
announced once by an FMT record (name, length, field types, field names). PX4 writes ULog
(.ulg): a header, the format of every uORB topic it logs, then the topic data, plus text
messages and every parameter at the start. pymavlink's DFReader and pyulog read them.

For each log the tool reports
    inventory  size, duration, MB per minute, message types (topics) and the biggest ones
    events     mode changes, failsafe and error records, the autopilot's own messages
    review     the series a first log review looks at: height, roll and pitch (wanted and
               flown), vibration, battery voltage and current, the four motor outputs
and saves them to results/logs.json and results/log_<name>.npz (the figures read those).
"""
import json
import math
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
LAB = HERE.parent
ROOT = LAB.parents[1]
RES = LAB / "results"
LOGS = ROOT / "tools" / "sitl" / "run-ch25" / "logs"

# ArduCopter 4.7 flight-mode numbers (ArduCopter/mode.h) and PX4 nav_state names
AP_MODES = {0: "STABILIZE", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL",
            9: "LAND", 16: "POSHOLD", 17: "BRAKE", 21: "SMART_RTL"}
PX4_NAV = {0: "MANUAL", 1: "ALTCTL", 2: "POSCTL", 3: "MISSION", 4: "LOITER", 5: "RTL",
           10: "ACRO", 12: "DESCEND", 13: "TERMINATION", 14: "OFFBOARD", 15: "STAB",
           17: "TAKEOFF", 18: "LAND", 19: "FOLLOW", 20: "PRECLAND", 21: "ORBIT"}
# ArduPilot ERR records: subsystem numbers (AP_Logger/AP_Logger.h LogErrorSubsystem)
AP_ERR = {2: "RADIO", 5: "FAILSAFE_RADIO", 6: "FAILSAFE_BATT", 8: "FAILSAFE_GCS",
          9: "FAILSAFE_FENCE", 10: "FLIGHT_MODE", 11: "GPS", 12: "CRASH_CHECK", 16: "EKFCHECK",
          17: "FAILSAFE_EKFINAV", 18: "BARO", 19: "CPU", 20: "FAILSAFE_ADSB",
          21: "TERRAIN", 22: "NAVIGATION", 23: "FAILSAFE_TERRAIN", 24: "EKF_PRIMARY",
          25: "THRUST_LOSS_CHECK", 26: "FAILSAFE_SENSORS", 27: "FAILSAFE_LEAK",
          28: "PILOT_INPUT", 29: "FAILSAFE_VIBE", 30: "INTERNAL_ERROR", 31: "FAILSAFE_DEADRECKON"}


def euler(q0, q1, q2, q3):
    roll = np.degrees(np.arctan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2)))
    pitch = np.degrees(np.arcsin(np.clip(2 * (q0 * q2 - q3 * q1), -1, 1)))
    return roll, pitch


def read_bin(path):
    from pymavlink import DFReader
    log = DFReader.DFReader_binary(str(path), zero_time_base=True)
    data = defaultdict(lambda: defaultdict(list))
    counts, sizes = Counter(), Counter()
    texts, modes, errs, events = [], [], [], []
    keep = {"ATT": ("TimeUS", "DesRoll", "Roll", "DesPitch", "Pitch"),
            "CTUN": ("TimeUS", "Alt", "DAlt"),
            "VIBE": ("TimeUS", "IMU", "VibeX", "VibeY", "VibeZ", "Clip"),
            "BAT": ("TimeUS", "Inst", "Volt", "Curr", "CurrTot", "RemPct"),
            "RCOU": ("TimeUS", "C1", "C2", "C3", "C4"),
            "POS": ("TimeUS", "Lat", "Lng", "RelHomeAlt")}
    while True:
        m = log.recv_msg()
        if m is None:
            break
        t = m.get_type()
        counts[t] += 1
        if t in log.name_to_id:
            sizes[t] += log.formats[log.name_to_id[t]].len
        if t in keep:
            if t == "VIBE" and getattr(m, "IMU", 0) != 0:
                continue
            if t == "BAT" and getattr(m, "Inst", 0) != 0:
                continue
            for f in keep[t]:
                data[t][f].append(getattr(m, f, float("nan")))
        elif t == "MSG":
            texts.append((m.TimeUS / 1e6, m.Message))
        elif t == "MODE":
            modes.append((m.TimeUS / 1e6, AP_MODES.get(m.Mode, str(m.Mode))))
        elif t == "ERR":
            errs.append((m.TimeUS / 1e6, AP_ERR.get(m.Subsys, str(m.Subsys)), m.ECode))
        elif t == "EV":
            events.append((m.TimeUS / 1e6, m.Id))
    d = {k: {f: np.array(v, dtype=float) for f, v in fs.items()} for k, fs in data.items()}
    s = {}
    s["t_att"] = d["ATT"]["TimeUS"] / 1e6
    s["roll_des"], s["roll"] = d["ATT"]["DesRoll"], d["ATT"]["Roll"]
    s["pitch_des"], s["pitch"] = d["ATT"]["DesPitch"], d["ATT"]["Pitch"]
    s["t_alt"], s["alt"] = d["CTUN"]["TimeUS"] / 1e6, d["CTUN"]["Alt"]
    s["t_vib"] = d["VIBE"]["TimeUS"] / 1e6
    s["vib"] = np.vstack([d["VIBE"]["VibeX"], d["VIBE"]["VibeY"], d["VIBE"]["VibeZ"]]).T
    s["t_bat"], s["volt"], s["curr"] = d["BAT"]["TimeUS"] / 1e6, d["BAT"]["Volt"], \
        d["BAT"]["Curr"]
    s["t_out"] = d["RCOU"]["TimeUS"] / 1e6
    s["out"] = (np.vstack([d["RCOU"][f"C{i}"] for i in range(1, 5)]).T - 1000) / 1000
    inv = dict(types=len(counts), records=int(sum(counts.values())),
               top=[(k, int(sizes[k])) for k, _ in sizes.most_common(8)])
    return s, inv, dict(texts=texts, modes=modes, errors=errs, events=events)


def read_ulg(path):
    from pyulog import ULog
    u = ULog(str(path))
    t0 = u.start_timestamp

    def ds(name, inst=0):
        try:
            return u.get_dataset(name, inst).data
        except (IndexError, KeyError, ValueError):
            return None

    s = {}
    att, sp = ds("vehicle_attitude"), ds("vehicle_attitude_setpoint")
    s["t_att"] = (att["timestamp"] - t0) / 1e6
    s["roll"], s["pitch"] = euler(att["q[0]"], att["q[1]"], att["q[2]"], att["q[3]"])
    tsp = (sp["timestamp"] - t0) / 1e6
    rd, pd = euler(sp["q_d[0]"], sp["q_d[1]"], sp["q_d[2]"], sp["q_d[3]"])
    s["roll_des"], s["pitch_des"] = np.interp(s["t_att"], tsp, rd), np.interp(s["t_att"], tsp, pd)
    lp = ds("vehicle_local_position")
    s["t_alt"], s["alt"] = (lp["timestamp"] - t0) / 1e6, -lp["z"]
    imu = ds("vehicle_imu_status")
    s["t_vib"] = (imu["timestamp"] - t0) / 1e6
    vm = imu["accel_vibration_metric"]
    s["vib"] = np.vstack([vm, vm, vm]).T          # PX4 logs one accelerometer metric
    bat = ds("battery_status")
    s["t_bat"], s["volt"], s["curr"] = (bat["timestamp"] - t0) / 1e6, bat["voltage_v"], \
        bat["current_a"]
    mot = ds("actuator_motors")
    s["t_out"] = (mot["timestamp"] - t0) / 1e6
    s["out"] = np.vstack([mot[f"control[{i}]"] for i in range(4)]).T
    gt = ds("vehicle_local_position_groundtruth")       # SIH only: where the drone really was
    if gt is not None:
        s["t_gt"], s["gt_n"], s["gt_e"] = (gt["timestamp"] - t0) / 1e6, gt["x"], gt["y"]
        s["est_n"], s["est_e"] = np.interp(s["t_gt"], s["t_alt"], lp["x"]), \
            np.interp(s["t_gt"], s["t_alt"], lp["y"])
    texts = [((m.timestamp - t0) / 1e6, m.message.strip()) for m in u.logged_messages]
    vs = ds("vehicle_status")
    modes, last = [], None
    for t, n in zip((vs["timestamp"] - t0) / 1e6, vs["nav_state"]):
        if n != last:
            modes.append((float(t), PX4_NAV.get(int(n), str(int(n)))))
            last = n
    ff = ds("failsafe_flags")
    errs = []
    armed = np.flatnonzero(vs["arming_state"] == 2)        # flags raised at boot are not news
    t_arm = (vs["timestamp"][armed[0]] - t0) / 1e6 if len(armed) else np.inf
    t_disarm = (vs["timestamp"][armed[-1]] - t0) / 1e6 if len(armed) else -np.inf
    if ff is not None:
        tf = (ff["timestamp"] - t0) / 1e6
        for k, v in ff.items():
            if k == "timestamp" or v.dtype.kind not in "bui":
                continue
            on = np.flatnonzero(np.diff(np.concatenate([[0], (v > 0).astype(int)])) == 1)
            for i in on:
                if not t_arm <= tf[i] <= t_disarm:
                    continue
                if k.endswith(("_invalid", "_lost", "_low", "_violated", "_breached",
                               "_failure", "_fault", "_unhealthy", "_warning")) or "low_" in k:
                    errs.append((float(tf[i]), k, 1))
    sizes = Counter()
    for d in u.data_list:
        n = len(d.data["timestamp"])
        sizes[d.name] += n * sum(np.dtype(v.dtype).itemsize for v in d.data.values())
    inv = dict(types=len(set(d.name for d in u.data_list)),
               records=int(sum(len(d.data["timestamp"]) for d in u.data_list)),
               top=[(k, int(v)) for k, v in sizes.most_common(8)],
               params=len(u.initial_parameters))
    return s, inv, dict(texts=texts, modes=modes, errors=sorted(errs), events=[])


def analyse(path):
    path = Path(path)
    s, inv, ev = read_bin(path) if path.suffix.lower() == ".bin" else read_ulg(path)
    tmax = max(float(np.nanmax(v)) for k, v in s.items() if k.startswith("t_") and len(v))
    inv["mb"] = round(path.stat().st_size / 1e6, 2)
    inv["minutes"] = round(tmax / 60, 2)
    inv["mb_per_min"] = round(inv["mb"] / max(inv["minutes"], 1e-6), 2)
    flying = s["alt"] > 1.0
    m = np.interp(s["t_att"], s["t_alt"], flying.astype(float)) > 0.5
    rv = dict(
        roll_err_rms=float(np.sqrt(np.nanmean((s["roll"] - s["roll_des"])[m] ** 2))),
        pitch_err_rms=float(np.sqrt(np.nanmean((s["pitch"] - s["pitch_des"])[m] ** 2))),
        vib_max=float(np.nanmax(s["vib"])) if len(s["vib"]) else None,
        volt_min=float(np.nanmin(s["volt"])), curr_max=float(np.nanmax(s["curr"])),
        out_max=float(np.nanmax(s["out"])),
        out_spread=float(np.nanmean(np.nanmax(s["out"], 1) - np.nanmin(s["out"], 1))))
    return s, inv, ev, rv


def main():
    paths = [Path(a) for a in sys.argv[1:]] or sorted(LOGS.glob("*.*"))
    f = RES / "logs.json"
    res = json.loads(f.read_text()) if f.exists() else {}
    for p in paths:
        s, inv, ev, rv = analyse(p)
        name = p.stem
        res[name] = dict(inventory=inv, review=rv, modes=ev["modes"], errors=ev["errors"],
                         texts=ev["texts"][:80])
        np.savez_compressed(RES / f"log_{name}.npz", **{k: np.asarray(v) for k, v in s.items()})
        print(f"{name:16s} {inv['mb']:6.2f} MB, {inv['minutes']:5.2f} min, "
              f"{inv['mb_per_min']:5.2f} MB/min, {inv['types']:3d} types; modes "
              f"{[m[1] for m in ev['modes']]}; errors {[e[1] for e in ev['errors']][:6]}; "
              f"roll err {rv['roll_err_rms']:.2f} deg rms, vib max {rv['vib_max']}")
    f.write_text(json.dumps(res, indent=1, default=str))


if __name__ == "__main__":
    main()
