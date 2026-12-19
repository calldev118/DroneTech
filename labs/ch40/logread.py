"""Read an ArduPilot DataFlash log (.BIN) into plain numpy arrays (Chapter 40).

    log = read("flight.BIN")
    log["ATT"]["Roll"], log["ATT"]["t"]      # every field of every message, t in seconds
    log.events                               # (t, "MODE"/"ERR"/"EV"/"MSG", text)

Uses pymavlink's DFReader (run with tools/sitl/venv). Only the message types in TYPES are
kept, which is all the log doctor needs; MSG, MODE, ERR and EV become one event list.
Mode numbers become names with Chapter 31's table; ERR codes become words with the table
below, taken from AP_Logger.h (ArduPilot 4.7.3, enum LogErrorSubsystem).
"""
from collections import defaultdict

import numpy as np
from pymavlink import DFReader

TYPES = ("ATT", "RATE", "VIBE", "MAG", "GPS", "BAT", "POWR", "CTUN", "RCOU", "IMU",
         "XKF4", "PIDR", "PIDP", "MOTB", "BARO", "ESC")
EVENTS = ("MSG", "MODE", "ERR", "EV")
SUBSYS = {1: "main", 2: "radio", 3: "compass", 5: "radio failsafe", 6: "battery failsafe",
          8: "GCS failsafe", 9: "fence", 10: "flight mode", 11: "GPS", 12: "crash check",
          16: "EKF check", 17: "EKF failsafe", 18: "baro", 19: "CPU", 24: "EKF primary",
          25: "thrust loss", 26: "sensor failsafe", 29: "vibration failsafe"}
MODES = {0: "STABILIZE", 2: "ALT_HOLD", 3: "AUTO", 4: "GUIDED", 5: "LOITER", 6: "RTL",
         9: "LAND", 17: "BRAKE"}


class Log(dict):
    def __init__(self):
        super().__init__()
        self.events = []
        self.t_end = 0.0


def err_text(subsys, code):
    name = SUBSYS.get(subsys, f"subsystem {subsys}")
    if subsys == 12:
        what = {1: "crash", 2: "loss of control"}.get(code, f"code {code}")
    elif subsys in (11, 18):
        what = {2: "glitch", 0: "cleared"}.get(code, f"code {code}")
    elif subsys == 16:
        what = {2: "bad variance", 0: "cleared"}.get(code, f"code {code}")
    else:
        what = {1: "occurred", 0: "resolved", 4: "unhealthy"}.get(code, f"code {code}")
    return f"ERR {name}: {what}"


def read(path, types=TYPES):
    rows = defaultdict(lambda: defaultdict(list))
    log = Log()
    f = DFReader.DFReader_binary(str(path), zero_time_base=True)
    want = set(types) | set(EVENTS)
    while True:
        m = f.recv_match(type=list(want))
        if m is None:
            break
        k = m.get_type()
        t = m.TimeUS * 1e-6 if hasattr(m, "TimeUS") else m._timestamp
        log.t_end = max(log.t_end, t)
        if k == "MSG":
            log.events.append((t, "MSG", m.Message))
        elif k == "MODE":
            log.events.append((t, "MODE", MODES.get(m.ModeNum, str(m.ModeNum))))
        elif k == "ERR":
            log.events.append((t, "ERR", err_text(m.Subsys, m.ECode)))
        elif k == "EV":
            log.events.append((t, "EV", f"event {m.Id}"))
        else:
            inst = getattr(m, "I", getattr(m, "Instance", getattr(m, "IMU", 0)))
            if inst not in (0, None) and k in ("IMU", "MAG", "BARO", "BAT", "VIBE", "XKF4",
                                               "GPS"):
                continue                       # first instance only
            r = rows[k]
            r["t"].append(t)
            for name in m.get_fieldnames():
                v = getattr(m, name)
                if isinstance(v, (int, float)):
                    r[name].append(v)
    for k, r in rows.items():
        log[k] = {n: np.asarray(v, dtype=float) for n, v in r.items()}
    return log


def window(series, t, t0, t1):
    """The samples of `series` between t0 and t1 seconds."""
    i = (t >= t0) & (t <= t1)
    return series[i]
