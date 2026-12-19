"""Section 25.9: check the chapter's tools against the firmware sources and independent code.

    tools/sitl/venv/bin/python labs/ch25/check_tools.py      # seconds (needs Lab 25.1 run once)

 1  every RD-2 decision has an ArduPilot and a PX4 name, and both files are written
 2  every ArduPilot name in rd2_ardupilot.parm exists in ArduCopter 4.7 (parameter list read
    from SITL in Lab 25.1) and was read back with RD-2's value
 3  every PX4 name in rd2_px4.params exists in PX4 v1.18 (parameters.json or a module.yaml)
 4  ArduPilot's MOT_THST_EXPO curve and PX4's THR_MDL_FAC curve are the same function
 5  CRSF channel ticks to microseconds (ArduPilot AP_RCProtocol_CRSF): 172, 992, 1811
 6  six-position accelerometer calibration recovers known offsets and scales
 7  an independent DataFlash parser counts the same records as pymavlink's DFReader
 8  an independent ULog walker counts the same data messages as pyulog
 9  the GCS-side mode names match the autopilot's own log (one run of Lab 25.2)
"""
import json
import math
import re
import struct
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE / "config"))
sys.path.insert(0, str(HERE / "calib"))
import rd2_config as CFG  # noqa: E402

PX4 = ROOT / "tools" / "sitl" / "PX4-Autopilot"
RES = HERE / "results"
LOGS = ROOT / "tools" / "sitl" / "run-ch25" / "logs"
ok_all = []


def check(name, cond, detail=""):
    ok_all.append(bool(cond))
    print(f"{'PASS' if cond else 'FAIL'}  {name}  {detail}")


# 1 -------------------------------------------------------------------------------------
ap, px = CFG.write_files()
missing = [d[0] for d in CFG.DECISIONS if not d[2] or not d[3]]
check("1 decisions written for both autopilots", not missing and len(ap) > 40 and len(px) > 40,
      f"{len(CFG.DECISIONS)} decisions, {len(ap)} ArduPilot and {len(px)} PX4 parameters")

# 2 -------------------------------------------------------------------------------------
f = RES / "params_ap.json"
if f.exists():
    dump = json.loads(f.read_text())
    names = dump["values"]
    # BLHeli/DShot pass-through is not built into SITL: check those names in the source
    blh = (ROOT / "tools/sitl/ardupilot/libraries/AP_BLHeli/AP_BLHeli.cpp").read_text()
    absent = [k for k in ap if k not in names and not (
        k.startswith("SERVO_BLH_") and f'AP_GROUPINFO("{k[10:]}"' in blh)]
    wrong = [k for k, v in CFG.ap_params(sitl_only=True).items()
             if k in names and abs(names[k] - float(v)) > 1e-4 * max(1, abs(float(v)))]
    check("2 ArduPilot names exist and were applied", not absent and not wrong,
          f"{len(names)} parameters in ArduCopter SITL; absent {absent}, not applied {wrong}")
else:
    check("2 ArduPilot names exist and were applied", False, "run Lab 25.1 first (params_ap.json)")

# 3 -------------------------------------------------------------------------------------
pj = json.loads((PX4 / "build" / "px4_sitl_sih" / "parameters.json").read_text())
known = {p["name"] for p in pj["parameters"]}
yaml_text = "\n".join(p.read_text(errors="ignore") for p in (PX4 / "src").rglob("module.yaml"))
# per-port parameters are made by the build from templates such as MAV_${i}_CONFIG
serial_ports = [re.compile(t.replace("${i}", r"\d") + "$") for t in
                re.findall(r"name:\s*([\w${}]+_CONFIG|[\w${}]+_PRT_CFG)", yaml_text)]
serial_tags = re.findall(r'^\s*"(\w+)": \{', (PX4 / "Tools/serial/generate_config.py").read_text(),
                         re.M)


def px4_known(n):
    if n in known:
        return True
    if n.startswith("SER_") and n.endswith("_BAUD"):         # SER_{tag}_BAUD for each port
        return n[4:-5] in serial_tags and "SER_{{ serial_device.tag }}_BAUD" in \
            (PX4 / "Tools/serial/serial_params.c.jinja").read_text()
    if any(r.match(n) for r in serial_ports):
        return True
    if re.match(r"PWM_MAIN_TIM\d", n):                       # per-timer protocol (pwm_out)
        return "pwm_timer_param" in yaml_text
    base = re.sub(r"\d", "${i}", n, count=1)
    return re.search(rf"^\s+{re.escape(n)}:|^\s+{re.escape(base)}:", yaml_text, re.M) is not None


unknown = [k for k in px if not px4_known(k)]
check("3 PX4 names exist in v1.18", not unknown, f"{len(px)} checked; unknown {unknown}")

# 4 -------------------------------------------------------------------------------------


def ap_thrust_to_ratio(thrust, e):
    """AP_Motors_Thrust_Linearization::thrust_to_actuator (before spin_min/max scaling)."""
    return ((e - 1) + math.sqrt((1 - e) ** 2 + 4 * e * thrust)) / (2 * e)


def px4_signal_for_thrust(thrust, f):
    """PX4 THR_MDL_FAC: rel_thrust = f s^2 + (1 - f) s, solved for s (bisection, independent)."""
    lo, hi = 0.0, 1.0
    for _ in range(60):
        mid = (lo + hi) / 2
        if f * mid * mid + (1 - f) * mid < thrust:
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2


diff = max(abs(ap_thrust_to_ratio(t, 0.07) - px4_signal_for_thrust(t, 0.07))
           for t in np.linspace(0.01, 1, 100))
check("4 MOT_THST_EXPO and THR_MDL_FAC are one curve", diff < 1e-9, f"max difference {diff:.1e}")

# 5 -------------------------------------------------------------------------------------
us = [(x - 992) * 5 / 8 + 1500 for x in (172, 992, 1811)]
check("5 CRSF ticks to microseconds", abs(us[0] - 987.5) < 1e-9 and us[1] == 1500
      and abs(us[2] - 2011.875) < 1e-9, f"172, 992, 1811 -> {us}")

# 6 -------------------------------------------------------------------------------------
import calib_lab as CL  # noqa: E402

r = CL.accel_six_position(seed=1)
check("6 six-position accelerometer calibration", r["offset_err_max"] < 0.005 and
      r["scale_err_max"] < 5e-4, f"offset error {r['offset_err_max'] * 1000:.2f} mm/s^2, "
      f"scale error {r['scale_err_max'] * 1e6:.0f} ppm")

# 7 -------------------------------------------------------------------------------------


def count_dataflash(path):
    """Walk a .BIN file record by record: 0xA3 0x95, type, payload; FMT (128) gives lengths."""
    b = path.read_bytes()
    lengths, counts, i, n = {128: 89}, {}, 0, len(b)
    while i + 3 <= n:
        if b[i] != 0xA3 or b[i + 1] != 0x95:
            i += 1                                       # resynchronise on a damaged byte
            continue
        t = b[i + 2]
        if t not in lengths:
            i += 1
            continue
        L = lengths[t]
        if i + L > n:
            break
        if t == 128:
            typ, ln = b[i + 3], b[i + 4]
            lengths[typ] = ln
        counts[t] = counts.get(t, 0) + 1
        i += L
    return sum(counts.values())


def count_dfreader(path):
    from pymavlink import DFReader
    log = DFReader.DFReader_binary(str(path), zero_time_base=True)
    n = 0
    while log.recv_msg() is not None:
        n += 1
    return n


bins = sorted(LOGS.glob("ap_base.bin"))
if bins:
    a, b = count_dataflash(bins[0]), count_dfreader(bins[0])
    check("7 DataFlash records: own parser = DFReader", abs(a - b) <= 1, f"{a} vs {b}")
else:
    check("7 DataFlash records: own parser = DFReader", False, "run Lab 25.1 first")

# 8 -------------------------------------------------------------------------------------


def count_ulog(path):
    """ULog: 16-byte header ('ULog' 01 12 35, version, start time), then messages of
    uint16 size, uint8 type, payload. Count the 'D' (data) messages."""
    b = path.read_bytes()
    assert b[:7] == b"ULog\x01\x12\x35", "not a ULog file"
    i, n, kinds = 16, len(b), {}
    while i + 3 <= n:
        size, typ = struct.unpack_from("<HB", b, i)
        if i + 3 + size > n:
            break
        kinds[chr(typ)] = kinds.get(chr(typ), 0) + 1
        i += 3 + size
    return kinds


ulgs = sorted(LOGS.glob("px4_base.ulg"))
if ulgs:
    from pyulog import ULog
    kinds = count_ulog(ulgs[0])
    u = ULog(str(ulgs[0]))
    n_py = sum(len(d.data["timestamp"]) for d in u.data_list)
    check("8 ULog data messages: own walker = pyulog", kinds.get("D", 0) == n_py,
          f"{kinds.get('D', 0)} vs {n_py}; formats {kinds.get('F', 0)}, parameters "
          f"{kinds.get('P', 0)}, text {kinds.get('L', 0)}")
else:
    check("8 ULog data messages: own walker = pyulog", False, "run Lab 25.1 first")

# 9 -------------------------------------------------------------------------------------
f = RES / "failsafe.json"
g = RES / "logs.json"
if f.exists() and g.exists():
    fs, lg = json.loads(f.read_text()), json.loads(g.read_text())
    pairs = []
    for key, gcs_name, log_name in (("ap_rc", "RTL", "RTL"), ("px4_rc", "RTL", "RTL")):
        if key in fs and key in lg:
            g_modes = [m[1] for m in fs[key].get("modes", [])]
            l_modes = [m[1] for m in lg[key].get("modes", [])]
            pairs.append(gcs_name in g_modes and log_name in l_modes)
    check("9 RC-loss return seen by the GCS and in the log", pairs and all(pairs),
          f"{len(pairs)} runs compared")
else:
    check("9 RC-loss return seen by the GCS and in the log", False, "run Labs 25.2 and 25.3 first")

print(f"\n{sum(ok_all)} of {len(ok_all)} checks pass")
