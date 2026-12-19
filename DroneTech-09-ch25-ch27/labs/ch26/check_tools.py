"""Section 26.9: check the chapter's code and numbers against the sources and each other.

    tools/sitl/venv/bin/python labs/ch26/check_tools.py      # seconds (needs the labs run once)

 1  the TFmini checksum of the manual-style example frame, by hand: 0x7A
 2  RD-2's parser = PX4's parser with Arm char rules, in all six test streams
 3  rd2_watch's size by PX4's layout rule (largest fields first, padded to 8) = the
    generated header = what `uorb top` reported live: 48 bytes
 4  our distance_sensor device_id, built from its fields by hand = the one in the log
 5  both modules and all five RD2_ parameters, with module.yaml's defaults, are in the build
 6  the stop-point formula, worked independently from the logged position and speed at the
    breach, = what rd2_watch logged; and it predicts the flown overshoot within 2 m
 7  ArduCopter's scheduler rates quoted in Section 26.2 = libraries' source table
 8  the Lua driver and ArduPilot's own C++ driver read the same simulated TFmini
 9  the Lua driver stays under SCR_VM_I_COUNT with 1,024 bytes waiting; the first version
    does not
10  every stage of ci.sh passed after a one-file change
"""
import json
import re
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
PX4 = ROOT / "tools/sitl/PX4-Autopilot"
AP = ROOT / "tools/sitl/ardupilot"
BUILD = ROOT / "tools/sitl/run-ch26/px4-build"
LOGS = ROOT / "tools/sitl/run-ch26/logs"
RES = HERE / "results"
ok_all = []


def check(name, cond, detail=""):
    ok_all.append(bool(cond))
    print(f"{'PASS' if cond else 'FAIL'}  {name}  {detail}")


def load(name):
    f = RES / name
    return json.loads(f.read_text()) if f.exists() else None


# 1 -------------------------------------------------------------------------------------
frame = [0x59, 0x59, 0x9A, 0x01, 0x2C, 0x01, 0x00, 0x00]
cs = sum(frame) & 0xFF
check("1 checksum of 59 59 9A 01 2C 01 00 00", cs == 0x7A,
      f"sum {sum(frame)} = 0x{sum(frame):X}, low byte 0x{cs:02X}; distance "
      f"{frame[2] | frame[3] << 8} cm, strength {frame[4] | frame[5] << 8}")

# 2 -------------------------------------------------------------------------------------
p = load("parser.json")
if p:
    rows = [r for r in p["unsigned"] if "case" in r]
    same = all(abs(r["rd2_good"] - r["px4_good"]) <= 0.01 * r["frames"] for r in rows)
    signed = [r for r in p["plain"] if r.get("case") == "clean"][0]
    check("2 RD-2 parser = PX4 parser (Arm char rules)", same and len(rows) == 6,
          f"{len(rows)} streams within 1 %; on x86 PX4's gets {signed['px4_good']} of "
          f"{signed['frames']} clean frames")
else:
    check("2 RD-2 parser = PX4 parser (Arm char rules)", False, "run tests/run_tests.py")

# 3 -------------------------------------------------------------------------------------
SIZES = {"uint64": 8, "int64": 8, "float64": 8, "uint32": 4, "int32": 4, "float32": 4,
         "uint16": 2, "int16": 2, "uint8": 1, "int8": 1, "bool": 1}
fields = []
for line in (HERE / "px4/msg/Rd2Watch.msg").read_text().splitlines():
    m = re.match(r"\s*(\w+)\s+(\w+)\s*(#.*)?$", line)
    if m and m.group(1) in SIZES:
        fields.append((m.group(2), SIZES[m.group(1)]))
data = sum(s for _, s in fields)                                 # 41
ordered = [n for n, _ in sorted(fields, key=lambda f: -f[1])]  # largest first
padded = -(-data // 8) * 8                                       # 48
hdr = (BUILD / "uORB/topics/rd2_watch.h").read_text()
body = hdr[hdr.index("struct rd2_watch_s {"):]
gen = re.findall(r"^\s*(?:uint\d+_t|int\d+_t|float|double|bool)\s+(\w+)(?:\[(\d+)\])?;", body,
                 re.M)
gen_names = [n for n, _ in gen if not n.startswith("_padding")]
pad = sum(int(k or 1) for n, k in gen if n.startswith("_padding"))
con = load("px4_console.json") or {}
top = re.sub(r"\x1b\[[0-9;]*[A-Za-z]", "", con.get("uorb top -1", ""))   # no colour codes
live = re.search(r"^rd2_watch\s+\d+\s+\d+\s+\d+\s+\d+\s+(\d+)", top, re.M)
live = int(live.group(1)) if live else None
check("3 rd2_watch size: rule = generated header = uorb top",
      gen_names[:len(ordered)] == ordered and data + pad == padded == live,
      f"{data} bytes of data + {pad} padding = {padded}; live {live}")

# 4 -------------------------------------------------------------------------------------
bus_type, bus, address, devtype = 5, 7, 0, 0x97          # SERIAL, our bus 7, TFMINI
dev_id = bus_type | bus << 3 | address << 8 | devtype << 16
an = load("analysis.json")
logged = an["lidar"].get("rd2_id") if an else None
check("4 device_id from its fields = the log", dev_id == logged,
      f"5 + 7x8 + 0x97x65536 = {dev_id}; log {logged}")

# 5 -------------------------------------------------------------------------------------
mods = (BUILD / "config_module_list.txt").read_text()
params = {q["name"]: q for q in json.loads((BUILD / "parameters.json").read_text())["parameters"]}
yaml = (HERE / "px4/src/rd2_watch/module.yaml").read_text()
want = dict(re.findall(r"^\s{8}(RD2_\w+):\n(?:\s{12}.*\n)*?\s{12}default:\s*([\d.]+)", yaml,
                      re.M))
got = {k: params[k].get("default") for k in want if k in params}
check("5 modules and RD2_ parameters in the build",
      "rd2_tfmini" in mods and "rd2_watch" in mods and len(want) == 5 and
      all(abs(float(got[k]) - float(v)) < 1e-6 for k, v in want.items() if k in got) and
      len(got) == 5, f"{len(got)} of {len(want)}: {got}")

# 6 -------------------------------------------------------------------------------------
if an:
    runs = an["stop"]["runs"]
    errs = []
    for r in runs:
        v = r["v_breach"]
        own = 470.0 + v * 0.5 + v * v / 5.0              # tau 0.5 s, a 2.5 m/s^2 (2a = 5)
        errs.append((abs(own - r["watch_stop"]), abs(r["predicted"] - r["overshoot"])))
    check("6 stop point: own sum = rd2_watch; prediction within 2 m",
          all(a < 1.5 and b < 2.0 for a, b in errs),
          "; ".join(f"{r['v_set']} m/s: {a:.2f}, {b:.1f} m" for r, (a, b) in zip(runs, errs)))
else:
    check("6 stop point", False, "run sim/analyse.py")

# 7 -------------------------------------------------------------------------------------
BOOK_RATES = {"rc_loop": 250, "throttle_loop": 50, "fence_check": 25, "read_rangefinder": 20,
              "update_batt_compass": 10, "run_nav_updates": 50, "three_hz_loop": 3,
              "one_hz_loop": 1, "ekf_check": 10}
src = (AP / "ArduCopter/Copter.cpp").read_text()
rates = {m.group(1): int(m.group(2)) for m in
         re.finditer(r"SCHED_TASK\((\w+),\s*(\d+),\s*\d+,\s*\d+\)", src)}
check("7 ArduCopter scheduler rates as quoted",
      all(rates.get(k) == v for k, v in BOOK_RATES.items()), f"{len(BOOK_RATES)} rates match")
i = src.index("const AP_Scheduler::Task Copter::scheduler_tasks[]")
fast, n, budget, cond = 0, 0, 0.0, []           # the table as built for a multicopter
for ln in (x.strip() for x in src[i:src.index("\n};", i)].split("\n")):
    if ln.startswith("#if"):
        cond.append(ln)
    elif ln.startswith("#endif"):
        cond.pop()
    elif any("HELI" in c for c in cond):
        continue
    elif ln.startswith("FAST_TASK"):
        fast += 1
    elif ln.startswith("SCHED_TASK"):
        a = [x.strip() for x in ln[ln.index("(") + 1:ln.rindex(")")].split(",")]
        budget += (400 if a[-3] == "LOOP_RATE" else float(a[-3])) * int(a[-2])
        n += 1
check("7 scheduler: 13 fast tasks, 51 tasks, 733,925 us/s at 400 Hz (Section 26.2)",
      (fast, n, budget) == (13, 51, 733925.0), f"{fast} fast, {n} tasks, {budget:,.0f} us/s")

# 8 -------------------------------------------------------------------------------------
if an:
    rf = an["ap"]["rangefinders"]
    check("8 Lua driver = ArduPilot C++ driver on the same sensor",
          rf["pairs"] > 1000 and abs(rf["mean_diff"]) < 0.01 and
          rf["within_1cm"] > 0.9 * rf["pairs"],
          f"{rf['pairs']} pairs, mean {rf['mean_diff'] * 100:+.2f} cm, "
          f"{rf['within_1cm']} within 1 cm")
else:
    check("8 Lua driver = C++ driver", False, "run sim/ap_lab.py and sim/analyse.py")

# 9 -------------------------------------------------------------------------------------
if p and "lua" in p:
    a, b = p["lua"].get("backlog driver", {}), p["lua"].get("backlog first version", {})
    check("9 Lua driver within SCR_VM_I_COUNT 10,000",
          a.get("survived") and a.get("instructions", 1e9) < 2500 and not b.get("survived", True),
          f"driver {a.get('instructions')} instructions; first version stopped at "
          f"{b.get('instructions')}")
else:
    check("9 Lua instruction budget", False, "run tests/run_tests.py")

# 10 ------------------------------------------------------------------------------------
ci = load("ci_after_edit.json")
check("10 CI after a one-file change", ci and all(s["result"] == "pass" for s in ci),
      ", ".join(f"{s['stage']} {s['seconds']:.1f} s" for s in ci) if ci else "run ci/ci.sh")

print(f"\n{sum(ok_all)} of {len(ok_all)} checks pass")
sys.exit(0 if all(ok_all) else 1)
