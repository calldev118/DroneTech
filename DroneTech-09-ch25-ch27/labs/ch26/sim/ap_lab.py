"""Lab 26.5 on ArduPilot: RD-2's Lua scripts in ArduCopter 4.7 SITL.

One flight at 5 x real time with three scripts loaded from tools/sitl/run-ch26/ap/scripts:
    rd2_tfmini.lua   a TFmini-S driver (RNGFND1, SERIAL5) beside ArduPilot's own C++ driver
                     for the same simulated sensor (RNGFND2, SERIAL4)
    rd2_qsurvey.lua  the Lua flight mode 101 "Quick survey", flown from an 8 m hover;
                     it ends in Brake (Loiter would follow the idle SITL throttle down)
    rd2_watch.lua    the stop-point and LiDAR watch; tested by flying out at 10 m/s with
                     the fence cut from 900 m to 470 m on the way (R146)

    tools/sitl/venv/bin/python labs/ch26/sim/ap_lab.py
Writes results/ap_lua.json and keeps the log as tools/sitl/run-ch26/logs/ap_lua.bin.
"""
import json
import shutil
import time

import sim26
from sim26 import S, MAV
from px4_lab import wait_until, RES, LOGS

PARAMS = dict(
    SCR_ENABLE=1, SCR_DEBUG_OPTS=8,                       # log each script's run time
    SERIAL5_PROTOCOL=28, SERIAL5_BAUD=115,                # Lua driver's port
    RNGFND1_TYPE=36, RNGFND1_ORIENT=25, RNGFND1_MIN=0.1, RNGFND1_MAX=12,
    SERIAL4_PROTOCOL=9, SERIAL4_BAUD=115,                 # ArduPilot's own driver
    RNGFND2_TYPE=20, RNGFND2_ORIENT=25, RNGFND2_MIN=0.1, RNGFND2_MAX=12,
    FENCE_RADIUS=900, WP_SPD=10)
SCRIPTS = ["rd2_tfmini.lua", "rd2_qsurvey.lua", "rd2_watch.lua"]


def has_text(sim, s):
    return any(s in t for _, t in sim.texts)


def lua():
    sim = sim26.APDev(speed=5, scripts=SCRIPTS, params=PARAMS)
    marks = {}
    try:
        sim.start()
        sim.ready()
        sim.m.set_mode("GUIDED")
        sim.arm()
        sim.command(MAV.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, 0, 0, 0, 8)
        wait_until(sim, lambda: sim.trace["alt"] and sim.trace["alt"][-1] > 7.6, 60)
        sim.pump(1)
        marks["qsrv_start"] = sim.t_now
        sim.m.set_mode(101)                               # the Lua mode, by number
        wait_until(sim, lambda: has_text(sim, "QSRV: done"), 120)
        marks["qsrv_done"] = sim.t_now
        sim.pump(1)
        # fly out at 10 m/s towards 600 m north, 30 m up
        sim.m.set_mode("GUIDED")
        lat, lon = S.offset(600.0, 0.0)
        sim.m.mav.set_position_target_global_int_send(
            0, sim.m.target_system, sim.m.target_component,
            MAV.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, 0b0000111111111000,
            int(lat * 1e7), int(lon * 1e7), 30.0, 0, 0, 0, 0, 0, 0, 0, 0)
        fence_on = False
        t0 = time.time()
        while time.time() - t0 < 150:
            sim.pump(0.1)
            n = sim.trace["n"][-1] if sim.trace["n"] else 0.0
            if not fence_on and n > 300:
                sim.set_param("FENCE_RADIUS", 470)
                fence_on = True
                marks["fence_on"] = sim.t_now
                sim.texts.append((round(sim.t_now, 2), "*** lab: fence 470 m ***"))
            if fence_on and sim.mode == "RTL" and n < max(sim.trace["n"]) - 30:
                break
        tr = sim.trace
        out = dict(marks=marks, texts=sim.texts, n_max=max(tr["n"]),
                   t=tr["t"], n=tr["n"], e=tr["e"], alt=tr["alt"], mode=tr["mode"])
    finally:
        sim.stop()
    LOGS.mkdir(parents=True, exist_ok=True)
    f = sim.log_file()
    if f is not None:
        shutil.copy(f, LOGS / "ap_lua.bin")
    out["log"] = str((LOGS / "ap_lua.bin").relative_to(S.ROOT))
    return out


if __name__ == "__main__":
    RES.mkdir(exist_ok=True)
    (RES / "ap_lua.json").write_text(json.dumps(lua(), indent=1, default=str))
    print("ap lua done")
