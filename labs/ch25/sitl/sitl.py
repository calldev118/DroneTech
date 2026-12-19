"""Run RD-2 in the two real autopilots' simulators with the same mission (Lab 25.1).

    ArduCopter 4.7 SITL  with Chapter 23's RD-2 frame file (mass, arm, inertia, thrust curve)
    PX4 v1.18 SIH        with SIH_* set to RD-2's numbers (mass, inertia, arm, thrust, motor lag)

Both start at the book's Delhi home, load RD-2's parameters from config/rd2_config.py (the
settings that make sense in a simulator), fly the same survey square and record what a ground
station sees: position, mode, battery, mission item and every status text. Faults are injected
the way the real systems allow it:

    rc       ArduPilot SIM_RC_FAIL 1 (receiver gives no pulses);
             PX4: the script stops sending MANUAL_CONTROL (PX4 SITL takes sticks over MAVLink)
    gcs      the drone is told to hold position (ArduPilot Guided, PX4 Hold), then the script
             stops sending its GCS HEARTBEAT (both): nobody is commanding the drone any more
    battery  ArduPilot MAV_CMD_BATTERY_RESET to a low percentage (the mAh counter jumps);
             PX4: SIM_BAT_MIN_PCT / SIM_BAT_DRAIN of its battery simulator
    gps      ArduPilot SIM_GPS1_ENABLE 0; PX4 MAV_CMD_INJECT_FAILURE (GPS off)
    fence    the fence radius is cut to 250 m in flight (the far corner is 283 m out)
    fence0   no injection: the 250 m fence is set before take-off

Each simulator runs at 5 times real time, under `nice`, in its own folder
(tools/sitl/run-ch25/ap or /px4), and only the process group it started is stopped.
"""
import math
import os
import struct
import subprocess
import sys
import time
from pathlib import Path

from pymavlink import mavutil

HERE = Path(__file__).resolve().parent
LAB = HERE.parent
ROOT = LAB.parents[1]
AP_DIR = ROOT / "tools" / "sitl" / "ardupilot"
PX4_BUILD = ROOT / "tools" / "sitl" / "PX4-Autopilot" / "build" / "px4_sitl_sih"
RUN = ROOT / "tools" / "sitl" / "run-ch25"
sys.path.insert(0, str(LAB / "config"))
sys.path.insert(0, str(ROOT / "labs" / "ch23" / "sitl"))
sys.path.insert(0, str(ROOT / "labs" / "ch20"))
import rd2_config as CFG                 # noqa: E402
import rd2model as RD                    # noqa: E402

HOME = (28.6129, 77.2295, 216.0)         # the book's Delhi home (Chapters 3, 22, 23)
SPEEDUP = 5
ALT = 30.0                               # survey height, m
SQUARE = [(200, 0), (200, 200), (0, 200)]    # corners, metres north and east of home
MAV = mavutil.mavlink

# RD-2 in PX4's SIH (src/modules/simulation/simulator_sih): thrust is linear in the motor
# command there, with SIH_T_MAX per rotor; first-order motor lag SIH_T_TAU; linear drag SIH_KDV
SIH_RD2 = dict(SIH_MASS=round(RD.MASS, 4), SIH_IXX=RD.IXX, SIH_IYY=RD.IYY, SIH_IZZ=RD.IZZ,
               SIH_T_MAX=9.94, SIH_Q_MAX=round(CFG.KM * 9.94, 4), SIH_L_ROLL=CFG.ARM_XY,
               SIH_L_PITCH=CFG.ARM_XY, SIH_T_TAU=0.0858, SIH_KDV=round(0.07 * RD.MASS, 3))
PX4_GEOMETRY = {k: v for k, v in CFG.DECISIONS[0][3].items() if k.startswith("CA_ROTOR")
                and k != "CA_ROTOR_COUNT"}


def ned(lat, lon, home=HOME):
    n = math.radians(lat - home[0]) * 6378137.0
    e = math.radians(lon - home[1]) * 6378137.0 * math.cos(math.radians(home[0]))
    return n, e


def offset(n, e, home=HOME):
    return (home[0] + math.degrees(n / 6378137.0),
            home[1] + math.degrees(e / (6378137.0 * math.cos(math.radians(home[0])))))


class Sim:
    """What both simulators share: a MAVLink link, a mission, a recorder."""
    name = "?"
    ardupilot = True

    def __init__(self, params=None):
        self.params = dict(params or {})
        self.proc = None
        self.m = None
        self.send_hb = True
        self.send_sticks = False
        self.trace = dict(t=[], n=[], e=[], alt=[], vn=[], ve=[], mode=[], seq=[], batt=[],
                          volt=[], curr=[], tn=[], te=[], tt=[])
        self.texts = []
        self.t_now = 0.0
        self.mode = "?"
        self.seq = 0
        self.batt = -1
        self.armed_seen = False
        self.param_seen, self.param_count = {}, None

    # ------------------------------------------------------------------ link helpers
    def heartbeat(self):
        self.m.mav.heartbeat_send(MAV.MAV_TYPE_GCS, MAV.MAV_AUTOPILOT_INVALID, 0, 0, 0)

    def interval(self, msg_id, hz):
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component,
                                     MAV.MAV_CMD_SET_MESSAGE_INTERVAL, 0, msg_id, 1e6 / hz,
                                     0, 0, 0, 0, 0)

    def command(self, cmd, *p):
        p = list(p) + [0] * (7 - len(p))
        self.m.mav.command_long_send(self.m.target_system, self.m.target_component, cmd, 0, *p)

    def wait_heartbeat(self, timeout=90):
        t0 = time.time()
        while time.time() - t0 < timeout:
            hb = self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=2)
            if hb and hb.type != MAV.MAV_TYPE_GCS and hb.autopilot != MAV.MAV_AUTOPILOT_INVALID:
                self.m.target_system, self.m.target_component = hb.get_srcSystem(), \
                    hb.get_srcComponent()
                return hb
        raise RuntimeError(f"{self.name}: no heartbeat")

    def mission(self):
        """MISSION_ITEM_INT list: take-off, the survey square, return home."""
        frame = MAV.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
        cmds = [(MAV.MAV_CMD_NAV_WAYPOINT, HOME[0], HOME[1], 0)] if self.ardupilot else []
        cmds.append((MAV.MAV_CMD_NAV_TAKEOFF, HOME[0], HOME[1], ALT))
        for n, e in SQUARE:
            lat, lon = offset(n, e)
            cmds.append((MAV.MAV_CMD_NAV_WAYPOINT, lat, lon, ALT))
        cmds.append((MAV.MAV_CMD_NAV_RETURN_TO_LAUNCH, None, None, 0))
        items = []
        for seq, (cmd, lat, lon, alt) in enumerate(cmds):
            x = 2**31 - 1 if lat is None else int(lat * 1e7)
            y = 2**31 - 1 if lon is None else int(lon * 1e7)
            fr = MAV.MAV_FRAME_MISSION if lat is None else frame
            items.append(self.m.mav.mission_item_int_encode(
                self.m.target_system, self.m.target_component, seq, fr, cmd, 0, 1,
                0, 0, 0, 0, x, y, alt, MAV.MAV_MISSION_TYPE_MISSION))
        return items

    def upload(self, items):
        self.m.mav.mission_count_send(self.m.target_system, self.m.target_component,
                                      len(items), MAV.MAV_MISSION_TYPE_MISSION)
        t0 = time.time()
        while time.time() - t0 < 30:
            msg = self.m.recv_match(type=["MISSION_REQUEST_INT", "MISSION_REQUEST",
                                          "MISSION_ACK"], blocking=True, timeout=5)
            if msg is None:
                continue
            if msg.get_type() == "MISSION_ACK":
                if msg.type != MAV.MAV_MISSION_ACCEPTED:
                    raise RuntimeError(f"mission rejected {msg.type}")
                return
            self.m.mav.send(items[msg.seq])
        raise RuntimeError("mission upload timed out")

    # ------------------------------------------------------------------ recording
    def pump(self, wall=0.05):
        """Read everything waiting for up to `wall` seconds; keep the GCS duties going."""
        t_end = time.time() + wall
        while True:
            now = time.time()
            if self.send_hb and now - getattr(self, "_last_hb", 0) > 1.0 / SPEEDUP * 2:
                self.heartbeat()
                self._last_hb = now
            if self.send_sticks and now - getattr(self, "_last_mc", 0) > 0.02:
                # sticks centred, throttle at mid (0..1000), as a joystick on the ground station
                self.m.mav.manual_control_send(self.m.target_system, 0, 0, 500, 0, 0)
                self._last_mc = now
            msg = self.m.recv_match(blocking=True, timeout=max(0.0, min(0.02, t_end - now)))
            if msg is not None:
                self.record(msg)
            if time.time() >= t_end:
                return

    def record(self, msg):
        k = msg.get_type()
        if msg.get_srcSystem() != self.m.target_system and k != "BAD_DATA":
            return
        if k == "GLOBAL_POSITION_INT":
            self.t_now = msg.time_boot_ms / 1000
            if msg.lat == 0 and msg.lon == 0:                # no position yet
                return
            n, e = ned(msg.lat / 1e7, msg.lon / 1e7)
            tr = self.trace
            tr["t"].append(self.t_now); tr["n"].append(n); tr["e"].append(e)
            tr["alt"].append(msg.relative_alt / 1000); tr["vn"].append(msg.vx / 100)
            tr["ve"].append(msg.vy / 100); tr["mode"].append(self.mode)
            tr["seq"].append(self.seq); tr["batt"].append(self.batt)
            tr["volt"].append(getattr(self, "volt", float("nan")))
            tr["curr"].append(getattr(self, "curr", float("nan")))
        elif k == "SIMSTATE":                              # ArduPilot SITL: the truth
            n, e = ned(msg.lat / 1e7, msg.lng / 1e7)
            self.trace["tt"].append(self.t_now); self.trace["tn"].append(n)
            self.trace["te"].append(e)
        elif k == "HEARTBEAT":
            self.mode = mavutil.mode_string_v10(msg)
            armed = bool(msg.base_mode & MAV.MAV_MODE_FLAG_SAFETY_ARMED)
            if armed:
                self.armed_seen = True
            self.armed = armed
        elif k == "MISSION_CURRENT":
            self.seq = msg.seq
        elif k == "SYS_STATUS":
            self.batt = msg.battery_remaining
            self.volt = msg.voltage_battery / 1000
            self.curr = msg.current_battery / 100
        elif k == "STATUSTEXT":
            self.texts.append((round(self.t_now, 2), msg.text.strip()))
        elif k == "PARAM_VALUE":
            v = msg.param_value
            if not self.ardupilot and msg.param_type == MAV.MAV_PARAM_TYPE_INT32:
                v = struct.unpack("<i", struct.pack("<f", v))[0]   # PX4 sends the int's bits
            self.param_seen[msg.param_id] = v
            self.param_count = msg.param_count

    def dump_params(self, timeout=60):
        """Read every parameter back, as a ground station does on connecting."""
        self.param_seen, self.param_count = {}, None
        self.m.mav.param_request_list_send(self.m.target_system, self.m.target_component)
        t0, last_n, t_last = time.time(), -1, time.time()
        while time.time() - t0 < timeout:
            self.pump(0.5)
            n = len(self.param_seen)
            if self.param_count and n >= self.param_count:
                break
            if n != last_n:
                last_n, t_last = n, time.time()
            elif time.time() - t_last > 4:                # some were lost: ask once more
                self.m.mav.param_request_list_send(self.m.target_system,
                                                   self.m.target_component)
                t_last = time.time()
        return dict(self.param_seen), self.param_count

    def landed(self):
        return self.armed_seen and not getattr(self, "armed", True)

    # ------------------------------------------------------------------ the flight
    def fly(self, scenario, t_limit=420.0, inject_after=5.0):
        """Fly the mission; inject the scenario's fault 5 s after the leg to corner 2 begins."""
        self.ready()
        self.upload(self.mission())
        self.start_mission()
        leg2 = 3 if self.ardupilot else 2
        t_leg, injected, t_inj = None, False, None
        t0 = time.time()
        while time.time() - t0 < t_limit / SPEEDUP * 1.6:
            self.pump(0.1)
            if self.landed():
                break
            if self.t_now > 0 and self.trace["t"] and self.trace["t"][-1] > t_limit:
                break
            if t_leg is None and self.seq >= leg2 and self.mode in ("AUTO", "MISSION"):
                t_leg = self.t_now
            if scenario and not injected and t_leg is not None and \
                    self.t_now >= t_leg + inject_after:
                injected, t_inj = True, self.t_now
                self.inject(scenario)
                self.texts.append((round(self.t_now, 2), f"*** lab: injected {scenario} ***"))
        return t_inj

    def stop(self):
        if self.proc is not None:
            try:
                os.killpg(self.proc.pid, 15)              # only the group we started
                self.proc.wait(timeout=20)
            except (ProcessLookupError, subprocess.TimeoutExpired):
                os.killpg(self.proc.pid, 9)
            self.proc = None


class ArduPilotSITL(Sim):
    name = "ArduPilot"
    ardupilot = True

    def start(self):
        import autotune_sitl as AT                         # Chapter 23's RD-2 frame file
        run = RUN / "ap"
        (run / "logs").mkdir(parents=True, exist_ok=True)
        for f in (run / "logs").glob("*.BIN"):
            f.unlink()
        (run / "rd2_sitl.json").write_text(__import__("json").dumps(AT.frame_json(), indent=1))
        p = dict(CFG.ap_params(sitl_only=True))
        p.update(SIM_BATT_VOLTAGE=16.8, LOG_DISARMED=0, BATT_MONITOR=4)
        p.update(self.params)
        (run / "rd2.parm").write_text("".join(f"{k} {v}\n" for k, v in p.items()))
        cmd = ["nice", "-n", "15", str(AP_DIR / "build" / "sitl" / "bin" / "arducopter"),
               "--model", "x:rd2_sitl.json", "--speedup", str(SPEEDUP), "-I0", "-w",
               "--defaults", f"{AP_DIR / 'Tools/autotest/default_params/copter.parm'},rd2.parm",
               "--home", f"{HOME[0]},{HOME[1]},{HOME[2]},0"]
        self.proc = subprocess.Popen(cmd, cwd=run, stdout=open(run / "sitl.log", "w"),
                                     stderr=subprocess.STDOUT, start_new_session=True)
        time.sleep(2)
        self.m = mavutil.mavlink_connection("tcp:127.0.0.1:5760", source_system=255)
        self.wait_heartbeat()
        for msg_id, hz in ((MAV.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 10),
                           (MAV.MAVLINK_MSG_ID_SIMSTATE, 10), (MAV.MAVLINK_MSG_ID_SYS_STATUS, 2),
                           (MAV.MAVLINK_MSG_ID_MISSION_CURRENT, 2)):
            self.interval(msg_id, hz)
        self.run = run

    def set_param(self, name, value):
        self.m.mav.param_set_send(self.m.target_system, self.m.target_component, name.encode(),
                                  float(value), MAV.MAV_PARAM_TYPE_REAL32)

    def get_param(self, name, timeout=5):
        self.m.mav.param_request_read_send(self.m.target_system, self.m.target_component,
                                           name.encode(), -1)
        t0 = time.time()
        while time.time() - t0 < timeout:
            msg = self.m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
            if msg is not None and msg.param_id == name:
                return msg.param_value
        return None

    def ready(self):
        t0 = time.time()
        while time.time() - t0 < 120:                      # GPS and EKF need a little time
            self.pump(0.5)
            if self.trace["t"] and "EKF3 IMU0 is using GPS" in " ".join(t for _, t in self.texts):
                break

    def start_mission(self):
        self.m.set_mode("GUIDED")
        self.arm()
        self.m.set_mode("AUTO")
        self.command(MAV.MAV_CMD_MISSION_START)

    def arm(self, timeout=120):
        t0 = time.time()
        while time.time() - t0 < timeout:
            self.command(MAV.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            self.pump(1.0)
            if getattr(self, "armed", False):
                return
        raise RuntimeError("ArduPilot would not arm: " + "; ".join(t for _, t in self.texts[-5:]))

    def inject(self, scenario):
        if scenario == "rc":
            self.set_param("SIM_RC_FAIL", 1)
        elif scenario == "gcs":
            self.m.set_mode("GUIDED")                      # hold here, waiting for the GCS
            self.pump(0.3)
            self.send_hb = False
        elif scenario.startswith("battery"):
            pct = int(scenario[7:] or 21)
            self.command(MAV.MAV_CMD_BATTERY_RESET, 1, pct)
        elif scenario == "gps":
            self.set_param("SIM_GPS1_ENABLE", 0)
        elif scenario == "fence":
            self.set_param("FENCE_RADIUS", 250)

    def log_file(self):
        logs = sorted((self.run / "logs").glob("*.BIN"), key=lambda f: f.stat().st_mtime)
        return logs[-1] if logs else None


class PX4SIH(Sim):
    name = "PX4"
    ardupilot = False

    def shell(self, line):
        self.proc.stdin.write((line + "\n").encode())
        self.proc.stdin.flush()

    def start(self):
        run = RUN / "px4"
        run.mkdir(parents=True, exist_ok=True)
        # parameters and dataman (stored mission and its progress) from the last run
        for f in ("parameters.bson", "parameters_backup.bson", "dataman"):
            (run / f).unlink(missing_ok=True)
        for f in (run / "log").rglob("*.ulg"):
            f.unlink()
        env = dict(os.environ, PX4_SIM_MODEL="sihsim_quadx", PX4_SIMULATOR="sihsim",
                   PX4_SIM_SPEED_FACTOR=str(SPEEDUP), PX4_HOME_LAT=str(HOME[0]),
                   PX4_HOME_LON=str(HOME[1]), PX4_HOME_ALT=str(HOME[2]))
        self.proc = subprocess.Popen(
            ["nice", "-n", "15", str(PX4_BUILD / "bin" / "px4"), str(PX4_BUILD / "etc"),
             "-s", "etc/init.d-posix/rcS", "-w", str(run)],
            stdin=subprocess.PIPE, stdout=open(run / "px4.log", "w"), stderr=subprocess.STDOUT,
            env=env, start_new_session=True)
        self.m = mavutil.mavlink_connection("udpin:0.0.0.0:14540", source_system=255)
        self.wait_heartbeat()
        time.sleep(1.0)
        # the pxh> console takes the same commands as QGC's MAVLink console
        p = dict(SIH_RD2)
        p.update(PX4_GEOMETRY)
        p.update(CFG.px4_params(sitl_only=True))
        p.update(SIM_BAT_DRAIN=1150, SIM_BAT_MIN_PCT=0, MPC_THR_HOVER=0.47)
        p.update(self.params)
        for k, v in p.items():
            self.shell(f"param set {k} {v}")
        time.sleep(1.0)
        for msg_id, hz in ((MAV.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 10),
                           (MAV.MAVLINK_MSG_ID_SYS_STATUS, 2),
                           (MAV.MAVLINK_MSG_ID_MISSION_CURRENT, 2)):
            self.interval(msg_id, hz)
        self.send_sticks = True
        self.run = run

    def get_param(self, name, timeout=5):
        self.m.mav.param_request_read_send(self.m.target_system, self.m.target_component,
                                           name.encode(), -1)
        t0 = time.time()
        while time.time() - t0 < timeout:
            msg = self.m.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
            if msg is not None and msg.param_id == name:
                if msg.param_type == MAV.MAV_PARAM_TYPE_INT32:      # PX4 sends int bits
                    return struct.unpack("<i", struct.pack("<f", msg.param_value))[0]
                return msg.param_value
        return None

    def ready(self):
        t0 = time.time()
        while time.time() - t0 < 60:
            self.pump(0.5)
            if self.trace["t"] and time.time() - t0 > 8:
                break

    def start_mission(self):
        self.m.set_mode("MISSION")
        self.pump(0.5)
        t0 = time.time()
        while time.time() - t0 < 120:
            self.command(MAV.MAV_CMD_COMPONENT_ARM_DISARM, 1)
            self.pump(1.0)
            if getattr(self, "armed", False):
                return
        raise RuntimeError("PX4 would not arm: " + "; ".join(t for _, t in self.texts[-5:]))

    def inject(self, scenario):
        if scenario == "rc":
            self.send_sticks = False
        elif scenario == "gcs":
            self.m.set_mode("LOITER")
            self.pump(0.3)
            self.send_hb = False
        elif scenario.startswith("battery"):
            pct = int(scenario[7:] or 21)
            # the simulator's charge drops at once to pct, then falls at RD-2's rate (19 min)
            self.shell("param set SIM_BAT_DRAIN 2")
            self.shell(f"param set SIM_BAT_MIN_PCT {pct}")
            self._bat_target, self._bat_t0 = pct, self.t_now
        elif scenario == "gps":
            self.command(MAV.MAV_CMD_INJECT_FAILURE, MAV.FAILURE_UNIT_SENSOR_GPS,
                         MAV.FAILURE_TYPE_OFF, 0)
        elif scenario == "fence":
            self.shell("param set GF_MAX_HOR_DIST 250")
        self._bat_slow = False

    def pump(self, wall=0.05):
        super().pump(wall)
        tgt = getattr(self, "_bat_target", None)
        # PX4 filters the voltage, so its estimate settles a little above the simulator's
        # floor: release the floor once the estimate is within 2 % or after 5 s
        if tgt is not None and (0 <= self.batt <= tgt + 2 or self.t_now > self._bat_t0 + 5):
            self.shell("param set SIM_BAT_DRAIN 1150")
            self.shell("param set SIM_BAT_MIN_PCT 0")
            self.texts.append((round(self.t_now, 2), f"*** lab: battery at {self.batt} %, "
                               "now draining at RD-2's rate ***"))
            self._bat_target = None

    def log_file(self):
        logs = sorted((self.run / "log").rglob("*.ulg"), key=lambda f: f.stat().st_mtime)
        return logs[-1] if logs else None
