"""RD-3Q in ArduPlane 4.7.3 SITL (quadplane): start, fly, record. Used by Lab 37.4.

ArduPilot's quadplane model (SIM_QuadPlane.cpp) adds a multirotor frame (SIM_Frame.cpp) to
the plane model of Chapter 36 (SIM_Plane.cpp). One JSON file feeds both: the plane reads its
aerodynamic coefficients, the frame reads its motor positions, mass and inertia; each
ignores the other's keys. Three things found in the source decide how the file is filled:

* The aircraft's mass is 1.5 x the frame's "mass". So the file holds RD-3Q's mass / 1.5,
  and with the real mass the plane needs no shrunken wing: s, b and c are RD-3's own.
* The plane model still uses its moments directly as angular accelerations (no inertia),
  so every moment coefficient is divided by RD-3Q's inertia about that axis, as in Ch 36.
* A lift motor's thrust is (frame mass) g f(c) / hoverThrOut, f(c) = 0.35 c + 0.65 c^2,
  so full thrust over RD-3Q's weight is 1 / (1.5 hoverThrOut). The current drawn is
  refCurrent refVoltage / (frame mass g) amperes-volts per newton of thrust.

The cruise motor's full thrust is fixed at 28 N by the plane model; THR_MAX 45 % gives
12.6 N, RD-3's real thrust at about 11 m/s (17.3 N static, 10.3 N at 16 m/s, Ch 36).
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "labs" / "ch36"))
import sitl36 as P                                   # noqa: E402  Chapter 36's helper
import rd3q as Q                                     # noqa: E402

MAV, gcs, item = P.MAV, P.gcs, P.item
RUN = ROOT / "tools" / "sitl" / "run-ch37"
MODES = dict(P.MODES)
MODES.update({17: "QSTABILIZE", 18: "QHOVER", 19: "QLOITER", 20: "QLAND", 21: "QRTL",
              22: "QAUTOTUNE"})
MODE_ID = {v: k for k, v in MODES.items()}
EXTRA = ("s5", "s6", "s7", "s8", "amp", "volt", "mah", "climb")

TW_FULL = 2.35                     # Lab 37.2: four lift motors at full throttle, full pack
HOVER_THR_OUT = 1 / (1.5 * TW_FULL)                  # 0.284
P_HOVER = 424.0                    # W from the pack in hover (Lab 37.2)
THR_MAX = 45


def frame_json(cant_deg=0.0):
    """The one JSON file: RD-3Q's plane coefficients and its lift frame. cant_deg tilts each
    lift motor sideways (across its arm) so that its thrust adds to its own reaction torque:
    more yaw authority (Section 37.3)."""
    ch36 = json.loads((ROOT / "labs/ch36/results/rd3_sitl.json").read_text())
    sc = json.loads((ROOT / "labs/ch36/results/aero.json").read_text())["sitl_scale"]
    ix, iy, iz = Q.inertia()
    m = Q.mass()
    k_old = sc["k"]                                  # Ch 36 shrank s by k, b and c by sqrt(k)
    fl, fm, fn = (1 / ix) / sc["kl"], (1 / iy) / sc["km"], (1 / iz) / sc["kn"]
    rb, rc = math.sqrt(k_old), math.sqrt(k_old)      # old b'/b and c'/c, for the rate terms
    j = dict(ch36)
    j.update(s=Q.rd3.S, b=Q.rd3.B, c=Q.rd3.C, c_drag_p=round(Q.CD0_Q, 4))
    for key in ("c_l_b", "c_l_deltaa", "c_l_deltar"):
        j[key] = round(ch36[key] * fl, 4)
    for key in ("c_l_p", "c_l_r"):
        j[key] = round(ch36[key] * fl * rb, 4)
    for key in ("c_m_0", "c_m_a", "c_m_deltae"):
        j[key] = round(ch36[key] * fm, 4)
    j["c_m_q"] = round(ch36["c_m_q"] * fm * rc, 3)
    for key in ("c_n_b", "c_n_deltaa", "c_n_deltar"):
        j[key] = round(ch36[key] * fn, 5)
    for key in ("c_n_p", "c_n_r"):
        j[key] = round(ch36[key] * fn * rb, 4)
    m_frame = m / 1.5
    # yaw: the model's rotor torque is 0.05 x diagonal_size x thrust x command; RD-3Q's
    # 13 x 6.5 gives Q/T = 0.0166 m at the hover command c_h (f(c_h) = 1.5 hoverThrOut)
    fh = 1.5 * HOVER_THR_OUT
    c_h = (-0.35 + math.sqrt(0.35 ** 2 + 4 * 0.65 * fh)) / (2 * 0.65)
    diag = 0.0166 / (0.05 * c_h)
    pos = {1: (Q.D_ARM, Q.Y_BOOM), 2: (-Q.D_ARM, -Q.Y_BOOM),     # ArduPilot quad X order
           3: (Q.D_ARM, -Q.Y_BOOM), 4: (-Q.D_ARM, Q.Y_BOOM)}
    v_ref = 14.4
    j.update(mass=round(m_frame, 4), diagonal_size=round(diag, 3),
             hoverThrOut=round(HOVER_THR_OUT, 4), propExpo=0.65,
             refVoltage=v_ref, refCurrent=round(P_HOVER / (m * Q.G) * (m_frame * Q.G) / v_ref, 3),
             refSpd=15.0, refAngle=30.0, refAlt=216.0, refTempC=25.0,
             maxVoltage=16.8, battCapacityAh=13.5, refBatRes=round(Q.R_PACK + Q.R_PATH, 3),
             moment_inertia=[round(ix, 4), round(iy, 4), round(iz, 4)], num_motors=4.0,
             disc_area=round(4 * math.pi * Q.R_LIFT ** 2, 4), spin_min=0.15, spin_max=0.95,
             slew_max=0.0)
    spin = {1: 1, 2: 1, 3: -1, 4: -1}                  # CCW motors 1, 2; CW 3, 4 (quad X)
    d = math.radians(cant_deg)
    for i, (x, y) in pos.items():
        j[f"motor{i}_position"] = [round(x, 3), round(y, 3), 0.0]   # x fwd, y right (body)
        if cant_deg:
            r = math.hypot(x, y)
            j[f"motor{i}_vector"] = [round(-y / r * math.sin(d) * spin[i], 5),
                                     round(x / r * math.sin(d) * spin[i], 5),
                                     round(-math.cos(d), 5)]
    return j, dict(c_hover=round(c_h, 3), fl=round(fl, 3), fm=round(fm, 3), fn=round(fn, 3),
                   cant_deg=cant_deg)


PARAMS = dict(P.PARAMS)
for _k in ("TKOFF_THR_MINACC", "TKOFF_THR_DELAY", "TKOFF_THR_MAX", "SERVO7_FUNCTION",
           "RC7_OPTION"):
    PARAMS.pop(_k, None)
PARAMS.update(
    # RD-3Q (R239 onwards): heavier, so slower speeds move up (stall 10.5 m/s)
    AIRSPEED_MIN=14, AIRSPEED_STALL=10.5, THR_MAX=THR_MAX, TRIM_THROTTLE=15, ARSPD_USE=1,
    Q_ENABLE=1, Q_FRAME_CLASS=1, Q_FRAME_TYPE=1,
    SERVO5_FUNCTION=33, SERVO6_FUNCTION=34, SERVO7_FUNCTION=35, SERVO8_FUNCTION=36,
    Q_M_THST_HOVER=round(1 / TW_FULL, 3), Q_M_HOVER_LEARN=2, Q_M_THST_EXPO=0.65,
    Q_M_SPIN_MIN=0.15, Q_M_SPIN_MAX=0.95, Q_M_BAT_VOLT_MAX=16.8, Q_M_BAT_VOLT_MIN=12.4,
    # rate gains scaled from ArduPilot's SITL quadplane by inertia / (thrust x arm), Lab 37.4
    Q_A_RAT_RLL_P=0.43, Q_A_RAT_RLL_I=0.43, Q_A_RAT_RLL_D=0.004,
    Q_A_RAT_PIT_P=0.52, Q_A_RAT_PIT_I=0.52, Q_A_RAT_PIT_D=0.005,
    Q_A_RAT_YAW_P=0.8, Q_A_RAT_YAW_I=0.08, Q_A_ANG_RLL_P=4.5, Q_A_ANG_PIT_P=4.5,
    Q_ASSIST_SPEED=11, Q_TRANSITION_MS=5000, Q_TRANS_DECEL=2.0,
    Q_WP_SPD=5, Q_WP_SPD_UP=2.5, Q_WP_SPD_DN=1.5, Q_PILOT_SPD_UP=2.5, Q_PILOT_SPD_DN=1.5,
    Q_LAND_FINAL_ALT=6, Q_LAND_FINAL_SPD=0.5, Q_RTL_MODE=1, Q_WVANE_GAIN=1,
    SIM_BATT_VOLTAGE=16.8, SIM_BATT_CAP_AH=13.5, BATT_CAPACITY=13500,
    RTL_AUTOLAND=0, SIM_RATE_HZ=1200, BATT_MONITOR=4,
)


class QPlane(P.Plane):
    def __init__(self, name, params=None, speedup=6, instance=0, home=P.HOME, cant_deg=0.0):
        j, self.notes = frame_json(cant_deg)
        p = dict(PARAMS)
        p.update(params or {})
        super().__init__(name, frame="quadplane", params=None, speedup=speedup,
                         instance=instance, home=home, model=j)
        self.params = p
        self.rows2 = []
        self.s.update(dict.fromkeys(EXTRA, 0.0))

    def start(self):
        run = RUN / self.name
        (run / "logs").mkdir(parents=True, exist_ok=True)
        for f in (run / "logs").glob("*.BIN"):
            f.unlink()
        for f in run.glob("eeprom.bin"):
            f.unlink()
        (run / "rd3q.json").write_text(json.dumps(self.model, indent=1))
        (run / "rd3q.parm").write_text("".join(f"{k} {v}\n" for k, v in self.params.items()))
        defaults = f"{P.AP_DIR / 'Tools/autotest/default_params/quadplane.parm'},rd3q.parm"
        h = self.home
        cmd = ["nice", "-n", "15", str(P.AP_BIN), "--model", "quadplane:rd3q.json",
               "--speedup", str(self.speedup), "-I", str(self.inst), "-w",
               "--defaults", defaults, "--home", f"{h[0]},{h[1]},{h[2]},0"]
        self.proc = P.subprocess.Popen(cmd, cwd=run, stdout=open(run / "sitl.log", "w"),
                                       stderr=P.subprocess.STDOUT, start_new_session=True)
        self.run = run
        P.time.sleep(2.0)
        self.link = gcs.Link(f"tcp:127.0.0.1:{5760 + 10 * self.inst}")
        self.link.wait_vehicle(90)
        self.link.heartbeat = self._hb_guard(self.link.heartbeat)
        for msg, hz in (("ATTITUDE", 20), ("GLOBAL_POSITION_INT", 20), ("SIMSTATE", 20),
                        ("VFR_HUD", 20), ("NAV_CONTROLLER_OUTPUT", 10),
                        ("SERVO_OUTPUT_RAW", 10), ("MISSION_CURRENT", 2), ("SYS_STATUS", 5),
                        ("BATTERY_STATUS", 2)):
            gcs.set_interval(self.link, getattr(MAV, f"MAVLINK_MSG_ID_{msg}"), hz)
        return self

    def _take(self, m):
        k, s = m.get_type(), self.s
        if k == "SERVO_OUTPUT_RAW":
            s.update(s5=m.servo5_raw, s6=m.servo6_raw, s7=m.servo7_raw, s8=m.servo8_raw)
        elif k == "SYS_STATUS":
            s.update(amp=m.current_battery / 100, volt=m.voltage_battery / 1000)
        elif k == "BATTERY_STATUS":
            s.update(mah=m.current_consumed)
        elif k == "VFR_HUD":
            s.update(climb=m.climb)
        super()._take(m)
        if k == "ATTITUDE":
            self.rows2.append(tuple(s[c] for c in EXTRA))

    def table(self, t_from=None):
        a = np.array(self.rows, dtype=float)
        b = np.array(self.rows2, dtype=float)
        n = min(len(a), len(b))
        a, b = a[:n], b[:n]
        if t_from is not None:
            sel = a[:, 0] >= t_from
            a, b = a[sel], b[sel]
        T = {c: a[:, i] for i, c in enumerate(P.COLS)}
        T.update({c: b[:, i] for i, c in enumerate(EXTRA)})
        return T

    def mode(self, name):
        self.link.mav.set_mode_send(1, MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, MODE_ID[name])
        return self.run_until(lambda s: s["mode"] == MODE_ID[name], 10 * self.speedup)


if __name__ == "__main__":
    j, notes = frame_json()
    print(json.dumps(notes))
    print({k: j[k] for k in ("mass", "diagonal_size", "hoverThrOut", "refCurrent",
                             "moment_inertia", "c_l_p", "c_m_a", "c_m_q", "c_n_r", "c_drag_p")})
