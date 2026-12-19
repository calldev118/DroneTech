"""RD-2's flight controller: sensors -> filters -> mode -> position -> attitude -> rate ->
mixer -> ESC duties (book Chapter 23). It plugs into Chapter 20's simulator:

    fc = FlightController(prm, sim_dt)        # called every simulation step (sensor rate)
    log = Sim(P, x0, dt=sim_dt).run(t_end, fc, setpoint)

The control loop runs at SCHED_LOOP_RATE (400 Hz) like ArduCopter: rate PIDs first (with the
demand computed in the previous cycle), then motors, then the flight mode, the position
controller and the attitude controller. The gyro is sampled and filtered at the simulation
rate. Attitude, velocity and position come from the true state: Chapter 22's estimator is
assumed perfect here (it is good to about 0.5 deg and 0.06 m/s).

Setpoint dictionaries (one per call, from the simulation's setpoint function):
  {'mode': 'acro',      'rates': (p, q, r) rad/s, 'throttle': 0..1, 'rate_only': bool}
  {'mode': 'stabilize', 'roll', 'pitch' (rad), 'yaw_rate' (rad/s), 'throttle': 0..1}
  {'mode': 'althold',   'roll', 'pitch', 'yaw_rate', 'climb' (m/s up)}
  {'mode': 'pos',       'pos': (n, e, d) m, 'yaw' (rad)}            Loiter/Guided-like
  {'mode': 'auto',      'wps': [(n, e, d), ...], 'yaw'}             waypoints, WP_RADIUS 2 m
  {'mode': 'att',       'yaw'}           level attitude + heading target, height held
"""
import math

import numpy as np

from . import params as PR
from .attitude import AttitudeControl
from .motors import Motors
from .position import PosControl, G
from .sensors import Gyro, GyroFilter, LowPass1
from rotlib import q_to_dcm, q_to_euler  # noqa: E402  (path set by attitude.py)


class FlightController:
    def __init__(self, prm=None, sim_dt=0.00125, P=None, vib=0.0, notch=None, seed=23,
                 log_every=1, v_rest=None):
        self.prm = dict(PR.AP_DEFAULTS, **(prm or {}))
        p = self.prm
        self.P = P or PR.MD.Params()
        self.dt = sim_dt                                    # Sim calls us every step
        self.loop_dt = 1.0 / p["SCHED_LOOP_RATE"]
        self.k_loop = max(1, int(round(self.loop_dt / sim_dt)))
        self.att = AttitudeControl(p, self.loop_dt)
        self.pos = PosControl(p, self.loop_dt, p["MOT_THST_HOVER"])
        r, spin = self.P.r, self.P.spin
        vmax = p["MOT_BAT_VOLT_MAX"]
        self.mot = Motors(r, spin, p["MOT_THST_EXPO"], p["MOT_SPIN_MIN"], p["MOT_SPIN_MAX"],
                          vmax if vmax > 0 else 16.8, p["MOT_BAT_VOLT_MIN"],
                          p["MOT_YAW_HEADROOM"], comp=vmax > 0)
        self.v_rest = self.P.v_ocv if v_rest is None else v_rest   # resting voltage estimate
        fs = 1.0 / sim_dt
        self.gyro = Gyro(sim_dt, PR.RD.W_HOVER, len(spin), vib=vib, seed=seed)
        self.gfilt = GyroFilter(fs, p["INS_GYRO_FILTER"], notch)
        self.acc_f = [LowPass1(1.0 / self.loop_dt, 20.0) for _ in range(3)]  # INS_ACCEL_FILTER
        self.thr_f = None                                    # throttle filter (AP_Motors)
        self.k = 0
        self.u = np.full(len(spin), PR.RD.U_HOVER)
        self.g_f = np.zeros(3)
        self.v_prev = None
        self.mix = p["ATC_THR_MIX_MAX"]
        self.wp_i = 0
        self.started = False
        self.log_every = log_every
        self.rows = []
        self.log = {}
        self.hover_learn = p.get("HOVER_LEARN", False)
        self.spool, self.thr_max, self.zero_t = "unlimited", 1.0, 0.0   # motor spool state

    # ---------------------------------------------------------------- helpers
    def _start(self, x, sp):
        q = x[6:10]
        self.att.reset(q)
        self.pos.reset(x[0:3], x[3:6])
        self.started = True
        self.v_prev = x[3:6].copy()

    def _throttle_filter(self, thr, cutoff):
        if cutoff <= 0 or self.thr_f is None:
            self.thr_f = thr
        else:
            a = self.loop_dt / (self.loop_dt + 1.0 / (2 * math.pi * cutoff))
            self.thr_f += a * (thr - self.thr_f)
        return self.thr_f

    def _boost(self, thr, q):
        cos_tilt = float(q_to_dcm(q)[2, 2])
        boost = 1.0 / max(cos_tilt, 0.1)
        return thr * boost * min(max(10.0 * cos_tilt, 0.0), 1.0)

    # ---------------------------------------------------------------- one call per sim step
    def __call__(self, t, x, sp):
        if not self.started:
            self._start(x, sp)
        om = x[13:]
        raw = self.gyro.read(x[10:13], om)
        self.raw = raw
        self.g_f = self.gfilt.apply(raw, om)
        if self.k % self.k_loop == 0:
            self.u = self._loop(t, x, sp, raw)
        self.k += 1
        return self.u

    def _loop(self, t, x, sp, raw):
        p = self.prm
        dt = self.loop_dt
        pos, vel, q = x[0:3], x[3:6], x[6:10]
        acc_ned = (vel - self.v_prev) / dt
        self.v_prev = vel.copy()
        acc_f = np.array([f.apply(a) for f, a in zip(self.acc_f, acc_ned)])
        g = self.g_f
        mode = sp.get("mode", "pos")
        # 1. rate controller (demand from the previous cycle) and motors
        lim = self.mot.limit
        flags = (lim["roll"], lim["pitch"], lim["yaw"]) if p.get("ANTIWINDUP", True) \
            else (False, False, False)
        out, ff = self.att.rate_controller(g, flags)
        self.mot.set_voltage(self.v_rest)
        thr_in = getattr(self, "_thr_cmd", self.pos.hover)
        cutoff = p.get("THR_FILT_HZ", 2.0) if mode in ("althold", "pos", "auto", "att") else 0.0
        thr = self._throttle_filter(thr_in, cutoff)
        thr_raw = getattr(self, "_thr_raw", thr)
        manual = mode in ("acro", "stabilize")
        airmode = p["AIRMODE"]
        if manual:
            # Copter::update_throttle_mix: MIN at zero stick without airmode, else MAN
            mix = p["ATC_THR_MIX_MIN"] if sp["throttle"] <= 0 and not airmode \
                else p["ATC_THR_MIX_MAN"]
            # set_throttle_zero_flag: zero stick for 0.4 s (and no airmode) = "shut down"
            self.zero_t = self.zero_t + dt if sp["throttle"] <= 0 and not airmode else 0.0
            if self.zero_t > 0.4 and self.spool == "unlimited":
                self.spool = "down"
            elif self.zero_t == 0.0:
                self.spool, self.thr_max = "unlimited", 1.0   # (spool-up time not modelled)
        else:
            mix = p["ATC_THR_MIX_MAX"]
        mix = sp.get("thr_mix", mix)
        if self.spool == "down":                    # throttle ceiling ramps to 0 over SPOOL_TIME
            self.thr_max -= dt / p["MOT_SPOOL_TIME"]
            if self.thr_max <= 0:
                self.spool, self.thr_max = "idle", 0.0
        thr = min(thr, self.thr_max)
        avg_max = max(thr_raw, thr_raw * (1 - mix) + self.pos.hover * mix)
        u = self.mot.mix(out[0] + ff[0], out[1] + ff[1], out[2] + ff[2], thr, avg_max)
        if self.spool == "idle":                    # GROUND_IDLE: motors at spin_min, no control
            u = np.full(len(u), p["MOT_SPIN_MIN"])
            self.att.reset(q)
        # 2. flight mode -> attitude target and throttle
        yaw_now = q_to_euler(q)[2]
        if mode == "acro":
            self.att.input_rate_bf(np.asarray(sp["rates"], float))
            self._thr_cmd = self._thr_raw = sp["throttle"]
            if sp.get("rate_only"):           # ACRO_OPTIONS "rate loop only": no angle loop
                self.att.rate_sp = self.att.w_t.copy()
                self.att.q_t = np.array(q, float)
        elif mode == "stabilize":
            self.att.input_euler_rp_yaw_rate(sp.get("roll", 0.0), sp.get("pitch", 0.0),
                                             sp.get("yaw_rate", 0.0))
            self._thr_raw = sp["throttle"]
            self._thr_cmd = self._boost(sp["throttle"], q)
        elif mode == "althold":
            self.att.input_euler_rp_yaw_rate(sp.get("roll", 0.0), sp.get("pitch", 0.0),
                                             sp.get("yaw_rate", 0.0))
            self.pos.input_vel_d(sp.get("climb", 0.0))
            thr = self.pos.update_d(pos, vel, acc_f[2], self.mot.limit["thr_low"],
                                    self.mot.limit["thr_high"])
            self._thr_raw = thr
            self._thr_cmd = self._boost(thr, q)
        elif mode == "att":                         # Guided attitude target + height hold
            self.att.input_thrust_vector_heading(np.array([0.0, 0.0, -G]), sp.get("yaw", 0.0))
            self.pos.input_vel_d(0.0)
            thr = self.pos.update_d(pos, vel, acc_f[2], self.mot.limit["thr_low"],
                                    self.mot.limit["thr_high"])
            self._thr_raw = thr
            self._thr_cmd = self._boost(thr, q)
        else:
            if mode == "auto":
                wps = sp["wps"]
                dest = np.asarray(wps[min(self.wp_i, len(wps) - 1)], float)
                if np.linalg.norm(self.pos.p_d - dest) < sp.get("wp_radius", 2.0) and \
                        self.wp_i < len(wps) - 1:
                    self.wp_i += 1
            else:
                dest = np.asarray(sp["pos"], float)
            self.pos.input_pos(dest)
            thrust_vec = self.pos.update_ne(pos, vel)
            self.att.input_thrust_vector_heading(thrust_vec, sp.get("yaw", 0.0))
            thr = self.pos.update_d(pos, vel, acc_f[2], self.mot.limit["thr_low"],
                                    self.mot.limit["thr_high"])
            self._thr_raw = thr
            self._thr_cmd = self._boost(thr, q)
        if self.hover_learn and mode in ("althold", "pos", "auto") and abs(vel[2]) < 0.5:
            self.pos.hover += (self.mot.throttle_out - self.pos.hover) * dt / (dt + 10.0)
        if not (mode == "acro" and sp.get("rate_only")):
            self.att.run(q, g)
        if (self.k // self.k_loop) % self.log_every == 0:
            pid = self.att.pid
            self.rows.append(np.concatenate([
                [t], self.att.rate_sp, g, raw, out, ff, [thr, self.mot.throttle_out],
                [pid[i].p for i in range(3)], [pid[i].integ for i in range(3)],
                [pid[i].d for i in range(3)], [pid[i].dmod for i in range(3)],
                [float(lim["roll"]), float(lim["yaw"]), float(lim["thr_high"])],
                q_to_euler(self.att.q_t), u, self.mot.thrust_out, self.pos.p_d,
                self.pos.v_target, self.pos.a_target, [self.pos.hover]]))
        return u

    def fc_log(self):
        a = np.array(self.rows)
        n = len(self.P.spin)
        cols = [("t", 1), ("rate_sp", 3), ("gyro", 3), ("gyro_raw", 3), ("out", 3), ("ff", 3),
                ("thr", 2), ("P", 3), ("I", 3), ("D", 3), ("dmod", 3), ("limit", 3),
                ("att_t", 3), ("act", n), ("thrust", n), ("pos_d", 3), ("vel_t", 3),
                ("acc_t", 3), ("hover", 1)]
        out, j = {}, 0
        for name, w in cols:
            out[name] = a[:, j] if w == 1 else a[:, j:j + w]
            j += w
        return out
