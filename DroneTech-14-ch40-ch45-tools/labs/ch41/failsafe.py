"""Lab 41.3: RD-2's failsafe logic as a state machine, checked in every order of events.

Part 1 (model). ArduCopter 4.7.3's failsafe decisions, copied into Python from the
source (events.cpp: radio, GCS and battery failsafes and their exceptions; ekf_check.cpp:
the EKF failsafe; fence.cpp: the fence breach; AP_BattMonitor.cpp: battery failsafe
priorities; mode.h: which modes need a position or are landing), with RD-2's parameters
(labs/ch25/config/rd2_ardupilot.parm and the design log: FS_THR_ENABLE 1, FS_GCS_ENABLE 1,
BATT_FS_LOW_ACT 3 (R211), BATT_FS_CRT_ACT 1, FS_EKF_ACTION 1, FENCE_ACTION 1).
Starting from each flight mode, the model applies every ordering of up to four of six
events (radio lost, GCS lost, battery low, battery critical, position lost, fence
breach) and checks four safety properties after every step:
    P1  a landing is not turned into a climb-away by a link or battery event;
    P2  the drone is never in a mode that needs a position it does not have;
    P3  once the battery is critical the drone keeps landing;
    P4  after the radio is lost the drone is never left in a mode that needs a pilot.
Run for FS_OPTIONS 18 (RD-2 today: R144) and 26 (18 + 8, "continue if landing").

Part 2 (SITL). The model's findings flown in ArduCopter SITL:
    L18  a pilot landing 60 m from home, radio lost at 12 m, FS_OPTIONS 18;
    L26  the same with FS_OPTIONS 26;
    BF   battery critical (BATT_CRT_MAH raised past what is left), so it lands where it
         is; then the fence is shrunk inside the drone's position (a breach).

    nice -n 15 tools/sitl/venv/bin/python labs/ch41/failsafe.py           # both parts
    tools/sitl/venv/bin/python labs/ch41/failsafe.py --model              # part 1 only

Writes results/failsafe.json and results/failsafe_series.npz.
"""
import itertools
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RES = HERE / "results"
SERIES = {}                                   # SITL runs: time, height, distance, mode

NEEDS_POS = {"LOITER", "AUTO", "GUIDED", "RTL", "SMART_RTL"}     # requires_position()
AUTOPILOT = {"AUTO", "GUIDED", "RTL", "SMART_RTL", "LAND"}        # is_autopilot()
PILOT = {"STABILIZE", "ALT_HOLD", "LOITER"}                       # flown with the sticks
MODES = ["STABILIZE", "ALT_HOLD", "LOITER", "AUTO", "GUIDED", "RTL", "SMART_RTL", "LAND"]
EVENTS = ["RC_LOST", "GCS_LOST", "BATT_LOW", "BATT_CRIT", "POS_LOST", "FENCE"]
# Copter::_failsafe_priorities (Copter.h): a lower index wins
PRIORITY = ["TERMINATE", "LAND", "RTL", "SMARTRTL_LAND", "SMARTRTL", "NONE"]
# FS_OPTIONS bits (Copter.h, enum FailsafeOption)
RC_CONT_AUTO, GCS_CONT_AUTO, RC_CONT_GUIDED, CONT_LANDING, GCS_CONT_PILOT = 1, 2, 4, 8, 16
RD2 = dict(FS_THR_ENABLE="RTL", FS_GCS_ENABLE="RTL", BATT_FS_LOW_ACT="SMARTRTL",
           BATT_FS_CRT_ACT="LAND", FS_EKF_ACTION="LAND", FENCE_ACTION="RTL_AND_LAND")


class Drone:
    """The part of the autopilot that decides what to do when something fails."""

    def __init__(self, mode, fs_options):
        self.mode, self.opt = mode, fs_options
        self.pos_ok, self.rc_ok, self.gcs_ok = True, True, True
        self.batt_prio = len(PRIORITY)            # no battery failsafe yet (INT8_MAX)
        self.log = [mode]

    def opt_set(self, bit):
        return bool(self.opt & bit)

    def landing(self):
        return self.mode == "LAND"

    def batt_land(self):                          # battery.has_failsafed() and prio <= LAND
        return self.batt_prio <= PRIORITY.index("LAND")

    # ------------------------------------------------ set_mode and its fall-backs
    def set_mode(self, m):
        if m in NEEDS_POS and not self.pos_ok:
            return False                          # the mode refuses to start
        self.mode = m
        return True

    def do_action(self, action):                  # Copter::do_failsafe_action
        if action == "NONE":
            return
        if action == "LAND":
            self.set_mode("LAND")
        elif action == "RTL":
            self.set_mode("RTL") or self.set_mode("LAND")
        elif action == "SMARTRTL":                # SmartRTL, else RTL, else Land
            self.set_mode("SMART_RTL") or self.set_mode("RTL") or self.set_mode("LAND")
        elif action == "SMARTRTL_LAND":
            self.set_mode("SMART_RTL") or self.set_mode("LAND")

    # ------------------------------------------------ the events
    def rc_lost(self):                            # failsafe_radio_on_event()
        self.rc_ok = False
        act = RD2["FS_THR_ENABLE"]
        if self.landing() and self.batt_land():
            act = "LAND"                          # "Radio + Battery", continue landing
        elif self.landing() and self.opt_set(CONT_LANDING):
            act = "LAND"
        elif self.mode == "AUTO" and self.opt_set(RC_CONT_AUTO):
            act = "NONE"
        elif self.mode == "GUIDED" and self.opt_set(RC_CONT_GUIDED):
            act = "NONE"
        self.do_action(act)

    def gcs_lost(self):                           # failsafe_gcs_on_event()
        self.gcs_ok = False
        act = RD2["FS_GCS_ENABLE"]
        if self.landing() and self.batt_land():
            act = "LAND"
        elif self.landing() and self.opt_set(CONT_LANDING):
            act = "LAND"
        elif self.mode == "AUTO" and self.opt_set(GCS_CONT_AUTO):
            act = "NONE"
        elif self.opt_set(GCS_CONT_PILOT) and self.mode not in AUTOPILOT:
            act = "NONE"
        self.do_action(act)

    def battery(self, level):                     # AP_BattMonitor + handle_battery_failsafe
        act = RD2["BATT_FS_LOW_ACT" if level == "low" else "BATT_FS_CRT_ACT"]
        prio = PRIORITY.index(act)
        if prio > self.batt_prio:
            return                                # a stronger battery action already ran
        self.batt_prio = prio
        if self.landing() and self.opt_set(CONT_LANDING) and act != "NONE":
            act = "LAND"
        self.do_action(act)

    def pos_lost(self):                           # failsafe_ekf_event(), FS_EKF_ACTION 1
        self.pos_ok = False
        if self.landing() or self.mode not in NEEDS_POS:
            return                                # lands without GPS / mode needs none
        self.set_mode("LAND")

    def fence(self):                              # fence_check(), FENCE_ACTION 1
        self.set_mode("RTL") or self.set_mode("LAND")

    def apply(self, ev):
        {"RC_LOST": self.rc_lost, "GCS_LOST": self.gcs_lost,
         "BATT_LOW": lambda: self.battery("low"), "BATT_CRIT": lambda: self.battery("crit"),
         "POS_LOST": self.pos_lost, "FENCE": self.fence}[ev]()
        self.log.append(self.mode)


def possible(seq):
    """Orders that can happen: critical comes after low; no fence check without a
    position (the circle and polygon fences need one)."""
    if "BATT_CRIT" in seq and ("BATT_LOW" not in seq or
                               seq.index("BATT_CRIT") < seq.index("BATT_LOW")):
        return False
    if "FENCE" in seq and "POS_LOST" in seq and seq.index("POS_LOST") < seq.index("FENCE"):
        return False
    return True


def holds(d):
    """P2 to P4 in the drone's present state (P1 is about a step, set by the caller)."""
    return dict(P1=True, P2=not (d.mode in NEEDS_POS and not d.pos_ok),
                P3=not (d.batt_land() and d.mode != "LAND"),
                P4=not (not d.rc_ok and d.mode in PILOT))


def explore(fs_options, depth=4):
    """Every possible order of up to `depth` events from every mode. A violation is kept
    as the step that caused it: (mode before, event, mode after), with the number of
    sequences in which it happens."""
    viol = {p: {} for p in ("P1", "P2", "P3", "P4")}
    n = 0
    for mode in MODES:
        for k in range(1, depth + 1):
            for seq in itertools.permutations(EVENTS, k):
                if not possible(seq):
                    continue
                n += 1
                d = Drone(mode, fs_options)
                bad = set()
                for ev in seq:
                    before, ok = d.mode, holds(d)
                    d.apply(ev)
                    now = holds(d)
                    now["P1"] = not (before == "LAND" and d.mode != "LAND" and ev != "FENCE")
                    step = f"{before} + {ev} -> {d.mode}"
                    for prop in now:                  # only the step that breaks it
                        if ok[prop] and not now[prop]:
                            bad.add((prop, step))
                for p, step in bad:
                    viol[p][step] = viol[p].get(step, 0) + 1
    return n, viol


# ---------------------------------------------------------------- part 2: SITL
def fly(name, params, plan):
    sys.path.insert(0, str(HERE))
    import fly41
    f = fly41.Flight(name, params=params, fast_log=False)
    try:
        f.start()
        f.ready()
        out = plan(f, fly41)
    finally:
        f.stop()
    return out


def land_rc(f, fly41):
    f.takeoff(20.0)
    f.goto_wait(60.0, 0.0, 20.0)
    f.run_for(3.0)
    f.mode("LAND")                                # the pilot lands at the far end
    f.run_until(lambda s: -s["ed"] < 12.0, 60)
    t0 = f.s["t"]
    f.set(SIM_RC_FAIL=1)                          # radio lost (receiver: no pulses)
    f.run_until(lambda s: not s["armed"], 150)
    T = f.table(t0 - 20.0)
    SERIES[f.name] = np.column_stack([T["t"] - t0, -T["ed"], np.hypot(T["n"], T["e"]),
                                      T["mode"]])
    T = f.table(t0)
    modes = []
    for m in T["mode"]:
        name = fly41.MODES.get(int(m), str(int(m)))
        if not modes or modes[-1] != name:
            modes.append(name)
    return dict(modes=modes, h_at_loss=round(float(-T["ed"][0]), 1),
                max_h_after=round(float(max(-T["ed"])), 1),
                touchdown_from_home=round(math.hypot(f.s["n"], f.s["e"]), 1),
                time_to_disarm=round(f.s["t"] - t0, 1),
                texts=[f"{t} s {x}" for t, x in f.texts_after(t0)[:6]])


def batt_fence(f, fly41):
    f.takeoff(20.0)
    f.goto_wait(100.0, 0.0, 20.0)
    f.run_for(3.0)
    t0 = f.s["t"]
    f.set(BATT_CRT_MAH=8300)                      # critical now: lands where it is
    f.run_until(lambda s: s["mode"] == fly41.MODE_ID["LAND"], 20)
    f.run_until(lambda s: -s["ed"] < 14.0, 30)
    t1 = f.s["t"]
    f.set(FENCE_RADIUS=60)                        # the drone is now 40 m outside the fence
    f.run_until(lambda s: not s["armed"], 150)
    T = f.table(t0 - 20.0)
    SERIES[f.name] = np.column_stack([T["t"] - t1, -T["ed"], np.hypot(T["n"], T["e"]),
                                      T["mode"]])
    T = f.table(t1)
    modes = []
    for m in T["mode"]:
        name = fly41.MODES.get(int(m), str(int(m)))
        if not modes or modes[-1] != name:
            modes.append(name)
    return dict(modes=modes, h_at_breach=round(float(-T["ed"][0]), 1),
                max_h_after=round(float(max(-T["ed"])), 1),
                touchdown_from_home=round(math.hypot(f.s["n"], f.s["e"]), 1),
                texts=[f"{t} s {x}" for t, x in f.texts_after(t0)[:8]])


def main():
    out = {"model": {}}
    for o in (18, 26):
        n, v = explore(o)
        out["model"][str(o)] = dict(sequences=n, **v)
        print(o, n, v)
    if "--model" not in sys.argv:
        out["sitl"] = {
            "L18": fly("fs_land_rc_18", dict(FS_OPTIONS=18), land_rc),
            "L26": fly("fs_land_rc_26", dict(FS_OPTIONS=26), land_rc),
            "BF": fly("fs_batt_fence", dict(FS_OPTIONS=26), batt_fence)}
        for k, r in out["sitl"].items():
            print(k, r)
    elif (RES / "failsafe.json").exists():
        out["sitl"] = json.loads((RES / "failsafe.json").read_text()).get("sitl")
    RES.mkdir(exist_ok=True)
    (RES / "failsafe.json").write_text(json.dumps(out, indent=1))
    if SERIES:
        np.savez_compressed(RES / "failsafe_series.npz", **SERIES)


if __name__ == "__main__":
    main()
