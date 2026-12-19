"""Lab 39.1: RD-2's integration order and its power harness, checked before any power.

1. Integration order. Each stage lists what must already work (its inputs), the test that
   proves the stage, and the design-log rows it closes. Python's graphlib sorts the stages so
   that nothing is tested before what it stands on; ties go to the lower stage number.
2. The harness, segment by segment (Chapter 11's power path, Chapter 14's harness): the
   resistance each should have, the drop it gives at the test current, at hover and at the
   40 A cap (R69), and the pass limit for a four-wire (Kelvin) measurement on the bench.
3. Why a plain two-wire ohmmeter cannot do it: its leads, its contacts and its last digit.
4. What a bad joint costs: drop and heat at 40 A for joints of 1 to 20 milliohms.
Writes results/integration.json and results/harness.json.

    tools/venv/bin/python labs/ch39/harness_lab.py
"""
import graphlib
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"
sys.path.insert(0, str(ROOT / "labs" / "ch11"))
import elec as E                     # noqa: E402  Chapter 11: wire gauges, the power path

# (number, stage, needs, test that proves it, design-log rows it closes)
STAGES = [
    (1, "Frame, arms, landing gear", [],
     "torque marks; weigh; CG by plumb line; drop, sun soak, spray, pull, tilt "
     "and timed arm swap", "R41 R43 R45 R47 R48 R49 R53 R72 R224"),
    (2, "Power harness, nothing plugged in", [1],
     "continuity, isolation, 4-wire mOhm of every joint", "R55 R59 R60 R76"),
    (3, "Power module, PDB, BEC 2", [2],
     "smoke stopper; 5 V rails under a load step; BEC 2 thermocouple", "R56 R75"),
    (4, "Flight controller on USB only", [1],
     "flash; read-back 0 absent 0 different; IMUs; orientation; level", "R142 R143"),
    (5, "Flight controller on the power module", [3, 4],
     "voltage and current calibration against meters", "R57"),
    (6, "GNSS and compass", [5], "satellites, HDOP; compass direction; field", "R77 R101"),
    (7, "RC receiver", [5], "channel map and ranges; failsafe on link loss", "R90 R160"),
    (8, "Telemetry radio", [5], "stream rates and delay at the ground station", "R95 R138"),
    (9, "ESCs and motors, props off", [3, 5],
     "DShot set-up; motor order and direction; rpm against a tachometer", "R67 R68 R70"),
    (10, "Companion computer and payload", [3, 5],
     "boots on its own 5 V 5 A converter; camera trigger; link load",
     "R181 R205 R219 R222"),
    (11, "One motor and propeller on the thrust stand", [9],
     "thrust and current map; ESC temperature; motor steps; ESC input on the "
     "scope at full throttle", "R58 R66 R67 R74 R112"),
    (12, "Props on, drone tied down", [6, 7, 9, 11],
     "vibration spectrum; current at hover throttle", "R147"),
    (13, "Tethered hovers", [8, 10, 12],
     "hover throttle; VIBE; notch; failsafe by switching the transmitter off", "R148"),
]


def integration_plan():
    by_n = {s[0]: s for s in STAGES}
    ts = graphlib.TopologicalSorter({s[0]: set(s[2]) for s in STAGES})
    ts.prepare()
    order, ready = [], []
    while ts.is_active():
        ready = sorted(set(ready) | set(ts.get_ready()))
        n = ready.pop(0)
        order.append(n)
        ts.done(n)
    levels = {}
    for n in order:                          # depth: 1 + deepest input
        levels[n] = 1 + max((levels[m] for m in by_n[n][2]), default=0)
    return [dict(n=n, stage=by_n[n][1], needs=by_n[n][2], test=by_n[n][3], closes=by_n[n][4],
                 level=levels[n]) for n in order]


# ---------------------------------------------------------------- the harness
I_TEST = 5.0                  # A from a 30 V 5 A bench supply in constant-current mode
I_HOVER = 14.4    # A at the pack, RD-2 v3 hover (Chapter 14's model, camera off)
I_CAP = 40.0                  # A, MOT_BAT_CURR_MAX (R69)
PASS_FACTOR = 1.5             # a joint may read up to 1.5 times its book value


def harness():
    rows = []
    for name, r, which in E.PATH:
        if name.startswith("Battery cells"):
            continue
        share = 1.0 if which == "all" else 0.25          # each ESC branch carries a quarter
        rows.append(dict(segment=name, carries="all" if which == "all" else "one ESC",
                         r_mohm=r * 1e3, mv_test=r * I_TEST * 1e3,
                         mv_hover=r * I_HOVER * share * 1e3, mv_cap=r * I_CAP * share * 1e3,
                         w_cap=(I_CAP * share) ** 2 * r, limit_mv=PASS_FACTOR * r * I_TEST * 1e3))
    main = sum(x["r_mohm"] for x in rows if x["carries"] == "all")
    branch = sum(x["r_mohm"] for x in rows if x["carries"] == "one ESC")
    tot_cap = (main * I_CAP + branch * I_CAP / 4) / 1e3
    return rows, dict(main_mohm=main, branch_mohm=branch, drop_cap_v=tot_cap,
                      drop_hover_v=(main * I_HOVER + branch * I_HOVER / 4) / 1e3,
                      r55_limit_v=0.25)


def two_wire():
    """A 3.5-digit meter on its 200 ohm range against a 4.6 mOhm path."""
    r_path = sum(r for name, r, w in E.PATH if w == "all" and not name.startswith("Battery"))
    leads = 0.15                 # ohm, a typical pair of test leads and their contacts: ASSUMED
    digit = 0.1                  # ohm, one count on the 200.0 ohm range
    acc = 0.008 * (leads + r_path) + 3 * digit   # +-(0.8 % + 3 counts), typical: ASSUMED
    return dict(r_path_mohm=r_path * 1e3, leads_ohm=leads, reading_ohm=leads + r_path,
                resolution_ohm=digit, uncertainty_ohm=acc,
                ratio=acc / r_path)


def bad_joint():
    out = []
    for r_mohm in (1, 2, 5, 10, 20):
        r = r_mohm / 1e3
        out.append(dict(r_mohm=r_mohm, mv_test=r * I_TEST * 1e3, drop_cap_v=r * I_CAP,
                        w_cap=I_CAP ** 2 * r))
    return out


def main():
    RES.mkdir(exist_ok=True)
    plan = integration_plan()
    print("1. Integration order (level = how many stages stand below it)")
    for p in plan:
        print(f"   {p['n']:2d} L{p['level']} {p['stage']:42s} needs {p['needs'] or '-'}")
    rows, tot = harness()
    print(f"\n2. Harness at {I_TEST:.0f} A test current (4-wire), hover {I_HOVER} A, cap {I_CAP:.0f} A")
    for x in rows:
        print(f"   {x['segment']:34s} {x['r_mohm']:5.2f} mOhm  test {x['mv_test']:5.1f} mV "
              f"(pass < {x['limit_mv']:5.1f})  cap {x['mv_cap']:5.1f} mV {x['w_cap']:4.2f} W")
    print(f"   main path {tot['main_mohm']:.2f} mOhm, each ESC branch {tot['branch_mohm']:.2f} "
          f"mOhm; drop XT60 to ESC: hover {tot['drop_hover_v']:.3f} V, cap {tot['drop_cap_v']:.3f} V"
          f" (R55: <= {tot['r55_limit_v']} V)")
    tw = two_wire()
    print(f"\n3. Two-wire ohmmeter: path {tw['r_path_mohm']:.2f} mOhm, leads {tw['leads_ohm']} ohm, "
          f"one count {tw['resolution_ohm']} ohm, uncertainty +-{tw['uncertainty_ohm']:.2f} ohm "
          f"= {tw['ratio']:.0f} times the thing measured")
    bj = bad_joint()
    print("\n4. One bad joint in the main path")
    for b in bj:
        print(f"   {b['r_mohm']:2d} mOhm: {b['mv_test']:5.0f} mV at the test, {b['drop_cap_v']:.2f} V "
              f"and {b['w_cap']:4.1f} W at 40 A")
    (RES / "integration.json").write_text(json.dumps(plan, indent=1))
    (RES / "harness.json").write_text(json.dumps(dict(rows=rows, total=tot, two_wire=tw,
                                                      bad_joint=bj, i_test=I_TEST,
                                                      i_hover=I_HOVER, i_cap=I_CAP), indent=1))


if __name__ == "__main__":
    main()
