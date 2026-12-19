"""Design for assembly and service: RD-2's frame, counted and timed (Section 10.8).

Boothroyd-Dewhurst DFA index = 3 s x N_min / total assembly time.
  N_min: parts that MUST be separate: they move relative to each other, must be a different
         material, or must come apart for assembly or service. Everything else (screws, nuts,
         separate brackets) is a candidate to remove.
  3 s:   the time an ideal part takes to pick up and put in place.
Times per item (handling + insertion, seconds) are typical manual values from the DFA tables:
easy part 3-4 s, a part to hold in place while fixing 6-8 s, a screw with a hex key 8-10 s,
a nut held behind a part 12 s, a connector 5 s, a cable tie 10 s.

Run:  python labs/ch10/dfa/dfa.py
"""
import math

# (item, count per drone, seconds each, how many of them are theoretically necessary)
V2 = [
    ("bottom plate", 1, 4, 1), ("top plate", 1, 6, 1), ("standoff", 4, 5, 0), ("M3 screw, standoff", 8, 9, 0),
    ("arm tube", 4, 4, 4), ("arm clamp, lower half", 4, 6, 0), ("arm clamp, upper half", 4, 6, 0),
    ("M3 screw, arm clamp", 16, 9, 0), ("M3 nut, arm clamp", 16, 12, 0),
    ("motor mount (bonded)", 4, 30, 0), ("cross pin", 4, 10, 0),
    ("motor", 4, 6, 4), ("M3 screw, motor", 16, 9, 0), ("motor connector (3 bullets)", 4, 15, 0),
    ("propeller", 4, 5, 4), ("prop nut", 4, 8, 0),
    ("ESC", 4, 6, 0), ("cable tie, ESC", 8, 10, 0),
    ("leg clamp", 4, 6, 0), ("M3 screw, leg clamp", 8, 9, 0), ("M3 nut, leg clamp", 8, 12, 0),
    ("leg tube", 4, 4, 0), ("TPU foot", 4, 4, 4),
    ("rail", 2, 4, 0), ("rail clamp", 4, 6, 0), ("M3 screw, rail clamp", 8, 9, 0),
    ("battery tray (hooks on)", 1, 6, 0), ("gimbal plate (hooks on)", 1, 6, 0), ("camera + gimbal", 1, 8, 1),
    ("FC + grommets + 4 screws", 1, 50, 1), ("power module", 1, 8, 0), ("receiver + telemetry", 1, 8, 1),
    ("GNSS mast + base + puck", 1, 30, 1), ("battery + strap", 1, 10, 1),
]

# Changes: heat-set inserts in the lower arm clamp (melted in when the part is printed, so no nut
# to hold); the leg clamp printed as part of the lower arm clamp; two screws per arm clamp
# instead of four (clamp_grip() below: two still grip far harder than anything turns the tube);
# ESCs in a printed clip on the arm; motor mounts and cross pins stay (bonded joint).
V3 = [r for r in V2 if not r[0].startswith(("M3 nut", "leg clamp", "M3 screw, leg clamp", "cable tie",
                                              "M3 screw, arm clamp", "arm clamp, lower"))]
V3 += [("arm clamp, lower half + leg clamp", 4, 7, 0), ("M3 screw into insert, arm clamp", 8, 8, 0),
       ("ESC into clip", 4, 5, 0)]

SERVICE = {  # replace one broken arm in the field: (step, seconds) before and after the changes
    "v2": [("remove propeller (nut)", 20), ("unplug motor (3 bullets)", 15), ("cut 2 cable ties", 15),
           ("undo 4 clamp screws + nuts", 4 * 22), ("slide tube out, leg clamp off", 30),
           ("leg clamp on new arm: 2 screws + nuts", 2 * 22 + 15), ("new arm in, 4 screws + nuts", 4 * 22 + 15),
           ("ESC back: 2 cable ties", 2 * 15), ("plug motor, propeller on", 35), ("check arm is square", 30)],
    "v3": [("remove propeller (nut)", 20), ("unplug motor (3 bullets)", 15), ("undo 2 clamp screws", 2 * 12),
           ("slide old arm out (legs come with it)", 15), ("new arm in, 2 screws", 2 * 12 + 10),
           ("ESC into clip", 5), ("plug motor, propeller on", 35), ("check arm is square", 30)],
}


def gyro_torque(rate_dps=200.0, rpm=4983.0, m_prop=0.013, d_prop=0.254, i_bell=1.0e-5):
    """What tries to turn the tube in its clamp: the spinning propeller's gyroscopic moment
    I_p w W when RD-2 rolls or pitches at rate W (the motor's own reaction torque acts about the
    vertical, so it bends the arm sideways instead). Blade as a thin rod: m d^2 / 12."""
    i_p = m_prop * d_prop ** 2 / 12 + i_bell
    return i_p * rpm * 2 * math.pi / 60 * math.radians(rate_dps)


def clamp_grip(screws=2, torque=0.5, k=0.2, d=0.003, mu=0.3, r=0.010, m_arm=0.100, a_crash=50 * 9.81):
    """Friction grip of the arm clamp on the 20 mm tube.
    Preload per M3 screw F = T / (K d) at R42's 0.5 N m for printed parts (Ch 9): 833 N. Each
    screw squeezes both halves, so the normal force on the tube is about 2 x preload per screw.
    Turning: the propeller's gyroscopic moment in a 200 deg/s roll. Pull-out: the arm's mass at 50 g."""
    q = gyro_torque()
    preload = torque / (k * d)
    n = 2 * screws * preload
    t_grip, f_grip = mu * n * r, mu * n
    return dict(N=n, t_grip=t_grip, t_need=q, f_grip=f_grip, f_need=m_arm * a_crash)


def score(rows):
    n = sum(c for _, c, _, _ in rows)
    t = sum(c * s for _, c, s, _ in rows)
    nmin = sum(m for _, _, _, m in rows)
    return n, t, nmin, 3 * nmin / t


def main():
    for name, rows in (("RD-2 v2 (as modelled)", V2), ("RD-2 v3 (DFA changes)", V3)):
        n, t, nmin, idx = score(rows)
        fast = sum(c for item, c, _, _ in rows if item.startswith(("M3", "cable", "cross")))
        print(f"{name}: {n} items, {fast} of them fasteners; assembly {t:.0f} s = {t / 60:.1f} min;"
              f" N_min {nmin}; DFA index {idx * 100:.1f} %")
        top = sorted(rows, key=lambda r: -r[1] * r[2])[:4]
        print("   biggest time users: " + "; ".join(f"{r[0]} {r[1] * r[2]:.0f} s" for r in top))
    g = clamp_grip()
    print(f"\nTwo M3 screws per arm clamp: normal force {g['N']:.0f} N -> friction torque {g['t_grip']:.1f} N m"
          f" vs the propeller's gyroscopic moment {g['t_need']:.2f} N m ({g['t_grip'] / g['t_need']:.0f} x);"
          f" pull-out grip {g['f_grip']:.0f} N vs {g['f_need']:.0f} N in a 50 g crash")
    print("\nField repair: replace one broken arm")
    for k, steps in SERVICE.items():
        t = sum(s for _, s in steps)
        print(f"   {k}: {len(steps)} steps, {t / 60:.1f} min")
    print("   (a unibody frame: the whole frame is replaced, about 45 min and every part moved)")


if __name__ == "__main__":
    main()
