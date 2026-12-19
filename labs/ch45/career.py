"""Lab 45.3: the 37-skill competency checklist, the roles that use it, and your plan.

Each skill names the chapters that teach it and the capstones (Chapter 44) that
prove it. Each role names its core skills (weight 2) and supporting skills
(weight 1). Levels: 0 not yet, 1 can explain it (read the chapter, done the worked
examples), 2 can do it in simulation (run and changed the labs), 3 has done it on
real hardware with evidence (a capstone's acceptance tests).

A role's fit for a profile is the weighted share of the levels it needs:
  fit = sum(w * min(level / need, 1)) / sum(w),  need 3 for core skills, 2 for
  supporting ones (an entry-level engineer, ASSUMED).

Run: tools/venv/bin/python labs/ch45/career.py [my_skills.csv]
With a CSV (columns: id, level) it rates your own profile; without, it rates three
example profiles. Writes results/career.json and results/checklist.md.
"""
import csv
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
RES = HERE / "results"

# id, skill, chapters, capstones that prove it
SKILLS = [
    (1, "Work safely at the bench and in the field", [2, 39, 40], ["P1", "P2"]),
    (2, "Apply India's drone rules, airspace and paperwork", [2, 42], ["P4", "P7", "P9"]),
    (3, "Use the engineer's toolkit: Python, Git, Linux, C/C++", [3], ["P3", "P5"]),
    (4, "Use the mathematics: vectors, rotations, quaternions, transforms, statistics",
     [4], ["P3"]),
    (5, "Apply mechanics: forces, moments, inertia, vibration, heat", [5], ["P1", "P2"]),
    (6, "Explain the aerodynamics of wings and rotors", [6, 7], ["P7", "P8"]),
    (7, "Size propellers and motors and predict thrust and hover power", [7, 13, 14],
     ["P1", "P2", "P8"]),
    (8, "Analyse fixed-wing and VTOL performance and stability", [8, 36, 37],
     ["P7", "P8"]),
    (9, "Design and build an airframe in CAD with the right materials", [9, 10],
     ["P1", "P2", "P7"]),
    (10, "Turn a mission into requirements and size a whole drone", [1, 14],
     ["P2", "P7"]),
    (11, "Design power distribution, wiring and protection", [11], ["P2"]),
    (12, "Select, test and manage lithium batteries", [12], ["P2", "P7"]),
    (13, "Drive brushless motors: ESCs, DShot, telemetry", [13], ["P1", "P3"]),
    (14, "Design a flight-controller PCB", [19], ["P3"]),
    (15, "Program a microcontroller bare-metal (timers, DMA, interrupts)", [15], ["P3"]),
    (16, "Use an RTOS and prove deadlines", [16], ["P3"]),
    (17, "Implement serial interfaces: UART, SPI, I2C, CAN, CRSF", [17], ["P3"]),
    (18, "Interface and calibrate IMU, barometer, magnetometer", [18], ["P1", "P3"]),
    (19, "Model a drone's dynamics", [20], ["P3"]),
    (20, "Design and tune PID loops with stability margins", [21, 23], ["P1", "P2", "P3"]),
    (21, "Build state estimators (complementary filter, EKF)", [22], ["P3", "P6"]),
    (22, "Read logs and fix vibration and noise", [18, 23, 40], ["P1", "P2"]),
    (23, "Engineer for failures: redundancy, failsafes, fault tolerance", [24, 41],
     ["P4", "P8"]),
    (24, "Configure ArduPilot and PX4 from a decision table", [25], ["P2", "P4"]),
    (25, "Build and change autopilot firmware", [26], ["P3"]),
    (26, "Design radio links and their budgets", [27], ["P5", "P9"]),
    (27, "Use MAVLink, ground stations and scripts", [28], ["P4", "P5", "P9"]),
    (28, "Use GNSS, RTK and PPK", [29], ["P4", "P7"]),
    (29, "Integrate a companion computer with ROS 2", [30], ["P6"]),
    (30, "Simulate: SITL, HITL, Gazebo, Monte Carlo", [31], ["P4", "P5", "P8", "P9"]),
    (31, "Apply computer vision: calibration, markers, odometry, stereo", [32], ["P6"]),
    (32, "Train and deploy machine learning on board", [33], ["P6"]),
    (33, "Plan paths, missions and multi-drone behaviour", [34], ["P4", "P9"]),
    (34, "Integrate payloads and make data products (maps, thermal)", [35, 38],
     ["P6", "P7"]),
    (35, "Integrate a drone in stages and bench-test it", [39], ["P2", "P7"]),
    (36, "Plan and fly a test campaign with predictions", [40], ["P2", "P4", "P8"]),
    (37, "Take a design to a product: systems engineering, quality, projects",
     [41, 43, 44], ["P2", "P4"]),
]

# role: (core skills, supporting skills, capstone path of Lab 44.1)
ROLES = {
    "Flight-control firmware engineer": ([15, 16, 17, 18, 20, 25], [3, 4, 13, 19, 21, 22],
                                         "firmware"),
    "GNC / controls engineer": ([4, 19, 20, 21], [22, 23, 28, 30, 3], "firmware"),
    "Avionics and electronics engineer": ([11, 12, 13, 14, 17], [1, 18, 26, 35],
                                          "electronics"),
    "Airframe and propulsion engineer": ([5, 6, 7, 9, 10], [8, 12, 13, 22, 35],
                                         "aircraft"),
    "Autonomy and robotics software engineer": ([29, 30, 31, 33], [3, 4, 21, 27, 32, 24],
                                                "autonomy"),
    "Ground-station and fleet software engineer": ([27, 26, 33], [3, 29, 30, 2],
                                                   "fleet"),
    "Payload and geospatial data engineer": ([34, 31, 28], [32, 8, 3, 2], "aircraft"),
    "Integration and flight-test engineer": ([35, 36, 22, 24], [1, 2, 23, 30, 20],
                                             "all"),
    "Drone pilot and operations lead": ([1, 2, 36], [24, 28, 34, 23, 27], "fleet"),
    "Safety, reliability and certification engineer": ([37, 23, 2], [1, 35, 36, 30],
                                                       "all"),
    "Product, manufacturing and quality engineer": ([37, 9, 35], [10, 11, 12, 1],
                                                    "all"),
}

PATHS = {"firmware": ["P1", "P3"], "autonomy": ["P2", "P4", "P5", "P6"],
         "aircraft": ["P2", "P7", "P8"], "fleet": ["P2", "P4", "P5", "P9"],
         "electronics": ["P1", "P2", "P3"], "all": [f"P{k}" for k in range(1, 10)]}


def profile_book():
    """Finished the book with its labs: level 2 everywhere a lab runs in simulation;
    level 1 where only real hardware can show the skill."""
    lv = {s[0]: 2 for s in SKILLS}
    for k in (1, 11, 13, 35, 36):
        lv[k] = 1
    return lv


def with_path(base, path):
    """Each capstone done on real hardware lifts the skills it proves to 3."""
    lv = dict(base)
    done = set(PATHS[path])
    for sid, _, _, caps in SKILLS:
        if done & set(caps):
            lv[sid] = 3
    return lv


def fit(levels, role):
    core, supp, _ = ROLES[role]
    num = den = 0.0
    gaps = []
    for sid, w, need in [(s, 2, 3) for s in core] + [(s, 1, 2) for s in supp]:
        have = levels.get(sid, 0)
        num += w * min(have / need, 1.0)
        den += w
        if have < need:
            gaps.append((w * (need - have), sid))
    gaps.sort(reverse=True)
    return round(num / den, 3), [g[1] for g in gaps[:3]]


def read_csv(path):
    with open(path) as f:
        return {int(r["id"]): int(r["level"]) for r in csv.DictReader(f)}


def main():
    ids = [s[0] for s in SKILLS]
    chapters = sorted({c for s in SKILLS for c in s[2]})
    used = {sid: [r for r, (c, s, _) in ROLES.items() if sid in c or sid in s]
            for sid in ids}
    profiles = {"book": profile_book()}
    for p in ("firmware", "autonomy", "aircraft", "fleet", "electronics", "all"):
        profiles["book + " + p] = with_path(profiles["book"], p)
    if len(sys.argv) > 1:
        profiles["mine"] = read_csv(sys.argv[1])
    table = {name: {r: fit(lv, r)[0] for r in ROLES} for name, lv in profiles.items()}
    best = {name: max(t, key=t.get) for name, t in table.items()}
    gaps = {r: fit(profiles["book"], r)[1] for r in ROLES}
    # does each role's own path lift it most?
    own = {r: table["book + " + ROLES[r][2]][r] for r in ROLES}
    lifts = {f"P{k}": sum(f"P{k}" in s[3] for s in SKILLS) for k in range(1, 10)}
    res = dict(n_skills=len(SKILLS), chapters=chapters, lifts=lifts,
               missing=[c for c in range(1, 45) if c not in chapters],
               roles=list(ROLES), skills_unused=[s for s in ids if not used[s]],
               table=table, best=best, gaps_book=gaps, own_path=own,
               mean_level={k: round(sum(v.values()) / len(v), 2)
                           for k, v in profiles.items()},
               skills=[dict(id=s[0], name=s[1], chapters=s[2], capstones=s[3],
                            roles=used[s[0]]) for s in SKILLS],
               role_def={r: dict(core=c, support=s, path=p)
                         for r, (c, s, p) in ROLES.items()})
    RES.mkdir(exist_ok=True)
    (RES / "career.json").write_text(json.dumps(res, indent=1))
    lines = ["# The 37-skill checklist", "",
             "Level: 0 not yet, 1 can explain, 2 can do in simulation, "
             "3 done on real hardware with evidence.", "",
             "| # | Skill | Chapters | Proved by | Level |", "|---|---|---|---|---|"]
    for s in SKILLS:
        lines.append(f"| {s[0]} | {s[1]} | {', '.join(map(str, s[2]))} | "
                     f"{', '.join(s[3])} | |")
    (RES / "checklist.md").write_text("\n".join(lines) + "\n")
    print("skills", len(SKILLS), "chapters", len(chapters), "missing", res["missing"],
          "unused", res["skills_unused"])
    for name, t in table.items():
        print(f"{name:20s}", {r.split()[0]: v for r, v in t.items()}, "best:", best[name])
    print("gaps after the book:", gaps)
    print("skills each capstone proves:", lifts, "mean levels:", res["mean_level"])


if __name__ == "__main__":
    main()
