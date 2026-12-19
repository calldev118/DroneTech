"""Lab 44.1: the nine capstone projects as data, and the plan that follows from them.

Each project P1 to P9 is written down the way Chapter 43 taught: a goal, specifications
that name design-log requirements, a bill of materials (BOM) with rupee prices and
masses, milestones with hours and predecessors, and acceptance tests, each with its
method (T test, A analysis, I inspection, D demonstration) and the requirements it
verifies. From that data the lab works out:

  1. each project's cost (new parts, and shared workshop items bought at first need),
     its flown mass, its hours and its weeks at 2 hours a day, 6 days a week;
  2. a plan for one person doing all nine: milestones scheduled day by day, parts
     ordered early, other work done while parts are on the way; compared with doing
     the projects strictly one after another;
  3. which chapters each project uses (every chapter 1-43 must appear at least once);
  4. that every requirement an acceptance test names exists in the design log
     (design/reference-drones.md, read with Lab 43.1's reader), and how many tests
     ask for something new.

Prices: RD-2's parts come from Lab 43.3 (labs/ch43/bom.py, Indian prices read on 18
December 2026 where marked "listed", the rest ASSUMED); RD-3's and RD-3Q's masses from
labs/ch36/rd3.py and labs/ch37/rd3q.py. Every other price is ASSUMED: check before you
buy. Hours are ASSUMED for a learner who has read the chapters named.

    tools/venv/bin/python labs/ch44/projects.py

Writes results/projects.json and results/projects.md.
"""
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.dont_write_bytecode = True
for p in ("ch43", "ch36", "ch37", "ch08", "ch07", "ch13", "ch12"):
    sys.path.insert(0, str(ROOT / "labs" / p))
import bom as B43                   # noqa: E402  Lab 43.3: RD-2's BOM
import trace as T43                 # noqa: E402  Lab 43.1: the design-log reader
import rd3                          # noqa: E402  RD-3 v2 masses (Ch 36)
import rd3q                         # noqa: E402  RD-3Q lift system (Ch 37)
RES = HERE / "results"

HOURS_PER_DAY, DAYS_PER_WEEK = 2, 6          # the reader's own plan: 2 h a day
H_WEEK = HOURS_PER_DAY * DAYS_PER_WEEK       # 12 h of work a week

# Workshop items bought once, at the first project that needs them (Chapter 3's tiers
# for the bench; the rest ASSUMED). Tier-1 hand tools (meter, iron) are assumed owned.
SHARED = {
    "handset": ("ExpressLRS 2.4 GHz handset (radio transmitter)", 7000),
    "charger": ("Balance charger 100 W, LiPo bag, fire-safe tin", 5500),
    "psu": ("Bench supply 30 V 5 A with current limit (Ch 3)", 6500),
    "stand": ("Thrust stand: load cell, HX711, frame (Ch 3, Ch 14)", 1500),
    "stlink": ("ST-LINK V2 programmer (SWD)", 600),
    "logic": ("Logic analyser, 8 channels, 24 MHz (Ch 3)", 1000),
    "smoke": ("Smoke stopper: 12 V 21 W bulb in a holder (R259)", 300),
    "tacho": ("Optical tachometer (R68)", 1200),
    "clamp": ("DC clamp meter (R263)", 3500),
    "irtherm": ("Infrared thermometer (R275)", 1200),
}


def rd2_p2():
    """P2's RD-2: Chapter 43's cost-down RD-2S, with the telemetry radio put back,
    because P4 and P5 need a MAVLink link with real bandwidth."""
    subs = [s for s in B43.SUBS if s[0] != "RD2-405"]
    out = []
    for r in B43.items("study", subs):
        src = "Ch 43" if r["src"] != "substitute" else "Ch 43 substitute"
        out.append((f'{r["pn"]} {r["name"]}', r["qty"], r["rs"], r["g"], src))
    out.append(("Second pair of packs (rotation, R63)", 1, 4600, 0.0,
                "Ch 43 cell price; kit"))
    out.append(("Field kit: landing mat, spare props, tool roll", 1, 2500, 0.0,
                "ASSUMED; kit"))
    return out


def rd3_bom():
    """RD-3 v2 (Chapter 36) with the masses of labs/ch36/rd3.py and ASSUMED prices."""
    price = {
        "motor, propeller, mount": (6500, "cruise motor, APC 12 x 8 (two spare), mount"),
        "ESC": (2500, "ESC 40 A"),
        "autopilot, GNSS, radio": (15500, "H743 autopilot, M10 GNSS, ELRS receiver, "
                                          "telemetry radio"),
        "mapping camera": (40000, "24 MP APS-C camera (used) with 20 mm lens"),
        "fuselage pod": (3500, "pod in ASA, heat-set inserts, hatch, skid"),
        "wing (Ch 9)": (6500, "wing: XPS, carbon caps, balsa, ply, joiner, glass"),
        "wing servos": (2400, "two 17 g metal-geared aileron servos"),
        "tail boom": (1500, "carbon tail boom"),
        "horizontal tail + servo": (1200, "horizontal tail with 9 g servo"),
        "vertical tail + servo": (1000, "fin and rudder with 9 g servo"),
        "wiring, skid, pitot": (5000, "wiring, pitot, MS4525DO airspeed sensor"),
    }
    out = []
    for name, kg, *_ in rd3.PARTS:
        rs, text = price[name]
        out.append((text, 1, rs, kg * 1000, "ASSUMED"))
    out.append(("Battery: three 4S1P Molicel P45B packs (R65)", 1, 7800,
                rd3.BATTERY[1] * 1000, "Ch 43 cell price"))
    out.append(("Bungee and 5 m launch rail (R236)", 1, 3000, 0.0, "ASSUMED; kit"))
    out.append(("Five ground control point targets (R252)", 1, 500, 0.0,
                "ASSUMED; kit"))
    return out


def rd3q_bom():
    """The quadplane's lift system (Chapter 37), masses from labs/ch37/rd3q.py."""
    price = {"lift motor": (3500, "Lift motor, 800 KV class (R240)"),
             "lift prop": (1000, "Propeller APC 13 x 6.5 E (R240)"),
             "lift ESC": (1800, "ESC 35 A (R240)"),
             "landing leg": (150, "Landing leg"),
             "boom ": (1500, "Carbon boom 20 x 18 mm, 0.8 m (R241)"),
             "boom mount": (400, "Boom clamp to the wing"),
             "lift wiring": (600, "Lift wiring, 12 AWG")}
    count = {}
    for name, kg, *_ in rd3q.LIFT_PARTS:
        key = next(k for k in sorted(price, key=len, reverse=True)
                   if name.startswith(k))             # "boom mount" before "boom "
        c = count.setdefault(key, [0, kg])
        c[0] += 1
    out = []
    for key, (n, kg) in count.items():
        rs, text = price[key]
        out.append((text, n, rs, kg * 1000, "ASSUMED"))
    out.append(("Spare lift propellers", 4, 1000, 0.0, "ASSUMED; kit"))
    return out


FLEET_QUAD = [   # one fleet quad, "FQ": a 5-inch ArduPilot quad with GNSS (ASSUMED)
    ("Frame 5-inch, carbon", 1, 2500, 110.0, "ASSUMED"),
    ("Motor 2207 class", 4, 1300, 32.0, "ASSUMED"),
    ("4-in-1 ESC 45 A, DShot", 1, 3500, 12.0, "ASSUMED"),
    ("Flight controller F405, ArduPilot", 1, 3500, 8.0, "ASSUMED"),
    ("GNSS u-blox M10 with compass", 1, 2500, 20.0, "Ch 43 substitute"),
    ("ExpressLRS receiver", 1, 1500, 2.0, "Ch 43"),
    ("ESP32 MAVLink Wi-Fi bridge", 1, 600, 5.0, "ASSUMED"),
    ("Propellers, set of 4", 1, 400, 16.0, "ASSUMED"),
    ("LiPo 4S 1,500 mAh (flown)", 1, 2200, 180.0, "ASSUMED"),
    ("LiPo 4S 1,500 mAh (spare)", 1, 2200, 0.0, "ASSUMED; kit"),
    ("Wiring, XT60, straps", 1, 500, 20.0, "ASSUMED"),
]

# --------------------------------------------------------------------- the projects
# milestones: (id, name, hours, predecessors, needs the parts?, chapters used)
# tests: (id, what is checked, pass criterion, method, requirements)
PROJECTS = [
    dict(code="P1", name="Micro quad from scratch on a test rig", vehicle="RD-1",
         goal="Design, build and fly a sub-250 g quad, first on a pivot and a "
              "three-axis rig, with stock firmware, as the baseline for P3.",
         specs=["all-up mass <= 250 g (nano), 3-inch propellers",
                "STM32F405/F722 20 x 20 FC with ICM-42688-P on SPI and SWD pads (R78)",
                "ExpressLRS receiver, CRSF, failsafe 300 ms (R90, R91)",
                "rig first: 1-DOF pivot, then a 3-axis gimbal; free hover indoors"],
         lead_weeks=2, shared=["handset", "charger", "psu", "stand", "smoke"],
         bom=[("Frame 3-inch, 130 mm, carbon", 1, 1200, 28.0, "ASSUMED"),
              ("Motor 1404 class, 3,800 KV", 4, 1000, 8.5, "ASSUMED"),
              ("Propellers 3-inch, set of 4 (flown)", 1, 250, 4.4, "ASSUMED"),
              ("Propellers, spare sets", 2, 250, 0.0, "ASSUMED; kit"),
              ("FC 20 x 20 STM32F405, ICM-42688-P, SWD pads (R78)", 1, 3000, 7.0,
               "ASSUMED"),
              ("4-in-1 ESC 20 A, Bluejay, DShot", 1, 2500, 6.0, "ASSUMED"),
              ("ExpressLRS receiver", 1, 1500, 2.0, "Ch 43"),
              ("Prop guards, printed TPU", 1, 200, 14.0, "ASSUMED"),
              ("XT30 lead, strap, wire, standoffs", 1, 400, 10.0, "ASSUMED"),
              ("LiPo 3S 450 mAh (flown)", 1, 900, 38.0, "ASSUMED"),
              ("LiPo 3S 450 mAh (spares)", 2, 900, 0.0, "ASSUMED; kit"),
              ("Test rig: base, gimbal rings, bearings, pivot axle", 1, 2000, 0.0,
               "ASSUMED; kit"),
              ("Indoor net cage, PVC frame", 1, 1500, 0.0, "ASSUMED; kit")],
         milestones=[
             ("M1", "Requirements, mass budget, hover sizing", 6, [], False,
              [1, 4, 5, 7, 14]),
             ("M2", "Order parts", 2, ["M1"], False, [43]),
             ("M3", "Build the pivot and gimbal rig", 10, ["M1"], False, [9, 10, 21]),
             ("M4", "Frame, motors, ESC; smoke-stopper power-up", 8, ["M2"], True,
              [9, 11, 12, 13, 39]),
             ("M5", "Stock firmware, receiver, motor order, failsafe", 6, ["M4"], True,
              [15, 17, 25]),
             ("M6", "Rig tests: roll steps, gyro noise, tuning", 10, ["M3", "M5"], True,
              [18, 20, 21, 23]),
             ("M7", "Hover in the net, then free indoors", 6, ["M6"], True, [2, 40]),
             ("M8", "Report and design-log update", 4, ["M7"], False, [43])],
         tests=[("1.1", "Mass on a scale", "<= 250 g", "I", ["R286"]),
                ("1.2", "Motor order and direction, props off", "A, B, C, D correct",
                 "T", ["R11"]),
                ("1.3", "Handset off on the rig", "motors stop within 0.3 s", "T",
                 ["R91"]),
                ("1.4", "Roll step of 20 deg on the 1-DOF rig",
                 "overshoot <= 10 %, settled in 0.5 s", "T", []),
                ("1.5", "Gyro log in hover on the rig", "no clipping, notch set",
                 "T", ["R98"]),
                ("1.6", "Free hover indoors for 60 s", "stays in a 1 m box", "D",
                 [])]),
    dict(code="P2", name="RD-2 GPS quad: design, build, tune", vehicle="RD-2",
         goal="Build RD-2 from its design log as the cost-down RD-2S with a "
              "telemetry radio, bench-test it, tune it and pass its flight tests.",
         specs=["<= 2.0 kg (R1); parts <= Rs 50,000 without handset (R10)",
                "hover >= 18 min (R3); hold +-1 m with GNSS (R6); wind 8 m/s (R5)",
                "ArduCopter 4.7 from one decision table, read back 0/0 (R143)",
                "integration in Lab 39.1's 13 stages (R258); cards T1-T7 (R268)"],
         lead_weeks=4,
         shared=["handset", "charger", "psu", "stand", "smoke", "tacho", "clamp",
                 "irtherm"],
         bom=rd2_p2(),
         milestones=[
             ("M1", "Requirements review, BOM freeze, ECO for RD-2S", 6, [], False,
              [1, 2, 14, 43]),
             ("M2", "Order parts", 2, ["M1"], False, [43]),
             ("M3", "SITL rehearsal with the parameter file", 6, ["M1"], False,
              [25, 31]),
             ("M4", "Frame: plates, arms, printed mounts, legs", 12, ["M2"], True,
              [9, 10]),
             ("M5", "Packs: inspect, IR, capacity, charge log", 4, ["M2"], True,
              [12]),
             ("M6", "Power wiring, PDB, BEC, first power through the bulb", 10,
              ["M4"], True, [11, 14, 19, 39]),
             ("M7", "Each motor on the thrust stand", 8, ["M6"], True, [7, 13, 14]),
             ("M8", "Avionics: FC, GNSS mast, receiver, telemetry", 8, ["M6"], True,
              [17, 18, 25, 27, 29]),
             ("M9", "Configuration and calibration", 8, ["M7", "M8", "M3"], True,
              [18, 22, 25]),
             ("M10", "Bench tests: harness, vibration, thermal", 8, ["M9", "M5"], True,
              [3, 5, 39]),
             ("M11", "Tethered hover, autotune, filters", 10, ["M10"], True,
              [20, 21, 23, 24]),
             ("M12", "Flight-test cards T1-T7 and logs", 12, ["M11"], True,
              [6, 8, 40, 42]),
             ("M13", "Report and design-log update", 4, ["M12"], False, [43])],
         tests=[("2.1", "Weigh the drone ready to fly", "<= 2,000 g", "I", ["R1"]),
                ("2.2", "Sum the bought parts", "<= Rs 50,000", "A", ["R10"]),
                ("2.3", "Parameter read-back after loading", "0 absent, 0 different",
                 "T", ["R143", "R261"]),
                ("2.4", "Thrust stand, worst moment", "T/W >= 1.68", "T",
                 ["R74", "R264"]),
                ("2.5", "Hover until BATT_LOW", ">= 18 min", "T", ["R3", "R272"]),
                ("2.6", "Loiter for 2 min", "within +-1 m", "T", ["R6"]),
                ("2.7", "Log review of every test flight", "VIBE < 30, no clips",
                 "I", ["R98", "R147", "R270"]),
                ("2.8", "Hold in steady wind", "8 m/s held", "D", ["R5"])]),
    dict(code="P3", name="Your own STM32 flight-control firmware", vehicle="RD-1",
         goal="Write RD-1's firmware yourself, from timer tick to motor output, "
              "test it on the host, in Renode and on the rig, then hover.",
         specs=["1 kHz loop by timer, IMU by SPI + DMA, tick-to-motors <= 25 us (R79)",
                "FreeRTOS, static, rate-monotonic; CPU <= 50 % (R83, R84)",
                "watchdog and black box (R86); parameters in flash (R87)",
                "host tests, -Werror, MISRA via cppcheck (R89)"],
         lead_weeks=1, shared=["stlink", "logic"],
         bom=[("NUCLEO-F446RE board", 1, 2000, 0.0, "ASSUMED; kit"),
              ("ICM-42688-P breakout", 1, 1200, 0.0, "ASSUMED; kit"),
              ("Spare RD-1 flight controller", 1, 3000, 0.0, "ASSUMED; kit"),
              ("microSD breakout and card (logs, R88)", 1, 600, 0.0,
               "ASSUMED; kit")],
         milestones=[
             ("M1", "Toolchain, blink, UART on the Nucleo", 6, [], False, [3, 15]),
             ("M2", "Order parts", 1, [], False, [43]),
             ("M3", "Timer loop, SPI + DMA IMU driver", 14, ["M1", "M2"], True,
              [15, 18]),
             ("M4", "FreeRTOS tasks, watchdog, parameters", 16, ["M3"], True, [16]),
             ("M5", "CRSF parser and failsafe", 10, ["M4"], True, [17]),
             ("M6", "Attitude estimator", 12, ["M4"], False, [4, 22]),
             ("M7", "Rate and attitude PID, mixer, DShot", 16, ["M6"], False,
              [13, 20, 21, 23]),
             ("M8", "Host tests and Renode runs", 10, ["M7", "M5"], False,
              [16, 26, 31]),
             ("M9", "Port to RD-1's FC; rig tests against P1", 14, ["M8"], True,
              [19, 21, 39]),
             ("M10", "Logging and log analysis", 8, ["M9"], True, [16, 40]),
             ("M11", "Hover in the net, then free", 6, ["M10"], True, [40, 41]),
             ("M12", "Report", 4, ["M11"], False, [43])],
         tests=[("3.1", "Loop on a logic analyser, 10 min", "0 overruns, "
                 "tick-to-motors <= 25 us", "T", ["R79"]),
                ("3.2", "CPU load and response times", "<= 50 %, all deadlines met",
                 "T", ["R84"]),
                ("3.3", "Handset off on the rig", "failsafe at 300 ms", "T",
                 ["R91"]),
                ("3.4", "Hang one task on purpose", "watchdog reset, black box "
                 "written", "T", ["R86"]),
                ("3.5", "Build and static checks", "-Werror clean, MISRA "
                 "deviations written", "I", ["R89"]),
                ("3.6", "Roll step on the rig against P1", "within 20 % of P1's "
                 "overshoot and settling", "T", [])]),
    dict(code="P4", name="Autonomous GPS missions with failsafes", vehicle="RD-2",
         goal="Fly RD-2 on planned missions and prove that every failsafe does "
              "what the design log says: first in SITL (Lab 44.2), then in the "
              "field at height over open ground.",
         specs=["every plan checked by rd2_precheck.py before upload (R213, R279)",
                "radio loss -> return in missions (R145); GCS loss -> continue "
                "(R144, R278)",
                "low battery -> SmartRTL (R211); critical -> land (R145)",
                "fence 470 m, 115 m (R146); position loss -> land (R145)"],
         lead_weeks=2, shared=["handset", "charger", "irtherm"],
         bom=[("Telemetry radio, ground side", 1, 3500, 0.0, "Ch 43; kit"),
              ("Hand anemometer", 1, 1500, 0.0, "ASSUMED; kit"),
              ("Spare propellers, two pairs", 2, 400, 0.0, "Ch 43; kit")],
         milestones=[
             ("M1", "Mission plans and the pre-flight check", 6, [], False,
              [34, 38]),
             ("M2", "Order parts", 1, ["M1"], False, [43]),
             ("M3", "SITL acceptance (Lab 44.2)", 8, ["M1"], False, [28, 31]),
             ("M4", "Failsafe model and matrix (Lab 41.3)", 6, ["M3"], False, [41]),
             ("M5", "Airspace, permission, site survey", 3, ["M1"], False, [2, 42]),
             ("M6", "Field: radio, GCS, battery, fence, GNSS", 12,
              ["M4", "M5", "M2"], True, [27, 29, 40]),
             ("M7", "Survey mission flown, logs reviewed", 8, ["M6"], True,
              [35, 38, 40]),
             ("M8", "Report and design-log update", 4, ["M7"], False, [43])],
         tests=[("4.1", "Parameter audit against the design log", "every "
                 "failsafe value as the log says", "I", ["R143", "R211", "R278"]),
                ("4.2", "Pre-flight check of the plan", "PASS", "A", ["R213"]),
                ("4.3", "Survey flown in Auto", "every waypoint within 3 m, lands "
                 "within 3 m of home", "T", ["R6", "R8"]),
                ("4.4", "GCS lost for 10 s in Auto", "mission continues", "T",
                 ["R144", "R278"]),
                ("4.5", "Radio lost in Auto", "RTL within 1 s, lands at home", "T",
                 ["R8", "R145"]),
                ("4.6", "Battery low in Auto", "SmartRTL, lands at home", "T",
                 ["R8", "R211"]),
                ("4.7", "Plan that crosses a 150 m fence", "RTL; overshoot "
                 "<= 25 m", "T", ["R146", "R279"]),
                ("4.8", "GNSS lost in Auto", "lands; no climb", "T",
                 ["R145", "R180"])]),
    dict(code="P5", name="Web ground control station", vehicle="RD-2 (SITL first)",
         goal="A browser ground station that shows RD-2, uploads missions and "
              "sends safe commands, tested against SITL and then RD-2.",
         specs=["heartbeat age shown; link lost after 3 s, commands refused (R165, "
                "R171)",
                "streams within a third of the radio (R166)",
                "upload, then download and compare (R167); acknowledged, confirmed "
                "commands (R168)",
                "localhost or VPN with a token; MAVLink 2 signing (R161, R171)"],
         lead_weeks=0, shared=[],
         bom=[("USB-serial adapter for a second link", 1, 400, 0.0,
               "ASSUMED; kit")],
         milestones=[
             ("M1", "Read a MAVLink stream, decode messages", 6, [], False, [17, 28]),
             ("M2", "Backend: router and WebSocket bridge", 10, ["M1"], False,
              [28, 30]),
             ("M3", "Frontend: map, attitude, battery, modes", 16, ["M2"], False,
              [3, 28]),
             ("M4", "Missions and fences: upload, verify", 10, ["M3"], False,
              [28, 34]),
             ("M5", "Parameters: view, edit, read back", 8, ["M3"], False, [25, 28]),
             ("M6", "Security: token, signing, confirmations", 8, ["M4", "M5"],
              False, [41]),
             ("M7", "Tests on SITL: lossy link, two drones", 8, ["M6"], False,
              [27, 31]),
             ("M8", "Watch-only, then commanding, with RD-2", 4, ["M7"], False,
              [40]),
             ("M9", "Report", 4, ["M8"], False, [43])],
         tests=[("5.1", "Attitude shown against the vehicle", "<= 250 ms behind, "
                 ">= 4 Hz", "T", []),
                ("5.2", "Link cut", "marked lost at 3 s, commands refused", "T",
                 ["R165", "R171"]),
                ("5.3", "Mission upload over a lossy link", "upload verified by "
                 "download", "T", ["R167"]),
                ("5.4", "Arm and Auto buttons", "need confirmation, wait for the "
                 "ACK", "T", ["R168"]),
                ("5.5", "Unsigned command from another computer", "refused", "T",
                 ["R161"]),
                ("5.6", "Telemetry bandwidth", "<= 846 B/s", "T", ["R166"])]),
    dict(code="P6", name="Vision precision landing and obstacle-aware navigation",
         vehicle="RD-2 + Pi 5",
         goal="Give RD-2 eyes: land on an ArUco pad to within a few centimetres "
              "and stop or steer round obstacles seen by a stereo camera.",
         specs=["Pi 5 companion, own 5 V supply, TELEM2 921,600 (R181, R182)",
                "global-shutter camera calibrated to 0.5 px (R196, R197)",
                "pad DICT_4X4_50, PLND on (R198, R199); frames stamped at exposure "
                "(R200)",
                "stereo depth to OBSTACLE_DISTANCE, BendyRuler, 3 m/s (R203, R215)"],
         lead_weeks=2, shared=[],
         bom=[("Raspberry Pi 5, 8 GB", 1, 8250, 46.0, "Ch 43 listed"),
              ("Active cooler", 1, 500, 14.0, "Ch 43"),
              ("5 V 5 A converter", 1, 900, 15.0, "Ch 43"),
              ("Companion mount and cables", 1, 400, 10.0, "Ch 43"),
              ("Global-shutter camera, IMX296", 1, 4800, 25.0, "ASSUMED"),
              ("M12 lens 3.2 mm", 1, 800, 8.0, "ASSUMED"),
              ("Stereo depth camera, OAK-D Lite class", 1, 16000, 61.0, "ASSUMED"),
              ("Rangefinder TFmini-S (back in, R102)", 1, 3800, 5.0, "Ch 43"),
              ("Landing pad, printed 0.67 m", 1, 300, 0.0, "ASSUMED; kit"),
              ("Soft obstacles: foam poles, balloons", 1, 500, 0.0,
               "ASSUMED; kit")],
         milestones=[
             ("M1", "Order parts", 1, [], False, [43]),
             ("M2", "Pi 5 bring-up: container, router, timesync", 10, ["M1"], True,
              [30]),
             ("M3", "Camera calibration", 6, ["M2"], True, [32]),
             ("M4", "ArUco landing in SITL (Lab 32)", 10, [], False, [31, 32]),
             ("M5", "Exposure stamps, delay measured", 6, ["M3"], True, [32, 35]),
             ("M6", "Precision landings from 10 m", 8, ["M4", "M5"], True, [32, 40]),
             ("M7", "Stereo depth to OBSTACLE_DISTANCE, SITL first", 12, ["M2"],
              True, [33, 34]),
             ("M8", "Avoidance tests with soft obstacles", 8, ["M7"], True, [34, 41]),
             ("M9", "Report", 4, ["M6", "M8"], False, [43])],
         tests=[("6.1", "Held-out calibration views", "reprojection <= 0.5 px", "T",
                 ["R197"]),
                ("6.2", "Pad found from 10 m to 1 m", ">= 97.5 % of frames", "T",
                 ["R198"]),
                ("6.3", "Ten precision landings", "all within 0.10 m of the pad "
                 "centre in wind up to 6 m/s", "T", ["R199"]),
                ("6.4", "Camera unplugged in Guided", "companion sends zero "
                 "velocity, then asks for Loiter", "T", ["R187"]),
                ("6.5", "Pole ahead at 3 m/s", ">= 2 m clear, never above 3 m/s",
                 "T", ["R215"]),
                ("6.6", "Clock offset companion-FC", "<= 50 ms, alarmed above",
                 "T", ["R184"]),
                ("6.7", "Mass with the companion", "<= 2,000 g", "I", ["R1"])]),
    dict(code="P7", name="Fixed-wing mapping UAV", vehicle="RD-3",
         goal="Build RD-3, the 2 m mapping aircraft, fly it under ArduPlane and "
              "map a field to the accuracy a client would accept.",
         specs=["3.188 kg, wing loading 62.5 N/m2, stall 9.2 m/s (R227)",
                "CG 64-89 mm, marks on the pod floor (R36, R228)",
                "TECS and L1 set as R233; auto landing R234; launch R236",
                "survey 120 m, GSD 2.35 cm, PPK, >= 5 GCPs (R177, R235, R252)"],
         lead_weeks=3, shared=["handset", "charger", "smoke", "clamp"],
         bom=rd3_bom(),
         milestones=[
             ("M1", "Requirements review, ArduPlane SITL rehearsal", 8, [], False,
              [6, 8, 31, 36]),
             ("M2", "Order parts", 2, ["M1"], False, [43]),
             ("M3", "Wing: cores, spar, skins, vacuum bag", 20, ["M2"], True, [9]),
             ("M4", "Pod, boom, tail; servos and linkages", 14, ["M2"], True,
              [9, 10]),
             ("M5", "Power, avionics, airspeed, bench", 10, ["M4"], True,
              [11, 12, 18, 39]),
             ("M6", "CG on the balance stand, throws, incidence", 4, ["M3", "M5"],
              True, [8, 36]),
             ("M7", "Range check, launch trials, first circuits", 10, ["M6"], True,
              [27, 36, 40]),
             ("M8", "TECS, L1 and landing tuning", 10, ["M7"], True, [23, 36, 40]),
             ("M9", "First survey, PPK and GCPs, the map", 12, ["M8"], True,
              [29, 35, 38]),
             ("M10", "Report", 4, ["M9"], False, [43])],
         tests=[("7.1", "Weigh and balance", "<= 3.5 kg; CG 64-89 mm", "I",
                 ["R36", "R227"]),
                ("7.2", "Control throws on a protractor", "as R231 +-1 deg", "I",
                 ["R231"]),
                ("7.3", "Bungee launch", "climbs away at >= 14 m/s, <= 3 g", "T",
                 ["R236"]),
                ("7.4", "Speed held in a 40 m climb", "14.9-16.8 m/s", "T",
                 ["R233"]),
                ("7.5", "Automatic landing", "touchdown <= 1 m/s, nose up", "T",
                 ["R234"]),
                ("7.6", "Endurance at 16 m/s, extrapolated in Wh", ">= 60 min",
                 "T", ["R65", "R272"]),
                ("7.7", "Map against check points", "horizontal RMSE <= 2 x "
                 "GSD, vertical <= 3 x GSD", "T", ["R177", "R252"])]),
    dict(code="P8", name="Quadplane VTOL", vehicle="RD-3Q",
         goal="Add RD-3Q's lift system to RD-3, hover it, then make the "
              "transitions both ways and fly a VTOL mapping mission.",
         specs=["quad X lift system on two booms, 4.146 kg (R239, R242)",
                "T/W >= 1.8 at 20 % charge (R240); boom mode checked (R241)",
                "Q_ parameters of R243, transitions of R244, descent <= 1.5 m/s "
                "(R245)",
                "first leg into the wind (R246); hover over clear ground only (R249)"],
         lead_weeks=3, shared=["stand", "tacho"],
         bom=rd3q_bom(),
         milestones=[
             ("M1", "Quadplane SITL rehearsal (Lab 37.4)", 6, [], False, [31, 37]),
             ("M2", "Order parts", 1, ["M1"], False, [43]),
             ("M3", "Lift motors on the stand at 3 charge levels", 6, ["M2"], True,
              [13, 14, 37]),
             ("M4", "Booms, mounts, wiring; tap test", 10, ["M2"], True,
              [9, 10, 19]),
             ("M5", "Hover tests, notch, weathervane", 8, ["M3", "M4"], True,
              [23, 24, 37]),
             ("M6", "Transitions at height, both ways", 8, ["M5"], True, [37, 40]),
             ("M7", "VTOL mapping mission and drills", 8, ["M6"], True,
              [37, 38, 41]),
             ("M8", "Report", 4, ["M7"], False, [43])],
         tests=[("8.1", "Thrust stand at 100/50/20 % charge", "T/W >= 1.8 at "
                 "20 %", "T", ["R240"]),
                ("8.2", "Tap test of each boom", "mode outside +-10 % of hover "
                 "rpm, or strut", "T", ["R241"]),
                ("8.3", "Weigh and balance", "<= 4.2 kg; rotor share 0.48-0.52",
                 "I", ["R242"]),
                ("8.4", "Forward transition at height", "<= 12 s and <= 100 m",
                 "T", ["R244"]),
                ("8.5", "Vertical descent", "never faster than 1.5 m/s", "T",
                 ["R245"]),
                ("8.6", "Cruise motor cut in cruise", "returns on VTOL with the "
                 "20 % reserve", "D", ["R248"])]),
    dict(code="P9", name="Multi-drone fleet: SITL to a small real fleet",
         vehicle="RD-2 + two FQ",
         goal="Fly three drones as one fleet: first ten in SITL, then RD-2 and "
              "two small GNSS quads, each with its own safety pilot.",
         specs=["unique MAV_SYSID painted on, one router, alarms on duplicate IDs "
                "(R164, R169, R172)",
                "goals by CAPT, paths >= 2 sqrt(2) R + 1 m apart (R217)",
                "one remote pilot per drone with an RTL switch (R218)",
                "every drone registered and insured (R286)"],
         lead_weeks=3, shared=["handset", "charger"],
         bom=FLEET_QUAD + FLEET_QUAD + [
             ("Wi-Fi access point for the fleet network", 1, 2500, 0.0,
              "ASSUMED; kit"),
             ("Handsets for the second and third safety pilots", 2, 7000, 0.0,
              "ASSUMED; kit")],
         milestones=[
             ("M1", "Ten drones in SITL (Labs 28, 34)", 10, [], False, [28, 31, 34]),
             ("M2", "Order parts", 1, ["M1"], False, [43]),
             ("M3", "Build two fleet quads", 16, ["M2"], True, [9, 13, 14, 39]),
             ("M4", "Configure, IDs, router, bench", 8, ["M3"], True, [25, 28, 30]),
             ("M5", "Each quad's own flight tests", 8, ["M4"], True, [40]),
             ("M6", "Two then three drones: formations, CAPT", 10, ["M5"], True,
              [34, 41, 42]),
             ("M7", "Report", 4, ["M6"], False, [43])],
         tests=[("9.1", "Ten drones in SITL, CAPT goals", "no pair closer than "
                 "the safe distance", "A", ["R217"]),
                ("9.2", "Two drones, same SYSID", "alarm raised", "T", ["R172"]),
                ("9.3", "Command to the selected drone", "only that drone acts",
                 "T", ["R172"]),
                ("9.4", "Router filtering", "each link carries its own drone",
                 "T", ["R169"]),
                ("9.5", "Each pilot's RTL switch", "takes its drone home at once",
                 "T", ["R218"]),
                ("9.6", "Registration of every drone", "UIN on each airframe", "I",
                 ["R286"])]),
]
# Projects that must be finished first (the vehicle or the skill is needed)
NEEDS = {"P3": ["P1"], "P4": ["P2"], "P5": ["P4"], "P6": ["P4"], "P7": ["P2"],
         "P8": ["P7"], "P9": ["P4", "P5"]}
ORDER = ["P1", "P2", "P3", "P4", "P5", "P6", "P7", "P8", "P9"]


# --------------------------------------------------------------------- per project
def costs(p, bought):
    """New parts, flown mass, and shared items bought here for the first time."""
    parts = sum(q * rs for _, q, rs, _, _ in p["bom"])
    mass = sum(q * g for _, q, _, g, _ in p["bom"])
    first = [k for k in p["shared"] if k not in bought]
    bought.update(first)
    shared = sum(SHARED[k][1] for k in first)
    assumed = sum(q * rs for _, q, rs, _, src in p["bom"]
                  if src.startswith("ASSUMED"))
    aircraft = sum(q * rs for _, q, rs, _, src in p["bom"] if "kit" not in src)
    return dict(parts=parts, aircraft=aircraft, kit=parts - aircraft, shared=shared,
                total=parts + shared,
                first_shared=first, mass_g=round(mass, 1),
                assumed_share=round(assumed / parts, 3) if parts else 0.0)


def critical_path(p):
    """Longest chain of hours through the milestones (work alone, no waiting)."""
    ms = {m[0]: m for m in p["milestones"]}
    memo = {}

    def finish(k):
        if k not in memo:
            memo[k] = ms[k][2] + max((finish(q) for q in ms[k][3]), default=0)
        return memo[k]
    end = max(ms, key=finish)
    chain, k = [end], end
    while ms[k][3]:
        k = max(ms[k][3], key=finish)
        chain.insert(0, k)
    return finish(end), chain


# --------------------------------------------------------------------- the programme
def schedule(overlap=True, order=None):
    """One person, 2 h a day, 6 days a week. A milestone may start when its
    predecessors are done, its project's NEEDS are finished and, if it needs the
    parts, `lead_weeks` after the project's "Order parts" milestone. Each day the
    first ready milestone in ORDER is worked on. With overlap=False a project
    starts only when the previous one in ORDER is finished (the plain way).
    `order` plans a path of fewer projects (Section 44.11)."""
    ORDER_ = order or ORDER
    P = {p["code"]: p for p in PROJECTS}
    left = {(c, m[0]): m[2] for c in ORDER_ for m in P[c]["milestones"]}
    done, start, end, ordered = {}, {}, {}, {}
    day, spent = 0, []
    while left:
        day += 1
        if day > 5000:
            raise RuntimeError("schedule does not finish")
        hours = HOURS_PER_DAY if day % 7 else 0          # one day off a week
        while hours > 0 and left:
            pick = None
            for c in ORDER_:                              # 1. order parts the moment
                if not overlap and any(k[0] == c2 for k in left    # you may
                                       for c2 in ORDER_[:ORDER_.index(c)]):
                    break
                if overlap and not any(k[0] == n for n in NEEDS.get(c, [])
                                       for k in left):
                    for m in P[c]["milestones"]:
                        if (m[1].startswith("Order parts") and (c, m[0]) in left
                                and all((c, q) in done for q in m[3])):
                            pick = (c, m[0])
                            break
                if pick:
                    break
            for c in ORDER_ if pick is None else []:      # 2. otherwise, in order
                if not overlap and any(k[0] == c2 for k in left
                                       for c2 in ORDER_[:ORDER_.index(c)]):
                    break
                if any(k[0] == n for n in NEEDS.get(c, []) for k in left):
                    continue
                for m in P[c]["milestones"]:
                    key = (c, m[0])
                    if key not in left:
                        continue
                    if any((c, q) not in done for q in m[3]):
                        continue
                    if m[4]:
                        o = ordered.get(c)
                        if o is None or day < o + 7 * P[c]["lead_weeks"]:
                            continue
                    pick = key
                    break
                if pick:
                    break
            if pick is None:
                break                                    # waiting for parts
            h = min(hours, left[pick])
            left[pick] -= h
            hours -= h
            start.setdefault(pick[0], day)
            spent.append((day, pick[0], h))
            if left[pick] <= 1e-9:
                del left[pick]
                done[pick] = day
                name = next(m[1] for m in P[pick[0]]["milestones"] if m[0] == pick[1])
                if name.startswith("Order parts"):
                    ordered[pick[0]] = day
                if not any(k[0] == pick[0] for k in left):
                    end[pick[0]] = day
    weeks = {c: (start[c] / 7, end[c] / 7) for c in ORDER_}
    idle = sum(1 for d in range(1, day + 1) if d % 7 and
               not any(s[0] == d for s in spent))
    return dict(days=day, weeks=round(day / 7, 1), months=round(day / 30.44, 1),
                span={c: [round(a, 1), round(b, 1)] for c, (a, b) in weeks.items()},
                idle_days=idle, ordered={c: round(d / 7, 1) for c, d in ordered.items()})


def cash(plan):
    """Money spent by week: each project's parts on its order day, shared items at
    the first project that needs them."""
    bought, flows = set(), []
    for c in ORDER:
        p = next(q for q in PROJECTS if q["code"] == c)
        k = costs(p, bought)
        flows.append((plan["ordered"].get(c, plan["span"][c][0]), k["total"], c))
    flows.sort()
    total, curve = 0, []
    for w, rs, c in flows:
        total += rs
        curve.append((w, total, c))
    return curve


def coverage():
    used = {}
    for p in PROJECTS:
        for m in p["milestones"]:
            for ch in m[5]:
                used.setdefault(ch, set()).add(p["code"])
    missing = [c for c in range(1, 44) if c not in used]
    return {c: sorted(v) for c, v in sorted(used.items())}, missing


def trace_tests():
    log = {r["id"]: r for r in T43.read_log()} if T43.UP_TO is None else None
    if log is None:                       # Lab 43.1 stops at R295; read everything
        keep, T43.UP_TO = T43.UP_TO, None
        log = {r["id"]: r for r in T43.read_log()}
        T43.UP_TO = keep
    out, missing, new = [], [], []
    for p in PROJECTS:
        for tid, what, crit, meth, refs in p["tests"]:
            ids = [int(r[1:]) for r in refs]
            bad = [r for r in ids if r not in log]
            missing += [f"{p['code']} {tid} R{r}" for r in bad]
            if not refs:
                new.append(f"{p['code']} {tid}")
            out.append(dict(project=p["code"], id=tid, what=what, crit=crit,
                            method=meth, refs=refs,
                            drones=sorted({log[r]["drone"] for r in ids if r in log})))
    return out, missing, new


def hover_p1():
    """P1's sizing check (Worked example 44.2): momentum theory with a figure of
    merit, for the flown mass of its BOM."""
    p = PROJECTS[0]
    m = sum(q * g for _, q, _, g, _ in p["bom"]) / 1000
    rho, d, fm, eta = 1.225, 3 * 0.0254, 0.50, 0.75       # FM and motor+ESC ASSUMED
    T = m * 9.81 / 4
    A = math.pi * (d / 2) ** 2
    p_ideal = T ** 1.5 / math.sqrt(2 * rho * A)
    p_shaft = 4 * p_ideal / fm
    p_elec = p_shaft / eta
    wh = 3 * 3.7 * 0.450 * 0.8                             # 3S 450 mAh, 80 % used
    return dict(mass_kg=round(m, 4), thrust_n=round(T, 3), disc_m2=round(A, 5),
                p_ideal_w=round(p_ideal, 2), p_shaft_w=round(p_shaft, 1),
                p_elec_w=round(p_elec, 1), wh=round(wh, 2),
                minutes=round(wh / p_elec * 60, 1),
                amps=round(p_elec / (3 * 3.7), 2))


PATHS = {   # Section 44.11: four shorter ways through the projects
    "firmware": ["P1", "P3"],
    "autonomy": ["P2", "P4", "P5", "P6"],
    "aircraft": ["P2", "P7", "P8"],
    "fleet": ["P2", "P4", "P5", "P9"],
}


def path_cost(codes):
    """Hours, money (workshop items bought by the first project that uses them)
    and calendar time of a path, planned with overlap."""
    bought, money, hours = set(), 0, 0
    for c in codes:
        p = next(q for q in PROJECTS if q["code"] == c)
        money += costs(p, bought)["total"]
        hours += sum(m[2] for m in p["milestones"])
    plan = schedule(True, codes)
    return dict(projects=codes, hours=hours, total=money, weeks=plan["weeks"],
                months=plan["months"], idle_days=plan["idle_days"])


def main():
    bought, rows = set(), []
    for c in ORDER:
        p = next(q for q in PROJECTS if q["code"] == c)
        k = costs(p, bought)
        hrs = sum(m[2] for m in p["milestones"])
        cp, chain = critical_path(p)
        rows.append(dict(code=c, name=p["name"], vehicle=p["vehicle"], hours=hrs,
                         weeks=round(hrs / H_WEEK, 1), critical_hours=cp,
                         chain=chain, tests=len(p["tests"]),
                         chapters=sorted({ch for m in p["milestones"] for ch in m[5]}),
                         lead_weeks=p["lead_weeks"], bom_lines=len(p["bom"]), **k))
    plan = schedule(True)
    plain = schedule(False)
    cov, missing = coverage()
    tests, bad_refs, new = trace_tests()
    meth = {}
    for t in tests:
        meth[t["method"]] = meth.get(t["method"], 0) + 1
    out = dict(
        projects=rows, hours=sum(r["hours"] for r in rows),
        parts=sum(r["parts"] for r in rows), shared=sum(r["shared"] for r in rows),
        total=sum(r["total"] for r in rows),
        shared_items={k: v for k, v in SHARED.items()},
        plan=plan, plain=plain, saved_weeks=round(plain["weeks"] - plan["weeks"], 1),
        cash=cash(plan), coverage={str(k): v for k, v in cov.items()},
        missing_chapters=missing, tests=tests, bad_refs=bad_refs, new_tests=new,
        methods=meth, hover_p1=hover_p1(),
        p2_vs_r10=dict(parts=rows[1]["parts"], aircraft=rows[1]["aircraft"],
                       rd2s=B43.roll("study", B43.SUBS)["cost"],
                       radio=next(i[4] for i in B43.BOM["RD2-400 Avionics"]
                                  if i[0] == "RD2-405")),
        p6_mass=round(rows[1]["mass_g"] + rows[5]["mass_g"], 1),
        paths={k: path_cost(v) for k, v in PATHS.items()},
        boms={p["code"]: p["bom"] for p in PROJECTS})
    RES.mkdir(exist_ok=True)
    (RES / "projects.json").write_text(json.dumps(out, indent=1))
    lines = ["# Lab 44.1 results", "",
             "| Project | Vehicle | Hours | Weeks | Parts Rs | Shared Rs | Mass g | "
             "Tests |", "|---|---|---|---|---|---|---|---|"]
    for r in rows:
        lines.append(f"| {r['code']} {r['name']} | {r['vehicle']} | {r['hours']} | "
                     f"{r['weeks']} | {r['parts']:,} | {r['shared']:,} | "
                     f"{r['mass_g']} | {r['tests']} |")
    lines += ["", f"All nine: {out['hours']} h, Rs {out['total']:,} "
              f"(parts {out['parts']:,}, shared {out['shared']:,}).",
              f"Plan with overlap: {plan['weeks']} weeks ({plan['months']} months), "
              f"idle days {plan['idle_days']}; one after another: {plain['weeks']} "
              f"weeks, idle days {plain['idle_days']}.",
              f"Chapters used: {len(cov)} of 43; missing {missing}.",
              f"Tests: {len(tests)} ({meth}); new (no requirement yet): {new}; "
              f"bad references: {bad_refs}."]
    (RES / "projects.md").write_text("\n".join(lines) + "\n")
    for line in lines:
        print(line)
    print("hover P1", out["hover_p1"])
    print("P2", out["p2_vs_r10"], "P6 mass", out["p6_mass"])
    for r in rows:
        print(r["code"], "critical", r["critical_hours"], r["chain"], "first shared",
              r["first_shared"], "assumed", r["assumed_share"])
    print("plan", plan)
    print("plain", plain)
    for k, v in out["paths"].items():
        print("path", k, v)


if __name__ == "__main__":
    main()
