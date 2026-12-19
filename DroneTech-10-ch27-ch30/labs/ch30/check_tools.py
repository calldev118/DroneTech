"""Section 30.9: check the chapter's code and numbers against the sources and each other.

    tools/sitl/venv/bin/python labs/ch30/check_tools.py      # a few seconds (labs run once)

 1  the messages we built from PX4's .msg files serialise to exactly PX4's CDR sizes, and
    our topic names follow PX4's rule ("rt/" + name + "_v<version>")
 2  QoS, timeouts and defaults in the text = the source excerpts (PX4 v1.18.0, ArduPilot
    4.7.3, ROS 2 Jazzy, Cyclone DDS) and the labs used the same values
 3  Linux timing: the run order and the "missed a whole period" counts
 4  DDS: best effort delivers about (1 - p); a big image needs all its fragments,
    (1 - p)^N; reliable delivers all at 0-10 % loss; the late joiner and the QoS mismatch
 5  offboard: PX4's rule (1.0 s), stays at 1.25 Hz, drops out at 0.8 Hz, stale stamps
    refused; the companion stop; ArduPilot's GUID_TIMEOUT runs
 6  time sync: the 30 ms/s climb and the reset period agree with PX4's filter model
 7  companion budget: the base case is Chapter 14's RD-2 (27.82 / 22.03 min, 1,897.6 g)
 8  serial bandwidth and frames (Worked examples 30.7, 30.10 and 30.11)
 9  the opening story's quotations are in the saved source text
"""
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
RES, SRC = HERE / "results", HERE / "sources"
OK = []


def check(name, cond, detail=""):
    OK.append(bool(cond))
    print(f"{'PASS' if cond else 'FAIL'}  {name}" + (f"   [{detail}]" if detail else ""))


def j(name):
    return json.loads((RES / name).read_text())


def has(fname, *texts):
    t = (SRC / fname).read_text()
    return all(x in t for x in texts)


def main():
    # 1  PX4 messages
    import px4dds as P
    from cyclonedds.idl import IdlStruct  # noqa: F401
    sizes = {}
    for name in ("OffboardControlMode", "TrajectorySetpoint", "VehicleCommand",
                 "VehicleCommandAck", "VehicleStatus", "VehicleLocalPosition", "VehicleOdometry"):
        cls = P.msg_class(name)
        ours = len(cls().serialize()) - 4                     # minus the 4-byte CDR header
        sizes[name] = (ours, P.px4_cdr_size(P.snake(name)))
    check("1 our CDR sizes = PX4's ucdr sizes for the 7 messages we use",
          all(a == b for a, b in sizes.values()),
          ", ".join(f"{k} {a}" for k, (a, b) in sizes.items()))
    check("1 topic names: rt/fmu/out/vehicle_status_v4, rt/fmu/in/trajectory_setpoint",
          P.topic_name("/fmu/out/vehicle_status", "VehicleStatus") == "rt/fmu/out/vehicle_status_v4"
          and P.topic_name("/fmu/in/trajectory_setpoint", "TrajectorySetpoint")
          == "rt/fmu/in/trajectory_setpoint")

    # 2  sources
    check("2 PX4 writers TRANSIENT_LOCAL + BEST_EFFORT, readers VOLATILE + BEST_EFFORT",
          has("px4-1.18.0.txt", ".durability = UXR_DURABILITY_TRANSIENT_LOCAL",
              ".durability = UXR_DURABILITY_VOLATILE", ".reliability = UXR_RELIABILITY_BEST_EFFORT"))
    check("2 offboard signal = a mode flag AND newer than COM_OF_LOSS_T",
          has("px4-1.18.0.txt", "_param_com_of_loss_t.get() * 1_s",
              "offboard_control_mode.position && reporter.failsafeFlags().local_position_invalid"))
    off = j("offboard.json")
    check("2 PX4 params as flown: COM_OF_LOSS_T 1.0, COM_OBL_RC_ACT 0, COM_FAIL_ACT_T 5.0",
          off["params"]["COM_OF_LOSS_T"] == 1.0 and off["params"]["COM_OBL_RC_ACT"] == 0
          and off["params"]["COM_FAIL_ACT_T"] == 5.0 and off["params"]["UXRCE_DDS_DOM_ID"] == 42)
    check("2 incoming stamps: min(stamp - offset, now); outgoing: stamp + offset",
          has("px4-1.18.0.txt", "math::min(topic.{0} - time_offset, hrt_absolute_time())",
              "timestamp_adjusted = topic.timestamp + time_offset"))
    check("2 PX4 filter: 100 ms deviation, 10 in a row, sync each second",
          has("px4-1.18.0.txt", "MAX_DEVIATION_SAMPLE = 100_ms",
              "MAX_CONSECUTIVE_HIGH_DEVIATION = 10", "hrt_elapsed_time(&last_sync_session) > 1_s"))
    check("2 ArduPilot GUID_TIMEOUT default 3.0 s, 0.1-5, velocity/accel/angle/rate only",
          has("ardupilot-4.7.3.txt", 'guided_timeout, 3.0)', "@Range: 0.1 5",
              "Only applicable during any combination of velocity"))
    check("2 ROS 2 Jazzy: sensor_data = KEEP_LAST 5 BEST_EFFORT; default = KEEP_LAST 10 RELIABLE",
          has("ros2-jazzy.txt", "RMW_QOS_POLICY_HISTORY_KEEP_LAST,\n   28    5,\n"
              "   29    RMW_QOS_POLICY_RELIABILITY_BEST_EFFORT",
              "   54    10,\n   55    RMW_QOS_POLICY_RELIABILITY_RELIABLE"))
    check("2 Cyclone: FragmentSize 1344 B, XmitLossiness per thousand",
          has("cyclonedds-options.txt", "The default value is: `1344 B`", "samples per thousand"))

    # 3  Linux
    lx = j("linux.json")["runs"]
    check("3 timer slack 1 ns halves the median (C): 102.6 -> 54.7 us",
          lx["c_slack_1ns"]["median_us"] < 0.6 * lx["c_default_slack"]["median_us"],
          f"{lx['c_default_slack']['median_us']} -> {lx['c_slack_1ns']['median_us']} us")
    check("3 every run missed at least one whole 1 ms period (no hard real time)",
          all(r["missed_period"] > 0 for r in lx.values()),
          ", ".join(f"{k} {r['missed_period']}" for k, r in lx.items()))
    check("3 SCHED_FIFO refused on this server", "SCHED_FIFO refused" in lx["c_slack_1ns"]["log"])

    # 4  DDS
    d = j("dds.json")
    pose = d["pose"]
    be = [pose[f"best_effort_loss{p}pct"]["delivered_pct"] for p in (0, 10, 30)]
    check("4 best effort delivers about 1 - p (within 3 points)",
          all(abs(b - 100 * (1 - p)) < 3 for b, p in zip(be, (0, .1, .3))), f"{be}")
    check("4 reliable: 100 % at 0 and 10 % loss, > 95 % at 30 % (in 10 s)",
          pose["reliable_loss0pct"]["delivered_pct"] == 100
          and pose["reliable_loss10pct"]["delivered_pct"] == 100
          and pose["reliable_loss30pct"]["delivered_pct"] > 95)
    img = d["image"]
    frags = math.ceil((640 * 480 + 60) / 1344)       # 1,344 B fragments (Cyclone default)
    n_def, n_small = math.ceil(frags / 10), frags      # 10 fit a 14,720 B packet; 1 fits 1,400 B
    th_def, th_small = 100 * 0.99 ** n_def, 100 * 0.99 ** n_small
    check("4 best-effort images follow (0.99)^N within 10 points",
          abs(img["best_effort_defaultB"]["delivered_pct"] - th_def) < 10
          and abs(img["best_effort_1400B"]["delivered_pct"] - th_small) < 10,
          f"N {n_def}: {img['best_effort_defaultB']['delivered_pct']} vs {th_def:.0f}; "
          f"N {n_small}: {img['best_effort_1400B']['delivered_pct']} vs {th_small:.0f}")
    check("4 reliable images all delivered",
          img["reliable_defaultB"]["delivered_pct"] == 100 and img["reliable_1400B"]["delivered_pct"] == 100)
    check("4 late joiner: volatile 0, transient_local 1",
          d["late_joiner"]["volatile"]["late_subscriber_received"] == 0
          and d["late_joiner"]["transient_local"]["late_subscriber_received"] == 1)
    inc = d["incompatible"]
    check("4 best-effort writer + reliable reader: nothing, incompatible QoS (policy 11)",
          inc["pub_best_effort_sub_reliable"]["received"] == 0
          and inc["pub_best_effort_sub_reliable"]["incompatible_policy_id"] == 11
          and inc["pub_reliable_sub_best_effort"]["delivered_pct"] == 100)

    # 5  offboard and guided
    dg = off["degraded"]
    check("5 1.25 Hz (0.8 s gaps) stays in Offboard", dg[0]["stayed_offboard"])
    check("5 0.8 Hz (1.25 s gaps) drops to Position each gap",
          not dg[1]["stayed_offboard"] and sum(m[1] == "Position" for m in dg[1]["modes"]) >= 4)
    check("5 10 Hz with stamps 1.5 s old: refused at once (< 0.2 s)",
          dg[2]["modes"][0][1] == "Position" and dg[2]["modes"][0][0] < 0.2)
    cs = off["companion_stop"]
    check("5 companion stops at 3.3 m/s: Position after about 1 s, stopped within 7.5 m",
          0.9 < cs["mode_changes"][0][0] < 1.3 and cs["travel_until_stopped_m"] < 7.5,
          f"{cs['mode_changes'][0][0]} s, {cs['travel_until_stopped_m']} m")
    g = {(r["guid_timeout"], r["position_target"]): r for r in j("guided.json")["runs"]}
    a, b, c = g[(3.0, False)], g[(0.5, False)], g[(3.0, True)]
    check("5 ArduPilot: braking starts after the timeout (3.0 -> ~3.5 s; 0.5 -> ~1.0 s)",
          3.0 <= a["braking_starts_after_s"] < 4.2 and 0.5 <= b["braking_starts_after_s"] < 1.5,
          f"{a['braking_starts_after_s']} s, {b['braking_starts_after_s']} s")
    check("5 a position target is not timed out: RD-2 flies all 40 m",
          abs(c["final_east_m"] - 40) < 0.5, f"{c['final_east_m']} m")

    # 6  time sync
    ts = j("timesync.json")
    check("6 age climbs 28-34 ms/s; PX4's clock at ~97 % of ours",
          28 < ts["slope_ms_per_s"] < 34, f"{ts['slope_ms_per_s']} ms/s")
    check("6 reset period within 1.5 s of the model (100/slope + 11 s)",
          abs(ts["reset_period_s"] - ts["model"]["reset_after_s"]) < 1.5,
          f"{ts['reset_period_s']} s vs {ts['model']['reset_after_s']} s")
    check("6 just after a reset the age is a few ms: the real delay",
          ts["true_delay_ms_median_of_minima"] < 5, f"{ts['true_delay_ms_median_of_minima']} ms")

    # 7  companion budget
    cp = j("companion.json")
    base = cp["rd2_base"]
    check("7 base case = Chapter 14 RD-2: 1,897.6 g, 27.82 / 22.03 min",
          base["mass_g"] == 1897.6 and base["t20_new_min"] == 27.82
          and base["t20_eol_min"] == 22.03)
    bd = {b["name"]: b for b in cp["boards"]}
    check("7 the Pi 5 keeps R1 and R3; the Orin Nano Super breaks R1",
          bd["Raspberry Pi 5"]["meets_r1"] and bd["Raspberry Pi 5"]["meets_r3_eol"]
          and not bd["Jetson Orin Nano Super, 15 W"]["meets_r1"])

    # 8  bandwidth and frames
    tot = sum(P.px4_cdr_size(P.snake(t)) * r for _, t, r in P.out_topics() if r)
    check("8 PX4's rate-limited outputs need about 49 kB/s: fits 921,600 baud (92 kB/s), "
          "not 115,200", 45_000 < tot < 55_000 and tot < 92_160 and tot > 11_520, f"{tot} B/s")
    tf = j("tf.json")
    check("8 heading 060 (NED) = yaw 30 deg (ENU); both routes agree",
          tf["conversion"]["yaw_enu_deg"] == 30.0
          and tf["conversion"]["forward_enu"] == tf["conversion"]["forward_enu_from_ned"])
    check("8 camera target -> map (13.414, 4.5, 2.69) ENU -> PX4 (4.5, 13.414, -2.69) NED",
          tf["tree"]["target_map_enu"] == [13.414, 4.5, 2.69]
          and tf["tree"]["setpoint_ned"] == [4.5, 13.414, -2.69])

    # 9  story
    check("9 the Flight 6 quotations are in the saved source text",
          has("web-facts.md", "Approximately 54 seconds into the flight",
              "Ingenuity muscled through the situation", "within approximately 16 feet (5 meters)"))

    print(f"\n{sum(OK)} of {len(OK)} checks pass")
    sys.exit(0 if all(OK) else 1)


if __name__ == "__main__":
    main()
