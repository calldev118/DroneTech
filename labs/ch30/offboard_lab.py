"""Lab 30.3: a companion computer flies RD-2 in PX4 over uXRCE-DDS, then stops talking.

    tools/sitl/venv/bin/python labs/ch30/offboard_lab.py        # about 4 min

Four programs run on this computer, all on the loopback interface:
  PX4 v1.18 SIH   RD-2 as in Chapter 25 (labs/ch28/sim28.py); its uxrce_dds_client
                  connects to UDP 8888; ROS_DOMAIN_ID=42 sets its DDS domain
  the agent       Micro XRCE-DDS Agent v3.0.2 (tools/dds), Fast DDS 3.1 on 127.0.0.1 only
                  (fastdds_localhost.xml)
  a pilot         MAVLink heartbeats and centred sticks on the ground-station link, like a
                  safety pilot's radio that is switched on but not touched
  the companion   this program: a Cyclone DDS participant using PX4's own message types
                  (px4dds.py), exactly the samples a ROS 2 node with px4_msgs would send
Steps:
  1 discovery: how long until PX4's first vehicle_status sample arrives
  2 round trip: 20 VehicleCommands (set Position mode, on the ground) and their acks
  3 flight: setpoints at 10 Hz; arm, Offboard, climb to 5 m, a 10 m square
  4 a struggling companion, hovering (PX4's rule, offboardCheck.cpp: the last
    offboard_control_mode must be younger than COM_OF_LOSS_T): its stream slows to
    1.25 Hz, then to 0.8 Hz; then 10 Hz again but with time stamps 1.5 s old (a wrong
    clock); after each drop-out it takes Offboard back at 10 Hz
  5 3 m/s east by velocity setpoints, then the companion's program stops: what PX4 does
  6 landing by a VehicleCommand
Writes results/offboard.json and results/offboard.mcap (the run as a ROS 2 bag file:
PX4's local position and status, and our setpoints, as CDR with ros2msg schemas).
"""
import json
import math
import os
import socket
import struct
import subprocess
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(ROOT / "labs" / "ch28"))
os.environ.setdefault("CYCLONEDDS_URI", "")
import ddsnet                                    # noqa: E402
os.environ["CYCLONEDDS_URI"] = ddsnet.cyclone_xml()
import px4dds as P                               # noqa: E402
import sim28                                     # noqa: E402

RES = HERE / "results"
AGENT = ROOT / "tools" / "dds" / "run_agent.sh"
RUN = ROOT / "tools" / "sitl" / "run-ch30"
NAN = float("nan")


def now_us():
    return time.time_ns() // 1000


class Companion:
    """Our offboard program: reads PX4's status and position, sends setpoints and commands."""

    def __init__(self, bag_path):
        from cyclonedds.core import Policy, Qos
        from cyclonedds.domain import DomainParticipant
        from cyclonedds.pub import DataWriter
        from cyclonedds.sub import DataReader
        from cyclonedds.topic import Topic
        from mcap.writer import Writer
        self.dp = DomainParticipant(ddsnet.DOMAIN)
        # PX4's writers are best effort (utilities.hpp); a reliable reader would never match
        q_in = Qos(Policy.Reliability.BestEffort, Policy.Durability.Volatile,
                   Policy.History.KeepLast(20))
        q_out = Qos(Policy.Reliability.BestEffort, Policy.Durability.Volatile,
                    Policy.History.KeepLast(1))

        def topic(path, name):
            return Topic(self.dp, P.topic_name(path, name), P.msg_class(name))
        self.r = {k: DataReader(self.dp, topic(p, n), qos=q_in) for k, p, n in (
            ("status", "/fmu/out/vehicle_status", "VehicleStatus"),
            ("lpos", "/fmu/out/vehicle_local_position", "VehicleLocalPosition"),
            ("ack", "/fmu/out/vehicle_command_ack", "VehicleCommandAck"),
            ("odom", "/fmu/out/vehicle_odometry", "VehicleOdometry"))}
        self.w = {k: DataWriter(self.dp, topic(p, n), qos=q_out) for k, p, n in (
            ("ocm", "/fmu/in/offboard_control_mode", "OffboardControlMode"),
            ("sp", "/fmu/in/trajectory_setpoint", "TrajectorySetpoint"),
            ("cmd", "/fmu/in/vehicle_command", "VehicleCommand"))}
        self.status = self.lpos = None
        self.acks, self.odom_lat_ms, self.trace, self.modes, self.odom_age = [], [], [], [], []
        self.t0 = time.monotonic()
        # the bag: the same layout rosbag2 writes to an MCAP file
        self.bagf = open(bag_path, "wb")
        self.bag = Writer(self.bagf)
        self.bag.start(profile="ros2", library="labs/ch30/offboard_lab.py")
        self.ch = {}
        for key, path, name in (("lpos", "/fmu/out/vehicle_local_position", "VehicleLocalPosition"),
                                ("status", "/fmu/out/vehicle_status", "VehicleStatus"),
                                ("sp", "/fmu/in/trajectory_setpoint", "TrajectorySetpoint")):
            sid = self.bag.register_schema(name=f"px4_msgs/msg/{name}", encoding="ros2msg",
                                           data=P.msg_file(name).read_bytes())
            self.ch[key] = self.bag.register_channel(topic="/" + P.topic_name(path, name)[3:],
                                                     message_encoding="cdr", schema_id=sid)

    def t(self):
        return time.monotonic() - self.t0

    def record(self, key, sample):
        ns = time.time_ns()
        self.bag.add_message(channel_id=self.ch[key], log_time=ns, publish_time=ns,
                             data=sample.serialize())

    def poll(self):
        for s in self.r["status"].take(N=50):
            if self.status is None or s.nav_state != self.status.nav_state \
                    or s.arming_state != self.status.arming_state:
                self.modes.append((round(self.t(), 3), P.NAV_STATE.get(s.nav_state, s.nav_state),
                                   s.arming_state == P.ARMED, bool(s.failsafe),
                                   P.NAV_STATE.get(s.nav_state_user_intention,
                                                   s.nav_state_user_intention)))
            self.status = s
            self.record("status", s)
        for s in self.r["lpos"].take(N=50):
            self.lpos = s
            self.record("lpos", s)
            self.trace.append((round(self.t(), 3), s.x, s.y, s.z, s.vx, s.vy, s.vz,
                               self.status.nav_state if self.status else -1))
        for s in self.r["odom"].take(N=200):
            self.odom_lat_ms.append((now_us() - s.timestamp) / 1000.0)
            self.odom_age.append((round(self.t(), 3), (now_us() - s.timestamp) / 1000.0,
                                  (s.timestamp - s.timestamp_sample) / 1000.0))
        for s in self.r["ack"].take(N=20):
            self.acks.append((round(self.t(), 3), s.command, P.RESULT.get(s.result, s.result)))

    def send_mode_signal(self, kind="position", stamp_offset_us=0):
        m = P.msg_class("OffboardControlMode")(timestamp=now_us() - stamp_offset_us)
        setattr(m, kind, True)
        self.w["ocm"].write(m)

    def send_setpoint(self, pos=(NAN, NAN, NAN), vel=(NAN, NAN, NAN), yaw=0.0, stamp_offset_us=0):
        m = P.msg_class("TrajectorySetpoint")(timestamp=now_us() - stamp_offset_us,
                                              position=list(pos), velocity=list(vel),
                                              acceleration=[NAN] * 3, jerk=[NAN] * 3,
                                              yaw=yaw, yawspeed=NAN)
        self.w["sp"].write(m)
        self.record("sp", m)

    def command(self, cmd, p1=0.0, p2=0.0, wait=3.0):
        """Send a VehicleCommand and wait for PX4's acknowledgement."""
        n0 = len(self.acks)
        self.w["cmd"].write(P.msg_class("VehicleCommand")(
            timestamp=now_us(), param1=p1, param2=p2, command=cmd, target_system=1,
            target_component=1, source_system=1, source_component=1, from_external=True))
        end = time.monotonic() + wait
        while time.monotonic() < end:
            self.poll()
            for a in self.acks[n0:]:
                if a[1] == cmd:
                    return a[2]
            time.sleep(0.01)
        return "NO_ACK"

    def stream(self, seconds, hz=10, kind="position", pos=None, vel=None,
               stamp_offset_us=0, until=None):
        """Send offboard_control_mode and a setpoint at hz for `seconds` (or until until())."""
        period, nxt = 1.0 / hz, time.monotonic()
        end = nxt + seconds
        while time.monotonic() < end:
            self.poll()
            if until and until():
                return True
            if time.monotonic() >= nxt:
                self.send_mode_signal(kind, stamp_offset_us)
                self.send_setpoint(pos=pos or (NAN,) * 3, vel=vel or (NAN,) * 3,
                                   stamp_offset_us=stamp_offset_us)
                nxt += period
            time.sleep(0.005)
        return False

    def close(self):
        self.bag.finish()
        self.bagf.close()


def pilot(stop, link):
    """A safety pilot's ground station: heartbeat at 1 Hz, centred sticks at 10 Hz."""
    k = 0
    while not stop.is_set():
        link.mav.manual_control_send(1, 0, 0, 500, 0, 0)
        if k % 10 == 0:
            link.mav.heartbeat_send(6, 8, 0, 0, 0)       # MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID
        while link.recv_match(blocking=False):
            pass
        k += 1
        time.sleep(0.1)


def get_params(link, names):
    out = {}
    for n in names:
        for _ in range(5):                        # UDP: a request or its reply can be lost
            link.mav.param_request_read_send(1, 1, n.encode(), -1)
            t0 = time.time()
            while n not in out and time.time() - t0 < 2:
                m = link.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.5)
                if m and m.param_id == n:
                    v = m.param_value
                    if m.param_type in (5, 6):    # INT32/UINT32: PX4 sends the bits, not the number
                        v = struct.unpack("<i", struct.pack("<f", v))[0]
                    out[n] = round(v, 3)
            if n in out:
                break
    return out


def degraded(c, hold, hz, seconds, stamp_offset_us=0):
    """Hovering in Offboard: stream at hz (and stamps this old) for `seconds`; report the
    modes PX4 goes through; then take Offboard back at 10 Hz."""
    n0, t0 = len(c.modes), c.t()
    c.stream(seconds, hz=hz, pos=hold, stamp_offset_us=stamp_offset_us)
    seen = [(round(m[0] - t0, 2), m[1], m[3]) for m in c.modes[n0:]]
    stayed = c.status.nav_state == 14 and all(m[1] == "Offboard" for m in seen)
    back = None
    if c.status.nav_state != 14:
        c.stream(1.0, pos=hold)
        back = c.command(P.CMD_DO_SET_MODE, 1.0, P.MAIN_MODE_OFFBOARD)
    c.stream(3.0, pos=hold)
    return {"rate_hz": hz, "stamp_offset_s": stamp_offset_us / 1e6, "seconds": seconds,
            "gap_s": round(1.0 / hz, 2), "modes": seen, "stayed_offboard": stayed,
            "retake_offboard": back}


def main():
    RES.mkdir(exist_ok=True)
    RUN.mkdir(parents=True, exist_ok=True)
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:    # port 8888 must be free
        s.bind(("127.0.0.1", 8888))
    out = {"versions": {"px4": "v1.18.0 SIH", "agent": "Micro XRCE-DDS Agent v3.0.2, Fast DDS 3.1.2",
                        "companion": "Cyclone DDS 11.1.1 (Python)"}}
    agent = subprocess.Popen(["nice", "-n", "10", "bash", str(AGENT), "udp4", "-p", "8888"],
                             env=dict(os.environ, FASTDDS_DEFAULT_PROFILES_FILE=str(
                                 HERE / "fastdds_localhost.xml")),
                             stdout=open(RUN / "agent.log", "w"), stderr=subprocess.STDOUT,
                             start_new_session=True)
    os.environ["ROS_DOMAIN_ID"] = str(ddsnet.DOMAIN)                # PX4's rcS: UXRCE_DDS_DOM_ID
    sim28.RUN = RUN
    px4, shell = sim28.px4_start()
    stop = threading.Event()
    c = None
    try:
        from pymavlink import mavutil
        link = mavutil.mavlink_connection("udpin:127.0.0.1:14550", source_system=255)
        link.wait_heartbeat(timeout=60)
        sim28.px4_configure(shell)
        threading.Thread(target=pilot, args=(stop, link), daemon=True).start()
        c = Companion(RES / "offboard.mcap")
        # 1 discovery
        while c.status is None and c.t() < 60:
            c.poll()
            time.sleep(0.02)
        out["first_status_s"] = round(c.t(), 2)
        while not (c.lpos and c.lpos.xy_valid and c.lpos.z_valid) and c.t() < 120:
            c.poll()
            time.sleep(0.05)
        time.sleep(8.0)                                              # let the EKF settle
        c.poll()
        out["position_valid_s"] = round(c.t(), 2)
        # 2 round trip of a command and its ack
        rtt = []
        for _ in range(20):
            t1 = time.monotonic()
            if c.command(P.CMD_DO_SET_MODE, 1.0, P.MAIN_MODE_POSCTL) == "ACCEPTED":
                rtt.append((time.monotonic() - t1) * 1000)
            time.sleep(0.1)
        rtt.sort()
        out["command_rtt_ms"] = {"n": len(rtt), "median": round(rtt[len(rtt) // 2], 2),
                                 "max": round(rtt[-1], 2)}
        print("rtt", out["command_rtt_ms"])
        # 3 flight
        home = (c.lpos.x, c.lpos.y, c.lpos.z)
        up = (home[0], home[1], home[2] - 5.0)
        c.stream(1.0, pos=up)
        out["ack_offboard"] = c.command(P.CMD_DO_SET_MODE, 1.0, P.MAIN_MODE_OFFBOARD)
        out["ack_arm"] = c.command(P.CMD_ARM_DISARM, 1.0)
        t_arm = c.t()
        c.stream(25, pos=up, until=lambda: abs(c.lpos.z - up[2]) < 0.2)
        out["climb_5m_s"] = round(c.t() - t_arm, 2)
        c.stream(3, pos=up)
        corners = [(home[0] + dx, home[1] + dy, up[2]) for dx, dy in
                   ((10, 0), (10, 10), (0, 10), (0, 0))]
        legs = []
        for wp in corners:
            t_leg = c.t()
            c.stream(30, pos=wp, until=lambda wp=wp: math.hypot(c.lpos.x - wp[0], c.lpos.y - wp[1]) < 0.3
                     and math.hypot(c.lpos.vx, c.lpos.vy) < 0.3)
            legs.append(round(c.t() - t_leg, 2))
        out["square_leg_s"] = legs
        hold = corners[-1]
        out["degraded"] = [degraded(c, hold, 1.25, 6.0), degraded(c, hold, 0.8, 6.0),
                           degraded(c, hold, 10, 4.0, stamp_offset_us=1_500_000)]
        for d in out["degraded"]:
            print("degraded", d)
        c.stream(4, kind="velocity", vel=(0.0, 3.0, 0.0))            # 3 m/s east
        # 4 the companion stops
        t_kill = c.t()
        p_kill = (c.lpos.x, c.lpos.y)
        v_kill = math.hypot(c.lpos.vx, c.lpos.vy)
        n_modes = len(c.modes)
        while c.t() < t_kill + 15:
            c.poll()
            time.sleep(0.02)
        after = [m for m in c.modes[n_modes:]]
        rest = [r for r in c.trace if r[0] >= t_kill]
        stop_i = next((i for i, r in enumerate(rest) if math.hypot(r[4], r[5]) < 0.1), len(rest) - 1)
        out["companion_stop"] = {
            "speed_at_stop_mps": round(v_kill, 2),
            "mode_changes": [(round(m[0] - t_kill, 2), m[1], m[2], m[3]) for m in after],
            "east_travel_after_stop_m": round(rest[-1][2] - p_kill[1], 2),
            "time_to_stop_s": round(rest[stop_i][0] - t_kill, 2),
            "travel_until_stopped_m": round(math.hypot(rest[stop_i][1] - p_kill[0],
                                                       rest[stop_i][2] - p_kill[1]), 2)}
        print("stop", out["companion_stop"])
        # 5 land
        out["ack_land"] = c.command(P.CMD_NAV_LAND)
        t_land = c.t()
        while c.t() < t_land + 60 and c.status.arming_state == P.ARMED:
            c.poll()
            time.sleep(0.05)
        out["land_to_disarm_s"] = round(c.t() - t_land, 2)
        out["params"] = get_params(link, ["COM_OF_LOSS_T", "COM_OBL_RC_ACT", "COM_FAIL_ACT_T",
                                          "UXRCE_DDS_DOM_ID", "UXRCE_DDS_SYNCT"])
        lat = sorted(c.odom_lat_ms)
        out["odometry"] = {"samples": len(lat), "rate_hz": round(len(lat) / c.t(), 1),
                           "stamp_age_ms_median": round(lat[len(lat) // 2], 2),   # not delay: timesync_lab.py
                           "stamp_age_ms_p99": round(lat[int(0.99 * len(lat))], 2)}
        out["modes"] = c.modes
        out["acks"] = c.acks
        out["trace_samples"] = len(c.trace)
        import numpy as np
        np.savez_compressed(RES / "offboard_series.npz", trace=np.array(c.trace),
                            odom_age=np.array(c.odom_age),
                            t_kill=t_kill, home=np.array(home))
    finally:
        stop.set()
        if c is not None:
            c.close()
        sim28.stop(px4)
        sim28.stop(agent)
    log = (RUN / "px4" / "px4.log").read_text(errors="replace").splitlines()
    out["px4_log"] = [l.strip() for l in log if any(k in l.lower() for k in
                      ("offboard", "failsafe", "uxrce", "data writer", "landing", "takeoff"))][:40]
    (RES / "offboard.json").write_text(json.dumps(out, indent=1))
    print(json.dumps({k: v for k, v in out.items() if k not in ("modes", "acks", "px4_log")},
                     indent=1))


if __name__ == "__main__":
    main()
