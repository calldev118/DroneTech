"""Lab 28.3: who receives what? One drone, two ground stations and a companion.

    RD-2 (ArduCopter SITL, 1/1) --> [ middle box ] --> pilot GCS   (255/190)
                                                   --> observer    (254/190)
                                                   --> companion   (1/191)

The middle box is, in turn, router.py with the mavlink.io rules ("route"), the
same program sending everything everywhere ("hub"), and MAVProxy 1.8.75 with
three --out ports. The pilot's GCS does a normal session: two telemetry
requests, a mission upload, a parameter download, a command to the companion
(which answers with COMMAND_ACK) and a command to system 7, which does not
exist. Every participant counts what reaches it.

    tools/sitl/venv/bin/python labs/ch28/router_lab.py       # about 2 min
"""
import json
import os
import subprocess
import sys
import threading
import time
from pathlib import Path

os.environ.setdefault("MAVLINK20", "1")
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import gcs                       # noqa: E402
import router as R               # noqa: E402
import sim28                     # noqa: E402
from pymavlink import mavutil    # noqa: E402

MAV = mavutil.mavlink
RES = HERE / "results"
DRONE, PILOT, OBS, COMP = 14710, 14711, 14712, 14713


class Participant(threading.Thread):
    """A program on the network that sends its HEARTBEAT and counts what it gets."""

    def __init__(self, name, port, sysid, compid, mav_type, answer_commands=False):
        super().__init__(daemon=True, name=name)
        self.link = gcs.Link(f"udpin:127.0.0.1:{port}", sysid, compid)
        self.mav_type, self.answer = mav_type, answer_commands
        self.got, self.not_for_me = {}, {}
        self.running = True

    def run(self):
        m, me = self.link.m, (self.link.m.mav.srcSystem, self.link.m.mav.srcComponent)
        last = 0
        while self.running:
            if time.time() - last > 1:
                m.mav.heartbeat_send(self.mav_type, MAV.MAV_AUTOPILOT_INVALID, 0, 0, 0)
                last = time.time()
            msg = m.recv_match(blocking=True, timeout=0.1)
            if msg is None or msg.get_type() == "BAD_DATA":
                continue
            k = msg.get_type()
            self.got[k] = self.got.get(k, 0) + 1
            ts = getattr(msg, "target_system", 0)
            tc = getattr(msg, "target_component", 0)
            if ts and (ts != me[0] or (tc and tc != me[1])):
                self.not_for_me[k] = self.not_for_me.get(k, 0) + 1
            if self.answer and k == "COMMAND_LONG" and (ts, tc) == me:
                m.mav.command_ack_send(msg.command, MAV.MAV_RESULT_UNSUPPORTED, 0, 0,
                                       msg.get_srcSystem(), msg.get_srcComponent())

    def summary(self):
        return dict(frames=sum(self.got.values()), not_for_me=self.not_for_me,
                    PARAM_VALUE=self.got.get("PARAM_VALUE", 0),
                    MISSION=sum(v for k, v in self.got.items() if k.startswith("MISSION_")),
                    HEARTBEAT=self.got.get("HEARTBEAT", 0),
                    COMMAND=sum(v for k, v in self.got.items() if k.startswith("COMMAND_")))


def session(pilot):
    """What the pilot's ground station does (the same in every mode)."""
    out = {}
    pilot.wait_vehicle(60)
    time.sleep(5)                                    # let the mission library start
    out["interval"] = [gcs.set_interval(pilot, MAV.MAVLINK_MSG_ID_ATTITUDE, 4)["name"],
                       gcs.set_interval(pilot, MAV.MAVLINK_MSG_ID_GLOBAL_POSITION_INT,
                                        2)["name"]]
    items = sim28.items_int(pilot.mav, pilot.tsys, pilot.tcomp, sim28.survey())
    out["upload"] = gcs.upload(pilot, items)["ack"]
    _, st = gcs.read_params(pilot)
    out["params"] = st["received"]
    # a command for the companion computer (system 1, component 191)
    save = pilot.tcomp
    pilot.tcomp = MAV.MAV_COMP_ID_ONBOARD_COMPUTER
    out["to_companion"] = gcs.command(pilot, MAV.MAV_CMD_REQUEST_MESSAGE, 0,
                                      retries=1)["name"]
    pilot.tcomp = save
    # and one for a system nobody has seen
    save = pilot.tsys
    pilot.tsys = 7
    out["to_system_7"] = gcs.command(pilot, MAV.MAV_CMD_REQUEST_MESSAGE, 0, timeout=1.0,
                                     retries=0)["name"]
    pilot.tsys = save
    time.sleep(3)
    return out


def run_mode(mode):
    print(f"--- {mode}")
    box, mp = None, None
    if mode in ("route", "hub"):
        eps = [R.Endpoint("rd2", DRONE), R.Endpoint("pilot", peer=("127.0.0.1", PILOT)),
               R.Endpoint("observer", peer=("127.0.0.1", OBS)),
               R.Endpoint("companion", peer=("127.0.0.1", COMP))]
        box = R.Router(eps, mode).start()
    else:
        run = sim28.RUN / "mavproxy"
        run.mkdir(parents=True, exist_ok=True)
        exe = Path(sys.executable).with_name("mavproxy.py")
        mp = subprocess.Popen(
            ["nice", "-n", "15", sys.executable, str(exe),
             f"--master=udpin:127.0.0.1:{DRONE}", f"--out=udp:127.0.0.1:{PILOT}",
             f"--out=udp:127.0.0.1:{OBS}", f"--out=udp:127.0.0.1:{COMP}",
             "--source-system=250", "--daemon", "--no-state", "--streamrate=-1"],
            cwd=run, stdout=open(run / "mavproxy.log", "w"), stderr=subprocess.STDOUT,
            start_new_session=True)
        time.sleep(4)
    pilot = gcs.Link(f"udpin:127.0.0.1:{PILOT}")
    obs = Participant("observer", OBS, 254, 190, MAV.MAV_TYPE_GCS)
    comp = Participant("companion", COMP, 1, MAV.MAV_COMP_ID_ONBOARD_COMPUTER,
                       MAV.MAV_TYPE_ONBOARD_CONTROLLER, answer_commands=True)
    obs.start()
    comp.start()
    t0 = time.time()
    try:
        out = session(pilot)
    finally:
        obs.running = comp.running = False
        obs.join(2)
        comp.join(2)
        res = dict(session=out, seconds=round(time.time() - t0, 1),
                   observer=obs.summary(), companion=comp.summary())
        if box is not None:
            box.stop()
            res["router"] = {ep.name: dict(rx=ep.rx, tx=ep.tx, tx_bytes=ep.tx_bytes)
                             for ep in box.eps}
            res["dropped_unknown"] = box.dropped_unknown
            res["table"] = box.table()
        if mp is not None:
            sim28.stop(mp)
        pilot.m.close()
        obs.link.m.close()
        comp.link.m.close()
    print(json.dumps({k: v for k, v in res.items() if k != "table"}, default=str)[:900])
    time.sleep(2)
    return res


def main():
    RES.mkdir(exist_ok=True)
    proc = sim28.ap_start(port=DRONE)
    out = {}
    try:
        for mode in ("route", "hub", "mavproxy"):
            out[mode] = run_mode(mode)
    finally:
        sim28.stop(proc)
    (RES / "router.json").write_text(json.dumps(out, indent=1, default=str))


if __name__ == "__main__":
    main()
