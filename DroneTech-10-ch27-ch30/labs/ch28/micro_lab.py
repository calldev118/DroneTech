"""Lab 28.2: the microservices against the real autopilots, through a lossy radio.

    ArduCopter 4.7.3 SITL  <-UDP->  radio.Radio (loss, delay)  <-UDP->  gcs.py

Experiments (results/micro.json, traces in results/trace_*.json):

    connect    time to the first HEARTBEAT; who is on the link
    commands   SET_MESSAGE_INTERVAL (and the rate that results), REQUEST_MESSAGE
               AUTOPILOT_VERSION (capability bits), ARM too early, an unsupported
               command, a command over a link that loses half the uplink
    params     the whole list at 0, 5 and 20 % loss
    mission    RD-2's 11-item survey up and down again at 0, 10 and 30 % loss,
               both directions; the 10 % run's trace draws Figure 28.5
    fence      a 470 m circle (R146) and a rally point, by the same protocol
    bad        an item in a frame ArduPilot does not take
    px4        the same survey to PX4 v1.18 SIH at 0 and 30 % loss

    tools/sitl/venv/bin/python labs/ch28/micro_lab.py [ap] [px4]     # about 8 min
"""
import json
import os
import sys
import socket
import time
from pathlib import Path

os.environ.setdefault("MAVLINK20", "1")
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import gcs                       # noqa: E402
import radio                     # noqa: E402
import sim28                     # noqa: E402
from pymavlink import mavutil    # noqa: E402

MAV = mavutil.mavlink
RES = HERE / "results"
LOSSES = (0.0, 0.10, 0.30)
REPEATS = 5            # runs at each loss rate above 0
SAVED = set()


def capability_names(bits):
    names = []
    for v, e in MAV.enums["MAV_PROTOCOL_CAPABILITY"].items():
        if v and bits & v and e.name != "MAV_PROTOCOL_CAPABILITY_ENUM_END":
            names.append(e.name.replace("MAV_PROTOCOL_CAPABILITY_", ""))
    return names


def rate(link, name, seconds=5.0):
    n, t_end = 0, time.time() + seconds
    while time.time() < t_end:
        if link.recv(name, t_end - time.time()) is not None:
            n += 1
    return round(n / seconds, 2)


def mission_runs(link, rad, cmds, ardupilot, out, tag):
    """Upload and read back at each loss rate, REPEATS times when frames are lost
    (which frames the radio drops depends on timing, so runs differ); keep the
    first 10 % trace."""
    runs = [(l, r) for l in LOSSES for r in range(REPEATS if l else 1)]
    for k, (loss, run) in enumerate(runs):
        # each upload flies 1 m higher than the one before, so a read-back shows
        # whether the drone holds *this* mission or the previous one
        mine = [(c, la, lo, 30.0 + k if a == 30.0 else a) for c, la, lo, a in cmds]
        items = sim28.items_int(link.mav, link.tsys, link.tcomp, mine, ardupilot=ardupilot)
        rad.set_loss(loss, loss)
        n0 = len(rad.trace)
        rad.mark(f"upload {loss}")
        k0 = link.kernel()["drops"]
        up = gcs.upload(link, items)
        k1 = link.kernel()["drops"]
        rad.mark("upload end")
        trace = rad.trace[n0:]
        rad.set_loss(0.0, 0.0)
        link.idle(0.5)
        rad.set_loss(loss, loss)
        back, down = gcs.download(link)
        rad.set_loss(0.0, 0.0)
        k2 = link.kernel()["drops"]
        real, raw = gcs.compare(items, back, ardupilot)
        same = back is not None and not real
        check, _ = gcs.download(link)                    # with no loss: what is stored?
        stored = check is not None and not gcs.compare(items, check, ardupilot)[0]
        lost = sum(1 for r in trace if r.get("fate") == "lost")
        out.append(dict(loss=loss, run=run, items=len(items), upload=up, download=down,
                        same=same, stored=stored,
                        raw_differences=len(raw), real_differences=real[:5],
                        frames_lost=lost, kernel_drops=k2 - k0, kernel_drops_upload=k1 - k0,
                        vehicle_requests=sum(1 for r in trace if r.get("msg", "").startswith(
                            "MISSION_REQUEST") and r["dir"] == "down")))
        print(f"  {tag} loss {loss:.0%} run {run + 1}: upload {up['ack']} in "
              f"{up['seconds']} s (sent {up['sent']}, GCS resends {up['resends']}, repeat "
              f"requests {up['repeat_requests']}, NACKs {up.get('nacks_ignored', 0)}), "
              f"read back {'same' if same else 'DIFFERENT'} (stored: {stored}) "
              f"in {down['seconds']} s, {lost} frames lost, kernel drops {k2 - k0}")
        if abs(loss - 0.10) < 1e-9 and run == 0:
            (RES / f"trace_mission_{tag}.json").write_text(json.dumps(trace))
        if not up["ok"] and f"{tag}_failed" not in SAVED:    # the first failed upload
            SAVED.add(f"{tag}_failed")
            (RES / f"trace_mission_{tag}_failed.json").write_text(json.dumps(
                [r for r in trace if "MISSION" in r.get("msg", "")]))
        link.idle(1.0)


def ardupilot_lab():
    res = {}
    rad = radio.Radio(14660, ("127.0.0.1", 14661), seed=28).start()
    t_start = time.time()
    proc = sim28.ap_start(port=14660)
    try:
        link = gcs.Link("udpin:127.0.0.1:14661")
        hb = link.wait_vehicle(90)
        t_hb = time.time()
        res["connect"] = dict(seconds=round(t_hb - t_start, 2), sysid=link.tsys,
                              compid=link.tcomp, type=hb.type, autopilot=hb.autopilot)
        early = sim28.items_int(link.mav, link.tsys, link.tcomp, sim28.survey())
        res["connect"]["early_upload"] = gcs.upload(link, early)
        # who is on the link, and how often each sends HEARTBEAT
        seen, t_end = {}, time.time() + 10
        while time.time() < t_end:
            m = link.m.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
            if m:
                k = f"{m.get_srcSystem()}/{m.get_srcComponent()}"
                seen[k] = seen.get(k, 0) + 1
            link.heartbeat()
        res["connect"]["heartbeats_10s"] = seen
        print("connect", res["connect"])

        c = {}
        c["early_arm"] = gcs.command(link, MAV.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        texts, t_end = [], time.time() + 3
        while time.time() < t_end:
            m = link.recv("STATUSTEXT", t_end - time.time())
            if m:
                texts.append(m.text)
        c["early_arm"]["texts"] = texts[:6]
        c["interval"] = gcs.set_interval(link, MAV.MAVLINK_MSG_ID_ATTITUDE, 10)
        c["attitude_hz"] = rate(link, "ATTITUDE", 5)
        ack, av = gcs.request_message(link, MAV.MAVLINK_MSG_ID_AUTOPILOT_VERSION,
                                      "AUTOPILOT_VERSION")
        c["version"] = dict(ack=ack, capabilities=av.capabilities if av else None,
                            names=capability_names(av.capabilities) if av else [],
                            flight_sw=hex(av.flight_sw_version) if av else None)
        # a command ArduCopter does not implement (camera tracking, for cameras)
        c["unsupported"] = gcs.command(link, MAV.MAV_CMD_CAMERA_TRACK_POINT, 0.5, 0.5, 0.1)
        rad.set_loss(0.0, 0.5)
        tries = [gcs.command(link, MAV.MAV_CMD_SET_MESSAGE_INTERVAL,
                             MAV.MAVLINK_MSG_ID_VFR_HUD, 250000) for _ in range(20)]
        rad.set_loss(0.0, 0.0)
        c["half_uplink"] = dict(runs=len(tries),
                                attempts=[t["attempts"] for t in tries],
                                accepted=sum(t["result"] == 0 for t in tries))
        res["commands"] = c
        print("commands", {k: (v.get("name"), v.get("attempts")) if isinstance(v, dict)
                           and "name" in v else v for k, v in c.items() if k != "version"})
        print("capabilities", c["version"]["names"])

        res["params"] = []
        for loss in (0.0, 0.05, 0.20):
            rad.set_loss(loss, loss)
            b0 = dict(rad.counts["down"])
            got, st = gcs.read_params(link)
            rad.set_loss(0.0, 0.0)
            st["loss"] = loss
            st["bytes_down"] = rad.counts["down"]["bytes"] - b0["bytes"]
            res["params"].append(st)
            print("  params", st)
            link.idle(1.0)
        names = sorted(v[0] for v in got.values())
        res["param_names_sample"] = names[:5]
        res["param_mav"] = [n for n in names if n.startswith("MAV_")][:12]

        res["mission"] = []
        cmds = sim28.survey()
        mission_runs(link, rad, cmds, True, res["mission"], "ap")

        # geofence and rally points travel by the same protocol, with mission_type
        lat, lon = sim28.HOME[0], sim28.HOME[1]
        fence = [link.mav.mission_item_int_encode(
            link.tsys, link.tcomp, 0, MAV.MAV_FRAME_GLOBAL, MAV.MAV_CMD_NAV_FENCE_CIRCLE_INCLUSION,
            0, 1, 470.0, 0, 0, 0, int(lat * 1e7), int(lon * 1e7), 0,
            MAV.MAV_MISSION_TYPE_FENCE)]
        rally = [link.mav.mission_item_int_encode(
            link.tsys, link.tcomp, 0, MAV.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            MAV.MAV_CMD_NAV_RALLY_POINT, 0, 1, 0, 0, 0, 0, int((lat + 0.0005) * 1e7),
            int(lon * 1e7), 30, MAV.MAV_MISSION_TYPE_RALLY)]
        f_up = gcs.upload(link, fence, MAV.MAV_MISSION_TYPE_FENCE)
        f_back, f_dn = gcs.download(link, MAV.MAV_MISSION_TYPE_FENCE)
        r_up = gcs.upload(link, rally, MAV.MAV_MISSION_TYPE_RALLY)
        r_back, r_dn = gcs.download(link, MAV.MAV_MISSION_TYPE_RALLY)
        res["fence"] = dict(upload=f_up, back=gcs.same_items(fence, f_back),
                            radius=f_back[0].param1 if f_back else None)
        res["rally"] = dict(upload=r_up, back=gcs.same_items(rally, r_back))
        print("fence", res["fence"]["upload"]["ack"], res["fence"]["back"],
              "rally", res["rally"]["upload"]["ack"], res["rally"]["back"])

        # an item in a local (metres) frame: ArduPilot's missions take global frames only
        bad = sim28.items_int(link.mav, link.tsys, link.tcomp, cmds[:3])
        bad[2] = link.mav.mission_item_int_encode(
            link.tsys, link.tcomp, 2, MAV.MAV_FRAME_LOCAL_NED, MAV.MAV_CMD_NAV_WAYPOINT,
            0, 1, 0, 0, 0, 0, 100, 100, -30, 0)
        res["bad_frame"] = gcs.upload(link, bad)
        _, now = gcs.download(link)
        res["after_bad_count"] = now.get("count")
        print("bad frame", res["bad_frame"]["ack"], "count after", now.get("count"))
    finally:
        sim28.stop(proc)
        rad.stop()
    res["radio"] = rad.counts
    return res


def px4_lab():
    res = {}
    rad = radio.Radio(14540, ("127.0.0.1", 14641), seed=29).start()
    proc, shell = sim28.px4_start()
    try:
        link = gcs.Link("udpin:127.0.0.1:14641")
        link.wait_vehicle(90)
        sim28.px4_configure(shell)
        link.idle(3)
        # what a ground station that stops reading for 1 s loses: the kernel keeps
        # only as much as the socket's receive buffer holds and drops the rest
        k0 = link.kernel()
        time.sleep(1.0)
        k1 = link.kernel()
        link.idle(0.5)
        res["not_reading"] = dict(waiting=k1["waiting"], drops=k1["drops"] - k0["drops"],
                                  rcvbuf=link.m.port.getsockopt(socket.SOL_SOCKET,
                                                                socket.SO_RCVBUF))
        print("not reading for 1 s:", res["not_reading"])
        res["mission"] = []
        mission_runs(link, rad, sim28.survey(), False, res["mission"], "px4")
        # the same failed upload as ArduPilot's: PX4 writes into its other slot
        cmds = sim28.survey()
        bad = sim28.items_int(link.mav, link.tsys, link.tcomp, cmds[:4], ardupilot=False)
        bad[2] = link.mav.mission_item_int_encode(
            link.tsys, link.tcomp, 2, MAV.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT, 31000,
            0, 1, 0, 0, 0, 0, bad[1].x, bad[1].y, 30, 0)        # MAV_CMD_USER_1
        res["bad_command"] = gcs.upload(link, bad)
        back, now = gcs.download(link)
        res["after_bad_count"] = now.get("count")
        print("px4 bad item", res["bad_command"]["ack"], "count after", now.get("count"))
    finally:
        shell("shutdown")
        time.sleep(1)
        sim28.stop(proc)
        rad.stop()
    return res


def main(which):
    RES.mkdir(exist_ok=True)
    f = RES / "micro.json"
    out = json.loads(f.read_text()) if f.exists() else {}
    if "ap" in which:
        out["ardupilot"] = ardupilot_lab()
    if "px4" in which:
        out["px4"] = px4_lab()
    f.write_text(json.dumps(out, indent=1, default=str))


if __name__ == "__main__":
    main(sys.argv[1:] or ["ap", "px4"])
