"""The ground station's side of the MAVLink microservices (Section 28.2, Lab 28.2).

Written from the protocol descriptions on mavlink.io, on top of pymavlink's
connection object. Each function returns what it did as well as the answer,
so that the labs can count messages, retries and time.

    Link              a connection that sends the GCS heartbeat once a second
    command()         COMMAND_LONG with retries and a rising `confirmation`
    set_interval()    MAV_CMD_SET_MESSAGE_INTERVAL, request_message() once
    read_params()     PARAM_REQUEST_LIST, then missing ones by index
    upload()          MISSION_COUNT -> REQUEST_INT -> ITEM_INT ... -> ACK
    download()        MISSION_REQUEST_LIST -> COUNT -> REQUEST_INT ... -> ACK
"""
import os
import time
from pathlib import Path

# pymavlink starts in MAVLink 1 unless this is set, and changes only when the first
# MAVLink 2 byte (0xFD) arrives: set it before the import
os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil  # noqa: E402

MAV = mavutil.mavlink
TIMEOUT = 1.5          # mavlink.io mission protocol: default timeout 1500 ms
RETRIES = 5            # ... and at most 5 retries


class Link:
    def __init__(self, url, sysid=255, compid=MAV.MAV_COMP_ID_MISSIONPLANNER):
        self.m = mavutil.mavlink_connection(url, source_system=sysid,
                                            source_component=compid, dialect="ardupilotmega")
        self.tsys, self.tcomp = 1, 1
        self.last_hb = 0.0
        self.sent = 0
        self.log = []                      # (time, 'tx'/'rx', name) for the protocol runs

    @property
    def mav(self):
        return self.m.mav

    def idle(self, seconds):
        """Wait while reading (and dropping) whatever arrives, as a real ground station
        does all the time. With a plain time.sleep() the socket's receive buffer fills
        with telemetry and the kernel throws away new frames, answers included."""
        t_end = time.time() + seconds
        while (left := t_end - time.time()) > 0:
            self.heartbeat()
            self.m.recv_match(blocking=True, timeout=min(0.05, left))

    def kernel(self):
        """This socket's line of /proc/net/udp: bytes waiting in its receive buffer and
        datagrams the kernel dropped because the buffer was full."""
        port = self.m.port.getsockname()[1]
        for line in Path("/proc/net/udp").read_text().splitlines()[1:]:
            f = line.split()
            if int(f[1].split(":")[1], 16) == port:
                return dict(waiting=int(f[4].split(":")[1], 16), drops=int(f[-1]))
        return dict(waiting=None, drops=None)

    def heartbeat(self, force=False):
        now = time.time()
        if force or now - self.last_hb >= 1.0:
            self.mav.heartbeat_send(MAV.MAV_TYPE_GCS, MAV.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            self.last_hb = now

    def recv(self, types=None, timeout=1.0, cond=None):
        """Next message of the given types from the vehicle, or None after timeout."""
        t_end = time.time() + timeout
        while True:
            self.heartbeat()
            left = t_end - time.time()
            if left <= 0:
                return None
            msg = self.m.recv_match(type=types, blocking=True, timeout=min(left, 0.2))
            if msg is None or msg.get_type() == "BAD_DATA":
                continue
            if msg.get_srcSystem() != self.tsys:
                continue
            if cond is None or cond(msg):
                return msg

    def wait_vehicle(self, timeout=60):
        """First HEARTBEAT from an autopilot (autopilot field not INVALID)."""
        t_end = time.time() + timeout
        while time.time() < t_end:
            self.heartbeat()
            hb = self.m.recv_match(type="HEARTBEAT", blocking=True, timeout=0.5)
            if hb and hb.autopilot != MAV.MAV_AUTOPILOT_INVALID:
                self.tsys, self.tcomp = hb.get_srcSystem(), hb.get_srcComponent()
                return hb
        raise TimeoutError("no autopilot heartbeat")

    def send(self, msg):
        self.mav.send(msg)
        self.sent += 1


def command(link, cmd, *params, timeout=TIMEOUT, retries=RETRIES, wait_in_progress=10.0):
    """Send COMMAND_LONG until a COMMAND_ACK for it arrives.

    Returns dict(result, attempts, seconds, progress). `confirmation` counts the
    resends (0 the first time), so the vehicle can tell a resend from a new command."""
    p = list(params) + [0.0] * (7 - len(params))
    t0 = time.time()
    progress = []
    for attempt in range(retries + 1):
        link.send(link.mav.command_long_encode(link.tsys, link.tcomp, cmd, attempt, *p))
        ack = link.recv("COMMAND_ACK", timeout, cond=lambda a: a.command == cmd)
        while ack is not None and ack.result == MAV.MAV_RESULT_IN_PROGRESS:
            progress.append(ack.progress)
            ack = link.recv("COMMAND_ACK", wait_in_progress, cond=lambda a: a.command == cmd)
        if ack is not None:
            return dict(result=ack.result, name=MAV.enums["MAV_RESULT"][ack.result].name,
                        attempts=attempt + 1, seconds=round(time.time() - t0, 3),
                        progress=progress)
    return dict(result=None, name="NO ACK", attempts=retries + 1,
                seconds=round(time.time() - t0, 3), progress=progress)


def set_interval(link, msg_id, hz):
    return command(link, MAV.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / hz)


def request_message(link, msg_id, name, timeout=3.0):
    res = command(link, MAV.MAV_CMD_REQUEST_MESSAGE, msg_id)
    msg = link.recv(name, timeout)
    return res, msg


def read_params(link, gap=1.0, timeout=180.0, batch=20):
    """Read every parameter: the list first, then each missing one by its index."""
    t0 = time.time()
    got, count = {}, None
    stats = dict(list_requests=1, index_requests=0, values=0, duplicates=0)
    link.send(link.mav.param_request_list_encode(link.tsys, link.tcomp))
    last_new = time.time()
    while time.time() - t0 < timeout:
        msg = link.recv("PARAM_VALUE", 0.2)
        if msg is not None:
            stats["values"] += 1
            count = msg.param_count
            if msg.param_index in got:
                stats["duplicates"] += 1
            elif msg.param_index < 65535:
                got[msg.param_index] = (msg.param_id, msg.param_value, msg.param_type)
                last_new = time.time()
        if count is not None and len(got) >= count:
            break
        if time.time() - last_new > gap:              # silence: ask for the missing ones
            if count is None:
                link.send(link.mav.param_request_list_encode(link.tsys, link.tcomp))
                stats["list_requests"] += 1
            else:
                missing = [i for i in range(count) if i not in got][:batch]
                for i in missing:
                    link.send(link.mav.param_request_read_encode(link.tsys, link.tcomp,
                                                                 b"", i))
                    stats["index_requests"] += 1
            last_new = time.time()
    stats.update(count=count, received=len(got), seconds=round(time.time() - t0, 2))
    return got, stats


def upload(link, items, mission_type=MAV.MAV_MISSION_TYPE_MISSION, timeout=TIMEOUT,
           retries=RETRIES):
    """Mission upload as a stop-and-wait exchange. `items` are MISSION_ITEM_INT
    messages (seq 0..n-1). Returns dict(ok, ack, seconds, sent, resends, requests)."""
    t0 = time.time()
    n = len(items)
    count_msg = link.mav.mission_count_encode(link.tsys, link.tcomp, n, mission_type)
    last, tries = count_msg, 0
    link.send(last)
    st = dict(sent=1, resends=0, requests=0, repeat_requests=0, nacks_ignored=0,
              final_sent=False)
    seen = set()
    while True:
        msg = link.recv(["MISSION_REQUEST_INT", "MISSION_REQUEST", "MISSION_ACK"], timeout,
                        cond=lambda m: getattr(m, "mission_type", 0) == mission_type)
        if msg is None:                               # nothing came back: send again
            tries += 1
            if tries > retries:
                return dict(ok=False, ack="GCS gave up", seconds=round(time.time() - t0, 3),
                            **st)
            link.send(last)
            st["sent"] += 1
            st["resends"] += 1
            continue
        if msg.get_type() == "MISSION_ACK":
            if msg.type == MAV.MAV_MISSION_INVALID_SEQUENCE:
                # we resent an item the vehicle already had, because its request for
                # the next one was lost. mavlink.io: out-of-sequence is recoverable;
                # ArduPilot keeps the upload open and asks again. Keep waiting.
                st["nacks_ignored"] += 1
                continue
            name = MAV.enums["MAV_MISSION_RESULT"][msg.type].name
            return dict(ok=msg.type == MAV.MAV_MISSION_ACCEPTED, ack=name,
                        opaque_id=getattr(msg, "opaque_id", None),
                        opaque_on_wire=wire_opaque_id(msg),
                        seconds=round(time.time() - t0, 3), **st)
        st["requests"] += 1
        if msg.seq in seen:
            st["repeat_requests"] += 1
        seen.add(msg.seq)
        tries = 0
        last = items[msg.seq]
        link.send(last)
        st["sent"] += 1
        # once the last item is out, an error answer may only mean "your final ACK
        # was lost and I am no longer in an upload" (ArduPilot): read back to know
        st["final_sent"] = st["final_sent"] or msg.seq == n - 1


def wire_opaque_id(msg):
    """MISSION_ACK's opaque_id read from the frame's own bytes. pymavlink 2.4.50's
    dialect predates the field, so msg.opaque_id does not exist: the bytes arrive and
    are ignored, as MAVLink 2 extensions are meant to be by an older receiver.
    Payload: target_system, target_component, type, mission_type, opaque_id (uint32)."""
    buf = bytes(msg.get_msgbuf())
    if buf[0] != 0xFD:
        return None
    payload = buf[10:10 + buf[1]] + bytes(8)          # restore truncated zeros
    return int.from_bytes(payload[4:8], "little") if buf[1] > 4 else 0


def download(link, mission_type=MAV.MAV_MISSION_TYPE_MISSION, timeout=TIMEOUT,
             retries=RETRIES):
    """Read the vehicle's mission back, item by item, and acknowledge it."""
    t0 = time.time()
    st = dict(sent=0, resends=0)

    def ask(make, want, cond):
        for attempt in range(retries + 1):
            link.send(make())
            st["sent"] += 1
            st["resends"] += attempt > 0
            msg = link.recv(want, timeout, cond=cond)
            if msg is not None:
                return msg
        return None
    cnt = ask(lambda: link.mav.mission_request_list_encode(link.tsys, link.tcomp,
                                                           mission_type),
              "MISSION_COUNT", lambda m: m.mission_type == mission_type)
    if cnt is None:
        return None, dict(ok=False, seconds=round(time.time() - t0, 3), **st)
    items = []
    for seq in range(cnt.count):
        it = ask(lambda: link.mav.mission_request_int_encode(link.tsys, link.tcomp, seq,
                                                             mission_type),
                 "MISSION_ITEM_INT", lambda m, s=seq: m.seq == s and
                 m.mission_type == mission_type)
        if it is None:
            return None, dict(ok=False, seconds=round(time.time() - t0, 3), **st)
        items.append(it)
    link.send(link.mav.mission_ack_encode(link.tsys, link.tcomp, MAV.MAV_MISSION_ACCEPTED,
                                          mission_type))
    st["sent"] += 1
    return items, dict(ok=True, count=cnt.count, seconds=round(time.time() - t0, 3), **st)


# the old frame numbers that ArduPilot sends back for the *_INT frames we upload
SAME_FRAME = {5: 0, 6: 3, 11: 10}
NO_POSITION = 2 ** 31 - 1


def compare(a, b, ardupilot=True):
    """Uploaded items `a` against downloaded items `b`.

    Returns (differences that matter, every raw difference). What does not matter:
    the frame's *_INT name (5, 6, 11 come back as 0, 3, 10); ArduPilot's item 0, which
    it fills with home; position fields of an item that has no position (RTL, sent
    with x = INT32_MAX or with frame 2, MAV_FRAME_MISSION);
    autocontinue of geofence and rally items, which ArduPilot does not store."""
    keys = ("seq", "frame", "command", "param1", "param2", "param3", "param4", "x", "y", "z",
            "autocontinue")
    if b is None or len(a) != len(b):
        return [("count", len(a), None if b is None else len(b))], []
    real, raw = [], []
    for i, j in zip(a, b):
        for k in keys:
            va, vb = getattr(i, k), getattr(j, k)
            if isinstance(va, float) and va != va and vb != vb:   # both NaN
                continue
            if abs(float(va) - float(vb)) <= 1e-3:
                continue
            raw.append((i.seq, k, va, vb))
            if k == "frame" and SAME_FRAME.get(va) == vb:
                continue
            if ardupilot and i.mission_type == 0 and i.seq == 0:
                continue
            if (i.x == NO_POSITION or i.frame == MAV.MAV_FRAME_MISSION) and \
                    k in ("frame", "x", "y"):
                continue
            if ardupilot and i.mission_type != 0 and k == "autocontinue":
                continue
            real.append((i.seq, k, va, vb))
    return real, raw


def same_items(a, b, ardupilot=True):
    return not compare(a, b, ardupilot)[0]
