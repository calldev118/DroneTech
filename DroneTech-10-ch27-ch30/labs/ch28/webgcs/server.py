"""RD-2's web ground station: the server (Section 28.6, Labs 28.6 and 28.7).

    drones --MAVLink/UDP--> server.py --JSON/WebSocket--> browser (index.html, app.js)
           <---------------           <------------------

One Python program does three jobs:
  1. MAVLink: listens on UDP, keeps one record per drone (system ID), sends a
     ground-station HEARTBEAT to each once a second, asks each new drone for the
     messages the screen needs (SET_MESSAGE_INTERVAL), and runs the command and
     mission protocols with retries;
  2. web: serves the page's three files over HTTP and pushes the state of every
     drone as JSON over a WebSocket five times a second;
  3. safety: refuses commands for a drone whose HEARTBEAT is more than 3 s old,
     and accepts WebSocket connections only from this computer and with the
     token printed at start-up.

    tools/sitl/venv/bin/python labs/ch28/webgcs/server.py --mav 14750 --http 8780
"""
import argparse
import asyncio
import json
import math
import os
import secrets
import time
from pathlib import Path

os.environ.setdefault("MAVLINK20", "1")
from pymavlink import mavutil                                       # noqa: E402
from websockets.asyncio.server import serve                         # noqa: E402
from websockets.datastructures import Headers                       # noqa: E402
from websockets.http11 import Response                              # noqa: E402

MAV = mavutil.mavlink
HERE = Path(__file__).resolve().parent
STATIC = {"/": ("index.html", "text/html"), "/app.js": ("app.js", "text/javascript"),
          "/style.css": ("style.css", "text/css")}
STREAMS = {"ATTITUDE": 10, "GLOBAL_POSITION_INT": 4, "VFR_HUD": 4, "SYS_STATUS": 1,
           "GPS_RAW_INT": 1, "MISSION_CURRENT": 1}
LINK_LOST_S = 3.0
GCS_SYSID, GCS_COMPID = 255, MAV.MAV_COMP_ID_MISSIONPLANNER


class Vehicle:
    """Everything the screen shows about one drone."""

    def __init__(self, sysid, addr):
        self.sysid, self.addr = sysid, addr
        self.s = dict(sysid=sysid, mode="?", armed=False, lat=None, lon=None, alt=0.0,
                      roll=0.0, pitch=0.0, yaw=0.0, gs=0.0, climb=0.0, hdg=0, thr=0,
                      volt=None, batt=None, fix=0, sats=0, wp=0, home=None)
        self.track, self.texts, self.mission = [], [], []
        self.last_hb = 0.0
        self.last_seq, self.rx, self.gaps, self.bytes = None, 0, 0, 0
        self.rate_t0, self.rate_bytes, self.bps = time.time(), 0, 0.0
        self.pending = {}                      # message type -> future (protocol replies)
        self.streams_asked = False

    def count(self, msg, n_bytes):
        """Link quality from the sequence numbers of this drone's frames."""
        seq = msg.get_seq()
        if self.last_seq is not None:
            self.gaps += (seq - self.last_seq - 1) % 256
        self.last_seq = seq
        self.rx += 1
        self.rate_bytes += n_bytes
        now = time.time()
        if now - self.rate_t0 >= 2.0:
            self.bps = self.rate_bytes / (now - self.rate_t0)
            self.rate_t0, self.rate_bytes = now, 0

    def update(self, msg):
        k, s = msg.get_type(), self.s
        if k == "HEARTBEAT":
            if msg.autopilot == MAV.MAV_AUTOPILOT_INVALID:
                return
            self.last_hb = time.time()
            s["mode"] = mavutil.mode_string_v10(msg)
            s["armed"] = bool(msg.base_mode & MAV.MAV_MODE_FLAG_SAFETY_ARMED)
        elif k == "GLOBAL_POSITION_INT" and (msg.lat or msg.lon):
            if POSLOG is not None:                       # every fix, for Lab 28.7
                POSLOG.write(f"{time.time():.3f} {s['sysid']} {msg.lat} {msg.lon}\n")
            s["lat"], s["lon"] = msg.lat / 1e7, msg.lon / 1e7
            s["alt"] = msg.relative_alt / 1000
            if not self.track or time.time() - self.track[-1][2] > 1.0:
                self.track.append((s["lat"], s["lon"], time.time()))
                self.track = self.track[-600:]
        elif k == "ATTITUDE":
            s["roll"], s["pitch"] = math.degrees(msg.roll), math.degrees(msg.pitch)
            s["yaw"] = math.degrees(msg.yaw) % 360
            s["t_att"] = time.time()
        elif k == "VFR_HUD":
            s["gs"], s["climb"], s["hdg"], s["thr"] = msg.groundspeed, msg.climb, \
                msg.heading, msg.throttle
        elif k == "SYS_STATUS":
            s["volt"] = msg.voltage_battery / 1000
            s["batt"] = msg.battery_remaining
        elif k == "GPS_RAW_INT":
            s["fix"], s["sats"] = msg.fix_type, msg.satellites_visible
        elif k == "MISSION_CURRENT":
            s["wp"] = msg.seq
        elif k == "HOME_POSITION":
            s["home"] = (msg.latitude / 1e7, msg.longitude / 1e7)
        elif k == "STATUSTEXT":
            self.texts.append((time.strftime("%H:%M:%S"), msg.text))
            self.texts = self.texts[-12:]
        fut = self.pending.get(k)
        if fut is not None and not fut.done():
            fut.set_result(msg)

    def view(self):
        """The drone's state as the page needs it, slow parts included."""
        age = time.time() - self.last_hb
        loss = 100.0 * self.gaps / max(1, self.rx + self.gaps)
        return dict(self.s, hb_age=round(age, 1), link_ok=age < LINK_LOST_S,
                    loss=round(loss, 1), bps=round(self.bps), texts=list(self.texts),
                    mission=list(self.mission), track=self.track[-300:])


POSLOG = None                                 # --poslog: a line per GLOBAL_POSITION_INT
SLOW = ("track", "texts", "mission")         # sent only when changed, or every 2 s


class GCS(asyncio.DatagramProtocol):
    def __init__(self):
        self.vehicles, self.parsers, self.clients = {}, {}, set()
        self.token = secrets.token_urlsafe(12)
        self.events = []
        self.out = MAV.MAVLink(None, srcSystem=GCS_SYSID, srcComponent=GCS_COMPID)
        self.ws_bytes, self.ws_msgs = 0, 0
        self.latency, self.age = [], []
        self.full_every = 10

    # ------------------------------------------------------------------ MAVLink side
    def connection_made(self, transport):
        self.transport = transport

    def datagram_received(self, data, addr):
        # one parser per sender address, so frames from two senders never mix
        parser = self.parsers.get(addr)
        if parser is None:
            parser = self.parsers[addr] = MAV.MAVLink(None, srcSystem=GCS_SYSID,
                                                      srcComponent=GCS_COMPID)
        try:
            msgs = parser.parse_buffer(data) or []
        except Exception:                               # noqa: BLE001  bad bytes: drop
            return
        for msg in msgs:
            sysid = msg.get_srcSystem()
            if msg.get_type() == "HEARTBEAT" and msg.autopilot == MAV.MAV_AUTOPILOT_INVALID:
                continue                                 # another GCS or a companion
            v = self.vehicles.get(sysid)
            if v is None:
                if msg.get_type() != "HEARTBEAT":
                    continue
                v = self.vehicles[sysid] = Vehicle(sysid, addr)
                self.event(f"new drone: system {sysid}")
            v.addr = addr
            v.count(msg, len(msg.get_msgbuf()))
            v.update(msg)
            if not v.streams_asked and v.last_hb:
                v.streams_asked = True
                asyncio.get_running_loop().create_task(self.ask_streams(v))

    def send(self, v, msg):
        self.transport.sendto(msg.pack(self.out), v.addr)

    def event(self, text):
        self.events.append((time.strftime("%H:%M:%S"), text))
        self.events = self.events[-20:]

    async def heartbeats(self):
        while True:
            for v in list(self.vehicles.values()):
                self.send(v, self.out.heartbeat_encode(MAV.MAV_TYPE_GCS,
                                                       MAV.MAV_AUTOPILOT_INVALID, 0, 0, 0))
            await asyncio.sleep(1.0)

    async def wait_for(self, v, kind, timeout, cond=None):
        loop = asyncio.get_running_loop()
        t_end = loop.time() + timeout
        while True:
            fut = loop.create_future()
            v.pending[kind] = fut
            try:
                msg = await asyncio.wait_for(fut, max(0.01, t_end - loop.time()))
            except asyncio.TimeoutError:
                return None
            finally:
                v.pending.pop(kind, None)
            if cond is None or cond(msg):
                return msg

    async def command(self, v, cmd, *p, timeout=1.5, retries=5):
        """COMMAND_LONG with retries; returns the MAV_RESULT name."""
        p = list(p) + [0.0] * (7 - len(p))
        for attempt in range(retries + 1):
            self.send(v, self.out.command_long_encode(v.sysid, 1, cmd, attempt, *p))
            ack = await self.wait_for(v, "COMMAND_ACK", timeout, lambda a: a.command == cmd)
            if ack is not None:
                return MAV.enums["MAV_RESULT"][ack.result].name.replace("MAV_RESULT_", "")
        return "NO ACK"

    async def ask_streams(self, v):
        for name, hz in STREAMS.items():
            mid = getattr(MAV, f"MAVLINK_MSG_ID_{name}")
            await self.command(v, MAV.MAV_CMD_SET_MESSAGE_INTERVAL, mid, 1e6 / hz)
        await self.command(v, MAV.MAV_CMD_REQUEST_MESSAGE, MAV.MAVLINK_MSG_ID_HOME_POSITION)
        self.event(f"system {v.sysid}: telemetry requested")

    async def upload(self, v, cmds):
        """The mission protocol (Section 28.2) with the same timeouts as gcs.py."""
        items = []
        for seq, (cmd, lat, lon, alt) in enumerate(cmds):
            x = 2 ** 31 - 1 if lat is None else int(round(lat * 1e7))
            y = 2 ** 31 - 1 if lon is None else int(round(lon * 1e7))
            frame = MAV.MAV_FRAME_MISSION if lat is None else \
                MAV.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
            items.append(self.out.mission_item_int_encode(v.sysid, 1, seq, frame, cmd, 0, 1,
                                                          0, 0, 0, 0, x, y, alt))
        last = self.out.mission_count_encode(v.sysid, 1, len(items))
        tries = 0
        while True:
            self.send(v, last)
            loop = asyncio.get_running_loop()
            futs = {k: loop.create_future() for k in ("MISSION_REQUEST", "MISSION_REQUEST_INT",
                                                      "MISSION_ACK")}
            v.pending.update(futs)
            done, _ = await asyncio.wait(futs.values(), timeout=1.5,
                                         return_when=asyncio.FIRST_COMPLETED)
            for k in futs:
                v.pending.pop(k, None)
            if not done:
                tries += 1
                if tries > 5:
                    return "GCS gave up"
                continue
            msg = done.pop().result()
            if msg.get_type() == "MISSION_ACK":
                if msg.type == MAV.MAV_MISSION_ACCEPTED:
                    v.mission = [(c[1], c[2]) for c in cmds if c[1] is not None]
                return MAV.enums["MAV_MISSION_RESULT"][msg.type].name
            tries = 0
            last = items[msg.seq]

    # ------------------------------------------------------------------ browser side
    async def handle_command(self, req):
        v = self.vehicles.get(int(req.get("sysid", 0)))
        what = req.get("cmd")
        if what == "latency":
            self.latency.extend(req.get("values", []))
            self.age.extend(req.get("age", []))
            return None
        if v is None:
            return "no such drone"
        if time.time() - v.last_hb > LINK_LOST_S:       # interlock: never command blind
            return "refused: link lost"
        if what == "arm":
            return await self.command(v, MAV.MAV_CMD_COMPONENT_ARM_DISARM, 1)
        if what == "disarm":
            return await self.command(v, MAV.MAV_CMD_COMPONENT_ARM_DISARM, 0)
        if what == "mode":
            num = {name: n for n, name in mavutil.mode_mapping_acm.items()}.get(req["mode"])
            if num is None:
                return "unknown mode"
            return await self.command(v, MAV.MAV_CMD_DO_SET_MODE,
                                      MAV.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, num)
        if what == "takeoff":
            return await self.command(v, MAV.MAV_CMD_NAV_TAKEOFF, 0, 0, 0, float("nan"),
                                      0, 0, float(req.get("alt", 30)))
        if what == "upload":
            return await self.upload(v, [tuple(c) for c in req["items"]])
        if what == "start":
            return await self.command(v, MAV.MAV_CMD_MISSION_START)
        return "unknown command"

    async def ws_handler(self, ws):
        self.clients.add(ws)

        async def reader():
            async for text in ws:
                req = json.loads(text)
                res = await self.handle_command(req)
                if res is not None:
                    self.event(f"{req.get('cmd')} system {req.get('sysid')}: {res}")
                    await ws.send(json.dumps(dict(type="result", id=req.get("id"),
                                                  result=res)))
        task = asyncio.create_task(reader())
        n, last = 0, {}
        try:
            while not task.done():
                # Five times a second: what moves (attitude, position, mode...). The
                # slow parts (track, messages, mission, events) only when they changed,
                # and all of them every full_every-th message, so a page that joins
                # late or misses a message catches up within 2 s. The first version
                # sent everything every time (full_every = 1): up to 9 kB a message.
                full = n % self.full_every == 0
                n += 1
                vehicles = {}
                for k, v in self.vehicles.items():
                    d = v.view()
                    for key in SLOW:
                        val = d.pop(key)
                        if full or (key != "track" and last.get((k, key)) != val):
                            d[key] = val
                            last[(k, key)] = val
                    vehicles[k] = d
                state = dict(type="state", t=time.time(), vehicles=vehicles)
                if full or last.get("events") != self.events:
                    state["events"] = last["events"] = list(self.events)
                text = json.dumps(state)
                await ws.send(text)
                self.ws_bytes += len(text)
                self.ws_msgs += 1
                await asyncio.sleep(0.2)
        finally:
            task.cancel()
            self.clients.discard(ws)

    def http(self, connection, request):
        path, _, query = request.path.partition("?")
        if path == "/ws":
            if f"token={self.token}" not in query:
                return connection.respond(403, "bad token\n")
            return None                                   # go on with the WebSocket
        if path in STATIC:
            name, ctype = STATIC[path]
            body = (HERE / "static" / name).read_bytes()
            return Response(200, "OK", Headers([("Content-Type", ctype),
                                                ("Content-Length", str(len(body))),
                                                ("Cache-Control", "no-store")]), body)
        return connection.respond(404, "not found\n")


async def main(mav_port, http_port, token=None, stats_file=None, full_every=10):
    gcs = GCS()
    gcs.full_every = full_every
    if token:
        gcs.token = token
    loop = asyncio.get_running_loop()
    await loop.create_datagram_endpoint(lambda: gcs, local_addr=("127.0.0.1", mav_port))
    asyncio.create_task(gcs.heartbeats())
    async with serve(gcs.ws_handler, "127.0.0.1", http_port, process_request=gcs.http):
        print(f"open http://127.0.0.1:{http_port}/?token={gcs.token}", flush=True)
        while True:
            await asyncio.sleep(1.0)
            if stats_file:
                Path(stats_file).write_text(json.dumps(dict(
                    ws_bytes=gcs.ws_bytes, ws_msgs=gcs.ws_msgs, latency=gcs.latency[-3000:],
                    age=gcs.age[-3000:],
                    vehicles={k: dict(rx=v.rx, gaps=v.gaps, bps=round(v.bps),
                                      mode=v.s["mode"], wp=v.s["wp"], alt=v.s["alt"],
                                      armed=v.s["armed"],
                                      lat=v.s["lat"], lon=v.s["lon"])
                              for k, v in gcs.vehicles.items()},
                    events=gcs.events)))


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--mav", type=int, default=14750)
    ap.add_argument("--http", type=int, default=8780)
    ap.add_argument("--token")
    ap.add_argument("--stats")
    ap.add_argument("--full-every", type=int, default=10)
    ap.add_argument("--poslog")
    a = ap.parse_args()
    if a.poslog:
        POSLOG = open(a.poslog, "w", buffering=1)
    asyncio.run(main(a.mav, a.http, a.token, a.stats, a.full_every))
