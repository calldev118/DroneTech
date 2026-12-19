"""A simulated telemetry radio between a drone and a ground station (Labs 28.2 and 28.6).

    drone (SITL) --UDP--> [ Radio ] --UDP--> ground-station program
                 <--UDP--           <--UDP--

The radio cuts each UDP datagram into MAVLink frames and treats every frame
like a packet over the air:

    loss     each frame is lost with probability p (independently, in each direction)
    delay    a fixed one-way delay (the radio's own latency)
    baud     optional: the air rate in bit/s (10 bits per byte, as a UART); frames queue
             behind each other, and when more than `buffer` bytes are waiting the new
             frame is thrown away, as a real radio's full buffer does

and writes a trace: time, direction, message, sequence number, size and what
happened to the frame. Nothing here knows MAVLink beyond its framing, except
the trace, which uses Lab 28.1's decoder to name the messages.
"""
import heapq
import random
import select
import socket
import threading
import time
from pathlib import Path

import mavgen_mini as MG

_MSGS = None


def messages():
    global _MSGS
    if _MSGS is None:
        from pymavlink.dialects.v20 import ardupilotmega
        _MSGS = MG.parse(Path(ardupilotmega.__file__).with_name("ardupilotmega.xml"))
    return _MSGS


def split_frames(data):
    """MAVLink 1 and 2 frames in one datagram (SITL often sends several together)."""
    out, i = [], 0
    while i < len(data):
        stx = data[i]
        if stx == 0xFD and i + 1 < len(data):
            n = data[i + 1]
            signed = i + 2 < len(data) and data[i + 2] & 0x01
            size = 12 + n + (13 if signed else 0)
        elif stx == 0xFE and i + 1 < len(data):
            size = 8 + data[i + 1]
        else:                                           # not a start byte: skip it
            i += 1
            continue
        out.append(data[i:i + size])
        i += size
    return out


def describe(frame):
    """(name, msg_id, sysid, compid, seq, extra) for the trace."""
    msgs = messages()
    if frame[0] == 0xFD and len(frame) >= 12:
        mid = int.from_bytes(frame[7:10], "little")
        sysid, compid, seq = frame[5], frame[6], frame[4]
    elif frame[0] == 0xFE and len(frame) >= 8:
        mid, sysid, compid, seq = frame[5], frame[3], frame[4], frame[2]
    else:
        return ("?", -1, 0, 0, 0, {})
    m = msgs.get(mid)
    extra = {}
    if m is not None and frame[0] == 0xFD and m.name in WATCH:
        try:
            _, v, _ = MG.decode(frame, msgs)
            extra = {k: v[k] for k in WATCH[m.name] if k in v}
        except ValueError:
            pass
    return (m.name if m else f"#{mid}", mid, sysid, compid, seq, extra)


# the fields worth keeping in the trace (sequence diagrams, retries)
WATCH = {
    "MISSION_COUNT": ("count", "mission_type"), "MISSION_REQUEST_INT": ("seq",),
    "MISSION_REQUEST": ("seq",), "MISSION_ITEM_INT": ("seq", "command"),
    "MISSION_ACK": ("type", "mission_type"), "MISSION_REQUEST_LIST": ("mission_type",),
    "COMMAND_LONG": ("command", "confirmation"), "COMMAND_ACK": ("command", "result"),
    "PARAM_VALUE": ("param_index", "param_count"), "PARAM_REQUEST_READ": ("param_index",),
}


class Radio:
    """Relay between a drone-side UDP port and a ground-side UDP address."""

    def __init__(self, drone_port, ground_addr, loss_down=0.0, loss_up=0.0, delay=0.0,
                 baud=None, buffer=2048, seed=1, trace=True, name="radio"):
        self.name = name
        self.sd = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sd.bind(("127.0.0.1", drone_port))         # the drone sends here
        self.sg = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sg.bind(("127.0.0.1", 0))                  # the ground program replies here
        self.ground_addr = ground_addr
        self.drone_addr = None
        self.loss = {"down": loss_down, "up": loss_up}
        self.delay, self.baud, self.buffer = delay, baud, buffer
        self.rng = random.Random(seed)
        self.queue = []                                 # (deliver_at, n, direction, frame)
        self.busy_until = {"down": 0.0, "up": 0.0}
        self.waiting = {"down": 0, "up": 0}
        self.n = 0
        self.keep_trace = trace
        self.trace = []
        self.counts = {d: dict(frames=0, bytes=0, lost=0, overflow=0) for d in ("down", "up")}
        self.t0 = time.time()
        self.running = False

    @property
    def ground_port(self):
        return self.sg.getsockname()[1]

    def set_loss(self, down=None, up=None):
        if down is not None:
            self.loss["down"] = down
        if up is not None:
            self.loss["up"] = up

    def _in(self, direction, data):
        now = time.time()
        for fr in split_frames(data):
            c = self.counts[direction]
            c["frames"] += 1
            c["bytes"] += len(fr)
            fate = "ok"
            if self.rng.random() < self.loss[direction]:
                fate = "lost"
                c["lost"] += 1
            elif self.baud and self.waiting[direction] + len(fr) > self.buffer:
                fate = "overflow"
                c["overflow"] += 1
            if self.keep_trace:
                name, mid, sysid, compid, seq, extra = describe(fr)
                self.trace.append(dict(t=round(now - self.t0, 4), dir=direction, msg=name,
                                       sys=sysid, comp=compid, pseq=seq, len=len(fr),
                                       fate=fate, **extra))
            if fate != "ok":
                continue
            t = now + self.delay
            if self.baud:
                start = max(now, self.busy_until[direction])
                done = start + len(fr) * 10 / self.baud
                self.busy_until[direction] = done
                self.waiting[direction] += len(fr)
                t = done + self.delay
            self.n += 1
            heapq.heappush(self.queue, (t, self.n, direction, fr))

    def _deliver(self, now):
        while self.queue and self.queue[0][0] <= now:
            _, _, direction, fr = heapq.heappop(self.queue)
            if self.baud:
                self.waiting[direction] -= len(fr)
            if direction == "down":
                self.sg.sendto(fr, self.ground_addr)
            elif self.drone_addr is not None:
                self.sd.sendto(fr, self.drone_addr)

    def loop(self):
        self.running = True
        while self.running:
            now = time.time()
            wait = 0.05 if not self.queue else max(0.0, min(0.05, self.queue[0][0] - now))
            r, _, _ = select.select([self.sd, self.sg], [], [], wait)
            for s in r:
                try:
                    data, addr = s.recvfrom(65536)
                except OSError:
                    continue
                if s is self.sd:
                    self.drone_addr = addr
                    self._in("down", data)
                else:
                    self._in("up", data)
            self._deliver(time.time())

    def start(self):
        self.thread = threading.Thread(target=self.loop, daemon=True, name=self.name)
        self.thread.start()
        return self

    def stop(self):
        self.running = False
        self.thread.join(timeout=2)
        self.sd.close()
        self.sg.close()

    def mark(self, text):
        """Put a note into the trace (start and end of an experiment)."""
        self.trace.append(dict(t=round(time.time() - self.t0, 4), dir="note", msg=text))
