"""A MAVLink router (Section 28.3, Labs 28.3 and 28.6).

The rules are the ones on mavlink.io ("Routing") and in ArduPilot's
MAVLink_routing.cpp:

    * learn: a frame from system S, component C on endpoint E means "S/C lives
      behind E";
    * a frame with no target fields, or target system 0, is a broadcast: send it
      to every other endpoint;
    * a frame for S/C goes only to endpoints that have seen S/C (or S, when C is
      0), never back to the endpoint it came from, and nowhere if S/C is unknown;
    * frames are passed on unchanged (a signed frame stays valid).

mode="hub" instead sends every frame everywhere, as a simple forwarder does.
Each endpoint is a UDP socket: either it learns its peer from the first frame
(a drone that sends to us) or it has a fixed peer (a program that listens).
"""
import select
import socket
import threading
import time
from pathlib import Path

import mavgen_mini as MG
from radio import split_frames

_TARGETS = None


def targets():
    """msg_id -> (offset of target_system, offset of target_component or None)."""
    global _TARGETS
    if _TARGETS is None:
        from pymavlink.dialects.v20 import ardupilotmega
        msgs = MG.parse(Path(ardupilotmega.__file__).with_name("ardupilotmega.xml"))
        _TARGETS = {}
        for mid, m in msgs.items():
            pos, offs = 0, {}
            for f in m.ordered:
                offs[f.name] = pos
                pos += f.wire_size
            if "target_system" in offs:
                _TARGETS[mid] = (offs["target_system"], offs.get("target_component"))
        _TARGETS["names"] = {mid: m.name for mid, m in msgs.items()}
    return _TARGETS


def header(fr):
    """(sysid, compid, msg_id, target_sys or None, target_comp or None)."""
    t = targets()
    if fr[0] == 0xFD:
        n, sysid, compid = fr[1], fr[5], fr[6]
        mid = int.from_bytes(fr[7:10], "little")
        payload = fr[10:10 + n]
    else:                                               # MAVLink 1
        n, sysid, compid, mid = fr[1], fr[3], fr[4], fr[5]
        payload = fr[6:6 + n]
    if mid not in t:
        return sysid, compid, mid, None, None
    o_sys, o_comp = t[mid]
    # MAVLink 2 cuts trailing zeros: a missing byte is a zero
    ts = payload[o_sys] if o_sys < len(payload) else 0
    tc = None if o_comp is None else (payload[o_comp] if o_comp < len(payload) else 0)
    return sysid, compid, mid, ts, tc


class Endpoint:
    def __init__(self, name, port=0, peer=None):
        self.name = name
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", port))
        self.peer = peer                                 # None: learn from the first frame
        self.seen = set()                                # (sysid, compid) behind it
        self.systems = set()
        self.rx = self.tx = self.rx_bytes = self.tx_bytes = 0
        self.tx_names, self.rx_names = {}, {}

    def send(self, fr, name):
        if self.peer is not None:
            self.sock.sendto(fr, self.peer)
            self.tx += 1
            self.tx_bytes += len(fr)
            self.tx_names[name] = self.tx_names.get(name, 0) + 1


class Router:
    def __init__(self, endpoints, mode="route"):
        self.eps = endpoints
        self.mode = mode
        self.dropped_unknown = {}
        self.running = False

    def handle(self, src, data, addr):
        if src.peer is None:
            src.peer = addr
        names = targets()["names"]
        for fr in split_frames(data):
            if len(fr) < 8:
                continue
            sysid, compid, mid, ts, tc = header(fr)
            name = names.get(mid, f"#{mid}")
            src.rx += 1
            src.rx_bytes += len(fr)
            src.rx_names[name] = src.rx_names.get(name, 0) + 1
            src.seen.add((sysid, compid))
            src.systems.add(sysid)
            for ep in self.eps:
                if ep is src:
                    continue
                if self.mode == "hub" or ts is None or ts == 0:
                    ep.send(fr, name)
                elif (ts, tc) in ep.seen or ((tc is None or tc == 0) and ts in ep.systems):
                    ep.send(fr, name)
            if self.mode == "route" and ts not in (None, 0) and \
                    not any(ts in ep.systems for ep in self.eps if ep is not src):
                self.dropped_unknown[name] = self.dropped_unknown.get(name, 0) + 1

    def loop(self):
        self.running = True
        socks = {ep.sock: ep for ep in self.eps}
        while self.running:
            r, _, _ = select.select(list(socks), [], [], 0.1)
            for s in r:
                try:
                    data, addr = s.recvfrom(65536)
                except OSError:
                    continue
                self.handle(socks[s], data, addr)

    def start(self):
        self.thread = threading.Thread(target=self.loop, daemon=True, name="router")
        self.thread.start()
        return self

    def stop(self):
        self.running = False
        self.thread.join(timeout=2)
        for ep in self.eps:
            ep.sock.close()

    def table(self):
        return {ep.name: sorted(f"{s}/{c}" for s, c in ep.seen) for ep in self.eps}
