"""Record the raw MAVLink bytes ArduCopter sends, and count them (Section 17.7).

    python3 labs/ch17/mavlink/capture_sitl.py          # runs SITL for ~20 s
    python3 labs/ch17/mavlink/capture_sitl.py --stats  # only re-count the saved file

Starts ArduCopter SITL (tools/sitl, Chapter 3) on its own, connects to its
first serial port (TCP 5760) as a ground station would, and records:
  0-5 s    what it sends before anyone asks for anything
  5-15 s   after a REQUEST_DATA_STREAM (all streams, 4 Hz) built by hand with
           labs/ch17/proto/mavlink.py
The bytes go to results/sitl_mavlink.bin; every frame is checked with the
hand-written parser, and the traffic is compared with a 57,600 baud radio.
"""
import collections
import os
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
LAB = HERE.parent
ROOT = LAB.parents[1]
sys.path.insert(0, str(LAB / "proto"))
sys.dont_write_bytecode = True
import mavlink  # noqa: E402

AP = ROOT / "tools" / "sitl" / "ardupilot"
RUN = ROOT / "tools" / "sitl" / "run-ch17"
RES = LAB / "results"
T_QUIET, T_STREAM = 5.0, 10.0


def capture():
    RUN.mkdir(parents=True, exist_ok=True)
    cmd = ["nice", "-n", "10", str(AP / "build" / "sitl" / "bin" / "arducopter"),
           "--model", "+", "--speedup", "1", "-I0", "-w",
           "--defaults", str(AP / "Tools" / "autotest" / "default_params" / "copter.parm"),
           "--home", "28.6129,77.2295,216,0"]
    log = open(RUN / "sitl.log", "w")
    sim = subprocess.Popen(cmd, cwd=RUN, stdout=log, stderr=subprocess.STDOUT,
                           start_new_session=True)
    try:
        s = None
        for _ in range(60):
            try:
                s = socket.create_connection(("127.0.0.1", 5760), timeout=1)
                break
            except OSError:
                time.sleep(0.5)
        if s is None:
            raise SystemExit("SITL did not open TCP 5760")
        s.settimeout(0.2)
        chunks, t0, sent = [], time.time(), False
        while time.time() - t0 < T_QUIET + T_STREAM:
            if not sent and time.time() - t0 >= T_QUIET:
                # REQUEST_DATA_STREAM: rate (uint16) first, then target system,
                # target component, stream id (0 = all), start (1)
                req = mavlink.pack_v2(66, struct.pack("<HBBBB", 4, 1, 1, 0, 1), sysid=255,
                                      compid=190)
                s.sendall(req)
                sent = True
                chunks.append((time.time() - t0, b"<REQUEST>"))
            try:
                data = s.recv(65536)
                if data:
                    chunks.append((time.time() - t0, data))
            except socket.timeout:
                pass
        s.close()
    finally:
        os.killpg(sim.pid, 15)                    # stop only the SITL we started
        sim.wait(timeout=20)
        log.close()
    quiet = b"".join(d for t, d in chunks if t < T_QUIET and d != b"<REQUEST>")
    stream = b"".join(d for t, d in chunks if t >= T_QUIET and d != b"<REQUEST>")
    (RES / "sitl_mavlink.bin").write_bytes(len(quiet).to_bytes(4, "little") + quiet + stream)
    return quiet, stream


def stats(quiet, stream):
    lines = ["ArduCopter SITL (tools/sitl, Copter-4.7.3), raw MAVLink on TCP 5760", ""]
    for label, data, secs in (("before any request", quiet, T_QUIET),
                              ("after REQUEST_DATA_STREAM all at 4 Hz", stream, T_STREAM)):
        frames, cnt = mavlink.parse(data)
        per = collections.Counter(f["name"] if f["name"] != "?" else f"id {f['msgid']}"
                                  for f in frames)
        nbytes = collections.Counter()
        for f in frames:
            nbytes[f["name"] if f["name"] != "?" else f"id {f['msgid']}"] += f["length"]
        bps = len(data) / secs
        lines.append(f"{label}: {len(data)} bytes in {secs:g} s = {bps:.0f} B/s "
                     f"({bps * 10 / 57600 * 100:.0f} % of a 57,600 baud radio), "
                     f"{len(frames)} frames; CRC ok {cnt['ok']}, bad {cnt['bad_crc']}, "
                     f"not in table {cnt['unknown']}, MAVLink 1 {cnt['v1']}, other bytes "
                     f"{cnt['junk']}")
        for name, n in per.most_common(14):
            lines.append(f"    {name:26s} {n / secs:6.1f} /s  {nbytes[name] / secs:7.0f} B/s")
        hb = next((f for f in frames if f["msgid"] == 0), None)
        if hb:
            i = data.find(bytes([0xFD, len(hb["payload"])]))
            while i >= 0:
                fr, _ = mavlink.parse(data[i:i + 30])
                if fr and fr[0]["msgid"] == 0:
                    raw = data[i:i + fr[0]["length"]]
                    lines.append(f"  a HEARTBEAT as sent: {raw.hex(' ').upper()}")
                    break
                i = data.find(bytes([0xFD, len(hb["payload"])]), i + 1)
        lines.append("")
    lines.append("The 'other bytes' before the request are ArduCopter's boot messages, printed as "
                 "plain text on the same port before MAVLink starts.")
    text = "\n".join(lines)
    (RES / "sitl_mavlink.txt").write_text(text + "\n")
    print(text)


if __name__ == "__main__":
    if "--stats" in sys.argv:
        raw = (RES / "sitl_mavlink.bin").read_bytes()
        n = int.from_bytes(raw[:4], "little")
        stats(raw[4:4 + n], raw[4 + n:])
    else:
        stats(*capture())
