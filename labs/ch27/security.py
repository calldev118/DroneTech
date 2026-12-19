"""Lab 27.6, part 2: what a binding phrase is, and what MAVLink 2 signing stops.

    tools/sitl/venv/bin/python labs/ch27/security.py

1. ExpressLRS turns the binding phrase into a 6-byte UID exactly as its build script does
   (4.1.0 src/python/build_flags.py: MD5 of the whole -DMY_BINDING_PHRASE="..." flag,
   first 6 bytes). It keeps pilots' links apart; ExpressLRS does not encrypt.
2. MAVLink 2 signing with pymavlink: a disarm command is signed with a 32-byte key and
   checked by a second MAVLink object, then tampered with, replayed, sent with the wrong key
   and sent unsigned. Nothing is transmitted; the bytes stay in this program.
Writes results/security.json.
"""
import hashlib
import json
import os
from pathlib import Path

os.environ.setdefault("MAVLINK20", "1")
from pymavlink.dialects.v20 import common as mavlink  # noqa: E402

HERE = Path(__file__).resolve().parent
RES = HERE / "results"


def elrs_uid(phrase):
    flag = f'-DMY_BINDING_PHRASE="{phrase}"'
    return list(hashlib.md5(flag.encode()).digest()[:6])


class Sink:
    """A file-like object that only keeps the bytes it is given."""
    def __init__(self):
        self.buf = b""

    def write(self, b):
        self.buf += bytes(b)


def make(key, sysid, sign=True):
    m = mavlink.MAVLink(Sink(), srcSystem=sysid, srcComponent=1)
    if key is not None:
        m.signing.secret_key = key
        m.signing.link_id = 1
        m.signing.sign_outgoing = sign
        m.signing.timestamp = 1_000_000
    return m


def receive(rx, frame):
    try:
        msgs = rx.parse_buffer(frame)
        return "accepted" if msgs else "rejected"
    except mavlink.MAVError as e:
        return f"rejected ({e})"


def main():
    RES.mkdir(exist_ok=True)
    out = {"elrs": {}, "mavlink": {}}
    for phrase in ("rd2 survey team", "rd2 survey team."):
        uid = elrs_uid(phrase)
        out["elrs"][phrase] = uid
        print(f"ExpressLRS UID for {phrase!r:38s}: {','.join(map(str, uid))}")

    key = hashlib.sha256(b"RD-2 ground station key, kept off the internet").digest()
    gcs = make(key, 255)
    drone = make(key, 1)
    drone.signing.allow_unsigned_callback = lambda mav, msgid: False

    def disarm(m):
        msg = m.command_long_encode(1, 1, mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
                                    0, 21196, 0, 0, 0, 0, 0)
        return bytes(msg.pack(m))

    signed = disarm(gcs)
    unsigned = disarm(make(None, 255))
    out["mavlink"]["len_signed"] = len(signed)
    out["mavlink"]["len_unsigned"] = len(unsigned)
    print(f"\nCOMMAND_LONG (disarm): {len(unsigned)} bytes unsigned, {len(signed)} signed"
          f" (+{len(signed) - len(unsigned)}: link id 1, timestamp 6, signature 6)")

    tests = []
    tests.append(("genuine, signed", receive(drone, signed)))
    bad = bytearray(signed)
    bad[14] ^= 0x01                                  # one payload bit
    tests.append(("one payload bit changed", receive(drone, bytes(bad))))
    forged = bytearray(signed)
    forged[14] ^= 0x01                               # same change, CRC made good again
    n = 10 + forged[1]                               # header + payload
    crc = mavlink.x25crc(forged[1:n])
    crc.accumulate(bytes([mavlink.MAVLink_command_long_message.crc_extra]))
    forged[n:n + 2] = crc.crc.to_bytes(2, "little")
    tests.append(("changed, CRC recomputed", receive(drone, bytes(forged))))
    tests.append(("genuine frame replayed", receive(drone, signed)))
    tests.append(("signed with the wrong key",
                  receive(drone, disarm(make(hashlib.sha256(b"guess").digest(), 255)))))
    tests.append(("unsigned", receive(drone, unsigned)))
    tests.append(("next genuine frame", receive(drone, disarm(gcs))))
    out["mavlink"]["tests"] = tests
    for name, r in tests:
        print(f"  {name:28s} -> {r}")
    (RES / "security.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
