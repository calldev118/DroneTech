"""Check the hand-written protocol code against the libraries the real tools use.

    tools/sitl/venv/bin/python labs/ch17/proto/verify_libs.py   # pymavlink, dronecan, pynmeagps
    tools/venv/bin/python labs/ch17/proto/verify_libs.py        # pyubx2

Each check builds the same message both ways and compares the bytes. A
library that is not installed in the Python you run is skipped and reported.
"""
import random
import struct
import sys

sys.dont_write_bytecode = True
import can as mycan          # noqa: E402  (this folder's modules)
import gnss                  # noqa: E402
import mavlink               # noqa: E402

lines = []


def report(name, ok, detail=""):
    lines.append(f"{'PASS' if ok else 'FAIL'}  {name}  {detail}")
    print(lines[-1])
    return ok


def check_pymavlink():
    from pymavlink.dialects.v20 import ardupilotmega as m
    bad = [i for i, (n, ex, size) in mavlink.MSGS.items()
           if m.mavlink_map[i].crc_extra != ex or m.mavlink_map[i].unpacker.size != size]
    report("MAVLink CRC_EXTRA and payload sizes for %d messages" % len(mavlink.MSGS),
           not bad, f"differ: {bad}" if bad else "")
    mav = m.MAVLink(None, srcSystem=1, srcComponent=1)
    rng = random.Random(1)
    ok = True
    for seq in range(200):
        a = [rng.uniform(-3, 3) for _ in range(6)]
        mav.seq = seq
        ref = m.MAVLink_attitude_message(seq * 4, *a).pack(mav)
        mine = mavlink.attitude(seq * 4, *a, seq=seq)
        ok &= ref == mine
    mav.seq = 0
    hb = m.MAVLink_heartbeat_message(2, 3, 0x51, 0, 3, 3).pack(mav)
    ok &= hb == mavlink.heartbeat()
    report("MAVLink 2 HEARTBEAT + 200 random ATTITUDE frames byte-identical", ok)


def check_dronecan():
    import dronecan
    rng = random.Random(2)
    ok = True
    for n in (4, 8):
        for _ in range(100):
            cmds = [rng.randint(-8192, 8191) for _ in range(n)]
            msg = dronecan.uavcan.equipment.esc.RawCommand(cmd=cmds)
            tid = rng.randint(0, 31)
            t = dronecan.transport.Transfer(transfer_id=tid, source_node_id=1, payload=msg,
                                            transfer_priority=0)
            ref = [bytes(f.bytes) for f in t.to_frames()]
            dt = dronecan.get_dronecan_data_type(msg)
            mine = mycan.dronecan_frames(mycan.esc_rawcommand_payload(cmds), tid,
                                         dt.get_data_type_signature())
            ok &= ref == mine and t.message_id == mycan.dronecan_id(0, dt.default_dtid, 1)
    report("DroneCAN esc.RawCommand, 4 and 8 ESCs, frames + 29-bit ID identical", ok,
           "(4 ESCs: 1 frame, 8 ESCs: 3 frames)")


def check_pynmeagps():
    from pynmeagps import NMEAReader
    s = gnss.gga()
    msg = NMEAReader.parse(s.encode())
    ok = abs(msg.lat - 28.6129) < 1e-6 and abs(msg.lon - 77.2295) < 1e-6 and msg.numSV == 12
    report("NMEA GGA parsed by pynmeagps (checksum, lat, lon, satellites)", ok,
           f"lat {msg.lat}, lon {msg.lon}")


def check_pyubx2():
    from pyubx2 import UBXReader
    f = gnss.nav_pvt()
    msg = UBXReader.parse(f)
    ok = (msg.identity == "NAV-PVT" and abs(msg.lat - 28.6129) < 1e-7 and
          abs(msg.lon - 77.2295) < 1e-7 and msg.numSV == 18 and msg.hMSL == 216400 and
          msg.velN == 1200 and msg.velE == -400)
    report("UBX NAV-PVT parsed by pyubx2 (checksum and fields)", ok,
           f"{msg.identity} lat {msg.lat} lon {msg.lon} hMSL {msg.hMSL} mm")


for name, fn in (("pymavlink", check_pymavlink), ("dronecan", check_dronecan),
                 ("pynmeagps", check_pynmeagps), ("pyubx2", check_pyubx2)):
    try:
        fn()
    except ImportError:
        lines.append(f"SKIP  {name} not installed in {sys.executable}")
        print(lines[-1])

if "--save" in sys.argv:
    from pathlib import Path
    out = Path(__file__).resolve().parents[1] / "results" / "verify_libs.txt"
    old = out.read_text().splitlines() if out.exists() else []
    keep = [l for l in old if not l.startswith("SKIP") and l not in lines]
    out.write_text("\n".join(sorted(set(keep + [l for l in lines if not l.startswith("SKIP")])))
                   + "\n")
