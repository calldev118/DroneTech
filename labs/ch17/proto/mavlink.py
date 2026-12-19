"""MAVLink 2 frames by hand (Section 17.7, a preview of Chapter 28).

    0xFD len incompat compat seq sysid compid msgid(3, LE) payload crc(2) [sig(13)]

The CRC (CRC-16/MCRF4XX) covers every byte after 0xFD up to the end of the
payload, and then one more byte, CRC_EXTRA, which is not sent: a number made
from the message's definition. If two programs disagree on a message's
fields, the CRC fails and the message is dropped. MAVLink 2 also cuts the
zero bytes off the end of the payload before sending.
"""
import struct

from crc import crc16_mcrf4xx

STX_V2, STX_V1 = 0xFD, 0xFE

# id: (name, CRC_EXTRA, payload length) — checked against pymavlink by
# labs/ch17/proto/verify_libs.py
MSGS = {
    0: ("HEARTBEAT", 50, 9), 1: ("SYS_STATUS", 124, 43), 2: ("SYSTEM_TIME", 137, 12),
    22: ("PARAM_VALUE", 220, 25), 24: ("GPS_RAW_INT", 24, 52), 27: ("RAW_IMU", 144, 29),
    29: ("SCALED_PRESSURE", 115, 16), 30: ("ATTITUDE", 39, 28),
    31: ("ATTITUDE_QUATERNION", 246, 48), 32: ("LOCAL_POSITION_NED", 185, 28),
    33: ("GLOBAL_POSITION_INT", 104, 28), 35: ("RC_CHANNELS_RAW", 244, 22),
    36: ("SERVO_OUTPUT_RAW", 222, 37), 42: ("MISSION_CURRENT", 28, 6),
    49: ("GPS_GLOBAL_ORIGIN", 39, 20), 62: ("NAV_CONTROLLER_OUTPUT", 183, 26),
    65: ("RC_CHANNELS", 118, 42), 66: ("REQUEST_DATA_STREAM", 148, 6),
    74: ("VFR_HUD", 20, 20), 76: ("COMMAND_LONG", 152, 33), 77: ("COMMAND_ACK", 143, 10),
    87: ("POSITION_TARGET_GLOBAL_INT", 150, 51), 111: ("TIMESYNC", 34, 16),
    116: ("SCALED_IMU2", 76, 24), 125: ("POWER_STATUS", 203, 6),
    129: ("SCALED_IMU3", 46, 24), 133: ("TERRAIN_REQUEST", 6, 18),
    136: ("TERRAIN_REPORT", 1, 22),
    137: ("SCALED_PRESSURE2", 195, 16), 147: ("BATTERY_STATUS", 154, 54),
    148: ("AUTOPILOT_VERSION", 178, 78), 152: ("MEMINFO", 208, 8),
    162: ("FENCE_STATUS", 189, 9), 163: ("AHRS", 127, 28), 164: ("SIMSTATE", 154, 44),
    165: ("HWSTATUS", 21, 3), 168: ("WIND", 1, 12), 178: ("AHRS2", 47, 24),
    193: ("EKF_STATUS_REPORT", 71, 26), 194: ("PID_TUNING", 98, 33),
    226: ("RPM", 207, 8), 241: ("VIBRATION", 90, 32), 242: ("HOME_POSITION", 104, 60),
    245: ("EXTENDED_SYS_STATE", 130, 2), 253: ("STATUSTEXT", 83, 54),
    11030: ("ESC_TELEMETRY_1_TO_4", 144, 44), 11039: ("MCU_STATUS", 142, 9),
}


def pack_v2(msgid, payload, seq=0, sysid=1, compid=1):
    """Build one MAVLink 2 frame (unsigned)."""
    payload = bytes(payload).rstrip(b"\x00") or b"\x00"     # trailing zeros cut
    hdr = bytes([len(payload), 0, 0, seq & 0xFF, sysid, compid]) + msgid.to_bytes(3, "little")
    crc = crc16_mcrf4xx(hdr + payload)
    crc = crc16_mcrf4xx(bytes([MSGS[msgid][1]]), crc)
    return bytes([STX_V2]) + hdr + payload + crc.to_bytes(2, "little")


def heartbeat(mav_type=2, autopilot=3, base_mode=0x51, custom_mode=0, status=3, seq=0):
    """HEARTBEAT: custom_mode uint32 first (fields are sorted by size), then
    type, autopilot, base_mode, system_status, mavlink_version (3)."""
    p = struct.pack("<IBBBBB", custom_mode, mav_type, autopilot, base_mode, status, 3)
    return pack_v2(0, p, seq)


def attitude(t_ms, roll, pitch, yaw, p, q, r, seq=0):
    return pack_v2(30, struct.pack("<I6f", t_ms, roll, pitch, yaw, p, q, r), seq)


def parse(stream):
    """Split a byte stream into MAVLink frames; check each CRC when the
    message is in MSGS. Returns (frames, counters)."""
    frames, i = [], 0
    cnt = dict(ok=0, bad_crc=0, unknown=0, junk=0, v1=0)
    data = bytes(stream)
    while i < len(data):
        stx = data[i]
        if stx not in (STX_V2, STX_V1):
            i += 1
            cnt["junk"] += 1
            continue
        if stx == STX_V1:                      # MAVLink 1: 6-byte header
            if i + 8 > len(data):
                break
            n = data[i + 1]
            end = i + 6 + n + 2
            if end > len(data):
                break
            cnt["v1"] += 1
            i = end
            continue
        if i + 10 > len(data):
            break
        n, incompat = data[i + 1], data[i + 2]
        end = i + 10 + n + 2 + (13 if incompat & 1 else 0)
        if end > len(data):
            break
        msgid = int.from_bytes(data[i + 7:i + 10], "little")
        frame = data[i:end]
        if msgid in MSGS:
            crc = crc16_mcrf4xx(frame[1:10 + n])
            crc = crc16_mcrf4xx(bytes([MSGS[msgid][1]]), crc)
            if crc != int.from_bytes(frame[10 + n:12 + n], "little"):
                cnt["bad_crc"] += 1
                i += 1
                continue
            cnt["ok"] += 1
        else:
            cnt["unknown"] += 1
        frames.append(dict(msgid=msgid, name=MSGS.get(msgid, ("?",))[0], seq=frame[4],
                           sysid=frame[5], compid=frame[6], length=len(frame),
                           payload=frame[10:10 + n]))
        i = end
    return frames, cnt


if __name__ == "__main__":
    hb = heartbeat()
    print("HEARTBEAT, ArduCopter-like:", hb.hex(" ").upper(), f"({len(hb)} bytes)")
    fr, c = parse(hb + attitude(1000, 0.1, -0.05, 1.57, 0, 0, 0.2, seq=1))
    print([f["name"] for f in fr], c)
