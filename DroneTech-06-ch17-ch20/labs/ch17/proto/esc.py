"""ESC telemetry and MSP (Section 17.6).

KISS / BLHeli_32 serial telemetry: one 10-byte answer per request, 115,200
baud, from the ESC whose DShot frame had the telemetry bit set:
    temp(°C) volt(0.01 V, 2) current(0.01 A, 2) mAh(2) eRPM/100(2) CRC-8(poly 0x07)
(ArduPilot AP_BLHeli.cpp: rpm = value * 200 / motor poles.)

MSP, the MultiWii Serial Protocol, used by Betaflight and INAV configurators
and by digital FPV goggles for on-screen display:
    v1: '$' 'M' '<' size cmd payload xor          (request to the FC)
    v2: '$' 'X' '<' flag cmd(2) size(2) payload crc8(0xD5)
"""
import struct

from crc import crc8


def kiss_telem(temp_c, volts, amps, mah, rpm, poles=12):
    erpm100 = int(round(rpm * poles / 2 / 100))
    body = struct.pack(">BHHHH", temp_c, int(round(volts * 100)), int(round(amps * 100)),
                       mah, erpm100)
    return body + bytes([crc8(body, 0x07)])


def kiss_decode(frame, poles=12):
    if len(frame) != 10 or crc8(frame[:9], 0x07) != frame[9]:
        return None
    t, v, i, mah, e = struct.unpack(">BHHHH", frame[:9])
    return dict(temp_c=t, volts=v / 100, amps=i / 100, mah=mah, rpm=e * 200 / poles)


def msp_v1(cmd, payload=b"", direction="<"):
    size = len(payload)
    x = size ^ cmd
    for b in payload:
        x ^= b
    return b"$M" + direction.encode() + bytes([size, cmd]) + payload + bytes([x])


def msp_v2(cmd, payload=b"", direction="<", flag=0):
    head = bytes([flag]) + cmd.to_bytes(2, "little") + len(payload).to_bytes(2, "little")
    return b"$X" + direction.encode() + head + payload + bytes([crc8(head + payload)])


MSP_ATTITUDE = 108


def msp_attitude_reply(roll_deg, pitch_deg, yaw_deg):
    """MSP_ATTITUDE: roll and pitch in 0.1 degree (int16), heading in degrees."""
    p = struct.pack("<hhh", int(roll_deg * 10), int(pitch_deg * 10), int(yaw_deg))
    return msp_v1(MSP_ATTITUDE, p, ">")


if __name__ == "__main__":
    f = kiss_telem(41, 15.62, 6.21, 1234, 5002)          # RD-2 hover (Chapter 13)
    print("KISS telemetry:", f.hex(" ").upper(), kiss_decode(f))
    print("MSP v1 request ATTITUDE:", msp_v1(MSP_ATTITUDE).hex(" ").upper())
    print("MSP v1 reply:", msp_attitude_reply(2.5, -1.0, 90).hex(" ").upper())
    print("MSP v2 request ATTITUDE:", msp_v2(MSP_ATTITUDE).hex(" ").upper())
