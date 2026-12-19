"""GNSS receiver messages: NMEA 0183 text and u-blox UBX binary (Section 17.6).

NMEA:  $GNGGA,...,*hh<CR><LF>   readable text, XOR checksum, 4800-115200 baud
UBX:   B5 62 class id len(2, LE) payload CK_A CK_B   binary, Fletcher checksum

The example position is the Rajpath / Kartavya Path lawns in New Delhi.
"""
import struct

from crc import fletcher8, nmea_xor


def nmea(body):
    return f"${body}*{nmea_xor(body):02X}\r\n"


def gga(utc="063015.00", lat=28.6129, lon=77.2295, fix=1, sats=12, hdop=0.8, alt=216.4,
        geoid=-35.2):
    """GGA: time, position, fix quality, satellites, HDOP, altitude."""
    def dm(v, deg_digits):
        d = int(abs(v))
        return f"{d:0{deg_digits}d}{(abs(v) - d) * 60:08.5f}"
    body = (f"GNGGA,{utc},{dm(lat, 2)},{'N' if lat >= 0 else 'S'},{dm(lon, 3)},"
            f"{'E' if lon >= 0 else 'W'},{fix},{sats:02d},{hdop:.1f},{alt:.1f},M,{geoid:.1f},M,,")
    return nmea(body)


def parse_nmea(line):
    line = line.strip()
    if not line.startswith("$") or "*" not in line:
        return None
    body, hh = line[1:].split("*")
    if nmea_xor(body) != int(hh, 16):
        return None
    return body.split(",")


def ubx(cls, mid, payload):
    head = bytes([cls, mid]) + len(payload).to_bytes(2, "little")
    a, b = fletcher8(head + payload)
    return b"\xb5\x62" + head + payload + bytes([a, b])


NAV_PVT = (0x01, 0x07)
PVT_FMT = "<IHBBBBBBIiBBBBiiiiIIiiiiiIIHBBBBBBihH"     # 92 bytes


def nav_pvt(lat=28.6129, lon=77.2295, h_msl=216.4, vel_ned=(1.2, -0.4, 0.0), sats=18,
            itow=196215000, h_acc=0.9, fix=3):
    """UBX-NAV-PVT: the one message a flight controller needs: time, fix,
    position (1e-7 deg, mm), velocity (mm/s), accuracies. 92-byte payload."""
    vn, ve, vd = (int(v * 1000) for v in vel_ned)
    gspeed = int((vn ** 2 + ve ** 2) ** 0.5)
    p = struct.pack(PVT_FMT, itow, 2026, 12, 16, 6, 30, 15, 0x37, 25, 0, fix, 0x01, 0xEA,
                    sats, int(lon * 1e7), int(lat * 1e7), int((h_msl - 35.2) * 1000),
                    int(h_msl * 1000), int(h_acc * 1000), int(h_acc * 1500), vn, ve, vd,
                    gspeed, 0, 300, 50000, 120, 0, 0, 0, 0, 0, 0, 0, 0, 0)
    assert len(p) == 92
    return ubx(*NAV_PVT, p)


def parse_ubx(frame):
    if frame[:2] != b"\xb5\x62":
        return None
    n = int.from_bytes(frame[4:6], "little")
    if fletcher8(frame[2:6 + n]) != (frame[6 + n], frame[7 + n]):
        return None
    cls, mid, p = frame[2], frame[3], frame[6:6 + n]
    if (cls, mid) == NAV_PVT:
        v = struct.unpack(PVT_FMT, p)
        return dict(fix=v[10], sats=v[13], lon=v[14] / 1e7, lat=v[15] / 1e7,
                    h_msl=v[17] / 1000, h_acc=v[18] / 1000, vel_ned=(v[20] / 1000,
                    v[21] / 1000, v[22] / 1000))
    return dict(cls=cls, id=mid, payload=p)


if __name__ == "__main__":
    s = gga()
    print(s.strip(), f"({len(s)} bytes)")
    print(parse_nmea(s)[:7])
    f = nav_pvt()
    print("NAV-PVT", len(f), "bytes:", parse_ubx(f))
