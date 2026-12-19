"""Receiver protocols: SBUS, CRSF, iBUS and PPM (Section 17.5).

Encoders build the exact bytes a receiver sends; decoders take them apart
again, as ArduPilot's AP_RCProtocol and PX4's rc library do. Channel values
are converted to microseconds with the same scales ArduPilot uses:

    SBUS:  us = value * 1000/1600 + 875     (AP_RCProtocol_SBUS.cpp)
    CRSF:  us = (value - 992) * 5/8 + 1500  (TBS: TICKS_TO_US)
"""
from crc import crc8, ibus_sum

# ----------------------------------------------------------------- 11-bit packing
def pack11(values):
    """Pack 11-bit channel values into bytes, least significant bit first
    (SBUS and CRSF use the same packing: 16 channels -> 22 bytes)."""
    acc = nbits = 0
    out = bytearray()
    for v in values:
        acc |= (v & 0x7FF) << nbits
        nbits += 11
        while nbits >= 8:
            out.append(acc & 0xFF)
            acc >>= 8
            nbits -= 8
    if nbits:
        out.append(acc & 0xFF)
    return bytes(out)


def unpack11(data, n=16):
    acc = int.from_bytes(data, "little")
    return [(acc >> (11 * i)) & 0x7FF for i in range(n)]


# ----------------------------------------------------------------- SBUS
SBUS_HEADER, SBUS_FOOTER = 0x0F, 0x00
FLAG_CH17, FLAG_CH18, FLAG_LOST, FLAG_FAILSAFE = 0x01, 0x02, 0x04, 0x08


def sbus_frame(ch, flags=0):
    """25 bytes: 0x0F, 22 bytes of 16 x 11-bit channels, flags, 0x00."""
    return bytes([SBUS_HEADER]) + pack11(ch[:16]) + bytes([flags, SBUS_FOOTER])


def sbus_decode(frame):
    if len(frame) != 25 or frame[0] != SBUS_HEADER:
        return None
    return dict(ch=unpack11(frame[1:23]), flags=frame[23],
                failsafe=bool(frame[23] & FLAG_FAILSAFE),
                lost=bool(frame[23] & FLAG_LOST))


def sbus_us(v):
    return v * 1000 / 1600 + 875


# ----------------------------------------------------------------- CRSF
CRSF_SYNC = 0xC8                         # address of the flight controller
CRSF_RC = 0x16                           # RC_CHANNELS_PACKED
CRSF_LINK = 0x14                         # LINK_STATISTICS


def crsf_frame(ftype, payload, addr=CRSF_SYNC):
    """<address> <length> <type> <payload> <crc>; length counts type, payload
    and CRC; the CRC-8 (poly 0xD5) covers type and payload."""
    body = bytes([ftype]) + bytes(payload)
    return bytes([addr, len(body) + 1]) + body + bytes([crc8(body)])


def crsf_rc(ch):
    return crsf_frame(CRSF_RC, pack11(ch[:16]))


def crsf_link(rssi1=60, rssi2=62, lq=100, snr=9, ant=0, mode=4, power=2,
              d_rssi=55, d_lq=100, d_snr=8):
    """LINK_STATISTICS: uplink RSSI ant 1 and 2 (dBm x -1), LQ %, SNR dB,
    active antenna, RF mode, TX power index, downlink RSSI, LQ, SNR."""
    p = bytes([rssi1, rssi2, lq, snr & 0xFF, ant, mode, power, d_rssi, d_lq, d_snr & 0xFF])
    return crsf_frame(CRSF_LINK, p)


def crsf_us(v):
    return (v - 992) * 5 / 8 + 1500


def us_to_crsf(us):
    return int(round((us - 1500) * 8 / 5 + 992))


def us_to_sbus(us):
    return int(round((us - 875) * 1600 / 1000))


class CrsfParser:
    """Byte-at-a-time CRSF parser with resynchronisation, the same logic as
    labs/ch17/fw/crsf.c. feed() returns a list of decoded frames."""

    def __init__(self):
        self.buf = bytearray()
        self.ok = self.crc_err = self.len_err = self.skipped = 0

    def feed(self, data):
        out = []
        self.buf += bytes(data)
        while True:
            # look for the sync byte
            while self.buf and self.buf[0] != CRSF_SYNC:
                self.buf.pop(0)
                self.skipped += 1
            if len(self.buf) < 2:
                return out
            n = self.buf[1]
            if not 2 <= n <= 62:
                self.len_err += 1
                self.buf.pop(0)
                self.skipped += 1
                continue
            if len(self.buf) < n + 2:
                return out
            frame = bytes(self.buf[:n + 2])
            body, crc = frame[2:-1], frame[-1]
            if crc8(body) != crc:
                self.crc_err += 1
                self.buf.pop(0)                 # try again from the next byte
                self.skipped += 1
                continue
            del self.buf[:n + 2]
            self.ok += 1
            out.append(self.decode(body))

    @staticmethod
    def decode(body):
        t, p = body[0], body[1:]
        if t == CRSF_RC and len(p) == 22:
            return dict(type="rc", ch=unpack11(p))
        if t == CRSF_LINK and len(p) == 10:
            return dict(type="link", rssi1=-p[0], rssi2=-p[1], lq=p[2],
                        snr=p[3] - 256 if p[3] > 127 else p[3], power=p[6])
        return dict(type=hex(t), payload=p)


# ----------------------------------------------------------------- iBUS
def ibus_frame(ch):
    """32 bytes at 115200 8N1: 0x20 0x40, 14 channels (uint16, little-endian,
    in microseconds), then the checksum 0xFFFF - sum of the 30 bytes."""
    body = bytes([0x20, 0x40]) + b"".join(int(v).to_bytes(2, "little") for v in ch[:14])
    return body + ibus_sum(body).to_bytes(2, "little")


def ibus_decode(frame):
    if len(frame) != 32 or frame[:2] != b"\x20\x40":
        return None
    if ibus_sum(frame[:30]) != int.from_bytes(frame[30:], "little"):
        return None
    return [int.from_bytes(frame[2 + 2 * i:4 + 2 * i], "little") for i in range(14)]


# ----------------------------------------------------------------- PPM
def ppm_edges(ch_us, frame_us=22500, mark_us=400):
    """One PPM-sum frame as (time_us, level) edges: every channel is the time
    between two rising edges; a long gap (sync, >= 2.7 ms) ends the frame."""
    t, edges = 0.0, []
    for v in ch_us:
        edges += [(t, 0), (t + mark_us, 1)]   # short low mark, then high (idle high)
        t += v
    edges += [(t, 0), (t + mark_us, 1)]
    return edges, frame_us - t


if __name__ == "__main__":
    ch = [992] * 16
    f = sbus_frame(ch)
    assert len(f) == 25 and sbus_decode(f)["ch"] == ch
    c = crsf_rc(ch)
    assert len(c) == 26 and c[1] == 24
    p = CrsfParser()
    assert p.feed(b"\x00\x13" + c + crsf_link())[0]["ch"] == ch and p.ok == 2
    assert ibus_decode(ibus_frame([1500] * 14)) == [1500] * 14
    print("rc.py ok: SBUS 25 bytes, CRSF RC frame 26 bytes, iBUS 32 bytes")
    print("CRSF RC frame, all channels centred:", c.hex(" ").upper())
    print("CRSF 172/992/1811 ->", crsf_us(172), crsf_us(992), crsf_us(1811), "us")
    print("SBUS 172/992/1811 ->", sbus_us(172), sbus_us(992), sbus_us(1811), "us")
