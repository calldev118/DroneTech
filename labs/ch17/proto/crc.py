"""Checksums and CRCs used by drone protocols (Chapter 17).

Every function here is written bit by bit, the way the standards describe
them, so that each line can be followed on paper. Real firmware uses a
256-entry table for speed (Section 17.5); the answers are the same.

    crc8(data, poly)       CRSF and MSP v2 (poly 0xD5), KISS ESC telemetry (0x07)
    crc16_mcrf4xx(data)    MAVLink (the "X.25" CRC, CRC-16/MCRF4XX)
    crc16_ccitt_false(d)   DroneCAN multi-frame transfers
    crc15_can(bits)        the CRC field of every classic CAN frame
    fletcher8(data)        u-blox UBX (CK_A, CK_B)
    nmea_xor(text)         NMEA 0183 sentences ($...*hh)
    ibus_sum(data)         FlySky iBUS (0xFFFF minus the byte sum)
"""


def crc8(data, poly=0xD5, crc=0):
    """CRC-8, MSB first, no reflection, initial value crc (0 for CRSF)."""
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = ((crc << 1) ^ poly) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc


def crc16_mcrf4xx(data, crc=0xFFFF):
    """MAVLink's CRC: CRC-16/MCRF4XX (the X.25 polynomial, reflected, no final XOR).
    MAVLink accumulates it byte by byte exactly like this (crc_accumulate)."""
    for byte in data:
        tmp = byte ^ (crc & 0xFF)
        tmp = (tmp ^ (tmp << 4)) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def crc16_ccitt_false(data, crc=0xFFFF):
    """CRC-16/CCITT-FALSE: poly 0x1021, init 0xFFFF, MSB first (DroneCAN)."""
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def crc15_can(bits):
    """CAN's 15-bit CRC over a list of bits (SOF to the end of data),
    polynomial x^15+x^14+x^10+x^8+x^7+x^4+x^3+1 = 0x4599 (ISO 11898-1)."""
    crc = 0
    for b in bits:
        nxt = b ^ ((crc >> 14) & 1)
        crc = (crc << 1) & 0x7FFF
        if nxt:
            crc ^= 0x4599
    return crc


def fletcher8(data):
    """u-blox UBX checksum over class, id, length and payload."""
    a = b = 0
    for byte in data:
        a = (a + byte) & 0xFF
        b = (b + a) & 0xFF
    return a, b


def nmea_xor(body):
    """XOR of every character between '$' and '*' of an NMEA sentence."""
    x = 0
    for ch in body.encode("ascii"):
        x ^= ch
    return x


def ibus_sum(data):
    """FlySky iBUS: 0xFFFF minus the sum of the first 30 bytes."""
    return (0xFFFF - sum(data)) & 0xFFFF


if __name__ == "__main__":
    # Published check values ("123456789") and examples, to test the code above.
    msg = b"123456789"
    assert crc16_ccitt_false(msg) == 0x29B1          # CRC-16/CCITT-FALSE check
    assert crc16_mcrf4xx(msg) == 0x6F91              # CRC-16/MCRF4XX check
    assert crc8(msg, 0x07) == 0xF4                   # CRC-8 (poly 0x07) check
    assert crc8(msg, 0xD5) == 0xBC                   # CRC-8/DVB-S2 check
    assert fletcher8(bytes([0x0A, 0x04, 0x00, 0x00])) == (0x0E, 0x34)  # UBX-MON-VER poll
    assert nmea_xor("GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,") == 0x47
    # The two example frames printed in the TBS CRSF specification (crsf.md,
    # "RC over Wi-Fi" command): outer CRC poly 0xD5, inner command CRC 0xBA.
    for frame in ("C8 07 32 EE 13 13 01 66 06", "C8 07 32 EE 13 13 02 12 8E"):
        b = bytes.fromhex(frame)
        assert crc8(b[2:-1], 0xD5) == b[-1] and crc8(b[2:-2], 0xBA) == b[-2]
    print("crc.py: all check values match")
