"""Classic CAN frames bit by bit, arbitration, and DroneCAN on top (Section 17.3).

    bits = frame_bits(0x123, b"\\x01\\x02")       # standard (11-bit) frame
    bits = frame_bits(ident, data, extended=True) # extended (29-bit) frame
    winner, log = arbitrate([...])                # several nodes start at once
    dronecan_id(priority, type_id, node)          # the 29-bit DroneCAN ID
"""
from crc import crc15_can, crc16_ccitt_false


def _bits(value, n):
    return [(value >> (n - 1 - i)) & 1 for i in range(n)]       # MSB first


def frame_fields(ident, data, extended=False):
    """The bits from SOF to the end of the CRC, before stuffing, as a list of
    (field name, bits). Dominant = 0, recessive = 1."""
    dlc = len(data)
    f = [("SOF", [0])]
    if extended:
        f += [("ID 28-18", _bits(ident >> 18, 11)), ("SRR", [1]), ("IDE", [1]),
              ("ID 17-0", _bits(ident & 0x3FFFF, 18)), ("RTR", [0]), ("r1 r0", [0, 0])]
    else:
        f += [("ID", _bits(ident, 11)), ("RTR", [0]), ("IDE", [0]), ("r0", [0])]
    f += [("DLC", _bits(dlc, 4))]
    if dlc:
        f += [("data", [b for byte in data for b in _bits(byte, 8)])]
    body = [b for _, bits in f for b in bits]
    f += [("CRC", _bits(crc15_can(body), 15))]
    return f


def stuff(bits):
    """After five equal bits in a row the sender inserts one opposite bit."""
    out, run, last = [], 0, None
    for b in bits:
        out.append(b)
        run = run + 1 if b == last else 1
        last = b
        if run == 5:
            out.append(1 - b)
            last, run = 1 - b, 1
    return out


def frame_bits(ident, data, extended=False):
    """Every bit of a data frame on the wire, stuffing included, and the
    number of stuff bits. The tail (CRC delimiter, ACK slot and delimiter,
    7-bit EOF, 3-bit intermission) is never stuffed."""
    body = [b for _, bits in frame_fields(ident, data, extended) for b in bits]
    stuffed = stuff(body)
    tail = [1, 0, 1] + [1] * 7 + [1] * 3          # ACK slot driven dominant by receivers
    return stuffed + tail, len(stuffed) - len(body)


def frame_length(ident, data, extended=False):
    bits, n_stuff = frame_bits(ident, data, extended)
    return len(bits), n_stuff


def worst_case_length(n_data, extended=False):
    """Longest possible frame: one stuff bit per four bits after the first
    five of the stuffed region (the usual bound, Davis et al. 2007)."""
    region = (39 if extended else 19) + 8 * n_data + 15 - 1 + 1   # SOF..CRC
    base = region + 13
    return base + (region - 1) // 4, base


def arbitrate(nodes):
    """nodes: list of (name, ident). All start sending their identifiers at
    the same time; a node that sends recessive (1) but reads dominant (0)
    stops. Returns the winner and, for every bit, who was still sending."""
    alive = list(nodes)
    log = []
    for i in range(11):
        bus = min((ident >> (10 - i)) & 1 for _, ident in alive)   # wired-AND
        log.append((i, bus, [n for n, _ in alive]))
        alive = [(n, ident) for n, ident in alive if (ident >> (10 - i)) & 1 == bus]
    return alive[0][0], log


# ----------------------------------------------------------------- DroneCAN
def dronecan_id(priority, type_id, node):
    """29-bit identifier of a DroneCAN message: priority (5 bits, 0 highest),
    message type ID (16), service-not-message = 0, source node ID (7)."""
    return (priority << 24) | (type_id << 8) | (0 << 7) | node


def tail_byte(start, end, toggle, transfer_id):
    return (start << 7) | (end << 6) | (toggle << 5) | (transfer_id & 0x1F)


def dronecan_frames(payload, transfer_id, signature=None):
    """Split one transfer into CAN frames of up to 8 bytes (7 data + tail).
    A transfer longer than 7 bytes starts with a 2-byte CRC (CRC-16-CCITT,
    seeded with the data type signature) and toggles in every frame."""
    if len(payload) <= 7:
        return [bytes(payload) + bytes([tail_byte(1, 1, 0, transfer_id)])]
    crc = 0xFFFF
    if signature is not None:
        crc = crc16_ccitt_false(signature.to_bytes(8, "little"), crc)
    crc = crc16_ccitt_false(payload, crc)
    data = crc.to_bytes(2, "little") + bytes(payload)
    frames, toggle = [], 0
    for i in range(0, len(data), 7):
        chunk = data[i:i + 7]
        frames.append(chunk + bytes([tail_byte(int(i == 0), int(i + 7 >= len(data)),
                                               toggle, transfer_id)]))
        toggle ^= 1
    return frames


def _dsdl_bits(value, nbits):
    """DroneCAN (UAVCAN v0) puts a value in the bit stream as its little-
    endian bytes, each written most significant bit first; the last, partial
    byte contributes only its nbits % 8 low bits."""
    v = value & ((1 << nbits) - 1)
    out = ""
    while nbits >= 8:
        out += format(v & 0xFF, "08b")
        v >>= 8
        nbits -= 8
    if nbits:
        out += format(v, f"0{nbits}b")
    return out


def esc_rawcommand_payload(cmds):
    """uavcan.equipment.esc.RawCommand: an array of int14 (-8192..8191).
    As the last field it uses tail-array optimisation: no length prefix,
    14 bits per ESC, padded with zeros to a whole byte."""
    bits = "".join(_dsdl_bits(c, 14) for c in cmds)
    bits += "0" * ((-len(bits)) % 8)
    return bytes(int(bits[i:i + 8], 2) for i in range(0, len(bits), 8))


if __name__ == "__main__":
    n, s = frame_length(0x123, bytes(8))
    print("standard frame, 8 zero bytes:", n, "bits,", s, "stuff bits")
    print("worst case 8 bytes: standard %d (unstuffed %d), extended %d (unstuffed %d)"
          % (*worst_case_length(8), *worst_case_length(8, True)))
    w, _ = arbitrate([("ESC 3", 0x123), ("GPS", 0x0FF), ("Compass", 0x101)])
    print("arbitration winner:", w)
