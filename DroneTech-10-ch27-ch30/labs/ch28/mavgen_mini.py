"""Lab 28.1: a MAVLink 2 code generator in one file, checked against pymavlink.

MAVLink messages are not written in C or Python: they are written once in XML
(common.xml, ardupilotmega.xml, ...) and a generator (mavgen) turns them into
code for each language. This file does the generator's work by hand:

    parse()       read a dialect and the files it includes
    order()       the wire order: fields sorted by type size, largest first
                  (a stable sort, so equal sizes keep the XML order); extension
                  fields stay at the end in XML order
    crc_extra()   the byte that protects each message's layout (Section 28.1)
    encode()      a MAVLink 2 frame, trailing zero bytes cut, optionally signed
    decode()      the reverse, with the CRC and the signature checked

Then it checks itself against pymavlink 2.4.50 for every message of the
ArduPilot dialect: same field order, same CRC_EXTRA, same lengths, and the same
bytes on the wire for random values, signed and unsigned.

    tools/sitl/venv/bin/python labs/ch28/mavgen_mini.py     # about 5 s
"""
import hashlib
import json
import random
import struct
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "ch17" / "proto"))
from crc import crc16_mcrf4xx  # noqa: E402  (Chapter 17's bit-by-bit CRC)

TYPES = {  # MAVLink type: (struct code, size in bytes)
    "char": ("c", 1), "uint8_t": ("B", 1), "int8_t": ("b", 1),
    "uint16_t": ("H", 2), "int16_t": ("h", 2), "uint32_t": ("I", 4),
    "int32_t": ("i", 4), "float": ("f", 4), "uint64_t": ("Q", 8),
    "int64_t": ("q", 8), "double": ("d", 8),
}
SIGN_EPOCH = 1420070400            # 1 January 2015, 00:00 UTC: signing time zero


class Field:
    def __init__(self, el, extension):
        t = el.get("type")
        self.name = el.get("name")
        self.array = 0
        if "[" in t:                                   # char[16], float[4] ...
            t, n = t[:-1].split("[")
            self.array = int(n)
        if t == "uint8_t_mavlink_version":             # HEARTBEAT's last byte
            t = "uint8_t"
        self.type = t
        self.code, self.size = TYPES[t]
        self.extension = extension

    @property
    def wire_size(self):
        return self.size * max(1, self.array)


class Message:
    def __init__(self, el):
        self.id = int(el.get("id"))
        self.name = el.get("name")
        self.fields, ext = [], False
        for child in el:
            if child.tag == "extensions":
                ext = True
            elif child.tag == "field":
                self.fields.append(Field(child, ext))
        self.ordered = order(self.fields)
        self.crc_extra = crc_extra(self)
        self.min_len = sum(f.wire_size for f in self.fields if not f.extension)
        self.max_len = sum(f.wire_size for f in self.fields)


def parse(xml_file, seen=None):
    """All messages of a dialect, its includes first (as mavgen merges them)."""
    seen = set() if seen is None else seen
    xml_file = Path(xml_file).resolve()
    if xml_file in seen:
        return {}
    seen.add(xml_file)
    root = ET.parse(xml_file).getroot()
    msgs = {}
    for inc in root.findall("include"):
        msgs.update(parse(xml_file.parent / inc.text.strip(), seen))
    for el in root.iter("message"):
        m = Message(el)
        msgs[m.id] = m
    return msgs


def order(fields):
    base = [f for f in fields if not f.extension]
    ext = [f for f in fields if f.extension]
    return sorted(base, key=lambda f: f.size, reverse=True) + ext


def crc_extra(msg):
    """CRC of 'NAME type name type name ...' over the base fields in wire order,
    plus each array's length as one byte; folded to 8 bits."""
    crc = crc16_mcrf4xx((msg.name + " ").encode())
    for f in msg.ordered:
        if f.extension:
            break
        crc = crc16_mcrf4xx((f.type + " ").encode(), crc)
        crc = crc16_mcrf4xx((f.name + " ").encode(), crc)
        if f.array:
            crc = crc16_mcrf4xx(bytes([f.array]), crc)
    return (crc & 0xFF) ^ (crc >> 8)


def pack_payload(msg, values):
    out = b""
    for f in msg.ordered:
        v = values[f.name]
        if f.type == "char":
            out += bytes(v)[:max(1, f.array)].ljust(max(1, f.array), b"\0")
        elif f.array:
            out += struct.pack(f"<{f.array}{f.code}", *v)
        else:
            out += struct.pack(f"<{f.code}", v)
    return out


def encode(msg, values, seq=0, sysid=1, compid=1, sign=None):
    """One MAVLink 2 frame. sign = (secret_key, link_id, timestamp) or None."""
    payload = pack_payload(msg, values)
    n = len(payload)
    while n > 1 and payload[n - 1] == 0:              # cut trailing zeros, keep one byte
        n -= 1
    payload = payload[:n]
    incompat = 0x01 if sign else 0x00
    hdr = bytes([n, incompat, 0, seq & 0xFF, sysid, compid]) + msg.id.to_bytes(3, "little")
    crc = crc16_mcrf4xx(hdr + payload)
    crc = crc16_mcrf4xx(bytes([msg.crc_extra]), crc)
    frame = b"\xfd" + hdr + payload + crc.to_bytes(2, "little")
    if sign:
        key, link_id, stamp = sign
        frame += bytes([link_id]) + stamp.to_bytes(6, "little")
        frame += hashlib.sha256(key + frame).digest()[:6]
    return frame


def decode(frame, msgs, key=None):
    """Return (message, values, info) or raise ValueError with the reason."""
    if frame[0] != 0xFD:
        raise ValueError("not MAVLink 2")
    n, incompat, compat, seq, sysid, compid = frame[1:7]
    msg_id = int.from_bytes(frame[7:10], "little")
    if msg_id not in msgs:
        raise ValueError(f"unknown message {msg_id}")
    msg = msgs[msg_id]
    body = frame[1:10 + n]
    crc = crc16_mcrf4xx(bytes([msg.crc_extra]), crc16_mcrf4xx(body))
    if crc != int.from_bytes(frame[10 + n:12 + n], "little"):
        raise ValueError("bad CRC")
    info = dict(seq=seq, sysid=sysid, compid=compid, signed=bool(incompat & 1))
    if incompat & 1:
        sig_block = frame[12 + n:25 + n]
        info["link_id"] = sig_block[0]
        info["timestamp"] = int.from_bytes(sig_block[1:7], "little")
        if key is not None and \
                hashlib.sha256(key + frame[:19 + n]).digest()[:6] != sig_block[7:]:
            raise ValueError("bad signature")
    payload = frame[10:10 + n].ljust(msg.max_len, b"\0")   # put the cut zeros back
    values, pos = {}, 0
    for f in msg.ordered:
        k = max(1, f.array)
        raw = payload[pos:pos + f.size * k]
        if f.type == "char":
            values[f.name] = raw.split(b"\0")[0]
        elif f.array:
            values[f.name] = list(struct.unpack(f"<{k}{f.code}", raw))
        else:
            values[f.name] = struct.unpack(f"<{f.code}", raw)[0]
        pos += f.size * k
    return msg, values, info


def random_values(msg, rng, sparse=False):
    """Random field values; with sparse, most are zero (like real messages)."""
    v = {}
    for f in msg.fields:
        k = max(1, f.array)

        def one():
            if sparse and rng.random() < 0.6:
                return 0
            if f.code == "f":
                return struct.unpack("<f", struct.pack("<f", rng.uniform(-1e4, 1e4)))[0]
            if f.code == "d":
                return rng.uniform(-1e6, 1e6)
            bits = f.size * 8
            if f.code.isupper():
                return rng.randrange(0, 2 ** bits)
            return rng.randrange(-2 ** (bits - 1), 2 ** (bits - 1))
        if f.type == "char":
            s = bytes(rng.randrange(65, 91) for _ in range(rng.randrange(0, k + 1)))
            v[f.name] = s
        elif f.array:
            v[f.name] = [one() for _ in range(k)]
        else:
            v[f.name] = one()
    return v


def check_against_pymavlink(msgs, n_random=20, seed=28):
    """Field order, CRC_EXTRA, lengths and bytes on the wire vs pymavlink."""
    from pymavlink.dialects.v20 import ardupilotmega as apm
    rng = random.Random(seed)
    res = dict(messages=0, order=0, crc_extra=0, lengths=0, frames=0, frames_same=0,
               signed_same=0, signed=0, decoded=0, mismatches=[])
    key = hashlib.sha256(b"RD-2 lab key").digest()
    for mid, cls in sorted(apm.mavlink_map.items()):
        if mid not in msgs:
            res["mismatches"].append(f"{cls.msgname}: not parsed")
            continue
        m = msgs[mid]
        res["messages"] += 1
        res["order"] += [f.name for f in m.ordered] == list(cls.ordered_fieldnames)
        res["crc_extra"] += m.crc_extra == cls.crc_extra
        res["lengths"] += (m.max_len == cls.unpacker.size)
        if m.crc_extra != cls.crc_extra:
            res["mismatches"].append(f"{m.name}: crc_extra {m.crc_extra} vs {cls.crc_extra}")
        for i in range(n_random):
            vals = random_values(m, rng, sparse=i % 2 == 1)
            mav = apm.MAVLink(None, srcSystem=1, srcComponent=1)
            mav.seq = i
            signed = i % 4 == 3
            if signed:
                mav.signing.secret_key = key
                mav.signing.link_id = 2
                mav.signing.timestamp = 1000 + i
                mav.signing.sign_outgoing = True
            args = [vals[name] for name in cls.fieldnames]
            ref = cls(*args).pack(mav)
            ours = encode(m, vals, seq=i, sysid=1, compid=1,
                          sign=(key, 2, 1000 + i) if signed else None)
            res["frames"] += 1
            same = ours == ref
            res["frames_same"] += same
            if signed:
                res["signed"] += 1
                res["signed_same"] += same
            if not same and len(res["mismatches"]) < 10:
                res["mismatches"].append(f"{m.name}: frame differs ({i})")
            _, back, _ = decode(ours, msgs, key=key)
            res["decoded"] += pack_payload(m, back) == pack_payload(m, vals)
    return res


def statistics(msgs):
    """Sizes in the dialect: what truncation and extensions are about."""
    lens = sorted(m.max_len for m in msgs.values())
    ext = [m for m in msgs.values() if any(f.extension for f in m.fields)]
    return dict(count=len(msgs), min_payload=lens[0], max_payload=lens[-1],
                median_payload=lens[len(lens) // 2],
                with_extensions=len(ext),
                largest=sorted(((m.max_len, m.name) for m in msgs.values()))[-3:])


def heartbeat_example():
    """Worked example 28.2: HEARTBEAT's CRC_EXTRA, step by step."""
    from pymavlink.dialects.v20 import common
    xml = Path(common.__file__).with_name("common.xml")
    hb = parse(xml)[0]
    text = hb.name + " " + "".join(f"{f.type} {f.name} " for f in hb.ordered)
    crc = crc16_mcrf4xx(text.encode())
    return dict(text=text, crc16=crc, crc_extra=(crc & 0xFF) ^ (crc >> 8),
                order=[f.name for f in hb.ordered])


def signed_arm_example():
    """Figure 28.2 and Worked example 28.3: a signed COMMAND_LONG that arms RD-2."""
    from pymavlink.dialects.v20 import common
    msgs = parse(Path(common.__file__).with_name("common.xml"))
    cl = msgs[76]
    vals = dict(target_system=1, target_component=1, command=400, confirmation=0,
                param1=1.0, param2=0.0, param3=0.0, param4=0.0, param5=0.0,
                param6=0.0, param7=0.0)
    key = hashlib.sha256(b"RD-2 lab key").digest()
    stamp = 1_000_000                                    # 10 s after the epoch, in 10 us
    plain = encode(cl, vals, seq=7, sysid=255, compid=190)
    signed = encode(cl, vals, seq=7, sysid=255, compid=190, sign=(key, 0, stamp))
    full = pack_payload(cl, vals)
    return dict(plain=plain.hex(" "), signed=signed.hex(" "), full_payload=len(full),
                sent_payload=plain[1], order=[f.name for f in cl.ordered],
                plain_len=len(plain), signed_len=len(signed))


def main():
    from pymavlink.dialects.v20 import ardupilotmega
    xml = Path(ardupilotmega.__file__).with_name("ardupilotmega.xml")
    msgs = parse(xml)
    out = dict(stats=statistics(msgs), check=check_against_pymavlink(msgs),
               heartbeat=heartbeat_example(), arm=signed_arm_example())
    from pymavlink.dialects.v20 import common
    out["common_count"] = len(parse(Path(common.__file__).with_name("common.xml")))
    (HERE / "results").mkdir(exist_ok=True)
    (HERE / "results" / "mavgen.json").write_text(json.dumps(out, indent=1))
    c, s = out["check"], out["stats"]
    print(f"ardupilotmega dialect: {s['count']} messages (common.xml and its includes: "
          f"{out['common_count']}), payload {s['min_payload']} to {s['max_payload']} B, "
          f"median {s['median_payload']}; {s['with_extensions']} have extensions")
    print(f"vs pymavlink: order {c['order']}/{c['messages']}, CRC_EXTRA "
          f"{c['crc_extra']}/{c['messages']}, length {c['lengths']}/{c['messages']}")
    print(f"frames byte-identical {c['frames_same']}/{c['frames']} "
          f"(signed {c['signed_same']}/{c['signed']}), decoded back {c['decoded']}")
    for line in c["mismatches"][:10]:
        print("  mismatch:", line)
    hb = out["heartbeat"]
    print(f"HEARTBEAT text '{hb['text']}' -> CRC 0x{hb['crc16']:04X} -> CRC_EXTRA "
          f"{hb['crc_extra']}")
    a = out["arm"]
    print(f"arm COMMAND_LONG: payload {a['full_payload']} -> {a['sent_payload']} B sent; "
          f"frame {a['plain_len']} B, signed {a['signed_len']} B")
    print(" ", a["signed"])


if __name__ == "__main__":
    main()
