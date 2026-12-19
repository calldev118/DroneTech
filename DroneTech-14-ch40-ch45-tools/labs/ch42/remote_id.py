"""Lab 42.3: Remote ID, the 'number plate you can read from the ground', byte by byte.

Part 1 encodes RD-2's broadcast Remote ID messages in the ASTM F3411 / ASD-STAN
EN 4709-002 format used by the Open Drone ID project: four 25-byte messages (Basic ID,
Location/Vector, System, Operator ID) packed into one Message Pack. All numbers are
little-endian; bit fields are filled from the least significant bit.
Part 2 decodes them and shows what the quantisation costs (latitude to 1e-7 degree,
altitude to 0.5 m, speed to 0.25 m/s ...).
Part 3 checks the encoder against the Open Drone ID reference library
(opendroneid-core-c, cloned into tools/opendroneid, Apache-2.0) *as text*: it parses the
packed structs in opendroneid.h into byte offsets and bit positions, and the scale
constants in opendroneid.c, and compares them with this file's. (The library is not
compiled or run here; rid/rid_check.c does that on your own computer.)
Part 4 asks how far a phone can hear the broadcast (a link budget with ASSUMED radio
numbers), against the UTM Policy Framework's "less than 100 metres".

The IDs below are made-up demonstration strings, not real registrations.

    tools/venv/bin/python labs/ch42/remote_id.py

Writes results/remote_id.json.
"""
import json
import math
import re
import struct
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"
ODID = ROOT / "tools" / "opendroneid" / "libopendroneid"

PROTO = 2                                   # protocol version (F3411-22a)
MSG = dict(basic=0, location=1, auth=2, selfid=3, system=4, operator=5, pack=0xF)
SPEED_DIV = (0.25, 0.75)
VSPEED_DIV, ALT_DIV, ALT_ADDER, LATLON_MULT = 0.5, 0.5, 1000, 10_000_000
EPOCH_2019 = 1546300800                     # 00:00:00 1 Jan 2019 UTC, Unix seconds

# RD-2 on job A of Lab 42.2, moved to a real-looking place (made up for the example)
RD2 = dict(uas_id="UA-RD2-DEMO-0042", op_id="IND-OP-DEMO-0001",
           lat=17.4562871, lon=78.6012345, alt_baro=612.3, alt_geo=598.7,
           height=25.0, direction=135.0, speed=5.0, vspeed=-0.5, ts=1234.5,
           op_lat=17.4551234, op_lon=78.6001234, sys_ts=250_000_000)


def head(mtype):
    return (mtype << 4) | PROTO


def rnd(x):
    """C's round(): halves away from zero."""
    return int(math.floor(abs(x) + 0.5)) * (1 if x >= 0 else -1)


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


def enc_alt(a):
    return clamp(rnd((a + ALT_ADDER) / ALT_DIV), 0, 65535)


def enc_latlon(x):
    return rnd(x * LATLON_MULT)


def enc_speed(v):
    if v <= 255 * SPEED_DIV[0]:
        return rnd(v / SPEED_DIV[0]), 0
    return clamp(rnd((v - 255 * SPEED_DIV[0]) / SPEED_DIV[1]), 0, 255), 1


def enc_dir(d):
    d = rnd(d) % 360
    return (d, 0) if d < 180 else (d - 180, 1)


def text20(s):
    return s.encode("ascii")[:20].ljust(20, b"\0")


def basic_id(uas_id, id_type=2, ua_type=2):
    """id_type 2 = CAA registration ID (a UIN would go here); ua_type 2 = multirotor."""
    return struct.pack("<BB20s3x", head(MSG["basic"]), (id_type << 4) | ua_type,
                       text20(uas_id))


def location(d, status=2, height_type=1, hacc=11, vacc=4, bacc=5, sacc=3, tacc=1):
    """status 2 = airborne; height over take-off; accuracies 3 m, 10 m, 3 m, 1 m/s, 0.1 s."""
    dir_b, ew = enc_dir(d["direction"])
    spd, mult = enc_speed(d["speed"])
    b1 = (status << 4) | (height_type << 2) | (ew << 1) | mult
    vs = clamp(rnd(d["vspeed"] / VSPEED_DIV), -128, 127)
    return struct.pack(
        "<BBBBbiiHHHBBHBx", head(MSG["location"]), b1, dir_b, spd, vs,
        enc_latlon(d["lat"]), enc_latlon(d["lon"]), enc_alt(d["alt_baro"]),
        enc_alt(d["alt_geo"]), enc_alt(d["height"]), (vacc << 4) | hacc,
        (bacc << 4) | sacc, clamp(rnd(d["ts"] * 10), 0, 36000), tacc)


def system(d, op_loc_type=1, classification=0):
    """Operator position (live GNSS), one aircraft, no area; EU class fields empty."""
    b1 = (classification << 2) | op_loc_type
    op_alt = d["alt_geo"] - d["height"]
    return struct.pack("<BBiiHBHHBHIx", head(MSG["system"]), b1, enc_latlon(d["op_lat"]),
                       enc_latlon(d["op_lon"]), 1, 0, enc_alt(-1000), enc_alt(-1000), 0,
                       enc_alt(op_alt), d["sys_ts"])


def operator_id(op_id, op_type=0):
    return struct.pack("<BB20s3x", head(MSG["operator"]), op_type, text20(op_id))


def pack(msgs):
    return struct.pack("<BBB", head(MSG["pack"]), 25, len(msgs)) + b"".join(msgs)


# ------------------------------------------------------------------- decoding
def dec_alt(v):
    return v * ALT_DIV - ALT_ADDER


def decode(m):
    t = m[0] >> 4
    if t == MSG["basic"]:
        return dict(type="basic", id_type=m[1] >> 4, ua_type=m[1] & 15,
                    uas_id=m[2:22].rstrip(b"\0").decode())
    if t == MSG["location"]:
        (_, b1, dirb, spd, vs, lat, lon, ab, ag, h, acc1, acc2, ts,
         tacc) = struct.unpack("<BBBBbiiHHHBBHBx", m)
        mult, ew = b1 & 1, (b1 >> 1) & 1
        speed = spd * SPEED_DIV[0] if not mult else spd * SPEED_DIV[1] + 255 * SPEED_DIV[0]
        return dict(type="location", status=b1 >> 4, direction=dirb + 180 * ew,
                    speed=speed, vspeed=vs * VSPEED_DIV, lat=lat / LATLON_MULT,
                    lon=lon / LATLON_MULT, alt_baro=dec_alt(ab), alt_geo=dec_alt(ag),
                    height=dec_alt(h), ts=ts / 10)
    if t == MSG["system"]:
        (_, b1, lat, lon, cnt, rad, ceil, floor, cls, oalt,
         ts) = struct.unpack("<BBiiHBHHBHIx", m)
        return dict(type="system", op_lat=lat / LATLON_MULT, op_lon=lon / LATLON_MULT,
                    op_alt=dec_alt(oalt), sys_ts=ts)
    if t == MSG["operator"]:
        return dict(type="operator", op_id=m[2:22].rstrip(b"\0").decode())
    return dict(type=t)


# ------------------------------------------- Part 3: the reference library as text
def parse_structs(header):
    """Byte offset and bit position of each field of the packed *_encoded structs."""
    sizes = dict(uint8_t=1, int8_t=1, char=1, uint16_t=2, int16_t=2, uint32_t=4,
                 int32_t=4)
    out = {}
    for name, body in re.findall(r"typedef struct __attribute__\(\(__packed__\)\)\s+"
                                 r"(ODID_\w+_encoded)\s*\{(.*?)\}", header, re.S):
        off, bit, fields = 0, 0, {}
        for line in body.splitlines():
            line = line.split("//")[0].strip()
            m = re.match(r"(\w+)\s+(\w+)(\[(\w+)\])?\s*(:\s*(\d+))?\s*;", line)
            if not m:
                continue
            typ, fname, _, arr, _, bits = m.groups()
            if bits:                               # bit field inside one byte
                fields[fname] = (off, bit, int(bits))
                bit += int(bits)
                if bit == 8:
                    off, bit = off + 1, 0
            else:
                n = {"ODID_ID_SIZE": 20, "ODID_STR_SIZE": 23}.get(arr, None) if arr else 1
                if arr and n is None:
                    n = int(arr) if arr.isdigit() else None
                if n is None:                      # nested arrays (Message Pack)
                    break
                fields[fname] = (off, 0, 8 * sizes.get(typ, 1) * n)
                off += sizes.get(typ, 1) * n
        out[name] = dict(fields=fields, size=off)
    return out


MINE = {   # this file's layout: field -> (byte, first bit, bits)
    "ODID_BasicID_encoded": dict(ProtoVersion=(0, 0, 4), MessageType=(0, 4, 4),
                                 UAType=(1, 0, 4), IDType=(1, 4, 4), UASID=(2, 0, 160)),
    "ODID_Location_encoded": dict(SpeedMult=(1, 0, 1), EWDirection=(1, 1, 1),
                                  HeightType=(1, 2, 1), Status=(1, 4, 4),
                                  Direction=(2, 0, 8), SpeedHorizontal=(3, 0, 8),
                                  SpeedVertical=(4, 0, 8), Latitude=(5, 0, 32),
                                  Longitude=(9, 0, 32), AltitudeBaro=(13, 0, 16),
                                  AltitudeGeo=(15, 0, 16), Height=(17, 0, 16),
                                  HorizAccuracy=(19, 0, 4), VertAccuracy=(19, 4, 4),
                                  SpeedAccuracy=(20, 0, 4), BaroAccuracy=(20, 4, 4),
                                  TimeStamp=(21, 0, 16), TSAccuracy=(23, 0, 4)),
    "ODID_System_encoded": dict(OperatorLocationType=(1, 0, 2),
                                ClassificationType=(1, 2, 3), OperatorLatitude=(2, 0, 32),
                                OperatorLongitude=(6, 0, 32), AreaCount=(10, 0, 16),
                                AreaRadius=(12, 0, 8), AreaCeiling=(13, 0, 16),
                                AreaFloor=(15, 0, 16), ClassEU=(17, 0, 4),
                                CategoryEU=(17, 4, 4), OperatorAltitudeGeo=(18, 0, 16),
                                Timestamp=(20, 0, 32)),
    "ODID_OperatorID_encoded": dict(OperatorIdType=(1, 0, 8), OperatorId=(2, 0, 160)),
}


def part3():
    if not (ODID / "opendroneid.h").exists():
        return dict(available=False)
    ref = parse_structs((ODID / "opendroneid.h").read_text())
    src = (ODID / "opendroneid.c").read_text()
    consts = dict(
        SPEED_DIV=tuple(float(x.rstrip("f")) for x in re.search(
            r"SPEED_DIV\[2\] = \{([\d.f]+), ([\d.f]+)\}", src).groups()),
        VSPEED_DIV=float(re.search(r"VSPEED_DIV = ([\d.]+)f", src).group(1)),
        LATLON_MULT=int(re.search(r"LATLON_MULT = (\d+)", src).group(1)),
        ALT_DIV=float(re.search(r"ALT_DIV = ([\d.]+)f", src).group(1)),
        ALT_ADDER=int(re.search(r"ALT_ADDER = (\d+)", src).group(1)))
    mine_c = dict(SPEED_DIV=SPEED_DIV, VSPEED_DIV=VSPEED_DIV, LATLON_MULT=LATLON_MULT,
                  ALT_DIV=ALT_DIV, ALT_ADDER=ALT_ADDER)
    checks = []
    for s, fields in MINE.items():
        checks.append((f"{s} is 25 bytes", ref[s]["size"] == 25))
        for f, pos in fields.items():
            checks.append((f"{s}.{f} at byte {pos[0]} bit {pos[1]}",
                           ref[s]["fields"].get(f) == pos))
    for k, v in mine_c.items():
        checks.append((f"constant {k} = {v}", consts[k] == v))
    return dict(available=True, checks=[dict(name=n, ok=o) for n, o in checks],
                passed=sum(o for _, o in checks), total=len(checks))


# ------------------------------------------------------- Part 4: how far it reaches
RADIOS = {   # ASSUMED: EIRP of a small broadcast module, phone sensitivity, margin
    "Bluetooth 4 legacy advertising (1 Mb/s)": dict(eirp=8.0, sens=-90.0),
    "Bluetooth 5 long range (coded, 125 kb/s)": dict(eirp=8.0, sens=-100.0),
    "Wi-Fi beacon (1 Mb/s)": dict(eirp=18.0, sens=-94.0),
}
MARGIN_DB, F_HZ = 10.0, 2.44e9     # ASSUMED fade, body and antenna-pattern margin


def reach(eirp, sens, margin=MARGIN_DB, f=F_HZ):
    """Free-space range where the received power falls to the sensitivity plus the
    margin: FSPL(d) = 20 log10(4 pi d f / c)."""
    budget = eirp - sens - margin
    fspl_1m = 20 * math.log10(4 * math.pi * f / 299_792_458)
    return 10 ** ((budget - fspl_1m) / 20), budget, fspl_1m


def main():
    RES.mkdir(exist_ok=True)
    d = RD2
    msgs = dict(basic=basic_id(d["uas_id"]), location=location(d), system=system(d),
                operator=operator_id(d["op_id"]))
    pk = pack(list(msgs.values()))
    print("Part 1: RD-2's messages (25 bytes each)")
    for k, m in msgs.items():
        print(f"  {k:<9} {m.hex()}")
    print(f"  pack: {len(pk)} bytes = 3 + 4 x 25")
    dec = {k: decode(m) for k, m in msgs.items()}
    loc = dec["location"]
    err = dict(lat_m=abs(loc["lat"] - d["lat"]) * 111_320,
               lon_m=abs(loc["lon"] - d["lon"]) * 111_320 * math.cos(math.radians(d["lat"])),
               alt_baro_m=abs(loc["alt_baro"] - d["alt_baro"]),
               speed=abs(loc["speed"] - d["speed"]), ts=abs(loc["ts"] - d["ts"]))
    print("Part 2: decoded", {k: (round(v, 7) if isinstance(v, float) else v)
                              for k, v in loc.items() if k != "type"})
    print("  quantisation errors:", {k: round(v, 4) for k, v in err.items()})
    steps = dict(lat_lon_cm=round(1e-7 * 111_320 * 100, 2), alt_m=ALT_DIV,
                 speed_slow=SPEED_DIV[0], speed_fast=SPEED_DIV[1],
                 top_speed=255 * SPEED_DIV[0] + 255 * SPEED_DIV[1], vspeed=VSPEED_DIV,
                 ts_s=0.1, alt_range=(-ALT_ADDER, 65535 * ALT_DIV - ALT_ADDER))
    print("  steps:", steps)
    p3 = part3()
    if p3["available"]:
        bad = [c["name"] for c in p3["checks"] if not c["ok"]]
        print(f"Part 3: {p3['passed']} of {p3['total']} layout and constant checks agree "
              f"with opendroneid-core-c" + (f"; differ: {bad}" if bad else ""))
    else:
        print("Part 3: tools/opendroneid not found (git clone it to run the check)")
    p4 = {}
    for name, r in RADIOS.items():
        dist, budget, f1 = reach(**r)
        p4[name] = dict(range_m=round(dist), budget_db=budget)
        print(f"Part 4: {name:<42} budget {budget:5.1f} dB -> {dist:6.0f} m")
    json.dump(dict(messages={k: m.hex() for k, m in msgs.items()}, pack=pk.hex(),
                   decoded=dec, errors=err, steps=steps, ref_check=p3, reach=p4,
                   fspl_1m_db=round(reach(0, 0)[2], 2), margin_db=MARGIN_DB),
              open(RES / "remote_id.json", "w"), indent=1)
    print("wrote results/remote_id.json")


if __name__ == "__main__":
    main()
