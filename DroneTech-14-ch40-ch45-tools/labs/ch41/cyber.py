"""Lab 41.6: RD-2's threat model, an attack tree, and signed firmware checked by
ArduPilot's own code.

Part 1. STRIDE: each part of RD-2's system against six kinds of threat (Spoofing,
Tampering, Repudiation, Information disclosure, Denial of service, Elevation of
privilege), with the control that answers it (a design-log row) or "open".

Part 2. An attack tree for "take control of RD-2 in flight". Leaves carry the attacker's
cost in rupees (ASSUMED, of the order of hobby hardware prices in 2026); an OR costs its
cheapest branch, an AND the sum. The cheapest attack is found before and after RD-2's
controls (a control makes a leaf impossible or dearer).

Part 3. Signed firmware. ArduPilot's secure bootloader checks firmware with EdDSA on
curve25519 with BLAKE2b (Monocypher 3.1.2; AP_CheckFirmware). Here the signature is
made in plain Python (the textbook formulas, no library), packed as make_secure_fw.py
packs it (4-byte length 72, 8-byte version 30437, 64-byte signature), and checked by a
small program built from ArduPilot's own monocypher.cpp (sign/check_fw.cpp). Then the
image is tampered with in five ways.

    tools/venv/bin/python labs/ch41/cyber.py

Writes results/cyber.json.
"""
import hashlib
import json
import struct
import subprocess
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"
BUILD = ROOT / "tools" / "sitl" / "run-ch41" / "sign"
MONO = ROOT / "tools" / "sitl" / "ardupilot" / "libraries" / "AP_CheckFirmware"

# ------------------------------------------------------------------ part 3: EdDSA
P = 2 ** 255 - 19                                     # the field
L = 2 ** 252 + 27742317777372353535851937790883648493  # the group order
D = -121665 * pow(121666, P - 2, P) % P               # the curve's d
SQRT_M1 = pow(2, (P - 1) // 4, P)


def H(m):
    return hashlib.blake2b(m, digest_size=64).digest()   # Monocypher's default hash


def recover_x(y, sign):
    x2 = (y * y - 1) * pow(D * y * y + 1, P - 2, P) % P
    x = pow(x2, (P + 3) // 8, P)
    if (x * x - x2) % P:
        x = x * SQRT_M1 % P
    if x % 2 != sign:
        x = P - x
    return x


BY = 4 * pow(5, P - 2, P) % P
BASE = (recover_x(BY, 0), BY, 1, recover_x(BY, 0) * BY % P)   # extended coordinates


def add(p, q):
    a = (p[1] - p[0]) * (q[1] - q[0]) % P
    b = (p[1] + p[0]) * (q[1] + q[0]) % P
    c = 2 * p[3] * q[3] * D % P
    d = 2 * p[2] * q[2] % P
    e, f, g, h = b - a, d - c, d + c, b + a
    return (e * f % P, g * h % P, f * g % P, e * h % P)


def mul(s, p):
    q = (0, 1, 1, 0)                                  # the neutral point
    while s:
        if s & 1:
            q = add(q, p)
        p = add(p, p)
        s >>= 1
    return q


def encode(p):
    zi = pow(p[2], P - 2, P)
    x, y = p[0] * zi % P, p[1] * zi % P
    return (y | (x & 1) << 255).to_bytes(32, "little")


def decode(b):
    y = int.from_bytes(b, "little")
    sign, y = y >> 255, y & (2 ** 255 - 1)
    x = recover_x(y, sign)
    return (x, y, 1, x * y % P)


def expand(secret):
    h = H(secret)
    a = int.from_bytes(h[:32], "little")
    a = (a & (2 ** 254 - 8)) | 2 ** 254               # clamp: Monocypher's trim_scalar
    return a, h[32:]


def public_key(secret):
    return encode(mul(expand(secret)[0], BASE))


def sign(secret, msg):
    a, prefix = expand(secret)
    A = encode(mul(a, BASE))
    r = int.from_bytes(H(prefix + msg), "little") % L
    R = encode(mul(r, BASE))
    k = int.from_bytes(H(R + A + msg), "little") % L
    return R + ((r + k * a) % L).to_bytes(32, "little")


def verify(pub, msg, sig):
    s = int.from_bytes(sig[32:], "little")
    if s >= L:
        return False
    k = int.from_bytes(H(sig[:32] + pub + msg), "little") % L
    return encode(mul(s, BASE)) == encode(add(decode(sig[:32]), mul(k, decode(pub))))


# ------------------------------------------------------------------ the image
MAGIC = b"\x41\xa3\xe5\xf2\x65\x69\x92\x07"           # make_secure_fw.py's descriptor
DESC_LEN = 92


def make_image(size=65536, version=(4, 7, 3), board_id=1013, seed=41):
    """A stand-in firmware: random code, the descriptor magic at 40 % of the image, the
    92-byte descriptor (CRCs, size, git hash, signature slot), then version and board id
    (signed) and more code."""
    rng = np.random.default_rng(seed)
    code = rng.integers(0, 256, size, dtype=np.uint8).tobytes()
    cut = int(size * 0.4)
    after = struct.pack("<BBBBH", version[0], version[1], version[2], 0, board_id)
    img = code[:cut] + MAGIC + bytes(DESC_LEN) + after + code[cut:]
    return bytearray(img), cut + len(MAGIC)


def signed_part(img, off):
    return bytes(img[:off]) + bytes(img[off + DESC_LEN:])


def put_signature(img, off, sig):
    img[off + 16:off + 16 + 76] = struct.pack("<IQ64s", 72, 30437, sig)


def build_checker():
    BUILD.mkdir(parents=True, exist_ok=True)
    exe = BUILD / "check_fw"
    subprocess.run(["g++", "-O2", "-std=c++17", f"-I{MONO}", str(HERE / "sign/check_fw.cpp"),
                    str(MONO / "monocypher.cpp"), "-o", str(exe)], check=True)
    return exe


def referee(exe, pub, img, off, name):
    (BUILD / "pub.bin").write_bytes(pub)
    (BUILD / f"{name}.bin").write_bytes(bytes(img))
    r = subprocess.run([str(exe), "check", str(BUILD / "pub.bin"), str(BUILD / f"{name}.bin"),
                        str(off)], capture_output=True, text=True)
    return r.stdout.strip()


def signing_lab():
    exe = build_checker()
    secret = hashlib.blake2b(b"RD-2 lab key, never for a real drone", digest_size=32).digest()
    other = hashlib.blake2b(b"somebody else's key", digest_size=32).digest()
    pub = public_key(secret)
    img, off = make_image()
    t = time.perf_counter()
    sig = sign(secret, signed_part(img, off))
    t_sign = time.perf_counter() - t
    t = time.perf_counter()
    ok_py = verify(pub, signed_part(img, off), sig)
    t_ver = time.perf_counter() - t
    put_signature(img, off, sig)
    # Monocypher's own signature of the same bytes must be the same 64 bytes (EdDSA
    # is deterministic)
    (BUILD / "sk.bin").write_bytes(secret)
    (BUILD / "pk.bin").write_bytes(pub)
    (BUILD / "img.bin").write_bytes(bytes(img))
    mono_sig = subprocess.run([str(exe), "sign", str(BUILD / "sk.bin"), str(BUILD / "pk.bin"),
                               str(BUILD / "img.bin"), str(off)], capture_output=True,
                              text=True).stdout.strip()
    cases = {}
    cases["signed image"] = referee(exe, pub, img, off, "good")
    t1 = bytearray(img)
    t1[1000] ^= 0x01                                   # one bit of code
    cases["one bit changed in the code"] = referee(exe, pub, t1, off, "bit")
    t2 = bytearray(img)
    t2[off + DESC_LEN + 5] = 0x12                      # board id 1013 -> another board
    cases["board id changed"] = referee(exe, pub, t2, off, "board")
    t3 = bytearray(img)
    t3[off + 12:off + 16] = b"\xde\xad\xbe\xef"        # git hash: in the descriptor
    cases["git hash in the descriptor changed"] = referee(exe, pub, t3, off, "hash")
    t4 = bytearray(img)
    put_signature(t4, off, sign(other, signed_part(t4, off)))
    cases["signed with another key"] = referee(exe, pub, t4, off, "otherkey")
    old, off_old = make_image(version=(4, 5, 7), seed=45)
    put_signature(old, off_old, sign(secret, signed_part(old, off_old)))
    cases["older firmware, signed with the same key"] = referee(exe, pub, old, off_old, "old")
    t5 = bytearray(img)
    t5[off + 16:off + 20] = struct.pack("<I", 0)
    cases["signature removed (length 0)"] = referee(exe, pub, t5, off, "nosig")
    return dict(image_bytes=len(img), offset=off, public_key=pub.hex(),
                python_verify=ok_py, signature=sig.hex(), monocypher_signature=mono_sig,
                identical=sig.hex() == mono_sig, t_sign_s=t_sign, t_verify_s=t_ver,
                cases=cases)


# ------------------------------------------------------------------ part 1: STRIDE
STRIDE = [
    ("RC link (ExpressLRS)", "S T D",
     "binding phrase kept private (R161); jamming answered by failsafe (R91, R145)"),
    ("Telemetry link (MAVLink 2)", "S T R I D",
     "signing on, unsigned refused (R161); radio encrypted; logs on board (R147)"),
    ("Ground station laptop", "S T I E",
     "own user account, disk encryption, signing key kept off the internet (R161)"),
    ("Companion computer and Wi-Fi", "S T I D E",
     "Wi-Fi off in flight, no default passwords, SSH keys only (open: Ch 41)"),
    ("Firmware update path", "T E",
     "signed firmware and secure bootloader (Ch 41); build from a recorded release (R149)"),
    ("GNSS", "S D",
     "two receivers on different bands (R174), alarms and pilot takeover (R179)"),
    ("Photos and logs", "I R",
     "stored on the drone's card, blurred before sharing (R16, R226), DPDP Act (Ch 42)"),
]


def stride():
    letters = "STRIDE"
    return [dict(part=p, threats={c: c in t.split() for c in letters}, control=c)
            for p, t, c in STRIDE]


# ------------------------------------------------------------------ part 2: attack tree
TREE = {
    "TAKE CONTROL": ("OR", ["FORGE MAVLINK", "WIFI SHELL", "BAD FIRMWARE", "RC TAKEOVER",
                            "GNSS DRAG"]),
    "FORGE MAVLINK": ("AND", ["telemetry radio of the same make", "link accepts unsigned"]),
    "WIFI SHELL": ("AND", ["be within Wi-Fi range", "default or weak password"]),
    "BAD FIRMWARE": ("AND", ["access to the drone for 5 minutes", "bootloader takes any"]),
    "RC TAKEOVER": ("AND", ["ExpressLRS receiver", "know the binding phrase"]),
    "GNSS DRAG": ("AND", ["GNSS simulator (SDR)", "skill and time", "drag goes unnoticed"]),
}
LEAF = {"telemetry radio of the same make": 6000, "link accepts unsigned": 0,
        "be within Wi-Fi range": 0, "default or weak password": 0,
        "access to the drone for 5 minutes": 2000, "bootloader takes any": 0,
        "ExpressLRS receiver": 1500, "know the binding phrase": 0,
        "GNSS simulator (SDR)": 30000, "skill and time": 50000, "drag goes unnoticed": 0}
# a control turns a free leaf into one the attacker must pay for (or cannot)
CONTROLS = {"link accepts unsigned": ("MAVLink signing (R161): steal the key first",
                                      200000),
            "default or weak password": ("Wi-Fi off in flight, keys only", float("inf")),
            "bootloader takes any": ("signed firmware: steal the signing key", 500000),
            "know the binding phrase": ("phrase never published (R161)", 100000),
            "drag goes unnoticed": ("two receivers and alarms (R174, R179)", 300000)}


def cheapest(node, leaf):
    if node in leaf:
        return leaf[node], [node]
    typ, kids = TREE[node]
    res = [cheapest(k, leaf) for k in kids]
    if typ == "OR":
        return min(res, key=lambda r: r[0])
    return sum(r[0] for r in res), [x for r in res for x in r[1]]


def attack_tree():
    before = {k: cheapest(k, LEAF) for k in TREE}
    leaf2 = dict(LEAF, **{k: v[1] for k, v in CONTROLS.items()})
    after = {k: cheapest(k, leaf2) for k in TREE}
    return dict(before={k: v[0] for k, v in before.items()},
                after={k: v[0] for k, v in after.items()},
                cheapest_before=before["TAKE CONTROL"], cheapest_after=after["TAKE CONTROL"],
                controls={k: v[0] for k, v in CONTROLS.items()})


def main():
    out = dict(stride=stride(), attack=attack_tree(), signing=signing_lab())
    RES.mkdir(exist_ok=True)
    (RES / "cyber.json").write_text(json.dumps(out, indent=1, default=str))
    a = out["attack"]
    print(a["before"], a["after"], a["cheapest_before"], a["cheapest_after"], sep="\n")
    s = out["signing"]
    print(s["identical"], s["python_verify"], round(s["t_sign_s"], 3), round(s["t_verify_s"], 3))
    for k, v in s["cases"].items():
        print(f"  {k}: {v}")


if __name__ == "__main__":
    main()
