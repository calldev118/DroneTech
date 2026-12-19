"""Write test_vectors.h for the host test of crsf.c (Lab 17.2).

The frames come from the Python encoder in labs/ch17/proto/rc.py, a separate
implementation: if C and Python disagree about packing or the CRC, the test
fails. 300 frames: channel frames with random stick positions, and a link-
statistics frame after every tenth.
"""
import random
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "proto"))
sys.dont_write_bytecode = True
import rc  # noqa: E402

rng = random.Random(17)
stream, rcs, links = bytearray(), [], []
for k in range(300):
    ch = [rng.randint(172, 1811) for _ in range(16)]
    stream += rc.crsf_rc(ch)
    rcs.append(ch)
    if k % 10 == 9:
        lk = (rng.randint(40, 110), rng.randint(40, 110), rng.randint(50, 100),
              rng.randint(-10, 12), rng.randint(0, 7))
        stream += rc.crsf_link(rssi1=lk[0], rssi2=lk[1], lq=lk[2], snr=lk[3], power=lk[4])
        links.append(lk)


def arr(values, per_line=16):
    rows = [", ".join(str(v) for v in values[i:i + per_line])
            for i in range(0, len(values), per_line)]
    return ",\n    ".join(rows)


out = ["/* test_vectors.h: made by gen_vectors.py from labs/ch17/proto/rc.py. */",
       f"#define N_RC {len(rcs)}", f"#define N_LINK {len(links)}",
       f"static const uint8_t stream[{len(stream)}] = {{\n    {arr(list(stream))}\n}};",
       f"static const uint16_t exp_ch[N_RC][16] = {{"]
out += ["    {" + ", ".join(map(str, ch)) + "}," for ch in rcs]
out += ["};", "static const int16_t exp_link[N_LINK][5] = {"]
out += ["    {" + ", ".join(map(str, lk)) + "}," for lk in links]
out += ["};", ""]
(HERE / "test_vectors.h").write_text("\n".join(out))
print(f"test_vectors.h: {len(stream)} bytes, {len(rcs)} channel frames, {len(links)} link frames")
