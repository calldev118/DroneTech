"""Lab 27.6, part 1: one corrupted value must not stop the motors (the Tekever lesson).

    tools/venv/bin/python labs/ch27/integrity.py

A 50 Hz stream of 11-bit channel values (0-2,047, as on the AR5's serial bus) carries a
'kill' channel: ON is a fixed value, OFF is anything above a threshold. Bit errors hit the
bus at a bit error rate p (independent bits: ASSUMED). Three receivers of that stream:
  single  - act on one value above the threshold (the AR5 in December 2020)
  ten     - act only after 10 consecutive values above it (the AR5 fix; ArduPilot's
            200 ms switch debounce, SWITCH_DEBOUNCE_TIME_MS, is the same 10 frames at 50 Hz)
  crc     - the frame also carries CRC-8 poly 0xD5 (CRSF's), bad frames dropped, then single
Writes results/integrity.json.
"""
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RES = HERE / "results"
RATE = 50                  # frames per second
ON_VALUE = 1000            # 'ON' value: ASSUMED (the report gives no number)
THRESH = 1500              # 'OFF' when above this: ASSUMED
HOURS = 20


def crc8_d5(data):
    crc = np.zeros(data.shape[0], dtype=np.uint8)
    for col in range(data.shape[1]):
        crc ^= data[:, col]
        for _ in range(8):
            top = (crc & 0x80) != 0
            crc = np.where(top, ((crc.astype(np.uint16) << 1) ^ 0xD5) & 0xFF,
                           (crc.astype(np.uint16) << 1) & 0xFF).astype(np.uint8)
    return crc


def frames_with_errors(n, p, rng, nbits):
    """Random error masks for n frames of nbits each (bit error rate p)."""
    k = rng.binomial(n * nbits, p)
    flat = rng.choice(n * nbits, size=k, replace=False)
    mask = np.zeros(n * nbits, dtype=bool)
    mask[flat] = True
    return mask.reshape(n, nbits)


def run(p, rng):
    n = HOURS * 3600 * RATE
    # frame: 11-bit value in two bytes (5 spare bits zero) + CRC-8 = 24 bits
    val = np.full(n, ON_VALUE, dtype=np.int64)
    payload = np.stack([(val >> 8) & 0xFF, val & 0xFF], axis=1).astype(np.uint8)
    crc = crc8_d5(payload)
    bits = np.unpackbits(np.concatenate([payload, crc[:, None]], axis=1), axis=1)
    err = frames_with_errors(n, p, rng, 24)
    rxbits = bits ^ err
    rx = np.packbits(rxbits, axis=1)
    rx_val = ((rx[:, 0].astype(np.int64) << 8) | rx[:, 1]) & 0x7FF
    rx_ok = crc8_d5(rx[:, :2]) == rx[:, 2]
    above = rx_val > THRESH
    single = int(np.sum(above))
    # ten in a row: count runs of 10 consecutive frames above the threshold
    run_len = np.convolve(above.astype(int), np.ones(10, dtype=int), mode="valid")
    ten = int(np.sum(run_len == 10))
    crc_kills = int(np.sum(above & rx_ok))
    crc_drops = int(np.sum(~rx_ok))
    return dict(p=p, frames=n, single=single, ten=ten, crc=crc_kills, crc_drops=crc_drops,
                single_per_hour=single / HOURS, crc_per_hour=crc_kills / HOURS,
                bad_frames=int(np.sum(err.any(axis=1))))


def main():
    RES.mkdir(exist_ok=True)
    rng = np.random.default_rng(2020)
    out = {"on": ON_VALUE, "thresh": THRESH, "hours": HOURS, "rate": RATE, "runs": []}
    print(f"ON = {ON_VALUE} = {ON_VALUE:011b}, OFF when > {THRESH}; {HOURS} h at {RATE} Hz")
    flips = [b for b in range(11) if (ON_VALUE ^ (1 << b)) > THRESH]
    out["single_bit_flips_that_kill"] = flips
    print(f"single-bit flips that cross the threshold: bit(s) {flips}"
          f" -> {[ON_VALUE ^ (1 << b) for b in flips]}")
    print("   p       bad frames   kills/h single   10 in a row   CRC-8 then single")
    for p in (1e-5, 1e-4, 1e-3):
        r = run(p, rng)
        out["runs"].append(r)
        print(f"  {p:6.0e}   {r['bad_frames']:9d}   {r['single_per_hour']:12.1f}"
              f"   {r['ten']:9d}      {r['crc_per_hour']:8.2f}  ({r['crc_drops']} frames dropped)")
    exp = 1e-5 * RATE * 3600
    out["expected_single_per_hour_1e-5"] = exp
    print(f"by hand at p = 1e-5: {RATE} x 3600 x 1e-5 = {exp:.1f} kills per hour")
    (RES / "integrity.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
