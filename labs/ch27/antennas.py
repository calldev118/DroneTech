"""Lab 27.3: RD-2's antennas in NEC-2 (nec2c 1.3.1, unpacked in tools/nec2c).

    tools/venv/bin/python labs/ch27/antennas.py

Models: a half-wave dipole at 2.44 GHz cut to resonance; the same dipole 30 mm and 15 mm
from a 120 x 120 mm plate standing in for the carbon frame (a wire grid of 7.5 mm mesh,
10,000 S/m: ASSUMED); a six-turn axial-mode helix at 5.8 GHz over a ground plane,
right- and left-handed, and the eight-turn helix at the ground end of the video link.
Decks and outputs go to results/nec/; numbers to results/antennas.json.
"""
import json
import math
import re
import subprocess
from pathlib import Path

import numpy as np

import rf

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
NEC2C = ROOT / "tools/nec2c/usr/bin/nec2c"
OUT = HERE / "results/nec"
WIRE_R = 0.0005            # 1 mm diameter wire everywhere


def run(name, cards):
    OUT.mkdir(parents=True, exist_ok=True)
    deck = OUT / f"{name}.nec"
    deck.write_text("\n".join(cards) + "\nEN\n")
    out = OUT / f"{name}.out"
    # nec2c keeps file names in short buffers: run it inside OUT with bare names
    subprocess.run([str(NEC2C), f"-i{deck.name}", f"-o{out.name}"], check=True,
                   capture_output=True, cwd=OUT)
    return out.read_text()


def impedance(text):
    """Feed-point impedance (ohm) from the ANTENNA INPUT PARAMETERS block."""
    blk = text.split("ANTENNA INPUT PARAMETERS")[1].splitlines()[3]
    v = [float(x) for x in blk.split()]
    return complex(v[6], v[7])


ROW = re.compile(r"^\s*(-?\d+\.\d+)\s+(-?\d+\.\d+)\s+(-?\d+\.\d+)\s+(-?\d+\.\d+)\s+"
                 r"(-?\d+\.\d+)\s+(\d+\.\d+)\s+(-?\d+\.\d+)\s+(RIGHT|LEFT|LINEAR)")


def pattern(text):
    """List of (theta, phi, total dBi, axial ratio minor/major, sense)."""
    part = text.split("RADIATION PATTERNS")[1]
    rows = []
    for line in part.splitlines():
        m = ROW.match(line)
        if m:
            rows.append((float(m[1]), float(m[2]), float(m[5]), float(m[6]), m[8]))
    return rows


def dipole_cards(f, length, extra=(), rp="RP 0 91 1 1000 0 0 2 0"):
    nseg = 21
    cards = ["CM half-wave dipole", "CE",
             f"GW 1 {nseg} 0 0 {-length / 2:.6f} 0 0 {length / 2:.6f} {WIRE_R}"]
    cards += list(extra)
    cards += ["GE 0", f"EX 0 1 {nseg // 2 + 1} 0 1 0", f"FR 0 1 0 0 {f / 1e6:.3f} 0", rp]
    return cards


def resonant_length(f):
    """Cut the dipole until the reactance is zero (bisection on length)."""
    lam = rf.wavelength(f)
    lo, hi = 0.40 * lam, 0.50 * lam
    for _ in range(30):
        mid = 0.5 * (lo + hi)
        x = impedance(run("dipole_tune", dipole_cards(f, mid, rp="RP 0 1 1 1000 90 0 0 0"))).imag
        if x > 0:
            hi = mid
        else:
            lo = mid
    return 0.5 * (lo + hi)


def plate_cards(x0, size, nwires):
    """A square wire grid in the y-z plane at x = x0 (a conducting plate)."""
    cards, tag, h = [], 10, size / 2
    ys = np.linspace(-h, h, nwires)
    ns = nwires - 1                               # segment ends fall on every crossing
    for y in ys:                                  # vertical wires
        cards.append(f"GW {tag} {ns} {x0} {y:.5f} {-h} {x0} {y:.5f} {h} {WIRE_R}")
        tag += 1
    for z in ys:                                  # horizontal wires
        cards.append(f"GW {tag} {ns} {x0} {-h} {z:.5f} {x0} {h} {z:.5f} {WIRE_R}")
        tag += 1
    return cards


def helix_cards(f, turns, hand=+1, seg_per_turn=12, z0=0.003):
    """Helix built point by point (hand +1 right, -1 left) over a perfect ground plane.

    Written out as wires rather than NEC's GH card so both hands start at the same point
    and rise the same way; a short feed wire joins the ground to the first turn.
    """
    lam = rf.wavelength(f)
    a = lam / (2 * math.pi)                       # circumference = one wavelength
    s = 0.25 * lam                                # spacing a quarter wavelength
    cards = ["CM axial-mode helix over a perfect ground plane", "CE",
             f"GW 1 2 {a:.6f} 0 0 {a:.6f} 0 {z0} {WIRE_R}"]
    n = turns * seg_per_turn
    pts = [(a * math.cos(hand * 2 * math.pi * k / seg_per_turn),
            a * math.sin(hand * 2 * math.pi * k / seg_per_turn),
            z0 + s * k / seg_per_turn) for k in range(n + 1)]
    for k in range(n):
        (x1, y1, z1), (x2, y2, z2) = pts[k], pts[k + 1]
        cards.append(f"GW {k + 2} 1 {x1:.6f} {y1:.6f} {z1:.6f} {x2:.6f} {y2:.6f} "
                     f"{z2:.6f} {WIRE_R}")
    cards += ["GE 1", "GN 1", "LD 5 0 0 0 5.8e7", "EX 0 1 1 0 1 0",
              f"FR 0 1 0 0 {f / 1e6:.3f} 0", "RP 0 46 1 1000 0 0 2 0"]
    return cards, dict(a=a, s=s, length=turns * s)


def realised(gain_dbi, z, z0=50.0):
    """Gain after the mismatch loss into a z0 cable."""
    g = abs((z - z0) / (z + z0)) ** 2
    return gain_dbi + 10 * math.log10(1 - g), -10 * math.log10(1 - g)


def efficiency(text):
    m = re.search(r"EFFICIENCY\s*=\s*([\d.]+)", text)
    return float(m[1]) if m else None


def main():
    res = {}
    f = 2.44e9
    lam = rf.wavelength(f)
    L = resonant_length(f)
    txt = run("dipole_2g44", dipole_cards(f, L))
    z = impedance(txt)
    pat = pattern(txt)
    gmax = max(r[2] for r in pat)
    res["dipole"] = dict(length_mm=L * 1000, length_lam=L / lam, z=[z.real, z.imag],
                         gmax=gmax, theta=[r[0] for r in pat], gain=[r[2] for r in pat])
    print(f"Dipole 2.44 GHz: resonant at {L * 1000:.1f} mm = {L / lam:.3f} lambda, "
          f"Z = {z.real:.1f} {z.imag:+.1f}j ohm, gain {gmax:.2f} dBi")

    # elevation of the drone seen from the pilot, both antennas vertical dipoles
    rows = []
    for x, h in ((1000, 30), (300, 120), (100, 120), (30, 120)):
        e = math.degrees(math.atan2(h - 1.5, x))
        g = float(rf.dipole_gain_dbi(math.radians(90 - e)))
        rows.append(dict(x=x, h=h, elev=e, g_each=g, loss_both=2 * (2.15 - g)))
        print(f"  drone {x:5d} m out, {h:3d} m up: elevation {e:4.1f} deg, each dipole"
              f" {g:+5.1f} dBi, both ends lose {2 * (2.15 - g):4.1f} dB vs broadside")
    res["overhead"] = rows

    # the dipole beside the frame: plate 120 x 120 mm (about 1 lambda)
    res["plate"] = {}
    for gap in (0.030, 0.015):
        extra = plate_cards(-gap, 0.120, 17) + ["LD 5 0 0 0 1.0e4"]   # carbon: ASSUMED
        cards = dipole_cards(f, L, extra=[], rp="RP 0 1 73 1000 90 0 0 5")
        cards[3:3] = extra          # geometry first, then GE, then the load card
        cards.insert(cards.index("GE 0") + 1, cards.pop(cards.index("LD 5 0 0 0 1.0e4")))
        t = run(f"dipole_plate_{int(gap * 1000)}mm", cards)
        p = pattern(t)
        zz = impedance(t)
        front = [r[2] for r in p if abs(r[1]) < 1e-6][0]
        back = [r[2] for r in p if abs(r[1] - 180) < 1e-6][0]
        rg, ml = realised(front, zz)
        eff = efficiency(t)
        res["plate"][f"{gap * 1000:.0f}"] = dict(z=[zz.real, zz.imag], front=front,
                                                 back=back, mismatch=ml, realised=rg,
                                                 eff=eff, phi=[r[1] for r in p],
                                                 gain=[r[2] for r in p])
        print(f"Dipole {gap * 1000:.0f} mm from a 120 mm carbon plate: front {front:+.1f} dBi,"
              f" behind {back:+.1f} dBi (shadow {front - back:.1f} dB), Z = {zz.real:.1f}"
              f" {zz.imag:+.1f}j, mismatch {ml:.1f} dB, efficiency {eff}%")

    # axial-mode helix at 5.8 GHz
    f2 = 5.8e9
    res["helix"] = {}
    for hand, name, turns in ((+1, "right", 6), (-1, "left", 6), (+1, "ground", 8)):
        cards, dims = helix_cards(f2, turns, hand)
        t = run(f"helix_{name}", cards)
        p = pattern(t)
        zz = impedance(t)
        top = p[0]
        hpbw = 2 * max(r[0] for r in p if r[2] >= top[2] - 3.0)
        ar_db = 20 * math.log10(1 / top[3]) if top[3] > 0 else float("inf")
        res["helix"][name] = dict(gain=top[2], ar_ratio=top[3], ar_db=ar_db, sense=top[4],
                                  z=[zz.real, zz.imag], hpbw=hpbw,
                                  theta=[r[0] for r in p], gains=[r[2] for r in p],
                                  eff=efficiency(t), turns=turns,
                                  **{k: v * 1000 for k, v in dims.items()})
        sense = "right" if hand > 0 else "left"
        print(f"Helix 5.8 GHz {name} ({sense}-hand, D {2 * dims['a'] * 1000:.1f} mm, spacing "
              f"{dims['s'] * 1000:.1f} mm, {turns} turns): {top[2]:.1f} dBi on axis, axial ratio "
              f"{ar_db:.2f} dB, sense {top[4]}, beamwidth {hpbw:.0f} deg, "
              f"Z = {zz.real:.0f} {zz.imag:+.0f}j, efficiency {efficiency(t)}%")
    kraus = 10 * math.log10(15 * 6 * 1.0 * 0.25)
    res["helix_kraus"] = kraus
    print(f"  Kraus's rule 15 N (C/lambda)^2 S/lambda: {kraus:.1f} dBi")

    # polarisation mismatch
    ar = 1 / res["helix"]["right"]["ar_ratio"]
    cases = [("dipoles aligned", math.inf, math.inf, 0),
             ("dipoles at 45 deg", math.inf, math.inf, 45),
             ("dipoles at 90 deg (ideal)", math.inf, math.inf, 90),
             ("dipole to helix", math.inf, ar, 0),
             ("RHCP to RHCP (these helices)", ar, ar, 0),
             ("RHCP to LHCP (these helices)", ar, -ar, 0)]
    res["plf"] = []
    for name, a1, a2, tau in cases:
        p = rf.plf(a1, a2, math.radians(tau))
        loss = -10 * math.log10(max(p, 1e-12))
        res["plf"].append(dict(case=name, plf=p, loss_db=loss))
        shown = "no signal (ideal)" if p < 1e-9 else f"{loss:5.1f} dB"
        print(f"  {name:32s} PLF {p:7.5f}  loss {shown}")
    (HERE / "results/antennas.json").write_text(json.dumps(res))


if __name__ == "__main__":
    main()
