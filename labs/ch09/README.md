# Chapter 9 labs — Structures, Materials and Manufacturing

Everything runs in the `~/dt-venv` Python environment from Chapter 3 (NumPy; Matplotlib for your
own plots). Activate it first: `source ~/dt-venv/bin/activate`, then run each program from
`labs/ch09`, e.g. `python3 structures/arm.py`.

All programs share one table of material properties, `materials.py`, and RD-2's and RD-3's numbers
from Chapters 1, 7 and 8 (hover and full thrust, rpm, the arm length, RD-3's wing and load factors).
Change a value there and every program follows.

## Programs

| File or folder | What | Book |
|---|---|---|
| `materials.py` | Shared data: E, density, strength, elongation and softening temperature of 23 drone materials; yield and fatigue data; the Ashby indices relative to aluminium; RD-2 and RD-3 constants | 9.4, 9.5, Table 9.1, Table 9.2 |
| `drawings/` | `tolerance.py` — the flight-controller gap by worst case, RSS and Monte Carlo, each part's share of the variance; ISO 286 fits; position tolerances for floating and fixed fasteners, bonus at MMC | 9.1, Worked examples 9.1–9.2 |
| `structures/` | `arm.py` — eight arm options: EI, mass, stress, deflection, sideways bending under motor torque, natural frequency (Rayleigh), the R40 checks, crash energy, strain-gauge output | 9.2, Worked examples 9.3–9.4 |
| | `buckling.py` — landing loads, Euler buckling of four leg options, shell crimping, the PLA rod for a margin of 2 | 9.2, Worked example 9.5 |
| | `fatigue.py` — imbalance force against rpm, dynamic amplification, notch and Goodman, S–N estimates, Miner's rule over a flight spectrum; an aluminium arm at resonance | 9.2, Worked example 9.6 |
| | `spar.py` — RD-3: Schrenk lift distribution, shear and moment at 1, 4 and 6 g, seven spar options, web shear, joiner, the wing mass estimate | 9.5, Worked example 9.10 |
| `fasteners/` | `fasteners.py` — torque and preload, proof loads, pressure under the head, thread stripping in plastic and in a heat-set insert, 684ZZ bearing life | 9.3, Worked examples 9.7–9.8 |
| `composites/` | `laminate.py` — rule of mixtures, Halpin–Tsai, off-axis modulus, classical lamination theory for symmetric lay-ups | 9.4, Worked example 9.9 |
| | `rf_shield.py` — skin depth and absorption in carbon and aluminium at the RC, GNSS, Wi-Fi and video bands | 9.5, Worked example 9.11 |
| `process/` | `process.py` — printed beams with walls and infill, vacuum-bag pressure, make-or-mould break-even | 9.6, Worked examples 9.12–9.13 |
| `environment/` | `sun.py` — temperature of a part in full sun by colour, parked and in a breeze, against softening temperatures | 9.7, Worked example 9.14 |
| `lab/` | `bend_test.py` — **Lab 9.1:** EI and E from a cantilever bending test (dial gauge or laser optical lever), and the predicted against tapped natural frequency | Lab 9.1 |
| | `example_bend.csv` — EXAMPLE numbers made from the beam model to show the format; NOT measurements. Replace with your own | Lab 9.1 |

The figures of the chapter are drawn by `figures/src/ch09/make_ch09.py`, which imports these
programs, so every curve in the book comes from the same code.

## Notes

- Material properties are typical values for concept design. Printed plastics vary a lot with the
  printer, the settings and the brand: measure your own (Lab 9.1) before trusting a number.
- The aluminium S–N curve is the textbook estimate through 0.9 S_u at 10³ cycles and the fatigue
  strength at 5 × 10⁸; the carbon curve is a rough estimate. Real designs use tested data.
- Arm frequencies assume a rigid clamp; R40 allows for a clamp up to 15 % softer. The tap test of
  Lab 9.1 (and Chapter 39, on the real airframe) is what counts.
- Carbon-fibre conductivity varies by more than ten times with the fibre, the lay-up and the
  direction; `rf_shield.py` brackets it with 10³ and 10⁴ S/m.
- The costs in `process.py` are illustrative; Chapter 43 does the make-or-buy with real quotations.
