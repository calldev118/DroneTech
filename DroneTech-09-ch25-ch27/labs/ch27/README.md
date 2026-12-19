# Chapter 27 labs — RF Engineering and Data Links

This chapter designs RD-2's radio links on paper and in simulation, with no radio and nothing
transmitted. The labs build link budgets for the RC, video and telemetry links, model what the
ground, Fresnel zones and a tree line do to them, simulate the antennas in NEC-2, demodulate
LoRa in software, compare telemetry options with India's duty-cycle rules, rebuild the bit error
that stopped both engines of the Tekever AR5 G-TEKV, sign and attack MAVLink 2 messages, and
analyse a simulated range test. `check_tools.py` checks every number that the text uses against
the source excerpts in `sources/` and against the labs themselves.

## What is where

| File | What it does |
|---|---|
| `rf.py` | Shared formulas: dB and watts, wavelength, free-space loss, Fresnel radius, Earth bulge and horizon (k = 4/3), two rays over real ground (eps_r 15, sigma 5 mS/m ASSUMED), knife edge (ITU-R P.526 approximation), kTB noise and sensitivity, dipole pattern, polarisation loss factor, `link_budget()`. |
| `linkbudget.py` | Lab 27.1: RC (ExpressLRS 250 Hz), first and final video links, 866 MHz LoRa telemetry (SF7, 125 kHz, Table II); every ExpressLRS 2.4 GHz rate at 100 and 25 mW. Writes `results/linkbudget.json`. |
| `terrain.py` | Lab 27.2: Fresnel zones in three bands, two rays at 2, 30 and 120 m, a 12 m tree line at 300 m, horizon. Writes `results/terrain.json`. |
| `antennas.py` | Lab 27.3: writes NEC decks to `results/nec/`, runs nec2c with bare file names in that folder (nec2c's file-name buffers are short), reads impedance, pattern, axial ratio and efficiency. Dipole cut to resonance; dipole 30 and 15 mm from a 120 mm plate (17-wire grid, 10,000 S/m ASSUMED); 6-turn helices of both hands and the 8-turn ground helix; polarisation losses. Writes `results/antennas.json`. |
| `lora_sim.py` | Lab 27.4: LoRa chirps, de-chirp and FFT, symbol error rate for SF6 to SF9 against the closed form and Semtech's table; one SF7 symbol at -10 dB for the figure. About 40 s. Writes `results/lora.json`. |
| `telemetry.py` | Lab 27.5: one-way capacity of SiK, 865-868 MHz options under G.S.R. 853(E) duty cycles, LoRa, mLRS and the 5.8 GHz IP link against RD-2's MAVLink demand; analog video channels inside 5,725-5,875 MHz. Writes `results/telemetry.json`. |
| `integrity.py` | Lab 27.6, part 1: a 50 Hz stream of 11-bit values with random bit errors for 20 h at three error rates; three rules (one value, ten in a row, CRC-8 0xD5 then one value). Writes `results/integrity.json`. |
| `security.py` | Lab 27.6, part 2 (run with `tools/sitl/venv`): ExpressLRS UIDs from binding phrases as its build script makes them; a MAVLink 2 disarm signed, tampered with, forged with a good CRC, replayed, signed with the wrong key and sent unsigned. Nothing is transmitted. Writes `results/security.json`. |
| `rangetest.py` | Lab 27.7: a simulated 10 mW range test (two rays, shadowing, Rician fading, all ASSUMED), a log-distance fit and the worst 1 s reading inside 1 km. Writes `results/rangetest.json`. |
| `check_tools.py` | Section 27.12: 11 checks against the sources, the textbook formulas and each other. |
| `sources/` | Excerpts the checks read: ExpressLRS 4.1.0 (`common.cpp`, `FHSS.cpp`, `build_flags.py`), SiK (`radio_443x.c`, `parameters.c`, `main.c`), Betaflight's default VTX table, the SX1276 datasheet's sensitivity table, and the Gazette texts of G.S.R. 45(E) and 853(E). |
| `results/` | What the programs write. The figures (`figures/src/ch27/make_ch27.py`) read these files. |

## Running

Run these from the book's folder. You need the book's Python tools (`tools/venv`, NumPy and
SciPy), `tools/sitl/venv` with pymavlink for `security.py`, and nec2c in `tools/nec2c`.

```bash
export PYTHONDONTWRITEBYTECODE=1
tools/venv/bin/python labs/ch27/linkbudget.py            # Lab 27.1, under a second
tools/venv/bin/python labs/ch27/terrain.py               # Lab 27.2, a few seconds
tools/venv/bin/python labs/ch27/antennas.py              # Lab 27.3, about 1 s
tools/venv/bin/python labs/ch27/lora_sim.py              # Lab 27.4, about 40 s
tools/venv/bin/python labs/ch27/telemetry.py             # Lab 27.5, under a second
tools/venv/bin/python labs/ch27/integrity.py             # Lab 27.6, a few seconds
tools/sitl/venv/bin/python labs/ch27/security.py         # Lab 27.6, under a second
tools/venv/bin/python labs/ch27/rangetest.py             # Lab 27.7, a few seconds
tools/venv/bin/python labs/ch27/check_tools.py           # must print Checks 11/11
```

nec2c 1.3.1 is not installed system-wide. It was unpacked from its Debian package with
`apt-get download nec2c` and `dpkg -x nec2c_*.deb tools/nec2c`, so the program is
`tools/nec2c/usr/bin/nec2c`. `tools/nec2c/` is not kept in git.

## What is measured, what is assumed, what is simulated

* **From sources:** ExpressLRS 4.1.0's packet rates, sensitivities, times on air, telemetry
  ratios, hop channels and UID rule; SiK's air rates and defaults; Betaflight's 40 video
  channels; Semtech SX1276 (Rev. 4) sensitivities and demodulator SNRs; G.S.R. 45(E),
  853(E) and 1048(E) limits; the AAIB bulletin on G-TEKV (11/2021) for the AR5's bus, rates
  and fixes; ArduPilot's `SWITCH_DEBOUNCE_TIME_MS`; pymavlink's signing.
* **ASSUMED:** every loss marked so in the budgets (cables, polarisation, body, frame, gimbal,
  pointing, axial-ratio mismatch); the video radio's noise figure (6 dB), SNR (10 dB) and
  9 Mbit/s rate; ground constants; the carbon plate's conductivity; SiK's 25 % overhead; the
  analog channel's 10 MHz half-width; the AR5's ignition values (ON 1,000, threshold 1,500);
  independent bit errors; the range test's shadowing and fading.
* **SIMULATED:** the antennas (NEC-2, thin wires, no frame other than the plate, a perfect
  match assumed for the helix), the LoRa modem (ideal timing and frequency), the bus errors and
  the range test. Nothing here was measured on a real radio.

## With the real drone

* **R156:** check each radio's band, channel and power settings before each flight, and its
  type approval (Chapter 42). No 902-928 MHz equipment.
* **R157, R158:** measure the real frame, body and polarisation losses with a 360° RSSI turn
  and correct `linkbudget.py`; check the hand of every circular antenna on delivery.
* **R159:** plan heights over tree lines with `terrain.py` and a site survey.
* **R160:** inject bit errors and stuck values on the bench and confirm that nothing that stops
  the motors acts on one frame (Chapter 39).
* **R161:** turn MAVLink 2 signing on in the ground station (Chapter 28).
* **R162, R163:** run the range test at 10 mW at each new site, analyse the log with the worst
  1 s reading as in `rangetest.py`, and scan both bands with an SDR (receive only) first.
