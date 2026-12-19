# Chapter 29 labs — Navigation and GNSS

This chapter's labs use one real day of GNSS data, Sunday 6 December 2026 (GPS week 2448,
day 0), from five IGS stations: IISC at the Indian Institute of Science, Bangalore, two
stations 5.7 km apart in the Seychelles (SEY2 on a hill, SEYG near the sea) and two 1.3 km
apart in Toulouse (TLSE, TLSG). The labs convert between the frames a drone uses, compute
satellite positions from the broadcast orbits and solve for a position with our own short
program, then run RTKLIB 2.4.3 for DGPS, RTK and PPP. Two small simulations show what
spoofing does to a Kalman filter with ArduPilot's EKF3 gate, and how ArduPilot's L1
controller holds RD-3 on a line in a crosswind. `check_tools.py` checks the numbers the
text uses against the source excerpts in `sources/` and against the labs themselves.

All Python runs in `tools/venv` (numpy, pyproj 3.8.0 with PROJ 9.8.1, hatanaka 2.8.1). RTKLIB's programs come from the Debian package rtklib 2.4.3.b34+dfsg-1,
unpacked (not installed) into `tools/rtklib`, which is not in git.

## What is where

| File | What it does |
|---|---|
| `fetch_data.py` | Downloads the eleven data files (about 270 MB unpacked) from the BKG IGS data centre, IGS, cdn.proj.org and Natural Earth into `data/raw/`, checks them against `data_sha256.txt` and unpacks them into `data/` (Hatanaka-compressed RINEX through `hatanaka`). `data/` is not in git. |
| `gnss.py` | Our GNSS toolkit, written to be read: WGS84 geodetic/ECEF/ENU conversions, azimuth and elevation, RINEX 3 navigation and observation readers (only what the labs need), the IS-GPS-200 orbit from broadcast elements (GPS, Galileo, NavIC), the satellite clock with its relativistic term and group delay, Klobuchar and Saastamoinen delays, single-point positioning by weighted least squares with the Earth's rotation during the signal's flight, DOP, and a reader for RTKLIB's `.pos` files. `spp()` refuses a fix when GDOP is above 30, as RTKLIB does. |
| `rtklib.py` | Runs `rnx2rtkp` with options written from a Python dict (the `.conf` file is kept next to each solution) and reads the result back. |
| `frames_lab.py` | Lab 29.1: three places (RD-2's home in New Delhi, IISC, SEYG) through our conversions and pyproj; the EGM96 geoid height; UTM zone, scale and grid convergence; a point 500 m east, 300 m north and 60 m up through ENU and back; ArduPilot's flat-Earth distance (`Location::get_distance`, a sphere of 6,378,100 m) against the WGS84 geodesic out to 100 km. Writes `results/frames.json`. |
| `spp_lab.py` | Lab 29.2: our own GPS fix for every 30 s epoch at IISC against the 24 h PPP position and against RTKLIB, then RTKLIB with GPS, GPS + Galileo, four systems and NavIC alone; the epoch where we and RTKLIB disagree most; elevation-mask and delay-model sweeps; satellites in view; broadcast GPS orbits against the IGS rapid orbits (with the satellites' antenna offsets from `igs20.atx`); NavIC ground tracks, sky positions and DOP from Bangalore; each system's orbit height, period and inclination from the broadcast message (GLONASS from its position records); the fix with the Earth's rotation during the signal's flight switched off. About 3 min. Needs `results/references.json`. Writes `results/spp.json`, `spp_series.npz`. |
| `rtk_lab.py` | Lab 29.3: 24 h PPP positions of all five stations (and of each half day, to see how well PPP repeats), then SEYG against SEY2 and TLSG against TLSE: single, DGPS, RTK with the troposphere modelled or estimated, RTK on L1 alone, static RTK. About 6 min. Writes `results/references.json`, `rtk.json`, `rtk_series.npz`; RTKLIB's files go to `data/work/`. |
| `threats_lab.py` | Lab 29.4: jammer range from the link budget (assumed receiver thresholds, free space, line of sight), the C/N0 IISC measured against elevation, and a 1-D Kalman filter (IMU + 5 Hz GNSS, EKF3's 5-sigma gate and 10 s reset) holding a hover while GNSS is spoofed (50 m jump; 0.3 m/s drag-off; a jump with a second, honest receiver) or lost; then drags of 0.3 to 30 m/s, to see when the gate notices and what its reset does. Values marked ASSUMED in the file are typical, not measured. Writes `results/threats.json`, `threats_series.npz`. |
| `guidance_lab.py` | Lab 29.5: the wind triangle, and RD-3 (16 m/s, bank limit 45 degrees) joining a 3 km line from 150 m away in a 6 m/s crosswind with "point the nose at the waypoint" and with ArduPilot's L1 controller (`AP_L1_Control::update_waypoint()`, ported line by line), PERIOD 10, 17 and 25. Writes `results/guidance.json`, `guidance_series.npz`. |
| `check_tools.py` | Section 29.9: 45 checks (data checksums, frames against pyproj, constants against `rtklib.h` and ArduPilot, orbits against IGS and orbit heights, our fix against RTKLIB, the Earth's rotation, RTKLIB's weighting, NavIC DOP and facts, RTK, the jamming and spoofing results and the drag sweep, guidance, the opening story's quotation). |
| `sources/` | Excerpts: ArduPilot 4.7.3 (`AP_L1_Control`, EKF3 gates and reset, `Location`), RTKLIB's `rtklib.h` constants and frequencies and `pntpos.c` code weights, ISRO's NavIC page, and the opening story's quotations. |

## Running

```
tools/venv/bin/python labs/ch29/fetch_data.py
tools/venv/bin/python labs/ch29/frames_lab.py
tools/venv/bin/python labs/ch29/rtk_lab.py          # first: it writes the references
tools/venv/bin/python labs/ch29/spp_lab.py
tools/venv/bin/python labs/ch29/threats_lab.py
tools/venv/bin/python labs/ch29/guidance_lab.py
tools/venv/bin/python labs/ch29/check_tools.py
```

## Data

| Files | From |
|---|---|
| `IISC00IND`, `SEY200SYC`, `SEYG00SYC`, `TLSE00FRA`, `TLSG00FRA` `_R_20263400000_01D_30S_MO.crx.gz` | IGS daily observations, `igs.bkg.bund.de/root_ftp/IGS/obs/2026/340/` |
| `BRDC00IGS_R_20263400000_01D_MN.rnx.gz` | IGS merged broadcast navigation, `.../IGS/BRDC/2026/340/` |
| `IGS0OPSRAP_20263400000_01D_15M_ORB.SP3.gz`, `..._05M_CLK.CLK.gz` | IGS rapid orbits and clocks, `.../IGS/products/2448/` |
| `igs20.atx` | IGS antenna phase-centre file, `files.igs.org/pub/station/general/` |
| `us_nga_egm96_15.tif` | EGM96 geoid grid for PROJ, `cdn.proj.org` |
| `ne_110m_coastline.geojson` | Natural Earth 1:110m coastline (public domain), `github.com/nvkelso/natural-earth-vector` v5.1.2, for the NavIC map |

The stations' official coordinates (IGS SINEX, ITRF2020) could not be fetched, so the
reference for each station is our own 24 h PPP (precise orbits and clocks, dual frequency,
troposphere estimated). The two halves of the day agree within 7 cm (east is worst), so
the PPP positions are good to a few centimetres: enough to judge metre-level and
decimetre-level fixes. RTK is judged against the 24 h static RTK solution instead, which
agrees with the PPP positions within 1.6 cm.
