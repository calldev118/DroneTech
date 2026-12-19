# Chapter 42 labs: drone regulations, India and international

Run from the book's folder. Every lab takes about a second. Lab 42.2 uses
`tools/sitl/venv`, because it needs Shapely for the zone geometry. The others use
`tools/venv`. Lab 42.5 imports Lab 42.1, so run it from `labs/ch42`.

| Lab | Command | What it does |
|---|---|---|
| 42.1 | `tools/venv/bin/python labs/ch42/rules.py` | The Drone Rules, 2021 as code: the category (rule 5), the model RPAS test, and the type certificate, UIN, remote pilot certificate, insurance and permission each case needs, with rule numbers. Eleven test cases; RD-1, RD-2, RD-3, RD-3Q and the sprayer; RD-2's 98.4 g margin below the 2 kg line; the draft Drone Bill, 2025 compared. |
| 42.2 | `tools/sitl/venv/bin/python labs/ch42/zones.py` | A synthetic airport with its 5, 8 and 12 km bands, a red zone and a temporary red zone. Five RD-2 jobs checked at planning and on the day; rule 23's seven-day notice tested against a map check at T−7; how much of India the 12 km and the old 45 km rings cover. |
| 42.3 | `tools/venv/bin/python labs/ch42/remote_id.py` | RD-2's Remote ID messages (ASTM F3411: Basic ID, Location/Vector, System, Operator ID and a message pack), encoded, decoded and quantised. The byte layout is checked against the Open Drone ID reference library's header and source (46 checks). Free-space reach of Bluetooth 4, Bluetooth 5 long range and Wi-Fi beacons. |
| 42.4 | `tools/venv/bin/python labs/ch42/job_plan.py` | The chapter's exercise as a critical-path schedule: a paid thermal survey with RD-2 and its own type certificate, with a bought type-certified drone, and at a yellow-zone site. |
| 42.5 | `cd labs/ch42 && ../../tools/venv/bin/python world.py` | The same two flights (study and paid) under India's, the USA's, the EU's and the UK's rules; the FAA's and EASA's energy limits turned into RD-2 speeds. |
| 42.6 | `tools/venv/bin/python labs/ch42/tracker.py [YYYY-MM-DD]` | Every dated fact with its source and the day it was read. It lists what is stale on any day, and which dates in force are coming or have passed. A straight-line trend of remote pilot certificates. |

Then `tools/venv/bin/python labs/ch42/check_tools.py` runs 93 checks against the
sources, the rules' text and each other.

`rid/rid_check.c` is a short C program that encodes the same messages with the reference
library `opendroneid-core-c` (Apache-2.0). Lab 42.3 does not run it. To compare the two
encoders byte for byte on your own computer, follow the build line in its header. Lab
42.3 reads the library's `opendroneid.h` and `opendroneid.c` as text, from
`tools/opendroneid/` (git-ignored; `git clone --depth 1
https://github.com/opendroneid/opendroneid-core-c tools/opendroneid`). Without the clone,
the layout check is skipped.

Results are in `results/`. Every outside fact, with the date it was read, is in
`sources/web-facts.md`. `sources/drone-rules-2021-ocr.txt` is the text of the rules as
first published. They came as scanned pages, so the text was made with Tesseract 5.5
(OCR) and checked against the page images where the scan was unclear.

What is ASSUMED:
- The masses of the parachute (150 g) and the Remote ID module (15 g).
- The durations in Lab 42.4 that no rule sets: the brief, the course, the purchase, the
  insurance, the yellow-zone permission (21 days) and the processing.
- The radio powers and sensitivities in Lab 42.3.
- The airport, zones and jobs of Lab 42.2, which are made up and are not real places.
- The status of the draft Drone Bill, the BVLOS notice and FAA Part 108, as noted in the
  source file.

This is not legal advice. Read the current rules on the Ministry's and DGCA's websites
before you fly.
