# Chapter 43 labs: product development and manufacturing

Run from the book's folder with `tools/venv` (NumPy, SciPy, Matplotlib). Each lab takes
about a second; Lab 43.5's simulation takes about three. Lab 43.3 imports Lab 43.1's
design-log reader (`trace.py`) from this folder.

| Lab | Command | What it does |
|---|---|---|
| 43.1 | `tools/venv/bin/python labs/ch43/trace.py` | Reads all 295 requirements in `design/reference-drones.md` and builds a traceability matrix: drone, chapter, level of the V, verification method (test, analysis, inspection, demonstration), and where the evidence comes from (in the book, needs hardware, in service). Finds replaced rows, links and the rows a change would touch. Writes `results/rtm.csv`. |
| 43.2 | `tools/venv/bin/python labs/ch43/trade.py` | A make-or-buy trade study for RD-2P's flight controller: AHP weights from pairwise judgements with the consistency ratio, scores with reasons, 20,000 shaken weight sets, and the weight at which the winner changes. RD-2's N² chart from 25 interfaces, each with the requirement that set it. |
| 43.3 | `tools/venv/bin/python labs/ch43/bom.py` | RD-2's indented, costed BOM (28 lines, 1,901.6 g) in four builds, R10 checked, the value-engineered RD-2S, a where-used list for every part, price breaks, an 85 % learning curve, unit cost at 1, 100 and 1,000, NRE break-even, origin shares, and two five-year business models with their NPV. |
| 43.4 | `tools/venv/bin/python labs/ch43/envtest.py` | RD-2P's environmental test plan (12 environments, IEC 60068-2 parts and MIL-STD-810H methods, each traced to a requirement), the GEVS random-vibration level, Miles' equation for two mounts, Arrhenius and Coffin–Manson factors, reliability demonstrations with their chance of passing, success runs and Weibayes. |
| 43.5 | `tools/venv/bin/python labs/ch43/line.py` | DFA of RD-2's arm (two versions), 23 assembly and test tasks balanced to the takt by ranked positional weight, first-pass and rolled throughput yield, and a 20-day simulation of the line with a rework bench (Little's law checked). |
| 43.6 | `tools/venv/bin/python labs/ch43/quality.py` | A gauge R&R of the end-of-line hover current (PM02 against a jig shunt), an X-bar and R chart of 400 drones with the Western Electric rules, capability before and after a propeller-lot change, an SQLite traceability database with a recall query, warranty from Chapter 41's Weibull, and spares by Poisson demand. |
| 43.7 | `tools/venv/bin/python labs/ch43/docset.py` | The chapter's exercise: RD-2P's 20 documents with their baselines, status and sources in the book, checked to exist; writes `results/docset.md` for you to extend. |

Then `tools/venv/bin/python labs/ch43/check_tools.py` runs 89 checks against hand
calculations, the sources file, Chapters 14, 41 and 42, and each other. Without the book's
source text (the companion files) 9 of them, which read the chapter, are skipped: 80 run.

Results are in `results/`. Every outside fact, with the date it was read, is in
`sources/web-facts.md`: the Matternet M2's airworthiness criteria (Federal Register),
NASA's handbook, the standards, the Indian Army's cancelled order, the battery and
consumer-protection rules, and the prices found in Indian listings.

What is ASSUMED:
- Every price not found in a listing, and the country of origin of every part.
- Every rate, time and yield in Labs 43.3, 43.5 and 43.6: price breaks, the learning
  rate, labour rate, overheads, task times, first-pass yields, damage rates, lead times.
- The trade study's scores and the "own board" option's cost and schedule.
- The activation energy (0.7 eV) and the Coffin–Manson exponent (2.5).
- The hover-current specification (23 to 29 A) and the gauges' repeatability.
- The business numbers: volumes, fixed costs, crews, days, the rate per megawatt.

The production data, the traceability database, the ESC defect and the propeller-lot
change are simulated. Prices change monthly: check before buying.
