# Chapter 12 labs — Batteries and Energy Storage

Two kinds of program live here.

- **Plain Python** (the battery model, sag, packs, charging, ageing, state of charge, flight time,
  sizing, Lab 12.1): run in the `~/dt-venv` environment from Chapter 3 (NumPy, SciPy,
  Matplotlib), e.g. `python3 labs/ch12/ecm/ecm.py` from the book's folder.
- **PyBaMM programs** (`chemistry/chemistry.py`, `ecm/check_pybamm.py` and part 0 of
  `charge/cccv.py`): they use PyBaMM, the open-source battery simulator from Oxford (the book
  used 26.12), and its published models of real cells: the LG M50 21700 cell (parameter set
  `Chen2020`), an A123 LFP cell (`Prada2013`) and a Kokam LCO pouch cell (`Marquis2019`).

`battery.py` holds the shared numbers: the LiPo cell model, datasheet values of the Molicel
P45B and LG M50, RD-2's pack and flight numbers, and the air-travel limits.
`sizing/sizing.py` and `endurance/flight_time.py` also import Chapter 8's performance model
(`labs/ch08`), which brings in Chapter 7's measured propeller data.

## Installing PyBaMM

```
source ~/dt-venv/bin/activate
pip install pybamm
export PYBAMM_DISABLE_TELEMETRY=true      # the programs here set this themselves
```

PyBaMM can ask to send anonymous usage data; the programs in this folder switch that off before
they import it. The book's own copy lives in its venv inside the book's folder (`tools/venv`).

## Run order

The programs are independent; this order follows the chapter. Most finish in seconds;
`chemistry.py` takes about a minute.

1. `chemistry/chemistry.py` — OCV curves of LCO, NMC and LFP cells, the LG M50 at 0.2C to 2C
   against its datasheet, our LiPo cell at 1C to 20C (12.1, 12.3).
2. `ecm/ecm.py` — the equivalent-circuit pack model; `ecm/check_pybamm.py` checks it against
   PyBaMM's Thevenin model (12.2).
3. `sag/sag.py` — a 34 A step: the instant and slow parts of the sag, resistance at 1 ms to 30 s,
   what a "50C" label means, an honest continuous rating (12.2).
4. `pack/pack.py` — series and parallel sums, a tired cell in a 4S pack, charging with and without
   balancing (12.4).
5. `charge/cccv.py` — CC/CV charging of the LG M50 (PyBaMM) and of RD-2's pack, where to stop, what
   CV prevents, storage charge, charger power (12.5).
6. `ageing/ageing.py` — calendar and cycle ageing from published numbers; RD-2's packs per year
   (12.6).
7. `soc/soc.py` — four state-of-charge estimators over an RD-2 flight (12.7).
8. `endurance/flight_time.py` — RD-2's hover time to its failsafe points, new, hot, cold, old and
   heavy (12.6 to 12.8).
9. `sizing/sizing.py` — flight time against pack size; LiPo against Li-ion for RD-2 and RD-3
   (12.8).
10. `lab/discharge_lab.py` — Lab 12.1's analysis.

| Program | What it computes | Section |
|---|---|---|
| `battery.py` | Shared numbers: LiPo OCV table and cell model, P45B and M50 datasheets, RD-2 | all |
| `chemistry/chemistry.py` | OCV curves, C-rate discharge curves (PyBaMM) | 12.1, 12.3 |
| `ecm/ecm.py` | Pack model: OCV + R0 + R1‖C1, heat, cold, ageing, constant power | 12.2 |
| `ecm/check_pybamm.py` | Our model against PyBaMM's Thevenin model | 12.2 |
| `sag/sag.py` | Step response, resistance against time, C-rating limits | 12.2 |
| `pack/pack.py` | nSmP sums, weakest cell, balancing | 12.4 |
| `charge/cccv.py` | CC/CV charging, termination, storage charge | 12.5 |
| `ageing/ageing.py` | Calendar and cycle ageing, packs per year | 12.6 |
| `soc/soc.py` | Voltage, load-compensated, coulomb-counting and fused SoC | 12.7 |
| `endurance/flight_time.py` | RD-2's hover time and failsafe timing in six cases | 12.8 |
| `sizing/sizing.py` | Flight time against pack size, LiPo against Li-ion, RD-3 packs | 12.8 |
| `lab/discharge_lab.py` | Lab 12.1: capacity, OCV table, R0, R1, tau, pulse resistance | Lab 12.1 |

The programs write their tables to `results/`, which the chapter's figure script reads.

## Lab 12.1: what you need

Start with **one cylindrical cell**, not the drone pack: it is cheaper, and a single cell in a
holder is much easier to keep safe. Prices are approximate (Indian online shops, 2026).

| Item | About | Notes |
|---|---|---|
| Molicel P45B 21700 cell (or any branded 18650/21700) | ₹450–550 | buy from a known seller; fakes are common |
| 21700 holder with thick leads | ₹100 | or solder leads on with nickel strip: never solder to the cell itself |
| DC electronic load with logging, 150 W class (for example the "DL24" type) | ₹2,500–3,500 | sets a constant current and logs V, I, Ah to a PC |
| Hobby balance charger with discharge and IR readout | ₹4,000–8,000 | you need one for RD-2 anyway |
| Thermocouple or IR thermometer | ₹800–1,500 | |
| LiPo bag, ceramic tile, sand bucket | ₹600 | the test runs on the tile, inside the bag, never unattended |

Safety first: Section 12.9 and the lab box in the chapter. Never discharge below the datasheet's
cut-off, never let the cell pass 60 °C, never leave the test alone, and stop at any smell, hiss,
swelling or heat you did not expect.

## Notes

- `lab/example_discharge.csv` is **simulated** with `ecm.py` (one 5 Ah LiPo cell, 1 mV and 20 mA
  noise added). It shows what the analysis does; it is not a measurement. Replace it with your own
  log (`t_s,v,i_a[,temp_c]`, one row a second).
- The LiPo OCV table in `battery.py` is the typical resting-voltage table that chargers and pilots
  use. Your cells will differ by tens of millivolts: Lab 12.1 gives you your own table.
- The ageing numbers are published estimates (Battery University BU-702) and datasheet minimums
  (Molicel P45B), not a physics model of ageing.
