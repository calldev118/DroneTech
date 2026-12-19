"""Lab 43.3: RD-2's bill of materials, its cost, and what it costs to make many.

Part 1, the BOM. RD-2 as built (mass budget v4, 1,901.6 g, R72 and R224) as an
indented BOM: assemblies and parts with part numbers, quantities, masses, prices,
origin and lead time. The masses roll up to exactly 1,901.6 g (checked). Prices are
Indian online prices read on 18 December 2026 where marked "listed", the rest
ASSUMED (sources/web-facts.md). Origins are where such parts are usually made:
ASSUMED, check each lot's papers.

Part 2, design to cost. Requirement R10 (Chapter 1) says the parts shall cost at
most Rs 50,000 without the transmitter. The as-built study configuration is costed
against it, and a cheaper variant (RD-2S) is built by substitutions; each
substitution lists the requirements that name the part (a where-used search of the
design log), which is the work an engineering change order (ECO) must redo.

Part 3, many units. Price breaks at 1, 100 and 1,000; assembly labour falling on a
Wright learning curve (85 %); scrap, warranty and overhead; the unit cost and the
break-even volume for a production RD-2P survey drone. Part 4 compares two
business models over five years by net present value (NPV): selling RD-2P, or
running a fleet and selling inspections. All of Parts 3 and 4 is ASSUMED.

    tools/venv/bin/python labs/ch43/bom.py

Writes results/bom.json.
"""
import json
import math
import re
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.dont_write_bytecode = True
import trace  # noqa: E402  (Lab 43.1's design-log reader)
RES = HERE / "results"
R10_LIMIT = 50_000                     # Rs, parts without transmitter (R10)

# (part number, name, qty, unit g, unit Rs, price source, origin, lead weeks,
#  price class for volume breaks, where-used keywords in the design log)
BOM = {
    "RD2-100 Airframe": [
        ("RD2-101", "Carbon plates, top and bottom (CNC cut)", 1, 120.0, 2800,
         "ASSUMED", "India (sheet imported)", 2, "custom", r"plate"),
        ("RD2-102", "Carbon arm tube 16 mm", 4, 25.0, 250, "ASSUMED",
         "China", 3, "custom", r"\barms?\b"),
        ("RD2-103", "Motor mount rev B, PA-CF printed", 4, 8.0, 150,
         "ASSUMED", "India", 1, "custom", r"motor mount"),
        ("RD2-104", "Landing legs 220 mm, TPU feet", 1, 62.0, 900, "ASSUMED",
         "India", 1, "custom", r"\blegs?\b"),
        ("RD2-105", "GNSS mast 115 mm", 1, 12.0, 300, "ASSUMED", "India", 1,
         "custom", r"mast"),
        ("RD2-106", "Fasteners, heat-set inserts, grommets", 1, 25.6, 500,
         "ASSUMED", "India", 1, "custom", r"fastener|insert"),
    ],
    "RD2-200 Propulsion": [
        ("RD2-201", "Motor MN2212 V2.0 KV780", 4, 55.0, 5000,
         "listed USD 46.90 + import, ASSUMED", "China", 4, "bought",
         r"MN2212|\bmotors?\b"),
        ("RD2-202", "ESC 35 A, AM32, bidirectional DShot", 4, 25.0, 1800,
         "ASSUMED", "China", 3, "bought", r"\bESCs?\b"),
        ("RD2-203", "Propeller 10 x 4.5, pair", 2, 26.0, 400, "ASSUMED",
         "China", 2, "bought", r"propeller"),
    ],
    "RD2-300 Battery": [
        ("RD2-301", "Cell Molicel P45B 21700 (welded, wrapped)", 8, 77.0, 500,
         "Ch 12: Rs 450-550", "Taiwan", 3, "cells", r"P45B|Li-ion"),
        ("RD2-302", "Nickel strip, XT60s, balance leads, wrap", 1, 0.0, 600,
         "ASSUMED", "China", 1, "bought", r"XT60"),
        ("RD2-303", "Parallel lead, 12 AWG", 1, 25.0, 200, "ASSUMED", "India",
         1, "custom", r"parallel lead"),
    ],
    "RD2-400 Avionics": [
        ("RD2-401", "Flight controller Pixhawk 6C", 1, 59.3, 28000,
         "listed Rs 33,560 with PM02", "China", 2, "bought",
         r"Pixhawk 6C|\b6C\b|flight controller|\bFC\b"),
        ("RD2-402", "Power module PM02 V3", 1, 20.0, 5560,
         "listed (with the 6C)", "China", 2, "bought", r"PM02|power module"),
        ("RD2-403", "GNSS u-blox M10 with compass", 1, 32.0, 6000, "ASSUMED",
         "China", 2, "bought", r"GNSS|u-blox|compass"),
        ("RD2-404", "RC receiver ExpressLRS 2.4 GHz", 1, 4.0, 1500, "ASSUMED",
         "China", 2, "bought", r"ExpressLRS|receiver"),
        ("RD2-405", "Telemetry radio, air side", 1, 25.0, 3500, "ASSUMED",
         "China", 2, "bought", r"telemetry radio|TELEM1"),
        ("RD2-406", "Rangefinder TFmini-S", 1, 5.0, 3800, "ASSUMED", "China",
         3, "bought", r"TFmini|rangefinder|LiDAR"),
        ("RD2-407", "FC isolator and avionics cables", 1, 4.7, 300,
         "ASSUMED", "China", 1, "bought", r"isolator"),
    ],
    "RD2-500 Wiring": [
        ("RD2-501", "PDB (star point)", 1, 15.0, 600, "ASSUMED", "India", 2,
         "custom", r"\bPDB\b"),
        ("RD2-502", "BEC 2 board, 5 V 2 A", 1, 5.0, 400, "ASSUMED", "India", 2,
         "custom", r"BEC 2"),
        ("RD2-503", "Leads, XT30s, heat-shrink, ties", 1, 70.0, 1500,
         "ASSUMED", "China", 1, "bought", r"XT30|leads"),
        ("RD2-504", "Pod cables (power, serial, Ethernet)", 1, 15.0, 800,
         "ASSUMED", "China", 1, "bought", r"Ethernet"),
    ],
    "RD2-600 Companion": [
        ("RD2-601", "Raspberry Pi 5, 8 GB", 1, 46.0, 8250,
         "listed Rs 6,955-8,530", "UK", 2, "bought", r"Pi 5|companion"),
        ("RD2-602", "Active cooler", 1, 14.0, 500, "ASSUMED", "UK", 2, "bought",
         r"cooler"),
        ("RD2-603", "5 V 5 A converter", 1, 15.0, 900, "ASSUMED", "China", 2,
         "bought", r"5 V 5 A"),
        ("RD2-604", "Companion mount and cables", 1, 10.0, 400, "ASSUMED",
         "India", 1, "custom", r"mount"),
    ],
    "RD2-700 Payload": [
        ("RD2-701", "Gimbal pod SIYI ZT6 (thermal + 4K)", 1, 197.0, 215000,
         "listed Rs 2,14,999 + GST", "China", 6, "payload", r"ZT6|pod"),
    ],
}
# Configurations: which assemblies each one has.
CONFIGS = {
    "study": ["RD2-100 Airframe", "RD2-200 Propulsion", "RD2-300 Battery",
              "RD2-400 Avionics", "RD2-500 Wiring"],
    "study + Pi": ["RD2-100 Airframe", "RD2-200 Propulsion", "RD2-300 Battery",
                   "RD2-400 Avionics", "RD2-500 Wiring", "RD2-600 Companion"],
    "survey (as built)": list(BOM),
}
# Design-to-cost substitutions for RD-2S: (part, new name, new Rs, new g, why)
SUBS = [
    ("RD2-401", "H743 flight controller (two IMUs, ArduPilot)", 8000, 30.0,
     "ASSUMED price; check its IMUs against R103"),
    ("RD2-402", "Current sensor on the PDB", 0, 0.0,
     "the H743 board's PDB senses current; recalibrate (R75)"),
    ("RD2-201", "2212 KV780-class motor, generic", 1800, 58.0,
     "new motor: R111 says rerun the model and Chapter 14's checks"),
    ("RD2-403", "u-blox M10 module, generic", 2500, 30.0,
     "check C/N0 and the compass (R51)"),
    ("RD2-405", "None: MAVLink over the ExpressLRS link", 0, 0.0,
     "ASSUMED feasible; less bandwidth than R95's radio"),
    ("RD2-406", "None: barometer and GNSS only for landing", 0, 0.0,
     "drops R102; slower, gentler landings"),
]

# ---- Part 3: volume -------------------------------------------------------------
BREAKS = {"custom": {1: 1.00, 100: 0.55, 1000: 0.35},     # tooling amortised
          "bought": {1: 1.00, 100: 0.85, 1000: 0.75},
          "cells": {1: 1.00, 100: 0.80, 1000: 0.70},
          "payload": {1: 1.00, 100: 0.90, 1000: 0.85}}
T1_HOURS = 16.0          # first unit: assembly and test (ASSUMED)
LEARN = 0.85             # each doubling of units built: 85 % of the hours
RATE = 350.0             # Rs per hour, technician, fully loaded
SCRAP = 0.02             # parts lost to damage and scrap
OVERHEAD = 0.20          # factory, quality, EOL rig, on material + labour
WARRANTY = 0.03          # reserve, on the unit cost
NRE = dict(design=15e5, tooling_and_jigs=5e5, eol_rig=3e5,
           type_certificate=10e5, documents=2e5)


def items(cfg="survey (as built)", subs=None):
    subs = {s[0]: s for s in (subs or [])}
    for asm in CONFIGS[cfg]:
        for it in BOM[asm]:
            pn, name, qty, g, rs, src, org, lead, cls, kw = it
            if pn in subs:
                _, name, rs, g, _ = subs[pn]
                src = "substitute"
            yield dict(asm=asm, pn=pn, name=name, qty=qty, g=g, rs=rs, src=src,
                       origin=org, lead=lead, cls=cls, kw=kw)


def roll(cfg, subs=None):
    rows = list(items(cfg, subs))
    mass = sum(r["qty"] * r["g"] for r in rows)
    cost = sum(r["qty"] * r["rs"] for r in rows)
    by_asm = {}
    for r in rows:
        a = by_asm.setdefault(r["asm"], [0.0, 0.0])
        a[0] += r["qty"] * r["g"]
        a[1] += r["qty"] * r["rs"]
    origin = {}
    for r in rows:
        origin[r["origin"]] = origin.get(r["origin"], 0) + r["qty"] * r["rs"]
    top = sorted(rows, key=lambda r: -r["qty"] * r["rs"])[:5]
    return dict(mass_g=round(mass, 1), cost=cost, by_asm=by_asm,
                origin={k: round(v / cost, 4) for k, v in origin.items()},
                top=[(r["pn"], r["name"], r["qty"] * r["rs"]) for r in top],
                lead_max=max(r["lead"] for r in rows),
                lead_item=max(rows, key=lambda r: r["lead"])["name"])


def where_used(text=None):
    """For each part, the requirements in the design log whose text names it
    (Lab 43.1's reader). RD-3's rows are left out; RD-1's are kept, because
    several of them (R95, R102, R103) also set RD-2's avionics."""
    rows = [r for r in trace.read_log(text) if r["drone"] != "RD-3"]
    out = {}
    for asm in BOM.values():
        for pn, *_, kw in asm:
            out[pn] = [f"R{r['id']}" for r in rows if re.search(kw, r["req"], re.I)]
    return out


def learning(n, t1=T1_HOURS, lr=LEARN):
    """Hours for the n-th unit, and the average over the first n."""
    b = math.log2(lr)
    unit = t1 * n ** b
    avg = t1 * sum(k ** b for k in range(1, n + 1)) / n
    return unit, avg


def unit_cost(qty_break, cfg="survey (as built)", n_built=None):
    mat = sum(r["qty"] * r["rs"] * BREAKS[r["cls"]][qty_break]
              for r in items(cfg))
    mat *= 1 + SCRAP
    hours = learning(n_built or qty_break)[0]
    lab = hours * RATE
    base = (mat + lab) * (1 + OVERHEAD)
    return dict(material=round(mat), hours=round(hours, 2), labour=round(lab),
                unit=round(base * (1 + WARRANTY)))


def breakeven(price, var):
    return math.ceil(sum(NRE.values()) / (price - var))


def npv(flows, r=0.12):
    return sum(f / (1 + r) ** t for t, f in enumerate(flows))


def business():
    """Five years: sell RD-2P drones, or run crews and sell inspections."""
    var = unit_cost(100)["unit"]
    price = round(var / (1 - 0.35), -3)          # 35 % gross margin
    vols = [20, 60, 120, 150, 150]
    fixed_sell = 60e5           # sales, support, staff, upkeep of the TC, a year
    sell = [-sum(NRE.values())] + [v * (price - var) - fixed_sell for v in vols]
    half = [-sum(NRE.values())] + [v / 2 * (price - var) - fixed_sell
                                   for v in vols]
    # Service: crews of two people and two drones (one spare) do thermal
    # inspections of solar plants, paid per megawatt (MW) inspected.
    crews, days, mw_day, rate_mw = 3, 120, 10, 2500
    capex = 2 * crews * var
    rev = crews * days * mw_day * rate_mw
    opex = 2 * crews * 6e5 + 2 * crews * 25e3 + 20e5 + 15e5
    service = [-capex] + [rev - opex] * 5
    service[3] -= capex * 0.6                    # replace most drones in year 3
    return dict(price=price, var=var, vols=vols, fixed_sell=fixed_sell,
                sell=[round(x) for x in sell], service=[round(x) for x in service],
                npv_sell=round(npv(sell)), npv_service=round(npv(service)),
                npv_sell_half=round(npv(half)),
                crews=crews, days=days, mw_day=mw_day, rate_mw=rate_mw,
                rev=rev, opex=opex, capex=capex,
                be_vol=math.ceil(fixed_sell / (price - var)))


def main():
    out = {}
    survey = roll("survey (as built)")
    assert abs(survey["mass_g"] - 1901.6) < 0.05, survey["mass_g"]
    for cfg in CONFIGS:
        out[cfg] = roll(cfg)
    out["rd2s"] = roll("study", SUBS)
    out["r10"] = dict(limit=R10_LIMIT, study=out["study"]["cost"],
                      ratio=round(out["study"]["cost"] / R10_LIMIT, 2),
                      rd2s=out["rd2s"]["cost"])
    wu = where_used()
    out["where_used"] = {pn: v for pn, v in wu.items()}
    out["subs"] = [dict(pn=s[0], new=s[1], rs=s[2], g=s[3], why=s[4],
                        reqs=wu[s[0]]) for s in SUBS]
    out["learning"] = {n: [round(x, 2) for x in learning(n)]
                       for n in (1, 2, 4, 10, 100, 500, 1000)}
    out["unit_cost"] = {q: unit_cost(q) for q in (1, 100, 1000)}
    out["unit_cost_nopay"] = {q: unit_cost(q, "study + Pi") for q in (1, 100,
                                                                   1000)}
    b = business()
    out["business"] = b
    out["breakeven_units"] = breakeven(b["price"], b["var"])
    out["nre"] = NRE
    out["bom"] = {asm: [dict(zip(("pn", "name", "qty", "g", "rs", "src",
                                  "origin", "lead", "cls"), it[:9]))
                        for it in v] for asm, v in BOM.items()}
    RES.mkdir(exist_ok=True)
    (RES / "bom.json").write_text(json.dumps(out, indent=1))
    for cfg in list(CONFIGS) + ["rd2s"]:
        r = out[cfg]
        print(f"{cfg:18s} {r['mass_g']:8.1f} g  Rs {r['cost']:9,.0f}  "
              f"longest lead {r['lead_max']} wk ({r['lead_item']})")
    print("R10:", out["r10"])
    print("origin share (survey):", out["survey (as built)"]["origin"])
    print("origin share (study):", out["study"]["origin"])
    print("top cost (study):", out["study"]["top"][:3])
    print("where used:", {k: len(v) for k, v in wu.items()})
    print("learning (unit h, avg h):", out["learning"])
    print("unit cost:", out["unit_cost"])
    print("unit cost without pod:", out["unit_cost_nopay"])
    print("business:", {k: b[k] for k in ("price", "var", "npv_sell",
                                          "npv_service", "rev", "opex",
                                          "capex", "be_vol", "npv_sell_half")})
    print("cash flows sell:", b["sell"], "service:", b["service"])
    print("break-even units:", out["breakeven_units"])


if __name__ == "__main__":
    main()
