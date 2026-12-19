"""Lab 43.7 (the chapter's exercise): RD-2's document set, as an index.

A product is its documents as much as its parts. This lab lists the documents a
type-certified RD-2P needs, gives each a number, the baseline it belongs to (the
functional baseline after the system requirements review, the allocated baseline
after the preliminary design review, the product baseline after the critical
design and production readiness reviews), and the files in this book's
repository that already hold its content. It checks that every source exists,
counts how complete the set is, and writes an index the reader extends in the
exercise (Section 43.9).

    tools/venv/bin/python labs/ch43/docset.py

Writes results/docset.json and results/docset.md.
"""
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RES = HERE / "results"

# (number, title, baseline, what it holds, sources in the repository, status)
DOCS = [
    ("RD2-PRD-001", "Product requirements document", "functional",
     "who the customer is, missions, constraints, price target",
     ["design/reference-drones.md", "labs/ch38/README.md"], "draft"),
    ("RD2-CONOPS-001", "Concept of operations", "functional",
     "where, when and how RD-2P flies; crews; limits",
     ["labs/ch38/README.md", "labs/ch41/results/sora.json"], "draft"),
    ("RD2-SRS-001", "System requirements specification", "functional",
     "R1 to R295 with rationale and verification method",
     ["design/reference-drones.md", "labs/ch43/results/rtm.csv"], "draft"),
    ("RD2-ICD-001", "Interface control document", "allocated",
     "every interface: signal, connector, protocol, owner",
     ["labs/ch43/results/trade.json"], "skeleton"),
    ("RD2-HDD-001", "Hardware design description", "allocated",
     "airframe, power, propulsion, avionics, harness",
     ["labs/ch10", "labs/ch11", "labs/ch14", "labs/ch19"], "draft"),
    ("RD2-SDD-001", "Software design description", "allocated",
     "ArduPilot build, parameters, scripts, companion software",
     ["labs/ch25", "labs/ch26", "labs/ch30", "labs/ch39/results/rd2_bench.parm"],
     "draft"),
    ("RD2-TS-001", "Trade studies", "allocated",
     "battery (Ch 14), flight controller (Lab 43.2), payload (Ch 35)",
     ["labs/ch14/results/battery_options.csv", "labs/ch43/results/trade.json"],
     "draft"),
    ("RD2-BOM-001", "Bill of materials (indented, costed)", "product",
     "part numbers, quantities, masses, prices, sources",
     ["labs/ch43/results/bom.json"], "draft"),
    ("RD2-DWG-001", "Drawings and CAD", "product",
     "frame, mounts, legs; tolerances", ["labs/ch10"], "draft"),
    ("RD2-SAF-001", "Safety case and hazard log", "product",
     "hazards, FMEA, fault trees, SORA", ["labs/ch41/results/fmea_fta.json",
                                         "labs/ch41/results/sora.json"],
     "draft"),
    ("RD2-VP-001", "Verification plan (test plan)", "allocated",
     "what is verified how: the matrix and the test plan",
     ["labs/ch43/results/rtm.csv", "labs/ch43/results/envtest.json"], "draft"),
    ("RD2-TC-001", "Test cards and procedures", "product",
     "bench, flight and end-of-line procedures",
     ["labs/ch39/results/integration.json", "labs/ch40/results/test_cards.md",
      "labs/ch43/results/line.json"], "draft"),
    ("RD2-TR-001", "Test reports", "product",
     "results against the cards, signed and dated",
     ["labs/ch39/results/first_hover.json",
      "labs/ch40/results/flight_tests.json"], "simulated only"),
    ("RD2-CM-001", "Compliance matrix (type certificate)", "product",
     "each certification requirement, how it is met, evidence",
     ["labs/ch42/results/rules.json"], "skeleton"),
    ("RD2-FM-001", "Flight manual", "product",
     "limits, normal and emergency procedures", ["labs/ch40", "labs/ch41"],
     "to write"),
    ("RD2-ICA-001", "Maintenance manual (continued airworthiness)", "product",
     "inspection intervals, part lives, repairs",
     ["labs/ch40/results/maintenance.json"], "draft"),
    ("RD2-MFG-001", "Manufacturing and inspection instructions", "product",
     "work instructions per station, inspection points",
     ["labs/ch43/results/line.json"], "skeleton"),
    ("RD2-QP-001", "Quality plan", "product",
     "gauges, SPC, traceability, nonconformance, FRACAS",
     ["labs/ch43/results/quality.json", "labs/ch41/results/reliability.json"],
     "skeleton"),
    ("RD2-CMP-001", "Configuration management plan", "functional",
     "baselines, change control (ECR, ECO), numbering, releases",
     ["design/reference-drones.md"], "to write"),
    ("RD2-UM-001", "User manual and quick-start card", "product",
     "unpacking, charging, first flight, legal duties",
     ["labs/ch42/README.md"], "to write"),
]
STATUS_WEIGHT = {"to write": 0.0, "skeleton": 0.25, "simulated only": 0.5,
                 "draft": 0.5, "released": 1.0}


def check(docs=DOCS):
    rows = []
    for num, title, base, what, srcs, status in docs:
        missing = [s for s in srcs if not (ROOT / s).exists()]
        rows.append(dict(num=num, title=title, baseline=base, what=what,
                         sources=srcs, missing=missing, status=status))
    return rows


def markdown(rows):
    out = ["# RD-2P document set (index)", "",
           "| No. | Document | Baseline | Status | Sources |",
           "|---|---|---|---|---|"]
    for r in rows:
        out.append(f"| {r['num']} | {r['title']} | {r['baseline']} | "
                   f"{r['status']} | {', '.join(r['sources'])} |")
    return "\n".join(out) + "\n"


def main():
    rows = check()
    by_base = {}
    for r in rows:
        by_base.setdefault(r["baseline"], []).append(r["num"])
    done = sum(STATUS_WEIGHT[r["status"]] for r in rows) / len(rows)
    out = dict(n=len(rows), by_baseline=by_base,
               by_status={s: sum(1 for r in rows if r["status"] == s)
                          for s in STATUS_WEIGHT},
               complete=round(done, 3),
               missing=[(r["num"], r["missing"]) for r in rows if r["missing"]],
               docs=rows)
    RES.mkdir(exist_ok=True)
    (RES / "docset.json").write_text(json.dumps(out, indent=1))
    (RES / "docset.md").write_text(markdown(rows))
    print(f"{out['n']} documents; by baseline",
          {k: len(v) for k, v in by_base.items()})
    print("status:", out["by_status"], f"| about {100 * done:.0f} % complete")
    print("missing sources:", out["missing"] or "none")


if __name__ == "__main__":
    main()
