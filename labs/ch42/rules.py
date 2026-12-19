"""Lab 42.1: India's Drone Rules, 2021 (as amended up to 21 August 2024) written as code.

The rules decide five things before any flight: does the drone need a type certificate
(TC), a unique identification number (UIN), third-party insurance; does the pilot need a
remote pilot certificate (RPC); and does the place need a permission. Each answer below
names the rule it comes from (rule numbers of G.S.R. 589(E), read from the gazette text in
sources/drone-rules-2021-ocr.txt). The code is a study aid: the gazette and the eGCA and
Digital Sky portals decide, not this file.

Part 1 checks the function against cases written straight from the rules' words.
Part 2 runs the reference drones and their missions through it.
Part 3 is RD-2's mass margin: what fitting a parachute and a Remote ID module does to
its category (R1 says at most 2.0 kg).
Part 4 compares today's rules with the draft Civil Drone (Promotion and Regulation)
Bill, 2025 (a draft on 18 December 2026).

    tools/venv/bin/python labs/ch42/rules.py

Writes results/rules.json.
"""
import json
from dataclasses import dataclass, field
from pathlib import Path

HERE = Path(__file__).resolve().parent
RES = HERE / "results"

# Rule 5: maximum all-up weight including payload, upper limits in kg (inclusive)
CATEGORIES = [("nano", 0.250), ("micro", 2.0), ("small", 25.0), ("medium", 150.0),
              ("large", float("inf"))]
MODEL_PURPOSES = {"education", "research", "design", "testing", "recreation"}  # rule 3
RD_ENTITIES = {"rd_entity", "education", "startup", "testing_entity", "manufacturer"}
FEES = {"TC": 100, "UIN": 100, "RPC": 100, "RPTO": 1_000}       # rule 46, rupees
MAX_PENALTY = 100_000                                            # rule 50, rupees


def category(mass_kg):
    """Rule 5. Nano 'less than or equal to 250 grams', micro 'more than 250 grams,
    but less than or equal to 2 kilograms', and so on."""
    for name, upper in CATEGORIES:
        if mass_kg <= upper:
            return name


@dataclass
class Drone:
    name: str
    mass_kg: float
    kind: str = "rotorcraft"          # rule 4: aeroplane, rotorcraft or hybrid
    has_tc: bool = False              # conforms to a type certificate (rule 6)


@dataclass
class Operation:
    purpose: str                      # e.g. "recreation", "commercial survey"
    commercial: bool
    operator: str = "individual"      # or one of RD_ENTITIES (rule 42)
    zone: str = "green"               # green, yellow or red (rules 3, 22)
    own_premises: bool = False        # rule 42: inside the premises or own open area
    vlos: bool = True
    notes: list = field(default_factory=list)


def is_model(d, op):
    """Rule 3: a model RPAS weighs at most 25 kg, is used for education, research,
    design, testing or recreation only, and is flown within visual line of sight."""
    return (d.mass_kg <= 25.0 and not op.commercial and op.purpose in MODEL_PURPOSES
            and op.vlos)


def requirements(d, op):
    """Return {item: (needed, rule, reason)} for one drone on one operation."""
    cat = category(d.mass_kg)
    model = is_model(d, op)
    rd = (op.operator in RD_ENTITIES and op.zone == "green" and op.own_premises
          and op.purpose in {"research", "design", "testing"})
    out = {}
    # Type certificate: rule 6, exemptions rule 13(2) and rule 42
    if rd:
        out["TC"] = (False, "42",
                     "R&D by a listed entity, green zone, own premises")
    elif cat == "nano":
        out["TC"] = (False, "13(2)(b)", "nano")
    elif model:
        out["TC"] = (False, "13(2)(a)", "model RPAS")
    else:
        out["TC"] = (not d.has_tc, "6", "must conform to a type certificate"
                     + (" (it does)" if d.has_tc else " (it does not yet)"))
    # UIN: rule 14 (no exemption for nano or model drones); rule 42 for R&D
    out["UIN"] = ((False, "42", "R&D exemption") if rd else
                  (True, "14", "register on eGCA before operating"))
    # RPC: rules 31 and 36 (as amended in 2022: 'certificate'); rule 42 for R&D
    if rd:
        out["RPC"] = (False, "42", "R&D exemption")
    elif cat == "nano":
        out["RPC"] = (False, "36(a)", "nano")
    elif cat == "micro" and not op.commercial:
        out["RPC"] = (False, "36(b)", "micro, non-commercial")
    else:
        out["RPC"] = (True, "31", f"{cat}" + (", commercial" if op.commercial else ""))
    # Insurance: rule 44 (only nano exempt; rule 42 does not mention insurance)
    out["insurance"] = ((False, "44(1) proviso", "nano") if cat == "nano" else
                        (True, "44(1)", "third party, Motor Vehicles Act applies"))
    # Permission: rule 22 (green none; yellow ATC; red Central Government); rule 42
    zone_rule = {"green": (False, "22(2)", "green zone: none, but check the map (rule 21)"),
                 "yellow": (True, "22(1)", "yellow zone: air traffic control authority"),
                 "red": (True, "22(1)", "red zone: Central Government")}[op.zone]
    out["permission"] = ((False, "42", "R&D in a green zone") if rd else zone_rule)
    if not op.vlos:
        op.notes.append("BVLOS: no framework notified; needs a specific exemption "
                        "(DGCA public notice, 4 Jul 2026, as reported)")
    return cat, model, out


def needed(out):
    return [k for k, v in out.items() if v[0]]


# ------------------------------------------------------------ Part 1: cases from text
CASES = [
    # (name, Drone, Operation, expected needed set)
    ("nano, recreation", Drone("toy", 0.249), Operation("recreation", False),
     {"UIN"}),
    ("nano, paid photos", Drone("selfie", 0.249), Operation("photography", True),
     {"UIN"}),
    ("micro model RPAS", Drone("RD-2", 1.9016), Operation("education", False),
     {"UIN", "insurance"}),
    ("micro, paid survey, no TC", Drone("RD-2", 1.9016), Operation("survey", True),
     {"TC", "UIN", "RPC", "insurance"}),
    ("micro, paid survey, TC", Drone("certified", 1.9, has_tc=True),
     Operation("survey", True), {"UIN", "RPC", "insurance"}),
    ("small model RPAS", Drone("RD-3", 3.188, "aeroplane"),
     Operation("recreation", False), {"UIN", "RPC", "insurance"}),
    ("micro hobby in yellow zone", Drone("RD-2", 1.9016),
     Operation("recreation", False, zone="yellow"),
     {"UIN", "insurance", "permission"}),
    ("college test on campus", Drone("RD-2", 1.9016),
     Operation("testing", False, operator="education", own_premises=True),
     {"insurance"}),
    ("college test off campus", Drone("RD-2", 1.9016),
     Operation("testing", False, operator="education", own_premises=False),
     {"UIN", "insurance"}),
    ("startup R&D in red zone", Drone("proto", 6.0),
     Operation("testing", False, operator="startup", zone="red", own_premises=True),
     {"UIN", "RPC", "insurance", "permission"}),
    ("micro BVLOS hobby", Drone("RD-2", 1.9016),
     Operation("recreation", False, vlos=False), {"TC", "UIN", "insurance"}),
]


def part1():
    rows, ok = [], 0
    for name, d, op, expect in CASES:
        cat, model, out = requirements(d, op)
        got = set(needed(out))
        ok += got == expect
        rows.append(dict(case=name, category=cat, model=model, needed=sorted(got),
                         expected=sorted(expect), ok=got == expect,
                         rules={k: v[1] for k, v in out.items()}, notes=op.notes))
    return rows, ok


# ------------------------------------------------- Part 2: the book's drones and jobs
FLEET = [
    ("RD-1 bench and indoor (Part V)", Drone("RD-1", 0.250),
     Operation("education", False)),
    ("RD-2 study flights (whole book)", Drone("RD-2", 1.9016),
     Operation("education", False)),
    ("RD-2 paid solar-plant survey", Drone("RD-2", 1.9016),
     Operation("survey", True)),
    ("RD-3 mapping, VLOS (Ch 36)", Drone("RD-3", 3.188, "aeroplane"),
     Operation("research", False)),
    ("RD-3Q survey beyond sight (Ch 37)", Drone("RD-3Q", 4.146, "hybrid"),
     Operation("survey", True, vlos=False)),
    ("10 L sprayer for hire (Ch 35, 38)", Drone("sprayer", 25.0, has_tc=True),
     Operation("spraying", True)),
]


def part2():
    rows = []
    for name, d, op in FLEET:
        cat, model, out = requirements(d, op)
        fees = sum(FEES[k] for k in ("TC", "UIN", "RPC") if out[k][0])
        rows.append(dict(job=name, mass_kg=d.mass_kg, category=cat, model=model,
                         needed=needed(out), fees_rs=fees,
                         rules={k: v[1] for k, v in out.items()}, notes=op.notes))
    return rows


# ------------------------------------------------------ Part 3: RD-2's mass margin
RD2_G = 1901.6                     # Ch 41's flying mass (Ch 20 model 1,897.6 g + Ch 39)
ADDONS_G = {"parachute system (1.3 m canopy, hatch, servo)": 150.0,   # ASSUMED
            "Remote ID broadcast module": 15.0}                       # ASSUMED


def part3():
    steps, m = [("RD-2 as flown in Ch 41", RD2_G)], RD2_G
    for k, g in ADDONS_G.items():
        m += g
        steps.append((f"+ {k}", m))
    rows = [dict(step=s, mass_g=round(g, 1), category=category(g / 1000),
                 margin_g=round(2000 - g, 1)) for s, g in steps]
    over = m - 2000
    return dict(rows=rows, over_g=round(over, 1),
                to_save_g=round(max(0.0, over), 1),
                rpc_for_study=category(m / 1000) != "micro")


# ------------------------------------------------ Part 4: draft Bill 2025 vs today
def part4():
    """Draft sections 6 (UIN to own or operate, sale only if registered), 7 (TC to
    manufacture, assemble or sell), 9 (insurance, rules may exempt), 23 (RPC, no
    exemption in the section), 27(8) (zones: up to 3 years) and 35 (up to 1 year)."""
    today = {}
    for name, d, op in FLEET[:3]:
        _, _, out = requirements(d, op)
        today[name] = needed(out)
    draft = {name: ["UIN (s.6)", "RPC (s.23)", "insurance (s.9, unless exempted)",
                    "TC to sell or operate (s.7, 25, unless exempted)"]
             for name, _, _ in FLEET[:3]}
    return dict(today=today, draft=draft,
                zone_offence_today="Rule 49(2): cognizable, non-compoundable; "
                                   "penalty up to Rs 1 lakh (rule 50)",
                zone_offence_draft="s.27(8): up to 3 years, or fine up to Rs 1 lakh, "
                                   "or both")


def main():
    RES.mkdir(exist_ok=True)
    rows1, ok = part1()
    print(f"Part 1: {ok} of {len(CASES)} cases agree with the rules' text")
    for r in rows1:
        mark = "ok " if r["ok"] else "BAD"
        print(f"  {mark} {r['case']:<28} {r['category']:<6} needs "
              f"{', '.join(r['needed']) or 'nothing'}")
    rows2 = part2()
    print("Part 2: the book's drones")
    for r in rows2:
        print(f"  {r['job']:<36} {r['category']:<6} {', '.join(r['needed'])}"
              f"  fees Rs {r['fees_rs']}" + (f"  [{r['notes'][0][:40]}...]"
                                             if r["notes"] else ""))
    p3 = part3()
    print("Part 3: RD-2's mass margin")
    for r in p3["rows"]:
        print(f"  {r['step']:<58} {r['mass_g']:>7.1f} g  {r['category']:<6}"
              f" margin {r['margin_g']:>6.1f} g")
    p4 = part4()
    json.dump(dict(cases=rows1, cases_ok=ok, fleet=rows2, mass=p3, draft_bill=p4,
                   fees_rs=FEES, max_penalty_rs=MAX_PENALTY),
              open(RES / "rules.json", "w"), indent=1)
    print("wrote results/rules.json")


if __name__ == "__main__":
    main()
