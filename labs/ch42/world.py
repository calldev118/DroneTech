"""Lab 42.5: the same RD-2 under four rulebooks (India, USA, EU, UK).

RD-2 is a 1.9016 kg home-built quad with a camera, 0.704 m tip to tip, 23.8 m/s at most
(Chapter 41). Each function below states what one rulebook asks of it for (a) study or
hobby flights and (b) a paid survey, and where it may fly relative to people. The facts
and their dates are in sources/web-facts.md; ASSUMED marks what was not read in an
official text. Part 2 turns the 'over people' limits into impact speeds.

    tools/venv/bin/python labs/ch42/world.py

Writes results/world.json.
"""
import json
import math
from pathlib import Path

from rules import Drone, Operation, needed, requirements

HERE = Path(__file__).resolve().parent
RES = HERE / "results"
M, G = 1.9016, 9.80665
LB, FTLB = 0.45359237, 1.3558179483       # kg per pound, J per foot-pound


def india(paid):
    cat, model, out = requirements(Drone("RD-2", M),
                                   Operation("survey" if paid else "education", paid))
    return dict(category=cat, needs=needed(out), height="120 m green (60 m at 8-12 km)",
                people="no rule distance; rule 26: not endanger any person or property",
                remote_id="RIT 'may' be required (UTM framework 2021); rule 12 not "
                          "notified")


def usa(paid):
    """14 CFR 48.15 (register above 0.55 lb), Part 107 (commercial; < 55 lb, 400 ft,
    87 kn), Part 89 (remote ID after 16 Sep 2023), 107.110-130 (over people)."""
    return dict(category="small UA (< 55 lb)" + (", Part 107" if paid else
                                                 ", recreational 44809"),
                needs=["registration (> 0.55 lb)", "remote ID (Part 89)"]
                + (["remote pilot certificate (Part 107)"] if paid else
                   ["TRUST test (recreational; ASSUMED)"]),
                height="400 ft (122 m) AGL; 87 kn",
                people="over people only in categories 1-4: 0.55 lb or less, 11 or 25 "
                       "ft-lb impact limits, or an airworthiness certificate",
                remote_id="standard remote ID or a broadcast module")


def eu(paid):
    """Regulation (EU) 2019/947 open category, as on EASA's page (18 Dec 2026)."""
    return dict(category="open A3 (privately built, < 25 kg)",
                needs=["operator registration", "online training and test (A1/A3; "
                       "ASSUMED)", "remote ID (EASA's open-category page: all, with "
                                   "limited exceptions; FAQs: C1 to C3; check)"],
                height="120 m AGL",
                people="A3: at least 150 m from residential, commercial, industrial or "
                       "recreational areas; no uninvolved people" + (
                           "; a paid survey near people needs the specific category "
                           "(STS, PDRA or SORA, Chapter 41)" if paid else ""),
                remote_id="direct remote ID")


def uk(paid):
    """UK CAA from 1 Jan 2026 (Drone Code pages via search; ASSUMED for A3)."""
    return dict(category="open A3 (no UK class mark, over 250 g; ASSUMED)",
                needs=["Flyer ID (100 g or more)", "Operator ID (camera and 100 g, or "
                       "250 g)"] + (["specific category for work near people"]
                                    if paid else []),
                height="120 m",
                people="A3: far from people and built-up areas (ASSUMED as EU)",
                remote_id="unmarked camera drones of 100 g or more: from 1 Jan 2028")


def part2():
    """Impact speed that keeps RD-2 under each energy limit, E = m v^2 / 2."""
    rows = {}
    for name, e in [("FAA category 2 (11 ft-lb)", 11 * FTLB),
                    ("FAA category 3 (25 ft-lb)", 25 * FTLB),
                    ("EU C1 (80 J, ASSUMED)", 80.0)]:
        rows[name] = dict(energy_J=round(e, 2), v_max=round(math.sqrt(2 * e / M), 2))
    v_fall = 21.9                    # Ch 41's SITL fall from 40 m (drag included)
    rows["RD-2 falling from 40 m (Ch 41)"] = dict(energy_J=round(0.5 * M * v_fall ** 2, 1),
                                                  v_max=v_fall)
    rows["0.55 lb in kg"] = dict(energy_J=None, v_max=round(0.55 * LB, 4))
    rows["55 lb in kg"] = dict(energy_J=None, v_max=round(55 * LB, 3))
    return rows


def main():
    RES.mkdir(exist_ok=True)
    out = {}
    for paid in (False, True):
        key = "paid survey" if paid else "study flights"
        out[key] = {f.__name__: f(paid) for f in (india, usa, eu, uk)}
        print(f"== {key}")
        for k, v in out[key].items():
            print(f"  {k:<6} {v['category']:<40} needs: {'; '.join(v['needs'])}")
    p2 = part2()
    print("Energy limits as impact speeds for RD-2 (1.9016 kg):")
    for k, v in p2.items():
        print(f"  {k:<32} {v}")
    out["energy"] = p2
    json.dump(out, open(RES / "world.json", "w"), indent=1)
    print("wrote results/world.json")


if __name__ == "__main__":
    main()
