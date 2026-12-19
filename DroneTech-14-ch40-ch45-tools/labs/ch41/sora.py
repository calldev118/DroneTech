"""Lab 41.1: RD-2's hazard log, a risk matrix, and a SORA 2.5 assessment of three missions.

Part 1. The hazard log: ten hazards of RD-2's operations, each scored for severity
(1 negligible ... 5 catastrophic) and likelihood (1 extremely improbable ... 5 frequent)
before and after its mitigations, which are design-log rows. The 5 x 5 matrix's bands
(index = S x L: 1-4 low, 5-9 medium, 10-25 high; and S5 x L3 or more always high) are
this book's choice; a real operator's manual states its own.

Part 2. JARUS SORA version 2.5 (JAR-DEL-SRM-SORA-MB-2.5, edition 13.05.2024): the tables
below are copied from its Main Body (Table 2 iGRC, Table 5 mitigations, Figure 6 air-risk
tree, Table 7 SAIL, Tables 8 containment, Table 14 OSOs). Three RD-2 missions are assessed,
with and without the parachute credited as M2 at medium robustness (which needs Annex B's
evidence, not just a parachute on board), and RD-1 (at most 250 g) for comparison.

    tools/venv/bin/python labs/ch41/sora.py

Writes results/sora.json.
"""
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
RES = HERE / "results"

# ------------------------------------------------------------------ Table 2: iGRC
DIM_SPEED = [(1, 25), (3, 35), (8, 75), (20, 120), (40, 200)]    # m, m/s per column
DENSITY = ["controlled", 5, 50, 500, 5_000, 50_000, math.inf]     # people/km^2, "<" bands
IGRC = [[1, 1, 2, 3, 3],          # controlled ground area
        [2, 3, 4, 5, 6],          # < 5
        [3, 4, 5, 6, 7],          # < 50
        [4, 5, 6, 7, 8],          # < 500
        [5, 6, 7, 8, 9],          # < 5,000
        [6, 7, 8, 9, 10],         # < 50,000
        [7, 8, None, None, None]]  # > 50,000 ("not part of SORA" beyond 3 m)
# Table 5: GRC reduction by robustness (None = not available)
MITIGATION = {"M1A": dict(low=-1, medium=-2), "M1B": dict(medium=-1, high=-2),
              "M1C": dict(low=-1), "M2": dict(medium=-1, high=-2)}
# Table 7: SAIL from final GRC (<=2 .. 7) and residual ARC (a..d)
SAIL = {2: "I II IV VI", 3: "II II IV VI", 4: "III III IV VI", 5: "IV IV IV VI",
        6: "V V V VI", 7: "VI VI VI VI"}
# Table 14: OSO robustness for SAIL I..VI (NR, L, M, H)
OSO = {"01": ("Operator competent and/or proven", "NR L M H H H"),
       "02": ("UAS made by a competent and/or proven entity", "NR NR L M H H"),
       "03": ("UAS maintained by a competent and/or proven entity", "L L M M H H"),
       "04": ("Essential components to an airworthiness design standard", "NR NR NR L M H"),
       "05": ("UAS designed considering system safety and reliability", "NR NR L M H H"),
       "06": ("C3 link characteristics appropriate", "NR L L M H H"),
       "07": ("Conformity check of the UAS configuration", "L L M M H H"),
       "08": ("Operational procedures defined, validated, adhered to", "L M H H H H"),
       "09": ("Remote crew trained and current", "L L M M H H"),
       "13": ("External services adequate", "L L M H H H"),
       "16": ("Multi-crew coordination", "L L M M H H"),
       "17": ("Remote crew fit to operate", "L L M M H H"),
       "18": ("Automatic flight-envelope protection from human error", "NR NR L M H H"),
       "19": ("Safe recovery from human error", "NR NR L M M H"),
       "20": ("Human-factors evaluation, HMI appropriate", "NR L L M M H"),
       "23": ("Environmental conditions defined and adhered to", "L L M M H H"),
       "24": ("UAS designed and qualified for adverse environment", "NR NR M H H H")}
ROMAN = ["I", "II", "III", "IV", "V", "VI"]

# RD-2: tip to tip = motor diagonal + one propeller (R29: 0.318 m between neighbouring
# motors, 10-inch propellers); the designer's maximum speed: 23.8 m/s at 45 degrees of
# lean (Chapter 24), held to 18.0 m/s by ATC_ANGLE_MAX 30 degrees.
RD2 = dict(mass=1.9016, dim=0.318 * math.sqrt(2) + 0.254, v_max=23.8)
RD1 = dict(mass=0.249, dim=0.20, v_max=19.0)           # RD-1 (dimension, speed ASSUMED)


def igrc(uav, density):
    if uav["mass"] <= 0.25 and uav["v_max"] <= 25:
        return 1, 0                       # the 250 g rule, whatever the population
    col = next(i for i, (d, v) in enumerate(DIM_SPEED)
               if uav["dim"] <= d and uav["v_max"] <= v)
    row = 0 if density == "controlled" else next(
        i for i, b in enumerate(DENSITY[1:], 1) if density < b)
    return IGRC[row][col], col


def final_grc(i, col, mitigations):
    """Mitigations in numerical order; after the M1s the GRC cannot go below the
    column's controlled-ground-area value (SORA 2.5, 4.3.4 (f))."""
    g = i
    for m, rob in mitigations:
        if m.startswith("M1"):
            g = max(g + MITIGATION[m][rob], IGRC[0][col])
        else:
            g = g + MITIGATION[m][rob]
    return max(g, 1)


def initial_arc(atypical=False, above_fl600=False, airport=False, class_bcd=False,
                above_500ft=False, mode_c_veil=False, controlled=False, urban=False):
    """Figure 6, the decision tree, branch by branch."""
    if atypical:
        return "a"
    if above_fl600:
        return "b"
    if airport:
        return "d" if class_bcd else "c"
    if above_500ft:
        if mode_c_veil or controlled:
            return "d"
        return "c"                        # uncontrolled, urban or rural: ARC-c
    if mode_c_veil or controlled or urban:
        return "c"
    return "b"                            # below 500 ft, uncontrolled, rural


def sail(grc, arc):
    if grc > 7:
        return "certified"
    return SAIL[max(grc, 2)].split()["abcd".index(arc)]


def oso_counts(s):
    k = ROMAN.index(s)
    c = {"NR": 0, "L": 0, "M": 0, "H": 0}
    for _, (_, row) in OSO.items():
        c[row.split()[k]] += 1
    return c


def containment_1m(s, assemblies):
    """Table 8 (1 m UA, < 25 m/s, sheltering applicable): robustness by SAIL and the
    largest outdoor assembly allowed within 1 km of the operational volume."""
    col = 0 if assemblies > 400_000 else (1 if assemblies >= 40_000 else 2)
    row = {"I": 0, "II": 0, "III": 1}.get(s, 2)
    return [["High", "Medium", "Low"], ["Medium", "Low", "Low"], ["Low"] * 3][row][col]


MISSIONS = {
    "A crop survey": dict(density=40, arc=dict(), note="farmland with small hamlets, "
                          "VLOS, 60 m, uncontrolled airspace, rural"),
    "B solar-plant inspection": dict(density="controlled", arc=dict(), note="inside the "
                                     "plant's fence, only the crew on site"),
    "C building inspection": dict(density=4_000, arc=dict(urban=True), note="suburb, "
                                  "VLOS, 40 m, uncontrolled airspace over a town"),
}


def assess():
    out = {}
    for name, m in MISSIONS.items():
        i, col = igrc(RD2, m["density"])
        arc = initial_arc(**m["arc"])
        rows = {}
        for label, mit in (("no credit", []), ("parachute M2 medium", [("M2", "medium")]),
                           ("+ M1(B) medium", [("M1B", "medium"), ("M2", "medium")])):
            g = final_grc(i, col, mit)
            s = sail(g, arc)
            rows[label] = dict(final_grc=g, sail=s, osos=oso_counts(s))
            if arc == "c":                       # if a strategic mitigation gave ARC-b
                rows[label]["sail_if_arc_b"] = sail(g, "b")
        r1, _ = igrc(RD1, m["density"])
        out[name] = dict(note=m["note"], igrc=i, column=DIM_SPEED[col], arc=arc,
                         rows=rows, rd1_igrc=r1, rd1_sail=sail(r1, arc))
    return out


# ------------------------------------------------------------------ hazard log
HAZARDS = [
    # id, hazard, cause, S, L before, mitigations (design-log rows), L after (S after)
    ("H1", "Drone falls on a person", "motor, ESC or propeller failure (quad)", 5, 3,
     "R116/R139 no overflight of people; R140 hexa for over-people work; parachute (Ch 41)", 2, 4),
    ("H2", "Fly-away beyond the area", "GNSS spoof, compass error, EKF fault", 4, 3,
     "R174 two receivers, R179 alarms, R146 fence, R145 position loss lands", 2, 4),
    ("H3", "Battery fire", "damaged or over-discharged cell, charging", 4, 2,
     "R62 cut-offs, LiPo bag charging, R276 pack health and retirement", 1, 4),
    ("H4", "Mid-air collision with a manned aircraft", "low-flying helicopter", 5, 2,
     "R9 green zones, 120 m; ADS-B receiver alarm; visual observer", 1, 5),
    ("H5", "Loss of the radio link", "range, interference, failure", 3, 4,
     "R91/R145 failsafe to return; R262 bench tests; FS_OPTIONS 26 (Ch 41)", 2, 2),
    ("H6", "Propeller strike to the crew", "arming in the hand, unexpected start", 3, 3,
     "R11 deliberate arming, R273 motor e-stop, props off on the bench", 1, 3),
    ("H7", "Entry into a red or yellow zone", "planning error, wind drift", 4, 3,
     "Digital Sky permission (Ch 42), R146 fence, mission check before take-off", 1, 4),
    ("H8", "Payload or part falls off", "loose camera, vibration", 3, 2,
     "R276 inspection, thread-locker, safety lanyard on the gimbal", 1, 3),
    ("H9", "Arm or frame breaks in flight", "fatigue crack, hard landing", 5, 2,
     "R276 inspection after every hard landing, tap test", 1, 5),
    ("H10", "Someone takes control of the drone", "unsigned MAVLink, open Wi-Fi", 5, 2,
     "R161 MAVLink signing; signed firmware (Ch 41)", 1, 5),
]


def band(s, l):
    x = s * l
    if x >= 10 or (s == 5 and l >= 3):
        return "high"
    return "medium" if x >= 5 else "low"


def hazard_log():
    rows = []
    for hid, hz, cause, s, l0, mit, l1, s1 in HAZARDS:
        rows.append(dict(id=hid, hazard=hz, cause=cause, S=s, L=l0, risk=band(s, l0),
                         mitigation=mit, S_after=s1, L_after=l1, risk_after=band(s1, l1)))
    return rows


def energy():
    """Kinetic energy at impact against FAA Category 2's 11 ft-lb (14 CFR 107.120)."""
    lim = 11 * 1.355818
    m = RD2["mass"]
    return dict(limit_J=round(lim, 2), v_limit=round(math.sqrt(2 * lim / m), 2),
                at_5ms=round(0.5 * m * 25, 1), at_18ms=round(0.5 * m * 18 ** 2, 0),
                rd1_at_19ms=round(0.5 * RD1["mass"] * 19 ** 2, 1))


def main():
    out = dict(rd2=dict(dim_m=round(RD2["dim"], 3), v_max=RD2["v_max"], mass=RD2["mass"]),
               hazards=hazard_log(), sora=assess(), energy=energy(),
               adjacent_km=max(5.0, min(35.0, RD2["v_max"] * 180 / 1000)),
               containment={f"SAIL {s}, assembly {a}": containment_1m(s, a)
                            for s in ("II", "IV") for a in (500_000, 100_000, 10_000)})
    RES.mkdir(exist_ok=True)
    (RES / "sora.json").write_text(json.dumps(out, indent=1))
    for k, v in out["sora"].items():
        print(k, v["igrc"], v["arc"], {r: (x["final_grc"], x["sail"]) for r, x in
                                       v["rows"].items()}, "RD-1", v["rd1_igrc"], v["rd1_sail"])
    print(out["energy"], out["adjacent_km"], out["containment"])
    for h in out["hazards"]:
        print(h["id"], h["S"], h["L"], h["risk"], "->", h["S_after"], h["L_after"],
              h["risk_after"])


if __name__ == "__main__":
    main()
