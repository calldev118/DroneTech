"""Lab 40.1: RD-2's flight-test programme as test cards, with a prediction on every card.

A test card is one page that a test team flies from: why the test is flown, what must be
true before it starts, what is set up, the steps, what the numbers SHOULD be (the
prediction, made before the flight), when to stop at once, and what makes the result a
pass. Cards are flown in a build-up order: each one only after the one before it passed,
so that every flight goes a small step beyond what is already known.

The predictions come from the book's own models: Chapter 23's hover throttle, Chapter 31's
validated SITL power (218 W in the hover), Chapter 24's drag fit (rotor drag mu 0.079,
C_D A 0.0220 m^2) and Chapter 14's endurance. RD-2's requirements: R3 (hover endurance with
payload >= 18 min), R5 and R35 (hold position in 8 m/s wind, lean <= 10 deg, >= 40 % thrust
in reserve on every motor), R34 (lean limit 30 deg).

    tools/venv/bin/python labs/ch40/test_cards.py

Writes results/test_cards.md (the cards, ready to print) and results/test_cards.json.
Lab 40.2 (flight_tests.py) flies the cards in SITL and fills in the results.
"""
import json
import math
from pathlib import Path

HERE = Path(__file__).resolve().parent
RES = HERE / "results"

MASS = 1.8976                     # kg, RD-2 version 3 (Chapter 20)
G = 9.81
RHO = 1.225
MU, CDA = 0.079, 0.0220           # Chapter 24's drag fit (1/s and m^2)
P_HOVER = 218.1                   # W, SITL's validated hover power (Chapter 31)
E_USABLE = 8.4 * 14.4 * 0.8       # Wh to the 20 % reserve: 8.4 Ah x 14.4 V nominal x 80 %
PAYLOAD = 0.2                     # kg, the payload test (Chapter 20's exercise)


def lean_deg(v, mass=MASS):
    """Steady level flight: tan(theta) = drag / weight (Chapter 24's two-term drag)."""
    drag = MU * mass * v + 0.5 * RHO * CDA * v * v
    return math.degrees(math.atan(drag / (mass * G)))


def thrust_share(pwm, spin_min=0.15, spin_max=0.95, expo=0.07):
    """A motor's share of its full thrust from its output (us): ArduPilot's mapping
    (MOT_SPIN_MIN/MAX, MOT_THST_EXPO) run backwards."""
    a = (pwm - 1000.0) / 1000.0
    act = min(1.0, max(0.0, (a - spin_min) / (spin_max - spin_min)))
    return (1 - expo) * act + expo * act * act


def brake_m(v, decel=7.5, lean_max=30.0):
    """Brake mode's stop: ArduCopter decelerates at BRAKE_MODE_DECEL_RATE_MSS (7.5, in
    config.h), but no faster than the lean limit allows (g tan 30 deg = 5.66 m/s/s)."""
    a = min(decel, G * math.tan(math.radians(lean_max)))
    return v * v / (2 * a)


def card(cid, title, why, before, setup, steps, predict, go, abort, record):
    return dict(id=cid, title=title, why=why, before=before, setup=setup, steps=steps,
                predict=predict, go=go, abort=abort, record=record)


def cards():
    p_pay = P_HOVER * (MASS + PAYLOAD) / MASS          # SITL: power in proportion to thrust
    p_pay_real = P_HOVER * ((MASS + PAYLOAD) / MASS) ** 1.5   # momentum theory: T^1.5
    t_end = 60 * E_USABLE / P_HOVER                    # minutes to the 20 % reserve
    steps = [4, 6, 8, 10, 12]
    return [
        card("T1", "First hover", "Does RD-2 hover as the models say, before it goes higher?",
             ["Ch 39 bench card signed (motor order, directions, failsafes)",
              "wind below 5 m/s, battery at least 16.4 V, area clear 30 m around"],
             "AltHold (Guided in SITL); 2 m; MOT_HOVER_LEARN 2",
             ["take off to 2 m", "hold 20 s hands-off", "land"],
             {"hover throttle": (0.42, 0.06), "hover power W": (P_HOVER, 0.10 * P_HOVER),
              "attitude noise deg": (0.0, 1.0)},
             ["VIBE below 30 m/s/s", "no ERR message", "every prediction met"],
             ["any oscillation you can see or hear", "drift you cannot correct"],
             ["CTUN.ThO, CTUN.ThH", "BAT.Volt, BAT.Curr", "VIBE", "ATT"]),
        card("T2", "Mode tests", "Does every mode RD-2 relies on behave?",
             ["T1 passed"], "10 m; Loiter, AltHold, Brake, RTL, Land",
             ["Loiter 15 s, sticks centred", "AltHold 10 s", "Brake from 5 m/s",
              "RTL from 100 m", "Land"],
             {"Loiter drift m": (0.0, 1.0), "AltHold height error m": (0.0, 0.5),
              "Brake stop distance m": (round(brake_m(5.0), 2), 1.5),
              "RTL landing error m": (0.0, 2.0)},
             ["each mode entered on the first request", "each prediction met"],
             ["any mode that does not engage", "a climb or a descent you did not ask for"],
             ["MODE", "NTUN or PSCN", "CTUN"]),
        card("T3", "Speed envelope expansion",
             "How fast can RD-2 fly level, one small step at a time?",
             ["T2 passed", "wind below 3 m/s (the lean must be RD-2's, not the wind's)"],
             "10 m; Guided velocity legs into a clear 150 m lane",
             [f"{v} m/s for 10 s" for v in steps],
             {f"lean at {v} m/s deg": (round(lean_deg(v), 2), max(1.0, 0.3 * lean_deg(v)))
              for v in steps},
             ["lean within the prediction's band", "lean below 25 deg (R34's 30 deg less "
              "a 5 deg margin)", "no motor above 0.8 of its full thrust"],
             ["a step that misses its prediction: stop, find out why, re-predict"],
             ["ATT.Pitch", "RCOU", "BAT", "GPS.Spd"]),
        card("T4", "Navigation accuracy", "Does RD-2 fly the lines a survey needs?",
             ["T3 passed at 10 m/s or more"], "30 m; a 100 m square at 8 m/s",
             ["fly the square once"],
             {"cross-track rms m": (0.0, 1.0), "cross-track p95 m": (0.0, 2.0)},
             ["every prediction met"], ["leaving the planned area by more than 10 m"],
             ["POS", "GPS", "NTUN"]),
        card("T5", "Wind", "R5 and R35: hold position in 8 m/s wind",
             ["T4 passed", "a forecast of 7 to 9 m/s (SITL: SIM_WIND_SPD 8, turbulence 2)"],
             "10 m; Loiter", ["Loiter 30 s", "fly 100 m upwind and back at 5 m/s"],
             {"hold error p95 m": (0.0, 2.0), "mean lean deg": (round(lean_deg(8), 2), 2.0),
              "highest motor thrust share": (0.45, 0.10)},
             ["lean at most 10 deg (R35)", "no motor above 0.6 of its full thrust "
              "(40 % in reserve, R35)"],
             ["lean over 20 deg", "position error over 5 m"],
             ["ATT", "RCOU", "XKF2 wind estimate"]),
        card("T6", "Payload", f"Carry {PAYLOAD * 1000:.0f} g more and see what it costs",
             ["T5 passed"], f"payload {PAYLOAD * 1000:.0f} g at the CG; 10 m hover",
             ["hover 20 s"],
             {"hover power W": (round(p_pay_real, 1), 0.10 * p_pay_real),
              "hover throttle": (round(0.42 * (MASS + PAYLOAD) / MASS, 3), 0.06)},
             ["every prediction met", "no motor above 0.6 of its full thrust"], ["as T1"],
             ["CTUN", "BAT", "RCOU"]),
        card("T7", "Endurance (build-up)", "R3: hover endurance with payload at least 18 min",
             ["T6 passed", "a fully charged, healthy pack (R64)"],
             "10 m hover; first 10 min only, then land and extrapolate; the full run only "
             "if the extrapolation says the reserve will hold",
             ["hover 10 min", "land; read mAh used", "predict; then fly to the 20 % "
              "warning"],
             {"minutes to 20 % reserve": (round(t_end, 1), 0.1 * t_end)},
             ["at least 18 min (R3)", "the extrapolation within 5 % of the full run"],
             ["any cell below 3.3 V under load", "a pack warmer than 50 deg C"],
             ["BAT.CurrTot, BAT.Volt, BAT.Temp"]),
    ], dict(payload_power_real=round(p_pay_real, 1), payload_power_sitl=round(p_pay, 1),
            t_end=round(t_end, 2))


def markdown(cs):
    out = ["# RD-2 flight-test cards (Lab 40.1)\n"]
    for c in cs:
        out.append(f"## {c['id']}: {c['title']}\n\n*Why:* {c['why']}\n")
        out.append("*Before:* " + "; ".join(c["before"]) + "\n")
        out.append(f"*Set-up:* {c['setup']}\n")
        out.append("*Steps:* " + "; ".join(c["steps"]) + "\n")
        out.append("| Prediction | Value | Band | Measured | Pass? |\n|---|---|---|---|---|")
        for k, (v, tol) in c["predict"].items():
            out.append(f"| {k} | {v:g} | +/- {tol:.3g} | | |")
        out.append("\n*Go on to the next card if:* " + "; ".join(c["go"]) + "\n")
        out.append("*Stop at once if:* " + "; ".join(c["abort"]) + "\n")
        out.append("*Record:* " + ", ".join(c["record"]) + "\n")
    return "\n".join(out)


def main():
    RES.mkdir(exist_ok=True)
    cs, extra = cards()
    (RES / "test_cards.md").write_text(markdown(cs))
    (RES / "test_cards.json").write_text(json.dumps(dict(cards=cs, notes=extra), indent=1))
    for c in cs:
        print(c["id"], c["title"], {k: v[0] for k, v in c["predict"].items()})
    print(extra)


if __name__ == "__main__":
    main()
