"""RD-2 for ArduPilot's SITL, checked (Chapter 31, Lab 31.1).

Chapter 23 wrote RD-2's SITL frame file from Chapter 20's model
(labs/ch23/sitl/autotune_sitl.py, frame_json). Lab 31.1 compared what SITL's RD-2
does with what Chapters 8, 14 and 20 predict, and found one input wrong:

    refCurrent  SITL reads it as the *battery* current at the reference point
                (libraries/SITL/SIM_Frame.cpp: hover_power = refCurrent * refVoltage).
                Chapter 23 passed 4 x 6.61 A = 26.44 A, the current in the four
                motors' windings. The battery delivers less, because each ESC is a
                buck converter: I_batt = sum(duty x I_motor) = 4 x 0.567 x 6.61 = 14.99 A.
                With 26.44 A, SITL's RD-2 drew 385 W in the hover instead of 218 W.

and one left out:
    battCapacityAh  0 means a battery that never empties. 8.4 Ah is the nominal pair of
                P45B packs (R73), so the voltage and the mAh count can run down.

Chapter 23's file is left as it was, so that its own results (and those of Chapters 25,
28 and 30 that use it) can be repeated exactly. Use frame_json() from here from now on.
"""
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "labs" / "ch20"))
sys.path.insert(0, str(ROOT / "labs" / "ch23" / "sitl"))
import autotune_sitl as AT                       # noqa: E402  Chapter 23's frame file
import rd2model as RD                            # noqa: E402  Chapter 20's model

I_BATT_HOVER = 4 * RD.U_HOVER * RD.I_HOVER      # A, from the battery: 14.99
CAPACITY_AH = 8.4                               # R73: two 4S1P P45B packs, nominal


def frame_json(corrected=True, capacity_ah=CAPACITY_AH):
    """RD-2's SITL frame: Chapter 23's version, or the corrected one (default)."""
    f = AT.frame_json()
    if corrected:
        f["refCurrent"] = round(I_BATT_HOVER, 2)
        f["battCapacityAh"] = capacity_ah
    return f


if __name__ == "__main__":
    old, new = frame_json(False), frame_json()
    for k in new:
        flag = "   <- changed" if old[k] != new[k] else ""
        print(f"{k:15s} {old[k]!s:28s} {new[k]!s}{flag}")
    print(f"hover power: Ch 23 {old['refCurrent'] * old['refVoltage']:.0f} W, "
          f"corrected {new['refCurrent'] * new['refVoltage']:.0f} W")
