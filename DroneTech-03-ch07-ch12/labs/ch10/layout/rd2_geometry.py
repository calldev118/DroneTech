"""RD-2's airframe: every dimension in one place (book Chapter 10).

Plain Python (no NumPy), so that both FreeCAD's own Python (cad/rd2_frame.py) and the ordinary
lab programs can import it. Change a number here and the CAD model, the mass properties, the
layout checks and the drawings all follow.

Units: millimetres and grams. CAD axes: x forward, y LEFT, z UP, origin on the arms' centre
line half-way between the two frame plates. (The flight controller's body axes are x forward,
y right, z down: mass_props.py converts.)
"""
import math
import os

# Version 1 is the first CAD pass (420 g frame); version 2 is the lightened design the book keeps.
# Build the first pass with:  RD2_V=1 freecadcmd labs/ch10/cad/rd2_frame.py
VERSION = int(os.environ.get("RD2_V", "2"))
V2 = VERSION >= 2

# ---------------------------------------------------------------- layout (Section 10.2)
PROP_D = 254.0            # 10-inch propeller (R29)
R_MOTOR = 225.0           # centre to motor axis: 450 mm wheelbase (diagonal)
ARM_ANGLES = {1: -45.0, 2: 135.0, 3: 45.0, 4: -135.0}   # ArduPilot quad X, angle from +x towards +y (left)
#   motor 1 front-right, 2 rear-left, 3 front-left, 4 rear-right
SPIN = {1: "CCW", 2: "CCW", 3: "CW", 4: "CW"}            # seen from above

# ---------------------------------------------------------------- hub (Sections 10.2-10.3)
PLATE_HALF = 70.0         # plates 140 x 140 mm ...
PLATE_CHAMFER_R = 80.0    # ... with their corners cut square to the arms, 80 mm from the centre
PLATE_GAP = 30.0          # inner faces 30 mm apart (Ch 9 stack-up: standoffs 30 +/- 0.1)
T_TOP = 1.5               # top plate, carbon (Section 10.3: 2.0 -> 1.5 to save mass)
T_BOTTOM = 2.0            # bottom plate, carbon: carries the rails, battery and gimbal
TOP_HOLES = [(50.0, 0.0, 16.0), (-50.0, 0.0, 16.0), (0.0, 50.0, 16.0), (0.0, -50.0, 16.0),
             (0.0, 0.0, 28.0)]                   # (x, y, diameter): lightening and wiring holes
BOTTOM_HOLES = [(0.0, 52.0, 14.0), (0.0, -52.0, 14.0), (56.0, 0.0, 12.0), (-58.0, 22.0, 10.0),
                (-58.0, -22.0, 10.0)]
if V2:   # larger holes where nothing is mounted; 6 mm of carbon kept round every bolt
    TOP_HOLES = [(0.0, 47.0, 30.0), (0.0, -47.0, 30.0), (0.0, 0.0, 30.0), (52.0, 24.0, 14.0),
                 (52.0, -24.0, 14.0), (-55.0, 22.0, 14.0), (-55.0, -22.0, 14.0)]
    BOTTOM_HOLES = [(0.0, 50.0, 26.0), (0.0, -50.0, 26.0), (0.0, 0.0, 16.0), (52.0, 18.0, 12.0),
                    (52.0, -18.0, 12.0), (-62.0, 18.0, 10.0), (-62.0, -18.0, 10.0)]
STANDOFFS = [(55.0, 38.0), (55.0, -38.0), (-55.0, 38.0), (-55.0, -38.0)]   # aluminium, M3

# ---------------------------------------------------------------- arms (Ch 9 R40; Section 10.3)
TUBE_OD, TUBE_ID = 20.0, 18.0
CLAMP_R0, CLAMP_R1 = 45.0, 80.0      # arm clamp from 45 to 80 mm out: free length starts at 80
CLAMP_W = 36.0                       # clamp width (across the arm); height = PLATE_GAP
CLAMP_BOLTS = [(52.0, 14.0), (52.0, -14.0), (73.0, 14.0), (73.0, -14.0)]   # (r, sideways)
CLAMP_POCKETS = V2                   # pockets in the side walls between the bolts
TUBE_R0 = 50.0                       # tube starts 5 mm inside the clamp ...
TUBE_R1 = R_MOTOR - 16.0             # ... and ends in the motor mount's socket, short of the motor
FREE_LEN = R_MOTOR - CLAMP_R1        # 145 mm (Chapter 9 assumed 185)

# ---------------------------------------------------------------- motor mount (printed)
MOUNT_WALL = 3.0                     # sleeve wall round the tube
MOUNT_SOCKET = 16.0 if V2 else 22.0  # length of the socket over the tube's end
MOUNT_PLATE = 34.0                   # square top plate for the motor
MOUNT_PLATE_T = 3.0
MOUNT_RIB = 4.0                      # rib under each plate edge, flush with the socket wall (rev B, Section 10.7)
MOTOR_HOLES = (16.0, 19.0)           # 22xx motor: holes on 16 mm and 19 mm centres (M3)

# ---------------------------------------------------------------- motor and propeller (bought)
MOTOR_D, MOTOR_H = 28.0, 26.0        # 22xx-class, 900 KV, 55 g
PROP_HUB_D, PROP_HUB_H = 14.0, 8.0

# ---------------------------------------------------------------- landing gear (Ch 9 R41)
LEG_R = 150.0                        # legs hang from the arms 150 mm out
LEG_OD, LEG_ID, LEG_L = 10.0, 8.0, 180.0
LEG_CLAMP_W = 20.0 if V2 else 24.0
LEG_CLAMP_WALL = 3.0 if V2 else 4.0
FOOT_D = 16.0                        # TPU ball feet

# ---------------------------------------------------------------- payload rails (Section 10.2)
RAIL_Y = 30.0                        # two 10 x 8 mm carbon rails at y = +/-30 mm
RAIL_X0, RAIL_X1 = -160.0, 135.0
RAIL_Z = -PLATE_GAP / 2 - T_BOTTOM - 3.0 - 5.0   # rail centre: 3 mm clamp lip below the plate
RAIL_CLAMPS_X = [45.0, -45.0]
TRAY_LEN, TRAY_W, TRAY_T = 150.0, 64.0, 3.0
TRAY_WINDOWS = V2                    # three windows through the tray

# ---------------------------------------------------------------- bought parts: (size mm, mass g)
BATTERY = ((155.0, 48.0, 35.0), 520.0)       # 4S 5000 mAh
ESC = ((50.0, 25.0, 8.0), 25.0)              # under each arm, in the downwash
ESC_R = 108.0
FC_CASE = ((60.0, 45.0), 40.0)               # flight controller in its case, on 4 grommets
POWER_MODULE = ((25.0, 20.0, 10.0), 30.0)
RX_TELEM = ((40.0, 30.0, 12.0), 40.0)        # RC receiver + telemetry radio
GNSS = ((60.0, 16.0), 40.0)                  # puck diameter, height; with mast fittings
GNSS_MAST_H = 100.0
GNSS_X = -30.0
GIMBAL_CAM = ((80.0, 70.0, 80.0), 300.0)     # camera on a 2-axis gimbal
GIMBAL_X = 108.0
MOTOR_MASS, PROP_MASS = 55.0, 13.0
WIRING_MASS = 90.0                           # wires, connectors, screws: no geometry

# ---------------------------------------------------------------- materials (density g/cm^3)
DENSITY = {
    "CF plate": 1.60, "CF tube": 1.55, "aluminium": 2.70,
    "PA-CF printed": 1.17 * (0.50 if V2 else 0.65),   # 4 walls + infill: 25 % (v2) or 40 % (v1)
    "PETG printed": 1.27 * 0.55,
    "TPU printed": 1.21 * 0.60,
}

# ---------------------------------------------------------------- the frame's mass budget
BUDGET_FRAME = 330.0                 # Ch 1: frame + landing gear


def arm_dir(i):
    a = math.radians(ARM_ANGLES[i])
    return math.cos(a), math.sin(a)


def motor_xy(i):
    c, s = arm_dir(i)
    return R_MOTOR * c, R_MOTOR * s


def plate_outline():
    """Corners of a plate: a 140 mm square with its four corners cut square to the arms."""
    a, rc = PLATE_HALF, PLATE_CHAMFER_R
    k = rc * math.sqrt(2)            # chamfer line x + y = k for the +x, +y corner
    pts = []
    for sx, sy in ((1, 1), (-1, 1), (-1, -1), (1, -1)):
        p1 = (sx * a, sy * (k - a))
        p2 = (sx * (k - a), sy * a)
        pts += [p1, p2] if sx * sy > 0 else [p2, p1]
    return pts


if __name__ == "__main__":
    print(f"wheelbase {2 * R_MOTOR:.0f} mm; motor spacing {2 * R_MOTOR / math.sqrt(2):.1f} mm; "
          f"prop tips {2 * R_MOTOR / math.sqrt(2) - PROP_D:.1f} mm apart")
    print(f"arm tube {TUBE_OD:.0f} x {TUBE_ID:.0f} mm, {TUBE_R1 - TUBE_R0:.0f} mm long, free length {FREE_LEN:.0f} mm")
    print("plate outline:", [(round(x, 1), round(y, 1)) for x, y in plate_outline()])
    for i in (1, 2, 3, 4):
        x, y = motor_xy(i)
        print(f"motor {i} ({SPIN[i]}) at x {x:+.1f}, y {y:+.1f} mm (y left)")
