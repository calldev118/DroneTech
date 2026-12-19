"""Matrices on a real drone: the motor mixer (book Chapter 4, sections 4.2, 4.9).

  python3 mixer.py

Builds the "effectiveness matrix" B that turns four motor thrusts into total
thrust and three torques, inverts it to get the mixer, shows why a quad with
all propellers spinning the same way cannot be controlled (det B = 0), and
uses the pseudo-inverse for a hexacopter, as PX4's control allocator does
(src/lib/control_allocation, matrix::geninv).
"""
import numpy as np

ARM_M = 0.225       # RD-2 centre-to-motor distance
KM_M = 0.05         # yaw moment per newton of thrust; PX4 default CA_ROTOR_KM
WEIGHT_N = 1.762 * 9.807

# ArduPilot / PX4 quad X: (angle from forward, + = towards right; spin)
QUAD_X = [(45, "CCW"), (-135, "CCW"), (-45, "CW"), (135, "CW")]
HEX_X = [(90, "CW"), (-90, "CCW"), (-30, "CW"), (150, "CCW"), (30, "CCW"),
         (-150, "CW")]


def effectiveness(layout, arm=ARM_M, km=KM_M):
    """Rows: total thrust (N), roll, pitch, yaw torque (N m). FRD axes."""
    cols = []
    for ang, spin in layout:
        a = np.radians(ang)
        x, y = arm * np.cos(a), arm * np.sin(a)
        # torque of thrust: r x F with F = (0, 0, -T): (-y T, x T, 0)
        # yaw: a CCW propeller pushes the frame clockwise (+yaw in FRD)
        yaw = km if spin == "CCW" else -km
        cols.append([1.0, -y, x, yaw])
    return np.array(cols).T


def main():
    np.set_printoptions(precision=4, suppress=True)
    B = effectiveness(QUAD_X)
    print("Quad X effectiveness matrix B (columns = motors 1..4):\n", B)
    print("det B =", f"{np.linalg.det(B):.3e}")
    M = np.linalg.inv(B)
    print("Mixer M = B^-1:\n", M)

    hover = np.array([WEIGHT_N, 0, 0, 0])
    print("Hover thrusts (N):", M @ hover)
    roll = np.array([WEIGHT_N, 0.20, 0, 0])
    print("Hover + 0.20 N m roll torque (N):", M @ roll)

    same = effectiveness([(a, "CCW") for a, _ in QUAD_X])
    print("All propellers CCW: det B =", f"{np.linalg.det(same):.1e}",
          " rank", np.linalg.matrix_rank(same))

    H = effectiveness(HEX_X)
    Hp = np.linalg.pinv(H)                       # = H^T (H H^T)^-1
    u = np.array([WEIGHT_N, 0.20, 0, 0])
    t_min = Hp @ u
    null = np.linalg.svd(H)[2][-1]               # a direction with H n = 0
    t_other = t_min + 0.8 * null
    print("Hexa X, same command:")
    print("  minimum-norm thrusts (N):", t_min, " norm",
          f"{np.linalg.norm(t_min):.3f}")
    print("  another exact solution :", t_other, " norm",
          f"{np.linalg.norm(t_other):.3f}")
    print("  both give:", H @ t_min, H @ t_other)


if __name__ == "__main__":
    main()
