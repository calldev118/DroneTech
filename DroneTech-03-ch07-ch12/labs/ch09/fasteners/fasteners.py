"""Screws, inserts and bearings (Section 9.3; Worked examples 9.9 and 9.10).

Torque and preload:  T = K F d   (K = nut factor ~0.2 dry steel, ~0.15 oiled or with thread-locker)
Head bearing stress on the clamped plate: F / area under the head (minus the hole).
Thread stripping in a plastic part: shear area of the internal thread ~ pi d L x 0.75
  (about 75 % of the cylinder at the major diameter is material that must shear).
Bearing life (ISO 281): L10 = (C / P)^3 million revolutions, P = X Fr + Y Fa.

All strengths are typical values; inserts and screws differ by maker.

Run:  python labs/ch09/fasteners/fasteners.py
"""
import math

# M3 coarse thread: pitch 0.5 mm, tensile stress area 5.03 mm^2 (ISO 898-1)
D, AS = 3.0e-3, 5.03e-6
GRADES = {"8.8": 580e6, "12.9": 970e6, "A2-70 stainless": 450e6}   # proof stress (A2-70: 0.2 % yield)
HEAD = {"socket head": 5.5e-3, "button head": 5.7e-3, "with 7 mm washer": 7.0e-3}
HOLE = 3.2e-3

# a typical 684ZZ bearing (4 x 9 x 4 mm): dynamic C, static C0 (distributor data)
C_DYN, C_STAT = 640.0, 225.0


def preload(T, K=0.2, d=D):
    return T / (K * d)


def head_area(dh, hole=HOLE):
    return math.pi / 4 * (dh * dh - hole * hole)


def main():
    print("1. Torque -> preload for M3 (K = 0.2):")
    for T in (0.5, 0.8, 1.2, 2.0):
        F = preload(T)
        print(f"   {T:.1f} N m -> {F:6.0f} N  (stress in screw {F / AS / 1e6:4.0f} MPa)")
    for g, sp in GRADES.items():
        Fp = 0.75 * sp * AS
        print(f"   grade {g:16s}: 75 % of proof load = {Fp:5.0f} N needs {Fp * 0.2 * D:.2f} N m")

    print("\n2. What the clamped part feels at 0.8 N m:")
    F = preload(0.8)
    for name, dh in HEAD.items():
        p = F / head_area(dh) / 1e6
        print(f"   {name:18s}: {p:5.0f} MPa under the head")
    print("   compare: compressive strength CF plate ~ 500 MPa, PLA/PETG ~ 60 MPa (and they creep)")

    print("\n3. M3 thread in a printed part vs a heat-set brass insert (pull-out, shear of the plastic):")
    tau = 30e6        # shear strength of printed PETG/PLA, typical
    for name, dia, L in (("screw straight into the plastic, 6 mm", 3.0e-3, 6e-3),
                         ("brass insert M3 x 5.7, OD 4.6 mm", 4.6e-3, 5.7e-3)):
        A = math.pi * dia * L * 0.75
        Fs = A * tau
        print(f"   {name:36s}: shear area {A * 1e6:5.1f} mm^2 -> strips at about {Fs:5.0f} N")
    Fp = preload(0.8)
    print(f"   0.8 N m gives {Fp:.0f} N of preload: more than the plain printed thread can hold")
    for name, dia, L in (("plain printed thread", 3.0e-3, 6e-3), ("brass insert", 4.6e-3, 5.7e-3)):
        Fhalf = math.pi * dia * L * 0.75 * tau / 2
        print(f"   torque for half the stripping load, {name:20s}: {Fhalf * 0.2 * D:.2f} N m")

    print("\n4. Motor bearing life (684ZZ, C = 640 N, C0 = 225 N):")
    # the imbalance force grows with rpm squared: 1.36 N at 4,983 rpm (Ch 7) is 2.57 N at 6,853
    for name, Fa, Fr, rpm in (("hover, balanced prop", 4.32, 0.2, 4983),
                              ("hover, 0.05 g imbalance", 4.32, 1.36, 4983),
                              ("full thrust, imbalance", 8.64, 1.36 * (6853 / 4983) ** 2, 6853)):
        # deep-groove ball bearing, light axial load: e ~ 0.2, X = 0.56, Y ~ 2.2 when Fa/Fr > e
        if Fa / max(Fr, 1e-9) > 0.2:
            P = 0.56 * Fr + 2.2 * Fa
        else:
            P = Fr
        L10 = (C_DYN / P) ** 3 * 1e6
        print(f"   {name:24s}: P = {P:5.1f} N, L10 = {L10:.2e} rev = {L10 / rpm / 60:.2e} h at {rpm} rpm")
    print("   -> load never wears these bearings out; water, grit and crashes do (Section 9.7)")


if __name__ == "__main__":
    main()
