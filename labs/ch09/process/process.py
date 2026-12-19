"""Manufacturing numbers (Section 9.6): printed walls vs infill, vacuum bagging, and cost.

1. A printed beam's bending stiffness comes from its outer walls (perimeters), not its infill:
   compare a 20 x 20 mm square section solid, with walls only, and with walls + 20 % infill.
2. Vacuum bagging: the bag presses with (atmosphere - bag pressure) over the whole part.
3. Make or mould: break-even quantity between 3D printing and injection moulding a shell.
   The costs are ILLUSTRATIVE; get real quotes before deciding.

Run:  python labs/ch09/process/process.py
"""
P_ATM = 101_325.0


def box_I(b, h, t):
    bi, hi = b - 2 * t, h - 2 * t
    return (b * h ** 3 - bi * hi ** 3) / 12, b * h - bi * hi


def main():
    b = h = 20.0
    I_solid, A_solid = b * h ** 3 / 12, b * h
    print("1. 20 x 20 mm printed beam (mm^4, mm^2; infill modelled as a uniform softer core):")
    print(f"   {'section':30s} {'I':>8s} {'area':>6s} {'I / area':>9s}")
    print(f"   {'solid (100 % infill)':30s} {I_solid:8.0f} {A_solid:6.0f} {I_solid / A_solid:9.1f}")
    for walls in (2, 3, 4, 6):
        t = walls * 0.45
        I, A = box_I(b, h, t)
        print(f"   {f'{walls} walls of 0.45 mm, no infill':30s} {I:8.0f} {A:6.0f} {I / A:9.1f}"
              f"   ({I / I_solid * 100:.0f} % of the stiffness for {A / A_solid * 100:.0f} % of the mass)")
    t = 3 * 0.45
    I, A = box_I(b, h, t)
    Ic = I_solid - I
    Ac = A_solid - A
    I20, A20 = I + 0.2 * Ic, A + 0.2 * Ac
    print(f"   {'3 walls + 20 % infill':30s} {I20:8.0f} {A20:6.0f} {I20 / A20:9.1f}")

    print("\n2. Vacuum bagging:")
    for p_bag in (0.2e5, 0.1e5):
        dp = P_ATM - p_bag
        area = 2.0 * 0.25 / 2        # one RD-3 wing half, one face: 1.0 m x 0.25 m
        F = dp * area
        print(f"   bag at {p_bag / 1e5:.1f} bar: presses with {dp / 1000:.0f} kPa = {dp / 9.80665:.0f} kg per m^2;"
              f" on a 1.0 x 0.25 m wing skin {F / 1000:.1f} kN = {F / 9.80665:.0f} kg")

    print("\n3. Make or mould a battery cover (illustrative costs, rupees):")
    print_cost = 30 * 2.0 + 2.5 * 40    # 30 g filament at Rs 2/g + 2.5 h of printer at Rs 40/h
    mould_tool, mould_part = 300_000, 60
    n_be = mould_tool / (print_cost - mould_part)
    print(f"   printed: Rs {print_cost:.0f} each; moulded: Rs {mould_part} each + tool Rs {mould_tool:,}")
    print(f"   break-even at {n_be:.0f} parts; below that, print")


if __name__ == "__main__":
    main()
