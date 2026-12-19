"""Lab 30.5: what a companion computer costs RD-2, in grams, watts and minutes.

    tools/venv/bin/python labs/ch30/companion_lab.py        # about 1 min

RD-2 (R72: 1,897.6 g, two 4S1P P45B Li-ion packs, camera 6 W) is flown in Chapter 14's
model (labs/ch14/system.py, endurance() to R62's 20 % RTL point) with each candidate
board added: its mass (board, cooler, mount, cables and its own 5 V supply) and its
electrical power, drawn through a 5 V converter of 90 % efficiency (as the camera in
Chapter 14). Power figures are the makers' (research notes in sources/boards.txt)
where they give one; masses are ASSUMED typical values: weigh your own board.
Writes results/companion.json.
"""
import json
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "ch14"))
import system as S                       # noqa: E402  Chapter 14

RES = HERE / "results"
P_CAMERA = 6.0 / 0.9                     # W from the pack, as Chapter 14
ETA_5V = 0.90                            # 5 V converter efficiency (ASSUMED, as Chapter 14)
INSTALL_G = 25.0                         # 5 V 5 A converter, mount, cables (ASSUMED)

# name, board+cooler mass g (ASSUMED), power W, where the power figure comes from
BOARDS = [
    ("Raspberry Pi 5", 60.0, 4.0, "official docs: 800 mA typical bare board at 5 V"),
    ("Raspberry Pi 5, busy", 60.0, 12.0, "official launch post: peak about 12 W"),
    ("RK3588 board", 70.0, 8.0, "ASSUMED (no maker figure found)"),
    ("Jetson Orin Nano Super, 15 W", 120.0, 15.0, "NVIDIA: power modes 7, 15, 25 W"),
    ("Jetson Orin Nano Super, 25 W", 120.0, 25.0, "NVIDIA: MAXN 25 W"),
    ("Intel N100 mini board", 150.0, 12.0, "ASSUMED: 6 W SoC TDP (Intel) + memory, SSD"),
]


def main():
    RES.mkdir(exist_ok=True)
    li = S.PACKS["liion2"]
    m0 = S.drone_mass(li)

    def run(extra_g=0.0, p_w=0.0):
        mass = m0 + extra_g / 1000
        new = S.endurance(li, mass=mass, p_extra=P_CAMERA + p_w)
        eol = S.endurance(li, mass=mass, p_extra=P_CAMERA + p_w, q_scale=0.8, r_scale=1.5,
                          q_set=0.8 * li.q_ah)
        tw = S.thrust_to_weight(li, mass=mass)["tw"]
        return dict(mass_g=round(mass * 1000, 1), p_pack_w=round(new["p"], 1),
                    t20_new_min=round(new["t20"], 2), t20_eol_min=round(eol["t20"], 2),
                    tw=round(tw, 3), r1_margin_g=round((S.R1_MASS - mass) * 1000, 1))
    base = run()
    out = {"rd2_base": base, "eta_5v": ETA_5V, "install_g": INSTALL_G, "boards": []}
    print("base", base)
    for name, g, w, src in BOARDS:
        r = run(g + INSTALL_G, w / ETA_5V)
        r_m = run(g + INSTALL_G, 0.0)
        r_p = run(0.0, w / ETA_5V)
        row = dict(name=name, board_g=g, board_w=w, source=src, **r,
                   lost_new_min=round(base["t20_new_min"] - r["t20_new_min"], 2),
                   lost_mass_only_min=round(base["t20_new_min"] - r_m["t20_new_min"], 2),
                   lost_power_only_min=round(base["t20_new_min"] - r_p["t20_new_min"], 2),
                   meets_r1=r["r1_margin_g"] >= 0, meets_r3_eol=r["t20_eol_min"] >= S.R3_MIN)
        out["boards"].append(row)
        print(row)
    (RES / "companion.json").write_text(json.dumps(out, indent=1, default=lambda v: v.item()))


if __name__ == "__main__":
    main()
