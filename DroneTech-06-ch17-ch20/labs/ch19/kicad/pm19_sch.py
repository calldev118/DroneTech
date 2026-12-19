"""PM-19: RD-2's power module, as a KiCad 9 schematic (Chapter 19, Lab 19.1).

Battery (3S-4S) -> 0.5 mOhm four-terminal shunt -> PDB, with
  * INA240A3 current amplifier (50 mV/A, read by the FC's ADC),
  * 11:1 voltage divider for the battery voltage,
  * LMR33630 buck converter, 5.2 V 3 A for the FC (POWER1),
  * AP2112K 3.3 V LDO for the amplifier, so its output can never exceed 3.3 V,
  * Pixhawk-standard 6-pin JST-GH power connector, test points.
Run:  tools/kicad/kicad.sh python3 labs/ch19/kicad/pm19_sch.py
"""
from pathlib import Path

from schbuild import Schematic

OUT = Path(__file__).resolve().parent / "pm19"

sch = Schematic("pm19", "PM-19 power module for RD-2", paper="A4", rev="A", date="2026-12-16",
                company="Complete Drone Engineering, Chapter 19",
                comments=("3S-4S in, 60 A peak / 40 A continuous through the shunt",
                          "5.2 V 3 A out (POWER1); analog V and I for BATT_MONITOR 4",
                          "BATT_VOLT_MULT 11.0, BATT_AMP_PERVLT 20.0 (before calibration)"))
C0603, R0603 = "Capacitor_SMD:C_0603_1608Metric", "Resistor_SMD:R_0603_1608Metric"
C1210 = "Capacitor_SMD:C_1210_3225Metric"


def R(ref, val, at, rot=0, fp=R0603, **k):
    return sch.add(ref, "Device:R", val, at, rot, footprint=fp, **k)


def C(ref, val, at, rot=0, fp=C0603, **k):
    return sch.add(ref, "Device:C", val, at, rot, footprint=fp, **k)


def gnd(p):
    sch.power("power:GND", p)


def block(title, x0, y0, x1, y1):
    sch.text(title, (x0 + 1.27, y0 - 1.27), 1.6, bold=True)
    sch.box(x0, y0, x1, y1)


# ------------------------------------------------------------ 1. power path
block("1. Power path and current shunt", 20.32, 25.4, 134.62, 58.42)
sch.add("J1", "Connector_Generic:Conn_01x02", "XT60PW-M (battery)", (27.94, 35.56), mirror="y",
        footprint="Connector_AMASS:AMASS_XT60PW-M_1x02_P7.20mm_Horizontal",
        ref_at=(25.4, 31.75), val_at=(46.99, 49.53))
sch.add("R1", "Device:R_Shunt", "0.5mΩ 4026", (63.5, 35.56), rot=270,
        footprint="Resistor_SMD:R_Shunt_Isabellenhuette_BVR4026", ref_at=(61.6, 30.48), val_at=(68.58, 41.91))
sch.add("J2", "Connector_Generic:Conn_01x02", "XT60PW-F (to PDB)", (119.38, 35.56),
        footprint="Connector_AMASS:AMASS_XT60PW-F_1x02_P7.20mm_Horizontal",
        ref_at=(121.92, 31.75), val_at=(105.41, 49.53))
sch.add("D1", "Diode:SMAJ20A", "SMAJ20A", (99.06, 43.18), rot=270, ref_at=(93.98, 41.91),
        val_at=(88.9, 44.45))
sch.wire(sch.pin("J1", 1), sch.pin("R1", 4))
sch.label("BATT+", (40.64, 35.56))
sch.wire(sch.pin("R1", 1), sch.pin("J2", 1))
sch.label("VBAT", (73.66, 35.56))
sch.wire((99.06, 35.56), sch.pin("D1", 1))
sch.junction((99.06, 35.56))
gnd(sch.pin("D1", 2))
sch.wire(sch.pin("J1", 2), (38.1, 38.1), (38.1, 43.18))
gnd((38.1, 43.18))
sch.flag((38.1, 40.64), rot=270)
sch.junction((38.1, 40.64))
sch.wire(sch.pin("J2", 2), (109.22, 38.1), (109.22, 43.18))
gnd((109.22, 43.18))
sch.flag((86.36, 35.56))
sch.junction((86.36, 35.56))
sch.stub("R1", 3, "SENSE+")
sch.stub("R1", 2, "SENSE-")
sch.text("Kelvin: SENSE+/SENSE- leave the shunt's small\npads as a pair, never the big ones.\n"
         "60 A: 1.8 W in the shunt, 30 mV across it", (48.26, 55.88))

# ------------------------------------------------------------ 6. FC connector, LED
block("2. To the flight controller (Pixhawk power port)", 139.7, 25.4, 284.48, 58.42)
sch.add("J3", "Connector_Generic:Conn_01x06", "JST-GH 6", (152.4, 38.1), mirror="y",
        footprint="Connector_JST:JST_GH_SM06B-GHS-TB_1x06-1MP_P1.25mm_Horizontal",
        ref_at=(149.86, 30.48), val_at=(157.48, 53.34))
p = {n: sch.pin("J3", n) for n in range(1, 7)}
sch.wire(p[1], (167.64, p[1][1]))
sch.wire(p[2], (162.56, p[2][1]), (162.56, p[1][1]))
sch.junction((162.56, p[1][1]))
sch.label("+5V2", (167.64, p[1][1]))
sch.stub("J3", 3, "ISENSE", 10.16)
sch.stub("J3", 4, "VSENSE", 10.16)
sch.wire(p[5], (162.56, p[5][1]), (162.56, p[6][1] + 2.54))
sch.wire(p[6], (162.56, p[6][1]))
sch.junction((162.56, p[6][1]))
gnd((162.56, p[6][1] + 2.54))
sch.text("Pins: 1-2 VCC 5.2 V, 3 CURRENT,\n4 VOLTAGE, 5-6 GND. Both signals\n0-3.3 V for the FC's ADC", (182.88, 40.64))
R("R7", "2.2k", (254.0, 35.56))
sch.add("D2", "Device:LED", "green", (254.0, 43.18), rot=90, footprint="LED_SMD:LED_0603_1608Metric",
        ref_at=(261.62, 41.91), val_at=(264.16, 46.99))
t7 = sch.pin("R7", 1)
sch.wire(t7, (t7[0], 29.21))
sch.label("+5V2", (t7[0], 29.21), 90)
gnd(sch.pin("D2", 1))
sch.text("power LED: 3.2 V / 2.2k = 1.5 mA", (228.6, 55.88))

# ------------------------------------------------------------ 2. current sense
block("3. Current sense: 0.5 mΩ x 100 V/V = 50 mV/A", 20.32, 66.04, 106.68, 109.22)
sch.add("U1", "Amplifier_Current:INA240A3D", "INA240A3D", (63.5, 85.09),
        ref_at=(67.31, 76.2), val_at=(67.31, 95.25))
sch.stub("U1", 8, "SENSE+", 5.08)
sch.stub("U1", 1, "SENSE-", 5.08)
vp = sch.pin("U1", 6)
sch.wire(vp, (vp[0], 72.39), (33.02, 72.39))
sch.power("power:+3V3", (vp[0], 72.39))
sch.junction((vp[0], 72.39))
C("C10", "100nF", (33.02, 76.2))
gnd((33.02, 80.01))
g2, r2, r1 = sch.pin("U1", 2), sch.pin("U1", 3), sch.pin("U1", 7)
sch.wire(g2, (g2[0], 95.25), (r1[0], 95.25), r1)
sch.wire(r2, (r2[0], 95.25))
sch.junction((r2[0], 95.25))
gnd((g2[0], 95.25))
o = sch.pin("U1", 5)
R("R6", "1k", (o[0] + 6.35, o[1]), rot=90, ref_at=(o[0] + 5.08, o[1] - 3.81), val_at=(o[0] + 5.08, o[1] + 3.81))
sch.wire(o, (o[0] + 2.54, o[1]))
r6b = sch.pin("R6", 2)
sch.wire(r6b, (r6b[0] + 5.08, r6b[1]), (r6b[0] + 10.16, r6b[1]))
C("C12", "2.2µF", (r6b[0] + 5.08, r6b[1] + 3.81))
sch.junction((r6b[0] + 5.08, r6b[1]))
gnd((r6b[0] + 5.08, r6b[1] + 7.62))
sch.label("ISENSE", (r6b[0] + 10.16, r6b[1]))
sch.text("1k/2.2µF: 72 Hz filter.\nREF1, REF2 to GND: 0 A = 0 V\nlinear to 3.1 V = 62 A", (73.66, 106.68))

# ------------------------------------------------------------ 3. voltage sense
block("4. Voltage sense: 11:1", 111.76, 66.04, 162.56, 109.22)
R("R4", "39k", (121.92, 80.01))
R("R5", "3.9k", (121.92, 87.63))
C("C11", "470nF", (132.08, 87.63))
t4 = sch.pin("R4", 1)
sch.wire(t4, (t4[0], 73.66))
sch.label("BATT+", (t4[0], 73.66), 90)
mid = sch.pin("R4", 2)
sch.wire(mid, (132.08, mid[1]), (142.24, mid[1]))
sch.junction((132.08, mid[1]))
sch.label("VSENSE", (142.24, mid[1]))
gnd(sch.pin("R5", 2))
gnd(sch.pin("C11", 2))
sch.text("(39k + 3.9k) / 3.9k = 11.0\n16.8 V -> 1.53 V; 36 V -> 3.27 V\n3.55 kΩ x 470 nF: 95 Hz", (114.3, 106.68))

# ------------------------------------------------------------ 5. 3.3 V LDO
block("5. 3.3 V for the amplifier", 167.64, 66.04, 231.14, 109.22)
sch.add("U3", "Regulator_Linear:AP2112K-3.3", "AP2112K-3.3", (198.12, 83.82), ref_at=(195.58, 74.93),
        val_at=(193.04, 99.06))
ui, ue, uo = sch.pin("U3", 1), sch.pin("U3", 3), sch.pin("U3", 5)
sch.wire((172.72, ui[1]), ui)
sch.label("+5V2", (172.72, ui[1]), 180)
C("C13", "1µF", (177.8, ui[1] + 3.81))
sch.junction((177.8, ui[1]))
gnd((177.8, ui[1] + 7.62))
sch.wire(ue, (185.42, ue[1]), (185.42, ui[1]))
sch.junction((185.42, ui[1]))
gnd(sch.pin("U3", 2))
sch.wire(uo, (223.52, uo[1]))
C("C14", "1µF", (215.9, uo[1] + 3.81))
sch.junction((215.9, uo[1]))
gnd((215.9, uo[1] + 7.62))
sch.power("power:+3V3", (223.52, uo[1]))
sch.text("EN tied to VIN; 600 mA part,\nhere about 2 mA (INA240)", (170.18, 106.68))

# ------------------------------------------------------------ 7. test points
block("6. Test points, 1.5 mm pads", 236.22, 66.04, 284.48, 109.22)
for i, net in enumerate(["BATT+", "+5V2", "+3V3", "VSENSE", "ISENSE", "GND"]):
    ref, x = f"TP{i + 1}", 241.3 + 7.62 * i
    sch.add(ref, "Connector:TestPoint", net, (x, 78.74), footprint="TestPoint:TestPoint_Pad_D1.5mm", in_bom=False,
            ref_at=(x - 1.27, 72.39), val_at=(x - 1.27, 74.93), hide_value=True)
    if net == "GND":
        sch.wire((x, 78.74), (x, 81.28))
        gnd((x, 81.28))
    else:
        sch.wire((x, 78.74), (x, 83.82))
        sch.label(net, (x, 83.82), 270)

# ------------------------------------------------------------ 4. buck
block("7. 5.2 V 3 A buck (POWER1): LMR33630A, 400 kHz", 20.32, 116.84, 196.85, 165.1)
sch.add("U2", "Regulator_Switching:LMR33630ADDA", "LMR33630ADDA", (88.9, 142.24),
        ref_at=(91.44, 129.54), val_at=(96.52, 156.21))
vin = sch.pin("U2", 2)
sch.wire((30.48, vin[1]), vin)
sch.label("VBAT", (30.48, vin[1]), 180)
for ref, val, x, fp in (("C1", "10µF", 35.56, C1210), ("C2", "10µF", 45.72, C1210),
                        ("C3", "220nF", 55.88, C0603)):
    C(ref, val, (x, vin[1] + 3.81), fp=fp, ref_at=(x + 1.27, vin[1] + 2.54), val_at=(x + 1.27, vin[1] + 5.08))
    sch.junction((x, vin[1]))
    gnd((x, vin[1] + 7.62))
R("R8", "100k", (66.04, vin[1] + 3.81))
R("R9", "18k", (66.04, vin[1] + 11.43))
sch.junction((66.04, vin[1]))
gnd(sch.pin("R9", 2))
en = sch.pin("U2", 3)
sch.wire(sch.pin("R8", 2), (71.12, vin[1] + 7.62), (71.12, en[1]), en)
sch.junction(sch.pin("R8", 2))
vcc = sch.pin("U2", 6)
sch.wire(vcc, (73.66, vcc[1]))
C("C5", "1µF", (73.66, vcc[1] + 3.81), ref_at=(75.0, vcc[1] + 2.54), val_at=(75.0, vcc[1] + 5.08))
gnd((73.66, vcc[1] + 7.62))
gnd(sch.pin("U2", 1))
boot, sw = sch.pin("U2", 7), sch.pin("U2", 8)
sch.wire(boot, (boot[0] + 2.54, boot[1]), (boot[0] + 2.54, boot[1] - 7.62))
C("C4", "100nF", (boot[0] + 6.35, boot[1] - 7.62), rot=90, ref_at=(boot[0] + 1.27, boot[1] - 11.43),
  val_at=(boot[0] + 7.62, boot[1] - 11.43))
c4b = sch.pin("C4", 2)
sch.wire(c4b, (c4b[0], sw[1]))
sch.junction((c4b[0], sw[1]))
sch.add("L1", "Device:L", "8.2µH", (sw[0] + 19.05, sw[1]), rot=90,
        footprint="Inductor_SMD:L_Bourns_SRP7028A_7.3x6.6mm", ref_at=(sw[0] + 17.78, sw[1] - 3.81),
        val_at=(sw[0] + 16.51, sw[1] + 3.81))
sch.wire(sw, sch.pin("L1", 1))
sch.label("SW", (sw[0] + 2.54, sw[1]))
l2 = sch.pin("L1", 2)
x_out = [l2[0] + 7.62 + 10.16 * i for i in range(6)]
sch.wire(l2, (x_out[-1] + 5.08, l2[1]))
sch.label("+5V2", (x_out[-1] + 5.08, l2[1]))
R("R2", "100k", (x_out[0], l2[1] + 3.81))
R("R3", "23.7k", (x_out[0], l2[1] + 11.43))
sch.junction((x_out[0], l2[1]))
gnd(sch.pin("R3", 2))
fb = sch.pin("U2", 5)
sch.wire(sch.pin("R2", 2), (x_out[0] - 5.08, l2[1] + 7.62), (x_out[0] - 5.08, fb[1] + 2.54),
         (fb[0] + 5.08, fb[1] + 2.54), (fb[0] + 5.08, fb[1]), fb)
sch.junction(sch.pin("R2", 2))
sch.nc(sch.pin("U2", 4))
for i, x in enumerate(x_out[1:5]):
    C(f"C{6 + i}", "22µF", (x, l2[1] + 3.81), fp=C1210,
      ref_at=(x + 1.27, l2[1] + 2.54), val_at=(x + 1.27, l2[1] + 5.08))
    sch.junction((x, l2[1]))
    gnd((x, l2[1] + 7.62))
sch.flag((x_out[5], l2[1]))
sch.junction((x_out[5], l2[1]))
sch.text("VOUT = 1.0 V x (1 + 100k/23.7k) = 5.22 V.  EN on at 1.231 V x 118/18 = 8.07 V, off at 7.41 V.\n"
         "Capacitors X7R (C1-C2 1210 50 V, C6-C9 1210 10 V). Hot loop: C3 and C1 tight against VIN/PGND.",
         (25.4, 162.56))

# ------------------------------------------------------------ mounting holes, notes
block("8. Mechanical", 201.93, 116.84, 284.48, 137.16)
for i in range(4):
    x = 207.01 + 20.32 * i
    sch.add(f"H{i + 1}", "Mechanical:MountingHole", "M2", (x, 127.0),
            footprint="MountingHole:MountingHole_2.2mm_M2", in_bom=False, ref_at=(x + 2.54, 126.37), val_at=(x + 2.54, 128.91))
sch.text("Board: 64 x 50 mm, 2 layers, 2 oz (70 µm) copper, 1.6 mm FR-4.\n"
         "Power copper on both layers, stitched by vias.\nSee pm19.kicad_pcb.", (203.2, 147.32))

OUT.mkdir(exist_ok=True)
sch.save(OUT / "pm19.kicad_sch")
print("wrote", OUT / "pm19.kicad_sch", len(sch.parts), "symbols")
