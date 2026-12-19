"""Section 27.12: check the chapter's code and numbers against the sources and each other.

    tools/venv/bin/python labs/ch27/check_tools.py      # seconds (needs the labs run once)

 1  free-space loss and kTB by the textbook shortcuts = rf.py
 2  the rate tables in the labs = the source excerpts (ExpressLRS 4.1.0, SiK, Betaflight)
 3  the Gazette limits used in the text = the Gazette excerpts (G.S.R. 45(E), 853(E))
 4  NEC's dipole = the textbook half-wave dipole (73 ohm, 2.15 dBi, the same pattern)
 5  NEC's helices: right- and left-handed, circular on axis; RHCP to LHCP loses > 20 dB
 6  the LoRa simulation = the closed form, and within 1 dB of Semtech's table at SER 1e-3
 7  link budgets: R7 met by RC and final video links with 10 dB; the first video try fails
 8  two rays far away fall as 40 dB per decade and meet h1^2 h2^2 / d^4
 9  no 865-868 MHz option within its duty cycle carries R95's telemetry; mLRS 2.4 GHz, 5.8 GHz
    IP do; 27 of 40 analog video channels sit inside 5,725-5,875 MHz
10  one-value kill at p = 1e-5: simulation = 50 x 3,600 x 1e-5 per hour; 10-in-a-row and
    CRC-8 stop all of them; MAVLink signing rejects tamper, replay, wrong key, unsigned
11  range test: the log-distance fit over-reaches; the worst-point reading keeps R7
"""
import hashlib
import json
import math
import re
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import rf  # noqa: E402
import linkbudget  # noqa: E402
import telemetry  # noqa: E402

RES = HERE / "results"
SRC = HERE / "sources"
ok_all = []


def check(name, cond, detail=""):
    ok_all.append(bool(cond))
    print(f"{'PASS' if cond else 'FAIL'}  {name}  {detail}")


def load(name):
    f = RES / name
    return json.loads(f.read_text()) if f.exists() else None


# 1 -------------------------------------------------------------------------------------
fs = float(rf.fspl_db(1000, 2.44e9))
short = 32.44 + 20 * math.log10(2440) + 20 * math.log10(1.0)
ktb = rf.noise_floor_dbm(1.0)
check("1 FSPL 1 km 2.44 GHz and kTB", abs(fs - short) < 0.01 and abs(ktb + 174) < 0.1,
      f"{fs:.2f} vs 32.44 + 20 log 2440 = {short:.2f} dB; kTB {ktb:.2f} dBm/Hz")

# 2 -------------------------------------------------------------------------------------
elrs = (SRC / "expresslrs-4.1.0.txt").read_text()
sx128x = elrs.split("RADIO_SX128X")[1]
cfg = re.findall(r"\{(\d+), RadioBandMod::Combined::\w+, (RATE_\w+),.*?(\d+), "
                 r"OTA\d_PACKET_SIZE", sx128x)
perf = {int(i): (int(s), int(t)) for i, s, t in
        re.findall(r"\{(\d+), (-\d+),\s+(\d+),", sx128x.split("ExpressLRS_AirRateRFperf")[1])}
want = {"F1000": "RATE_FLRC_2G4_1000HZ", "500Hz": "RATE_LORA_2G4_500HZ",
        "333 Full": "RATE_LORA_2G4_333HZ_8CH", "250Hz": "RATE_LORA_2G4_250HZ",
        "150Hz": "RATE_LORA_2G4_150HZ", "100 Full": "RATE_LORA_2G4_100HZ_8CH",
        "50Hz": "RATE_LORA_2G4_50HZ"}
idx = {name: int(i) for i, name, _ in cfg}
same = all(perf[idx[want[n]]] == (s, t) for n, _, s, t in linkbudget.ELRS_2G4)
sik = (SRC / "sik.txt").read_text()
sik_rates = [int(x) for x in re.search(r"air_data_rates\[NUM_DATA_RATES\] = \{\s*([^}]*)\}",
                                       sik)[1].replace(",", " ").split()]
bf = (SRC / "betaflight-vtx.txt").read_text()
bf_rows = {}
for m in re.finditer(r"\{ ([\d, ]+) \}, // ([\w ]+)", bf):
    key = {"Boscam A": "A", "Boscam B": "B", "Boscam E": "E", "FatShark": "F",
           "RaceBand": "R"}[m[2].strip()]
    bf_rows[key] = [int(x) for x in m[1].split(",")]
check("2 rate tables = sources", same and sik_rates == telemetry.SIK_RATES
      and bf_rows == telemetry.BF_BANDS,
      f"ELRS 7 rates (250 Hz {perf[idx['RATE_LORA_2G4_250HZ']]}), SiK {len(sik_rates)} air "
      f"rates, Betaflight {sum(len(v) for v in bf_rows.values())} channels")

# 3 -------------------------------------------------------------------------------------
gz = (SRC / "gazette.txt").read_text()
g45 = "1 W (30 dBm) in Spread" in gz and "4 W (36 dBm)" in gz
g853 = all(s in gz for s in (
    "25 mW e.r.p.", "500 mW e.r.p.", "2 W e.r.p.^", "≤ 2.5% otherwise",
    "Duty cycle ≤ 10% for network access", "≤ 2.8% otherwise",
    "≤ 200 kHz", "> 600 kHz ≤", "shall be type approved"))
duty = {t.split()[0]: d for t, _, d in telemetry.GSR853 if d}
same_duty = duty == {"I": 0.01, "II": 0.025, "III": 0.028}
check("3 Gazette limits", g45 and g853 and same_duty,
      "G.S.R. 45(E) 1 W / 4 W ERP; G.S.R. 853(E) 25 mW, 500 mW, 2 W e.r.p.;"
      " duty 1, 2.5, 2.8 %; Table II <= 200 kHz")

# 4 -------------------------------------------------------------------------------------
a = load("antennas.json")
if a:
    d = a["dipole"]
    th = np.radians(np.array(d["theta"]))
    m = (th > 0.2) & (th < math.pi - 0.2)
    dev = np.max(np.abs(np.array(d["gain"])[m] - rf.dipole_gain_dbi(th[m])))
    check("4 NEC dipole = textbook", abs(d["z"][0] - 73.1) < 3 and abs(d["gmax"] - 2.15) < 0.1
          and dev < 0.3, f"{d['length_mm']:.1f} mm, Z {d['z'][0]:.1f} ohm, {d['gmax']:.2f} dBi,"
          f" pattern within {dev:.2f} dB of cos(pi/2 cos t)/sin t")
else:
    check("4 NEC dipole", False, "run antennas.py")

# 5 -------------------------------------------------------------------------------------
if a:
    r, lft = a["helix"]["right"], a["helix"]["left"]
    loss = [p["loss_db"] for p in a["plf"] if p["case"].startswith("RHCP to LHCP")][0]
    g = a["helix"].get("ground", {})
    vb = load("linkbudget.json")
    rx = vb["links"]["video"]["rows"][4][1] if vb else 0       # receive antenna gain used
    check("5 helices", r["sense"] == "RIGHT" and lft["sense"] == "LEFT" and r["ar_db"] < 1
          and abs(r["gain"] - lft["gain"]) < 0.05 and loss > 20
          and abs(g.get("gain", 0) - rx) < 0.5,
          f"{r['gain']:.1f} dBi, AR {r['ar_db']:.2f} dB, Z {r['z'][0]:.0f} ohm; "
          f"cross-hand loss {loss:.1f} dB; ground helix {g.get('gain', 0):.1f} dBi"
          f" vs {rx:.0f} dBi in the video budget")
else:
    check("5 helices", False, "run antennas.py")

# 6 -------------------------------------------------------------------------------------
lo = load("lora.json")
if lo:
    fit = max(v["theory_fit_decades"] for v in lo["thresholds"].values())
    near = {sf: lo["thresholds"][str(sf)]["ser1e3"] - lo["thresholds"][str(sf)]["semtech"]
            for sf in (6, 7, 8)}
    check("6 LoRa = closed form ~ Semtech", fit < 0.1 and all(abs(v) < 1 for v in near.values()),
          f"within {fit:.2f} decades; SER 1e-3 minus table: "
          + ", ".join(f"SF{k} {v:+.1f}" for k, v in near.items()) + " dB")
else:
    check("6 LoRa", False, "run lora_sim.py")

# 7 -------------------------------------------------------------------------------------
lb = load("linkbudget.json")
if lb:
    L = lb["links"]
    check("7 link budgets vs R7", L["rc"]["margin"] >= 10 and L["video"]["margin"] >= 10
          and L["video_v1"]["margin"] < 10,
          f"RC {L['rc']['margin']:.1f} dB, video {L['video_v1']['margin']:.1f} -> "
          f"{L['video']['margin']:.1f} dB at 1 km; EIRP RC {L['rc']['eirp']:.1f} dBm")
else:
    check("7 link budgets", False, "run linkbudget.py")

# 8 -------------------------------------------------------------------------------------
dd = np.array([20e3, 200e3])
tr = rf.two_ray_loss_db(dd, 2.44e9, 1.5, 30.0)
slope = tr[1] - tr[0]
approx = 40 * math.log10(200e3) - 20 * math.log10(1.5 * 30.0)
check("8 two rays far away", abs(slope - 40) < 0.5 and abs(tr[1] - approx) < 0.5,
      f"{slope:.2f} dB per decade; at 200 km {tr[1]:.2f} vs 40 log d - 20 log h1h2 = {approx:.2f}")

# 9 -------------------------------------------------------------------------------------
t = load("telemetry.json")
if t:
    target = "R95 target (1/3 of 57,600 baud)"
    india = [o for o in t["options"] if "865-868" in o["name"]]
    good = [o["name"] for o in t["options"] if o["meets"]["all streams at 4 Hz"]]
    check("9 telemetry and video bands", india and not any(o["meets"][target] for o in india)
          and any("mLRS" in g for g in good) and any("IP link" in g for g in good)
          and t["vtx"]["centre_inside"] == 27,
          f"{len(india)} India 865-868 options all short of {t['need'][target]:.0f} B/s; "
          f"{t['vtx']['centre_inside']} of 40 channels inside")
else:
    check("9 telemetry", False, "run telemetry.py")

# 10 ------------------------------------------------------------------------------------
it, sec = load("integrity.json"), load("security.json")
if it and sec:
    r = [x for x in it["runs"] if x["p"] == 1e-5][0]
    expect = 1e-5 * it["rate"] * 3600
    others = all(x["ten"] == 0 and x["crc"] == 0 for x in it["runs"])
    res = dict(sec["mavlink"]["tests"])
    good = (res["genuine, signed"] == "accepted" and res["next genuine frame"] == "accepted"
            and all(res[k].startswith("rejected") for k in
                    ("changed, CRC recomputed", "genuine frame replayed",
                     "signed with the wrong key", "unsigned")))
    uid = list(hashlib.md5(b'-DMY_BINDING_PHRASE="rd2 survey team"').digest()[:6])
    check("10 integrity and security", abs(r["single_per_hour"] - expect) / expect < 0.3
          and others and good and sec["elrs"]["rd2 survey team"] == uid
          and sec["mavlink"]["len_signed"] - sec["mavlink"]["len_unsigned"] == 13,
          f"{r['single_per_hour']:.1f} kills/h vs {expect:.1f}; 10-in-a-row and CRC 0; "
          f"signing 4 attacks rejected")
else:
    check("10 integrity and security", False, "run integrity.py and security.py")

# 11 ------------------------------------------------------------------------------------
rt = load("rangetest.json")
if rt:
    check("11 range test", rt["d_full"] > 1.5 * rt["truth_full"] and rt["full_margin"] >= 10,
          f"fit n {rt['n']:.2f} says {rt['d_full'] / 1000:.1f} km, truth "
          f"{rt['truth_full'] / 1000:.1f} km; worst point -> {rt['full_margin']:.1f} dB")
else:
    check("11 range test", False, "run rangetest.py")

print(f"\nChecks {sum(ok_all)}/{len(ok_all)}")
sys.exit(0 if all(ok_all) else 1)
