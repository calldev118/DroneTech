"""Lab 27.5: can a telemetry link carry RD-2's MAVLink, legally, in India?

    tools/venv/bin/python labs/ch27/telemetry.py

Demand: Chapter 17's SITL measurement (ArduCopter 4.7.3): 61 B/s with HEARTBEAT only,
3,404 B/s with every stream at 4 Hz; R95 keeps the downlink near a third of 57,600 baud.
Supply: air rates from SiK (radio_443x.c), ExpressLRS 4.1.0 (common.cpp), mLRS (README),
duty cycles from G.S.R. 853(E) of 10 December 2021. Also counts the 5.8 GHz video channels
inside 5.725-5.875 GHz (Betaflight's default table, vtx_table.c). Writes results/telemetry.json.
"""
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
RES = HERE / "results"

NEED = {"HEARTBEAT only": 61, "R95 target (1/3 of 57,600 baud)": 57600 / 10 / 3,
        "all streams at 4 Hz": 3404}

# G.S.R. 853(E), 865-868 MHz: (table, e.r.p. mW, duty cycle for a non-access-point device).
# Bandwidth rules too: Table II <= 200 kHz, Table III > 600 kHz and <= 1 MHz.
GSR853 = [("I  non-specific SRD", 25, 0.01), ("II tracking, data acquisition", 500, 0.025),
          ("III wideband data", 25, 0.028), ("IV RFID (4 channels)", 2000, None)]

SIK_RATES = [2, 4, 8, 16, 19, 24, 32, 48, 64, 96, 128, 192, 250]       # kbit/s
BF_BANDS = {"A": [5865, 5845, 5825, 5805, 5785, 5765, 5745, 5725],
            "B": [5733, 5752, 5771, 5790, 5809, 5828, 5847, 5866],
            "E": [5705, 5685, 5665, 5645, 5885, 5905, 5925, 5945],
            "F": [5740, 5760, 5780, 5800, 5820, 5840, 5860, 5880],
            "R": [5658, 5695, 5732, 5769, 5806, 5843, 5880, 5917]}


def lora_bitrate(sf, bw, cr_den):
    """Raw LoRa bit rate: SF bits per symbol, BW / 2**SF symbols per second, rate 4/cr_den."""
    return sf * bw / 2 ** sf * 4 / cr_den


def sik_one_way(air_kbps, ecc=False, overhead=0.25):
    """Rough one-way SiK throughput in bytes/s.

    SiK splits time between the two ends (TDM), so one direction gets about half the air
    time; overhead for preamble, sync, headers and the silence period is ASSUMED 25 %;
    ECC (Golay 23,12) sends 24 bits for every 12.
    """
    b = air_kbps * 1000 / 8 * 0.5 * (1 - overhead)
    return b / 2 if ecc else b


def main():
    RES.mkdir(exist_ok=True)
    out = {"need": NEED, "options": [], "vtx": {}}
    rows = []
    # 1. SiK-class at 64 kbit/s, unlimited (where the law allows) and under GSR 853 Table II
    full = sik_one_way(64)
    rows.append(("SiK 64 kbit/s, no duty-cycle limit", full))
    rows.append(("SiK 64 kbit/s, ECC on", sik_one_way(64, ecc=True)))
    # the duty cycle caps any radio: air bytes/s x duty (the bandwidth rule is not checked)
    for name, erp, duty in GSR853[:2]:
        rows.append((f"64 kbit/s at 865-868 MHz, Table {name.split()[0]} ({duty:.1%})",
                     64000 / 8 * duty))
    duty3 = GSR853[2][2]
    rows.append((f"SiK's fastest 250 kbit/s at 865-868 MHz, Table III ({duty3:.1%})",
                 250000 / 8 * duty3))
    out["air_rate_for_r95_table3"] = NEED["R95 target (1/3 of 57,600 baud)"] * 8 / duty3
    # 2. LoRa at 866 MHz, SF7 125 kHz CR 4/5: Table II (<= 200 kHz, 500 mW e.r.p., 2.5 %)
    rb = lora_bitrate(7, 125e3, 5)
    rows.append((f"LoRa SF7/125 kHz ({rb / 1000:.1f} kbit/s) at 865-868 MHz, Table II (2.5%)",
                 rb / 8 * 0.025))
    # 3. mLRS 2.4 GHz, 50 Hz mode, downlink (README)
    rows.append(("mLRS 2.4 GHz 50 Hz downlink (README)", 4100))
    # 4. ExpressLRS 250 Hz: telemetry ratio 1:64 (common.cpp) -> packets per second
    elrs_tlm = 250 / 64
    out["elrs_tlm_pps"] = elrs_tlm
    out["elrs_airtime"] = 3300 / 4000
    # 5. 5.8 GHz IP link, 10 MHz, QPSK 3/4 OFDM: 802.11a at half clock (ASSUMED 9 Mbit/s)
    rows.append(("5.8 GHz IP link, 10 MHz (ASSUMED 9 Mbit/s, 1 % for MAVLink)",
                 9e6 / 8 * 0.01))

    print("One-way capacity against RD-2's MAVLink demand (bytes per second):")
    for name, cap in rows:
        ok = {k: cap >= v for k, v in NEED.items()}
        out["options"].append(dict(name=name, bytes_s=cap, meets=ok))
        flags = " ".join("yes" if ok[k] else " no" for k in NEED)
        print(f"  {name:62s} {cap:9.0f}   {flags}")
    print("  demand: " + ", ".join(f"{k} {v:,.0f}" for k, v in NEED.items()))
    print(f"  R95 at Table III's 2.8 % needs {out['air_rate_for_r95_table3'] / 1000:.0f} kbit/s"
          " on the air")
    print(f"ExpressLRS 250 Hz: {elrs_tlm:.1f} telemetry packets/s down; the radio is on air"
          f" {out['elrs_airtime']:.1%} of each 4 ms packet slot")

    inside = {b: [f for f in ch if 5725 <= f <= 5875] for b, ch in BF_BANDS.items()}
    guard = {b: [f for f in ch if 5735 <= f <= 5865] for b, ch in BF_BANDS.items()}
    n_in = sum(len(v) for v in inside.values())
    n_guard = sum(len(v) for v in guard.values())
    out["vtx"] = dict(total=40, centre_inside=n_in, with_10mhz=n_guard,
                      inside={b: v for b, v in inside.items()},
                      raceband_out=[f for f in BF_BANDS["R"] if not 5725 <= f <= 5875])
    print(f"\n5.8 GHz video: {n_in} of 40 channel centres inside 5,725-5,875 MHz;"
          f" {n_guard} if the signal must stay 10 MHz inside the edges (ASSUMED width)")
    for b, v in inside.items():
        print(f"  band {b}: {len(v)} inside  {v}")
    (RES / "telemetry.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
