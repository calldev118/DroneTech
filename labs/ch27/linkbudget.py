"""Lab 27.1: link budgets for RD-2's radio links (free space).

    tools/venv/bin/python labs/ch27/linkbudget.py

Writes results/linkbudget.json. Every ASSUMED number is marked; change it and run again.
Receiver sensitivities: ExpressLRS 4.1.0 src/src/common.cpp (SX1280 table),
Semtech SX1276 datasheet Rev. 4 (RFS_L125_HF), and kTB + NF + SNR where no table exists.
"""
import json
import math
from pathlib import Path

import rf

HERE = Path(__file__).resolve().parent
RES = HERE / "results"
NEED_MARGIN = 10.0          # dB fade margin RD-2 asks of every link (R157)
D_REQ = 1000.0              # R7: links >= 1 km line of sight

# ExpressLRS 4.1.0, SX1280: (name, packet rate Hz, sensitivity dBm, time on air us)
ELRS_2G4 = [("F1000", 1000, -104, 389), ("500Hz", 500, -105, 1507),
            ("333 Full", 333, -105, 2374), ("250Hz", 250, -108, 3300),
            ("150Hz", 150, -112, 5871), ("100 Full", 100, -112, 7605),
            ("50Hz", 50, -115, 10798)]

VIDEO_LOSSES = [("TX cable and connector (ASSUMED)", 1.0),
                ("RX cable and connector (ASSUMED)", 1.0),
                ("Axial-ratio mismatch, CP to CP (ASSUMED)", 1.0),
                ("Frame and gimbal (ASSUMED)", 3.0),
                ("Ground antenna pointing error (ASSUMED)", 1.5)]

LINKS = {
    "rc": dict(
        name="RC uplink: ExpressLRS 2.4 GHz, 250 Hz (handset to RD-2)",
        f=2.44e9, tx=20.0, g_tx=2.0, g_rx=2.0, sens=-108.0,
        losses=[("TX cable and connector (ASSUMED)", 0.5),
                ("RX cable and connector (ASSUMED)", 0.5),
                ("Polarisation, tilted dipoles (ASSUMED)", 3.0),
                ("Pilot's body (ASSUMED)", 3.0),
                ("Frame and arms (ASSUMED)", 3.0)]),
    "video_v1": dict(
        name="Video + MAVLink downlink, first try: 5.8 GHz, 200 mW, 20 MHz, 8 dBi patch",
        f=5.8e9, tx=23.0, g_tx=2.0, g_rx=8.0,
        sens=rf.sensitivity_dbm(20e6, 6.0, 10.0),       # NF 6, SNR 10 dB: ASSUMED
        losses=VIDEO_LOSSES),
    "video": dict(
        name="Video + MAVLink downlink, final: 5.8 GHz, 500 mW, 10 MHz, 11 dBi helix",
        f=5.8e9, tx=27.0, g_tx=2.0, g_rx=11.0,
        sens=rf.sensitivity_dbm(10e6, 6.0, 10.0),
        losses=VIDEO_LOSSES),
    "lora866": dict(
        name="Telemetry option: 866 MHz LoRa SF7, 125 kHz (GSR 853 Table II)",
        f=866e6, tx=25.0, g_tx=2.15, g_rx=2.15, sens=-123.0,
        losses=[("TX cable and connector (ASSUMED)", 0.5),
                ("RX cable and connector (ASSUMED)", 0.5),
                ("Polarisation, tilted dipoles (ASSUMED)", 3.0),
                ("Pilot's body (ASSUMED)", 3.0),
                ("Frame and arms (ASSUMED)", 3.0)]),
}


def free_space_range(link, margin):
    """Distance at which free-space margin falls to `margin`."""
    prx_1m = link["tx"] + link["g_tx"] + link["g_rx"] - sum(v for _, v in link["losses"])
    allowed = prx_1m - link["sens"] - margin
    return rf.range_for_loss(allowed, link["f"])


def main():
    RES.mkdir(exist_ok=True)
    out = {"need_margin": NEED_MARGIN, "links": {}, "elrs_rates": []}
    for key, L in LINKS.items():
        prx, m, rows = rf.link_budget(L["tx"], L["g_tx"], L["g_rx"], L["losses"],
                                      L["f"], D_REQ, L["sens"])
        rng = free_space_range(L, NEED_MARGIN)
        eirp = L["tx"] + L["g_tx"] - sum(v for n, v in L["losses"] if n.startswith("TX"))
        out["links"][key] = dict(name=L["name"], rows=rows, prx=prx, sens=L["sens"],
                                 margin=m, range_10db=rng, eirp=eirp,
                                 erp=eirp - 2.15, f=L["f"])
        print(f"\n{L['name']}")
        for n, v in rows:
            print(f"  {n:44s} {v:+8.1f} dB")
        print(f"  {'Received power':44s} {prx:8.1f} dBm")
        print(f"  {'Receiver sensitivity':44s} {L['sens']:8.1f} dBm")
        print(f"  {'Margin at 1 km':44s} {m:8.1f} dB")
        print(f"  {'EIRP / ERP':44s} {eirp:8.1f} / {eirp - 2.15:.1f} dBm")
        print(f"  free-space range with {NEED_MARGIN:.0f} dB margin: {rng / 1000:.1f} km")

    rc = LINKS["rc"]
    print("\nExpressLRS 2.4 GHz rates (free space, same antennas and losses)")
    print("  rate      sens   ToA us   margin@1km  range@10dB 100 mW  25 mW")
    for name, hz, sens, toa in ELRS_2G4:
        L = dict(rc, sens=sens)
        prx, m, _ = rf.link_budget(L["tx"], L["g_tx"], L["g_rx"], L["losses"],
                                   L["f"], D_REQ, sens)
        r100 = free_space_range(L, NEED_MARGIN)
        r25 = free_space_range(dict(L, tx=14.0), NEED_MARGIN)
        out["elrs_rates"].append(dict(name=name, hz=hz, sens=sens, toa_us=toa,
                                      margin_1km=m, range_100mw=r100, range_25mw=r25))
        print(f"  {name:9s} {sens:5d} {toa:7d} {m:10.1f} {r100 / 1000:12.1f} km"
              f" {r25 / 1000:6.1f} km")

    # the noise behind the sensitivities
    bw = 812.5e3
    floor = rf.noise_floor_dbm(bw)
    out["elrs_floor"] = dict(bw=bw, ktb=floor, sf6_snr=-5.0,
                             implied_nf=-108.0 - floor + 5.0)
    print(f"\nkTB in 812.5 kHz: {floor:.1f} dBm; ELRS 250 Hz at -108 dBm with SF6's -5 dB"
          f" SNR implies NF + losses = {-108.0 - floor + 5.0:.1f} dB")
    (RES / "linkbudget.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    main()
