"""Lab 28.7: three RD-2s, one router, one web ground station, and a system-ID clash.

    RD-2 #1 (sysid 1) --\\
    RD-2 #2 (sysid 2) ---+-- router.py --> webgcs/server.py --> headless Chromium
    RD-2 #3 (sysid 3) --/

Three ArduCopter SITL instances start 160 m apart in a row (-I 0, 1, 2 move
their ports apart; --sysid gives each its MAV_SYSID). The lab selects each drone
on the page, arms it, takes off and starts its survey, takes the fleet
screenshot (Figure 28.11) and waits until all three have landed. Then a fourth
drone is switched on with system ID 2, a copy of #2's, 600 m away: the lab
records what the ground station makes of two drones with one name.

    tools/sitl/venv/bin/python labs/ch28/fleet_lab.py          # about 4 min
"""
import json
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("MAVLINK20", "1")
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "webgcs"))
import router as R                  # noqa: E402
import sim28                        # noqa: E402
import webgcs_lab as W              # noqa: E402
from browser import Browser         # noqa: E402

RES = HERE / "results"
N = 3
SPACING = 160.0                     # m east between the drones' homes
DRONE_PORT = 14760                  # 14760, 14761, 14762 (and 14763 for the clash)


def home(n_east, n_north=0.0):
    lat, lon = sim28.S25.offset(n_north, n_east)
    return (lat, lon, sim28.HOME[2])


def load():
    return float(open("/proc/loadavg").read().split()[0])


def main():
    RES.mkdir(exist_ok=True)
    stats = sim28.RUN / "fleet_stats.json"
    stats.unlink(missing_ok=True)
    eps = [R.Endpoint(f"rd2-{i + 1}", DRONE_PORT + i) for i in range(N + 1)]
    eps.append(R.Endpoint("gcs", peer=("127.0.0.1", W.MAV_PORT)))
    box = R.Router(eps).start()
    poslog = sim28.RUN / "fleet_positions.txt"
    server = W.start_server(stats, 10, ("--poslog", str(poslog)))
    drones = [sim28.ap_start(instance=i, sysid=i + 1, port=DRONE_PORT + i, speedup=2,
                             home=home(i * SPACING)) for i in range(N)]
    br, clash, out, loads = None, None, dict(steps=[]), []
    t0 = time.time()

    def step(what, ok):
        out["steps"].append((round(time.time() - t0, 1), what, ok))
        print(f"{time.time() - t0:6.1f} s  {what}: {ok}", flush=True)

    def vehicles():
        return W.read(stats).get("vehicles", {})
    try:
        time.sleep(2)
        br = Browser(sim28.RUN / "chrome-profile")
        br.open(f"http://127.0.0.1:{W.HTTP_PORT}/?token={W.TOKEN}")
        t_end = time.time() + 90
        while time.time() < t_end and len([v for v in vehicles().values()
                                           if v["lat"] is not None]) < N:
            time.sleep(1)
        step("all three on the page", len(vehicles()) >= N)
        for i in range(1, N + 1):
            br.js(f"selected = '{i}'")
            br.click("Guided")
            time.sleep(1)
            for _ in range(30):
                br.click("Arm")
                time.sleep(3)
                if vehicles().get(str(i), {}).get("armed"):
                    break
            br.click("Take off 30 m")
            step(f"#{i} armed and taking off", vehicles().get(str(i), {}).get("armed"))
        t_end = time.time() + 60
        while time.time() < t_end and not all(v["alt"] > 25 for v in vehicles().values()):
            time.sleep(1)
        for i in range(1, N + 1):
            br.js(f"selected = '{i}'")
            br.click("Upload survey")
            time.sleep(1.5)
            br.click("Auto")
            time.sleep(0.5)
        step("three surveys started", all(v["mode"] == "AUTO" for v in vehicles().values()))
        t_end = time.time() + 240
        while time.time() < t_end and not all(v["wp"] >= 6 for v in vehicles().values()):
            loads.append(load())
            time.sleep(1)
        br.js("selected = '2'")
        time.sleep(1)
        br.screenshot(RES / "fleet.png")
        out["at_screenshot"] = vehicles()
        t_end = time.time() + 300
        while time.time() < t_end and not all(not v["armed"] and v["alt"] < 1
                                              for v in vehicles().values()):
            loads.append(load())
            time.sleep(1)
        step("all landed", all(not v["armed"] for v in vehicles().values()))
        out["landed"] = vehicles()

        # ------------------------------------------------ the clash: a second "system 2"
        before = vehicles()["2"]
        t_clash = time.time()
        # the newcomer streams its position by itself (MAV1_ stream rates), as a drone
        # set up for another ground station would
        clash = sim28.ap_start(instance=N, sysid=2, port=DRONE_PORT + N, speedup=2,
                               home=home(SPACING, 600.0),
                               params=dict(MAV1_POSITION=4, MAV1_EXT_STAT=1, MAV1_EXTRA1=4))
        samples, t_end = [], time.time() + 50
        while time.time() < t_end:
            v = vehicles().get("2", {})
            samples.append((round(time.time() - t0, 1), v.get("lat"), v.get("lon"),
                            v.get("rx"), v.get("gaps"), v.get("mode")))
            time.sleep(0.5)
        # one click on "Guided" for system 2: where does the command go?
        c0 = {ep.name: dict(ep.tx_names) for ep in box.eps}
        a0 = {ep.name: dict(ep.rx_names) for ep in box.eps}
        br.js("selected = '2'")
        br.click("Guided")
        time.sleep(4)
        cmd_to = {ep.name: ep.tx_names.get("COMMAND_LONG", 0) -
                  c0[ep.name].get("COMMAND_LONG", 0) for ep in box.eps}
        ack_from = {ep.name: ep.rx_names.get("COMMAND_ACK", 0) -
                    a0[ep.name].get("COMMAND_ACK", 0) for ep in box.eps}
        br.screenshot(RES / "fleet_clash.png")
        # every position report the ground station received for "system 2"
        fixes = []
        for line in poslog.read_text().splitlines():
            t, sid, la, lo = line.split()
            if sid == "2" and t_clash <= float(t) <= t_clash + 50:
                fixes.append((round(float(t) - t_clash, 3),
                              round((int(la) / 1e7 - sim28.HOME[0]) * 111320.0, 1)))
        north = [n for _, n in fixes]
        jumps = sum(1 for a, b in zip(north, north[1:]) if abs(a - b) > 100)
        far = [t for t, n in fixes if n > 300]
        out["clash_fixes"] = dict(n=len(fixes), far=len(far), jumps=jumps,
                                  first_far=far[0] if far else None, fixes=fixes)
        modes = sorted({s[5] for s in samples if s[5]})
        after = vehicles()["2"]
        out["clash"] = dict(samples=samples, jumps=jumps, modes=modes,
                            rx=after["rx"] - before["rx"], gaps=after["gaps"] - before["gaps"],
                            north_min=round(min(north), 1), north_max=round(max(north), 1),
                            guided_command_to=cmd_to, acks_from=ack_from)
        step(f"clash: {len(fixes)} positions for system 2 in 50 s, {len(far)} of them "
             f"600 m away; the map jumped {jumps} times; Guided went to {cmd_to}, "
             f"acks from {ack_from}", jumps > 0)
    finally:
        if br is not None:
            br.close()
        for p in drones + [clash]:
            sim28.stop(p)
        sim28.stop(server)
        box.stop()
    out["router"] = {ep.name: dict(rx=ep.rx, tx=ep.tx, rx_bytes=ep.rx_bytes,
                                   tx_bytes=ep.tx_bytes,
                                   tx_top=sorted(ep.tx_names.items(), key=lambda kv: -kv[1])[:8])
                     for ep in box.eps}
    # what one drone was sent: its own traffic from the GCS, or the others' telemetry?
    own = sum(eps[-1].rx_names.values())
    out["drone1_fed"] = dict(total=eps[0].tx, from_gcs_at_most=own)
    out["load"] = dict(mean=round(sum(loads) / max(1, len(loads)), 2),
                       max=max(loads) if loads else None)
    s = W.read(stats)
    out["ws"] = dict(bytes=s.get("ws_bytes"), msgs=s.get("ws_msgs"))
    out["wall_s"] = round(time.time() - t0, 1)
    (RES / "fleet.json").write_text(json.dumps(out, indent=1))
    print(json.dumps({k: out[k] for k in ("load", "ws", "wall_s")}),
          json.dumps({k: v for k, v in out["clash"].items() if k != "samples"}))


if __name__ == "__main__":
    main()
