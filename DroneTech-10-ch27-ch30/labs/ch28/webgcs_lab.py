"""Lab 28.6: fly RD-2 from the web ground station, by clicking its buttons.

    ArduCopter SITL --UDP--> webgcs/server.py --WebSocket--> headless Chromium

The lab plays the operator: it opens the page, presses Guided, Arm, Take off,
Upload survey and Auto, waits for RD-2 to fly its lanes, takes the screenshot
of Figure 28.9 halfway through, and lets RTL bring it home. It records what the
server and the page measured: commands and their results, WebSocket traffic,
the delay from the server to the screen, and the link quality the page shows.

    tools/sitl/venv/bin/python labs/ch28/webgcs_lab.py           # about 3 min
    tools/sitl/venv/bin/python labs/ch28/webgcs_lab.py 1         # the first version:
                     the whole track in every message (results/webgcs_v1.json)
"""
import json
import os
import subprocess
import sys
import time
from pathlib import Path

os.environ.setdefault("MAVLINK20", "1")
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / "webgcs"))
import sim28                        # noqa: E402
from browser import Browser         # noqa: E402

RES = HERE / "results"
MAV_PORT, HTTP_PORT, TOKEN = 14750, 8780, "rd2-lab-token"
SPEEDUP = 2


def start_server(stats, full_every, extra=()):
    py = sys.executable
    return subprocess.Popen(
        ["nice", "-n", "10", py, str(HERE / "webgcs" / "server.py"), "--mav", str(MAV_PORT),
         "--http", str(HTTP_PORT), "--token", TOKEN, "--stats", str(stats),
         "--full-every", str(full_every), *extra],
        stdout=subprocess.DEVNULL, stderr=open(sim28.RUN / "server.err", "w"),
        start_new_session=True)


def read(stats):
    try:
        return json.loads(Path(stats).read_text())
    except (OSError, ValueError):
        return {}


def wait(stats, cond, timeout, every=1.0):
    t_end = time.time() + timeout
    while time.time() < t_end:
        s = read(stats)
        v = s.get("vehicles", {}).get("1")
        if v and cond(v, s):
            return v
        time.sleep(every)
    return None


def main(full_every=10):
    RES.mkdir(exist_ok=True)
    tag = "" if full_every == 10 else "_v1"
    sim28.RUN.mkdir(parents=True, exist_ok=True)
    stats = sim28.RUN / "webgcs_stats.json"
    stats.unlink(missing_ok=True)
    server = start_server(stats, full_every)
    drone = sim28.ap_start(port=MAV_PORT, speedup=SPEEDUP)
    br = None
    out = dict(steps=[])
    t0 = time.time()

    def step(what, ok):
        out["steps"].append((round(time.time() - t0, 1), what, ok))
        print(f"{time.time() - t0:6.1f} s  {what}: {ok}", flush=True)
    try:
        time.sleep(2)
        br = Browser(sim28.RUN / "chrome-profile")
        br.open(f"http://127.0.0.1:{HTTP_PORT}/?token={TOKEN}")
        step("page open, drone seen", wait(stats, lambda v, s: v["lat"] is not None, 90)
             is not None)
        br.screenshot(RES / f"webgcs_start{tag}.png")
        br.click("Guided")
        step("Guided", wait(stats, lambda v, s: v["mode"] == "GUIDED", 20) is not None)
        armed = False
        for _ in range(30):                            # wait for GPS and EKF, as a pilot does
            br.click("Arm")
            time.sleep(3)
            if any("arm system 1: ACCEPTED" in e[1] for e in read(stats).get("events", [])):
                armed = True
                break
        step("Arm", armed)
        br.click("Take off 30 m")
        step("climbed to 25 m", wait(stats, lambda v, s: v["alt"] > 25, 60) is not None)
        br.click("Upload survey")
        step("survey uploaded", wait(stats, lambda v, s: any(
            "upload system 1: MAV_MISSION_ACCEPTED" in e[1] for e in s.get("events", [])),
            20) is not None)
        br.click("Auto")
        step("Auto", wait(stats, lambda v, s: v["mode"] == "AUTO", 20) is not None)
        # the screenshot: on the third lane, flying north at a steady speed
        north = lambda v: (v["lat"] - sim28.HOME[0]) * 111320.0              # noqa: E731
        step("third lane, 70 m north", wait(
            stats, lambda v, s: v["wp"] >= 7 and north(v) > 70, 240, every=0.2) is not None)
        br.screenshot(RES / f"webgcs{tag}.png")
        out["shown_at_screenshot"] = br.js("document.getElementById('status').innerText")
        # the last item is RTL: ArduPilot flies it inside Auto, lands and disarms
        step("landed and disarmed", wait(stats, lambda v, s: not v["armed"] and v["alt"] < 1.0,
                                         300) is not None)
        br.screenshot(RES / f"webgcs_end{tag}.png")
    finally:
        if br is not None:
            br.close()
        sim28.stop(drone)
        sim28.stop(server)
    s = read(stats)
    def pct(xs):
        xs = sorted(xs)
        return dict(n=len(xs), median=round(1000 * xs[len(xs) // 2], 1),
                    p95=round(1000 * xs[int(0.95 * len(xs))], 1),
                    max=round(1000 * xs[-1], 1)) if xs else None
    out["latency_ms"] = pct(s.get("latency", []))        # server -> screen
    out["age_ms"] = pct(s.get("age", []))                # attitude arrival -> screen
    out["ws"] = dict(bytes=s.get("ws_bytes"), msgs=s.get("ws_msgs"))
    out["vehicle"] = s.get("vehicles", {}).get("1")
    out["events"] = s.get("events")
    out["wall_s"] = round(time.time() - t0, 1)
    out["full_every"] = full_every
    (RES / f"webgcs{tag}.json").write_text(json.dumps(out, indent=1))
    print(json.dumps({k: out[k] for k in ("latency_ms", "age_ms", "ws", "vehicle", "wall_s")}))


if __name__ == "__main__":
    main(int(sys.argv[1]) if len(sys.argv) > 1 else 10)
