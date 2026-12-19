"""Lab 28.4: RD-2's survey flown with MAVSDK (mavsdk 4.5, the native binding).

    PX4 v1.18 SIH  <-UDP->  router.py  <-UDP->  this program (MAVSDK)

The router sits in the middle only to count what MAVSDK puts on the wire: its
system and component IDs, and every message type it sends. Then the same
mission plan goes to ArduCopter 4.7.3 SITL, directly, to see how much of
MAVSDK works there.

    tools/sitl/venv/bin/python labs/ch28/mavsdk_lab.py [px4] [ap]     # about 5 min
"""
import asyncio
import json
import os
import sys
import time
from pathlib import Path

os.environ.setdefault("MAVLINK20", "1")
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import router as R                # noqa: E402
import sim28                      # noqa: E402

from mavsdk.asyncio import ComponentType, Configuration, Mavsdk           # noqa: E402
from mavsdk.asyncio.plugins.action import ActionAsync, ActionError        # noqa: E402
from mavsdk.asyncio.plugins.mission import (MissionAsync, MissionItem,    # noqa: E402
                                            MissionPlan)
from mavsdk.asyncio.plugins.mission_raw import MissionRawAsync            # noqa: E402
from mavsdk.asyncio.plugins.telemetry import TelemetryAsync               # noqa: E402

RES = HERE / "results"
# real time: MAVSDK sends its HEARTBEAT once a second of wall time; at 4x, PX4 saw
# one every 4 s of its time and refused to arm ("No connection to the GCS")
SPEEDUP = 1


def survey_plan():
    """RD-2's lanes as a MAVSDK MissionPlan (no home, no take-off: PX4 adds them)."""
    items = []
    for cmd, lat, lon, alt in sim28.survey()[2:-1]:          # the waypoints only
        items.append(MissionItem(latitude_deg=lat, longitude_deg=lon,
                                 relative_altitude_m=alt, speed_m_s=8.0,
                                 is_fly_through=True, acceptance_radius_m=2.0))
    return MissionPlan(items)


async def fly(url, log, takeoff=True):
    """Connect, check health, upload, fly, come home. The whole job, about 30 lines."""
    cfg = Configuration.create_with_component_type(ComponentType.GROUND_STATION)
    t0 = time.time()
    async with Mavsdk(cfg) as mavsdk:
        await mavsdk.add_any_connection(url)
        drone = await mavsdk.first_autopilot(timeout_s=30.0)
        log["connected_s"] = round(time.time() - t0, 2)
        log["mavsdk_version"] = await mavsdk.version()
        tel, mission, action = TelemetryAsync(drone), MissionAsync(drone), ActionAsync(drone)
        async for ok in tel.subscribe_health_all_ok():       # GPS, home, sensors
            if ok:
                break
        log["healthy_s"] = round(time.time() - t0, 2)
        t1 = time.time()
        await mission.set_return_to_launch_after_mission(True)
        await mission.upload_mission(survey_plan())
        log["upload_s"] = round(time.time() - t1, 3)
        try:
            back = await mission.download_mission()
            log["downloaded_items"] = len(back.mission_items)
        except Exception as e:                               # noqa: BLE001
            log["download_error"] = repr(e)
            raw = await MissionRawAsync(drone).download_mission()   # the plain items
            log["raw_items"] = [(r.seq, r.frame, r.command, r.x, r.y, round(r.z, 1))
                                for r in raw]
        if not takeoff:
            return
        for tries in range(1, 21):                           # PX4's own pre-arm checks can
            try:                                             # still say no for a second or
                await action.arm()                           # two after "healthy"
                break
            except ActionError:
                if tries == 20:
                    raise
                await asyncio.sleep(1.0)
        log["arm_tries"] = tries
        await mission.start_mission()
        log["track"] = []
        done = asyncio.Event()

        async def watch_progress():
            async for p in mission.subscribe_mission_progress():
                log.setdefault("progress", []).append((round(time.time() - t0, 1),
                                                       p.current, p.total))
                if p.current == p.total:
                    done.set()
                    return
        task = asyncio.create_task(watch_progress())
        async for pos in tel.subscribe_position():           # record the track
            log["track"].append((round(time.time() - t0, 2), pos.latitude_deg,
                                 pos.longitude_deg, round(pos.relative_altitude_m, 2)))
            if done.is_set() and not await tel.in_air():
                break
            if time.time() - t0 > 600:
                log["timeout"] = True
                break
            await asyncio.sleep(0.5 / SPEEDUP)
        task.cancel()
        log["flight_s_sim"] = round((time.time() - t1) * SPEEDUP, 1)
        log["final_mode"] = str(await tel.flight_mode())


def px4_run():
    out = {}
    eps = [R.Endpoint("px4", 14540), R.Endpoint("app", peer=("127.0.0.1", 14740))]
    box = R.Router(eps).start()
    proc, shell = sim28.px4_start(speedup=SPEEDUP)
    try:
        time.sleep(4)
        sim28.px4_configure(shell)
        log = {}
        try:
            asyncio.run(fly("udpin://127.0.0.1:14740", log))
        except Exception as e:                               # noqa: BLE001
            log["error"] = repr(e)
        out["log"] = log
        out["app_ids"] = sorted(f"{s}/{c}" for s, c in eps[1].seen)
        out["app_sent"] = dict(sorted(eps[0].tx_names.items(), key=lambda kv: -kv[1]))
        out["app_frames"], out["app_bytes"] = eps[0].tx, eps[0].tx_bytes
        out["px4_frames"] = eps[1].tx
    finally:
        shell("shutdown")
        time.sleep(1)
        sim28.stop(proc)
        box.stop()
    return out


def ap_run():
    proc = sim28.ap_start(port=14741, speedup=1)
    log = {}
    try:
        time.sleep(3)
        try:
            asyncio.run(asyncio.wait_for(fly("udpin://127.0.0.1:14741", log, takeoff=False),
                                         timeout=150))
        except Exception as e:                               # noqa: BLE001
            log["error"] = repr(e)
    finally:
        sim28.stop(proc)
    return log


def main(which):
    RES.mkdir(exist_ok=True)
    f = RES / "mavsdk.json"
    out = json.loads(f.read_text()) if f.exists() else {}
    if "px4" in which:
        out["px4"] = px4_run()
        p = out["px4"]
        print("PX4:", {k: v for k, v in p["log"].items() if k not in ("track", "progress")},
              "ids", p["app_ids"], "frames", p["app_frames"])
        print("  MAVSDK sent:", p["app_sent"])
    if "ap" in which:
        out["ardupilot"] = ap_run()
        print("ArduPilot:", out["ardupilot"])
    f.write_text(json.dumps(out, indent=1, default=str))


if __name__ == "__main__":
    main(sys.argv[1:] or ["px4", "ap"])
