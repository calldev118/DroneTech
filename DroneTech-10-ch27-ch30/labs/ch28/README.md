# Chapter 28 labs — MAVLink, MAVSDK and Ground Control Stations

This chapter takes MAVLink apart and puts RD-2's ground side together. The labs rebuild the
MAVLink 2 encoder from the XML (and check it byte for byte against pymavlink), run the
mission, parameter and command protocols against ArduCopter and PX4 in SITL over a radio
that loses frames, route MAVLink three ways, fly a survey with MAVSDK, write the survey as
QGroundControl and Mission Planner files, build a ground station that runs in a browser,
and fly three RD-2s from it at once, then give two of them the same system ID on purpose.
`check_tools.py` checks the numbers the text uses against the source excerpts in
`sources/` and against the labs themselves.

## What is where

| File | What it does |
|---|---|
| `mavgen_mini.py` | Lab 28.1: reads `ardupilotmega.xml` and its includes, orders each message's fields, works out CRC_EXTRA, encodes, truncates, signs and decodes frames, and checks all of it against pymavlink (301 messages, 6,020 frames). Worked examples: HEARTBEAT's CRC_EXTRA and the signed arm command. Writes `results/mavgen.json`. |
| `radio.py` | A simulated telemetry radio: a UDP relay between the drone and the ground station that loses a set fraction of frames each way, and keeps a trace of every frame (Lab 28.2's sequence diagram). |
| `gcs.py` | A small ground-station library on pymavlink: heartbeat, commands with retries and `confirmation`, message intervals, parameter download with re-requests, mission upload and download (stop and wait, 1.5 s, 5 retries, as mavlink.io), and `compare()` with the rules for what an autopilot may change in a read-back. `upload()` keeps waiting after an `INVALID_SEQUENCE` NACK (recoverable, as mavlink.io says; ArduPilot keeps the upload open) and records `final_sent`, because after the last item an error from ArduPilot may only mean that its final ACK was lost. `wire_opaque_id()` reads PX4's `opaque_id`, which pymavlink 2.4.50's dialect does not know. |
| `sim28.py` | Starts ArduCopter SITL (reusing Chapter 25's `sitl.py`; instance, system ID, port, home and speed-up as arguments) and PX4 SIH; RD-2's 11-item survey. |
| `micro_lab.py` | Lab 28.2: connect, commands (early arm, an unsupported command, 20 commands at 50 % uplink loss), message intervals, parameters at 0/5/20 % loss, missions at 0 % once and at 10 and 30 % five times each (which frames the radio drops depends on timing, so runs differ; each upload is 1 m higher than the last, and a loss-free read-back shows what the drone really stored), fence and rally, a bad frame part-way through an upload; the same missions on PX4, after a test that stops reading the socket for 1 s and counts the frames the kernel drops (`waiting`/`drops` from `/proc/net/udp`). Between steps the lab reads continuously with `link.idle()`; an earlier version slept instead, the receive buffer filled with PX4's ~430 frames/s and the kernel dropped PX4's first request (`trace_mission_px4_sleep.json`, kept as evidence). `ap` and/or `px4` as arguments, about 8 min for both. Writes `results/micro.json`, the 10 % traces `trace_mission_ap.json` / `_px4.json`, and the first failed upload's frames `trace_mission_ap_failed.json`. |
| `router.py` | A MAVLink router in about 150 lines: learns which systems are behind which UDP link and forwards by mavlink.io's routing rules, or everything to everyone (`mode="hub"`). |
| `hello_mavlink.py` | Section 28.3's first pymavlink program: waits for an autopilot's heartbeat, asks for `GLOBAL_POSITION_INT` at 2 Hz and prints it. `hello_mavlink.py udpin:127.0.0.1:14661 5` stops after 5 positions. |
| `router_lab.py` | Lab 28.3: a pilot GCS, an observer, RD-2 and a companion computer (1/191) behind our router, a hub and MAVProxy 1.8.75; who receives what. About 2 min. Writes `results/router.json`. |
| `mavsdk_lab.py` | Lab 28.4: MAVSDK-Python 4.5.0 connects, checks health, uploads an 8-item survey, flies it on PX4 SIH, and uploads the same plan to ArduCopter (read back with MissionRaw). About 5 min. Writes `results/mavsdk.json`. |
| `plans.py` | Lab 28.5: the survey as a QGroundControl `.plan` and as `QGC WPL 110` `.waypoints`; MAVProxy loads the `.waypoints` into SITL ("wp load") and the lab reads it back. About 1 min. Writes `results/plans.json`, `rd2_survey.plan`, `rd2_survey.waypoints`. |
| `webgcs/server.py` | Lab 28.6: our ground station's server: MAVLink on UDP 127.0.0.1:14750, a WebSocket and the page on 127.0.0.1:8780, a token, one state per drone, commands with retries, a 3 s heartbeat interlock. |
| `webgcs/static/` | The page: `index.html`, `style.css`, `app.js` (map and HUD on two canvases, fleet chips, buttons with confirmation). |
| `webgcs/browser.py` | Drives headless Chromium over the DevTools protocol: open, click a button by its text, run JavaScript, screenshot. |
| `webgcs_lab.py` | Lab 28.6: starts SITL, the server and the browser, flies the survey by clicking the page's buttons, takes the screenshots and measures the traffic and delays. About 3 min. `webgcs_lab.py 1` runs the first version, which sent everything five times a second (`results/webgcs_v1.json`). |
| `fleet_lab.py` | Lab 28.7: three ArduCopter SITLs (system IDs 1-3) through `router.py` to the web ground station; each is selected, armed and sent on its survey from the page; then a fourth drone with system ID 2. About 4 min. Writes `results/fleet.json`, `fleet.png`, `fleet_clash.png`. |
| `check_tools.py` | Section 28.8: 13 checks against the sources and each other. |
| `sources/` | Excerpts the checks read: ArduPilot 4.7.3 (`MissionItemProtocol`, `AP_Mission`, `GCS_Param.cpp`, `GCS.cpp`, `MAVLink_routing.h`), PX4 1.18.0 (`mavlink_mission.h`, `mavlink_mission.cpp`), pymavlink 2.4.50 and MAVProxy 1.8.75, and short quotations from the Flight Safety Foundation's article on the Nogales Predator B accident. |
| `results/` | What the programs write. The figures (`figures/src/ch28/make_ch28.py`) read these files. |

## Running

Run these from the book's folder, one at a time (each starts its own simulators). You need
`tools/sitl/venv` (pymavlink 2.4.50, MAVProxy 1.8.75, MAVSDK 4.5.0, websockets), ArduCopter
SITL and PX4 SIH built in Chapter 3 (linked into `tools/sitl` as Appendix I shows), and Chromium's headless shell in `tools/chromium`
for Labs 28.6 and 28.7 (or set `CHROME` to another Chrome or Chromium).

```bash
export PYTHONDONTWRITEBYTECODE=1
P=tools/sitl/venv/bin/python
$P labs/ch28/mavgen_mini.py            # Lab 28.1, a few seconds
$P labs/ch28/micro_lab.py ap px4       # Lab 28.2, about 8 min
$P labs/ch28/router_lab.py             # Lab 28.3, about 2 min
$P labs/ch28/mavsdk_lab.py             # Lab 28.4, about 5 min
$P labs/ch28/plans.py                  # Lab 28.5, about 1 min
$P labs/ch28/webgcs_lab.py             # Lab 28.6, about 3 min (and: webgcs_lab.py 1)
$P labs/ch28/fleet_lab.py              # Lab 28.7, about 4 min
$P labs/ch28/check_tools.py            # must print 13 of 13 checks pass
```

To use the web ground station yourself: start a SITL (for example with `sim28.ap_start()`
sending to port 14750), run `$P labs/ch28/webgcs/server.py`, and open the address it prints
(it contains the token) in a browser on the same computer.

Everything runs on 127.0.0.1 and nothing is transmitted. The simulators are started with
`nice` and stopped by their own process groups; four SITLs at once kept the load average under
1.2 on a 4-core machine.

## What is measured, what is assumed, what is simulated

* **From sources:** the MAVLink XML of pymavlink 2.4.50; the mission, parameter, command and
  routing rules of mavlink.io; ArduPilot 4.7.3's upload timeout (8 s), re-request time
  (1 s + slowdown), 15-byte mission items, 30 % parameter bandwidth, MAV_SYSID /
  MAV_GCS_SYSID defaults and 20 routes, item 0 kept for home, the `INVALID_SEQUENCE` NACK and
  the `ERROR` answer to an item outside an upload; PX4 1.18.0's 5 s and 250 ms mission timers,
  its CRC32 `opaque_id` and its repeated `ACCEPTED` for a duplicate last item; MAVProxy's forwarding and its `int()` conversion of coordinates; the
  QGroundControl plan-file layout from its developer guide; the Predator B story from the
  FSF's AeroSafety World, December 2007.
* **Measured in simulation:** everything in `results/`: times, counts, bytes, delays and
  screenshots, from ArduCopter 4.7.3 SITL and PX4 1.18.0 SIH on this computer. A simulated
  radio loses frames at random, independently each way; a real radio loses them in bursts.
* **ASSUMED:** the radio's loss model (independent, equal each way); the 57,600-baud link
  in the parameter-time worked example; the RD-2 fleet's ID plan (R164). The `.plan` file
  follows the developer guide's example but was not opened in QGroundControl here: open it
  once on your own computer.
