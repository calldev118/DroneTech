"""Section 28.8: check the chapter's code and numbers against the sources and each other.

    tools/sitl/venv/bin/python labs/ch28/check_tools.py      # seconds (needs the labs run once)

 1  mavgen_mini = pymavlink: field order, CRC_EXTRA, lengths, 6,020 frames byte for byte
 2  HEARTBEAT's CRC_EXTRA is 50 and COMMAND_LONG's 152, by our hash and by pymavlink
 3  the signed arm frame: 44 and 57 bytes; pymavlink accepts the signature with the key
    and rejects it with another key
 4  the timeouts, limits and defaults in the text = the source excerpts (ArduPilot 4.7.3,
    PX4 1.18.0, pymavlink 2.4.50, MAVProxy 1.8.75)
 5  parameter download: 37 bytes a value (lab: 50,866 B for 1,370); at 57,600 baud
    and the 30 % rule, at least 29 s
 6  stop-and-wait at 30 % loss: 0.51 per try fails, six in a row 1.8 %; items sent per
    upload in the lab: the mean of five within three standard errors of 12 / 0.7 (or 10 %)
 7  failures: early upload NO_SPACE; ArduPilot left with a mixture, PX4 kept its mission
 8  routing: the router kept "not for me" traffic away and dropped the unknown target;
    the hub showed everything; MAVProxy did not pass the command on to the companion
 9  MAVSDK: ids 245/190; 8 items became 17 on the wire; in ArduPilot item 0 became home,
    so the first survey point is missing and the other seven are there
10  plan files: MAVProxy loaded our .waypoints; the drone's copy = the file within 1e-7 deg
11  web GCS: the thin state is under a third of the first version per message, the median
    server-to-screen delay is under 5 ms, and the drone landed
12  fleet: three landed; the system-ID clash made the position jump and one Guided click
    reached both "system 2" drones; each drone was fed mostly the others' telemetry
13  the opening story's quotations are in the article (FSF, December 2007)
"""
import hashlib
import json
import os
import re
import sys
from pathlib import Path

os.environ.setdefault("MAVLINK20", "1")
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import mavgen_mini as MG                       # noqa: E402
from pymavlink.dialects.v20 import ardupilotmega as apm   # noqa: E402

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
g = load("mavgen.json")
c = g["check"]
check("1 mavgen_mini = pymavlink",
      c["order"] == c["crc_extra"] == c["lengths"] == c["messages"] == 301
      and c["frames_same"] == c["frames"] == c["decoded"] == 6020
      and c["signed_same"] == c["signed"] and not c["mismatches"],
      f"301 messages; {c['frames_same']:,} of {c['frames']:,} frames identical, "
      f"{c['signed_same']:,} signed")

# 2 -------------------------------------------------------------------------------------
hb = MG.heartbeat_example()
from pymavlink.dialects.v20 import common  # noqa: E402
msgs = {m.name: m for m in MG.parse(Path(common.__file__).with_name("common.xml")).values()}
cl = MG.crc_extra(msgs["COMMAND_LONG"])
check("2 CRC_EXTRA by hand = pymavlink",
      hb["crc_extra"] == apm.MAVLink_heartbeat_message.crc_extra == 50
      and cl == apm.MAVLink_command_long_message.crc_extra == 152,
      f"HEARTBEAT 0x{hb['crc16']:04X} -> {hb['crc_extra']}; COMMAND_LONG {cl}")

# 3 -------------------------------------------------------------------------------------
arm = MG.signed_arm_example()
frame = bytes.fromhex(arm["signed"].replace(" ", ""))
key = hashlib.sha256(b"RD-2 lab key").digest()


def parse_signed(k):
    m = apm.MAVLink(None, srcSystem=1, srcComponent=1)
    m.signing.secret_key = k
    m.signing.allow_unsigned_callback = lambda *a: False
    m.signing.timestamp = 0
    try:
        out = m.parse_buffer(frame)
        return bool(out) and out[0]._signed
    except Exception:
        return False


good, bad = parse_signed(key), parse_signed(hashlib.sha256(b"another key").digest())
check("3 signed arm frame", arm["plain_len"] == 10 + 32 + 2 == 44
      and arm["signed_len"] == 44 + 13 and good and not bad,
      f"{arm['plain_len']} B plain, {arm['signed_len']} B signed; right key {good}, "
      f"wrong key {bad}")

# 4 -------------------------------------------------------------------------------------
ap = (SRC / "ardupilot-4.7.3.txt").read_text()
px = (SRC / "px4-1.18.0.txt").read_text()
pm = (SRC / "pymavlink-mavproxy.txt").read_text()
facts = {
    "AP gives up an upload after 8 s": "upload_timeout_ms = 8000" in ap,
    "AP asks again after 1 s + slowdown": "1000U + link->get_stream_slowdown_ms()" in ap,
    "AP NO_SPACE above max_items": "MAV_MISSION_NO_SPACE" in ap and "truncate(packet)" in ap,
    "AP 15 bytes an item": re.search(r"AP_MISSION_EEPROM_COMMAND_SIZE\s+15\b", ap),
    "AP params 30 % (/3333 ms)": "use at most 30% of bandwidth" in ap and "/ 3333" in ap,
    "AP 5 params a call without flow control": "count > 5" in ap,
    "AP MAV_SYSID 1, MAV_GCS_SYSID 255": "MAV_SYSID_DEFAULT 1" in ap
    and "mav_gcs_sysid, 255" in ap,
    "AP 20 routes": "MAVLINK_MAX_ROUTES 20" in ap,
    "PX4 5 s and 250 ms": "= 5000000;" in px and "= 250000;" in px,
    "pymavlink MAVLink 2 only with MAVLINK20": "'MAVLINK20' in os.environ" in pm,
    "MAVProxy forwards outputs to the master": "forwarding to the master" in pm,
    "MAVProxy int() of degrees x 1e7": "int(wp.x*1.0e7)" in pm,
    "AP item 0 is home": "AP_MISSION_FIRST_REAL_COMMAND       1" in ap
    and "Writing index zero is not allowed, it must be home" in ap,
    "AP NACKs an item out of sequence": "cmd.seq != request_i" in ap
    and "MAV_MISSION_INVALID_SEQUENCE" in ap,
    "AP answers ERROR to an item outside an upload": "if (!prot->receiving) {" in ap
    and "MAV_MISSION_ERROR" in ap,
    "PX4 re-sends the last ACK": "did not receive the last ack and sent the same item" in px,
    "PX4 ends a silent transfer, then ignores requests": "Mission sync timeout, aborting "
    "transfer" in px and "Silently ignore this as some OSDs" in px,
}
bad = [k for k, v in facts.items() if not v]
check("4 constants = sources", not bad, f"{len(facts) - len(bad)} of {len(facts)}"
      + (f"; missing: {bad}" if bad else ""))

# 5 -------------------------------------------------------------------------------------
mi = load("micro.json")
p0 = mi["ardupilot"]["params"][0]
per = apm.MAVLink_param_value_message.unpacker.size + 12      # 25 + header and CRC
total = p0["count"] * per
rate = 57600 / 10 * 0.30
check("5 parameter download", per == 37 and abs(total - p0["bytes_down"]) / total < 0.02
      and 29 <= total / rate < 30,
      f"{p0['count']:,} x {per} B = {total:,} B (lab {p0['bytes_down']:,}); "
      f"{total:,} / {rate:,.0f} B/s = {total / rate:.1f} s")

# 6 -------------------------------------------------------------------------------------
# the drone drives the upload: the GCS sends an item each time a request reaches it, so
# it sends about N / (1 - p) items; one exchange fails 6 times in a row with (1 - q)^6
q = 0.7 ** 2
six = (1 - q) ** 6
m30 = [m for m in mi["ardupilot"]["mission"] if m["loss"] == 0.3]
sent_each = [m["upload"]["sent"] for m in m30]
sent = sum(sent_each) / len(m30)
expect = (m30[0]["items"] + 1) / 0.7
# five random uploads: one long retry chain moves their mean a lot, so allow three
# standard errors of the mean (never less than 10 %)
sd = (sum((x - sent) ** 2 for x in sent_each) / (len(m30) - 1)) ** 0.5
tol = max(0.1 * expect, 3 * sd / len(m30) ** 0.5)
every = [m for k in ("ardupilot", "px4") for m in mi[k]["mission"]]
fails = [m for m in every if not m["upload"]["ok"]]


def mean_t(k, loss):
    t = [m["upload"]["seconds"] for m in mi[k]["mission"] if m["loss"] == loss]
    return sum(t) / len(t)


slower = all(mean_t("ardupilot", l) > mean_t("px4", l) for l in (0.1, 0.3))
nr = mi["px4"]["not_reading"]
drops = sum(m["kernel_drops"] for m in every)
check("6 stop-and-wait", abs(six - 0.0176) < 0.001 and abs(sent - expect) < tol
      and all(m["stored"] for m in every) and all(m["upload"]["final_sent"] for m in fails)
      and slower and drops == 0 and nr["drops"] > 0,
      f"six in a row {100 * six:.2f} %; AP 30 %: GCS sent {sent:.1f} items (mean of "
      f"{len(m30)}, {sent_each}) vs 12 / 0.7 = {expect:.1f} +- {tol:.1f}; all "
      f"{len(every)} missions stored; "
      f"{len(fails)} reported failure(s), all after the last item (final ACK lost); "
      f"AP slower than PX4: {slower}; kernel drops while reading {drops}, after 1 s "
      f"not reading {nr['drops']}")

# 7 -------------------------------------------------------------------------------------
a, p = mi["ardupilot"], mi["px4"]
check("7 failures", a["connect"]["early_upload"]["ack"] == "MAV_MISSION_NO_SPACE"
      and a["bad_frame"]["ack"] == "MAV_MISSION_UNSUPPORTED_FRAME"
      and a["after_bad_count"] not in (0, 11) and p["after_bad_count"] == 10,
      f"AP left {a['after_bad_count']} items (had 11), PX4 kept {p['after_bad_count']}")

# 8 -------------------------------------------------------------------------------------
r = load("router.json")
check("8 routing", not r["route"]["observer"]["not_for_me"]
      and r["route"]["dropped_unknown"].get("COMMAND_LONG") == 1
      and r["hub"]["observer"]["not_for_me"].get("MISSION_ITEM_INT", 0) >= 11
      and r["route"]["session"]["to_companion"] == "MAV_RESULT_UNSUPPORTED"
      and r["mavproxy"]["session"]["to_companion"] == "MAV_RESULT_ACCEPTED"
      and "COMMAND_LONG" not in r["mavproxy"]["companion"]["not_for_me"],
      f"hub showed the observer {r['hub']['observer']['not_for_me']['MISSION_ITEM_INT']} "
      "MISSION_ITEM_INT meant for the drone")

# 9 -------------------------------------------------------------------------------------
s = load("mavsdk.json")
import sim28  # noqa: E402
want = [(round(lat * 1e7), round(lon * 1e7)) for _, lat, lon, _ in sim28.survey()[2:-1]]
raw = s["ardupilot"]["raw_items"]
have = {(it[3], it[4]) for it in raw if it[2] == 16}
near = [any(abs(a - x) <= 1 and abs(b - y) <= 1 for x, y in have) for a, b in want]
lg = s["px4"]["log"]
check("9 MAVSDK", s["px4"]["app_ids"] == ["245/190"]
      and "error" not in lg and lg.get("downloaded_items") == 8
      and lg["progress"][-1][1:] == [8, 8] and not lg.get("timeout")
      and s["px4"]["app_sent"]["MISSION_ITEM_INT"] == 17 and len(raw) == 17
      and raw[0][2] == 16 and raw[0][5] > 100 and not near[0] and all(near[1:]),
      f"PX4 flew {lg.get('progress', [[0, 0, 0]])[-1][1]} of 8 waypoints, "
      f"ids {s['px4']['app_ids'][0]}, 8 items -> {s['px4']['app_sent']['MISSION_ITEM_INT']} "
      f"on the wire; ArduPilot kept {sum(near)} of 8 points, item 0 = home at "
      f"{raw[0][5]} m")

# 10 ------------------------------------------------------------------------------------
pl = load("plans.json")
check("10 plan files", pl["pymavlink_loaded"] == pl["items"] == pl["drone_items"] == 11
      and pl["drone_same"] and pl["plan_roundtrip"] and pl["truncation_1e7deg"] <= 1,
      f"11 items through MAVProxy, same; int() cut {pl['truncation_1e7deg']} x 1e-7 deg "
      f"= {pl['truncation_1e7deg'] * 1.113:.1f} cm at most")

# 11 ------------------------------------------------------------------------------------
w, w1 = load("webgcs.json"), load("webgcs_v1.json")
per2 = w["ws"]["bytes"] / w["ws"]["msgs"]
per1 = w1["ws"]["bytes"] / w1["ws"]["msgs"]
landed = any("landed" in st[1] and st[2] for st in w["steps"])
check("11 web GCS", per2 < per1 / 3 and w["latency_ms"]["median"] < 5 and landed,
      f"{per1 / 1000:.1f} -> {per2 / 1000:.1f} kB a message; median "
      f"{w['latency_ms']['median']} ms; landed {landed}")

# 12 ------------------------------------------------------------------------------------
f = load("fleet.json")
cl = f["clash"]
fed = f.get("drone1_fed", {})
check("12 fleet and clash", all(not v["armed"] for v in f["landed"].values())
      and cl["jumps"] > 0 and cl["guided_command_to"]["rd2-2"] == 1
      and cl["guided_command_to"]["rd2-4"] == 1
      and fed.get("total", 0) > 10 * max(1, fed.get("from_gcs_at_most", 1)),
      f"jumps {cl['jumps']}, Guided to both; drone 1 was sent {fed.get('total')} frames, "
      f"at most {fed.get('from_gcs_at_most')} from the GCS")

# 13 ------------------------------------------------------------------------------------
fsf = re.sub(r"\s+", " ", (SRC / "fsf-predator-b.txt").read_text())
quotes = ["failure to use checklist procedures", "middle position closes the fuel valve",
          "repeated and unresolved console lockups", "lost-link",
          "there were nine lockups"]
miss = [qq for qq in quotes if qq not in fsf]
check("13 story quotations", not miss, f"{len(quotes) - len(miss)} of {len(quotes)}"
      + (f"; missing {miss}" if miss else ""))

print(f"\n{sum(ok_all)} of {len(ok_all)} checks pass")
sys.exit(0 if all(ok_all) else 1)
