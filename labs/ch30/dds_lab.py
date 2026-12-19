"""Lab 30.2: what the QoS settings of a ROS 2 topic really do, measured with DDS.

    tools/venv/bin/python labs/ch30/dds_lab.py        # about 3 min, light CPU

A publisher and a subscriber run as two separate programs (so every sample really goes
through UDP, here on the loopback interface) and exchange ROS 2 messages as DDS samples
(ddsnet.py). Cyclone DDS's test setting drops a chosen share of the publisher's outgoing
UDP packets, standing in for a lossy radio link. Four experiments:

 1  a 50 Hz pose (geometry_msgs/PoseStamped) for 10 s, best effort and reliable,
    with 0, 10 and 30 % of packets dropped: how many arrive, and how late
 2  a 640 x 480 grey camera image (sensor_msgs/Image, 307,200 B of pixels) at 10 Hz for
    10 s with 1 % of packets dropped, with Cyclone's default 14,720 B packets and with
    1,400 B packets (one Ethernet or Wi-Fi frame each), best effort and reliable
 3  a late joiner: a "map" published once, read by a subscriber that starts 2 s later,
    with durability volatile and transient local (what /tf_static and /map use)
 4  incompatible QoS: a best-effort publisher and a reliable subscriber never connect
Writes results/dds.json.
"""
import json
import os
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
RES = HERE / "results"


# ---------------------------------------------------------------- the two programs

def _setup(a):
    from cyclonedds.core import Policy, Qos
    from cyclonedds.domain import DomainParticipant
    from cyclonedds.topic import Topic
    from cyclonedds.util import duration
    import ddsnet
    kind = {"pose": ("rt/drone/pose", ddsnet.PoseStamped_),
            "image": ("rt/drone/camera/image_raw", ddsnet.Image_),
            "map": ("rt/map_info", ddsnet.String_)}[a["kind"]]
    rel = (Policy.Reliability.Reliable(duration(seconds=1)) if a["reliability"] == "reliable"
           else Policy.Reliability.BestEffort)
    dur = (Policy.Durability.TransientLocal if a["durability"] == "transient_local"
           else Policy.Durability.Volatile)
    qos = Qos(rel, dur, Policy.History.KeepLast(a["depth"]))
    dp = DomainParticipant(ddsnet.DOMAIN)
    return dp, Topic(dp, kind[0], kind[1]), qos, ddsnet


def publisher(a):
    from cyclonedds.pub import DataWriter
    from cyclonedds.util import duration
    dp, topic, qos, ddsnet = _setup(a)
    w = DataWriter(dp, topic, qos=qos)
    t0 = time.monotonic()
    while a["wait_match"] and w.get_publication_matched_status().current_count < 1:
        if time.monotonic() - t0 > 8:
            break
        time.sleep(0.01)
    matched_after = time.monotonic() - t0
    time.sleep(0.3)                                   # let discovery settle
    n = int(a["rate"] * a["seconds"])
    period = 1.0 / a["rate"]
    img = bytearray(640 * 480) if a["kind"] == "image" else None
    nxt = time.monotonic()
    for i in range(n):
        if a["kind"] == "pose":
            m = ddsnet.PoseStamped_(header=ddsnet.Header_(ddsnet.stamp_now(), "map"))
            m.pose.position.x = float(i)
        elif a["kind"] == "image":
            img[:4] = i.to_bytes(4, "little")
            m = ddsnet.Image_(header=ddsnet.Header_(ddsnet.stamp_now(), "camera_optical"),
                              height=480, width=640, encoding="mono8", step=640,
                              data=bytes(img))
        else:
            m = ddsnet.String_(f"map {i}")
        w.write(m)
        nxt += period
        time.sleep(max(0.0, nxt - time.monotonic()))
    if a["reliability"] == "reliable":
        w.wait_for_acks(duration(seconds=5))
    time.sleep(a["linger"])
    print(json.dumps({"sent": n, "matched_after_s": round(matched_after, 3)}))


def subscriber(a):
    from cyclonedds.sub import DataReader
    from cyclonedds.util import duration
    dp, topic, qos, ddsnet = _setup(a)
    r = DataReader(dp, topic, qos=qos)
    got, lat, seqs = 0, [], []
    end = time.monotonic() + a["seconds"]
    while time.monotonic() < end:
        for s in r.take_iter(timeout=duration(milliseconds=100)):
            now = time.time_ns()
            got += 1
            if a["kind"] != "map":
                lat.append((now - ddsnet.stamp_ns(s.header.stamp)) / 1e6)
                seqs.append(int(s.pose.position.x) if a["kind"] == "pose"
                            else int.from_bytes(bytes(s.data[:4]), "little"))
            if time.monotonic() >= end:
                break
    inc = r.get_requested_incompatible_qos_status()
    print(json.dumps({"received": got, "latency_ms": lat, "seq": seqs,
                      "matched_now": r.get_subscription_matched_status().current_count,
                      "matched_total": r.get_subscription_matched_status().total_count,
                      "incompatible_qos_count": inc.total_count,
                      "incompatible_policy_id": inc.last_policy_id}))


# ---------------------------------------------------------------- the experiments

def _spawn(role, a, loss=0, max_message=None):
    sys.path.insert(0, str(HERE))
    import ddsnet
    env = dict(os.environ, CYCLONEDDS_URI=ddsnet.cyclone_xml(loss, max_message),
               PYTHONPATH=str(HERE))
    return subprocess.Popen([sys.executable, __file__, role, json.dumps(a)], env=env,
                            stdout=subprocess.PIPE, text=True)


def run(kind, rate, seconds, reliability, loss=0, max_message=None, depth=10,
        durability="volatile", sub_reliability=None, late_start=None):
    """One publisher-subscriber pair; returns the two programs' reports."""
    base = dict(kind=kind, rate=rate, seconds=seconds, reliability=reliability,
                durability=durability, depth=depth, linger=1.0, wait_match=late_start is None)
    sub_a = dict(base, reliability=sub_reliability or reliability, seconds=seconds + 6)
    if late_start is None:
        sub = _spawn("sub", sub_a, 0, max_message)
        time.sleep(0.5)
        pub = _spawn("pub", base, loss, max_message)
    else:                                             # publisher first, subscriber later
        pub = _spawn("pub", dict(base, linger=late_start + 6), loss, max_message)
        time.sleep(late_start)
        sub = _spawn("sub", dict(sub_a, seconds=4), 0, max_message)
    p, s = json.loads(pub.communicate()[0]), json.loads(sub.communicate()[0])
    return p, s


def run_matched(*args, expect_match=True, **kw):
    """run(), repeated (at most twice more) if discovery itself failed under packet loss;
    the number of repeats is reported, not hidden."""
    for tries in range(3):
        p, s = run(*args, **kw)
        if not expect_match or s["matched_total"] > 0:
            break
    s["discovery_retries"] = tries
    return p, s


def summary(p, s):
    import numpy as np
    lat = np.array(s["latency_ms"]) if s["latency_ms"] else np.array([np.nan])
    seq = np.array(s["seq"])
    out = {"sent": p["sent"], "received": s["received"],
           "delivered_pct": round(100 * s["received"] / max(p["sent"], 1), 1),
           "latency_ms": {"median": round(float(np.nanmedian(lat)), 2),
                          "p99": round(float(np.nanpercentile(lat, 99)), 2),
                          "max": round(float(np.nanmax(lat)), 2)},
           "in_order": bool(len(seq) < 2 or np.all(np.diff(seq) > 0)),
           "matched": s["matched_total"], "incompatible_qos": s["incompatible_qos_count"],
           "incompatible_policy_id": s["incompatible_policy_id"],
           "discovery_retries": s.get("discovery_retries", 0)}
    return out


def main():
    RES.mkdir(exist_ok=True)
    out = {"loss_model": "Cyclone DDS Internal/Test/XmitLossiness on the publisher",
           "pose": {}, "image": {}, "late_joiner": {}, "incompatible": {}}
    for loss in (0, 100, 300):
        for rel in ("best_effort", "reliable"):
            k = f"{rel}_loss{loss // 10}pct"
            out["pose"][k] = summary(*run_matched("pose", 50, 10, rel, loss=loss))
            print("pose", k, out["pose"][k])
    for mm in (None, 1400):
        for rel in ("best_effort", "reliable"):
            k = f"{rel}_{'default' if mm is None else mm}B"
            out["image"][k] = summary(*run_matched("image", 10, 10, rel, loss=10, max_message=mm,
                                           depth=2))
            print("image", k, out["image"][k])
    for dur in ("volatile", "transient_local"):
        p, s = run("map", 1, 1, "reliable", durability=dur, depth=1, late_start=2.0)
        out["late_joiner"][dur] = {"published": p["sent"], "late_subscriber_received": s["received"]}
        print("late", dur, out["late_joiner"][dur])
    for pub_rel, sub_rel in (("best_effort", "reliable"), ("reliable", "best_effort")):
        k = f"pub_{pub_rel}_sub_{sub_rel}"
        out["incompatible"][k] = summary(*run("pose", 50, 3, pub_rel, sub_reliability=sub_rel))
        print("qos", k, out["incompatible"][k])
    (RES / "dds.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    if len(sys.argv) > 2 and sys.argv[1] in ("pub", "sub"):
        sys.path.insert(0, str(HERE))
        (publisher if sys.argv[1] == "pub" else subscriber)(json.loads(sys.argv[2]))
    else:
        main()
