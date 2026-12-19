"""Lab 33.6: survey a new plant, count every fault once, and put it on the map.

The flight: a lawnmower pattern over a new style-A plant (seed 600, 4 rows of 2
tables), 25 m high, 5 m/s along the rows, lines 10 m apart, a picture processed
every 0.2 s (1 m of travel), with 1.5 deg of gentle wobble. Each picture goes
through the 8-bit TinyDet of Lab 33.5 (ONNX Runtime, 2 threads), keeping
detections above the best-F1 score of Lab 33.4 (4-px rule).

Three ways to count:
    naive    add up the detections of every picture
    image    SORT-style tracking in the picture: a constant-velocity guess of each
             track's box, matched to detections by IoU with the Hungarian method;
             run again with the camera's own motion (from the pose) removed first
    ground   every detection is turned into a point on the ground with the
             drone's pose (Section 32.1's ray, flat ground), and matched to the
             running mean of each track within 0.5 m; a track needs 3 sightings
The ground method is run twice: with RTK positions (2 cm, ASSUMED) and with
ordinary GNSS (an error that wanders about 1 m, ASSUMED); attitude errors of
0.3 deg and a height error of 0.3 m, wandering slowly, in both (ASSUMED). A second
box near a fault already tracked never starts a new track.

Run:  tools/ml/venv/bin/python labs/ch33/track_lab.py      (about 1 minute)
Out:  results/track.json, results/track_map.npz
"""
import json
import math
import sys
from pathlib import Path

import numpy as np
import onnxruntime as ort
from scipy.optimize import linear_sum_assignment

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import thermal as th  # noqa: E402
import tinydet as td  # noqa: E402

OUT = HERE / "results"
H_FLY, SPEED, DT, SPACING = 25.0, 5.0, 0.2, 10.0


def flight(plant, rng):
    """True poses along the lawnmower lines: (pos, R_nb, vel) per picture."""
    poses = []
    n_lines = np.arange(plant.size_n / 2 - 6, -plant.size_n / 2 + 5, -SPACING)
    e_end = plant.size_e / 2 - 4
    t = 0.0
    ph = rng.uniform(0, 2 * math.pi, 4)
    for i, n in enumerate(n_lines):
        sgn = 1 if i % 2 == 0 else -1
        for e in np.arange(-e_end, e_end, SPEED * DT)[::sgn]:
            roll = 1.5 * math.sin(0.7 * t + ph[0]) * math.sin(0.23 * t + ph[1])
            pitch = 1.5 * math.sin(0.5 * t + ph[2]) * math.sin(0.31 * t + ph[3])
            yaw = 90.0 if sgn > 0 else 270.0
            R = th.rot_nb(math.radians(roll), math.radians(pitch), math.radians(yaw))
            vel = np.array([0.0, sgn * SPEED, 0.0])
            poses.append((np.array([n, e, -H_FLY]), R, vel))
            t += DT
    return poses


def believed(poses, rng, gnss_sd, drift_s=30.0):
    """The poses the drone thinks it had. Position, attitude and height errors all
    wander slowly (first-order Gauss-Markov, 30 s): position gnss_sd per axis,
    attitude 0.3 deg per axis, height 0.3 m; plus 0.02 deg of jitter per picture."""
    sd = np.r_[gnss_sd, gnss_sd, 0.3, 0.3, 0.3, 0.3]      # n, e, h (m), angles (deg)
    err = rng.normal(0, sd)
    a = math.exp(-DT / drift_s)
    out = []
    for pos, R, vel in poses:
        err = a * err + math.sqrt(1 - a * a) * rng.normal(0, sd)
        dR = th.rot_nb(*np.radians(err[3:] + rng.normal(0, 0.02, 3)))
        out.append((pos + err[:3], R @ dR))
    return out


def detect_all(plant, poses, thr, rng):
    so = ort.SessionOptions()
    so.intra_op_num_threads, so.inter_op_num_threads = 2, 1
    sess = ort.InferenceSession(str(OUT / "tinydet_int8.onnx"), so,
                                providers=["CPUExecutionProvider"])
    frames = []
    for pos, R, vel in poses:
        T, labels, info = th.render(plant, pos, R, rng, vel)
        x = td.prep(th.to_u8(T)[None]).numpy()
        d = td.decode(sess.run(None, {"thermal": x})[0][0])
        d = d[d[:, 4] >= np.array(thr)[d[:, 5].astype(int)]]
        # which fault (if any) each detection really is: for scoring only
        ids = []
        for b in d:
            best, bid = 0.0, -1
            for lb in labels:
                if lb["cls"] != int(b[5]):
                    continue
                s = max(td.box_iou(b[None, :4], np.array([lb["box"]]))[0, 0],
                        td.centre_match(b[None, :4], np.array([lb["box"]]), 4.0)[0, 0])
                if s >= 0.5 and s > best:
                    best, bid = s, lb["id"]
            ids.append(bid)
        frames.append(dict(dets=d, ids=ids, glare=info["glare"],
                           seen=[lb["id"] for lb in labels if lb["vis"] >= 0.5]))
    return frames


def near_track(box, tracks, px=8.0):
    """Is this box's centre within px of a track's predicted centre? Then it is a
    second box on an object already tracked, not a new object."""
    c = (box[:2] + box[2:]) / 2
    return any(np.linalg.norm((t["pred"][:2] + t["pred"][2:]) / 2 - c) <= px
               for t in tracks if "pred" in t)


def track_image(frames, min_hits=3, bposes=None):
    """SORT-like: constant-velocity boxes in the picture, IoU matching. With
    bposes, each box is first moved by the camera's own motion: its centre is
    taken to the ground with the last pose and back with the new one."""
    tracks, done, last = [], [], None
    for k, f in enumerate(frames):
        d = f["dets"]
        if bposes is not None:
            cam = th.cam_pose(*bposes[k])
            for t in tracks:
                c = (t["box"][:2] + t["box"][2:]) / 2
                g = th.pixel_to_ground(*last, *c)
                t["pred"] = t["box"] + np.tile(th.project(*cam, [g])[0] - c, 2)
            last = cam
        for t in tracks:
            if bposes is None:
                t["pred"] = t["box"] + np.r_[t["vel"], t["vel"]]
        if tracks and len(d):
            cost = 1 - td.box_iou(np.array([t["pred"] for t in tracks]), d[:, :4])
            r, c = linear_sum_assignment(cost)
            pairs = [(i, j) for i, j in zip(r, c) if cost[i, j] <= 0.9]
        else:
            pairs = []
        mt, md = {i for i, _ in pairs}, {j for _, j in pairs}
        for i, j in pairs:
            t = tracks[i]
            new = d[j, :4]
            t["vel"] = 0.5 * t["vel"] + 0.5 * ((new[:2] + new[2:]) / 2
                                               - (t["box"][:2] + t["box"][2:]) / 2)
            t["box"], t["hits"], t["miss"] = new, t["hits"] + 1, 0
            t["ids"].append(f["ids"][j])
        for i, t in enumerate(tracks):
            if i not in mt:
                t["miss"] += 1
                t["box"] = t["pred"]            # coast on the prediction
        for j in range(len(d)):
            if j not in md and not near_track(d[j, :4], tracks):
                tracks.append(dict(box=d[j, :4], pred=d[j, :4], vel=np.zeros(2), hits=1,
                                   miss=0, ids=[f["ids"][j]]))
        done += [t for t in tracks if t["miss"] > 2]
        tracks = [t for t in tracks if t["miss"] <= 2]
    return [t for t in done + tracks if t["hits"] >= min_hits]


def track_ground(frames, bposes, gate=0.5, min_hits=3):
    """Detections to ground points with the believed pose; nearest-track matching."""
    tracks = []
    for f, (pos, R) in zip(frames, bposes):
        C, R_cn = th.cam_pose(pos, R)
        pts = [th.pixel_to_ground(C, R_cn, (b[0] + b[2]) / 2, (b[1] + b[3]) / 2)[:2]
               for b in f["dets"]]
        if tracks and pts:
            cost = np.linalg.norm(np.array([t["sum"] / t["hits"] for t in tracks])[:, None]
                                  - np.array(pts)[None], axis=2)
            r, c = linear_sum_assignment(cost)
            pairs = [(i, j) for i, j in zip(r, c) if cost[i, j] <= gate]
        else:
            pairs = []
        md = {j for _, j in pairs}
        for i, j in pairs:
            t = tracks[i]
            t["sum"] += pts[j]
            t["hits"] += 1
            t["ids"].append(f["ids"][j])
            t["cls"].append(int(f["dets"][j, 5]))
        for j, p in enumerate(pts):
            if j not in md and not any(np.linalg.norm(t["sum"] / t["hits"] - p) <= gate
                                       for t in tracks):  # a second box on one fault
                tracks.append(dict(sum=np.array(p, float), hits=1, ids=[f["ids"][j]],
                                   cls=[int(f["dets"][j, 5])]))
    return [t for t in tracks if t["hits"] >= min_hits]


def score(tracks, frames, plant, pos_of=None):
    """Unique faults found, duplicates, false tracks, missed faults, map error."""
    seen = {}
    for f in frames:
        for i in f["seen"]:
            seen[i] = seen.get(i, 0) + 1
    truth = {i for i, n in seen.items() if n >= 3}
    owner, dup, false, err = {}, 0, 0, []
    for t in tracks:
        ids = [i for i in t["ids"] if i >= 0]
        if not ids or len(ids) < len(t["ids"]) / 2:
            false += 1
            continue
        i = max(set(ids), key=ids.count)
        if i in owner:
            dup += 1
            continue
        owner[i] = t
        if pos_of is not None:
            err.append(float(np.linalg.norm(pos_of(t) - plant.faults[i]["centre"])))
    found = len(set(owner) & truth)
    out = dict(tracks=len(tracks), faults_in_survey=len(truth), found=found,
               missed=len(truth) - found, duplicates=dup, false_tracks=false)
    if err:
        out["map_error_m"] = dict(median=round(float(np.median(err)), 3),
                                  p95=round(float(np.percentile(err, 95)), 3))
    return out, owner


def main():
    rng = np.random.default_rng(6)
    plant = th.Plant(600, "A", rows=4, tables=2)
    poses = flight(plant, rng)
    thr = [v["f1"] for v in json.loads((OUT / "train_main.json").read_text())
           ["thresholds_px4"].values()]                # best F1, 4-px rule
    frames = detect_all(plant, poses, thr, rng)
    res = dict(pictures=len(frames), faults_in_plant=len(plant.faults),
               thresholds=[round(x, 3) for x in thr],
               detections=int(sum(len(f["dets"]) for f in frames)),
               false_detections=int(sum(sum(i < 0 for i in f["ids"]) for f in frames)),
               glare_pictures=int(sum(f["glare"] is not None for f in frames)))
    res["naive"] = res["detections"]
    res["image"], _ = score(track_image(frames), frames, plant)
    res["image_cmc"], _ = score(track_image(frames, bposes=believed(
        poses, np.random.default_rng(11), 1.0)), frames, plant)
    maps = dict(truth=np.array([f["centre"] for f in plant.faults]),
                truth_cls=np.array([f["cls"] for f in plant.faults]),
                plant=th.to_u8(plant.T[::4, ::4]), extent=np.array(
                    [plant.e0, -plant.e0, -plant.n0, plant.n0]),
                path=np.array([p[0][:2] for p in poses]))
    for nm, sd in (("rtk", 0.02), ("gnss", 1.0)):
        bp = believed(poses, np.random.default_rng(11), sd)
        tr = track_ground(frames, bp)
        res[f"ground_{nm}"], owner = score(tr, frames, plant,
                                           lambda t: t["sum"] / t["hits"])
        maps[f"{nm}_tracks"] = np.array([t["sum"] / t["hits"] for t in tr])
        maps[f"{nm}_ok"] = np.array([any(t is o for o in owner.values()) for t in tr])
    (OUT / "track.json").write_text(json.dumps(res, indent=1))
    np.savez_compressed(OUT / "track_map.npz", **maps)
    print(json.dumps(res, indent=1))


if __name__ == "__main__":
    main()
