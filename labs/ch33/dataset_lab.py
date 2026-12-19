"""Lab 33.3: build a labelled thermal dataset of solar plants, and describe it.

Every picture comes from thermal.py: a random survey-like view (20 to 35 m high,
heading along or across the rows, 2 deg of tilt) over a simulated plant, with
the faults' boxes as labels. Splits are made by PLANT, never by picture:
    train   8 plants of style A, 60 pictures each
    val     2 other A plants, 30 each (to choose epochs and thresholds)
    same    15 NEW pictures of each training plant (the "leaky" test)
    testA   3 other A plants, 40 each
    fewB    20 pictures of one style-B plant (grass, landscape modules)
    testB   2 other B plants, 40 each
Pictures are stored as 8-bit (20 to 80 deg C) in labs/ch33/cache/ (about 290 MB,
not kept in git; this lab rebuilds it in about a minute). Labels go beside them.

Run:  tools/ml/venv/bin/python labs/ch33/dataset_lab.py      (about 1 minute)
Out:  results/dataset.json, results/dataset_card.md, results/dataset_samples.npz
"""
import json
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import thermal as th  # noqa: E402

CACHE, OUT = HERE / "cache", HERE / "results"
SPLITS = {               # style, plant seeds, pictures per plant, stream id
    "train": ("A", range(100, 108), 60, 1),
    "val": ("A", (200, 201), 30, 2),
    "same": ("A", range(100, 108), 15, 3),
    "testA": ("A", (300, 301, 302), 40, 4),
    "fewB": ("B", (400,), 20, 5),
    "testB": ("B", (500, 501), 40, 6),
}


def build(name):
    style, seeds, n, sid = SPLITS[name]
    imgs, meta = [], []
    for s in seeds:
        plant = th.Plant(s, style)
        rng = np.random.default_rng([s, sid])
        for k in range(n):
            pos, R, vel = th.random_view(plant, rng)
            T, lab, info = th.render(plant, pos, R, rng, vel)
            imgs.append(th.to_u8(T))
            meta.append(dict(plant=s, k=k, h=round(-pos[2], 2), labels=lab,
                             glare=info["glare"]))
    CACHE.mkdir(exist_ok=True)
    np.save(CACHE / f"{name}.npy", np.stack(imgs))
    (CACHE / f"{name}.json").write_text(json.dumps(meta))
    return np.stack(imgs), meta


def load(name):
    """Pictures (N, 512, 640) uint8 and their metadata; builds them if missing."""
    if not (CACHE / f"{name}.npy").exists():
        return build(name)
    return (np.load(CACHE / f"{name}.npy", mmap_mode="r"),
            json.loads((CACHE / f"{name}.json").read_text()))


def stats(meta):
    lab = [lb for m in meta for lb in m["labels"] if lb["vis"] >= 0.5]
    out = dict(pictures=len(meta),
               objects=[sum(lb["cls"] == k for lb in lab) for k in range(2)],
               partly_outside=sum(lb["vis"] < 0.5 for m in meta for lb in m["labels"]),
               empty=sum(not any(lb["vis"] >= 0.5 for lb in m["labels"]) for m in meta),
               glare=sum(m["glare"] is not None for m in meta))
    for k, nm in enumerate(("hotcell", "substring")):
        b = np.array([lb["box"] for lb in lab if lb["cls"] == k]).reshape(-1, 4)
        if len(b):
            w, h = b[:, 2] - b[:, 0], b[:, 3] - b[:, 1]
            short, long_ = np.minimum(w, h), np.maximum(w, h)
            out[nm] = dict(short_px=np.percentile(short, [5, 50, 95]).round(1).tolist(),
                           long_px=np.percentile(long_, [5, 50, 95]).round(1).tolist(),
                           dT=np.percentile([lb["dT"] for lb in lab if lb["cls"] == k],
                                            [5, 50, 95]).round(1).tolist())
    return out


def main():
    OUT.mkdir(exist_ok=True)
    res = {}
    samples = {}
    for name in SPLITS:
        imgs, meta = build(name)
        res[name] = stats(meta)
        print(name, res[name])
        if name in ("train", "testB"):
            best = sorted(range(len(meta)), key=lambda i: -len(meta[i]["labels"]))
            for j, i in enumerate(best[:2]):
                samples[f"{name}{j}"] = imgs[i]
                samples[f"{name}{j}_boxes"] = np.array(
                    [lb["box"] + [lb["cls"]] for lb in meta[i]["labels"]]).reshape(-1, 5)
        if name == "train":
            g = [i for i, m in enumerate(meta) if m["glare"]]
            if g:
                samples["glare"] = imgs[g[0]]
                samples["glare_at"] = np.array(meta[g[0]]["glare"])
                samples["glare_boxes"] = np.array(
                    [lb["box"] + [lb["cls"]] for lb in meta[g[0]]["labels"]]).reshape(-1, 5)
    res["camera"] = dict(f_px=round(th.F, 1), hfov=round(th.HFOV, 1),
                         vfov=round(th.VFOV, 1), gsd_cm_at_30m=round(3000 / th.F, 2),
                         grey_level_degC=round((th.HI - th.LO) / 255, 3))
    (OUT / "dataset.json").write_text(json.dumps(res, indent=1))
    np.savez_compressed(OUT / "dataset_samples.npz", **samples)
    t = res["train"]
    card = f"""# Dataset card: simulated thermal solar-plant faults (Lab 33.3)

- **What:** 8-bit thermal pictures, 640 x 512, fixed span 20 to 80 deg C
  ({res['camera']['grey_level_degC']} deg C per level), from 20 to 35 m above
  simulated fixed-tilt plants (labs/ch33/thermal.py). Not real pictures.
- **Labels:** boxes of two classes, "hot cell" (one half-cell 4 to 30 deg C hotter)
  and "substring" (a third of a module 3 to 8 deg C hotter). Boxes less than half
  inside the picture are marked as ignore regions.
- **Size:** train {t['pictures']} pictures from 8 plants, {t['objects'][0]} hot cells and
  {t['objects'][1]} substrings; val, same, testA, fewB and testB as in dataset.json.
- **Split:** by plant, so no fault is seen in both training and testing, except in
  the "same" split, which exists to show what a leaky split reports.
- **Known gaps:** one camera, no wind or clouds, flat tables at ground level,
  faults ten times commoner than in a real plant, no hot junction boxes, no
  cracked glass, no vegetation shading. Style B is the only other kind of site.
- **Intended use:** learning; not for judging any real plant.
"""
    (OUT / "dataset_card.md").write_text(card)


if __name__ == "__main__":
    main()
