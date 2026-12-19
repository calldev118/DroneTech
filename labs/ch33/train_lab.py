"""Lab 33.4: train TinyDet with and without transfer learning, and test it fairly.

Runs (2 CPU threads; times on the book's server)
    main        ImageNet backbone, all 480 training pictures, 20 epochs
    scratch     random backbone, the same data and epochs
    few         ImageNet backbone, 48 pictures (6 from each plant), 40 epochs
    fewscratch  random backbone, the same 48 pictures
    tuneBonly   main, fine-tuned on the 20 pictures of the new site (fewB) alone
    tuneB       main, fine-tuned on those 20 and 40 old pictures (5 from each
                training plant), so that it learns the new site without forgetting
An epoch shows every training picture once, as a random 320 x 256 crop, flipped
at random and made up to 2.8 deg C warmer or cooler. Each run keeps the epoch
with the best mAP50 on the validation plants, then tests on new plants (testA),
on new pictures of the training plants ("same") and on the new site (testB).

Run:  tools/ml/venv/bin/python labs/ch33/train_lab.py [run ...]   (about 25 min)
      ... train_lab.py retest main     tests a saved run again
Out:  results/train_<run>.json, results/tinydet_main.pt, results/tinydet_tuneB.pt,
      results/pr_main.npz
"""
import json
import sys
import time
from pathlib import Path

import numpy as np
import torch

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import dataset_lab as ds  # noqa: E402
import tinydet as td  # noqa: E402

torch.set_num_threads(2)                       # keep the shared server light
torch.set_num_interop_threads(1)
OUT = HERE / "results"
CH, CW = 256, 320                              # training crop
RUNS = {  # pretrained, training split, pictures used, epochs, lr, start from
    "main": (True, "train", None, 20, 2e-3, None),
    "scratch": (False, "train", None, 20, 2e-3, None),
    "few": (True, "train", 6, 40, 2e-3, None),
    "fewscratch": (False, "train", 6, 40, 2e-3, None),
    "tuneBonly": (True, "fewB", None, 15, 5e-4, "main"),
    "tuneB": (True, "fewB+train", 5, 30, 5e-4, "main"),
}


def crop(img, labels, rng):
    """A random crop with its labels moved, clipped and re-marked for visibility."""
    y = int(rng.integers(0, img.shape[0] - CH + 1))
    x = int(rng.integers(0, img.shape[1] - CW + 1))
    out = []
    for lb in labels:
        x0, y0, x1, y1 = lb["box"]
        full = (x1 - x0) * (y1 - y0) / max(lb["vis"], 1e-3)
        a0, b0 = max(x0 - x, 0), max(y0 - y, 0)
        a1, b1 = min(x1 - x, CW), min(y1 - y, CH)
        if a1 <= a0 or b1 <= b0:
            continue
        out.append(dict(cls=lb["cls"], box=[a0, b0, a1, b1],
                        vis=(a1 - a0) * (b1 - b0) / full))
    return img[y:y + CH, x:x + CW], out


def augment(img, labels, rng):
    img = img.astype(np.int16)
    if rng.random() < 0.5:                                   # mirror left-right
        img = img[:, ::-1]
        labels = [dict(lb, box=[CW - lb["box"][2], lb["box"][1],
                                CW - lb["box"][0], lb["box"][3]]) for lb in labels]
    if rng.random() < 0.5:                                   # mirror up-down
        img = img[::-1]
        labels = [dict(lb, box=[lb["box"][0], CH - lb["box"][3],
                                lb["box"][2], CH - lb["box"][1]]) for lb in labels]
    img = img + int(rng.integers(-12, 13))                   # +-2.8 deg C
    return np.clip(img, 0, 255).astype(np.uint8), labels


def batch_targets(labels, h, w):
    t = [td.targets(lb, h, w) for lb in labels]
    return [torch.as_tensor(np.stack(x)) for x in zip(*t)]


@torch.no_grad()
def predict(model, imgs, bs=8):
    """Detections and raw outputs for full pictures."""
    model.eval()
    dets = []
    for i in range(0, len(imgs), bs):
        out = model(td.prep(np.asarray(imgs[i:i + bs]))).numpy()
        dets += [td.decode(o) for o in out]
    return dets


@torch.no_grad()
def val_loss(model, imgs, meta, bs=8):
    model.eval()
    tot, n = 0.0, 0
    for i in range(0, len(imgs), bs):
        x = td.prep(np.asarray(imgs[i:i + bs]))
        tg = batch_targets([m["labels"] for m in meta[i:i + bs]], *x.shape[-2:])
        tot += td.loss_fn(model(x), *tg)[0].item() * len(x)
        n += len(x)
    return tot / n


def pick(meta, per_plant):
    if per_plant is None:
        return list(range(len(meta)))
    seen, idx = {}, []
    for i, m in enumerate(meta):
        if seen.get(m["plant"], 0) < per_plant:
            idx.append(i)
            seen[m["plant"]] = seen.get(m["plant"], 0) + 1
    return idx


def operating_points(dets, meta, dist_px=None):
    """Score thresholds from the validation plants: best F1, 90 % and 98 % recall.
    dist_px=4: a detection also counts if its centre is within 4 px."""
    pts = {}
    ev = td.evaluate(dets, [m["labels"] for m in meta], dist_px=dist_px)
    for k, v in ev.items():
        p, r, s = v["precision"], v["recall"], v["scores"]
        if len(s) == 0:
            pts[k] = dict(f1=0.5, r90=0.05)
            continue
        f1 = 2 * p * r / np.maximum(p + r, 1e-9)
        pts[k] = dict(f1=float(s[int(np.argmax(f1))]))
        for want in (90, 98):                  # the highest score reaching it
            i = np.nonzero(r >= want / 100)[0]
            pts[k][f"r{want}"] = float(s[i[0]]) if len(i) else float(s[-1])
    return pts


def at_threshold(dets, meta, thr, dist_px=None):
    """Precision and recall per class when only scores >= thr[class] are kept."""
    out = {}
    for k in range(td.NC):
        kept = [d[(d[:, 5] != k) | (d[:, 4] >= thr[k])] for d in dets]
        v = td.evaluate(kept, [m["labels"] for m in meta], dist_px=dist_px)[k]
        out[k] = dict(precision=round(float(v["precision"][-1]), 3) if len(v["recall"])
                      else 0.0, recall=round(float(v["recall"][-1]), 3)
                      if len(v["recall"]) else 0.0)
    return out


def run(name):
    pre, split, per_plant, epochs, lr, start = RUNS[name]
    torch.manual_seed(0)
    rng = np.random.default_rng(0)
    if "+" in split:                 # new site plus a few old pictures ("replay")
        new, old = split.split("+")
        ni, nm = ds.load(new)
        oi, om = ds.load(old)
        keep = pick(om, per_plant)
        imgs = np.concatenate([np.asarray(ni), np.asarray(oi)[keep]])
        meta = list(nm) + [om[i] for i in keep]
        idx = list(range(len(meta)))
    else:
        imgs, meta = ds.load(split)
        idx = pick(meta, per_plant)
    vimgs, vmeta = ds.load("val")
    model = td.TinyDet(pretrained=pre)
    if start:
        model.load_state_dict(torch.load(OUT / f"tinydet_{start}.pt"))
    opt = torch.optim.AdamW(model.parameters(), lr=lr, weight_decay=1e-4)
    steps = epochs * max(1, len(idx) // 16)
    sched = torch.optim.lr_scheduler.OneCycleLR(opt, lr, total_steps=steps,
                                                pct_start=0.15)
    hist, best, t0 = [], (-1, None), time.time()
    every = 1 if len(idx) >= 100 else 2
    for ep in range(epochs):
        model.train()
        order = rng.permutation(idx)
        parts = []
        for b in range(max(1, len(idx) // 16)):
            sel = order[b * 16:(b + 1) * 16]
            xs, ls = [], []
            for i in sel:
                im, lb = augment(*crop(imgs[i], meta[i]["labels"], rng), rng)
                xs.append(im)
                ls.append(lb)
            x = td.prep(np.stack(xs))
            loss, p = td.loss_fn(model(x), *batch_targets(ls, CH, CW))
            opt.zero_grad()
            loss.backward()
            opt.step()
            sched.step()
            parts.append(p)
        row = dict(epoch=ep + 1, train=round(float(np.sum(np.mean(parts, 0))), 4),
                   parts=np.mean(parts, 0).round(4).tolist())
        if (ep + 1) % every == 0 or ep + 1 == epochs:
            row["val"] = round(val_loss(model, vimgs, vmeta), 4)
            row["val_map50"] = td.ap_summary(predict(model, vimgs),
                                             [m["labels"] for m in vmeta])["map50"]
            if row["val_map50"] > best[0]:
                best = (row["val_map50"], {k: v.clone() for k, v in
                                           model.state_dict().items()})
        row["t"] = round(time.time() - t0, 1)
        hist.append(row)
        print(name, row, flush=True)
    model.load_state_dict(best[1])
    res = dict(run=name, pretrained=pre, pictures=len(idx), epochs=epochs,
               history=hist, best_val_map50=best[0],
               train_minutes=round((time.time() - t0) / 60, 1))
    (HERE / "cache").mkdir(exist_ok=True)
    torch.save(model.state_dict(), HERE / "cache" / f"tinydet_{name}.pt")
    if name in ("main", "tuneB"):
        torch.save(model.state_dict(), OUT / f"tinydet_{name}.pt")
    return test_all(model, name, res)


def test_all(model, name, res):
    """Thresholds from the validation plants, then the three tests."""
    vimgs, vmeta = ds.load("val")
    vd = predict(model, vimgs)
    thr = operating_points(vd, vmeta)
    res["thresholds"] = thr
    thr4 = operating_points(vd, vmeta, dist_px=4)
    res["thresholds_px4"] = thr4
    for test in ("testA", "same", "testB"):
        timgs, tmeta = ds.load(test)
        dets = predict(model, timgs)
        labs = [m["labels"] for m in tmeta]
        res[test] = td.ap_summary(dets, labs)
        res[test]["at_f1"] = at_threshold(dets, tmeta, [thr[k]["f1"] for k in thr])
        res[test]["at_r90"] = at_threshold(dets, tmeta, [thr[k]["r90"] for k in thr])
        for op in ("f1", "r98"):
            res[test][f"px4_at_{op}"] = at_threshold(
                dets, tmeta, [thr4[k][op] for k in thr4], dist_px=4)
        print(name, test, res[test], flush=True)
        if name == "main" and test == "testA":
            ev = td.evaluate(dets, labs)
            ev4 = td.evaluate(dets, labs, dist_px=4)
            np.savez_compressed(OUT / "pr_main.npz", **{
                f"{pre}{q}{k}": e[k][q] for pre, e in (("", ev), ("px4_", ev4))
                for k in e for q in ("precision", "recall", "scores")},
                **{f"n_true{k}": ev[k]["n_gt"] for k in ev})
    (OUT / f"train_{name}.json").write_text(json.dumps(res, indent=1))
    return res


def retest(name):
    """Test a saved run again (after a change to the metrics), keeping its history."""
    model = td.TinyDet(pretrained=False)
    model.load_state_dict(torch.load(HERE / "cache" / f"tinydet_{name}.pt"))
    res = json.loads((OUT / f"train_{name}.json").read_text())
    return test_all(model, name, res)


if __name__ == "__main__":
    args = sys.argv[1:]
    if args[:1] == ["retest"]:
        for r in args[1:]:
            retest(r)
    else:
        for r in args or list(RUNS):
            run(r)
