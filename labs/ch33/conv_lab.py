"""Lab 33.2: a convolution layer is a filter bank, and a pretrained detector
meets the view from above.

    1. PyTorch's Conv2d with Sobel and Laplacian weights against OpenCV's
       filter2D on a thermal picture: the same numbers. Both compute
       correlation; true convolution flips the kernel first.
    2. The 64 first-layer filters of ResNet-18 trained on ImageNet (torchvision):
       edges, stripes and colour blobs that no one designed.
    3. TinyDet's cost: parameters and multiply-adds per stage for a 640 x 512
       picture, and the receptive field of one output cell, measured by
       back-propagating from that cell to the input.
    4. Faster R-CNN with a MobileNetV3 backbone, trained on COCO (everyday photos
       taken from eye level), on two real drone photos shrunk step by step, as if
       flown higher: how many cars and people it still finds, and how big they
       are in pixels.

Run:  tools/ml/venv/bin/python labs/ch33/conv_lab.py     (about 2 minutes; the first
      run downloads 45 MB and 74 MB of weights into tools/cache/torch)
Out:  results/conv.json, results/conv_figs.npz
"""
import json
import os
import sys
from pathlib import Path

import cv2
import numpy as np
import torch
import torch.nn.functional as Fn
import torchvision
from scipy.signal import convolve2d

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
import dataset_lab as ds  # noqa: E402
import tinydet as td  # noqa: E402

os.environ.setdefault("TORCH_HOME", str(ROOT / "tools" / "cache" / "torch"))
torch.set_num_threads(2)
OUT = HERE / "results"
SOBEL_X = np.array([[-1, 0, 1], [-2, 0, 2], [-1, 0, 1]], np.float32)
LAPLACE = np.array([[0, 1, 0], [1, -4, 1], [0, 1, 0]], np.float32)


def same_as_opencv(img):
    x = torch.as_tensor(img, dtype=torch.float32)[None, None]
    k = torch.as_tensor(np.stack([SOBEL_X, LAPLACE]))[:, None]
    y = Fn.conv2d(x, k, padding=1)[0].numpy()
    res = {}
    for i, (nm, ker) in enumerate((("sobel_x", SOBEL_X), ("laplace", LAPLACE))):
        cv = cv2.filter2D(img.astype(np.float32), -1, ker,
                          borderType=cv2.BORDER_CONSTANT)
        true_conv = convolve2d(img.astype(np.float32), ker, mode="same")
        res[nm] = dict(max_diff_opencv=float(np.abs(y[i] - cv).max()),
                       max_diff_true_convolution=float(np.abs(y[i] - true_conv).max()))
    return res, y


def cost(model, h=512, w=640):
    """Multiply-adds of every Conv2d for one picture, grouped by stage."""
    macs = {}

    def hook(name):
        def f(m, inp, out):
            k = m.kernel_size[0] * m.kernel_size[1] * m.in_channels // m.groups
            macs[name] = macs.get(name, 0) + out.numel() * k
        return f
    hs = []
    for stage in ("s8", "s16", "neck", "head"):
        for mod in getattr(model, stage).modules():
            if isinstance(mod, torch.nn.Conv2d):
                hs.append(mod.register_forward_hook(hook(stage)))
    with torch.no_grad():
        model.eval()(torch.zeros(1, 1, h, w))
    for x in hs:
        x.remove()
    params = {s: sum(p.numel() for p in getattr(model, s).parameters())
              for s in ("s8", "s16", "neck", "head")}
    return dict(macs_M={k: round(v / 1e6, 1) for k, v in macs.items()},
                total_GMAC=round(sum(macs.values()) / 1e9, 3), params=params,
                total_params=sum(params.values()))


def receptive_field(model):
    """Input pixels that change one output cell in the middle of the picture."""
    model.eval()
    x = torch.zeros(1, 1, 256, 256, requires_grad=True)
    out = model(x)
    out[0, 0, 16, 16].backward()
    g = x.grad[0, 0].abs().numpy()
    ys, xs = np.nonzero(g > g.max() * 1e-3)
    big = np.nonzero(g > g.max() * 0.1)
    return dict(full_px=int(xs.max() - xs.min() + 1),
                strong_px=int(big[1].max() - big[1].min() + 1)), g


def resnet_filters():
    m = torchvision.models.resnet18(weights="IMAGENET1K_V1")
    w = m.conv1.weight.detach().numpy()                     # (64, 3, 7, 7)
    return w


def coco_by_height(path, cls, scales):
    """Detections of one COCO class in a photo shrunk by each factor."""
    m = torchvision.models.detection.fasterrcnn_mobilenet_v3_large_fpn(
        weights="COCO_V1")
    m.eval()
    img = cv2.cvtColor(cv2.imread(str(path)), cv2.COLOR_BGR2RGB)
    rows, ref = [], None
    for s in scales:
        im = cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)
        m.transform.min_size = (im.shape[0],)           # no resizing inside
        m.transform.max_size = max(im.shape)
        x = torch.as_tensor(im).permute(2, 0, 1).float() / 255
        with torch.no_grad():
            o = m([x])[0]
        keep = (o["labels"] == cls) & (o["scores"] >= 0.5)
        b = o["boxes"][keep].numpy() / s                 # in full-size pixels
        if ref is None:
            ref = b
        found = 0
        if len(ref) and len(b):
            found = int((td.box_iou(ref, b).max(1) >= 0.3).sum())
        size = np.median(np.maximum(b[:, 2] - b[:, 0], b[:, 3] - b[:, 1]) * s) \
            if len(b) else 0.0
        rows.append(dict(scale=s, width_px=im.shape[1], n=int(len(b)),
                         of_full_size=found, median_long_side_px=round(float(size), 1)))
        print(path.name, rows[-1], flush=True)
    return rows, ref


def main():
    OUT.mkdir(exist_ok=True)
    imgs, meta = ds.load("val")
    img = np.asarray(imgs[0])
    res, figs = {}, {}
    res["conv_vs_opencv"], y = same_as_opencv(img)
    figs["thermal"], figs["sobel"], figs["laplace"] = img, y[0], y[1]
    figs["resnet_conv1"] = resnet_filters()
    torch.manual_seed(0)                       # the neck and head start random
    model = td.TinyDet(pretrained=True)
    res["tinydet"] = cost(model)
    res["receptive_field"], figs["rf"] = receptive_field(model)
    scales = (1.0, 0.5, 0.35, 0.25, 0.18, 0.125)
    photos = ROOT / "images" / "ch33"
    res["cars"], ref = coco_by_height(photos / "cars-nadir.jpg", 3, scales)
    figs["cars_ref"] = ref
    res["people"], ref = coco_by_height(photos / "beach-people.jpg", 1, scales)
    figs["people_ref"] = ref
    (OUT / "conv.json").write_text(json.dumps(res, indent=1))
    np.savez_compressed(OUT / "conv_figs.npz", **figs)
    print(json.dumps({k: res[k] for k in ("conv_vs_opencv", "tinydet",
                                          "receptive_field")}, indent=1))


if __name__ == "__main__":
    main()
