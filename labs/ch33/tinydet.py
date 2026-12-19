"""TinyDet: a small one-stage detector in the style of YOLO (Labs 33.4 to 33.6).

Backbone   the first nine blocks of MobileNetV3-Small (torchvision), with ImageNet
           weights or random ones. The first layer's three colour filters are
           summed into one, because a thermal picture has one channel. Batch-norm
           statistics follow the data with momentum 0.1 (torchvision's 0.01 lagged
           so far behind in short training that validation scores jumped about).
Neck       the stride-16 features, upsampled, joined to the stride-8 features.
Head       for every 8 x 8 pixel cell: 1 objectness, 2 class scores and 4 box
           numbers (centre offset in the cell, log of width and height in cells).
Targets    each box is given to the cell holding its centre and to the two
           neighbouring cells nearest to it (the rule YOLOv5 uses).
Loss       focal loss for objectness over all cells; binary cross-entropy for the
           classes and L1 for the box on the assigned cells.
Decoding   score = objectness x class, threshold, non-maximum suppression (NMS).
Metrics    average precision (AP) at IoU 0.5, averaged over IoU 0.5 to 0.95, and
           "AP4px": a detection also counts if its centre is within 4 px of the
           fault's centre, whatever its IoU (for faults a few pixels wide).
"""
import math

import numpy as np
import torch
import torch.nn as nn
import torch.nn.functional as Fn
import torchvision
from torchvision.ops import sigmoid_focal_loss

STRIDE, NC = 8, 2
MEAN, STD = 0.45, 0.226                       # input scaling, as ImageNet's grey


class TinyDet(nn.Module):
    def __init__(self, pretrained=True):
        super().__init__()
        w = "IMAGENET1K_V1" if pretrained else None
        feats = torchvision.models.mobilenet_v3_small(weights=w).features
        rgb = feats[0][0]                     # Conv2d(3, 16, 3, stride 2)
        grey = nn.Conv2d(1, 16, 3, 2, 1, bias=False)
        grey.weight.data = rgb.weight.data.sum(1, keepdim=True)
        feats[0][0] = grey
        self.s8, self.s16 = feats[:4], feats[4:9]          # 24 and 48 channels
        self.neck = nn.Sequential(
            nn.Conv2d(72, 64, 3, padding=1, bias=False), nn.BatchNorm2d(64),
            nn.Hardswish(),
            nn.Conv2d(64, 64, 3, padding=1, bias=False), nn.BatchNorm2d(64),
            nn.Hardswish())
        self.head = nn.Conv2d(64, 1 + NC + 4, 1)
        nn.init.constant_(self.head.bias[0], -4.6)  # start: 1 % of cells objects
        for m in self.modules():              # torchvision's MobileNetV3 uses 0.01,
            if isinstance(m, nn.BatchNorm2d):  # too slow for a few hundred steps
                m.momentum = 0.1

    def forward(self, x):                     # x: (B, 1, H, W) scaled input
        a = self.s8(x)
        b = Fn.interpolate(self.s16(a), size=a.shape[-2:], mode="nearest")
        return self.head(self.neck(torch.cat([a, b], 1)))


def prep(u8):
    """8-bit thermal pictures (B, H, W) to the network's input tensor."""
    x = torch.as_tensor(np.array(u8), dtype=torch.float32) / 255
    return ((x - MEAN) / STD).unsqueeze(1)


def targets(labels, h, w):
    """Per-cell targets for one picture. Returns obj (Hc, Wc), weight (Hc, Wc),
    cls (NC, Hc, Wc), box (4, Hc, Wc); weight 0 marks cells to ignore."""
    hc, wc = h // STRIDE, w // STRIDE
    obj = np.zeros((hc, wc), np.float32)
    wgt = np.ones((hc, wc), np.float32)
    cls = np.zeros((NC, hc, wc), np.float32)
    box = np.zeros((4, hc, wc), np.float32)
    for lb in labels:
        x0, y0, x1, y1 = lb["box"]
        gx, gy = (x0 + x1) / 2 / STRIDE, (y0 + y1) / 2 / STRIDE
        i, j = int(gx), int(gy)
        cells = [(i, j), (i - 1 if gx - i < 0.5 else i + 1, j),
                 (i, j - 1 if gy - j < 0.5 else j + 1)]
        for ci, cj in cells:
            if not (0 <= ci < wc and 0 <= cj < hc):
                continue
            if lb.get("vis", 1.0) < 0.5:      # mostly outside: neither yes nor no
                wgt[cj, ci] = 0.0
                continue
            obj[cj, ci] = 1.0
            cls[lb["cls"], cj, ci] = 1.0
            box[:, cj, ci] = (gx - ci, gy - cj,
                              math.log(max(x1 - x0, 1.0) / STRIDE),
                              math.log(max(y1 - y0, 1.0) / STRIDE))
    return obj, wgt, cls, box


def loss_fn(out, obj, wgt, cls, box):
    """Total loss and its three parts for a batch."""
    pos = obj > 0.5
    npos = max(int(pos.sum()), 1)
    l_obj = (sigmoid_focal_loss(out[:, 0], obj, reduction="none") * wgt).sum() / npos
    if pos.any():
        pc = out[:, 1:1 + NC].permute(0, 2, 3, 1)[pos]
        l_cls = Fn.binary_cross_entropy_with_logits(pc, cls.permute(0, 2, 3, 1)[pos])
        pb = out[:, 1 + NC:].permute(0, 2, 3, 1)[pos]
        tb = box.permute(0, 2, 3, 1)[pos]
        xy = torch.sigmoid(pb[:, :2]) * 2 - 0.5
        l_box = Fn.l1_loss(xy, tb[:, :2]) + Fn.l1_loss(pb[:, 2:], tb[:, 2:])
    else:
        l_cls = l_box = out.sum() * 0
    return l_obj + l_cls + l_box, (l_obj.item(), l_cls.item(), l_box.item())


def decode(out, conf=0.05, iou=0.5, top=300):
    """Head output (7, Hc, Wc) as a NumPy array to detections: an (N, 6) array of
    x0, y0, x1, y1, score, class, after per-class NMS."""
    o = 1 / (1 + np.exp(-out[:3]))
    score = o[0][None] * o[1:3]                       # (NC, Hc, Wc)
    c, jj, ii = np.nonzero(score > conf)
    if len(c) == 0:
        return np.zeros((0, 6), np.float32)
    s = score[c, jj, ii]
    if len(s) > top:
        k = np.argsort(-s)[:top]
        c, jj, ii, s = c[k], jj[k], ii[k], s[k]
    dx = 2 / (1 + np.exp(-out[3, jj, ii])) - 0.5
    dy = 2 / (1 + np.exp(-out[4, jj, ii])) - 0.5
    cx, cy = (ii + dx) * STRIDE, (jj + dy) * STRIDE
    bw = np.exp(np.clip(out[5, jj, ii], -4, 6)) * STRIDE
    bh = np.exp(np.clip(out[6, jj, ii], -4, 6)) * STRIDE
    d = np.stack([cx - bw / 2, cy - bh / 2, cx + bw / 2, cy + bh / 2, s, c], 1)
    keep = []
    for k in range(NC):
        idx = np.nonzero(d[:, 5] == k)[0]
        keep += list(idx[nms(d[idx, :4], d[idx, 4], iou)])
    return d[keep].astype(np.float32)


def box_iou(a, b):
    """IoU between every box in a (N, 4) and every box in b (M, 4)."""
    lt = np.maximum(a[:, None, :2], b[None, :, :2])
    rb = np.minimum(a[:, None, 2:4], b[None, :, 2:4])
    inter = np.prod(np.clip(rb - lt, 0, None), axis=2)
    aa = np.prod(a[:, 2:4] - a[:, :2], 1)
    ab = np.prod(b[:, 2:4] - b[:, :2], 1)
    return inter / (aa[:, None] + ab[None, :] - inter + 1e-9)


def nms(boxes, scores, iou=0.5):
    """Greedy NMS: keep the best box, drop boxes overlapping it, repeat."""
    order = np.argsort(-scores)
    keep = []
    while len(order):
        k = order[0]
        keep.append(k)
        if len(order) == 1:
            break
        o = box_iou(boxes[k:k + 1], boxes[order[1:]])[0]
        order = order[1:][o < iou]
    return np.array(keep, int)


def centre_match(a, b, px):
    """A similarity like IoU but from centre distance: 1 at 0 px, 0.5 at `px`."""
    ca = (a[:, None, :2] + a[:, None, 2:4]) / 2
    cb = (b[None, :, :2] + b[None, :, 2:4]) / 2
    return 1 - 0.5 * np.hypot(*(ca - cb).transpose(2, 0, 1)) / px


def evaluate(dets, labels, iou_thr=0.5, dist_px=None):
    """Precision-recall per class over a set of pictures. dets: list of (N, 6)
    arrays; labels: list of label lists. A detection matches a fault of its class
    if IoU >= iou_thr (with dist_px: IoU >= 0.5 or centres within dist_px).
    Boxes less than half visible are ignore regions: a detection on one counts
    neither way. Returns {class: dict(ap, precision, recall, scores, n_gt)}."""
    sim = (lambda a, b: np.maximum(box_iou(a, b), centre_match(a, b, dist_px))) \
        if dist_px else box_iou
    thr = 0.5 if dist_px else iou_thr
    res = {}
    for k in range(NC):
        rows, n_gt = [], 0
        for d, lab in zip(dets, labels):
            gt = np.array([lb["box"] for lb in lab if lb["cls"] == k
                           and lb.get("vis", 1) >= 0.5]).reshape(-1, 4)
            ign = np.array([lb["box"] for lb in lab if lb["cls"] == k
                            and lb.get("vis", 1) < 0.5]).reshape(-1, 4)
            n_gt += len(gt)
            dk = d[d[:, 5] == k]
            dk = dk[np.argsort(-dk[:, 4])]
            used = np.zeros(len(gt), bool)
            ious = sim(dk[:, :4], gt) if len(gt) else np.zeros((len(dk), 0))
            iig = sim(dk[:, :4], ign) if len(ign) else np.zeros((len(dk), 0))
            for n in range(len(dk)):
                m = -1
                if ious.shape[1]:
                    cand = np.where(~used, ious[n], -1)
                    if cand.max() >= thr:
                        m = int(cand.argmax())
                if m >= 0:
                    used[m] = True
                    rows.append((dk[n, 4], 1))
                elif iig.shape[1] and iig[n].max() >= 0.3:
                    continue
                else:
                    rows.append((dk[n, 4], 0))
        rows.sort(key=lambda r: -r[0])
        tp = np.cumsum([r[1] for r in rows]) if rows else np.zeros(0)
        fp = np.cumsum([1 - r[1] for r in rows]) if rows else np.zeros(0)
        rec = tp / max(n_gt, 1)
        prec = tp / np.maximum(tp + fp, 1)
        res[k] = dict(ap=ap_area(rec, prec), precision=prec, recall=rec,
                      scores=np.array([r[0] for r in rows]), n_gt=n_gt)
    return res


def ap_area(rec, prec):
    """Area under the precision-recall curve, precision made non-increasing."""
    if len(rec) == 0:
        return 0.0
    r = np.concatenate([[0], rec, [rec[-1]]])
    p = np.concatenate([[1], prec, [0]])
    p = np.maximum.accumulate(p[::-1])[::-1]
    return float(np.sum((r[1:] - r[:-1]) * p[1:]))


def ap_summary(dets, labels):
    """AP50 per class, mAP50, mAP50-95 (mean over classes and IoU 0.5..0.95), and
    AP within 4 px per class."""
    r50 = evaluate(dets, labels, 0.5)
    r4 = evaluate(dets, labels, dist_px=4.0)
    m5095 = np.mean([np.mean([v["ap"] for v in evaluate(dets, labels, t).values()])
                     for t in np.arange(0.5, 0.96, 0.05)])
    return dict(ap50=[round(r50[k]["ap"], 4) for k in range(NC)],
                map50=round(float(np.mean([r50[k]["ap"] for k in range(NC)])), 4),
                map5095=round(float(m5095), 4),
                ap4px=[round(r4[k]["ap"], 4) for k in range(NC)])
