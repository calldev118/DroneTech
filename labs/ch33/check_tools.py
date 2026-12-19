"""Section 33.9: check the chapter's numbers against the sources and against each other.

    tools/ml/venv/bin/python labs/ch33/check_tools.py      # a few seconds (labs run once)

 1  the thermal camera: focal length in pixels, fields of view, GSD and overlap by hand
    against thermal.py
 2  the dataset: counts, sizes in pixels, the labelling-time sum (Lab 33.3)
 3  learning: the step-size limit, the neuron and the network, the gradient check,
    overfitting on 40 patches, the worked example's counts (Lab 33.1)
 4  convolution: Conv2d equals OpenCV, not true convolution; TinyDet's size and cost;
    the depthwise and layer sums by hand; the COCO detector losing small objects
    (Lab 33.2)
 5  training: transfer learning helps, more with fewer pictures; the new site costs
    accuracy; fine-tuning helps one class and hurts another; the operating points and
    their costs (Lab 33.4)
 6  deployment: ONNX gives PyTorch's numbers; all-8-bit fails and why; mixed
    precision's accuracy, size and timing (Lab 33.5)
 7  tracking: counting, duplicates, and the map error with RTK and GNSS (Lab 33.6)
 8  the quotations and facts from the web used in the text are in the saved sources
"""
import json
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RES, SRC = HERE / "results", HERE / "sources"
sys.path.insert(0, str(HERE))
OK = []


def check(name, cond, detail=""):
    OK.append(bool(cond))
    print(f"{'PASS' if cond else 'FAIL'}  {name}" + (f"   [{detail}]" if detail else ""))


def j(name):
    return json.loads((RES / name).read_text())


def has(*texts):
    t = " ".join((SRC / "web-facts.md").read_text().split())
    return all(" ".join(x.split()) in t for x in texts)


def camera():
    import thermal as th
    f = 13e-3 / 12e-6
    check("1 focal length 13 mm / 12 um = 1083.3 px", abs(th.F - f) < 0.1, f"{th.F:.1f}")
    hf, vf = (2 * math.degrees(math.atan(n / 2 / f)) for n in (640, 512))
    check("1 field of view 32.9 x 26.6 deg", round(hf, 1) == 32.9 and round(vf, 1) == 26.6,
          f"{hf:.2f} x {vf:.2f}")
    check("1 GSD at 30 m 2.77 cm; at 25 m 2.31 cm",
          round(100 * 30 / f, 2) == 2.77 and round(100 * 25 / f, 2) == 2.31)
    ov = 1 - 1.0 / (512 * 25 / f)
    check("1 overlap along the track at 25 m, 1 m a picture: 92 %", round(100 * ov) == 92,
          f"{100 * ov:.1f} %")
    lv = (th.HI - th.LO) / 255
    check("1 0.235 deg C per grey level", round(lv, 3) == 0.235, f"{lv:.4f}")
    check("1 half-cell 18.9 x 9.5 cm; 3 px short side from 34.3 m",
          round(113.4 / 6, 1) == 18.9 and round(227.8 / 24, 1) == 9.5
          and round(0.095 / 3 * f, 1) == 34.3)


def dataset():
    d = j("dataset.json")
    tr = d["train"]
    check("2 training set: 480 pictures, 1,861 hot cells, 466 substrings",
          (tr["pictures"], *tr["objects"]) == (480, 1861, 466),
          f"{tr['pictures']}, {tr['objects']}")
    t = (1861 + 466) * 5 + 480 * 10
    check("2 labelling time 16,435 s = 4.6 h", t == 16435 and round(t / 3600, 1) == 4.6)
    hs = tr["hotcell"]["short_px"]
    check("2 hot cells 2.9 to 5.2 px across (5 to 95 %)", hs[0] == 2.9 and hs[2] == 5.2,
          f"{hs}")
    check("2 new site: 80 style-B test pictures; 20 labelled for fine-tuning",
          d["testB"]["pictures"] == 80 and d["fewB"]["pictures"] == 20)


def learning():
    r = j("learn.json")
    lam = r["lambda_max"]
    check("3 lambda_max 212.5; LMS limit 2/lambda 0.0094; one neuron about 8/lambda 0.038",
          lam == 212.5 and round(2 / lam, 4) == 0.0094 and round(8 / lam, 3) == 0.038)
    check("3 neuron at lr 0.5 oscillates (loss above 6), at 1/lambda learns (val 0.900)",
          r["neuron_lr0.5"]["train_loss_max"] > 6 and r["neuron"]["val_acc"] == 0.9004)
    n, pos = r["val"]
    tp = round(r["neuron"]["recall"] * pos)
    fp = round(tp / r["neuron"]["precision"] - tp)
    acc = (n - (pos - tp) - fp) / n
    check("3 worked example: 713 patches, 167 yes; neuron TP 101, FN 66, FP 5, 90.0 %",
          (n, pos, tp, pos - tp, fp) == (713, 167, 101, 66, 5) and round(100 * acc, 1) == 90.0,
          f"{tp}, {fp}, {acc:.4f}")
    check("3 'always no' 76.6 % = 546/713", round(100 * (n - pos) / n, 1) == 76.6
          and r["always_no_acc"] == 0.7658)
    m = r["lr"]
    check("3 network: 98.3 % at 0.03, 99.0 % at 0.3, 93.3 % at 0.003, blows up at 3",
          (m["0.03"]["val_acc"], m["0.3"]["val_acc"], m["0.003"]["val_acc"])
          == (0.9832, 0.9902, 0.9327) and m["3.0"]["val_acc"] == r["always_no_acc"])
    check("3 network at 0.3: precision 1.000, recall 0.958 (TP 160, FN 7)",
          r["mlp"]["precision"] == 1.0 and round(r["mlp"]["recall"] * pos) == 160)
    check("3 gradient check below 1e-8", r["grad_check_worst_rel_error"] < 1e-8,
          f"{r['grad_check_worst_rel_error']:.2e}")
    s = r["small"]
    check("3 40 patches: 100 % training, 83 % validation; best val loss 0.40 at pass 11, "
          "1.34 at the end", s["final_train_acc"] == 1.0 and round(s["final_val_acc"], 2)
          == 0.83 and round(s["best_val_loss"], 2) == 0.40 and s["best_epoch"] == 11
          and round(s["final_val_loss"], 2) == 1.34)
    p = 1 / (1 + math.exp(-0.4))
    check("3 check-yourself neuron: p = 0.599; F1 of 45 found, 30 false = 0.72",
          round(p, 3) == 0.599 and round(2 * 0.6 * 0.9 / 1.5, 2) == 0.72)


def convolution():
    c = j("conv.json")
    cv = c["conv_vs_opencv"]
    check("4 Conv2d equals OpenCV filter2D (correlation) for Sobel and Laplace",
          all(v["max_diff_opencv"] < 1e-3 for v in cv.values()), f"{cv}")
    check("4 true convolution flips Sobel (differs) but not the symmetric Laplace",
          cv["sobel_x"]["max_diff_true_convolution"] > 1
          and cv["laplace"]["max_diff_true_convolution"] < 1e-3)
    t = c["tinydet"]
    check("4 TinyDet: 269,279 parameters", t["total_params"] == 269279, f"{t['total_params']}")
    full = 5120 * 64 * 576
    sep = 5120 * 64 * 9 + 5120 * 64 * 64
    check("4 depthwise example: 188.7 M against 23.9 M, 7.9 times",
          round(full / 1e6, 1) == 188.7 and round(sep / 1e6, 1) == 23.9
          and round(full / sep, 1) == 7.9)
    check("4 3 x 3, 24 -> 48: 10,368 weights, 53.1 M on 80 x 64",
          9 * 24 * 48 == 10368 and round(10368 * 5120 / 1e6, 1) == 53.1)
    for key in ("cars", "people"):
        rows = c[key]
        small = [r for r in rows if r["n"] and r["median_long_side_px"] < 15]
        check(f"4 COCO detector loses {key} as they shrink",
              rows[-1]["of_full_size"] < 0.5 * rows[0]["n"]
              and all(r["of_full_size"] <= rows[0]["n"] for r in rows),
              "; ".join(f"{r['median_long_side_px']} px: {r['of_full_size']}/{rows[0]['n']}"
                        for r in rows) + f" (small {len(small)})")


def training():
    R = {r: j(f"train_{r}.json") for r in ("main", "scratch", "few", "fewscratch", "tuneB",
                                            "tuneBonly")}
    m = {r: R[r]["testA"]["map50"] for r in R}
    check("5 testA mAP50: main 0.915, scratch 0.722, few 0.597, fewscratch 0.153",
          [round(m[r], 3) for r in ("main", "scratch", "few", "fewscratch")]
          == [0.915, 0.722, 0.597, 0.153], f"{m}")
    check("5 the ImageNet start helps more with 48 pictures than with 480",
          m["few"] - m["fewscratch"] > m["main"] - m["scratch"])
    check("5 the 'same' pictures score no better than new plants (0.904 vs 0.915)",
          R["main"]["same"]["map50"] <= m["main"])
    a, b = R["main"]["testA"]["map50"], R["main"]["testB"]["map50"]
    check("5 the new site (style B) costs main about 8 points of mAP50",
          0.05 < a - b < 0.11, f"{a} -> {b}")
    t, mb = R["tuneB"], R["main"]["testB"]
    check("5 fine-tuning raises substrings found on B (4 px) 0.891 -> 0.947, keeps hot cells",
          round(mb["ap4px"][1], 3) == 0.891 and round(t["testB"]["ap4px"][1], 3) == 0.947
          and t["testB"]["ap4px"][0] >= mb["ap4px"][0] - 0.01
          and t["testA"]["ap4px"][0] >= R["main"]["testA"]["ap4px"][0] - 0.01)
    check("5 ... but lowers hot-cell AP50 on B (0.798 -> 0.728) and mAP50 (to 0.817)",
          round(mb["ap50"][0], 3) == 0.798 and round(t["testB"]["ap50"][0], 3) == 0.728
          and round(t["testB"]["map50"], 3) == 0.817)
    th = R["main"]["thresholds_px4"]["0"]
    check("5 4-px thresholds from validation: 98 % recall below best F1", th["r98"] < th["f1"],
          f"{th}")
    import numpy as np
    d = np.load(RES / "pr_main.npz")
    n = int(d["n_true0"])
    counts = {}
    for op in ("f1", "r98"):
        i = np.nonzero(d["px4_scores0"] >= th[op])[0][-1]
        tp = int(round(d["px4_recall0"][i] * n))
        counts[op] = (tp, n - tp, int(round(tp / d["px4_precision0"][i] - tp)))
    check("5 testA's 471 hot cells: best F1 446/25/28, 98 % recall 468/3/172",
          n == 471 and counts == {"f1": (446, 25, 28), "r98": (468, 3, 172)}, f"{counts}")
    cost = {k: v[1] * 2000 + v[2] * 200 for k, v in counts.items()}
    check("5 cost: Rs 55,600 against Rs 40,400; break-even 6.5 false alarms a miss",
          cost == {"f1": 55600, "r98": 40400} and round(144 / 22, 1) == 6.5)
    import tinydet as td
    bn = [mm.momentum for mm in td.TinyDet(pretrained=False).modules()
          if mm.__class__.__name__ == "BatchNorm2d"]
    check("5 TinyDet's batch norms use momentum 0.1", set(bn) == {0.1}, f"{len(bn)} layers")


def deployment():
    d = j("deploy.json")
    md = d["max_diff"]
    check("6 ONNX Runtime and OpenCV DNN give PyTorch's outputs (within 1e-4)",
          md["onnx_fp32"] < 1e-4 and md["opencv_dnn"] < 1e-4,
          f"{md['onnx_fp32']:.1e}, {md['opencv_dnn']:.1e}")
    a = d["testA"]
    check("6 every operation in 8 bits fails: mAP50 0.028, output off by 9.6",
          a["int8_all"]["map50"] < 0.05 and md["onnx_int8_all"] > 9)
    r = d["first_layer_ranges"]
    step = (max(x[1] for x in r) - min(x[0] for x in r)) / 255
    check("6 first layer: channel 11 spans -316 to 178; one 8-bit step 1.9",
          r[11] == [-315.66, 177.61] and round(step, 1) == 1.9, f"{step:.2f}")
    check("6 mixed precision: 19 of 39 convolutions in float, 73 % of MACs in 8 bits",
          len(d["kept_float"]) == 19 and len(d["sensitivity"]) == 39
          and d["int8_share_of_macs"] == 0.732)
    check("6 mixed 8-bit loses at most 0.02 mAP50 on testA (R205): 0.915 -> 0.912",
          a["fp32"]["map50"] - a["int8"]["map50"] <= 0.02
          and round(a["int8"]["map50"], 3) == 0.912)
    s = d["size_kB"]
    check("6 mixed 8-bit file about half of float32's", 0.45 < s["int8"] / s["fp32"] < 0.6,
          f"{s}")
    ms = d["ms_per_picture"]
    check("6 one thread fast enough for 5 pictures a second (< 200 ms)",
          max(ms["onnx_fp32_1t"], ms["onnx_int8_1t"]) < 200, f"{ms}")
    check("6 ONNX Runtime about 2.4 times faster than PyTorch on two threads",
          2.0 < ms["pytorch_2t"] / ms["onnx_fp32_2t"] < 3.0,
          f"{ms['pytorch_2t'] / ms['onnx_fp32_2t']:.2f}")


def tracking():
    t = j("track.json")
    g, r = t["ground_gnss"], t["ground_rtk"]
    check("7 260 pictures, 56 faults, 749 detections of which 6 false",
          (t["pictures"], r["faults_in_survey"], t["naive"], t["false_detections"])
          == (260, 56, 749, 6))
    check("7 picture tracking: 0 found; with camera motion removed 47, 15 twice",
          t["image"]["found"] == 0 and (t["image_cmc"]["found"],
                                        t["image_cmc"]["duplicates"]) == (47, 15))
    check("7 ground, RTK: 55 found, 1 twice, 1 false; map 0.14 m median, 0.23 m p95",
          (r["found"], r["duplicates"], r["false_tracks"]) == (55, 1, 1)
          and round(r["map_error_m"]["median"], 2) == 0.14
          and round(r["map_error_m"]["p95"], 2) == 0.23, f"{r}")
    check("7 ground, GNSS: 56 found, 17 twice; map 1.02 m median, 2.08 m p95",
          (g["found"], g["duplicates"]) == (56, 17)
          and round(g["map_error_m"]["median"], 2) == 1.02
          and round(g["map_error_m"]["p95"], 2) == 2.08, f"{g}")
    import thermal as th
    px = 1.0 / (25 / th.F)
    check("7 1 m between pictures is 43 px at 25 m; 0.3 deg is 13 cm",
          round(px) == 43 and round(25 * math.tan(math.radians(0.3)), 2) == 0.13)


def sources():
    check("8 Monviso facts and quotations", has(
        '"an orthopedic surgeon from Liguria"', "3,841 m", '"On September 14, 2024"',
        '"183 hectares on the dangerous North Face"', '"2,600 images in just five hours"',
        "enhanced ... over the past year and a half to recognize colors and",
        '"analyzed these many images in a single afternoon"',
        '"could have taken humans months"',
        "a tiny, anomalous cluster of bright red pixels against the grey",
        "3,150m in the steep and narrow Perotti Canal", '"within three days',
        "incorporate these complex analyses directly on the board of the drones"))
    check("8 hardware: AI HAT+ 13/26 TOPS, AI HAT+ 2 40 TOPS INT4, Jetson 67 TOPS $249",
          has("13 TOPS", "26 TOPS", '"40 TOPS (INT4)"', "67 TOPS", "$249"))
    check("8 papers: YOLO 45 fps, COCO 2.5 M/328k, ResNet 152, SORT 260 Hz, SAM 1B/11M",
          has('"45 frames per second"', '"2.5 million labeled instances in 328k images"',
              '"up to 152 layers"', '"updates at a rate of 260 Hz"',
              '"1B masks and 11M images"', '"72.1% mAP on VOC2007 test at 58 FPS"'))
    check("8 Cortex-A76 dot product: reported, not confirmed in Arm's manual (ASSUMED)",
          has("Cortex-A76", "asimddp"))
    check("8 law and standard: DPDP Rules phase-in, IEC TS 62446-3's matrix",
          has('"an eighteen-month period for phased', '"a matrix for',
              "notified on 13 November 2025"))
    check("8 YOLOv5's target rule and Ultralytics' licence",
          has("`g = 0.5  # bias`", "GNU AGPL v3", '"Ultralytics Enterprise License"'))
    try:
        from torchvision.models import MobileNet_V3_Small_Weights as W
        n = len(W.IMAGENET1K_V1.meta["categories"])
    except ImportError:
        n = 0
    check("8 ImageNet weights name 1,000 classes", n == 1000, f"{n}")


if __name__ == "__main__":
    for part in (camera, dataset, learning, convolution, training, deployment, tracking,
                 sources):
        try:
            part()
        except FileNotFoundError as e:
            check(f"{part.__name__}: results missing (run the lab first)", False, str(e))
    print(f"\n{sum(OK)} of {len(OK)} checks pass")
    sys.exit(0 if all(OK) else 1)
