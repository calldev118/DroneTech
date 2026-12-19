# Chapter 33 labs: AI and deep learning on the edge

Everything runs on a CPU, two threads at a time, in its own environment.

## Set up once

```bash
python3 -m venv tools/ml/venv
tools/ml/venv/bin/pip install --index-url https://download.pytorch.org/whl/cpu torch torchvision
tools/ml/venv/bin/pip install onnx onnxruntime opencv-python-headless scipy
export TORCH_HOME=$PWD/tools/cache/torch     # keep downloaded weights inside the book
```

The book used PyTorch 2.16.0 (CPU), torchvision 0.29.2, ONNX 1.23.2, ONNX Runtime
1.32.0, OpenCV 5.1.0 and SciPy 1.18.1 with Python 3.13. About 1.5 GB. The first runs
download MobileNetV3-Small (10 MB), ResNet-18 (45 MB) and Faster R-CNN MobileNetV3-Large
FPN (74 MB) ImageNet/COCO weights from download.pytorch.org into `tools/cache/torch`.

## Run, in this order (from the book's root folder, `nice -n 15` on a shared machine)

| Lab | Command | Time | Writes |
|---|---|---|---|
| 33.3 | `tools/ml/venv/bin/python labs/ch33/dataset_lab.py` | 25 s | `cache/*.npy` (276 MB, not in git), `results/dataset.json`, `dataset_card.md`, `dataset_samples.npz` |
| 33.1 | `... labs/ch33/learn_lab.py` | 20 s | `results/learn.json`, `learn_curves.npz` |
| 33.2 | `... labs/ch33/conv_lab.py` | 2 min | `results/conv.json`, `conv_figs.npz` |
| 33.4 | `... labs/ch33/train_lab.py` | 25 min | `results/train_*.json`, `pr_main.npz`, `tinydet_main.pt`, `tinydet_tuneB.pt` |
| 33.5 | `... labs/ch33/deploy_lab.py` | 4 min | `results/deploy.json`, `tinydet.onnx`, `tinydet_int8.onnx` |
| 33.6 | `... labs/ch33/track_lab.py` | 1 min | `results/track.json`, `track_map.npz` |
| checks | `... labs/ch33/check_tools.py` | 5 s | prints 56 checks |

Lab 33.3 comes first because every other lab reads its pictures (`dataset_lab.load()`
builds them again if `cache/` was deleted). `train_lab.py main` (or any run name) trains
one run; `train_lab.py retest main` tests a saved run again. The
`tuneBonly` result in `results/` came from the same code before `tuneB` gained its
old pictures.

## Files

| File | What it is |
|---|---|
| `thermal.py` | The simulated thermal camera and solar plants: `Plant`, `render()`, `random_view()`, `pixel_to_ground()` |
| `tinydet.py` | TinyDet, the YOLO-style detector: model, targets, loss, decoding with NMS, AP |
| `learn_lab.py` | Lab 33.1: one neuron and a 32-neuron network in NumPy |
| `conv_lab.py` | Lab 33.2: Conv2d against OpenCV, ResNet-18's filters, TinyDet's cost, a COCO detector on real drone photos |
| `dataset_lab.py` | Lab 33.3: the dataset, its statistics and its card |
| `train_lab.py` | Lab 33.4: five training runs and their tests |
| `deploy_lab.py` | Lab 33.5: ONNX export, 8-bit quantisation, timing |
| `track_lab.py` | Lab 33.6: a survey flight, tracking, counting and mapping |
| `check_tools.py` | Section 33.9: checks of the chapter's numbers against the sources and each other |
| `sources/web-facts.md` | Every fact taken from the web, with its source and quotation |

## Results on the book's server (Intel Xeon 2.2 GHz, AVX2, 2 threads)

| Lab | Result |
|---|---|
| 33.1 | One neuron 90.0 % (recall 0.605) at step 1/lambda_max = 1/212.5; 32 neurons 99.0 % at learning rate 0.3; 40 patches: 100 % training, 82.9 % validation |
| 33.2 | Conv2d = OpenCV filter2D exactly; TinyDet 269,279 weights, 0.609 GMAC; COCO Faster R-CNN loses cars below about 28 px and people below 36 px |
| 33.3 | 480 training pictures, 1,861 hot cells (2.9-5.2 px across), 466 substrings |
| 33.4 | testA mAP50: main 0.915, scratch 0.722, few 0.597, fewscratch 0.153; style B 0.838; fine-tuned: substrings found 0.891 -> 0.947, hot-cell AP50 0.798 -> 0.728 |
| 33.5 | All-8-bit mAP50 0.028; mixed (19 of 39 convolutions in float) 0.912 vs 0.915; 2 threads: PyTorch 30.8 ms, ONNX float 12.8 ms, mixed 8-bit 14.1 ms |
| 33.6 | 56 faults, 749 detections; picture tracking 0 found; ground + RTK 55 found, 1 twice, 0.14 m; ground + GNSS 56 found, 17 twice, 1.02 m |

## Notes

- Simulated data: the plants, faults and camera are ASSUMED (see `thermal.py`); nothing
  here judges a real plant. `results/dataset_card.md` lists the known gaps.
- Real photographs: `images/ch33/cars-nadir.jpg` and `beach-people.jpg` (CC0, Wikimedia
  Commons) for Lab 33.2.
- `torchvision`'s MobileNetV3 sets batch-norm momentum 0.01; TinyDet sets 0.1, because the
  slow running averages lagged far behind in a few hundred training steps (Section 33.4).
