"""Lab 33.5: from a PyTorch model to a small, fast file for the companion computer.

    1. Export TinyDet (Lab 33.4's main run) to ONNX, and check that ONNX Runtime
       gives the same numbers as PyTorch.
    2. Quantise it to 8-bit integers (static, QDQ, weights per channel) with 40
       validation pictures to calibrate the activation ranges: first everything
       (which fails), then, after quantising one convolution at a time to find
       the sensitive ones, only the convolutions that can take it.
    3. Measure on this computer, 1 and 2 threads: time per 640 x 512 picture
       (median of 40 runs), file size, and the accuracy on the test plants.
    4. Load the same ONNX file in OpenCV's DNN module, a third runtime.
The book's server is an Intel Xeon at 2.2 GHz (AVX2, no 8-bit dot-product
instructions); a Raspberry Pi 5 or an accelerator must be measured on itself
with the same script.

Run:  tools/ml/venv/bin/python labs/ch33/deploy_lab.py      (about 4 minutes)
Out:  results/deploy.json, results/tinydet.onnx, results/tinydet_int8.onnx
"""
import json
import sys
import time
from pathlib import Path

import cv2
import numpy as np
import onnxruntime as ort
import torch
from onnxruntime.quantization import (CalibrationDataReader, QuantFormat, QuantType,
                                      quantize_static)
from onnxruntime.quantization.shape_inference import quant_pre_process

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import dataset_lab as ds  # noqa: E402
import tinydet as td  # noqa: E402

torch.set_num_threads(2)
OUT = HERE / "results"
FP32, INT8 = OUT / "tinydet.onnx", OUT / "tinydet_int8.onnx"
ALL8 = HERE / "cache" / "tinydet_int8_all.onnx"     # every operation in 8 bits (fails)
LIMIT = 0.25            # a convolution that alone moves the output more stays in float


def export(model):
    x = torch.zeros(1, 1, 512, 640)
    torch.onnx.export(model, x, str(FP32), input_names=["thermal"],
                      output_names=["cells"], opset_version=17, dynamo=False)


class Calib(CalibrationDataReader):
    """Feeds pictures so the quantiser can see the range of every activation."""

    def __init__(self, imgs):
        self.it = iter([{"thermal": td.prep(np.asarray(im)[None]).numpy()}
                        for im in imgs])

    def get_next(self):
        return next(self.it, None)


def session(path, threads):
    so = ort.SessionOptions()
    so.intra_op_num_threads, so.inter_op_num_threads = threads, 1
    return ort.InferenceSession(str(path), so, providers=["CPUExecutionProvider"])


def latency(fn, x, n=40):
    for _ in range(5):
        fn(x)
    t = []
    for _ in range(n):
        t0 = time.perf_counter()
        fn(x)
        t.append(time.perf_counter() - t0)
    return round(1000 * float(np.median(t)), 1)


def accuracy(run, imgs, meta):
    dets = [td.decode(run(td.prep(np.asarray(im)[None]).numpy())[0]) for im in imgs]
    return td.ap_summary(dets, [m["labels"] for m in meta])


def conv_names(path):
    import onnx
    return [n.name for n in onnx.load(str(path)).graph.node if n.op_type == "Conv"]


def conv_macs(path):
    """Multiply-adds of each Conv, from the shapes that quant_pre_process inferred."""
    import onnx
    m = onnx.load(str(path))
    shp = {v.name: [d.dim_value for d in v.type.tensor_type.shape.dim]
           for v in list(m.graph.value_info) + list(m.graph.output)}
    w = {t.name: list(t.dims) for t in m.graph.initializer}
    return {n.name: int(np.prod(shp[n.output[0]]) * np.prod(w[n.input[1]][1:]))
            for n in m.graph.node if n.op_type == "Conv"}


def quantise(pre, out, imgs, **kw):
    quantize_static(str(pre), str(out), Calib(imgs), quant_format=QuantFormat.QDQ,
                    per_channel=True, activation_type=QuantType.QUInt8,
                    weight_type=QuantType.QInt8, **kw)


def sensitivity(pre, imgs, x, ref):
    """Quantise one convolution at a time; how far does the output move?"""
    convs, tmp, out = conv_names(pre), OUT / "tinydet_one.onnx", {}
    for c in convs:
        quantise(pre, tmp, imgs[:10], op_types_to_quantize=["Conv"],
                 nodes_to_exclude=[d for d in convs if d != c])
        y = session(tmp, 2).run(None, {"thermal": x})[0]
        out[c] = round(float(np.abs(y - ref).max()), 3)
    tmp.unlink()
    return out


def first_layer_ranges(model, imgs):
    """Each output channel's range after the first convolution and batch norm: the
    tensor that one 8-bit scale must cover."""
    first = model.s8[0]
    with torch.no_grad():
        y = first[1](first[0](td.prep(np.asarray(imgs[:8]))))
    return [[round(a, 2), round(b, 2)] for a, b in zip(y.amin((0, 2, 3)).tolist(),
                                                      y.amax((0, 2, 3)).tolist())]


def main():
    model = td.TinyDet(pretrained=False)
    model.load_state_dict(torch.load(OUT / "tinydet_main.pt"))
    model.eval()
    export(model)
    vimgs, _ = ds.load("val")
    pre = OUT / "tinydet_pre.onnx"
    quant_pre_process(str(FP32), str(pre))
    x = td.prep(np.asarray(vimgs[0])[None])
    with torch.no_grad():
        ref = model(x).numpy()
    x = x.numpy()
    # 1. the obvious way: every operation in 8 bits
    quantise(pre, ALL8, vimgs[:40])
    # 2. find the layers that cannot take it, keep those (and all activations) in float
    sens = sensitivity(pre, vimgs, x, ref)
    keep = [c for c, e in sens.items() if e > LIMIT]
    quantise(pre, INT8, vimgs[:40], op_types_to_quantize=["Conv"], nodes_to_exclude=keep)
    macs = conv_macs(pre)
    pre.unlink()
    res = dict(sensitivity=sens, kept_float=keep, limit=LIMIT,
               first_layer_ranges=first_layer_ranges(model, vimgs),
               int8_share_of_macs=round(sum(v for k, v in macs.items() if k not in keep)
                                        / sum(macs.values()), 3),
               size_kB=dict(pytorch=round((OUT / "tinydet_main.pt").stat().st_size / 1024),
                            fp32=round(FP32.stat().st_size / 1024),
                            int8_all=round(ALL8.stat().st_size / 1024),
                            int8=round(INT8.stat().st_size / 1024)))
    s32, sall, s8 = session(FP32, 2), session(ALL8, 2), session(INT8, 2)
    res["max_diff"] = dict(output_range=float(np.abs(ref).max()))
    for nm, s in (("onnx_fp32", s32), ("onnx_int8_all", sall), ("onnx_int8", s8)):
        res["max_diff"][nm] = float(np.abs(s.run(None, {"thermal": x})[0] - ref).max())
    net = cv2.dnn.readNetFromONNX(str(FP32))
    net.setInput(x)
    try:
        res["max_diff"]["opencv_dnn"] = float(np.abs(net.forward() - ref).max())
    except cv2.error as e:                     # report, do not hide, a failure
        res["max_diff"]["opencv_dnn"] = f"failed: {str(e)[:120]}"
    res["ms_per_picture"] = {}
    xt = torch.as_tensor(x)
    for th in (1, 2):
        torch.set_num_threads(th)
        with torch.no_grad():
            res["ms_per_picture"][f"pytorch_{th}t"] = latency(model, xt)
        for nm, path in (("onnx_fp32", FP32), ("onnx_int8_all", ALL8), ("onnx_int8", INT8)):
            s = session(path, th)
            res["ms_per_picture"][f"{nm}_{th}t"] = latency(
                lambda a, s=s: s.run(None, {"thermal": a}), x)
    torch.set_num_threads(2)
    timgs, tmeta = ds.load("testA")
    res["testA"] = {nm: accuracy(lambda a, s=s: s.run(None, {"thermal": a})[0], timgs, tmeta)
                    for nm, s in (("fp32", s32), ("int8_all", sall), ("int8", s8))}
    (OUT / "deploy.json").write_text(json.dumps(res, indent=1))
    print(json.dumps({k: v for k, v in res.items()
                      if k not in ("sensitivity", "first_layer_ranges")}, indent=1))


if __name__ == "__main__":
    main()
