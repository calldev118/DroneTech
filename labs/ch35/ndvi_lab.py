"""Lab 35.5: NDVI from real satellite data, and what a drone camera must get right.

Part A, which numbers are reflectance? The STAC item says reflectance =
DN x 0.0001 - 0.1 (an offset of -0.1, "not applied"); the files themselves carry no
offset. A physical check decides: reflectance cannot be below zero, so the lab counts,
for each band, the pixels that would be negative with and without the offset.

Part B. NDVI = (NIR - red) / (NIR + red) on both dates (2 March and 21 May 2025),
with water and cloud masked by the scene classification (SCL): how much of the land is
dense green, sparse or bare on each date, and the change between them. And the NDVI the
wrong choice in Part A would have given.

Part C, mixed pixels. The 10 m map averaged to 20 m and 60 m: how many pixels fall on a
field edge (their 3 x 3 neighbourhood spans more than 0.3 in NDVI) at each size. A drone
camera at 5 cm puts 40,000 pixels in each 10 m pixel.

Part D, calibration. A multispectral camera measures DN = gain x irradiance x
reflectance in each band. The lab works out the NDVI error for a crop (red 0.05,
NIR 0.40; ASSUMED) when a cloud cuts the light after the reflectance panel was shot:
the same in both bands, by different amounts in each (ASSUMED 32 % and 28 %), and when
haze adds a little light (0.01 and 0.02 reflectance, ASSUMED) instead of scaling it.

Writes results/ndvi.json and ndvi.npz (Figure 35.13).
Run: tools/sitl/venv/bin/python labs/ch35/ndvi_lab.py   (a few seconds)
"""
import json
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
OUT = HERE / "results"
SCALE, META_OFFSET = 1e-4, -0.1        # from the STAC item
VALID = (4, 5, 7)                        # SCL: vegetation, not vegetated, unclassified
DENSE, SPARSE = 0.5, 0.2


def refl(dn, offset=0.0):
    r = dn.astype(np.float64) * SCALE + offset
    r[dn == 0] = np.nan                  # nodata
    return r


def ndvi(nir, red):
    with np.errstate(invalid="ignore", divide="ignore"):
        return (nir - red) / (nir + red)


def classes(v, valid, px_ha):
    v = v[valid & np.isfinite(v)]
    return dict(dense_ha=round(float((v >= DENSE).sum() * px_ha), 1),
                sparse_ha=round(float(((v >= SPARSE) & (v < DENSE)).sum() * px_ha), 1),
                bare_ha=round(float((v < SPARSE).sum() * px_ha), 1),
                median=round(float(np.median(v)), 3), p10=round(float(np.percentile(v, 10)), 3),
                p90=round(float(np.percentile(v, 90)), 3))


def block(a, k):
    n = a.shape[0] // k * k
    return np.nanmean(a[:n, :n].reshape(n // k, k, n // k, k), axis=(1, 3))


def edge_fraction(v, thr=0.3):
    p = np.pad(v, 1, mode="edge")
    stack = np.stack([p[i:i + v.shape[0], j:j + v.shape[1]] for i in range(3) for j in range(3)])
    rng = np.nanmax(stack, 0) - np.nanmin(stack, 0)
    return float(np.nanmean(rng > thr))


def part_d():
    red, nir = 0.05, 0.40
    base = ndvi(nir, red)
    same = ndvi(nir * 0.70, red * 0.70)
    diff = ndvi(nir * 0.72, red * 0.68)
    haze = ndvi(nir + 0.02, red + 0.01)
    soil_r, soil_n = 0.20, 0.30                         # bare soil (ASSUMED)
    return dict(crop=dict(red=red, nir=nir, ndvi=round(float(base), 4)),
                same_cut_30=round(float(same - base), 4),
                bands_differ=round(float(diff - base), 4),
                haze_added=round(float(haze - base), 4),
                soil_ndvi=round(float(ndvi(soil_n, soil_r)), 4),
                soil_haze=round(float(ndvi(soil_n + 0.02, soil_r + 0.01) - ndvi(soil_n, soil_r)), 4))


def main():
    d = np.load(HERE / "data" / "s2_ludhiana.npz")
    px_ha = float(d["pixel_m"]) ** 2 / 1e4
    res, npz = dict(scenes=[str(s) for s in d["scenes"]], pixel_m=float(d["pixel_m"])), {}
    v = {}
    for k in (0, 1):
        red, nir = refl(d[f"red_{k}"]), refl(d[f"nir_{k}"])
        scl = d[f"scl_{k}"]
        valid = np.isin(scl, VALID)
        v[k] = np.where(valid, ndvi(nir, red), np.nan)
        neg = {b: dict(as_stored=round(float((refl(d[f"{b}_{k}"]) < 0).mean() * 100), 2),
                       with_offset=round(float((refl(d[f"{b}_{k}"], META_OFFSET) < 0).mean() * 100), 2))
               for b in ("blue", "green", "red", "nir")}
        raw = np.where(valid, ndvi(refl(d[f"nir_{k}"], META_OFFSET),
                                   refl(d[f"red_{k}"], META_OFFSET)), np.nan)
        err = raw - v[k]
        ok = np.isfinite(err) & (np.abs(raw) <= 1)
        res[str(d[f"date_{k}"])] = dict(
            valid_pct=round(float(valid.mean() * 100), 2),
            water_pct=round(float((scl == 6).mean() * 100), 2),
            **classes(v[k], valid, px_ha),
            negative_pct=neg,
            with_offset=dict(median=round(float(np.nanmedian(raw)), 3),
                             outside_pm1_pct=round(float(np.nanmean(np.abs(raw) > 1) * 100), 1),
                             err_median_where_valid=round(float(np.median(err[ok])), 3)))
        npz[f"ndvi_{k}"] = v[k].astype(np.float16)
        rgb = np.stack([refl(d[f"{b}_{k}"]) for b in ("red", "green", "blue")], -1)
        npz[f"rgb_{k}"] = np.clip(rgb / 0.25 * 255, 0, 255).astype(np.uint8)   # 0-0.25 stretched
    dv = v[1] - v[0]
    both = np.isfinite(dv)
    res["change"] = dict(dropped_03_pct=round(float((dv[both] < -0.3).mean() * 100), 1),
                         rose_03_pct=round(float((dv[both] > 0.3).mean() * 100), 1),
                         dropped_ha=round(float((dv[both] < -0.3).sum() * px_ha), 1),
                         area_ha=round(float(both.sum() * px_ha), 1))
    npz["change"] = dv.astype(np.float16)
    res["mixed"] = {f"{10 * k} m": round(edge_fraction(block(v[0], k) if k > 1 else v[0]) * 100, 1)
                    for k in (1, 2, 6)}
    res["calibration"] = part_d()
    for k, x in res.items():
        print(k, x)
    OUT.mkdir(exist_ok=True)
    (OUT / "ndvi.json").write_text(json.dumps(res, indent=1))
    np.savez_compressed(OUT / "ndvi.npz", **npz)


if __name__ == "__main__":
    main()
