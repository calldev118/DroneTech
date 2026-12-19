"""Download the Sentinel-2 data for Lab 35.5 (run once; the result is kept in git).

Two cloud-free Sentinel-2 Level-2A scenes of the wheat belt west of Ludhiana, Punjab
(tile 43REQ): 2 March 2025, when the winter crop (mostly wheat in this district,
ASSUMED) is green, and 21 May 2025, after most of it is harvested (ASSUMED). For each,
a 4 km x 4 km window (400 x 400 pixels of 10 m) of bands B02 (blue), B03 (green), B04
(red) and B08 (near infrared), as the stored numbers DN, and the scene classification
layer SCL (20 m, repeated to 10 m) to mask cloud and water. The STAC item (processing
baseline 05.11) gives scale 0.0001 and offset -0.1 and says the offset was not applied,
but the files carry no offset tag and their numbers cannot include one: with it, most
blue pixels would have negative reflectance. Lab 35.5 checks this and uses
reflectance = DN / 10,000.

The scenes are found through the Earth Search STAC catalogue (Element 84) and read from
the public Sentinel-2 Cloud-Optimised GeoTIFFs on AWS; only the window is fetched.
Data: Copernicus Sentinel-2, free and open (contains modified Copernicus Sentinel data
2025). Writes data/s2_ludhiana.npz (about 2 MB).

Run with tools/venv/bin/python -I labs/ch35/ndvi_data.py (needs rasterio).
"""
import os
from pathlib import Path

import numpy as np
import rasterio
import requests
from rasterio.warp import transform as warp_transform
from rasterio.windows import from_bounds

HERE = Path(__file__).resolve().parent
OUT = HERE / "data" / "s2_ludhiana.npz"
UA = "Mozilla/5.0 (X11; Linux x86_64) research-client"
SCENES = ["S2C_43REQ_20250302_0_L2A", "S2C_43REQ_20250521_0_L2A"]
CENTRE = (75.63, 30.90)                 # lon, lat: farmland about 20 km west of Ludhiana
HALF = 2000.0                           # m: a 4 km x 4 km window
BANDS = {"blue": "B02", "green": "B03", "red": "B04", "nir": "B08"}
os.environ.update(GDAL_DISABLE_READDIR_ON_OPEN="EMPTY_DIR", AWS_NO_SIGN_REQUEST="YES",
                  GDAL_HTTP_USERAGENT=UA, GDAL_NUM_THREADS="2")


def item(scene):
    url = f"https://earth-search.aws.element84.com/v1/collections/sentinel-2-l2a/items/{scene}"
    r = requests.get(url, headers={"User-Agent": UA}, timeout=60)
    r.raise_for_status()
    return r.json()


def read(href, bounds, shape=None):
    with rasterio.open("/vsicurl/" + href) as src:
        w = from_bounds(*bounds, transform=src.transform)
        a = src.read(1, window=w, out_shape=shape, resampling=rasterio.enums.Resampling.nearest,
                     boundless=False)
        return a, src.crs, src.window_transform(w)


def main():
    out = {}
    for k, scene in enumerate(SCENES):
        it = item(scene)
        a = it["assets"]
        with rasterio.open("/vsicurl/" + a["red"]["href"]) as src:
            xs, ys = warp_transform("EPSG:4326", src.crs, [CENTRE[0]], [CENTRE[1]])
        x0, y0 = round(xs[0] / 10) * 10, round(ys[0] / 10) * 10
        bounds = (x0 - HALF, y0 - HALF, x0 + HALF, y0 + HALF)
        for name, band in BANDS.items():
            arr, crs, tr = read(a[name]["href"], bounds)
            out[f"{name}_{k}"] = arr.astype(np.uint16)
        scl, _, _ = read(a["scl"]["href"], bounds, shape=out[f"red_{k}"].shape)
        out[f"scl_{k}"] = scl.astype(np.uint8)
        out[f"date_{k}"] = np.array(it["properties"]["datetime"][:10])
        out[f"cloud_{k}"] = np.array(it["properties"]["eo:cloud_cover"])
        print(scene, out[f"red_{k}"].shape, "cloud %", it["properties"]["eo:cloud_cover"])
    out["crs"] = np.array(str(crs))
    out["origin_xy"] = np.array([bounds[0], bounds[3]])     # top-left corner, UTM 43N
    out["pixel_m"] = np.array(10.0)
    out["centre_lonlat"] = np.array(CENTRE)
    out["scenes"] = np.array(SCENES)
    np.savez_compressed(OUT, **out)
    print("wrote", OUT, round(OUT.stat().st_size / 1e6, 2), "MB")


if __name__ == "__main__":
    main()
