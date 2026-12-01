#!/usr/bin/env python3
"""Bakes the maps the terrain shader uses for erosion detail and strata colour.

flow.png (per site, StreamingAssets/Terrain/<site>/): the central 1024 x 1024 m of the lidar tile at 1 m, RGBA8:
    R, G  downslope direction (x east, y north) * 0.5 + 0.5, from the DEM smoothed with sigma = 1.5 m
    B     log10(D8 flow accumulation in cells) / 5
    A     slope in degrees / 90
Row 0 is the south edge (same convention as height.r16); the PNG is written north-up like the other maps.

StrataLUT.png (Assets/Rover/Art/Terrain/): 1024 x 1 sRGB colour strip (alpha = bed hardness) covering STRATA_SPAN_M metres of elevation,
a random Horseshoe Canyon Formation column: low-contrast grey to buff mudstone, siltstone and sandstone beds
(log-normal thickness) with a few marker beds (coal, carbonaceous shale, bentonite, ironstone), colours measured
from site photos.

    tools/.venv/bin/python tools/make_surface_maps.py [--sites compound first_st rosedale circ_central]
"""
import argparse
import json
import os

import numpy as np
from PIL import Image
from scipy import ndimage

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
TERRAIN = os.path.join(ROOT, "Assets", "StreamingAssets", "Terrain")
STRATA_PATH = os.path.join(ROOT, "Assets", "Rover", "Art", "Terrain", "StrataLUT.png")
FLOW_SIZE = 1024
STRATA_SPAN_M = 48.0
STRATA_PX = 1024

# Display colours of the Horseshoe Canyon Fm. measured (k-means) from site photos. Most of the column is a
# low-contrast run of grey to buff mudstone, siltstone and sandstone (neighbouring beds differ by a few L*); the
# strong bands are a few marker beds: coal seams, carbonaceous shale, a bentonite bed and thin ironstone ledges.
# (name, sRGB hex, relative frequency, hardness) for the background beds, thickness log-normal (median 0.4 m).
# Hardness (alpha) marks the beds that stand out as ledges (sandstone, ironstone) against the soft mudstone.
BACKGROUND = [
    ("mudstone_grey", "#8A8A84", 0.30, 0.15),
    ("mudstone_light", "#9A998F", 0.22, 0.25),
    ("sandstone_buff", "#A09682", 0.20, 1.0),
    ("silt_brown", "#857D6B", 0.16, 0.5),
    ("shale_grey", "#76736A", 0.12, 0.1),
]
# (name, sRGB hex, count in the 48 m column, thickness range m, hardness)
MARKERS = [
    ("coal", "#36322C", 2, (0.12, 0.4), 0.3),
    ("carbonaceous_shale", "#5C5449", 2, (0.25, 0.9), 0.05),
    ("bentonite", "#BCBBB2", 2, (0.35, 1.4), 0.0),
    ("ironstone", "#8E5B3A", 3, (0.05, 0.18), 1.0),
]


def hex_rgb(h):
    h = h.lstrip("#")
    return np.array([int(h[i:i + 2], 16) for i in (0, 2, 4)], dtype=np.float64)


def make_strata(seed=11):
    rng = np.random.default_rng(seed)
    px_per_m = STRATA_PX / STRATA_SPAN_M
    p = np.array([b[2] for b in BACKGROUND])
    p /= p.sum()
    col = np.zeros((STRATA_PX, 3))
    hard = np.zeros(STRATA_PX)
    i, prev = 0, -1
    while i < STRATA_PX:
        k = rng.choice(len(BACKGROUND), p=p)
        if k == prev:
            continue
        t = float(np.clip(rng.lognormal(np.log(0.4), 0.8), 0.08, 3.5))
        n = min(STRATA_PX - i, max(1, int(round(t * px_per_m))))
        base = hex_rgb(BACKGROUND[k][1]) * rng.uniform(0.96, 1.04)
        # fine lamination inside a bed
        lam = 1 + 0.025 * np.sin(np.arange(n) * rng.uniform(0.6, 1.6)) + rng.normal(0, 0.010, n)
        col[i:i + n] = base[None] * lam[:, None]
        hard[i:i + n] = BACKGROUND[k][3]
        i += n
        prev = k
    # Packages: beds drift together paler or darker over several metres (the broad tone bands in canyon walls).
    drift = ndimage.gaussian_filter1d(rng.normal(0, 1, STRATA_PX), sigma=4.0 * px_per_m, mode="wrap")
    drift /= max(1e-6, np.abs(drift).max())
    col *= (1 + 0.10 * drift)[:, None]
    # Marker beds at random heights, kept apart so no two stack into one thick dark band.
    taken = np.zeros(STRATA_PX, bool)
    for name, hx, count, (lo, hi), hd in MARKERS:
        for _ in range(count):
            n = max(1, int(round(rng.uniform(lo, hi) * px_per_m)))
            for _try in range(200):
                at = int(rng.integers(0, STRATA_PX - n))
                pad = int(1.5 * px_per_m)
                if not taken[max(0, at - pad):at + n + pad].any():
                    break
            taken[at:at + n] = True
            base = hex_rgb(hx) * rng.uniform(0.95, 1.05)
            col[at:at + n] = base[None] * (1 + rng.normal(0, 0.012, n))[:, None]
            hard[at:at + n] = hd
    # Contacts from sharp (2-3 cm) to gradational (~25 cm): blend a sharp and a soft version per band region,
    # wrap-around so the strip tiles vertically.
    sharp = ndimage.gaussian_filter1d(col, sigma=0.6, axis=0, mode="wrap")
    soft = ndimage.gaussian_filter1d(col, sigma=4.0, axis=0, mode="wrap")
    t = ndimage.gaussian_filter1d(rng.uniform(0, 1, STRATA_PX), sigma=20, mode="wrap")
    t = np.clip((t - t.min()) / max(1e-6, np.ptp(t)), 0, 1)[:, None]
    col = sharp * (1 - t) + soft * t
    hard = ndimage.gaussian_filter1d(hard, sigma=1.0, mode="wrap") * 255
    img = np.clip(np.concatenate([col, hard[:, None]], 1), 0, 255).astype(np.uint8)[None, :, :]
    os.makedirs(os.path.dirname(STRATA_PATH), exist_ok=True)
    Image.fromarray(img, "RGBA").save(STRATA_PATH)
    print("strata ->", STRATA_PATH)


def d8_accumulation(z):
    """D8 flow accumulation (cells), steepest-descent receivers, processed high to low."""
    h, w = z.shape
    zp = np.pad(z, 1, mode="edge")
    offs = [(-1, -1), (-1, 0), (-1, 1), (0, -1), (0, 1), (1, -1), (1, 0), (1, 1)]
    best = np.zeros_like(z)
    recv = np.full(z.shape, -1, dtype=np.int64)
    idx = np.arange(h * w).reshape(h, w)
    for dy, dx in offs:
        nb = zp[1 + dy:1 + dy + h, 1 + dx:1 + dx + w]
        drop = (z - nb) / np.hypot(dy, dx)
        better = drop > best
        best = np.where(better, drop, best)
        ny = np.clip(np.arange(h)[:, None] + dy, 0, h - 1)
        nx = np.clip(np.arange(w)[None, :] + dx, 0, w - 1)
        recv = np.where(better, idx[ny, nx], recv)
    acc = np.ones(h * w)
    order = np.argsort(-z, axis=None)
    r = recv.ravel()
    for c in order:  # 1M cells: a few seconds
        t = r[c]
        if t >= 0:
            acc[t] += acc[c]
    return acc.reshape(h, w)


def make_flow(site):
    d = os.path.join(TERRAIN, site)
    meta = json.load(open(os.path.join(d, "meta.json")))
    n = meta["samples"]
    raw = np.fromfile(os.path.join(d, "height.r16"), dtype="<u2").reshape(n, n).astype(np.float64)
    z = meta["min_h_m"] + raw / 65535.0 * (meta["max_h_m"] - meta["min_h_m"])
    c, half = n // 2, FLOW_SIZE // 2
    z = z[c - half:c + half, c - half:c + half]  # row 0 = south
    zs = ndimage.gaussian_filter(z, 1.5)
    gy, gx = np.gradient(zs)  # per metre: gx east, gy north
    mag = np.hypot(gx, gy)
    dx, dy = -gx / np.maximum(mag, 1e-6), -gy / np.maximum(mag, 1e-6)
    slope = np.degrees(np.arctan(np.hypot(*np.gradient(ndimage.gaussian_filter(z, 0.7)))))
    acc = d8_accumulation(ndimage.gaussian_filter(z, 0.7))
    rgba = np.stack([
        dx * 0.5 + 0.5,
        dy * 0.5 + 0.5,
        np.clip(np.log10(acc) / 5.0, 0, 1),
        np.clip(slope / 90.0, 0, 1),
    ], -1)
    img = (np.clip(rgba, 0, 1) * 255 + 0.5).astype(np.uint8)[::-1]  # north-up PNG
    Image.fromarray(img, "RGBA").save(os.path.join(d, "flow.png"))
    print(f"flow -> {site}/flow.png  slope max {slope.max():.0f} deg, acc max {acc.max():.0f}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sites", nargs="*", default=None)
    ap.add_argument("--strata-only", action="store_true")
    args = ap.parse_args()
    make_strata()
    if args.strata_only:
        return
    sites = args.sites or sorted(s for s in os.listdir(TERRAIN) if os.path.isdir(os.path.join(TERRAIN, s)))
    for s in sites:
        make_flow(s)


if __name__ == "__main__":
    main()
