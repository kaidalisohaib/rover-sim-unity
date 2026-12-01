#!/usr/bin/env python3
"""Bake the near-ground clast texture for the apron (Assets/Rover/Art/Terrain/ApronClasts.png).

Source: the rocky_trail scan (albedo + height). Its stones are segmented from the high-passed height and each one is
recoloured from the Drumheller lag palette (dark shale and coal, grey mudstone, rust ironstone, pale sandstone),
keeping the scan's own shading inside the stone. The terrain shader buries this layer in silt to a level that varies
across the yard, so only the tallest stones poke out in most places, and ray-marches the height for parallax and
sun shadows within ~15 m.

Output RGBA8 (sRGB colour): RGB = stone colour, A = high-passed height (0.5 = local ground level, 1/255 ~ 0.6 mm at
the shader's 4 cm scale).

usage: tools/.venv/bin/python tools/make_near_ground.py [--size 2048]
"""
import argparse
import os
import sys

import numpy as np
from PIL import Image
from scipy import ndimage

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
SRC = os.path.join(ROOT, "Assets", "Rover", "Art", "Textures", "rocky_trail")
DST = os.path.join(ROOT, "Assets", "Rover", "Art", "Terrain", "ApronClasts.png")

# Linear colours and shares, from the site close-ups (circ2024_pipe_gravel_clay_closeup, circ2024_sr_coal_shale_slope).
PALETTE = [
    ((0.070, 0.066, 0.060), 0.38),   # dark shale / coal
    ((0.190, 0.180, 0.160), 0.27),   # grey mudstone
    ((0.200, 0.130, 0.095), 0.18),   # ironstone, brick-brown
    ((0.400, 0.385, 0.350), 0.12),   # pale sandstone
    ((0.120, 0.105, 0.090), 0.05),   # brown carbonaceous shale
]


def to_lin(c):
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def to_srgb(c):
    c = np.clip(c, 0, 1)
    return np.where(c <= 0.0031308, c * 12.92, 1.055 * c ** (1 / 2.4) - 0.055)


def blur_wrap(z, sigma):
    return ndimage.gaussian_filter(z, sigma, mode="wrap")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--size", type=int, default=2048)
    a = ap.parse_args()
    alb = to_lin(np.asarray(Image.open(os.path.join(SRC, "rocky_trail_albedo.jpg")).convert("RGB")).astype(np.float64) / 255)
    h = np.asarray(Image.open(os.path.join(SRC, "rocky_trail_height.jpg")).convert("L")).astype(np.float64) / 255
    if alb.shape[0] != a.size:
        alb = np.asarray(Image.fromarray((to_srgb(alb) * 255).astype(np.uint8)).resize((a.size, a.size), Image.LANCZOS)) / 255.0
        alb = to_lin(alb)
        h = np.asarray(Image.fromarray((h * 255).astype(np.uint8)).resize((a.size, a.size), Image.LANCZOS)) / 255.0
    n = a.size
    # Height relative to the local ground (the scan's metre-scale undulation is not wanted: the DEM has its own).
    hp = h - blur_wrap(h, n / 40)
    hp /= np.percentile(np.abs(hp), 99.5)

    # Stones: connected regions standing above the local ground; each gets one palette colour.
    lab, count = ndimage.label(hp > 0.06)
    rng = np.random.default_rng(3)
    shares = np.array([p[1] for p in PALETTE]); shares /= shares.sum()
    cls = rng.choice(len(PALETTE), size=count + 1, p=shares)
    gain = rng.uniform(0.80, 1.20, size=count + 1)
    cols = np.array([p[0] for p in PALETTE])
    stone_col = cols[cls[lab]] * gain[lab][..., None]
    # Keep the scan's shading and grain inside each stone (luma ratio to the stone's mean), softened.
    luma = alb @ np.array([0.2126, 0.7152, 0.0722])
    mean_l = ndimage.mean(luma, lab, index=np.arange(count + 1))
    ratio = luma / np.maximum(mean_l[lab], 1e-3)
    ratio = np.clip(1 + (ratio - 1) * 0.7, 0.55, 1.5)
    col = stone_col * ratio[..., None]
    # Between stones (buried at any level): a neutral mid value, never shown on its own.
    col = np.where((lab > 0)[..., None], col, np.array([0.18, 0.17, 0.15]) * ratio[..., None])

    alpha = np.clip(0.5 + hp * 0.5, 0, 1)
    out = np.dstack([to_srgb(col), alpha])
    Image.fromarray(np.round(out * 255).astype(np.uint8), "RGBA").save(DST, optimize=True)
    print(f"{DST}: {n}x{n}, {count} stones, hp>0.06 cover {np.mean(lab > 0):.2f}, "
          f"alpha p50 {np.median(alpha):.2f} p95 {np.percentile(alpha, 95):.2f} p99 {np.percentile(alpha, 99):.2f}")


if __name__ == "__main__":
    sys.exit(main())
