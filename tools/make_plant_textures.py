#!/usr/bin/env python3
"""Paints the plant textures used by the procedural vegetation.

Grass tuft cards, Assets/Rover/Art/Plants/grass_tuft/tuft_{cured,green}.png, 512 x 512 RGBA (same alpha):
    one bunchgrass tuft about 0.55 m tall seen from the side, ~160 blades fanning from a narrow base, with a few
    seed stalks. "cured" is August straw with grey dead blades, "green" the same tuft still growing. The grass
    shader mixes the two by world patches. Used on three crossed quads (6 triangles a tuft).

Sagebrush sprig atlas:

Assets/Rover/Art/Plants/sagebrush/sage_sprig.png, 1024 x 512 RGBA (straight alpha):
    left half   sunlit outer sprig: pale felted silver-grey-green foliage
    right half  shaded inner sprig: darker foliage with more visible woody stems
Each half is one card about 0.45 m tall: a few thin woody stems with side twigs carrying sparse narrow 1.5-4 cm
leaves that point up the stem, and a couple of late-summer seed stalks, so a bush built from ~100 such cards reads
as an airy, see-through silver shrub (site photos) instead of a dense leafy plume.
Colours from site photos of silver sagebrush at midday (near-neutral silver-grey, L* ~60, a* ~-1, b* ~3).

    tools/.venv/bin/python tools/make_plant_textures.py [--sage-only]
"""
import math
import os

import numpy as np
from PIL import Image, ImageDraw, ImageFilter

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "Assets", "Rover", "Art", "Plants", "sagebrush", "sage_sprig.png")
SS = 4                      # supersampling
W, H = 512 * SS, 512 * SS   # one half (card) at supersampled size
PX_PER_M = W / 0.45


def hexc(h):
    h = h.lstrip("#")
    return np.array([int(h[i:i + 2], 16) for i in (0, 2, 4)], dtype=np.float64)


def jitter(c, rng, amt):
    return tuple(int(max(0, min(255, v))) for v in c * rng.uniform(1 - amt, 1 + amt) + rng.normal(0, 4, 3))


def paint_half(seed, leaf_lo, leaf_hi, stem_col, leaf_density):
    rng = np.random.default_rng(seed)
    img = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    leaves = []
    stems = []
    heads = []

    def branch(x, y, ang, length, width, depth):
        n = max(4, int(length / (0.012 * PX_PER_M)))
        pts = [(x, y)]
        for i in range(n):
            ang += rng.normal(0, 0.06)
            # Keep the sprig inside its card.
            if x < W * 0.12 and math.sin(ang) < 0.1:
                ang += 0.12
            if x > W * 0.88 and math.sin(ang) > -0.1:
                ang -= 0.12
            x += math.sin(ang) * length / n
            y -= math.cos(ang) * length / n
            pts.append((x, y))
        stems.append((pts, width))
        # Leaves along the upper 70% of each twig, a little denser toward the tip.
        for i in range(int(n * 0.3), n + 1):
            t = i / n
            px, py = pts[i]
            for _ in range(rng.poisson(leaf_density * (0.5 + t))):
                leaves.append((px, py, ang, t))
        if depth < 3:
            k = rng.integers(2, 5) if depth == 0 else rng.integers(1, 3)
            for _ in range(k):
                i = int(rng.uniform(0.2, 0.8) * n)
                side = rng.choice([-1, 1])
                branch(pts[i][0], pts[i][1], ang + side * rng.uniform(0.2, 0.5), length * rng.uniform(0.3, 0.55),
                       width * 0.6, depth + 1)

    # Several stems from the crown, fanning slightly (a sagebrush sprig is a woody fork, not one plume).
    for j in range(3):
        branch(W * (0.5 + (j - 1) * 0.05), H * 0.99, (j - 1) * 0.18 + rng.normal(0, 0.06), H * rng.uniform(0.70, 0.88),
               0.0045 * PX_PER_M, 0)
    # Late-summer seed stalks: thin straight panicles of tiny tan flower heads above the leaves.
    for _ in range(2):
        x0, y0 = W * rng.uniform(0.4, 0.6), H * 0.6
        a0 = rng.normal(0, 0.12)
        L0 = H * rng.uniform(0.35, 0.5)
        x1, y1 = x0 + math.sin(a0) * L0, y0 - math.cos(a0) * L0
        stems.append(([(x0, y0), (x1, y1)], 0.002 * PX_PER_M))
        for k in range(40):
            t = rng.uniform(0.3, 1.0)
            cx, cy = x0 + (x1 - x0) * t + rng.normal(0, 3 * SS), y0 + (y1 - y0) * t
            r = rng.uniform(1.2, 2.2) * SS
            heads.append((cx, cy, r))

    for pts, width in stems:
        d.line(pts, fill=(*[int(v) for v in stem_col], 255), width=max(2, int(width)), joint="curve")

    for (cx, cy, r) in heads:
        d.ellipse([cx - r, cy - r, cx + r, cy + r], fill=(*jitter(hexc("#8C7F68"), rng, 0.1), 255))

    # Leaves: narrow linear blades 1.5-4 cm, 1.5-3 mm wide, held up along the stem.
    rng.shuffle(leaves)
    for (px, py, ang, t) in leaves:
        a = ang + rng.choice([-1, 1]) * rng.uniform(0.12, 0.5)
        L = rng.uniform(0.015, 0.04) * PX_PER_M * (0.7 + 0.3 * t)
        w = rng.uniform(0.0015, 0.003) * PX_PER_M
        ox, oy = px + rng.normal(0, 1.5 * SS), py + rng.normal(0, 1.5 * SS)
        tx, ty = ox + math.sin(a) * L, oy - math.cos(a) * L
        nx, ny = -math.cos(a) * w * 0.5, -math.sin(a) * w * 0.5
        shade = rng.uniform(0, 1) ** 0.7
        col = leaf_lo + (leaf_hi - leaf_lo) * (0.35 + 0.65 * shade * (0.6 + 0.4 * t))
        poly = [(ox + nx * 0.25, oy + ny * 0.25), (ox + (tx - ox) * 0.8 + nx, oy + (ty - oy) * 0.8 + ny), (tx, ty),
                (ox + (tx - ox) * 0.8 - nx, oy + (ty - oy) * 0.8 - ny), (ox - nx * 0.25, oy - ny * 0.25)]
        d.polygon(poly, fill=(*jitter(col, rng, 0.06), 255))

    img = img.resize((W // SS, H // SS), Image.LANCZOS)
    # Mild dilation of colour into transparent texels so mip filtering does not bleed black halos.
    rgb = img.convert("RGB").filter(ImageFilter.MaxFilter(3))
    a = img.getchannel("A")
    out = Image.composite(img.convert("RGB"), rgb, a)
    out.putalpha(a)
    return out


TUFT_OUT = os.path.join(ROOT, "Assets", "Rover", "Art", "Plants", "grass_tuft")


def paint_tuft(seed, palette):
    """palette: list of (weight, base_rgb, tip_rgb) blade colour families."""
    rng = np.random.default_rng(seed)
    S = 512 * SS
    img = Image.new("RGBA", (S, S), (0, 0, 0, 0))
    d = ImageDraw.Draw(img)
    weights = np.array([p[0] for p in palette], dtype=float)
    weights /= weights.sum()
    blades = []
    for _ in range(160):
        fam = palette[rng.choice(len(palette), p=weights)]
        x0 = S * 0.5 + rng.normal(0, S * 0.07)
        h = S * rng.uniform(0.35, 0.95) ** 0.8
        lean = rng.normal(0, 0.35) + (x0 - S * 0.5) / (S * 0.25) * 0.25
        curl = rng.normal(0, 0.5)
        w0 = rng.uniform(3.0, 6.5) * SS
        blades.append((h, x0, lean, curl, w0, fam))
    blades.sort(key=lambda b: -b[0])  # tall ones behind
    for h, x0, lean, curl, w0, fam in blades:
        n = 14
        pts = []
        for i in range(n + 1):
            t = i / n
            ang = lean * t + curl * t * t
            pts.append((x0 + math.sin(ang) * h * t * 0.9, S * 0.995 - math.cos(ang * 0.6) * h * t))
        base, tip = hexc(fam[1]), hexc(fam[2])
        for i in range(n):
            t = i / n
            c = base + (tip - base) * t
            w = max(1, int(w0 * (1 - t * 0.85)))
            d.line([pts[i], pts[i + 1]], fill=(*jitter(c, rng, 0.05), 255), width=w)
    # A few seed stalks with spikelets.
    for _ in range(6):
        x0 = S * 0.5 + rng.normal(0, S * 0.05)
        h = S * rng.uniform(0.75, 0.98)
        lean = rng.normal(0, 0.15)
        top = (x0 + math.sin(lean) * h, S * 0.995 - math.cos(lean) * h)
        d.line([(x0, S * 0.995), top], fill=(*jitter(hexc("#B8A57A"), rng, 0.05), 255), width=int(1.5 * SS))
        for k in range(10):
            t = 0.78 + 0.22 * k / 10
            px, py = x0 + math.sin(lean) * h * t, S * 0.995 - math.cos(lean) * h * t
            d.ellipse([px - 2.5 * SS, py - 5 * SS, px + 2.5 * SS, py + 5 * SS], fill=(*jitter(hexc("#C9B88C"), rng, 0.06), 255))
    img = img.resize((512, 512), Image.LANCZOS)
    rgb = img.convert("RGB").filter(ImageFilter.MaxFilter(3))
    a = img.getchannel("A")
    out = Image.composite(img.convert("RGB"), rgb, a)
    out.putalpha(a)
    return out


def make_tufts():
    os.makedirs(TUFT_OUT, exist_ok=True)
    # Same seed -> identical blade layout and alpha; only the colours differ.
    cured = paint_tuft(3, [(0.55, "#857652", "#BFAE80"), (0.25, "#7A7464", "#AFA894"), (0.20, "#6F6A45", "#A69A63")])
    green = paint_tuft(3, [(0.55, "#4F5A2C", "#8E9A55"), (0.25, "#5E6436", "#9CA068"), (0.20, "#6F6A45", "#A69A63")])
    cured.save(os.path.join(TUFT_OUT, "tuft_cured.png"), optimize=True)
    green.save(os.path.join(TUFT_OUT, "tuft_green.png"), optimize=True)
    cov = (np.array(cured)[..., 3] > 90).mean()
    print(f"grass tufts -> {TUFT_OUT}  coverage {cov:.2f}")


def main():
    import sys
    if "--sage-only" not in sys.argv:
        make_tufts()
    lit = paint_half(5, hexc("#6A6E62"), hexc("#A2A797"), hexc("#5E5546"), 3.2)
    shade = paint_half(19, hexc("#51554A"), hexc("#83887B"), hexc("#3E372C"), 2.6)
    atlas = Image.new("RGBA", (1024, 512))
    atlas.paste(lit, (0, 0))
    atlas.paste(shade, (512, 0))
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    atlas.save(OUT, optimize=True)
    cov = (np.array(atlas)[..., 3] > 90).mean()
    print(f"sage sprig -> {OUT}  coverage {cov:.2f}")


if __name__ == "__main__":
    main()
