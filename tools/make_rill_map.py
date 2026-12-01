#!/usr/bin/env python3
"""Bake the rill map for a terrain tile: droplet erosion on the central window of the 1 m DEM.

The DEM is upsampled to 0.25 m (Catmull-Rom), seeded with a few centimetres of fractal roughness, and eroded by
particle runoff (tools/rill_erosion.c), so rills form where water actually gathers: parallel on planar faces,
merging downslope, ending in small fans at the toe. The difference from the uneroded surface is split in two bands:
on the hill slopes the rills become terrain geometry on the 0.25 m terrain grid (relief_geo.r16, with rain flutes
down the steep faces and ledges where the hard beds of the strata column cross them) and the map's normals keep the finer residual; elsewhere the rills stay a shading map. The 2-16 m band (mostly slope retreat along the contours,
not gullies) only enters the normals weakly.

Output <site>/rill.png, RGBA8, north-up like the other maps:
  R, G  d(relief)/dx, d(relief)/dz (east, north), 0.5 + g / 2, so +-1 m per m
  B     relief in metres, 0.5 + r / 1.0 (+-0.5 m), negative in rill floors
  A     log water flux, 0..1
Output <site>/relief_geo.r16: rill relief added to the terrain heights by WorldBuilder on a geo_texel grid over the
same window ((window / geo_texel) + 1 samples square, uint16 LE, row 0 = south like height.r16, metres = value / 65535 * 8 - 4).
Zero on slopes under ~10 degrees (the yard and the apron keep their surveyed heights) and at the window edge.

usage: tools/make_rill_map.py [site ...] [--window 512] [--texel 0.25] [--droplets-per-cell 4] [--highpass 8]
"""
import argparse
import json
import os
import subprocess
import sys
import tempfile

import numpy as np
from PIL import Image

ROOT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")
TERRAIN = os.path.join(ROOT, "Assets", "StreamingAssets", "Terrain")


def catmull_rom_resample(z, coords_r, coords_c):
    """Separable Catmull-Rom sample of z at fractional row/column coordinates (1D arrays)."""
    def weights(t):
        t2, t3 = t * t, t * t * t
        return np.stack([-0.5 * t3 + t2 - 0.5 * t, 1.5 * t3 - 2.5 * t2 + 1, -1.5 * t3 + 2 * t2 + 0.5 * t, 0.5 * t3 - 0.5 * t2])

    def axis(arr, coords, ax):
        i0 = np.floor(coords).astype(int)
        w = weights(coords - i0)
        out = 0
        for k in range(4):
            idx = np.clip(i0 - 1 + k, 0, arr.shape[ax] - 1)
            sh = [1, 1]; sh[ax] = -1
            out = out + np.take(arr, idx, axis=ax) * w[k].reshape(sh)
        return out

    return axis(axis(z, coords_r, 0), coords_c, 1)


def value_noise(n, cell, rng):
    """Smooth value noise on an n x n grid with lattice spacing `cell` texels."""
    m = n // cell + 3
    lat = rng.random((m, m)).astype(np.float32)
    c = np.arange(n) / cell + 1.0
    return catmull_rom_resample(lat, c, c)


def box_blur(z, r, passes):
    """Repeated separable box blur of radius r texels (approximates a Gaussian)."""
    out = z.astype(np.float64)
    for _ in range(passes):
        for ax in (0, 1):
            p = np.pad(out, [(r + 1, r) if a == ax else (0, 0) for a in (0, 1)], mode="edge")
            c = np.cumsum(p, axis=ax)
            hi = np.take(c, np.arange(2 * r + 1, c.shape[ax]), axis=ax)
            lo = np.take(c, np.arange(0, c.shape[ax] - 2 * r - 1), axis=ax)
            out = (hi - lo) / (2 * r + 1)
    return out.astype(np.float32)


def lic(noise, dr, dc, steps):
    """Line integral convolution: noise averaged along the streamline of the unit field (dr, dc), both ways."""
    from scipy.ndimage import map_coordinates
    n = noise.shape[0]
    acc = noise.copy()
    wsum = np.ones_like(noise)
    r0, c0 = np.mgrid[0:n, 0:n].astype(np.float32)
    for sgn in (1.0, -1.0):
        r, c = r0.copy(), c0.copy()
        for k in range(1, steps + 1):
            ri = np.clip(np.rint(r).astype(np.int32), 0, n - 1)
            ci = np.clip(np.rint(c).astype(np.int32), 0, n - 1)
            r += sgn * dr[ri, ci]
            c += sgn * dc[ri, ci]
            w = 0.5 + 0.5 * np.cos(np.pi * k / (steps + 1))
            acc += w * map_coordinates(noise, [r, c], order=1, mode="reflect")
            wsum += w
    return acc / wsum


def flutes(gx0, gz0, slope, texel, depth):
    """Rain flutes on steep faces: noise smeared down the fall line (LIC), shaped with knife-edge crests and rounded
    troughs, ~0.5-1 m apart (the finest the 0.25 m grid carries) and a few metres long, so they follow the real slope and cast shadows."""
    from scipy.ndimage import gaussian_filter
    n = gx0.shape[0]
    rng = np.random.default_rng(23)
    noise = gaussian_filter(rng.standard_normal((n, n)).astype(np.float32), 0.65)   # finest the 0.25 m grid carries
    g = np.hypot(gx0, gz0) + 1e-9
    dr, dc = (-gz0 / g).astype(np.float32), (-gx0 / g).astype(np.float32)   # downslope, rows = north, cols = east
    s = lic(noise, dr, dc, int(round(2.5 / texel)))
    mask = np.clip((slope - 22.0) / 12.0, 0, 1) ** 1.5
    s /= max(np.std(s[mask > 0.5]) if np.any(mask > 0.5) else np.std(s), 1e-9)
    prof = 0.8 - np.abs(s)                                   # crests sharp at s = 0, troughs rounded
    prof = 1.5 * np.tanh(prof / 1.5)
    return (prof * depth * mask).astype(np.float32)


def _hash_lattice(ix, iy):
    """The terrain shader's HashLattice (uint32 arithmetic), 0..1."""
    qx = (ix.astype(np.int64) & 0xFFFFFFFF) * 1597334673 & 0xFFFFFFFF
    qy = (iy.astype(np.int64) & 0xFFFFFFFF) * 3812015801 & 0xFFFFFFFF
    m = ((qx ^ qy) * 1597334673) & 0xFFFFFFFF
    return (m >> 8).astype(np.float64) / 16777216.0


def _noise2d(px, py):
    """The terrain shader's Noise2D: smoothstep-interpolated lattice value noise."""
    fx, fy = np.floor(px), np.floor(py)
    ix, iy = fx.astype(np.int64), fy.astype(np.int64)
    tx, ty = px - fx, py - fy
    tx, ty = tx * tx * (3 - 2 * tx), ty * ty * (3 - 2 * ty)
    a, b = _hash_lattice(ix, iy), _hash_lattice(ix + 1, iy)
    c, d = _hash_lattice(ix, iy + 1), _hash_lattice(ix + 1, iy + 1)
    return (a + (b - a) * tx) * (1 - ty) + (c + (d - c) * tx) * ty


def _fbm2(px, py):
    return (0.55 * _noise2d(px, py) + 0.30 * _noise2d(px * 2.13 + 17.1, py * 2.13 + 31.7)
            + 0.15 * _noise2d(px * 4.31 + 5.3, py * 4.31 + 11.9))


def strata_offset(x, z, relief):
    """Column offset the terrain shader adds to the elevation before the strata lookup (dipWarp), in metres."""
    s = lambda v0, v1, v: np.clip((v - v0) / (v1 - v0), 0, 1) ** 2 * (3 - 2 * np.clip((v - v0) / (v1 - v0), 0, 1))
    return ((_fbm2(x * 0.010 + 9.1, z * 0.010 + 2.7) - 0.5) * 3.0 + (_noise2d(x * 0.06, z * 0.06) - 0.5) * 1.1
            + (_noise2d(x * 0.22 + 5.0, z * 0.22 + 5.0) - 0.5) * 0.25 + relief
            + s(0.35, 0.75, _noise2d(x * 0.03 + 17.0, z * 0.03 + 41.0)) * 0.9)


STRATA_LUT = os.path.join(ROOT, "Assets", "Rover", "Art", "Terrain", "StrataLUT.png")
STRATA_SPAN_M, STRATA_V0 = 48.0, 0.37        # the material's _StrataParams (1 / span, offset)


def terraces(world_y, x, z, relief, slope, k, amp):
    """Ledges and benches where the strata cross steep faces: hard beds (sandstone, ironstone; alpha of the strata
    strip) weather into steeper risers and the soft mudstone above them into gentler benches. The elevation is
    remapped through G(z), whose gradient is high in hard beds and low in soft ones, then high-passed (~4 m) and
    soft-limited so the surface keeps its surveyed form at the scale of the hill; faded in over 18-28 deg of slope."""
    from scipy.ndimage import gaussian_filter1d
    hard = np.asarray(Image.open(STRATA_LUT).convert("RGBA"), dtype=np.float64)[0, :, 3] / 255.0
    npx = hard.size
    w = 0.45 + (2.2 - 0.45) * hard
    w = gaussian_filter1d(w, 0.8, mode="wrap")
    dz = STRATA_SPAN_M / npx
    g = np.cumsum(w) / w.mean() * dz                       # G over one period, spans exactly STRATA_SPAN_M
    zc = (np.arange(npx) + 0.5) * dz
    d = k * (g - zc)
    d -= gaussian_filter1d(d, 4.0 / dz, mode="wrap")
    d = amp * np.tanh(d / amp)
    col = world_y + strata_offset(x, z, relief)
    u = (col / STRATA_SPAN_M + STRATA_V0) * npx - 0.5     # strip texel coordinate (bilinear, wraps in u)
    i0 = np.floor(u).astype(np.int64)
    t = u - i0
    disp = d[i0 % npx] * (1 - t) + d[(i0 + 1) % npx] * t
    mask = np.clip((slope - 18.0) / 10.0, 0, 1)
    return (disp * mask).astype(np.float32)


def bake(site, window, texel, dpc, exe, sim, depth, highpass, fine_depth, cache=None, geo_depth=0.6, geo_texel=0.25,
         flute_depth=0.22, terrace_k=1.8, terrace_amp=1.0):
    d = os.path.join(TERRAIN, site)
    meta = json.load(open(os.path.join(d, "meta.json")))
    S = meta["samples"]
    lo, hi = meta["min_h_m"], meta["max_h_m"]
    raw = np.fromfile(os.path.join(d, "height.r16"), dtype="<u2").reshape(S, S).astype(np.float64)
    dem = lo + raw / 65535.0 * (hi - lo)                       # row 0 = south, col 0 = west, 1 m spacing
    half = meta["size_m"] * 0.5
    n = int(round(window / texel))
    x = -window * 0.5 + (np.arange(n) + 0.5) * texel              # texel centres
    idx = (x + half) / meta["resolution_m"]
    base = catmull_rom_resample(dem, idx, idx).astype(np.float32)

    rng = np.random.default_rng(7)
    rough = (value_noise(n, 2, rng) * 0.010 + value_noise(n, 4, rng) * 0.018 + value_noise(n, 12, rng) * 0.030
             + value_noise(n, 40, rng) * 0.040).astype(np.float32)
    rough -= rough.mean()
    seeded = base + rough

    key = f"{site}_{window}_{texel}_{dpc}_" + "_".join(str(v) for v in sim)
    cached = os.path.join(cache, key + ".npz") if cache else None
    if cached and os.path.exists(cached):
        z = np.load(cached)
        er, flux = z["er"], z["flux"]
    else:
        with tempfile.TemporaryDirectory() as tmp:
            fi, fo, ff = (os.path.join(tmp, s) for s in ("in.f32", "out.f32", "flux.f32"))
            seeded.tofile(fi)
            drops = int(n * n * dpc)
            subprocess.run([exe, fi, fo, ff, str(n), str(texel), str(drops), "11"] + [str(v) for v in sim[:4]]
                           + [str(int(sim[4])), str(sim[5]), str(int(sim[6]))], check=True)
            er = np.fromfile(fo, dtype=np.float32).reshape(n, n)
            flux = np.fromfile(ff, dtype=np.float32).reshape(n, n)
        if cached:
            os.makedirs(cache, exist_ok=True)
            np.savez(cached, er=er, flux=flux)

    # Keep rill and gully relief (up to ~16 m across): the hill form is the surveyed DEM, so drop what the erosion
    # moved at larger scales.
    # Two bands: dense fine rills (< ~4 m) at full strength, the gullies they join (up to ~16 m) weaker.
    diff = er - base
    fine = diff - box_blur(diff, int(round(2.0 / texel)), 2)
    gully = diff - box_blur(diff, int(round(highpass / texel)), 2) - fine
    # The stored relief, which the shader darkens and washes as furrows, is the fine band alone (with the gully band
    # in it, whole gully heads read as painted dark patches). Soft-limited (tanh) instead of clipped, so the deepest
    # incisions keep their shape.
    relief = 0.45 * np.tanh(fine * fine_depth / 0.45)
    # Rills on the hill slopes become terrain geometry (terrain grid, see below); the normals here keep only what
    # that grid cannot carry, so the two add up to one surface instead of counting the rills twice.
    gz0, gx0 = np.gradient(box_blur(base, int(round(1.0 / texel)), 1), texel)
    slope = np.degrees(np.arctan(np.hypot(gx0, gz0)))
    geo_mask = np.clip((slope - 9.0) / 7.0, 0, 1) ** 2
    # Low-passed to what the terrain grid can carry (none at 0.25 m: the grid is the sim's own).
    # Rills deepen downslope with the runoff they collect; just below a divide the slope is barely incised. Without
    # this the sim's rills are deepest at the crest edge and every crest reads as a row of even sinusoidal bumps.
    fl_blur = box_blur(np.log10(1 + flux), int(round(1.5 / texel)), 2)
    crest_w = 0.25 + 0.75 * np.clip((fl_blur - 1.5) / 0.9, 0, 1) ** 1.5
    geo = 0.9 * np.tanh(fine * geo_depth / 0.9) * geo_mask * crest_w
    if geo_texel > texel:
        geo = box_blur(geo, int(round(0.5 * geo_texel / texel)), 1)
    shape = 0.45 * np.tanh(fine * (fine_depth + (geo_depth - fine_depth) * geo_mask) / 0.45) - geo + gully * depth
    if flute_depth > 0:
        geo = geo + flutes(gx0, gz0, slope, texel, flute_depth)
    if terrace_k > 0:
        X, Z = np.meshgrid(x, x)                                   # east, north (rows run south to north)
        geo = geo + terraces(base + geo - meta["center_h_m"], X, Z, relief, slope, terrace_k, terrace_amp)
    gz, gx = np.gradient(shape, texel)
    gm = np.hypot(gx, gz)
    lim = np.where(gm > 1e-6, 0.7 * np.tanh(gm / 0.7) / np.maximum(gm, 1e-6), 1.0)
    g = np.stack([gx * lim, gz * lim])
    fl = np.clip(np.log10(1 + flux) / 3.0, 0, 1)
    rgba = np.stack([0.5 + g[0] * 0.5, 0.5 + g[1] * 0.5, 0.5 + relief, fl], axis=-1)
    img = np.flipud(np.round(np.clip(rgba, 0, 1) * 255).astype(np.uint8))   # north-up
    Image.fromarray(img, "RGBA").save(os.path.join(d, "rill.png"), optimize=True)

    # Rill geometry on the terrain grid (geo_texel, 0.5 or 0.25 m), only on slopes. Nodes sit on texel corners.
    step = int(round(geo_texel / texel))
    m = n // step + 1
    xi = np.clip(np.arange(m) * step - 1, 0, n - 1)            # texel just below each node
    xj = np.clip(xi + 1, 0, n - 1)
    g = 0.25 * (geo[np.ix_(xi, xi)] + geo[np.ix_(xi, xj)] + geo[np.ix_(xj, xi)] + geo[np.ix_(xj, xj)])
    e = np.minimum(np.arange(m), np.arange(m)[::-1]) * geo_texel  # metres from the window edge
    fade = np.clip((e - 4.0) / 12.0, 0, 1)
    g *= fade[:, None] * fade[None, :]
    np.rint((g + 4.0) / 8.0 * 65535).clip(0, 65535).astype("<u2").tofile(os.path.join(d, "relief_geo.r16"))  # row 0 = south
    print(f"{site}: {n}x{n} @ {texel} m, relief p1 {np.percentile(relief, 1):.3f} p99 {np.percentile(relief, 99):.3f} m,"
          f" below -0.25 m {np.mean(relief < -0.25):.3f}, |g| p99 {np.percentile(gm, 99):.2f},"
          f" geo p1 {np.percentile(g, 1):.2f} p99 {np.percentile(g, 99):.2f} m")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("sites", nargs="*")
    ap.add_argument("--window", type=float, default=512.0)
    ap.add_argument("--texel", type=float, default=0.25)
    ap.add_argument("--droplets-per-cell", type=float, default=4.0)
    ap.add_argument("--depth", type=float, default=0.07, help="scale on the gully band (the particle model over-incises)")
    ap.add_argument("--fine-depth", type=float, default=0.26, help="scale on the fine rill band")
    ap.add_argument("--highpass", type=float, default=8.0, help="drop eroded relief wider than about twice this (m)")
    # Long-lived droplets with little evaporation carry runoff far enough to merge, so rills join into gullies
    # (a dendritic network) instead of running parallel down every face.
    ap.add_argument("--sim", type=float, nargs=7, default=[4.0, 0.04, 0.2, 0.3, 2, 0.003, 800],
                    metavar=("CAP", "ERODE", "DEPOSIT", "INERTIA", "RADIUS", "EVAPORATE", "MAX_LIFE"))
    ap.add_argument("--geo-depth", type=float, default=0.6, help="scale on the rill band baked into the terrain heights (slopes)")
    ap.add_argument("--geo-texel", type=float, default=0.25, help="terrain grid the rill geometry is baked for (m)")
    ap.add_argument("--flute-depth", type=float, default=0.22, help="rain flute relief on faces over ~25 deg (m per unit)")
    ap.add_argument("--terrace-k", type=float, default=1.8, help="strength of the hard-bed ledges on steep faces (0 = off)")
    ap.add_argument("--terrace-amp", type=float, default=1.0, help="soft limit of the ledge displacement (m)")
    ap.add_argument("--cache", help="keep the erosion result here and reuse it when only the encoding changes")
    a = ap.parse_args()
    sites = a.sites or sorted(s for s in os.listdir(TERRAIN) if os.path.isdir(os.path.join(TERRAIN, s)))
    with tempfile.TemporaryDirectory() as tmp:
        exe = os.path.join(tmp, "rill_erosion")
        subprocess.run(["gcc", "-O3", "-march=native", "-fopenmp", "-o", exe,
                        os.path.join(ROOT, "tools", "rill_erosion.c"), "-lm"], check=True)
        for s in sites:
            bake(s, a.window, a.texel, a.droplets_per_cell, exe, a.sim, a.depth, a.highpass, a.fine_depth, a.cache, a.geo_depth,
                 a.geo_texel, a.flute_depth, a.terrace_k, a.terrace_amp)


if __name__ == "__main__":
    sys.exit(main())
