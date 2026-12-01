#!/usr/bin/env python3
"""Image statistics for render review rounds.

For each shot in <capture>/manifest.json: black/blown-out frame checks, and per band (sky, far, near)
mean CIELAB colour, contrast, colourfulness and high-frequency detail. Shots whose note names reference
photos ("cf. name1, name2") are compared with those photos (delta E of the band means, detail ratio).

    python3 tools/review_metrics.py <capture_dir> [--ref-dir docs/review/ref] [--prev <capture_dir>]

Writes <capture_dir>/metrics.json and prints a table. Exit code 1 if a gate fails.
"""
import argparse
import json
import re
import sys
from pathlib import Path

import numpy as np
from PIL import Image


def srgb_to_lab(rgb):
    c = rgb.astype(np.float64) / 255.0
    lin = np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)
    m = np.array([[0.4124564, 0.3575761, 0.1804375],
                  [0.2126729, 0.7151522, 0.0721750],
                  [0.0193339, 0.1191920, 0.9503041]])
    xyz = lin @ m.T / np.array([0.95047, 1.0, 1.08883])
    f = np.where(xyz > 216 / 24389, np.cbrt(xyz), (24389 / 27 * xyz + 16) / 116)
    L = 116 * f[..., 1] - 16
    a = 500 * (f[..., 0] - f[..., 1])
    b = 200 * (f[..., 1] - f[..., 2])
    return np.stack([L, a, b], -1)


def laplacian_var(gray):
    g = gray.astype(np.float64)
    lap = -4 * g[1:-1, 1:-1] + g[:-2, 1:-1] + g[2:, 1:-1] + g[1:-1, :-2] + g[1:-1, 2:]
    return float(lap.var())


def colourfulness(rgb):
    r, g, b = [rgb[..., i].astype(np.float64) for i in range(3)]
    rg, yb = r - g, 0.5 * (r + g) - b
    return float(np.hypot(rg.std(), yb.std()) + 0.3 * np.hypot(rg.mean(), yb.mean()))


def sky_mask(rgb, lab):
    h = rgb.shape[0]
    rows = np.arange(h)[:, None] < h * 0.65
    r, g, b = [rgb[..., i].astype(np.int32) for i in range(3)]
    bright = lab[..., 0] > 45
    bluish = (b >= r) & (lab[..., 2] < 5)
    grey_cloud = (lab[..., 0] > 75) & (np.abs(lab[..., 1]) < 6) & (np.abs(lab[..., 2]) < 12)
    return rows & bright & (bluish | grey_cloud)


def stats(path, size=(640, 360)):
    img = Image.open(path).convert("RGB")
    img = img.resize(size, Image.BILINEAR) if img.size != size else img
    rgb = np.asarray(img)
    lab = srgb_to_lab(rgb)
    gray = lab[..., 0]
    h = rgb.shape[0]
    sky = sky_mask(rgb, lab)
    ground = ~sky
    rows = np.arange(h)[:, None].repeat(rgb.shape[1], 1)
    near = ground & (rows >= int(h * 0.7))
    far = ground & (rows < int(h * 0.7))
    out = {
        "mean_L": float(gray.mean()),
        "black_frac": float((gray < 3).mean()),
        "white_frac": float((gray > 98).mean()),
        "sky_frac": float(sky.mean()),
        "colourfulness": colourfulness(rgb),
        "detail": laplacian_var(gray),
    }
    for name, m in (("sky", sky), ("far", far), ("near", near)):
        if m.sum() < 200:
            out[name] = None
            continue
        v = lab[m]
        ys, xs = np.where(m)
        crop = gray[ys.min():ys.max() + 1, xs.min():xs.max() + 1]
        out[name] = {
            "frac": float(m.mean()),
            "lab_mean": [round(float(x), 2) for x in v.mean(0)],
            "L_std": round(float(v[:, 0].std()), 2),
            "detail": round(laplacian_var(crop), 2) if min(crop.shape) > 4 else None,
        }
    return out


def delta_e(a, b):
    return float(np.linalg.norm(np.array(a) - np.array(b)))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("capture")
    ap.add_argument("--ref-dir", default="docs/review/ref")
    ap.add_argument("--prev")
    args = ap.parse_args()
    cap = Path(args.capture)
    manifest = json.loads((cap / "manifest.json").read_text())
    ref_dir = Path(args.ref_dir)
    prev = {}
    if args.prev and (Path(args.prev) / "metrics.json").exists():
        prev = {s["id"]: s for s in json.loads((Path(args.prev) / "metrics.json").read_text())["shots"]}

    shots, failures = [], []
    ref_cache = {}
    for s in manifest["shots"]:
        st = stats(cap / s["file"])
        st["id"] = s["id"]
        if st["black_frac"] > 0.5 or st["mean_L"] < 5:
            failures.append(f"{s['id']}: black frame (mean L {st['mean_L']:.1f}, black {st['black_frac']:.0%})")
        if st["white_frac"] > 0.3:
            failures.append(f"{s['id']}: blown out ({st['white_frac']:.0%} white)")
        refs = re.findall(r"cf\. ([^)]*)", s.get("note") or "")
        names = [n for r in refs for n in re.findall(r"[A-Za-z0-9][A-Za-z0-9_\-]*", r)]
        comp = []
        for n in names:
            files = sorted(ref_dir.glob(n + "*.*"))
            if not files:
                continue
            f = files[0]
            if f not in ref_cache:
                ref_cache[f] = stats(f)
            rs = ref_cache[f]
            c = {"ref": f.name}
            for band in ("sky", "far", "near"):
                if st.get(band) and rs.get(band):
                    c[f"dE_{band}"] = round(delta_e(st[band]["lab_mean"], rs[band]["lab_mean"]), 1)
                    if st[band]["detail"] and rs[band]["detail"]:
                        c[f"detail_ratio_{band}"] = round(st[band]["detail"] / rs[band]["detail"], 2)
            c["colourfulness_ratio"] = round(st["colourfulness"] / max(1e-6, rs["colourfulness"]), 2)
            comp.append(c)
        st["vs_ref"] = comp
        if s["id"] in prev:
            st["d_mean_L_vs_prev"] = round(st["mean_L"] - prev[s["id"]]["mean_L"], 2)
        shots.append(st)

    perf = None
    if (cap / "perf.json").exists():
        perf = json.loads((cap / "perf.json").read_text())
        if perf.get("avgFps", 999) < 60:
            failures.append(f"perf: {perf['avgFps']:.1f} fps < 60")

    out = {"shots": shots, "perf": perf, "failures": failures}
    (cap / "metrics.json").write_text(json.dumps(out, indent=1))

    print(f"{'shot':28} {'L':>5} {'sky%':>5} {'colour':>6} {'detail':>7}  vs ref (dE far/near, detail ratio far/near)")
    for st in shots:
        refs = "; ".join(
            f"{c['ref'][:22]} dE {c.get('dE_far', '-')}/{c.get('dE_near', '-')} det {c.get('detail_ratio_far', '-')}/{c.get('detail_ratio_near', '-')}"
            for c in st["vs_ref"][:2])
        print(f"{st['id'][:28]:28} {st['mean_L']:5.1f} {st['sky_frac']*100:5.1f} {st['colourfulness']:6.1f} {st['detail']:7.1f}  {refs}")
    if perf:
        print(f"perf: {perf.get('avgFps')} fps, p95 frame {perf.get('frameMs', {}).get('p95')} ms")
    for f in failures:
        print("FAIL", f)
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
