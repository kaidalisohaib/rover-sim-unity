#!/usr/bin/env python3
"""Builds a blind real-vs-render comparison set.

Real photos and renders get the same treatment (3:2 centre crop, 900x600, JPEG q85, no metadata) and neutral
shuffled names, so size, aspect or compression cannot give them away. The answer key goes next to the set,
not inside it.

    python3 tools/review_blind.py <capture_dir> <real_dir> --renders s01,s02,... --n-real 9 --seed 0
"""
import argparse
import json
import random
from pathlib import Path

from PIL import Image


def prep(src, dst, size=(900, 600)):
    im = Image.open(src).convert("RGB")
    w, h = im.size
    target = size[0] / size[1]
    if w / h > target:
        nw = int(h * target)
        im = im.crop(((w - nw) // 2, 0, (w - nw) // 2 + nw, h))
    else:
        nh = int(w / target)
        im = im.crop((0, (h - nh) // 2, w, (h - nh) // 2 + nh))
    im.resize(size, Image.LANCZOS).save(dst, "JPEG", quality=85)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("capture")
    ap.add_argument("real_dir")
    ap.add_argument("--renders", required=True, help="comma-separated shot id prefixes")
    ap.add_argument("--n-real", type=int, default=9)
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()
    cap = Path(args.capture)
    out = cap / "blind"
    out.mkdir(exist_ok=True)
    for f in out.glob("*.jpg"):
        f.unlink()
    rng = random.Random(args.seed)
    renders = []
    for p in args.renders.split(","):
        renders += sorted(cap.glob(p.strip() + "*.png"))[:1]
    reals = sorted(Path(args.real_dir).glob("*.jpg"))
    reals = rng.sample(reals, min(args.n_real, len(reals)))
    items = [("render", f) for f in renders] + [("real", f) for f in reals]
    rng.shuffle(items)
    key = []
    for i, (kind, f) in enumerate(items, 1):
        name = f"img_{i:02d}.jpg"
        prep(f, out / name)
        key.append({"file": name, "kind": kind, "source": f.name})
    (cap / "blind_key.json").write_text(json.dumps(key, indent=1))
    print(f"{len(items)} images ({len(renders)} renders, {len(reals)} real) -> {out}")


if __name__ == "__main__":
    main()
