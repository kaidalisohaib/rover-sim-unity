#!/usr/bin/env python3
"""Take the aerosol glow out of the sun side of an equirectangular HDRI.

The bundled partly cloudy panorama was shot under hazy air: the sky within ~90 deg of the sun is several times
brighter and much whiter than the opposite half, so a camera facing the sun sees a white sky where the prairie
sky is still blue. For every pixel, the large-scale (blurred) colour is pulled toward the clear-sky colour of the
same elevation on the far side of the sky, fading out with angle from the sun; the sun disk and the cloud detail
are kept.

With --flat, the open sky above the horizon is then evened out toward one colour (the brightness of the low sky,
the chroma of the 30 deg sky): the site photos show a nearly uniform pale blue sky (L* ~81, b* -13..-21 from the
top of the frame to the hills), where the panorama goes from a dark saturated zenith to a pale horizon.

usage: tools/dehaze_hdri.py <in.hdr> <out.hdr> [--strength 0.75] [--horizon 0.6] [--flat 0.5]
"""
import argparse

import numpy as np


def read_hdr(path):
    with open(path, "rb") as f:
        while f.readline().strip() != b"":
            pass
        dims = f.readline().split()
        H, W = int(dims[1]), int(dims[3])
        data = np.frombuffer(f.read(), dtype=np.uint8)
    out = np.zeros((H, W, 4), np.uint8)
    pos = 0
    for y in range(H):
        if data[pos] != 2 or data[pos + 1] != 2:
            raise ValueError("only new-style RLE scanlines are supported")
        pos += 4
        for c in range(4):
            x = 0
            while x < W:
                n = int(data[pos]); pos += 1
                if n > 128:
                    n -= 128
                    out[y, x:x + n, c] = data[pos]; pos += 1
                else:
                    out[y, x:x + n, c] = data[pos:pos + n]; pos += n
                x += n
    e = out[..., 3].astype(np.int32)
    scale = np.where(e > 0, np.ldexp(1.0, e - 136), 0.0)
    return out[..., :3].astype(np.float64) * scale[..., None]


def write_hdr(path, rgb):
    H, W, _ = rgb.shape
    m = rgb.max(axis=2)
    mant, ex = np.frexp(m)
    ok = m > 1e-32
    sc = np.where(ok, mant * 256.0 / np.where(ok, m, 1.0), 0.0)
    rgbe = np.zeros((H, W, 4), np.uint8)
    rgbe[..., :3] = np.clip(rgb * sc[..., None], 0, 255).astype(np.uint8)
    rgbe[..., 3] = np.where(ok, ex + 128, 0).astype(np.uint8)
    with open(path, "wb") as f:
        f.write(b"#?RADIANCE\nFORMAT=32-bit_rle_rgbe\n\n" + f"-Y {H} +X {W}\n".encode())
        for y in range(H):
            f.write(bytes([2, 2, W >> 8, W & 255]))
            for c in range(4):
                row = rgbe[y, :, c]
                for x0 in range(0, W, 128):
                    chunk = row[x0:x0 + 128]
                    f.write(bytes([len(chunk)]) + chunk.tobytes())


def blur_wrap(img, sigma):
    """Gaussian blur, wrapping horizontally and clamping vertically."""
    r = int(3 * sigma) + 1
    k = np.exp(-0.5 * (np.arange(-r, r + 1) / sigma) ** 2)
    k /= k.sum()
    out = img
    p = np.concatenate([out[:, -r:], out, out[:, :r]], axis=1)
    out = sum(k[i] * p[:, i:i + img.shape[1]] for i in range(2 * r + 1))
    p = np.concatenate([np.repeat(out[:1], r, 0), out, np.repeat(out[-1:], r, 0)], axis=0)
    return sum(k[i] * p[i:i + img.shape[0]] for i in range(2 * r + 1))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("src")
    ap.add_argument("dst")
    ap.add_argument("--strength", type=float, default=0.75)
    ap.add_argument("--horizon", type=float, default=0.0,
                    help="pull the sky below ~25 deg elevation toward the 30 deg clear-sky level (0 = off)")
    ap.add_argument("--flat", type=float, default=0.0,
                    help="even the clear sky out over elevation toward the low-sky brightness and 30 deg chroma (0 = off)")
    a = ap.parse_args()

    h = read_hdr(a.src)
    H, W, _ = h.shape
    lum = h.mean(axis=2)
    ys, xs = np.nonzero(lum >= np.percentile(lum, 99.99))
    sun_u = (np.angle(np.exp(2j * np.pi * xs / W).mean()) / (2 * np.pi)) % 1.0
    sun_el = np.radians(90 - (ys.mean() + 0.5) / H * 180)

    el = np.radians(90 - (np.arange(H) + 0.5) / H * 180)[:, None]
    az = 2 * np.pi * ((np.arange(W) + 0.5) / W - sun_u)[None, :]
    cos_t = np.sin(el) * np.sin(sun_el) + np.cos(el) * np.cos(sun_el) * np.cos(az)
    theta = np.degrees(np.arccos(np.clip(cos_t, -1, 1)))

    # Clear-sky colour per elevation: the darkest tenth of each row (open sky on the side away from the sun; clouds
    # and glow are brighter), smoothed over elevation so the reference has no steps.
    ref = np.zeros((H, 3))
    for y in range(H):
        rl = lum[y]
        ref[y] = h[y][rl <= np.percentile(rl, 10)].mean(axis=0)
    k = np.exp(-0.5 * (np.arange(-40, 41) / 14.0) ** 2); k /= k.sum()
    ref = np.stack([np.convolve(np.pad(ref[:, c], 40, mode="edge"), k, mode="valid") for c in range(3)], axis=1)

    # Large-scale colour: blur a 4x downsampled copy (sigma ~6 deg), then upsample.
    f = 4
    small = h.reshape(H // f, f, W // f, f, 3).mean(axis=(1, 3))
    small = np.minimum(small, np.percentile(small, 99.5))      # keep the sun from bleeding into the blur
    sb = blur_wrap(small, 8.0)
    big = np.repeat(np.repeat(sb, f, axis=0), f, axis=1)

    # Brightness follows the clear-sky reference; the colour shift toward blue only applies to open sky, so clouds
    # near the sun dim without turning purple.
    ref_l = ref.mean(axis=1)[:, None]
    big_l = np.maximum(big.mean(axis=2), 1e-6)
    lr = np.clip(ref_l / big_l, 0.15, 1.0)[..., None]
    chroma = np.clip((ref[:, None, :] / ref_l[..., None]) / np.maximum(big / big_l[..., None], 1e-6), 0.5, 2.0)
    cloud = np.clip((lum / big_l - 1.1) / 0.5, 0, 1)[..., None]
    ratio = lr * chroma ** (0.6 * (1 - cloud))
    w = np.clip((100 - theta) / 70, 0, 1)                      # full effect within 30 deg, none past 100 deg
    w = w * w * (3 - 2 * w) * np.clip((theta - 2.0) / 4.0, 0, 1)  # leave the sun disk alone
    out = h * ratio ** (a.strength * w[..., None])
    if a.horizon > 0:
        # Horizon band: low hazy sky is ~2x the 30 deg level in this panorama, which a camera exposed for the ground
        # renders white over the lower third of the frame. Brightness and colour move toward the 30 deg clear sky,
        # fully at the horizon, not at all above 25 deg; clouds keep their contrast (the gain is per row).
        y30 = int(round((90 - 30) / 180 * H))
        ref30 = ref[y30]
        el_deg = np.degrees(el[:, 0])
        fade = 1 - np.clip(el_deg / 25.0, 0, 1)
        fade = fade * fade * (3 - 2 * fade) * (el_deg > -2)
        gl = np.clip(ref30.mean() / np.maximum(ref.mean(axis=1), 1e-6), 0.4, 1.0)
        gc = np.clip((ref30 / ref30.mean()) / np.maximum(ref / ref.mean(axis=1, keepdims=True), 1e-6), 0.6, 1.6)
        g = (gl[:, None] * gc ** 0.5) ** (a.horizon * fade[:, None])
        out = out * g[:, None, :]
    if a.flat > 0:
        lo = out.mean(axis=2)
        refo = np.zeros((H, 3))
        for y in range(H):
            refo[y] = out[y][lo[y] <= np.percentile(lo[y], 10)].mean(axis=0)
        refo = np.stack([np.convolve(np.pad(refo[:, c], 40, mode="edge"), k, mode="valid") for c in range(3)], axis=1)
        el_deg = np.degrees(el[:, 0])
        rl = refo.mean(axis=1)
        tl = rl[int(round((90 - 12) / 180 * H))]
        c30 = refo[int(round((90 - 30) / 180 * H))] / rl[int(round((90 - 30) / 180 * H))]
        gl = np.clip(tl / np.maximum(rl, 1e-6), 0.5, 2.5)
        gc = np.clip(c30[None, :] / np.maximum(refo / rl[:, None], 1e-6), 0.6, 1.6)
        on = np.clip((el_deg + 2.0) / 4.0, 0, 1)               # below the horizon the panorama is left as is
        g = (gl[:, None] * gc) ** (a.flat * on[:, None])
        out = out * g[:, None, :]
        print("flat gain at el 80/45/30/12/4:", [g[int(round((90 - e) / 180 * H))].round(2).tolist() for e in (80, 45, 30, 12, 4)])
    write_hdr(a.dst, out)
    print(f"sun u {sun_u:.3f} el {np.degrees(sun_el):.1f}; glow ratio within 30 deg: "
          f"{(big[theta < 30].mean(axis=0) / ref.mean(axis=0)).round(2)}")


if __name__ == "__main__":
    main()
