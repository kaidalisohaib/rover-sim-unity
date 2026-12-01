#!/usr/bin/env python3
"""Download CC0 PBR textures, HDRIs, rock and plant models for the Drumheller sim, and
measure albedo colour against the photo-measured CIRC palette.

Usage (from repo root):
    tools/.venv/bin/python tools/fetch_materials.py            # everything
    tools/.venv/bin/python tools/fetch_materials.py textures   # or: hdri, models, colour

Sources: Poly Haven (api.polyhaven.com, CC0) and ambientCG (ambientcg.com, CC0 1.0).
Downloads are cached in tools/cache/dl/ (git-ignored). Downloaded files are treated as data
only: zips are read member-by-member with fixed output names, glTF is parsed by trimesh.

Outputs:
    Assets/Rover/Art/Textures/<asset>/<asset>_{albedo,normal,roughness,ao,height}.jpg
        normal maps are OpenGL convention (+Y up, green = up) as Unity expects
    Assets/Rover/Art/HDRI/<slug>_<res>.hdr
    Assets/Rover/Art/Rocks/<slug>/<slug>.obj + .mtl + textures   (Y-up, metres, glTF axes)
    Assets/Rover/Art/Plants/<slug>/...                           (same layout)
    tools/cache/materials_report.json (sizes, URLs, mean colours, tint suggestions)
"""
import io
import json
import os
import re
import shutil
import sys
import urllib.request
import zipfile

import numpy as np
from PIL import Image

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
ART = os.path.join(ROOT, "Assets/Rover/Art")
TEX = os.path.join(ART, "Textures")
HDRI = os.path.join(ART, "HDRI")
ROCKS = os.path.join(ART, "Rocks")
PLANTS = os.path.join(ART, "Plants")
DL = os.path.join(ROOT, "tools/cache/dl")
REPORT = os.path.join(ROOT, "tools/cache/materials_report.json")
UA = {"User-Agent": "rover-sim-asset-tool/1.0"}
Image.MAX_IMAGE_PIXELS = None

# Reference surface palette in docs/ASSETS.md, expressed as sRGB ranges
PALETTE = {
    "dry_sandstone": ("#A6B3B2", "#B7AD9C"),
    "bentonite": ("#AFB5B6", "#AFB5B6"),
    "drivable": ("#98928D", "#C1B7AC"),
    "grass": ("#7D7545", "#99954F"),
    "wet_clay": ("#575154", "#6A6262"),
    "grey_mudstone": ("#7D7E7B", "#7D7E7B"),
    "coal_seam": ("#505155", "#505155"),
}

# Poly Haven textures: slug -> palette class
PH_TEXTURES = {
    "dry_ground_01": "drivable",
    "rocky_trail": "drivable",
    "bicolour_gravel": "drivable",
    "mud_cracked_dry_riverbed_002": "bentonite",
    "rock_boulder_dry": "dry_sandstone",
    "sandstone_cracks": "dry_sandstone",
    "quarry_wall": "grey_mudstone",
    "brown_mud_02": "wet_clay",
    "withered_grass": "grass",
}
PH_MAPS = {"Diffuse": "albedo", "nor_gl": "normal", "Rough": "roughness", "AO": "ao", "Displacement": "height"}

# ambientCG materials: id -> palette class
ACG_TEXTURES = {
    "Ground091": "drivable",
    "Ground080": "bentonite",
    "Ground109": "drivable",
    "Gravel040": "drivable",
    "Rock035": "coal_seam",
}
ACG_MAPS = {"_Color.jpg": "albedo", "_NormalGL.jpg": "normal", "_Roughness.jpg": "roughness",
            "_AmbientOcclusion.jpg": "ao", "_Displacement.jpg": "height"}

# HDRIs: slug -> (resolution, purpose)
HDRIS = {
    "goegap": ("4k", "clear midday, open dry landscape"),
    "evening_field": ("4k", "golden hour, open field"),
    "belfast_open_field": ("4k", "overcast, open field"),
    "dry_field": ("2k", "partly cloudy afternoon, dry field (notes' midday pick)"),
}

# Models: slug -> (kind, triangle budget, palette class for the albedo check)
MODELS = {
    "namaqualand_boulder_02": ("rock", 10000, "dry_sandstone"),
    "namaqualand_boulder_04": ("rock", 10000, "dry_sandstone"),
    "namaqualand_boulder_05": ("rock", 10000, "dry_sandstone"),
    "rock_07": ("rock", 10000, "grey_mudstone"),
    "rock_09": ("rock", 10000, "grey_mudstone"),
    "moon_rock_01": ("rock", 8000, "bentonite"),
    "moon_rock_03": ("rock", 8000, "bentonite"),
    "moon_rock_05": ("rock", 8000, "bentonite"),
    "wild_rooibos_bush": ("plant", 25000, "grass"),
    "dry_branches_medium_01": ("plant", 20000, "grass"),
}


# ---------------------------------------------------------------- helpers
def fetch(url, dest):
    """Download url to dest unless cached. Returns dest."""
    if os.path.exists(dest) and os.path.getsize(dest) > 0:
        return dest
    os.makedirs(os.path.dirname(dest), exist_ok=True)
    req = urllib.request.Request(url, headers=UA)
    tmp = dest + ".part"
    with urllib.request.urlopen(req, timeout=300) as r, open(tmp, "wb") as fh:
        shutil.copyfileobj(r, fh, 1 << 20)
    os.replace(tmp, dest)
    return dest


def api_json(url, cache_name):
    p = fetch(url, os.path.join(DL, "api", cache_name))
    with open(p) as fh:
        return json.load(fh)


def srgb_to_lin(c):
    c = np.asarray(c, dtype=np.float64)
    return np.where(c <= 0.04045, c / 12.92, ((c + 0.055) / 1.055) ** 2.4)


def lin_to_srgb(c):
    c = np.clip(np.asarray(c, dtype=np.float64), 0, None)
    return np.where(c <= 0.0031308, c * 12.92, 1.055 * np.power(c, 1 / 2.4) - 0.055)


def hex_to_rgb(h):
    return np.array([int(h[i:i + 2], 16) for i in (1, 3, 5)]) / 255.0


def rgb_to_hex(c):
    c = np.clip(np.rint(np.asarray(c) * 255), 0, 255).astype(int)
    return "#%02X%02X%02X" % tuple(c)


def colour_stats(path, palette_class):
    im = Image.open(path)
    im = im.convert("RGBA") if im.mode in ("RGBA", "LA", "P") else im.convert("RGB")
    im.thumbnail((512, 512))
    a = np.asarray(im, dtype=np.float64) / 255.0
    px = srgb_to_lin(a[..., :3]).reshape(-1, 3)
    if a.shape[-1] == 4:  # only opaque texels (leaf cut-outs) count
        px = px[a[..., 3].ravel() > 0.5]
    mean_lin = px.mean(0)
    mean_srgb = lin_to_srgb(mean_lin)
    lo, hi = PALETTE[palette_class]
    target_lin = 0.5 * (srgb_to_lin(hex_to_rgb(lo)) + srgb_to_lin(hex_to_rgb(hi)))
    mult = target_lin / np.maximum(mean_lin, 1e-6)
    # a tint colour usable directly as URP _BaseColor (<= 1); if a channel needs > 1, scale
    # the whole tint down and report the extra brightness gain separately
    gain = max(1.0, float(mult.max()))
    tint = lin_to_srgb(mult / gain)
    in_lo, in_hi = srgb_to_lin(hex_to_rgb(lo)), srgb_to_lin(hex_to_rgb(hi))
    lum = lambda c: float(np.dot(c, [0.2126, 0.7152, 0.0722]))
    return {
        "mean_srgb": rgb_to_hex(mean_srgb),
        "mean_linear": [round(float(x), 4) for x in mean_lin],
        "palette_class": palette_class,
        "palette_range": f"{lo}..{hi}",
        "target_srgb": rgb_to_hex(lin_to_srgb(target_lin)),
        "luminance_ratio_to_target": round(lum(mean_lin) / lum(target_lin), 3),
        "within_range_luma": bool(min(lum(in_lo), lum(in_hi)) * 0.9 <= lum(mean_lin) <= max(lum(in_lo), lum(in_hi)) * 1.1),
        "tint_multiplier_linear": [round(float(x), 3) for x in mult],
        "tint_basecolor_srgb": rgb_to_hex(tint),
        "tint_extra_gain": round(gain, 3),
    }


def dir_size(p):
    return sum(os.path.getsize(os.path.join(dp, f)) for dp, _, fs in os.walk(p) for f in fs if not f.endswith(".meta"))


# ---------------------------------------------------------------- textures
def polyhaven_textures(report):
    for slug, cls in PH_TEXTURES.items():
        files = api_json(f"https://api.polyhaven.com/files/{slug}", f"ph_files_{slug}.json")
        info = api_json(f"https://api.polyhaven.com/info/{slug}", f"ph_info_{slug}.json")
        out = os.path.join(TEX, slug)
        os.makedirs(out, exist_ok=True)
        got = {}
        for key, suffix in PH_MAPS.items():
            if key not in files or "2k" not in files[key]:
                continue
            url = files[key]["2k"]["jpg"]["url"]
            src = fetch(url, os.path.join(DL, "polyhaven", slug, os.path.basename(url)))
            dst = os.path.join(out, f"{slug}_{suffix}.jpg")
            shutil.copyfile(src, dst)
            got[suffix] = url
        entry = {
            "source": "Poly Haven", "page": f"https://polyhaven.com/a/{slug}", "licence": "CC0",
            "authors": list(info.get("authors", {}).keys()), "maps": got,
            "normal_convention": "OpenGL (+Y), from nor_gl", "resolution": "2K jpg",
            "path": os.path.relpath(out, ROOT), "size_bytes": dir_size(out),
        }
        entry["colour"] = colour_stats(os.path.join(out, f"{slug}_albedo.jpg"), cls)
        report["textures"][slug] = entry
        print("texture", slug, entry["colour"]["mean_srgb"], entry["size_bytes"] // 1_000_000, "MB")


def ambientcg_textures(report):
    meta = api_json("https://ambientcg.com/api/v2/full_json?id=" + ",".join(ACG_TEXTURES)
                    + "&include=downloadData", "acg_full.json")
    links = {}
    for a in meta.get("foundAssets", []):
        for cat in a["downloadFolders"]["default"]["downloadFiletypeCategories"].values():
            for d in cat["downloads"]:
                if d["attribute"] == "2K-JPG":
                    links[a["assetId"]] = d["downloadLink"]
    for aid, cls in ACG_TEXTURES.items():
        url = links.get(aid, f"https://ambientcg.com/get?file={aid}_2K-JPG.zip")
        z = fetch(url, os.path.join(DL, "ambientcg", f"{aid}_2K-JPG.zip"))
        out = os.path.join(TEX, aid)
        os.makedirs(out, exist_ok=True)
        got = {}
        with zipfile.ZipFile(z) as zf:
            for member in zf.namelist():
                base = os.path.basename(member)
                for tail, suffix in ACG_MAPS.items():
                    if base == f"{aid}_2K-JPG{tail}":
                        # read bytes and write under our own fixed name (no path from the zip is used)
                        data = zf.read(member)
                        Image.open(io.BytesIO(data)).verify()
                        with open(os.path.join(out, f"{aid}_{suffix}.jpg"), "wb") as fh:
                            fh.write(data)
                        got[suffix] = base
        entry = {
            "source": "ambientCG", "page": f"https://ambientcg.com/view?id={aid}", "download": url,
            "licence": "CC0 1.0", "maps": got, "normal_convention": "OpenGL (+Y), from NormalGL",
            "resolution": "2K jpg", "path": os.path.relpath(out, ROOT), "size_bytes": dir_size(out),
        }
        entry["colour"] = colour_stats(os.path.join(out, f"{aid}_albedo.jpg"), cls)
        report["textures"][aid] = entry
        print("texture", aid, entry["colour"]["mean_srgb"], entry["size_bytes"] // 1_000_000, "MB")


# ---------------------------------------------------------------- HDRIs
def hdris(report):
    os.makedirs(HDRI, exist_ok=True)
    for slug, (res, purpose) in HDRIS.items():
        files = api_json(f"https://api.polyhaven.com/files/{slug}", f"ph_files_{slug}.json")
        info = api_json(f"https://api.polyhaven.com/info/{slug}", f"ph_info_{slug}.json")
        url = files["hdri"][res]["hdr"]["url"]
        dst = os.path.join(HDRI, f"{slug}_{res}.hdr")
        shutil.copyfile(fetch(url, os.path.join(DL, "polyhaven_hdri", os.path.basename(url))), dst)
        report["hdri"][slug] = {
            "source": "Poly Haven", "page": f"https://polyhaven.com/a/{slug}", "url": url, "licence": "CC0",
            "authors": list(info.get("authors", {}).keys()), "purpose": purpose,
            "evs_cap": info.get("evs_cap"), "whitebalance_K": info.get("whitebalance"),
            "path": os.path.relpath(dst, ROOT), "size_bytes": os.path.getsize(dst),
        }
        print("hdri", slug, os.path.getsize(dst) // 1_000_000, "MB")


# ---------------------------------------------------------------- models
def _safe_rel(p):
    p = p.replace("\\", "/")
    if p.startswith("/") or ".." in p.split("/") or re.search(r"[^A-Za-z0-9_./-]", p):
        raise ValueError("unsafe path in glTF include: " + p)
    return p


def _decimate_uv(v, f, uv, budget):
    """Texture-aware quadric decimation (pymeshlab). Returns verts, faces, normals, wedge uvs."""
    import pymeshlab
    ms = pymeshlab.MeshSet()
    ms.add_mesh(pymeshlab.Mesh(vertex_matrix=v, face_matrix=f, v_tex_coords_matrix=uv))
    ms.compute_texcoord_transfer_vertex_to_wedge()
    if len(f) > budget:
        ms.meshing_decimation_quadric_edge_collapse_with_texture(
            targetfacenum=int(budget), qualitythr=0.5, preserveboundary=True, optimalplacement=True,
            preservenormal=True)
    ms.compute_normal_per_vertex()
    m = ms.current_mesh()
    return (m.vertex_matrix(), m.face_matrix(), m.vertex_normal_matrix(),
            m.wedge_tex_coord_matrix().reshape(-1, 3, 2))


def _split_arm(arm_path, out_ao, out_rough):
    im = Image.open(arm_path).convert("RGB")
    r, g, _ = im.split()
    r.save(out_ao, quality=92)
    g.save(out_rough, quality=92)


def models(report):
    import trimesh
    for slug, (kind, budget, cls) in MODELS.items():
        files = api_json(f"https://api.polyhaven.com/files/{slug}", f"ph_files_{slug}.json")
        info = api_json(f"https://api.polyhaven.com/info/{slug}", f"ph_info_{slug}.json")
        g = files["gltf"]["2k"]["gltf"]
        cdir = os.path.join(DL, "polyhaven_models", slug)
        gpath = fetch(g["url"], os.path.join(cdir, os.path.basename(g["url"])))
        for rel, inc in g.get("include", {}).items():
            fetch(inc["url"], os.path.join(cdir, _safe_rel(rel)))
        with open(gpath) as fh:
            gj = json.load(fh)
        out = os.path.join(ROCKS if kind == "rock" else PLANTS, slug)
        if os.path.isdir(out):
            for fn in os.listdir(out):
                if not fn.endswith(".meta"):
                    os.remove(os.path.join(out, fn))
        os.makedirs(out, exist_ok=True)

        # material -> texture files (glTF: baseColor, normal (OpenGL), metallicRoughness = ARM)
        def img_uri(tex):
            if tex is None:
                return None
            return _safe_rel(gj["images"][gj["textures"][tex["index"]]["source"]]["uri"])
        mats = {}
        for i, mat in enumerate(gj.get("materials", [])):
            name = re.sub(r"[^A-Za-z0-9_]", "_", mat.get("name", f"mat{i}"))
            pbr = mat.get("pbrMetallicRoughness", {})
            mats[name] = {
                "albedo": img_uri(pbr.get("baseColorTexture")),
                "normal": img_uri(mat.get("normalTexture")),
                "arm": img_uri(pbr.get("metallicRoughnessTexture")),
                "ao": img_uri(mat.get("occlusionTexture")),
                "alpha": mat.get("alphaMode", "OPAQUE"),
                "cutoff": mat.get("alphaCutoff"),
            }
        # copy / split textures with clear suffixes. Output names come from the source image
        # stem (<stem>_diff_2k.jpg -> <stem>_albedo.jpg), so materials sharing an atlas share files.
        alpha_src = None
        if "Alpha" in files and "2k" in files["Alpha"]:
            fmt = "png" if "png" in files["Alpha"]["2k"] else "jpg"
            aurl = files["Alpha"]["2k"][fmt]["url"]
            alpha_src = fetch(aurl, os.path.join(cdir, "alpha", os.path.basename(aurl)))

        def stem_of(uri):
            b = os.path.splitext(os.path.basename(uri))[0]
            return re.sub(r"_(diff|nor_gl|nor_dx|arm|rough|ao)(_[0-9]+k)?$", "", b)

        mtl_lines, tex_report = [], {}
        for name, t in mats.items():
            entry = {}
            if t["albedo"]:
                st = stem_of(t["albedo"])
                if t["alpha"] in ("MASK", "BLEND") and alpha_src:
                    dst = f"{st}_albedo.png"  # RGBA: diffuse + Poly Haven alpha map
                    if not os.path.exists(os.path.join(out, dst)):
                        rgb = Image.open(os.path.join(cdir, t["albedo"])).convert("RGB")
                        a = Image.open(alpha_src).convert("L").resize(rgb.size)
                        rgb.putalpha(a)
                        rgb.save(os.path.join(out, dst), optimize=True)
                else:
                    dst = f"{st}_albedo{os.path.splitext(t['albedo'])[1].lower()}"
                    shutil.copyfile(os.path.join(cdir, t["albedo"]), os.path.join(out, dst))
                entry["albedo"] = dst
            if t["normal"]:
                dst = f"{stem_of(t['normal'])}_normal{os.path.splitext(t['normal'])[1].lower()}"
                shutil.copyfile(os.path.join(cdir, t["normal"]), os.path.join(out, dst))
                entry["normal"] = dst
            if t["arm"]:
                st = stem_of(t["arm"])
                entry["ao"], entry["roughness"] = f"{st}_ao.jpg", f"{st}_roughness.jpg"
                if not os.path.exists(os.path.join(out, entry["ao"])):
                    _split_arm(os.path.join(cdir, t["arm"]), os.path.join(out, entry["ao"]),
                               os.path.join(out, entry["roughness"]))
            entry["alpha_mode"] = t["alpha"]
            if t["cutoff"] is not None:
                entry["alpha_cutoff"] = t["cutoff"]
            tex_report[name] = entry
            mtl_lines += [f"newmtl {name}", "Kd 1 1 1", "Ka 0 0 0", "Ks 0 0 0", "illum 1"]
            if "albedo" in entry:
                mtl_lines.append(f"map_Kd {entry['albedo']}")
                if entry["albedo"].endswith(".png"):
                    mtl_lines.append(f"map_d {entry['albedo']}")
            if "normal" in entry:
                mtl_lines.append(f"norm {entry['normal']}")
                mtl_lines.append(f"map_Bump {entry['normal']}")
            mtl_lines.append("")
        with open(os.path.join(out, f"{slug}.mtl"), "w") as fh:
            fh.write("\n".join(mtl_lines))

        # geometry: glTF scene with node transforms applied, grouped by material, decimated
        scene = trimesh.load(gpath, force="scene")
        groups = {}
        for geom in scene.dump(concatenate=False):
            mname = getattr(getattr(geom.visual, "material", None), "name", None) or "default"
            mname = re.sub(r"[^A-Za-z0-9_]", "_", mname)
            groups.setdefault(mname, []).append(geom)
        tris_in = sum(len(gm.faces) for gl in groups.values() for gm in gl)
        lines = [f"# {slug} (Poly Haven, CC0). glTF axes: Y up, metres. Decimated by tools/fetch_materials.py",
                 f"mtllib {slug}.mtl"]
        voff = vtoff = 0
        tris_out = 0
        for mname, gl in groups.items():
            gm = trimesh.util.concatenate(gl)
            uv = getattr(gm.visual, "uv", None)
            if uv is None:
                uv = np.zeros((len(gm.vertices), 2))
            share = budget * len(gm.faces) / max(tris_in, 1)
            v, f, n, wuv = _decimate_uv(np.asarray(gm.vertices, float), np.asarray(gm.faces, np.int32),
                                        np.asarray(uv, float), max(share, 200))
            tris_out += len(f)
            wflat = np.round(wuv.reshape(-1, 2), 6)
            uniq, inv = np.unique(wflat, axis=0, return_inverse=True)
            inv = inv.reshape(-1, 3)
            lines.append(f"o {slug}_{mname}")
            lines += [f"v {x:.5f} {y:.5f} {z:.5f}" for x, y, z in v]
            lines += [f"vn {x:.4f} {y:.4f} {z:.4f}" for x, y, z in n]
            lines += [f"vt {s:.6f} {t:.6f}" for s, t in uniq]
            lines.append(f"usemtl {mname if mname in mats else next(iter(mats), 'default')}")
            for fi in range(len(f)):
                a = [f"{f[fi, k] + 1 + voff}/{inv[fi, k] + 1 + vtoff}/{f[fi, k] + 1 + voff}" for k in range(3)]
                lines.append("f " + " ".join(a))
            voff += len(v)
            vtoff += len(uniq)
        with open(os.path.join(out, f"{slug}.obj"), "w") as fh:
            fh.write("\n".join(lines) + "\n")
        b = scene.bounds
        albedos = [e["albedo"] for e in tex_report.values() if "albedo" in e]
        first_albedo = next((x for x in albedos if x.endswith(".png")), albedos[0] if albedos else None)
        report["models"][slug] = {
            "kind": kind, "source": "Poly Haven", "page": f"https://polyhaven.com/a/{slug}", "licence": "CC0",
            "authors": list(info.get("authors", {}).keys()), "gltf_url": g["url"],
            "tris_in": int(tris_in), "tris_out": int(tris_out),
            "size_m": [round(float(x), 3) for x in (b[1] - b[0])],
            "materials": tex_report, "path": os.path.relpath(out, ROOT), "size_bytes": dir_size(out),
            "colour": colour_stats(os.path.join(out, first_albedo), cls) if first_albedo else None,
        }
        print("model", slug, tris_in, "->", tris_out, "tris", report["models"][slug]["size_m"], "m",
              report["models"][slug]["size_bytes"] // 1_000_000, "MB")


def main():
    what = set(sys.argv[1:]) or {"textures", "hdri", "models"}
    report = {"textures": {}, "hdri": {}, "models": {}}
    if os.path.exists(REPORT):
        with open(REPORT) as fh:
            report.update(json.load(fh))
    if "textures" in what:
        polyhaven_textures(report)
        ambientcg_textures(report)
    if "hdri" in what:
        hdris(report)
    if "models" in what:
        models(report)
    if "colour" in what:
        for k, e in report["textures"].items():
            cls = PH_TEXTURES.get(k) or ACG_TEXTURES.get(k)
            e["colour"] = colour_stats(os.path.join(ROOT, e["path"], f"{k}_albedo.jpg"), cls)
    os.makedirs(os.path.dirname(REPORT), exist_ok=True)
    with open(REPORT, "w") as fh:
        json.dump(report, fh, indent=1)
    total = dir_size(ART) if os.path.isdir(ART) else 0
    print(f"Assets/Rover/Art total {total / 1e6:.0f} MB; report -> {REPORT}")


if __name__ == "__main__":
    main()
