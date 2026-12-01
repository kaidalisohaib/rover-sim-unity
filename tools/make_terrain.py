#!/usr/bin/env python3
"""Build Unity heightmap tiles for CIRC sites from NRCan HRDEM 1 m lidar (AB-Drumheller-1m).

Usage (from repo root):
    tools/.venv/bin/python tools/make_terrain.py               # all sites
    tools/.venv/bin/python tools/make_terrain.py compound      # one site

For each site the output grid is 2049 x 2049 samples at exactly 1 m spacing in a local
azimuthal equidistant plane centred on the site (+proj=aeqd +lat_0 +lon_0 +datum=WGS84),
so +y is true north and +x is east at the centre. Sample (row r, col c) sits at
    x_m = c - 1024,  y_m = r - 1024        (row 0 = SOUTH edge, see meta.json "row_order")
The centre sample (1024, 1024) is the site lat/lon.

Datum chain per output sample (horizontal):
    aeqd(WGS84) -> lon/lat taken as ITRF2020 (= WGS 84 (G2296) to ~1 cm) at epoch 2027.6
    -> NAD83(CSRS)v8 (EPSG:10413, plate-fixed, epoch 2010) by the EPSG time-dependent Helmert
    -> EPSG:3979 Canada Atlas Lambert (the HRDEM grid) -> bilinear sample of the DTM/DSM.
Heights are CGVD2013 orthometric (HRDEM). Geoid N from CGG2013 (PROJ CDN grid
ca_nrc_CGG2013n83.tif, NAD83(CSRS) ellipsoid). ITRF2020 ellipsoidal height at 2027.6 is
    h = H + N + dh_itrf,  geoid_sep_wgs84_m = N + dh_itrf  (written to meta.json).

Only windows of the cloud-optimised GeoTIFFs are read through /vsicurl; the tiles are never
downloaded whole. Data: Open Government Licence - Canada.
"""
import json
import os
import sys
import time
import urllib.request

import numpy as np
import pyproj
import rasterio
from rasterio.windows import Window
from PIL import Image
from pyproj import CRS, Transformer
from scipy import ndimage

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
OUT = os.path.join(ROOT, "Assets/StreamingAssets/Terrain")
CACHE = os.path.join(ROOT, "tools/cache")
PROJ_DIR = os.path.join(CACHE, "proj")

BASE = "https://canelevation-dem.s3.ca-central-1.amazonaws.com/hrdem-lidar/AB-Drumheller-1m"
DTM_URL = BASE + "-dtm.tif"
DSM_URL = BASE + "-dsm.tif"
GEOID_GRIDS = ["ca_nrc_CGG2013n83.tif", "ca_nrc_CGG2013an83.tif"]

SITES = {
    "compound": (51.4705, -112.7522),
    "first_st": (51.4525, -112.7143),
    "rosedale": (51.4226, -112.6408),
    "circ_central": (51.4670, -112.7061),
}
# Report section 2 slope table (nearest DTM pixel at each 2024 pin, no datum shift)
EXPECTED_CENTRE_H = {"circ_central": 683.7, "compound": 691.6}

N = 2049
HALF = (N - 1) // 2  # 1024
EPOCH = 2027.6  # CIRC 2027, Aug 6-9
GDAL_ENV = dict(GDAL_DISABLE_READDIR_ON_OPEN="EMPTY_DIR", CPL_VSIL_CURL_ALLOWED_EXTENSIONS=".tif",
                GDAL_HTTP_MULTIRANGE="YES", GDAL_HTTP_MERGE_CONSECUTIVE_RANGES="YES",
                VSI_CACHE="TRUE", GDAL_CACHEMAX=512)


def ensure_geoid():
    os.makedirs(PROJ_DIR, exist_ok=True)
    for g in GEOID_GRIDS:
        p = os.path.join(PROJ_DIR, g)
        if not os.path.exists(p):
            print("downloading geoid grid", g)
            urllib.request.urlretrieve("https://cdn.proj.org/" + g, p)
    pyproj.datadir.append_data_dir(PROJ_DIR)


def geoid_n(lat, lon, grid):
    t = Transformer.from_pipeline(
        f"+proj=pipeline +step +proj=axisswap +order=2,1 +step +proj=unitconvert +xy_in=deg +xy_out=rad "
        f"+step +proj=vgridshift +grids={os.path.join(PROJ_DIR, grid)} +multiplier=1 "
        f"+step +proj=unitconvert +xy_in=rad +xy_out=deg +step +proj=axisswap +order=2,1")
    # vgridshift forward: h = H + N  (orthometric -> ellipsoidal)
    _, _, h = t.transform(lat, lon, 0.0)
    return float(h)


def itrf_to_nad83(lon, lat, h=None, version="v8"):
    dst = {"v8": "EPSG:10413", "v7": "EPSG:8254"}[version]
    t = Transformer.from_crs("EPSG:9989", dst, always_xy=True)
    z = np.zeros_like(lon) if h is None else h
    tt = np.full_like(lon, EPOCH)
    x, y, zz, _ = t.transform(lon, lat, z, tt)
    return x, y, zz


def read_window(url, xs, ys, margin=8):
    """Read the source window covering EPSG:3979 points xs, ys; return array + pixel coords."""
    with rasterio.Env(**GDAL_ENV):
        with rasterio.open(url) as src:
            inv = ~src.transform
            cols, rows = inv * (xs, ys)  # continuous pixel coords (pixel corner origin)
            c0 = int(np.floor(cols.min())) - margin
            r0 = int(np.floor(rows.min())) - margin
            c1 = int(np.ceil(cols.max())) + margin
            r1 = int(np.ceil(rows.max())) + margin
            win = Window(c0, r0, c1 - c0, r1 - r0)
            a = src.read(1, window=win, boundless=True, fill_value=src.nodata).astype(np.float64)
            nod = src.nodata
    valid = (a != nod) & np.isfinite(a) & (a > -1000)
    nodata_frac_window = 1.0 - valid.mean()
    if not valid.all():
        # nearest-valid fill so bilinear sampling never mixes in nodata
        idx = ndimage.distance_transform_edt(~valid, return_distances=False, return_indices=True)
        a = a[tuple(idx)]
    # pixel centres are at integer + 0.5 in continuous pixel coords
    pr = rows - r0 - 0.5
    pc = cols - c0 - 0.5
    vmask = ndimage.map_coordinates(valid.astype(np.float32), [pr.ravel(), pc.ravel()], order=0)
    out = ndimage.map_coordinates(a, [pr.ravel(), pc.ravel()], order=1, mode="nearest")
    return out.reshape(xs.shape), (1.0 - vmask.reshape(xs.shape)).mean(), nodata_frac_window


def nearest_pixel_value(url, lat, lon):
    """Report-style check: nearest DTM pixel at the pin, lat/lon taken as NAD83(CSRS), no shift."""
    x, y = Transformer.from_crs("EPSG:4617", "EPSG:3979", always_xy=True).transform(lon, lat)
    with rasterio.Env(**GDAL_ENV):
        with rasterio.open(url) as src:
            return float(next(src.sample([(x, y)]))[0])


def to_png8(a, path):
    Image.fromarray(np.clip(np.rint(a), 0, 255).astype(np.uint8)[::-1]).save(path, optimize=True)  # north up


def hillshade(z, az=315.0, alt=45.0, dx=1.0):
    gy, gx = np.gradient(z, dx)  # rows increase northward -> gy = dz/dnorth
    slope = np.arctan(np.hypot(gx, gy))
    aspect = np.arctan2(-gx, -gy)  # direction of steepest descent, clockwise from north
    azr, altr = np.radians(az), np.radians(alt)
    hs = np.sin(altr) * np.cos(slope) + np.cos(altr) * np.sin(slope) * np.cos(azr - aspect)
    return np.clip(hs, 0, 1) * 255


def build(site, lat0, lon0):
    t0 = time.time()
    d = os.path.join(OUT, site)
    os.makedirs(d, exist_ok=True)
    aeqd = f"+proj=aeqd +lat_0={lat0} +lon_0={lon0} +x_0=0 +y_0=0 +datum=WGS84 +units=m +no_defs"
    off = np.arange(N, dtype=np.float64) - HALF
    X, Y = np.meshgrid(off, off)  # row index -> y (south to north), col -> x (west to east)
    lon, lat = Transformer.from_crs(aeqd, "EPSG:4326", always_xy=True).transform(X, Y)
    nlon, nlat, _ = itrf_to_nad83(lon, lat)
    ex, ey = Transformer.from_crs("EPSG:4617", "EPSG:3979", always_xy=True).transform(nlon, nlat)

    dtm, dtm_nod, dtm_nod_win = read_window(DTM_URL, ex, ey)
    dsm, dsm_nod, _ = read_window(DSM_URL, ex, ey)

    # horizontal datum shift at the centre, metres (east, north) of NAD83 vs ITRF2020 coordinates
    geod = pyproj.Geod(ellps="WGS84")
    c = HALF
    az, _, dist = geod.inv(lon[c, c], lat[c, c], nlon[c, c], nlat[c, c])
    shift_e, shift_n = dist * np.sin(np.radians(az)), dist * np.cos(np.radians(az))
    v7lon, v7lat, _ = itrf_to_nad83(np.array([lon0]), np.array([lat0]), version="v7")
    _, _, d78 = geod.inv(nlon[c, c], nlat[c, c], v7lon[0], v7lat[0])

    # vertical: geoid N on NAD83(CSRS) + NAD83 -> ITRF2020 ellipsoidal offset
    N13 = geoid_n(nlat[c, c], nlon[c, c], "ca_nrc_CGG2013n83.tif")
    N13a = geoid_n(nlat[c, c], nlon[c, c], "ca_nrc_CGG2013an83.tif")
    t = Transformer.from_crs("EPSG:10413", "EPSG:9989", always_xy=True)
    hc = float(dtm[c, c])
    _, _, h_itrf, _ = t.transform(nlon[c, c], nlat[c, c], hc + N13, EPOCH)
    dh = h_itrf - (hc + N13)

    hmin, hmax = float(dtm.min()), float(dtm.max())
    span = hmax - hmin
    q = np.rint((dtm - hmin) / span * 65535).astype("<u2")
    q.tofile(os.path.join(d, "height.r16"))  # row 0 = south, little-endian

    # 513 variant: 4 m spacing, same normalisation, anti-aliased then every 4th sample
    sm = ndimage.gaussian_filter(dtm, 1.5, mode="nearest")[::4, ::4]
    np.rint((sm - hmin) / span * 65535).clip(0, 65535).astype("<u2").tofile(os.path.join(d, "height_513.r16"))

    # analysis maps (1 m, 2049 x 2049, PNG north-up)
    gy, gx = np.gradient(dtm, 1.0)
    slope = np.degrees(np.arctan(np.hypot(gx, gy)))
    to_png8(slope * 255.0 / 90.0, os.path.join(d, "slope.png"))
    canopy = np.clip(dsm - dtm, 0, None)
    to_png8(canopy / 0.05, os.path.join(d, "canopy.png"))
    zs = ndimage.gaussian_filter(dtm, 2.0, mode="nearest")
    convex = -ndimage.laplace(zs)  # 1/m units for 1 m spacing; + = ridge/convex, - = channel
    to_png8(128 + convex * 635.0, os.path.join(d, "curvature.png"))
    hs = hillshade(dtm)
    Image.fromarray(hs.astype(np.uint8)[::-1]).resize((1025, 1025), Image.LANCZOS).save(
        os.path.join(d, "preview.png"), optimize=True)

    expected = EXPECTED_CENTRE_H.get(site)
    nearest = nearest_pixel_value(DTM_URL, lat0, lon0)
    meta = {
        "site": site,
        "center_lat": lat0,
        "center_lon": lon0,
        "center_datum": "WGS 84 / ITRF2020 at epoch 2027.6 (GNSS frame)",
        "projection": aeqd,
        "axes": "+x east, +y true north at the centre (local tangent plane, metres)",
        "size_m": float(N - 1),
        "resolution_m": 1.0,
        "samples": N,
        "row_order": "south_to_north",
        "row_order_note": "height.r16 is row-major uint16 LE; row 0 is the SOUTH edge (y=-1024 m), col 0 the WEST edge (x=-1024 m); "
                          "sample (r,c) is at x=c-1024, y=r-1024 m. This matches Unity TerrainData.SetHeights(heights[z,x]). "
                          "PNG maps are stored north-up (image top = north), so Texture2D.LoadImage gives v=0 at the south edge.",
        "height_encoding": "h = min_h_m + value/65535 * (max_h_m - min_h_m)",
        "min_h_m": round(hmin, 3),
        "max_h_m": round(hmax, 3),
        "height_datum": "CGVD2013 orthometric (HRDEM)",
        "center_h_m": round(hc, 3),
        "geoid_model": "CGG2013 (PROJ grid ca_nrc_CGG2013n83.tif), NAD83(CSRS) ellipsoid",
        "geoid_sep_m": round(N13, 3),
        "geoid_sep_cgg2013a_m": round(N13a, 3),
        "nad83_to_itrf2020_dh_m": round(dh, 3),
        "geoid_sep_wgs84_m": round(N13 + dh, 3),
        "ellipsoidal_note": "NavSatFix altitude (WGS 84 ellipsoidal) = orthometric terrain height + geoid_sep_wgs84_m",
        "datum_shift_center_m": {"east": round(shift_e, 3), "north": round(shift_n, 3),
                                 "note": "NAD83(CSRS)v8 coordinates minus ITRF2020@2027.6 coordinates of the same point; applied when sampling"},
        "datum_residual_m": round(max(0.05, d78), 3),
        "files": {
            "height.r16": f"{N}x{N} uint16 LE, 1 m",
            "height_513.r16": "513x513 uint16 LE, 4 m spacing (gaussian sigma 1.5 m then every 4th sample), same min/max as height.r16",
            "slope.png": "8-bit, slope_deg = value * 90/255",
            "canopy.png": "8-bit, DSM - DTM (vegetation/object height) = value * 0.05 m, clipped at 12.75 m",
            "curvature.png": "8-bit, convexity = -Laplacian(DTM smoothed sigma 2 m) = (value-128)/635 per m; >128 ridge/convex, <128 channel/concave",
            "preview.png": "1025x1025 hillshade (az 315, alt 45), north up",
        },
        "nodata_fraction": round(float(dtm_nod), 6),
        "nodata_fraction_dsm": round(float(dsm_nod), 6),
        "source": {"dtm": DTM_URL, "dsm": DSM_URL, "project": "NRCan HRDEM lidar AB-Drumheller-1m (acquired 2018-05-26)",
                   "source_crs": "EPSG:3979 NAD83(CSRS) / Canada Atlas Lambert + CGVD2013",
                   "stac": "https://datacube.services.geo.ca/stac/api/collections/hrdem-lidar/items/AB-Drumheller-1m"},
        "licence": "Open Government Licence - Canada (OGL-Canada-2.0), https://open.canada.ca/en/open-government-licence-canada",
        "attribution": "Contains information licensed under the Open Government Licence - Canada",
        "validation": {"expected_center_h_m_report": expected, "nearest_pixel_at_pin_no_shift_m": round(nearest, 3),
                       "tile_center_sample_m": round(hc, 3)},
        "generator": "tools/make_terrain.py",
    }
    with open(os.path.join(d, "meta.json"), "w") as fh:
        json.dump(meta, fh, indent=2)
    print(f"{site}: h {hmin:.2f}..{hmax:.2f} centre {hc:.2f} (pin nearest {nearest:.2f}, report {expected}) "
          f"N {N13:.3f} dh {dh:.3f} shift E{shift_e:.3f} N{shift_n:.3f} nodata {dtm_nod:.4f} "
          f"slope p50/p90 {np.percentile(slope,50):.1f}/{np.percentile(slope,90):.1f}  {time.time()-t0:.0f}s")
    return meta


def main():
    ensure_geoid()
    sites = sys.argv[1:] or list(SITES)
    for s in sites:
        build(s, *SITES[s])


if __name__ == "__main__":
    main()
