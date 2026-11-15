#!/usr/bin/env python3
"""Build a Gazebo world of a real place from elevation data + an aerial photo.

For a square area around a take-off point it downloads
  - the surface model (DSM): the height of the ground *including* trees and
    buildings, and
  - the orthophoto: an aerial / satellite photo corrected to map scale,
from one of three sources (`source` in SITES):
  nl      Dutch open data, no login: AHN lidar DSM (0.5 m) + PDOK aerial photo (8 cm)
  dk      Danish open data (Dataforsyningen): DHM lidar DSM (0.4 m) + GeoDanmark
          aerial photo (12.5 cm). Needs a free token from dataforsyningen.dk in the
          environment variable DATAFORSYNINGEN_TOKEN (Simulation/.env, see README)
  global  anywhere, no login: Copernicus GLO-30 DSM (30 m, satellite radar) +
          Esri World Imagery (satellite photo, ~0.5-1 m)

The DSM becomes a 3-D mesh (one height every --grid metres), cut into square
tiles, and each tile gets its own photo as texture. A coarse photo of a much
larger area lies under it, so the cameras still see the real landscape past
the edge. The cameras look straight down, so this "2.5-D" surface looks like
a real 3-D scan; only walls and the undersides of trees are missing.

Sites:
  teuge     Teuge airfield (NL), 1.2 km at 12.5 cm: for low flights (<= 150 m)
  pokrovsk  farmland west of Pokrovsk (Donetsk oblast, UA), 12 km at 1 m: for 3000 m
  aau       AAU east campus, Aalborg (DK), 12 km at 1 m: for 3000 m

Written files:
  models/<site>_terrain/   model.sdf, model.config; meshes/ + materials/ (downloaded, not in git)
  worlds/<site>.sdf        stereo_field.sdf with this ground and the site's lat/lon/elevation
  worlds/<site>.env        spawn heading (read by start.sh)
  ros2_ws/src/stereo_attitude/config/world_<site>.yaml
                           Earth field at the site for the EKF (read by estimation.launch.py)

World frame: origin at the take-off point, x east, y north, z = 0 at the
ground there. Collision is the flat box of stereo_field: the plane rolls on
z = 0 and does NOT hit trees, buildings or hills, so fly high enough.

To add a place: add an entry to SITES, then run with --site <name>.

Usage: make_terrain.py [--site teuge] [--size 1200] [--gsd 0.125] [--grid 1.0] [--if-missing]
"""
import argparse
import json
import math
import os
import re
import struct
import sys
import time
import warnings
from pathlib import Path

import cv2
import numpy as np
import requests

from gz_magnetic_field import field_ned_uT

SIM = Path(__file__).resolve().parent.parent      # the Simulation folder

# lat/lon [deg]: take-off point (origin); heading [deg]: true heading of the
# take-off run; size [m]: side of the detailed area; tile [m]: one mesh + one
# texture; grid [m]: mesh spacing; gsd [m/px]: photo resolution; surround [m]:
# side of the coarse photo under it all.
SITES = {
    # Teuge airfield (EHTE), NL. 60 m past the runway 08 threshold; runway
    # 1196 m x 23 m, measured on the orthophoto. Around it: fields, tree
    # lines, farms, hangars, greenhouses and a village.
    'teuge': dict(lat=52.2425027, lon=6.0425111, heading=86.0, size=1200, tile=200, grid=1.0,
                  gsd=0.125, surround=4000, source='nl'),
    # Farmland 4 km west of Pokrovsk, Donetsk oblast (UA), on the 2024-25 front:
    # fields, forest belts, a railway, trench lines (Esri photo of July 2025).
    'pokrovsk': dict(lat=48.2850, lon=37.1200, heading=90.0, size=12000, tile=2000, grid=10.0,
                     gsd=1.0, surround=40000, source='global'),
    # Aalborg University east campus (Fredrik Bajers Vej), DK.
    'aau': dict(lat=57.0147, lon=9.9860, heading=90.0, size=12000, tile=2000, grid=10.0,
                gsd=1.0, surround=40000, source='dk'),
}

SOURCES = {
    'nl': dict(heights='AHN (Rijkswaterstaat)', photo='Beeldmateriaal Nederland (PDOK)', max_px=2500),
    'dk': dict(heights='DHM surface model (Klimadatastyrelsen, Dataforsyningen)',
               photo='GeoDanmark orthophoto 2025 (Dataforsyningen)', max_px=10000),
    'global': dict(heights='Copernicus GLO-30 DEM (ESA/Airbus, via AWS open data)',
                   photo='Esri World Imagery (Esri, Maxar, Earthstar Geographics)', max_px=4096),
}

NL_DSM_URL = 'https://service.pdok.nl/rws/ahn/wcs/v1_0'           # AHN height model (WCS)
NL_DSM_COVERAGE = 'dsm_05m'
NL_DSM_RES = 0.5                                                   # [m], native grid
NL_PHOTO_URL = 'https://service.pdok.nl/hwh/luchtfotorgb/wms/v1_0'  # aerial photos (WMS)
NL_PHOTO_LAYER = '2025_orthoHR'    # a fixed year, so every group member gets the same world

DK_DSM_URL = 'https://api.dataforsyningen.dk/dhm_wcs_DAF'          # WCS 1.0.0
DK_DSM_COVERAGE = 'dhm_overflade'
DK_DSM_RES = 5.0                   # [m], requested grid (resampled by the server)
DK_PHOTO_URL = 'https://api.dataforsyningen.dk/orto_foraar_DAF'
DK_PHOTO_LAYER = 'geodanmark_2025_12_5cm'

GLO30_URL = ('https://copernicus-dem-30m.s3.amazonaws.com/Copernicus_DSM_COG_10_{0}_00_{1}_00_DEM/'
             'Copernicus_DSM_COG_10_{0}_00_{1}_00_DEM.tif')
ESRI_URL = 'https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/export'

R_MERCATOR = 6378137.0                         # Web Mercator (EPSG:3857) sphere
WGS84_A, WGS84_F = 6378137.0, 1 / 298.257223563


class LocalFrame:
    """Local east/north [m] around the origin <-> lat/lon and map projections.

    East/north are on the tangent plane (WGS84 radii at the origin): over 6 km
    from the origin that is good to a few metres, as Gazebo's own conversion.
    """

    def __init__(self, lat, lon):
        self.lat0, self.lon0 = lat, lon
        e2 = WGS84_F * (2 - WGS84_F)
        s = math.sin(math.radians(lat))
        self.m = WGS84_A * (1 - e2) / (1 - e2 * s * s) ** 1.5          # meridian radius
        self.n = WGS84_A / math.sqrt(1 - e2 * s * s) * math.cos(math.radians(lat))

    def latlon(self, east, north):
        return (self.lat0 + np.degrees(np.asarray(north, float) / self.m),
                self.lon0 + np.degrees(np.asarray(east, float) / self.n))

    def mercator(self, east, north):
        """EPSG:3857 x, y. Its scale changes with the latitude (0.3 % over 6 km at 57 deg N),
        so every point is converted, not just a corner and a scale factor."""
        lat, lon = self.latlon(east, north)
        return (R_MERCATOR * np.radians(lon),
                R_MERCATOR * np.log(np.tan(np.pi / 4 + np.radians(lat) / 2)))

    def mercator_bbox(self, west, south, east, north):
        (x0, x1), (y0, y1) = self.mercator([west, east], [south, north])
        return x0, y0, x1, y1


def utm32(lat, lon):
    """ETRS89 / UTM zone 32N (EPSG:25832) easting, northing [m] (Snyder's series, mm accuracy)."""
    a, f, k0 = WGS84_A, WGS84_F, 0.9996
    e2 = f * (2 - f)
    ep2 = e2 / (1 - e2)
    phi, lam = np.radians(lat), np.radians(lon) - math.radians(9.0)
    s, c, t = np.sin(phi), np.cos(phi), np.tan(phi)
    n = a / np.sqrt(1 - e2 * s * s)
    T, C, A = t * t, ep2 * c * c, c * lam
    M = a * ((1 - e2 / 4 - 3 * e2 ** 2 / 64 - 5 * e2 ** 3 / 256) * phi
             - (3 * e2 / 8 + 3 * e2 ** 2 / 32 + 45 * e2 ** 3 / 1024) * np.sin(2 * phi)
             + (15 * e2 ** 2 / 256 + 45 * e2 ** 3 / 1024) * np.sin(4 * phi)
             - 35 * e2 ** 3 / 3072 * np.sin(6 * phi))
    x = k0 * n * (A + (1 - T + C) * A ** 3 / 6 + (5 - 18 * T + T * T + 72 * C - 58 * ep2) * A ** 5 / 120)
    y = k0 * (M + n * t * (A * A / 2 + (5 - T + 9 * C + 4 * C * C) * A ** 4 / 24
                           + (61 - 58 * T + T * T + 600 * C - 330 * ep2) * A ** 6 / 720))
    return x + 500000.0, y


def download(url, params, what='image/'):
    for attempt in range(1, 5):       # map servers time out now and then (504): retry
        r = requests.get(url, params=params, timeout=300)
        if r.status_code < 500 or attempt == 4:
            break
        print(f'\n  server error {r.status_code}, retrying in {10 * attempt} s ...')
        time.sleep(10 * attempt)
    if r.status_code != 200 or not r.headers.get('content-type', '').startswith(what):
        shown = re.sub(r'token=[^&]+', 'token=***', r.url)
        sys.exit(f'download failed ({r.status_code}): {shown}\n{r.text[:500]}')
    return r.content


def dk_token():
    token = os.environ.get('DATAFORSYNINGEN_TOKEN', '').strip()
    if not token:
        sys.exit('This site uses Danish map data from Dataforsyningen, which needs a free token:\n'
                 '  1. create a user and a token on https://dataforsyningen.dk (Log ind -> Token)\n'
                 '  2. put it in Simulation/.env (not in git):  DATAFORSYNINGEN_TOKEN=<token>\n'
                 '  3. start again')
    return token


# ------------------------------------------------------------------ photos
def download_photo(source, frame, west, south, east, north, px, pieces=1):
    """JPEG of the box (local metres), px x px pixels, north up, in EPSG:3857. Large
    photos are put together from pieces x pieces requests (split evenly in EPSG:3857,
    so the mosaic covers exactly the same box)."""
    x0, y0, x1, y1 = frame.mercator_bbox(west, south, east, north)
    if pieces == 1:
        return download_mercator(source, (x0, y0, x1, y1), px)
    p = px // pieces
    mosaic = np.zeros((p * pieces, p * pieces, 3), np.uint8)
    xs, ys = np.linspace(x0, x1, pieces + 1), np.linspace(y1, y0, pieces + 1)     # rows from north
    for r in range(pieces):
        for c in range(pieces):
            jpg = download_mercator(source, (xs[c], ys[r + 1], xs[c + 1], ys[r]), p)
            mosaic[r * p:(r + 1) * p, c * p:(c + 1) * p] = cv2.imdecode(np.frombuffer(jpg, np.uint8),
                                                                        cv2.IMREAD_COLOR)
    return cv2.imencode('.jpg', mosaic, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes()


def download_mercator(source, box, px):
    bbox = '%.3f,%.3f,%.3f,%.3f' % tuple(box)
    if source == 'nl':
        return download(NL_PHOTO_URL, dict(
            service='WMS', version='1.3.0', request='GetMap', layers=NL_PHOTO_LAYER, styles='',
            crs='EPSG:3857', bbox=bbox, width=px, height=px, format='image/jpeg'))
    if source == 'dk':
        return download(DK_PHOTO_URL, dict(
            service='WMS', version='1.3.0', request='GetMap', layers=DK_PHOTO_LAYER, styles='',
            crs='EPSG:3857', bbox=bbox, width=px, height=px, format='image/jpeg', token=dk_token()))
    return download(ESRI_URL, dict(bbox=bbox, bboxSR=3857, imageSR=3857, size=f'{px},{px}',
                                   format='jpg', f='image'))


# ------------------------------------------------------------------ heights
def nl_dsm(frame, west, north, n, chunk=1000):
    """AHN heights [m above sea level] on an n x n grid of NL_DSM_RES pixels from (west, north);
    row 0 is north. Missing data (water) is NaN. Downloaded in chunk x chunk pixels."""
    crs = 'http://www.opengis.net/def/crs/EPSG/0/3857'
    dsm = np.full((n, n), np.nan, np.float32)
    for r0 in range(0, n, chunk):
        for c0 in range(0, n, chunk):
            rows, cols = min(chunk, n - r0), min(chunk, n - c0)
            w, n_ = west + c0 * NL_DSM_RES, north - r0 * NL_DSM_RES
            x0, y0, x1, y1 = frame.mercator_bbox(w, n_ - rows * NL_DSM_RES, w + cols * NL_DSM_RES, n_)
            tif = download(NL_DSM_URL, [
                ('service', 'WCS'), ('version', '2.0.1'), ('request', 'GetCoverage'),
                ('coverageId', NL_DSM_COVERAGE), ('format', 'image/tiff'),
                ('subset', f'x({x0:.3f},{x1:.3f})'), ('subset', f'y({y0:.3f},{y1:.3f})'),
                ('subsettingcrs', crs), ('outputcrs', crs), ('scalesize', f'x({cols}),y({rows})')])
            block = cv2.imdecode(np.frombuffer(tif, np.uint8), cv2.IMREAD_UNCHANGED)
            if block is None or block.shape != (rows, cols):
                sys.exit(f'unexpected DSM block: {None if block is None else block.shape}')
            dsm[r0:r0 + rows, c0:c0 + cols] = block
    dsm[np.abs(dsm) > 1e4] = np.nan            # nodata is +-3.4e38
    return dsm


def nl_heights(frame, size, grid):
    """Each grid value is the mean of the native DSM pixels in the grid x grid cell around it."""
    f = max(1, round(grid / NL_DSM_RES))
    n = round(size / grid) + 1
    half = size / 2 + grid / 2
    dsm = nl_dsm(frame, -half, half, n * f)
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)          # all-NaN cells
        return np.nanmean(dsm.reshape(n, f, n, f), axis=(1, 3))[::-1]


def sample(raster, col, row):
    """Bilinear lookup at fractional pixel positions (NaN outside)."""
    out = cv2.remap(raster.astype(np.float32), col.astype(np.float32), row.astype(np.float32),
                    cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=np.nan)
    return out


def dk_heights(frame, east, north, chunk=500):
    """DHM surface model on the given points, via UTM 32 (the DHM's own grid). Blocks of
    2.5 km: the server resamples the 0.4 m lidar grid and times out on larger ones."""
    x, y = utm32(*frame.latlon(east, north))
    pad = 3 * DK_DSM_RES
    x0, y1 = math.floor((x.min() - pad) / DK_DSM_RES) * DK_DSM_RES, math.ceil((y.max() + pad) / DK_DSM_RES) * DK_DSM_RES
    cols = math.ceil((x.max() + pad - x0) / DK_DSM_RES)
    rows = math.ceil((y1 - (y.min() - pad)) / DK_DSM_RES)
    dsm = np.full((rows, cols), np.nan, np.float32)
    token = dk_token()
    total = math.ceil(rows / chunk) * math.ceil(cols / chunk)
    for r0 in range(0, rows, chunk):
        for c0 in range(0, cols, chunk):
            print(f'\rdownloading the surface model (DHM) {(r0 // chunk) * math.ceil(cols / chunk) + c0 // chunk + 1}'
                  f'/{total} ...', end='')
            nr, nc = min(chunk, rows - r0), min(chunk, cols - c0)
            bx0, by1 = x0 + c0 * DK_DSM_RES, y1 - r0 * DK_DSM_RES
            tif = download(DK_DSM_URL, dict(
                service='WCS', version='1.0.0', request='GetCoverage', coverage=DK_DSM_COVERAGE,
                crs='EPSG:25832', bbox=f'{bx0},{by1 - nr * DK_DSM_RES},{bx0 + nc * DK_DSM_RES},{by1}',
                width=nc, height=nr, format='GTiff', token=token))
            block = cv2.imdecode(np.frombuffer(tif, np.uint8), cv2.IMREAD_UNCHANGED)
            if block is None or block.shape[:2] != (nr, nc):
                sys.exit(f'unexpected DHM block: {None if block is None else block.shape}')
            dsm[r0:r0 + nr, c0:c0 + nc] = block if block.ndim == 2 else block[..., 0]
    print()
    dsm[(dsm < -100) | (dsm > 1e4)] = np.nan                    # nodata (sea)
    # pixel (r, c) has its centre at (x0 + (c + 0.5) res, y1 - (r + 0.5) res)
    return sample(dsm, (x - x0) / DK_DSM_RES - 0.5, (y1 - y) / DK_DSM_RES - 0.5)


def glo30_heights(frame, east, north):
    """Copernicus GLO-30 on the given points: 1 x 1 deg tiles, the first pixel centred
    on the tile's north-west corner, 1/3600 deg rows (columns wider north of 50 deg)."""
    lat, lon = frame.latlon(east, north)
    out = np.full(lat.shape, np.nan, np.float32)
    for tlat in range(math.floor(lat.min()), math.floor(lat.max()) + 1):
        for tlon in range(math.floor(lon.min()), math.floor(lon.max()) + 1):
            name = (f'{"N" if tlat >= 0 else "S"}{abs(tlat):02d}', f'{"E" if tlon >= 0 else "W"}{abs(tlon):03d}')
            print(f'downloading the surface model (Copernicus GLO-30 {name[0]} {name[1]}, ~40 MB) ...')
            tif = download(GLO30_URL.format(*name), {}, what='')
            dem = cv2.imdecode(np.frombuffer(tif, np.uint8), cv2.IMREAD_UNCHANGED)
            if dem is None:
                sys.exit('could not decode the Copernicus tile (OpenCV without TIFF support?)')
            rows, cols = dem.shape
            inside = (lat >= tlat) & (lat < tlat + 1) & (lon >= tlon) & (lon < tlon + 1)
            out = np.where(inside, sample(dem, (lon - tlon) * cols, (tlat + 1 - lat) * rows), out)
    return out


def surface_heights(source, frame, size, grid):
    """DSM on the mesh grid: (n, n) with n = size/grid + 1, row 0 = south edge, and the
    water fraction (NaN in the data: no lidar return; put low and flat)."""
    if source == 'nl':
        h = nl_heights(frame, size, grid)
    else:
        n = round(size / grid) + 1
        north, east = np.mgrid[0:n, 0:n] * grid - size / 2
        h = (dk_heights if source == 'dk' else glo30_heights)(frame, east, north)
    water = np.isnan(h)
    h[water] = np.nanpercentile(h, 2)
    return h, water.mean()


# ------------------------------------------------------------------ meshes
def write_glb(path, pos, uv, tri):
    """Minimal binary glTF: one mesh with positions, normals, UVs and indices.

    Gazebo loads glTF as it is (no Y-up conversion), so positions are in the
    model frame (z up). UV (0, 0) is the top-left of the texture. All normals
    point up: the photo already contains the light and shadows, and real
    normals would shade it a second time.
    """
    pos = np.asarray(pos, np.float32)
    uv = np.asarray(uv, np.float32)
    nrm = np.tile(np.float32([0, 0, 1]), (len(pos), 1))
    idx = np.asarray(tri, np.uint16 if len(pos) < 65536 else np.uint32).ravel()

    blob, views, accessors = b'', [], []
    for arr, kind, target in [(pos, 'VEC3', 34962), (nrm, 'VEC3', 34962),
                              (uv, 'VEC2', 34962), (idx, 'SCALAR', 34963)]:
        data = arr.tobytes()
        views.append(dict(buffer=0, byteOffset=len(blob), byteLength=len(data), target=target))
        acc = dict(bufferView=len(views) - 1, type=kind, count=len(arr) if arr.ndim > 1 else arr.size,
                   componentType={np.float32: 5126, np.uint16: 5123, np.uint32: 5125}[arr.dtype.type])
        if arr is pos:
            acc.update(min=pos.min(0).tolist(), max=pos.max(0).tolist())
        accessors.append(acc)
        blob += data + b'\0' * (-len(data) % 4)

    gltf = dict(asset=dict(version='2.0', generator='make_terrain.py'),
                scene=0, scenes=[dict(nodes=[0])], nodes=[dict(mesh=0)],
                meshes=[dict(primitives=[dict(attributes=dict(POSITION=0, NORMAL=1, TEXCOORD_0=2),
                                              indices=3)])],
                buffers=[dict(byteLength=len(blob))], bufferViews=views, accessors=accessors)
    js = json.dumps(gltf, separators=(',', ':')).encode()
    js += b' ' * (-len(js) % 4)
    with open(path, 'wb') as f:
        f.write(struct.pack('<III', 0x46546C67, 2, 28 + len(js) + len(blob)))   # 'glTF', version, length
        f.write(struct.pack('<II', len(js), 0x4E4F534A) + js)                    # JSON chunk
        f.write(struct.pack('<II', len(blob), 0x004E4942) + blob)                # BIN chunk


def grid_mesh(frame, z, west, south, step, bbox):
    """Mesh of the height grid z ((m+1) x (m+1), row 0 = south) with its south-west corner at
    (west, south). UVs map each vertex into the photo of the EPSG:3857 box bbox (v = 0 north)."""
    m = z.shape[0] - 1
    rows, cols = np.mgrid[0:m + 1, 0:m + 1]
    east, north = west + cols * step, south + rows * step
    pos = np.stack([east, north, z], axis=-1).reshape(-1, 3)
    x, y = frame.mercator(east, north)
    x0, y0, x1, y1 = bbox
    uv = np.stack([(x - x0) / (x1 - x0), (y1 - y) / (y1 - y0)], axis=-1).reshape(-1, 2)
    k = (rows[:-1, :-1] * (m + 1) + cols[:-1, :-1]).ravel()             # south-west corner of each cell
    tri = np.concatenate([np.stack([k, k + 1, k + m + 2], 1),           # counter-clockwise from above
                          np.stack([k, k + m + 2, k + m + 1], 1)])
    return pos, uv, tri


def visual(model, name, z=0.0):
    return f"""
      <visual name="{name}">
        <pose>0 0 {z:.3f} 0 0 0</pose>
        <geometry>
          <mesh>
            <uri>model://{model}/meshes/{name}.glb</uri>
          </mesh>
        </geometry>
        <material>
          <ambient>1 1 1 1</ambient>
          <diffuse>1 1 1 1</diffuse>
          <specular>0.05 0.05 0.05 1</specular>
          <pbr>
            <metal>
              <albedo_map>model://{model}/materials/textures/{name}.jpg</albedo_map>
              <roughness>1.0</roughness>
              <metalness>0.0</metalness>
            </metal>
          </pbr>
        </material>
      </visual>"""


def write_model(model_dir, model, site, s, tiles, surround_z):
    src = SOURCES[s['source']]
    visuals = visual(model, 'surround', surround_z) + ''.join(visual(model, t) for t in tiles)
    (model_dir / 'model.sdf').write_text(f"""<?xml version="1.0"?>
<!-- Generated by scripts/make_terrain.py ({site}): {src['heights']} + {src['photo']} -->
<sdf version="1.9">
  <model name="{model}">
    <static>true</static>
    <link name="link">
      <!-- Collision: thick box with its top at z = 0 (the take-off point), as in
           stereo_field. Trees, buildings and hills have no collision. -->
      <collision name="collision">
        <pose>0 0 -5 0 0 0</pose>
        <geometry>
          <box>
            <size>100000 100000 10</size>
          </box>
        </geometry>
      </collision>
      <!-- {len(tiles)} tiles of {s['tile']:.0f} m ({s['size']:.0f} m square, {s['grid']} m mesh grid,
           {s['gsd']} m/px photo); "surround": {s['surround']:.0f} m coarse photo below them -->{visuals}
    </link>
  </model>
</sdf>
""")
    (model_dir / 'model.config').write_text(f"""<?xml version="1.0"?>
<model>
  <name>{model}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>
    Real terrain around {site} ({s['lat']}, {s['lon']}), generated by scripts/make_terrain.py.
    Heights: {src['heights']}. Photo: {src['photo']}.
  </description>
</model>
""")


def write_world(site, model, s, elevation, field):
    world = (SIM / 'worlds' / 'stereo_field.sdf').read_text()
    world = re.sub(r'<!--.*?-->', f"""<!--
  Generated by scripts/make_terrain.py: stereo_field.sdf with the real
  terrain around {site} (model://{model}). Origin = take-off point;
  spawn heading in {site}.env.

  No <plugin> tags on purpose: then Gazebo loads PX4's server.config
  (physics, sensors, IMU, NavSat, ...), exactly as for the default world.
-->""", world, count=1, flags=re.S)
    north, east, down = (v * 1e-6 for v in field)
    world = world.replace('<world name="stereo_field">', f'<world name="{site}">')
    world = world.replace('model://stereo_field_ground', f'model://{model}')
    for tag, value in [('latitude_deg', s['lat']), ('longitude_deg', s['lon']),
                       ('elevation', f'{elevation:.2f}'),
                       ('magnetic_field', f'{east:.3e} {north:.3e} {-down:.3e}')]:   # ENU [T], ignored by gz 8
        world = re.sub(f'<{tag}>[^<]*</{tag}>', f'<{tag}>{value}</{tag}>', world)
    (SIM / 'worlds' / f'{site}.sdf').write_text(world)

    yaw = math.radians(90.0 - s['heading'])         # ENU yaw of the nose
    (SIM / 'worlds' / f'{site}.env').write_text(
        f'# Generated by scripts/make_terrain.py: spawn heading [rad, ENU]\n'
        f'# (start.sh: the plane spawns at the origin, at its own height)\n'
        f'SPAWN_YAW={yaw:.4f}\n')

    (SIM / 'ros2_ws/src/stereo_attitude/config' / f'world_{site}.yaml').write_text(
        f'# Generated by scripts/make_terrain.py for the {site} world. estimation.launch.py\n'
        f'# loads it after params.yaml when PX4_GZ_WORLD={site}.\n'
        f'attitude_ekf:\n'
        f'  ros__parameters:\n'
        f'    # Earth field at {s["lat"]}, {s["lon"]} as Gazebo computes it (gz_magnetic_field.py), NED [uT]\n'
        f'    mag_field_ned_uT: [{field[0]:.1f}, {field[1]:.1f}, {field[2]:.1f}]\n')


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--site', default='teuge')
    parser.add_argument('--size', type=float, help='side of the detailed area [m], multiple of the tile')
    parser.add_argument('--gsd', type=float, help='photo resolution [m/px]')
    parser.add_argument('--grid', type=float, help='mesh grid [m], divides the tile')
    parser.add_argument('--if-missing', action='store_true',
                        help='only build if the site is known and its map data is not there yet (setup.sh)')
    args = parser.parse_args()

    model = f'{args.site}_terrain'
    model_dir = SIM / 'models' / model
    if args.if_missing:
        if args.site not in SITES or ((model_dir / 'meshes').is_dir()
                                      and (SIM / 'worlds' / f'{args.site}.sdf').is_file()):
            return
        print(f'map data of {args.site} missing: building it (once, a few minutes) ...')
    if args.site not in SITES:
        sys.exit(f'unknown site {args.site}; known: {", ".join(sorted(SITES))}')

    s = dict(SITES[args.site])
    for key in ('size', 'gsd', 'grid'):
        if getattr(args, key):
            s[key] = getattr(args, key)
    source = s['source']
    n_tiles = round(s['size'] / s['tile'])
    m = round(s['tile'] / s['grid'])                # grid cells per tile side
    px = round(s['tile'] / s['gsd'])                # texture pixels per tile side
    if abs(n_tiles * s['tile'] - s['size']) > 1e-6 or abs(m * s['grid'] - s['tile']) > 1e-6 or (
            source == 'nl' and abs(round(s['grid'] / NL_DSM_RES) * NL_DSM_RES - s['grid']) > 1e-6):
        sys.exit(f'--size must be a multiple of {s["tile"]:.0f} m and --grid must divide it'
                 + (f' (and be a multiple of {NL_DSM_RES} m)' if source == 'nl' else ''))
    if px > SOURCES[source]['max_px']:
        sys.exit(f'--gsd too fine: {px} px per tile, the server gives at most {SOURCES[source]["max_px"]}')
    if source == 'dk':
        dk_token()                                  # fail early, before any download

    for d in ('meshes', 'materials/textures'):
        (model_dir / d).mkdir(parents=True, exist_ok=True)
    frame = LocalFrame(s['lat'], s['lon'])
    half = s['size'] / 2

    print(f'{args.site}: {s["size"]:.0f} m square around {s["lat"]}, {s["lon"]} '
          f'({SOURCES[source]["heights"]} + {SOURCES[source]["photo"]})')
    if source == 'nl':
        print('downloading the surface model (AHN) ...')
    height, water = surface_heights(source, frame, s['size'], s['grid'])
    centre = len(height) // 2
    r = max(1, round(3.0 / s['grid']))
    elevation = float(np.median(height[centre - r:centre + r + 1, centre - r:centre + r + 1]))
    z = height - elevation

    tiles = []
    for i in range(n_tiles):                        # i: south -> north, j: west -> east
        for j in range(n_tiles):
            name = f'tile_{i}_{j}'
            west, south = -half + j * s['tile'], -half + i * s['tile']
            print(f'\rdownloading photos {len(tiles) + 1}/{n_tiles ** 2} ...', end='')
            photo = model_dir / 'materials/textures' / f'{name}.jpg'
            if not photo.is_file():           # kept from an interrupted earlier run
                photo.write_bytes(download_photo(source, frame, west, south, west + s['tile'],
                                                 south + s['tile'], px))
            write_glb(model_dir / 'meshes' / f'{name}.glb',
                      *grid_mesh(frame, z[i * m:(i + 1) * m + 1, j * m:(j + 1) * m + 1], west, south, s['grid'],
                                 frame.mercator_bbox(west, south, west + s['tile'], south + s['tile'])))
            tiles.append(name)
    print()

    # Coarse photo under everything: a flat grid just below the lowest ground
    # (a grid, not one quad, so the photo follows the Mercator scale change)
    h = max(s['surround'], 3 * s['size']) / 2
    s['surround'] = 2 * h
    print('downloading the coarse photo around it ...')
    surround_px = min(SOURCES[source]['max_px'], 4096)
    (model_dir / 'materials/textures/surround.jpg').write_bytes(
        download_photo(source, frame, -h, -h, h, h, surround_px, pieces=1 if source == 'nl' else 4))
    write_glb(model_dir / 'meshes/surround.glb',
              *grid_mesh(frame, np.zeros((21, 21)), -h, -h, 2 * h / 20, frame.mercator_bbox(-h, -h, h, h)))
    surround_z = float(np.percentile(z, 1)) - 0.3

    field = field_ned_uT(s['lat'], s['lon'])
    write_model(model_dir, model, args.site, s, tiles, surround_z)
    write_world(args.site, model, s, elevation, field)

    print(f'ground at the take-off point: {elevation:.2f} m above sea level (= z 0)')
    print(f'heights: {z.min():.1f} .. {z.max():.1f} m (99 %: {np.percentile(z, 99):.1f} m), '
          f'water {100 * water:.1f} %')
    print(f'Earth field (Gazebo) NED: {field[0]:.1f} {field[1]:.1f} {field[2]:.1f} uT')
    print(f'wrote models/{model}/, worlds/{args.site}.sdf, worlds/{args.site}.env, '
          f'config/world_{args.site}.yaml')
    print(f'start it with: ./run.sh --world {args.site}')


if __name__ == '__main__':
    main()
