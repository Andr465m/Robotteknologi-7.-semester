#!/usr/bin/env python3
"""Build a Gazebo world of a real place from elevation data + an aerial photo.

For a square area around a take-off point (a runway) it downloads
  - the surface model (DSM): the height of the ground *including* trees and
    buildings, from aerial lidar (AHN, 0.5 m grid), and
  - the orthophoto: an aerial photo corrected to map scale (PDOK Luchtfoto, 8 cm).
Both are Dutch open data (no login), so the sites must be in the Netherlands.

The DSM becomes a 3-D mesh (one height every --grid metres), cut into 200 m
tiles, and each tile gets its own photo as texture. A coarse photo of a 4 km
area lies under it, so the cameras still see the real landscape past the edge.
The cameras look straight down, so this "2.5-D" surface looks like a real
3-D scan; only walls and the undersides of trees are missing.

Written files:
  models/<site>_terrain/   model.sdf, model.config; meshes/ + materials/ (downloaded, not in git)
  worlds/<site>.sdf        stereo_field.sdf with this ground and the site's lat/lon/elevation
  worlds/<site>.env        spawn heading along the runway (read by start.sh)
  ros2_ws/src/stereo_attitude/config/world_<site>.yaml
                           Earth field at the site for the EKF (read by estimation.launch.py)

World frame: origin at the take-off point, x east, y north, z = 0 at the
ground there. Collision is the flat box of stereo_field: the plane rolls on
z = 0 and does NOT hit trees or buildings, so fly high enough (30 m is fine).

To add a place: add an entry to SITES (lat/lon of a point on a runway centre
line + the runway's true heading), then run with --site <name>.

Usage: make_terrain.py [--site teuge] [--size 1200] [--gsd 0.125] [--grid 1.0]
"""
import argparse
import json
import math
import re
import struct
import sys
import warnings
from pathlib import Path

import cv2
import numpy as np
import requests

from gz_magnetic_field import field_ned_uT

SIM = Path(__file__).resolve().parent.parent      # the Simulation folder

# lat/lon [deg]: take-off point on the runway centre line; heading [deg]: true
# heading of the take-off run; size [m]: side of the detailed area.
SITES = {
    # Teuge airfield (EHTE), NL. 60 m past the runway 08 threshold; runway
    # 1196 m x 23 m, measured on the orthophoto. Around it: fields, tree
    # lines, farms, hangars, greenhouses and a village.
    'teuge': dict(lat=52.2425027, lon=6.0425111, heading=86.0, size=1200),
}

DSM_URL = 'https://service.pdok.nl/rws/ahn/wcs/v1_0'           # AHN height model (WCS)
DSM_COVERAGE = 'dsm_05m'
DSM_RES = 0.5                                                   # [m], native grid
PHOTO_URL = 'https://service.pdok.nl/hwh/luchtfotorgb/wms/v1_0'  # aerial photos (WMS)
PHOTO_LAYER = '2025_orthoHR'    # a fixed year, so every group member gets the same world
PHOTO_MAX_PX = 2500             # WMS limit per request

TILE = 200.0        # [m], one mesh + one texture per tile
SURROUND = 4000.0   # [m], coarse photo under the detailed area (at least 3 x --size)

R_EARTH = 6378137.0  # Web Mercator (EPSG:3857) sphere


class Mercator:
    """Local east/north metres around the origin -> Web Mercator (EPSG:3857).

    Both services accept EPSG:3857. Mercator stretches distances by
    1/cos(lat); over a few km that factor is constant to < 0.05 %.
    """

    def __init__(self, lat, lon):
        self.x0 = math.radians(lon) * R_EARTH
        self.y0 = R_EARTH * math.log(math.tan(math.pi / 4 + math.radians(lat) / 2))
        self.k = 1.0 / math.cos(math.radians(lat))

    def bbox(self, west, south, east, north):
        return (self.x0 + west * self.k, self.y0 + south * self.k,
                self.x0 + east * self.k, self.y0 + north * self.k)


def download(url, params):
    r = requests.get(url, params=params, timeout=120)
    if r.status_code != 200 or not r.headers.get('content-type', '').startswith('image/'):
        sys.exit(f'download failed ({r.status_code}): {r.url}\n{r.text[:500]}')
    return r.content


def download_photo(merc, west, south, east, north, px):
    """JPEG of the box, px x px pixels, north up."""
    return download(PHOTO_URL, dict(
        service='WMS', version='1.3.0', request='GetMap', layers=PHOTO_LAYER, styles='',
        crs='EPSG:3857', bbox='%.3f,%.3f,%.3f,%.3f' % merc.bbox(west, south, east, north),
        width=px, height=px, format='image/jpeg'))


def download_dsm(merc, west, north, n, chunk=1000):
    """Heights [m above sea level] on an n x n grid of DSM_RES pixels.

    The box starts at (west, north); row 0 is north. Missing data (water) is NaN.
    Downloaded in chunks of chunk x chunk pixels.
    """
    crs = 'http://www.opengis.net/def/crs/EPSG/0/3857'
    dsm = np.full((n, n), np.nan, np.float32)
    for r0 in range(0, n, chunk):
        for c0 in range(0, n, chunk):
            rows, cols = min(chunk, n - r0), min(chunk, n - c0)
            w, n_ = west + c0 * DSM_RES, north - r0 * DSM_RES
            x0, y0, x1, y1 = merc.bbox(w, n_ - rows * DSM_RES, w + cols * DSM_RES, n_)
            tif = download(DSM_URL, [
                ('service', 'WCS'), ('version', '2.0.1'), ('request', 'GetCoverage'),
                ('coverageId', DSM_COVERAGE), ('format', 'image/tiff'),
                ('subset', f'x({x0:.3f},{x1:.3f})'), ('subset', f'y({y0:.3f},{y1:.3f})'),
                ('subsettingcrs', crs), ('outputcrs', crs), ('scalesize', f'x({cols}),y({rows})')])
            block = cv2.imdecode(np.frombuffer(tif, np.uint8), cv2.IMREAD_UNCHANGED)
            if block is None or block.shape != (rows, cols):
                sys.exit(f'unexpected DSM block: {None if block is None else block.shape}')
            dsm[r0:r0 + rows, c0:c0 + cols] = block
    dsm[np.abs(dsm) > 1e4] = np.nan            # nodata is +-3.4e38
    return dsm


def surface_heights(merc, size, grid):
    """DSM on the mesh grid: (n, n) with n = size/grid + 1, row 0 = south edge.

    Each value is the mean of the native DSM pixels in the grid x grid cell
    centred on the grid point.
    """
    f = max(1, round(grid / DSM_RES))
    n = round(size / grid) + 1
    half = size / 2 + grid / 2
    dsm = download_dsm(merc, -half, half, n * f)
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)          # all-NaN cells
        h = np.nanmean(dsm.reshape(n, f, n, f), axis=(1, 3))
    water = np.isnan(h)
    h[water] = np.nanpercentile(h, 2)        # water has no lidar return: put it low and flat
    return h[::-1], water.mean()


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


def tile_mesh(z, r0, c0, m, grid, west, south):
    """Mesh of an m x m cell tile; (r0, c0) = its south-west grid point in z (row 0 = south)."""
    rows, cols = np.mgrid[0:m + 1, 0:m + 1]
    pos = np.stack([west + cols * grid, south + rows * grid,
                    z[r0:r0 + m + 1, c0:c0 + m + 1]], axis=-1).reshape(-1, 3)
    uv = np.stack([cols / m, 1.0 - rows / m], axis=-1).reshape(-1, 2)   # v = 0 at the north edge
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
    visuals = visual(model, 'surround', surround_z) + ''.join(visual(model, t) for t in tiles)
    (model_dir / 'model.sdf').write_text(f"""<?xml version="1.0"?>
<!-- Generated by scripts/make_terrain.py ({site}): AHN surface model + PDOK aerial photo -->
<sdf version="1.9">
  <model name="{model}">
    <static>true</static>
    <link name="link">
      <!-- Collision: thick box with its top at z = 0 (the take-off point), as in
           stereo_field. Trees and buildings have no collision. -->
      <collision name="collision">
        <pose>0 0 -5 0 0 0</pose>
        <geometry>
          <box>
            <size>100000 100000 10</size>
          </box>
        </geometry>
      </collision>
      <!-- {len(tiles)} tiles of {TILE:.0f} m ({s['size']:.0f} m square, {s['grid']} m mesh grid,
           {s['gsd']} m/px photo); "surround": {max(SURROUND, 3 * s["size"]):.0f} m coarse photo below them -->{visuals}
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
    Heights: AHN (Rijkswaterstaat), aerial photo: Beeldmateriaal Nederland, via PDOK.
  </description>
</model>
""")


def write_world(site, model, s, elevation, field):
    world = (SIM / 'worlds' / 'stereo_field.sdf').read_text()
    world = re.sub(r'<!--.*?-->', f"""<!--
  Generated by scripts/make_terrain.py: stereo_field.sdf with the real
  terrain around {site} (model://{model}). Origin = take-off point on the
  runway; spawn heading in {site}.env.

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
        f'# Generated by scripts/make_terrain.py: spawn heading along the runway [rad, ENU]\n'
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
    parser.add_argument('--site', default='teuge', choices=sorted(SITES))
    parser.add_argument('--size', type=float, help='side of the detailed area [m], multiple of 200')
    parser.add_argument('--gsd', type=float, default=0.125, help='photo resolution [m/px]')
    parser.add_argument('--grid', type=float, default=1.0, help='mesh grid [m], multiple of 0.5')
    args = parser.parse_args()

    s = dict(SITES[args.site], gsd=args.gsd, grid=args.grid)
    s['size'] = args.size or s['size']
    n_tiles = round(s['size'] / TILE)
    m = round(TILE / s['grid'])                     # grid cells per tile side
    px = round(TILE / s['gsd'])                     # texture pixels per tile side
    if (abs(n_tiles * TILE - s['size']) > 1e-6 or abs(m * s['grid'] - TILE) > 1e-6
            or abs(round(s['grid'] / DSM_RES) * DSM_RES - s['grid']) > 1e-6):
        sys.exit(f'--size must be a multiple of {TILE:.0f} m, --grid a multiple of {DSM_RES} m '
                 f'that divides {TILE:.0f} m')
    if px > PHOTO_MAX_PX:
        sys.exit(f'--gsd too fine: {px} px per tile, the server gives at most {PHOTO_MAX_PX}')

    model = f'{args.site}_terrain'
    model_dir = SIM / 'models' / model
    for d in ('meshes', 'materials/textures'):
        (model_dir / d).mkdir(parents=True, exist_ok=True)
    merc = Mercator(s['lat'], s['lon'])
    half = s['size'] / 2

    print(f'{args.site}: {s["size"]:.0f} m square around {s["lat"]}, {s["lon"]}')
    print('downloading the surface model (AHN) ...')
    height, water = surface_heights(merc, s['size'], s['grid'])
    centre = len(height) // 2
    r = max(1, round(3.0 / s['grid']))
    elevation = float(np.median(height[centre - r:centre + r + 1, centre - r:centre + r + 1]))
    z = height - elevation

    tiles = []
    for i in range(n_tiles):                        # i: south -> north, j: west -> east
        for j in range(n_tiles):
            name = f'tile_{i}_{j}'
            west, south = -half + j * TILE, -half + i * TILE
            print(f'\rdownloading photos (PDOK {PHOTO_LAYER}) {len(tiles) + 1}/{n_tiles ** 2} ...', end='')
            (model_dir / 'materials/textures' / f'{name}.jpg').write_bytes(
                download_photo(merc, west, south, west + TILE, south + TILE, px))
            write_glb(model_dir / 'meshes' / f'{name}.glb', *tile_mesh(z, i * m, j * m, m, s['grid'], west, south))
            tiles.append(name)
    print()

    # Coarse photo under everything: a flat quad just below the lowest ground
    h = max(SURROUND, 3 * s["size"]) / 2
    (model_dir / 'materials/textures/surround.jpg').write_bytes(
        download_photo(merc, -h, -h, h, h, PHOTO_MAX_PX))
    write_glb(model_dir / 'meshes/surround.glb', [[-h, -h, 0], [h, -h, 0], [h, h, 0], [-h, h, 0]],
              [[0, 1], [1, 1], [1, 0], [0, 0]], [[0, 1, 2], [0, 2, 3]])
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
    print(f'start it with: PX4_GZ_WORLD={args.site} docker compose ... run ...')


if __name__ == '__main__':
    main()
