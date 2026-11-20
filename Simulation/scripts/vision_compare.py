#!/usr/bin/env python3
"""Offline comparison of the stereo matchers (KLT, ORB, SIFT) on the map photos.

Synthetic stereo pairs: a random patch of the terrain photo at the camera's ground
resolution is the left image; the right image is it shifted by the disparity plane
of a flat ground at a known roll/pitch and height (+ 1.5 grey levels of noise). The
same plane fit as in flight turns the matches into roll/pitch. Needs no ROS or Gazebo.

    python3 vision_compare.py [--pairs 15] [--maps pokrovsk aau] [--matchers sift orb klt] [--scale 0.5]

Writes vision_compare.csv, report/vision_compare.pdf|png and paper/vision_compare.pdf|png.
"""
import argparse
import os
import sys
import time

import cv2
import numpy as np
import pandas as pd

SIM = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(SIM, 'ros2_ws', 'src', 'stereo_attitude'))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from stereo_attitude.disparity_plane import fit_disparity_plane, make_matcher  # noqa: E402
from evaluate import EKF, GYRO, VISION, save, style  # noqa: E402

import matplotlib.pyplot as plt  # noqa: E402

F, B, W, H = 2059.0, 4.608, 1920, 1080        # camera of the 4.8 m plane
TEXEL = 1.0                                   # [m] per photo pixel (make_terrain.py, gsd)
COLOURS = {'sift': EKF, 'orb': GYRO, 'klt': VISION}
LABELS = {'sift': 'SIFT', 'orb': 'ORB', 'klt': 'Shi-Tomasi + LK'}


def mosaic(world):
    tiles = os.path.join(SIM, 'models', f'{world}_terrain', 'materials', 'textures')
    rows = [np.hstack([cv2.imread(os.path.join(tiles, f'tile_{i}_{j}.jpg'), cv2.IMREAD_GRAYSCALE) for j in range(6)])
            for i in reversed(range(6))]             # tile row 0 is the south edge
    return np.vstack(rows)


def stereo_pair(photo, h, roll, pitch, rng):
    s = F / h * TEXEL                                # camera pixels per photo pixel
    cw, ch = int(W / s) + 4, int(H / s) + 4
    x0, y0 = rng.integers(0, photo.shape[1] - cw), rng.integers(0, photo.shape[0] - ch)
    interp = cv2.INTER_LINEAR if s >= 1 else cv2.INTER_AREA
    left = cv2.resize(photo[y0:y0 + ch, x0:x0 + cw].astype(np.float32), None, fx=s, fy=s, interpolation=interp)[:H, :W]
    n = np.array([-np.sin(pitch), np.sin(roll) * np.cos(pitch), np.cos(roll) * np.cos(pitch)]) * B / h
    u, v = np.meshgrid(np.arange(W) - W / 2, -(np.arange(H) - H / 2))
    d = n[0] * v + n[1] * u + n[2] * F               # eq. 5.50
    map_x = (np.arange(W)[None, :] + d).astype(np.float32)
    map_y = np.repeat(np.arange(H, dtype=np.float32)[:, None], W, axis=1)
    right = cv2.remap(left, map_x, map_y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REFLECT)
    noisy = lambda im: np.clip(im + rng.normal(0, 1.5, im.shape), 0, 255).astype(np.uint8)  # noqa: E731
    return noisy(left), noisy(right)


def run(maps, heights, n_pairs, names, scale, seed=0):
    """scale: the images are matched at this size, as image_scale in the simulation."""
    rng = np.random.default_rng(seed)
    matchers = {k: make_matcher(k) for k in names}
    f, w, h_px = F * scale, W * scale, H * scale
    rows = []
    for world in maps:
        photo = mosaic(world)
        for h in heights:
            for _ in range(n_pairs):
                roll, pitch = np.radians(rng.uniform(-25, 25)), np.radians(rng.uniform(-12.5, 12.5))
                left, right = stereo_pair(photo, h, roll, pitch, rng)
                if scale != 1.0:
                    left, right = (cv2.resize(im, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
                                   for im in (left, right))
                for name, matcher in matchers.items():
                    t0 = time.perf_counter()
                    col, row, d = matcher.match(left, right)
                    fit = (fit_disparity_plane(col - w / 2, -(row - h_px / 2), d, f, B, 0.5 * scale,
                                               rng=np.random.default_rng(1)) if len(d) >= 30 else None)
                    ms = 1000 * (time.perf_counter() - t0)
                    ok = fit is not None and fit.n_used >= 30
                    rows.append({'world': world, 'height_m': h, 'matcher': name, 'matches': len(d), 'ms': ms,
                                 'ok': ok, 'err_roll': np.degrees(fit.roll - roll) if ok else np.nan,
                                 'err_pitch': np.degrees(fit.pitch - pitch) if ok else np.nan})
            print(f'  {world} {h} m done')
    return pd.DataFrame(rows)


def rms(x):
    x = x.dropna()
    return float(np.sqrt(np.mean(x ** 2))) if len(x) else np.nan


def figures(df, out):
    names = [n for n in LABELS if n in set(df.matcher)]
    g = df.groupby(['matcher', 'height_m'])
    table = pd.DataFrame({'roll_rmse': g.err_roll.apply(rms), 'pitch_rmse': g.err_pitch.apply(rms),
                          'fail_pct': 100 * (1 - g.ok.mean()), 'ms_median': g.ms.median()}).reset_index()

    style()
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4))
    for name in names:
        t = table[table.matcher == name]
        ax1.plot(t.height_m, t.roll_rmse, 'o-', color=COLOURS[name], label=f'{LABELS[name]} roll')
        ax1.plot(t.height_m, t.pitch_rmse, 's--', color=COLOURS[name], label=f'{LABELS[name]} pitch')
    ax1.set_yscale('log')
    ax1.set_xlabel('height [m]')
    ax1.set_ylabel('RMSE [deg]')
    ax1.legend(ncol=2, fontsize=8)
    ax2.boxplot([df[df.matcher == n].ms for n in names], labels=[LABELS[n] for n in names], showfliers=False)
    ax2.axhline(100, color='#52514e', ls=':', label='10 Hz frame interval')
    ax2.set_ylabel('time per stereo pair [ms]')
    ax2.legend()
    fig.tight_layout()
    save(fig, os.path.join(out, 'report'), 'vision_compare')

    style(paper=True)
    fig, ax = plt.subplots(figsize=(3.5, 2.3))
    for name in names:
        t = table[table.matcher == name]
        ms = df[df.matcher == name].ms.median()
        ax.plot(t.height_m, t.roll_rmse, 'o-', ms=4, color=COLOURS[name], label=f'{LABELS[name]} ({ms:.0f} ms)')
    ax.set_yscale('log')
    ax.set_xlabel('height [m]')
    ax.set_ylabel('roll RMSE [deg]')
    ax.legend(fontsize=6.5)
    fig.tight_layout(pad=0.3)
    save(fig, os.path.join(out, 'paper'), 'vision_compare')
    return table


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--pairs', type=int, default=15, help='stereo pairs per map and height')
    parser.add_argument('--maps', nargs='+', default=['pokrovsk', 'aau'])
    parser.add_argument('--heights', nargs='+', type=float, default=[1000, 2000, 3000])
    parser.add_argument('--matchers', nargs='+', default=['sift', 'orb', 'klt'], choices=list(LABELS))
    parser.add_argument('--scale', type=float, default=0.5, help='image_scale of the simulation')
    parser.add_argument('--out', default=os.path.join(SIM, 'logs', 'vision_compare'))
    args = parser.parse_args()
    os.makedirs(args.out, exist_ok=True)
    df = run(args.maps, args.heights, args.pairs, args.matchers, args.scale)
    df.to_csv(os.path.join(args.out, 'vision_compare.csv'), index=False)
    table = figures(df, args.out)
    md = ['| matcher | height [m] | roll / pitch RMSE [deg] | failed frames | median time [ms] |', '|---|---|---|---|---|']
    md += [f'| {LABELS[r.matcher]} | {r.height_m:.0f} | {r.roll_rmse:.2f} / {r.pitch_rmse:.2f} | {r.fail_pct:.0f} % | '
           f'{r.ms_median:.0f} |' for r in table.itertuples()]
    open(os.path.join(args.out, 'vision_compare.md'), 'w').write('\n'.join(md) + '\n')
    print('\n'.join(md))


if __name__ == '__main__':
    main()
