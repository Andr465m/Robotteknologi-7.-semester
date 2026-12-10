#!/usr/bin/env python3
"""Vision roll/pitch error against the number of RANSAC inliers.

    python3 features_vs_error.py logs/experiments/<time>
"""
import glob
import os
import sys

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from evaluate import MAP_NAMES, load_run, save, style  # noqa: E402

HEIGHT_COLOURS = {1000: '#eda100', 2000: '#2a78d6', 3000: '#e34948'}   # as in gyro_bias_all
BINS = np.arange(0, 1601, 100)
MIN_PER_BIN = 30
Y_MAX = 6.0


def frames(root):
    rows = []
    for folder in sorted(glob.glob(os.path.join(root, '*_*m', ''))):
        df, _, _, meta = load_run(folder)
        d = df[df.phase == 'P'] if (df.phase == 'P').any() else df[df.true_height > 50]
        v = d[d.vis_roll.notna() & d.e_vis_roll.notna() & d.e_vis_pitch.notna()]
        rows.append(pd.DataFrame({'world': meta.get('world', os.path.basename(folder[:-1]).split('_')[0]),
                                  'height_m': int(round(meta.get('altitude_m', v.true_height.mean()), -2)),
                                  'time_s': v.time, 'inliers': v.vis_inliers,
                                  'err_roll_deg': v.e_vis_roll, 'err_pitch_deg': v.e_vis_pitch}))
    return pd.concat(rows, ignore_index=True)


def binned_rmse(g, col):
    b = pd.cut(g.inliers, BINS)
    r = g.groupby(b, observed=True)[col].agg(lambda x: np.sqrt(np.mean(x ** 2)) if len(x) >= MIN_PER_BIN else np.nan)
    return np.array([i.mid for i in r.index]), r.values


def figure(f, root, paper):
    style(paper)
    worlds = list(dict.fromkeys(f.world))
    fig, axes = plt.subplots(len(worlds), 2, figsize=(7, 2.6 * len(worlds)) if paper else (10, 3.6 * len(worlds)),
                             sharex=True, sharey=True, squeeze=False)
    for i, w in enumerate(worlds):
        for j, (axis, col) in enumerate((('roll', 'err_roll_deg'), ('pitch', 'err_pitch_deg'))):
            ax = axes[i, j]
            for h, g in f[f.world == w].groupby('height_m'):
                c = HEIGHT_COLOURS.get(h, '#52514e')
                ax.plot(g.inliers, g[col].abs().clip(upper=Y_MAX), '.', ms=1.5, alpha=0.25, color=c, mec='none')
                x, r = binned_rmse(g, col)
                ax.plot(x, r, '-o', lw=2, ms=4, color=c, mec='white', mew=0.8)
            ax.set_ylim(0, Y_MAX)
            ax.set_xlim(0, BINS[-1])
            ax.set_title(f'{MAP_NAMES.get(w, w)}, {axis}', loc='left')
            if j == 0:
                ax.set_ylabel('|vision error| [deg]')
            if i == len(worlds) - 1:
                ax.set_xlabel('RANSAC inliers per stereo frame')
    handles = [plt.Line2D([], [], color=c, lw=2, marker='o', ms=4, mec='white', label=f'{h} m, RMSE per 100-inlier bin')
               for h, c in HEIGHT_COLOURS.items() if h in set(f.height_m)]
    handles.append(plt.Line2D([], [], color='#52514e', ls='none', marker='.', alpha=0.5, label='one frame'))
    fig.legend(handles=handles, loc='lower center', ncol=len(handles), frameon=False, bbox_to_anchor=(0.5, -0.01))
    fig.tight_layout(rect=(0, 0.05 if not paper else 0.07, 1, 1))
    save(fig, os.path.join(root, 'paper' if paper else 'report'), 'features_vs_error')


def main():
    root = sys.argv[1] if len(sys.argv) > 1 else sys.exit(__doc__)
    f = frames(root)
    f.to_csv(os.path.join(root, 'features_vs_error.csv'), index=False)
    figure(f, root, paper=False)
    figure(f, root, paper=True)
    for (w, h), g in f.groupby(['world', 'height_m']):
        few = g.inliers < 200
        rms = lambda x: np.sqrt(np.mean(x ** 2))  # noqa: E731
        print(f'{w:9s} {h:5d} m  frames {len(g):5d}  median inliers {g.inliers.median():5.0f}  '
              f'RMSE roll/pitch {rms(g.err_roll_deg):.2f}/{rms(g.err_pitch_deg):.2f} deg  '
              f'<200 inliers: {100 * few.mean():4.1f} % of frames, roll RMSE {rms(g.err_roll_deg[few]) if few.any() else np.nan:.2f}  '
              f'corr(inliers,|roll err|) {g.inliers.corr(g.err_roll_deg.abs()):+.2f}')


if __name__ == '__main__':
    main()
