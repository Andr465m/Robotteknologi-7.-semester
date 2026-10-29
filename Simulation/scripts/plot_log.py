#!/usr/bin/env python3
"""Plot a flight log written by the monitor node.

    python3 plot_log.py                      # newest run in logs
    python3 plot_log.py logs/run_XXXX.csv

Saves <log>.png next to the CSV (and shows it if there is a display).
"""
import glob
import os
import sys

import matplotlib
import numpy as np
import pandas as pd

if not os.environ.get('DISPLAY'):
    matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

LOG_DIR = os.environ.get('STEREO_LOG_DIR', os.path.join(os.path.dirname(__file__), '..', 'logs'))


def shade_drift(ax, df):
    on = df.drift_on.to_numpy().astype(bool)
    if on.any():
        ax.fill_between(df.t, 0, 1, where=on, transform=ax.get_xaxis_transform(),
                        color='tab:red', alpha=0.08, label='IMU drift on')


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else max(glob.glob(os.path.join(LOG_DIR, 'run_*.csv')),
                                                    key=os.path.getmtime)
    df = pd.read_csv(path)
    deg = np.degrees
    fig, axes = plt.subplots(4, 1, figsize=(11, 11), sharex=True)

    for ax, angle in zip(axes[:2], ['roll', 'pitch']):
        ax.plot(df.t, deg(df[f'true_{angle}']), 'k', lw=2, label='ground truth')
        ax.plot(df.t, deg(df[f'gyro_{angle}']), color='tab:orange', label='gyro only')
        ax.plot(df.t, deg(df[f'vis_{angle}']), '.', color='tab:green', ms=3, label='stereo vision')
        ax.plot(df.t, deg(df[f'ekf_{angle}']), color='tab:blue', label='EKF')
        ax.set_ylabel(f'{angle} [deg]')
        shade_drift(ax, df)
        ax.legend(loc='upper left', ncol=5, fontsize=8)
        ax.grid(alpha=0.3)

    ax = axes[2]
    for angle, colour in [('roll', 'tab:blue'), ('pitch', 'tab:purple')]:
        ax.plot(df.t, deg(df[f'ekf_{angle}'] - df[f'true_{angle}']), color=colour, label=f'EKF {angle} error')
    ax.set_ylabel('EKF error [deg]')
    shade_drift(ax, df)
    ax.legend(loc='upper left', fontsize=8)
    ax.grid(alpha=0.3)

    ax = axes[3]
    for axis, colour in zip(['bp', 'bq', 'br'], ['tab:blue', 'tab:green', 'tab:red']):
        ax.plot(df.t, deg(df[f'true_{axis}']), '--', color=colour, label=f'true {axis}')
        ax.plot(df.t, deg(df[f'ekf_{axis}']), color=colour, label=f'EKF {axis}')
    ax.set_ylabel('gyro bias [deg/s]')
    ax.set_xlabel('time [s]')
    shade_drift(ax, df)
    ax.legend(loc='upper left', ncol=6, fontsize=8)
    ax.grid(alpha=0.3)

    fig.suptitle(os.path.basename(path))
    fig.tight_layout()
    out = os.path.splitext(path)[0] + '.png'
    fig.savefig(out, dpi=110)
    print(f'saved {out}')
    if matplotlib.get_backend().lower() != 'agg':
        plt.show()


if __name__ == '__main__':
    main()
