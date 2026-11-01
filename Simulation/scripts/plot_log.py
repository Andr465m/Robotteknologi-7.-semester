#!/usr/bin/env python3
"""Plot a flight log written by the monitor node.

    python3 plot_log.py                      # newest run in logs
    python3 plot_log.py logs/run_XXXX.csv

Saves <log>.png next to the CSV (and shows it if there is a display).
Logs from before the magnetometer (no yaw columns) are plotted too.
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


def wrap_deg(a):
    return (a + 180) % 360 - 180


def main():
    path = sys.argv[1] if len(sys.argv) > 1 else max(glob.glob(os.path.join(LOG_DIR, 'run_*.csv')),
                                                    key=os.path.getmtime)
    df = pd.read_csv(path)
    deg = np.degrees
    has_yaw = 'ekf_yaw' in df
    angles = ['roll', 'pitch', 'yaw'] if has_yaw else ['roll', 'pitch']
    n_rows = len(angles) + 2 + int(has_yaw)
    fig, axes = plt.subplots(n_rows, 1, figsize=(11, 2.6 * n_rows), sharex=True)

    for ax, angle in zip(axes, angles):
        truth = deg(df[f'true_{angle}'])
        # yaw is plotted on the true branch, so a +-180 deg wrap is not a jump
        on_truth = (lambda a: truth + wrap_deg(deg(a) - truth)) if angle == 'yaw' else deg
        ax.plot(df.t, truth, 'k', lw=2, label='ground truth')
        ax.plot(df.t, on_truth(df[f'gyro_{angle}']), color='tab:orange', label='gyro only')
        if angle != 'yaw':
            ax.plot(df.t, deg(df[f'vis_{angle}']), '.', color='tab:green', ms=3, label='stereo vision')
        ax.plot(df.t, on_truth(df[f'ekf_{angle}']), color='tab:blue', label='EKF')
        ax.set_ylabel(f'{angle} [deg]')
        shade_drift(ax, df)
        ax.legend(loc='upper left', ncol=5, fontsize=8)
        ax.grid(alpha=0.3)

    ax = axes[len(angles)]
    for angle, colour in [('roll', 'tab:blue'), ('pitch', 'tab:purple'), ('yaw', 'tab:green')][:len(angles)]:
        e = wrap_deg(deg(df[f'ekf_{angle}'] - df[f'true_{angle}']))
        ax.plot(df.t, e, color=colour, label=f'EKF {angle} error')
    if has_yaw:
        band = 3 * deg(df.std_yaw)
        ax.fill_between(df.t, -band, band, color='tab:green', alpha=0.12, label='yaw +-3 sigma (EKF)')
        ax.set_ylim(-3 * max(1.0, np.nanpercentile(band, 50)), 3 * max(1.0, np.nanpercentile(band, 50)))
    ax.set_ylabel('EKF error [deg]')
    shade_drift(ax, df)
    ax.legend(loc='upper left', ncol=4, fontsize=8)
    ax.grid(alpha=0.3)

    ax = axes[len(angles) + 1]
    for axis, colour in zip(['bp', 'bq', 'br'], ['tab:blue', 'tab:green', 'tab:red']):
        ax.plot(df.t, deg(df[f'true_{axis}']), '--', color=colour, label=f'true {axis}')
        ax.plot(df.t, deg(df[f'ekf_{axis}']), color=colour, label=f'EKF {axis}')
    ax.set_ylabel('gyro bias [deg/s]')
    shade_drift(ax, df)
    ax.legend(loc='upper left', ncol=6, fontsize=8)
    ax.grid(alpha=0.3)

    if has_yaw:
        ax = axes[-1]
        for axis, colour in zip(['bmx', 'bmy', 'bmz'], ['tab:blue', 'tab:green', 'tab:red']):
            ax.plot(df.t, df[f'true_{axis}'], '--', color=colour, label=f'true {axis}')
            ax.plot(df.t, df[f'ekf_{axis}'], color=colour, label=f'EKF {axis}')
        ax.set_ylabel('mag bias [uT]')
        ax.legend(loc='upper left', ncol=6, fontsize=8)
        ax.grid(alpha=0.3)
        thr = ax.twinx()
        thr.plot(df.t, df.throttle, color='0.5', lw=1)
        thr.set_ylim(0, 1.05)
        thr.set_ylabel('throttle (grey)')

    axes[-1].set_xlabel('time [s]')
    fig.suptitle(os.path.basename(path))
    fig.tight_layout()
    out = os.path.splitext(path)[0] + '.png'
    fig.savefig(out, dpi=110)
    print(f'saved {out}')
    if matplotlib.get_backend().lower() != 'agg':
        plt.show()


if __name__ == '__main__':
    main()
