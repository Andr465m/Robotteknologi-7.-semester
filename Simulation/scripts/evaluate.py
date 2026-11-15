#!/usr/bin/env python3
"""Tables and figures for the report (Systematic Evaluation) from the simulation logs.

    python3 evaluate.py                     # newest run_/nav_/phases_ logs + all bench_ logs
    python3 evaluate.py --run logs/run_X.csv --nav logs/nav_X.csv --phases logs/phases_X.csv
    ./run.sh evaluate                       # the same, from the host
    python3 evaluate.py --summary logs/experiments/<time>   # compare the experiment runs

Inputs (written by the simulation, Simulation/logs/):
  run_*.csv     monitor_node: truth, vision, EKF, gyro only, biases, NIS, ... at 50 Hz
  nav_*.csv     nav_node: dead-reckoned positions per estimate at 10 Hz
  phases_*.csv  scenario_node: start/end of the test phases A-F (sim time)
  bench_*.csv   vision_bench_node: Monte Carlo of the stereo attitude (Section 5.4.7)
Output: logs/eval_<date>_<time>/ with figures (PDF + PNG), tables.tex, tables.md,
metrics.json.
"""
import argparse
import glob
import json
import math
import os
import re
import sys
import time

import numpy as np
import pandas as pd

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

LOG_DIR = os.environ.get('STEREO_LOG_DIR',
                         os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'logs'))
ANGLES = ['roll', 'pitch', 'yaw']
C = {'truth': 'k', 'ekf': 'tab:blue', 'gyro': 'tab:orange', 'vision': 'tab:green', 'sp': 'tab:purple'}
PHASE_COLOURS = ['#f0f0f0', '#fde0dd', '#e0ecf4', '#e5f5e0', '#fff7bc', '#efedf5', '#fee6ce']
VISION_GATE, MAG_GATE = 9.21, 11.34


def wrap_deg(a):
    return (np.asarray(a) + 180.0) % 360.0 - 180.0


def newest(pattern):
    files = glob.glob(os.path.join(LOG_DIR, pattern))
    return max(files, key=os.path.getmtime) if files else None


def closest(pattern, ref_path):
    """The log of `pattern` whose start time (in the file name) is closest to ref_path's."""
    def start(path):
        try:
            return time.mktime(time.strptime(os.path.basename(path).split('_', 1)[1][:15], '%Y%m%d_%H%M%S'))
        except (IndexError, ValueError):
            return math.inf
    files = glob.glob(os.path.join(LOG_DIR, pattern))
    return min(files, key=lambda p: abs(start(p) - start(ref_path))) if files else None


def stats(e):
    e = np.asarray(e, float)
    e = e[np.isfinite(e)]
    if len(e) == 0:
        return {k: math.nan for k in ('rmse', 'mean', 'std', 'max', 'p95', 'n')}
    return {'rmse': float(np.sqrt(np.mean(e ** 2))), 'mean': float(np.mean(e)), 'std': float(np.std(e)),
            'max': float(np.max(np.abs(e))), 'p95': float(np.percentile(np.abs(e), 95)), 'n': int(len(e))}


def save(fig, out, name):
    for ax in fig.axes:              # dense data as pixels in the PDF, axes and text stay vector
        for item in ax.lines + ax.collections:
            if not hasattr(item, 'get_xdata') or len(item.get_xdata()) > 3000:
                item.set_rasterized(True)
    for ext in ('pdf', 'png'):
        fig.savefig(os.path.join(out, f'{name}.{ext}'), dpi=150, bbox_inches='tight')
    plt.close(fig)
    print(f'  figure {name}')


# ======================================================================= flight
def load_run(path, phases_path):
    df = pd.read_csv(path)
    deg = np.degrees
    if 'stamp' not in df:
        df['stamp'] = df['t']
    for a in ANGLES:
        df[f'err_ekf_{a}'] = wrap_deg(deg(df[f'ekf_{a}'] - df[f'true_{a}']))
        df[f'err_gyro_{a}'] = wrap_deg(deg(df[f'gyro_{a}'] - df[f'true_{a}']))
        if a != 'yaw':
            # A vision value refers to its image time, not to the time of the row it
            # is logged in (the image is ~60 ms older): compare with the truth then
            if f'vis_true_{a}' in df and df[f'vis_true_{a}'].notna().any():
                truth = df[f'vis_true_{a}']
            elif 'vis_delay_ms' in df and df.vis_delay_ms.notna().any():
                t_img = df.stamp - df.vis_delay_ms.fillna(0) / 1000.0
                truth = pd.Series(np.interp(t_img, df.stamp, np.unwrap(df[f'true_{a}'])), index=df.index)
            else:
                truth = df[f'true_{a}']
            df[f'err_vis_{a}'] = wrap_deg(deg(df[f'vis_{a}'] - truth))
    phases = None
    if phases_path:
        phases = pd.read_csv(phases_path)
        phases = phases[(phases.t_end > df.stamp.min()) & (phases.t_start < df.stamp.max())]
        if phases.empty:
            print(f'  (the phases in {phases_path} are not in this run)')
            phases = None
    if phases is None:
        phases = pd.DataFrame([{'phase': 'all', 'name': 'whole run', 't_start': df.stamp.min(),
                                't_end': df.stamp.max()}])
    df['phase'] = ''
    for p in phases.itertuples():
        df.loc[(df.stamp >= p.t_start) & (df.stamp < p.t_end), 'phase'] = p.phase
    return df, phases


def phase_metrics(df, phases):
    rows = []
    for p in phases.itertuples():
        d = df[df.phase == p.phase]
        if d.empty:
            continue
        dur = float(d.stamp.iloc[-1] - d.stamp.iloc[0])
        m = {'phase': p.phase, 'name': p.name, 'duration_s': dur,
             'drift_on': bool(d.drift_on.mean() > 0.5), 'height_m': float(d.true_height.mean())
             if 'true_height' in d else math.nan}
        for a in ANGLES:
            m[f'ekf_{a}'] = stats(d[f'err_ekf_{a}'])
            g = d[f'err_gyro_{a}'].dropna().to_numpy()
            g = g if len(g) else np.array([math.nan])
            m[f'gyro_{a}_drift_deg'] = float(g[-1] - g[0])
            m[f'gyro_{a}_end_deg'] = float(g[-1])
        for a in ('roll', 'pitch'):
            m[f'vis_{a}'] = stats(d[f'err_vis_{a}'])
        m['yaw_within_3sigma'] = float(np.mean(np.abs(d.err_ekf_yaw) < 3 * np.degrees(d.std_yaw)))
        vis = d.vis_roll.notna()
        m['vision_rate_hz'] = float(vis.sum() / dur) if dur > 0 else math.nan
        if 'nis_vision' in d:
            nis = d.nis_vision.dropna()
            mnis = d.nis_mag.dropna()
            m['nis_vision_mean'] = float(nis.mean())
            m['nis_vision_rejected'] = float((nis > VISION_GATE).mean())
            m['nis_mag_mean'] = float(mnis.mean())
            m['nis_mag_rejected'] = float((mnis > MAG_GATE).mean())
            m['vis_inliers'] = float(d.vis_inliers.mean())
            m['vis_residual_px'] = float(d.vis_residual_px.mean())
            m['vis_ms_mean'] = float(d.vis_ms.mean())
            m['vis_ms_p95'] = float(d.vis_ms.quantile(0.95))
        last = d.iloc[-1]
        m['gyro_bias_err_end_deg_s'] = [float(np.degrees(last[f'ekf_b{i}'] - last[f'true_b{i}'])) for i in 'pqr']
        m['mag_bias_err_end_uT'] = float(np.linalg.norm([last[f'ekf_bm{i}'] - last[f'true_bm{i}'] for i in 'xyz']))
        rows.append(m)
    return rows


def bias_convergence(df):
    """Time from the drift switch-on until the gyro bias error stays below
    10 % of the bias + 0.05 deg/s."""
    on = np.flatnonzero(np.diff(df.drift_on.to_numpy()) > 0)
    if len(on) == 0:
        return None
    k0 = on[0] + 1
    d = df.iloc[k0:]
    d = d[d.drift_on == 1]
    true = np.degrees(d[['true_bp', 'true_bq', 'true_br']].to_numpy())
    err = np.linalg.norm(np.degrees(d[['ekf_bp', 'ekf_bq', 'ekf_br']].to_numpy()) - true, axis=1)
    ok = err < 0.1 * np.linalg.norm(true, axis=1) + 0.05
    bad = np.flatnonzero(~ok)
    t = d.stamp.to_numpy() - df.stamp.iloc[k0]
    conv = float(t[bad[-1] + 1]) if len(bad) and bad[-1] + 1 < len(t) else (0.0 if not len(bad) else math.nan)
    return {'time_s': conv, 'bias_deg_s': true[0].tolist(),
            'final_error_deg_s': float(err[-1])}


def outage_metrics(df, phases):
    p = phases[phases.phase == 'E']
    if p.empty:
        return None
    d = df[df.phase == 'E']
    vis_t = d.stamp[d.vis_roll.notna()].to_numpy()
    if len(vis_t) < 2:
        return None
    gaps = np.diff(vis_t)
    k = int(np.argmax(gaps))
    t0, t1 = vis_t[k], vis_t[k + 1]
    inside = d[(d.stamp > t0) & (d.stamp < t1)]
    before = df[(df.stamp > t0 - 20) & (df.stamp < t0)]
    g0 = df[df.stamp <= t0].iloc[-1]
    return {'outage_s': float(t1 - t0), 't_start': float(t0), 't_end': float(t1),
            'ekf_roll_max_deg': float(inside.err_ekf_roll.abs().max()),
            'ekf_pitch_max_deg': float(inside.err_ekf_pitch.abs().max()),
            'ekf_roll_rmse_before_deg': stats(before.err_ekf_roll)['rmse'],
            'gyro_roll_change_deg': float(inside.err_gyro_roll.iloc[-1] - g0.err_gyro_roll),
            'gyro_roll_max_change_deg': float((inside.err_gyro_roll - g0.err_gyro_roll).abs().max()),
            'roll_std_end_deg': float(np.degrees(inside.std_roll.iloc[-1]))}


def tracking_metrics(df, t_start=None):
    """Phase D: how well PX4 holds the stick's attitude (steady parts of each step).
    t_start: when the attitude flight began (the phase starts with a climb)."""
    d = df[(df.phase == 'D') & df.roll_sp.notna()] if 'roll_sp' in df else df.iloc[0:0]
    if t_start is not None:
        d = d[d.stamp > t_start + 2.0]
    if d.empty:
        return None
    sp = np.degrees(d[['roll_sp', 'pitch_sp']].to_numpy())
    change = np.r_[True, np.any(np.abs(np.diff(sp, axis=0)) > 0.1, axis=1)]
    since = d.stamp.to_numpy() - pd.Series(np.where(change, d.stamp, np.nan)).ffill().to_numpy()
    steady = since > 5.0
    return {'roll': stats(np.degrees(d.true_roll.to_numpy()[steady]) - sp[steady, 0]),
            'pitch': stats(np.degrees(d.true_pitch.to_numpy()[steady]) - sp[steady, 1])}


def height_metrics(df):
    """Vision and EKF roll error per flight height (the vision noise grows with height)."""
    rows = []
    v = df[df.vis_roll.notna()]
    for lo in range(0, 200, 15):
        b = v[(v.true_height >= lo) & (v.true_height < lo + 15)]
        e = df[(df.true_height >= lo) & (df.true_height < lo + 15)]
        if len(b) > 100:
            rows.append({'height_m': lo + 7.5, 'n': int(len(b)), 'vis_roll_std': float(b.err_vis_roll.std()),
                         'vis_pitch_std': float(b.err_vis_pitch.std()),
                         'ekf_roll_rmse': stats(e.err_ekf_roll)['rmse'],
                         'ekf_roll_sigma': float(np.degrees(e.std_roll).mean())})
    return rows


# ---------------------------------------------------------------- dead reckoning
def nav_segments(nav):
    segs = []
    for reset, d in nav.groupby('reset'):
        if len(d) < 50:
            continue
        t = d.t.to_numpy() - d.t.iloc[0]
        seg = {'reset': int(reset), 't0': float(d.t.iloc[0]), 'duration_s': float(t[-1]),
               'drift_on': bool(d.drift_on.mean() > 0.5), 'distance_m': float(d.distance.iloc[-1])}
        for name in ('gyro', 'ekf'):
            e = d[f'err_{name}'].to_numpy()
            seg[name] = {f'at_{s}s': (float(np.interp(s, t, e)) if s <= t[-1] else math.nan)
                         for s in (30, 60, 120, 180)}
            seg[name]['end'] = float(e[-1])
            seg[name]['end_pct_distance'] = float(100 * e[-1] / max(d.distance.iloc[-1], 1.0))
        segs.append((seg, d, t))
    return segs


# ============================================================================ figures
def shade(ax, df, phases):
    for i, p in enumerate(phases.itertuples()):
        t0, t1 = p.t_start - df.stamp.iloc[0], p.t_end - df.stamp.iloc[0]
        ax.axvspan(t0, t1, color=PHASE_COLOURS[i % len(PHASE_COLOURS)], alpha=0.7, lw=0)
        if ax.get_subplotspec().is_first_row():
            ax.text((t0 + t1) / 2, 1.01, str(p.phase), transform=ax.get_xaxis_transform(), ha='center',
                    fontsize=9, weight='bold')


def fig_overview(df, phases, out):
    t = df.stamp - df.stamp.iloc[0]
    fig, axes = plt.subplots(3, 1, figsize=(12, 8.5), sharex=True)
    for ax, a in zip(axes, ANGLES):
        shade(ax, df, phases)
        truth = np.degrees(df[f'true_{a}'])
        on_truth = (lambda x: truth + wrap_deg(np.degrees(x) - truth)) if a == 'yaw' else np.degrees
        ax.plot(t, truth, color=C['truth'], lw=1.8, label='truth')
        ax.plot(t, on_truth(df[f'gyro_{a}']), color=C['gyro'], lw=1, label='gyro only')
        if a != 'yaw':
            ax.plot(t, np.degrees(df[f'vis_{a}']), '.', color=C['vision'], ms=1.5, label='stereo vision')
        ax.plot(t, on_truth(df[f'ekf_{a}']), color=C['ekf'], lw=1, label='EKF')
        lim = np.nanpercentile(np.abs(truth), 99.5) * 1.6 + 5 if a != 'yaw' else None
        if lim:
            ax.set_ylim(-lim, lim)
        ax.set_ylabel(f'{a} [deg]')
        ax.grid(alpha=0.3)
    axes[0].legend(loc='lower left', ncol=4, fontsize=8)
    axes[-1].set_xlabel('time [s]')
    save(fig, out, 'flight_overview')


def fig_errors(df, phases, out):
    t = df.stamp - df.stamp.iloc[0]
    fig, axes = plt.subplots(4, 1, figsize=(12, 9), sharex=True)
    for ax, a in zip(axes, ANGLES):
        shade(ax, df, phases)
        band = 3 * np.degrees(df[f'std_{a}'])
        ax.fill_between(t, -band, band, color=C['ekf'], alpha=0.2, lw=0, label='EKF $\\pm3\\sigma$')
        ax.plot(t, df[f'err_ekf_{a}'], color=C['ekf'], lw=0.8, label='EKF error')
        if a != 'yaw':
            ax.plot(t, df[f'err_vis_{a}'], '.', color=C['vision'], ms=1, alpha=0.5, label='vision error')
        lim = 1.3 * max(np.nanpercentile(np.abs(df[f'err_ekf_{a}']), 99.5), np.nanpercentile(band, 50), 0.3)
        ax.set_ylim(-lim, lim)
        ax.set_ylabel(f'{a} error [deg]')
        ax.grid(alpha=0.3)
        ax.legend(loc='upper left', ncol=3, fontsize=8)
    ax = axes[3]
    shade(ax, df, phases)
    for a in ('roll', 'pitch'):
        ax.plot(t, df[f'err_gyro_{a}'], lw=1, label=f'gyro only {a}',
                color=C['gyro'] if a == 'roll' else 'tab:red')
    ax.set_ylabel('gyro-only error [deg]')
    ax.set_xlabel('time [s]')
    ax.grid(alpha=0.3)
    ax.legend(loc='upper left', fontsize=8)
    save(fig, out, 'flight_errors')


def fig_biases(df, phases, out):
    t = df.stamp - df.stamp.iloc[0]
    fig, axes = plt.subplots(2, 1, figsize=(12, 6), sharex=True)
    shade(axes[0], df, phases)
    for i, col in zip('pqr', ['tab:blue', 'tab:green', 'tab:red']):
        axes[0].plot(t, np.degrees(df[f'true_b{i}']), '--', color=col, lw=1.5, label=f'true $b_{i}$')
        axes[0].plot(t, np.degrees(df[f'ekf_b{i}']), color=col, lw=1, label=f'EKF $b_{i}$')
    axes[0].set_ylabel('gyro bias [deg/s]')
    shade(axes[1], df, phases)
    for i, col in zip('xyz', ['tab:blue', 'tab:green', 'tab:red']):
        axes[1].plot(t, df[f'true_bm{i}'], '--', color=col, lw=1.5, label=f'true $b_{{m{i}}}$')
        axes[1].plot(t, df[f'ekf_bm{i}'], color=col, lw=1, label=f'EKF $b_{{m{i}}}$')
    axes[1].set_ylabel('magnetometer bias [uT]')
    axes[1].set_xlabel('time [s]')
    for ax in axes:
        ax.grid(alpha=0.3)
        ax.legend(loc='upper left', ncol=6, fontsize=8)
    save(fig, out, 'flight_biases')


def fig_nis(df, out):
    if 'nis_vision' not in df:
        return
    fig, axes = plt.subplots(1, 2, figsize=(11, 3.5))
    for ax, col, dof, gate in [(axes[0], 'nis_vision', 2, VISION_GATE), (axes[1], 'nis_mag', 3, MAG_GATE)]:
        nis = df[col].dropna()
        ax.hist(nis[nis < 4 * gate], bins=80, density=True, alpha=0.6,
                color=C['vision'] if dof == 2 else 'tab:purple', label=f'{col} (mean {nis.mean():.2f})')
        x = np.linspace(0.01, 4 * gate, 300)
        pdf = 0.5 * np.exp(-x / 2) if dof == 2 else np.sqrt(x / (2 * np.pi)) * np.exp(-x / 2)
        ax.plot(x, pdf, 'k', label=f'$\\chi^2_{dof}$ pdf')
        ax.axvline(gate, color='tab:red', ls='--', label=f'99 % gate ({gate})')
        ax.set_xlabel('NIS')
        ax.legend(fontsize=8)
        ax.grid(alpha=0.3)
    save(fig, out, 'flight_nis')


def fig_topviews(segs, phases, out):
    if not segs:
        return
    n = len(segs)
    cols = min(n, 3)
    rows = math.ceil(n / cols)
    fig, axes = plt.subplots(rows, cols, figsize=(5 * cols, 5 * rows), squeeze=False)
    for ax, (seg, d, t) in zip(axes.flat, segs):
        ax.plot(d.true_e, d.true_n, color=C['truth'], lw=1.6, label='true path')
        ax.plot(d.gyro_e, d.gyro_n, color=C['gyro'], lw=1.2, label='dead reckoning: gyro only')
        ax.plot(d.ekf_e, d.ekf_n, color=C['ekf'], lw=1.2, label='dead reckoning: EKF')
        ax.plot(d.true_e.iloc[0], d.true_n.iloc[0], 'ko', mfc='none')
        phase = phase_at(phases, seg['t0'])
        ax.set_title(f'{phase}: {seg["duration_s"]:.0f} s, {seg["distance_m"] / 1000:.2f} km, drift '
                     f'{"on" if seg["drift_on"] else "off"}\nerror at the end: gyro only '
                     f'{seg["gyro"]["end"]:.0f} m, EKF {seg["ekf"]["end"]:.1f} m', fontsize=9)
        ax.set_aspect('equal', 'datalim')
        ax.set_xlabel('East [m]')
        ax.set_ylabel('North [m]')
        ax.grid(alpha=0.3)
    for ax in list(axes.flat)[n:]:
        ax.axis('off')
    axes[0, 0].legend(loc='best', fontsize=8)
    fig.tight_layout()
    save(fig, out, 'dead_reckoning_topviews')

    fig, ax = plt.subplots(figsize=(8, 4.5))
    for seg, d, t in segs:
        label = phase_at(phases, seg['t0'])
        ax.plot(t, d.err_gyro.clip(lower=0.01), color=C['gyro'], lw=1, alpha=0.8)
        ax.plot(t, d.err_ekf.clip(lower=0.01), color=C['ekf'], lw=1, alpha=0.8)
        ax.text(t[-1], d.err_gyro.iloc[-1], f' {label}', fontsize=7, color=C['gyro'], va='center')
    ax.plot([], [], color=C['gyro'], label='gyro only')
    ax.plot([], [], color=C['ekf'], label='EKF (stereo + magnetometer)')
    ax.set_yscale('log')
    ax.set_xlabel('time since the restart of the tracks [s]')
    ax.set_ylabel('horizontal position error [m]')
    ax.grid(alpha=0.3, which='both')
    ax.legend()
    save(fig, out, 'dead_reckoning_error')


def phase_at(phases, t):
    p = phases[(phases.t_start <= t + 1) & (phases.t_end > t)]
    return f'phase {p.phase.iloc[0]} ({p.name.iloc[0]})' if len(p) else 'before the phases'


def fig_attitude_flight(df, out, t_start=None):
    d = df[df.phase == 'D']
    if t_start is not None:
        d = d[d.stamp > t_start - 5.0]
    if d.empty or 'roll_sp' not in d:
        return
    t = d.stamp - d.stamp.iloc[0]
    fig, axes = plt.subplots(2, 1, figsize=(11, 5.5), sharex=True)
    for ax, a in zip(axes, ('roll', 'pitch')):
        ax.plot(t, np.degrees(d[f'{a}_sp']), color=C['sp'], lw=2, label='stick setpoint')
        ax.plot(t, np.degrees(d[f'true_{a}']), color=C['truth'], lw=1.5, label='truth')
        ax.plot(t, np.degrees(d[f'ekf_{a}']), color=C['ekf'], lw=1, label='EKF')
        ax.plot(t, np.degrees(d[f'gyro_{a}']), color=C['gyro'], lw=1, label='gyro only')
        ax.set_ylabel(f'{a} [deg]')
        ax.grid(alpha=0.3)
    axes[0].legend(ncol=4, fontsize=8)
    axes[1].set_xlabel('time in phase D [s]')
    save(fig, out, 'attitude_flight')


def fig_outage(df, outage, out):
    if not outage:
        return
    d = df[(df.stamp > outage['t_start'] - 20) & (df.stamp < outage['t_end'] + 20)]
    t = d.stamp - outage['t_start']
    fig, ax = plt.subplots(figsize=(10, 4))
    ax.axvspan(0, outage['t_end'] - outage['t_start'], color='0.85', label='camera off')
    band = 3 * np.degrees(d.std_roll)
    ax.fill_between(t, -band, band, color=C['ekf'], alpha=0.2, lw=0, label='EKF $\\pm3\\sigma$')
    ax.plot(t, d.err_ekf_roll, color=C['ekf'], label='EKF roll error')
    g = d.err_gyro_roll - d[d.stamp <= outage['t_start']].err_gyro_roll.iloc[-1]
    ax.plot(t, g, color=C['gyro'], label='gyro only (from the start of the outage)')
    ax.set_xlabel('time since the camera went off [s]')
    ax.set_ylabel('roll error [deg]')
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    save(fig, out, 'camera_outage')


# ============================================================================ bench
def load_bench(paths):
    rows, frames = [], {}
    for path in sorted(paths):
        d = pd.read_csv(path)
        tag = os.path.basename(path)[len('bench_YYYYmmdd_HHMMSS'):].strip('_').replace('.csv', '') or 'orb'
        for col in ('err_roll', 'err_pitch'):
            d[col] = np.degrees(d[col])
        frames[tag] = d
        r = {'tag': tag, 'file': os.path.basename(path), 'n': int(len(d)),
             'alt_min': float(d.altitude.min()), 'alt_max': float(d.altitude.max()),
             'roll': stats(d.err_roll), 'pitch': stats(d.err_pitch)}
        if 'ms' in d:
            r.update(ms_mean=float(d.ms.mean()), ms_p95=float(d.ms.quantile(0.95)),
                     inliers=float(d.inliers.mean()), residual_px=float(d.residual_px.mean()))
        bins = []
        for lo in range(0, 130, 10):
            b = d[(d.altitude >= lo) & (d.altitude < lo + 10)]
            if len(b) >= 5:
                bins.append({'alt': lo + 5, 'n': int(len(b)), 'roll_std': float(b.err_roll.std()),
                             'pitch_std': float(b.err_pitch.std()),
                             'roll_rmse': stats(b.err_roll)['rmse'], 'pitch_rmse': stats(b.err_pitch)['rmse'],
                             'ms': float(b.ms.mean()) if 'ms' in b else math.nan})
        r['by_altitude'] = bins
        rows.append(r)
    return rows, frames


def fig_bench(bench, frames, out):
    if not bench:
        return
    fig, axes = plt.subplots(1, 3, figsize=(14, 4))
    for r in bench:
        b = pd.DataFrame(r['by_altitude'])
        if b.empty:
            continue
        axes[0].plot(b.alt, b.roll_rmse, 'o-', label=f"{r['tag']} roll")
        axes[0].plot(b.alt, b.pitch_rmse, 's--', label=f"{r['tag']} pitch", alpha=0.7)
        d = frames[r['tag']]
        axes[1].plot(d.altitude, d.err_roll, '.', ms=3, alpha=0.5, label=r['tag'])
    axes[0].set_xlabel('height above ground [m]')
    axes[0].set_ylabel('RMSE [deg]')
    axes[0].set_title('stereo roll/pitch error vs height')
    axes[1].set_xlabel('height above ground [m]')
    axes[1].set_ylabel('roll error [deg]')
    axes[1].set_title('every sample')
    tags = [r['tag'] for r in bench if 'ms' in frames[r['tag']]]
    axes[2].boxplot([frames[t].ms.dropna() for t in tags], showfliers=False)
    axes[2].set_xticks(range(1, len(tags) + 1))
    axes[2].set_xticklabels(tags, fontsize=8)
    axes[2].axhline(1000 / 15, color='tab:red', ls='--', label='frame interval (15 Hz)')
    axes[2].set_ylabel('processing time per frame [ms]')
    axes[2].legend(fontsize=8)
    for ax in axes:
        ax.grid(alpha=0.3)
    axes[0].legend(fontsize=7, ncol=2)
    axes[1].legend(fontsize=7)
    fig.tight_layout()
    save(fig, out, 'vision_bench')


# ============================================================================ tables
def f(x, d=2):
    return '--' if x is None or (isinstance(x, float) and not math.isfinite(x)) else f'{x:.{d}f}'


def pretty(tag):
    """bench tag 'orb_noise8.0' -> 'ORB, image noise 8'"""
    det, _, noise = tag.partition('_noise')
    noise = float(noise or 0)
    return det.upper() + (f', image noise {noise:g}' if noise else '')


def write_tables(m, out):
    md, tex = ['# Results', ''], []
    ph = m.get('phases', [])
    if ph:
        md += ['## EKF accuracy per phase (error = estimate - truth, deg)', '',
               '| phase | s | drift | height [m] | roll RMSE / max | pitch RMSE / max | yaw RMSE / max | '
               'vision roll / pitch RMSE | gyro only roll / pitch at end | vision NIS mean, rejected | '
               'vision rate [Hz] |', '|' + '---|' * 11]
        tex += [r'\begin{table}[htb]\centering\scriptsize',
                r'\caption{Attitude error per test phase in the simulated flight (error = estimate $-$ truth). '
                r'RMSE / maximum in degrees.}\label{tab:phases}',
                r'\begin{tabular}{llcccccccc}\toprule',
                r'Phase & Drift & Height & Roll & Pitch & Yaw & Vision roll & Gyro only roll & NIS & Rate \\',
                r' & & [m] & EKF & EKF & EKF & RMSE & at end & mean & [Hz] \\ \midrule']
        for p in ph:
            md.append(f"| {p['phase']} {p['name']} | {p['duration_s']:.0f} | {'on' if p['drift_on'] else 'off'} | "
                      f"{f(p['height_m'], 0)} | {f(p['ekf_roll']['rmse'])} / {f(p['ekf_roll']['max'])} | "
                      f"{f(p['ekf_pitch']['rmse'])} / {f(p['ekf_pitch']['max'])} | "
                      f"{f(p['ekf_yaw']['rmse'])} / {f(p['ekf_yaw']['max'])} | "
                      f"{f(p['vis_roll']['rmse'])} / {f(p['vis_pitch']['rmse'])} | "
                      f"{f(p['gyro_roll_end_deg'], 1)} / {f(p['gyro_pitch_end_deg'], 1)} | "
                      f"{f(p.get('nis_vision_mean'))}, {f(100 * p.get('nis_vision_rejected', math.nan), 1)} % | "
                      f"{f(p['vision_rate_hz'], 1)} |")
            tex.append(f"{p['phase']} {p['name'].replace('_', ' ')} & {'on' if p['drift_on'] else 'off'} & "
                       f"{f(p['height_m'], 0)} & {f(p['ekf_roll']['rmse'])} / {f(p['ekf_roll']['max'])} & "
                       f"{f(p['ekf_pitch']['rmse'])} / {f(p['ekf_pitch']['max'])} & "
                       f"{f(p['ekf_yaw']['rmse'])} / {f(p['ekf_yaw']['max'])} & {f(p['vis_roll']['rmse'])} & "
                       f"{f(p['gyro_roll_end_deg'], 1)} & {f(p.get('nis_vision_mean'))} & "
                       f"{f(p['vision_rate_hz'], 1)} \\\\")
        tex += [r'\bottomrule\end{tabular}\end{table}', '']
    segs = m.get('dead_reckoning', [])
    if segs:
        md += ['', '## Dead reckoning: horizontal position error [m]', '',
               '| segment | duration [s] | distance [km] | drift | gyro only 60 s / 120 s / end | '
               'EKF 60 s / 120 s / end | end, % of distance (gyro / EKF) |', '|' + '---|' * 7]
        tex += [r'\begin{table}[htb]\centering\small',
                r'\caption{Dead reckoning with each attitude estimate: horizontal position error [m] after '
                r'60\,s, 120\,s and at the end of each segment.}\label{tab:deadreckoning}',
                r'\begin{tabular}{lccccc}\toprule',
                r'Segment & Duration [s] & Distance [km] & Gyro only 60/120/end & EKF 60/120/end & '
                r'End [\% dist.] \\ \midrule']
        for s in segs:
            g, e = s['gyro'], s['ekf']
            md.append(f"| {s['label']} | {s['duration_s']:.0f} | {s['distance_m'] / 1000:.2f} | "
                      f"{'on' if s['drift_on'] else 'off'} | {f(g['at_60s'], 0)} / {f(g['at_120s'], 0)} / "
                      f"{f(g['end'], 0)} | {f(e['at_60s'], 1)} / {f(e['at_120s'], 1)} / {f(e['end'], 1)} | "
                      f"{f(g['end_pct_distance'], 1)} / {f(e['end_pct_distance'], 2)} |")
            tex.append(f"{s['label'].replace('_', ' ')} & {s['duration_s']:.0f} & {s['distance_m'] / 1000:.2f} & "
                       f"{f(g['at_60s'], 0)} / {f(g['at_120s'], 0)} / {f(g['end'], 0)} & "
                       f"{f(e['at_60s'], 1)} / {f(e['at_120s'], 1)} / {f(e['end'], 1)} & "
                       f"{f(g['end_pct_distance'], 1)} / {f(e['end_pct_distance'], 2)} \\\\")
        tex += [r'\bottomrule\end{tabular}\end{table}', '']
    bench = m.get('bench', [])
    if bench:
        md += ['', '## Vision bench (Monte Carlo, Section 5.4.7)', '',
               '| configuration | samples | heights [m] | roll mean / std / max | pitch mean / std / max | '
               'inliers | residual [px] | time mean / p95 [ms] |', '|' + '---|' * 8]
        tex += [r'\begin{table}[htb]\centering\small',
                r'\caption{Monte Carlo test of the stereo attitude (static rig, random pose, heights '
                r'10--120\,m). Errors in degrees.}\label{tab:bench}',
                r'\begin{tabular}{lcccccc}\toprule',
                r'Configuration & Samples & Roll mean / std & Pitch mean / std & Inliers & Residual [px] & '
                r'Time [ms] \\ \midrule']
        for b in bench:
            md.append(f"| {b['tag']} | {b['n']} | {b['alt_min']:.0f}-{b['alt_max']:.0f} | "
                      f"{f(b['roll']['mean'])} / {f(b['roll']['std'])} / {f(b['roll']['max'])} | "
                      f"{f(b['pitch']['mean'])} / {f(b['pitch']['std'])} / {f(b['pitch']['max'])} | "
                      f"{f(b.get('inliers'), 0)} | {f(b.get('residual_px'))} | "
                      f"{f(b.get('ms_mean'), 1)} / {f(b.get('ms_p95'), 1)} |")
            tex.append(f"{pretty(b['tag'])} & {b['n']} & {f(b['roll']['mean'])} / {f(b['roll']['std'])} & "
                       f"{f(b['pitch']['mean'])} / {f(b['pitch']['std'])} & {f(b.get('inliers'), 0)} & "
                       f"{f(b.get('residual_px'))} & {f(b.get('ms_mean'), 1)} \\\\")
        tex += [r'\bottomrule\end{tabular}\end{table}', '']
        md += ['', '| configuration | height [m] | n | roll RMSE | pitch RMSE | time [ms] |', '|---|---|---|---|---|---|']
        for b in bench:
            md += [f"| {b['tag']} | {a['alt']:.0f} | {a['n']} | {f(a['roll_rmse'])} | {f(a['pitch_rmse'])} | "
                   f"{f(a['ms'], 1)} |" for a in b['by_altitude']]
    for key, title in [('outage', 'Camera outage (phase E)'), ('tracking', 'Attitude flight: true - setpoint '
                                                                       '(phase D, steady parts)'),
                       ('bias_convergence', 'Gyro bias convergence after the drift switch-on')]:
        if m.get(key):
            md += ['', f'## {title}', '', '```', json.dumps(m[key], indent=1), '```']
    if m.get('by_height'):
        md += ['', '## Error vs flight height', '', '| height [m] | n | vision roll std | vision pitch std | '
               'EKF roll RMSE | EKF roll sigma |', '|---|---|---|---|---|---|']
        md += [f"| {h['height_m']:.0f} | {h['n']} | {f(h['vis_roll_std'])} | {f(h['vis_pitch_std'])} | "
               f"{f(h['ekf_roll_rmse'])} | {f(h['ekf_roll_sigma'])} |" for h in m['by_height']]
    req = m.get('requirements', [])
    if req:
        md += ['', '## Technical requirements (report Section 4.3.2): measured values', '',
               '| # | requirement | measured | suggested value for XX |', '|---|---|---|---|']
        md += [f"| {r[0]} | {r[1]} | {r[2]} | {r[3]} |" for r in req]
        tex += [r'\begin{table}[htb]\centering\scriptsize',
                r'\caption{Technical requirements (Section 4.3.2) and the values measured in the simulation.}',
                r'\label{tab:requirements}', r'\begin{tabular}{clp{5.2cm}p{3.2cm}}\toprule',
                r'\# & Requirement & Measured & Suggested value \\ \midrule']
        tex += [f'{r[0]} & {r[1]} & {r[2]} & {r[3]} \\\\'.replace('%', r'\%').replace('±', r'$\pm$')
                .replace('°', r'$^\circ$').replace('<', '$<$') for r in req]
        tex += [r'\bottomrule\end{tabular}\end{table}', '']
    open(os.path.join(out, 'tables.md'), 'w', encoding='utf-8').write('\n'.join(md) + '\n')
    open(os.path.join(out, 'tables.tex'), 'w', encoding='utf-8').write('\n'.join(tex) + '\n')
    write_table_files(tex, out)


def write_table_files(tex, out):
    """Each table also as tables/<label>.tex, to \\input it where the text needs it."""
    os.makedirs(os.path.join(out, 'tables'), exist_ok=True)
    for block in '\n'.join(tex).split(r'\begin{table}')[1:]:
        label = re.search(r'\\label\{tab:([\w-]+)\}', block)
        if label:
            with open(os.path.join(out, 'tables', label.group(1) + '.tex'), 'w', encoding='utf-8') as f:
                f.write(r'\begin{table}' + block.strip() + '\n')


def requirements(m):
    """Map the measurements onto the technical requirements of the report (4.3.2)."""
    ph = {p['phase']: p for p in m.get('phases', [])}
    allp = m.get('phases', [])
    drift = [p for p in allp if p['drift_on']]
    bench = {b['tag']: b for b in m.get('bench', [])}
    orb = next((b for t, b in bench.items() if t.startswith('orb') and t.endswith('noise0.0')), None)
    rows = []
    if drift:
        rate = np.mean([abs(p['gyro_roll_drift_deg']) / p['duration_s'] * 60 for p in drift])
        rows.append(('1, 2', 'IMU-only roll accuracy / drift', f"gyro only: {rate:.1f}°/min with the injected "
                     f"bias (0.57°/s on p); unbounded", 'drift rate of the real IMU (datasheet), °/h'))
    if orb:
        ok = []                  # bins from the lowest up, until the first one above 0.5 deg
        for a in sorted(orb['by_altitude'], key=lambda a: a['alt']):
            if a['roll_rmse'] >= 0.5:
                break
            ok.append(a)
        rows.append(('3', 'Visual roll accuracy', f"bench (ORB, 10-120 m): std {orb['roll']['std']:.2f}°, "
                     f"bias {orb['roll']['mean']:+.2f}°; in flight: "
                     f"{np.mean([p['vis_roll']['rmse'] for p in allp]):.2f}° RMSE", '0.5°'))
        rows.append(('11', 'Altitude range', f"roll RMSE < 0.5° up to {max(a['alt'] for a in ok) + 5:.0f} m "
                     f"(0.7 m baseline)" if ok else 'see bench table', f"10-{max(a['alt'] for a in ok) + 5:.0f} m"
                     if ok else '--'))
        rows.append(('12', 'Processing time', f"{orb.get('ms_mean', math.nan):.1f} ms mean, "
                     f"{orb.get('ms_p95', math.nan):.1f} ms p95 per stereo pair (640x480) vs 66.7 ms "
                     f"between frames", '< 66.7 ms (15 Hz)'))
        rows.append(('5', 'Feature accuracy [px]', f"disparity residual of the RANSAC inliers "
                     f"{orb.get('residual_px', math.nan):.2f} px", '0.5 px'))
    if allp:
        rr = [p['ekf_roll']['rmse'] for p in allp]
        rm = [p['ekf_roll']['max'] for p in allp]
        rows.append(('4, 6', 'Fused (EKF) roll accuracy', f"RMSE {min(rr):.2f}-{max(rr):.2f}° per phase, "
                     f"max {max(rm):.2f}°, with drift on and off", f"{max(1.0, round(2 * max(rr), 1))}° RMSE"))
        rates = [p['vision_rate_hz'] for p in allp if p['vision_rate_hz'] > 1]
        rows.append(('9', 'Vision update rate', f"{np.mean(rates):.1f} Hz (cameras 15 Hz)", '10 Hz'))
        rej = [p.get('nis_vision_rejected', math.nan) for p in allp]
        rows.append(('13', 'Reject invalid measurements', f"NIS gate at 99 % (chi-square, 2 dof: 9.21): "
                     f"{100 * np.nanmean(rej):.1f} % of the frames rejected", '99 %'))
        rows.append(('14', 'Output for flight control', 'EKF prediction 250 Hz (every gyro sample), published '
                     'at 50 Hz', '50 Hz'))
    if m.get('outage'):
        o = m['outage']
        rows.append(('15', 'Robustness: feature loss', f"{o['outage_s']:.0f} s camera outage: EKF roll error "
                     f"max {o['ekf_roll_max_deg']:.2f}° (gyro only up to {o['gyro_roll_max_change_deg']:.0f}°)",
                     'max error after 30 s outage'))
    noisy = next((b for t, b in bench.items() if 'noise' in t and not t.endswith('noise0.0')), None)
    if noisy:
        rows.append(('15', 'Robustness: image noise', f"{pretty(noisy['tag'])}: roll std {noisy['roll']['std']:.2f}°",
                     '--'))
    return rows


# ======================================================================= experiments
MAP_NAMES = {'aau': 'AAU east campus (DK)', 'pokrovsk': 'Pokrovsk (UA)', 'teuge': 'Teuge (NL)',
             'stereo_field': 'stereo field'}


def summary(root):
    """Compare the experiment runs in root/<world>_<height>m/ (./run.sh experiment):
    the pattern phase P of each run's newest evaluation."""
    if not os.path.isabs(root) and not os.path.isdir(root):      # relative to Simulation/
        root = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', root)
    rows = []
    for meta_path in sorted(glob.glob(os.path.join(root, '*', 'experiment.json'))):
        run_dir = os.path.dirname(meta_path)
        meta = json.load(open(meta_path))
        evals = sorted(glob.glob(os.path.join(run_dir, 'eval_*', 'metrics.json')))
        if not meta.get('completed') or not evals:
            print(f'  {os.path.basename(run_dir)}: not completed or not evaluated, skipped')
            continue
        m = json.load(open(evals[-1]))
        p = next((p for p in m.get('phases', []) if p['phase'] == 'P'), None)
        if p is None:
            print(f'  {os.path.basename(run_dir)}: no pattern phase in {evals[-1]}, skipped')
            continue
        dr = next((s for s in m.get('dead_reckoning', []) if s['label'].startswith('phase P')), None)
        rows.append({'run': os.path.basename(run_dir), 'world': meta['world'], 'altitude_m': meta['altitude_m'],
                     'speed': meta.get('achieved_speed', math.nan),
                     'distance_km': meta.get('pattern_distance_km'), 'duration_s': p['duration_s'],
                     'height_m': p['height_m'], **{f'ekf_{a}': p[f'ekf_{a}'] for a in ANGLES},
                     'vis_roll': p['vis_roll'], 'vis_pitch': p['vis_pitch'],
                     'vision_rate_hz': p['vision_rate_hz'], 'nis_vision_mean': p.get('nis_vision_mean'),
                     'gyro_roll_end_deg': p['gyro_roll_end_deg'], 'gyro_pitch_end_deg': p['gyro_pitch_end_deg'],
                     'dr_gyro_end_m': dr['gyro']['end'] if dr else math.nan,
                     'dr_ekf_end_m': dr['ekf']['end'] if dr else math.nan})
    if not rows:
        raise SystemExit(f'no completed, evaluated experiments in {root}')
    rows.sort(key=lambda r: (r['world'], r['altitude_m']))

    md = ['# Experiment flights: pattern phase (survey after the climb, IMU drift on)', '',
          '| map | height [m] | distance [km] | EKF roll RMSE / max | EKF pitch RMSE / max | EKF yaw RMSE / max '
          '| vision roll / pitch RMSE | vision rate [Hz] | gyro only roll / pitch at end | '
          'dead reckoning end error gyro only / EKF [m] | sim speed (x real time) |', '|' + '---|' * 11]
    tex = [r'\begin{table}[htb]\centering\scriptsize',
           r'\caption{Attitude error in the experiment flights: survey pattern after the climb, IMU drift on, '
           r'per map and flight height (error = estimate $-$ truth; RMSE / maximum in degrees).}'
           r'\label{tab:experiments}',
           r'\begin{tabular}{lcccccccc}\toprule',
           r'Map & Height & Distance & Roll & Pitch & Yaw & Vision roll / pitch & Gyro only roll & '
           r'Dead reckoning \\',
           r' & [m] & [km] & EKF & EKF & EKF & RMSE & at end & gyro only / EKF [m] \\ \midrule']
    for r in rows:
        name = MAP_NAMES.get(r['world'], r['world'])
        md.append(f"| {name} | {r['altitude_m']:.0f} | {f(r['distance_km'], 1)} | "
                  f"{f(r['ekf_roll']['rmse'])} / {f(r['ekf_roll']['max'])} | "
                  f"{f(r['ekf_pitch']['rmse'])} / {f(r['ekf_pitch']['max'])} | "
                  f"{f(r['ekf_yaw']['rmse'])} / {f(r['ekf_yaw']['max'])} | "
                  f"{f(r['vis_roll']['rmse'])} / {f(r['vis_pitch']['rmse'])} | {f(r['vision_rate_hz'], 1)} | "
                  f"{f(r['gyro_roll_end_deg'], 1)} / {f(r['gyro_pitch_end_deg'], 1)} | "
                  f"{f(r['dr_gyro_end_m'], 0)} / {f(r['dr_ekf_end_m'], 0)} | {f(r['speed'], 2)} |")
        tex.append(f"{name} & {r['altitude_m']:.0f} & {f(r['distance_km'], 1)} & "
                   f"{f(r['ekf_roll']['rmse'])} / {f(r['ekf_roll']['max'])} & "
                   f"{f(r['ekf_pitch']['rmse'])} / {f(r['ekf_pitch']['max'])} & "
                   f"{f(r['ekf_yaw']['rmse'])} / {f(r['ekf_yaw']['max'])} & "
                   f"{f(r['vis_roll']['rmse'])} / {f(r['vis_pitch']['rmse'])} & {f(r['gyro_roll_end_deg'], 1)} & "
                   f"{f(r['dr_gyro_end_m'], 0)} / {f(r['dr_ekf_end_m'], 0)} \\\\")
    tex += [r'\bottomrule\end{tabular}\end{table}', '']

    fig, axes = plt.subplots(1, 3, figsize=(13, 3.8), sharex=True)
    for i, world in enumerate(sorted({r['world'] for r in rows})):
        rs = [r for r in rows if r['world'] == world]
        h = [r['altitude_m'] / 1000 for r in rs]
        col = f'C{i}'
        for ax, a in zip(axes, ANGLES):
            ax.plot(h, [r[f'ekf_{a}']['rmse'] for r in rs], 'o-', color=col,
                    label=f'EKF, {MAP_NAMES.get(world, world)}')
            if a != 'yaw':
                ax.plot(h, [r[f'vis_{a}']['rmse'] for r in rs], 's--', color=col, alpha=0.6,
                        label=f'stereo vision, {MAP_NAMES.get(world, world)}')
    for ax, a in zip(axes, ANGLES):
        ax.set_title(f'{a}')
        ax.set_xlabel('flight height [km]')
        ax.set_ylabel('RMSE [deg]')
        ax.set_ylim(bottom=0)
        ax.grid(alpha=0.3)
    axes[0].legend(fontsize=7)
    fig.tight_layout()
    save(fig, root, 'experiments_rmse')

    open(os.path.join(root, 'summary.md'), 'w', encoding='utf-8').write('\n'.join(md) + '\n')
    open(os.path.join(root, 'summary.tex'), 'w', encoding='utf-8').write('\n'.join(tex) + '\n')
    json.dump(rows, open(os.path.join(root, 'summary.json'), 'w'), indent=1, default=float)
    print('\n'.join(md))
    print(f'written to {root}: summary.md, summary.tex, summary.json, experiments_rmse.pdf/png')


# ============================================================================== main
def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--summary', metavar='DIR', help='compare the experiment runs in DIR and exit')
    parser.add_argument('--run', default=newest('run_*.csv'))
    parser.add_argument('--nav', help='default: the nav log of the same start')
    parser.add_argument('--phases', help='default: the newest phases log')
    parser.add_argument('--bench', nargs='*', help='default: the newest bench log of each configuration')
    parser.add_argument('--out', default=os.path.join(LOG_DIR, time.strftime('eval_%Y%m%d_%H%M%S')))
    args = parser.parse_args()
    if hasattr(sys.stdout, 'reconfigure'):                 # Windows consoles: deg signs etc.
        sys.stdout.reconfigure(encoding='utf-8', errors='replace')
    if args.summary:
        summary(args.summary)
        return
    os.makedirs(args.out, exist_ok=True)
    m = {}

    if args.run:
        print(f'run: {args.run}')
        nav_path = args.nav or closest('nav_*.csv', args.run)
        phases_path = args.phases or newest('phases_*.csv')
        df, phases = load_run(args.run, phases_path)
        m['files'] = {'run': args.run, 'nav': nav_path, 'phases': phases_path}
        m['phases'] = phase_metrics(df, phases)
        m['bias_convergence'] = bias_convergence(df)
        m['outage'] = outage_metrics(df, phases)
        m['tracking'] = None
        m['by_height'] = height_metrics(df)
        fig_overview(df, phases, args.out)
        fig_errors(df, phases, args.out)
        fig_biases(df, phases, args.out)
        fig_nis(df, args.out)
        fig_outage(df, m['outage'], args.out)
        if nav_path:
            print(f'nav: {nav_path}')
            nav = pd.read_csv(nav_path)
            nav = nav[(nav.t >= df.stamp.min() - 60) & (nav.t <= df.stamp.max() + 60)]
            segs = nav_segments(nav)
            for seg, _, _ in segs:
                seg['label'] = phase_at(phases, seg['t0'])
            m['dead_reckoning'] = [s for s, _, _ in segs]
            fig_topviews(segs, phases, args.out)
            # the attitude flight starts at the track restart inside phase D
            d = phases[phases.phase == 'D']
            starts = [s['t0'] for s in m['dead_reckoning']
                      if len(d) and d.t_start.iloc[0] <= s['t0'] < d.t_end.iloc[0]]
            m['tracking'] = tracking_metrics(df, starts[-1] if starts else None)
            fig_attitude_flight(df, args.out, starts[-1] if starts else None)

    bench_paths = args.bench
    if bench_paths is None:     # newest file of each configuration
        latest = {}
        for p in sorted(glob.glob(os.path.join(LOG_DIR, 'bench_*.csv')), key=os.path.getmtime):
            latest[os.path.basename(p)[len('bench_YYYYmmdd_HHMMSS'):]] = p
        bench_paths = list(latest.values())
    if bench_paths:
        print(f'bench: {len(bench_paths)} files')
        m['bench'], frames = load_bench(bench_paths)
        fig_bench(m['bench'], frames, args.out)

    m['requirements'] = requirements(m)
    json.dump(m, open(os.path.join(args.out, 'metrics.json'), 'w'), indent=1, default=float)
    write_tables(m, args.out)
    print(open(os.path.join(args.out, 'tables.md'), encoding='utf-8').read())
    print(f'written to {args.out}')


if __name__ == '__main__':
    main()
