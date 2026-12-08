#!/usr/bin/env python3
"""Figures and tables for the report and the paper from the simulation logs.

    python3 evaluate.py [--bench]                 newest run_/nav_/phases_ logs in STEREO_LOG_DIR
    python3 evaluate.py --dir logs/experiments/<time>/aau_1000m
    python3 evaluate.py --summary logs/experiments/<time>   compare the experiment runs

Writes <out>/report/*.pdf|png (one figure per requirement area), <out>/paper/*.pdf|png
(condensed, single-column), tables.md and metrics.json. Errors are estimate - truth [deg].
"""
import argparse
import glob
import json
import math
import os
import time

import numpy as np
import pandas as pd

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

LOG_DIR = os.environ.get('STEREO_LOG_DIR', os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'logs'))
TRUTH, EKF, GYRO, VISION = '#0b0b0b', '#2a78d6', '#eb6834', '#1baf7a'
GRID = '#e4e3df'
VISION_GATE = 9.21
CAMERA_RATE = 10.0          # [Hz], model.sdf
MAP_NAMES = {'aau': 'AAU (DK)', 'pokrovsk': 'Pokrovsk (UA)', 'teuge': 'Teuge (NL)', 'stereo_field': 'flat field'}


def style(paper=False):
    plt.rcdefaults()
    plt.rcParams.update({
        'font.size': 8 if paper else 10, 'axes.titlesize': 8 if paper else 10,
        'axes.labelsize': 8 if paper else 10, 'legend.fontsize': 7 if paper else 9,
        'xtick.labelsize': 7 if paper else 9, 'ytick.labelsize': 7 if paper else 9,
        'axes.spines.top': False, 'axes.spines.right': False, 'axes.grid': True,
        'grid.color': GRID, 'grid.linewidth': 0.6, 'lines.linewidth': 1.0 if paper else 1.2,
        'legend.frameon': False, 'savefig.dpi': 200, 'font.family': 'serif' if paper else 'sans-serif'})


def save(fig, folder, name):
    os.makedirs(folder, exist_ok=True)
    for ax in fig.axes:              # dense data as pixels, axes and text stay vector
        for item in ax.lines + ax.collections:
            if hasattr(item, 'get_xdata') and len(item.get_xdata()) > 3000:
                item.set_rasterized(True)
    for ext in ('pdf', 'png'):
        fig.savefig(os.path.join(folder, f'{name}.{ext}'), bbox_inches='tight')
    plt.close(fig)
    print(f'  {os.path.basename(folder)}/{name}')


def wrap_deg(a):
    return (np.asarray(a) + 180.0) % 360.0 - 180.0


def stats(e):
    e = np.asarray(e, float)
    e = e[np.isfinite(e)]
    if len(e) == 0:
        return {'rmse': math.nan, 'mean': math.nan, 'max': math.nan, 'n': 0}
    return {'rmse': float(np.sqrt(np.mean(e ** 2))), 'mean': float(e.mean()),
            'max': float(np.abs(e).max()), 'n': int(len(e))}


def rolling_rms(t, e, window):
    s = pd.Series(np.asarray(e, float) ** 2, index=pd.to_timedelta(t, unit='s'))
    return np.sqrt(s.rolling(f'{window}s', min_periods=1).mean().to_numpy())


def newest(folder, pattern):
    files = glob.glob(os.path.join(folder, pattern))
    return max(files, key=os.path.getmtime) if files else None


# ------------------------------------------------------------------- loading
def load_run(folder):
    """run_*.csv (monitor), nav_*.csv, phases_*.csv and experiment.json of one flight."""
    df = pd.read_csv(newest(folder, 'run_*.csv'))
    df = df[df.stamp.notna()].reset_index(drop=True)
    df['time'] = df.stamp - df.stamp.iloc[0]
    for a in ('roll', 'pitch', 'yaw'):
        df[f'e_ekf_{a}'] = wrap_deg(np.degrees(df[f'ekf_{a}'] - df[f'true_{a}']))
        df[f'e_gyro_{a}'] = wrap_deg(np.degrees(df[f'gyro_{a}'] - df[f'true_{a}']))
    for a in ('roll', 'pitch'):
        truth = df[f'vis_true_{a}'] if f'vis_true_{a}' in df else df[f'true_{a}']
        df[f'e_vis_{a}'] = wrap_deg(np.degrees(df[f'vis_{a}'] - truth))

    path = newest(folder, 'phases_*.csv')
    phases = pd.read_csv(path) if path and os.path.getsize(path) > 0 else pd.DataFrame()
    if not phases.empty:
        phases = phases[(phases.t_end > df.stamp.min()) & (phases.t_start < df.stamp.max())]
    if phases.empty:
        phases = pd.DataFrame([{'phase': 'all', 'name': 'whole run', 't_start': df.stamp.min(),
                                't_end': df.stamp.max()}])
    df['phase'] = ''
    for p in phases.itertuples():
        df.loc[(df.stamp >= p.t_start) & (df.stamp < p.t_end), 'phase'] = p.phase

    path = newest(folder, 'nav_*.csv')
    nav = pd.read_csv(path) if path else pd.DataFrame()
    nav = nav if len(nav) > 10 else None
    path = os.path.join(folder, 'experiment.json')
    meta = json.load(open(path)) if os.path.exists(path) else {}
    return df, phases, nav, meta


# ------------------------------------------------------------------- metrics
def phase_metrics(df, phases):
    rows = []
    for p in phases.itertuples():
        d = df[df.phase == p.phase]
        if len(d) < 10:
            continue
        dur = float(d.stamp.iloc[-1] - d.stamp.iloc[0])
        nis = d.nis_vision.dropna()
        m = {'phase': str(p.phase), 'name': p.name, 'duration_s': dur, 'height_m': float(d.true_height.mean()),
             'drift_on': bool(d.drift_on.mean() > 0.5), 'vision_rate_hz': float(d.vis_roll.notna().sum() / max(dur, 1e-6)),
             'nis_mean': float(nis.mean()) if len(nis) else math.nan,
             'nis_rejected': float((nis > VISION_GATE).mean()) if len(nis) else math.nan}
        for a in ('roll', 'pitch', 'yaw'):
            m[f'ekf_{a}'] = stats(d[f'e_ekf_{a}'])
            m[f'gyro_{a}'] = stats(d[f'e_gyro_{a}'])
        for a in ('roll', 'pitch'):
            m[f'vis_{a}'] = stats(d[f'e_vis_{a}'])
        m['gyro_bias_deg_s'] = np.degrees(d[['true_bp', 'true_bq', 'true_br']].abs().mean()).round(3).tolist()
        rows.append(m)
    return rows


def nav_segments(nav):
    """Dead reckoning per track restart: errors after 60 / 120 s and at the end."""
    segs = []
    if nav is None:
        return segs
    for reset, d in nav.groupby('reset'):
        if len(d) < 50:
            continue
        t = d.t.to_numpy() - d.t.iloc[0]
        seg = {'reset': int(reset), 'duration_s': float(t[-1]), 'distance_km': float(d.distance.iloc[-1] / 1000),
               'drift_on': bool(d.drift_on.mean() > 0.5)}
        for name in ('gyro', 'ekf'):
            e = d[f'err_{name}'].to_numpy()
            seg[name] = {'at_60s': float(np.interp(60, t, e)) if t[-1] >= 60 else math.nan,
                         'at_120s': float(np.interp(120, t, e)) if t[-1] >= 120 else math.nan,
                         'end': float(e[-1]), 'end_pct': float(100 * e[-1] / max(d.distance.iloc[-1], 1.0))}
        segs.append((seg, d))
    return segs


def height_bins(df, n=8):
    """Vision and EKF RMSE per height band (airborne, EKF running)."""
    d = df[df.true_height > 50]
    if d.empty:
        return []
    edges = np.linspace(d.true_height.min(), d.true_height.max() + 1e-6, n + 1)
    rows = []
    for lo, hi in zip(edges[:-1], edges[1:]):
        b = d[(d.true_height >= lo) & (d.true_height < hi)]
        v = b[b.vis_roll.notna()]
        if len(v) >= 20:
            rows.append({'height_m': float((lo + hi) / 2), 'n_vision': int(len(v)),
                         'vis_roll': stats(v.e_vis_roll)['rmse'], 'vis_pitch': stats(v.e_vis_pitch)['rmse'],
                         'ekf_roll': stats(b.e_ekf_roll)['rmse'], 'ekf_pitch': stats(b.e_ekf_pitch)['rmse']})
    return rows


def outage(df):
    """Longest vision gap in phase E (camera switched off)."""
    d = df[df.phase == 'E']
    t = d.stamp[d.vis_roll.notna()].to_numpy()
    if len(t) < 2:
        return None
    k = int(np.argmax(np.diff(t)))
    t0, t1 = t[k], t[k + 1]
    inside = df[(df.stamp > t0) & (df.stamp < t1)]
    g0 = df[df.stamp <= t0].e_gyro_roll.iloc[-1]
    return {'t0': float(t0), 't1': float(t1), 'duration_s': float(t1 - t0),
            'ekf_roll_max': float(inside.e_ekf_roll.abs().max()),
            'gyro_roll_change_max': float((inside.e_gyro_roll - g0).abs().max())}


def load_bench(folder):
    """Newest bench_*.csv per configuration (vision_bench_node)."""
    newest_per_tag = {}
    for path in sorted(glob.glob(os.path.join(folder, 'bench_*.csv')), key=os.path.getmtime):
        tag = os.path.basename(path)[len('bench_YYYYmmdd_HHMMSS_'):-4] or 'sift_noise0.0'
        newest_per_tag[tag] = path
    out = {}
    for tag, path in newest_per_tag.items():
        b = pd.read_csv(path)
        b[['err_roll', 'err_pitch']] = np.degrees(b[['err_roll', 'err_pitch']])
        out[tag] = b
    return out


def requirements(df, rows, segs, out_e, bench):
    """Measured values for the technical requirements (report 4.3.2)."""
    air = df[df.true_height > 50]
    drift = [r for r in rows if r['drift_on']]
    vis = air[air.vis_roll.notna()]
    dur = float(air.stamp.iloc[-1] - air.stamp.iloc[0]) if len(air) > 1 else math.nan
    nis = air.nis_vision.dropna()
    req = []
    if drift:
        bp = drift[-1]['gyro_bias_deg_s'][0]
        req.append(('1, 2', 'IMU-only roll', f"RMSE {max(r['gyro_roll']['rmse'] for r in drift):.1f} deg, max "
                    f"{max(r['gyro_roll']['max'] for r in drift):.1f} deg with an injected roll-rate bias of "
                    f"{bp:.2f} deg/s ({60 * bp:.0f} deg/min)"))
    req.append(('3', 'Visual roll', f"RMSE {stats(vis.e_vis_roll)['rmse']:.2f} deg in flight"))
    req.append(('4, 6', 'Fused (EKF) roll', f"RMSE {stats(air.e_ekf_roll)['rmse']:.2f} deg, max "
                f"{stats(air.e_ekf_roll)['max']:.2f} deg"))
    req.append(('5', 'Feature accuracy', f"disparity residual of the inliers {vis.vis_residual_px.median():.2f} px (median)"))
    req.append(('9', 'Vision update rate', f"{len(vis) / dur:.1f} Hz measured (camera {CAMERA_RATE:g} Hz), "
                f"fused at {len(nis) / dur:.1f} Hz"))
    req.append(('11', 'Altitude range', f"{air.true_height.min():.0f}-{air.true_height.max():.0f} m flown "
                "(error per height: report/error_vs_height)"))
    req.append(('12', 'Processing time', f"{vis.vis_ms.mean():.0f} ms mean, {vis.vis_ms.quantile(0.95):.0f} ms p95 "
                f"per stereo pair, {1000 / CAMERA_RATE:.0f} ms between frames"))
    req.append(('13', 'Reject invalid measurements', f"NIS gate 99 % (chi2, 2 dof): {100 * (nis > VISION_GATE).mean():.1f} % "
                "of the fused frames rejected"))
    req.append(('14', 'Output for flight control', f"EKF at 250 Hz, published at {len(air) / dur:.0f} Hz"))
    if out_e:
        req.append(('15', 'Feature loss', f"{out_e['duration_s']:.0f} s camera outage: EKF roll max "
                    f"{out_e['ekf_roll_max']:.2f} deg (gyro only {out_e['gyro_roll_change_max']:.1f} deg)"))
    for tag, b in bench.items():
        if 'noise' in tag and not tag.endswith('noise0.0'):
            req.append(('15', 'Image noise', f"{tag}: roll RMSE {stats(b.err_roll)['rmse']:.2f} deg (bench)"))
    return req


# ------------------------------------------------------------------- figures
def shade(ax, df, phases, label=True):
    if len(phases) < 2:
        return
    t0 = df.stamp.iloc[0]
    for i, p in enumerate(phases.itertuples()):
        if i % 2:
            ax.axvspan(p.t_start - t0, p.t_end - t0, color='#f2f1ed', lw=0, zorder=0)
        if label:
            ax.text((p.t_start + p.t_end) / 2 - t0, 1.0, str(p.phase), transform=ax.get_xaxis_transform(),
                    ha='center', va='bottom', fontsize=8, color='#52514e')


def fig_attitude(df, phases, folder):
    fig, axes = plt.subplots(2, 1, figsize=(10, 5.5), sharex=True)
    for ax, a in zip(axes, ('roll', 'pitch')):
        shade(ax, df, phases, label=ax is axes[0])
        v = df[df.vis_roll.notna()]
        ax.plot(v.time, np.degrees(v[f'vis_{a}']), '.', ms=2, color=VISION, label='vision')
        ax.plot(df.time, np.degrees(df[f'gyro_{a}']), color=GYRO, label='gyro only')
        ax.plot(df.time, np.degrees(df[f'true_{a}']), color=TRUTH, lw=1.6, label='truth')
        ax.plot(df.time, np.degrees(df[f'ekf_{a}']), color=EKF, ls='--', label='EKF')
        ax.set_ylabel(f'{a} [deg]')
    axes[0].legend(ncol=4, loc='upper right')
    axes[-1].set_xlabel('time [s]')
    save(fig, folder, 'attitude')


def fig_errors(df, phases, folder):
    fig, axes = plt.subplots(3, 1, figsize=(10, 7.5), sharex=True)
    for ax, a in zip(axes[:2], ('roll', 'pitch')):
        shade(ax, df, phases, label=ax is axes[0])
        sigma = 3 * np.degrees(df[f'std_{a}'])
        ax.fill_between(df.time, -sigma, sigma, color=EKF, alpha=0.15, lw=0, label='EKF $\\pm3\\sigma$')
        v = df[df.vis_roll.notna()]
        ax.plot(v.time, v[f'e_vis_{a}'], '.', ms=2, color=VISION, label='vision')
        ax.plot(df.time, df[f'e_ekf_{a}'], color=EKF, label='EKF')
        lim = max(2.0, 1.3 * np.nanpercentile(np.abs(v[f'e_vis_{a}']), 99))
        ax.set_ylim(-lim, lim)
        ax.set_ylabel(f'{a} error [deg]')
    axes[0].legend(ncol=3, loc='upper right')
    ax = axes[2]
    shade(ax, df, phases, label=False)
    for name, colour, label in (('gyro', GYRO, 'gyro only'), ('ekf', EKF, 'EKF')):
        ax.plot(df.time, rolling_rms(df.time, df[f'e_{name}_roll'], 10), color=colour, label=label)
    ax.set_yscale('log')
    ax.set_ylabel('roll error, 10 s RMS [deg]')
    ax.legend(loc='upper left')
    axes[-1].set_xlabel('time [s]')
    save(fig, folder, 'errors')


def fig_gyro_bias(df, phases, folder):
    fig, axes = plt.subplots(3, 1, figsize=(10, 6), sharex=True)
    for ax, c in zip(axes, 'pqr'):
        shade(ax, df, phases, label=ax is axes[0])
        ax.plot(df.time, np.degrees(df[f'true_b{c}']), color=TRUTH, lw=1.6, label='true')
        ax.plot(df.time, np.degrees(df[f'ekf_b{c}']), color=EKF, label='EKF')
        ax.set_ylabel(f'$b_{c}$ [deg/s]')
    axes[0].legend(ncol=2, loc='upper right')
    axes[-1].set_xlabel('time [s]')
    save(fig, folder, 'gyro_bias')


def fig_nis(df, folder):
    nis = df.nis_vision.dropna()
    if len(nis) < 10:
        return
    fig, ax = plt.subplots(figsize=(6, 3.5))
    hi = max(15.0, float(np.percentile(nis, 99)))
    ax.hist(nis.clip(upper=hi), bins=40, range=(0, hi), density=True, color=EKF, alpha=0.6, label='vision NIS')
    x = np.linspace(0, hi, 300)
    ax.plot(x, 0.5 * np.exp(-x / 2), color=TRUTH, label='$\\chi^2_2$ density')
    ax.axvline(VISION_GATE, color='#52514e', ls=':', label=f'99 % gate ({VISION_GATE})')
    ax.set_xlabel('NIS')
    ax.set_ylabel('density')
    ax.set_title(f'mean {nis.mean():.2f} (expected 2), {100 * (nis > VISION_GATE).mean():.1f} % rejected', loc='left')
    ax.legend()
    save(fig, folder, 'nis')


def fig_vision_quality(df, folder):
    v = df[df.vis_roll.notna()]
    if len(v) < 10:
        return
    fig, axes = plt.subplots(2, 2, figsize=(10, 6))
    axes[0, 0].plot(v.time, v.vis_inliers, '.', ms=2, color=VISION)
    axes[0, 0].set_ylabel('RANSAC inliers')
    axes[0, 1].plot(v.time, v.vis_residual_px, '.', ms=2, color=VISION)
    axes[0, 1].set_ylabel('disparity residual [px]')
    axes[1, 0].hist(v.vis_ms, bins=40, color=VISION, alpha=0.7)
    axes[1, 0].axvline(1000 / CAMERA_RATE, color='#52514e', ls=':', label=f'{CAMERA_RATE:g} Hz frame interval')
    axes[1, 0].set_xlabel('processing time per stereo pair [ms]')
    axes[1, 0].set_ylabel('frames')
    axes[1, 0].legend()
    rate = v.set_index(pd.to_timedelta(v.time, unit='s')).vis_roll.resample('10s').count() / 10.0
    axes[1, 1].step(rate.index.total_seconds(), rate.to_numpy(), where='post', color=VISION)
    axes[1, 1].axhline(CAMERA_RATE, color='#52514e', ls=':', label='camera rate')
    axes[1, 1].set_ylabel('vision rate [Hz]')
    axes[1, 1].set_ylim(bottom=0)
    axes[1, 1].legend()
    for ax in (axes[0, 0], axes[0, 1], axes[1, 1]):
        ax.set_xlabel('time [s]')
    fig.tight_layout()
    save(fig, folder, 'vision_quality')


def fig_error_vs_height(bins, folder):
    if len(bins) < 2:
        return
    b = pd.DataFrame(bins)
    fig, ax = plt.subplots(figsize=(6, 3.5))
    ax.plot(b.height_m, b.vis_roll, 'o-', color=VISION, label='vision roll')
    ax.plot(b.height_m, b.vis_pitch, 's--', color=VISION, label='vision pitch')
    ax.plot(b.height_m, b.ekf_roll, 'o-', color=EKF, label='EKF roll')
    ax.plot(b.height_m, b.ekf_pitch, 's--', color=EKF, label='EKF pitch')
    ax.set_xlabel('height above take-off [m]')
    ax.set_ylabel('RMSE [deg]')
    ax.set_ylim(bottom=0)
    ax.legend(ncol=2)
    save(fig, folder, 'error_vs_height')


def fig_dead_reckoning(segs, folder):
    segs = [s for s in segs if s[0]['drift_on']] or segs
    if not segs:
        return
    seg, d = max(segs, key=lambda s: s[0]['distance_km'])
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.5), gridspec_kw={'width_ratios': [1, 1.3]})
    ax1.plot(d.true_e / 1000, d.true_n / 1000, color=TRUTH, lw=1.6, label='true path')
    ax1.plot(d.gyro_e / 1000, d.gyro_n / 1000, color=GYRO, label='gyro only')
    ax1.plot(d.ekf_e / 1000, d.ekf_n / 1000, color=EKF, ls='--', label='EKF')
    ax1.plot(d.true_e.iloc[0] / 1000, d.true_n.iloc[0] / 1000, 'o', color=TRUTH, ms=6, mfc='white')
    ax1.set_aspect('equal', 'datalim')
    ax1.set_xlabel('east [km]')
    ax1.set_ylabel('north [km]')
    ax1.legend(loc='best')
    km = d.distance / 1000
    ax2.plot(km, d.err_gyro, color=GYRO, label='gyro only')
    ax2.plot(km, d.err_ekf, color=EKF, label='EKF')
    ax2.set_xlabel('distance flown [km]')
    ax2.set_ylabel('horizontal position error [m]')
    ax2.legend()
    fig.tight_layout()
    save(fig, folder, 'dead_reckoning')


def fig_outage(df, out_e, folder):
    if not out_e:
        return
    d = df[(df.stamp > out_e['t0'] - 30) & (df.stamp < out_e['t1'] + 30)]
    t = d.stamp - out_e['t0']
    g0 = df[df.stamp <= out_e['t0']].e_gyro_roll.iloc[-1]
    fig, ax = plt.subplots(figsize=(7, 3.5))
    ax.axvspan(0, out_e['duration_s'], color='#f2f1ed', lw=0, label='camera off')
    ax.plot(t, d.e_gyro_roll - g0, color=GYRO, label='gyro only (from the outage start)')
    ax.plot(t, d.e_ekf_roll, color=EKF, label='EKF')
    ax.fill_between(t, -3 * np.degrees(d.std_roll), 3 * np.degrees(d.std_roll), color=EKF, alpha=0.15, lw=0)
    ax.set_xlabel('time since the outage start [s]')
    ax.set_ylabel('roll error [deg]')
    ax.legend()
    save(fig, folder, 'outage')


def fig_bench(bench, folder):
    if not bench:
        return
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4))
    names = sorted(bench)
    for tag in names:
        b = bench[tag]
        edges = np.linspace(b.altitude.min(), b.altitude.max() + 1e-6, 9)
        mid = (edges[:-1] + edges[1:]) / 2
        rmse = [stats(b.err_roll[(b.altitude >= lo) & (b.altitude < hi)])['rmse'] for lo, hi in zip(edges[:-1], edges[1:])]
        ax1.plot(mid, rmse, 'o-', label=tag)
    ax1.set_xlabel('height [m]')
    ax1.set_ylabel('vision roll RMSE [deg]')
    ax1.legend()
    ax2.boxplot([bench[t].ms.dropna() for t in names], labels=names, showfliers=False)
    ax2.set_ylabel('processing time [ms]')
    fig.tight_layout()
    save(fig, folder, 'vision_bench')


def fig_paper_flight(df, folder):
    """Paper: rolling RMS of the roll and pitch error, gyro only vs vision vs EKF, log scale."""
    style(paper=True)
    fig, axes = plt.subplots(2, 1, figsize=(3.5, 3.4), sharex=True)
    air = df[df.true_height > 50]
    t = air.time - air.time.iloc[0]
    for ax, a in zip(axes, ('roll', 'pitch')):
        v = air[air.vis_roll.notna()]
        ax.plot(t, rolling_rms(t, air[f'e_gyro_{a}'], 10), color=GYRO, label='gyro only')
        ax.plot(v.time - air.time.iloc[0], rolling_rms(v.time, v[f'e_vis_{a}'], 10), color=VISION, label='vision')
        ax.plot(t, rolling_rms(t, air[f'e_ekf_{a}'], 10), color=EKF, label='EKF')
        ax.set_yscale('log')
        ax.set_ylabel(f'{a} error,\n10 s RMS [deg]')
    axes[0].legend(ncol=3, loc='lower center', bbox_to_anchor=(0.5, 1.0))
    axes[-1].set_xlabel('time [s]')
    fig.tight_layout(pad=0.3)
    save(fig, folder, 'flight_error')
    style()


# -------------------------------------------------------------------- tables
def fmt(x, d=2):
    return '--' if x is None or (isinstance(x, float) and not math.isfinite(x)) else f'{x:.{d}f}'


def write_tables(out, rows, segs, req, meta):
    md = ['# Results', '']
    if meta:
        md += [f"Map {MAP_NAMES.get(meta.get('world'), meta.get('world'))}, height {meta.get('altitude_m', 0):.0f} m, "
               f"{meta.get('plane_span_m', '')} m plane.", '']
    md += ['## Accuracy per phase (RMSE / max [deg])', '',
           '| phase | s | height [m] | drift | EKF roll | EKF pitch | EKF yaw | vision roll | vision pitch '
           '| gyro only roll | vision [Hz] | NIS mean, rejected |', '|' + '---|' * 12]
    for r in rows:
        md.append(f"| {r['phase']} {r['name']} | {r['duration_s']:.0f} | {r['height_m']:.0f} | "
                  f"{'on' if r['drift_on'] else 'off'} | "
                  + ' | '.join(f"{fmt(r[k]['rmse'])} / {fmt(r[k]['max'])}" for k in
                               ('ekf_roll', 'ekf_pitch', 'ekf_yaw', 'vis_roll', 'vis_pitch', 'gyro_roll'))
                  + f" | {r['vision_rate_hz']:.1f} | {fmt(r['nis_mean'])}, {100 * r['nis_rejected']:.0f} % |")
    if segs:
        md += ['', '## Dead reckoning: horizontal position error [m]', '',
               '| track | duration [s] | distance [km] | drift | gyro only 60 s / 120 s / end | EKF 60 s / 120 s / end '
               '| end, % of distance (gyro / EKF) |', '|' + '---|' * 7]
        for s, _ in segs:
            g, e = s['gyro'], s['ekf']
            md.append(f"| {s['reset']} | {s['duration_s']:.0f} | {s['distance_km']:.2f} | {'on' if s['drift_on'] else 'off'} | "
                      f"{fmt(g['at_60s'], 0)} / {fmt(g['at_120s'], 0)} / {fmt(g['end'], 0)} | "
                      f"{fmt(e['at_60s'], 0)} / {fmt(e['at_120s'], 0)} / {fmt(e['end'], 0)} | "
                      f"{g['end_pct']:.1f} / {e['end_pct']:.2f} |")
    md += ['', '## Technical requirements (report 4.3.2)', '', '| # | requirement | measured |', '|---|---|---|']
    md += [f'| {n} | {name} | {text} |' for n, name, text in req]
    open(os.path.join(out, 'tables.md'), 'w', encoding='utf-8').write('\n'.join(md) + '\n')
    return '\n'.join(md)


# ------------------------------------------------------------------ one run
def evaluate_run(folder, out, with_bench):
    df, phases, nav, meta = load_run(folder)
    rows = phase_metrics(df, phases)
    segs = nav_segments(nav)
    out_e = outage(df)
    bench = load_bench(folder) if with_bench else {}
    bins = height_bins(df)
    req = requirements(df, rows, segs, out_e, bench)

    report, paper = os.path.join(out, 'report'), os.path.join(out, 'paper')
    style()
    fig_attitude(df, phases, report)
    fig_errors(df, phases, report)
    fig_gyro_bias(df, phases, report)
    fig_nis(df, report)
    fig_vision_quality(df, report)
    fig_error_vs_height(bins, report)
    fig_dead_reckoning(segs, report)
    fig_outage(df, out_e, report)
    fig_bench(bench, report)
    fig_paper_flight(df, paper)

    metrics = {'meta': meta, 'phases': rows, 'dead_reckoning': [s for s, _ in segs], 'height_bins': bins,
               'outage': out_e, 'requirements': [{'id': n, 'name': name, 'measured': text} for n, name, text in req]}
    json.dump(metrics, open(os.path.join(out, 'metrics.json'), 'w'), indent=1, default=float)
    print(write_tables(out, rows, segs, req, meta))
    print(f'written to {out}')


# --------------------------------------------------------------- experiments
def run_summary(folder):
    """Pattern-phase numbers of one experiment run, from its logs."""
    df, phases, nav, meta = load_run(folder)
    d = df[df.phase == 'P'] if (df.phase == 'P').any() else df[df.true_height > 50]
    v = d[d.vis_roll.notna()]
    dur = float(d.stamp.iloc[-1] - d.stamp.iloc[0])
    segs = [s for s, _ in nav_segments(nav)]
    dr = max(segs, key=lambda s: s['distance_km']) if segs else None
    return {'world': meta.get('world', '?'), 'height_m': float(meta.get('altitude_m', d.true_height.mean())),
            'distance_km': meta.get('pattern_distance_km', math.nan),
            **{f'{k}_{a}': stats(d[f'e_{k}_{a}'])['rmse'] for k in ('ekf', 'gyro') for a in ('roll', 'pitch', 'yaw')},
            **{f'ekf_{a}_max': stats(d[f'e_ekf_{a}'])['max'] for a in ('roll', 'pitch')},
            **{f'vis_{a}': stats(v[f'e_vis_{a}'])['rmse'] for a in ('roll', 'pitch')},
            'vision_hz': len(v) / max(dur, 1e-6),
            'dr_gyro_end_m': dr['gyro']['end'] if dr else math.nan, 'dr_ekf_end_m': dr['ekf']['end'] if dr else math.nan,
            'dr_distance_km': dr['distance_km'] if dr else math.nan, 'speed': meta.get('achieved_speed', math.nan)}


def fig_experiments_yaw(s, root):
    """Yaw RMSE against height; no vision curve, since the plane fit only measures roll and pitch."""
    worlds = list(dict.fromkeys(s.world))
    markers = dict(zip(worlds, 'osD^'))
    style()
    fig, ax = plt.subplots(figsize=(5, 4))
    for w in worlds:
        g = s[s.world == w]
        for key, colour, label in (('gyro', GYRO, 'gyro only'), ('ekf', EKF, 'EKF')):
            ax.plot(g.height_m, g[f'{key}_yaw'], marker=markers[w], color=colour, ls='-' if w == worlds[0] else '--',
                    label=f'{label}, {MAP_NAMES.get(w, w)}')
    ax.set_yscale('log')
    ax.set_xlabel('flight height [m]')
    ax.set_ylabel('RMSE over the pattern [deg]')
    ax.set_title('yaw', loc='left')
    ax.legend(fontsize=8, loc='center left', bbox_to_anchor=(1.0, 0.5))
    save(fig, os.path.join(root, 'report'), 'experiments_rmse_yaw')


def fig_paper_rmse(s, root, axis):
    """Single-column RMSE of one axis against height (vision measures no yaw)."""
    worlds = list(dict.fromkeys(s.world))
    markers = dict(zip(worlds, 'osD^'))
    style(paper=True)
    fig, ax = plt.subplots(figsize=(3.5, 2.4))
    for w in worlds:
        g = s[s.world == w]
        for key, colour, label in (('gyro', GYRO, 'gyro only'), ('vis', VISION, 'vision'), ('ekf', EKF, 'EKF')):
            if f'{key}_{axis}' in g:
                ax.plot(g.height_m, g[f'{key}_{axis}'], marker=markers[w], ms=4, color=colour,
                        ls='-' if w == worlds[0] else '--', label=label if w == worlds[0] else None)
    for w in worlds:
        ax.plot([], [], marker=markers[w], color='#52514e', ls='-' if w == worlds[0] else '--', label=MAP_NAMES.get(w, w))
    ax.set_yscale('log')
    ax.set_xlabel('flight height [m]')
    ax.set_ylabel(f'{axis} RMSE [deg]')
    ax.legend(ncol=2, fontsize=6.5)
    fig.tight_layout(pad=0.3)
    save(fig, os.path.join(root, 'paper'), f'{axis}_rmse_vs_height')


def fig_paper_rmse_all(s, root):
    """Single column: roll, pitch and yaw above each other, same size and axes, one legend."""
    worlds = list(dict.fromkeys(s.world))
    markers = dict(zip(worlds, 'osD^'))
    style(paper=True)
    fig, axes = plt.subplots(3, 1, figsize=(3.5, 3.4), sharex=True, sharey=True)
    fig.subplots_adjust(left=0.125, right=0.985, top=0.85, bottom=0.1, hspace=0.27)
    for ax, axis in zip(axes, ('roll', 'pitch', 'yaw')):
        for w in worlds:
            g = s[s.world == w]
            for key, colour in (('gyro', GYRO), ('vis', VISION), ('ekf', EKF)):
                if f'{key}_{axis}' in g:
                    ax.plot(g.height_m / 1000, g[f'{key}_{axis}'], marker=markers[w], ms=3.5, color=colour,
                            ls='-' if w == worlds[0] else '--')
        ax.set_title(axis, loc='left', pad=2)
    axes[0].set_yscale('log')
    axes[0].set_ylim(0.3, 120)
    axes[0].set_yticks([1, 10, 100], ['1', '10', '100'])
    axes[-1].set_xticks([1, 2, 3])
    axes[-1].set_xlabel('flight height [km]', labelpad=2)
    fig.text(0.005, 0.48, 'RMSE [deg]', rotation=90, va='center', ha='left', fontsize=8)
    methods = [plt.Line2D([], [], color=c, lw=2, label=n)
               for c, n in ((GYRO, 'gyro only'), (VISION, 'vision'), (EKF, 'EKF'))]
    maps = [plt.Line2D([], [], color='#52514e', marker=markers[w], ms=3.5, ls='-' if w == worlds[0] else '--',
                       label=MAP_NAMES.get(w, w)) for w in worlds]
    for handles, y in ((methods, 1.0), (maps, 0.95)):
        fig.legend(handles=handles, loc='upper center', ncol=len(handles), fontsize=7, borderaxespad=0.0,
                   bbox_to_anchor=(0.555, y), columnspacing=1.6)
    save(fig, os.path.join(root, 'paper'), 'attitude_rmse_vs_height')


def fig_gyro_bias_all(folders, root):
    """Gyro bias of all experiment runs in one figure (all have the same injected bias: fixed seed)."""
    runs = []
    for folder in folders:
        df, _, _, meta = load_run(folder)
        df = df[df.phase.isin(['C', 'P'])].copy()
        phases = pd.read_csv(newest(folder, 'phases_*.csv'))
        df['minutes'] = (df.stamp - phases[phases.phase == 'G'].t_start.iloc[0]) / 60    # drift switched on
        runs.append((meta['world'], float(meta['altitude_m']), df.iloc[::25]))           # 2 Hz
    runs.sort(key=lambda r: r[:2])
    worlds = list(dict.fromkeys(r[0] for r in runs))
    heights = sorted({r[1] for r in runs})
    colours = dict(zip(heights, ('#eda100', '#2a78d6', '#e34948')))
    style(paper=True)
    fig, axes = plt.subplots(3, len(worlds), figsize=(7.16, 3.3), sharex=True, sharey='row', squeeze=False)
    for col, w in enumerate(worlds):
        for row, (c, lim) in enumerate(zip('pqr', ((-0.1, 0.5), (-0.6, 0.2), (-0.5, 0.4)))):
            ax = axes[row, col]
            for world, h, d in runs:
                if world == w:
                    ax.plot(d.minutes, np.degrees(d[f'ekf_b{c}']), color=colours[h], lw=0.8)
            longest = max((d for world, _, d in runs if world == w), key=lambda d: d.minutes.iloc[-1])
            ax.plot(longest.minutes, np.degrees(longest[f'true_b{c}']), color=TRUTH, lw=1.3)
            ax.set_ylim(*lim)
        axes[0, col].set_title(MAP_NAMES.get(w, w), loc='left', pad=2)
        axes[-1, col].set_xlabel('time since the drift was switched on [min]', labelpad=2)
        axes[-1, col].set_xlim(0, max(d.minutes.iloc[-1] for _, _, d in runs))
    for row, c in enumerate('pqr'):
        axes[row, 0].set_ylabel(f'$b_{c}$ [deg/s]')
    fig.align_ylabels(axes[:, 0])
    handles = [plt.Line2D([], [], color=TRUTH, lw=1.6, label='true (injected)')]
    handles += [plt.Line2D([], [], color=colours[h], lw=1.6, label=f'EKF, {h:.0f} m') for h in heights]
    fig.tight_layout(pad=0.3, h_pad=0.5, w_pad=0.8, rect=(0, 0, 1, 0.94))
    fig.legend(handles=handles, loc='upper center', ncol=len(handles), fontsize=7, borderaxespad=0.1)
    save(fig, os.path.join(root, 'report'), 'gyro_bias_all')


def fig_paper_gyro_bias(folders, root):
    """Single column: injected bias against the median and the range of the EKF estimates of all runs."""
    runs = []
    for folder in folders:
        df, _, _, _ = load_run(folder)
        df = df[df.phase.isin(['C', 'P'])]
        phases = pd.read_csv(newest(folder, 'phases_*.csv'))
        runs.append(((df.stamp - phases[phases.phase == 'G'].t_start.iloc[0]).to_numpy() / 60, df))
    grid = np.arange(max(t[0] for t, _ in runs), min(t[-1] for t, _ in runs), 1 / 60)    # all runs, 1 Hz
    style(paper=True)
    fig, axes = plt.subplots(3, 1, figsize=(3.5, 2.7), sharex=True)
    for ax, c, centre in zip(axes, 'pqr', (0.2, -0.2, 0.0)):
        est = np.degrees([np.interp(grid, t, d[f'ekf_b{c}']) for t, d in runs])
        true = np.degrees(np.interp(grid, runs[0][0], runs[0][1][f'true_b{c}']))
        ax.fill_between(grid, est.min(0), est.max(0), color=EKF, alpha=0.22, lw=0)
        ax.plot(grid, np.median(est, axis=0), color=EKF, lw=0.9)
        ax.plot(grid, true, color=TRUTH, lw=1.1)
        ax.set_ylim(centre - 0.5, centre + 0.5)
        ax.set_yticks([centre - 0.4, centre, centre + 0.4])
        ax.set_ylabel(f'$b_{c}$ [deg/s]', labelpad=2)
    axes[-1].set_xlim(0, grid[-1])
    axes[-1].set_xlabel('time since the drift was switched on [min]', labelpad=2)
    fig.align_ylabels(axes)
    handles = [plt.Line2D([], [], color=TRUTH, lw=1.4, label='true'),
               plt.Line2D([], [], color=EKF, lw=1.4, label='EKF, median'),
               plt.Rectangle((0, 0), 1, 1, color=EKF, alpha=0.22, lw=0, label=f'EKF, range of {len(runs)} flights')]
    fig.tight_layout(pad=0.3, h_pad=0.4, rect=(0, 0, 1, 0.93))
    fig.legend(handles=handles, loc='upper center', ncol=3, fontsize=7, borderaxespad=0.1, columnspacing=1.2,
               handlelength=1.5, bbox_to_anchor=(0.53, 1.0))
    save(fig, os.path.join(root, 'paper'), 'gyro_bias')


def summary(root):
    rows, done = [], []
    for folder in sorted(glob.glob(os.path.join(root, '*', ''))):
        meta_path = os.path.join(folder, 'experiment.json')
        if glob.glob(os.path.join(folder, 'run_*.csv')) and os.path.exists(meta_path):
            if not json.load(open(meta_path)).get('completed'):
                print(f'  skipped {folder}: not completed (see its experiment.log)')
                continue
            try:
                rows.append(run_summary(folder))
                done.append(folder)
            except Exception as e:  # noqa: BLE001  (an aborted run)
                print(f'  skipped {folder}: {e}')
    if not rows:
        raise SystemExit(f'no experiment runs in {root}')
    s = pd.DataFrame(rows).sort_values(['world', 'height_m'])
    md = ['# Experiment flights: pattern phase (drift on)', '',
          '| map | height [m] | EKF roll / pitch RMSE (max) | vision roll / pitch RMSE | gyro only roll / pitch RMSE '
          '| vision [Hz] | dead reckoning end, gyro only / EKF [m] (km flown) |', '|' + '---|' * 7]
    for r in s.itertuples():
        md.append(f'| {MAP_NAMES.get(r.world, r.world)} | {r.height_m:.0f} | {fmt(r.ekf_roll)} / {fmt(r.ekf_pitch)} '
                  f'({fmt(r.ekf_roll_max, 1)} / {fmt(r.ekf_pitch_max, 1)}) | {fmt(r.vis_roll)} / {fmt(r.vis_pitch)} | '
                  f'{fmt(r.gyro_roll, 1)} / {fmt(r.gyro_pitch, 1)} | {r.vision_hz:.1f} | '
                  f'{fmt(r.dr_gyro_end_m, 0)} / {fmt(r.dr_ekf_end_m, 0)} ({fmt(r.dr_distance_km, 1)}) |')
    open(os.path.join(root, 'summary.md'), 'w', encoding='utf-8').write('\n'.join(md) + '\n')
    s.to_json(os.path.join(root, 'summary.json'), orient='records', indent=1)
    print('\n'.join(md))

    worlds = list(dict.fromkeys(s.world))
    markers = dict(zip(worlds, 'osD^'))
    style()
    fig, axes = plt.subplots(1, 2, figsize=(10, 4), sharey=True)
    for ax, a in zip(axes, ('roll', 'pitch')):
        for w in worlds:
            g = s[s.world == w]
            for key, colour, label in (('gyro', GYRO, 'gyro only'), ('vis', VISION, 'vision'), ('ekf', EKF, 'EKF')):
                ax.plot(g.height_m, g[f'{key}_{a}'], marker=markers[w], color=colour, ls='-' if w == worlds[0] else '--',
                        label=f'{label}, {MAP_NAMES.get(w, w)}')
        ax.set_yscale('log')
        ax.set_xlabel('flight height [m]')
        ax.set_title(a, loc='left')
    axes[0].set_ylabel('RMSE over the pattern [deg]')
    axes[1].legend(fontsize=8, loc='center left', bbox_to_anchor=(1.0, 0.5))
    save(fig, os.path.join(root, 'report'), 'experiments_rmse')
    fig_experiments_yaw(s, root)

    for axis in ('roll', 'pitch', 'yaw'):
        fig_paper_rmse(s, root, axis)
    fig_paper_rmse_all(s, root)
    fig_gyro_bias_all(done, root)
    fig_paper_gyro_bias(done, root)
    print(f'written to {root}')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--dir', default=LOG_DIR, help='folder with the run_/nav_/phases_ logs')
    parser.add_argument('--summary', metavar='DIR', help='compare the experiment runs in DIR')
    parser.add_argument('--bench', action='store_true', help='also the vision bench logs in --dir')
    parser.add_argument('--out', help='default: <dir>/eval_<time>')
    args = parser.parse_args()
    if args.summary:
        summary(args.summary)
        return
    if not glob.glob(os.path.join(args.dir, 'run_*.csv')):
        raise SystemExit(f'no run_*.csv in {args.dir}')
    evaluate_run(args.dir, args.out or os.path.join(args.dir, time.strftime('eval_%Y%m%d_%H%M%S')), args.bench)


if __name__ == '__main__':
    main()
