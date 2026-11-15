#!/usr/bin/env python3
"""Offline evaluation of the attitude EKF: no ROS, no Gazebo, a few minutes.

Synthetic flights with the Gazebo sensor noise (model.sdf) go through the same
EKF code as the simulation (stereo_attitude/attitude_ekf.py):

  1. Observability (Robot Mobility lecture 4): rank of the observability matrix
     [H; HA; ...; HA^(n-1)] of the linearised model in straight-and-level flight,
     and of the stacked time-varying matrix [H_0; H_1 Phi_1; ...] along a straight
     leg and a turn. Report filter (5 states, vision) and our filter (9 states,
     vision + magnetometer).
  2. Monte Carlo consistency: NEES of the attitude (3 dof) and NIS of the vision
     update (2 dof) over many noise realisations, against their chi^2 bounds.
  3. Sensitivity: roll RMSE vs vision noise, vision rate and gyro bias; error
     growth during a camera outage.
  4. Gyro only vs EKF: attitude error growth with an uncorrected gyro bias.

    python3 offline_eval.py                      # -> Simulation/logs/offline_eval/
    python3 offline_eval.py --runs 50 --out DIR
Writes figures (PDF + PNG), tables (LaTeX + Markdown) and results.json.
"""
import argparse
import json
import math
import os
import re
import sys

import numpy as np

SIM = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(SIM, 'ros2_ws', 'src', 'stereo_attitude'))
from stereo_attitude.attitude_ekf import (AttitudeEKF, N, VisionDelay, euler_rates,  # noqa: E402
                                          kinematics_jacobians, mag_model)
from stereo_attitude.frames import euler_to_rotmat, wrap_angle  # noqa: E402

import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

DEG = math.degrees
RAD = math.radians
# Sensors as in models/rc_cessna_stereo/model.sdf and config/params.yaml
DT = 1 / 250                                   # IMU rate
SIGMA_GYRO = 3.394e-4                          # gyro white noise per sample [rad/s]
SIGMA_GYRO_BIAS_DYN = 3.8785e-5                # gz dynamic bias (1st order, 1000 s) [rad/s]
SIGMA_MAG = 0.3                                # [uT]
M_NED = np.array([21.6, 1.0, 42.9])            # Earth field in the sim [uT]
HARD_IRON = np.array([4.0, -3.0, 5.0])
MOTOR_OFFSET = np.array([0.5, 2.0, -5.0])
V = 15.0                                       # airspeed of the 1 m plane [m/s]
G = 9.81
ANGLES3 = ['roll', 'pitch', 'yaw']
STATES = ['roll', 'pitch', 'yaw', 'b_p', 'b_q', 'b_r', 'b_mx', 'b_my', 'b_mz']
COLOURS = {'truth': 'k', 'ekf': 'tab:blue', 'gyro': 'tab:orange', 'vision': 'tab:green'}


# ------------------------------------------------------------------ flights
def smooth(t, t0, t1):
    s = np.clip((t - t0) / (t1 - t0), 0, 1)
    return s * s * (3 - 2 * s)


def flight(T, dt=DT, legs=((0, 0), (25, 15), (85, 0), (115, -20), (170, 0), (200, 25), (260, 0)),
           climb=((0, 20, 8.0),)):
    """Coordinated flight: bank angle steps at the given times [s, deg] (2 s
    transitions), pitch = climbs + 2 deg. Returns t, attitude (n x 3), body rates
    (n x 3) and throttle (n), consistent through the ZYX Euler kinematics."""
    t = np.arange(0, T, dt)
    phi = np.full_like(t, RAD(legs[0][1]))
    for (_, a0), (t1, a1) in zip(legs, legs[1:]):
        phi += RAD(a1 - a0) * smooth(t, t1, t1 + 2)
    theta = RAD(2.0) + sum(RAD(a) * (smooth(t, t0, t0 + 2) - smooth(t, t1, t1 + 2)) for t0, t1, a in climb)
    throttle = 0.65 + sum(0.35 * (smooth(t, t0, t0 + 1) - smooth(t, t1, t1 + 1)) for t0, t1, _ in climb)
    psi_dot = G * np.tan(phi) / V
    psi = RAD(30) + np.concatenate([[0], np.cumsum(psi_dot[:-1]) * dt])
    phi_dot, theta_dot = np.gradient(phi, dt), np.gradient(theta, dt)
    p = phi_dot - psi_dot * np.sin(theta)
    q = theta_dot * np.cos(phi) + psi_dot * np.sin(phi) * np.cos(theta)
    r = -theta_dot * np.sin(phi) + psi_dot * np.cos(phi) * np.cos(theta)
    return t, np.vstack([phi, theta, psi]).T, np.vstack([p, q, r]).T, throttle


def run(seed, T=240.0, bias_deg=(0.57, -0.46, 0.29), sigma_vis_deg=0.15, filter_sigma_vis_deg=None,
        vis_rate=15.0, outage=None, mag=True, legs=None, vis_delay=0.0, compensate=True):
    """One flight through the EKF. Returns a dict of time series."""
    rng = np.random.default_rng(seed)
    t, att, rates, throttle = flight(T, legs=legs) if legs else flight(T)
    bias = np.radians(bias_deg)
    sv = RAD(sigma_vis_deg)
    sfv = RAD(filter_sigma_vis_deg if filter_sigma_vis_deg is not None else sigma_vis_deg)
    ekf = AttitudeEKF(0.002, 0.0005, np.diag([sfv ** 2] * 2), M_NED, 0.5, 0.1)

    def b_m(k):
        return HARD_IRON + MOTOR_OFFSET * throttle[k] ** 2

    def mag_meas(k):
        return euler_to_rotmat(*att[k]).T @ M_NED + b_m(k) + rng.normal(0, SIGMA_MAG, 3)

    ekf.initialize(*(att[0, :2] + rng.normal(0, sv, 2)), mag_meas(0), np.zeros(3), 8.0)
    gyro_only = ekf.attitude.copy()
    every_vis = max(1, int(round(1 / (vis_rate * DT))))
    every_mag = int(round(0.1 / DT))
    dyn = np.zeros(3)
    n = len(t)
    out = {k: np.full((n, 3), np.nan) for k in ('ekf', 'gyro', 'std', 'bias')}
    out['nees'] = np.full(n, np.nan)
    nis = []
    rejects = 0
    lag = int(round(vis_delay / DT))           # image age when it reaches the EKF
    delay = VisionDelay()
    for k in range(1, n):
        dyn += -dyn * DT / 1000 + SIGMA_GYRO_BIAS_DYN * math.sqrt(2 * DT / 1000) * rng.normal(size=3)
        gyro = rates[k] + bias + dyn + rng.normal(0, SIGMA_GYRO, 3)
        ekf.predict(gyro, DT)
        delay.add(t[k], ekf.tilt_rates, DT)
        gyro_only += DT * np.array(euler_rates(*gyro_only[:2], *gyro))
        in_outage = outage is not None and outage[0] <= t[k] < outage[1]
        if k % every_vis == 0 and not in_outage and k > lag:
            y = att[k - lag, :2] + rng.normal(0, sv, 2)
            if compensate:
                y = delay.compensate(y, t[k - lag])
            ok, v = ekf.update_vision(y)
            nis.append(v)
            rejects = 0 if ok else rejects + 1
            if rejects >= 30:                 # as attitude_ekf_node: restart roll/pitch from vision
                ekf.reset_tilt(*y)
                rejects = 0
        if mag and k % every_mag == 0:
            ekf.update_mag(mag_meas(k))
        e = wrap_angle(ekf.attitude - att[k])
        out['ekf'][k] = e
        out['gyro'][k] = wrap_angle(gyro_only - att[k])
        out['std'][k] = ekf.attitude_std
        out['bias'][k] = ekf.bias - (bias + dyn)
        out['nees'][k] = e @ np.linalg.solve(ekf.P[:3, :3], e)
    out['t'], out['nis'], out['att'] = t, np.array(nis), att
    out['bias_jumps'] = ekf.bias_jumps
    return out


def rmse(e, mask):
    return float(np.sqrt(np.nanmean(e[mask] ** 2)))


# ------------------------------------------------------------- observability
def observability(results):
    """Rank tests of the linearised error model (Robot Mobility lecture 4)."""
    x0 = np.zeros(N)
    A0, _ = kinematics_jacobians(x0, np.zeros(3))
    H_vis = np.hstack([np.eye(2), np.zeros((2, N - 2))])
    _, H_mag = mag_model(np.r_[0, 0, RAD(30), np.zeros(6)], M_NED)

    def lti_rank(A, H):
        n = A.shape[0]
        O = np.vstack([H @ np.linalg.matrix_power(A, i) for i in range(n)])
        sv = np.linalg.svd(O, compute_uv=False)
        rank = int(np.sum(sv > 1e-9 * sv[0]))
        null = np.linalg.svd(O)[2][rank:]
        return rank, null

    rows = []
    # Report's filter (Section 5.4.4): x = [phi, theta, b_p, b_q, b_r]
    idx5 = [0, 1, 3, 4, 5]
    A5, H5 = A0[np.ix_(idx5, idx5)], np.hstack([np.eye(2), np.zeros((2, 3))])
    names5 = ['roll', 'pitch', 'b_p', 'b_q', 'b_r']
    for label, A, H, names in [('5-state (report), vision', A5, H5, names5),
                               ('9-state, vision', A0, H_vis, STATES),
                               ('9-state, vision + magnetometer', A0, np.vstack([H_vis, H_mag]), STATES)]:
        rank, null = lti_rank(A, H)
        unobs = sorted({names[i] for v in null for i in np.flatnonzero(np.abs(v) > 1e-6)})
        rows.append({'model': label, 'case': 'straight & level (LTI)', 'n': A.shape[0], 'rank': rank,
                     'unobservable': ', '.join(unobs) or '-'})

    # Time-varying: stacked observability matrix along 30 s of a straight leg / a turn
    def stacked(bank_deg, H_fn, idx):
        dt, T = 0.04, 30.0
        phi = RAD(bank_deg)
        psi_dot = G * math.tan(phi) / V
        rates = np.array([0.0, psi_dot * math.sin(phi), psi_dot * math.cos(phi)])
        x = np.r_[phi, RAD(2), RAD(30), np.zeros(6)]
        Phi = np.eye(N)
        blocks = []
        for k in range(int(T / dt)):
            if k % 12 == 0:                   # a measurement every 0.5 s
                blocks.append(H_fn(x) @ Phi)
            A, _ = kinematics_jacobians(x, rates)
            Phi = (np.eye(N) + dt * A) @ Phi
            x[2] = x[2] + dt * psi_dot
        O = np.vstack(blocks)[:, idx]
        # scale columns: 1 rad of attitude ~ 1 rad/s * 1 s of bias ~ 10 uT of b_m
        sv = np.linalg.svd(O / np.linalg.norm(O, axis=0).clip(1e-12), compute_uv=False)
        return int(np.sum(sv > 1e-6 * sv[0])), float(sv[-1] / sv[0])

    def H_vm(x):
        return np.vstack([H_vis, mag_model(x, M_NED)[1]])

    for label, H_fn, idx in [('5-state (report), vision', lambda x: H_vis, idx5),
                             ('9-state, vision + magnetometer', H_vm, list(range(N)))]:
        for case, bank in [('straight leg, 30 s', 0.0), ('15 deg turn, 30 s', 15.0)]:
            rank, cond = stacked(bank, H_fn, idx)
            rows.append({'model': label, 'case': case, 'n': len(idx), 'rank': rank,
                         'unobservable': f'sigma_min/sigma_max = {cond:.1e}'})
    results['observability'] = rows
    return rows


# --------------------------------------------------------------- Monte Carlo
def monte_carlo(runs, results, out):
    print(f'Monte Carlo: {runs} flights of 240 s ...')
    sims = [run(seed) for seed in range(runs)]
    t = sims[0]['t']
    after = t > 40                        # after the first turn (b_m, yaw observable)
    ekf = np.stack([s['ekf'] for s in sims])
    gyro = np.stack([s['gyro'] for s in sims])
    nees = np.stack([s['nees'] for s in sims])
    nis = np.concatenate([s['nis'] for s in sims])

    # chi^2 quantiles (Wilson-Hilferty, accurate for the large dof of the run average)
    def chi2_q(dof, z):
        return dof * (1 - 2 / (9 * dof) + z * math.sqrt(2 / (9 * dof))) ** 3

    lo, hi = chi2_q(3 * runs, -1.96) / runs, chi2_q(3 * runs, 1.96) / runs
    mean_nees = np.nanmean(nees, axis=0)
    inside = float(np.mean((mean_nees[after] > lo) & (mean_nees[after] < hi)))
    stats = {}
    for i, name in enumerate(['roll', 'pitch', 'yaw']):
        stats[name] = {'ekf_rmse_deg': DEG(rmse(ekf[:, :, i], np.broadcast_to(after, ekf[:, :, i].shape))),
                       'ekf_max_deg': DEG(float(np.nanmax(np.abs(ekf[:, after, i])))),
                       'gyro_only_final_deg': DEG(float(np.nanmean(np.abs(gyro[:, -1, i])))),
                       'within_3sigma': float(np.mean(np.abs(ekf[:, after, i])
                                                      < 3 * np.stack([s['std'] for s in sims])[:, after, i]))}
    bias_err = np.stack([s['bias'] for s in sims])
    results['monte_carlo'] = {
        'runs': runs, 'duration_s': float(t[-1]), 'gyro_bias_deg_s': [0.57, -0.46, 0.29],
        'sigma_vision_deg': 0.15, 'vision_rate_hz': 15, 'attitude': stats,
        'mean_nees': float(np.nanmean(mean_nees[after])), 'nees_bounds_95': [lo, hi],
        'nees_inside_bounds': inside, 'mean_nis_vision': float(np.mean(nis)),
        'nis_rejected_fraction': float(np.mean(nis > 9.21)),
        'bias_error_end_deg_s': [DEG(float(np.sqrt(np.mean(bias_err[:, -1, i] ** 2)))) for i in range(3)]}

    k = slice(None, None, 25)                  # plot at 10 Hz (light PDFs)
    std = np.stack([s['std'] for s in sims])
    fig, axes = plt.subplots(4, 1, figsize=(9, 10), sharex=True)
    for i, (name, ax) in enumerate(zip(['roll', 'pitch'], [axes[0], axes[0]])):
        for e in ekf[:6, k, i]:
            ax.plot(t[k], np.degrees(e), color=['tab:blue', 'tab:purple'][i], lw=0.5, alpha=0.6)
        ax.plot([], [], color=['tab:blue', 'tab:purple'][i], label=f'EKF {name} error (6 runs)')
    sd = np.degrees(np.nanmean(std[:, k, 0], axis=0))
    axes[0].fill_between(t[k], -3 * sd, 3 * sd, color='tab:blue', alpha=0.12, label=r'EKF roll $\pm3\sigma$')
    axes[0].set_ylim(-0.5, 0.5)
    axes[0].set_ylabel('roll, pitch error [deg]')
    for e in ekf[:6, k, 2]:
        axes[1].plot(t[k], np.degrees(e), color='tab:green', lw=0.5, alpha=0.6)
    sd = np.degrees(np.nanmean(std[:, k, 2], axis=0))
    axes[1].fill_between(t[k], -3 * sd, 3 * sd, color='tab:green', alpha=0.12, label=r'EKF yaw $\pm3\sigma$')
    axes[1].plot([], [], color='tab:green', label='EKF yaw error (6 runs)')
    axes[1].set_ylim(-6, 6)
    axes[1].set_ylabel('yaw error [deg]')
    for i, (name, col) in enumerate(zip(ANGLES3, ['tab:blue', 'tab:purple', 'tab:green'])):
        axes[2].semilogy(t[k], np.degrees(np.sqrt(np.nanmean(ekf[:, k, i] ** 2, axis=0))), color=col,
                         label=f'EKF {name}')
        axes[2].semilogy(t[k], np.degrees(np.sqrt(np.nanmean(gyro[:, k, i] ** 2, axis=0))), color=col,
                         ls='--', label=f'gyro only {name}')
    axes[2].set_ylabel('RMS error over runs [deg]')
    axes[2].set_ylim(1e-2, 300)
    axes[3].semilogy(t[k], mean_nees[k], color='tab:purple', label=f'mean NEES ({runs} runs)')
    axes[3].axhline(lo, color='k', ls='--', lw=1, label='95 % bounds')
    axes[3].axhline(hi, color='k', ls='--', lw=1)
    axes[3].axhline(3, color='0.5', lw=1, label='expected (3)')
    axes[3].set_ylabel('attitude NEES')
    axes[3].set_xlabel('time [s]')
    for ax in axes:
        ax.grid(alpha=0.3, which='both')
        ax.legend(loc='upper right', fontsize=7, ncol=2)
    fig.suptitle(f'Monte Carlo ({runs} runs): EKF vs gyro only, consistency')
    save(fig, out, 'mc_errors_nees')

    fig, ax = plt.subplots(figsize=(6, 3.5))
    ax.hist(nis[nis < 20], bins=80, density=True, color='tab:green', alpha=0.6, label='vision NIS')
    x = np.linspace(0, 20, 200)
    ax.plot(x, 0.5 * np.exp(-x / 2), 'k', label='$\\chi^2_2$ pdf')
    ax.axvline(9.21, color='tab:red', ls='--', label='99 % gate')
    ax.set_xlabel('NIS')
    ax.legend()
    ax.grid(alpha=0.3)
    save(fig, out, 'mc_nis_hist')


def sweeps(runs, results, out):
    def mean_rmse(kw, T=150.0, start=40.0):
        vals = []
        for seed in range(runs):
            s = run(seed + 1000, T=T, **kw)
            vals.append(rmse(s['ekf'][:, 0], s['t'] > start))
        return float(np.mean(vals)), float(np.std(vals))

    res = {}
    print('sweep: vision noise ...')
    res['vision_noise'] = [(sv, *map(DEG, mean_rmse({'sigma_vis_deg': sv}))) for sv in
                           [0.05, 0.1, 0.15, 0.3, 0.5, 1.0, 2.0]]
    print('sweep: vision rate ...')
    res['vision_rate'] = [(f, *map(DEG, mean_rmse({'vis_rate': f}))) for f in [0.5, 1, 2, 5, 10, 15]]
    print('sweep: gyro bias ...')
    bias_rows = []
    for b in [0.01, 0.1, 0.5, 1.0, 2.0]:
        rm, conv = [], []
        for seed in range(runs):
            sgn = np.random.default_rng(seed).choice([-1, 1], 3)
            s = run(seed + 2000, T=150.0, bias_deg=tuple(b * sgn))
            rm.append(rmse(s['ekf'][:, 0], s['t'] > 40))
            err = np.degrees(np.linalg.norm(s['bias'], axis=1))
            bad = np.flatnonzero(~(err < 0.1 * b * math.sqrt(3) + 0.05))
            conv.append(s['t'][bad[-1]] if len(bad) and bad[-1] < len(err) - 1 else np.nan)
        bias_rows.append((b, DEG(float(np.mean(rm))), float(np.nanmean(conv))))
    res['gyro_bias'] = bias_rows
    print('sweep: camera outage ...')
    out_rows = []
    for d in [5, 10, 30, 60, 120]:
        m_ekf, m_unc = [], []
        for seed in range(runs):
            s = run(seed + 3000, T=70 + d + 10, outage=(60.0, 60.0 + d))
            m = (s['t'] >= 60) & (s['t'] < 60 + d)
            m_ekf.append(DEG(float(np.nanmax(np.abs(s['ekf'][m, 0])))))
        m_unc = DEG(RAD(0.57) * d)          # roll drift of the uncorrected bias p over d
        out_rows.append((d, float(np.mean(m_ekf)), float(np.max(m_ekf)), m_unc))
    res['outage'] = out_rows
    results['sweeps'] = res

    fig, axes = plt.subplots(1, 3, figsize=(13, 3.6))
    a = np.array(res['vision_noise'])
    axes[0].errorbar(a[:, 0], a[:, 1], a[:, 2], marker='o', color=COLOURS['ekf'], label='EKF roll RMSE')
    axes[0].plot(a[:, 0], a[:, 0], 'k--', lw=1, label='vision noise (1 frame)')
    axes[0].set_xscale('log')
    axes[0].set_yscale('log')
    axes[0].set_xlabel('vision noise $\\sigma$ [deg]')
    axes[0].set_ylabel('roll RMSE [deg]')
    a = np.array(res['vision_rate'])
    axes[1].errorbar(a[:, 0], a[:, 1], a[:, 2], marker='o', color=COLOURS['ekf'])
    axes[1].set_xscale('log')
    axes[1].set_xlabel('vision rate [Hz]')
    axes[1].set_ylabel('roll RMSE [deg]')
    a = np.array(res['outage'], float)
    axes[2].plot(a[:, 0], a[:, 1], 'o-', color=COLOURS['ekf'], label='EKF (bias estimated), mean max')
    axes[2].plot(a[:, 0], a[:, 3], 's--', color=COLOURS['gyro'], label='uncorrected gyro bias')
    axes[2].set_xscale('log')
    axes[2].set_yscale('log')
    axes[2].set_xlabel('camera outage [s]')
    axes[2].set_ylabel('max roll error [deg]')
    for ax in axes:
        ax.grid(alpha=0.3, which='both')
        ax.legend(fontsize=8) if ax.get_legend_handles_labels()[0] else None
    fig.tight_layout()
    save(fig, out, 'sensitivity')


def latency(runs, results, out):
    """Vision delay with and without measurement extrapolation (VisionDelay)."""
    print('sweep: vision delay ...')
    legs = ((0, 0), (20, 30), (35, -30), (50, 30), (65, -30), (80, 30), (95, -30), (110, 0))  # rolling
    rows = []
    for d in [0.0, 0.03, 0.06, 0.1, 0.2]:
        row = [d * 1000]
        for comp in (False, True):
            rm, rej, mx = [], [], []
            for seed in range(runs):
                s = run(seed + 4000, T=130.0, legs=legs, vis_delay=d, compensate=comp)
                m = s['t'] > 15
                rm.append(rmse(s['ekf'][:, 0], m))
                mx.append(float(np.nanmax(np.abs(s['ekf'][m, 0]))))
                rej.append(float(np.mean(s['nis'] > 9.21)))
            row += [DEG(float(np.mean(rm))), DEG(float(np.mean(mx))), 100 * float(np.mean(rej))]
        rows.append(row)
    results['latency'] = rows
    a = np.array(rows)
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.5))
    for col, (label, ls) in zip((1, 4), (('without compensation', '--'), ('with compensation', '-'))):
        axes[0].plot(a[:, 0], a[:, col], 'o' + ls, label=label)
        axes[1].plot(a[:, 0], a[:, col + 2], 'o' + ls, label=label)
    axes[0].set_ylabel('roll RMSE [deg]')
    axes[1].set_ylabel('vision updates rejected [%]')
    for ax in axes:
        ax.set_xlabel('vision delay [ms]')
        ax.grid(alpha=0.3)
        ax.legend(fontsize=8)
    fig.suptitle(r'Vision delay in a rolling flight (bank reversals $\pm30^\circ$ every 15 s)')
    fig.tight_layout()
    save(fig, out, 'latency')


def save(fig, out, name):
    for ax in fig.axes:              # dense data as pixels in the PDF, axes and text stay vector
        for item in ax.lines + ax.collections:
            if not hasattr(item, 'get_xdata') or len(item.get_xdata()) > 3000:
                item.set_rasterized(True)
    for ext in ('pdf', 'png'):
        fig.savefig(os.path.join(out, f'{name}.{ext}'), dpi=150, bbox_inches='tight')
    plt.close(fig)


def tables(results, out):
    md, tex = [], []
    obs = results['observability']
    md += ['## Observability (rank of the observability matrix)', '',
           '| model | case | n | rank | unobservable |', '|---|---|---|---|---|']
    md += [f"| {r['model']} | {r['case']} | {r['n']} | {r['rank']} | {r['unobservable']} |" for r in obs]
    tex += [r'\begin{table}[htb]\centering\small',
            r'\caption{Observability of the linearised filter models: rank of the observability matrix.}',
            r'\label{tab:observability}', r'\begin{tabular}{llccl}\toprule',
            r'Model & Case & $n$ & rank & Unobservable / condition \\ \midrule']
    for r in obs:
        unobs = r['unobservable'].replace('_', r'\_')
        case = r['case'].replace('&', 'and')
        tex.append(f"{r['model']} & {case} & {r['n']} & {r['rank']} & {unobs} \\\\")
    tex += [r'\bottomrule\end{tabular}\end{table}', '']

    mc = results['monte_carlo']
    md += ['', f"## Monte Carlo ({mc['runs']} runs, {mc['duration_s']:.0f} s, gyro bias "
           f"{mc['gyro_bias_deg_s']} deg/s, vision {mc['sigma_vision_deg']} deg at {mc['vision_rate_hz']} Hz)", '',
           '| | EKF RMSE [deg] | EKF max [deg] | within 3 sigma | gyro only at the end [deg] |',
           '|---|---|---|---|---|']
    md += [f"| {k} | {v['ekf_rmse_deg']:.3f} | {v['ekf_max_deg']:.2f} | {100 * v['within_3sigma']:.1f} % | "
           f"{v['gyro_only_final_deg']:.1f} |" for k, v in mc['attitude'].items()]
    md += ['', f"mean NEES {mc['mean_nees']:.2f} (expected 3, 95 % bounds {mc['nees_bounds_95'][0]:.2f}-"
           f"{mc['nees_bounds_95'][1]:.2f}, inside {100 * mc['nees_inside_bounds']:.0f} % of the time); "
           f"mean vision NIS {mc['mean_nis_vision']:.2f} (expected 2), rejected "
           f"{100 * mc['nis_rejected_fraction']:.2f} %; gyro bias error at the end "
           f"{', '.join(f'{b:.3f}' for b in mc['bias_error_end_deg_s'])} deg/s (RMS over runs)"]
    tex += [r'\begin{table}[htb]\centering\small',
            rf"\caption{{Monte Carlo evaluation of the EKF ({mc['runs']} runs of {mc['duration_s']:.0f}\,s, "
            rf"gyro bias $({', '.join(f'{b:.2f}' for b in mc['gyro_bias_deg_s'])})^\circ$/s). "
            rf"Mean NEES {mc['mean_nees']:.2f} (expected 3), mean vision NIS {mc['mean_nis_vision']:.2f} "
            rf"(expected 2).}}", r'\label{tab:montecarlo}',
            r'\begin{tabular}{lcccc}\toprule',
            r'Angle & EKF RMSE [$^\circ$] & EKF max [$^\circ$] & within $3\sigma$ & gyro only, end [$^\circ$] \\ \midrule']
    tex += [f"{k} & {v['ekf_rmse_deg']:.3f} & {v['ekf_max_deg']:.2f} & {100 * v['within_3sigma']:.1f}\\,\\% & "
            f"{v['gyro_only_final_deg']:.1f} \\\\" for k, v in mc['attitude'].items()]
    tex += [r'\bottomrule\end{tabular}\end{table}', '']

    sw = results['sweeps']
    md += ['', '## Sensitivity (roll RMSE after 40 s, mean over runs)', '',
           '| vision noise [deg] | roll RMSE [deg] |', '|---|---|']
    md += [f'| {a:g} | {b:.3f} |' for a, b, _ in sw['vision_noise']]
    md += ['', '| vision rate [Hz] | roll RMSE [deg] |', '|---|---|']
    md += [f'| {a:g} | {b:.3f} |' for a, b, _ in sw['vision_rate']]
    md += ['', '| gyro bias [deg/s per axis] | roll RMSE [deg] | bias error < 10 % + 0.05 deg/s after [s] |',
           '|---|---|---|']
    md += [f'| {a:g} | {b:.3f} | {c:.1f} |' for a, b, c in sw['gyro_bias']]
    md += ['', '| camera outage [s] | EKF max roll error, mean / worst [deg] | uncorrected bias [deg] |',
           '|---|---|---|']
    md += [f'| {a:g} | {b:.2f} / {c:.2f} | {d:.1f} |' for a, b, c, d in sw['outage']]
    tex += [r'\begin{table}[htb]\centering\small',
            r'\caption{Sensitivity of the EKF roll estimate (Monte Carlo means).}', r'\label{tab:sensitivity}',
            r'\begin{tabular}{cc@{\hskip 2em}cc@{\hskip 2em}cc}\toprule',
            r'$\sigma_\mathrm{vis}$ [$^\circ$] & RMSE [$^\circ$] & rate [Hz] & RMSE [$^\circ$] & '
            r'outage [s] & max error [$^\circ$] \\ \midrule']
    rows = max(len(sw['vision_noise']), len(sw['vision_rate']), len(sw['outage']))
    for i in range(rows):
        cells = []
        for key, fmt in [('vision_noise', '{:g} & {:.3f}'), ('vision_rate', '{:g} & {:.3f}'),
                         ('outage', '{:g} & {:.2f}')]:
            cells.append(fmt.format(*sw[key][i][:2]) if i < len(sw[key]) else '&')
        tex.append(' & '.join(cells) + r' \\')
    tex += [r'\bottomrule\end{tabular}\end{table}', '']
    if results.get('latency'):
        md += ['', '## Vision delay (rolling flight, bank reversals +-30 deg every 15 s)', '',
               '| delay [ms] | without compensation: roll RMSE / max [deg], rejected | '
               'with compensation: roll RMSE / max [deg], rejected |', '|---|---|---|']
        md += [f'| {r[0]:.0f} | {r[1]:.3f} / {r[2]:.2f}, {r[3]:.1f} % | {r[4]:.3f} / {r[5]:.2f}, {r[6]:.1f} % |'
               for r in results['latency']]
        tex += [r'\begin{table}[htb]\centering\small',
                r'\caption{Vision delay with and without measurement extrapolation (Monte Carlo, rolling '
                r'flight with bank reversals of $\pm30^\circ$ every 15\,s).}', r'\label{tab:latency}',
                r'\begin{tabular}{ccccccc}\toprule',
                r' & \multicolumn{3}{c}{without compensation} & \multicolumn{3}{c}{with compensation} \\',
                r'Delay [ms] & RMSE [$^\circ$] & max [$^\circ$] & rejected & RMSE [$^\circ$] & max [$^\circ$] & '
                r'rejected \\ \midrule']
        tex += [f'{r[0]:.0f} & {r[1]:.3f} & {r[2]:.2f} & {r[3]:.1f}\\,\\% & {r[4]:.3f} & {r[5]:.2f} & '
                f'{r[6]:.1f}\\,\\% \\\\' for r in results['latency']]
        tex += [r'\bottomrule\end{tabular}\end{table}', '']
    open(os.path.join(out, 'tables.md'), 'w').write('\n'.join(md) + '\n')
    open(os.path.join(out, 'tables.tex'), 'w').write('\n'.join(tex) + '\n')
    os.makedirs(os.path.join(out, 'tables'), exist_ok=True)     # each table as tables/<label>.tex
    for block in '\n'.join(tex).split(r'\begin{table}')[1:]:
        label = re.search(r'\\label\{tab:([\w-]+)\}', block)
        if label:
            with open(os.path.join(out, 'tables', label.group(1) + '.tex'), 'w', encoding='utf-8') as f:
                f.write(r'\begin{table}' + block.strip() + '\n')
    print('\n'.join(md))


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--out', default=os.path.join(SIM, 'logs', 'offline_eval'))
    parser.add_argument('--runs', type=int, default=30, help='Monte Carlo runs')
    parser.add_argument('--sweep-runs', type=int, default=8, help='runs per sweep point')
    parser.add_argument('--only', default='obs,mc,sweeps,latency', help='parts to (re)run; the others are '
                        'kept from an earlier results.json')
    args = parser.parse_args()
    os.makedirs(args.out, exist_ok=True)
    path = os.path.join(args.out, 'results.json')
    results = json.load(open(path)) if os.path.exists(path) else {}
    parts = args.only.split(',')
    if 'obs' in parts:
        observability(results)
    if 'mc' in parts:
        monte_carlo(args.runs, results, args.out)
    if 'sweeps' in parts:
        sweeps(args.sweep_runs, results, args.out)
    if 'latency' in parts:
        latency(args.sweep_runs, results, args.out)
    json.dump(results, open(path, 'w'), indent=2)
    tables(results, args.out)
    print(f'\nwritten to {args.out}')


if __name__ == '__main__':
    main()
