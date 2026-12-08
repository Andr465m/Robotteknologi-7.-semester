#!/usr/bin/env python3
"""Illustrative figures of the methods in the simulated setup (report Section 6.2). No ROS or Gazebo.

    python3 sim_setup_figures.py --out <folder> [--only <name> ...]

  stereo_geometry   a rolled aircraft over flat ground and the disparity across the image (eq. 5.50)
  stereo_matching   matching along the rows of a rectified pair: row band, disparity range, ratio test
  disparity_plane   RANSAC + least-squares plane fit in (u, v, d) and roll/pitch from its normal
  terrain_slope     why sloping terrain under the footprint appears as an attitude error
  ekf_cycle         gyro prediction, 1 Hz vision updates and the gyro bias estimate (AttitudeEKF)
  delay_compensation  a delayed vision frame brought to the current time with the gyro
  error_injection   the injected gyro bias (imu_drift, seed 1) and magnetometer offset (mag_iron)
  terrain_worlds    the two evaluation maps with the camera footprint (map photos)

Synthetic inputs, but the plane fit, the EKF and the delay buffer are the flight code.
"""
import argparse
import math
import os
import sys

import cv2
import numpy as np

SIM = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(SIM, 'ros2_ws', 'src', 'stereo_attitude'))
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from stereo_attitude.attitude_ekf import AttitudeEKF, VisionDelay  # noqa: E402
from stereo_attitude.disparity_plane import fit_disparity_plane  # noqa: E402
from evaluate import EKF, GYRO, TRUTH, VISION, save, style  # noqa: E402

import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import FancyBboxPatch, Rectangle  # noqa: E402

ACCENT = '#eda100'           # fourth categorical slot
MUTED = '#52514e'
GROUND = '#ecebe7'
F, B, W, H = 2059.0, 4.608, 1920, 1080        # camera and baseline of the 4.8 m plane (full resolution)
HFOV = math.radians(50.0)
M_NED = np.array([16.5, 0.9, 47.6])           # Earth field of the AAU world [uT]


def normal(roll, pitch):
    """Ground normal in the body frame, eq. 5.48."""
    return np.array([-math.sin(pitch), math.sin(roll) * math.cos(pitch), math.cos(roll) * math.cos(pitch)])


# ----------------------------------------------------------------------------- stereo
def fig_stereo_geometry(out):
    style()
    phi, h, b2 = math.radians(15.0), 10.0, 2.3
    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(11, 4.2), gridspec_kw={'width_ratios': [1.25, 1]})
    ey = np.array([math.cos(phi), math.sin(phi)])            # body y in (right, down)
    ez = np.array([-math.sin(phi), math.cos(phi)])           # body z = optical axes
    c = np.array([0.0, -h])
    cams = {'L': c - b2 * ey, 'R': c + b2 * ey}
    up = lambda p: (p[0], -p[1])                             # noqa: E731  (right, down) -> plot
    ax.fill_between([-14, 14], -2.5, 0, color=GROUND, zorder=0)
    ax.axhline(0, color=MUTED, lw=1.0)
    ax.plot(*zip(up(cams['L']), up(cams['R'])), color=TRUTH, lw=3, solid_capstyle='round')
    ax.add_patch(plt.Circle(up(c), 0.45, color=TRUTH))
    for name, p in cams.items():
        ax.plot(*up(p), 's', color=EKF, ms=8, zorder=5)
        ax.annotate(name, up(p), xytext=(0, 9), textcoords='offset points', ha='center', color=MUTED)
        for k, a in enumerate((-HFOV / 2, 0.0, HFOV / 2)):
            ray = math.cos(a) * ez + math.sin(a) * ey
            g = p + (-p[1] / ray[1]) * ray
            ax.plot(*zip(up(p), up(g)), color=EKF, lw=1.0 if k == 1 else 0.8, ls='--' if k == 1 else '-',
                    alpha=0.9 if k == 1 else 0.5)
    p = cams['L']
    for a, label in ((-HFOV / 2, r'far: $Z_1$'), (HFOV / 2, r'near: $Z_2$')):
        ray = math.cos(a) * ez + math.sin(a) * ey
        g = p + (-p[1] / ray[1]) * ray
        ax.plot(*up(g), 'o', color=GYRO, ms=6, zorder=6)
        ax.annotate(label, up(g), xytext=(0, -14), textcoords='offset points', ha='center', color=MUTED)
    ax.annotate('', xy=(c[0], 0), xytext=up(c), arrowprops=dict(arrowstyle='<->', color=MUTED, lw=0.8))
    ax.text(c[0] + 0.3, h / 2, '$h$', color=MUTED)
    ax.annotate('', xy=(12.0, -2.2), xytext=(12.0, 0.0), arrowprops=dict(arrowstyle='->', color=TRUTH, lw=1.2))
    ax.text(10.2, -1.6, r'$\mathbf{n}$', color=TRUTH)
    ax.plot([c[0] - 5, c[0] + 5], [h, h], color=MUTED, lw=0.6, ls=':')
    ax.text(c[0] + 3.9, h - 0.2, r'$\phi$', color=MUTED)
    ax.annotate(r'$B$', up(c + 1.2 * ey), xytext=(0, 8), textcoords='offset points', color=MUTED)
    ax.set_xlim(-14, 14)
    ax.set_ylim(-2.5, 13)
    ax.set_aspect('equal')
    ax.axis('off')
    ax.set_title(r'(a) front view, roll $\phi = 15^\circ$ (right wing down)')

    u = np.linspace(-W / 2, W / 2, 200)
    for deg, col, ls in ((0, MUTED, ':'), (5, VISION, '--'), (15, EKF, '-')):
        r = math.radians(deg)
        ax2.plot(u, B / 1000.0 * (math.sin(r) * u + math.cos(r) * F), color=col, ls=ls, label=fr'$\phi = {deg}^\circ$')
    ax2.set_xlabel(r'image column $u$ from the principal point [px]')
    ax2.set_ylabel('disparity $d$ [px]')
    ax2.set_title(r'(b) disparity of flat ground along $v = 0$, $h$ = 1000 m')
    ax2.text(0.97, 0.05, r'$d = \frac{B}{h}(n_x v + n_y u + n_z f) = a v + b u + c$' '\n'
             r'$\phi = \mathrm{atan2}(b,\ c/f)$: independent of $B/h$',
             transform=ax2.transAxes, fontsize=9, color=MUTED, ha='right')
    ax2.legend(loc='upper left')
    fig.tight_layout()
    save(fig, out, 'stereo_geometry')


def fig_stereo_matching(out):
    """Rectified pair: a left feature is only compared with right features in its row band and
    disparity range; the best descriptor must beat the second best by the ratio 0.8."""
    style()
    fig, ax = plt.subplots(figsize=(11, 3.9))
    w, h, gap = 10.0, 5.6, 1.2
    rng = np.random.default_rng(4)
    for x0, name in ((0.0, 'left image'), (w + gap, 'right image')):
        ax.add_patch(Rectangle((x0, 0), w, h, fc='#f6f5f2', ec=MUTED, lw=1.0))
        ax.text(x0 + w / 2, h + 0.25, name, ha='center', color=MUTED)
    pts = rng.uniform([0.4, 0.4], [w - 0.4, h - 0.4], size=(40, 2))
    ax.plot(pts[:, 0], pts[:, 1], '.', color=MUTED, ms=4)
    ax.plot(pts[:, 0] + w + gap - 0.6, pts[:, 1] + rng.normal(0, 0.03, 40), '.', color=MUTED, ms=4)
    fx, fy = 6.2, 3.0                                   # the feature to match
    ax.plot(fx, fy, 'o', color=EKF, ms=9, zorder=5)
    ax.annotate(r'feature $(u_L, v)$', (fx, fy), xytext=(-10, 10), textcoords='offset points', ha='right', color=TRUTH)
    xr = fx + w + gap
    band = 0.35
    ax.axhspan(fy - band, fy + band, xmin=0, xmax=1, color=EKF, alpha=0.07, lw=0)
    ax.add_patch(Rectangle((xr - 3.6, fy - band), 3.6 - 0.15, 2 * band, fc=EKF, alpha=0.18, ec=EKF, lw=1.0))
    ax.plot([xr, xr], [fy - 1.1, fy + 1.1], color=MUTED, ls=':', lw=0.9)
    ax.text(xr + 0.1, fy + 0.95, r'$u = u_L$', color=MUTED, fontsize=9)
    best, second, other = xr - 1.6, xr - 2.9, xr + 1.3
    ax.plot(best, fy + 0.05, 'o', color=EKF, ms=9, zorder=5)
    ax.plot(second, fy - 0.12, 'o', mfc='white', mec=EKF, mew=1.5, ms=8, zorder=5)
    ax.plot(other, fy + 0.1, 'x', color=GYRO, ms=8, mew=1.5, zorder=5)
    ax.annotate('', xy=(best, fy - 0.55), xytext=(xr, fy - 0.55), arrowprops=dict(arrowstyle='<->', color=TRUTH, lw=1.0))
    ax.text((best + xr) / 2, fy - 0.75, r'$d = u_L - u_R$', ha='center', va='top', color=TRUTH, fontsize=9,
            bbox=dict(fc='#f6f5f2', ec='none', pad=1))
    ax.text(xr - 1.8, fy + band + 0.08, 'disparity range', ha='center', va='bottom', color=EKF, fontsize=8.5)
    ax.annotate('best match, $D_1$', (best, fy + 0.05), xytext=(best - 0.2, fy + 1.55), ha='center', color=TRUTH,
                fontsize=9, arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.6))
    ax.annotate('second best, $D_2$', (second, fy - 0.12), xytext=(second - 0.4, fy - 1.75), ha='center',
                color=TRUTH, fontsize=9, arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.6))
    ax.annotate('negative disparity:\nnot a candidate', (other, fy + 0.1), xytext=(other + 1.3, fy + 1.4),
                ha='center', color=TRUTH, fontsize=9, arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.6))
    ax.annotate(r'row band $\pm\delta_r$', (1.5, fy + band), xytext=(1.5, fy + 1.6), ha='center',
                color=TRUTH, fontsize=9, arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.6))
    ax.plot([fx + 0.3, xr - 0.3], [fy, fy], color=EKF, lw=0.6, ls='--', alpha=0.6)
    ax.text(w + gap / 2, -0.75, r'candidates: same row $\pm\delta_r$, disparity 0.5 to 80 px;   '
            r'accepted if $D_1 < 0.8\,D_2$ (Lowe ratio test)', ha='center', color=TRUTH, fontsize=10)
    ax.set_xlim(-0.3, 2 * w + gap + 0.3)
    ax.set_ylim(-1.2, h + 0.7)
    ax.set_aspect('equal')
    ax.axis('off')
    fig.tight_layout()
    save(fig, out, 'stereo_matching')


def fig_disparity_plane(out, roll_deg=12.0, pitch_deg=4.0, h=1000.0):
    """Synthetic features on a tilted ground plane (+ matching noise, mismatches and a roof),
    fitted with fit_disparity_plane as in flight (full-resolution pixels)."""
    rng = np.random.default_rng(7)
    n_good, n_bad, n_roof = 260, 25, 30
    u = rng.uniform(-W / 2, W / 2, n_good)
    v = rng.uniform(-H / 2, H / 2, n_good)
    nb = normal(math.radians(roll_deg), math.radians(pitch_deg)) * B / h
    plane = lambda uu, vv: nb[0] * vv + nb[1] * uu + nb[2] * F       # noqa: E731
    d = plane(u, v) + rng.normal(0, 0.12, n_good)
    ub, vb = rng.uniform(-W / 2, W / 2, n_bad), rng.uniform(-H / 2, H / 2, n_bad)
    db = plane(ub, vb) + rng.choice([-1, 1], n_bad) * rng.uniform(0.8, 3.0, n_bad)      # mismatches
    ur, vr = rng.uniform(250, 520, n_roof), rng.uniform(80, 300, n_roof)
    dr = plane(ur, vr) * h / (h - 80.0) + rng.normal(0, 0.1, n_roof)                    # 80 m tall building
    U, V, D = np.r_[u, ub, ur], np.r_[v, vb, vr], np.r_[d, db, dr]
    fit = fit_disparity_plane(U, V, D, F, B, 0.5, 100, np.random.default_rng(1))
    n = normal(fit.roll, fit.pitch) * B / fit.height
    a, b, c = n[0], n[1], n[2] * F
    res = D - (a * V + b * U + c)
    inl = np.abs(res) < 0.5
    print(f'  disparity_plane: {inl.sum()} inliers of {len(D)}, roll {math.degrees(fit.roll):.2f} (true {roll_deg}), '
          f'pitch {math.degrees(fit.pitch):.2f} (true {pitch_deg}), height {fit.height:.0f} m (true {h:.0f})')

    style()
    fig = plt.figure(figsize=(13, 4.6))
    gs = fig.add_gridspec(1, 3, width_ratios=[1.1, 1, 1], wspace=0.32)
    ax = fig.add_subplot(gs[0], projection='3d')
    gu, gv = np.meshgrid(np.linspace(-W / 2, W / 2, 12), np.linspace(-H / 2, H / 2, 8))
    ax.plot_surface(gu, gv, a * gv + b * gu + c, color=EKF, alpha=0.18, lw=0)
    ax.scatter(U[inl], V[inl], D[inl], s=5, color=EKF, depthshade=False, label='inliers')
    ax.scatter(U[~inl], V[~inl], D[~inl], s=18, marker='x', color=GYRO, depthshade=False, label='outliers')
    ax.set_xlabel('$u$ [px]', labelpad=-2)
    ax.set_ylabel('$v$ [px]', labelpad=-2)
    ax.set_zlabel('$d$ [px]', labelpad=-2)
    ax.tick_params(labelsize=7, pad=-2)
    ax.view_init(elev=18, azim=-58)
    ax.set_title('(a) features in $(u, v, d)$ and the fitted plane')
    ax.legend(loc='upper left', fontsize=8)

    for k, (x, y, slope, xl, yl, ang, true) in enumerate((
            (U, D - a * V, b, r'$u$ (body $y$, right) [px]', r'$d - a\,v$ [px]', fit.roll, roll_deg),
            (V, D - b * U, a, r'$v$ (body $x$, forward) [px]', r'$d - b\,u$ [px]', fit.pitch, pitch_deg))):
        axk = fig.add_subplot(gs[k + 1])
        xs = np.array([x.min(), x.max()])
        axk.fill_between(xs, slope * xs + c - 0.5, slope * xs + c + 0.5, color=EKF, alpha=0.12, lw=0,
                         label=r'inlier band $\pm\tau$')
        axk.plot(xs, slope * xs + c, color=TRUTH, lw=1.3, label='least-squares plane')
        axk.scatter(x[inl], y[inl], s=6, color=EKF)
        axk.scatter(x[~inl], y[~inl], s=18, marker='x', color=GYRO)
        axk.set_xlabel(xl)
        axk.set_ylabel(yl)
        axk.legend(loc='upper left', fontsize=8)
        if k == 0:
            roof = slice(len(u) + len(ub), None)
            axk.annotate('roof of an 80 m building', (np.median(x[roof]), np.max(y[roof])),
                         xytext=(-60, 22), textcoords='offset points', fontsize=8.5, color=TRUTH,
                         arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.6))
            j = len(u) + int(np.argmin(D[len(u):len(u) + len(ub)] - plane(ub, vb)))
            axk.annotate('mismatch', (x[j], y[j]), xytext=(20, 4), textcoords='offset points', fontsize=8.5,
                         color=TRUTH, arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.6))
        name = (r'$\phi_\mathrm{vis} = \mathrm{atan2}(\hat n_y, \hat n_z)$' if k == 0
                else r'$\theta_\mathrm{vis} = -\arcsin \hat n_x$')
        axk.set_title(f'({"bc"[k]}) {name} = {math.degrees(ang):.2f}' r'$^\circ$' f' (true {true:.0f}' r'$^\circ$)')
    fig.subplots_adjust(left=0.01, right=0.99, bottom=0.13, top=0.9)
    save(fig, out, 'disparity_plane')


def fig_terrain_slope(out):
    """Level aircraft over ground that slopes under the footprint: the fitted plane is tilted with it."""
    style()
    h, slope, ex = 1000.0, math.radians(3.0), 8.0       # ex: vertical exaggeration of the ground relief
    half = h * math.tan(HFOV / 2)
    y = np.linspace(-1.6 * half, 1.6 * half, 400)
    rng = np.random.default_rng(2)
    z = np.tan(slope) * y + 6 * np.sin(y / 90) + 4 * np.sin(y / 23 + 1)               # true ground height [m]
    inside = np.abs(y) <= half
    k = np.polyfit(y[inside], z[inside], 1)
    tilt = math.degrees(math.atan(k[0]))
    base = -260.0
    fig, ax = plt.subplots(figsize=(11, 4.2))
    ax.fill_between(y, base - 60, ex * z, color=GROUND)
    ax.plot(y, ex * z, color=MUTED, lw=1.0)
    for t in rng.uniform(-half, half, 6):
        ax.plot(t, ex * (np.interp(t, y, z) + 12), '^', color='#6f8f5e', ms=9)
    ax.plot(y[inside], ex * np.polyval(k, y[inside]), color=EKF, lw=2.0, label='plane fitted to the ground features')
    ax.plot([-half, half], [0, 0], color=MUTED, lw=1.0, ls=':', label='level (gravity)')
    for s in (-1, 1):
        ax.plot([0, s * half], [h, ex * np.interp(s * half, y, z)], color=EKF, lw=0.8, alpha=0.5)
    ax.plot(0, h, 's', color=TRUTH, ms=9)
    ax.text(25, h - 10, r'aircraft, level: $\phi = 0$', color=TRUTH, va='top')
    ax.text(half * 0.6, ex * np.polyval(k, half * 0.6) + 300,
            f'ground rises {tilt:.1f}' r'$^\circ$ to the right' '\n'
            r'$\Rightarrow$ right image edge closer, $\phi_\mathrm{vis} \approx$' f' +{tilt:.1f}' r'$^\circ$',
            color=TRUTH, fontsize=10, ha='center')
    ax.text(-half * 0.6, ex * np.polyval(k, -half * 0.6) + 260, 'trees, roofs:\nRANSAC outliers if tall enough',
            ha='center', fontsize=8.5, color=MUTED, bbox=dict(fc='white', ec='none', pad=1))
    ax.annotate('', xy=(-half, base), xytext=(half, base), arrowprops=dict(arrowstyle='<->', color=MUTED, lw=0.8))
    ax.text(0, base + 8, f'footprint {2 * half:.0f} m at h = {h:.0f} m', ha='center', va='bottom', color=MUTED,
            fontsize=9)
    ax.text(1.55 * half, base + 8, f'ground relief {ex:.0f}x exaggerated', ha='right', va='bottom', color=MUTED,
            fontsize=8.5, style='italic')
    ax.set_xlabel('across track [m] (right = body $y$)')
    ax.set_ylim(base - 60, 1080)
    ax.set_yticks([])
    ax.legend(loc='upper left')
    ax.set_title('Sloping ground under the footprint tilts the fitted plane: an attitude error that '
                 'changes only as the footprint moves on')
    fig.tight_layout()
    save(fig, out, 'terrain_slope')


# ----------------------------------------------------------------------------- EKF
def make_ekf(sigma_vision_deg=1.0):
    return AttitudeEKF(0.002, 0.0005, np.diag(np.radians([sigma_vision_deg] * 2) ** 2), M_NED, 0.5, 0.1,
                       sigma_bias_jump=math.radians(0.6))


def manoeuvre(t):
    """Roll profile: level, roll-in at 10 deg/s to 30 deg, turn, roll-out [rad]; pitch 0."""
    return np.radians(np.clip(10 * (t - 40), 0, 30) - np.clip(10 * (t - 70), 0, 30))


def synthetic_flight(t_end=110.0, rate=250.0, delay=0.9, compensate=True, seed=5):
    """Gyro with a bias step from t = 0, vision (1 deg, 10 Hz, fused at 1 Hz, arriving `delay`
    late), magnetometer at 10 Hz. Coordinated turn at 33 m/s. Runs the flight EKF classes."""
    rng = np.random.default_rng(seed)
    dt = 1.0 / rate
    t = np.arange(0, t_end, dt)
    phi = manoeuvre(t)
    p_true = np.gradient(phi, dt)
    r_body = 9.81 / 33.0 * np.tan(phi) * np.cos(phi)            # yaw rate of the turn, in body axes
    q_body = 9.81 / 33.0 * np.tan(phi) * np.sin(phi)
    bias = np.radians([0.29, -0.23, 0.14])
    gyro = np.c_[p_true, q_body, r_body] + bias + rng.normal(0, 3.4e-4, (len(t), 3))
    psi = np.cumsum(9.81 / 33.0 * np.tan(phi)) * dt
    ekf = make_ekf()
    m0 = M_NED                                                  # level, north: body field = NED field
    ekf.initialize(0.0, 0.0, m0, np.zeros(3), 8.0)
    buf = VisionDelay()
    frames = [(ti, phi[int(ti * rate)] + rng.normal(0, math.radians(1.0)), rng.normal(0, math.radians(1.0)))
              for ti in np.arange(0.05, t_end, 0.1)]
    out = {k: [] for k in ('t', 'phi', 'std', 'bp', 'bp_std', 'gyro_only')}
    fused, gyro_only, last_fuse, k_frame = [], 0.0, -np.inf, 0
    for i, ti in enumerate(t):
        ekf.predict(gyro[i], dt)
        buf.add(ti, ekf.tilt_rates, dt)
        gyro_only += dt * gyro[i, 0]
        if i % int(rate / 10) == 0:                              # magnetometer, 10 Hz
            c, s = math.cos, math.sin
            Rz = np.array([[c(psi[i]), -s(psi[i]), 0], [s(psi[i]), c(psi[i]), 0], [0, 0, 1]])
            Rx = np.array([[1, 0, 0], [0, c(phi[i]), -s(phi[i])], [0, s(phi[i]), c(phi[i])]])
            ekf.update_mag(Rx.T @ Rz.T @ M_NED + rng.normal(0, 0.3, 3))
        while k_frame < len(frames) and frames[k_frame][0] + delay <= ti:
            t_img, y_roll, y_pitch = frames[k_frame]
            k_frame += 1
            if t_img - last_fuse < 1.0:
                continue
            last_fuse = t_img
            y = np.array([y_roll, y_pitch])
            yc = buf.compensate(y, t_img) if compensate else y
            before, sd_before = ekf.x[0], math.sqrt(ekf.P[0, 0])
            acc, nis = ekf.update_vision(yc)
            fused.append(dict(t_img=t_img, t=ti, y=y_roll, yc=yc[0], before=before, after=ekf.x[0],
                              sd_before=sd_before, sd_after=math.sqrt(ekf.P[0, 0]), acc=acc))
        out['t'].append(ti)
        out['phi'].append(ekf.x[0])
        out['std'].append(math.sqrt(ekf.P[0, 0]))
        out['bp'].append(ekf.x[3])
        out['bp_std'].append(math.sqrt(ekf.P[3, 3]))
        out['gyro_only'].append(gyro_only)
    res = {k: np.array(v) for k, v in out.items()}
    res.update(truth=phi, frames=np.array(frames), fused=fused, bias=bias)
    return res


def fig_ekf_cycle(out):
    s = synthetic_flight()
    t, deg = s['t'], np.degrees
    rej = sum(not e['acc'] for e in s['fused'])
    print(f'  ekf_cycle: {len(s["fused"])} vision updates, {rej} rejected, final bias error '
          f'{deg(s["bp"][-1] - s["bias"][0]):.3f} deg/s, final roll error {deg(s["phi"][-1] - s["truth"][-1]):.2f} deg')
    style()
    fig = plt.figure(figsize=(11, 7.4))
    gs = fig.add_gridspec(2, 2, height_ratios=[1.2, 1])
    ax = fig.add_subplot(gs[0, :])
    ax.fill_between(t, deg(s['phi'] - 3 * s['std']), deg(s['phi'] + 3 * s['std']), color=EKF, alpha=0.18, lw=0,
                    label=r'EKF $\pm3\sigma$')
    ax.plot(t, deg(s['truth']), color=TRUTH, lw=1.2, label='true roll')
    ax.plot(t, deg(s['phi']), color=EKF, lw=1.4, label='EKF')
    ax.plot(t, deg(s['gyro_only']), color=GYRO, lw=1.2, ls='--', label='gyro only (bias 0.29 deg/s)')
    fr = s['frames']
    ax.plot(fr[:, 0], deg(fr[:, 1]), '.', color=VISION, ms=2.5, label=r'vision, 10 Hz ($\sigma$ = 1$^\circ$)')
    ax.plot([e['t'] for e in s['fused']], [deg(e['yc']) for e in s['fused']], 'D', color=ACCENT, ms=4.5,
            mec='white', mew=0.5, label='fused at 1 Hz')
    ax.set_ylabel('roll [deg]')
    ax.set_xlabel('time [s]')
    ax.set_xlim(0, t[-1])
    ax.legend(ncol=3, loc='upper left', fontsize=8.5)
    ax.set_title('(a) the gyro predicts at 250 Hz, the vision corrects at 1 Hz: the EKF follows the truth, '
                 'the gyro alone drifts')

    axz = fig.add_subplot(gs[1, 0])
    m = (t > 20) & (t < 26)
    axz.fill_between(t[m], deg(s['phi'][m] - 3 * s['std'][m]), deg(s['phi'][m] + 3 * s['std'][m]),
                     color=EKF, alpha=0.18, lw=0)
    axz.plot(t[m], deg(s['truth'][m]), color=TRUTH, lw=1.2)
    axz.plot(t[m], deg(s['phi'][m]), color=EKF, lw=1.4)
    for e in s['fused']:
        if 20 < e['t'] < 26:
            axz.plot(e['t'], deg(e['yc']), 'D', color=ACCENT, ms=6, mec='white', mew=0.5)
            axz.annotate('', xy=(e['t'], deg(e['after'])), xytext=(e['t'], deg(e['before'])),
                         arrowprops=dict(arrowstyle='->', color=TRUTH, lw=1.0))
    axz.set_xlabel('time [s]')
    axz.set_ylabel('roll [deg]')
    axz.set_title('(b) zoom: prediction between updates, a correction\n(arrow) and a smaller $3\\sigma$ at every update')

    axb = fig.add_subplot(gs[1, 1])
    axb.fill_between(t, deg(s['bp'] - 3 * s['bp_std']), deg(s['bp'] + 3 * s['bp_std']), color=EKF, alpha=0.18, lw=0,
                     label=r'$\pm3\sigma$')
    axb.axhline(deg(s['bias'][0]), color=TRUTH, lw=1.2, label='injected')
    axb.plot(t, deg(s['bp']), color=EKF, lw=1.4, label='EKF estimate')
    axb.set_ylim(-0.6, 1.0)
    axb.set_xlabel('time [s]')
    axb.set_ylabel('roll-rate bias $b_p$ [deg/s]')
    axb.legend(loc='upper right', fontsize=8.5)
    axb.set_title('(c) the bias is learnt through the roll innovations')
    fig.tight_layout()
    save(fig, out, 'ekf_cycle')


def fig_delay_compensation(out):
    """One frame during the roll-in: taken at t_img, fused 0.9 s later. The tilt change since t_img,
    integrated from the bias-corrected gyro, is added before the update."""
    s = synthetic_flight(delay=0.9)
    e = next(e for e in s['fused'] if 40.3 < e['t_img'] < 41.5)
    t, deg = s['t'], np.degrees
    style()
    fig, ax = plt.subplots(figsize=(9, 4.3))
    m = (t > e['t_img'] - 0.8) & (t < e['t'] + 0.6)
    ax.plot(t[m], deg(s['truth'][m]), color=TRUTH, lw=1.2, label='true roll')
    ax.plot(t[m], deg(s['phi'][m]), color=EKF, lw=1.4, label='EKF')
    ax.axvspan(e['t_img'], e['t'], color=MUTED, alpha=0.08, lw=0)
    ax.plot(e['t_img'], deg(e['y']), 'o', color=VISION, ms=8, label=r'vision $y$ at the image time')
    ax.plot(e['t'], deg(e['y']), 'o', mfc='none', mec=VISION, mew=1.4, ms=8, label=r'$y$ used as is (no compensation)')
    ax.plot(e['t'], deg(e['yc']), 'D', color=ACCENT, ms=8, mec='white', mew=0.6, label=r"compensated $y'$")
    ax.annotate('', xy=(e['t'], deg(e['y'])), xytext=(e['t_img'], deg(e['y'])),
                arrowprops=dict(arrowstyle='->', color=MUTED, lw=0.9, ls=':'))
    ax.annotate('', xy=(e['t'], deg(e['yc'])), xytext=(e['t'], deg(e['y'])),
                arrowprops=dict(arrowstyle='->', color=TRUTH, lw=1.1))
    ax.text((e['t_img'] + e['t']) / 2, deg(e['y']) - 1.0, f'processing and transport: {e["t"] - e["t_img"]:.1f} s',
            ha='center', va='top', color=MUTED, fontsize=9)
    ax.text(e['t'] + 0.04, (deg(e['y']) + deg(e['yc'])) / 2,
            r'$+\int_{t_\mathrm{img}}^{t_k}\dot\phi\,\mathrm{d}t$' '\n(bias-corrected gyro)', va='center',
            color=TRUTH, fontsize=10)
    ax.set_xlabel('time [s]')
    ax.set_ylabel('roll [deg]')
    ax.legend(loc='upper left', fontsize=8.5)
    ax.set_title(r'A vision frame taken at $t_\mathrm{img}$ reaches the EKF at $t_k$ during a roll-in at 10$^\circ$/s')
    fig.tight_layout()
    save(fig, out, 'delay_compensation')


# ----------------------------------------------------------------------------- errors
def injected_errors():
    """The imu_drift and mag_iron parameters of config/params.yaml."""
    import yaml
    with open(os.path.join(SIM, 'ros2_ws', 'src', 'stereo_attitude', 'config', 'params.yaml')) as f:
        p = yaml.safe_load(f)
    drift, iron = p['imu_drift']['ros__parameters'], p['mag_iron']['ros__parameters']
    return (np.array(drift['bias'], float), float(drift['bias_random_walk']), int(drift['seed']),
            np.array(iron['hard_iron_uT'], float), np.array(iron['motor_offset_uT'], float))


def fig_error_injection(out, minutes=55.0):
    """imu_drift: bias step + random walk at 250 Hz with the seed of params.yaml, as in every
    flight; mag_iron offset. The values are read from config/params.yaml."""
    step, walk_std, seed, hard, motor = injected_errors()
    dt = 1 / 250.0
    rng = np.random.default_rng(seed)
    n = int(minutes * 60 / dt)
    walk = np.cumsum(walk_std * math.sqrt(dt) * rng.standard_normal((n, 3)), axis=0)
    bias = step + walk
    tm = np.arange(n) * dt / 60
    print(f'  error_injection: b_p range {np.degrees(bias[:, 0]).min():.3f} .. {np.degrees(bias[:, 0]).max():.3f} deg/s')
    style()
    fig, (ax, ax2) = plt.subplots(1, 2, figsize=(11, 3.9))
    for k, (name, col, ls) in enumerate((('$b_p$', EKF, '-'), ('$b_q$', GYRO, '--'), ('$b_r$', VISION, '-.'))):
        ax.plot(np.r_[-1, 0, tm[::250]], np.r_[0, 0, np.degrees(bias[::250, k])], color=col, ls=ls, lw=1.3, label=name)
    ax.axvline(0, color=MUTED, lw=0.8, ls=':')
    top = float(np.degrees(np.abs(bias).max()))
    ax.annotate(f'drift switched on: step,\nthen random walk (seed {seed})', (0.05, np.degrees(step[0])),
                xytext=(0.03 * minutes, 1.2 * top), color=MUTED, fontsize=9, va='center',
                arrowprops=dict(arrowstyle='-', color=MUTED, lw=0.6))
    ax.set_xlabel('time since the drift was switched on [min]')
    ax.set_ylabel('injected gyro bias [deg/s]')
    ax.set_xlim(-1, minutes)
    ax.set_ylim(-1.4 * top, 1.4 * top)
    ax.legend(loc='lower right', ncol=3)
    ax.set_title('(a) gyroscope (imu_drift)')
    th = np.linspace(0, 1, 100)
    for k, (name, col, ls) in enumerate((('$x$', EKF, '-'), ('$y$', GYRO, '--'), ('$z$', VISION, '-.'))):
        ax2.plot(th, hard[k] + motor[k] * th ** 2, color=col, ls=ls, lw=1.3, label=f'$b_{{m{name[1]}}}$')
    ax2.set_xlabel(r'propeller speed $\omega/\omega_\mathrm{max}$')
    ax2.set_ylabel(r'magnetometer offset [$\mu$T]')
    ax2.legend(loc='center left', ncol=3)
    ax2.set_title(r'(b) magnetometer (mag_iron): $\mathbf{b}_\mathrm{hard} + \mathbf{b}_\mathrm{motor}(\omega/\omega_\mathrm{max})^2$')
    fig.tight_layout()
    save(fig, out, 'error_injection')


def fig_terrain_worlds(out):
    style()
    fig, axes = plt.subplots(1, 2, figsize=(11, 5.3))
    for ax, (world, label) in zip(axes, (('aau', '(a) AAU, Aalborg (DK)'), ('pokrovsk', '(b) Pokrovsk (UA)'))):
        tiles = os.path.join(SIM, 'models', f'{world}_terrain', 'materials', 'textures')
        rows = [np.hstack([cv2.resize(cv2.imread(os.path.join(tiles, f'tile_{i}_{j}.jpg')), (300, 300),
                                      interpolation=cv2.INTER_AREA) for j in range(6)]) for i in reversed(range(6))]
        ax.imshow(cv2.cvtColor(np.vstack(rows), cv2.COLOR_BGR2RGB), extent=(-6, 6, -6, 6))
        for x in np.arange(-4.0, 4.01, 1.0):                   # survey: east-west legs 8 km long, 1 km apart
            ax.plot([-4, 4], [x, x], color='white', lw=0.9, alpha=0.85)
        ax.plot(0, 0, '^', color=ACCENT, ms=9, mec=TRUTH, label='take-off')
        for hgt, ls, xc in ((1000, '-', -2.0), (3000, '--', 1.8)):   # on the leg 3 km south, flying east-west
            wdt, lng = 2 * hgt * math.tan(HFOV / 2) / 1000, hgt * H / F / 1000   # across x along track [km]
            ax.add_patch(Rectangle((xc - lng / 2, -3 - wdt / 2), lng, wdt, fill=False, ec=ACCENT, lw=1.8, ls=ls))
            ax.text(xc, -3 - wdt / 2 - 0.12, f'{hgt} m', color='white', ha='center', va='top', fontsize=8.5,
                    fontweight='bold')
        ax.plot([], [], color='white', lw=0.9, label='survey (80 km round)')
        ax.plot([], [], color=ACCENT, lw=1.6, label='camera footprint')
        ax.set_xlim(-6, 6)
        ax.set_ylim(-6, 6)
        ax.set_xlabel('east [km]')
        ax.set_ylabel('north [km]')
        ax.grid(False)
        ax.set_title(label)
        ax.legend(loc='upper right', fontsize=8, facecolor='white', framealpha=0.85, frameon=True)
    fig.tight_layout()
    save(fig, out, 'terrain_worlds')


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--out', required=True)
    parser.add_argument('--only', nargs='*')
    args = parser.parse_args()
    jobs = {'stereo_geometry': fig_stereo_geometry, 'stereo_matching': fig_stereo_matching,
            'disparity_plane': fig_disparity_plane, 'terrain_slope': fig_terrain_slope,
            'ekf_cycle': fig_ekf_cycle, 'delay_compensation': fig_delay_compensation,
            'error_injection': fig_error_injection, 'terrain_worlds': fig_terrain_worlds}
    for name, job in jobs.items():
        if not args.only or name in args.only:
            job(args.out)


if __name__ == '__main__':
    main()
