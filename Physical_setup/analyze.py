"""
Offline evaluation of a recorded run against the stepper ground truth.
Works on the Pi or any PC.

    python analyze.py data/<run>
    python analyze.py data/<run> --axis pitch --plot

For every frame pair, vision.estimate_attitude() gives the visual roll and pitch
(the report's disparity-plane method) and its covariance R_k. These are compared
with the platform angle from the stepper log:

  * The stepper drives ONE attitude angle (config.vision.rig_axis, or --axis):
    "roll" if the motor axis is along body x, "pitch" if along body y.
  * The platform's zero is not necessarily level, so a constant offset is fitted.
    The sign of the stepper direction is fitted too (motor wiring is arbitrary).
  * A free scale is also fitted and reported: a scale != 1 points to a
    calibration error (e.g. a constant disparity offset), not to noise.
  * The other angle should stay constant; its spread is reported.
  * Consistency of R_k: the normalised error e/sigma should have RMS ~ 1.
    >> 1 means R_k is too optimistic (the EKF would trust vision too much).

Output: data/<run>/results.csv  (+ results.png with --plot)
"""
from __future__ import annotations

import argparse
import csv
from pathlib import Path

import numpy as np

from camera import ReplayCamera
from config import CONFIG
from groundtruth import GroundTruth
from vision import StereoCalibration, estimate_attitude


def _rms(x) -> float:
    x = np.asarray(x, dtype=float)
    x = x[np.isfinite(x)]
    return float(np.sqrt(np.mean(x ** 2))) if len(x) else float("nan")


def analyze(run_dir: Path, step: int = 1, axis: str | None = None,
            calib_path: Path | None = None):
    axis = axis or CONFIG.vision.rig_axis
    if axis not in ("roll", "pitch"):
        raise ValueError("axis must be 'roll' or 'pitch'")
    calib = StereoCalibration.load(calib_path) if calib_path else StereoCalibration.load()
    gt = GroundTruth(run_dir / "stepper.csv") if (run_dir / "stepper.csv").exists() else None
    print(f"Rectified f = {calib.f:.1f} px, baseline B = {calib.B * 1000:.1f} mm, "
          f"left camera = cam{0 if calib.cam0_is_left else 1}, test axis = {axis}")

    rec, prior = [], None
    for k, pair in enumerate(ReplayCamera(run_dir)):
        if k % step or pair.img0 is None or pair.img1 is None:
            continue
        m = estimate_attitude(pair.img0, pair.img1, calib, prior=prior)
        prior = m.coef if m.valid else None
        sig = m.sigma_deg if m.valid else (np.nan, np.nan)
        rec.append({
            "index": pair.index, "t_ns": pair.t_ns, "dt_us": pair.dt_us,
            "stepper_deg": float(gt.angle_at(pair.t_ns)) if gt else np.nan,
            "valid": m.valid, "roll_deg": m.roll_deg, "pitch_deg": m.pitch_deg,
            "sigma_roll_deg": sig[0], "sigma_pitch_deg": sig[1],
            "height_m": m.height_m, "n_features": m.n_features, "n_inliers": m.n_inliers,
            "sigma_d_px": m.sigma_d_px, "spread_u_px": m.spread_u_px,
            "spread_v_px": m.spread_v_px,
        })
        if len(rec) % 25 == 0:
            print(f"  analysed {len(rec)} frames")

    meas_key, other_key = (("roll_deg", "pitch_deg") if axis == "roll"
                           else ("pitch_deg", "roll_deg"))
    sig_key = "sigma_" + meas_key
    valid = np.array([r["valid"] for r in rec], bool)
    meas = np.array([r[meas_key] for r in rec], float)
    stp = np.array([r["stepper_deg"] for r in rec], float)
    use = valid & np.isfinite(stp)
    print(f"\nValid frames: {valid.sum()} / {len(rec)}  "
          f"(median {np.nanmedian([r['n_inliers'] for r in rec]):.0f} inliers, "
          f"median sigma_d {np.nanmedian([r['sigma_d_px'] for r in rec]):.3f} px)")
    h = np.array([r["height_m"] for r in rec], float)
    print(f"Height h = B/||[a,b,c/f]||: mean {np.nanmean(h) * 100:.1f} cm")

    summary = {}
    if use.sum() >= 3:
        # sign + offset model:  meas = sign * stepper + offset
        sign = 1.0 if np.dot(meas[use] - meas[use].mean(), stp[use] - stp[use].mean()) >= 0 else -1.0
        offset = float(np.mean(meas[use] - sign * stp[use]))
        gt_deg = sign * stp + offset
        err = meas - gt_deg
        # free scale model (diagnostic):  meas = k * stepper + c
        k, c = np.polyfit(stp[use], meas[use], 1)
        sig = np.array([r[sig_key] for r in rec], float)
        z = err / sig
        other = np.array([r[other_key] for r in rec], float)
        for r, g, e, zz in zip(rec, gt_deg, err, z):
            r["gt_deg"], r["err_deg"], r["err_over_sigma"] = g, e, zz
        summary = dict(sign=sign, offset=offset, scale=abs(k), rms=_rms(err[use]),
                       max=float(np.nanmax(np.abs(err[use]))), z_rms=_rms(z[use]),
                       other_std=float(np.nanstd(other[use])))
        print(f"Stepper sign {sign:+.0f}, platform zero offset {offset:+.3f} deg")
        print(f"{axis.capitalize()} error vs ground truth: RMS {summary['rms']:.3f} deg, "
              f"max {summary['max']:.3f} deg")
        print(f"Fitted scale {abs(k):.4f}  (1.0 = no scale error; deviation hints at calibration)")
        print(f"Consistency of R_k: RMS(error/sigma) = {summary['z_rms']:.2f}  "
              f"(~1 good, >>1 R_k too optimistic, <<1 too pessimistic)")
        print(f"Other angle ({other_key[:-4]}) should be constant: std {summary['other_std']:.3f} deg")
    else:
        print("Not enough valid frames with ground truth to compare.")

    out = run_dir / "results.csv"
    cols = ["index", "t_ns", "dt_us", "stepper_deg", "gt_deg", "valid", "roll_deg",
            "pitch_deg", "sigma_roll_deg", "sigma_pitch_deg", "err_deg", "err_over_sigma",
            "height_m", "n_features", "n_inliers", "sigma_d_px", "spread_u_px", "spread_v_px"]
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(cols)
        for r in rec:
            row = []
            for c in cols:
                v = r.get(c, "")
                row.append(f"{v:.5f}" if isinstance(v, (float, np.floating)) else v)
            w.writerow(row)
    print("Wrote", out)
    return rec, summary, axis


def plot(rec, axis: str, run_dir: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    t = (np.array([r["t_ns"] for r in rec]) - rec[0]["t_ns"]) / 1e9
    g = lambda k: np.array([r.get(k, np.nan) for r in rec], float)
    mk, ok = (("roll_deg", "pitch_deg") if axis == "roll" else ("pitch_deg", "roll_deg"))
    sig = g("sigma_" + mk)

    fig, ax = plt.subplots(3, 1, figsize=(10, 8), sharex=True)
    ax[0].plot(t, g("gt_deg"), "k-", lw=2, label="ground truth (stepper)")
    ax[0].plot(t, g(mk), ".", ms=4, label=f"vision {axis}")
    ax[0].set_ylabel(f"{axis} [deg]")
    ax[0].legend(loc="best")
    e = g("err_deg")
    ax[1].fill_between(t, -2 * sig, 2 * sig, alpha=0.25, label="±2σ from R_k")
    ax[1].plot(t, e, ".", ms=4, label="error")
    ax[1].axhline(0, color="k", lw=0.5)
    ax[1].set_ylabel("error [deg]")
    ax[1].legend(loc="best")
    o = g(ok)
    ax[2].plot(t, o - np.nanmean(o), ".", ms=4, label=f"{ok[:-4]} (mean removed)")
    ax[2].axhline(0, color="k", lw=0.5)
    ax[2].set_ylabel(f"{ok[:-4]} [deg]")
    ax[2].set_xlabel("time [s]")
    ax[2].legend(loc="best")
    fig.tight_layout()
    fig.savefig(run_dir / "results.png", dpi=120)
    print("Wrote", run_dir / "results.png")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Evaluate visual roll/pitch against the stepper ground truth")
    ap.add_argument("run_dir", type=Path)
    ap.add_argument("--step", type=int, default=1, help="use every N-th frame")
    ap.add_argument("--axis", choices=["roll", "pitch"], default=None,
                    help="angle driven by the stepper (default from config.vision.rig_axis)")
    ap.add_argument("--calib", type=Path, default=None, help="calibration .npz (default from config)")
    ap.add_argument("--plot", action="store_true", help="save results.png (needs matplotlib)")
    a = ap.parse_args()
    rec, _, axis = analyze(a.run_dir, a.step, a.axis, a.calib)
    if a.plot:
        plot(rec, axis, a.run_dir)
