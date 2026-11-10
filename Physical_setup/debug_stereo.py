"""
Diagnose why vision.py finds few or no stereo features in a recorded run.

    python debug_stereo.py data/<run>                  # middle frame of the run
    python debug_stereo.py data/<run> --frame 120 --height 0.6

Prints what happens at each step of the matching and saves
data/<run>/debug_rectified.jpg: the rectified left/right images side by side
with horizontal lines. A ground feature must sit on the SAME line in both halves;
if it does not, the calibration is off.
"""
from __future__ import annotations

import argparse
import csv
from pathlib import Path

import cv2
import numpy as np

from config import CONFIG
from vision import (StereoCalibration, rectify_left_right, match_stereo,
                    measure_from_features, _coarse_matches, ransac_plane, _to_uv,
                    global_disparity, disparity_prior)


def stats(name, g):
    lap = cv2.Laplacian(g, cv2.CV_64F).var()
    print(f"  {name}: mean {g.mean():5.1f}  contrast(std) {g.std():5.1f}  "
          f"sharpness(Laplacian var) {lap:7.1f}")
    return g.mean(), g.std(), lap


def rectified_rows(img0, img1, calib, pattern):
    """Board corners in both images, mapped into the rectified frame.
    Returns (dy, d): row difference and disparity per corner (px), or None."""
    from calibrate import find_corners
    g0 = img0 if img0.ndim == 2 else cv2.cvtColor(img0, cv2.COLOR_BGR2GRAY)
    g1 = img1 if img1.ndim == 2 else cv2.cvtColor(img1, cv2.COLOR_BGR2GRAY)
    ok0, c0 = find_corners(g0, pattern)
    ok1, c1 = find_corners(g1, pattern)
    if not (ok0 and ok1):
        return None
    if float((c0[-1] - c0[0]).ravel() @ (c1[-1] - c1[0]).ravel()) < 0:
        c1 = c1[::-1].copy()                        # symmetric board: same corner order
    r0 = cv2.undistortPoints(c0, calib.K0, calib.D0, R=calib.R0, P=calib.P0).reshape(-1, 2)
    r1 = cv2.undistortPoints(c1, calib.K1, calib.D1, R=calib.R1, P=calib.P1).reshape(-1, 2)
    left, right = (r0, r1) if calib.cam0_is_left else (r1, r0)
    return left[:, 1] - right[:, 1], left[:, 0] - right[:, 0]


def check_board(calib, pattern, live: bool):
    """Is the calibration still valid? Compare saved calibration pairs with a live pair."""
    from calibrate import IMG_DIR
    import glob
    print("RECTIFICATION CHECK WITH THE CHECKERBOARD "
          "(corners must be on the same row: |dy| < ~1 px)")
    files = sorted(glob.glob(str(IMG_DIR / "pair_*_0.png")))[:5]
    for f0 in files:
        res = rectified_rows(cv2.imread(f0), cv2.imread(f0.replace("_0.png", "_1.png")),
                             calib, pattern)
        if res is not None:
            dy, d = res
            print(f"  saved {Path(f0).name[:-6]}: dy median {np.median(dy):+6.2f} px, "
                  f"max |dy| {np.max(np.abs(dy)):5.2f} px  (board at ~{calib.f * calib.B / np.median(d):.2f} m)")
    if not live:
        return
    from camera import StereoCamera
    print("  live: hold the board still under the cameras ...")
    with StereoCamera() as cam:
        for _ in range(50):
            p = cam.capture_pair()
            res = rectified_rows(p.img0, p.img1, calib, pattern)
            if res is not None:
                break
    if res is None:
        print("  live: board not found in both images - hold it fully in view of both cameras")
        return
    dy, d = res
    print(f"  LIVE now:  dy median {np.median(dy):+6.2f} px, max |dy| {np.max(np.abs(dy)):5.2f} px  "
          f"(board at ~{calib.f * calib.B / np.median(d):.2f} m)")
    if abs(np.median(dy)) > 2:
        print("  -> the rows no longer line up although they did when calibrating: a camera has "
              "moved\n     (tighten the camera screws, then re-calibrate) or a camera setting changed.")
    else:
        print("  -> calibration still fits the cameras; the problem is in matching the ground images.")


def lk_breakdown(left, right, pts, prior, calib, cfg):
    """Repeat the Lucas-Kanade step of vision.match_stereo and count what each check removes."""
    u0, v0 = _to_uv(pts[:, 0], pts[:, 1], calib)
    d_guess = np.clip(prior[0] * v0 + prior[1] * u0 + prior[2], 0, cfg.max_disparity_px)
    W = left.shape[1]
    inside = (pts[:, 0] - d_guess) > cfg.lk_window_px          # counterpart inside right image
    init = pts.copy()
    init[:, 0] -= d_guess
    lk = dict(winSize=(cfg.lk_window_px, cfg.lk_window_px), maxLevel=cfg.lk_levels,
              criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 40, 0.005))
    p_r, st, _ = cv2.calcOpticalFlowPyrLK(left, right, pts.reshape(-1, 1, 2), init.reshape(-1, 1, 2),
                                          flags=cv2.OPTFLOW_USE_INITIAL_FLOW, **lk)
    p_b, st_b, _ = cv2.calcOpticalFlowPyrLK(right, left, p_r, pts.reshape(-1, 1, 2).copy(),
                                            flags=cv2.OPTFLOW_USE_INITIAL_FLOW, **lk)
    p_r = p_r.reshape(-1, 2)
    fb = np.linalg.norm(p_b.reshape(-1, 2) - pts, axis=1)
    dy = np.abs(p_r[:, 1] - pts[:, 1])
    d = pts[:, 0] - p_r[:, 0]
    tracked = (st.ravel() == 1) & (st_b.ravel() == 1)
    n = len(pts)
    print(f"     breakdown of the {n} corners:")
    print(f"       outside the shared view:           {int((~inside).sum()):4d}")
    m = inside
    print(f"       tracking failed:                   {int((m & ~tracked).sum()):4d}")
    m = m & tracked
    print(f"       forward-backward > {cfg.fb_max_px:.1f} px:         {int((m & (fb >= cfg.fb_max_px)).sum()):4d}"
          f"   (of these, < 1.0 px: {int((m & (fb >= cfg.fb_max_px) & (fb < 1.0)).sum())})")
    m = m & (fb < cfg.fb_max_px)
    print(f"       row difference > {cfg.epipolar_tol_px:.1f} px:         {int((m & (dy >= cfg.epipolar_tol_px)).sum()):4d}"
          f"   (of these, < 2.0 px: {int((m & (dy >= cfg.epipolar_tol_px) & (dy < 2.0)).sum())})")
    m = m & (dy < cfg.epipolar_tol_px)
    print(f"       disparity out of range:            {int((m & ((d <= cfg.min_disparity_px) | (d >= cfg.max_disparity_px))).sum()):4d}")
    tr = inside & tracked
    if tr.any():
        print(f"     tracked corners: forward-backward median {np.median(fb[tr]):.2f} px, "
              f"row difference median {np.median(dy[tr]):.2f} px (signed {np.median((p_r[:, 1] - pts[:, 1])[tr]):+.2f})")


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("run_dir", type=Path, nargs="?", default=None)
    ap.add_argument("--board", action="store_true",
                    help="check the calibration with the checkerboard (saved pairs + one live pair)")
    ap.add_argument("--no-live", action="store_true", help="--board: only the saved pairs")
    ap.add_argument("--cols", type=int, default=5, help="--board: inner corners per row")
    ap.add_argument("--rows", type=int, default=8, help="--board: inner corners per column")
    ap.add_argument("--frame", type=int, default=None, help="frame index (default: middle)")
    ap.add_argument("--height", type=float, default=None,
                    help="measured lens-to-ground distance in metres (optional)")
    a = ap.parse_args()
    cfg = CONFIG.vision

    z = np.load(cfg.calibration_file)
    calib = StereoCalibration.load(cfg.calibration_file)
    print("CALIBRATION")
    print(f"  stereo RMS {float(z['rms']):.3f} px" if "rms" in z.files else "  (no RMS stored)")
    print(f"  image size {calib.size}, rectified f {calib.f:.1f} px, baseline {calib.B * 1000:.1f} mm, "
          f"left camera = cam{0 if calib.cam0_is_left else 1}")
    print(f"  max_disparity_px in config: {cfg.max_disparity_px:.0f}\n")
    if a.board:
        check_board(calib, (a.cols, a.rows), live=not a.no_live)
        return
    if a.run_dir is None:
        ap.error("give a run folder, or --board")

    with open(a.run_dir / "frames.csv") as fh:
        rows = [r for r in csv.DictReader(fh) if r["file0"]]
    r = rows[a.frame if a.frame is not None else len(rows) // 2]
    img0 = cv2.imread(str(a.run_dir / r["file0"]))
    img1 = cv2.imread(str(a.run_dir / r["file1"]))
    print(f"\nFRAME {r['index']}  ({r['file0']}), image size {img0.shape[1]}x{img0.shape[0]}")
    if (img0.shape[1], img0.shape[0]) != tuple(calib.size):
        print(f"  !! image size differs from the calibration {calib.size} - the calibration "
              "does not match these images (rotation or sensor mode changed?)")

    print("\nIMAGES (rule of thumb: mean 60-190, contrast > 25, sharpness > 50)")
    s0 = stats("cam0", cv2.cvtColor(img0, cv2.COLOR_BGR2GRAY))
    s1 = stats("cam1", cv2.cvtColor(img1, cv2.COLOR_BGR2GRAY))

    left, right = rectify_left_right(img0, img1, calib)
    W = left.shape[1]
    print("\nEXPECTED DISPARITY")
    if a.height:
        d = calib.f * calib.B / a.height
        print(f"  at h = {a.height:.2f} m: d = f*B/h = {d:.0f} px of {W} px image width "
              f"-> overlap {max(0, 1 - d / W) * 100:.0f} % of the image")
        if d > cfg.max_disparity_px:
            print(f"  !! larger than max_disparity_px = {cfg.max_disparity_px:.0f} -> all rejected")
        if d > 0.8 * W:
            print("  !! the two images barely overlap - raise the rig, or use a smaller baseline")
    else:
        print("  (give --height to check the overlap)")

    print("\nMATCHING STEPS")
    pts = cv2.goodFeaturesToTrack(left, cfg.max_corners, cfg.corner_quality,
                                  cfg.min_corner_distance_px, blockSize=7)
    print(f"  1. corners in left image:            {0 if pts is None else len(pts)}")
    orb = cv2.ORB_create(nfeatures=cfg.orb_features)
    kl, dl = orb.detectAndCompute(left, None)
    kr, dr = orb.detectAndCompute(right, None)
    print(f"  2. ORB keypoints left / right:       {len(kl)} / {len(kr)}")
    raw = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(dl, dr) \
        if dl is not None and dr is not None else []
    print(f"  3. ORB matches (any):                {len(raw)}")
    if raw:
        pl = np.float32([kl[m.queryIdx].pt for m in raw])
        pr = np.float32([kr[m.trainIdx].pt for m in raw])
        dy = np.abs(pl[:, 1] - pr[:, 1])
        dd = pl[:, 0] - pr[:, 0]
        print(f"     row difference |dy|: median {np.median(dy):.1f} px, "
              f"{(dy < 2).mean() * 100:.0f} % below 2 px")
        ok = dy < 2
        if ok.any():
            print(f"     disparity of row-consistent matches: median {np.median(dd[ok]):.0f} px, "
                  f"range {np.percentile(dd[ok], 10):.0f}..{np.percentile(dd[ok], 90):.0f} px")
    coarse = _coarse_matches(left, right, cfg)
    n_coarse = 0 if coarse is None else len(coarse[1])
    print(f"  4. ORB matches passing row + disparity checks: {n_coarse}  (need >= 8)")
    prior = None
    if coarse is not None and n_coarse >= 8:
        cu, cv_ = _to_uv(coarse[0][:, 0], coarse[0][:, 1], calib)
        fit = ransac_plane(cu, cv_, coarse[1], thresh_px=2.0, iters=200)
        if fit is not None:
            prior = fit[0]
            print(f"     coarse plane: {int(fit[1].sum())} inliers")
    gd = global_disparity(left, right, cfg)
    print(f"     whole-image shift (phase correlation): "
          + (f"{gd:.0f} px" if gd is not None else "not found"))
    pr_, search = disparity_prior(left, right, calib, cfg)
    print("     prior used: " + ("none -> no matching possible" if pr_ is None else
          f"d = {pr_[0]:+.3f} v {pr_[1]:+.3f} u {pr_[2]:+.1f}, search +-{search} px"))
    feat = match_stereo(left, right, calib, cfg)
    print(f"  5. matches along the row (matcher '{cfg.matcher}'): {len(feat)}  (need >= {cfg.min_features})")
    if cfg.matcher == "lk" and prior is not None and pts is not None:
        lk_breakdown(left, right, pts.reshape(-1, 2).astype(np.float32), prior, calib, cfg)
    m = measure_from_features(feat, calib, cfg)
    print(f"  6. plane fit: valid={m.valid}, inliers {m.n_inliers}"
          + (f", roll {m.roll_deg:.2f} pitch {m.pitch_deg:.2f} deg, h {m.height_m * 100:.1f} cm"
             if m.valid else ""))

    # side-by-side rectified image with epipolar lines
    vis = np.hstack([cv2.cvtColor(left, cv2.COLOR_GRAY2BGR), cv2.cvtColor(right, cv2.COLOR_GRAY2BGR)])
    for y in range(0, vis.shape[0], 40):
        cv2.line(vis, (0, y), (vis.shape[1], y), (0, 255, 0), 1)
    for x, y in zip(feat.x_left, feat.y_left):
        cv2.circle(vis, (int(x), int(y)), 4, (0, 0, 255), 1)
    scale = 1400 / vis.shape[1]
    out = a.run_dir / "debug_rectified.jpg"
    cv2.imwrite(str(out), cv2.resize(vis, None, fx=scale, fy=scale), [cv2.IMWRITE_JPEG_QUALITY, 85])
    print(f"\nSaved {out}  (left | right, rectified; red circles = final matches)")

    print("\nLIKELY CAUSE")
    if min(s0[1], s1[1]) < 25 or min(s0[0], s1[0]) < 40:
        print("  - images too dark / low contrast: add light, or raise exposure_us / analogue_gain")
    if min(s0[2], s1[2]) < 50:
        print("  - images blurry: set lens_position = 1 / height_in_m in config.py (then re-calibrate)")
    if raw and np.median(np.abs(pl[:, 1] - pr[:, 1])) > 2 and n_coarse < 8:
        print("  - matches are not on the same row after rectification: calibration does not fit "
              "(stereo RMS too high, or cameras moved since calibrating)")
    if (pts is None or len(pts) < 50) or len(kl) < 100:
        print("  - too little texture under the cameras: use a patterned surface")
    if m.valid and m.n_inliers >= 100:
        print("  - matching works on this frame")
    elif m.valid:
        print(f"  - only {m.n_inliers} matches: works, but results will be noisy")


if __name__ == "__main__":
    main()