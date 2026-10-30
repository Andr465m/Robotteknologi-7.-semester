"""
Stereo calibration with a printed checkerboard.

Step 1 - capture (on the Pi):
    python calibrate.py capture --cols 9 --rows 6
    Hold the board under the cameras and move/tilt it slowly. A pair is
    saved automatically whenever the board is found in BOTH images
    (at most one every 1.5 s). Aim for 25-40 pairs covering the whole image,
    different distances and tilts. Ctrl+C to stop.

Step 2 - compute (Pi or PC):
    python calibrate.py compute --cols 9 --rows 6 --square 0.025
    Writes calibration/stereo.npz (commit this file!).

--cols/--rows are INNER corners (a board with 10 x 7 squares has 9 x 6).
--square is the square size in METRES - measure the printout with a ruler.

Re-calibrate whenever a camera moves, the focus (LensPosition) changes or the
resolution changes.
"""
from __future__ import annotations

import argparse
import glob
import time
from pathlib import Path

import cv2
import numpy as np

from config import CONFIG, ROOT

IMG_DIR = ROOT / "calibration" / "images"


def find_corners(gray, pattern, fast=False):
    flags = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
    if fast:
        flags = cv2.CALIB_CB_NORMALIZE_IMAGE
    ok, corners = cv2.findChessboardCornersSB(gray, pattern, flags=flags)
    return ok, corners


def capture(pattern, n_max: int, interval_s: float) -> None:
    from camera import StereoCamera
    IMG_DIR.mkdir(parents=True, exist_ok=True)
    existing = len(glob.glob(str(IMG_DIR / "pair_*_0.png")))
    saved, last = existing, 0.0
    print(f"Capturing into {IMG_DIR} (already {existing} pairs). Ctrl+C to stop.")
    with StereoCamera() as cam:
        try:
            while saved < n_max:
                p = cam.capture_pair()
                if time.monotonic() - last < interval_s:
                    continue
                # detect on a downscaled copy to keep up with 10 Hz
                small = [cv2.resize(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY), None, fx=0.5, fy=0.5)
                         for im in (p.img0, p.img1)]
                if all(find_corners(s, pattern, fast=True)[0] for s in small):
                    cv2.imwrite(str(IMG_DIR / f"pair_{saved:03d}_0.png"), p.img0)
                    cv2.imwrite(str(IMG_DIR / f"pair_{saved:03d}_1.png"), p.img1)
                    saved += 1
                    last = time.monotonic()
                    print(f"  saved pair {saved}  (offset {p.dt_us:.0f} us)")
        except KeyboardInterrupt:
            pass
    print(f"Done: {saved} pairs in {IMG_DIR}")


def compute(pattern, square_m: float, out: Path) -> None:
    from vision import StereoCalibration
    files0 = sorted(glob.glob(str(IMG_DIR / "pair_*_0.png")))
    objp = np.zeros((pattern[0] * pattern[1], 3), np.float32)
    objp[:, :2] = np.mgrid[0:pattern[0], 0:pattern[1]].T.reshape(-1, 2) * square_m

    obj, c0s, c1s, size = [], [], [], None
    for f0 in files0:
        f1 = f0.replace("_0.png", "_1.png")
        g0 = cv2.imread(f0, cv2.IMREAD_GRAYSCALE)
        g1 = cv2.imread(f1, cv2.IMREAD_GRAYSCALE)
        if g0 is None or g1 is None:
            continue
        size = g0.shape[::-1]
        ok0, c0 = find_corners(g0, pattern)
        ok1, c1 = find_corners(g1, pattern)
        if ok0 and ok1:
            obj.append(objp); c0s.append(c0); c1s.append(c1)
        else:
            print(f"  board not found in {Path(f0).name} - skipped")
    print(f"Using {len(obj)} of {len(files0)} pairs")
    if len(obj) < 10:
        raise SystemExit("Need at least 10 good pairs (25+ recommended)")

    rms0, K0, D0, _, _ = cv2.calibrateCamera(obj, c0s, size, None, None)
    rms1, K1, D1, _, _ = cv2.calibrateCamera(obj, c1s, size, None, None)
    rms, K0, D0, K1, D1, R, T, _, _ = cv2.stereoCalibrate(
        obj, c0s, c1s, K0, D0, K1, D1, size,
        flags=cv2.CALIB_FIX_INTRINSIC,
        criteria=(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 200, 1e-7))

    calib = StereoCalibration(K0, D0, K1, D1, R, T, tuple(size))
    out.parent.mkdir(parents=True, exist_ok=True)
    calib.save(out, rms=rms, rms0=rms0, rms1=rms1, square_m=square_m,
               pattern=np.array(pattern))
    angle = np.degrees(np.linalg.norm(cv2.Rodrigues(R)[0]))
    print(f"Reprojection RMS  cam0 {rms0:.3f}px  cam1 {rms1:.3f}px  stereo {rms:.3f}px")
    print(f"Baseline {np.linalg.norm(T) * 1000:.1f} mm, relative rotation {angle:.2f} deg")
    print(f"fx cam0 {K0[0, 0]:.1f}px, cam1 {K1[0, 0]:.1f}px")
    calib.prepare()
    print(f"Rectified: f {calib.f:.1f}px, B {calib.B * 1000:.1f} mm, "
          f"left camera = cam{0 if calib.cam0_is_left else 1}")
    print("Check the mounting: image TOP must point forward (body +x) and the left camera "
          "must be on the left wing side, or the roll/pitch signs will be wrong.")
    print("Good: stereo RMS < 0.5 px. Saved", out)


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=["capture", "compute"])
    ap.add_argument("--cols", type=int, default=9, help="inner corners per row")
    ap.add_argument("--rows", type=int, default=6, help="inner corners per column")
    ap.add_argument("--square", type=float, default=0.025, help="square size in metres")
    ap.add_argument("--n", type=int, default=40, help="max pairs to capture")
    ap.add_argument("--interval", type=float, default=1.5, help="min seconds between pairs")
    ap.add_argument("--out", type=Path, default=CONFIG.vision.calibration_file)
    a = ap.parse_args()
    pattern = (a.cols, a.rows)
    if a.mode == "capture":
        capture(pattern, a.n, a.interval)
    else:
        compute(pattern, a.square, a.out)
