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
PREVIEW = ROOT / "calibration" / "preview.jpg"
MAX_RELATIVE_ROTATION_DEG = 20.0      # cameras must be (nearly) parallel
STILL_PX_PER_FRAME = 5.0              # max board motion (px per 0.1 s camera frame) to save a
                                      # pair: ~0.15 px blur at 3 ms exposure; both cameras are
                                      # synchronised, so slow motion causes no stereo error
REJECT_FACTOR = 3.0                   # drop pairs with stereo error > 3x the median ...
REJECT_MIN_PX = 0.5                   # ... and above this many pixels (the target RMS)


def find_corners(gray, pattern, fast=False):
    flags = cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY
    if fast:
        flags = cv2.CALIB_CB_NORMALIZE_IMAGE
    ok, corners = cv2.findChessboardCornersSB(gray, pattern, flags=flags)
    return ok, corners


def write_preview(small, found, pattern, speed, saved) -> None:
    """Both camera views side by side with detected corners -> calibration/preview.jpg.
    Open it in VS Code: it refreshes by itself while capturing."""
    views = []
    for i, (sm, (ok, cc)) in enumerate(zip(small, found)):
        v = cv2.cvtColor(sm, cv2.COLOR_GRAY2BGR)
        if ok:
            cv2.drawChessboardCorners(v, pattern, cc, True)
        cv2.rectangle(v, (0, 0), (v.shape[1] - 1, v.shape[0] - 1), (0, 200, 0) if ok else (0, 0, 255), 6)
        cv2.putText(v, f"cam{i}: {'BOARD' if ok else 'no board'}", (15, 40),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.1, (0, 200, 0) if ok else (0, 0, 255), 3)
        views.append(v)
    img = np.hstack(views)
    mv = "-" if speed is None else f"{speed:.1f} px/frame" + (" (too fast)" if speed > STILL_PX_PER_FRAME else "")
    cv2.putText(img, f"motion {mv}   saved {saved}", (15, img.shape[0] - 20),
                cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 0), 2)
    tmp = PREVIEW.with_suffix(".tmp.jpg")
    cv2.imwrite(str(tmp), img, [cv2.IMWRITE_JPEG_QUALITY, 80])
    tmp.replace(PREVIEW)               # atomic: the viewer never sees a half-written file


def capture(pattern, n_max: int, interval_s: float, fresh: bool = False) -> None:
    from camera import StereoCamera
    if fresh and IMG_DIR.exists() and any(IMG_DIR.iterdir()):
        old = IMG_DIR.with_name("images_old_" + time.strftime("%Y%m%d_%H%M%S"))
        IMG_DIR.rename(old)
        print(f"Moved previous pairs to {old}")
    IMG_DIR.mkdir(parents=True, exist_ok=True)
    existing = len(glob.glob(str(IMG_DIR / "pair_*_0.png")))
    saved, last = existing, 0.0
    print(f"Capturing into {IMG_DIR} (already {existing} pairs). Ctrl+C to stop.")
    if existing:
        print("  Note: existing pairs are kept. Use --fresh if the cameras, focus or "
              "orientation changed since they were taken.")
    print(f"  A pair is saved when BOTH cameras see the whole board and it moves less than "
          f"{STILL_PX_PER_FRAME} px per frame.\n  The status line shows what it is waiting for. "
          f"Live view: open {PREVIEW.relative_to(ROOT)} in VS Code.")

    def motion(c_now, c_prev):
        """Largest corner shift, also trying the reversed order (symmetric boards)."""
        return min(float(np.max(np.linalg.norm(c_now - c_prev, axis=1))),
                   float(np.max(np.linalg.norm(c_now - c_prev[::-1], axis=1))))

    prev = None                          # (corners cam0, corners cam1, t_ns)
    t_status = 0.0
    with StereoCamera() as cam:
        try:
            while saved < n_max:
                p = cam.capture_pair()
                if time.monotonic() - last < interval_s:
                    prev = None
                    continue
                t0 = time.perf_counter()
                # detect on a downscaled copy to keep up
                small = [cv2.resize(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY), None, fx=0.5, fy=0.5)
                         for im in (p.img0, p.img1)]
                found = []
                for sm in small:
                    ok, cc = find_corners(sm, pattern, fast=True)
                    if not ok:      # second, more thorough attempt (tilted board, glare)
                        ok, cc = cv2.findChessboardCornersSB(
                            sm, pattern, flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_NORMALIZE_IMAGE)
                    found.append((ok, cc))
                check_ms = (time.perf_counter() - t0) * 1000
                seen = [ok for ok, _ in found]
                speed = None
                if all(seen):
                    c0 = found[0][1].reshape(-1, 2) * 2.0          # full-res px
                    c1 = found[1][1].reshape(-1, 2) * 2.0
                    if prev is not None and prev[0].shape == c0.shape and prev[1].shape == c1.shape:
                        frames = max((p.t_ns - prev[2]) / 1e8, 1.0)  # camera frames since last check
                        speed = max(motion(c0, prev[0]), motion(c1, prev[1])) / frames
                    prev = (c0, c1, p.t_ns)
                else:
                    prev = None
                if time.monotonic() - t_status > 1.0:
                    t_status = time.monotonic()
                    write_preview(small, found, pattern, speed, saved)
                    mv = "   -   " if speed is None else f"{speed:5.1f} px"
                    print(f"\r  cam0 {'BOARD' if seen[0] else '  -  '}  cam1 {'BOARD' if seen[1] else '  -  '}"
                          f"  motion {mv}/frame  (check {check_ms:4.0f} ms)  saved {saved}   ",
                          end="", flush=True)
                if speed is None or speed > STILL_PX_PER_FRAME:
                    continue
                cv2.imwrite(str(IMG_DIR / f"pair_{saved:03d}_0.png"), p.img0)
                cv2.imwrite(str(IMG_DIR / f"pair_{saved:03d}_1.png"), p.img1)
                saved += 1
                last = time.monotonic()
                prev = None
                print(f"\n  saved pair {saved}  (offset {p.dt_us:.0f} us, motion {speed:.1f} px/frame)")
        except KeyboardInterrupt:
            pass
    print()
    print(f"Done: {saved} pairs in {IMG_DIR}")


def compute(pattern, square_m: float, out: Path, reject: bool = True) -> None:
    from vision import StereoCalibration
    files0 = sorted(glob.glob(str(IMG_DIR / "pair_*_0.png")))
    objp = np.zeros((pattern[0] * pattern[1], 3), np.float32)
    objp[:, :2] = np.mgrid[0:pattern[0], 0:pattern[1]].T.reshape(-1, 2) * square_m

    # A board with an odd x odd (or even x even) number of inner corners looks the same
    # after a 180 deg rotation, so the two cameras may number the corners in opposite
    # order. The cameras are nearly parallel, so the first->last corner direction must
    # agree in both images; if not, camera 1's order is reversed (= 180 deg rotation).
    symmetric = (pattern[0] % 2) == (pattern[1] % 2)
    if symmetric:
        print(f"Note: a {pattern[0]}x{pattern[1]} board is 180-degree symmetric - "
              "corner order is checked between the cameras")
    flipped = 0

    obj, c0s, c1s, names, size = [], [], [], [], None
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
            d0 = (c0[-1] - c0[0]).ravel()
            d1 = (c1[-1] - c1[0]).ravel()
            if float(d0 @ d1) < 0:
                c1 = c1[::-1].copy()
                flipped += 1
            obj.append(objp); c0s.append(c0); c1s.append(c1)
            names.append(Path(f0).name.replace("_0.png", ""))
        else:
            print(f"  board not found in {Path(f0).name} - skipped")
    print(f"Using {len(obj)} of {len(files0)} pairs"
          + (f" ({flipped} with corner order corrected in camera 1)" if flipped else ""))
    if len(obj) < 10:
        raise SystemExit("Need at least 10 good pairs (25+ recommended)")

    rms0, K0, D0, _, _ = cv2.calibrateCamera(obj, c0s, size, None, None)
    rms1, K1, D1, _, _ = cv2.calibrateCamera(obj, c1s, size, None, None)

    def stereo(idx):
        r, _, _, _, _, R_, T_, _, _, _, _, pv = cv2.stereoCalibrateExtended(
            [obj[i] for i in idx], [c0s[i] for i in idx], [c1s[i] for i in idx],
            K0, D0, K1, D1, size, np.eye(3), np.zeros((3, 1)),
            flags=cv2.CALIB_FIX_INTRINSIC,
            criteria=(cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 200, 1e-7))
        return r, R_, T_, np.sqrt((np.asarray(pv) ** 2).mean(axis=1))   # per-pair RMS (px)

    # Stereo fit; pairs that disagree with the rest (board moved between the two
    # images, glare, bent board) are removed and the fit repeated.
    idx = list(range(len(obj)))
    rms, R, T, per = stereo(idx)
    rms_all = rms
    removed = []
    while reject:
        med = float(np.median(per))
        limit = max(REJECT_FACTOR * med, REJECT_MIN_PX)
        bad = [k for k, e in enumerate(per) if e > limit]
        if not bad or len(idx) - len(bad) < 10:
            break
        removed += [(names[idx[k]], float(per[k])) for k in bad]
        idx = [i for k, i in enumerate(idx) if k not in bad]
        rms, R, T, per = stereo(idx)

    print("Stereo error per pair (worst first):")
    for k in np.argsort(per)[::-1][:6]:
        print(f"  {names[idx[k]]}: {per[k]:.2f} px")
    if removed:
        print(f"Removed {len(removed)} pair(s) that disagreed with the rest: "
              + ", ".join(f"{n} ({e:.1f} px)" for n, e in removed))
        print(f"Stereo RMS {rms_all:.3f} px with all pairs -> {rms:.3f} px with {len(idx)} pairs")
    if rms >= 0.5 and float(np.median(per)) > 0.4:
        print("Note: most pairs have a high stereo error, so the problem is not a few "
              "bad pairs.\n      Likely: the cameras move relative to each other (check the "
              "mounting/screws),\n      or the two images are not taken at the same moment.")

    angle = np.degrees(np.linalg.norm(cv2.Rodrigues(R)[0]))
    print(f"Reprojection RMS  cam0 {rms0:.3f}px  cam1 {rms1:.3f}px  stereo {rms:.3f}px")
    print(f"Baseline {np.linalg.norm(T) * 1000:.1f} mm, relative rotation {angle:.2f} deg")
    print(f"fx cam0 {K0[0, 0]:.1f}px, cam1 {K1[0, 0]:.1f}px")

    if angle > MAX_RELATIVE_ROTATION_DEG:
        raise SystemExit(
            f"\nNOT SAVED: the cameras are rotated {angle:.0f} deg relative to each other.\n"
            "Both cameras must have the same orientation (image tops pointing the same way).\n"
            + ("One camera is mounted upside down. Fix it in software:\n"
               "  1. In config.py set  rotate180 = (False, True)  (flips camera 1) - or\n"
               "     (True, False) if camera 0 is the one whose image top does not point forward.\n"
               "  2. Delete the old pairs and capture again:  python calibrate.py capture --fresh ...\n"
               if angle > 150 else
               "Check that both cameras point the same way and are not turned on the mount.\n"))

    calib = StereoCalibration(K0, D0, K1, D1, R, T, tuple(size))
    out.parent.mkdir(parents=True, exist_ok=True)
    calib.save(out, rms=rms, rms0=rms0, rms1=rms1, square_m=square_m,
               pattern=np.array(pattern))
    calib.prepare()
    print(f"Rectified: f {calib.f:.1f}px, B {calib.B * 1000:.1f} mm, "
          f"left camera = cam{0 if calib.cam0_is_left else 1}")
    print("Check: the baseline should match the distance between the camera lenses measured "
          "with a ruler.")
    print("Check the mounting: image TOP must point forward (body +x) and the left camera "
          "must be on the left wing side, or the roll/pitch signs will be wrong.")
    if rms < 0.5:
        print(f"Good: stereo RMS {rms:.3f} px < 0.5 px. Saved", out)
    else:
        print(f"WARNING: stereo RMS {rms:.3f} px is above 0.5 px - saved to {out}, but consider "
              "recapturing (hold the board still, flat and well lit, cover the whole image).")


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
    ap.add_argument("--keep-all", action="store_true",
                    help="compute: do not remove pairs with a high stereo error")
    ap.add_argument("--fresh", action="store_true",
                    help="capture: move existing pairs aside and start from zero")
    a = ap.parse_args()
    pattern = (a.cols, a.rows)
    if a.mode == "capture":
        capture(pattern, a.n, a.interval, a.fresh)
    else:
        compute(pattern, a.square, a.out, not a.keep_all)