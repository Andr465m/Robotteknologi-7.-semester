"""
Stereo calibration with a printed checkerboard.

Step 1 - each camera alone (on the Pi), so the WHOLE image of each camera is covered:
    python calibrate.py capture --cam 0 --cols 9 --rows 6 --fresh
    python calibrate.py capture --cam 1 --cols 9 --rows 6 --fresh
    Aim for 40 images each: all corners of the image, and TILT the board 30-45 deg
    left, right, forward and back. Without tilt the focal length cannot be found.

Step 2 - both cameras together:
    python calibrate.py capture --cols 9 --rows 6 --fresh
    A pair is saved automatically whenever the board is found in BOTH images and
    held still (at most one every 1.5 s). Ctrl+C to stop. Aim for 25-40 pairs.
    The status line and calibration/preview.jpg show tilt and coverage so far.

Step 3 - compute (Pi or PC):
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
import json
import time
from pathlib import Path

import cv2
import numpy as np

from config import CONFIG, ROOT

IMG_DIR = ROOT / "calibration" / "images"
PREVIEW = ROOT / "calibration" / "preview.jpg"
APPROX_FOCAL = 1125 / 1536            # focal length / image width: only to show tilt live
TILT_OK_DEG = 20.0                    # a view counts as "tilted" above this
MIN_TILTED = 12                       # tilted views wanted per camera
MAX_FOCAL_STD = 0.005                 # wanted relative uncertainty of fx
MAX_FOCAL_DIFF = 0.02                 # the two (identical) cameras should agree this well
GRID = (4, 3)                         # coverage grid: columns, rows
MAX_HOMOGRAPHY_PX = 4.0               # larger: the corners cannot be a flat board (bad detection)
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


def intrinsic_dir(cam: int) -> Path:
    return IMG_DIR.parent / f"intrinsic_cam{cam}"


def board_points(pattern, square: float = 1.0) -> np.ndarray:
    objp = np.zeros((pattern[0] * pattern[1], 3), np.float32)
    objp[:, :2] = np.mgrid[0:pattern[0], 0:pattern[1]].T.reshape(-1, 2) * square
    return objp


def homography_error(corners, pattern) -> float:
    """RMS (px) of the corners against the best flat board. Needs no calibration, so it
    exposes wrong detections before they can spoil the focal length."""
    obj = board_points(pattern)[:, :2]
    pts = corners.reshape(-1, 2).astype(np.float32)
    H, _ = cv2.findHomography(obj, pts)
    if H is None:
        return float("inf")
    proj = cv2.perspectiveTransform(obj.reshape(-1, 1, 2), H).reshape(-1, 2)
    return float(np.sqrt(np.mean(np.sum((proj - pts) ** 2, axis=1))))


def board_tilt(corners, pattern, size, K=None, D=None) -> tuple[float, str]:
    """Approximate tilt (deg) of the board and which image edge is closest to the camera."""
    if K is None:
        f = APPROX_FOCAL * size[0]
        K = np.array([[f, 0, size[0] / 2], [0, f, size[1] / 2], [0, 0, 1.0]])
    ok, rvec, _ = cv2.solvePnP(board_points(pattern), corners.reshape(-1, 1, 2).astype(np.float32), K, D)
    if not ok:
        return 0.0, "flat"
    n = cv2.Rodrigues(rvec)[0][:, 2]
    n = -n if n[2] > 0 else n
    tilt = float(np.degrees(np.arccos(min(1.0, abs(n[2])))))
    if tilt < TILT_OK_DEG:
        return tilt, "flat"
    if abs(n[0]) > abs(n[1]):
        return tilt, "left" if n[0] > 0 else "right"
    return tilt, "top" if n[1] > 0 else "bottom"


class ViewStats:
    """Tilt directions and image coverage of the saved views of one camera."""
    NAMES = ("flat", "left", "right", "top", "bottom")

    def __init__(self, pattern, size):
        self.pattern, self.size = pattern, size
        self.counts = dict.fromkeys(self.NAMES, 0)
        self.cells = np.zeros((GRID[1], GRID[0]), int)
        self.points: list = []

    def add(self, corners) -> None:
        self.counts[board_tilt(corners, self.pattern, self.size)[1]] += 1
        pts = corners.reshape(-1, 2)
        self.points.append(pts)
        gx = np.clip((pts[:, 0] * GRID[0] / self.size[0]).astype(int), 0, GRID[0] - 1)
        gy = np.clip((pts[:, 1] * GRID[1] / self.size[1]).astype(int), 0, GRID[1] - 1)
        np.add.at(self.cells, (gy, gx), 1)

    @property
    def tilted(self) -> int:
        return sum(v for k, v in self.counts.items() if k != "flat")

    def __str__(self) -> str:
        return (" ".join(f"{k} {v}" for k, v in self.counts.items())
                + f", coverage {int((self.cells > 0).sum())}/{self.cells.size}")


def write_preview(cams, small, found, pattern, speed, saved, stats) -> None:
    """Both camera views side by side with detected corners -> calibration/preview.jpg.
    Open it in VS Code: it refreshes by itself while capturing."""
    views = []
    for i, sm, (ok, cc) in zip(cams, small, found):
        v = cv2.cvtColor(sm, cv2.COLOR_GRAY2BGR)
        for pts in stats[i].points:                    # corners saved so far
            for x, y in pts[::3] / 2:
                cv2.circle(v, (int(x), int(y)), 2, (200, 120, 0), -1)
        if ok:
            cv2.drawChessboardCorners(v, pattern, cc, True)
        cv2.rectangle(v, (0, 0), (v.shape[1] - 1, v.shape[0] - 1), (0, 200, 0) if ok else (0, 0, 255), 6)
        cv2.putText(v, f"cam{i}: {'BOARD' if ok else 'no board'}", (15, 40),
                    cv2.FONT_HERSHEY_SIMPLEX, 1.1, (0, 200, 0) if ok else (0, 0, 255), 3)
        now = f"tilt now {board_tilt(cc * 2, pattern, stats[i].size)[0]:.0f} deg" if ok else ""
        for k, text in enumerate((now, "near edge: " + str(stats[i]))):
            cv2.putText(v, text, (15, 75 + 28 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 255, 255), 2)
        views.append(v)
    img = np.hstack(views)
    mv = "-" if speed is None else f"{speed:.1f} px/frame" + (" (too fast)" if speed > STILL_PX_PER_FRAME else "")
    cv2.putText(img, f"motion {mv}   saved {saved}", (15, img.shape[0] - 20),
                cv2.FONT_HERSHEY_SIMPLEX, 1.0, (255, 255, 0), 2)
    tmp = PREVIEW.with_suffix(".tmp.jpg")
    cv2.imwrite(str(tmp), img, [cv2.IMWRITE_JPEG_QUALITY, 80])
    tmp.replace(PREVIEW)               # atomic: the viewer never sees a half-written file


def check_meta(folder: Path, size, write: bool = False) -> dict | None:
    """Remember the focus/resolution the images were taken with; None if unknown."""
    f = folder / "meta.json"
    now = {"lens_position": CONFIG.camera.lens_position, "size": list(size),
           "rotate180": list(CONFIG.camera.rotate180), "rotate90_cw": CONFIG.camera.rotate90_cw}
    if write:
        if f.exists() and json.loads(f.read_text()) != now:
            raise SystemExit(f"{folder} holds images taken with other camera settings "
                             f"({f.read_text()}). Use --fresh to start over.")
        if f.exists() or not any(folder.glob("*.png")):    # unknown old images stay unlabelled
            f.write_text(json.dumps(now))
    return json.loads(f.read_text()) if f.exists() else None


def capture(pattern, n_max: int, interval_s: float, fresh: bool = False,
            only_cam: int | None = None) -> None:
    from camera import StereoCamera
    cams = (0, 1) if only_cam is None else (only_cam,)
    folder = IMG_DIR if only_cam is None else intrinsic_dir(only_cam)
    what = "pair" if only_cam is None else "image"
    if fresh and folder.exists() and any(folder.iterdir()):
        old = folder.with_name(folder.name + "_old_" + time.strftime("%Y%m%d_%H%M%S"))
        folder.rename(old)
        print(f"Moved previous {what}s to {old}")
    folder.mkdir(parents=True, exist_ok=True)
    check_meta(folder, CONFIG.camera.size, write=True)

    def names(k):
        return ([folder / f"pair_{k:03d}_{c}.png" for c in cams] if only_cam is None
                else [folder / f"img_{k:03d}.png"])

    existing = len(glob.glob(str(folder / ("pair_*_0.png" if only_cam is None else "img_*.png"))))
    saved, last = existing, 0.0
    print(f"Capturing {what}s into {folder} (already {existing}). Ctrl+C to stop.")
    if existing:
        print("  Note: existing images are kept. Use --fresh if the cameras, focus or "
              "orientation changed since they were taken.")
    print(f"  Saved when {'BOTH cameras see' if len(cams) == 2 else f'camera {only_cam} sees'} the "
          f"whole board and it moves less than {STILL_PX_PER_FRAME} px per frame.\n"
          f"  Live view: open {PREVIEW.name} in {PREVIEW.parent} in VS Code. Tilt is approximate; "
          f"aim for 30-45 deg with each of the four edges nearest, at least {MIN_TILTED} tilted.\n"
          "  Tilt and coverage count this session only.")

    def motion(c_now, c_prev):
        """Largest corner shift, also trying the reversed order (symmetric boards)."""
        return min(float(np.max(np.linalg.norm(c_now - c_prev, axis=1))),
                   float(np.max(np.linalg.norm(c_now - c_prev[::-1], axis=1))))

    prev = None                          # ([corners per camera], t_ns)
    stats = None
    t_status = 0.0
    with StereoCamera() as cam:
        try:
            while saved < n_max:
                p = cam.capture_pair()
                if time.monotonic() - last < interval_s:
                    prev = None
                    continue
                t0 = time.perf_counter()
                imgs = [(p.img0, p.img1)[c] for c in cams]
                if stats is None:
                    size = imgs[0].shape[1::-1]
                    stats = {c: ViewStats(pattern, size) for c in cams}
                # detect on a downscaled copy to keep up
                small = [cv2.resize(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY), None, fx=0.5, fy=0.5)
                         for im in imgs]
                found = []
                for sm in small:
                    ok, cc = find_corners(sm, pattern, fast=True)
                    if not ok:      # second, more thorough attempt (tilted board, glare)
                        ok, cc = cv2.findChessboardCornersSB(
                            sm, pattern, flags=cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_NORMALIZE_IMAGE)
                    if ok and homography_error(cc * 2, pattern) > MAX_HOMOGRAPHY_PX:
                        ok = False                         # not a flat board: wrong corners
                    found.append((ok, cc))
                check_ms = (time.perf_counter() - t0) * 1000
                seen = [ok for ok, _ in found]
                speed = None
                if all(seen):
                    now = [cc.reshape(-1, 2) * 2.0 for _, cc in found]     # full-res px
                    if prev is not None:
                        frames = max((p.t_ns - prev[1]) / 1e8, 1.0)  # camera frames since last check
                        speed = max(motion(a, b) for a, b in zip(now, prev[0])) / frames
                    prev = (now, p.t_ns)
                else:
                    prev = None
                if time.monotonic() - t_status > 1.0:
                    t_status = time.monotonic()
                    write_preview(cams, small, found, pattern, speed, saved, stats)
                    mv = "   -   " if speed is None else f"{speed:5.1f} px"
                    tl = " ".join(f"cam{c} " + (f"{board_tilt(cc * 2, pattern, size)[0]:3.0f} deg" if ok
                                               else "no board")
                                  for c, (ok, cc) in zip(cams, found))
                    print(f"\r  {tl}  motion {mv}/frame  (check {check_ms:4.0f} ms)  saved {saved}   ",
                          end="", flush=True)
                if speed is None or speed > STILL_PX_PER_FRAME:
                    continue
                for name, im in zip(names(saved), imgs):
                    cv2.imwrite(str(name), im)
                for c, pts in zip(cams, now):
                    stats[c].add(pts)
                saved += 1
                last = time.monotonic()
                prev = None
                print(f"\n  saved {what} {saved}  (motion {speed:.1f} px/frame)")
                for c in cams:
                    print(f"    cam{c} near edge: {stats[c]}")
        except KeyboardInterrupt:
            pass
    print()
    print(f"Done: {saved} {what}s in {folder}")
    for c in cams if stats else ():
        few = [k for k in ViewStats.NAMES[1:] if stats[c].counts[k] < 3]
        if few or stats[c].tilted < MIN_TILTED:
            print(f"  cam{c}: NOT ENOUGH TILT ({stats[c].tilted} tilted). Missing with this edge "
                  f"closest to the camera: {', '.join(few) or '-'}")


def solve_intrinsics(cam: int, views, objp, size, fix_focal: float | None):
    """Robust single-camera calibration. views: [(name, corners)].
    Views that disagree with the rest are removed. Returns rms, K, D, set of bad names."""
    views, bad = list(views), set()
    if fix_focal is None:
        K_in, D_in, fl = None, None, 0
    else:
        K_in = np.array([[fix_focal, 0, (size[0] - 1) / 2],
                         [0, fix_focal, (size[1] - 1) / 2], [0, 0, 1.0]])
        D_in = np.zeros(5)
        fl = (cv2.CALIB_USE_INTRINSIC_GUESS | cv2.CALIB_FIX_FOCAL_LENGTH
              | cv2.CALIB_FIX_PRINCIPAL_POINT | cv2.CALIB_ZERO_TANGENT_DIST
              | cv2.CALIB_FIX_K2 | cv2.CALIB_FIX_K3)
    while True:
        rms, K, D, rv, _, sd, _, per = cv2.calibrateCameraExtended(
            [objp] * len(views), [c for _, c in views], size,
            None if K_in is None else K_in.copy(), None if D_in is None else D_in.copy(), flags=fl)
        per = per.ravel()
        limit = max(REJECT_FACTOR * float(np.median(per)), REJECT_MIN_PX)
        drop = [k for k, e in enumerate(per) if e > limit]
        if not drop or len(views) - len(drop) < 10:
            break
        for k in drop:
            print(f"  cam{cam}: removed {views[k][0]} (error {per[k]:.1f} px)")
            bad.add(views[k][0])
        views = [x for k, x in enumerate(views) if k not in drop]
    tilts = [float(np.degrees(np.arccos(min(1.0, abs(cv2.Rodrigues(r)[0][2, 2]))))) for r in rv]
    cells = np.zeros((GRID[1], GRID[0]), bool)
    for _, c in views:
        pts = c.reshape(-1, 2)
        cells[np.clip((pts[:, 1] * GRID[1] / size[1]).astype(int), 0, GRID[1] - 1),
              np.clip((pts[:, 0] * GRID[0] / size[0]).astype(int), 0, GRID[0] - 1)] = True
    n_tilt = sum(t > TILT_OK_DEG for t in tilts)
    std = float(sd[0, 0]) / K[0, 0]
    print(f"cam{cam}: {len(views)} views, {n_tilt} tilted > {TILT_OK_DEG:.0f} deg (max {max(tilts):.0f}), "
          f"coverage {int(cells.sum())}/{cells.size}, fx {K[0, 0]:.1f} px"
          + ("" if fix_focal else f" +- {std * 100:.2f} %"))
    problems = []
    if n_tilt < MIN_TILTED:
        problems.append(f"cam{cam}: only {n_tilt} tilted views (want {MIN_TILTED}+)")
    if cells.sum() < cells.size:
        problems.append(f"cam{cam}: only {int(cells.sum())} of {cells.size} image regions covered")
    if fix_focal is None and std > MAX_FOCAL_STD:
        problems.append(f"cam{cam}: fx uncertainty {std * 100:.1f} % (want < {MAX_FOCAL_STD * 100:.1f} %)")
    return rms, K, D, bad, problems


def compute(pattern, square_m: float, out: Path, reject: bool = True,
            fix_focal: float | None = None) -> None:
    from vision import StereoCalibration
    files0 = sorted(glob.glob(str(IMG_DIR / "pair_*_0.png")))
    objp = board_points(pattern, square_m)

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
            e0, e1 = homography_error(c0, pattern), homography_error(c1, pattern)
            if max(e0, e1) > MAX_HOMOGRAPHY_PX:
                print(f"  {Path(f0).name[:-6]}: wrong corners in cam{int(e1 > e0)} "
                      f"({max(e0, e1):.0f} px from a flat board) - skipped")
                continue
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

    if fix_focal is not None:
        # Boards seen almost flat cannot separate focal length from distance. Use an assumed
        # focal length, the image centre, and only the first radial distortion term (k1).
        print(f"NOTE: focal length FIXED at {fix_focal:.0f} px (assumed, not measured) - angles "
              "and heights are only as good as this value. Recapture with tilted boards.")
    pair_meta = check_meta(IMG_DIR, size)
    results, problems, bad_pairs = [], [], set()
    for cam, cs in ((0, c0s), (1, c1s)):
        views = list(zip(names, cs))
        folder = intrinsic_dir(cam)
        meta = check_meta(folder, size)
        extra = sorted(glob.glob(str(folder / "img_*.png")))
        if extra and meta and pair_meta and meta != pair_meta:
            raise SystemExit(f"{folder.name} and {IMG_DIR.name} were taken with different camera "
                             f"settings:\n  {meta}\n  {pair_meta}\nRecapture one of them (--fresh).")
        n = 0
        for f in extra:
            g = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
            if g is None or g.shape[::-1] != size:
                continue
            ok, c = find_corners(g, pattern)
            if ok and homography_error(c, pattern) <= MAX_HOMOGRAPHY_PX:
                views.append((f"cam{cam}/{Path(f).stem}", c))
                n += 1
            else:
                print(f"  board not found in {folder.name}/{Path(f).name} - skipped")
        print(f"cam{cam}: {len(cs)} pair views + {n} single-camera views"
              + ("" if extra else f"  (none in {folder.name}: run capture --cam {cam})"))
        rms_c, K, D, bad, prob = solve_intrinsics(cam, views, objp, size, fix_focal)
        results.append((rms_c, K, D))
        problems += prob
        bad_pairs |= bad & set(names)
    (rms0, K0, D0), (rms1, K1, D1) = results
    if abs(K0[0, 0] / K1[0, 0] - 1) > MAX_FOCAL_DIFF:
        problems.append(f"fx differs {abs(K0[0, 0] / K1[0, 0] - 1) * 100:.1f} % between the cameras "
                        f"(want < {MAX_FOCAL_DIFF * 100:.0f} %)")
    good = [i for i, n in enumerate(names) if n not in bad_pairs]
    obj, c0s, c1s, names = ([x[i] for i in good] for x in (obj, c0s, c1s, names))
    if len(obj) < 10:
        raise SystemExit("Fewer than 10 good pairs left - recapture")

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
               pattern=np.array(pattern), fix_focal=np.array(fix_focal or 0.0))
    calib.prepare()
    print(f"Rectified: f {calib.f:.1f}px, B {calib.B * 1000:.1f} mm, "
          f"left camera = cam{0 if calib.cam0_is_left else 1}")
    print("Check: the baseline should match the distance between the camera lenses measured "
          "with a ruler.")
    print("Check the mounting: image TOP must point forward (body +x) and the left camera "
          "must be on the left wing side, or the roll/pitch signs will be wrong.")
    if rms >= 0.5:
        problems.append(f"stereo RMS {rms:.2f} px (want < 0.5): hold the board still, flat and well lit")
    if fix_focal is not None:
        problems.append("the focal length is assumed (--fix-focal), not measured")
    print("Saved", out)
    if problems:
        print("WARNING: saved, but NOT good enough for final results:")
        for x in problems:
            print("  -", x)
    else:
        print(f"GOOD: stereo RMS {rms:.3f} px, focal lengths well determined.")


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("mode", choices=["capture", "compute"])
    ap.add_argument("--cols", type=int, default=9, help="inner corners per row")
    ap.add_argument("--rows", type=int, default=6, help="inner corners per column")
    ap.add_argument("--square", type=float, default=0.025, help="square size in metres")
    ap.add_argument("--cam", type=int, choices=[0, 1], default=None,
                    help="capture: only this camera (covers its whole image)")
    ap.add_argument("--n", type=int, default=40, help="max pairs/images to capture")
    ap.add_argument("--interval", type=float, default=1.5, help="min seconds between pairs")
    ap.add_argument("--out", type=Path, default=CONFIG.vision.calibration_file)
    ap.add_argument("--keep-all", action="store_true",
                    help="compute: do not remove pairs with a high stereo error")
    ap.add_argument("--fix-focal", type=float, default=None, metavar="PX",
                    help="compute: fix the focal length of both cameras at this many px "
                         "(temporary fix when the boards were not tilted enough, e.g. 1125)")
    ap.add_argument("--fresh", action="store_true",
                    help="capture: move existing pairs aside and start from zero")
    a = ap.parse_args()
    pattern = (a.cols, a.rows)
    if a.mode == "capture":
        capture(pattern, a.n, a.interval, a.fresh, a.cam)
    else:
        compute(pattern, a.square, a.out, not a.keep_all, a.fix_focal)