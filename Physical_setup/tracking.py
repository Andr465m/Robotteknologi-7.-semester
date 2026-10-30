"""
Feature tracking between frames (camera 0 only) - NOT part of the report's
disparity-plane formulation. Kept as a separate tool for comparison
experiments (e.g. observing the same ground features at different orientations).

Pure functions: numpy + OpenCV, no Pi hardware.
"""
from __future__ import annotations

import cv2
import numpy as np

from config import CONFIG, VisionConfig


def to_gray(img: np.ndarray) -> np.ndarray:
    return img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)


_orb_cache: dict = {}


def _orb(n: int):
    if n not in _orb_cache:
        _orb_cache[n] = cv2.ORB_create(nfeatures=n)
    return _orb_cache[n]


def match_features(gray_a, gray_b, n_features: int = 2000):
    """ORB keypoints matched between two images -> (pts_a, pts_b) in pixels."""
    orb = _orb(n_features)
    ka, da = orb.detectAndCompute(gray_a, None)
    kb, db = orb.detectAndCompute(gray_b, None)
    if da is None or db is None or len(ka) < 8 or len(kb) < 8:
        return np.empty((0, 2), np.float32), np.empty((0, 2), np.float32)
    matches = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(da, db)
    pa = np.float32([ka[m.queryIdx].pt for m in matches])
    pb = np.float32([kb[m.trainIdx].pt for m in matches])
    return pa, pb


def match_features_lk(gray_a, gray_b, max_corners: int = 1500, fb_max_px: float = 0.5):
    """Corners in A tracked into B with pyramidal Lucas-Kanade optical flow
    (sub-pixel, for small motions such as consecutive frames at 10 Hz)."""
    p0 = cv2.goodFeaturesToTrack(gray_a, max_corners, 0.01, 8)
    if p0 is None or len(p0) < 12:
        return np.empty((0, 2), np.float32), np.empty((0, 2), np.float32)
    lk = dict(winSize=(21, 21), maxLevel=4,
              criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))
    p1, st1, _ = cv2.calcOpticalFlowPyrLK(gray_a, gray_b, p0, None, **lk)
    pr, st2, _ = cv2.calcOpticalFlowPyrLK(gray_b, gray_a, p1, None, **lk)
    fb = np.linalg.norm(pr - p0, axis=2).ravel()
    good = (st1.ravel() == 1) & (st2.ravel() == 1) & (fb < fb_max_px)
    return p0.reshape(-1, 2)[good], p1.reshape(-1, 2)[good]


def track_rotation(img_a, img_b, K: np.ndarray, D: np.ndarray | None = None,
                   ground_normal: np.ndarray | None = None,
                   cfg: VisionConfig = CONFIG.vision, method: str = "lk") -> dict | None:
    """Rotation of camera 0 from view A to view B, from the ground homography.

    ground_normal: plane normal in view A's camera frame, used to pick the
    physically correct one of OpenCV's up to 4 decompositions.
    Returns None if tracking failed.
    """
    ga, gb = to_gray(img_a), to_gray(img_b)
    pa, pb = (match_features_lk(ga, gb) if method == "lk"
              else (np.empty((0, 2)), np.empty((0, 2))))
    if len(pa) < 30:
        pa, pb = match_features(ga, gb, cfg.orb_features)
    if len(pa) < 12:
        return None
    if D is not None:   # undistort to ideal pixel coordinates (same K)
        pa = cv2.undistortPoints(pa.reshape(-1, 1, 2), K, D, P=K).reshape(-1, 2)
        pb = cv2.undistortPoints(pb.reshape(-1, 1, 2), K, D, P=K).reshape(-1, 2)
    H, mask = cv2.findHomography(pa, pb, cv2.RANSAC, cfg.ransac_reproj_px)
    if H is None:
        return None
    n_sol, Rs, ts, ns = cv2.decomposeHomographyMat(H, K)

    def score(i):
        n_i = ns[i].ravel()
        if ground_normal is not None:
            g = ground_normal / np.linalg.norm(ground_normal)
            return -abs(float(n_i @ g))
        ang = np.linalg.norm(cv2.Rodrigues(Rs[i])[0])
        return ang - (1.0 if n_i[2] > 0 else 0.0)
    best = min(range(n_sol), key=score)
    R = Rs[best]
    rvec = cv2.Rodrigues(R)[0].ravel()
    return {"R": R, "rvec": rvec, "angle_deg": float(np.degrees(np.linalg.norm(rvec))),
            "t_over_d": ts[best].ravel(), "plane_normal": ns[best].ravel(),
            "n_matches": int(len(pa)), "n_inliers": int(mask.sum()), "H": H}


def rotation_about_axis(R: np.ndarray, axis: np.ndarray) -> float:
    """Component (deg) of rotation R about `axis` (good for small rotations)."""
    rvec = cv2.Rodrigues(R)[0].ravel()
    return float(np.degrees(rvec @ (axis / np.linalg.norm(axis))))
