"""Stereo matching and roll/pitch from the disparity plane (report 5.1, 5.4.3). No ROS.

Pixel axes: u = column - cx (body right), v = -(row - cy) (body forward, image up = nose).
"""
from dataclasses import dataclass
import math

import cv2
import numpy as np


class KltMatcher:
    """Shi-Tomasi corners tracked left -> right with pyramidal Lucas-Kanade.

    Rectified stereo is a horizontal optical flow, and LK solves it to sub-pixel
    precision without descriptors. CLAHE first, so low-contrast fields still give
    corners; a forward-backward check drops tracks that slipped."""

    def __init__(self, n_features=1500, quality=0.005, min_distance=20, window=21, levels=3,
                 max_fb_error=0.3, max_row_diff=1.5, min_disparity=0.5, max_disparity=80.0):
        self.n_features, self.quality, self.min_distance = n_features, quality, min_distance
        self.lk = dict(winSize=(window, window), maxLevel=levels,
                       criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))
        self.max_fb_error = max_fb_error
        self.max_row_diff = max_row_diff
        self.min_disparity = min_disparity
        self.max_disparity = max_disparity
        self.clahe = cv2.createCLAHE(clipLimit=3.0, tileGridSize=(8, 8))

    def match(self, left, right):
        """Return (col, row) in the left image and the disparity d = uL - uR."""
        left, right = self.clahe.apply(left), self.clahe.apply(right)
        p = cv2.goodFeaturesToTrack(left, self.n_features, self.quality, self.min_distance, blockSize=7)
        if p is None:
            return np.empty(0), np.empty(0), np.empty(0)
        q, ok_fwd, _ = cv2.calcOpticalFlowPyrLK(left, right, p, None, **self.lk)
        back, ok_bwd, _ = cv2.calcOpticalFlowPyrLK(right, left, q, None, **self.lk)
        p, q, back = p.reshape(-1, 2), q.reshape(-1, 2), back.reshape(-1, 2)
        d = p[:, 0] - q[:, 0]
        ok = ((ok_fwd.ravel() == 1) & (ok_bwd.ravel() == 1)
              & (np.linalg.norm(back - p, axis=1) < self.max_fb_error)
              & (np.abs(q[:, 1] - p[:, 1]) <= self.max_row_diff)
              & (d >= self.min_disparity) & (d <= self.max_disparity))
        return p[ok, 0], p[ok, 1], d[ok]


class FeatureMatcher:
    """ORB or SIFT features in both images, matched along the rows (ratio test)."""

    def __init__(self, detector='orb', n_features=1500, max_row_diff=1.5,
                 min_disparity=0.5, max_disparity=80.0, ratio=0.8):
        if detector == 'orb':
            self.detector = cv2.ORB_create(nfeatures=n_features, nlevels=1)
            norm = cv2.NORM_HAMMING
        elif detector == 'sift':
            self.detector = cv2.SIFT_create(nfeatures=n_features)
            norm = cv2.NORM_L2
        else:
            raise ValueError(f"unknown detector '{detector}' (klt, orb or sift)")
        self.matcher = cv2.BFMatcher(norm)
        self.max_row_diff = max_row_diff
        self.min_disparity = min_disparity
        self.max_disparity = max_disparity
        self.ratio = ratio
        self.subpixel = detector == 'orb'      # FAST corners sit on the pixel grid

    def match(self, left, right):
        kp_l, des_l = self.detector.detectAndCompute(left, None)
        kp_r, des_r = self.detector.detectAndCompute(right, None)
        if des_l is None or des_r is None or len(kp_l) < 2 or len(kp_r) < 2:
            return np.empty(0), np.empty(0), np.empty(0)
        p_l = np.array([k.pt for k in kp_l], np.float32)
        p_r = np.array([k.pt for k in kp_r], np.float32)

        disparity = p_l[:, None, 0] - p_r[None, :, 0]
        allowed = ((np.abs(p_l[:, None, 1] - p_r[None, :, 1]) <= self.max_row_diff)
                   & (disparity >= self.min_disparity) & (disparity <= self.max_disparity))
        pairs = self.matcher.knnMatch(des_l, des_r, k=2, mask=allowed.astype(np.uint8))
        i_l, i_r = [], []
        for m in pairs:
            if m and (len(m) == 1 or m[0].distance < self.ratio * m[1].distance):
                i_l.append(m[0].queryIdx)
                i_r.append(m[0].trainIdx)

        m_l, m_r = p_l[i_l], p_r[i_r]
        if self.subpixel and len(m_l) > 0:
            m_l, m_r = refine_corners(left, m_l), refine_corners(right, m_r)
        return m_l[:, 0], m_l[:, 1], m_l[:, 0] - m_r[:, 0]


def make_matcher(detector='sift', n_features=1500):
    return KltMatcher(n_features) if detector == 'klt' else FeatureMatcher(detector, n_features)


def refine_corners(image, points):
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 20, 0.01)
    pts = points.reshape(-1, 1, 2).copy()
    cv2.cornerSubPix(image, pts, (4, 4), (-1, -1), criteria)
    return pts.reshape(-1, 2)


@dataclass
class PlaneFit:
    roll: float          # [rad]
    pitch: float         # [rad]
    height: float        # above the ground plane [m]
    n_used: int          # RANSAC inliers
    residual_std: float  # disparity residual of the inliers [px]


def ransac_plane(Phi, d, threshold, iterations, rng):
    """Inlier mask of the best plane through random 3-feature samples, or None."""
    idx = rng.integers(0, len(d), size=(iterations, 3))
    A, b = Phi[idx], d[idx]
    ok = np.abs(np.linalg.det(A)) > 100.0          # drop degenerate (collinear) samples
    if not ok.any():
        return None
    coef = np.linalg.solve(A[ok], b[ok][..., None])[..., 0]
    agree = np.abs(d[None, :] - coef @ Phi.T) < threshold
    return agree[np.argmax(agree.sum(axis=1))]


def fit_disparity_plane(u, v, d, f, baseline=1.0, threshold=0.5, iterations=100, rng=None):
    """RANSAC + least squares fit of d = a v + b u + c (eq. 5.49, 5.51); roll/pitch
    from the plane normal (eq. 5.50, 5.52)."""
    u, v, d = np.asarray(u, float), np.asarray(v, float), np.asarray(d, float)
    if len(d) < 3:
        return None
    rng = np.random.default_rng() if rng is None else rng
    Phi = np.column_stack([v, u, np.ones_like(u)])
    inliers = ransac_plane(Phi, d, threshold, iterations, rng)
    if inliers is None:
        return None
    for _ in range(2):              # refit, then re-select the inliers with the refined plane
        if inliers.sum() < 3:
            return None
        coef, *_ = np.linalg.lstsq(Phi[inliers], d[inliers], rcond=None)
        residual = d - Phi @ coef
        inliers = np.abs(residual) < threshold
    if inliers.sum() < 3:
        return None

    a, b, c = coef
    n = np.array([a, b, c / f])     # = (B/h) * normal
    scale = np.linalg.norm(n)
    n = n / scale
    roll = math.atan2(n[1], n[2])
    pitch = -math.asin(np.clip(n[0], -1, 1))
    return PlaneFit(roll, pitch, baseline / scale, int(inliers.sum()), float(np.std(residual[inliers])))
