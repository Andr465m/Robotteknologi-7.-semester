"""Stereo feature matching and roll/pitch from the disparity plane.

Implements Sections 5.1 (ORB / SIFT matching), 5.2.2 (disparity) and
5.4.3 (disparity-plane fit) of the report, with RANSAC (ARP lecture 2,
"feature selection") against mismatches and features off the ground. No ROS
in here, so it can be used and tested on plain images.

Image / body axes (cameras look straight down, see Section 5.4.2):
    u : pixel column minus cx  -> points along body y (right)
    v : forward offset in pixels -> points along body x (forward)
In the Gazebo camera, image *up* is the nose direction, so v = -(row - cy).
"""
from dataclasses import dataclass
import math

import cv2
import numpy as np


class StereoMatcher:
    """Detect features in both images and match them along the epipolar lines."""

    def __init__(self, detector='orb', n_features=1500, max_row_diff=1.5,
                 min_disparity=0.5, max_disparity=80.0, ratio=0.8, subpixel=True):
        if detector == 'orb':
            # One pyramid level: left and right images have the same scale, and
            # keypoints from coarse levels are poorly localised.
            self.detector = cv2.ORB_create(nfeatures=n_features, nlevels=1)
            norm = cv2.NORM_HAMMING          # binary descriptor (Section 5.1.2)
        elif detector == 'sift':
            self.detector = cv2.SIFT_create(nfeatures=n_features)
            norm = cv2.NORM_L2               # 128-d float descriptor (Section 5.1.1)
        else:
            raise ValueError(f"unknown detector '{detector}' (use 'orb' or 'sift')")
        self.matcher = cv2.BFMatcher(norm)
        self.max_row_diff = max_row_diff
        self.min_disparity = min_disparity
        self.max_disparity = max_disparity
        self.ratio = ratio
        # SIFT already localises its blobs with sub-pixel accuracy; FAST corners
        # (ORB) sit on the pixel grid and benefit from cornerSubPix.
        self.subpixel = subpixel and detector == 'orb'

    def match(self, left, right):
        """Return pixel coords (col, row) in the left image and disparity d = uL - uR."""
        kp_l, des_l = self.detector.detectAndCompute(left, None)
        kp_r, des_r = self.detector.detectAndCompute(right, None)
        if des_l is None or des_r is None or len(kp_l) < 2 or len(kp_r) < 2:
            return np.empty(0), np.empty(0), np.empty(0)

        p_l = np.array([k.pt for k in kp_l], np.float32)
        p_r = np.array([k.pt for k in kp_r], np.float32)

        # The images are rectified, so a true match lies on the same row and has a
        # positive disparity. Only those pairs are allowed as match candidates.
        row_diff = np.abs(p_l[:, None, 1] - p_r[None, :, 1])
        disparity = p_l[:, None, 0] - p_r[None, :, 0]
        allowed = ((row_diff <= self.max_row_diff)
                   & (disparity >= self.min_disparity)
                   & (disparity <= self.max_disparity))

        pairs = self.matcher.knnMatch(des_l, des_r, k=2, mask=allowed.astype(np.uint8))

        # Ratio test: keep a match only if it is clearly better than the runner-up
        i_l, i_r = [], []
        for m in pairs:
            if len(m) == 0:
                continue
            if len(m) == 1 or m[0].distance < self.ratio * m[1].distance:
                i_l.append(m[0].queryIdx)
                i_r.append(m[0].trainIdx)

        m_l, m_r = p_l[i_l], p_r[i_r]
        if self.subpixel and len(m_l) > 0:
            # The disparity is only a few pixels at flight altitude, so refine the
            # matched corners to sub-pixel accuracy before computing it.
            m_l = refine_corners(left, m_l)
            m_r = refine_corners(right, m_r)
        return m_l[:, 0], m_l[:, 1], m_l[:, 0] - m_r[:, 0]


def refine_corners(image, points):
    criteria = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_COUNT, 20, 0.01)
    pts = points.reshape(-1, 1, 2).copy()
    cv2.cornerSubPix(image, pts, (4, 4), (-1, -1), criteria)
    return pts.reshape(-1, 2)


@dataclass
class PlaneFit:
    roll: float          # [rad]
    pitch: float         # [rad]
    height: float        # height above the ground plane [m] (needs the baseline)
    n_used: int          # features used after outlier rejection (RANSAC inliers)
    residual_std: float  # disparity residual of the inliers [px]


def ransac_plane(Phi, d, threshold, iterations, rng):
    """RANSAC (ARP2, "feature selection"): fit the plane exactly through random
    minimal samples of 3 features and keep the sample most features agree with.

    Mismatches and features off the ground plane (trees, roofs) are outliers;
    they do not agree with a common plane, the ground features do. Returns the
    inlier mask, or None if no sample is usable."""
    n = len(d)
    idx = rng.integers(0, n, size=(iterations, 3))
    A, b = Phi[idx], d[idx]
    # Drop degenerate samples (repeated or collinear features: tiny triangle area)
    ok = np.abs(np.linalg.det(A)) > 100.0
    if not ok.any():
        return None
    coef = np.linalg.solve(A[ok], b[ok][..., None])[..., 0]          # (k, 3)
    agree = np.abs(d[None, :] - coef @ Phi.T) < threshold            # (k, n)
    return agree[np.argmax(agree.sum(axis=1))]


def fit_disparity_plane(u, v, d, f, baseline=1.0, threshold=0.5, iterations=100, rng=None):
    """Fit d = a v + b u + c (eq. 5.49) and turn the plane normal into roll/pitch.

    u, v are pixel offsets from the principal point (u right, v forward),
    d the disparities and f the focal length in pixels. Outliers are removed
    with RANSAC (threshold [px] on the disparity residual), then the plane is
    fitted to the inliers by linear least squares (eq. 5.51).
    """
    u, v, d = np.asarray(u, float), np.asarray(v, float), np.asarray(d, float)
    if len(d) < 3:
        return None
    rng = np.random.default_rng() if rng is None else rng

    Phi = np.column_stack([v, u, np.ones_like(u)])
    inliers = ransac_plane(Phi, d, threshold, iterations, rng)
    if inliers is None:
        return None
    for _ in range(2):   # refit on all inliers, then re-select them with the refined plane
        if inliers.sum() < 3:
            return None
        # Linear least squares, eq. 5.51: [a b c] = (Phi^T Phi)^-1 Phi^T d
        coef, *_ = np.linalg.lstsq(Phi[inliers], d[inliers], rcond=None)
        residual = d - Phi @ coef
        inliers = np.abs(residual) < threshold
    if inliers.sum() < 3:
        return None

    a, b, c = coef
    n = np.array([a, b, c / f])              # = (B/h) * n, eq. 5.50
    scale = np.linalg.norm(n)                # = B/h
    n = n / scale
    roll = math.atan2(n[1], n[2])            # eq. 5.52
    pitch = -math.asin(np.clip(n[0], -1, 1))
    return PlaneFit(roll, pitch, baseline / scale, int(inliers.sum()),
                    float(np.std(residual[inliers])))
