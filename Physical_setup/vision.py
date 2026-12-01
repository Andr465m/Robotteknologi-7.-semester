r"""
Vision-aided roll and pitch from the DISPARITY PLANE.

Implements the report section "Attitude from the disparity plane" exactly:

    stereo detection & matching  ->  N features (u_i, v_i, d_i)
    disparity plane              ->  d = a v + b u + c           (eq:dispplane)
    least squares                ->  [a b c]^T = (Phi^T Phi)^-1 Phi^T d,
                                     Phi = [v_i  u_i  1]
    normal                       ->  n_hat = [a, b, c/f] / ||[a, b, c/f]||
    attitude                     ->  phi_vis   = atan2(n_y, n_z)
                                     theta_vis = -arcsin(n_x)      (eq:visangles)

plus what the filter needs around it:
    * RANSAC on (u, v, d) before the least-squares fit (features off the ground plane)
    * R_k: per-frame measurement covariance of [phi_vis, theta_vis], propagated from
      the LS covariance  Cov([a b c]) = s^2 (Phi^T Phi)^-1  plus a constant floor
      (e.g. from the Monte Carlo simulation) for errors with no closed form
    * N_min check (report: frames with fewer features are skipped)
    * h = B / ||[a, b, c/f]||  (not needed for the attitude, reported as a by-product)

Pure functions - numpy + OpenCV only, no Pi hardware - so it runs on any PC.

---------------------------------------------------------------------------
CONVENTIONS (report section "Reference frames")
---------------------------------------------------------------------------
Body frame FRD. Optical axis along body z (down). Baseline along body y,
left camera at y = -B/2, right camera at y = +B/2.

All image quantities are taken in the RECTIFIED LEFT image, relative to the
principal point (c_x, c_y), with the rectified focal length f:

    u = x - c_x          positive towards body +y  (right wing)
    v = c_y - y          positive towards body +x  (FORWARD = towards the image TOP)
    d = x_left - x_right (> 0)

!! v is measured UPWARD. For a real (non-mirrored) camera looking down with the
!! image's right side towards the right wing, pixel rows y increase towards the
!! TAIL. Using v = y - c_y instead would flip the sign of theta_vis. Mount the
!! cameras so the image top points forward (or set R_mount, see below).

Left/right is detected from the calibration, so camera 0 may be either one.
Small mounting errors between the ideal frame above and the true body/IMU frame
can be given as a rotation `R_mount` in the calibration file
(n_body = R_mount @ n_hat). Default: identity.
"""
from __future__ import annotations

from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np

from config import CONFIG, VisionConfig


# ==========================================================================
# Calibration
# ==========================================================================
@dataclass
class StereoCalibration:
    K0: np.ndarray
    D0: np.ndarray
    K1: np.ndarray
    D1: np.ndarray
    R: np.ndarray            # rotation cam0 -> cam1  (X1 = R X0 + T)
    T: np.ndarray            # translation cam0 -> cam1 (metres)
    size: tuple[int, int]    # (width, height)
    R_mount: np.ndarray = field(default_factory=lambda: np.eye(3))
    # filled by prepare()
    R0: np.ndarray | None = None
    R1: np.ndarray | None = None
    P0: np.ndarray | None = None
    P1: np.ndarray | None = None
    maps0: tuple | None = None
    maps1: tuple | None = None
    f: float = 0.0           # rectified focal length (px)
    cx: float = 0.0          # rectified principal point (same for both cameras)
    cy: float = 0.0
    B: float = 0.0           # baseline (m)
    cam0_is_left: bool = True

    @classmethod
    def load(cls, path: str | Path = CONFIG.vision.calibration_file) -> "StereoCalibration":
        z = np.load(path)
        c = cls(z["K0"], z["D0"], z["K1"], z["D1"], z["R"], z["T"].reshape(3, 1),
                tuple(int(v) for v in z["size"]),
                z["R_mount"] if "R_mount" in z.files else np.eye(3))
        c.prepare()
        return c

    def save(self, path: str | Path, **extra) -> None:
        np.savez(path, K0=self.K0, D0=self.D0, K1=self.K1, D1=self.D1, R=self.R,
                 T=self.T, size=np.array(self.size), R_mount=self.R_mount, **extra)

    def prepare(self) -> None:
        rel_deg = float(np.degrees(np.linalg.norm(cv2.Rodrigues(self.R)[0])))
        if rel_deg > 20.0:
            raise ValueError(
                f"The calibration says the cameras are rotated {rel_deg:.0f} deg relative to each "
                "other. Both must have the same orientation. If one is upside down, set "
                "config.camera.rotate180 for it and re-calibrate (calibrate.py capture --fresh).")
        self.R0, self.R1, self.P0, self.P1, _, _, _ = cv2.stereoRectify(
            self.K0, self.D0, self.K1, self.D1, self.size, self.R, self.T,
            flags=cv2.CALIB_ZERO_DISPARITY, alpha=0)
        if abs(self.P1[1, 3]) > abs(self.P1[0, 3]):
            raise ValueError("Baseline is vertical in the image - the report assumes the "
                             "baseline along image u (body y). Rotate the cameras 90 deg.")
        self.maps0 = cv2.initUndistortRectifyMap(self.K0, self.D0, self.R0, self.P0,
                                                 self.size, cv2.CV_16SC2)
        self.maps1 = cv2.initUndistortRectifyMap(self.K1, self.D1, self.R1, self.P1,
                                                 self.size, cv2.CV_16SC2)
        self.f = float(self.P0[0, 0])
        self.cx = float(self.P0[0, 2])
        self.cy = float(self.P0[1, 2])
        self.B = float(abs(self.P1[0, 3]) / self.P1[0, 0])
        # P1[0,3] = f * Tx_rect; Tx_rect < 0 means camera 1 is to the right of camera 0
        self.cam0_is_left = bool(self.P1[0, 3] < 0)


def to_gray(img: np.ndarray) -> np.ndarray:
    return img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)


def rectify_left_right(img0, img1, calib: StereoCalibration):
    """Rectified grayscale (left, right) images, whichever camera is left."""
    r0 = cv2.remap(to_gray(img0), *calib.maps0, cv2.INTER_LINEAR)
    r1 = cv2.remap(to_gray(img1), *calib.maps1, cv2.INTER_LINEAR)
    return (r0, r1) if calib.cam0_is_left else (r1, r0)


# ==========================================================================
# Stereo detection and matching -> (u, v, d)
# ==========================================================================
@dataclass
class StereoFeatures:
    u: np.ndarray            # px, relative to c_x, towards body +y
    v: np.ndarray            # px, relative to c_y, towards body +x (image top)
    d: np.ndarray            # px, disparity x_left - x_right
    x_left: np.ndarray       # rectified pixel coordinates in the left image (for plots)
    y_left: np.ndarray

    def __len__(self) -> int:
        return len(self.d)


_orb_cache: dict = {}
_sift_cache: dict = {}


def _orb(n: int):
    if n not in _orb_cache:
        _orb_cache[n] = cv2.ORB_create(nfeatures=n)
    return _orb_cache[n]


def detect_points(gray, cfg: VisionConfig = CONFIG.vision) -> np.ndarray:
    """Feature points (N, 2) in pixels, strongest first, at least min_corner_distance_px
    apart and at most max_corners. cfg.detector: "sift" or "shi_tomasi"."""
    if cfg.detector == "shi_tomasi":
        pts = cv2.goodFeaturesToTrack(gray, cfg.max_corners, cfg.corner_quality,
                                      cfg.min_corner_distance_px, blockSize=7)
        return np.empty((0, 2), np.float32) if pts is None else pts.reshape(-1, 2)
    if cfg.detector != "sift":
        raise ValueError(f"Unknown detector {cfg.detector!r} (use 'sift' or 'shi_tomasi')")
    if cfg.sift_contrast not in _sift_cache:
        _sift_cache[cfg.sift_contrast] = cv2.SIFT_create(contrastThreshold=cfg.sift_contrast)
    kps = sorted(_sift_cache[cfg.sift_contrast].detect(gray, None), key=lambda k: -k.response)
    # Same spacing rule as goodFeaturesToTrack: keep the strongest, drop close neighbours
    r = max(int(cfg.min_corner_distance_px), 1)
    cells: dict = {}
    out = []
    for k in kps:
        x, y = k.pt
        cx, cy = int(x // r), int(y // r)
        if any((x - px) ** 2 + (y - py) ** 2 < r * r
               for i in (cx - 1, cx, cx + 1) for j in (cy - 1, cy, cy + 1)
               for px, py in cells.get((i, j), ())):
            continue
        cells.setdefault((cx, cy), []).append((x, y))
        out.append((x, y))
        if len(out) >= cfg.max_corners:
            break
    return np.array(out, np.float32).reshape(-1, 2)


def _coarse_matches(left, right, cfg: VisionConfig):
    """ORB matches that satisfy the epipolar constraint - only used to get a
    first disparity guess when no prior plane is available."""
    orb = _orb(cfg.orb_features)
    kl, dl = orb.detectAndCompute(left, None)
    kr, dr = orb.detectAndCompute(right, None)
    if dl is None or dr is None or len(kl) < 8 or len(kr) < 8:
        return None
    m = cv2.BFMatcher(cv2.NORM_HAMMING, crossCheck=True).match(dl, dr)
    if not m:
        return None
    pl = np.float32([kl[i.queryIdx].pt for i in m])
    pr = np.float32([kr[i.trainIdx].pt for i in m])
    d = pl[:, 0] - pr[:, 0]
    ok = (np.abs(pl[:, 1] - pr[:, 1]) < 2.0) & (d > cfg.min_disparity_px) & \
         (d < cfg.max_disparity_px)
    return pl[ok], d[ok]


def _to_uv(x, y, calib: StereoCalibration):
    return x - calib.cx, calib.cy - y


def global_disparity(left, right, cfg: VisionConfig = CONFIG.vision) -> float | None:
    """One disparity for the whole image pair by phase correlation of downscaled images.
    Needs no feature matches, so it also works where ORB matching fails."""
    s = 0.25
    a = cv2.resize(left, None, fx=s, fy=s, interpolation=cv2.INTER_AREA).astype(np.float32)
    b = cv2.resize(right, None, fx=s, fy=s, interpolation=cv2.INTER_AREA).astype(np.float32)
    win = cv2.createHanningWindow((a.shape[1], a.shape[0]), cv2.CV_32F)
    (dx, dy), response = cv2.phaseCorrelate(a, b, win)
    d = -dx / s                         # right image content is shifted left by d
    if response < 0.02 or not (cfg.min_disparity_px < d < cfg.max_disparity_px):
        return None
    return float(d)


def disparity_prior(left, right, calib: StereoCalibration, cfg: VisionConfig = CONFIG.vision):
    """Rough disparity plane [a, b, c] and how far to search around it (px).
    1) plane through ORB matches on the same row, 2) one global shift (phase correlation)."""
    coarse = _coarse_matches(left, right, cfg)
    if coarse is not None and len(coarse[1]) >= 8:
        cu, cv_ = _to_uv(coarse[0][:, 0], coarse[0][:, 1], calib)
        fit = ransac_plane(cu, cv_, coarse[1], thresh_px=2.0, iters=200)
        if fit is not None and int(fit[1].sum()) >= 8:
            return fit[0], cfg.ncc_search_px
    d = global_disparity(left, right, cfg)
    if d is not None:
        return np.array([0.0, 0.0, d]), cfg.ncc_search_global_px
    return None, 0


def _parabola_peak(m1, m0, p1) -> float:
    """Sub-pixel offset of a peak from three samples (left, centre, right)."""
    den = m1 - 2 * m0 + p1
    return 0.0 if abs(den) < 1e-9 else float(np.clip(0.5 * (m1 - p1) / den, -0.5, 0.5))


def match_stereo(left, right, calib: StereoCalibration, cfg: VisionConfig = CONFIG.vision,
                 prior: np.ndarray | None = None) -> StereoFeatures:
    """Features (cfg.detector) in the rectified left image, located in the right image.

    Default ("ncc"): each feature's patch is searched ALONG ITS ROW in the right image
    (normalised cross-correlation, +-2 rows of slack) around the disparity predicted by a
    prior plane, with a sub-pixel peak fit. cfg.lk_refine = True adds a short
    Lucas-Kanade refinement step (off by default). After
    rectification a match can only lie on the same row, so this 1-D search does not
    wander off to similar-looking texture like a free 2-D search can.

    prior: [a, b, c] from the previous frame (fast, robust at 10 Hz). Without it, a prior
    is estimated from ORB matches or, failing that, a global phase correlation.
    """
    if cfg.matcher == "lk":
        return _match_stereo_lk(left, right, calib, cfg, prior)
    empty = StereoFeatures(*(np.empty(0),) * 5)
    pts = detect_points(left, cfg)
    if len(pts) < 3:
        return empty
    pts = np.round(pts).astype(int)
    if prior is not None:
        search = cfg.ncc_search_px
    else:
        prior, search = disparity_prior(left, right, calib, cfg)
        if prior is None:
            return empty

    H, W = left.shape
    r = cfg.ncc_half_window
    sy = int(np.ceil(cfg.epipolar_tol_px)) + 1           # rows of slack around the row
    xl, xr_list, yr_list, keep = [], [], [], []
    for i, (x, y) in enumerate(pts):
        u, v = x - calib.cx, calib.cy - y
        dg = prior[0] * v + prior[1] * u + prior[2]
        xc = int(round(x - dg))
        x0, x1 = xc - search - r, xc + search + r + 1
        y0, y1 = y - r - sy, y + r + sy + 1
        if x - r < 0 or x + r + 1 > W or x0 < 0 or x1 > W or y0 < 0 or y1 > H:
            continue
        T = left[y - r:y + r + 1, x - r:x + r + 1]
        if T.std() < cfg.ncc_min_contrast:
            continue
        R = cv2.matchTemplate(right[y0:y1, x0:x1], T, cv2.TM_CCOEFF_NORMED)
        ry, rx = np.unravel_index(int(np.argmax(R)), R.shape)
        score = float(R[ry, rx])
        if score < cfg.ncc_min_score or rx == 0 or rx == R.shape[1] - 1:
            continue                                     # weak, or peak at the search edge
        R2 = R.copy()
        R2[:, max(0, rx - 3):rx + 4] = -1
        if float(R2.max()) > score - cfg.ncc_uniqueness:  # another place looks just as good
            continue
        dx = _parabola_peak(R[ry, rx - 1], R[ry, rx], R[ry, rx + 1])
        dy = _parabola_peak(R[ry - 1, rx], R[ry, rx], R[ry + 1, rx]) if 0 < ry < R.shape[0] - 1 else 0.0
        xl.append((x, y))
        xr_list.append(x0 + r + rx + dx)
        yr_list.append(y0 + r + ry + dy)
        keep.append(i)
    if not keep:
        return empty

    pl = np.array(xl, np.float32)
    pr = np.column_stack([xr_list, yr_list]).astype(np.float32)
    final = pr                                           # NCC match (parabola sub-pixel)
    if cfg.lk_refine:
        # sub-pixel refinement starting AT the 1-D match (only fine pyramid levels)
        lk = dict(winSize=(cfg.lk_window_px, cfg.lk_window_px), maxLevel=cfg.lk_refine_levels,
                  criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 40, 0.005))
        p_r, st, _ = cv2.calcOpticalFlowPyrLK(left, right, pl.reshape(-1, 1, 2), pr.reshape(-1, 1, 2).copy(),
                                              flags=cv2.OPTFLOW_USE_INITIAL_FLOW, **lk)
        p_b, st_b, _ = cv2.calcOpticalFlowPyrLK(right, left, p_r, pl.reshape(-1, 1, 2).copy(),
                                                flags=cv2.OPTFLOW_USE_INITIAL_FLOW, **lk)
        p_r = p_r.reshape(-1, 2)
        fb = np.linalg.norm(p_b.reshape(-1, 2) - pl, axis=1)
        lk_ok = (st.ravel() == 1) & (st_b.ravel() == 1) & (fb < cfg.fb_max_px) & \
            (np.linalg.norm(p_r - pr, axis=1) < 1.5)
        final = np.where(lk_ok[:, None], p_r, pr)            # LK if it agrees, else the 1-D match
    d = pl[:, 0] - final[:, 0]
    ok = (np.abs(final[:, 1] - pl[:, 1]) < cfg.epipolar_tol_px) & \
        (d > cfg.min_disparity_px) & (d < cfg.max_disparity_px)
    u0, v0 = _to_uv(pl[:, 0], pl[:, 1], calib)
    return StereoFeatures(u0[ok].astype(np.float64), v0[ok].astype(np.float64),
                          d[ok].astype(np.float64), pl[ok, 0], pl[ok, 1])


def _match_stereo_lk(left, right, calib: StereoCalibration, cfg: VisionConfig = CONFIG.vision,
                     prior: np.ndarray | None = None) -> StereoFeatures:
    """Previous method (config matcher = "lk"): free 2-D Lucas-Kanade from a prior plane."""
    empty = StereoFeatures(*(np.empty(0),) * 5)
    pts = detect_points(left, cfg)
    if len(pts) < 3:
        return empty
    pts = pts.astype(np.float32)
    u0, v0 = _to_uv(pts[:, 0], pts[:, 1], calib)
    if prior is None:
        prior, _ = disparity_prior(left, right, calib, cfg)
        if prior is None:
            prior = np.zeros(3)
    d_guess = np.clip(prior[0] * v0 + prior[1] * u0 + prior[2], 0, cfg.max_disparity_px)
    init = pts.copy()
    init[:, 0] -= d_guess
    lk = dict(winSize=(cfg.lk_window_px, cfg.lk_window_px), maxLevel=cfg.lk_levels,
              criteria=(cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 40, 0.005))
    p_r, st, _ = cv2.calcOpticalFlowPyrLK(left, right, pts.reshape(-1, 1, 2),
                                          init.reshape(-1, 1, 2),
                                          flags=cv2.OPTFLOW_USE_INITIAL_FLOW, **lk)
    p_b, st_b, _ = cv2.calcOpticalFlowPyrLK(right, left, p_r, pts.reshape(-1, 1, 2).copy(),
                                            flags=cv2.OPTFLOW_USE_INITIAL_FLOW, **lk)
    p_r = p_r.reshape(-1, 2)
    fb = np.linalg.norm(p_b.reshape(-1, 2) - pts, axis=1)
    d = pts[:, 0] - p_r[:, 0]
    ok = ((st.ravel() == 1) & (st_b.ravel() == 1) & (fb < cfg.fb_max_px) &
          (np.abs(p_r[:, 1] - pts[:, 1]) < cfg.epipolar_tol_px) &
          (d > cfg.min_disparity_px) & (d < cfg.max_disparity_px))
    return StereoFeatures(u0[ok].astype(np.float64), v0[ok].astype(np.float64),
                          d[ok].astype(np.float64), pts[ok, 0], pts[ok, 1])


# ==========================================================================
# Disparity plane  d = a v + b u + c
# ==========================================================================
def design_matrix(u, v) -> np.ndarray:
    """Phi = [v_i  u_i  1]  (report notation)."""
    return np.column_stack([v, u, np.ones_like(u)])


RANSAC_MIN_DET = 100.0      # px^2, see ransac_inliers


def ransac_inliers(Phi, d, thresh_px: float, iters: int,
                   rng: np.random.Generator) -> np.ndarray | None:
    """Inlier mask of the best plane through random 3-feature samples, or None.
    All samples are solved and scored at once (no Python loop)."""
    idx = rng.integers(0, len(d), size=(iters, 3))
    A, b = Phi[idx], d[idx]
    # |det| = 2 x triangle area in the image (px^2): drops repeated / near-collinear samples
    ok = np.abs(np.linalg.det(A)) > RANSAC_MIN_DET
    if not ok.any():
        return None
    coef = np.linalg.solve(A[ok], b[ok][..., None])[..., 0]
    agree = np.abs(d[None, :] - coef @ Phi.T) < thresh_px
    return agree[np.argmax(agree.sum(axis=1))]


def ransac_plane(u, v, d, thresh_px: float, iters: int,
                 rng: np.random.Generator | None = None):
    """Robust disparity plane. Returns (coef, inlier_mask) or None.

    RANSAC, then twice: least-squares refit on the inliers and re-selection of the
    inliers with the refined plane. coef is the second refit; the mask is selected with it.
    """
    u, v, d = (np.asarray(x, dtype=np.float64) for x in (u, v, d))
    if len(d) < 3:
        return None
    rng = np.random.default_rng(0) if rng is None else rng   # fixed seed: repeatable results
    Phi = design_matrix(u, v)
    inl = ransac_inliers(Phi, d, thresh_px, iters, rng)
    if inl is None:
        return None
    for _ in range(2):
        if inl.sum() < 3:
            return None
        coef, *_ = np.linalg.lstsq(Phi[inl], d[inl], rcond=None)
        inl = np.abs(d - Phi @ coef) < thresh_px
    if inl.sum() < 3:
        return None
    return coef, inl


# ==========================================================================
# Plane -> normal -> roll / pitch
# ==========================================================================
def plane_to_normal(coef: np.ndarray, f: float, R_mount: np.ndarray | None = None) -> np.ndarray:
    """n_hat = [a, b, c/f] / ||[a, b, c/f]||   (body frame, pointing down)."""
    m = np.array([coef[0], coef[1], coef[2] / f], dtype=np.float64)
    n = m / np.linalg.norm(m)
    return n if R_mount is None else R_mount @ n


def normal_to_roll_pitch(n: np.ndarray) -> tuple[float, float]:
    """phi_vis = atan2(n_y, n_z),  theta_vis = -arcsin(n_x)   (radians)."""
    return float(np.arctan2(n[1], n[2])), float(-np.arcsin(np.clip(n[0], -1.0, 1.0)))


def expected_normal(roll: float, pitch: float) -> np.ndarray:
    """n = R^T [0 0 1]^T = [-sin(theta), sin(phi)cos(theta), cos(phi)cos(theta)]  (eq:normal)."""
    return np.array([-np.sin(pitch), np.sin(roll) * np.cos(pitch), np.cos(roll) * np.cos(pitch)])


def attitude_jacobian(coef: np.ndarray, f: float, R_mount: np.ndarray | None = None) -> np.ndarray:
    """d[phi, theta] / d[a, b, c]  (2x3), by central differences."""
    J = np.zeros((2, 3))
    for k in range(3):
        h = 1e-6 * max(abs(coef[k]), 1e-3)
        cp, cm = coef.copy(), coef.copy()
        cp[k] += h
        cm[k] -= h
        J[:, k] = (np.array(normal_to_roll_pitch(plane_to_normal(cp, f, R_mount))) -
                   np.array(normal_to_roll_pitch(plane_to_normal(cm, f, R_mount)))) / (2 * h)
    return J


# ==========================================================================
# Full measurement for the EKF
# ==========================================================================
@dataclass
class AttitudeMeasurement:
    valid: bool                       # enough features -> use in the EKF update
    roll: float = np.nan              # phi_vis  (rad)
    pitch: float = np.nan             # theta_vis (rad)
    R: np.ndarray = field(default_factory=lambda: np.full((2, 2), np.nan))  # rad^2
    coef: np.ndarray = field(default_factory=lambda: np.full(3, np.nan))    # [a, b, c]
    normal: np.ndarray = field(default_factory=lambda: np.full(3, np.nan))  # body frame
    height_m: float = np.nan          # h = B / ||[a, b, c/f]||
    n_features: int = 0               # matched stereo features
    n_inliers: int = 0                # N used in the LS fit
    sigma_d_px: float = np.nan        # residual disparity std of the fit
    spread_u_px: float = np.nan       # std of u over inliers (feature spread)
    spread_v_px: float = np.nan
    features: StereoFeatures | None = field(default=None, repr=False)
    inliers: np.ndarray | None = field(default=None, repr=False)

    @property
    def y(self) -> np.ndarray:
        """Measurement vector y_k = [phi_vis, theta_vis]^T (rad)."""
        return np.array([self.roll, self.pitch])

    @property
    def roll_deg(self) -> float:
        return float(np.degrees(self.roll))

    @property
    def pitch_deg(self) -> float:
        return float(np.degrees(self.pitch))

    @property
    def sigma_deg(self) -> np.ndarray:
        """1-sigma of [roll, pitch] in degrees, from R."""
        return np.degrees(np.sqrt(np.diag(self.R)))


def measure_from_features(feat: StereoFeatures, calib: StereoCalibration,
                          cfg: VisionConfig = CONFIG.vision,
                          rng: np.random.Generator | None = None) -> AttitudeMeasurement:
    """RANSAC + LS disparity-plane fit on (u, v, d) -> roll, pitch and R_k."""
    out = AttitudeMeasurement(valid=False, n_features=len(feat), features=feat)
    if len(feat) < max(cfg.min_features, 3):
        return out
    rs = ransac_plane(feat.u, feat.v, feat.d, cfg.ransac_thresh_px, cfg.ransac_iters, rng)
    if rs is None:
        return out
    coef, inl = rs
    n_in = int(inl.sum())
    out.inliers, out.n_inliers = inl, n_in
    if n_in < max(cfg.min_features, 3):
        return out

    u, v, d = feat.u[inl], feat.v[inl], feat.d[inl]
    Phi = design_matrix(u, v)
    r = d - Phi @ coef
    s = float(np.sqrt(r @ r / max(n_in - 3, 1)))    # residual std of the inliers
    s = max(s, cfg.min_sigma_d_px)               # never trust the fit more than this
    cov_abc = s ** 2 * np.linalg.inv(Phi.T @ Phi)   # Cov([a b c]) = s^2 (Phi^T Phi)^-1

    n = plane_to_normal(coef, calib.f, calib.R_mount)
    roll, pitch = normal_to_roll_pitch(n)
    J = attitude_jacobian(coef, calib.f, calib.R_mount)
    R_floor = np.diag(np.radians(cfg.R_floor_deg) ** 2)
    out.valid = True
    out.roll, out.pitch = roll, pitch
    out.R = J @ cov_abc @ J.T + R_floor
    out.coef, out.normal = coef, n
    out.height_m = float(calib.B / np.linalg.norm([coef[0], coef[1], coef[2] / calib.f]))
    out.sigma_d_px = s
    out.spread_u_px, out.spread_v_px = float(np.std(u)), float(np.std(v))
    return out


def estimate_attitude(img0, img1, calib: StereoCalibration,
                      cfg: VisionConfig = CONFIG.vision,
                      prior: np.ndarray | None = None) -> AttitudeMeasurement:
    """One stereo pair (raw images from camera 0 and 1) -> visual roll and pitch.

    prior: coef [a, b, c] of the previous valid frame (optional, speeds up matching).
    """
    left, right = rectify_left_right(img0, img1, calib)
    feat = match_stereo(left, right, calib, cfg, prior)
    return measure_from_features(feat, calib, cfg)


# ==========================================================================
# Helpers for experiments / the report
# ==========================================================================
def synthetic_disparities(roll: float, pitch: float, h: float, B: float, f: float,
                          u: np.ndarray, v: np.ndarray) -> np.ndarray:
    """d = B/h (n_x v + n_y u + n_z f) for a level ground plane (eq:dispplane)."""
    n = expected_normal(roll, pitch)
    return B / h * (n[0] * v + n[1] * u + n[2] * f)