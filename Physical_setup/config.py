"""
Central configuration for the rotating stereo-camera rig.

Everything that depends on wiring, mechanics or camera settings lives here,
so the other modules never contain magic numbers.
"""
from dataclasses import dataclass, field, asdict
from pathlib import Path

ROOT = Path(__file__).resolve().parent


# --------------------------------------------------------------------------
# Stepper motor: 42HS34DS37 (NEMA 17, 1.8 deg/step) via a STEP/DIR driver
# (e.g. TMC2209). Check the motor label / coil resistance before setting the
# driver current with its potentiometer!
# --------------------------------------------------------------------------
@dataclass
class StepperConfig:
    # BCM GPIO numbers (NOT physical pin numbers)
    step_pin: int = 17
    dir_pin: int = 27
    enable_pin: int | None = 22        # TMC2209 EN is active LOW; None if hard-wired
    enable_active_low: bool = True
    home_switch_pin: int | None = None  # limit/hall switch for homing; None = no homing
    home_switch_active_low: bool = True

    full_steps_per_rev: int = 200       # 1.8 deg motor
    microsteps: int = 16                # must match the driver's MS1/MS2 setting
    gear_ratio: float = 1.0             # motor revs per platform rev (belt/gear)
    invert_direction: bool = False

    max_speed_deg_s: float = 20.0       # platform speed
    accel_deg_s2: float = 40.0          # platform acceleration
    min_pulse_us: float = 3.0           # STEP high time (TMC2209 needs >100 ns)

    # Soft limits for the platform angle (deg) - protects cables
    min_angle_deg: float = -45.0
    max_angle_deg: float = 45.0

    home_speed_deg_s: float = 5.0
    home_offset_deg: float = 0.0        # platform angle when the switch triggers

    gpiochip: int | None = None         # None = auto (0 on new Pi 5 kernels, else 4)

    @property
    def steps_per_platform_rev(self) -> float:
        return self.full_steps_per_rev * self.microsteps * self.gear_ratio

    @property
    def deg_per_step(self) -> float:
        return 360.0 / self.steps_per_platform_rev


# --------------------------------------------------------------------------
# Cameras: 2 x Camera Module 3 (IMX708), software-synchronised
# --------------------------------------------------------------------------
@dataclass
class CameraConfig:
    server_index: int = 0               # camera that acts as sync server
    client_index: int = 1
    size: tuple[int, int] = (1536, 864)  # 2x2 binned mode, fast and full FoV
    sensor_size: tuple[int, int] = (2304, 1296)   # full sensor (2x2 binned); 1536x864 alone is a crop
    framerate: float = 10.0
    exposure_us: int = 3000             # short = less motion blur; add light if dark
    analogue_gain: float = 4.0
    lens_position: float = 1.3          # dioptres = 1 / distance_m (1.3 -> 0.76 m)
    awb_gains: tuple[float, float] | None = (1.8, 1.6)  # None = auto white balance
    use_sync: bool = True
    sync_frames: int = 20               # frames the server waits before "sync ready"
                                        # (libcamera default 100 = 10 s at 10 fps)
    sync_timeout_s: float = 5.0         # extra margin on top of sync_frames / framerate
    max_pair_offset_us: float = 1000.0  # pairs further apart than this are flagged
    # Rotate a camera's image 180 deg, per camera index (camera 0, camera 1). Done by the
    # sensor's readout flips, so the rolling-shutter direction is flipped too. Use it when
    # a camera is mounted upside down relative to the other. Re-calibrate after changing.
    rotate180: tuple[bool, bool] = (False, False)   # flip camera 1 so it matches camera 0
    rotate90_cw: int = 0                            # then turn both images 90 deg clockwise


@dataclass
class RecordConfig:
    data_dir: Path = ROOT / "data"
    image_format: str = "png"           # "png" (lossless) or "jpg" (smaller, lossy)
    save_gray: bool = True              # vision only uses gray: ~2x faster to save, 1/3 smaller
    jpeg_quality: int = 95
    writer_threads: int = 3             # 2 colour-PNG threads could not keep up at 10 Hz on the Pi
    queue_size: int = 100               # pairs buffered before dropping (~10 s at 10 Hz)


@dataclass
class VisionConfig:
    calibration_file: Path = ROOT / "calibration" / "stereo.npz"

    # --- Stereo detection and matching (vision.match_stereo) ---
    max_corners: int = 600              # corners detected in the rectified left image
    corner_quality: float = 0.01
    min_corner_distance_px: int = 15    # spreads features over the image
    matcher: str = "ncc"                # "ncc": 1-D search along the row + sub-pixel refine
                                           # "lk": free 2-D Lucas-Kanade (older, fails on real floors)
    ncc_half_window: int = 7            # patch = 15 x 15 px
    ncc_search_px: int = 40             # +- search around the prior (previous frame / ORB plane)
    ncc_search_global_px: int = 120     # +- search when the prior is one global shift
    ncc_min_score: float = 0.6          # minimum normalised correlation
    ncc_uniqueness: float = 0.03        # best match must beat any other place by this much
    ncc_min_contrast: float = 4.0       # skip flat patches (grey-level std)
    lk_window_px: int = 21              # Lucas-Kanade window
    lk_levels: int = 4                  # pyramid levels ("lk" matcher)
    lk_refine_levels: int = 1           # pyramid levels for the sub-pixel refinement ("ncc")
    fb_max_px: float = 0.5              # forward-backward consistency check
    epipolar_tol_px: float = 1.5        # |y_left - y_right| after rectification
    min_disparity_px: float = 0.2
    max_disparity_px: float = 1000.0
    orb_features: int = 2000            # coarse matching when there is no prior

    # --- Disparity-plane fit (vision.measure_from_features) ---
    min_features: int = 20              # N_min in the report
    ransac_iters: int = 200
    ransac_thresh_px: float = 0.75      # disparity residual for a RANSAC inlier
    min_sigma_d_px: float = 0.05        # lower bound on the residual std used in R_k
    R_floor_deg: tuple[float, float] = (0.0, 0.0)  # extra 1-sigma (roll, pitch) added to
                                        # R_k, e.g. from the Monte Carlo simulation

    # --- Test rig: which attitude angle the stepper drives ---
    rig_axis: str = "roll"              # "roll" (motor axis = body x) or "pitch" (body y)

    # --- tracking.py (not part of the report formulation) ---
    ransac_reproj_px: float = 1.0


@dataclass
class Config:
    stepper: StepperConfig = field(default_factory=StepperConfig)
    camera: CameraConfig = field(default_factory=CameraConfig)
    record: RecordConfig = field(default_factory=RecordConfig)
    vision: VisionConfig = field(default_factory=VisionConfig)

    def to_dict(self) -> dict:
        def conv(o):
            if isinstance(o, Path):
                return str(o)
            if isinstance(o, dict):
                return {k: conv(v) for k, v in o.items()}
            if isinstance(o, (list, tuple)):
                return [conv(v) for v in o]
            return o
        return conv(asdict(self))


CONFIG = Config()