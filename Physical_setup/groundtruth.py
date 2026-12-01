"""
Ground truth: the platform angle at any timestamp, from the stepper log.

The stepper process logs (t_ns, steps) for every step and at the start/end of
each move. Interpolating that log at a frame's mid-exposure timestamp gives
the platform angle at the moment the image was taken.

Limitation: this is the COMMANDED angle. If the motor skips steps (too fast,
too much load, too little current) the log is wrong without warning. Keep
speeds/accelerations moderate and re-home between runs.

Usage:
    gt = GroundTruth("data/<run>/stepper.csv")
    angles = gt.angle_at(frame_timestamps_ns)
"""
from __future__ import annotations

import csv
from pathlib import Path

import numpy as np


MIN_PAUSE_S = 0.2                     # a longer gap between two steps is a pause


def _hold_during_pauses(t_ns: np.ndarray, deg: np.ndarray):
    """Older logs have no row at the start of a move, only after its first step. Add one,
    a normal step time before that step, so the angle stays constant during a pause."""
    dt = np.diff(t_ns)
    moved = np.diff(deg) != 0
    if not moved.any():
        return t_ns, deg
    step_ns = int(np.median(dt[moved]))
    k = np.flatnonzero(moved & (dt > max(3 * step_ns, MIN_PAUSE_S * 1e9)))
    return (np.insert(t_ns, k + 1, t_ns[k + 1] - step_ns),
            np.insert(deg, k + 1, deg[k]))


class GroundTruth:
    def __init__(self, stepper_csv: str | Path):
        t, s, dps = [], [], []
        with open(stepper_csv) as f:
            for row in csv.DictReader(f):
                t.append(int(row["t_ns"]))
                s.append(int(row["steps"]))
                dps.append(float(row["deg_per_step"]))
        if not t:
            raise ValueError(f"Empty stepper log: {stepper_csv}")
        order = np.argsort(np.asarray(t, dtype=np.int64), kind="stable")
        self.t_ns = np.asarray(t, dtype=np.int64)[order]
        self.deg = (np.asarray(s, dtype=np.float64) * np.asarray(dps))[order]
        self.t_ns, self.deg = _hold_during_pauses(self.t_ns, self.deg)
        self._t0 = self.t_ns[0]
        self._t = (self.t_ns - self._t0).astype(np.float64)

    @property
    def t_start_ns(self) -> int:
        return int(self.t_ns[0])

    @property
    def t_end_ns(self) -> int:
        return int(self.t_ns[-1])

    def angle_at(self, t_ns) -> np.ndarray:
        """Platform angle (deg) at the given timestamp(s). NaN outside the log."""
        x = (np.asarray(t_ns, dtype=np.int64) - self._t0).astype(np.float64)
        return np.interp(x, self._t, self.deg, left=np.nan, right=np.nan)

    def speed_at(self, t_ns, window_ms: float = 20.0) -> np.ndarray:
        """Angular speed (deg/s) around the timestamp(s) - useful to flag motion blur."""
        t = np.asarray(t_ns, dtype=np.int64)
        h = int(window_ms * 1e6 / 2)
        return (self.angle_at(t + h) - self.angle_at(t - h)) / (2 * h / 1e9)


def label_frames(run_dir: str | Path) -> Path:
    """Add ground truth to a recorded run -> data/<run>/groundtruth.csv"""
    run_dir = Path(run_dir)
    gt = GroundTruth(run_dir / "stepper.csv")
    with open(run_dir / "frames.csv") as f:
        rows = list(csv.DictReader(f))
    t = np.array([int(r["t_ns"]) for r in rows], dtype=np.int64)
    ang, spd = gt.angle_at(t), gt.speed_at(t)
    out = run_dir / "groundtruth.csv"
    with open(out, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["index", "t_ns", "gt_deg", "gt_speed_deg_s"])
        for r, a, v in zip(rows, ang, spd):
            w.writerow([r["index"], r["t_ns"], f"{a:.5f}", f"{v:.3f}"])
    return out


if __name__ == "__main__":
    import sys
    if len(sys.argv) != 2:
        print("Usage: python groundtruth.py data/<run>")
        sys.exit(1)
    print("Wrote", label_frames(sys.argv[1]))
