"""
Synchronised capture from two Camera Module 3s on the Raspberry Pi 5.

Uses Raspberry Pi's software camera synchronisation: camera 0 is the sync
"server", camera 1 the "client". Once synchronised, the frame start times
match within tens of microseconds. Exposure, gain, white balance and focus
are fixed so both cameras behave identically and the calibration stays valid.

Usage:
    from camera import StereoCamera
    with StereoCamera() as cam:
        pair = cam.capture_pair()
        print(pair.dt_us, pair.img0.shape)

Every pair carries the exact sensor timestamps (ns, start of exposure) on the
same clock as the stepper log (see timebase.py).

ReplayCamera offers the same interface for recorded runs, so the main loop
can be tested on a PC without cameras.
"""
from __future__ import annotations

import csv
import time
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from config import CONFIG, CameraConfig
from timebase import now_ns


@dataclass
class FramePair:
    index: int
    img0: np.ndarray
    img1: np.ndarray
    t0_ns: int                    # SensorTimestamp camera 0 (start of exposure)
    t1_ns: int                    # SensorTimestamp camera 1
    synced: bool                  # sync algorithm reported ready
    meta0: dict = field(default_factory=dict, repr=False)
    meta1: dict = field(default_factory=dict, repr=False)

    @property
    def t_ns(self) -> int:
        """Pair timestamp = mid-exposure, averaged over both cameras."""
        exp = self.meta0.get("ExposureTime", 0) * 1000
        return (self.t0_ns + self.t1_ns) // 2 + exp // 2

    @property
    def dt_us(self) -> float:
        return (self.t0_ns - self.t1_ns) / 1000.0


def _sync_enum():
    """The sync controls have moved between libcamera versions - find them."""
    from libcamera import controls
    for ns in (getattr(controls, "rpi", None), controls):
        enum = getattr(ns, "SyncModeEnum", None) if ns is not None else None
        if enum is not None:
            return enum
    return None


class StereoCamera:
    def __init__(self, cfg: CameraConfig = CONFIG.camera):
        from picamera2 import Picamera2
        from libcamera import controls, Transform

        self.cfg = cfg
        self.period_ns = int(1e9 / cfg.framerate)
        self.synced = False
        self._index = 0

        sync = _sync_enum() if cfg.use_sync else None
        if cfg.use_sync and sync is None:
            print("[camera] WARNING: this libcamera has no SyncMode control -> running unsynchronised. "
                  "Update with: sudo apt update && sudo apt full-upgrade")
        self._use_sync = sync is not None

        frame_us = int(1e6 / cfg.framerate)
        common = {
            "FrameDurationLimits": (frame_us, frame_us),
            "AeEnable": False,
            "ExposureTime": cfg.exposure_us,
            "AnalogueGain": cfg.analogue_gain,
            "AfMode": controls.AfModeEnum.Manual,
            "LensPosition": cfg.lens_position,
        }
        if cfg.awb_gains is not None:
            common["AwbEnable"] = False
            common["ColourGains"] = cfg.awb_gains

        self.cams = []
        for idx, role in ((cfg.server_index, "Server"), (cfg.client_index, "Client")):
            cam = Picamera2(idx)
            ctrl = dict(common)
            if self._use_sync:
                ctrl["SyncMode"] = getattr(sync, role)
                if role == "Server" and "SyncFrames" in cam.camera_controls:
                    ctrl["SyncFrames"] = cfg.sync_frames
            conf = cam.create_video_configuration(
                main={"size": cfg.size, "format": "RGB888"},
                sensor={"output_size": cfg.sensor_size, "bit_depth": 10},
                controls=ctrl,
                transform=Transform(hflip=cfg.rotate180[idx], vflip=cfg.rotate180[idx]),
                buffer_count=6,
            )
            cam.configure(conf)
            self.cams.append(cam)

        # Start client first so it is listening when the server starts broadcasting
        self.cams[1].start()
        self.cams[0].start()
        if self._use_sync:
            self._wait_for_sync()

    # ------------------------------------------------------------------
    def _wait_for_sync(self) -> None:
        # The server waits SyncFrames frames (libcamera default 100) before sync is ready
        frames = self.cfg.sync_frames
        if "SyncFrames" not in self.cams[0].camera_controls:
            frames = 100
        t_end = time.monotonic() + frames / self.cfg.framerate + self.cfg.sync_timeout_s
        ready = [False, False]
        while time.monotonic() < t_end and not all(ready):
            for i, cam in enumerate(self.cams):
                md = cam.capture_metadata()
                ready[i] = ready[i] or bool(md.get("SyncReady", False))
        self.synced = all(ready)
        if self.synced:
            print("[camera] Cameras synchronised")
        else:
            print("[camera] WARNING: sync not confirmed within timeout - "
                  "pairs will still be matched by timestamp")
        self._settle()

    def _settle(self, n_good: int = 5, max_pairs: int = 50) -> None:
        """Discard pairs until n_good consecutive pairs are within max_pair_offset_us.
        The client camera can need a few frames after 'SyncReady' to line up, and the
        buffers may still hold older, unsynchronised frames."""
        good = 0
        for k in range(max_pairs):
            img0, md0 = self._grab(0)
            img1, md1 = self._grab(1)
            dt_us = abs(md0["SensorTimestamp"] - md1["SensorTimestamp"]) / 1000
            good = good + 1 if dt_us <= self.cfg.max_pair_offset_us else 0
            if good >= n_good:
                return
        print(f"[camera] WARNING: pairs still more than {self.cfg.max_pair_offset_us:.0f} us "
              f"apart after {max_pairs} pairs")

    def _grab(self, i: int):
        req = self.cams[i].capture_request()
        try:
            img = req.make_array("main")
            md = req.get_metadata()
        finally:
            req.release()
        k = self.cfg.rotate90_cw % 4
        if k:   # software rotation (the Pi can only flip 180 deg in hardware)
            img = np.ascontiguousarray(np.rot90(img, k=-k))
        return img, md

    def capture_pair(self) -> FramePair:
        """Next synchronised frame pair. Blocks for up to one frame period."""
        img0, md0 = self._grab(0)
        img1, md1 = self._grab(1)
        # If one camera delivered an older frame, take the next one from it
        for _ in range(3):
            d = md0["SensorTimestamp"] - md1["SensorTimestamp"]
            if abs(d) <= self.period_ns // 2:
                break
            if d > 0:
                img1, md1 = self._grab(1)
            else:
                img0, md0 = self._grab(0)

        pair = FramePair(self._index, img0, img1,
                         md0["SensorTimestamp"], md1["SensorTimestamp"],
                         self.synced, md0, md1)
        self._index += 1
        return pair

    def check_clock(self) -> float:
        """Latency (ms) between frame timestamp and now. Should be ~20-150 ms.
        A huge or negative value means the clocks do not match."""
        _, md = self._grab(0)
        lat_ms = (now_ns() - md["SensorTimestamp"]) / 1e6
        print(f"[camera] frame -> now latency: {lat_ms:.1f} ms")
        return lat_ms

    def close(self) -> None:
        for cam in self.cams:
            try:
                cam.stop()
                cam.close()
            except Exception:
                pass

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()


class ReplayCamera:
    """Plays back a recorded run (data/<run>/) with the StereoCamera interface."""
    def __init__(self, run_dir: str | Path):
        import cv2
        self._cv2 = cv2
        self.run_dir = Path(run_dir)
        with open(self.run_dir / "frames.csv") as f:
            self.rows = list(csv.DictReader(f))
        self._i = 0
        self.synced = True

    def __len__(self) -> int:
        return len(self.rows)

    def capture_pair(self) -> FramePair:
        if self._i >= len(self.rows):
            raise StopIteration
        r = self.rows[self._i]
        self._i += 1
        img0 = self._cv2.imread(str(self.run_dir / r["file0"]))
        img1 = self._cv2.imread(str(self.run_dir / r["file1"]))
        md = {"ExposureTime": int(float(r.get("exposure_us", 0) or 0))}
        return FramePair(int(r["index"]), img0, img1, int(r["t0_ns"]), int(r["t1_ns"]),
                         r.get("synced", "True") == "True", md, md)

    def __iter__(self):
        while self._i < len(self.rows):
            yield self.capture_pair()

    def close(self) -> None: pass
    def __enter__(self): return self
    def __exit__(self, *exc): pass


if __name__ == "__main__":
    # Quick test on the Pi:  python camera.py
    import cv2
    with StereoCamera() as cam:
        cam.check_clock()
        offsets = []
        for _ in range(20):
            p = cam.capture_pair()
            offsets.append(p.dt_us)
        print(f"Pair offset over 20 frames: mean {np.mean(offsets):.1f} us, "
              f"max |{np.max(np.abs(offsets)):.1f}| us")
        cv2.imwrite("test_cam0.png", p.img0)
        cv2.imwrite("test_cam1.png", p.img1)
        print("Saved test_cam0.png / test_cam1.png")
