"""
Record a run: the platform sweeps while both cameras capture at 10 Hz.

    python main.py --sweep 30 --cycles 2          # sweep -30..+30 deg twice
    python main.py --no-motor --duration 10       # cameras only
    python main.py --sweep 20 --live              # also print live visual roll/pitch

Everything is saved to data/<timestamp>/:
    frames/000123_0.png, frames/000123_1.png   images (camera 0 / 1)
    frames.csv       per pair: timestamps, sync offset, exposure, file names
    stepper.csv      every motor step: (t_ns, steps)
    groundtruth.csv  platform angle at each frame (interpolated from stepper.csv)
    config.json      settings used for the run

Then analyse it offline (Pi or PC):   python analyze.py data/<timestamp>

Processes:
    stepper   -> own process (precise step timing, see stepper.py)
    cameras   -> libcamera threads, pairs collected here in the main loop
    writing   -> background threads (PNG/JPEG encoding releases the GIL)
    --live    -> vision in a separate process, never blocks capture
"""
from __future__ import annotations

import argparse
import csv
import json
import multiprocessing as mp
import queue
import threading
import time
from concurrent.futures import ProcessPoolExecutor
from datetime import datetime
from pathlib import Path

import cv2
import numpy as np

from config import CONFIG
from timebase import now_ns


# --------------------------------------------------------------------------
class FrameWriter:
    """Writes images in background threads so capture never waits for the disk."""
    def __init__(self, folder: Path, fmt: str, n_threads: int, maxsize: int, jpeg_q: int,
                 gray: bool = True):
        self.folder = folder
        self.fmt = fmt
        self.gray = gray
        self.params = [cv2.IMWRITE_JPEG_QUALITY, jpeg_q] if fmt == "jpg" else \
                      [cv2.IMWRITE_PNG_COMPRESSION, 1]
        self.q: queue.Queue = queue.Queue(maxsize=maxsize)
        self.dropped = 0
        self.errors = 0
        self.threads = [threading.Thread(target=self._run, daemon=True) for _ in range(n_threads)]
        for t in self.threads:
            t.start()

    def names(self, index: int) -> tuple[str, str]:
        return (f"frames/{index:06d}_0.{self.fmt}", f"frames/{index:06d}_1.{self.fmt}")

    def put(self, pair) -> bool:
        try:
            self.q.put_nowait(pair)
            return True
        except queue.Full:
            self.dropped += 1
            return False

    def _run(self) -> None:
        while True:
            pair = self.q.get()
            if pair is None:
                break
            try:
                n0, n1 = self.names(pair.index)
                for name, img in ((n0, pair.img0), (n1, pair.img1)):
                    if self.gray and img.ndim == 3:
                        img = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)   # vision only uses gray
                    if not cv2.imwrite(str(self.folder.parent / name), img, self.params):
                        self.errors += 1
            except Exception as e:                    # never let one frame stop the writer
                self.errors += 1
                print(f"\n[writer] frame {getattr(pair, 'index', '?')} not saved: {e}")
            finally:
                self.q.task_done()

    def close(self, timeout_s: float = 60.0) -> None:
        """Wait until all queued frames are on disk (at most timeout_s), then stop."""
        t_end = time.monotonic() + timeout_s
        while self.q.unfinished_tasks and time.monotonic() < t_end:
            time.sleep(0.1)
        if self.q.unfinished_tasks:
            print(f"\n[writer] WARNING: {self.q.unfinished_tasks} frames still unsaved after "
                  f"{timeout_s:.0f} s")
        for _ in self.threads:
            try:
                self.q.put_nowait(None)
            except queue.Full:
                pass
        for t in self.threads:
            t.join(timeout=2)


_LIVE: dict = {}


def _live_estimate(img0, img1):
    """Runs in a worker process: visual roll/pitch from the disparity plane."""
    from vision import StereoCalibration, estimate_attitude
    if "calib" not in _LIVE:
        _LIVE["calib"] = StereoCalibration.load()
        _LIVE["prior"] = None
    m = estimate_attitude(img0, img1, _LIVE["calib"], prior=_LIVE["prior"])
    _LIVE["prior"] = m.coef if m.valid else None
    return m.valid, m.roll_deg, m.pitch_deg, m.height_m, m.n_inliers


# --------------------------------------------------------------------------
def record(args) -> Path:
    from camera import StereoCamera
    from stepper import Stepper
    from groundtruth import label_frames

    cfg = CONFIG
    run_dir = cfg.record.data_dir / datetime.now().strftime("%Y%m%d_%H%M%S")
    (run_dir / "frames").mkdir(parents=True)
    meta = {"args": vars(args), "config": cfg.to_dict(), "start_ns": now_ns()}
    (run_dir / "config.json").write_text(json.dumps(meta, indent=2, default=str))
    print(f"Recording to {run_dir}")

    writer = FrameWriter(run_dir / "frames", cfg.record.image_format,
                         cfg.record.writer_threads, cfg.record.queue_size,
                         cfg.record.jpeg_quality, cfg.record.save_gray)
    if args.live and not Path(cfg.vision.calibration_file).exists():
        print(f"[live] No calibration at {cfg.vision.calibration_file} - live roll/pitch "
              "disabled. Run: python calibrate.py capture && python calibrate.py compute")
        args.live = False
    # "spawn" starts a fresh Python for the live vision. The default ("fork") copies the
    # running program including libcamera's threads, which can hang the child or shutdown.
    live_pool = ProcessPoolExecutor(1, mp_context=mp.get_context("spawn")) if args.live else None
    live_future = None

    motor = None if args.no_motor else Stepper(log_path=run_dir / "stepper.csv",
                                                dry_run=args.dry_run)
    cam = StereoCamera()
    # frames.csv is written while recording, so nothing is lost if the program is stopped
    fcsv = open(run_dir / "frames.csv", "w", newline="")
    wcsv = csv.writer(fcsv)
    wcsv.writerow(["index", "t0_ns", "t1_ns", "t_ns", "dt_us", "synced", "exposure_us",
                   "gain", "file0", "file1", "stepper_deg_live"])
    rows, offsets = [], []
    t_start = time.monotonic()
    try:
        cam.check_clock()
        if motor:
            motor.home()
            time.sleep(0.5)                   # a few still frames at the start
            motor.sweep(-args.sweep, args.sweep, cycles=args.cycles,
                        speed_deg_s=args.speed, dwell_s=args.dwell)
        motor_done_at = None

        while True:
            pair = cam.capture_pair()
            ok = writer.put(pair)
            f0, f1 = writer.names(pair.index)
            md = pair.meta0
            row = [pair.index, pair.t0_ns, pair.t1_ns, pair.t_ns, f"{pair.dt_us:.1f}",
                   pair.synced, md.get("ExposureTime", ""), md.get("AnalogueGain", ""),
                   f0 if ok else "", f1 if ok else "",
                   f"{motor.angle_deg:.3f}" if motor else ""]
            wcsv.writerow(row)
            if pair.index % 10 == 0:
                fcsv.flush()
            rows.append(row)
            offsets.append(pair.dt_us)

            if live_pool and (live_future is None or live_future.done()):
                if live_future is not None:
                    try:
                        ok_, roll, pitch, h, n_in = live_future.result()
                        print(f"\n  live: roll {roll:6.2f}  pitch {pitch:6.2f} deg  "
                              f"h {h * 100:5.1f} cm  N {n_in}" if ok_ else
                              f"\n  live: too few features (N {n_in})")
                    except Exception as e:
                        print("  live vision failed:", e)
                live_future = live_pool.submit(_live_estimate, pair.img0, pair.img1)

            if pair.index % 10 == 0:
                ang = f"{motor.angle_deg:7.2f} deg" if motor else ""
                print(f"\r frame {pair.index:5d}  offset {pair.dt_us:7.1f} us  {ang}  "
                      f"queue {writer.q.qsize():2d}  dropped {writer.dropped}", end="", flush=True)

            elapsed = time.monotonic() - t_start
            if args.duration and elapsed > args.duration:
                break
            if motor and not motor.busy:
                motor_done_at = motor_done_at or time.monotonic()
                if time.monotonic() - motor_done_at > 0.5:
                    break
    except KeyboardInterrupt:
        print("\nStopped by user")
    finally:
        print("\nStopping: live vision", end="", flush=True)
        if live_pool:
            procs = list((getattr(live_pool, "_processes", None) or {}).values())
            live_pool.shutdown(wait=False, cancel_futures=True)
            for p in procs:                       # don't wait for a busy/stuck worker
                try:
                    p.terminate()
                    p.join(timeout=2)
                except Exception:
                    pass
        print(", cameras", end="", flush=True)
        cam.close()
        if motor:
            print(", motor", end="", flush=True)
            try:
                motor.stop()
            except Exception as e:
                print(f"\n[motor] stop failed: {e}")
            try:
                if not motor.busy:
                    motor.move_to(0.0, wait=True)
            except Exception as e:
                print(f"\n[motor] return-to-zero failed: {e}")
            try:
                motor.close()
            except Exception as e:
                print(f"\n[motor] close failed: {e}")
        print(f", saving {writer.q.unfinished_tasks} queued frames", end="", flush=True)
        writer.close()
        fcsv.close()
        print(" - done")
        if writer.errors:
            print(f"WARNING: {writer.errors} images could not be saved (disk full?)")

    n = len(rows)
    if n > 1:
        dur = (rows[-1][3] - rows[0][3]) / 1e9
        off = np.abs(np.asarray(offsets))
        print(f"\n{n} pairs in {dur:.1f} s = {(n - 1) / dur:.2f} Hz, "
              f"dropped {writer.dropped}, pair offset mean {off.mean():.1f} us / max {off.max():.1f} us")
        bad = int((off > cfg.camera.max_pair_offset_us).sum())
        if bad:
            print(f"WARNING: {bad} pairs exceed {cfg.camera.max_pair_offset_us:.0f} us offset")
    if motor and (run_dir / "stepper.csv").exists():
        print("Ground truth:", label_frames(run_dir))
    return run_dir


if __name__ == "__main__":
    ap = argparse.ArgumentParser(description="Record synchronised stereo frames while the platform moves")
    ap.add_argument("--sweep", type=float, default=20.0, help="sweep +/- this many degrees")
    ap.add_argument("--cycles", type=int, default=2)
    ap.add_argument("--speed", type=float, default=None, help="deg/s (default from config)")
    ap.add_argument("--dwell", type=float, default=1.0, help="pause at each end (s)")
    ap.add_argument("--duration", type=float, default=0, help="stop after N s (0 = when sweep ends)")
    ap.add_argument("--no-motor", action="store_true", help="cameras only")
    ap.add_argument("--dry-run", action="store_true", help="simulate the motor (no GPIO)")
    ap.add_argument("--live", action="store_true", help="print live visual roll/pitch (disparity plane)")
    ap.add_argument("--note", default="", help="free text saved in config.json")
    a = ap.parse_args()
    if a.no_motor and not a.duration:
        a.duration = 10.0
    record(a)
