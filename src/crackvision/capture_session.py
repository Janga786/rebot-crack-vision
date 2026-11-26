"""crackvision.capture_session — dropout-safe live capture from the D405 (CLI: scripts/capture_live.py).

    ./env.sh python scripts/capture_live.py --session bench1                 # until Ctrl-C, 5 frames/s saved
    ./env.sh python scripts/capture_live.py --session arm1 --seconds 120     # stop by itself after 2 minutes
    ./env.sh python scripts/capture_live.py --session bench1 --all-frames --frames 300
    ./env.sh python scripts/capture_live.py --session dry --replay data/recordings/<session> --loop --seconds 20

Why: on the first real crack run (2026-10-30) the D405's cable fell out of its socket twice while the wrist
moved, and the frames of those captures were lost. This tool assumes the camera can disconnect at any moment:

  - Frames go to disk as they arrive: colour PNG, 16-bit depth PNG (aligned to colour) and a JSON sidecar per
    frame, under data/captures/<session>/run_NNN/. Every file is written under .tmp/ and then linked to its final
    name, so a crash, a kill or a pulled cable never leaves a half-written file, and a saved file is never
    rewritten or deleted. A new invocation with the same --session makes the next run_NNN.
  - The camera is a `crackvision.resilient_camera.ResilientCamera`: when it drops, the tool logs the dropout
    (console, events.jsonl), retries with backoff, and resumes in the same run folder with the frame numbering
    continuing, until Ctrl-C, --frames or --seconds.
  - The USB link is printed at the start and after every reconnect. USB 2.x gets a banner on stderr and is
    recorded in session.json and events.jsonl (a reseated cable can come back as USB 2).
  - PNG encoding runs on worker threads behind a bounded queue (writing PNGs inside the capture loop dropped
    camera frames on 2026-10-22). A frame that finds the queue full is skipped, counted and reported.
    --save-fps (default 5) keeps the disk from filling: 30 frames/s is about 30 MB/s.
  - If the arm runner publishes its measured pose (run-trajectory.sh ... --state-file, schema rebot.arm_state/1),
    each saved frame carries the pose read at that moment, else `"arm_state": null`. The state file is the only
    arm interface: this module never opens the motor bus and never commands anything.
  - A live preview (MJPEG on http://127.0.0.1:8091/, this env's OpenCV has no window) shows the stream with the
    crack model + crack gate overlay (accepted components red, rejected yellow), the connection state, the USB
    link, the saved-frame count and the dropout count. The model runs in its own thread on the newest frame;
    capture and saving never wait for it, and a model that cannot load only costs the overlay.

A run folder is a superset of a `crackvision.recording` session (same session.json keys, same file names and
sidecar keys), so `RecordingReader`, `ReplaySource` and `camera.py ... --replay DIR` read it as it is.
docs/camera/CAPTURE_LIVE.md has the commands, the folder layout and what each console message means.
"""

from __future__ import annotations

import argparse
import json
import logging
import os
import platform
import queue
import re
import shutil
import signal
import sys
import threading
import time
from dataclasses import dataclass
from http.server import ThreadingHTTPServer
from pathlib import Path
from typing import Any, Callable

import numpy as np
from PIL import Image

from crackvision import camera_pipeline as cp
from crackvision import d405_live as dl
from crackvision.config import Config, ConfigError, add_common_args, load_config
from crackvision.crack_trace import read_state
from crackvision.logging_setup import (EXIT_OK, EXIT_PRECONDITION, EXIT_RUNTIME, EXIT_USAGE, RunSummary,
                                       setup_logging, utc_stamp)
from crackvision.recording import SCHEMA_VERSION, CaptureFrame, _write_depth_png
from crackvision.resilient_camera import DEFAULT_BACKOFF_S, ResilientCamera, d405_opener, utc_iso

TOOL = "capture_live"
RUN_SCHEMA = "crackvision.capture_run/1"
FRAME_SCHEMA = "crackvision.capture_frame/1"
DEFAULT_STATE_FILE = Path.home() / "rebot_setup" / "runs" / "arm_state.json"
DEFAULT_PORT = 8091                 # camera.py live uses 8090
DEFAULT_SAVE_FPS = 5.0
DEFAULT_WORKERS = 4                 # 4 threads encode about 60 frame pairs/s at 848x480 (measured 2026-11-04)
DEFAULT_QUEUE = 64                  # frames waiting for a writer thread: at most about 130 MB of RAM at 848x480
DEFAULT_MIN_FREE_GB = 5.0
MB_PER_FRAME_848x480 = 1.0          # colour + depth PNG at level 1 (data/recordings/preflight_20261030T184653Z: 0.97)
ARM_STATE_MAX_AGE_S = 0.5           # the runner publishes about 20 times a second
TMP_DIR = ".tmp"
GIL_SWITCH_INTERVAL_S = 0.0005      # Python's default 5 ms lets the model and PNG threads hold the capture thread up
READ_SLICE_S = 0.25                 # how long one read() may sleep while the camera is away (stop is checked between)
OVERLAY_MAX_LAG_S = 1.5             # a mask older than this is not drawn on the current frame
_NAME_RE = re.compile(r"^[A-Za-z0-9][A-Za-z0-9._-]{0,79}$")
_RUN_RE = re.compile(r"^run_(\d{3,})$")
_STUCK: dict[str, threading.Thread | None] = {"thread": None}   # a camera thread still inside librealsense at exit


# ---- run folders -------------------------------------------------------------------------------------------

def captures_root(cfg: Config) -> Path:
    return cfg.root / "data" / "captures"


def valid_session_name(name: str) -> bool:
    """Letters, digits, '.', '_' and '-', starting with a letter or digit: a single folder name, never a path."""
    return bool(_NAME_RE.match(name)) and not _RUN_RE.match(name)


def existing_runs(session_dir: Path) -> list[int]:
    if not session_dir.is_dir():
        return []
    return sorted(int(m.group(1)) for p in session_dir.iterdir() if (m := _RUN_RE.match(p.name)))


def next_run_dir(root: Path, session: str) -> Path:
    """Create and return <root>/<session>/run_NNN, one past the highest run that exists. An earlier run is
    never reused or touched: the folder is made with an exclusive mkdir."""
    if not valid_session_name(session):
        raise ValueError(f"bad session name {session!r}: use letters, digits, '.', '_' or '-'")
    base = Path(root) / session
    base.mkdir(parents=True, exist_ok=True)
    while True:
        run = base / f"run_{max(existing_runs(base), default=0) + 1:03d}"
        try:
            run.mkdir()
            return run
        except FileExistsError:            # another process took the number just now
            continue


# ---- atomic files ------------------------------------------------------------------------------------------

def _fsync_path(path: Path) -> None:
    fd = os.open(path, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def _commit(tmp: Path, final: Path) -> None:
    """Give a finished temp file its final name, atomically, and never over an existing file."""
    try:
        os.link(tmp, final)                # atomic; FileExistsError if `final` is there
    except FileExistsError:
        raise
    except OSError:                        # a filesystem without hard links
        if final.exists():
            raise FileExistsError(f"{final} already exists") from None
        os.rename(tmp, final)
        return
    os.unlink(tmp)


def write_json_atomic(path: Path, doc: dict[str, Any], tmp_dir: Path) -> None:
    """Write (or replace) a small JSON file so that readers only ever see a complete one."""
    tmp = tmp_dir / f"{path.name}.{os.getpid()}.{threading.get_ident()}.tmp"
    tmp.write_text(json.dumps(doc, indent=2, default=str) + "\n", encoding="utf-8")
    os.replace(tmp, path)


class EventLog:
    """events.jsonl: one JSON object per line, append-only, flushed and fsynced per event."""

    def __init__(self, path: Path) -> None:
        self.path = Path(path)
        self._lock = threading.Lock()
        self._fh = open(self.path, "a", encoding="utf-8")

    def write(self, doc: dict[str, Any]) -> dict[str, Any]:
        line = json.dumps(doc, default=str)
        with self._lock:
            if not self._fh.closed:
                self._fh.write(line + "\n")
                self._fh.flush()
                try:
                    os.fsync(self._fh.fileno())
                except OSError:
                    pass
        return doc

    def emit(self, event: str, **fields: Any) -> dict[str, Any]:
        return self.write({"event": event, "t_utc": utc_iso(time.time()), **fields})

    def close(self) -> None:
        with self._lock:
            self._fh.close()


# ---- frame writer ------------------------------------------------------------------------------------------

@dataclass
class FrameJob:
    index: int                          # the saved-frame number = the file name
    frame: CaptureFrame
    sidecar: dict[str, Any]             # everything of frames/NNNNNN.json except "files"


class FrameWriter:
    """Writes frames on worker threads behind a bounded queue.

    Layout under `run_dir` (the names of crackvision.recording, so RecordingReader reads a run):
        color/NNNNNN_color.png   uint8 RGB, lossless
        depth/NNNNNN_depth.png   uint16 z16 units aligned to colour, lossless 16-bit (recording._write_depth_png)
        frames/NNNNNN.json       the sidecar; written last, it marks the frame complete
    Each file is written under .tmp/ and then hard-linked to its final name: the three folders only ever hold
    complete files, and an existing file is never replaced. `submit` never blocks: False = the queue is full."""

    def __init__(self, run_dir: Path, *, workers: int = DEFAULT_WORKERS, queue_size: int = DEFAULT_QUEUE,
                 compress_level: int | None = cp.RECORD_PNG_LEVEL, fsync: bool = False,
                 on_error: Callable[[FrameJob, Exception], None] | None = None) -> None:
        self.run_dir = Path(run_dir)
        self.tmp_dir = self.run_dir / TMP_DIR
        for name in ("color", "depth", "frames", TMP_DIR):
            (self.run_dir / name).mkdir(parents=True, exist_ok=True)
        self.compress_level, self.fsync, self._on_error = compress_level, fsync, on_error
        self._queue: queue.Queue[FrameJob | None] = queue.Queue(maxsize=max(1, int(queue_size)))
        self._lock = threading.Lock()
        self._closed = False
        self.written = 0
        self.failed = 0
        self.abandoned = 0
        self._threads = [threading.Thread(target=self._work, name=f"png-writer-{i}", daemon=True)
                         for i in range(max(1, int(workers)))]
        for t in self._threads:
            t.start()

    @property
    def pending(self) -> int:
        """Frames queued or being written."""
        return self._queue.unfinished_tasks

    def submit(self, job: FrameJob) -> bool:
        if self._closed:
            raise RuntimeError("FrameWriter is closed")
        try:
            self._queue.put_nowait(job)
            return True
        except queue.Full:
            return False

    def _work(self) -> None:
        while True:
            job = self._queue.get()
            try:
                if job is None:
                    return
                self.write(job)
                with self._lock:
                    self.written += 1
            except Exception as exc:  # noqa: BLE001 — a full disk must not kill the worker
                with self._lock:
                    self.failed += 1
                if self._on_error is not None:
                    self._on_error(job, exc)
            finally:
                self._queue.task_done()

    def write(self, job: FrameJob) -> Path:
        """Write one frame now, in the calling thread. Returns the sidecar path."""
        stem = f"{job.index:06d}"
        rel = (f"color/{stem}_color.png", f"depth/{stem}_depth.png", f"frames/{stem}.json")
        finals = [self.run_dir / r for r in rel]
        for final in finals:
            if final.exists():
                raise FileExistsError(f"{final} already exists: a saved frame is never overwritten")
        tmps = [self.tmp_dir / Path(r).name for r in rel]
        try:
            Image.fromarray(job.frame.color_rgb).save(tmps[0], **({} if self.compress_level is None
                                                                 else {"compress_level": int(self.compress_level)}))
            _write_depth_png(job.frame.depth_u16, tmps[1], self.compress_level)
            sidecar = {**job.sidecar, "files": {"color": rel[0], "depth": rel[1]}}
            tmps[2].write_text(json.dumps(sidecar, indent=2, default=str) + "\n", encoding="utf-8")
            if self.fsync:
                for tmp in tmps:
                    _fsync_path(tmp)
            for tmp, final in zip(tmps, finals):       # the sidecar last
                _commit(tmp, final)
            if self.fsync:
                for folder in {f.parent for f in finals}:
                    _fsync_path(folder)
        finally:
            for tmp in tmps:                           # only ever our own temp files
                try:
                    tmp.unlink()
                except OSError:
                    pass
        return finals[2]

    def close(self) -> None:
        """Write everything still queued, then stop the workers."""
        if self._closed:
            return
        self._closed = True
        for _ in self._threads:
            self._queue.put(None)
        for t in self._threads:
            t.join()

    def abandon(self) -> int:
        """Drop what is still queued (a second Ctrl-C). Returns how many frames were not written."""
        self._closed = True
        dropped = 0
        while True:
            try:
                job = self._queue.get_nowait()
            except queue.Empty:
                break
            dropped += job is not None
            self._queue.task_done()
        self.abandoned += dropped
        for _ in self._threads:
            try:
                self._queue.put_nowait(None)
            except queue.Full:
                break
        return dropped


class SaveRate:
    """Which frames --save-fps keeps: one every 1/save_fps seconds of the frames' host clock, with half a
    camera frame of tolerance so that 5 of 30 frames/s is exactly every sixth frame. save_fps <= 0, or at
    least the camera's rate, keeps every frame. A clock that jumps (a dropout, a looping replay) restarts it."""

    def __init__(self, save_fps: float, camera_fps: float = 30.0) -> None:
        camera_fps = float(camera_fps) if camera_fps and camera_fps > 0 else 30.0
        self.every_frame = save_fps <= 0 or save_fps >= camera_fps
        self.period = 0.0 if self.every_frame else 1.0 / float(save_fps)
        self.tolerance = 0.5 / camera_fps
        self._next: float | None = None
        self._last: float | None = None

    def due(self, t_s: float) -> bool:
        if self.every_frame:
            return True
        backwards = self._last is not None and t_s < self._last
        self._last = t_s
        if self._next is None or backwards:
            self._next = t_s + self.period
            return True
        if t_s < self._next - self.tolerance:
            return False
        self._next += self.period
        if self._next <= t_s:                           # fell behind (a gap in the stream)
            self._next = t_s + self.period
        return True


# ---- arm state (read-only) ---------------------------------------------------------------------------------

class ArmStateReader:
    """The arm pose the runner publishes to its --state-file, read-only. `read` returns the published document
    (positions_rad, velocity_rad_s, segment_kind, wall_time_ns, ...) plus `age_s`, or None when the file is
    absent, malformed or older than `max_age_s` (crack_trace.read_state: a stale pose is never used)."""

    def __init__(self, path: Path | None, max_age_s: float = ARM_STATE_MAX_AGE_S) -> None:
        self.path = None if path is None else Path(path).expanduser()
        self.max_age_ns = int(max_age_s * 1e9)

    def read(self, wall_ns: int | None = None) -> dict[str, Any] | None:
        if self.path is None:
            return None
        wall_ns = time.time_ns() if wall_ns is None else wall_ns
        state = read_state(self.path, not_before_ns=wall_ns - self.max_age_ns)
        if state is None or not isinstance(state.get("positions_rad"), list):
            return None
        return {**state, "age_s": round((wall_ns - int(state["wall_time_ns"])) / 1e9, 4)}

    def describe(self) -> str:
        if self.path is None:
            return "off (--no-arm-state)"
        if not self.path.is_file():
            return f"{self.path}: not there (frames will carry arm_state: null until the runner publishes it)"
        state = self.read()
        if state is not None:
            return f"{self.path}: live (age {state['age_s']:.2f} s, segment {state.get('segment_kind')})"
        age_s = time.time() - self.path.stat().st_mtime
        age = (f"{age_s:.0f} s" if age_s < 120 else f"{age_s / 3600:.1f} h" if age_s < 172800
               else f"{age_s / 86400:.0f} days")
        return (f"{self.path}: stale (last written {age} ago; frames will carry arm_state: null until the runner "
                "publishes it again)")


# ---- the run -----------------------------------------------------------------------------------------------

class _Shared:
    """What the capture thread hands to the preview and model threads."""

    def __init__(self, overlay_on: bool) -> None:
        self.lock = threading.Lock()
        self.frame: CaptureFrame | None = None
        self.frame_t = 0.0                        # time.monotonic() when the capture loop received it
        self.seq = 0
        self.overlay_on = overlay_on
        self.model_state = "off"                  # off | loading | ready | unavailable: <why>
        self.model: dict[str, Any] = {}           # frame_t, result, ms of the newest finished model pass


def usb_banner(usb: str, streaming: bool) -> str:
    lines = [(f"WARNING: THE D405 IS ON A USB {usb} LINK. IT NEEDS USB 3." if usb[:1].isdigit() else
              f"WARNING: THE D405 DOES NOT REPORT A USB 3 LINK (it says '{usb}'). IT NEEDS USB 3."),
             ("The camera is streaming, but USB 2 means reduced modes, possible frame loss and overexposed colour."
              if streaming else "The camera is attached but does not deliver the requested streams on this link."),
             "Reseat the cable: camera end first, then push the host end in quickly and firmly.",
             "Rear USB 3 port, no hub, USB 3 Micro-B cable. The tool keeps running and re-checks after a reconnect.",
             "This is recorded in session.json (usb.warnings) and events.jsonl."]
    width = max(len(s) for s in lines) + 4
    return "\n".join(["", "#" * width, *(f"# {s.ljust(width - 4)} #" for s in lines), "#" * width, ""])


class CaptureRun:
    """One run folder: the camera, the writer, the event log and the counters. `capture_loop` is the capture
    thread; `status()` and `session_doc()` are safe from any thread."""

    def __init__(self, cfg: Config, args: argparse.Namespace, logger: logging.Logger, run_dir: Path,
                 open_fn: Callable[[], Any], *, source: str, requested: dict[str, Any], pace_fps: float = 0.0) -> None:
        self.cfg, self.args, self.log = cfg, args, logger
        self.run_dir = run_dir
        self.session, self.run_name = run_dir.parent.name, run_dir.name
        self.run_id = f"{self.session}/{self.run_name}"
        self.source, self.requested = source, requested
        self.pace_s = 1.0 / pace_fps if pace_fps > 0 else 0.0
        self.stop = threading.Event()
        self.done = threading.Event()
        self.end_reason: str | None = None
        self.fatal: str | None = None

        self.save_fps = 0.0 if args.all_frames else float(args.save_fps)
        self.rate = SaveRate(self.save_fps, float(requested.get("fps") or 30))
        self.arm = ArmStateReader(None if args.no_arm_state else args.state_file, args.state_max_age)
        self.events = EventLog(run_dir / "events.jsonl")
        self.writer = FrameWriter(run_dir, workers=args.workers, queue_size=args.queue, compress_level=args.png_level,
                                  fsync=args.fsync, on_error=self._write_error)
        self.shared = _Shared(overlay_on=not (args.no_overlay or args.no_model or args.no_preview))
        self.cam = ResilientCamera(open_fn, log=logger, backoff_s=args.backoff, frame_timeout_s=args.frame_timeout,
                                   on_event=self._camera_event, sleep=self.stop.wait, attempt_events=True)

        self._lock = threading.Lock()              # session.json writes and the lists below
        self.created_utc = utc_iso(time.time())
        self.t_start = time.monotonic()
        self.captured = 0
        self.enqueued = 0
        self.skipped = 0
        self.hw_missed = 0
        self.with_arm_state = 0
        self.connections: list[dict[str, Any]] = []
        self.usb_warnings: list[dict[str, Any]] = []
        self.capture_fps: float | None = None
        self.down_since: float | None = self.t_start      # monotonic; None while connected
        self.last_arm_age_s: float | None = None
        self._next_index = 0
        self._last_conn: int | None = None
        self._last_number: int | None = None
        self._last_frame_mono: float | None = None
        self._skip_burst: list[int] = []
        self._write_errors_unreported = 0
        self._last_write_error = ""
        self._next_second = self.t_start + 1.0
        self._next_status = self.t_start + float(args.status_s)
        self._last_banner: tuple[str, bool] | None = None
        self._saving = True
        self._final = False                               # the final session.json is written
        self._pace_next = 0.0
        self._stall_reported = False

    # ---- camera events (called inside cam.read(), in the capture thread) -------------------------------------

    def _camera_event(self, doc: dict[str, Any]) -> None:
        event = doc["event"]
        self.events.write({**doc, "run_id": self.run_id})
        if event in ("connected", "reconnected"):
            self.down_since = None
            self._last_banner = None
            self._last_frame_mono = time.monotonic()      # frame_age_s counts from the connection
            info = self.cam.session_info or {}
            entry = {"connection": doc["connection"], "t_utc": doc["t_utc"], "usb_type": doc.get("usb_type"),
                     "usb3": doc.get("usb3"), "first_capture_index": self.captured, "session_info": info}
            with self._lock:
                previous = self.connections[-1]["session_info"] if self.connections else None
                self.connections.append(entry)
            dev = info.get("device") or {}
            usb = doc.get("usb_type")
            print(f"camera {'RECONNECTED' if event == 'reconnected' else 'connected'}: {dev.get('name', 'unknown')} "
                  f"serial {dev.get('serial')} firmware {dev.get('firmware')}, USB {usb} "
                  f"({'OK' if doc.get('usb3') else 'NOT USB 3' if usb is not None else 'link unknown'})"
                  + (f", after {doc['down_s']:.1f} s down" if event == "reconnected" else ""), flush=True)
            if previous is not None:
                changed = [k for k in ("color_intrinsics", "depth_scale_m_per_unit", "color", "depth")
                           if previous.get(k) != info.get(k)]
                if changed:
                    self.log.warning("the camera came back with different %s: frames of connection %d are not "
                                     "comparable pixel for pixel with earlier ones", ", ".join(changed),
                                     doc["connection"])
                    self.events.emit("calibration_changed", run_id=self.run_id, connection=doc["connection"],
                                     changed=changed)
        elif event == "dropout":
            self.down_since = time.monotonic()
        elif event == "usb2_warning":
            with self._lock:
                self.usb_warnings.append({k: doc.get(k) for k in ("t_utc", "usb_type", "streaming", "connection")})
            key = (str(doc.get("usb_type")), bool(doc.get("streaming")))
            if key != self._last_banner:               # once per state, not once per retry
                self._last_banner = key
                print(usb_banner(*key), file=sys.stderr, flush=True)
        if event != "connect_failed":
            self.write_session()

    def _write_error(self, job: FrameJob, exc: Exception) -> None:
        with self._lock:
            self._write_errors_unreported += 1
            self._last_write_error = f"frame {job.index}: {type(exc).__name__}: {exc}"

    # ---- capture ---------------------------------------------------------------------------------------------

    def request_stop(self, reason: str) -> None:
        if self.end_reason is None:
            self.end_reason = reason
        self.stop.set()

    def capture_loop(self) -> None:
        try:
            with self.cam as cam:
                if not cam.connected and not cam.exhausted:
                    print("no camera yet (the reason is in the line above). Waiting for it; Ctrl-C stops.", flush=True)
                while not self.stop.is_set():
                    frame = cam.read(timeout_s=READ_SLICE_S)
                    if self.stop.is_set():      # a read that returns after the stop: the writer may be closed
                        break
                    if frame is not None:
                        self._on_frame(frame)
                        if self.args.frames and self.enqueued >= self.args.frames:
                            self.request_stop(f"--frames {self.args.frames} reached")
                        elif self.pace_s:                       # a replay plays at its recorded rate
                            now = time.monotonic()
                            self._pace_next = max(self._pace_next + self.pace_s, now)
                            self.stop.wait(self._pace_next - now)
                    elif cam.exhausted:
                        self.request_stop("the replay ended")
                    self._tick()
        except Exception as exc:  # noqa: BLE001 — report it; what is on disk stays valid
            self.fatal = f"{type(exc).__name__}: {exc}"
            self.log.exception("the capture loop failed")
            self.request_stop(f"error: {self.fatal}")
        finally:
            self.stop.set()
            self.done.set()

    def _on_frame(self, frame: CaptureFrame) -> None:
        wall_ns = time.time_ns()
        mono = time.monotonic()
        self.captured += 1
        conn = frame.extra.get("connection")
        if conn == self._last_conn and self._last_number is not None:
            self.hw_missed += max(0, frame.color_frame_number - self._last_number - 1)
        if self._last_frame_mono is not None and conn == self._last_conn and mono > self._last_frame_mono:
            self.capture_fps = cp._ema(self.capture_fps, 1.0 / (mono - self._last_frame_mono))
        self._last_conn, self._last_number, self._last_frame_mono = conn, frame.color_frame_number, mono
        with self.shared.lock:
            self.shared.frame, self.shared.frame_t, self.shared.seq = frame, mono, self.shared.seq + 1
        if not self._saving or not self.rate.due(frame.host_monotonic_ns / 1e9):
            return
        arm = self.arm.read(wall_ns)
        self.last_arm_age_s = None if arm is None else arm["age_s"]
        job = FrameJob(self._next_index, frame, self._sidecar(self._next_index, frame, wall_ns, arm))
        if self.writer.submit(job):
            self._next_index += 1
            self.enqueued += 1
            self.with_arm_state += arm is not None
        else:
            self.skipped += 1
            self._skip_burst.append(frame.frame_index)

    def _sidecar(self, index: int, frame: CaptureFrame, wall_ns: int, arm: dict[str, Any] | None) -> dict[str, Any]:
        return {
            "schema": FRAME_SCHEMA,
            "schema_version": SCHEMA_VERSION,
            "run_id": self.run_id,
            "session": self.session,
            "run": self.run_name,
            "frame_index": index,                                 # the saved-frame number = the file name
            "capture_index": frame.frame_index,                   # counts every frame the camera delivered
            "connection": frame.extra.get("connection"),          # session.json "connections"
            "color_timestamp": frame.color_timestamp,             # device time, seconds
            "color_timestamp_domain": frame.color_timestamp_domain,
            "depth_timestamp": frame.depth_timestamp,
            "depth_timestamp_domain": frame.depth_timestamp_domain,
            "color_frame_number": frame.color_frame_number,
            "depth_frame_number": frame.depth_frame_number,
            "host_monotonic_ns": frame.host_monotonic_ns,         # taken when the frame left the camera driver
            "host_wall_time_ns": wall_ns,                         # taken when the capture loop received it
            "host_wall_utc": utc_iso(wall_ns / 1e9),
            "usb_type": self.cam.usb_type,
            "arm_state": arm,
            "extra": dict(frame.extra),
        }

    def _tick(self) -> None:
        now = time.monotonic()
        if self.args.seconds and now - self.t_start >= self.args.seconds:
            self.request_stop(f"--seconds {self.args.seconds:g} reached")
        if now < self._next_second:
            return
        self._next_second = now + 1.0
        self.report_losses()
        free = shutil.disk_usage(self.run_dir).free
        if self._saving and free < self.args.min_free_gb * 1e9:
            self._saving = False
            self.log.error("DISK LOW: %.1f GB free, below --min-free-gb %g: stopping the capture", free / 1e9,
                           self.args.min_free_gb)
            self.events.emit("disk_low", run_id=self.run_id, free_gb=round(free / 1e9, 2))
            self.fatal = f"disk low ({free / 1e9:.1f} GB free)"
            self.request_stop("disk low")
        if now >= self._next_status:
            self._next_status = now + float(self.args.status_s)
            self.log.info(self.status_line())
            self.write_session()

    def report_losses(self) -> None:
        """Frames skipped (queue full) and frames that failed to write since the last call: one console line and
        one event each, at most once a second, and once more at the end of the run."""
        if self._skip_burst:
            burst, self._skip_burst = self._skip_burst, []
            self.log.warning("WRITER QUEUE FULL: %d frame(s) skipped (capture index %d..%d), %d skipped in total. "
                             "The disk or the PNG encoding is slower than --save-fps: lower it or raise --workers.",
                             len(burst), burst[0], burst[-1], self.skipped)
            self.events.emit("frames_skipped", run_id=self.run_id, reason="writer queue full", count=len(burst),
                             capture_index_first=burst[0], capture_index_last=burst[-1], skipped_total=self.skipped)
        with self._lock:
            errors, self._write_errors_unreported = self._write_errors_unreported, 0
            last_error = self._last_write_error
        if errors:
            self.log.error("WRITE ERROR: %d frame(s) could not be written (%s); %d in total", errors, last_error,
                           self.writer.failed)
            self.events.emit("write_error", run_id=self.run_id, count=errors, last=last_error,
                             failed_total=self.writer.failed)

    # ---- reporting -------------------------------------------------------------------------------------------

    def frame_age_s(self) -> float | None:
        """Seconds since the last frame of the open connection (None while disconnected or before its first)."""
        last = self._last_frame_mono
        return None if last is None or not self.cam.connected else time.monotonic() - last

    def watch_stall(self) -> None:
        """Main thread, a few times a second: say once when a connected camera has stopped delivering. The
        capture thread cannot say it: it is blocked in librealsense until that reports the camera gone."""
        age = self.frame_age_s()
        if age is None or age <= self.args.frame_timeout + 1.0 or self.pace_s:
            self._stall_reported = False
        elif not self._stall_reported:
            self._stall_reported = True
            self.log.warning("NO FRAMES for %.0f s: the camera stopped answering. librealsense reports it gone within "
                             "about 20 s; the tool then logs the dropout and reconnects by itself.", age)

    def status(self) -> dict[str, Any]:
        cam = self.cam
        now = time.monotonic()
        usb = cam.usb_type
        down = self.down_since
        age = self.frame_age_s()
        if self.done.is_set():
            state = "ended"
        elif cam.connected:
            state = "stalled" if age is not None and age > 1.0 and not self.pace_s else "live"
        else:
            state = "disconnected" if cam.connections else "waiting"
        with self.shared.lock:
            overlay, model_state, model = self.shared.overlay_on, self.shared.model_state, dict(self.shared.model)
        return {
            "run_id": self.run_id, "state": state, "connected": cam.connected, "usb_type": usb,
            "usb3": None if usb is None else dl.usb_is_3(usb), "elapsed_s": round(now - self.t_start, 1),
            "captured": self.captured, "capture_fps": None if self.capture_fps is None else round(self.capture_fps, 1),
            "saved": self.writer.written, "queued": self.writer.pending, "skipped_queue_full": self.skipped,
            "write_errors": self.writer.failed, "camera_frames_missed": self.hw_missed,
            "dropouts": len(cam.dropouts), "connections": cam.connections,
            "down_s": None if down is None or cam.connected else round(now - down, 1),
            "frame_age_s": None if age is None else round(age, 1),
            "retry_in_s": cam.retry_in_s, "last_error": cam.last_error if not cam.connected else None,
            "save_fps": "all" if self.rate.every_frame else self.save_fps,
            "arm_state": "off" if self.arm.path is None else "live" if self.last_arm_age_s is not None else "none",
            "arm_state_age_s": self.last_arm_age_s,
            "overlay": overlay, "model": model_state, "model_ms": model.get("ms"),
            "accepted": model.get("accepted"), "candidates": model.get("candidates"),
        }

    def status_line(self) -> str:
        s = self.status()
        head = {"live": "LIVE", "stalled": f"NO FRAMES {s['frame_age_s'] or 0:.0f} s",
                "disconnected": f"DISCONNECTED {s['down_s'] or 0:.0f} s", "waiting": "WAITING FOR CAMERA",
                "ended": "ENDED"}[s["state"]]
        return (f"[{s['elapsed_s']:6.0f} s] {head} | USB {s['usb_type'] or '?'} | captured {s['captured']}"
                + (f" ({s['capture_fps']:.1f} fps)" if s["capture_fps"] else "")
                + f" | saved {s['saved']} | queue {s['queued']} | skipped {s['skipped_queue_full']}"
                + f" | dropouts {s['dropouts']} | arm state {s['arm_state']}")

    def session_doc(self, status: str = "running") -> dict[str, Any]:
        with self._lock:
            connections = [dict(c) for c in self.connections]
            usb_warnings = list(self.usb_warnings)
        info = connections[-1]["session_info"] if connections else {}
        usb = self.cam.usb_type
        return {
            "schema": RUN_SCHEMA,
            "schema_version": SCHEMA_VERSION,
            "session": self.session,
            "run": self.run_name,
            "run_id": self.run_id,
            "status": status,                       # "running" with no live process = the tool was killed
            "end_reason": self.end_reason,
            "created_utc": self.created_utc,
            "updated_utc": utc_iso(time.time()),
            "tool": TOOL,
            "argv": list(sys.argv),
            "host": {"hostname": platform.node(), "kernel": platform.release(), "pid": os.getpid()},
            "source": self.source,
            "requested": self.requested,
            "save": {"save_fps": "all" if self.rate.every_frame else self.save_fps,
                     "png_compress_level": self.args.png_level, "workers": self.args.workers,
                     "queue_size": self.args.queue, "fsync": bool(self.args.fsync)},
            "arm_state_file": None if self.arm.path is None else str(self.arm.path),
            # the keys of a crackvision.recording session, from the newest connection (null before the first)
            "device": info.get("device"),
            "color": info.get("color"),
            "depth": info.get("depth"),
            "color_intrinsics": info.get("color_intrinsics"),
            "depth_scale_m_per_unit": info.get("depth_scale_m_per_unit"),
            "extrinsics_depth_to_color": info.get("extrinsics_depth_to_color"),
            "aligned_to": info.get("aligned_to", "color") if info else None,
            "frame_count": self.writer.written,
            "usb": {"type": usb, "usb3": None if usb is None else dl.usb_is_3(usb), "warnings": usb_warnings},
            "connections": connections,
            "dropouts": self.cam.dropouts,
            "counts": {"captured": self.captured, "saved": self.writer.written, "queued": self.writer.pending,
                       "skipped_queue_full": self.skipped, "write_errors": self.writer.failed,
                       "not_written_at_exit": self.writer.abandoned, "camera_frames_missed": self.hw_missed,
                       "with_arm_state": self.with_arm_state, "dropouts": len(self.cam.dropouts),
                       "connections": self.cam.connections},
        }

    def write_session(self, status: str = "running") -> None:
        try:
            doc = self.session_doc(status)
            with self._lock:
                if self._final:                           # a camera thread that returns after the end
                    return
                self._final = status != "running"
                write_json_atomic(self.run_dir / "session.json", doc, self.run_dir / TMP_DIR)
        except OSError as exc:
            self.log.error("could not write session.json: %s", exc)


# ---- crack model + preview ---------------------------------------------------------------------------------

def model_loop(run: CaptureRun, tta: bool) -> None:
    """The crack model + crack gate on the newest frame, in its own thread. Loading happens here too, so the
    capture starts at once; a model that cannot load leaves the tool capturing without the overlay."""
    shared, log = run.shared, run.log
    try:
        from crackvision import crack_filter as cf
        from crackvision.live_predictor import LivePredictor
        predictor = LivePredictor(run.cfg, tta=tta)
        params = cf.FilterParams.from_config(run.cfg)
    except Exception as exc:  # noqa: BLE001 — no GPU, weights missing, an import that fails
        why = f"{type(exc).__name__}: {exc}"
        with shared.lock:
            shared.model_state = f"unavailable: {why}"
        log.warning("CRACK MODEL NOT AVAILABLE (%s): capturing without the overlay", why)
        run.events.emit("model_unavailable", run_id=run.run_id, error=why)
        return
    with shared.lock:
        shared.model_state = "ready"
    log.info("crack model loaded (%s): overlay available", getattr(predictor, "device", "?"))
    seen, failures = -1, 0
    while not run.stop.is_set():
        with shared.lock:
            frame, frame_t, seq, wanted = shared.frame, shared.frame_t, shared.seq, shared.overlay_on
        if not wanted or frame is None or seq == seen:
            run.stop.wait(0.1 if not wanted else 0.005)
            continue
        seen = seq
        try:
            t0 = time.monotonic()
            prob = predictor.predict_probs(frame.color_rgb)
            depth, scale, intr = cp.frame_depth(frame, run.cam.session_info or {})
            result = cf.analyse(prob, params, gray=cf.to_gray(frame.color_rgb), depth_u16=depth, depth_scale=scale,
                                intrinsics=intr)
            ms = 1000 * (time.monotonic() - t0)
        except Exception as exc:  # noqa: BLE001 — keep the capture and the view alive
            failures += 1
            if failures in (1, 10, 100):
                log.warning("the crack model failed on a frame (%d so far): %s: %s", failures, type(exc).__name__, exc)
            run.stop.wait(0.5)
            continue
        with shared.lock:
            shared.model = {"frame_t": frame_t, "result": result, "ms": round(ms, 1),
                            "accepted": result.summary.get("accepted_components"),
                            "candidates": result.summary.get("candidate_components")}


_PAGE = """<!doctype html><html><head><meta charset="utf-8"><title>D405 capture</title>
<style>body{margin:0;background:#111;color:#ddd;font:14px system-ui}header{padding:8px 12px;display:flex;gap:14px;
align-items:center;flex-wrap:wrap}img{max-width:100%;display:block}button{font:inherit;padding:4px 10px}
.bad{color:#f66;font-weight:700}.warn{color:#fb4;font-weight:700}.ok{color:#8d8}</style></head><body>
<header><b>D405 capture</b><button id="t" onclick="fetch('/toggle').then(r=>r.json()).then(show)">overlay</button>
<span id="c"></span><span id="u"></span><span id="n"></span><span id="m"></span></header><img src="/stream">
<script>
function set(id,text,cls){var e=document.getElementById(id);e.textContent=text;e.className=cls||'';}
function show(j){
  var live=j.state=='live';
  set('c',live?'LIVE':j.state=='ended'?'ENDED':j.state=='waiting'?'WAITING FOR CAMERA':j.state=='stalled'?
      'NO FRAMES '+(j.frame_age_s||0)+' s':'DISCONNECTED '+(j.down_s||0)+' s',live?'ok':'bad');
  set('u','USB '+(j.usb_type||'?'),j.usb3?'ok':'warn');
  set('n','saved '+j.saved+' | queued '+j.queued+' | dropouts '+j.dropouts+' | skipped '+j.skipped_queue_full
      +' | write errors '+j.write_errors+' | arm state '+j.arm_state+' | '+j.run_id,
      (j.skipped_queue_full||j.write_errors)?'warn':'');
  set('m','model: '+j.model+(j.model_ms?' ('+j.model_ms+' ms, accepted '+j.accepted+'/'+j.candidates+')':''));
  document.getElementById('t').textContent='overlay: '+(j.overlay?'ON':'OFF');
}
function poll(){fetch('/status').then(r=>r.json()).then(show).catch(function(){set('c','capture tool not reachable','bad');});}
setInterval(poll,1000);poll();
</script></body></html>"""


def make_handler(state: cp._LiveState, run: CaptureRun):
    """camera_pipeline's MJPEG handler (/stream, /stats) plus this tool's page, /status and /toggle."""
    base = cp._make_handler(state, run.cfg, {})

    class Handler(base):
        def do_GET(self) -> None:  # noqa: N802
            path, _, query = self.path.partition("?")
            if path == "/":
                return self._send(200, "text/html", _PAGE.encode())
            if path == "/status":
                return self._send(200, "application/json", json.dumps(run.status()).encode())
            if path == "/toggle":
                with run.shared.lock:
                    wanted = {"on=1": True, "on=0": False}.get(query, not run.shared.overlay_on)
                    run.shared.overlay_on = wanted
                return self._send(200, "application/json", json.dumps(run.status()).encode())
            if path == "/snapshot":           # the base handler's is camera.py live's; this tool saves frames itself
                return self._send(404, "text/plain", b"not available: frames are saved by the capture itself")
            self.path = path
            return super().do_GET()
    return Handler


def render_view(cv2: Any, run: CaptureRun, alpha: float) -> bytes | None:
    """The current frame with the overlay (if on and fresh) and the HUD, as JPEG."""
    s = run.status()
    with run.shared.lock:
        frame, frame_t, overlay_on = run.shared.frame, run.shared.frame_t, run.shared.overlay_on
        model = dict(run.shared.model)
    if frame is None:
        rgb = np.zeros((int(run.requested.get("height") or 480), int(run.requested.get("width") or 848), 3), np.uint8)
    else:
        rgb = frame.color_rgb
        result = model.get("result")                      # of a frame up to OVERLAY_MAX_LAG_S older than this one
        if (overlay_on and result is not None and s["connected"]
                and frame_t - model["frame_t"] <= OVERLAY_MAX_LAG_S and result.candidate.shape == rgb.shape[:2]):
            from crackvision import crack_filter as cf
            rgb = cf.overlay(rgb, result, alpha=alpha)
    bgr = np.ascontiguousarray(rgb[:, :, ::-1])
    live = s["state"] == "live"
    if not live:
        bgr = (bgr * 0.35).astype(np.uint8)
    head = {"live": "LIVE", "ended": "ENDED", "waiting": "WAITING FOR CAMERA",
            "stalled": f"NO FRAMES {s['frame_age_s'] or 0:.0f} s",
            "disconnected": f"CAMERA DISCONNECTED {s['down_s'] or 0:.0f} s"}[s["state"]]
    model_text = (s["model"] if not s["model"].startswith("unavailable") else "unavailable")
    if s["model"] == "ready" and s["overlay"] and s["model_ms"]:
        model_text = f"{s['model_ms']:.0f} ms, accepted {s['accepted']}/{s['candidates']}"
    lines = [f"{head}   USB {s['usb_type'] or '?'}   saved {s['saved']}   dropouts {s['dropouts']}   "
             f"skipped {s['skipped_queue_full']}",
             f"{s['capture_fps'] or 0:.0f} fps   queue {s['queued']}   overlay {'on' if s['overlay'] else 'off'} "
             f"(model {model_text})   arm {s['arm_state']}"]
    bar = (0, 0, 0) if live and s["usb3"] is not False else (0, 110, 220) if live else (0, 0, 170)   # BGR
    cv2.rectangle(bgr, (0, 0), (bgr.shape[1], 12 + 22 * len(lines)), bar, -1)
    for i, text in enumerate(lines):
        cv2.putText(bgr, text, (10, 21 + 22 * i), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (255, 255, 255), 1, cv2.LINE_AA)
    ok, jpeg = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), 80])
    return jpeg.tobytes() if ok else None


def preview_loop(run: CaptureRun, state: cp._LiveState, fps: float) -> None:
    """Renders the view on its own clock, so the page keeps updating (and says DISCONNECTED) with no frames."""
    import cv2
    alpha = float(run.cfg.visualization.get("overlay_alpha", 0.5))
    period = 1.0 / max(fps, 1.0)
    failures = 0
    while not run.stop.is_set():
        t0 = time.monotonic()
        try:
            jpeg = render_view(cv2, run, alpha)
            with state.lock:
                state.jpeg = jpeg or state.jpeg
                state.seq += 1
                state.stats = run.status()
        except Exception as exc:  # noqa: BLE001 — the preview must never take the capture down
            failures += 1
            if failures in (1, 10, 100):
                run.log.warning("preview rendering failed (%d so far): %s: %s", failures, type(exc).__name__, exc)
        run.stop.wait(max(0.0, period - (time.monotonic() - t0)))


def start_preview(run: CaptureRun, host: str, port: int, fps: float) -> tuple[ThreadingHTTPServer | None, str | None]:
    """The MJPEG server and the render thread. (None, None) if no port could be bound: the capture goes on."""
    state = cp._LiveState()
    server = None
    for candidate in range(port, port + 10):
        try:
            server = ThreadingHTTPServer((host, candidate), make_handler(state, run))
            break
        except OSError as exc:
            run.log.warning("preview port %d is not available (%s)", candidate, exc)
    if server is None:
        run.log.warning("NO PREVIEW: no free port in %d..%d. The capture runs without it.", port, port + 9)
        return None, None
    threading.Thread(target=server.serve_forever, name="preview-http", daemon=True).start()
    threading.Thread(target=preview_loop, args=(run, state, fps), name="preview-render", daemon=True).start()
    return server, f"http://{host}:{server.server_address[1]}/"


# ---- sources -----------------------------------------------------------------------------------------------

def replay_opener(root: Path, loop: bool, drop_every: int = 0) -> Callable[[], Any]:
    """`open_fn` over a crackvision.recording session, for dry runs with no camera. With `drop_every` the
    'cable falls out' after that many frames and the next connection attempt fails once, so the dropout,
    backoff and reconnect paths can be watched without hardware."""
    opened = {"n": 0, "fail_next": False}

    class _Dropping(cp._ReplayCamera):
        def frames(self, n: int | None = None):
            for i, frame in enumerate(super().frames(n)):
                if i >= drop_every:
                    opened["fail_next"] = True
                    raise dl.D405Error(f"simulated dropout after {drop_every} frames (--replay-drop-every)")
                yield frame

    def open_fn() -> Any:
        if opened["fail_next"]:
            opened["fail_next"] = False
            raise dl.D405Error("simulated: the camera is still away (--replay-drop-every)")
        opened["n"] += 1
        return _Dropping(root, loop=loop) if drop_every > 0 else cp._ReplayCamera(root, loop=loop)
    return open_fn


# ---- CLI ---------------------------------------------------------------------------------------------------

def _backoff(text: str) -> tuple[float, ...]:
    try:
        values = tuple(float(x) for x in text.split(",") if x.strip())
    except ValueError:
        raise argparse.ArgumentTypeError(f"--backoff wants seconds separated by commas, got {text!r}") from None
    if not values or any(v < 0 for v in values):
        raise argparse.ArgumentTypeError(f"--backoff wants non-negative seconds, got {text!r}")
    return values


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="capture_live.py", description=__doc__.split("\n\n")[0],
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_args(p)
    p.add_argument("--session", default=None, metavar="NAME",
                   help="data/captures/NAME/run_NNN/ (default capture_<UTC date>); every invocation makes the next run")
    p.add_argument("--frames", type=int, default=None, help="stop after this many saved frames")
    p.add_argument("--seconds", type=float, default=None, help="stop after this long (wall time, dropouts included)")
    p.add_argument("--save-fps", type=float, default=DEFAULT_SAVE_FPS,
                   help=f"frames saved per second (default {DEFAULT_SAVE_FPS:g}; 0 = every frame, about 30 MB/s)")
    p.add_argument("--all-frames", action="store_true", help="save every frame (= --save-fps 0)")
    p.add_argument("--width", type=int, default=None, help="default: config/project.yaml realsense.color")
    p.add_argument("--height", type=int, default=None)
    p.add_argument("--fps", type=int, default=None)
    p.add_argument("--hd", action="store_true", help="1280x720, the D405's full resolution")
    p.add_argument("--warmup", type=int, default=None, help="frames discarded after every (re)connect (auto-exposure)")
    p.add_argument("--serial", default=None, help="pick one camera by serial number")
    p.add_argument("--replay", default=None, metavar="DIR", help="dry run: a crackvision.recording session (or an "
                                                                 "earlier capture run) instead of the camera")
    p.add_argument("--loop", action="store_true", help="with --replay: start over at the end")
    p.add_argument("--replay-fps", type=float, default=None, help="with --replay: playback rate (default: the "
                                                                  "recording's; 0 = as fast as possible)")
    p.add_argument("--replay-drop-every", type=int, default=0, metavar="N",
                   help="with --replay: simulate a cable dropout after every N frames")
    p.add_argument("--state-file", type=Path, default=DEFAULT_STATE_FILE,
                   help=f"the arm runner's --state-file, read-only (default {DEFAULT_STATE_FILE})")
    p.add_argument("--no-arm-state", action="store_true", help="do not read the arm state file")
    p.add_argument("--state-max-age", type=float, default=ARM_STATE_MAX_AGE_S,
                   help=f"an arm state older than this many seconds is stored as null (default {ARM_STATE_MAX_AGE_S})")
    p.add_argument("--no-preview", action="store_true", help="no browser preview (and no model)")
    p.add_argument("--host", default="127.0.0.1")
    p.add_argument("--port", type=int, default=DEFAULT_PORT, help=f"preview port (default {DEFAULT_PORT})")
    p.add_argument("--preview-fps", type=float, default=10.0)
    p.add_argument("--no-overlay", action="store_true", help="start with the overlay off (toggle it on the page)")
    p.add_argument("--no-model", action="store_true", help="do not load the crack model at all")
    p.add_argument("--tta", action="store_true", help="mirroring TTA for the overlay model (slower)")
    p.add_argument("--workers", type=int, default=DEFAULT_WORKERS, help="PNG writer threads")
    p.add_argument("--queue", type=int, default=DEFAULT_QUEUE, help="frames that may wait for a writer thread")
    p.add_argument("--png-level", type=int, default=cp.RECORD_PNG_LEVEL, help="PNG zlib level 0-9 (all lossless)")
    p.add_argument("--fsync", action="store_true", help="fsync every file (survives a power cut; slower)")
    p.add_argument("--frame-timeout", type=float, default=2.0, help="seconds without a frame that count as a dropout")
    p.add_argument("--backoff", type=_backoff, default=DEFAULT_BACKOFF_S, metavar="S,S,...",
                   help="reconnect waits in seconds; the last repeats (default 0.5,1,2,4,8)")
    p.add_argument("--min-free-gb", type=float, default=DEFAULT_MIN_FREE_GB,
                   help=f"stop when the disk has less than this free (default {DEFAULT_MIN_FREE_GB:g})")
    p.add_argument("--status-s", type=float, default=5.0, help="seconds between console status lines")
    return p


def _usage_error(args: argparse.Namespace) -> str:
    if args.session is not None and not valid_session_name(args.session):
        return f"bad --session {args.session!r}: use letters, digits, '.', '_' or '-' (a name, not a path)"
    if args.frames is not None and args.frames <= 0:
        return "--frames must be positive"
    if args.seconds is not None and args.seconds <= 0:
        return "--seconds must be positive"
    if args.save_fps < 0:
        return "--save-fps must be 0 (every frame) or positive"
    if args.workers < 1 or args.queue < 1:
        return "--workers and --queue must be at least 1"
    if not 0 <= args.png_level <= 9:
        return "--png-level must be 0..9"
    if args.frame_timeout <= 0 or args.status_s <= 0 or args.preview_fps <= 0:
        return "--frame-timeout, --status-s and --preview-fps must be positive"
    if (args.loop or args.replay_drop_every or args.replay_fps is not None) and not args.replay:
        return "--loop, --replay-fps and --replay-drop-every need --replay"
    return ""


def _install_signals(on_signal: Callable[[str], None]) -> Callable[[], None]:
    """SIGINT/SIGTERM ask the run to stop (no exception in the middle of a write); a second one aborts the
    wait for queued frames. Returns the function that restores the previous handlers."""
    if threading.current_thread() is not threading.main_thread():
        return lambda: None
    seen = {"n": 0}

    def handler(signum: int, _frame: Any) -> None:
        seen["n"] += 1
        if seen["n"] == 1:
            on_signal("Ctrl-C" if signum == signal.SIGINT else signal.Signals(signum).name)
        else:
            raise KeyboardInterrupt
    previous = {sig: signal.signal(sig, handler) for sig in (signal.SIGINT, signal.SIGTERM)}

    def restore() -> None:
        for sig, old in previous.items():
            signal.signal(sig, old)
    return restore


def run_capture(cfg: Config, args: argparse.Namespace, logger: logging.Logger, summary: RunSummary | None = None,
                open_fn: Callable[[], Any] | None = None) -> int:
    """The whole tool behind main(). `open_fn` replaces the camera (tests)."""
    if why := _usage_error(args):
        print(f"{TOOL}: {why}", file=sys.stderr)
        return EXIT_USAGE
    session = args.session or f"capture_{utc_stamp()[:8]}"
    root = captures_root(cfg)

    pace_fps = 0.0
    if args.replay:
        replay = Path(args.replay)
        if not (replay / "session.json").is_file():
            print(f"{TOOL}: --replay {replay}: no session.json there", file=sys.stderr)
            return EXIT_PRECONDITION
        rec = json.loads((replay / "session.json").read_text(encoding="utf-8"))
        color = rec.get("color") or {}
        requested = {"width": color.get("width"), "height": color.get("height"), "fps": color.get("fps"),
                     "replay": str(replay), "loop": bool(args.loop)}
        pace_fps = float(color.get("fps") or 30) if args.replay_fps is None else args.replay_fps
        source = "replay"
        open_fn = open_fn or replay_opener(replay, args.loop, args.replay_drop_every)
    else:
        width, height, fps, warmup = cp._stream_args(cfg, args)
        rs_cfg = cfg.realsense
        requested = {"width": width, "height": height, "fps": fps, "warmup_frames": warmup, "serial": args.serial,
                     "color_format": rs_cfg.get("color", {}).get("format", "bgr8"),
                     "depth_format": rs_cfg.get("depth", {}).get("format", "z16"), "align_to": "color"}
        source = "d405"
        if open_fn is None:
            try:
                rs = dl._import_rs()
            except ImportError as exc:
                print(f"{TOOL}: pyrealsense2 is not importable ({exc}): pip install -r "
                      "requirements/requirements-realsense.txt", file=sys.stderr)
                return EXIT_PRECONDITION
            open_fn = d405_opener(width, height, fps, warmup=warmup, serial=args.serial, rs=rs, logger=logger,
                                  frame_timeout_s=args.frame_timeout, ae_roi=(cfg.realsense or {}).get("ae_roi"))

    save_text = "every frame" if args.all_frames or args.save_fps <= 0 else f"{args.save_fps:g} frames/s"
    if args.dry_run:
        runs = existing_runs(root / session)
        print(f"{TOOL} --dry-run: would create {cp._rel(root / session, cfg.root)}/run_{max(runs, default=0) + 1:03d} "
              f"({len(runs)} earlier run(s)), source {source} {requested}, saving {save_text}; nothing written")
        return EXIT_OK
    root.mkdir(parents=True, exist_ok=True)
    free = shutil.disk_usage(root).free
    if free < args.min_free_gb * 1e9:
        print(f"{TOOL}: only {free / 1e9:.1f} GB free under {root}, below --min-free-gb {args.min_free_gb:g}: "
              "free some space first", file=sys.stderr)
        return EXIT_PRECONDITION

    try:
        run_dir = next_run_dir(root, session)
    except OSError as exc:                     # e.g. data/captures/<session> exists and is a file
        print(f"{TOOL}: cannot create a run folder under {root / session}: {exc}", file=sys.stderr)
        return EXIT_USAGE
    run = CaptureRun(cfg, args, logger, run_dir, open_fn, source=source, requested=requested, pace_fps=pace_fps)
    rel = cp._rel(run_dir, cfg.root)
    print(f"{TOOL}: session {session}, {run_dir.name} -> {rel}", flush=True)
    print(f"  saving     {save_text} of the camera's {requested.get('fps')} ({requested.get('width')}x"
          f"{requested.get('height')}, colour + depth aligned to colour), PNG level {args.png_level}, "
          f"{args.workers} writer threads, queue {args.queue}", flush=True)
    mb_s = (MB_PER_FRAME_848x480 * (requested.get("width") or 848) * (requested.get("height") or 480) / (848 * 480)
            * (float(requested.get("fps") or 30) if run.rate.every_frame else run.save_fps))
    hours = (free / 1e9 - args.min_free_gb) / (mb_s * 3.6)
    print(f"  disk       about {mb_s:.0f} MB/s ({mb_s * 3.6:.0f} GB/h); {free / 1e9:.0f} GB free, the capture stops "
          f"at {args.min_free_gb:g} GB free (about {hours:.1f} h from now)", flush=True)
    print(f"  arm state  {run.arm.describe()}", flush=True)
    run.events.emit("run_start", run_id=run.run_id, source=source, requested=requested, save_fps=run.save_fps,
                    argv=list(sys.argv), pid=os.getpid())
    run.write_session()

    server = None
    if args.no_preview:
        print("  preview    off (--no-preview)", flush=True)
    else:
        server, url = start_preview(run, args.host, args.port, args.preview_fps)
        if url:
            mode = ("no model (--no-model)" if args.no_model else
                    "overlay off (--no-overlay): the button on the page turns it on" if args.no_overlay else
                    "crack overlay on: accepted red, rejected yellow; the button on the page toggles it")
            print(f"  preview    {url}  ({mode})", flush=True)
            if not args.no_model:
                with run.shared.lock:
                    run.shared.model_state = "loading"
                threading.Thread(target=model_loop, args=(run, args.tta), name="crack-model", daemon=True).start()
    limits = [f"--frames {args.frames}" if args.frames else "", f"--seconds {args.seconds:g}" if args.seconds else ""]
    print(f"  stops at   {' or '.join(x for x in limits if x) or 'Ctrl-C only'} (Ctrl-C always stops; the frames "
          "already queued are still written)", flush=True)

    # The camera is read in its own thread: the main thread only waits, so Ctrl-C is handled at once even while
    # librealsense blocks on a camera that just went away.
    capture = threading.Thread(target=run.capture_loop, name="capture", daemon=True)
    restore = _install_signals(run.request_stop)
    interrupted = False
    switch_interval = sys.getswitchinterval()
    sys.setswitchinterval(GIL_SWITCH_INTERVAL_S)   # the capture thread gets the GIL back sooner from the others
    try:
        capture.start()
        try:
            while not run.stop.wait(0.2):
                run.watch_stall()
        except KeyboardInterrupt:              # no handler installed (not the main thread): the plain way
            run.request_stop("Ctrl-C")
        print(f"stopping: {run.end_reason or 'ended'}", flush=True)
        try:
            capture.join(timeout=args.frame_timeout + 3.0)
        except KeyboardInterrupt:
            pass
        if capture.is_alive():                 # still inside librealsense, looking for a camera that is gone
            _STUCK["thread"] = capture
            logger.warning("the camera thread is still waiting inside librealsense (a camera that is gone); not "
                           "waiting for it. Everything captured is being written.")
        try:
            if run.writer.pending:
                print(f"writing the {run.writer.pending} frame(s) still queued ... (Ctrl-C again drops them)",
                      flush=True)
            run.writer.close()
        except KeyboardInterrupt:
            interrupted = True
            logger.warning("second Ctrl-C: %d queued frame(s) were NOT written", run.writer.abandon())
    finally:
        restore()
        sys.setswitchinterval(switch_interval)
        run.stop.set()
        if server is not None:
            server.shutdown()
            server.server_close()
    return _finish(run, logger, interrupted, summary)


def _finish(run: CaptureRun, logger: logging.Logger, interrupted: bool, summary: RunSummary | None) -> int:
    cam, writer = run.cam, run.writer
    dropouts = cam.dropouts
    down_total = sum(d["down_s"] or 0.0 for d in dropouts)
    run.report_losses()                        # what happened after the capture loop's last pass
    status = "interrupted" if interrupted else "failed" if run.fatal else "finished"
    counts = {"captured": run.captured, "saved": writer.written, "skipped_queue_full": run.skipped,
              "write_errors": writer.failed, "not_written_at_exit": writer.abandoned, "dropouts": len(dropouts),
              "connections": cam.connections, "camera_frames_missed": run.hw_missed,
              "with_arm_state": run.with_arm_state}
    run.events.emit("run_end", run_id=run.run_id, status=status, reason=run.end_reason,
                    down_total_s=round(down_total, 3), **counts)
    run.write_session(status)
    run.events.close()
    if summary is not None:
        summary.counts.update(counts)
        if run.fatal:
            summary.add_error(run.fatal)

    rel = cp._rel(run.run_dir, run.cfg.root)
    elapsed = time.monotonic() - run.t_start
    usb = cam.usb_type
    print(f"\n{TOOL}: run {run.run_id} {status} ({run.end_reason or 'ended'}) after {elapsed:.1f} s")
    print(f"  folder     {rel}")
    rate = "every frame" if run.rate.every_frame else f"{run.save_fps:g} per second"
    print(f"  frames     {run.captured} captured, {writer.written} saved ({rate}), "
          f"{run.skipped} skipped (writer queue full), {writer.failed} write error(s)"
          + (f", {writer.abandoned} queued frame(s) NOT written" if writer.abandoned else ""))
    print(f"  camera     {cam.connections} connection(s), {len(dropouts)} dropout(s), {down_total:.1f} s down in total"
          + "; " + ("never connected" if not cam.connections else f"USB {usb}" + ("" if usb is None or dl.usb_is_3(usb)
                                                                             else "  <-- NOT USB 3")))
    for i, d in enumerate(dropouts, start=1):
        back = f"back {d['reconnected_utc']} after {d['down_s']:.1f} s" if d["reconnected_utc"] else "never came back"
        print(f"             dropout {i}: {d['t_utc']}  {back}  ({d['error'][:140]})")
    if run.usb_warnings:
        print(f"  USB        WARNING: {len(run.usb_warnings)} USB 2.x warning(s) in this run "
              "(session.json usb.warnings)")
    if run.arm.path is not None:
        print(f"  arm state  {run.with_arm_state} of {run.enqueued} saved frame(s) carry the arm pose"
              + ("" if run.with_arm_state else " (the runner was not publishing --state-file)"))
    if run.hw_missed:
        print(f"  note       {run.hw_missed} camera frame(s) never reached the capture loop (frame-number gaps)")
    print(f"  events     {rel}/events.jsonl", flush=True)
    if run.fatal or writer.failed or interrupted:
        return EXIT_RUNTIME
    if writer.written == 0:
        print(f"{TOOL}: no frame was saved", file=sys.stderr)
        return EXIT_RUNTIME
    return EXIT_OK


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        cfg = load_config(path=args.config, root=args.root)
    except ConfigError as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_USAGE
    logger = setup_logging(TOOL, cfg, verbose=args.verbose, quiet=args.quiet)
    summary = RunSummary()
    code = run_capture(cfg, args, logger, summary)
    if not args.dry_run:
        summary.write(cfg, TOOL, "ok" if code == EXIT_OK else "failed", code)
    return code


def cli(argv: list[str] | None = None) -> None:
    """main(), then exit. If the camera thread is still blocked inside librealsense (a camera that died less
    than about 20 s ago), everything is on disk already and the process leaves without waiting for it."""
    code = main(argv)
    stuck = _STUCK["thread"]
    if stuck is not None and stuck.is_alive():
        logging.shutdown()
        sys.stdout.flush()
        sys.stderr.flush()
        os._exit(code)
    raise SystemExit(code)


if __name__ == "__main__":
    cli()
