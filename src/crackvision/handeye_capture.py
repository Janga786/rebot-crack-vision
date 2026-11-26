"""crackvision.handeye_capture — record the views of a hand-eye calibration while the runner moves the arm.

The arm is moved only by ~/rebot_setup/run-trajectory.sh (scripts/handeye.sh starts it); this module is the camera
side. It runs next to one runner play of a batch trajectory (tools/make_handeye_poses.py plan) and, at every stop
of that file, waits until the arm is STATIONARY, takes a burst, keeps the sharpest frames and immediately writes:

  data/handeye/<session>/<role>/<pose_id>/color.png, depth.png (16 bit), color_1.png ... (the next sharpest frames)
  data/handeye/<session>/<role>/<pose_id>/view.json   the MEASURED joint angles (mean over the state samples of the
                                                      burst, with their spread), FK T_base_link_gripper_link of those
                                                      angles, intrinsics, depth scale, timestamps, a ChArUco count

Two rules shape it:

  - The capture never depends on the arm reaching the commanded pose. On 2026-10-30 J2 sagged 89 mrad at the search
    stops and a settle test against the planned pose skipped them. Here a stop is recognised by the runner's own
    reference (rebot.arm_state/1 `ref_rad` rests exactly on the stop; without it, the nearest planned stop within
    0.15 rad), and "stationary" means: segment kind `trajectory`, joint speeds near zero and the measured pose
    unchanged over a hold window. What is recorded is the measured pose, wherever the arm actually came to rest.
  - It never continues blind. The camera is a crackvision.resilient_camera.ResilientCamera, read continuously, so
    the frames of a burst are fresh and a dropout is seen at once. A pose is written only with real frames taken
    while the arm was still; a pose without them is NOT recorded as done and stays missing (`status` lists it,
    scripts/handeye.sh re-queues it). The runner plays a timed file and cannot be paused from here: if the camera
    drops mid-batch, the arm finishes the batch, the stops that passed without the camera are missed, and the ones
    after a reconnect are captured.

  ./env.sh python -m crackvision.handeye_capture run --session he01 --plan data/handeye/plan/batch_01.json \\
        --state-file ~/rebot_setup/runs/arm_state.json [--ready-file F]
  ./env.sh python -m crackvision.handeye_capture status --session he01 [--role validation] [--ids-only]
  ./env.sh python -m crackvision.handeye_capture check                # camera only: link, frames, board in view?

Nothing here commands a motor.
"""

from __future__ import annotations

import argparse
import json
import logging
import signal
import sys
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable, Iterator

import numpy as np
from PIL import Image

from crackvision import handeye as he
from crackvision import kinematics
from crackvision.config import Config, ConfigError, add_common_args, load_config
from crackvision.logging_setup import EXIT_OK, EXIT_PRECONDITION, EXIT_RUNTIME, EXIT_USAGE, setup_logging
from crackvision.recording import CaptureFrame, _write_depth_png

STATE_SCHEMA = "rebot.arm_state/1"
RUN_OVER_MODES = ("final_hold", "park", "guard_hold")
ROLES = ("solve", "validation")


# ---- the runner's state stream -------------------------------------------------------------------------------------

def read_state(path: Path, not_before_ns: int | None = None) -> dict | None:
    """The runner's published arm state (demo_move.py --state-file), or None. A file that carries a wall_time_ns
    older than not_before_ns belongs to an earlier run and is ignored (never take a stale pose for the arm's)."""
    try:
        d = json.loads(Path(path).read_text())
    except (OSError, json.JSONDecodeError):
        return None
    if not isinstance(d, dict) or d.get("schema") != STATE_SCHEMA:
        return None
    if not (isinstance(d.get("wall_time_ns"), int) and isinstance(d.get("positions_rad"), list)
            and len(d["positions_rad"]) == 6):
        return None
    if not_before_ns is not None and d["wall_time_ns"] < not_before_ns:
        return None
    return d


@dataclass
class StillParams:
    hold_s: float = 0.5            # the arm must have been still this long before a frame counts
    vel_tol: float = 0.05          # rad/s, every joint (the value crack_trace's settle test uses); two samples in a
                                   # row above it = moving (the DM4310s' velocity reading spikes on single samples)
    ptp_tol: float = 0.003         # rad: largest change of any joint over the whole still period
    ref_tol: float = 0.002         # rad: the runner's reference rests on a planned stop
    near_tol: float = 0.15         # rad: without ref_rad, the measured pose is this close to the nearest stop
    max_gap_s: float = 0.4         # a hole this long in the state stream ends the still period


class StopTracker:
    """Which planned stop the arm is resting at, and since when it has been stationary there, from the stream of
    runner states. It never asks whether the arm reached the commanded pose."""

    def __init__(self, stops: list[dict], params: StillParams | None = None) -> None:
        self.stops = stops
        self.q_stops = np.array([s["q_rad"] for s in stops], dtype=float).reshape(-1, 6)
        self.p = params or StillParams()
        self.run: list[dict] = []          # the consecutive states of the current still period
        self.stop: int | None = None       # index into stops of the current still period
        self._lo = self._hi = None
        self._fast = 0                     # consecutive states with a joint speed above vel_tol
        self.last: dict | None = None
        self.seen_trajectory = False

    def identify(self, s: dict) -> int | None:
        """The stop this state belongs to: the one the runner's reference rests on, else (no ref_rad in the state)
        the nearest planned stop if the measured pose is within near_tol of it and clearly nearer than any other."""
        q = np.array(s["positions_rad"], dtype=float)
        ref = s.get("ref_rad")
        if isinstance(ref, list) and len(ref) == 6:
            d = np.abs(self.q_stops - np.array(ref, dtype=float)).max(axis=1)
            k = int(np.argmin(d))
            if d[k] > self.p.ref_tol:
                return None
            # the tracking abort is 0.10 rad; further than near_tol from the reference means the state is not ours
            return k if np.abs(self.q_stops[k] - q).max() <= self.p.near_tol else None
        d = np.abs(self.q_stops - q).max(axis=1)
        order = np.argsort(d)
        k = int(order[0])
        if d[k] > self.p.near_tol or (len(order) > 1 and d[order[1]] < 2.0 * d[k] + 0.02):
            return None
        return k

    def update(self, s: dict) -> None:
        """Feed one new state (callers pass each wall_time_ns once, in order)."""
        prev, self.last = self.last, s
        if s.get("segment_kind") == "trajectory":
            self.seen_trajectory = True
        q = np.array(s["positions_rad"], dtype=float)
        vel = np.abs(np.array(s.get("velocity_rad_s") or [0.0] * 6, dtype=float)).max()
        k = self.identify(s) if s.get("segment_kind") == "trajectory" and s.get("mode", "path") == "path" else None
        gap = prev is not None and (s["wall_time_ns"] - prev["wall_time_ns"]) > self.p.max_gap_s * 1e9
        self._fast = self._fast + 1 if vel > self.p.vel_tol else 0
        moving = self._fast >= 2           # one sample alone is a reading spike; the position test below still holds
        if k is None or moving or gap or (self.run and k != self.stop):
            self.run, self.stop, self._lo, self._hi = [], None, None, None
            if k is None or moving:
                return
        lo = q if self._lo is None else np.minimum(self._lo, q)
        hi = q if self._hi is None else np.maximum(self._hi, q)
        if float((hi - lo).max()) > self.p.ptp_tol:             # it moved: the still period starts again here
            self.run, lo, hi = [], q, q
        self.run.append(s)
        self.stop, self._lo, self._hi = k, lo, hi

    @property
    def still_since_ns(self) -> int | None:
        return self.run[0]["wall_time_ns"] if self.run else None

    def still_at(self, wall_ns: int) -> bool:
        """Was the arm still, at one stop, from hold_s before wall_ns up to the newest state?"""
        return bool(self.run) and wall_ns - self.run[0]["wall_time_ns"] >= self.p.hold_s * 1e9

    @property
    def run_over(self) -> bool:
        s = self.last
        return s is not None and (s.get("mode") in RUN_OVER_MODES
                                  or (self.seen_trajectory and s.get("segment_kind") == "return"))


# ---- sessions on disk ----------------------------------------------------------------------------------------------

def view_dir(sdir: Path, role: str, pose_id: str) -> Path:
    return Path(sdir) / role / pose_id


def view_done(sdir: Path, role: str, pose_id: str) -> dict | None:
    """The view record of a pose that is completely on disk (view.json is written last), else None."""
    d = view_dir(sdir, role, pose_id)
    try:
        doc = json.loads((d / "view.json").read_text())
    except (OSError, json.JSONDecodeError):
        return None
    if doc.get("schema") != he.VIEW_SCHEMA or not doc.get("frames"):
        return None
    if not all((d / f["color"]).is_file() and (d / f["depth"]).is_file() for f in doc["frames"]):
        return None
    return doc


def frame_wall_ns(frame: CaptureFrame) -> int:
    """When the host received the frame, on the wall clock the runner's states are stamped with."""
    return time.time_ns() - (time.monotonic_ns() - int(frame.host_monotonic_ns))


def sharpness(rgb: np.ndarray) -> float:
    g = rgb.astype(np.float32) @ np.array([0.299, 0.587, 0.114], dtype=np.float32)
    lap = -4.0 * g[1:-1, 1:-1] + g[:-2, 1:-1] + g[2:, 1:-1] + g[1:-1, :-2] + g[1:-1, 2:]
    return float(lap.var())


def write_view(sdir: Path, role: str, stop: dict, frames: list[tuple[CaptureFrame, int]], states: list[dict],
               info: dict, board: he.Board, *, keep: int = 3, extra: dict | None = None) -> dict:
    """Write one view: the `keep` sharpest frames of the burst (colour + depth PNG), then view.json (last, by
    rename: a view without its view.json does not exist). `frames` = [(frame, host wall time ns)], `states` = the
    runner states of the still period around the burst. Returns the record."""
    if not frames or not states:
        raise ValueError("a view needs frames and arm states")
    d = view_dir(sdir, role, stop["pose_id"])
    d.mkdir(parents=True, exist_ok=True)
    for old in d.glob("*.png"):
        old.unlink()
    (d / "view.json").unlink(missing_ok=True)
    scored = sorted(((sharpness(f.color_rgb), k) for k, (f, _t) in enumerate(frames)), reverse=True)
    kept = []
    for rank, (score, k) in enumerate(scored[:max(1, keep)]):
        f, t_ns = frames[k]
        cname, dname = ("color.png", "depth.png") if rank == 0 else (f"color_{rank}.png", f"depth_{rank}.png")
        Image.fromarray(f.color_rgb).save(d / cname, compress_level=1)
        _write_depth_png(f.depth_u16, d / dname, 1)
        kept.append({"color": cname, "depth": dname, "burst_index": k, "sharpness": round(score, 2),
                     "frame_index": int(f.frame_index), "host_wall_time_ns": int(t_ns),
                     "color_timestamp": float(f.color_timestamp), "color_timestamp_domain": f.color_timestamp_domain,
                     "depth_timestamp": float(f.depth_timestamp), "connection": f.extra.get("connection")})
    q = np.array([s["positions_rad"] for s in states], dtype=float)
    q_mean = q.mean(axis=0)
    T = he.fk_gripper(q_mean)
    best_rgb = frames[scored[0][1]][0].color_rgb
    det = he.detect_board(best_rgb, board)
    dexp = [f.extra.get("depth_exposure_us") for f, _t in frames if f.extra.get("depth_exposure_us") is not None]
    dgain = [f.extra.get("depth_gain") for f, _t in frames if f.extra.get("depth_gain") is not None]
    exposure = {"depth_exposure_us": float(np.median(dexp)) if dexp else None,       # 2026-11-12: the D405's own AE
                "depth_gain": float(np.median(dgain)) if dgain else None,            # (colour metadata unreliable)
                "median_grey": round(float(np.median(best_rgb)), 1),
                "saturated_fraction": round(float((best_rgb >= 250).all(axis=2).mean()), 4)}
    pose = he.board_pose(det, board, info["color_intrinsics"]) if det.n >= 6 else None
    planned = np.array(stop["q_rad"], dtype=float)
    ref = states[-1].get("ref_rad")
    t_first, t_last = frames[0][1], frames[-1][1]
    doc = {
        "schema": he.VIEW_SCHEMA, "pose_id": stop["pose_id"], "role": role,
        "captured_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime(t_last / 1e9)),
        "frames": kept, "burst": {"n_frames": len(frames), "kept": len(kept),
                                  "first_frame_wall_time_ns": int(t_first), "last_frame_wall_time_ns": int(t_last),
                                  "duration_s": round((t_last - t_first) / 1e9, 3)},
        "joint_names": [f"joint{i}" for i in range(1, 7)],
        "q_measured_rad": [round(float(v), 7) for v in q_mean],
        "q_measured_std_rad": [round(float(v), 7) for v in q.std(axis=0)],
        "q_measured_ptp_rad": [round(float(v), 7) for v in np.ptp(q, axis=0)],
        "n_state_samples": int(len(states)),
        "state_wall_time_ns": [int(states[0]["wall_time_ns"]), int(states[-1]["wall_time_ns"])],
        "state_velocity_max_rad_s": round(float(max(np.abs(np.array(s.get("velocity_rad_s") or [0.0] * 6)).max()
                                                    for s in states)), 5),
        "q_planned_rad": [round(float(v), 6) for v in planned],
        "q_reference_rad": ref if isinstance(ref, list) else None,
        "measured_minus_planned_rad": [round(float(v), 5) for v in q_mean - planned],
        "T_base_link_gripper_link": np.asarray(T).round(9).tolist(),
        "kinematic_model_sha256": kinematics.file_sha256(kinematics.DEFAULT_URDF),
        "color_intrinsics": dict(info["color_intrinsics"]),
        "depth_scale_m_per_unit": float(info["depth_scale_m_per_unit"]),
        "depth_aligned_to": info.get("aligned_to", "color"),
        "device": info.get("device"),
        "runner": {"script_version": states[-1].get("script_version"), "simulated": bool(states[-1].get("simulated")),
                   "segment_kind": states[-1].get("segment_kind"), "t_s": states[-1].get("t_s")},
        "exposure": exposure,
        "charuco": {"corners": det.n, "of": board.n_corners, "markers": det.n_markers,
                    "reprojection_rms_px": None if pose is None else round(pose.rms_px, 3),
                    "board_distance_m": None if pose is None else round(float(np.linalg.norm(he.apply_T(
                        pose.T_cam_board, np.array([[board.size_m[0] / 2, board.size_m[1] / 2, 0.0]]))[0])), 4),
                    "board_sha256": board.sha256},
    } | ({"synthetic": True} if any(f.extra.get("synthetic") for f, _t in frames) else {}) | (extra or {})
    tmp = d / "view.json.tmp"
    tmp.write_text(json.dumps(doc, indent=1) + "\n")
    tmp.replace(d / "view.json")
    return doc


def update_session(sdir: Path, **fields: Any) -> dict:
    """Read-modify-write of the session's session.json (`batches` entries are appended)."""
    path = Path(sdir) / "session.json"
    try:
        doc = json.loads(path.read_text())
    except (OSError, json.JSONDecodeError):
        doc = {"schema": he.SESSION_SCHEMA, "session": Path(sdir).name,
               "created_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), "batches": []}
    for k, v in fields.items():
        if k == "batch":
            doc.setdefault("batches", []).append(v)
        elif v is not None:
            doc[k] = v
    Path(sdir).mkdir(parents=True, exist_ok=True)
    tmp = path.with_name("session.json.tmp")
    tmp.write_text(json.dumps(doc, indent=1) + "\n")
    tmp.replace(path)
    return doc


# ---- a synthetic camera for the offline demo and the tests ---------------------------------------------------------

class SimBoardCamera:
    """What the D405 would see from the arm's CURRENT pose (read from the runner's state file) of the printed
    board, through a hidden `T_gripper_optical` (offline testing only; frames carry extra['synthetic']). It has the
    LiveD405Source interface ResilientCamera wraps. `drop` = {"after_frames": n, "down_s": s, "marker": FILE} makes
    it fail once (the marker file remembers it across the capture processes of a session) after n frames and
    refuse to reopen for s seconds, like a cable that fell out and was pushed back in."""

    def __init__(self, spec: dict, state_file: Path, board: he.Board, layout: dict, page: np.ndarray, *,
                 fps: float = 30.0, sleep: Callable[[float], Any] = time.sleep) -> None:
        self.spec, self.state_file, self.board, self.layout, self.page = spec, Path(state_file), board, layout, page
        self.fps, self._sleep = fps, sleep
        self.X = np.array(spec["T_gripper_link_camera_color_optical_frame"], dtype=float)
        self.T_bb = np.array(spec["T_base_link_board"], dtype=float)
        self.intr = spec["color_intrinsics"]
        self.q_offset = np.array(spec.get("joint_reading_offset_rad", [0.0] * 6), dtype=float)
        self.rng = np.random.default_rng(int(spec.get("seed", 0)))
        self.render_board = board.scaled(float(spec.get("print_scale", 1.0)))
        self.drop = spec.get("drop") or {}
        self.marker = Path(self.drop["marker"]) if self.drop.get("marker") else None
        self.session_info = {
            "device": {"serial": "sim", "firmware": "sim", "usb_type": "3.2", "name": "SimBoardCamera"},
            "color": {"width": int(self.intr["width"]), "height": int(self.intr["height"]), "fps": 30, "format": "rgb8"},
            "depth": {"width": int(self.intr["width"]), "height": int(self.intr["height"]), "fps": 30, "format": "z16"},
            "color_intrinsics": dict(self.intr), "depth_scale_m_per_unit": 1e-4,
            "extrinsics_depth_to_color": {"rotation": [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0], "translation": [0.0, 0.0, 0.0]},
            "aligned_to": "color", "synthetic": True}
        self._n = 0
        self._cache: tuple[np.ndarray, np.ndarray, np.ndarray] | None = None

    def __enter__(self) -> "SimBoardCamera":
        from crackvision.d405_live import D405Error
        if self.marker is not None and self.marker.is_file():
            try:
                t = float(self.marker.read_text())
            except (OSError, ValueError):
                t = 0.0
            if time.time() - t < float(self.drop.get("down_s", 0.0)):
                raise D405Error("sim: the camera is unplugged")
        return self

    def __exit__(self, *exc: object) -> None:
        pass

    def frames(self, n: int | None = None) -> Iterator[CaptureFrame]:
        from crackvision.d405_live import D405Error
        produced = 0
        while n is None or produced < n:
            if (self.marker is not None and not self.marker.is_file()
                    and self._n >= int(self.drop.get("after_frames", 1 << 60))):
                self.marker.write_text(repr(time.time()))
                raise D405Error("sim: the camera cable fell out")
            t0 = time.monotonic()
            s = read_state(self.state_file)
            q = np.zeros(6) if s is None else np.array(s["positions_rad"], dtype=float)
            q_true = q - self.q_offset                         # the encoders read q_true + offset
            if self._cache is None or np.abs(self._cache[0] - q_true).max() > 2e-5:
                T_cb = he.inv_T(he.fk_gripper(q_true) @ self.X) @ self.T_bb
                grey, depth = he.render_board_view(self.page, self.layout, self.render_board, self.intr, T_cb,
                                                   supersample=int(self.spec.get("supersample", 2)))
                self._cache = (q_true, grey, depth)
            _, grey, depth = self._cache
            rgb = he.degrade_image(grey, self.rng, blur_sigma_px=float(self.spec.get("blur_sigma_px", 0.8)),
                                   noise_sigma=float(self.spec.get("noise_sigma", 2.5)),
                                   gradient=float(self.spec.get("gradient", 0.25)))
            self._sleep(max(0.0, 1.0 / self.fps - (time.monotonic() - t0)))
            yield CaptureFrame(frame_index=self._n, color_rgb=rgb, depth_u16=depth, color_timestamp=time.time(),
                               color_timestamp_domain="system_time", depth_timestamp=time.time(),
                               depth_timestamp_domain="system_time", color_frame_number=self._n,
                               depth_frame_number=self._n, host_monotonic_ns=time.monotonic_ns(),
                               extra={"synthetic": True})
            self._n += 1
            produced += 1


def make_open_fn(cfg: Config, args: argparse.Namespace, log: logging.Logger, board: he.Board) -> Callable[[], Any]:
    """What ResilientCamera reopens on every (re)connection: the live D405 with a bounded frame wait, or (testing)
    the synthetic camera described by --sim."""
    if getattr(args, "sim", None):
        import yaml
        spec = json.loads(Path(args.sim).read_text())
        layout = yaml.safe_load(Path(board.path).read_text())["page"]
        page = he.render_page(board, layout)
        return lambda: SimBoardCamera(spec, Path(args.state_file), board, layout, page)
    from crackvision.camera_pipeline import _stream_args
    from crackvision.resilient_camera import d405_opener
    width, height, fps, warmup = _stream_args(cfg, args)
    return d405_opener(width, height, fps, warmup=warmup, serial=args.serial, logger=log,
                       frame_timeout_s=args.frame_timeout_s, ae_roi=(cfg.realsense or {}).get("ae_roi"))


# ---- one batch -----------------------------------------------------------------------------------------------------

@dataclass
class BatchResult:
    captured: list[str] = field(default_factory=list)
    missed: list[str] = field(default_factory=list)
    skipped_done: list[str] = field(default_factory=list)
    low_corners: list[str] = field(default_factory=list)
    reason: str = ""
    dropouts: list[dict] = field(default_factory=list)


def capture_batch(cam: Any, stops: list[dict], sdir: Path, role: str, board: he.Board, state_file: Path, *,
                  burst: int = 12, keep: int = 3, flush: int = 2, min_corners: int = 12,
                  params: StillParams | None = None, timeout_s: float = 900.0, stale_s: float = 8.0,
                  not_before_ns: int | None = None, say: Callable[[str], None] = print, redo: bool = False,
                  stop_flag: Callable[[], bool] = lambda: False, clock: Callable[[], float] = time.monotonic,
                  extra: dict | None = None) -> BatchResult:
    """Follow one runner play of a batch: at every stop still missing, once the arm has been stationary for the
    hold window, collect `burst` fresh frames (the first `flush` after the arm came to rest are dropped) and write
    the view. Returns when every stop is captured, the run is over, the state stream stops, or after timeout_s."""
    not_before_ns = time.time_ns() if not_before_ns is None else not_before_ns
    res = BatchResult()
    pending: dict[int, dict] = {}
    for k, st in enumerate(stops):
        if not redo and view_done(sdir, role, st["pose_id"]) is not None:
            res.skipped_done.append(st["pose_id"])
        else:
            pending[k] = st
    tracker = StopTracker(stops, params)
    buf: list[tuple[CaptureFrame, int]] = []
    buf_stop: int | None = None
    buf_since: int | None = None
    flushed = 0
    last_wall = None
    last_state_clock = clock()
    said: dict[str, Any] = {"camera_down": False, "phase": None, "blind": set()}
    failures: dict[int, int] = {}
    t_end = clock() + timeout_s
    connected_before = bool(getattr(cam, "connected", True))
    while pending and not stop_flag():
        if clock() > t_end:
            res.reason = f"no end of the run within {timeout_s:.0f} s"
            break
        frame = cam.read(timeout_s=0.2)
        s = read_state(state_file, not_before_ns)
        if s is not None and s["wall_time_ns"] != last_wall:
            last_wall, last_state_clock = s["wall_time_ns"], clock()
            tracker.update(s)
            phase = f"{s.get('mode')}/{s.get('segment_kind')}"
            if phase != said["phase"]:
                said["phase"] = phase
                logging.getLogger("handeye_capture").info("arm: %s", phase)
        elif tracker.last is not None and clock() - last_state_clock > stale_s:
            res.reason = f"the runner's state stopped updating {stale_s:.0f} s ago (the run ended or was stopped)"
            break
        if tracker.run_over:
            res.reason = f"the run is over (arm: {tracker.last.get('mode')}/{tracker.last.get('segment_kind')})"
            break
        k = tracker.stop
        if frame is None:                                   # the camera is away: never record without it
            buf, buf_stop, flushed = [], None, 0
            if not said["camera_down"]:
                said["camera_down"] = True
                say(f"CAMERA DISCONNECTED ({getattr(cam, 'last_error', None)}): nothing is recorded until it is back; "
                    "the arm finishes this batch on its own (type stop + Enter in the runner to park it now)")
            if k in pending and k not in said["blind"]:
                said["blind"].add(k)
                say(f"pose {pending[k]['pose_id']}: the arm is at the stop but the camera is disconnected: NOT recorded")
            continue
        if said["camera_down"]:
            said["camera_down"] = False
            say(f"camera reconnected (USB {getattr(cam, 'usb_type', None)}): recording again")
        t_frame = frame_wall_ns(frame)
        if k is None or k not in pending or not tracker.still_at(t_frame):
            buf, buf_stop, flushed = [], None, 0
            continue
        if buf_stop != k or buf_since != tracker.still_since_ns:            # a new still period: start over
            buf, buf_stop, buf_since, flushed = [], k, tracker.still_since_ns, 0
        if flushed < flush:                                 # frames that were already queued when the arm stopped
            flushed += 1
            continue
        buf.append((frame, t_frame))
        if len(buf) < burst:
            continue
        # the burst is complete: the still period must reach past its last frame, with states inside the burst
        s2 = read_state(state_file, not_before_ns)
        if s2 is not None and s2["wall_time_ns"] != last_wall:
            last_wall, last_state_clock = s2["wall_time_ns"], clock()
            tracker.update(s2)
        if tracker.stop != k or tracker.still_since_ns != buf_since:
            buf, buf_stop, flushed = [], None, 0
            continue
        t0, t1 = buf[0][1], buf[-1][1]
        states = [x for x in tracker.run if t0 - 150_000_000 <= x["wall_time_ns"] <= t1 + 150_000_000]
        if len(states) < 3 or tracker.run[-1]["wall_time_ns"] < t1 - 100_000_000:
            buf = buf[1:]                                   # the pose samples do not cover the burst yet: slide on
            continue
        st = pending[k]
        try:
            info = dict(cam.session_info or {})
            doc = write_view(sdir, role, st, buf, states, info, board, keep=keep, extra=extra)
        except Exception as exc:  # noqa: BLE001 - a full disk, a bad frame: this pose is lost, the batch goes on
            logging.getLogger("handeye_capture").exception("writing the view of %s failed", st["pose_id"])
            (view_dir(sdir, role, st["pose_id"]) / "view.json").unlink(missing_ok=True)
            failures[k] = failures.get(k, 0) + 1
            say(f"pose {st['pose_id']}: could not write the view ({type(exc).__name__}: {exc}); "
                + ("trying again" if failures[k] < 2 else "it stays missing"))
            buf, buf_stop, flushed = [], None, 0
            if failures[k] >= 2:
                pending.pop(k)
                res.missed.append(st["pose_id"])
            continue
        pending.pop(k)
        res.captured.append(st["pose_id"])
        c = doc["charuco"]
        d = np.array(doc["measured_minus_planned_rad"]) * 1000
        low = c["corners"] < min_corners
        if low:
            res.low_corners.append(st["pose_id"])
        say(f"pose {st['pose_id']}: captured, {c['corners']}/{c['of']} ChArUco corners"
            + ("" if c["reprojection_rms_px"] is None else f", reprojection {c['reprojection_rms_px']:.2f} px, board "
               f"{c['board_distance_m'] * 100:.1f} cm away")
            + f"; arm still for {(t1 - buf_since) / 1e9:.1f} s, measured - planned J2 {d[1]:+.0f} mrad (max |.| "
            f"{np.abs(d).max():.0f} mrad on j{int(np.abs(d).argmax()) + 1})"
            + (f"  ** BOARD NOT SEEN WELL (< {min_corners} corners): check the board's place and the light **"
               if low else "")
            + (f"  [{100 * ex['saturated_fraction']:.0f} % of the image saturated: glare on the board? "
               "consider realsense.ae_roi: center]" if (ex := doc.get("exposure") or {}).get("saturated_fraction", 0) > 0.05
               else ""))
        buf, buf_stop, flushed = [], None, 0
    else:
        res.reason = "stopped" if stop_flag() and pending else "every stop captured"
    res.missed += [st["pose_id"] for st in pending.values()]
    res.dropouts = list(getattr(cam, "dropouts", []) or [])
    if not connected_before and not res.dropouts and res.missed:
        res.reason += " (the camera was not connected)"
    return res


# ---- CLI -----------------------------------------------------------------------------------------------------------

def _board(cfg: Config, args: argparse.Namespace) -> he.Board:
    return he.load_board(he._resolve_board(cfg, args))


def _plan_stops(path: Path) -> tuple[list[dict], dict]:
    doc = json.loads(Path(path).read_text())
    h = doc.get("handeye")
    if not isinstance(h, dict) or not h.get("stops"):
        raise he.HandEyeError(f"{path} is not a hand-eye batch trajectory (tools/make_handeye_poses.py plan)")
    return h["stops"], h


def cmd_run(cfg: Config, args: argparse.Namespace, log: logging.Logger) -> int:
    t_start_ns = time.time_ns()
    try:
        board = _board(cfg, args)
        stops, plan = _plan_stops(args.plan)
    except (he.HandEyeError, OSError, json.JSONDecodeError) as exc:
        log.error("%s", exc)
        return EXIT_PRECONDITION
    sdir = he.session_dir(cfg.root, args.session)
    todo = [s["pose_id"] for s in stops if args.redo or view_done(sdir, args.role, s["pose_id"]) is None]
    if args.dry_run:
        log.info("dry-run: would capture %s of %s into %s", todo, [s["pose_id"] for s in stops], sdir / args.role)
        return EXIT_OK
    if not todo:
        print(f"batch {Path(args.plan).name}: every pose is already captured")
        return EXIT_OK
    from crackvision.resilient_camera import ResilientCamera
    stop = {"flag": False}

    def on_signal(_sig, _frm):
        stop["flag"] = True
    signal.signal(signal.SIGTERM, on_signal)
    signal.signal(signal.SIGINT, on_signal)
    events: list[dict] = []
    cam = ResilientCamera(make_open_fn(cfg, args, log, board), log=log, frame_timeout_s=args.frame_timeout_s,
                          on_event=events.append)
    ready = Path(args.ready_file) if args.ready_file else None
    if ready is not None:
        ready.unlink(missing_ok=True)
    with cam:
        t0 = time.monotonic()
        said = 0.0
        while not cam.connected and not stop["flag"]:
            if cam.wait_connected(timeout_s=1.0):
                break
            if time.monotonic() - t0 > args.camera_wait_s:
                print(f"camera NOT connected after {args.camera_wait_s:.0f} s ({cam.last_error}): not starting this batch")
                return EXIT_PRECONDITION
            if time.monotonic() - said > 5.0:
                said = time.monotonic()
                print(f"waiting for the camera ... ({cam.last_error})", flush=True)
        if stop["flag"]:
            return EXIT_RUNTIME
        first = cam.read(timeout_s=max(2.0, args.frame_timeout_s))
        if first is None:
            print(f"camera connected but delivers no frame ({cam.last_error}): not starting this batch")
            return EXIT_PRECONDITION
        info = dict(cam.session_info or {})
        dev = info.get("device") or {}
        n0 = he.detect_board(first.color_rgb, board).n
        line = (f"camera connected: {dev.get('name', 'camera')} serial {dev.get('serial')}, USB {cam.usb_type}, "
                f"{first.color_rgb.shape[1]}x{first.color_rgb.shape[0]}; {n0} board corners in view at the moment")
        print(line, flush=True)
        update_session(sdir, board={"file": board.path, "sha256": board.sha256, "description": board.describe()},
                       camera=info, poses_file_sha256=plan.get("poses_file_sha256"))
        if ready is not None:
            ready.write_text(line + "\n")
        print(f"batch {Path(args.plan).name}: waiting for the arm; poses to capture: {', '.join(todo)}", flush=True)

        def say(message: str) -> None:              # the terminal (the operator sees it at once) and the log file
            print(message, flush=True)
            log.info("%s", message)

        res = capture_batch(cam, stops, sdir, args.role, board, Path(args.state_file), burst=args.burst, keep=args.keep,
                            min_corners=args.min_corners, timeout_s=args.timeout_s, not_before_ns=t_start_ns,
                            redo=args.redo, stop_flag=lambda: stop["flag"], say=say,
                            extra={"session": args.session, "plan": {"file": Path(args.plan).name,
                                                                    "batch": plan.get("batch"), "dwell_s": plan.get("dwell_s")}})
    update_session(sdir, batch={"plan": str(args.plan), "role": args.role, "started_ns": t_start_ns,
                                "ended_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                                "captured": res.captured, "missed": res.missed, "already_done": res.skipped_done,
                                "low_corners": res.low_corners, "reason": res.reason, "camera_dropouts": res.dropouts,
                                "camera_events": [e for e in events if e.get("event") != "connect_failed"][:50]})
    print(f"batch {Path(args.plan).name}: captured {len(res.captured)} ({', '.join(res.captured) or '-'}), missed "
          f"{len(res.missed)} ({', '.join(res.missed) or '-'}); {res.reason}"
          + (f"; camera dropouts: {len(res.dropouts)}" if res.dropouts else ""), flush=True)
    return EXIT_OK if not res.missed else EXIT_PRECONDITION


def session_status(cfg: Config, session: str, role: str, poses_file: Path | None = None) -> dict:
    poses = json.loads(Path(poses_file or he.DEFAULT_POSES).read_text())["poses"]
    sdir = he.session_dir(cfg.root, session)
    rows = []
    for p in poses:
        if p["role"] != role:
            continue
        doc = view_done(sdir, role, p["id"])
        rows.append({"id": p["id"], "captured": doc is not None,
                     "corners": None if doc is None else doc["charuco"]["corners"],
                     "of": None if doc is None else doc["charuco"]["of"],
                     "rms_px": None if doc is None else doc["charuco"]["reprojection_rms_px"],
                     "j2_sag_mrad": None if doc is None else round(doc["measured_minus_planned_rad"][1] * 1000, 1)})
    return {"session": session, "role": role, "rows": rows, "missing": [r["id"] for r in rows if not r["captured"]],
            "captured": [r["id"] for r in rows if r["captured"]]}


def cmd_status(cfg: Config, args: argparse.Namespace, log: logging.Logger) -> int:
    try:
        st = session_status(cfg, args.session, args.role, args.poses)
    except (OSError, json.JSONDecodeError, KeyError) as exc:
        log.error("pose list: %s", exc)
        return EXIT_PRECONDITION
    if args.ids_only:
        print(",".join(st["missing"]))
        return EXIT_OK
    low = [r["id"] for r in st["rows"] if r["captured"] and r["corners"] < args.min_corners]
    print(f"session {args.session} ({args.role}): {len(st['captured'])} of {len(st['rows'])} poses captured")
    for r in st["rows"]:
        print(f"  {r['id']}: " + ("MISSING" if not r["captured"] else
                                  f"{r['corners']}/{r['of']} corners"
                                  + ("" if r["rms_px"] is None else f", reprojection {r['rms_px']:.2f} px")
                                  + f", J2 measured - planned {r['j2_sag_mrad']:+.0f} mrad"
                                  + ("  ** too few corners **" if r["id"] in low else "")))
    if low:
        print(f"  {len(low)} view(s) with fewer than {args.min_corners} corners will not be used by the solver; after "
              f"fixing the board's place or the light: scripts/handeye.sh capture {args.session} --redo {','.join(low)}")
    return EXIT_OK if not st["missing"] else EXIT_PRECONDITION


def cmd_check(cfg: Config, args: argparse.Namespace, log: logging.Logger) -> int:
    """Camera only (the arm can be off): is it connected, on USB 3, delivering frames, and does it see the board?"""
    from crackvision.d405_live import usb_is_3
    from crackvision.resilient_camera import ResilientCamera
    try:
        board = _board(cfg, args)
    except he.HandEyeError as exc:
        log.error("%s", exc)
        return EXIT_PRECONDITION
    args.state_file = getattr(args, "state_file", None) or (cfg.root / "data" / "handeye" / "no_state.json")
    with ResilientCamera(make_open_fn(cfg, args, log, board), log=log, frame_timeout_s=args.frame_timeout_s) as cam:
        if not cam.wait_connected(timeout_s=args.camera_wait_s):
            print(f"camera NOT connected ({cam.last_error})")
            return EXIT_PRECONDITION
        frames = []
        t0 = time.monotonic()
        while len(frames) < args.burst and time.monotonic() - t0 < 10.0:
            f = cam.read(timeout_s=1.0)
            if f is not None:
                frames.append(f)
        if len(frames) < args.burst:
            print(f"camera connected but only {len(frames)} of {args.burst} frames arrived ({cam.last_error})")
            return EXIT_RUNTIME
        fps = (len(frames) - 1) / max(1e-6, (frames[-1].host_monotonic_ns - frames[0].host_monotonic_ns) / 1e9)
        best = max(frames, key=lambda f: sharpness(f.color_rgb))
        det = he.detect_board(best.color_rgb, board)
        info = cam.session_info or {}
        pose = he.board_pose(det, board, info["color_intrinsics"]) if det.n >= 6 else None
        usb = cam.usb_type
        print(f"camera connected: serial {(info.get('device') or {}).get('serial')}, USB {usb}"
              + ("" if usb is None or usb_is_3(usb) else "  ** NOT USB 3: reseat the cable **")
              + f", {best.color_rgb.shape[1]}x{best.color_rgb.shape[0]}, {fps:.1f} frames/s")
        print(f"board: {det.n} of {board.n_corners} ChArUco corners in view"
              + ("" if pose is None else f", reprojection {pose.rms_px:.2f} px, {pose.T_cam_board[2, 3] * 100:.1f} cm "
                 "along the optical axis"))
        if args.save:
            Image.fromarray(best.color_rgb).save(args.save)
            print(f"saved {args.save}")
    return EXIT_OK


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="handeye_capture", description=__doc__.split("\n\n")[0],
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_args(p)
    sub = p.add_subparsers(dest="cmd", required=True)

    def camera_opts(sp: argparse.ArgumentParser) -> None:
        sp.add_argument("--board", type=Path, default=None, help="default config/calibration/charuco_board.yaml")
        sp.add_argument("--serial", default=None)
        for a in ("--width", "--height", "--fps", "--warmup"):
            sp.add_argument(a, type=int, default=None)
        sp.add_argument("--hd", action="store_true")
        sp.add_argument("--frame-timeout-s", type=float, default=2.0, help="no frame for this long = a dropout")
        sp.add_argument("--camera-wait-s", type=float, default=120.0, help="how long to wait for the camera to connect")
        sp.add_argument("--burst", type=int, default=12, help="frames per stop (the sharpest are kept)")
        sp.add_argument("--min-corners", type=int, default=12)
        sp.add_argument("--sim", type=Path, default=None, help="testing: a synthetic camera spec (tools/handeye_sim.py)")

    r = sub.add_parser("run", help="capture the stops of one batch while the runner plays it")
    r.add_argument("--session", required=True)
    r.add_argument("--plan", required=True, type=Path, help="a batch trajectory (tools/make_handeye_poses.py plan)")
    r.add_argument("--state-file", required=True, type=Path, help="demo_move.py --state-file")
    r.add_argument("--role", choices=ROLES, default="solve")
    r.add_argument("--ready-file", type=Path, default=None, help="written once the camera is connected and streaming")
    r.add_argument("--keep", type=int, default=3, help="sharpest frames of the burst written per pose")
    r.add_argument("--timeout-s", type=float, default=900.0, help="give up if the run has not ended by then")
    r.add_argument("--redo", action="store_true", help="capture again poses that are already on disk")
    camera_opts(r)
    s = sub.add_parser("status", help="which poses of a session are captured")
    s.add_argument("--session", required=True)
    s.add_argument("--role", choices=ROLES, default="solve")
    s.add_argument("--poses", type=Path, default=None, help="default config/calibration/handeye_poses.json")
    s.add_argument("--ids-only", action="store_true", help="print the missing pose ids, comma-separated")
    s.add_argument("--min-corners", type=int, default=12)
    c = sub.add_parser("check", help="camera only: link, frames, board in view")
    c.add_argument("--save", type=Path, default=None, help="write the sharpest frame here")
    camera_opts(c)
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        cfg = load_config(path=args.config, root=args.root)
    except ConfigError as exc:
        print(f"handeye_capture: {exc}", file=sys.stderr)
        return EXIT_USAGE
    log = setup_logging("handeye_capture", cfg, verbose=args.verbose, quiet=args.quiet)
    return {"run": cmd_run, "status": cmd_status, "check": cmd_check}[args.cmd](cfg, args, log)


if __name__ == "__main__":
    raise SystemExit(main())
