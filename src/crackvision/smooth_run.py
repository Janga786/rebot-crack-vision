"""crackvision.smooth_run — the whole crack run as ONE enabled arm session, one go at the fold.

The runner (~/rebot_setup/demo_move.py --chain DIR, through run-trajectory.sh) plays the first segment (fold -> search
stop 0), then HOLDS each segment's end and plays DIR/seg_NNN.json as this program writes them. Every segment is
checked by the runner before it plays (path, limits, speed caps, gripper floor, the return from its end to the fold,
arm_guard pre-flight); a refused one is reported and this program then ends the run (DIR/finish -> the arm returns to
the fold and switches off).

  1. sweep:  a quick pass over 3 stops (one row, x 0.31 m, y -0.12/0/+0.12); at each the camera looks straight down and the crack model + crack_filter
     run on a short burst. Every view of the crack is lifted onto the table and pooled into the whole crack.
  2. scan:   the camera moves (looking down, in a straight line) over the middle of the whole crack, at the lowest
     height >= --scan-view-m (default 20 cm) where the whole crack + margin is inside the image; a burst there is the
     case the trace is planned from (crack_filter + paths + path3d).
  3. trace:  the tool tip goes from the scan pose to the crack, follows it at the hover height and retracts.
  4. home:   DIR/finish -> the runner returns to the fold and switches every motor off.

No crack at any stop, a crack lost at the scan, an unplannable trace, a camera that drops out: DIR/finish, and the arm
goes home. This program never talks to the motors; the runner and arm_guard are in front of every command.

--sim-image renders what the camera would see (that image printed --sim-print-width-m wide, lying on the table at
--sim-print-center) from the arm state the runner publishes: with `demo_move.py --simulate --guard-sim --chain` the
whole run is rehearsed without the arm or the camera (scripts/crack_pipeline.sh smooth-sim).
"""

from __future__ import annotations

import argparse
import json
import math
import logging
import threading
import time
from pathlib import Path

import numpy as np
from PIL import Image

from crackvision import kinematics, naming
from crackvision.arm_ik import (GRIPPER_FLOOR_Z_M, ArmIK, IKError, Piece, check_motion_clearance, slow_to_fit,
                                time_pieces, trajectory_doc)
from crackvision.config import Config, ConfigError, add_common_args, load_config
from crackvision.logging_setup import EXIT_OK, EXIT_PRECONDITION, EXIT_RUNTIME, EXIT_USAGE, setup_logging
from crackvision import crack_trace as ct

SCHEMA = "crackvision.smooth_run/1"
SEARCH_XS = (0.31,)           # operator 2026-11-11: a quick 3-stop sweep (one row across the table)
SEARCH_YS = (-0.12, 0.0, 0.12)
SEARCH_VIEW_M = 0.25
SCAN_VIEW_M = 0.20           # the lowest scan height (operator 2026-11-11: 16 cm was a bit close)
SCAN_VIEW_MAX_M = 0.35
FIT_MARGIN_M = 0.015         # the whole crack plus this much past each end must be inside the scan image
FIT_BORDER_PX = 30
MERGE_RADIUS_M = 0.15        # views of the crack farther than this from the best view's centre are other things
FIRST_HOLD_S = 0.5
TRACE_FRAME_S = 0.4            # a trace frame about every 0.4 s + the burst's ~0.2 s
HOLD_SETTLE_S = 0.6          # the arm must have rested this long at a pose before a burst
STATE_STALE_S = 2.0          # the runner publishes every 50 ms while it runs: this long without a new state = it ended
WAIT_POSE_S = 240.0          # a segment (incl. the runner's check) must be done within this
START_WAIT_S = 1800.0        # the operator's Enter at the fold (run-trajectory.sh) may take this long


def _line(a: np.ndarray, b: np.ndarray, n: int = 30) -> np.ndarray:
    return a + (b - a) * np.linspace(0, 1, n)[:, None]


# ---- segments ------------------------------------------------------------------------------------------------------

def search_segments(view_m: float, log: logging.Logger) -> tuple[list[dict], list[tuple[np.ndarray, np.ndarray]]]:
    """The search stops and the legs between them: ([{camera_m, q}], [(t, q) leg k = stop k -> stop k+1])."""
    t, q, stops = ct.plan_search(list(SEARCH_XS), list(SEARCH_YS), view_m, FIRST_HOLD_S, log=log)
    legs = []
    for a, b in zip(stops[:-1], stops[1:]):
        sel = (t >= a["t1"] - 1e-9) & (t <= b["t0"] + 1e-9)
        tl, ql = t[sel] - a["t1"], q[sel]
        if len(tl) < 2 or np.abs(ql[0] - a["q"]).max() > 1e-6 or np.abs(ql[-1] - b["q"]).max() > 1e-6:
            raise IKError("search leg slicing failed")
        legs.append((tl, ql))
    return stops, legs


def camera_move(ik: ArmIK, q_from: np.ndarray, cam_to: np.ndarray, *, speed_m_s: float = 0.05,
                speed_fraction: float = 0.6) -> tuple[np.ndarray, np.ndarray, dict]:
    """The camera, looking straight down, in a straight line from where it is at q_from to cam_to."""
    T_cl, _ = ct.camera_frames(kinematics.load_end_effector())
    down = np.array([0.0, 0.0, -1.0])
    cam_from = ik.fk_frame(q_from, T_cl)[:3, 3]
    pts = _line(cam_from, cam_to, 40)
    pc = Piece(pts, np.tile(down, (len(pts), 1)), speed_m_s, True, "to_scan")
    tl, pl, nl, _ = time_pieces([pc], ramp_s=0.8)
    ql = ArmIK.follow(ik, pl, nl, q_from, max_joint_step_rad=0.08, T_tip=T_cl)
    tl, _f = slow_to_fit(tl, ql, speed_fraction)
    clear = check_motion_clearance(ik, ql)
    if clear["min_gripper_z_m"] < ct.TIP_Z_MIN_M:      # the same 15 mm over the guard floor as the trace keeps
        raise IKError(f"gripper_link would go to z {clear['min_gripper_z_m']:.3f} m on the way to the scan pose "
                      f"(min {ct.TIP_Z_MIN_M:.3f} m = floor {GRIPPER_FLOOR_Z_M} + 15 mm): raise --scan-view-m")
    reached = ik.fk_frame(ql[-1], T_cl)[:3, 3]
    if np.linalg.norm(reached - cam_to) > 0.005:
        raise IKError(f"scan pose not reached ({np.linalg.norm(reached - cam_to) * 1000:.0f} mm off)")
    return tl, ql, clear


def lift_pixels(mask: np.ndarray, z: float, intr: dict, T_base_opt: np.ndarray, step: int = 7) -> np.ndarray:
    """Every step-th pixel of a crack component, lifted to base_link at the surface depth z (locate_crack's ring
    median): the crack's footprint on the table as this view saw it."""
    ys, xs = np.nonzero(mask)
    ys, xs = ys[::step], xs[::step]
    p = np.stack([(xs - intr["ppx"]) / intr["fx"] * z, (ys - intr["ppy"]) / intr["fy"] * z, np.full(len(xs), z),
                  np.ones(len(xs))], 1)
    return (p @ T_base_opt.T)[:, :3]


def merge_views(views: list[dict]) -> dict:
    """One crack from all the sweep views: the best-scoring view's centre anchors it; points of every view within
    MERGE_RADIUS_M of it are pooled. Its ends are the extremes along the pooled points' main axis (xy)."""
    best = max(views, key=lambda v: v["loc"]["score"])
    c0 = np.array(best["loc"]["target_base_m"], float)
    pts = np.vstack([v["points"] for v in views])
    pts = pts[np.linalg.norm(pts[:, :2] - c0[:2], axis=1) <= MERGE_RADIUS_M]
    used = sorted({v["stop"] for v in views
                   if np.linalg.norm(np.array(v["loc"]["target_base_m"])[:2] - c0[:2]) <= MERGE_RADIUS_M})
    c = pts.mean(axis=0)
    _, _, vt = np.linalg.svd(pts[:, :2] - c[:2], full_matrices=False)
    u = np.array([vt[0][0], vt[0][1], 0.0])
    s = (pts - c) @ u
    z = float(np.median(pts[:, 2]))
    e0, e1 = c + u * s.min(), c + u * s.max()
    centre = np.array([(e0[0] + e1[0]) / 2, (e0[1] + e1[1]) / 2, z])
    fit = np.vstack([pts, e0 - u * FIT_MARGIN_M, e1 + u * FIT_MARGIN_M])
    fit[:, 2] = z
    return {"centre": centre, "ends": np.vstack([e0, e1]).round(4), "length_m": float(s.max() - s.min()),
            "n_views": len(used), "stops": used, "points": pts, "fit_points": fit}


def fits_in_view(T_base_opt: np.ndarray, intr: dict, pts: np.ndarray) -> bool:
    uv = ct.project(T_base_opt, intr, pts)
    W, H = int(intr["width"]), int(intr["height"])
    return bool((uv[:, 0] >= FIT_BORDER_PX).all() and (uv[:, 0] <= W - FIT_BORDER_PX).all()
                and (uv[:, 1] >= FIT_BORDER_PX).all() and (uv[:, 1] <= H - FIT_BORDER_PX).all())


TRACE_TILT_MAX_DEG = 30.0     # --trace-tilt: the smooth run's own max_tilt_deg (the planner never goes past it here)


def trace_plan_kwargs(a: argparse.Namespace, q_start: np.ndarray, component: int | None,
                      log: logging.Logger) -> dict:
    """The keyword arguments of the trace's ct.plan_trace call. Without --trace-tilt they are exactly the call before
    2026-11-18 (no `tilts` key: the planner tries 0, 10, 20, 30 deg, first feasible wins). --trace-tilt DEG forces that
    one tilt (plan_trace(tilts=[DEG])); a tilt that cannot be followed is an IKError, i.e. no trace, the arm goes home."""
    kw = dict(hover_m=a.hover_m, approach_m=a.approach_m, trace_speed=a.trace_speed, transit_speed=0.05,
              max_tilt_deg=30.0, min_length_m=0.01, all_paths=False, max_segments=1, smooth=5, flat=True,
              speed_fraction=0.6, log=log, component=component, q_start=q_start, sigma_k=a.hover_sigma_k)
    if getattr(a, "trace_tilt", None) is not None:
        kw["tilts"] = [float(a.trace_tilt)]
    return kw


def _tilt_deg(s: str) -> float:
    v = float(s)
    if not 0.0 <= v <= TRACE_TILT_MAX_DEG:
        raise argparse.ArgumentTypeError(f"--trace-tilt must be in [0, {TRACE_TILT_MAX_DEG:g}] deg, got {v:g}")
    return v


# ---- the runner's state ----------------------------------------------------------------------------------------------

class RunEnded(RuntimeError):
    """The runner left the chain (returned, parked, aborted, or refused a segment)."""


def wait_hold(state_file: Path, chain_dir: Path, index: int, q_expect: np.ndarray, not_before_ns: int,
              timeout_s: float, start_wait_s: float | None, log: logging.Logger) -> dict:
    """Until the runner holds the end of segment `index` (state mode chain_hold, chain_index == index, its reference
    on q_expect, measured joints within ct.SAG_TOL_RAD and still) for HOLD_SETTLE_S. Raises RunEnded if the run
    left the chain or refused seg `index`, TimeoutError if it takes too long."""
    t_end = time.monotonic() + (timeout_s if start_wait_s is None else max(timeout_s, start_wait_s))
    started = start_wait_s is None
    window: list[dict] = []
    last = None
    last_new = time.monotonic()
    refused = chain_dir / f"seg_{index:03d}.refused.json"
    while time.monotonic() < t_end:
        if index > 0 and refused.exists():
            try:
                why = "; ".join(json.loads(refused.read_text()).get("problems", [])[:3])
            except (OSError, json.JSONDecodeError):
                why = "?"
            raise RunEnded(f"the runner refused seg_{index:03d}: {why}")
        s = ct.read_state(state_file, not_before_ns)
        if started and time.monotonic() - last_new > STATE_STALE_S:
            raise RunEnded(f"the runner stopped publishing its state ({STATE_STALE_S:.0f} s): it has ended")
        if s is not None and s["wall_time_ns"] != last:
            last, last_new = s["wall_time_ns"], time.monotonic()
            if not started and s.get("mode") not in ("settle", "to_zero", "wait_go"):
                started, t_end = True, time.monotonic() + timeout_s
            if s.get("mode") in ("park", "guard_hold") or (s.get("segment_kind") == "return"):
                raise RunEnded(f"the arm is no longer in the chain (mode {s.get('mode')}, {s.get('segment_kind')})")
            ok = (s.get("mode") == "chain_hold" and s.get("chain_index") == index
                  and np.abs(np.array(s["ref_rad"]) - q_expect).max() <= ct.REF_TOL_RAD
                  and np.abs(np.array(s["positions_rad"]) - q_expect).max() <= ct.SAG_TOL_RAD
                  and np.abs(np.array(s["velocity_rad_s"])).max() <= 0.05)
            window = [w for w in window + [s] if ok and s["wall_time_ns"] - w["wall_time_ns"] <= HOLD_SETTLE_S * 1e9]
            if ok and window and s["wall_time_ns"] - window[0]["wall_time_ns"] >= (HOLD_SETTLE_S - 0.1) * 1e9:
                qs = np.array([w["positions_rad"] for w in window])
                if float(np.ptp(qs, axis=0).max()) < 0.003:
                    return s
        time.sleep(0.03)
    raise TimeoutError(f"the arm did not come to rest at the end of segment {index} within {timeout_s:.0f} s")


def still_holding(state_file: Path, index: int, not_before_ns: int) -> bool:
    s = ct.read_state(state_file, not_before_ns)
    return bool(s and s.get("mode") == "chain_hold" and s.get("chain_index") == index
                and np.abs(np.array(s["velocity_rad_s"])).max() <= 0.05)


# ---- cameras -------------------------------------------------------------------------------------------------------

class SimCamera:
    """What the wrist camera sees of a print on the table, rendered at the arm's measured pose (ct.render_view)."""

    def __init__(self, image: Path, center: list[float], width_m: float, like: Path, state_file: Path):
        self.photo = np.array(Image.open(image).convert("RGB"))
        self.center, self.width_m, self.state_file = np.array(center, float), width_m, state_file
        info = json.loads((Path(like) / "session.json").read_text())
        self.session_info = dict(info, device=dict(info.get("device", {}), serial="rendered", name="smooth_run sim"))
        self.ik = ArmIK()
        self.n = 0
        self.dropouts: list = []
        self.last_error = None

    def burst(self, n: int, on_frame=None) -> list:
        from crackvision.recording import CaptureFrame
        s = ct.read_state(self.state_file)
        ci = self.session_info["color_intrinsics"]
        ds = float(self.session_info["depth_scale_m_per_unit"])
        rgb, depth, _cov = ct.render_view(self.photo, s["positions_rad"], ci, ds, self.center, np.array([0, 0, 1.0]),
                                          self.width_m, self.ik)
        out = []
        for _ in range(n):
            self.n += 1
            out.append(CaptureFrame(frame_index=self.n, color_rgb=rgb, depth_u16=depth, color_timestamp=self.n / 30,
                                    color_timestamp_domain="system_time", depth_timestamp=self.n / 30,
                                    depth_timestamp_domain="system_time", color_frame_number=self.n,
                                    depth_frame_number=self.n, host_monotonic_ns=time.monotonic_ns(),
                                    extra={"rendered": True}))
            if on_frame:
                on_frame()
        return out

    def preview(self):
        """--viz: what the camera sees now (rendered at the measured pose)."""
        s = ct.read_state(self.state_file)
        if s is None:
            return None
        ci = self.session_info["color_intrinsics"]
        ds = float(self.session_info["depth_scale_m_per_unit"])
        rgb, depth, _ = ct.render_view(self.photo, s["positions_rad"], ci, ds, self.center, np.array([0, 0, 1.0]),
                                       self.width_m, self.ik)
        return rgb, depth, ds, ci

    def close(self) -> None:
        pass


class SimSpecimenCamera:
    """The 3D-printed plate (specimens/crack_01) rendered by crackvision.synth_d405 at the arm's measured pose, lying
    at --sim-specimen X Y YAW_DEG on the table: unlike SimCamera (a flat photo) it has the fiducial holes and the
    groove, so the trace frames register and tools/trace_accuracy.py can be rehearsed (2026-11-12)."""

    def __init__(self, plate: list[float], state_file: Path, t0_ns: int, root: Path, log: logging.Logger):
        import math
        from crackvision import depth_session as ds
        self.cam = ds.SimDepthCamera(state_file, t0_ns, ds.T_base_plate(plate[:2], math.radians(plate[2]),
                                                                      ds.PLATE_TOP_Z_M), root, log)
        intr = dict(self.cam.intr)
        self.session_info = self.cam._info(int(intr["width"]), int(intr["height"]), intr, 1e-4)
        self.dropouts: list = []
        self.last_error = None
        self.plate = list(plate)
        self.glitch: tuple[int, int, float] | None = None     # --sim-glitch-frames: (first, last, dx mm) of the trace
        self.trace_bursts = -1                               # bursts since shift_plate / start_trace (-1: not yet)

    def shift_plate(self, dx_mm: float, dy_mm: float, dyaw_deg: float) -> dict:
        """--sim-specimen-shift (simulation only): from now on the plate is rendered moved by (dx, dy) mm in base_link
        and turned by dyaw about its centre, i.e. a KNOWN calibration error between the plan (made from the scan) and
        what the camera sees during the trace. Returns both plate transforms for the record."""
        import math
        from crackvision import depth_session as ds
        before = self.cam.T_bp.copy()
        x, y, yaw = self.plate
        self.cam.T_bp = ds.T_base_plate((x + dx_mm / 1000.0, y + dy_mm / 1000.0), math.radians(yaw + dyaw_deg),
                                        ds.PLATE_TOP_Z_M)
        return {"shift_mm_deg": [dx_mm, dy_mm, dyaw_deg], "T_base_plate_scan": before.round(6).tolist(),
                "T_base_plate_trace": self.cam.T_bp.round(6).tolist()}

    def start_trace(self) -> None:
        self.trace_bursts = 0

    def burst(self, n: int, on_frame=None) -> list:
        g, k = self.glitch, self.trace_bursts
        if self.trace_bursts >= 0:
            self.trace_bursts += 1
        if g is not None and g[0] <= k <= g[1]:
            # --sim-glitch-frames: this burst is rendered with the plate moved g[2] mm further in x (a wrong camera
            # view); the recorded plate pose (frame extra, the truth) stays the physical one
            true_T = self.cam.T_bp.copy()
            self.cam.T_bp = true_T.copy()
            self.cam.T_bp[0, 3] += g[2] / 1000.0
            try:
                frames, info = self.cam.burst(n)
            finally:
                self.cam.T_bp = true_T
            for f in frames:
                f.extra["T_base_plate"] = true_T.tolist()
                f.extra["glitch_mm"] = g[2]
        else:
            frames, info = self.cam.burst(n)
        self.session_info = info
        for _ in frames:
            if on_frame:
                on_frame()
        return frames

    def preview(self):
        try:
            frames, info = self.cam.burst(1)
        except Exception:  # noqa: BLE001
            return None
        f = frames[0]
        return f.color_rgb, f.depth_u16, float(info["depth_scale_m_per_unit"]), info["color_intrinsics"]

    def close(self) -> None:
        pass


class LiveCamera:
    """The live D405. With pump=True (--viz) one thread reads every frame: the live view gets the latest, a burst
    gets the next n (after 2 skipped); without it, bursts read the camera directly, as before."""

    def __init__(self, cam, pump: bool = False):
        self.cam = cam
        self.lock = threading.Lock()
        self.latest = None
        self.collect: list | None = None
        self.need, self.skip, self.on_frame = 0, 0, None
        self._stop = threading.Event()
        self._pump = None
        if pump:
            self._pump = threading.Thread(target=self._run_pump, daemon=True, name="camera_pump")
            self._pump.start()

    def _run_pump(self) -> None:
        warned = False
        while not self._stop.is_set() and not self.cam.closed and not getattr(self.cam, "exhausted", False):
            try:
                f = self.cam.read(timeout_s=1.0)
                if f is None:
                    time.sleep(0.005)          # a source that returns at once (exhausted / reconnecting): no spin
                    continue
                cb = None
                with self.lock:
                    self.latest = f
                    if self.collect is not None:
                        if self.skip > 0:
                            self.skip -= 1
                        elif len(self.collect) < self.need:
                            self.collect.append(f)
                            cb = self.on_frame
                if cb:
                    cb()
            except Exception as exc:  # noqa: BLE001  the pump must outlive one bad frame / callback
                if not warned:
                    logging.getLogger("smooth_run").warning("camera pump: %s: %s (continuing)", type(exc).__name__, exc)
                    warned = True
                time.sleep(0.01)

    def preview(self):
        with self.lock:
            f = self.latest
        info = self.cam.session_info
        if f is None or not info:
            return None
        return f.color_rgb, f.depth_u16, float(info["depth_scale_m_per_unit"]), info["color_intrinsics"]

    @property
    def session_info(self):
        return self.cam.session_info

    @property
    def dropouts(self):
        return list(self.cam.dropouts)

    @property
    def last_error(self):
        return self.cam.last_error

    def burst(self, n: int, on_frame=None) -> list:
        if self._pump is not None:
            with self.lock:
                self.collect, self.need, self.skip, self.on_frame = [], n, 2, on_frame
            t_end = time.monotonic() + 4.0 + 0.2 * n
            while time.monotonic() < t_end and not self.cam.closed:
                with self.lock:
                    if len(self.collect) >= n:
                        break
                time.sleep(0.01)
            with self.lock:
                frames, self.collect, self.on_frame = self.collect, None, None
            return frames
        ct.read_burst(self.cam, ct.FLUSH_FRAMES)
        t_end = time.monotonic() + 4.0 + 0.2 * n
        frames: list = []
        while len(frames) < n and time.monotonic() < t_end and not self.cam.closed:
            f = self.cam.read(timeout_s=1.0)
            if f is not None:
                frames.append(f)
                if on_frame:
                    on_frame()
        return frames

    def close(self) -> None:
        self._stop.set()
        if self._pump is not None:
            self._pump.join(timeout=2.0)
        self.cam.close()


# ---- the run -------------------------------------------------------------------------------------------------------

class Run:
    def __init__(self, cfg: Config, args: argparse.Namespace, log: logging.Logger):
        self.cfg, self.args, self.log = cfg, args, log
        self.chain = Path(args.chain_dir)
        self.state = Path(args.state_file)
        self.case = naming.derive_case_id(Path(f"{args.case}.png"))
        self.out = ct.trace_dir(cfg.root) / f"{self.case}_smooth"
        self.ik = ArmIK()
        self.seg = 0                       # segments written so far (the runner's chain_index after each one)
        self.t0_ns = time.time_ns()
        self.record: dict = {"schema": SCHEMA, "case": self.case, "t0_wall_ns": self.t0_ns, "events": []}
        self.viz = None
        self.model_lock = threading.Lock()
        self.tracker = None                # --trace-tracker shadow|apply: the live trace tracker (worker thread)

    def event(self, what: str, **kw) -> None:
        self.record["events"].append({"t_s": round((time.time_ns() - self.t0_ns) / 1e9, 2), "what": what, **kw})
        line = (f"[{(time.time_ns() - self.t0_ns) / 1e9:6.1f} s] {what}"
                + ("" if not kw else "  " + ", ".join(f"{k}={v}" for k, v in kw.items() if k != "detail")))
        print(line, flush=True)
        if self.viz is not None:
            self.viz.text(line)
            self.viz.on_event(what, kw)

    def draw_seg(self, index: int, q: np.ndarray, kind: str) -> None:
        if self.viz is None:
            return
        T_cl, _ = ct.camera_frames(kinematics.load_end_effector())
        qq = q[:: max(1, len(q) // 300)]
        self.viz.segment(index, kind, np.array([self.ik.fk(x)[:3, 3] for x in qq]),
                         np.array([self.ik.fk_frame(x, T_cl)[:3, 3] for x in qq]))

    def write_seg(self, t: np.ndarray, q: np.ndarray, purpose: str, notes: str, extra: dict | None = None,
                  kind: str = "sweep") -> None:
        self.seg += 1
        self.draw_seg(self.seg, q, kind)
        doc = trajectory_doc(t, q, producer="crackvision.smooth_run", purpose=purpose, notes=notes, extra=extra)
        f = self.chain / f"seg_{self.seg:03d}.json"
        tmp = self.chain / f".seg_{self.seg:03d}.tmp"
        tmp.write_text(json.dumps(doc, indent=1) + "\n")
        tmp.replace(f)
        (self.out / f.name).write_text(json.dumps(doc, indent=1) + "\n")

    def finish(self, why: str) -> None:
        self.chain.mkdir(parents=True, exist_ok=True)   # before the runner started: it then refuses (not empty)
        (self.chain / "finish").write_text(why + "\n")
        self.event("home: the arm returns to the fold and switches off", why=why)

    def hold(self, q: np.ndarray, first: bool = False) -> dict:
        return wait_hold(self.state, self.chain, self.seg, q, self.t0_ns, WAIT_POSE_S,
                         START_WAIT_S if first else None, self.log)

    def look(self, n: int, q: np.ndarray, tag: str):
        """A burst at the pose held now -> (frames, info, state) or None if the camera or the arm let it down."""
        for attempt in range(3):
            states: list[dict] = []

            def grab_state() -> None:            # the arm state next to every frame (capture record: <= 0.1 s skew)
                s = ct.read_state(self.state, self.t0_ns)
                if s is not None:
                    states.append(s)
            frames = self.camera.burst(n, grab_state)
            s1 = ct.read_state(self.state, self.t0_ns)
            self.burst_states = states + ([s1] if s1 else [])
            if len(frames) < n:
                self.log.warning("%s: camera dropout (%d of %d frames; %s)", tag, len(frames), n, self.camera.last_error)
                continue
            if s1 is None or not still_holding(self.state, self.seg, self.t0_ns):
                self.log.warning("%s: the arm moved during the burst", tag)
                continue
            # 2026-11-12 log analysis: the plate's brightness swung 92-233 between stops (40 % saturated once) and the
            # record had no exposure to explain it (firmware 5.15 auto-exposure): keep what the camera reported
            exp = [f.extra.get("exposure_us") for f in frames if getattr(f, "extra", None)]
            gain = [f.extra.get("gain") for f in frames if getattr(f, "extra", None)]
            dexp = [f.extra.get("depth_exposure_us") for f in frames if getattr(f, "extra", None)]
            dexp = [e for e in dexp if e is not None]
            grey = [float(np.median(f.color_rgb[::8, ::8])) for f in frames]
            self.record.setdefault("bursts", []).append(
                {"tag": tag, "frames": len(frames), "exposure_us": [e for e in exp if e is not None][:: max(1, len(frames) // 6)],
                 "gain": sorted({g for g in gain if g is not None}), "median_grey": round(float(np.median(grey)), 1),
                 # the D405's AE lives on the depth sensor: still changing inside the burst = not settled at the stop
                 "depth_exposure_us": dexp[:: max(1, len(dexp) // 6)],
                 "ae_settled": (bool(max(dexp) <= 1.05 * min(dexp)) if dexp and min(dexp) > 0 else None),
                 "saturated_fraction": round(float(np.mean([(f.color_rgb[::4, ::4] >= 250).all(axis=2).mean()
                                                             for f in frames])), 4)})
            return frames, self.camera.session_info, s1
        return None

    def specimen_config(self) -> list[str]:
        """--specimen (the 3D-printed crack plate, docs/LAB_RUNBOOK_2026-11-05.md): crack_filter.groove_filter on and
        path3d.lift_method band_plane, for this run only (in memory, and a copy of config/project.yaml with those two
        keys for path3d). Returns the --config/--root args for path3d."""
        import yaml
        if not self.args.specimen:
            return []
        self.cfg.raw.setdefault("crack_filter", {})["groove_filter"] = True
        self.cfg.raw.setdefault("path3d", {})["lift_method"] = "band_plane"
        src = Path(self.args.config) if self.args.config else self.cfg.root / "config" / "project.yaml"
        doc = yaml.safe_load(src.read_text()) or {}
        doc.setdefault("crack_filter", {})["groove_filter"] = True
        doc.setdefault("path3d", {})["lift_method"] = "band_plane"
        out = self.out / "project.specimen.yaml"
        out.write_text("# smooth_run --specimen: config/project.yaml with groove_filter on, lift_method band_plane\n"
                       + yaml.safe_dump(doc, sort_keys=False))
        self.record["config"] = {"specimen": True, "groove_filter": True, "lift_method": "band_plane"}
        return ["--config", str(out)]

    def start_viz(self, predictor) -> None:
        """--viz: the Rerun viewer (crackvision.live_viz). Never fatal: without it the run is the same."""
        try:
            from crackvision.live_viz import LiveViz
            _, T_opt = ct.camera_frames(kinematics.load_end_effector())
            save = self.args.viz_save or (self.out / "run.rrd")
            self.viz = LiveViz(self.state, T_opt, save=save, spawn=not self.args.viz_no_window)
            self.record["viz_recording"] = str(save)
            self.viz.preview = self.camera.preview
            self.viz.cfg = self.cfg
            if not isinstance(self.camera, LiveCamera):
                self.viz.preview_min_period = 1.0   # a simulated camera renders every preview: 1 Hz is plenty
            self.viz.tool_tip = lambda q: self.ik.fk(q)[:3, 3]

            def model(rgb):
                if not self.model_lock.acquire(blocking=False):
                    return None                     # a burst is being analysed: the live mask waits
                try:
                    return predictor.predict_probs(rgb)
                finally:
                    self.model_lock.release()
            self.viz.model = model
        except Exception as exc:  # noqa: BLE001
            self.log.warning("live view not available: %s", exc)
            self.viz = None

    def main(self) -> int:
        a, log = self.args, self.log
        from crackvision import crack_filter as cf
        from crackvision.live_predictor import LivePredictor
        self.out.mkdir(parents=True, exist_ok=True)
        for f in self.out.glob("*"):
            if f.is_file():
                f.unlink()
        import shutil                            # an earlier run's trace frames must never be scored as this run's
        shutil.rmtree(self.out / "trace_frames", ignore_errors=True)
        self.path3d_cfg = self.specimen_config()
        try:
            stops, legs = search_segments(a.search_view_m, log)
        except IKError as exc:
            log.error("search refused: %s", exc)
            return EXIT_PRECONDITION
        q0 = stops[0]["q"]
        first = trajectory_doc(np.array([0.0, FIRST_HOLD_S]), np.vstack([q0, q0]), producer="crackvision.smooth_run",
                               purpose="test", notes=f"smooth run {self.case}: fold -> search stop 0 (camera "
                               f"{a.search_view_m} m above the table, looking down); the rest is chained")
        check_motion_clearance(self.ik, np.vstack([q0, q0]))
        Path(a.first).write_text(json.dumps(first, indent=1) + "\n")
        self.record |= {"search_stops": [s["camera_m"].round(4).tolist() for s in stops], "first": str(a.first)}
        # camera + model up before the arm starts
        if a.sim_specimen:
            self.camera = SimSpecimenCamera(a.sim_specimen, self.state, self.t0_ns, self.cfg.root, log)
        elif a.sim_image:
            self.camera = SimCamera(Path(a.sim_image), a.sim_print_center, a.sim_print_width_m, Path(a.sim_like),
                                    self.state)
        else:
            cam = ct.open_live_camera(self.cfg, a, log)
            if cam is None:
                return EXIT_PRECONDITION
            self.camera = LiveCamera(cam, pump=a.viz)
            info0 = cam.session_info or {}
            self.record["camera"] = {"device": info0.get("device"), "sensor_options": info0.get("sensor_options"),
                                     "ae_roi": info0.get("ae_roi")}
        params = cf.FilterParams.from_config(self.cfg)
        predictor = LivePredictor(self.cfg, tta=cf.config_flag(self.cfg, "tta", False))
        ct.warm_up(self.cfg, predictor, True)
        if a.viz:
            self.start_viz(predictor)
            self.draw_seg(0, np.vstack([q0, q0]), "first")
        ct.mark_ready(a, "smooth_run")
        self.event("ready: camera + crack model up; waiting for the go at the fold")
        self.predictor = predictor
        try:
            return self._run(stops, legs, predictor, params)
        except RunEnded as exc:
            self.event("the run left the chain", detail=str(exc))
            log.error("%s", exc)
            if "refused" in str(exc):
                self.finish(str(exc))      # the runner still holds the last pose: send it home now, not after the wait
            return EXIT_RUNTIME
        except TimeoutError as exc:
            log.error("%s", exc)
            self.finish(f"timeout: {exc}")
            return EXIT_RUNTIME
        except Exception as exc:  # noqa: BLE001  never leave the arm holding: send it home
            log.exception("smooth run failed")
            self.finish(f"error: {type(exc).__name__}: {exc}")
            return EXIT_RUNTIME
        finally:
            if self.tracker is not None:      # the run ended inside the trace (after finish() above): never wait
                self.stop_tracker(wait=False)
            if self.viz is not None:
                self.viz.close()
            self.camera.close()
            self.record["camera_dropouts"] = self.camera.dropouts
            (self.out / "smooth_run.json").write_text(json.dumps(self.record, indent=1, default=str) + "\n")

    def _run(self, stops, legs, predictor, params) -> int:
        from crackvision import crack_filter as cf
        from crackvision.recording import _write_depth_png
        a, log = self.args, self.log
        _, T_opt = ct.camera_frames(kinematics.load_end_effector())
        views: list[dict] = []
        intr = None
        for k, st in enumerate(stops):
            self.hold(st["q"], first=(k == 0))
            got = self.look(a.burst, st["q"], f"stop {k}")
            loc = None
            if got is not None:
                frames, info, s1 = got
                tail = frames[len(frames) // 2:]
                scores = [ct.sharpness(fr.color_rgb) for fr in tail]
                with self.model_lock:
                    kk, prob, vm, binfo = cf.burst_probabilities(predictor, [fr.color_rgb for fr in tail], scores,
                                                                 params)
                f = tail[kk]
                ds, intr = float(info["depth_scale_m_per_unit"]), info["color_intrinsics"]
                res = cf.analyse(prob, params, gray=cf.to_gray(f.color_rgb), depth_u16=f.depth_u16, depth_scale=ds,
                                 intrinsics=intr, vote_mask=vm)
                T = self.ik.fk_frame(s1["positions_rad"], T_opt)
                best = res.best
                if best:
                    comp = res.component_mask(best["id"])
                    loc = ct.locate_crack(res.accepted_mask.astype(np.uint8), f.depth_u16, ds, intr, T,
                                          component=comp, valid_range_m=params.working_range_m)
                    if loc:
                        loc |= {k2: best[k2] for k2 in ("id", "score", "length_mm", "width_mm", "mean_p")}
                        views.append({"stop": k, "loc": loc, "points": lift_pixels(comp, loc["depth_m"], intr, T)})
                tag = f"stop_{k:02d}"
                Image.fromarray(f.color_rgb).save(self.out / f"{tag}_color.png")
                _write_depth_png(f.depth_u16, self.out / f"{tag}_depth.png")
                ov = cf.overlay(f.color_rgb, res)
                Image.fromarray(ov).save(self.out / f"{tag}_overlay.png")
                if self.viz is not None:
                    self.viz.stop_overlay(k, ov)
                (self.out / f"{tag}_components.json").write_text(json.dumps(
                    cf.to_doc(res, params, case_id=f"{self.case}_{tag}", extra={"burst": binfo}), indent=1) + "\n")
            if loc:
                self.event(f"sweep stop {k + 1}/{len(stops)}: crack seen", length_mm=round(loc["length_mm"]),
                           p=round(loc["mean_p"], 2), centre_m=loc["target_base_m"], edge=loc["touches_border"])
            else:
                self.event(f"sweep stop {k + 1}/{len(stops)}: no crack" + ("" if got else " (no usable burst)"))
            if k < len(legs):
                tl, ql = legs[k]
                self.write_seg(tl, ql, "test", f"sweep leg stop {k} -> stop {k + 1}", kind="sweep")
        self.record["search"] = {"views": [{"stop": v["stop"], "located": v["loc"]} for v in views]}
        if not views:
            self.finish("no crack at any sweep stop")
            return EXIT_PRECONDITION
        # ---- the whole crack from every view; the scan is centred on it and high enough to see all of it ----------
        crack = merge_views(views)
        self.record["search"]["merged"] = {k2: (v.tolist() if isinstance(v, np.ndarray) else v)
                                           for k2, v in crack.items() if k2 != "points"}
        target = crack["centre"]
        if self.viz is not None:
            self.viz.crack(views, crack)
        self.event(f"whole crack from {crack['n_views']} view(s)", length_mm=round(crack["length_m"] * 1000),
                   centre_m=target.round(3).tolist())
        q_from = stops[-1]["q"]
        view, tried = max(a.scan_view_m, SCAN_VIEW_M), []
        while True:          # the lowest height (1 cm steps) where the move in clears every floor and the whole
            cam_scan = target + np.array([0.0, 0.0, view])          # crack (+ margin) is inside the image
            try:
                tl, ql, clear = camera_move(self.ik, q_from, cam_scan)
                T_scan = self.ik.fk_frame(ql[-1], T_opt)
                if not fits_in_view(T_scan, intr, crack["fit_points"]):
                    raise IKError("the whole crack would not fit in the image")
                break
            except IKError as exc:
                tried.append(f"{view * 100:.0f} cm: {exc}")
                view = round(view + 0.01, 3)
                if view > SCAN_VIEW_MAX_M + 1e-9:
                    self.finish("scan pose: " + " | ".join(tried[-2:]))
                    return EXIT_PRECONDITION
        if tried:
            self.event(f"scan height {view * 100:.0f} cm", why=tried[-1])
        a.scan_view_m = view
        q_scan = ql[-1]
        self.write_seg(tl, ql, "test", f"camera to {a.scan_view_m} m above the whole crack at {target.round(3).tolist()}",
                       extra={"scan": {"target_m": target.tolist(), "view_m": a.scan_view_m, "clearance": clear}},
                       kind="move_in")
        self.event(f"moving in: camera {a.scan_view_m * 100:.0f} cm above the crack", seconds=round(float(tl[-1]), 1))
        self.hold(q_scan)
        got = self.look(a.scan_burst, q_scan, "scan")
        if got is None:
            self.finish("no usable burst at the scan pose")
            return EXIT_RUNTIME
        frames, info, s1 = got
        scores = [ct.sharpness(f.color_rgb) for f in frames]
        f = frames[int(np.argmax(scores))]
        capture_ns = time.time_ns() - (time.monotonic_ns() - f.host_monotonic_ns)
        s1 = min(self.burst_states, key=lambda s: abs(s["wall_time_ns"] - capture_ns))
        if abs(s1["wall_time_ns"] - capture_ns) > 0.08e9:
            log.warning("scan: nearest arm state is %.3f s from the frame", abs(s1["wall_time_ns"] - capture_ns) / 1e9)
        src = ct.write_case(self.cfg, self.case, f, info, s1, capture_ns,
                            "d405_rendered" if (a.sim_image or a.sim_specimen) else "d405_live",
                            str(a.sim_image or f"specimen {a.sim_specimen}") if (a.sim_image or a.sim_specimen)
                            else str(info.get("device", {}).get("serial", "d405")),
                            synthetic=bool(a.sim_image or a.sim_specimen))
        from crackvision import camera_pipeline as cp
        with self.model_lock:
            from crackvision.live_predictor import refine_scales_from_config
            kk, prob, res, binfo = cp.filter_burst(predictor, frames, scores, info, params,
                                                   refine_scales=refine_scales_from_config(self.cfg))
        rc = cp.filtered_perception(self.cfg, self.case, src, res, prob, params,
                                    extra={"source": "smooth_run scan", "burst": binfo,
                                           "frame_index": int(frames[kk].frame_index)})
        cp.print_components(res, indent="    ")
        if self.viz is not None:
            from crackvision import crack_filter as cf2
            self.viz.image("stops/scan", cf2.overlay(frames[kk].color_rgb, res))
        if rc != EXIT_OK or not res.summary["accepted_components"]:
            self.finish("no accepted crack at the scan pose" if rc == EXIT_OK else f"perception failed ({rc})")
            return EXIT_PRECONDITION
        self.event("scan: crack confirmed close up", accepted=res.summary["accepted_components"])
        # ---- trace: plan from the scan pose ------------------------------------------------------------------------
        from crackvision import path3d
        if path3d.main(["--root", str(self.cfg.root), *self.path3d_cfg, "--cases", self.case, "-q"]) != EXIT_OK:
            self.finish("path3d failed")
            return EXIT_PRECONDITION
        doc = json.loads((self.cfg.root / "data" / "paths3d" / f"{self.case}_paths3d.json").read_text())
        sel = ct.select_crack(self.cfg.root, self.case)
        try:
            t, q, plan = ct.plan_trace(doc, **trace_plan_kwargs(a, q_scan, sel["paths_component"] if sel else None, log))
        except IKError as exc:
            self.finish(f"no trace: {exc}")
            return EXIT_PRECONDITION
        if np.abs(q[0] - q_scan).max() > 1e-3:
            self.finish("trace does not start at the scan pose")
            return EXIT_RUNTIME
        if a.gravity_check:
            # the runner's --gravity-model pre-check, here, before anything is sent: a trace that reaches too far
            # (2026-11-12: a crack point beyond ~0.30 m from the J1 axis) would be refused at the hold anyway
            from crackvision import gravity_model as gmod
            # every ~400th sample + the last pose + the runner's return from it to the fold (it checks that too,
            # demo_move chain_preflight on the ReturnPath; a straight joint-space line is the min-jerk path's shape)
            Qc = np.vstack([q[:: max(1, len(q) // 400)], q[-1:], np.linspace(q[-1], np.zeros(6), 40)])
            w = gmod.worst_ff_gravity(Qc)
            self.record["trace_gravity"] = {n: {"nm": round(w[n]["nm"], 2), "margin_nm": w[n]["margin_nm"]}
                                            for n in ("j2", "j3", "j4")}
            if w["over"]:
                pts = np.array(plan["segments"][0]["surface_points_m"])
                far = float(np.hypot(pts[:, 0], pts[:, 1]).max())
                need = ", ".join("%s %.2f Nm (cap %g)" % (n, w[n]["nm"], w[n]["cap"]) for n in w["over"])
                why = (f"the trace needs {need} "
                       f"with a 0.05 rad sag (the runner's gravity margin): the crack reaches {far:.3f} m from the J1 axis; "
                       "move the plate closer to the arm (every crack point within ~0.29 m) and run again")
                self.event("trace refused before sending", detail=why)
                log.error("%s", why)
                self.finish(f"no trace: {why}")
                return EXIT_PRECONDITION
        rec = json.loads(ct.capture_record.capture_record_path(self.cfg.root, self.case).read_text())
        ct.write_preview(self.cfg, self.case, rec, plan["segments"], self.out / "trace_preview.png")
        s0 = plan["segments"][0]
        if self.viz is not None:
            self.viz.trace(np.array([self.ik.fk(qq)[:3, 3] for qq in q]), np.array(s0["surface_points_m"]))
        self.record["trace"] = {k2: v for k2, v in plan.items() if k2 != "segments"} | {
            "segments": [{k2: v for k2, v in s.items() if k2 != "tool_points_m"} for s in plan["segments"]],
            "selection": sel}
        if a.trace_tilt is not None:          # only with --trace-tilt: the record is unchanged without it
            self.record["trace"]["tilt_forced_deg"] = float(a.trace_tilt)
        seg_extra = self.trace_segment_extra(t, q)
        if a.sim_specimen_shift is not None and isinstance(self.camera, SimSpecimenCamera):
            self.record["sim_plate_shift"] = self.camera.shift_plate(*a.sim_specimen_shift)
            self.event("sim: the rendered plate moved after the scan (a known calibration error)",
                       shift_mm_deg=list(a.sim_specimen_shift))
        if a.sim_glitch_frames is not None and isinstance(self.camera, SimSpecimenCamera):
            g = a.sim_glitch_frames
            self.camera.glitch = (int(g[0]), int(g[1]), float(g[2]))
            self.camera.start_trace()
            self.record["sim_glitch_frames"] = list(g)
        self.write_seg(t, q, "crack_task", f"trace {self.case}: hover {s0['hover_m'] * 100:.1f} cm, tilt "
                       f"{s0['tilt_deg']:.0f} deg", extra=seg_extra, kind="trace")
        self.event("tracing the crack", length_mm=round(s0["length_m"] * 1000), hover_cm=round(s0["hover_m"] * 100, 1),
                   tilt_deg=s0["tilt_deg"], seconds=round(float(t[-1]), 1),
                   hover_floor_3sigma_cm=round(plan["hover_floor_3sigma_m"] * 100, 1),
                   hover_sigma_k=plan["hover_sigma_k"], hover_floor_cm=round(plan["hover_floor_sigma_m"] * 100, 1))
        if a.trace_frames:
            self.capture_during_trace(q[-1], float(t[-1]))
        self.end_tracker_after_trace()
        self.hold(q[-1])
        self.finish("trace done")
        return EXIT_OK

    def capture_during_trace(self, q_end: np.ndarray, duration_s: float) -> None:
        """While the runner plays the trace: a colour + depth frame and the arm state about every TRACE_FRAME_S, into
        <out>/trace_frames/ (tools/trace_accuracy.py measures the fingertip against the crack in them, from the
        camera alone: 2026-11-12 audit recommendation). Reads only; any failure ends the capture, never the run."""
        import shutil
        from crackvision.recording import _write_depth_png
        d = self.out / "trace_frames"
        if d.exists():                      # never mix two runs' frames under one case (2026-11-12 review)
            shutil.rmtree(d)
        d.mkdir(parents=True, exist_ok=True)
        n, t_end = 0, time.monotonic() + duration_s * max(self.args.trace_slow_hint, 1.0) + 30.0
        refused = self.chain / f"seg_{self.seg:03d}.refused.json"
        last_new, last_wall, why = time.monotonic(), None, "trace done"
        info = self.camera.session_info or {}
        (d / "session.json").write_text(json.dumps({"color_intrinsics": info.get("color_intrinsics"),
                                                    "depth_scale_m_per_unit": info.get("depth_scale_m_per_unit"),
                                                    "device": info.get("device"), "case": self.case}, default=str) + "\n")
        try:
            while time.monotonic() < t_end:
                # leave AT ONCE when the trace will not play (2026-11-12 review: a refused segment kept the arm
                # holding at the scan pose until this loop timed out): hold() then raises and finish() sends it home
                if refused.exists():
                    why = "the runner refused the trace segment"
                    break
                s = ct.read_state(self.state, self.t0_ns)
                if s is not None and s["wall_time_ns"] != last_wall:
                    last_wall, last_new = s["wall_time_ns"], time.monotonic()
                if time.monotonic() - last_new > STATE_STALE_S:
                    why = "the runner stopped publishing its state"
                    break
                if s is not None and (s.get("mode") in ("park", "guard_hold") or s.get("segment_kind") == "return"):
                    why = f"the arm left the chain (mode {s.get('mode')})"
                    break
                if still_holding(self.state, self.seg, self.t0_ns):
                    if s is not None and np.abs(np.array(s["ref_rad"]) - q_end).max() <= ct.REF_TOL_RAD:
                        break                               # the trace is done: the arm holds its end
                if s is None or s.get("mode") != "path" or s.get("chain_index") != self.seg:
                    time.sleep(0.05)                        # not playing the trace yet (the runner checks it first)
                    continue
                near: list[dict] = []

                def grab() -> None:          # the arm state next to the frame (it moves: nearest in time is kept)
                    st = ct.read_state(self.state, self.t0_ns)
                    if st is not None:
                        near.append(st)
                fr = self.camera.burst(1, grab)
                grab()
                if not fr or not near:
                    continue
                f = fr[0]
                f_ns = time.time_ns() - (time.monotonic_ns() - f.host_monotonic_ns)
                s = min(near, key=lambda st: abs(st["wall_time_ns"] - f_ns))
                if self.tracker is not None:
                    self.feed_tracker(n, f, f_ns)
                Image.fromarray(f.color_rgb).save(d / f"{n:04d}_color.png")
                _write_depth_png(f.depth_u16, d / f"{n:04d}_depth.png")
                (d / f"{n:04d}.json").write_text(json.dumps(
                    {"state": {k: s.get(k) for k in ("wall_time_ns", "mode", "chain_index", "positions_rad", "ref_rad")},
                     "frame_host_ns": int(f.host_monotonic_ns), "state_skew_ms": round((s["wall_time_ns"] - f_ns) / 1e6, 1),
                     "exposure_us": f.extra.get("exposure_us"),
                     "depth_exposure_us": f.extra.get("depth_exposure_us")}, default=float) + "\n")
                n += 1
                time.sleep(TRACE_FRAME_S)
        except Exception as exc:  # noqa: BLE001
            self.log.warning("trace-frame capture stopped: %s: %s", type(exc).__name__, exc)
        self.record["trace_frames"] = {"dir": str(d), "frames": n, "stopped": why}
        self.event("trace frames recorded", frames=n)


    # ---- --trace-tracker (2026-11-18, opt-in): crackvision.trace_tracker_live during the trace ----------------------

    def trace_segment_extra(self, t: np.ndarray, q: np.ndarray) -> dict:
        """The trace segment's extra keys: {"crack_trace": the record's trace} exactly as before 2026-11-18; with
        --trace-tracker shadow|apply the tracker is started here (and apply adds the correction basis)."""
        seg_extra = {"crack_trace": self.record["trace"]}
        if getattr(self.args, "trace_tracker", "off") != "off":
            seg_extra = self.start_tracker(t, q, seg_extra)
        return seg_extra

    def start_tracker(self, t: np.ndarray, q: np.ndarray, seg_extra: dict) -> dict:
        """Before the trace segment is written: the state poller and the tracker's worker thread; in apply mode the
        segment gets the correction basis (`trace_correction`) and the tracker a writer for <chain>/trace_correction.json.
        Never fatal: a tracker that cannot start is logged and the trace runs as without it (apply: no basis is sent
        then, so the runner cannot apply anything). Returns the segment's extra keys."""
        a = self.args
        from crackvision import trace_tracker as tt
        from crackvision import trace_tracker_live as ttl
        rec: dict = {"mode": a.trace_tracker, "axes": a.trace_tracker_axes, "stage_order": a.trace_tracker_stages,
                     "roi_source": a.trace_tracker_roi, "log": str(self.out / "trace_tracker_live.jsonl")}
        if getattr(a, "trace_tracker_latency_ms", 0.0):
            rec["latency_ms"] = float(a.trace_tracker_latency_ms)
        self.record["trace_tracker"] = rec
        try:
            ee_path = kinematics.end_effector_path(self.cfg.root)
            ee = kinematics.load_end_effector(ee_path)
            _, T_opt = ct.camera_frames(ee)
            import yaml
            obs = ((yaml.safe_load(ee_path.read_text()) or {}).get("tool") or {}).get("observed_in_camera_optical_m")
            tip = (np.asarray(obs, float) if obs is not None
                   else (np.linalg.inv(T_opt) @ np.append(np.asarray(ee.T_gripper_link_tool_tip, float)[:3, 3], 1.0))[:3])
            ik = ArmIK(end_effector=ee)
            plan = tt.PlannedTrace.from_smooth_run(self.record)
            rec |= {"end_effector": str(ee_path), "tip_in_camera_m": tip.tolist()}
            extra = dict(seg_extra)
            writer = nominal = None
            if a.trace_tracker == "apply":
                block, diag = ttl.correction_basis(ik, T_opt, tip, t, q, plan, method="pose",
                                                   axes=a.trace_tracker_axes, runner=ttl.runner_limits(self.cfg.root))
                extra["trace_correction"] = block
                rec["basis"] = diag
                writer = ttl.CorrectionWriter(self.chain, f"seg_{self.seg + 1:03d}.json")
                nominal = ttl.NominalTrace(t, q, plan, ik, T_opt, tip)
            states = ttl.StateHistory()
            self.tracker_poller = ttl.StatePoller(self.state, states, self.t0_ns).start()
            masks = ttl.CrackMasks(self.cfg, predictor=self.predictor, lock=self.model_lock)
            meas = ttl.CrackMeasurer(masks, self.cfg, tip, stage_order=a.trace_tracker_stages,
                                     roi_source=a.trace_tracker_roi)
            tracker = ttl.LiveTracker(plan=plan, ik=ik, T_opt=T_opt, tip_cam=tip, measurer=meas, states=states,
                                      mode=a.trace_tracker, axes=a.trace_tracker_axes, writer=writer, nominal=nominal,
                                      gates=ttl.GateParams(max_age_s=a.trace_tracker_max_age_s),
                                      log_path=self.out / "trace_tracker_live.jsonl",
                                      capture_offset_ms=getattr(a, "trace_tracker_latency_ms", 0.0) or 0.0)
            ci = (getattr(getattr(self, "camera", None), "session_info", None) or {}).get("color_intrinsics") or {}
            shape = (int(ci.get("height", 480)), int(ci.get("width", 848)))
            # the model's shapes autotuned in the worker while the runner checks the segment (~20 s), not on frame 1
            warm = (lambda: masks.warm_up(shape)) if self.predictor is not None else None
            self.tracker = ttl.TrackerThread(tracker, warmup=warm)
            self.event(f"trace tracker on ({a.trace_tracker}, axes {a.trace_tracker_axes})",
                       basis=("in the trace segment" if writer else "none"))
            return extra
        except Exception as exc:  # noqa: BLE001  the tracker never ends the run
            self.log.warning("trace tracker not started: %s: %s", type(exc).__name__, exc)
            rec["error"] = f"{type(exc).__name__}: {exc}"
            self.tracker = None
            return seg_extra

    def feed_tracker(self, n: int, f, f_ns: int) -> None:
        """One trace frame to the tracker (non-blocking; never raises). The capture instant is the frame's host
        arrival (as for the recorded state); a rendered frame carries the exact state it was rendered from."""
        stop = getattr(self.args, "sim_tracker_stop_after", None)
        if stop is not None and n >= stop:          # simulation: the tracker "dies" (no more frames, no more commands)
            return
        try:
            from crackvision import trace_tracker_live as ttl
            info = self.camera.session_info or {}
            ex = getattr(f, "extra", None) or {}
            cap = int(ex["render_state_wall_ns"]) if ex.get("render_state_wall_ns") is not None else int(f_ns)
            keep = {k: ex[k] for k in ("render_state_wall_ns", "render_positions_rad", "T_base_plate", "glitch_mm") if k in ex}
            dev = device_clock(f, int(f_ns))
            self.tracker.submit(ttl.FrameIn(key=f"{n:04d}", rgb=f.color_rgb, depth_u16=f.depth_u16,
                                            depth_scale=float(info["depth_scale_m_per_unit"]),
                                            color_intrinsics=info["color_intrinsics"], capture_wall_ns=cap,
                                            arrival_wall_ns=time.time_ns(),
                                            extra=keep | {"host_wall_ns": int(f_ns)} | ({"device_clock": dev} if dev else {})))
        except Exception as exc:  # noqa: BLE001
            self.record["trace_tracker"].setdefault("feed_errors", []).append(f"{n}: {type(exc).__name__}: {exc}"[:200])

    def end_tracker_after_trace(self) -> None:
        """After the trace-frame loop. Played to its end: the worker finishes its last frame (as before). Refused or
        ended early (2026-11-18 audit): the arm still holds the scan pose until finish(); a tracker still warming up
        (up to 10 s + 1 s) must not keep it there, so it is stopped without waiting."""
        if self.tracker is None:
            return
        stopped = (self.record.get("trace_frames") or {}).get("stopped", "trace done")
        self.stop_tracker(wait=stopped == "trace done")

    def stop_tracker(self, wait: bool = True) -> None:
        """End the tracker. wait=True (the trace played to its end): the worker finishes the waiting frame (up to
        10 s) before the arm is sent home. wait=False (refused / ended early, or after finish()): nothing more is
        written (the writer is dropped first), the worker and the state poller are told to stop and NOT waited for
        (daemon threads), so the arm is never held for the tracker."""
        rec = self.record.setdefault("trace_tracker", {})
        try:
            if not wait:
                self.tracker.tr.writer = None
                self.tracker._stop.set()
                self.tracker_poller._stop.set()
                done = not self.tracker.th.is_alive()
                rec["stopped_without_waiting"] = True
            else:
                done = self.tracker.stop(timeout_s=10.0)
                self.tracker_poller.stop()
            summ = self.tracker.tr.summary()
            rec |= {"finished": done, "skipped_frames": list(self.tracker.skipped), "worker_errors": self.tracker.errors,
                    "warm_up_s": self.tracker.warmup_s, "warm_up_error": self.tracker.warmup_error,
                    "state_reads": self.tracker_poller.reads, "summary": summ}
            lf = summ.get("last_filter") or {}
            self.event("trace tracker", frames=summ["counts"]["frames"], on_trace=summ["counts"]["on_trace"],
                       measured=summ["counts"]["measured"], written=summ["written"],
                       latency_ms_median=summ["latency_ms"]["median"], bias_last=lf.get("b_post"))
        except Exception as exc:  # noqa: BLE001
            rec["stop_error"] = f"{type(exc).__name__}: {exc}"
        self.tracker = None


def device_clock(f, host_wall_ns: int) -> dict | None:
    """For the tracker's log only (2026-11-18): the camera's own frame timestamps and their clock domain, next to the
    host arrival time the frame is stamped with, so the first shadow run on the arm measures the camera latency
    (librealsense: "global_time" / "system_time" are host-clock milliseconds since the epoch; "hardware_clock" is the
    camera's own counter, comparable only between frames). Never raises; None if the frame has no timestamp."""
    try:
        ts = getattr(f, "color_timestamp", None)
        if ts is None:
            return None
        d = {"color_s": float(ts), "color_domain": str(getattr(f, "color_timestamp_domain", "") or ""),
             "depth_s": None if getattr(f, "depth_timestamp", None) is None else float(f.depth_timestamp),
             "depth_domain": str(getattr(f, "depth_timestamp_domain", "") or ""),
             "color_frame_number": getattr(f, "color_frame_number", None)}
        if d["color_domain"].lower() in ("global_time", "system_time") and math.isfinite(d["color_s"]) and d["color_s"] > 1e9:
            d["host_minus_color_ms"] = round((host_wall_ns - d["color_s"] * 1e9) / 1e6, 2)
        return d
    except Exception:  # noqa: BLE001  a frame without readable timestamps is still a frame
        return None


TRACKER_MAX_AGE_REAL_S = 1.5   # --trace-tracker-max-age-s on the arm (the simulation renders a frame in ~1-1.3 s)


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="smooth_run", description=__doc__.split("\n\n")[0])
    add_common_args(p)
    p.add_argument("--case", required=True)
    p.add_argument("--chain-dir", required=True, type=Path)
    p.add_argument("--state-file", required=True, type=Path)
    p.add_argument("--first", required=True, type=Path, help="where to write the first segment (fold -> stop 0)")
    p.add_argument("--ready-file", type=Path)
    p.add_argument("--search-view-m", type=float, default=SEARCH_VIEW_M)
    p.add_argument("--scan-view-m", type=float, default=SCAN_VIEW_M)
    p.add_argument("--hover-m", type=float, default=0.05)
    p.add_argument("--hover-sigma-k", type=float, default=3.0,
                   help="the hover stays >= this x the calibration sigma along the surface normal (default 3; the "
                        "operator's per-run choice, recorded in the trace event)")
    p.add_argument("--trace-frames", action=argparse.BooleanOptionalAction, default=True,
                   help="record colour + depth frames during the trace (tools/trace_accuracy.py)")
    p.add_argument("--trace-slow-hint", type=float, default=2.0, help="the runner's slow factor (capture timeout only)")
    p.add_argument("--gravity-check", action=argparse.BooleanOptionalAction, default=True,
                   help="refuse a trace the runner's --gravity-model margin check would refuse (default on; the smooth "
                        "run passes --gravity-model unless DEMO_EXTRA says otherwise)")
    p.add_argument("--trace-tilt", type=_tilt_deg, default=None, metavar="DEG",
                   help="force the tool tilt of the trace to DEG (0-30; the tool leans away from the arm's base, "
                        "plan_trace(tilts=[DEG])); default: the planner's own choice (0, 10, 20, 30 deg, first feasible)")
    p.add_argument("--trace-tracker", choices=("off", "shadow", "apply"), default="off",
                   help="the live trace tracker (crackvision.trace_tracker_live, docs/perception/TRACE_TRACKER.md): "
                        "shadow = estimate the fingertip's offset from the crack in every trace frame and log it to "
                        "<out>/trace_tracker_live.jsonl, nothing goes to the runner; apply = also put the correction "
                        "basis into the trace segment and write gated targets to <chain>/trace_correction.json (the "
                        "runner applies them only with its own trace-correction flag). Default off: unchanged")
    p.add_argument("--trace-tracker-axes", choices=("c", "ch"), default="c",
                   help="apply mode: c = cross-track only (default); ch = also height (only upward)")
    p.add_argument("--trace-tracker-stages", choices=("roi_first", "full_first"), default="roi_first",
                   help="roi_first (default): the crack model on a crop around the predicted foot point first, the "
                        "full frame if that fails; full_first: the offline evaluation's order")
    p.add_argument("--trace-tracker-roi", choices=("crop", "full"), default="crop", help=argparse.SUPPRESS)
    p.add_argument("--trace-tracker-max-age-s", type=float, default=1.2, metavar="S",
                   help="apply mode: an estimate older than this (frame capture -> write) is not written (default 1.2 s; "
                        f"at most {TRACKER_MAX_AGE_REAL_S:g} s unless a --sim-* option is used: the simulation needs ~3 s "
                        "because rendering a frame takes ~1-1.3 s)")
    p.add_argument("--trace-tracker-latency-ms", type=float, default=0.0, metavar="MS",
                   help="the tracker takes each live frame as exposed MS before its host-arrival stamp (0-200; default "
                        "0 = the stamp as is, as before). The D405 lag is not measured yet: the shadow log records the "
                        "camera's own timestamps for that (docs/perception/TRACE_TRACKER.md, 'Frame time')")
    p.add_argument("--approach-m", type=float, default=0.04)
    p.add_argument("--trace-speed", type=float, default=0.02)
    p.add_argument("--burst", type=int, default=6)
    p.add_argument("--scan-burst", type=int, default=10)
    p.add_argument("--specimen", action=argparse.BooleanOptionalAction, default=True,
                   help="the 3D-printed crack plate: groove filter on, band_plane lift (default); --no-specimen for a "
                        "paper print")
    p.add_argument("--viz", action="store_true", help="live 3D view in the Rerun viewer (crackvision.live_viz)")
    p.add_argument("--viz-save", type=Path, default=None,
                   help="with --viz: the recording file (default data/crack_trace/CASE_smooth/run.rrd)")
    p.add_argument("--viz-no-window", action="store_true", help="with --viz: record only, no viewer window")
    p.add_argument("--serial", default=None)
    for a in ("--width", "--height", "--fps", "--warmup"):
        p.add_argument(a, type=int, default=None)
    p.add_argument("--hd", action="store_true")
    p.add_argument("--replay", default=None, help=argparse.SUPPRESS)
    p.add_argument("--sim-image", type=Path, default=None)
    p.add_argument("--sim-print-center", type=float, nargs=3, default=[0.33, -0.02, 0.0])
    p.add_argument("--sim-print-width-m", type=float, default=0.15)
    p.add_argument("--sim-like", type=Path, default=None)
    p.add_argument("--sim-specimen", type=float, nargs=3, default=None, metavar=("X", "Y", "YAW_DEG"),
                   help="simulation: render the 3D-printed plate (crack_01) lying here instead of a photo")
    p.add_argument("--sim-specimen-shift", type=float, nargs=3, default=None, metavar=("DX_MM", "DY_MM", "DYAW_DEG"),
                   help="simulation (with --sim-specimen): after the scan, render the plate moved by DX, DY mm (base "
                        "frame) and turned by DYAW about its centre: a known calibration error for the trace tracker")
    p.add_argument("--sim-glitch-frames", type=float, nargs=3, default=None, metavar=("FIRST", "LAST", "DX_MM"),
                   help="simulation (with --sim-specimen): trace frames FIRST..LAST are rendered with the plate DX mm "
                        "off in x (a burst of wrong camera views; the truth keeps the real plate)")
    p.add_argument("--sim-tracker-stop-after", type=int, default=None, metavar="N",
                   help="simulation (with --sim-specimen): the tracker gets no frame after trace frame N (a tracker that "
                        "stops mid-trace: the runner must hold, then decay)")
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        cfg = load_config(path=args.config, root=args.root)
    except ConfigError as exc:
        print(f"smooth_run: {exc}")
        return EXIT_USAGE
    log = setup_logging("smooth_run", cfg, verbose=args.verbose, quiet=args.quiet)
    import signal
    import sys
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(EXIT_RUNTIME))   # killed by the script: still close the camera
    if args.sim_image and not args.sim_like:
        log.error("--sim-image needs --sim-like (a D405 recording: intrinsics, depth scale)")
        return EXIT_USAGE
    if args.trace_tracker != "off" and not args.trace_frames:
        log.error("--trace-tracker needs the trace frames (it is fed by them): drop --no-trace-frames")
        return EXIT_USAGE
    sim = bool(args.sim_image or args.sim_specimen)
    age = args.trace_tracker_max_age_s
    if not (math.isfinite(age) and age > 0.0) or (age > TRACKER_MAX_AGE_REAL_S and not sim):
        # 2026-11-18 audit: the only limit on how old a measured frame may be when a target is written
        log.error("--trace-tracker-max-age-s %g: must be > 0 and at most %g s on the arm (more only with a --sim-* "
                  "option)", age, TRACKER_MAX_AGE_REAL_S)
        return EXIT_USAGE
    lat = args.trace_tracker_latency_ms
    if not (math.isfinite(lat) and 0.0 <= lat <= 200.0):
        log.error("--trace-tracker-latency-ms %g: must be in [0, 200] ms", lat)
        return EXIT_USAGE
    for opt in ("sim_specimen_shift", "sim_glitch_frames", "sim_tracker_stop_after"):
        if getattr(args, opt) is not None and args.sim_specimen is None:
            log.error("--%s needs --sim-specimen (simulation only)", opt.replace("_", "-"))
            return EXIT_USAGE
    return Run(cfg, args, log).main()


if __name__ == "__main__":
    raise SystemExit(main())
