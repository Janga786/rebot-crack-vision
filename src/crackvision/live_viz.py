"""crackvision.live_viz — the live view of a smooth run in Rerun (rerun-sdk 0.22.1, opt-in: --viz).

Two sinks, the same data: the viewer window (live) and a recording file (always, data/crack_trace/CASE_smooth/
run.rrd: `rerun run.rrd` replays it). tools/replay_run.py builds the same view from a finished run's saved data.

Layout (a blueprint sent at start, 2026-11-15):

  left, large:  the CAMERA. The live image with, drawn on it: the crack model's mask, the crack the sweep found, the
                planned trace (green), the fingertip (white ring) and a line from it to the point of the crack it is
                over, labelled with its height and its distance off the crack line. Below: the depth image (turbo,
                range from the scene) and the sweep stops' filter overlays (tabs).
  right:        the RUN: stage, hover, the fingertip's height / offset (the plan's model = FK + calibration; and,
                after a run or in a replay, what the camera measured), tracking error. The 3D scene: the arm (URDF
                meshes at the measured joints), table, camera frustum + image + live point cloud, every planned path
                (sweep blue, move-in orange, trace green), the fingertip's trail, the crack. Tabs: fingertip vs crack
                over time, joint position / velocity / torque / tracking error, the event log.

Read-only with respect to the arm: it reads the runner's state file (20 Hz) and the frames the run already has. It
runs at a lower CPU priority than the run (its thread and the viewer process are reniced) so it does not take time
from the runner's 200 Hz loop. Any error in here is logged once and the run goes on.
"""

from __future__ import annotations

import functools
import logging
import os
import queue
import subprocess
import threading
import time
import uuid
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

from crackvision import kinematics

log = logging.getLogger("live_viz")

JOINTS = [f"j{i}" for i in range(1, 7)]
JOINT_COLORS = [[230, 80, 80], [240, 160, 40], [220, 220, 60], [80, 200, 120], [70, 160, 240], [180, 110, 240]]
PATH_COLORS = {"sweep": [70, 150, 255], "move_in": [255, 150, 40], "trace": [40, 230, 90], "first": [150, 150, 255]}
TRAIL_LEN = 4000
ON_CRACK_M = 0.02               # fingertip-vs-crack numbers only once the tip is within 2 cm of the crack line
NICE = 15                       # the view's threads and the viewer process: below the run (crack_pipeline.sh starts it at nice 10) and the runner (0)
MASK_RGB = (255, 60, 60)
CRACK_RGB = [255, 210, 40]
TRACE_RGB = [40, 235, 110]
TIP_RGB = [255, 255, 255]
AIM_RGB = [80, 220, 255]
GROOVE_PERIOD_S = 1.0           # the depth-filter panel: at most once a second (~250 ms of CPU on the view's thread)
GROOVE_FULL_SCALE_MM = 1.5      # colour scale of "depth below the plate surface" (the D405 reads ~0.5-1.5 mm here)
GROOVE_MAX_NOISE_MM = 1.0       # grey where the surface is too rough / noisy to judge (far floor, black desk)
FUSE_MAX = 8                    # depth frames fused while the arm holds still (depth_fusion.fuse_burst)
STILL_RAD = 0.002               # "still": every joint within this of the newest frame's
STAGES = {"ready": "READY: waiting for the go at the fold", "sweep": "SWEEP", "moving in": "MOVING IN",
          "scan": "SCAN", "tracing": "TRACING", "trace frames": "TRACE DONE", "home": "HOME"}


def _axis_angle(axis: np.ndarray, a: float) -> np.ndarray:
    x, y, z = axis / np.linalg.norm(axis)
    c, s, C = np.cos(a), np.sin(a), 1 - np.cos(a)
    return np.array([[c + x * x * C, x * y * C - z * s, x * z * C + y * s],
                     [y * x * C + z * s, c + y * y * C, y * z * C - x * s],
                     [z * x * C - y * s, z * y * C + x * s, c + z * z * C]])


def _origin(el) -> np.ndarray:
    o = el.find("origin")
    xyz = [float(v) for v in (o.get("xyz", "0 0 0") if o is not None else "0 0 0").split()]
    rpy = [float(v) for v in (o.get("rpy", "0 0 0") if o is not None else "0 0 0").split()]
    return kinematics.transform_from_xyz_rpy(xyz, rpy)


class UrdfBody:
    """Links, their visual meshes and the joint tree of a URDF; link_poses(q) -> {link: T_base_link}."""

    def __init__(self, urdf: Path):
        root = ET.parse(urdf).getroot()
        self.visuals: dict[str, list[tuple[str, np.ndarray]]] = {}
        for link in root.findall("link"):
            for vis in link.findall("visual"):
                mesh = vis.find("geometry/mesh")
                if mesh is not None:
                    self.visuals.setdefault(link.get("name"), []).append(
                        (mesh.get("filename").replace("file://", ""), _origin(vis)))
        self.joints = []
        for j in root.findall("joint"):
            ax = j.find("axis")
            axis = np.array([float(v) for v in (ax.get("xyz") if ax is not None else "0 0 1").split()])
            self.joints.append((j.get("name"), j.get("type"), j.find("parent").get("link"), j.find("child").get("link"),
                                _origin(j), axis))
        children = {c for _, _, _, c, _, _ in self.joints}
        self.base = next(ln.get("name") for ln in root.findall("link") if ln.get("name") not in children)

    def link_poses(self, q: dict[str, float]) -> dict[str, np.ndarray]:
        out = {self.base: np.eye(4)}
        pending = list(self.joints)
        while pending:
            rest = []
            for name, typ, parent, child, T, axis in pending:
                if parent not in out:
                    rest.append((name, typ, parent, child, T, axis))
                    continue
                M = out[parent] @ T
                if typ in ("revolute", "continuous") and name in q:
                    R = np.eye(4)
                    R[:3, :3] = _axis_angle(axis, q[name])
                    M = M @ R
                out[child] = M
            if len(rest) == len(pending):
                break
            pending = rest
        return out


# ---- geometry helpers (pure; tested) ---------------------------------------------------------------------------------
def project(intr: dict, T_base_cam: np.ndarray, pts_base: np.ndarray, min_z: float = 0.02) -> np.ndarray:
    """(N, 3) base_link points -> (M, 2) pixels of the points in front of the camera (z > min_z) and inside a
    one-image margin around the frame; the lens model is the repo's (handeye.project_points)."""
    from crackvision import handeye as he
    p = np.asarray(pts_base, dtype=float).reshape(-1, 3)
    if not len(p):
        return np.zeros((0, 2))
    pc = he.apply_T(he.inv_T(T_base_cam), p)
    pc = pc[pc[:, 2] > min_z]
    if not len(pc):
        return np.zeros((0, 2))
    px = he.project_points(intr, pc)
    W, H = float(intr["width"]), float(intr["height"])
    ok = (px[:, 0] > -W) & (px[:, 0] < 2 * W) & (px[:, 1] > -H) & (px[:, 1] < 2 * H)
    return px[ok]


def tip_vs_path(tip: np.ndarray, path: np.ndarray) -> dict | None:
    """The fingertip against a surface path (base_link, z up): the nearest point of the polyline in the table plane,
    the distance to it there ('off the line') and the height of the tip above it. None without a path."""
    p = np.asarray(path, dtype=float).reshape(-1, 3)
    if len(p) < 2:
        return None
    a, b = p[:-1], p[1:]
    ab = b - a
    L2 = np.maximum((ab[:, :2] ** 2).sum(1), 1e-12)
    t = np.clip(((tip[:2] - a[:, :2]) * ab[:, :2]).sum(1) / L2, 0.0, 1.0)
    c = a + t[:, None] * ab
    d = np.hypot(c[:, 0] - tip[0], c[:, 1] - tip[1])
    k = int(np.argmin(d))
    return {"nearest": c[k], "off_line_m": float(d[k]), "height_m": float(tip[2] - c[k, 2])}


def depth_range(depth: np.ndarray, ds: float, lo: float = 0.05, hi: float = 0.6) -> list[float]:
    """The colour range of the depth image in metres: the scene's 2nd-98th percentile, so the plate and the groove
    use the whole colormap instead of a fixed 5-60 cm. (Rerun takes the range in the image's raw units: / ds.)"""
    d = depth.astype(np.float32) * ds
    v = d[(d > lo) & (d < hi)]
    if v.size < 100:
        return [lo, hi]
    a, b = np.percentile(v, [2, 98])
    pad = max(0.004, 0.08 * (b - a))
    return [float(max(lo, a - pad)), float(min(hi, b + pad))]


def groove_layers(depth_stack, ds: float, intr: dict, mask: np.ndarray | None = None, cfg=None,
                  max_noise_mm: float = GROOVE_MAX_NOISE_MM, rgb: np.ndarray | None = None) -> dict:
    """The repo's depth methods on the camera's depth, for the live view (the same chain as crack_filter / the depth
    benchmark): burst fusion of the frames given (depth_fusion.fuse_burst; one frame: single_frame) -> each pixel's
    own surface plane with the crack model's mask left out of the fit (pointcloud.local_surface) -> the noise a
    groove must beat (pointcloud.noise_mm: model noise and the surface's own roughness) -> groove candidates
    (pointcloud.groove_candidates) -> what the depth says about the model's crack (pointcloud.component_evidence).

    depth_stack: (H, W) or (N, H, W) uint16 depth in units of ds. Returns below_mm (nan where there is no surface or
    it is too noisy to judge), the candidate mask and components, the evidence dict, frames fused, an RGB picture."""
    import cv2
    from crackvision import depth_fusion as df
    from crackvision import pointcloud as pc
    P = pc.CloudParams.from_config(cfg) if cfg is not None else pc.CloudParams()
    stack = np.asarray(depth_stack)
    fb = df.fb_px_m(float(intr["fx"]))
    fd = df.fuse_burst(stack, ds, fb) if stack.ndim == 3 and stack.shape[0] > 1 else \
        df.single_frame(stack if stack.ndim == 2 else stack[0], ds, fb)
    excl = None
    if mask is not None and mask.shape == fd.depth_m.shape and mask.any():
        excl = cv2.dilate(mask.astype(np.uint8), np.ones((9, 9), np.uint8)) > 0
    ls = pc.local_surface(fd.depth_m, fb, P, valid=fd.valid, exclude=excl, frames=fd.frames)
    noise = pc.noise_mm(ls)
    with np.errstate(invalid="ignore"):
        judged = np.isfinite(ls.below_mm) & (noise <= max_noise_mm)
    below = np.where(judged, ls.below_mm, np.nan).astype(np.float32)
    cand, comps = pc.groove_candidates(below, noise, P)
    ev = pc.component_evidence(ls, mask, P) if mask is not None and mask.any() else None
    grey = cv2.cvtColor(np.asarray(rgb, np.uint8), cv2.COLOR_RGB2GRAY) if rgb is not None else None
    return {"below_mm": below, "noise_mm": noise, "candidates": cand, "components": comps, "evidence": ev,
            "frames": int(fd.frames), "judged_fraction": float(judged.mean()),
            "image": pc.below_colormap(below, grey, full_scale_mm=GROOVE_FULL_SCALE_MM)[:, :, ::-1].copy()}


def outline(mask: np.ndarray, step: int = 2) -> list[np.ndarray]:
    """The outer contours of a mask as (N, 2) pixel polylines (closed), for LineStrips2D."""
    import cv2
    if mask is None or not np.asarray(mask).any():
        return []
    cnt, _ = cv2.findContours(np.asarray(mask, np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in cnt:
        c = c[:, 0, :].astype(np.float32)
        if len(c) >= 3:
            out.append(np.vstack([c[::step], c[:1]]))
    return out


def _renice(pid: int, nice: int = NICE) -> None:
    try:
        cur = os.getpriority(os.PRIO_PROCESS, pid)
        if cur < nice:
            os.setpriority(os.PRIO_PROCESS, pid, nice)
    except (OSError, PermissionError):
        pass


def blueprint(layout: str = "full"):
    """The viewer's layout. 'full': camera, depth, run panel, 3D, plots. '3d' / 'camera' / 'depth': that view alone,
    full window, no panels (clean shots for slides; tools/replay_run.py --layout ...)."""
    import rerun.blueprint as rrb
    hidden = (rrb.BlueprintPanel(state="hidden"), rrb.SelectionPanel(state="hidden"), rrb.TimePanel(state="hidden"),
              rrb.TopPanel(state="hidden"))
    if layout == "camera":
        return rrb.Blueprint(rrb.Spatial2DView(origin="camera/live", name="wrist camera"), *hidden)
    if layout == "depth":
        return rrb.Blueprint(rrb.Spatial2DView(origin="camera/groove", name="depth below the plate"), *hidden)
    if layout == "3d":
        return rrb.Blueprint(
            rrb.Spatial3DView(origin="world", name="3D",
                              contents=["+ /world/**", "- /world/crack/ends", "- /world/crack/centre", "- /world/axes",
                                        "- /world/plan/seg_00_first/**", "- /world/aim", "- /world/camera_cloud/**"],
                              background=rrb.Background(color=[14, 16, 22])),
            rrb.BlueprintPanel(state="hidden"), rrb.SelectionPanel(state="hidden"), rrb.TimePanel(state="hidden"),
            rrb.TopPanel(state="hidden"))

    def joint_plots(kind: str) -> list:
        return [rrb.TimeSeriesView(origin=f"joints/{kind}/{j}", name=f"{j} {kind}",
                                   time_ranges=[rrb.VisibleTimeRange("time", start=rrb.TimeRangeBoundary.cursor_relative(
                                       seconds=-30.0), end=rrb.TimeRangeBoundary.cursor_relative())])
                for j in JOINTS]
    recent = [rrb.VisibleTimeRange("time", start=rrb.TimeRangeBoundary.cursor_relative(seconds=-60.0),
                                   end=rrb.TimeRangeBoundary.cursor_relative())]
    return rrb.Blueprint(
        rrb.Horizontal(
            rrb.Vertical(
                rrb.Spatial2DView(origin="camera/live", name="camera: crack mask, plan, fingertip"),
                rrb.Horizontal(
                    rrb.Tabs(rrb.Spatial2DView(origin="camera/groove",
                                               name="depth below the plate (red = deeper, blue = higher)"),
                             rrb.Spatial2DView(origin="camera/depth", name="raw depth (turbo: near = red)")),
                    rrb.Tabs(*[rrb.Spatial2DView(origin=f"stops/stop_{k}", name=f"sweep {k}") for k in (1, 2, 3)],
                             rrb.Spatial2DView(origin="stops/scan", name="scan")),
                    column_shares=[1, 1]),
                row_shares=[5, 3]),
            rrb.Vertical(
                rrb.TextDocumentView(origin="status", name="run"),
                rrb.Spatial3DView(origin="world", name="arm + camera + plan",
                                  background=rrb.Background(color=[16, 18, 24])),
                rrb.Tabs(
                    rrb.TimeSeriesView(origin="metrics/height_mm", name="fingertip height mm", time_ranges=recent),
                    rrb.TimeSeriesView(origin="metrics/off_line_mm", name="off the crack mm", time_ranges=recent),
                    rrb.TimeSeriesView(origin="metrics/groove_below_mm", name="crack depth (camera) mm",
                                       time_ranges=recent),
                    rrb.Grid(*joint_plots("error"), grid_columns=3, name="tracking error"),
                    rrb.Grid(*joint_plots("position"), grid_columns=3, name="position"),
                    rrb.Grid(*joint_plots("torque"), grid_columns=3, name="torque"),
                    rrb.Grid(*joint_plots("velocity"), grid_columns=3, name="velocity"),
                    rrb.TextLogView(origin="log", name="events"),
                ),
                row_shares=[4, 5, 4]),
            column_shares=[3, 2]),
        rrb.BlueprintPanel(state="collapsed"), rrb.SelectionPanel(state="collapsed"), rrb.TimePanel(state="collapsed"))


QUEUE_MAX = 400                 # run events waiting for the view; past this they are dropped (the run never waits)


def _deferred(fn):
    """A call from the run's own thread only queues the work: a viewer that stalls (a locked screen stops it reading,
    2026-11-15) can then never hold up the run. The view's worker thread does the logging."""
    @functools.wraps(fn)
    def wrap(self, *a, **k):
        if not self._async or threading.current_thread() is self._worker:
            return fn(self, *a, **k)
        if self._q.qsize() >= QUEUE_MAX:
            self._warn("queue", f"the view is {QUEUE_MAX} events behind: dropping (the run goes on)")
            return None
        self._q.put((fn, a, k))
        return None
    return wrap


class LiveViz:
    """The Rerun side of a smooth run. Every public method swallows its own errors (the view is never worth a run).

    loop=False and clock=...: driven by tools/replay_run.py (no state file, the replay's time)."""

    def __init__(self, state_file: Path | None, T_gripper_opt: np.ndarray, *, save: Path | None = None,
                 spawn: bool = True, app: str = "reBot crack run", loop: bool = True, clock=None,
                 layout: str = "full"):
        import rerun as rr
        self.rr = rr
        self.state_file = Path(state_file) if state_file else None
        self.T_opt = T_gripper_opt
        self.intr: dict | None = None
        self.body = UrdfBody(kinematics.DEFAULT_URDF)
        self.preview = None            # callable -> (rgb, depth_u16, depth_scale, intr) or None, set by the run
        self.model = None              # callable rgb -> prob (H, W) or None (busy), set by the run
        self.tool_tip = None           # callable q(6) -> tip xyz, set by the run
        self.clock = clock             # None = wall time
        self._stop = threading.Event()
        self._warned: set[str] = set()
        self._lock = threading.Lock()
        self.q: np.ndarray | None = None          # the last measured joints
        self.arm_info: dict = {}
        self.stage, self.facts = "starting", {}   # what the run is doing; hover etc. from its events
        self.crack_pts: np.ndarray | None = None  # the crack the sweep found (base_link)
        self.trace_surface: np.ndarray | None = None
        self.trace_tool: np.ndarray | None = None
        self.model_now: dict | None = None        # fingertip vs the trace path, by the plan's model (FK)
        self.camera_now: dict | None = None       # the same, measured by the camera (replay / after the run)
        self._next_status = 0.0
        self.mode: str | None = None              # the runner's mode (from its state file)
        self.preview_min_period = 0.0             # the camera's slowest rate (a rendered simulation: 1.0 s)
        self.cfg = None                           # the project config (crack_filter / pointcloud parameters), set by the run
        self.groove_now: dict | None = None       # the last depth-filter result (evidence, frames fused)
        self._next_groove = 0.0
        self.groove_period = GROOVE_PERIOD_S      # a replay sets 0: every frame
        self._depth_buf: list = []                # recent (depth_u16, q) for burst fusion while the arm is still
        rid = str(uuid.uuid4())
        self.recs = []
        bp = blueprint(layout)
        if spawn:
            live = rr.new_recording(app, recording_id=rid)
            rr.spawn(recording=live, default_blueprint=bp)
            self.recs.append(live)
            threading.Thread(target=self._renice_viewer, daemon=True, name="live_viz_nice").start()
        if save is not None:
            Path(save).parent.mkdir(parents=True, exist_ok=True)
            rec = rr.new_recording(app, recording_id=rid)
            rr.save(str(save), default_blueprint=bp, recording=rec)
            self.recs.append(rec)
        for r in self.recs:
            rr.send_blueprint(bp, recording=r)
        self._static()
        self.trail: list[np.ndarray] = []
        self._thread = self._cam_thread = self._worker = None
        self._async = loop
        self._q: queue.SimpleQueue = queue.SimpleQueue()
        if loop:
            self._worker = threading.Thread(target=self._work, daemon=True, name="live_viz_worker")
            self._worker.start()
            self._thread = threading.Thread(target=self._loop, daemon=True, name="live_viz")
            self._thread.start()
            self._cam_thread = threading.Thread(target=self._camera_loop, daemon=True, name="live_viz_camera")
            self._cam_thread.start()

    # ---- plumbing ---------------------------------------------------------------------------------------------------
    def _log(self, path: str, *ents, static: bool = False) -> None:
        with self._lock:
            for r in self.recs:
                if not static:
                    self.rr.set_time_seconds("time", self._t, recording=r)
                self.rr.log(path, *ents, static=static, recording=r)

    @property
    def _t(self) -> float:
        return self.clock() if self.clock is not None else time.time()

    def _warn(self, key: str, msg: str) -> None:
        if key not in self._warned:
            self._warned.add(key)
            log.warning("live view: %s", msg)

    @staticmethod
    def _renice_viewer() -> None:
        """The viewer process (spawned by rr.spawn) at NICE: it renders at 60 fps and must not take the runner's CPU."""
        for _ in range(20):
            time.sleep(0.5)
            try:
                # the viewer binary's own name only (-x): a looser pattern could match other processes
                out = subprocess.run(["pgrep", "-x", "rerun"], capture_output=True, text=True, timeout=2)
                pids = [int(p) for p in out.stdout.split() if int(p) != os.getpid()]
            except (OSError, ValueError, subprocess.SubprocessError):
                return
            if pids:
                for p in pids:
                    _renice(p)
                return

    def _static(self) -> None:
        rr = self.rr
        self._log("world", rr.ViewCoordinates.RIGHT_HAND_Z_UP, static=True)
        self._log("world/table", rr.Boxes3D(centers=[[0.30, 0.0, -0.006]], half_sizes=[[0.32, 0.38, 0.005]],
                                            colors=[[42, 45, 54]], fill_mode="solid"), static=True)
        g = np.linspace(-0.05, 0.6, 14)
        grid = [[[x, -0.35, 0.0005], [x, 0.35, 0.0005]] for x in g] + \
               [[[-0.05, y, 0.0005], [0.6, y, 0.0005]] for y in np.linspace(-0.35, 0.35, 15)]
        self._log("world/table/grid", rr.LineStrips3D(grid, colors=[[66, 72, 86]], radii=0.0006), static=True)
        self._log("world/axes", rr.Arrows3D(origins=[[0, 0, 0]] * 3, vectors=[[0.1, 0, 0], [0, 0.1, 0], [0, 0, 0.1]],
                                            colors=[[230, 60, 60], [60, 230, 60], [60, 120, 255]]), static=True)
        for link, vis in self.body.visuals.items():
            shade = [205, 208, 215, 255] if "gripper" not in link else [235, 180, 70, 255]
            for i, (mesh, T) in enumerate(vis):
                try:
                    self._log(f"world/robot/{link}/visual{i}", rr.Asset3D(path=mesh, albedo_factor=shade), static=True)
                    self._log(f"world/robot/{link}/visual{i}", rr.Transform3D(translation=T[:3, 3], mat3x3=T[:3, :3]),
                              static=True)
                except Exception as exc:  # noqa: BLE001
                    self._warn("mesh", f"mesh {mesh}: {exc}")
        self._log("camera/live", rr.AnnotationContext([(0, "", (0, 0, 0, 0)), (1, "crack (model)", MASK_RGB)]),
                  static=True)
        for i, j in enumerate(JOINTS):
            c = JOINT_COLORS[i]
            dim = [int(v * 0.55) for v in c]
            self._log(f"joints/position/{j}/ref", rr.SeriesLine(color=dim, width=1.5, name=f"{j} reference"), static=True)
            self._log(f"joints/position/{j}/measured", rr.SeriesLine(color=c, width=2.0, name=f"{j} measured"),
                      static=True)
            self._log(f"joints/velocity/{j}/measured", rr.SeriesLine(color=c, width=2.0, name=f"{j} rad/s"), static=True)
            self._log(f"joints/torque/{j}/measured", rr.SeriesLine(color=c, width=2.0, name=f"{j} torque Nm"),
                      static=True)
            self._log(f"joints/torque/{j}/ff", rr.SeriesLine(color=dim, width=1.5, name=f"{j} feed-forward Nm"),
                      static=True)
            self._log(f"joints/error/{j}/err", rr.SeriesLine(color=c, width=2.0, name=f"{j} |ref-pos| rad"), static=True)
            self._log(f"joints/error/{j}/abort", rr.SeriesLine(color=[200, 60, 60], width=1.0, name="abort 0.10"),
                      static=True)
        for k, (name, color) in {"model": ("plan model (FK + calibration)", [120, 170, 255]),
                                 "camera": ("measured by the camera", [255, 210, 40])}.items():
            self._log(f"metrics/height_mm/{k}", rr.SeriesLine(color=color, width=2.0, name=name), static=True)
            self._log(f"metrics/off_line_mm/{k}", rr.SeriesLine(color=color, width=2.0, name=name), static=True)
        self._log("metrics/groove_below_mm/median", rr.SeriesLine(color=[255, 80, 80], width=2.0,
                                                                  name="crack: median below the plate"), static=True)
        self._log("metrics/groove_below_mm/p90", rr.SeriesLine(color=[255, 170, 120], width=1.5,
                                                               name="crack: p90 below the plate"), static=True)
        self._log("status", rr.TextDocument("## starting\n\ncamera and crack model are loading", media_type="text/markdown"))

    # ---- the loop: arm, telemetry, live camera -----------------------------------------------------------------------
    def _work(self) -> None:
        """The run's events (text, stage, plan, crack, images), logged here, never on the run's thread."""
        _renice(threading.get_native_id())
        while not self._stop.is_set() or not self._q.empty():
            try:
                fn, a, k = self._q.get(timeout=0.2)
            except queue.Empty:
                continue
            try:
                fn(self, *a, **k)
            except Exception as exc:  # noqa: BLE001
                self._warn("worker", f"{type(exc).__name__}: {exc}")

    def _loop(self) -> None:
        """The arm: the runner's state file at up to 50 Hz (it writes 20 Hz) -> 3D arm, plots, run panel."""
        from crackvision import crack_trace as ct
        _renice(threading.get_native_id())          # this thread only: the run's own threads keep their priority
        last_wall = None
        while not self._stop.is_set():
            try:
                s = ct.read_state(self.state_file) if self.state_file else None
                self.mode = s.get("mode") if s is not None else None
                if s is not None and s.get("wall_time_ns") != last_wall:
                    last_wall = s["wall_time_ns"]
                    self.arm(s)
            except Exception as exc:  # noqa: BLE001
                self._warn("loop", f"{type(exc).__name__}: {exc}")
            time.sleep(0.02)

    def _camera_loop(self) -> None:
        """The camera, on its own thread so a slow frame (a rendered simulation, the model) never holds up the arm:
        5 Hz while the arm moves, 1 Hz while it waits at the fold (never faster than preview_min_period)."""
        _renice(threading.get_native_id())
        next_model, mask, n_cam = 0.0, None, 0
        while not self._stop.is_set():
            t_start = time.monotonic()
            try:
                if self.preview is not None:
                    got = self.preview()
                    if got is not None:
                        n_cam += 1
                        rgb, depth, ds, intr = got
                        if self.model is not None and t_start >= next_model:
                            prob = self.model(rgb)
                            if prob is not None:
                                mask, next_model = prob > 0.5, t_start + 0.6
                        self.camera_frame(rgb, depth, ds, intr, mask, cloud=(n_cam % 3 == 0))
            except Exception as exc:  # noqa: BLE001
                self._warn("camera_loop", f"{type(exc).__name__}: {exc}")
            moving = self.mode not in (None, "settle", "to_zero", "wait_go")
            period = max(0.2 if moving else 1.0, self.preview_min_period)
            self._stop.wait(max(0.02, period - (time.monotonic() - t_start)))

    def arm(self, s: dict) -> None:
        """One runner state (positions_rad, ref_rad, velocity_rad_s, torque_nm, ff_nm, mode, ...)."""
        try:
            self._arm(s)
        except Exception as exc:  # noqa: BLE001
            self._warn("arm", f"{type(exc).__name__}: {exc}")


    def _arm(self, s: dict) -> None:
        rr = self.rr
        pos = np.array(s["positions_rad"], float)[:6]
        ref = np.array(s.get("ref_rad") or pos, float)[:6]
        vel = np.array(s.get("velocity_rad_s") or [0.0] * 6, float)[:6]
        tq, ff = s.get("torque_nm"), s.get("ff_nm")
        self.q = pos
        poses = self.body.link_poses({f"joint{i + 1}": float(v) for i, v in enumerate(pos)})
        for link, T in poses.items():
            self._log(f"world/robot/{link}", rr.Transform3D(translation=T[:3, 3], mat3x3=T[:3, :3]))
        Tc = poses["gripper_link"] @ self.T_opt
        self._log("world/camera", rr.Transform3D(translation=Tc[:3, 3], mat3x3=Tc[:3, :3]))
        self._log("world/camera_cloud", rr.Transform3D(translation=Tc[:3, 3], mat3x3=Tc[:3, :3]))
        if self.tool_tip is not None:
            tip = np.asarray(self.tool_tip(pos), float)
            self.trail.append(tip)
            self.trail = self.trail[-TRAIL_LEN:]
            if len(self.trail) > 1 and len(self.trail) % 5 == 0:      # the whole strip is resent: 4 Hz is enough
                self._log("world/trail", rr.LineStrips3D([np.array(self.trail)], colors=[[240, 240, 240]], radii=0.0012))
            self._log("world/tool_tip", rr.Points3D([tip], colors=[TIP_RGB], radii=0.004))
            if self.trace_surface is not None:
                m = tip_vs_path(tip, self.trace_surface)
                self.model_now = m
                if not (m is not None and self.stage.startswith("TRACING") and m["off_line_m"] < ON_CRACK_M):
                    m = None
                self.model_now = m
                if m is not None:
                    self._log("metrics/height_mm/model", rr.Scalar(m["height_m"] * 1000))
                    self._log("metrics/off_line_mm/model", rr.Scalar(m["off_line_m"] * 1000))
                    self._log("world/aim", rr.LineStrips3D([[tip, m["nearest"]]], colors=[AIM_RGB], radii=0.0015))
        for i, j in enumerate(JOINTS):
            self._log(f"joints/position/{j}/ref", rr.Scalar(ref[i]))
            self._log(f"joints/position/{j}/measured", rr.Scalar(pos[i]))
            self._log(f"joints/velocity/{j}/measured", rr.Scalar(vel[i]))
            self._log(f"joints/error/{j}/err", rr.Scalar(abs(ref[i] - pos[i])))
            self._log(f"joints/error/{j}/abort", rr.Scalar(0.10))
            if tq is not None:
                self._log(f"joints/torque/{j}/measured", rr.Scalar(float(tq[i])))
            if ff is not None:
                self._log(f"joints/torque/{j}/ff", rr.Scalar(float(ff[i])))
        err = np.abs(ref - pos)
        self.arm_info = {"mode": s.get("mode"), "segment": s.get("chain_index"), "err_mrad": float(err.max() * 1000),
                         "err_joint": JOINTS[int(err.argmax())],
                         "torque": None if tq is None else [float(v) for v in tq[:6]]}
        self.status()

    def status(self, force: bool = False) -> None:
        """The run panel: what it is doing and how close the fingertip is (2 Hz)."""
        now = time.monotonic()
        if not force and now < self._next_status:
            return
        self._next_status = now + 0.5
        f, a = self.facts, self.arm_info

        def mm(v):
            return "-" if v is None else f"{v * 1000:.0f} mm"
        rows = []
        if "hover_cm" in f:
            rows.append(f"| hover planned | **{f['hover_cm']:.1f} cm** (floor {f.get('hover_floor_cm', '-')} cm)"
                        + (f", crack {f['length_mm']} mm |" if "length_mm" in f else " |"))
        elif "length_mm" in f:
            rows.append(f"| crack | {f['length_mm']} mm |")
        m, c = self.model_now, self.camera_now
        if m is not None:
            rows.append(f"| fingertip, plan model | {mm(m['height_m'])} above the crack, {mm(m['off_line_m'])} off it |")
        if c is not None:
            rows.append(f"| fingertip, **camera** | **{c.get('height_mm', float('nan')):.0f} mm** above the plate, "
                        f"**{c.get('cross_track_mm', float('nan')):.1f} mm** off the true crack |")
        g = self.groove_now
        if g is not None and g.get("evidence"):
            ev = g["evidence"]
            rows.append(f"| depth on the crack | **{ev['verdict']}**: median {ev.get('below_median_mm', float('nan')):.1f} mm, "
                        f"p90 {ev.get('below_p90_mm', float('nan')):.1f} mm below the plate; "
                        f"{100 * ev.get('below_share', 0):.0f} % beyond {ev.get('threshold_mm', float('nan')):.1f} mm "
                        f"({g['frames']} frame{'s' if g['frames'] > 1 else ''} fused) |")
        if a:
            warn = " ⚠" if a["err_mrad"] > 80 else ""
            rows.append(f"| arm | {a.get('mode')}, worst error {a['err_mrad']:.0f} mrad ({a['err_joint']}) of 100{warn} |")
        doc = f"## {self.stage}\n\n" + ("| | |\n|---|---|\n" + "\n".join(rows) if rows else "")
        try:
            self._log("status", self.rr.TextDocument(doc, media_type="text/markdown"))
        except Exception as exc:  # noqa: BLE001
            self._warn("status", str(exc))

    def camera_frame(self, rgb: np.ndarray, depth: np.ndarray, ds: float, intr: dict, mask=None,
                     cloud: bool = True, q: np.ndarray | None = None) -> None:
        """One camera frame: the image, the model's mask, everything planned drawn into it, the depth. cloud=False:
        the image + overlays only (the depth image and point cloud are the bulk of the recording). q: the joints at
        the frame (default: the last state)."""
        rr = self.rr
        try:
            W, H = int(intr["width"]), int(intr["height"])
            if self.intr is None:
                self.intr = intr
                self._log("world/camera", rr.Pinhole(focal_length=[intr["fx"], intr["fy"]],
                                                     principal_point=[intr["ppx"], intr["ppy"]], resolution=[W, H],
                                                     camera_xyz=rr.ViewCoordinates.RDF, image_plane_distance=0.07),
                          static=True)
            self._log("world/camera", rr.Image(rgb).compress(jpeg_quality=70))
            self._log("camera/live", rr.Image(rgb).compress(jpeg_quality=85))
            if mask is not None and mask.shape == rgb.shape[:2]:
                self._log("camera/live/mask", rr.SegmentationImage(mask.astype(np.uint8), opacity=0.45))
            qf = self.q if q is None else np.asarray(q, float)[:6]
            self._overlays(intr, qf)
            self._groove(depth, ds, intr, mask, qf, rgb=rgb)
            if not cloud:
                return
            self._log("camera/depth", rr.DepthImage(np.ascontiguousarray(depth[::2, ::2]), meter=1.0 / ds,
                                                    colormap="turbo",
                                                    depth_range=[v / ds for v in depth_range(depth, ds)]))
            d = depth[::3, ::3].astype(np.float32) * ds
            v, u = np.nonzero((d > 0.05) & (d < 0.6))
            z = d[v, u]
            x = (u * 3 - intr["ppx"]) / intr["fx"] * z
            y = (v * 3 - intr["ppy"]) / intr["fy"] * z
            cols = rgb[(v * 3).clip(0, H - 1), (u * 3).clip(0, W - 1)]
            self._log("world/camera_cloud/points", rr.Points3D(np.stack([x, y, z], 1), colors=cols, radii=0.0012))
        except Exception as exc:  # noqa: BLE001
            self._warn("camera", f"{type(exc).__name__}: {exc}")

    def _groove(self, depth: np.ndarray, ds: float, intr: dict, mask, q: np.ndarray | None,
                force: bool = False, rgb: np.ndarray | None = None) -> None:
        """The depth filters (groove_layers) at most every GROOVE_PERIOD_S, on the frames gathered while the arm held
        still (burst fusion), else on this frame alone."""
        rr = self.rr
        if q is not None and self._depth_buf and np.abs(self._depth_buf[-1][1] - q).max() > STILL_RAD:
            self._depth_buf.clear()                       # the arm moved: the old frames are another view
        self._depth_buf.append((np.asarray(depth), None if q is None else np.asarray(q, float)))
        self._depth_buf = self._depth_buf[-FUSE_MAX:]
        now = time.monotonic()
        if not force and now < self._next_groove:
            return
        self._next_groove = now + self.groove_period
        try:
            stack = np.stack([d for d, _ in self._depth_buf]) if len(self._depth_buf) > 1 else depth
            g = groove_layers(stack, ds, intr, mask, self.cfg, rgb=rgb)
            self.groove_now = g
            self._log("camera/groove", rr.Image(g["image"]).compress(jpeg_quality=85))
            self._log("camera/groove/crack_model", rr.LineStrips2D(outline(mask) if mask is not None else [],
                                                                     colors=[[30, 30, 30]], radii=1.0))
            self._log("camera/groove/depth_groove", rr.LineStrips2D(outline(g["candidates"]), colors=[[0, 200, 60]],
                                                                    radii=1.6, labels=None))
            ev = g["evidence"]
            if ev is not None:
                self._log("metrics/groove_below_mm/median", rr.Scalar(float(ev.get("below_median_mm", np.nan))))
                self._log("metrics/groove_below_mm/p90", rr.Scalar(float(ev.get("below_p90_mm", np.nan))))
            self.status(force=True)
        except Exception as exc:  # noqa: BLE001
            self._warn("groove", f"{type(exc).__name__}: {exc}")

    def _overlays(self, intr: dict, q: np.ndarray | None) -> None:
        """The crack, the planned trace and the fingertip drawn into the camera image at the joints q."""
        if q is None:
            return
        rr = self.rr
        poses = self.body.link_poses({f"joint{i + 1}": float(v) for i, v in enumerate(q)})
        Tc = poses["gripper_link"] @ self.T_opt
        if self.crack_pts is not None:
            px = project(intr, Tc, self.crack_pts[:: max(1, len(self.crack_pts) // 120)])
            self._log("camera/live/crack_found", rr.Points2D(px, colors=[CRACK_RGB + [150]], radii=1.2, draw_order=15))
        if self.trace_surface is not None:
            px = project(intr, Tc, self.trace_surface)
            self._log("camera/live/plan", rr.LineStrips2D([px], colors=[TRACE_RGB], radii=2.6, draw_order=25,
                                                         labels=["planned trace"]))
        if self.tool_tip is None:
            return
        tip = np.asarray(self.tool_tip(q), float)
        tpx = project(intr, Tc, tip[None], min_z=0.005)
        if not len(tpx):
            return
        label = "fingertip"
        m = tip_vs_path(tip, self.trace_surface) if self.trace_surface is not None else None
        if m is not None and self.stage.startswith("TRACING") and m["off_line_m"] < ON_CRACK_M:
            label = f"fingertip  {m['height_m'] * 1000:.0f} mm up, {m['off_line_m'] * 1000:.0f} mm off (plan model)"
            apx = project(intr, Tc, m["nearest"][None], min_z=0.005)
            if len(apx):
                self._log("camera/live/aim", rr.LineStrips2D([[tpx[0], apx[0]]], colors=[AIM_RGB], radii=1.2))
                self._log("camera/live/aim_point", rr.Points2D(apx, colors=[AIM_RGB], radii=5.0))
        self._log("camera/live/tip", rr.Points2D(tpx, colors=[TIP_RGB], radii=9.0, labels=[label], show_labels=True))

    # ---- run events ----------------------------------------------------------------------------------------------
    @_deferred
    def text(self, msg: str, level: str = "INFO") -> None:
        try:
            self._log("log", self.rr.TextLog(msg, level=level))
        except Exception as exc:  # noqa: BLE001
            self._warn("text", str(exc))

    @_deferred
    def on_event(self, what: str, kw: dict | None = None) -> None:
        """A smooth_run event: the stage in the run panel, and its numbers (hover, crack length, ...)."""
        kw = kw or {}
        try:
            w = what.lower()
            for key, name in STAGES.items():
                if w.startswith(key):
                    self.stage = name
                    break
            if w.startswith("sweep stop"):
                self.stage = "SWEEP " + what.split(":")[0].split()[-1] + ("  crack seen" if "seen" in w else
                                                                         "  no crack")
            for k in ("hover_cm", "hover_floor_cm", "length_mm", "tilt_deg"):
                if k in kw:
                    self.facts[k] = kw[k]
            if "why" in kw and w.startswith("home"):
                self.stage = f"HOME ({kw['why']})"
            self.status(force=True)
        except Exception as exc:  # noqa: BLE001
            self._warn("event", str(exc))

    @_deferred
    def image(self, path: str, img: np.ndarray) -> None:
        try:
            self._log(path, self.rr.Image(img).compress(jpeg_quality=85))
        except Exception as exc:  # noqa: BLE001
            self._warn("image", str(exc))

    def stop_overlay(self, k: int, overlay: np.ndarray) -> None:
        self.image(f"stops/stop_{k + 1}", overlay)

    @_deferred
    def segment(self, index: int, kind: str, tool_points: np.ndarray, camera_points: np.ndarray | None = None) -> None:
        """A planned segment as the runner will play it: the tool-tip path (and, for camera moves, the camera's)."""
        try:
            c = PATH_COLORS.get(kind, [200, 200, 200])
            self._log(f"world/plan/seg_{index:02d}_{kind}/tool", self.rr.LineStrips3D([tool_points], colors=[c],
                                                                                      radii=0.0025))
            if camera_points is not None:
                self._log(f"world/plan/seg_{index:02d}_{kind}/camera",
                          self.rr.LineStrips3D([camera_points], colors=[[int(v * 0.6) for v in c]], radii=0.0015))
            self._log(f"world/plan/seg_{index:02d}_{kind}/end", self.rr.Points3D([tool_points[-1]], colors=[c],
                                                                                 radii=0.005))
            if kind == "trace":
                self.trace_tool = np.asarray(tool_points, float)
        except Exception as exc:  # noqa: BLE001
            self._warn("segment", str(exc))

    @_deferred
    def crack(self, views: list[dict], merged: dict | None = None) -> None:
        try:
            palette = [[255, 80, 80], [255, 170, 0], [80, 160, 255], [200, 80, 255], [0, 200, 200], [255, 255, 0]]
            for i, v in enumerate(views):
                self._log(f"world/crack/view_{v['stop'] + 1}",
                          self.rr.Points3D(v["points"], colors=[palette[i % len(palette)]], radii=0.0015))
            if merged is not None:
                pts = merged.get("fit_points")
                if pts is not None and len(pts):
                    self.crack_pts = np.asarray(pts, float)
                elif views:
                    self.crack_pts = np.vstack([np.asarray(v["points"], float) for v in views])
                self._log("world/crack/ends", self.rr.Points3D(merged["ends"], colors=[[255, 255, 255]], radii=0.006,
                                                               labels=["end", "end"]))
                self._log("world/crack/centre", self.rr.Points3D([merged["centre"]], colors=[[255, 40, 40]],
                                                                 radii=0.008, labels=["scan target"]))
        except Exception as exc:  # noqa: BLE001
            self._warn("crack", str(exc))

    @_deferred
    def trace(self, tool_points: np.ndarray, surface_points: np.ndarray | None = None) -> None:
        try:
            if surface_points is not None:
                self.trace_surface = np.asarray(surface_points, float)
                self._log("world/crack/traced_on_surface", self.rr.LineStrips3D([surface_points], colors=[TRACE_RGB],
                                                                                radii=0.0018))
        except Exception as exc:  # noqa: BLE001
            self._warn("trace", str(exc))

    @_deferred
    def measured(self, row: dict) -> None:
        """A camera measurement of the fingertip (tools/trace_accuracy.py row: height_mm, cross_track_mm)."""
        try:
            if not row.get("registered"):
                return
            self.camera_now = row
            self._log("metrics/height_mm/camera", self.rr.Scalar(float(row["height_mm"])))
            self._log("metrics/off_line_mm/camera", self.rr.Scalar(float(row["cross_track_mm"])))
            self.status(force=True)
        except Exception as exc:  # noqa: BLE001
            self._warn("measured", str(exc))

    def close(self, timeout_s: float = 3.0) -> None:
        """Stops the view's threads and flushes the recordings, for at most ~timeout_s each: a viewer that does not
        read (a locked screen) must never keep the run from ending."""
        self._stop.set()
        for th in (self._worker, self._thread, self._cam_thread):
            if th is not None:
                th.join(timeout=timeout_s)

        def _disconnect():
            for r in reversed(self.recs):            # the recording file first, then the viewer
                try:
                    self.rr.disconnect(recording=r)
                except Exception:  # noqa: BLE001
                    pass
        t = threading.Thread(target=_disconnect, daemon=True, name="live_viz_close")
        t.start()
        t.join(timeout=timeout_s)
        if t.is_alive():
            self._warn("close", f"the viewer did not take the rest of the stream within {timeout_s:.0f} s: left behind "
                       "(the recording file has it)")
