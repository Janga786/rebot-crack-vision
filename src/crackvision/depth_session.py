"""crackvision.depth_session — the depth test on the real 3D-printed crack plate, with the camera on the arm.

ONE enabled arm session, one go at the fold, driven exactly like the smooth run (docs/motion/SMOOTH_RUN.md): the
runner (~/rebot_setup/demo_move.py --chain DIR via run-trajectory.sh) plays the first segment (fold -> the first view)
and then HOLDS the end of every segment until this program writes the next one. The camera therefore gets as long as
it needs at every view (under the runner's 120 s chain wait); nothing is timed against a dwell.

Views (camera optical centre straight above the plate, looking straight down; heights are camera-to-plate-top):

  h30, h25, h20     plate-centred, 30 / 25 / 20 cm (the scan height range of the crack pipeline)
  h20_a, h20_b      20 cm, shifted SHIFT_M either side across the crack (multi-view height map)

At every view, after the arm has rested (smooth_run.wait_hold):
  burst   BURST colour + depth frames at 848x480 (camera_pipeline.write_recording -> <view>/burst/, the
          capture_live layout tools/depth_benchmark.py --real reads);
  stereo  the left/right infrared images over an exposure bracket (crackvision.stereo_capture.capture ->
          <view>/stereo/, what tools/stereo_groove_study.py --real reads); camera settings are put back after it;
  hd      at h20 only: a 1280x720 burst (<view>/hd/), the 1280x720-vs-848x480 question of DEPTH_ACCURACY §6;
  plate   the plate is registered from its four fiducial holes (specimen_eval.register_plate) and put in base_link
          through FK of the measured joints + the end-effector in force: where it is, how high its top is, how
          level. After h30 the remaining views are re-centred on the measured plate (bounded by RECENTRE_MAX_M).

The camera can never be closer than ~17 cm to the plate on this mount: the fingertip sits 13.8 cm along the
camera's view and gripper_link must stay above the guard floor (0.07 m). The 10-12 cm bench captures of
DEPTH_ACCURACY_2026-11-09 §6 therefore need the camera OFF the arm; this session measures the depth sensing at the
distances the pipeline actually uses.

Crack along vs across the stereo baseline: rolling the camera 90 deg about its optical axis needs J6 near +-2 rad
(the camera cable is kept within +-1 rad), so the second orientation is a second, short run with the plate turned
90 deg on the table (`--views h20,h20_a,h20_b`; scripts/crack_pipeline.sh depth CASE_turned).

`report CASE` (after the arm is home, nothing moves) runs tools/depth_benchmark.py --real over the bursts and
tools/stereo_groove_study.py --real over the stereo sets, and writes data/depth_session/CASE/REPORT.md.

--sim renders the specimen (crackvision.synth_d405) at the arm state the runner publishes, so the whole session,
including the registration and the report, is rehearsed with `demo_move.py --simulate --guard-sim --chain`
(scripts/crack_pipeline.sh depth-sim). This program never talks to the motors.
"""

from __future__ import annotations

import argparse
import json
import logging
import math
import subprocess
import sys
import time
from pathlib import Path

import cv2
import numpy as np

from crackvision import kinematics
from crackvision import crack_trace as ct
from crackvision.arm_ik import ArmIK, IKError, check_motion_clearance, trajectory_doc
from crackvision.config import Config, ConfigError, add_common_args, load_config
from crackvision.logging_setup import EXIT_OK, EXIT_PRECONDITION, EXIT_RUNTIME, EXIT_USAGE, setup_logging
from crackvision.smooth_run import RunEnded, camera_move, still_holding, wait_hold

SCHEMA = "crackvision.depth_session/1"
DEFAULT_CENTRE = (0.25, 0.0)       # plate centre on the table (base_link xy), m: the smooth run's spot (J2 reach, 2026-11-12)
PLATE_TOP_Z_M = 0.015              # crack_01 is 15 mm thick (the 2026-11-11 depth fit measured 14.6 mm)
HEIGHTS = {"h30": 0.30, "h25": 0.25, "h20": 0.20}
SHIFT_M = 0.015                    # the side views at 20 cm, across the crack
VIEW_ORDER = ("h30", "h25", "h20", "h20_a", "h20_b")
BURST = 30
HD_BURST = 15
RECENTRE_MAX_M = 0.06              # a measured plate further than this from the plan is not trusted for re-centring
RECENTRE_MAX_REPROJ_PX = 1.5       # ... nor a registration with a larger fiducial reprojection rms, or any warning
FIRST_HOLD_S = 0.5
WAIT_POSE_S = 240.0
START_WAIT_S = 1800.0
MAIN_CRACK_DIR_PLATE = np.array([118.1, -24.3]) / np.hypot(118.1, -24.3)    # crack_01 main: (0,52) -> (118.1,27.7) mm


def out_root(cfg: Config) -> Path:
    return cfg.root / "data" / "depth_session"


# ---- geometry ------------------------------------------------------------------------------------------------------

def view_offsets(names: list[str], across: np.ndarray) -> list[dict]:
    """[{name, height_m, offset_xy}] for the named views; `across` = unit xy direction across the crack (base)."""
    out = []
    for n in names:
        if n in HEIGHTS:
            out.append({"name": n, "height_m": HEIGHTS[n], "offset_xy": np.zeros(2)})
        elif n in ("h20_a", "h20_b"):
            out.append({"name": n, "height_m": 0.20, "offset_xy": across * (SHIFT_M if n == "h20_a" else -SHIFT_M)})
        else:
            raise ValueError(f"unknown view {n!r} (known: {', '.join(VIEW_ORDER)})")
    return out


def camera_target(centre_xy: np.ndarray, view: dict, plate_top_z: float = PLATE_TOP_Z_M) -> np.ndarray:
    return np.array([centre_xy[0] + view["offset_xy"][0], centre_xy[1] + view["offset_xy"][1],
                     plate_top_z + view["height_m"]])


def plan_views(ik: ArmIK, centre_xy, views: list[dict], log: logging.Logger | None = None) -> list[dict]:
    """IK for every view (camera straight down) and the legs between them (straight camera lines, as the smooth
    run's move to the scan pose). Raises IKError with the view's name if one cannot be reached safely."""
    T_cl, _ = ct.camera_frames(kinematics.load_end_effector())
    down = np.array([0.0, 0.0, -1.0])
    plan, q_prev = [], None
    for v in views:
        c = camera_target(np.asarray(centre_xy, float), v)
        try:
            if q_prev is None:
                q = ik.solve_global(c, down, T_tip=T_cl).q
                check_motion_clearance(ik, np.vstack([q, q]))
                leg = None
            else:
                t, ql, _clear = camera_move(ik, q_prev, c)
                q, leg = ql[-1].copy(), (t, ql)
        except IKError as exc:
            raise IKError(f"view {v['name']} (camera at {np.round(c, 3).tolist()}): {exc}") from exc
        plan.append(dict(v, camera_m=c, q=q, leg=leg))
        q_prev = q
    if log:
        log.info("views: %s", ", ".join(f"{p['name']} {np.round(p['camera_m'], 3).tolist()}" for p in plan))
    return plan


def T_base_plate(centre_xy, yaw_rad: float, plate_top_z: float, size_mm=(150.0, 100.0)) -> np.ndarray:
    """The plate frame (synth_d405 / specimen convention: origin at a top corner, x along the long side, z up) in
    base_link for a plate centred at centre_xy with its long side at yaw_rad."""
    c, s = math.cos(yaw_rad), math.sin(yaw_rad)
    R = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    half = np.array([size_mm[0] / 2000.0, size_mm[1] / 2000.0, 0.0])
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = np.array([centre_xy[0], centre_xy[1], plate_top_z]) - R @ half
    return T


def plate_in_base(reg, T_base_opt: np.ndarray, size_mm=(150.0, 100.0)) -> dict:
    """Where a registration (p_cam = R p_plate + t, plate metres) puts the plate in base_link."""
    T_cp = np.eye(4)
    T_cp[:3, :3], T_cp[:3, 3] = reg.R, reg.t
    T = T_base_opt @ T_cp
    centre = T[:3, :3] @ np.array([size_mm[0] / 2000.0, size_mm[1] / 2000.0, 0.0]) + T[:3, 3]
    normal = T[:3, 2]
    long_axis = T[:3, 0]
    d = T[:3, :2] @ MAIN_CRACK_DIR_PLATE
    return {"centre_m": centre.round(5).tolist(), "top_z_m": round(float(centre[2]), 5),
            "tilt_deg": round(math.degrees(math.acos(min(1.0, abs(float(normal[2]))))), 3),
            "yaw_long_side_deg": round(math.degrees(math.atan2(long_axis[1], long_axis[0])), 2),
            "crack_dir_xy": (d[:2] / max(np.linalg.norm(d[:2]), 1e-9)).round(4).tolist(),
            "T_base_plate": T.round(6).tolist()}


# ---- cameras -------------------------------------------------------------------------------------------------------

def stream_args(hd: bool) -> argparse.Namespace:
    return argparse.Namespace(hd=hd, width=None, height=None, fps=None, warmup=None, serial=None, replay=None)


class LiveDepthCamera:
    """The real D405, opened per capture (the stereo bracket needs its own streams, so nothing stays open)."""

    def __init__(self, cfg: Config, log: logging.Logger):
        self.cfg, self.log = cfg, log

    def check(self) -> str | None:
        cam = ct.open_live_camera(self.cfg, stream_args(False), self.log)
        if cam is None:
            return "the D405 could not be opened"
        try:
            usb = str((cam.session_info or {}).get("device", {}).get("usb_type", "?"))
            frames = ct.read_burst(cam, 5)
        finally:
            cam.close()
        if len(frames) < 5:
            return "the D405 opened but delivered no frames"
        if not usb.startswith("3"):
            return f"the D405 is on USB {usb}, not USB 3: reseat it before the arm moves"
        return None

    def burst(self, n: int, hd: bool = False) -> tuple[list, dict]:
        cam = ct.open_live_camera(self.cfg, stream_args(hd), self.log)
        if cam is None:
            return [], {}
        try:
            ct.read_burst(cam, ct.FLUSH_FRAMES)
            return ct.read_burst(cam, n), dict(cam.session_info or {})
        finally:
            cam.close()

    def stereo(self, out_dir: Path, bracket: tuple[float, ...]) -> dict:
        from crackvision import stereo_capture
        return stereo_capture.capture(out_dir, bracket=bracket, log=lambda m: self.log.info("stereo: %s", m))


class SimDepthCamera:
    """crack_01 rendered by crackvision.synth_d405 at the pose the runner publishes (plate at --sim-plate)."""

    def __init__(self, state_file: Path, t0_ns: int, T_base_plate_: np.ndarray, root: Path, log: logging.Logger):
        from crackvision import specimen as sp
        from crackvision import synth_d405 as sd
        self.sd, self.state_file, self.t0_ns, self.T_bp, self.log = sd, state_file, t0_ns, T_base_plate_, log
        self.spec = sp.load_specimen(sp.ensure_extracted(root / "specimens", "crack_01"))
        self.intr = sd.load_intrinsics(root)
        _, self.T_opt = ct.camera_frames(kinematics.load_end_effector())
        self.ik = ArmIK()
        self.seed = 0
        # the real gripper, as the wrist camera sees it (rigid mount: the same in every frame); without it the
        # simulated trace frames were optimistic (2026-11-12: 28/28 registered in sim, ~3/4 with the real gripper)
        gp = root / "specimens" / "gripper_view" / "gripper_848x480.npz"
        self.gripper = dict(np.load(gp)) if gp.is_file() else None

    def check(self) -> str | None:
        return None

    def _paste_gripper(self, rgb: np.ndarray, depth_u16: np.ndarray, scale: float) -> None:
        """The real gripper over a rendered frame (in place), scaled to the frame's size."""
        g = self.gripper
        if g is None:
            return
        H, W = depth_u16.shape
        ky, kx = H / float(g["size"][0]), W / float(g["size"][1])
        r0, r1 = (int(round(v * ky)) for v in g["box"][:2])
        c0, c1 = (int(round(v * kx)) for v in g["box"][2:])
        r1, c1 = min(r1, H), min(c1, W)
        size = (c1 - c0, r1 - r0)
        m = cv2.resize(g["mask"].astype(np.uint8), size, interpolation=cv2.INTER_NEAREST).astype(bool)
        rgb[r0:r1, c0:c1][m] = cv2.resize(g["rgb"], size, interpolation=cv2.INTER_LINEAR)[m]
        z = cv2.resize(g["depth_m"], size, interpolation=cv2.INTER_NEAREST)
        depth_u16[r0:r1, c0:c1][m] = np.round(z[m] / scale).astype(np.uint16)

    def _pose(self) -> tuple[np.ndarray, np.ndarray]:
        s = ct.read_state(self.state_file, self.t0_ns)
        if s is None:
            raise RuntimeError("no arm state to render from")
        self.last_state = s              # the pose this frame is rendered from (its exact capture instant)
        T = np.linalg.inv(self.ik.fk_frame(np.array(s["positions_rad"]), self.T_opt)) @ self.T_bp
        return T[:3, :3], T[:3, 3]

    def _info(self, w: int, h: int, intr: dict, scale: float) -> dict:
        stream = {"width": w, "height": h, "fps": 30, "format": "rgb8"}
        return {"device": {"serial": "synthetic", "firmware": "-", "usb_type": "3.2", "name": "depth_session sim"},
                "color": stream, "depth": dict(stream, format="z16"), "color_intrinsics": intr,
                "depth_scale_m_per_unit": scale, "aligned_to": "color", "synthetic": True,
                "extrinsics_depth_to_color": {"rotation": np.eye(3).ravel().tolist(), "translation": [0.0, 0.0, 0.0]}}

    def burst(self, n: int, hd: bool = False) -> tuple[list, dict]:
        from crackvision.recording import CaptureFrame
        R, t = self._pose()
        intr = dict(self.intr)
        if hd:                                   # the same camera at 1280x720 (scaled intrinsics)
            k = 1280 / intr["width"]
            intr = dict(intr, width=1280, height=720, fx=intr["fx"] * k, fy=intr["fy"] * k, ppx=intr["ppx"] * k,
                        ppy=intr["ppy"] * k)
        self.seed += 1
        r = self.sd.render(self.spec, R, t, intrinsics=intr, seed=self.seed, supersample=1, burst=n)
        depths = [np.array(d, dtype=np.uint16) for d in [r.depth_u16] + list(r.burst_depth_u16 or [])]
        rgb = np.array(r.rgb)
        if self.gripper is not None:
            for d in depths:
                self._paste_gripper(rgb, d, float(r.depth_scale))       # rgb: the same pixels every time
        now = time.monotonic_ns()
        frames = [CaptureFrame(frame_index=i, color_rgb=rgb, depth_u16=d,
                               color_timestamp=i / 30.0, color_timestamp_domain="sim", depth_timestamp=i / 30.0,
                               depth_timestamp_domain="sim", color_frame_number=i, depth_frame_number=i,
                               host_monotonic_ns=now + i,
                               extra={"synthetic": True, "render_state_wall_ns": self.last_state["wall_time_ns"],
                                      "render_positions_rad": list(self.last_state["positions_rad"]),
                                      "T_base_plate": self.T_bp.tolist()})
                  for i, d in enumerate(depths[:n])]
        return frames, self._info(int(intr["width"]), int(intr["height"]), intr, float(r.depth_scale))

    def stereo(self, out_dir: Path, bracket: tuple[float, ...]) -> dict:
        """One 'auto' set: the ray-traced left/right pair (true parallax), 15 copies; the bracket is not simulated."""
        from PIL import Image
        from crackvision.recording import _write_depth_png
        R, t = self._pose()
        left, right_rgb = self.sd.render_pair(self.spec, R, t, seed=self.seed + 100, supersample=1, frames=8,
                                              intrinsics=self.intr)
        d = Path(out_dir) / "auto"
        d.mkdir(parents=True, exist_ok=True)
        grey = lambda rgb: np.clip(np.round(rgb.astype(float) @ np.array([0.299, 0.587, 0.114])), 0, 255).astype(np.uint8)  # noqa: E731
        for k in range(15):
            Image.fromarray(grey(left.rgb)).save(d / f"left_{k:03d}.png")
            Image.fromarray(grey(right_rgb)).save(d / f"right_{k:03d}.png")
            _write_depth_png(left.depth_u16, d / f"depth_{k:03d}.png")
        dm = self.sd.DepthModel()
        doc = {"schema": "crackvision.stereo_capture/1", "synthetic": True, "width": left.rgb.shape[1],
               "height": left.rgb.shape[0], "fps": 30, "intrinsics": left.intrinsics, "baseline_m": dm.baseline_m,
               "depth_scale": float(left.depth_scale), "options_before": {}, "options_restored": {},
               "sets": [{"name": "auto", "frames": 15, "exposure_us": None, "auto_exposure": True,
                         "left_median_grey": float(np.median(grey(left.rgb)))}]}
        (Path(out_dir) / "session.json").write_text(json.dumps(doc, indent=1, default=float) + "\n")
        return doc


# ---- the run -------------------------------------------------------------------------------------------------------

class Session:
    def __init__(self, cfg: Config, args: argparse.Namespace, log: logging.Logger):
        self.cfg, self.args, self.log = cfg, args, log
        self.chain = Path(args.chain_dir)
        self.state = Path(args.state_file)
        self.out = out_root(cfg) / args.case
        self.ik = ArmIK()
        self.seg = 0
        self.t0_ns = time.time_ns()
        self.record: dict = {"schema": SCHEMA, "case": args.case, "created_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
                             "end_effector": {"file": str(kinematics.end_effector_path()),
                                              "sha256": kinematics.file_sha256(kinematics.end_effector_path())},
                             "plan_centre_m": list(args.plate_centre), "events": [], "views": []}
        _, self.T_opt = ct.camera_frames(kinematics.load_end_effector())

    def event(self, what: str, **kw) -> None:
        t = (time.time_ns() - self.t0_ns) / 1e9
        self.record["events"].append({"t_s": round(t, 2), "what": what, **kw})
        print(f"[{t:6.1f} s] {what}" + ("" if not kw else "  " + ", ".join(f"{k}={v}" for k, v in kw.items())), flush=True)

    def write_seg(self, t: np.ndarray, q: np.ndarray, notes: str) -> None:
        self.seg += 1
        doc = trajectory_doc(t, q, producer="crackvision.depth_session", purpose="test", notes=notes)
        f = self.chain / f"seg_{self.seg:03d}.json"
        tmp = self.chain / f".seg_{self.seg:03d}.tmp"
        tmp.write_text(json.dumps(doc, indent=1) + "\n")
        tmp.replace(f)
        (self.out / f.name).write_text(json.dumps(doc, indent=1) + "\n")

    def finish(self, why: str) -> None:
        self.chain.mkdir(parents=True, exist_ok=True)
        (self.chain / "finish").write_text(why + "\n")
        self.event("home: the arm returns to the fold and switches off", why=why)

    def hold(self, q: np.ndarray, first: bool = False) -> dict:
        return wait_hold(self.state, self.chain, self.seg, q, self.t0_ns, WAIT_POSE_S,
                         START_WAIT_S if first else None, self.log)

    # -- one view ------------------------------------------------------------------------------------------------
    def capture_view(self, v: dict) -> dict:
        from crackvision.camera_pipeline import write_recording
        a, log = self.args, self.log
        vdir = self.out / v["name"]
        vdir.mkdir(parents=True, exist_ok=True)
        rec: dict = {"name": v["name"], "height_m": v["height_m"], "planned_camera_m": np.round(v["camera_m"], 4).tolist()}
        states: list[dict] = []

        def state_now() -> None:
            s = ct.read_state(self.state, self.t0_ns)
            if s is not None:
                states.append(s)
        state_now()
        frames, info = [], {}
        for attempt in range(3):
            if attempt:
                time.sleep(1.5 * attempt)            # give a re-enumerating camera a moment (2026-11-12 review)
            frames, info = self.camera.burst(a.burst)
            state_now()
            if len(frames) >= a.burst and still_holding(self.state, self.seg, self.t0_ns):
                break
            log.warning("%s: burst attempt %d: %d of %d frames%s", v["name"], attempt + 1, len(frames), a.burst,
                        "" if still_holding(self.state, self.seg, self.t0_ns) else ", the arm moved")
            frames = []
        if frames:
            write_recording(info, frames, vdir / "burst")
            exp = [f.extra.get("exposure_us") for f in frames if f.extra.get("exposure_us") is not None]
            rec["burst"] = {"frames": len(frames), "dir": "burst", "usb": info.get("device", {}).get("usb_type"),
                            "exposure_us_median": float(np.median(exp)) if exp else None,
                            "median_grey": round(float(np.median([np.median(f.color_rgb[::8, ::8]) for f in frames])), 1),
                            "sensor_options": info.get("sensor_options"), "ae_roi": info.get("ae_roi")}
        else:
            rec["burst"] = {"error": "no complete burst"}
        if not a.no_stereo:
            try:
                sdoc = self.camera.stereo(vdir / "stereo", tuple(a.bracket))
                rec["stereo"] = {"dir": "stereo", "sets": [{k: s.get(k) for k in ("name", "exposure_us", "left_median_grey",
                                                                                   "left_saturated_fraction")}
                                                           for s in sdoc.get("sets", [])],
                                 "options_restored": sdoc.get("options_restored"),
                                 "options_after": sdoc.get("options_after"), "restore_errors": sdoc.get("restore_errors")}
            except Exception as exc:  # noqa: BLE001  a failed bracket costs this view's stereo set, not the run
                log.warning("%s: stereo capture failed: %s: %s", v["name"], type(exc).__name__, exc)
                rec["stereo"] = {"error": f"{type(exc).__name__}: {exc}"}
            ae_after = (rec["stereo"].get("options_after") or {}).get("enable_auto_exposure")
            if not a.sim and (rec["stereo"].get("error") or ae_after not in (None, 1.0)):
                try:                                  # never leave the camera on manual exposure for the next views
                    from crackvision import stereo_capture
                    rec["stereo"]["ae_check"] = stereo_capture.ensure_auto_exposure(log=lambda m: log.warning("%s", m))
                except Exception as exc2:  # noqa: BLE001
                    rec["stereo"]["ae_check"] = {"error": f"{type(exc2).__name__}: {exc2}"}
            state_now()
        if v["name"] in a.hd_views:
            hd_frames, hd_info = self.camera.burst(HD_BURST, hd=True)
            state_now()
            if hd_frames:
                write_recording(hd_info, hd_frames, vdir / "hd")
                rec["hd"] = {"frames": len(hd_frames), "dir": "hd"}
            else:
                rec["hd"] = {"error": "no frames"}
        if not still_holding(self.state, self.seg, self.t0_ns):
            rec["warning"] = "the arm was not holding still at the end of the view's captures"
        qs = np.array([s["positions_rad"] for s in states if s.get("mode") == "chain_hold"]) if states else np.zeros((0, 6))
        if len(qs):
            q = qs.mean(axis=0)
            rec["q_measured_rad"] = q.round(5).tolist()
            rec["q_spread_mrad"] = round(float(np.ptp(qs, axis=0).max() * 1000), 2)
            rec["q_minus_planned_mrad"] = ((q - v["q"]) * 1000).round(1).tolist()
            T_base_opt = self.ik.fk_frame(q, self.T_opt)
            rec["camera_measured_m"] = T_base_opt[:3, 3].round(4).tolist()
            if frames:
                rec["plate"] = self.register(frames, info, T_base_opt)
        (vdir / "view.json").write_text(json.dumps(rec, indent=1, default=float) + "\n")
        return rec

    def register(self, frames: list, info: dict, T_base_opt: np.ndarray) -> dict:
        from crackvision import depth_fusion as df
        from crackvision import geometry
        from crackvision import specimen as sp
        from crackvision import specimen_eval as se
        try:
            spec = sp.load_specimen(sp.ensure_extracted(self.cfg.root / "specimens", "crack_01"))
            ci = info["color_intrinsics"]
            intr = geometry.Intrinsics.from_stream_dict({"width": ci["width"], "height": ci["height"], "intrinsics": ci})
            scale = float(info["depth_scale_m_per_unit"])
            fused = df.fuse_burst(np.stack([f.depth_u16 for f in frames]), scale, df.fb_px_m(ci["fx"]))
            single = frames[len(frames) // 2]
            reg = se.register_plate(single.color_rgb, fused.as_u16(scale), scale, intr, spec)
        except Exception as exc:  # noqa: BLE001  registration is a measurement, never fatal
            return {"registered": False, "error": f"{type(exc).__name__}: {exc}"}
        out = {"registered": True, "registration": reg.summary(), **plate_in_base(reg, T_base_opt)}
        # plate-top flatness, one frame and fused: depth residual to the registered plane over the plain plate
        try:
            out["surface"] = surface_stats(frames, fused, scale, intr, reg, spec)
        except Exception as exc:  # noqa: BLE001
            out["surface"] = {"error": f"{type(exc).__name__}: {exc}"}
        return out

    # -- the whole session ---------------------------------------------------------------------------------------
    def main(self) -> int:
        a, log = self.args, self.log
        if self.out.exists() and any(self.out.iterdir()):      # never mix two runs' frames under one case name
            old = self.out.with_name(f"{self.out.name}.old_{time.strftime('%Y%m%dT%H%M%SZ', time.gmtime())}")
            self.out.rename(old)
            log.warning("case %s existed: moved to %s", a.case, old.name)
        self.out.mkdir(parents=True, exist_ok=True)
        centre = np.array(a.plate_centre, float)
        yaw = math.radians(a.plate_yaw_deg)
        across = np.array([math.cos(yaw + math.pi / 2), math.sin(yaw + math.pi / 2)])   # plate short axis
        views = view_offsets(a.views, across)
        try:
            plan = plan_views(self.ik, centre, views, log)
        except IKError as exc:
            log.error("depth session refused: %s", exc)
            return EXIT_PRECONDITION
        q0 = plan[0]["q"]
        first = trajectory_doc(np.array([0.0, FIRST_HOLD_S]), np.vstack([q0, q0]), producer="crackvision.depth_session",
                               purpose="test", notes=f"depth session {a.case}: fold -> view {plan[0]['name']} (camera "
                               f"{plan[0]['height_m']} m above the plate, looking down); the rest is chained")
        Path(a.first).write_text(json.dumps(first, indent=1) + "\n")
        if a.sim:
            T_bp = T_base_plate(a.sim_plate[:2], math.radians(a.sim_plate[2]), PLATE_TOP_Z_M)
            self.camera = SimDepthCamera(self.state, self.t0_ns, T_bp, self.cfg.root, log)
            self.record["sim_plate"] = list(a.sim_plate)
        else:
            self.camera = LiveDepthCamera(self.cfg, log)
        why = self.camera.check()
        if why:
            log.error("camera: %s; the arm was NOT started", why)
            return EXIT_PRECONDITION
        ct.mark_ready(a, "depth_session")
        self.event("ready: camera checked; waiting for the go at the fold",
                   views=",".join(p["name"] for p in plan))
        try:
            return self._run(plan, centre, across)
        except RunEnded as exc:
            self.event("the run left the chain", detail=str(exc))
            log.error("%s", exc)
            if "refused" in str(exc):
                self.finish(str(exc))
            return EXIT_RUNTIME
        except TimeoutError as exc:
            log.error("%s", exc)
            self.finish(f"timeout: {exc}")
            return EXIT_RUNTIME
        except Exception as exc:  # noqa: BLE001  never leave the arm holding: send it home
            log.exception("depth session failed")
            self.finish(f"error: {type(exc).__name__}: {exc}")
            return EXIT_RUNTIME
        finally:
            (self.out / "depth_session.json").write_text(json.dumps(self.record, indent=1, default=float) + "\n")

    def _run(self, plan: list[dict], centre: np.ndarray, across: np.ndarray) -> int:
        log = self.log
        k = 0
        while k < len(plan):
            v = plan[k]
            self.hold(v["q"], first=(k == 0))
            self.event(f"at {v['name']}: capturing", camera=np.round(v["camera_m"], 3).tolist())
            rec = self.capture_view(v)
            self.record["views"].append(rec)
            if "frames" not in rec["burst"] and "sets" not in rec.get("stereo", {}):
                # nothing from the camera at this view (lost after the check): the rest would be empty too
                self.event(f"{v['name']}: no frames from the camera", detail=rec)
                self.finish("camera lost: no burst and no stereo set at " + v["name"])
                self.record["result"] = "camera lost"
                return EXIT_RUNTIME
            p = rec.get("plate", {})
            self.event(f"{v['name']} done", burst=rec["burst"].get("frames", rec["burst"].get("error")),
                       stereo="ok" if "sets" in rec.get("stereo", {}) else rec.get("stereo", {}).get("error", "skipped"),
                       plate=(f"centre {p['centre_m'][:2]} top z {p['top_z_m']} tilt {p['tilt_deg']} deg"
                              if p.get("registered") else p.get("error", "-")))
            reg_ok = bool(p.get("registered")) and not p.get("registration", {}).get("warnings") \
                and float(p.get("registration", {}).get("reproj_px_rms", 99.0)) <= RECENTRE_MAX_REPROJ_PX
            if k == 0 and p.get("registered") and not reg_ok:
                log.warning("registration at %s is not clean (%s): not re-centring", v["name"],
                            {k2: p["registration"].get(k2) for k2 in ("reproj_px_rms", "warnings")})
                self.record["recentred"] = {"refused": "registration not clean", "registration": p.get("registration")}
            if k == 0 and reg_ok and not self.args.no_recentre:
                meas = np.array(p["centre_m"][:2])
                shift = float(np.linalg.norm(meas - centre))
                if shift <= RECENTRE_MAX_M:
                    d = np.array(p["crack_dir_xy"])
                    across = np.array([-d[1], d[0]])
                    views = view_offsets([x["name"] for x in plan[1:]], across)
                    try:
                        legs_from, rest = v["q"], []          # legs re-planned from where the arm really is
                        for nv in views:
                            cam = camera_target(meas, nv)
                            t, ql, _c = camera_move(self.ik, legs_from, cam)
                            rest.append(nv | {"camera_m": cam, "q": ql[-1].copy(), "leg": (t, ql)})
                            legs_from = ql[-1]
                        plan = plan[:1] + rest
                        self.record["recentred"] = {"measured_centre_m": meas.round(4).tolist(), "shift_mm": round(shift * 1000, 1),
                                                    "across_xy": across.round(4).tolist()}
                        self.event("re-centred on the measured plate", shift_mm=round(shift * 1000, 1))
                    except IKError as exc:
                        log.warning("re-centring refused (%s): keeping the planned views", exc)
                else:
                    log.warning("the plate was measured %.0f mm from the planned centre (> %.0f mm): not re-centring",
                                shift * 1000, RECENTRE_MAX_M * 1000)
                    self.record["recentred"] = {"refused": f"measured {shift * 1000:.0f} mm away"}
            k += 1
            if k < len(plan):
                t, ql = plan[k]["leg"]
                self.write_seg(t, ql, f"depth session {self.args.case}: {v['name']} -> {plan[k]['name']}")
        self.finish("all views captured")
        self.record["result"] = "completed"
        return EXIT_OK


def surface_stats(frames: list, fused, scale: float, intr, reg, spec) -> dict:
    """Depth residual (mm) of the plain plate top against the registered plane: one frame and the fused burst."""
    from crackvision import specimen as sp
    from crackvision import specimen_eval as se
    H, W = frames[0].depth_u16.shape
    rr, cc = np.indices((H, W))
    pxy_x, pxy_y = se.plate_xy_of_image(intr, reg.R, reg.t)
    from scipy import ndimage
    ok_xy = np.isfinite(pxy_x) & np.isfinite(pxy_y)
    r, c, inside = spec.xy_to_pixel(np.nan_to_num(pxy_x, nan=-1e6), np.nan_to_num(pxy_y, nan=-1e6))   # plate mm
    lab = np.where(inside & ok_xy, spec.labels[r, c], 0)
    feat = np.isin(lab, (sp.LABEL_CRACK, sp.LABEL_PIT, sp.LABEL_SPALL, sp.LABEL_FIDUCIAL)) | (lab == 0)   # + the plate edge
    plain = (lab == sp.LABEL_SURFACE) & ~ndimage.binary_dilation(feat, iterations=6)
    rays = se.rays_of_pixels(intr, rr, cc)                    # (H, W, 3), z = 1
    n = reg.R[:, 2]
    d0 = float(n @ reg.t)                                     # plane: n . p = d0 in the camera frame
    z_plane = d0 / np.einsum("hwk,k->hw", rays, n)

    def resid(depth_u16):
        z = depth_u16.astype(float) * scale
        ok = plain & (z > 0)
        e = (z - z_plane)[ok] * 1000.0
        return {"valid_fraction": round(float(ok.sum()) / max(int(plain.sum()), 1), 4),
                "rms_mm": round(float(np.sqrt(np.mean(e ** 2))), 4) if e.size else None,
                "p95_abs_mm": round(float(np.percentile(np.abs(e), 95)), 4) if e.size else None,
                "bias_mm": round(float(np.mean(e)), 4) if e.size else None}
    return {"plain_pixels": int(plain.sum()), "one_frame": resid(frames[len(frames) // 2].depth_u16),
            "fused": resid(fused.as_u16(scale)), "frames": len(frames)}


# ---- report (after the run, nothing moves) -----------------------------------------------------------------------

def cmd_report(cfg: Config, args: argparse.Namespace, log: logging.Logger) -> int:
    sdir = out_root(cfg) / args.case
    rec_path = sdir / "depth_session.json"
    if not rec_path.is_file():
        log.error("no %s: run the session first", rec_path)
        return EXIT_PRECONDITION
    rec = json.loads(rec_path.read_text())
    adir = sdir / "analysis"
    adir.mkdir(exist_ok=True)
    py = [sys.executable]
    runs = [sdir / v["name"] / "burst" for v in rec["views"] if (sdir / v["name"] / "burst" / "session.json").is_file()]
    results: dict = {"depth_benchmark": None, "stereo": {}}
    if runs:
        cmd = py + [str(cfg.root / "tools" / "depth_benchmark.py"), "--real", *map(str, runs), "--tag", args.case, "--out", str(adir)]
        log.info("depth benchmark over %d burst(s)", len(runs))
        r = subprocess.run(cmd, capture_output=True, text=True, cwd=cfg.root, timeout=3600)
        results["depth_benchmark"] = {"exit": r.returncode, "json": f"analysis/depth_benchmark_{args.case}_real.json",
                                      "tail": r.stderr[-800:] if r.returncode else ""}
        hd = [sdir / v["name"] / "hd" for v in rec["views"] if (sdir / v["name"] / "hd" / "session.json").is_file()]
        if hd:
            r = subprocess.run(py + [str(cfg.root / "tools" / "depth_benchmark.py"), "--real", *map(str, hd), "--tag",
                                     f"{args.case}_hd", "--out", str(adir)], capture_output=True, text=True, cwd=cfg.root,
                               timeout=3600)
            results["depth_benchmark_hd"] = {"exit": r.returncode, "json": f"analysis/depth_benchmark_{args.case}_hd_real.json"}
    if not args.no_stereo_study:
        for v in rec["views"]:
            sd_ = sdir / v["name"] / "stereo"
            if not (sd_ / "session.json").is_file():
                continue
            r = subprocess.run(py + [str(cfg.root / "tools" / "stereo_groove_study.py"), "--real", str(sd_), "--tag",
                                     f"{args.case}_{v['name']}", "--out", str(adir)], capture_output=True, text=True,
                               cwd=cfg.root, timeout=3600)
            results["stereo"][v["name"]] = {"exit": r.returncode, "json": f"analysis/stereo_groove_{args.case}_{v['name']}.json",
                                            "tail": r.stderr[-800:] if r.returncode else ""}
    rec["analysis"] = results
    rec_path.write_text(json.dumps(rec, indent=1, default=float) + "\n")
    md = report_md(rec, sdir)
    (sdir / "REPORT.md").write_text(md)
    print(md)
    return EXIT_OK


def _load(p: Path) -> dict | None:
    try:
        return json.loads(p.read_text())
    except (OSError, json.JSONDecodeError):
        return None


def bench_table(doc: dict) -> list[str]:
    L = ["| run | height m | surface rmse mm | main crack: depth ratio (median) | floor to 70 % | found from depth alone | "
         "depth ratio by width <1.5 / 1.5-3 / >3 mm | false groove mm2 |", "|---|---|---|---|---|---|---|---|"]
    for r in doc.get("real", []):
        run = str(r.get("run"))
        name = f"{Path(run).parent.name}/{Path(run).name}" if "/" in run else run
        if r.get("error"):
            L.append(f"| {name} | error: {r['error']} | | | | | | |")
            continue
        m = r.get("main") or {}
        bw = m.get("by_width") or {}
        wtxt = " / ".join(str((bw.get(k) or {}).get("depth_ratio_median", "-")) for k in ("0-1.5 mm", "1.5-3 mm", "3-99 mm"))
        L.append(f"| {name} | {r.get('camera_height_m', '-')} | {r.get('surface_rmse_mm')} | {m.get('depth_ratio_median', '-')} | "
                 f"{m.get('depth_recovered_70pct', '-')} | {m.get('detected_length_fraction', '-')} | {wtxt} | "
                 f"{r.get('false_groove_area_mm2', '-')} |")
    return L


def report_md(rec: dict, sdir: Path) -> str:
    L = [f"# Depth session {rec['case']}" + (" (SIMULATED)" if rec.get("sim_plate") else ""), "",
         f"Created {rec.get('created_utc')}; end-effector {Path(rec['end_effector']['file']).name}; "
         f"result: {rec.get('result', 'NOT completed')}.", ""]
    if rec.get("recentred"):
        L += [f"Re-centring after the first view: {rec['recentred']}", ""]
    L += ["## Per view: the plate as registered from its fiducials, and the plate-top flatness", "",
          "| view | burst | exposure us / grey | registered | plate centre (base, m) | top z (m) | tilt deg | reproj px | plate-top rms mm: 1 frame | fused | valid (fused) |",
          "|---|---|---|---|---|---|---|---|---|---|---|"]
    cents = []
    for v in rec["views"]:
        p = v.get("plate", {})
        s = p.get("surface", {}) if p.get("registered") else {}
        if p.get("registered"):
            cents.append(p["centre_m"])
        L.append(f"| {v['name']} | {v['burst'].get('frames', v['burst'].get('error'))} | "
                 f"{v['burst'].get('exposure_us_median', '-')} / {v['burst'].get('median_grey', '-')} | {'yes' if p.get('registered') else p.get('error', '-')} | "
                 f"{p.get('centre_m', ['-'])[:2] if p.get('registered') else '-'} | {p.get('top_z_m', '-')} | {p.get('tilt_deg', '-')} | "
                 f"{p.get('registration', {}).get('reproj_px_rms', '-')} | {s.get('one_frame', {}).get('rms_mm', '-')} | "
                 f"{s.get('fused', {}).get('rms_mm', '-')} | {s.get('fused', {}).get('valid_fraction', '-')} |")
    L.append("")
    if len(cents) >= 2:
        c = np.array(cents)
        L += ["## Camera calibration check (free with the plate)", "",
              f"The plate is one fixed object; the views see it through FK + the end-effector in force. Spread of its "
              f"centre across {len(c)} views: x {np.ptp(c[:, 0]) * 1000:.1f} mm, y {np.ptp(c[:, 1]) * 1000:.1f} mm, "
              f"z {np.ptp(c[:, 2]) * 1000:.1f} mm; mean top z {c[:, 2].mean() * 1000:.1f} mm (a 15 mm plate on a z = 0 "
              f"table reads 15). A spread of several mm, or a top z far from 15 mm, is the camera calibration's error at "
              f"these poses (compare after the hand-eye calibration).", ""]
    an = rec.get("analysis") or {}
    db = an.get("depth_benchmark")
    if db:
        doc = _load(sdir / db["json"]) if db.get("exit") == 0 else None
        L += ["## Groove depth from the camera's own depth (tools/depth_benchmark.py --real)", ""]
        if doc is None:
            L += [f"failed (exit {db.get('exit')}): {db.get('tail', '')}", ""]
        else:
            L += bench_table(doc)
            L += ["", f"Full table: `{db['json']}` (+ .md). Synthetic references (DEPTH_ACCURACY_2026-11-09.md §5, "
                  "simulated camera): depth ratio 0.84 from one view / 0.89 from several at 10 cm; the arm-held views here "
                  "are 20-30 cm, where the narrowest groove with a measurable floor is ~2.3-3.5 mm.", ""]
    hd = an.get("depth_benchmark_hd")
    if hd:
        doc = _load(sdir / hd["json"]) if hd.get("exit") == 0 else None
        L += ["## 1280x720 at the same pose (DEPTH_ACCURACY §6: is HD worth it?)", ""]
        L += (bench_table(doc) if doc else [f"failed (exit {hd.get('exit')})"]) + [""]
    if an.get("stereo"):
        L += ["## Own stereo matcher on the left/right images (tools/stereo_groove_study.py --real)", "",
              "Under the largest accepted crack component; the surface is the plate around the crack (`--plane local`).", "",
              "| view | plane | chip: measured / below median / p90 mm | own matcher (merged): measured / reads groove / verdict / p90 mm | file |",
              "|---|---|---|---|---|"]
        for name, s in an["stereo"].items():
            doc = _load(sdir / s["json"]) if s.get("exit") == 0 else None
            real = (doc or {}).get("real") or {}
            acc = sorted([m for m in real.get("masks", []) if "(accepted)" in m["mask"]], key=lambda m: -m["pixels"])
            if not acc:
                L.append(f"| {name} | {real.get('plane', {}).get('mode', '-')} | " + (f"exit {s.get('exit')}" if doc is None
                         else "no accepted crack component") + f" | | `{s['json']}` |")
                continue
            m = acc[0]
            c, g = m["chip"], m["merged"]
            L.append(f"| {name} | {real.get('plane', {}).get('mode', '-')} | {c['measured_fraction']} / {c['below_median_mm']} / "
                     f"{c['below_p90_mm']} | {g['measured_fraction']} / {g['reads_groove_fraction']} / {g['verdict']} / "
                     f"{g['below_p90_mm']} | `{s['json']}` |")
        L += ["", "Read `below_p90_mm` under the accepted crack component (chip) and the `merged` verdict: several mm = the "
              "floor is seen; near 0 = the rim is matched (ACCURACY_2026-11-10.md §8).", ""]
    return "\n".join(L) + "\n"


# ---- CLI -----------------------------------------------------------------------------------------------------------

def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="depth_session", description=__doc__.split("\n\n")[0],
                                formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    add_common_args(p)
    sub = p.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run", help="the chained session (with the runner's --chain)")
    r.add_argument("--case", required=True)
    r.add_argument("--chain-dir", required=True)
    r.add_argument("--state-file", required=True)
    r.add_argument("--first", required=True, help="where to write the first segment (fold -> first view)")
    r.add_argument("--ready-file", default=None)
    r.add_argument("--plate-centre", type=float, nargs=2, default=list(DEFAULT_CENTRE), metavar=("X", "Y"))
    r.add_argument("--plate-yaw-deg", type=float, default=90.0,
                   help="the plate's long side (and the crack) in base_link: 90 = along y (left-right seen from the "
                        "robot; the crack along the stereo baseline), 0 = along x (across it). Only the shift direction "
                        "of the side views uses it before the plate is measured")
    r.add_argument("--views", type=lambda s: [x.strip() for x in s.split(",") if x.strip()],
                   default=list(VIEW_ORDER), help=f"comma list (default {','.join(VIEW_ORDER)})")
    r.add_argument("--hd-views", type=lambda s: [x.strip() for x in s.split(",") if x.strip()], default=["h20"])
    r.add_argument("--burst", type=int, default=BURST)
    r.add_argument("--bracket", type=lambda s: [float(x) for x in s.split(",") if x.strip()], default=[4.0, 8.0],
                   help="stereo exposure factors over auto (default 4,8)")
    r.add_argument("--no-stereo", action="store_true")
    r.add_argument("--no-recentre", action="store_true")
    r.add_argument("--sim", action="store_true", help="render crack_01 instead of the camera (with demo_move --simulate)")
    r.add_argument("--sim-plate", type=float, nargs=3, default=[0.255, 0.008, 90.0], metavar=("X", "Y", "YAW_DEG"),
                   help="--sim: where the plate really lies (the plan assumes --plate-centre)")
    rp = sub.add_parser("report", help="after the run: depth benchmark + stereo study + REPORT.md (nothing moves)")
    rp.add_argument("--case", required=True)
    rp.add_argument("--no-stereo-study", action="store_true")
    pl = sub.add_parser("plan", help="check the views are reachable (nothing moves)")
    pl.add_argument("--plate-centre", type=float, nargs=2, default=list(DEFAULT_CENTRE), metavar=("X", "Y"))
    pl.add_argument("--plate-yaw-deg", type=float, default=90.0)
    pl.add_argument("--views", type=lambda s: [x.strip() for x in s.split(",") if x.strip()], default=list(VIEW_ORDER))
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        cfg = load_config(path=args.config, root=args.root)
    except ConfigError as exc:
        print(f"depth_session: {exc}", file=sys.stderr)
        return EXIT_USAGE
    log = setup_logging("depth_session", cfg, verbose=args.verbose, quiet=args.quiet)
    import signal
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(EXIT_RUNTIME))   # killed by the script: still write the record
    if args.cmd == "run":
        if args.burst < 3:
            log.error("--burst must be at least 3")
            return EXIT_USAGE
        return Session(cfg, args, log).main()
    if args.cmd == "report":
        return cmd_report(cfg, args, log)
    ik = ArmIK()
    yaw = math.radians(args.plate_yaw_deg)
    across = np.array([math.cos(yaw + math.pi / 2), math.sin(yaw + math.pi / 2)])
    try:
        plan = plan_views(ik, np.array(args.plate_centre), view_offsets(args.views, across))
    except IKError as exc:
        print(f"REFUSED: {exc}")
        return EXIT_PRECONDITION
    for v in plan:
        clr = check_motion_clearance(ik, np.vstack([v["q"], v["q"]]) if v["leg"] is None else v["leg"][1])
        print(f"{v['name']}: camera {np.round(v['camera_m'], 3).tolist()} q {np.round(v['q'], 3).tolist()} "
              f"min gripper z {clr['min_gripper_z_m']:.3f} m" + ("" if v["leg"] is None else f", leg {v['leg'][0][-1]:.1f} s"))
    return EXIT_OK


if __name__ == "__main__":
    raise SystemExit(main())
