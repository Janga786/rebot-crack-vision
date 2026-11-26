"""tools/make_handeye_poses.py — the arm poses of the hand-eye calibration, and the runner trajectories that visit them.

  generate   search the joint space for poses whose wrist camera sees the ChArUco board lying on the table, keep the
             ones that pass every planning check, pick a diverse set (rotations about three axes, a range of
             distances) plus held-out validation poses, and write config/calibration/handeye_poses.json with every
             check value and margin per pose.
  plan       build crackvision.joint_trajectory/1 files from that list: batches of stops (a dwell at each, joint-space
             min-jerk transits, ordered to keep the travel short) into data/handeye/plan/ (git-ignored, regenerated),
             check every sample of every file, and (--rehearse) play each one through
             ~/rebot_setup/run-trajectory.sh --rehearse at x1 and x2 (simulation, real guard config, no hardware).
  verify     recompute every check of the committed pose list from scratch and compare.

Checks, all with the existing code and unchanged limits (a pose or a move that fails any of them is not used):
  - joints 0.05 rad inside the URDF / arm_guard windows (the planners' margin);
  - FK agreement between crackvision.kinematics, arm_ik.ArmIK and gravity_model.UrdfGravity, and the pose is an
    ArmIK solution of its own camera target (IK/FK consistency);
  - gripper_link >= 13.5 cm above the table (the kit's own floor; arm_guard's is 7 cm since 2026-11-11), camera housing and mount >= 3 cm
    (arm_ik.check_motion_clearance, over the runner's approach from the fold and its return too), the guard's other
    keep-outs + 1 cm (tools/make_gravity_survey.Checker: link4/5/6 floors, the base column, the upper arm);
  - joint peak speeds <= 60 % of the runner's planned-speed caps (arm_ik.slow_to_fit);
  - |J2 gravity torque| <= 85 % of its 10 N.m cap, with the fitted gravity model (config/robot/gravity_model.yaml);
  - the steady-state J2 error the runner's stock feed-forward would leave if that model is right
    ((G_model - 0.6 G_urdf) / kp, docs/motion/GRAVITY_MODEL.md §6) <= --max-sag-mrad (default 30; the search sweep's
    62 mrad prediction measured 89), and the pose still clear when sagged by 1.5x that prediction.

  ./env.sh python tools/make_handeye_poses.py generate
  ./env.sh python tools/make_handeye_poses.py plan --rehearse
  ./env.sh python tools/make_handeye_poses.py plan --ids p03,p11 --out-dir data/handeye/he01/plan_r2 --rehearse --slows 2
  ./env.sh python tools/make_handeye_poses.py verify

Nothing here talks to hardware: the only thing it ever runs is run-trajectory.sh --rehearse.
"""

from __future__ import annotations

import argparse
import datetime as dt
import importlib.util
import json
import time
import math
import os
import re
import subprocess
import sys
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from crackvision import gravity_model as gmod
from crackvision import handeye as he
from crackvision import kinematics
from crackvision.arm_ik import (BODY_FLOOR_Z_M, GRIPPER_FLOOR_Z_M, RUNNER_SPEED_CAP_RAD_S, ArmIK, IKError, body_boxes,
                                check_motion_clearance, peak_speed_fraction, slow_to_fit, trajectory_doc)
from crackvision.crack_trace import camera_frames

ROOT = he.ROOT
POSES_SCHEMA = "crackvision.handeye_poses/1"
PLAN_SCHEMA = "crackvision.handeye_plan/1"
OUT_POSES = he.DEFAULT_POSES
PLAN_DIR = ROOT / "data" / "handeye" / "plan"
RUNNER = Path(os.environ.get("REBOT_RUNNER", str(Path.home() / "rebot_setup")))

SPEED_FRACTION = 0.6                 # of the runner's planned-speed caps (what the crack traces use)
LIMIT_MARGIN = 0.05                  # rad inside the URDF / guard joint windows (the planners' margin)
GRIPPER_Z_MIN = 0.135                # the kit's own design floor (fixed when the guard floor went 0.12 -> 0.04 on
                                     # 2026-11-11: the committed poses were chosen against it and pass with margin)
BODY_Z_MIN = BODY_FLOOR_Z_M          # 0.03 m: camera housing / mount above the table
KEEPOUT_MARGIN = 0.01                # on the guard's other keep-outs, as tools/make_gravity_survey.py
J2_TORQUE_FRACTION = 0.85            # of the 10 N.m feed-forward cap
SAG_HARD_MRAD = 50.0                 # the brief's bound on the predicted J2 error; --max-sag-mrad may only be lower
SAG_CLEARANCE_FACTOR = 1.5           # a pose must stay clear when sagged by this x the prediction
DWELL_S = 4.0                        # rest at each stop (x1): settle + burst + save, with room for a retry
DT = 0.05
TRANSIT_MIN_S = 1.5
FOLD = np.zeros(6)
_CORNERS = np.array([[sx, sy, sz] for sx in (-.5, .5) for sy in (-.5, .5) for sz in (-.5, .5)])


def _load_tool(name: str):
    spec = importlib.util.spec_from_file_location(name, ROOT / "tools" / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules.setdefault(name, mod)
    spec.loader.exec_module(mod)
    return mod


survey = _load_tool("make_gravity_survey")      # Checker (guard keep-outs), min_jerk, guard_limits: reused, not copied


def _utc() -> str:
    return dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def newest_recording() -> Path | None:
    recs = sorted(p for p in (ROOT / "data" / "recordings").glob("*/session.json"))
    for p in reversed(recs):
        try:
            ci = json.loads(p.read_text())["color_intrinsics"]
        except (OSError, ValueError, KeyError):
            continue
        if int(ci.get("width", 0)) == 848 and int(ci.get("height", 0)) == 480:
            return p
    return None


def board_pose_on_table(board: he.Board, centre_xy: tuple[float, float], board_z: float, yaw_deg: float = 0.0) -> np.ndarray:
    """T_base_link_board for the page lying face up: the board's centre at centre_xy, its printed top edge toward
    the robot and the text strip away from it (yaw 0): board +x = base +y, board +y = base +x, board +z down."""
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    Rz = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
    R = Rz @ np.column_stack([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
    w, h = board.size_m
    return he.make_T(R, np.array([centre_xy[0], centre_xy[1], board_z]) - R @ np.array([w / 2, h / 2, 0.0]))


def use_end_effector(path: Path) -> Path:
    """Select `path` for every end-effector consumer in this process (arm_ik.body_boxes and the planners read
    kinematics.end_effector_path(), i.e. $CRACKVISION_END_EFFECTOR). A pose list is generated and verified with ONE
    end-effector file; mixing two would check the camera with one and the collision boxes with the other."""
    path = Path(path).resolve()
    if not path.is_file():
        raise IKError(f"end-effector file {path} does not exist")
    os.environ[kinematics.END_EFFECTOR_ENV] = str(path)
    return path


def ee_rel(path: Path) -> str:
    path = Path(path).resolve()
    return path.relative_to(ROOT).as_posix() if path.is_relative_to(ROOT) else str(path)


class Scene:
    """Everything a pose is checked against, vectorised over many poses (the scalar reference implementations,
    survey.Checker and arm_ik.check_motion_clearance, are run on the final list and files as well)."""

    def __init__(self, board: he.Board, intr: dict, T_base_board: np.ndarray, *, board_z: float = 0.0,
                 riser_gripper_clearance_m: float = 0.075, model_path: Path = gmod.DEFAULT_MODEL,
                 max_sag_mrad: float = 30.0, ee_path: Path | None = None) -> None:
        self.board, self.intr, self.T_bb, self.board_z = board, intr, np.asarray(T_base_board, float), float(board_z)
        # the end-effector the poses are chosen / checked with (camera pose + collision boxes); one per process, see
        # use_end_effector(). Default: the file the pose list names, else the CAD prior (the behaviour before 2026-11-12)
        self.ee_path = Path(ee_path) if ee_path is not None else kinematics.DEFAULT_END_EFFECTOR
        use_end_effector(self.ee_path)
        self.ik = ArmIK()
        self.ik_gripper = ArmIK(tool="gripper_link")
        self.chain = kinematics.load_chain()
        self.ee = kinematics.load_end_effector(self.ee_path)
        self.T_cl, self.T_opt = camera_frames(self.ee)
        self.ug = gmod.UrdfGravity()
        self.model_doc = gmod.load_model(model_path, urdf=self.ug.path)
        self.model_path = Path(model_path)
        self.extra = gmod.extra_bodies(self.model_doc)
        self.kp = np.array([gmod.KP[k] for k in gmod.ARM])
        self.cap = np.array([gmod.FF_CAP[k] for k in gmod.ARM])
        self.scale = np.array([gmod.RUNNER_SCALE[k] for k in gmod.ARM])
        self.lo_guard, self.hi_guard, self.keepout = survey.guard_limits()
        self.lo = np.maximum(self.ik.lo, self.lo_guard + LIMIT_MARGIN)          # ArmIK.lo = URDF + 0.05
        self.hi = np.minimum(self.ik.hi, self.hi_guard - LIMIT_MARGIN)
        self.boxes = body_boxes(self.ik, self.ee)
        self.checker = survey.Checker(self.ik, self.ug)
        if max_sag_mrad > SAG_HARD_MRAD:
            raise IKError(f"--max-sag-mrad {max_sag_mrad} is above the {SAG_HARD_MRAD:g} mrad bound")
        self.max_sag = max_sag_mrad / 1000.0
        # a riser under the board is an obstacle the guard does not know: the camera boxes keep their 3 cm above its
        # top, and gripper_link keeps riser_gripper_clearance_m above it (never less than the usual 13.5 cm)
        self.body_floor = BODY_Z_MIN + self.board_z
        self.gripper_floor = max(GRIPPER_Z_MIN, self.board_z + riser_gripper_clearance_m) if self.board_z > 0 \
            else GRIPPER_Z_MIN
        w, h = board.size_m
        self.centre = he.apply_T(self.T_bb, np.array([[w / 2, h / 2, 0.0]]))[0]
        self.outline = he.apply_T(self.T_bb, board.outline_m())
        self.corners = he.apply_T(self.T_bb, board.corners_m())
        self.normal = -self.T_bb[:3, 2]                                          # the printed face looks along it

    # -- vectorised evaluation ---------------------------------------------------------------------------------
    def evaluate(self, Q: np.ndarray, view: bool = True) -> dict:
        Q = np.atleast_2d(np.asarray(Q, dtype=float))
        fr = self.ug.fk(Q)
        Rg, tg = fr.R["gripper_link"], fr.t["gripper_link"]
        ev: dict = {"gripper_z": tg[:, 2].copy()}
        zmin, which = np.full(len(Q), np.inf), np.zeros(len(Q), dtype=int)
        for k, (_name, T, size) in enumerate(self.boxes):
            pts = (_CORNERS * size) @ T[:3, :3].T + T[:3, 3]
            z = (np.einsum("nj,kj->nk", Rg[:, 2, :], pts) + tg[:, 2:3]).min(axis=1)
            upd = z < zmin
            zmin[upd], which[upd] = z[upd], k
        ev["body_z"], ev["body_box"] = zmin, which
        floor_margin = np.full(len(Q), np.inf)
        for fl in self.keepout.get("floor", []):
            if fl["link"] != "gripper_link":
                ev[f"{fl['link']}_z"] = fr.t[fl["link"]][:, 2]
                floor_margin = np.minimum(floor_margin, fr.t[fl["link"]][:, 2] - fl["z_min"])
        ev["link_floor_margin"] = floor_margin                       # over link4/5/6, against the guard's own floors
        cyl, seg = self.keepout.get("base_cylinder"), self.keepout.get("segment")
        cyl_margin = np.full(len(Q), np.inf)
        if cyl:
            for ln in cyl["links"]:
                p = fr.t[ln]
                cyl_margin = np.minimum(cyl_margin, np.maximum(np.hypot(p[:, 0], p[:, 1]) - cyl["radius"],
                                                               p[:, 2] - cyl["z_max"]))
        ev["base_column_margin"] = cyl_margin
        seg_d = np.full(len(Q), np.inf)
        if seg:
            a, b = fr.t[seg["from_link"]], fr.t[seg["to_link"]]
            ab = b - a
            for ln in seg["links"]:
                p = fr.t[ln]
                u = np.clip(np.einsum("ni,ni->n", p - a, ab) / np.maximum(np.einsum("ni,ni->n", ab, ab), 1e-12), 0, 1)
                seg_d = np.minimum(seg_d, np.linalg.norm(p - (a + u[:, None] * ab), axis=1))
            ev["upper_arm_margin"] = seg_d - seg["min_distance"]
        else:
            ev["upper_arm_margin"] = seg_d
        g_model = self.ug.hold_torques(Q, self.extra, fr)
        g_today = self.ug.hold_torques(Q, (), fr) * self.scale
        ev["g_model"], ev["g_today"] = g_model, g_today
        ev["sag"] = (g_model - g_today) / self.kp                     # commanded minus reached angle at a hold, rad
        if view:
            Rc = Rg @ self.T_opt[:3, :3]
            tc = tg + np.einsum("nij,j->ni", Rg, self.T_opt[:3, 3])
            ev["R_cam"], ev["t_cam"] = Rc, tc
            v = self.centre[None] - tc
            ev["distance"] = np.linalg.norm(v, axis=1)
            ev["tilt_deg"] = np.degrees(np.arccos(np.clip(-(Rc[:, :, 2] @ self.normal), -1, 1)))
            ev["aim_deg"] = np.degrees(np.arccos(np.clip(np.einsum("ni,ni->n", Rc[:, :, 2], v) / ev["distance"], -1, 1)))
            W, H = int(self.intr["width"]), int(self.intr["height"])
            margin = np.full(len(Q), np.inf)
            for p in self.outline:
                pc = np.einsum("nji,nj->ni", Rc, p[None] - tc)
                uv = he.project_points(self.intr, np.where(pc[:, 2:3] > 0.02, pc, np.array([0.0, 0.0, 1.0])))
                m = np.minimum.reduce([uv[:, 0], W - 1 - uv[:, 0], uv[:, 1], H - 1 - uv[:, 1]])
                margin = np.minimum(margin, np.where(pc[:, 2] > 0.02, m, -1e6))
            ev["outline_margin_px"] = margin
            n_in = np.zeros(len(Q), dtype=int)
            for p in self.corners:
                pc = np.einsum("nji,nj->ni", Rc, p[None] - tc)
                uv = he.project_points(self.intr, np.where(pc[:, 2:3] > 0.02, pc, np.array([0.0, 0.0, 1.0])))
                n_in += ((pc[:, 2] > 0.02) & (uv[:, 0] > 8) & (uv[:, 0] < W - 9) & (uv[:, 1] > 8) & (uv[:, 1] < H - 9))
            ev["corners_in_image"] = n_in
            pc = np.einsum("nji,nj->ni", Rc, self.centre[None] - tc)
            ev["centre_px"] = he.project_points(self.intr, np.where(pc[:, 2:3] > 0.02, pc, np.array([0.0, 0.0, 1.0])))
        return ev

    def prefilter(self, Q: np.ndarray, d_range: tuple[float, float], max_tilt_deg: float, max_aim_deg: float = 25.0
                  ) -> np.ndarray:
        """Cheap first cut over many samples: the camera is at a usable distance from the board, roughly facing it,
        and the gripper is above its floor."""
        fr = self.ug.fk(Q)
        Rg, tg = fr.R["gripper_link"], fr.t["gripper_link"]
        axis = Rg @ self.T_opt[:3, 2]
        tc = tg + Rg @ self.T_opt[:3, 3]
        v = self.centre[None] - tc
        d = np.linalg.norm(v, axis=1)
        return ((tg[:, 2] >= self.gripper_floor) & (d >= d_range[0]) & (d <= d_range[1])
                & (-(axis @ self.normal) >= math.cos(math.radians(max_tilt_deg)))
                & (np.einsum("ni,ni->n", axis, v) / d >= math.cos(math.radians(max_aim_deg))))

    def clear(self, ev: dict) -> np.ndarray:
        """Table, riser and guard keep-outs (planner margins) for already-evaluated poses."""
        return ((ev["gripper_z"] >= self.gripper_floor - 1e-9) & (ev["body_z"] >= self.body_floor - 1e-9)
                & (ev["link_floor_margin"] >= KEEPOUT_MARGIN + self.board_z) & (ev["base_column_margin"] >= KEEPOUT_MARGIN)
                & (ev["upper_arm_margin"] >= KEEPOUT_MARGIN))

    def gravity_ok(self, ev: dict) -> np.ndarray:
        return ((np.abs(ev["g_model"][:, 1]) <= J2_TORQUE_FRACTION * self.cap[1])
                & (np.abs(ev["sag"][:, 1]) <= self.max_sag + 1e-12)
                & (np.abs(ev["sag"][:, 2:4]).max(axis=1) <= SAG_HARD_MRAD / 1000.0))

    def sagged(self, Q: np.ndarray, ev: dict) -> np.ndarray:
        Qs = np.atleast_2d(Q).copy()
        Qs[:, 1:4] -= SAG_CLEARANCE_FACTOR * ev["sag"][:, 1:4]
        return Qs

    def path_ok(self, Q: np.ndarray) -> tuple[bool, str]:
        """Every sample of a move: clear, inside the joint windows (no margin: the fold sits on a limit), J2 torque
        and predicted sag inside their bounds, and still clear when sagged."""
        Q = np.atleast_2d(Q)
        moving = np.abs(Q).max(axis=1) > 1e-9                         # the fold itself is where every run rests
        if ((Q < self.lo_guard - 1e-9) | (Q > self.hi_guard + 1e-9)).any():
            return False, "joint window"
        ev = self.evaluate(Q, view=False)
        if not self.clear(ev)[moving].all():
            k = int(np.nonzero(~self.clear(ev) & moving)[0][0])
            return False, (f"clearance at sample {k}: gripper z {ev['gripper_z'][k]:.3f}, body z {ev['body_z'][k]:.3f}, "
                           f"link floors {ev['link_floor_margin'][k]:+.3f}, column {ev['base_column_margin'][k]:+.3f}, "
                           f"upper arm {ev['upper_arm_margin'][k]:+.3f}")
        if not self.gravity_ok(ev).all():
            k = int(np.nonzero(~self.gravity_ok(ev))[0][0])
            return False, (f"gravity at sample {k}: J2 {ev['g_model'][k, 1]:+.2f} Nm, predicted sag "
                           f"{np.round(ev['sag'][k, 1:4] * 1000, 1).tolist()} mrad")
        evs = self.evaluate(self.sagged(Q, ev), view=False)
        if not self.clear(evs)[moving].all():
            return False, "clearance when sagged by 1.5x the prediction"
        return True, ""

    # -- scalar records ----------------------------------------------------------------------------------------
    def camera_target(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        T = self.ik.fk_frame(q, self.T_opt)
        return T[:3, 3], T[:3, 2]

    def fk_agreement(self, q: np.ndarray) -> float:
        a = self.chain.fk([float(v) for v in q])
        b = self.ik_gripper.fk(q)
        fr = self.ug.fk(np.asarray(q, float)[None])
        c = he.make_T(fr.R["gripper_link"][0], fr.t["gripper_link"][0])
        return float(max(np.abs(a - b).max(), np.abs(a - c).max()))

    def ik_consistency(self, q: np.ndarray) -> dict:
        """The pose as an ArmIK solution of its own camera target (camera_link at its position, +X along the
        optical axis): started from a pose 0.05 rad away, the solver must come back to the same camera pose."""
        p, axis = self.camera_target(q)
        start = np.clip(np.asarray(q, float) + 0.05 * np.array([1, -1, 1, -1, 1, -1.0]), self.ik.lo, self.ik.hi)
        r = self.ik.solve(p, start, axis, T_tip=self.T_cl)
        p2, axis2 = self.camera_target(r.q)
        return {"ok": bool(r.ok), "position_error_mm": round(float(np.linalg.norm(p2 - p)) * 1000, 4),
                "pointing_error_deg": round(math.degrees(math.acos(max(-1.0, min(1.0, float(axis2 @ axis))))), 4),
                "joint_difference_rad": round(float(np.abs(r.q - np.asarray(q)).max()), 4)}

    def approach_duration(self, q: np.ndarray) -> float:
        """demo_move.py TrajPath.auto: the runner's own min-jerk between the fold and a point (x1)."""
        return max(2.0, float((1.875 * np.abs(q - FOLD) / (0.9 * RUNNER_SPEED_CAP_RAD_S)).max()))

    def approach_path(self, q: np.ndarray, n: int = 80) -> np.ndarray:
        u = np.linspace(0.0, 1.0, n)
        return FOLD + (np.asarray(q, float) - FOLD) * (10 * u**3 - 15 * u**4 + 6 * u**5)[:, None]

    def fold_connectable(self, q: np.ndarray) -> bool:
        return self.path_ok(self.approach_path(q))[0]


# ---- candidate search and selection --------------------------------------------------------------------------------

def sample_candidates(sc: Scene, rng: np.random.Generator, n_samples: int, *, max_j1: float, max_j5: float,
                      max_j6: float, d_range: tuple[float, float], max_tilt_deg: float, min_corners: int,
                      chunk: int = 500_000) -> tuple[np.ndarray, dict, dict]:
    """Random joint vectors inside the planners' joint box; those whose camera sees the board and that pass every
    pose check. The first chunk covers the whole box; the rest is drawn from the bounding box of what the first
    one found (+0.15 rad), where the yield is far higher. Returns (Q, their evaluation, counts per filter)."""
    lo, hi = sc.lo.copy(), sc.hi.copy()
    lo[0], hi[0] = max(lo[0], -max_j1), min(hi[0], max_j1)
    lo[4], hi[4] = max(lo[4], -max_j5), min(hi[4], max_j5)
    lo[5], hi[5] = max(lo[5], -max_j6), min(hi[5], max_j6)
    box_lo, box_hi = lo.copy(), hi.copy()
    keep, counts = [], {"sampled": 0, "sees_board": 0, "clear": 0, "gravity": 0, "sagged_clear": 0}
    n_chunks = max(2, n_samples // chunk)
    for c in range(n_chunks):
        Q = rng.uniform(box_lo, box_hi, (chunk, 6))
        counts["sampled"] += len(Q)
        Q = Q[sc.prefilter(Q, d_range, max_tilt_deg)]
        ev = sc.evaluate(Q)
        m = ev["corners_in_image"] >= min_corners
        counts["sees_board"] += int(m.sum())
        m &= sc.clear(ev)
        counts["clear"] += int(m.sum())
        m &= sc.gravity_ok(ev)
        counts["gravity"] += int(m.sum())
        Q = Q[m]
        if len(Q):
            ok = sc.clear(sc.evaluate(sc.sagged(Q, sc.evaluate(Q, view=False)), view=False))
            counts["sagged_clear"] += int(ok.sum())
            keep.append(Q[ok])
        if c == 0:
            found = np.vstack(keep) if keep else np.zeros((0, 6))
            if len(found) >= 20:
                box_lo = np.maximum(lo, found.min(axis=0) - 0.15)
                box_hi = np.minimum(hi, found.max(axis=0) + 0.15)
            counts["first_chunk_feasible"] = int(len(found))
            counts["sampling_box_rad"] = [np.round(box_lo, 2).tolist(), np.round(box_hi, 2).tolist()]
    Q = np.vstack(keep) if keep else np.zeros((0, 6))
    return Q, sc.evaluate(Q) if len(Q) else {}, counts


def pairwise_rot_deg(R: np.ndarray, R2: np.ndarray | None = None) -> np.ndarray:
    a = R.reshape(len(R), 9)
    b = a if R2 is None else R2.reshape(len(R2), 9)
    return np.degrees(np.arccos(np.clip((a @ b.T - 1.0) / 2.0, -1.0, 1.0)))


def feature_distance(ev_a: dict, ia: np.ndarray, ev_b: dict, ib: np.ndarray) -> np.ndarray:
    """How different two views are: rotation (per 30 deg), camera distance (per 3 cm), where the board's centre
    falls in the image (per 150 px)."""
    rot = pairwise_rot_deg(ev_a["R_cam"][ia], ev_b["R_cam"][ib]) / 30.0
    dd = (ev_a["distance"][ia][:, None] - ev_b["distance"][ib][None, :]) / 0.03
    px = np.linalg.norm(ev_a["centre_px"][ia][:, None, :] - ev_b["centre_px"][ib][None, :, :], axis=2) / 150.0
    return np.sqrt(rot ** 2 + dd ** 2 + px ** 2)


def farthest_point_selection(D: np.ndarray, n: int, seeds: list[int], cost: np.ndarray, *,
                             rot_deg: np.ndarray | None = None, max_rot_deg: float = 180.0) -> list[int]:
    """Greedy max-min selection on a distance matrix, starting from `seeds`; `cost` (same units) is subtracted, so
    a risky candidate is only taken when it adds that much more diversity. With rot_deg (pairwise rotation between
    candidates), no chosen pair is further apart than max_rot_deg: relative rotations near 180 deg are useless to
    AX = XB (the rotation axis flips sign with noise) and Tsai's method drops everything above 116 deg."""
    ok = np.ones(len(D), dtype=bool)
    chosen: list[int] = []
    dmin = np.full(len(D), np.inf)

    def take(k: int) -> None:
        nonlocal dmin, ok
        chosen.append(k)
        dmin = np.minimum(dmin, D[k])
        if rot_deg is not None:
            ok &= rot_deg[k] <= max_rot_deg

    for k in seeds:
        if k not in chosen and ok[k]:
            take(int(k))
    while len(chosen) < n:
        score = np.where(ok, dmin - cost, -np.inf)
        score[chosen] = -np.inf
        k = int(np.argmax(score))
        if not np.isfinite(score[k]):
            break
        take(k)
    return chosen


def rotation_spread(R: np.ndarray) -> dict:
    """How much the gripper turns over a pose set: rotation vectors about the mean orientation, in base_link axes
    (range and standard deviation per axis), their principal spreads, and the pairwise relative-rotation angles."""
    rots = Rotation.from_matrix(R)
    rel = (rots * rots.mean().inv()).as_rotvec()                      # R_i = exp(rel) R_mean: a rotation in base axes
    ang = pairwise_rot_deg(R)[np.triu_indices(len(R), 1)]
    lo, hi = (2 * math.degrees(math.asin(v / 2)) for v in he.TSAI_PAIR_NORM_RANGE)
    pca = np.degrees(np.sqrt(np.clip(np.linalg.eigvalsh(np.cov(rel.T)), 0, None)))[::-1]
    w, V = np.linalg.eigh(np.cov(rel.T))
    proj = np.degrees(rel @ V[:, ::-1])
    return {"about_base_xyz_range_deg": [round(float(v), 1) for v in np.degrees(np.ptp(rel, axis=0))],
            "about_base_xyz_std_deg": [round(float(v), 1) for v in np.degrees(rel.std(axis=0))],
            "principal_axes_range_deg": [round(float(v), 1) for v in np.ptp(proj, axis=0)],
            "principal_axes_std_deg": [round(float(v), 1) for v in pca],
            "pairwise_relative_rotation_deg": {"min": round(float(ang.min()), 1), "median": round(float(np.median(ang)), 1),
                                               "max": round(float(ang.max()), 1), "pairs": int(len(ang)),
                                               "pairs_in_tsai_window": int(((ang >= lo) & (ang <= hi)).sum())}}


def simulate_view(sc: Scene, q: np.ndarray, page: np.ndarray, layout: dict, seed: int) -> int:
    """ChArUco corners the detector finds in a rendered view from this pose (CAD camera mount, blur and noise)."""
    T_cb = he.inv_T(sc.ik.fk_frame(q, sc.T_opt)) @ sc.T_bb
    grey, _ = he.render_board_view(page, layout, sc.board, sc.intr, T_cb)
    return he.detect_board(he.degrade_image(grey, np.random.default_rng(seed)), sc.board).n


def pose_record(sc: Scene, pid: str, role: str, q: np.ndarray, page: np.ndarray, layout: dict, seed: int) -> dict:
    # computed from the angles exactly as stored (6 decimals), so `verify` reproduces every value (2026-11-12: a
    # margin of 0.30945 rad rounded differently from the unrounded and the stored q)
    q = np.round(np.asarray(q, dtype=float), 6)
    ev = sc.evaluate(q[None])
    evs = sc.evaluate(sc.sagged(q[None], ev), view=False)
    p_cam, axis = sc.camera_target(q)
    probs = sc.checker.problems(q)
    probs_sag = sc.checker.problems(sc.sagged(q[None], ev)[0], margin=0.0)
    try:
        clr = check_motion_clearance(sc.ik, np.vstack([q, q]), floor_z_m=sc.body_floor)
        clr_err = None
    except IKError as exc:
        clr, clr_err = None, str(exc)
    lim = np.minimum(q - sc.lo_guard, sc.hi_guard - q)
    appr = sc.approach_path(q)
    eva = sc.evaluate(appr, view=False)
    R = ev["R_cam"][0]
    g, sag = ev["g_model"][0], ev["sag"][0] * 1000
    checks = {
        "joint_limit_margin_rad": {"min": round(float(lim.min()), 4), "joint": f"j{int(lim.argmin()) + 1}",
                                   "required": LIMIT_MARGIN},
        "fk_agreement_max_abs": (lambda v: 0.0 if v < 1e-12 else float(f"{v:.1e}"))(sc.fk_agreement(q)),
        "ik_consistency": sc.ik_consistency(q),
        "gripper_link_z_m": {"value": round(float(ev["gripper_z"][0]), 4), "required": round(sc.gripper_floor, 4),
                             "guard_floor": GRIPPER_FLOOR_Z_M},
        "camera_body_z_m": {"value": round(float(ev["body_z"][0]), 4), "box": sc.boxes[int(ev["body_box"][0])][0],
                            "required": round(sc.body_floor, 4)},
        "guard_keepout_margins_m": {"link4_5_6_floors": round(float(ev["link_floor_margin"][0]), 4),
                                    "base_column": round(float(ev["base_column_margin"][0]), 4),
                                    "upper_arm": round(float(ev["upper_arm_margin"][0]), 4), "required": KEEPOUT_MARGIN},
        "survey_checker_problems": probs,
        "motion_clearance_fold_pose_fold": clr if clr is not None else {"error": clr_err},
        "approach_from_fold": {"duration_s_x1": round(sc.approach_duration(q), 2), "ok": bool(sc.fold_connectable(q)),
                               "min_gripper_z_m": round(float(eva["gripper_z"][1:].min()), 4),
                               "min_camera_body_z_m": round(float(eva["body_z"].min()), 4),
                               "max_abs_j2_torque_nm": round(float(np.abs(eva["g_model"][:, 1]).max()), 3),
                               "max_abs_predicted_j2_sag_mrad": round(float(np.abs(eva["sag"][:, 1]).max()) * 1000, 1)},
        "gravity_model_torque_nm": [round(float(v), 3) for v in g],
        "j2_torque": {"nm": round(float(g[1]), 3), "fraction_of_cap": round(abs(float(g[1])) / float(sc.cap[1]), 4),
                      "limit_fraction": J2_TORQUE_FRACTION},
        "runner_feed_forward_today_nm": [round(float(v), 3) for v in ev["g_today"][0]],
        "predicted_sag_mrad": {"j2": round(float(sag[1]), 1), "j3": round(float(sag[2]), 1), "j4": round(float(sag[3]), 1),
                               "j2_limit": round(sc.max_sag * 1000, 1), "hard_limit": SAG_HARD_MRAD},
        "sagged_1p5x": {"gripper_link_z_m": round(float(evs["gripper_z"][0]), 4),
                        "camera_body_z_m": round(float(evs["body_z"][0]), 4), "survey_checker_problems": probs_sag},
    }
    ok = (lim.min() >= LIMIT_MARGIN - 1e-9 and checks["fk_agreement_max_abs"] < 1e-9 and checks["ik_consistency"]["ok"]
          and checks["ik_consistency"]["position_error_mm"] <= 0.2 and checks["ik_consistency"]["pointing_error_deg"] <= 0.2
          and bool(sc.clear(ev)[0]) and bool(sc.gravity_ok(ev)[0]) and bool(sc.clear(evs)[0])
          and (sc.board_z > 0 or (not probs and not probs_sag)) and clr is not None
          and checks["approach_from_fold"]["ok"])
    return {
        "id": pid, "role": role, "q_rad": [round(float(v), 6) for v in q],
        "camera_position_m": [round(float(v), 4) for v in p_cam], "optical_axis_base": [round(float(v), 4) for v in axis],
        "image_x_axis_base": [round(float(v), 4) for v in R[:, 0]],
        "distance_to_board_centre_m": round(float(ev["distance"][0]), 4),
        "tilt_from_board_normal_deg": round(float(ev["tilt_deg"][0]), 1),
        "aim_offset_deg": round(float(ev["aim_deg"][0]), 1),
        "view": {"whole_board_in_view": bool(ev["outline_margin_px"][0] >= 0),
                 "outline_margin_px": round(float(ev["outline_margin_px"][0]), 1),
                 "corners_in_image": int(ev["corners_in_image"][0]),
                 "charuco_corners_detected_sim": int(simulate_view(sc, q, page, layout, seed)),
                 "board_centre_px": [round(float(v), 1) for v in ev["centre_px"][0]]},
        "checks": checks, "all_checks_pass": bool(ok)}


def generate(args: argparse.Namespace) -> dict:
    board = he.load_board(args.board)
    import yaml
    layout = yaml.safe_load(Path(board.path).read_text())["page"]
    page = he.render_page(board, layout)
    like = Path(args.like) if args.like else newest_recording()
    if like is None:
        raise IKError("no 848x480 D405 recording under data/recordings for the intrinsics: pass --like SESSION.json")
    like = like / "session.json" if like.is_dir() else like
    intr = json.loads(like.read_text())["color_intrinsics"]
    T_bb = board_pose_on_table(board, (args.board_x, args.board_y), args.board_z, args.board_yaw_deg)
    sc = Scene(board, intr, T_bb, board_z=args.board_z, max_sag_mrad=args.max_sag_mrad,
               riser_gripper_clearance_m=args.riser_gripper_clearance_m,
               ee_path=Path(args.end_effector) if args.end_effector else kinematics.end_effector_path())
    rng = np.random.default_rng(args.seed)
    Q, ev, counts = sample_candidates(sc, rng, args.samples, max_j1=args.max_j1, max_j5=args.max_j5, max_j6=args.max_j6,
                                      d_range=(args.d_min, args.d_max), max_tilt_deg=args.max_tilt_deg,
                                      min_corners=args.min_corners)
    if len(Q) < args.n + args.n_validation:
        raise IKError(f"only {len(Q)} feasible poses see the board (filters: {counts})")
    reach = {"camera_to_board_centre_m_any_view": [round(float(ev["distance"].min()), 4), round(float(ev["distance"].max()), 4)],
             "note": f"over {len(Q)} feasible poses with at least {args.min_corners} board corners in the image"}
    whole = ev["outline_margin_px"] >= args.whole_margin_px
    if whole.any():
        reach["camera_to_board_centre_m_whole_board"] = [round(float(ev["distance"][whole].min()), 4),
                                                         round(float(ev["distance"][whole].max()), 4)]
    counts["feasible"] = int(len(Q))
    counts["whole_board"] = int(whole.sum())
    # the pool the selection draws from: whole-board views (with a riser the camera can come closer than the
    # board's width allows, so there every feasible view counts), thinned to keep the pairwise matrices small
    need = 5 * (args.n + args.n_validation)
    pool = np.nonzero(whole)[0] if (args.board_z == 0 and whole.sum() >= need) else np.arange(len(Q))
    pool = rng.permutation(pool)[: args.pool]
    pool = np.array([i for i in pool if sc.fold_connectable(Q[i])], dtype=int)
    counts["pool_fold_connectable"] = int(len(pool))
    if len(pool) < args.n + args.n_validation:
        raise IKError(f"only {len(pool)} candidate poses can be reached from the fold (filters: {counts})")
    D = feature_distance(ev, pool, ev, pool)
    risk = np.abs(ev["sag"][pool, 1]) / sc.max_sag
    cost = 0.35 * risk + 0.25 * np.clip(1.0 - ev["outline_margin_px"][pool] / 40.0, 0.0, 1.0)
    start = int(np.argmin(ev["tilt_deg"][pool] / 30.0 + np.abs(ev["distance"][pool] - 0.28) / 0.04
                          + np.abs(ev["centre_px"][pool] - np.array([424.0, 240.0])).sum(axis=1) / 150.0))
    rot = pairwise_rot_deg(ev["R_cam"][pool])
    # second seed: the closest low-risk view, so the set spans the reachable range of distances
    near = np.where((rot[start] <= args.max_pair_rot_deg) & (risk <= 0.8), ev["distance"][pool], np.inf)
    solve_idx = farthest_point_selection(D, args.n, [start, int(np.argmin(near))], cost, rot_deg=rot,
                                         max_rot_deg=args.max_pair_rot_deg)
    if len(solve_idx) < args.n:
        raise IKError(f"only {len(solve_idx)} poses within {args.max_pair_rot_deg:g} deg of each other")
    spread = rotation_spread(np.array([sc.ik_gripper.fk(Q[pool[i]])[:3, :3] for i in solve_idx]))
    # validation: not a copy of a solve pose, not at the edge of the set either (moderate tilt, low sag)
    d_to_solve = D[:, solve_idx].min(axis=1)
    cand_v = np.nonzero((d_to_solve >= 0.45) & (ev["tilt_deg"][pool] <= 38.0) & (risk <= 0.9)
                        & (rot[:, solve_idx].max(axis=1) <= args.max_pair_rot_deg)
                        & (ev["outline_margin_px"][pool] >= (args.whole_margin_px if args.board_z == 0 else -1e9)))[0]
    cand_v = np.array([i for i in cand_v if i not in solve_idx], dtype=int)
    if len(cand_v) < args.n_validation:
        raise IKError(f"only {len(cand_v)} candidates for the {args.n_validation} validation poses")
    Dv = D[np.ix_(cand_v, cand_v)]
    v_start = int(np.argmin(np.abs(d_to_solve[cand_v] - np.median(d_to_solve[cand_v]))))
    val_idx = [int(cand_v[k]) for k in farthest_point_selection(Dv, args.n_validation, [v_start],
                                                                0.35 * risk[cand_v])]
    order = tour(sc, [Q[pool[i]] for i in solve_idx])
    poses = [pose_record(sc, f"p{k + 1:02d}", "solve", Q[pool[solve_idx[i]]], page, layout, 1000 + k)
             for k, i in enumerate(order)]
    order_v = tour(sc, [Q[pool[i]] for i in val_idx])
    poses += [pose_record(sc, f"v{k + 1:02d}", "validation", Q[pool[val_idx[i]]], page, layout, 2000 + k)
              for k, i in enumerate(order_v)]
    bad = [p["id"] for p in poses if not p["all_checks_pass"]]
    if bad:
        raise IKError(f"internal: selected poses fail their own checks: {bad}")
    solve = [p for p in poses if p["role"] == "solve"]
    ee_path = sc.ee_path
    doc = {
        "schema": POSES_SCHEMA, "created_utc": _utc(), "producer": "tools/make_handeye_poses.py generate",
        "args": {k: (str(v) if isinstance(v, Path) else v) for k, v in vars(args).items() if k not in ("cmd", "out")},
        "board": {"file": Path(board.path).relative_to(ROOT).as_posix() if Path(board.path).is_relative_to(ROOT)
                  else board.path, "sha256": board.sha256, "description": board.describe()},
        "placement": {
            "centre_m": [args.board_x, args.board_y, args.board_z], "board_z_m": args.board_z,
            "yaw_deg": args.board_yaw_deg, "T_base_link_board": np.round(T_bb, 6).tolist(),
            "how": ("the page flat on the table" + (f", on a flat riser {args.board_z * 1000:.0f} mm high" if args.board_z else "")
                    + f", the board's centre {args.board_x * 100:.0f} cm in front of the J1 axis (base_link x = "
                    f"{args.board_x}, y = {args.board_y}), the printed top edge toward the robot, the text strip away "
                    "from it, page edges square to the robot's forward direction; +-1.5 cm and +-5 deg are fine "
                    "(the solver finds the board's pose itself)")},
        "camera": {"color_intrinsics": intr, "intrinsics_from": like.relative_to(ROOT).as_posix()
                   if like.is_relative_to(ROOT) else str(like),
                   "end_effector": {"file": ee_rel(ee_path), "sha256": kinematics.file_sha256(ee_path),
                                    "wrist_camera_value_status": sc.ee.wrist_camera_value_status}},
        "models": {"urdf_sha256": sc.chain.urdf_sha256, "gravity_urdf_sha256": sc.ug.sha256,
                   "gravity_model": {"file": "config/robot/gravity_model.yaml", "sha256": gmod.file_sha256(sc.model_path),
                                     "extrapolated": bool(sc.model_doc.get("extrapolated", False))},
                   "arm_guard_toml_sha256": gmod.file_sha256(survey.GUARD_TOML)},
        "limits": {"joint_limit_margin_rad": LIMIT_MARGIN, "gripper_link_z_min_m": round(sc.gripper_floor, 4),
                   "camera_body_z_min_m": round(sc.body_floor, 4), "guard_keepout_margin_m": KEEPOUT_MARGIN,
                   "speed_fraction_of_runner_caps": SPEED_FRACTION, "runner_speed_caps_rad_s": RUNNER_SPEED_CAP_RAD_S.tolist(),
                   "j2_torque_cap_nm": float(sc.cap[1]), "j2_torque_limit_fraction": J2_TORQUE_FRACTION,
                   "predicted_j2_sag_limit_mrad": args.max_sag_mrad, "predicted_sag_hard_limit_mrad": SAG_HARD_MRAD,
                   "sag_clearance_factor": SAG_CLEARANCE_FACTOR, "dwell_s": DWELL_S,
                   "wrist_limits_rad": {"j1": args.max_j1, "j5": args.max_j5, "j6": args.max_j6},
                   "sag_formula": "(G_model - RUNNER_SCALE * G_urdf) / KP, crackvision.gravity_model constants"},
        "search": counts, "reachability": reach,
        "summary": summarise(sc, solve) | {"rotation_spread_gripper": spread,
                                           "n_solve": len(solve), "n_validation": len(poses) - len(solve)},
        "validation_summary": summarise(sc, [p for p in poses if p["role"] == "validation"]),
        "poses": poses,
    }
    return doc


def summarise(sc: Scene, poses: list[dict]) -> dict:
    c = [p["checks"] for p in poses]
    return {
        "distance_to_board_centre_m": [min(p["distance_to_board_centre_m"] for p in poses),
                                       max(p["distance_to_board_centre_m"] for p in poses)],
        "tilt_from_board_normal_deg": [min(p["tilt_from_board_normal_deg"] for p in poses),
                                       max(p["tilt_from_board_normal_deg"] for p in poses)],
        "whole_board_in_view": sum(p["view"]["whole_board_in_view"] for p in poses),
        "min_charuco_corners_detected_sim": min(p["view"]["charuco_corners_detected_sim"] for p in poses),
        "worst_abs_j2_torque_nm": max(abs(x["j2_torque"]["nm"]) for x in c),
        "worst_j2_torque_fraction_of_cap": max(x["j2_torque"]["fraction_of_cap"] for x in c),
        "worst_abs_predicted_j2_sag_mrad": max(abs(x["predicted_sag_mrad"]["j2"]) for x in c),
        "worst_abs_predicted_j3_sag_mrad": max(abs(x["predicted_sag_mrad"]["j3"]) for x in c),
        "worst_abs_predicted_j4_sag_mrad": max(abs(x["predicted_sag_mrad"]["j4"]) for x in c),
        "min_gripper_link_z_m": min(x["gripper_link_z_m"]["value"] for x in c),
        "min_camera_body_z_m": min(x["camera_body_z_m"]["value"] for x in c),
        "min_joint_limit_margin_rad": min(x["joint_limit_margin_rad"]["min"] for x in c),
        "joint_ranges_rad": [[round(min(p["q_rad"][j] for p in poses), 3), round(max(p["q_rad"][j] for p in poses), 3)]
                             for j in range(6)]}


# ---- ordering, batches, trajectories -------------------------------------------------------------------------------

def transit(qa: np.ndarray, qb: np.ndarray) -> tuple[np.ndarray, float]:
    """Joint-space min-jerk samples (DT apart) timed so every joint peaks at <= 60 % of its runner cap."""
    return survey.min_jerk(np.asarray(qa, float), np.asarray(qb, float), TRANSIT_MIN_S)


def tour(sc: Scene, qs: list[np.ndarray]) -> list[int]:
    """Visit order: start with the pose quickest to reach from the fold, then always the nearest pose (transit
    time) whose direct move is clear; if none is, the nearest anyway (the batch builder splits there)."""
    left = list(range(len(qs)))
    cur = min(left, key=lambda i: sc.approach_duration(qs[i]))
    out = [cur]
    left.remove(cur)
    while left:
        by_time = sorted(left, key=lambda i: transit(qs[cur], qs[i])[1])
        nxt = next((i for i in by_time if sc.path_ok(transit(qs[cur], qs[i])[0])[0]), by_time[0])
        out.append(nxt)
        left.remove(nxt)
        cur = nxt
    return out


def split_batches(sc: Scene, ids: list[str], qs: dict[str, np.ndarray], batch_size: int) -> list[list[str]]:
    """Consecutive ids, at most batch_size per run; a move that is not clear ends the batch (each pose can be
    reached from the fold by itself, so a batch of one always works)."""
    batches: list[list[str]] = []
    for pid in ids:
        if batches and len(batches[-1]) < batch_size and sc.path_ok(transit(qs[batches[-1][-1]], qs[pid])[0])[0]:
            batches[-1].append(pid)
        else:
            batches.append([pid])
    return batches


def build_batch(sc: Scene, ids: list[str], qs: dict[str, np.ndarray], dwell_s: float) -> tuple[np.ndarray, np.ndarray, list[dict]]:
    """[dwell at stop 0] -> min-jerk -> [dwell at stop 1] ... Returns (t, q, stops). The runner adds its own
    approach from the fold to the first stop and its return from the last."""
    n_hold = max(1, int(round(dwell_s / 0.5)))
    t, q, stops = [0.0], [qs[ids[0]]], []
    for k, pid in enumerate(ids):
        if k:
            leg, _T = transit(qs[ids[k - 1]], qs[pid])
            for row in leg[1:]:
                t.append(t[-1] + DT)
                q.append(row)
            q[-1] = qs[pid]
        t0 = t[-1]
        for _ in range(n_hold):
            t.append(t[-1] + dwell_s / n_hold)
            q.append(qs[pid])
        stops.append({"index": k, "pose_id": pid, "q_rad": [round(float(v), 6) for v in qs[pid]],
                      "t0_s": round(t0, 3), "t1_s": round(t[-1], 3)})
    return np.array(t), np.array(q), stops


def check_file(sc: Scene, t: np.ndarray, q: np.ndarray) -> dict:
    """Every check on a finished trajectory, as the runner will play it. Raises IKError on a failure."""
    t2, factor = slow_to_fit(t, q, SPEED_FRACTION)
    frac = peak_speed_fraction(t, q)
    if factor > 1.0 + 1e-9 or frac.max() > SPEED_FRACTION + 1e-6:
        raise IKError(f"peak joint speed {frac.max():.3f} of the cap > {SPEED_FRACTION} (slow_to_fit factor {factor:.3f})")
    clr = check_motion_clearance(sc.ik, q, floor_z_m=sc.body_floor)
    full = np.vstack([sc.approach_path(q[0]), q, sc.approach_path(q[-1])[::-1]])
    ok, why = sc.path_ok(full)
    if not ok:
        raise IKError(why)
    if sc.board_z == 0:
        for k, qq in enumerate(full):
            if np.abs(qq).max() > 1e-9:
                p = sc.checker.problems(qq, margin=0.0)
                if p:
                    raise IKError(f"sample {k}: {p}")
    inside = ((q >= sc.lo - 1e-9) & (q <= sc.hi + 1e-9)).all()
    if not inside:
        raise IKError("a trajectory point is closer than 0.05 rad to a joint limit")
    ev = sc.evaluate(full, view=False)
    moving = np.abs(full).max(axis=1) > 1e-9
    return {"duration_s": round(float(t[-1]), 2), "n_points": int(len(t)),
            "approach_s": round(sc.approach_duration(q[0]), 2), "return_s": round(sc.approach_duration(q[-1]), 2),
            "peak_speed_fraction_of_cap": [round(float(v), 3) for v in frac], "slow_to_fit_factor": round(factor, 4),
            "motion_clearance": clr, "min_gripper_z_m": round(float(ev["gripper_z"][moving].min()), 4),
            "min_camera_body_z_m": round(float(ev["body_z"].min()), 4),
            "min_guard_keepout_margin_m": round(float(np.minimum.reduce([ev["link_floor_margin"], ev["base_column_margin"],
                                                                        ev["upper_arm_margin"]])[moving].min()), 4),
            "max_abs_j2_torque_nm": round(float(np.abs(ev["g_model"][:, 1]).max()), 3),
            "max_abs_j2_torque_fraction_of_cap": round(float(np.abs(ev["g_model"][:, 1]).max() / sc.cap[1]), 4),
            "max_abs_predicted_j2_sag_mrad": round(float(np.abs(ev["sag"][:, 1]).max()) * 1000, 1),
            "max_abs_model_torque_nm_j3_j4": [round(float(np.abs(ev["g_model"][:, 2]).max()), 2),
                                              round(float(np.abs(ev["g_model"][:, 3]).max()), 2)]}


def scene_from_doc(doc: dict) -> Scene:
    board = he.load_board(ROOT / doc["board"]["file"] if not Path(doc["board"]["file"]).is_absolute() else doc["board"]["file"])
    if board.sha256 != doc["board"]["sha256"]:
        raise IKError(f"the board definition changed since the pose list was generated (sha256 {board.sha256[:12]}...)")
    pl = doc["placement"]
    eed = doc["camera"].get("end_effector") or {}
    ee_path = Path(eed.get("file") or kinematics.DEFAULT_END_EFFECTOR)
    ee_path = ee_path if ee_path.is_absolute() else ROOT / ee_path
    if not ee_path.is_file():
        raise IKError(f"the pose list was chosen with {ee_path}, which does not exist: the list needs `generate`")
    if eed.get("sha256") and kinematics.file_sha256(ee_path) != eed["sha256"]:
        raise IKError(f"{ee_rel(ee_path)} changed since the pose list was generated (sha256 "
                      f"{kinematics.file_sha256(ee_path)[:12]}... != {eed['sha256'][:12]}...): the list needs `generate`")
    return Scene(board, doc["camera"]["color_intrinsics"], np.array(pl["T_base_link_board"]), board_z=pl["board_z_m"],
                 max_sag_mrad=doc["limits"]["predicted_j2_sag_limit_mrad"],
                 riser_gripper_clearance_m=doc["args"].get("riser_gripper_clearance_m", 0.075), ee_path=ee_path)


def rehearse(traj: Path, slow: float) -> dict:
    """~/rebot_setup/run-trajectory.sh --rehearse FILE slow: the whole run in simulation against the real guard
    config. This function can only ever pass --rehearse. The caller's DEMO_EXTRA goes through (the wrapper hands
    it to demo_move.py), so a run that will use a gains override is rehearsed with it; a --state-file in it is
    dropped (a rehearsal must not publish a pose a waiting capture could read)."""
    exe = RUNNER / "run-trajectory.sh"
    cmd = [str(exe), "--rehearse", str(Path(traj).resolve()), f"{slow:g}"]
    assert cmd[1] == "--rehearse"
    words = os.environ.get("DEMO_EXTRA", "").split()
    extra = " ".join(w for k, w in enumerate(words) if w != "--state-file" and not w.startswith("--state-file=")
                     and not (k and words[k - 1] == "--state-file"))
    env = {k: v for k, v in os.environ.items() if k not in ("DEMO_EXTRA", "PYTHONPATH")} | {"DEMO_EXTRA": extra}
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=900, env=env)
    except (OSError, subprocess.TimeoutExpired) as exc:
        return {"slow": slow, "demo_extra": extra, "ok": False, "error": str(exc)}
    out = r.stdout + r.stderr
    outcome = re.search(r"^outcome: (\S+)", out, re.M)
    pre = re.search(r"arm_guard pre-flight OK: (\d+) command cycles.*keep-out margin >= (\d+) mm", out)
    err = re.search(r"max \|ref-pos\| per joint: (.*?); max gap", out)
    fault = bool(re.search(r"GUARD FAULT|REFUS|refus|ABORT:", out))
    ok = r.returncode == 0 and outcome is not None and outcome.group(1) == "completed" and pre is not None and not fault
    return {"slow": slow, "demo_extra": extra, "ok": bool(ok), "exit_code": r.returncode,
            "outcome": outcome.group(1) if outcome else None,
            "guard_preflight_ok": pre is not None, "guard_fault": fault,
            "command_cycles": int(pre.group(1)) if pre else None,
            "keepout_margin_mm": int(pre.group(2)) if pre else None,
            "sim_max_ref_minus_pos": err.group(1) if err else None,
            "tail": None if ok else out[-1500:]}


def plan(args: argparse.Namespace) -> dict:
    doc = json.loads(Path(args.poses).read_text())
    if doc.get("schema") != POSES_SCHEMA:
        raise IKError(f"{args.poses}: schema {doc.get('schema')!r} != {POSES_SCHEMA!r}")
    sc = scene_from_doc(doc)
    by_id = {p["id"]: p for p in doc["poses"]}
    if args.ids:
        ids = [s for s in args.ids.split(",") if s]
        unknown = [i for i in ids if i not in by_id]
        if unknown:
            raise IKError(f"unknown pose id(s) {unknown}")
    else:
        ids = [p["id"] for p in doc["poses"] if p["role"] == args.role]
    if not ids:
        raise IKError("no poses to plan")
    qs = {i: np.array(by_id[i]["q_rad"], dtype=float) for i in ids}
    order = [ids[k] for k in tour(sc, [qs[i] for i in ids])]
    batches = split_batches(sc, order, qs, args.batch_size)
    out_dir = Path(args.out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    prefix = args.prefix or ("validation" if all(by_id[i]["role"] == "validation" for i in ids) else "batch")
    olds = list(out_dir.glob(f"{prefix}_*.json"))
    if olds:        # kept, not deleted: the approach-direction screen reads how earlier poses were reached (2026-11-12)
        keep = out_dir / "played" / f"{time.strftime('%Y%m%dT%H%M%SZ', time.gmtime())}_{prefix}"
        keep.mkdir(parents=True, exist_ok=True)
        for old in olds:
            old.replace(keep / old.name)
    files = []
    for k, b in enumerate(batches):
        t, q, stops = build_batch(sc, b, qs, args.dwell_s)
        info = check_file(sc, t, q)
        name = f"{prefix}_{k + 1:02d}.json"
        traj = trajectory_doc(
            t, q, producer="tools/make_handeye_poses.py plan", purpose="test",
            notes=(f"hand-eye calibration, {prefix} {k + 1}/{len(batches)}: the wrist camera views the ChArUco board from "
                   f"{len(b)} pose(s) ({', '.join(b)}), resting {args.dwell_s:g} s at each while crackvision.handeye_capture "
                   "records the image and the measured joint angles; joint-space min-jerk moves at <= 60 % of the "
                   "runner caps"),
            extra={"handeye": {"schema": PLAN_SCHEMA, "prefix": prefix, "batch": k + 1, "n_batches": len(batches),
                               "dwell_s": args.dwell_s, "stops": stops, "checks": info,
                               "poses_file_sha256": he.sha256_file(args.poses)}})
        path = out_dir / name
        path.write_text(json.dumps(traj, indent=1) + "\n")
        files.append({"file": name, "path": str(path), "poses": b, "sha256": he.sha256_file(path)} | info)
    manifest = {"schema": PLAN_SCHEMA, "created_utc": _utc(), "poses_file": str(args.poses),
                "poses_file_sha256": he.sha256_file(args.poses), "prefix": prefix, "batch_size": args.batch_size,
                "dwell_s": args.dwell_s, "files": files, "rehearsed": False}
    if args.rehearse:
        for f in files:
            f["rehearsal"] = [rehearse(Path(f["path"]), s) for s in args.slows]
        manifest["rehearsed"] = True
        manifest["all_rehearsals_ok"] = all(r["ok"] for f in files for r in f["rehearsal"])
    (out_dir / f"{prefix}_manifest.json").write_text(json.dumps(manifest, indent=1) + "\n")
    return manifest


def verify(args: argparse.Namespace) -> list[str]:
    """Recompute every pose's record with the current code, URDF, guard config and gravity model; the differences."""
    doc = json.loads(Path(args.poses).read_text())
    sc = scene_from_doc(doc)
    import yaml
    layout = yaml.safe_load(Path(sc.board.path).read_text())["page"]
    page = he.render_page(sc.board, layout)
    problems = []
    for k, p in enumerate(doc["poses"]):
        seed = (1000 if p["role"] == "solve" else 2000) + int(p["id"][1:]) - 1
        new = pose_record(sc, p["id"], p["role"], np.array(p["q_rad"]), page, layout, seed)
        if not new["all_checks_pass"]:
            problems.append(f"{p['id']}: fails its checks now")
        if json.dumps(new, sort_keys=True) != json.dumps(p, sort_keys=True):
            diff = [key for key in new if json.dumps(new[key], sort_keys=True) != json.dumps(p.get(key), sort_keys=True)]
            problems.append(f"{p['id']}: record differs from the file in {diff}")
    return problems


GEOMETRY_KEYS = ("id", "role", "q_rad", "camera_position_m", "optical_axis_base", "image_x_axis_base",
                 "distance_to_board_centre_m", "tilt_from_board_normal_deg", "aim_offset_deg", "view")


def refresh(args) -> dict:
    """Recompute the stored check values of the SAME poses (q_rad, camera targets and views untouched) after the
    gravity model or the guard config changed. Refuses if a pose now fails a check or if anything geometric moved
    (that needs `generate`, not a refresh)."""
    doc = json.loads(Path(args.poses).read_text())
    sc = scene_from_doc(doc)
    import yaml
    layout = yaml.safe_load(Path(sc.board.path).read_text())["page"]
    page = he.render_page(sc.board, layout)
    new = []
    for p in doc["poses"]:
        seed = (1000 if p["role"] == "solve" else 2000) + int(p["id"][1:]) - 1
        rec = pose_record(sc, p["id"], p["role"], np.array(p["q_rad"]), page, layout, seed)
        if not rec["all_checks_pass"]:
            raise IKError(f"{p['id']} fails its checks now: the list needs `generate`, not a refresh")
        moved = [k for k in GEOMETRY_KEYS if json.dumps(rec[k], sort_keys=True) != json.dumps(p.get(k), sort_keys=True)]
        if moved:
            raise IKError(f"{p['id']}: {moved} changed (URDF, end-effector or board?): the list needs `generate`")
        new.append(rec)
    doc["poses"] = new
    solve = [p for p in new if p["role"] == "solve"]
    doc["summary"] = doc["summary"] | summarise(sc, solve)
    doc["validation_summary"] = summarise(sc, [p for p in new if p["role"] == "validation"])
    doc["models"]["gravity_model"] = {"file": "config/robot/gravity_model.yaml", "sha256": gmod.file_sha256(sc.model_path),
                                      "extrapolated": bool(sc.model_doc.get("extrapolated", False))}
    doc["models"]["arm_guard_toml_sha256"] = gmod.file_sha256(survey.GUARD_TOML)
    doc.setdefault("refreshed", []).append({"utc": _utc(), "what": "check values recomputed for the same poses",
                                            "why": getattr(args, "why", None)})
    return doc


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0], formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)
    g = sub.add_parser("generate", help="search, select and write the pose list")
    g.add_argument("--out", type=Path, default=OUT_POSES)
    g.add_argument("--board", type=Path, default=he.DEFAULT_BOARD)
    g.add_argument("--like", type=Path, default=None, help="a D405 recording (or its session.json) for the intrinsics")
    g.add_argument("--n", type=int, default=18, help="poses used in the solve (15-20)")
    g.add_argument("--n-validation", type=int, default=4, help="held-out poses (PLAN.md: at least 4)")
    g.add_argument("--board-x", type=float, default=0.30)
    g.add_argument("--board-y", type=float, default=0.0)
    g.add_argument("--board-z", type=float, default=0.0, help="height of the board's surface above the table (a riser)")
    g.add_argument("--board-yaw-deg", type=float, default=0.0)
    g.add_argument("--riser-gripper-clearance-m", type=float, default=0.075,
                   help="with --board-z: gripper_link stays this far above the riser's top")
    g.add_argument("--d-min", type=float, default=0.15, help="camera to board centre, m")
    g.add_argument("--d-max", type=float, default=0.35)
    g.add_argument("--max-tilt-deg", type=float, default=45.0, help="optical axis from the board's normal")
    g.add_argument("--min-corners", type=int, default=16, help="board corners that must fall inside the image")
    g.add_argument("--whole-margin-px", type=float, default=15.0, help="'whole board in view' = outline this far inside")
    g.add_argument("--max-sag-mrad", type=float, default=30.0, help="predicted J2 steady-state error bound (<= 50)")
    g.add_argument("--max-pair-rot-deg", type=float, default=110.0,
                   help="largest relative rotation between any two solve poses")
    g.add_argument("--max-j1", type=float, default=0.8, help="|J1| bound, rad")
    g.add_argument("--max-j5", type=float, default=0.9, help="|J5| bound, rad (camera cable)")
    g.add_argument("--max-j6", type=float, default=1.0, help="|J6| bound, rad (camera cable twist)")
    g.add_argument("--samples", type=int, default=6_000_000)
    g.add_argument("--pool", type=int, default=1500, help="candidates the diverse set is picked from")
    g.add_argument("--seed", type=int, default=20261113)   # 2026-11-12: re-chosen for the fitted camera (>= 30 deg about every axis)
    g.add_argument("--end-effector", type=Path, default=None,
                   help="end-effector file the camera pose and collision boxes come from (default: the file in force, "
                        "config/project.yaml calibration.end_effector or $CRACKVISION_END_EFFECTOR)")
    p = sub.add_parser("plan", help="trajectories from the pose list (+ rehearsals)")
    p.add_argument("--poses", type=Path, default=OUT_POSES)
    p.add_argument("--role", choices=("solve", "validation"), default="solve")
    p.add_argument("--ids", default=None, help="comma-separated pose ids (default: every pose of --role)")
    p.add_argument("--batch-size", type=int, default=5, help="stops per run (1 = one pose per run)")
    p.add_argument("--dwell-s", type=float, default=DWELL_S)
    p.add_argument("--out-dir", type=Path, default=PLAN_DIR)
    p.add_argument("--prefix", default=None, help="file name prefix (default batch / validation)")
    p.add_argument("--rehearse", action="store_true", help="run-trajectory.sh --rehearse on every file")
    p.add_argument("--slows", type=float, nargs="+", default=[1.0, 2.0])
    v = sub.add_parser("verify", help="recompute the pose list's checks")
    v.add_argument("--poses", type=Path, default=OUT_POSES)
    r = sub.add_parser("refresh", help="recompute the stored check values of the SAME poses (gravity model / guard "
                                       "config changed); refuses if a pose fails or any geometry moved")
    r.add_argument("--poses", type=Path, default=OUT_POSES)
    r.add_argument("--why", required=True)
    return ap


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        if args.cmd == "generate":
            doc = generate(args)
            args.out.parent.mkdir(parents=True, exist_ok=True)
            args.out.write_text(json.dumps(doc, indent=1) + "\n")
            s, r = doc["summary"], doc["summary"]["rotation_spread_gripper"]
            print(f"{s['n_solve']} solve + {s['n_validation']} validation poses -> {args.out}")
            print(f"  search: {doc['search']}")
            print(f"  reachable camera-to-board-centre distance: {doc['reachability']}")
            print(f"  distance {s['distance_to_board_centre_m']} m, tilt {s['tilt_from_board_normal_deg']} deg, whole board "
                  f"in view in {s['whole_board_in_view']}/{s['n_solve']}, fewest corners detected (sim) {s['min_charuco_corners_detected_sim']}")
            print(f"  gripper rotation spread about base x/y/z: range {r['about_base_xyz_range_deg']} deg (std "
                  f"{r['about_base_xyz_std_deg']}); principal axes range {r['principal_axes_range_deg']} deg; pairwise "
                  f"{r['pairwise_relative_rotation_deg']}")
            print(f"  worst |J2 torque| {s['worst_abs_j2_torque_nm']:.2f} Nm ({100 * s['worst_j2_torque_fraction_of_cap']:.0f} % of the cap), "
                  f"worst predicted J2 sag {s['worst_abs_predicted_j2_sag_mrad']:.1f} mrad (J3 {s['worst_abs_predicted_j3_sag_mrad']:.1f}, "
                  f"J4 {s['worst_abs_predicted_j4_sag_mrad']:.1f}); min gripper z {s['min_gripper_link_z_m']:.3f} m, min camera/mount z "
                  f"{s['min_camera_body_z_m']:.3f} m, min joint-limit margin {s['min_joint_limit_margin_rad']:.3f} rad")
            for p in doc["poses"]:
                print(f"  {p['id']} {p['role']:<10} d {p['distance_to_board_centre_m']:.3f} tilt {p['tilt_from_board_normal_deg']:4.1f} "
                      f"corners {p['view']['charuco_corners_detected_sim']:2d} J2 {p['checks']['j2_torque']['nm']:+.2f} Nm sag "
                      f"{p['checks']['predicted_sag_mrad']['j2']:+5.1f} mrad q {np.round(p['q_rad'], 2).tolist()}")
        elif args.cmd == "plan":
            m = plan(args)
            for f in m["files"]:
                line = (f"{f['file']}: {len(f['poses'])} stop(s) {f['poses']}, {f['duration_s']} s + approach {f['approach_s']} s + "
                        f"return {f['return_s']} s at x1; peak/cap {max(f['peak_speed_fraction_of_cap']):.2f}; min gripper z "
                        f"{f['min_gripper_z_m']:.3f} m, camera/mount {f['min_camera_body_z_m']:.3f} m; max |J2| "
                        f"{f['max_abs_j2_torque_nm']:.2f} Nm, predicted sag {f['max_abs_predicted_j2_sag_mrad']:.1f} mrad")
                print(line)
                for r in f.get("rehearsal", []):
                    print(f"    rehearsal x{r['slow']:g}" + (f" [{r['demo_extra']}]" if r.get("demo_extra") else "")
                          + f": {'outcome: ' + str(r['outcome']) if r.get('outcome') else r.get('error')}, "
                          f"guard pre-flight {'OK' if r.get('guard_preflight_ok') else 'NOT OK'}, keep-out margin >= "
                          f"{r.get('keepout_margin_mm')} mm" + ("" if r["ok"] else "  ** FAILED **\n" + str(r.get("tail"))))
            print(f"-> {args.out_dir} ({m['prefix']}_manifest.json)")
            if args.rehearse and not m["all_rehearsals_ok"]:
                print("REFUSED: a rehearsal failed; do not run these files", file=sys.stderr)
                return 1
        elif args.cmd == "refresh":
            doc = refresh(args)
            args.poses.write_text(json.dumps(doc, indent=1) + "\n")
            print(f"refreshed {len(doc['poses'])} pose records -> {args.poses}")
        else:
            problems = verify(args)
            for p in problems:
                print(p)
            print(f"verify: {'OK, every pose reproduces' if not problems else str(len(problems)) + ' problem(s)'}")
            return 1 if problems else 0
    except (IKError, he.HandEyeError, gmod.GravityModelError, OSError, KeyError) as exc:
        print(f"REFUSED: {exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
