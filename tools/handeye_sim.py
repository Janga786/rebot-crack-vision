"""tools/handeye_sim.py — the offline proof of the hand-eye kit: SYNTHETIC data, no arm, no camera.

  run          (default) for several random seeds: hide a camera-to-gripper transform (the CAD mount moved by a few
               mm and a few degrees, never the value the solver could start from), put the board on the table a
               little off its planned place, render what the D405 would see at every pose of
               config/calibration/handeye_poses.json (FK + the hidden transform + the real intrinsics and distortion;
               blur, sensor noise, a lighting gradient), let the arm rest where gravity would leave it and add joint
               reading noise, write each session in exactly the format the capture writes, and run the solver and
               the validation as tomorrow's CLI will. Prints, per scenario and method, the mean / max translation
               and rotation error against the hidden truth. Every number it prints is synthetic.
  session      one such session on disk (data/handeye/<name>/), to try the CLI by hand:
               ./env.sh python -m crackvision.handeye solve --session <name>
  spec         the description of a synthetic camera for `handeye_capture run --sim` (the end-to-end demo)
  replay-state publish a batch trajectory's arm state in REAL time as demo_move.py --state-file would, the measured
               pose sagging below the reference like the real arm (no motor, no bus): the arm of the demo.
  score        a solved synthetic session against the hidden transform of its camera spec.

  ./env.sh python tools/handeye_sim.py                       # the multi-seed table (3 min 24 s on the workstation)
  ./env.sh python tools/handeye_sim.py run --seeds 3 --scenarios nominal
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import os
import shutil
import sys
import time
from pathlib import Path

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from crackvision import gravity_model as gmod
from crackvision import handeye as he
from crackvision import kinematics
from crackvision import handeye_capture as hc
from crackvision.recording import CaptureFrame

ROOT = he.ROOT
SIM_ROOT = ROOT / "data" / "handeye" / "sim"

# what each scenario adds to the ideal case; joint offsets are constant errors of the arm's zero the URDF does not
# know (rad, j1..j6), i.e. the encoders read (true angle + offset)
SCENARIOS = {
    "ideal": {"joint_noise_rad": 0.0, "joint_offset_rad": [0.0] * 6, "note": "image noise only"},
    "nominal": {"joint_noise_rad": 0.001, "joint_offset_rad": [0.0] * 6, "note": "1 mrad joint reading noise"},
    "joint_offsets": {"joint_noise_rad": 0.001, "joint_offset_rad": [0.002, 0.004, -0.003, 0.003, -0.002, 0.003],
                      "note": "1 mrad noise + constant joint zero offsets of 2-4 mrad the model does not know"},
    "print_scale": {"joint_noise_rad": 0.001, "joint_offset_rad": [0.0] * 6, "print_scale": 0.995,
                    "note": "1 mrad noise + the page printed at 99.5 %, check square NOT measured"},
}


def _load_tool(name: str):
    spec = importlib.util.spec_from_file_location(name, ROOT / "tools" / f"{name}.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules.setdefault(name, mod)
    spec.loader.exec_module(mod)
    return sys.modules[name]


def perturbed(T: np.ndarray, rng: np.random.Generator, trans_m: float, rot_deg: float) -> np.ndarray:
    """T moved by a translation of up to trans_m per axis and a rotation of 0.5..1 x rot_deg about a random axis."""
    axis = rng.normal(size=3)
    axis /= np.linalg.norm(axis)
    R = Rotation.from_rotvec(axis * math.radians(rot_deg) * rng.uniform(0.5, 1.0)).as_matrix()
    return he.make_T(T[:3, :3] @ R, T[:3, 3] + rng.uniform(-trans_m, trans_m, 3))


def load_world(poses_path: Path = he.DEFAULT_POSES) -> dict:
    doc = json.loads(Path(poses_path).read_text())
    board_path = ROOT / doc["board"]["file"] if not Path(doc["board"]["file"]).is_absolute() else Path(doc["board"]["file"])
    board = he.load_board(board_path)
    layout = yaml.safe_load(board_path.read_text())["page"]
    ug = gmod.UrdfGravity()
    extra = gmod.extra_bodies(gmod.load_model())
    kp = np.array([gmod.KP[k] for k in gmod.ARM])
    scale = np.array([gmod.RUNNER_SCALE[k] for k in gmod.ARM])

    def sag(q: np.ndarray) -> np.ndarray:
        q = np.asarray(q, dtype=float)[None]
        return ((ug.hold_torques(q, extra) - ug.hold_torques(q) * scale) / kp)[0]

    return {"doc": doc, "board": board, "layout": layout, "page": he.render_page(board, layout),
            "intr": doc["camera"]["color_intrinsics"], "T_bb": np.array(doc["placement"]["T_base_link_board"]),
            "X_cad": he.cad_T_gripper_optical(prior_end_effector(doc)), "sag": sag}


def prior_end_effector(doc: dict) -> Path:
    """The camera prior the hidden mount is placed around: the end-effector the pose list was chosen with (2026-11-12:
    the fitted file; the real camera is near it, not near CAD). `X_cad` keeps its old name: it is this prior."""
    f = Path((doc["camera"].get("end_effector") or {}).get("file") or kinematics.DEFAULT_END_EFFECTOR)
    return f if f.is_absolute() else ROOT / f


def truth_for_seed(world: dict, seed: int, *, trans_mm: float = 6.0, rot_deg: float = 4.0) -> dict:
    """The hidden camera mount and the board's real place for one seed."""
    rng = np.random.default_rng(seed)
    X = perturbed(world["X_cad"], rng, trans_mm / 1000.0, rot_deg)
    yaw = math.radians(rng.uniform(-5.0, 5.0))
    Rz = np.array([[math.cos(yaw), -math.sin(yaw), 0.0], [math.sin(yaw), math.cos(yaw), 0.0], [0.0, 0.0, 1.0]])
    w, h = world["board"].size_m
    c = he.apply_T(world["T_bb"], np.array([[w / 2, h / 2, 0.0]]))[0] + np.append(rng.uniform(-0.015, 0.015, 2), 0.0)
    R = Rz @ world["T_bb"][:3, :3]
    return {"X": X, "T_bb": he.make_T(R, c - R @ np.array([w / 2, h / 2, 0.0]))}


def write_session(world: dict, sdir: Path, seed: int, scenario: dict, *, sag_factor: float = 1.4, frames_per_view: int = 3,
                  supersample: int = 2, roles: tuple[str, ...] = ("solve", "validation")) -> dict:
    """A synthetic session in the capture's own format (handeye_capture.write_view). Returns the truth."""
    if sdir.exists():
        shutil.rmtree(sdir)
    truth = truth_for_seed(world, seed)
    rng = np.random.default_rng(1000 + seed)
    board, intr = world["board"], world["intr"]
    printed = board.scaled(float(scenario.get("print_scale", 1.0)))
    offset = np.array(scenario["joint_offset_rad"], dtype=float)
    info = {"color_intrinsics": intr, "depth_scale_m_per_unit": 1e-4, "aligned_to": "color",
            "device": {"serial": "synthetic", "name": "tools/handeye_sim.py", "usb_type": "3.2", "firmware": "sim"}}
    t_ns = time.time_ns()
    for p in world["doc"]["poses"]:
        if p["role"] not in roles:
            continue
        q_plan = np.array(p["q_rad"])
        q_true = q_plan.copy()
        q_true[1:4] -= sag_factor * world["sag"](q_plan)[1:4]          # where the arm really comes to rest
        T_cb = he.inv_T(he.fk_gripper(q_true) @ truth["X"]) @ truth["T_bb"]
        grey, depth = he.render_board_view(world["page"], world["layout"], printed, intr, T_cb, supersample=supersample)
        frames = []
        for k in range(frames_per_view):
            rgb = he.degrade_image(grey, rng)
            f = CaptureFrame(frame_index=k, color_rgb=rgb, depth_u16=depth, color_timestamp=k / 30.0,
                             color_timestamp_domain="system_time", depth_timestamp=k / 30.0,
                             depth_timestamp_domain="system_time", color_frame_number=k, depth_frame_number=k,
                             host_monotonic_ns=time.monotonic_ns(), extra={"synthetic": True})
            frames.append((f, t_ns + k * 33_000_000))
        # the encoders' reading of that resting pose: a constant offset the model does not know + noise per pose
        q_read = q_true + offset + rng.normal(0.0, scenario["joint_noise_rad"], 6)
        states = [{"schema": hc.STATE_SCHEMA, "script_version": "handeye_sim", "simulated": True,
                   "wall_time_ns": t_ns + k * 50_000_000, "mode": "path", "segment_kind": "trajectory",
                   "positions_rad": [round(float(v), 6) for v in q_read + rng.normal(0.0, 5e-5, 6)],
                   "ref_rad": [round(float(v), 6) for v in q_plan], "velocity_rad_s": [0.0] * 6} for k in range(4)]
        hc.write_view(sdir, p["role"], {"pose_id": p["id"], "q_rad": p["q_rad"]}, frames, states, info, board,
                      extra={"synthetic": True, "session": sdir.name})
        t_ns += 5_000_000_000
    hc.update_session(sdir, board={"file": board.path, "sha256": board.sha256, "description": board.describe()},
                      camera=info, synthetic={"seed": seed, "scenario": scenario, "sag_factor": sag_factor})
    return truth


def errors(X: np.ndarray, truth: np.ndarray) -> tuple[float, float]:
    d_m, d_rad = he.transform_difference(X, truth)
    return d_m * 1000.0, math.degrees(d_rad)


def run_seed(world: dict, seed: int, name: str, scenario: dict, keep: bool = False) -> dict:
    """One synthetic session through the library path of `handeye solve` and `handeye validate`."""
    sdir = SIM_ROOT / f"{name}_seed{seed:02d}"
    truth = write_session(world, sdir, seed, scenario)
    board = world["board"]
    views = he.load_session(sdir, board, "solve")
    res = he.solve_views(views, board, he.SolveOptions())
    out = {"seed": seed, "n_used": len(res["inliers"]), "final": res["final"], "chosen": res["chosen_method"],
           "methods": {}, "refine_helped": bool(res["refinement"].get("helped"))}
    for m in he.METHODS:
        e = res["methods"][m]
        out["methods"][m] = None if "X" not in e else errors(e["X"], truth["X"])
    out["closed_form"] = errors(res["X_closed_form"], truth["X"])
    out["final_error"] = errors(res["X"], truth["X"])
    for how, c in res["refinement"].get("candidates", {}).items():
        if "X" in c and how != "closed_form":
            out[f"refined_{how}"] = errors(c["X"], truth["X"])
            out[f"cv_{how}"] = c["heldout_corner_rms_mm"]
    out["cv_closed_form"] = res["refinement"]["candidates"]["closed_form"]["heldout_corner_rms_mm"]
    out["refinement_chosen"] = res["refinement"]["chosen"]
    out["cad_error"] = errors(world["X_cad"], truth["X"])
    out["board_spread_mm"] = res["board"]["corner_spread_mm"]
    out["reprojection_rms_px"] = float(np.mean([v.pose.rms_px for v in views if v.pose is not None]))
    out["cross_method"] = {k: v for k, v in he.cross_method(res["methods"]).items() if k != "pairs"}
    val = he.load_session(sdir, board, "validation")
    new = he.validation_numbers(val, board, res["X"], res["board"]["T_base_board"])
    cad = he.validation_numbers(val, board, world["X_cad"], None)
    # the real lifting error of the validation views: board corners through FK(recorded angles) + the solved
    # transform against where the corners truly are in base_link (only a simulation knows this)
    true_pts = he.apply_T(truth["T_bb"], board.scaled(float(scenario.get("print_scale", 1.0))).corners_m())
    lift = [float(np.linalg.norm(he.apply_T(v.T_base_gripper @ res["X"] @ v.Hc, board.corners_m()) - true_pts, axis=1).max())
            * 1000 for v in val]
    out["validation"] = {"spread_mean_mm": new["corner_spread_mm"]["mean"], "spread_max_mm": new["corner_spread_mm"]["max"],
                         "cad_spread_max_mm": cad["corner_spread_mm"]["max"],
                         "vs_solve_position_rms_mm": new["vs_solve_board"]["position_mm"]["rms"],
                         "vs_solve_rotation_max_deg": new["vs_solve_board"]["rotation_deg"]["max"],
                         "true_lifting_error_max_mm": max(lift)}
    if not keep:
        shutil.rmtree(sdir, ignore_errors=True)
    return out


def summarise(rows: list[dict]) -> dict:
    def ms(key, sub=None):
        v = [r[key] if sub is None else r[key][sub] for r in rows if (r.get(key) is not None)]
        a = np.array(v, dtype=float)
        return None if a.size == 0 else {"mean": a.mean(axis=0).round(3).tolist(), "max": a.max(axis=0).round(3).tolist()}
    methods = {}
    for m in he.METHODS:
        a = np.array([r["methods"][m] for r in rows if r["methods"][m] is not None], dtype=float)
        methods[m] = None if a.size == 0 else {"mean_mm": round(float(a[:, 0].mean()), 3), "max_mm": round(float(a[:, 0].max()), 3),
                                               "mean_deg": round(float(a[:, 1].mean()), 4), "max_deg": round(float(a[:, 1].max()), 4),
                                               "n": int(len(a))}
    return {"seeds": [r["seed"] for r in rows], "methods": methods, "closed_form": ms("closed_form"),
            "refined_consistency": ms("refined_consistency"), "refined_reprojection": ms("refined_reprojection"),
            "final": ms("final_error"), "cad": ms("cad_error"),
            "heldout_rms_mm": {h: round(float(np.mean([r[f"cv_{h}"] for r in rows if f"cv_{h}" in r])), 3)
                               for h in he.ESTIMATORS},
            "refinement_chosen": {h: int(sum(r["refinement_chosen"] == h for r in rows)) for h in he.ESTIMATORS},
            "refine_helped_in": int(sum(r["refine_helped"] for r in rows)),
            "final_choices": sorted({r["final"] for r in rows}),
            "views_used": [min(r["n_used"] for r in rows), max(r["n_used"] for r in rows)],
            "reprojection_rms_px_mean": round(float(np.mean([r["reprojection_rms_px"] for r in rows])), 3),
            "board_spread_max_mm": ms("board_spread_mm", "max"),
            "cross_method_max_mm": ms("cross_method", "max_translation_mm"),
            "cross_method_max_deg": ms("cross_method", "max_rotation_deg"),
            "validation": {k: ms("validation", k) for k in rows[0]["validation"]}}


def print_summary(name: str, sc: dict, s: dict) -> None:
    print(f"\n== SYNTHETIC, scenario '{name}' ({sc['note']}), seeds {s['seeds']}: error against the hidden transform")
    print("   method        translation mm (mean / max)   rotation deg (mean / max)")
    for m in he.METHODS:
        e = s["methods"][m]
        print(f"   {m:<13}" + ("failed" if e is None else f" {e['mean_mm']:8.2f} / {e['max_mm']:<8.2f}        "
                                f"{e['mean_deg']:8.3f} / {e['max_deg']:<8.3f}"))
    for label, key in (("closed form chosen", "closed_form"), ("+ consistency ref.", "refined_consistency"),
                       ("+ reprojection ref.", "refined_reprojection"), ("FINAL (as the CLI)", "final"),
                       ("prior (pose list)", "cad")):
        e = s[key]
        if e is not None:
            print(f"   {label:<19} {e['mean'][0]:6.2f} / {e['max'][0]:<8.2f}        {e['mean'][1]:8.3f} / {e['max'][1]:<8.3f}")
    v = s["validation"]
    print(f"   held-out corner rms (cross-validation, mean over seeds): {s['heldout_rms_mm']} mm; the CLI used: "
          f"{s['refinement_chosen']}")
    print(f"   final = {s['final_choices']}; views used "
          f"{s['views_used']}; reprojection {s['reprojection_rms_px_mean']} px; methods agree to (max over seeds) "
          f"{s['cross_method_max_mm']['max']} mm / {s['cross_method_max_deg']['max']} deg")
    print(f"   validation (4 held-out poses): corner spread max {v['spread_max_mm']['mean']:.2f} mm mean over seeds, "
          f"{v['spread_max_mm']['max']:.2f} mm worst seed (prior transform: {v['cad_spread_max_mm']['mean']:.1f} / "
          f"{v['cad_spread_max_mm']['max']:.1f} mm); true lifting error of those views max {v['true_lifting_error_max_mm']['max']:.2f} mm")


def cmd_run(args: argparse.Namespace) -> int:
    world = load_world(args.poses)
    report = {"schema": "crackvision.handeye_sim/1", "synthetic": True, "created_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
              "poses_file_sha256": he.sha256_file(args.poses), "truth": f"the pose list's camera prior ({prior_end_effector(world['doc']).name}) moved by up to 6 mm per axis and 2-4 deg; "
              "board moved by up to 15 mm and 5 deg; the arm rests 1.4 x the predicted sag below each planned pose",
              "image": "blur sigma 0.8 px, noise sigma 2.5 grey levels, lighting gradient 25 %, 3 frames per view",
              "scenarios": {}}
    for name in args.scenarios:
        sc = SCENARIOS[name]
        rows = [run_seed(world, seed, name, sc) for seed in range(args.first_seed, args.first_seed + args.seeds)]
        s = summarise(rows)
        report["scenarios"][name] = {"scenario": sc, "summary": s, "rows": rows}
        print_summary(name, sc, s)
    out = args.out or SIM_ROOT / "handeye_sim_report.json"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(json.dumps(he._jsonable(report), indent=1) + "\n")
    print(f"\n(synthetic) report -> {out}")
    return 0


def cmd_session(args: argparse.Namespace) -> int:
    world = load_world(args.poses)
    sdir = ROOT / "data" / "handeye" / args.name
    truth = write_session(world, sdir, args.seed, SCENARIOS[args.scenario])
    (sdir / "TRUTH_synthetic.json").write_text(json.dumps(
        {"synthetic": True, "T_gripper_link_camera_color_optical_frame": truth["X"].tolist(),
         "T_base_link_board": truth["T_bb"].tolist(), "seed": args.seed, "scenario": SCENARIOS[args.scenario]}, indent=1) + "\n")
    print(f"synthetic session -> {sdir} (hidden truth in TRUTH_synthetic.json)\n"
          f"  ./env.sh python -m crackvision.handeye solve --session {args.name}\n"
          f"  ./env.sh python -m crackvision.handeye validate --session {args.name}")
    return 0


def cmd_spec(args: argparse.Namespace) -> int:
    world = load_world(args.poses)
    truth = truth_for_seed(world, args.seed)
    spec = {"synthetic": True, "seed": args.seed,
            "T_gripper_link_camera_color_optical_frame": truth["X"].tolist(), "T_base_link_board": truth["T_bb"].tolist(),
            "color_intrinsics": world["intr"], "supersample": 2}
    args.out.parent.mkdir(parents=True, exist_ok=True)
    marker = args.out.with_name(args.out.name + ".dropped")
    marker.unlink(missing_ok=True)
    if args.drop_after_frames is not None:
        spec["drop"] = {"after_frames": args.drop_after_frames, "down_s": args.drop_down_s, "marker": str(marker)}
    args.out.write_text(json.dumps(spec, indent=1) + "\n")
    print(f"synthetic camera spec -> {args.out}")
    return 0


def cmd_score(args: argparse.Namespace) -> int:
    """A solved synthetic session against the hidden transform of its camera spec (the demo's last line)."""
    spec = json.loads(args.spec.read_text())
    rep = json.loads((ROOT / "data" / "handeye" / args.session / "handeye_report.json").read_text())
    X = np.array(rep["result"]["T_gripper_link_camera_color_optical_frame"]["matrix"])
    truth = np.array(spec["T_gripper_link_camera_color_optical_frame"])
    e_mm, e_deg = errors(X, truth)
    c_mm, c_deg = errors(he.cad_T_gripper_optical(prior_end_effector(json.loads(Path(args.poses).read_text()))), truth)
    print(f"SYNTHETIC check: the solved transform is {e_mm:.2f} mm / {e_deg:.3f} deg from the hidden one "
          f"(the prior it was hidden around is {c_mm:.2f} mm / {c_deg:.3f} deg from it)")
    return 0 if e_mm <= args.max_mm and e_deg <= args.max_deg else 1


def replay_state(trajectory: Path, state_file: Path, *, slow: float = 1.0, lead_s: float = 1.0, sag_factor: float = 1.4,
                 approach_s: float | None = None, noise_rad: float = 2e-4, settle_tau_s: float = 0.25,
                 seed: int = 0, sag=None) -> None:
    """Play a trajectory file's arm state in real time, as the runner would publish it: the reference follows the
    file (min-jerk approach from the fold, the points, min-jerk return), the measured pose lags it with a first-order
    settle and rests sag_factor x the predicted gravity sag below it. Writes rebot.arm_state/1 about 20 times a
    second; never touches a bus or a motor."""
    pts = json.loads(Path(trajectory).read_text())["points"]
    t = np.array([p["t_s"] for p in pts]) * slow
    q = np.array([p["positions"] for p in pts])
    fold = np.zeros(6)
    caps = np.array([0.6, 0.6, 0.6, 1.2, 1.2, 1.2])
    auto = lambda a, b: max(2.0, float((1.875 * np.abs(b - a) / (0.9 * caps)).max())) * slow
    Ta = approach_s if approach_s is not None else auto(fold, q[0])
    Tr = approach_s if approach_s is not None else auto(q[-1], fold)
    sag = sag or load_world()["sag"]
    rng = np.random.default_rng(seed)
    mj = lambda u: 10 * u**3 - 15 * u**4 + 6 * u**5

    def ref_at(tau: float) -> tuple[str, str | None, np.ndarray]:
        if tau < 0:
            return "wait_go", None, fold
        if tau < Ta:
            return "path", "approach", fold + (q[0] - fold) * mj(tau / Ta)
        if tau < Ta + t[-1]:
            return "path", "trajectory", np.array([np.interp(tau - Ta, t, q[:, j]) for j in range(6)])
        if tau < Ta + t[-1] + Tr:
            return "path", "return", q[-1] + (fold - q[-1]) * mj((tau - Ta - t[-1]) / Tr)
        return "final_hold", None, fold

    t0 = time.monotonic() + lead_s
    meas, prev, prev_t = fold.copy(), fold.copy(), time.monotonic()
    while True:
        now = time.monotonic()
        tau = now - t0
        mode, kind, ref = ref_at(tau)
        target = ref.copy()
        if np.abs(ref).max() > 1e-6:
            target[1:4] -= sag_factor * sag(ref)[1:4]
        a = 1.0 - math.exp(-(now - prev_t) / settle_tau_s)
        meas = meas + a * (target - meas)
        pos = meas + rng.normal(0.0, noise_rad, 6)
        vel = (meas - prev) / max(now - prev_t, 1e-3)
        prev, prev_t = meas.copy(), now
        doc = {"schema": hc.STATE_SCHEMA, "script_version": "handeye_sim replay-state", "wall_time_ns": time.time_ns(),
               "simulated": True, "t_s": round(max(tau, 0.0), 3), "mode": mode, "seg": 0, "segment_kind": kind,
               "joint_names": [f"joint{i}" for i in range(1, 7)], "positions_rad": [round(float(x), 6) for x in pos],
               "ref_rad": [round(float(x), 6) for x in ref], "velocity_rad_s": [round(float(x), 5) for x in vel],
               "gripper_rad": 0.0}
        tmp = Path(state_file).with_name(Path(state_file).name + ".tmp")
        tmp.write_text(json.dumps(doc))
        os.replace(tmp, state_file)
        if tau > Ta + t[-1] + Tr + 1.0:
            return
        time.sleep(0.05)


def cmd_replay_state(args: argparse.Namespace) -> int:
    replay_state(args.trajectory, args.state, slow=args.slow, lead_s=args.lead_s, sag_factor=args.sag_factor,
                 approach_s=args.approach_s)
    return 0


def build_parser() -> argparse.ArgumentParser:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0], formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog=__doc__)
    sub = ap.add_subparsers(dest="cmd")
    r = sub.add_parser("run", help="the multi-seed recovery table (synthetic)")
    r.add_argument("--seeds", type=int, default=6)
    r.add_argument("--first-seed", type=int, default=1)
    r.add_argument("--scenarios", nargs="+", default=["ideal", "nominal", "joint_offsets", "print_scale"], choices=sorted(SCENARIOS))
    r.add_argument("--out", type=Path, default=None)
    s = sub.add_parser("session", help="write one synthetic session to data/handeye/<name>/")
    s.add_argument("--name", default="sim_demo")
    s.add_argument("--seed", type=int, default=1)
    s.add_argument("--scenario", default="nominal", choices=sorted(SCENARIOS))
    c = sub.add_parser("spec", help="a synthetic camera spec for handeye_capture run --sim")
    c.add_argument("--out", type=Path, required=True)
    c.add_argument("--seed", type=int, default=1)
    c.add_argument("--drop-after-frames", type=int, default=None, help="simulate the cable falling out once")
    c.add_argument("--drop-down-s", type=float, default=6.0)
    p = sub.add_parser("replay-state", help="publish a trajectory's arm state in real time (no motor)")
    p.add_argument("trajectory", type=Path)
    p.add_argument("state", type=Path)
    p.add_argument("--slow", type=float, default=1.0)
    p.add_argument("--lead-s", type=float, default=1.0)
    p.add_argument("--approach-s", type=float, default=None)
    p.add_argument("--sag-factor", type=float, default=1.4, help="x the predicted gravity sag (measured 2026-10-30: 1.4)")
    k = sub.add_parser("score", help="a solved synthetic session against its hidden transform")
    k.add_argument("--session", required=True)
    k.add_argument("--spec", type=Path, required=True)
    k.add_argument("--max-mm", type=float, default=3.0)
    k.add_argument("--max-deg", type=float, default=0.5)
    for sp in (r, s, c, k):
        sp.add_argument("--poses", type=Path, default=he.DEFAULT_POSES)
    return ap


def main(argv: list[str] | None = None) -> int:
    argv = list(sys.argv[1:] if argv is None else argv)
    if not argv or argv[0].startswith("-") and argv[0] not in ("-h", "--help"):
        argv = ["run"] + argv
    args = build_parser().parse_args(argv)
    return {"run": cmd_run, "session": cmd_session, "spec": cmd_spec, "replay-state": cmd_replay_state,
            "score": cmd_score}[args.cmd](args)


if __name__ == "__main__":
    raise SystemExit(main())
