"""tools/make_specimen_trace.py — prepare the trace dry run over the printed specimen: where to put the plate, the
trajectory, the J2 torque along it. Prepares only; nothing here moves the arm.

    ./env.sh python tools/make_specimen_trace.py                     # search placements, write the best, rehearse it
    ./env.sh python tools/make_specimen_trace.py --no-rehearse       # planning only
    ./env.sh python tools/make_specimen_trace.py --riser-mm 80       # the plate on an 80 mm riser (30 mm standoff)

The tool tip traces the specimen's true `main` centerline (crack.json, no camera involved: this run tests the arm
side) in the air above the plate, pointing into the surface, through the existing planner
(`crackvision.crack_trace.plan_trace`: tilt choice, hover, IK path following, speed caps, table clearance).

Standoff. `--standoff-mm` (default 30) is the minimum; the planner raises it until the tool tip (= gripper_link)
stays 15 mm above arm_guard's 0.12 m floor, so with the plate lying on the table the tip is about 120 mm above the
plate. `--riser-mm` raises the plate instead (the table plane stays z = 0 in base_link).

Placement. The plate's centre (x, y) on the table and its yaw are searched on a grid; every candidate is planned in
full, and its J2 gravity torque is evaluated with the fitted gravity model
(`gravity_model.UrdfGravity().hold_torques(..., extra_bodies(load_model()))`, the numbers demo_move.py
--gravity-model would feed forward) over the whole run: the runner's move from the fold, the trace, and the return.
The placement with the lowest peak |J2| is written, provided it stays under `--max-j2-fraction` (default 0.85) of
the 10 N m cap.

Outputs:
  data/specimen_trace/specimen_<name>_trace.json        the crackvision.joint_trajectory/1 file for run-trajectory.sh
  data/specimen_trace/specimen_<name>_trace_plan.json   the plan, the torque profile, every candidate tried
  (not data/crack_trace/: tools/make_gravity_survey.py and make_j4_tuning_trajectory.py take every trajectory in
  that folder as a "crack trajectory" when they choose their poses, and this dry run must not steer them)
  config/motion/specimen_trace.yaml                  the chosen placement and its numbers (tracked)
and, unless --no-rehearse, `~/rebot_setup/run-trajectory.sh --rehearse` (simulation, real guard config) at x1 and
x2, with the stock feed-forward and with `--gravity-model`. Rehearsals must not run while another rehearsal is
running (the runner's simulation shares its run files); `--rehearse-only` repeats just that step.
"""

from __future__ import annotations

import argparse
import json
import logging
import math
import os
import re
import subprocess
import sys
from pathlib import Path

import numpy as np

from crackvision import crack_trace, gravity_model as gmod
from crackvision import specimen as sp
from crackvision.arm_ik import ArmIK, IKError, trajectory_doc
from crackvision.config import ConfigError, add_common_args, load_config
from crackvision.logging_setup import EXIT_OK, EXIT_PRECONDITION, EXIT_RUNTIME, EXIT_USAGE

TOOL = "make_specimen_trace"


def out_folder(root: Path) -> Path:
    return Path(root) / "data" / "specimen_trace"
RUNNER = Path(os.environ.get("REBOT_RUNNER", str(Path.home() / "rebot_setup")))
J2 = 1


def plate_pose(spec: sp.Specimen, cx: float, cy: float, yaw_deg: float, z_top: float) -> tuple[np.ndarray, np.ndarray]:
    """(R, origin) of the plate frame in base_link: the plate's centre at (cx, cy), its top at z_top, +x at yaw."""
    a = math.radians(yaw_deg)
    R = np.array([[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0], [0.0, 0.0, 1.0]])
    centre = np.array([spec.length_mm / 2, spec.width_mm / 2, 0.0]) * 1e-3
    return R, np.array([cx, cy, z_top]) - R @ centre


def centerline_base(spec: sp.Specimen, line: str, R: np.ndarray, o: np.ndarray, spacing_mm: float) -> np.ndarray:
    xy, _, _ = spec.centerline(line).dense(spacing_mm)
    return o + np.column_stack([xy, np.zeros(len(xy))]) * 1e-3 @ R.T


def paths3d_doc(points: np.ndarray) -> dict:
    """The part of a crackvision.paths3d/1 document plan_trace reads: one main polyline, one segment, trace waypoints."""
    wps = [{"phase": "trace", "surface_point_m": p.tolist(), "normal_base": [0.0, 0.0, 1.0], "sigma_along_normal_m": 0.0}
           for p in points]
    return {"components": [{"component_id": 0, "polylines": [{"kind": "main", "segments": [{"waypoints": wps}]}]}]}


def whole_run(q: np.ndarray, n: int = 60) -> np.ndarray:
    """Joint poses of the whole run: fold -> first point, the trajectory, last point -> fold. The runner moves between
    the fold (all zeros) and the file on a joint-space min-jerk: the same path as a straight joint-space line."""
    u = np.linspace(0.0, 1.0, n)[:, None]
    return np.vstack([u * q[0], q, (1.0 - u) * q[-1]])


def j2_profile(ug: gmod.UrdfGravity, extra, q: np.ndarray) -> dict:
    cap = gmod.FF_CAP["j2"]
    tr = np.abs(ug.hold_torques(q, extra=extra)[:, J2])
    run = np.abs(ug.hold_torques(whole_run(q), extra=extra)[:, J2])
    return {"trace_peak_nm": round(float(tr.max()), 3), "trace_mean_nm": round(float(tr.mean()), 3),
            "whole_run_peak_nm": round(float(run.max()), 3),
            "fraction_of_cap": round(float(run.max() / cap), 4), "margin_nm": round(float(cap - run.max()), 3),
            "cap_nm": cap, "runner_refusal_at_nm": round(cap - gmod.FF_LIMIT_MARGIN, 3)}


def rehearse(traj: Path, slow: float, extra: str) -> dict:
    """~/rebot_setup/run-trajectory.sh --rehearse: the whole run in simulation against the real guard config.
    This function can only pass --rehearse."""
    cmd = [str(RUNNER / "run-trajectory.sh"), "--rehearse", str(Path(traj).resolve()), f"{slow:g}"]
    assert cmd[1] == "--rehearse"
    env = {k: v for k, v in os.environ.items() if k not in ("DEMO_EXTRA", "PYTHONPATH")} | {"DEMO_EXTRA": extra}
    try:
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=900, env=env)
    except (OSError, subprocess.TimeoutExpired) as exc:
        return {"slow": slow, "demo_extra": extra, "ok": False, "error": str(exc)}
    out = r.stdout + r.stderr
    outcome = re.search(r"^outcome: (\S+)", out, re.M)
    pre = re.search(r"arm_guard pre-flight OK: (\d+) command cycles.*keep-out margin >= (\d+) mm", out)
    err = re.search(r"max \|ref-pos\| per joint: (.*?); max gap", out)
    refusal = [ln.strip()[:200] for ln in out.splitlines() if re.search(r"REFUS|refus|GUARD FAULT|ABORT:", ln)]
    ok = r.returncode == 0 and outcome is not None and outcome.group(1) == "completed" and pre is not None and not refusal
    res = {"slow": slow, "demo_extra": extra, "ok": bool(ok), "exit_code": r.returncode,
           "outcome": outcome.group(1) if outcome else None, "guard_preflight_ok": pre is not None,
           "keepout_margin_mm": int(pre.group(2)) if pre else None, "tracking": err.group(1) if err else None,
           "refusals": refusal[:3]}
    if not ok:                               # what the runner said, for the report (rehearsals must not run in parallel)
        res["output_tail"] = [ln[:200] for ln in out.splitlines() if not ln.startswith("  j")][-6:]
    return res


def rehearse_all(traj_path: Path) -> list[dict]:
    """x1 and x2, with the stock feed-forward and with --gravity-model (whose pre-flight carries the J2 cap check)."""
    out = []
    gm_flag = f"--gravity-model {gmod.DEFAULT_MODEL}"
    for extra_flags in ("--gains j2=100/4,j3=80/4", f"--gains j2=100/4,j3=80/4 {gm_flag}"):
        for slow in (1.0, 2.0):
            res = rehearse(traj_path, slow, extra_flags)
            out.append(res)
            print(f"  rehearsal x{slow:g} [{'gravity model' if 'gravity-model' in extra_flags else 'stock feed-forward'}]: "
                  + (f"{res.get('outcome')}, guard pre-flight {'OK' if res.get('guard_preflight_ok') else 'NOT OK'}, "
                     f"keep-out margin {res.get('keepout_margin_mm')} mm, tracking {res.get('tracking')}"
                     if "error" not in res else res["error"])
                  + ("" if res["ok"] else f"  <-- NOT OK {res.get('refusals') or res.get('output_tail')}"))
    return out


def rehearse_existing(root: Path, name: str) -> int:
    import yaml
    out_dir = out_folder(root)
    traj_path, plan_path = out_dir / f"{name}_trace.json", out_dir / f"{name}_trace_plan.json"
    cfg_out = root / "config" / "motion" / "specimen_trace.yaml"
    if not (traj_path.is_file() and plan_path.is_file() and cfg_out.is_file()):
        print(f"{TOOL}: nothing to rehearse: run without --rehearse-only first", file=sys.stderr)
        return EXIT_PRECONDITION
    res = rehearse_all(traj_path)
    report = json.loads(plan_path.read_text())
    report["rehearsals"] = res
    plan_path.write_text(json.dumps(report, indent=1) + "\n")
    text = cfg_out.read_text()
    summary = yaml.safe_load(text)
    summary["rehearsals"] = [{k: r.get(k) for k in ("slow", "demo_extra", "ok", "outcome", "keepout_margin_mm")} for r in res]
    summary["trajectory"] = f"data/specimen_trace/{name}_trace.json (git-ignored; regenerate)"
    cfg_out.write_text(text.split("\n", 1)[0] + "\n" + yaml.safe_dump(summary, sort_keys=False))
    print(f"updated {plan_path} and {cfg_out}")
    return EXIT_OK if all(r["ok"] for r in res) else EXIT_RUNTIME


def main(argv: list[str] | None = None) -> int:
    p = add_common_args(argparse.ArgumentParser(description=__doc__.split("\n")[0]))
    p.add_argument("--specimen", default="crack_01")
    p.add_argument("--line", default="main")
    p.add_argument("--standoff-mm", type=float, default=30.0, help="minimum tool-tip height above the plate")
    p.add_argument("--riser-mm", type=float, default=0.0, help="height of a riser under the plate")
    p.add_argument("--xs", type=float, nargs="+", default=[0.22, 0.25, 0.28, 0.31, 0.34, 0.37])
    p.add_argument("--ys", type=float, nargs="+", default=[-0.10, -0.05, 0.0, 0.05, 0.10])
    p.add_argument("--yaws", type=float, nargs="+", default=[0.0, 45.0, 90.0, 135.0, 180.0, 225.0, 270.0, 315.0])
    p.add_argument("--max-j2-fraction", type=float, default=0.85)
    p.add_argument("--speed", type=float, default=0.02, help="tool speed along the crack, m/s")
    p.add_argument("--spacing-mm", type=float, default=2.0)
    p.add_argument("--no-rehearse", action="store_true")
    p.add_argument("--rehearse-only", action="store_true",
                   help="do not search again: rehearse the trajectory already written and update the plan and the yaml")
    args = p.parse_args(argv)
    try:
        cfg = load_config(path=args.config, root=args.root)
    except ConfigError as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_USAGE
    root = cfg.root
    log = logging.getLogger(TOOL)
    log.setLevel(logging.ERROR)
    try:
        spec = sp.load_specimen(sp.ensure_extracted(root / "specimens", args.specimen))
        spec.centerline(args.line)
    except (sp.SpecimenError, KeyError) as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_PRECONDITION
    if args.rehearse_only:
        return rehearse_existing(root, f"specimen_{spec.name}")
    ug = gmod.UrdfGravity()
    model = gmod.load_model()
    extra = gmod.extra_bodies(model)
    z_top = (args.riser_mm + spec.thickness_mm) * 1e-3
    cands = []
    best = None
    for cx in args.xs:
        for cy in args.ys:
            for yaw in args.yaws:
                R, o = plate_pose(spec, cx, cy, yaw, z_top)
                pts = centerline_base(spec, args.line, R, o, args.spacing_mm)
                row = {"centre_m": [cx, cy], "yaw_deg": yaw}
                try:
                    t, q, plan = crack_trace.plan_trace(
                        paths3d_doc(pts), hover_m=args.standoff_mm * 1e-3, approach_m=0.04, trace_speed=args.speed,
                        transit_speed=0.04, max_tilt_deg=30.0, min_length_m=0.01, all_paths=False, max_segments=1,
                        smooth=7, flat=True, speed_fraction=0.6, log=log)
                except IKError as exc:
                    cands.append(row | {"feasible": False, "why": str(exc)[:120]})
                    continue
                seg = plan["segments"][0]
                prof = j2_profile(ug, extra, q)
                row |= {"feasible": True, "tilt_deg": seg["tilt_deg"], "hover_mm": round(seg["hover_m"] * 1000, 1),
                        "duration_s": round(float(t[-1]), 1), "min_body_z_mm": round(plan["clearance"]["min_body_z_m"] * 1000, 1),
                        "min_gripper_z_mm": round(plan["report"]["min_gripper_z_m"] * 1000, 1), **prof}
                cands.append(row)
                if prof["fraction_of_cap"] <= args.max_j2_fraction and (best is None or prof["whole_run_peak_nm"] < best[0]["whole_run_peak_nm"]):
                    best = (row, t, q, plan, R, o, pts)
    feas = [c for c in cands if c["feasible"]]
    print(f"{len(cands)} placements tried, {len(feas)} can be traced; J2 gravity peak over the whole run "
          + (f"{min(c['whole_run_peak_nm'] for c in feas):.2f} .. {max(c['whole_run_peak_nm'] for c in feas):.2f} N m "
             f"(cap {gmod.FF_CAP['j2']:.0f}, limit here {args.max_j2_fraction:.0%} = {args.max_j2_fraction * gmod.FF_CAP['j2']:.1f})"
             if feas else "-"))
    if best is None:
        print(f"{TOOL}: no placement keeps J2 under {args.max_j2_fraction:.0%} of its cap", file=sys.stderr)
        return EXIT_RUNTIME
    row, t, q, plan, R, o, pts = best
    seg = plan["segments"][0]
    corners = {name: (o + R @ (np.array(c) * 1e-3)).round(4).tolist() for name, c in
               (("origin_fiducial_0_corner", (0, 0, 0)), ("plus_x_corner", (spec.length_mm, 0, 0)),
                ("far_corner", (spec.length_mm, spec.width_mm, 0)), ("plus_y_corner", (0, spec.width_mm, 0)))}
    tau = ug.hold_torques(q, extra=extra)
    name = f"specimen_{spec.name}"
    out_dir = out_folder(root)
    out_dir.mkdir(parents=True, exist_ok=True)
    traj_path = out_dir / f"{name}_trace.json"
    doc = trajectory_doc(
        t, q, producer="tools/make_specimen_trace.py", purpose="test",
        notes=(f"dry run: the tool tip follows specimen {spec.name}'s true '{args.line}' centerline {seg['hover_m'] * 1000:.0f} mm "
               f"above the plate (plate centre {row['centre_m']}, yaw {row['yaw_deg']} deg, top at z {z_top * 1000:.0f} mm), "
               f"tilt {seg['tilt_deg']:.0f} deg, {args.speed * 1000:.0f} mm/s; placement from ground truth, no camera"),
        extra={"specimen_trace": {"schema": "crackvision.specimen_trace/1", "specimen": spec.name, "line": args.line,
                                  "placement": {"centre_m": row["centre_m"], "yaw_deg": row["yaw_deg"],
                                                "riser_mm": args.riser_mm, "top_z_m": z_top, "corners_base_m": corners},
                                  "j2": {k: row[k] for k in ("trace_peak_nm", "whole_run_peak_nm", "fraction_of_cap", "margin_nm")}}})
    traj_path.write_text(json.dumps(doc, indent=1) + "\n")
    report = {"schema": "crackvision.specimen_trace_plan/1", "specimen": spec.name, "line": args.line,
              "chosen": row, "placement": {"corners_base_m": corners, "riser_mm": args.riser_mm, "top_z_m": z_top},
              "gravity_model": {"file": "config/robot/gravity_model.yaml", "sha256": gmod.file_sha256(gmod.DEFAULT_MODEL),
                                "extrapolated": bool((model.get("validity") or {}).get("extrapolated", model.get("extrapolated", True)))},
              "j2_torque_along_trace_nm": np.round(tau[:, J2], 3).tolist(), "t_s": np.round(t, 3).tolist(),
              "peak_abs_torque_all_joints_nm": {f"j{i + 1}": round(float(np.abs(tau[:, i]).max()), 3) for i in range(6)},
              "caps_nm": gmod.FF_CAP, "length_mm": round(seg["length_m"] * 1000, 1),
              "candidates": cands, "rehearsals": []}
    print(f"chosen: plate centre x {row['centre_m'][0]:.2f} y {row['centre_m'][1]:+.2f} m, yaw {row['yaw_deg']:.0f} deg; "
          f"tilt {row['tilt_deg']:.0f} deg, tool tip {row['hover_mm']:.0f} mm above the plate, {row['duration_s']:.0f} s")
    print(f"  J2 gravity torque: peak {row['trace_peak_nm']:.2f} N m on the trace, {row['whole_run_peak_nm']:.2f} N m over the "
          f"whole run = {row['fraction_of_cap']:.0%} of the {gmod.FF_CAP['j2']:.0f} N m cap (margin {row['margin_nm']:.2f} N m)")
    print("  plate corners in base_link (m): " + "; ".join(f"{k} {v[:2]}" for k, v in corners.items()))
    if not args.no_rehearse:
        report["rehearsals"] = rehearse_all(traj_path)
    (out_dir / f"{name}_trace_plan.json").write_text(json.dumps(report, indent=1) + "\n")
    import yaml
    cfg_out = root / "config" / "motion" / "specimen_trace.yaml"
    summary = {"schema": "crackvision.specimen_trace/1", "specimen": spec.name, "line": args.line,
               "status": "prepared offline 2026-11-05; never run on the arm",
               "placement": {"plate_centre_base_m": row["centre_m"], "yaw_deg": row["yaw_deg"], "riser_mm": args.riser_mm,
                             "plate_top_z_m": round(z_top, 4), "corners_base_m": corners},
               "trace": {"standoff_requested_mm": args.standoff_mm, "tool_tip_above_plate_mm": row["hover_mm"],
                         "tilt_deg": row["tilt_deg"], "length_mm": report["length_mm"], "duration_s": row["duration_s"],
                         "speed_mm_s": args.speed * 1000},
               "j2_gravity_torque": {"trace_peak_nm": row["trace_peak_nm"], "whole_run_peak_nm": row["whole_run_peak_nm"],
                                     "cap_nm": gmod.FF_CAP["j2"], "fraction_of_cap": row["fraction_of_cap"],
                                     "model": "config/robot/gravity_model.yaml (extrapolated until the gravity survey is run)"},
               "placements_tried": len(cands), "placements_feasible": len(feas),
               "rehearsals": [{k: r.get(k) for k in ("slow", "demo_extra", "ok", "outcome", "keepout_margin_mm")}
                              for r in report["rehearsals"]],
               "regenerate": "./env.sh python tools/make_specimen_trace.py",
               "trajectory": f"data/specimen_trace/{name}_trace.json (git-ignored; regenerate)"}
    cfg_out.write_text("# config/motion/specimen_trace.yaml — written by tools/make_specimen_trace.py; do not hand-edit.\n"
                       + yaml.safe_dump(summary, sort_keys=False))
    print(f"wrote {traj_path}, {out_dir / (name + '_trace_plan.json')} and {cfg_out}")
    bad = [r for r in report["rehearsals"] if not r["ok"]]
    return EXIT_RUNTIME if bad else EXIT_OK


if __name__ == "__main__":
    raise SystemExit(main())
