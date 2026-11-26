"""tools/multiframe_benchmark.py — does multi-frame consistency help? Single frames against the fused result.

    ./env.sh python tools/multiframe_benchmark.py                 # every sequence of the synthetic set
    ./env.sh python tools/multiframe_benchmark.py --pose-error-mm 5 --pose-error-deg 2 --pose-slack-mm 8

Sequences (frames of data/synthetic_d405/<specimen>/, tools/make_synthetic_set.py):
  burst_*          five frames at one pose that differ only in sensor noise          (common frame: the camera)
  poses_15_20      the eighteen light-A sweep frames at 15 and 20 cm, all tilts and rotations
  poses_all        the light-A sweep frames at 15, 20 and 30 cm
  poses_negatives  the frames with every hard negative, at 15 / 20 / 30 cm and two tilts
For the pose sequences the common frame is the plate; the camera pose comes from `--pose`: `fiducials` (the
registration of crackvision.specimen_eval, what the bench test will use; a frame that cannot be registered is left
out), or `gt` (the renderer's exact pose), optionally disturbed by a fixed random error per pose (`--pose-error-*`)
to stand in for an uncalibrated hand-eye transform.

For each sequence the crack pipeline runs on every frame (model, gate, band-plane 3D path), then
crackvision.multiframe fuses them. Reported, in plate millimetres against the true centerlines:
  xy error     distance of the crack's centerline points to the nearest true centerline (mean, p95)
  height       |z| above the plate's top plane
  recall       share of the true main / branch centerline within 1 mm of a point
  false        centerline points further than 3 mm from any true centerline (their count)
once averaged over the single frames and once for the fused, confirmed points. Label: **synthetic**.
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import sys
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from crackvision import crack_filter as cf
from crackvision import crack_path3d, multiframe
from crackvision import specimen as sp
from crackvision import specimen_eval as se
from crackvision.config import ConfigError, add_common_args, load_config
from crackvision.logging_setup import EXIT_OK, EXIT_PRECONDITION, EXIT_USAGE

TOOL = "multiframe_benchmark"
FALSE_MM = 3.0


def _bench():
    spec = importlib.util.spec_from_file_location("specimen_benchmark", Path(__file__).with_name("specimen_benchmark.py"))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def sequences(names: list[str]) -> dict[str, dict]:
    out: dict[str, dict] = {}
    for n in names:
        if n.startswith("burst"):
            out.setdefault(n.rsplit("_k", 1)[0], {"frames": [], "common": "camera"})["frames"].append(n)
    sweep = [n for n in names if n.startswith("sweep_") and n.endswith("_LA")]
    out["poses_15_20"] = {"frames": [n for n in sweep if "_d15_" in n or "_d20_" in n], "common": "plate"}
    out["poses_all"] = {"frames": [n for n in sweep if "_d10_" not in n], "common": "plate"}
    out["poses_negatives"] = {"frames": [n for n in names if n.startswith("neg_all_")], "common": "plate"}
    return {k: v for k, v in out.items() if len(v["frames"]) >= 2}


def score_points(spec: sp.Specimen, pts_mm: np.ndarray) -> dict:
    """Centerline points in the plate frame (mm) against the true centerlines."""
    lines = {ln.id: ln.dense(0.1)[0] for ln in spec.centerlines}
    gt = np.concatenate(list(lines.values()))
    out: dict = {"points": int(len(pts_mm))}
    if not len(pts_mm):
        return out | {"xy_mean_mm": None, "xy_p95_mm": None, "height_mean_mm": None, "false_points": 0,
                      **{f"recall_{k}": 0.0 for k in lines}}
    d, _ = cKDTree(gt).query(pts_mm[:, :2])
    crack = d <= FALSE_MM
    out |= {"xy_mean_mm": round(float(d[crack].mean()), 3) if crack.any() else None,
            "xy_p95_mm": round(float(np.percentile(d[crack], 95)), 3) if crack.any() else None,
            "height_mean_mm": round(float(np.abs(pts_mm[crack, 2]).mean()), 3) if crack.any() else None,
            "false_points": int((~crack).sum())}
    tree = cKDTree(pts_mm[:, :2])
    for k, xy in lines.items():
        out[f"recall_{k}"] = round(float((tree.query(xy)[0] <= 1.0).mean()), 4)
    return out


def mean_of(rows: list[dict]) -> dict:
    keys = [k for k in rows[0] if k != "points"]
    out = {"points": round(float(np.mean([r["points"] for r in rows])), 1)}
    for k in keys:
        v = [r[k] for r in rows if r[k] is not None]
        out[k] = round(float(np.mean(v)), 4) if v else None
    return out


def main(argv: list[str] | None = None) -> int:
    p = add_common_args(argparse.ArgumentParser(description=__doc__.split("\n")[0]))
    p.add_argument("--specimen", default="crack_01")
    p.add_argument("--frames", type=Path, default=None)
    p.add_argument("--pose", choices=("fiducials", "gt"), default="fiducials")
    p.add_argument("--pose-error-mm", type=float, default=0.0, help="with --pose gt: random translation error per pose (1 sigma)")
    p.add_argument("--pose-error-deg", type=float, default=0.0, help="with --pose gt: random rotation error per pose (1 sigma)")
    p.add_argument("--pose-slack-mm", type=float, default=None, help="multiframe.pose_slack_mm for this run")
    p.add_argument("--set", action="append", default=[], metavar="section.key=value")
    p.add_argument("--tag", default=None)
    p.add_argument("--out", type=Path, default=None)
    args = p.parse_args(argv)
    bench = _bench()
    try:
        cfg = load_config(path=args.config, root=args.root)
        bench.apply_overrides(cfg, ["path3d.lift_method=band_plane"] + args.set)
    except (ConfigError, ValueError) as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_USAGE
    root = cfg.root
    try:
        spec = sp.load_specimen(sp.ensure_extracted(root / "specimens", args.specimen))
    except sp.SpecimenError as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_PRECONDITION
    frames_dir = args.frames or root / "data" / "synthetic_d405" / args.specimen
    names = bench.frame_names(frames_dir)
    seqs = sequences(names)
    if not seqs:
        print(f"{TOOL}: no sequences in {frames_dir} (render the set: tools/make_synthetic_set.py)", file=sys.stderr)
        return EXIT_PRECONDITION
    TP = multiframe.TrackParams.from_config(cfg)
    if args.pose_slack_mm is not None:
        TP.pose_slack_mm = args.pose_slack_mm
    detector = bench.PipelineDetector(cfg)
    rng = np.random.default_rng(0)
    cache: dict[str, dict] = {}

    def frame_result(name: str) -> dict:
        if name not in cache:
            fr = bench.load_frame(frames_dir, name)
            prob = detector.predictor.predict_probs(fr["rgb"])
            res = cf.analyse(prob, detector.params, gray=cf.to_gray(fr["rgb"]), depth_u16=fr["depth"],
                             depth_scale=fr["scale"], intrinsics=fr["intr_dict"])
            paths = crack_path3d.paths_for_eval(res, fr["depth"], fr["scale"], fr["intr"], cfg) if res.accepted else []
            R, t = fr["gt_pose"]
            reg_pose, reg_err = None, None
            try:
                reg = se.register_plate(fr["rgb"], fr["depth"], fr["scale"], fr["intr"], spec)
                reg_pose = (reg.R, reg.t)
            except se.RegistrationError as exc:
                reg_err = str(exc)
            cache[name] = {"fr": fr, "paths": paths, "gt": (R, t), "reg": reg_pose, "reg_err": reg_err,
                           "accepted": len(res.accepted)}
        return cache[name]

    def plate_from_cam(R: np.ndarray, t: np.ndarray) -> np.ndarray:
        T = np.eye(4)
        T[:3, :3], T[:3, 3] = R.T, -R.T @ t
        return T

    report = {"schema": "crackvision.multiframe_benchmark/1", "label": "synthetic", "pose_source": args.pose,
              "pose_error": {"mm": args.pose_error_mm, "deg": args.pose_error_deg}, "track_params": TP.__dict__,
              "config_overrides": args.set, "sequences": {}}
    print(f"multi-frame consistency on {frames_dir.name} [synthetic]; pose: {args.pose}"
          + (f" + error {args.pose_error_mm} mm / {args.pose_error_deg} deg per pose" if args.pose_error_mm or args.pose_error_deg else "")
          + f"; confirm: >= {TP.min_frames} frames and >= {TP.min_frame_fraction:.0%} of those in view, >= {TP.min_poses} poses; "
            f"match {TP.match_mm} mm (+ {TP.pose_slack_mm} mm between poses)")
    hdr = ("sequence", "frames", "", "xy mean", "xy p95", "height", "rec main", "rec branch", "false pts")
    print(" | ".join(f"{h:>15s}" for h in hdr))
    for sname, sq in seqs.items():
        cmap = multiframe.ConsensusMap(TP)
        singles, used, skipped = [], [], []
        for name in sq["frames"]:
            fres = frame_result(name)
            R, t = fres["gt"]
            T_plate_gt = plate_from_cam(R, t)
            if sq["common"] == "camera":
                T_common, pose_id = np.eye(4), "one"          # a burst: the camera frame is the common frame
                T_score = T_plate_gt                          # ... scored through the frame's own exact pose
            else:
                pose_id = name
                if args.pose == "fiducials":
                    if fres["reg"] is None:
                        skipped.append(name)
                        continue
                    T_common = plate_from_cam(*fres["reg"])
                else:
                    T_common = T_plate_gt.copy()
                    if args.pose_error_mm or args.pose_error_deg:
                        from scipy.spatial.transform import Rotation
                        E = np.eye(4)
                        E[:3, :3] = Rotation.from_rotvec(rng.normal(0, np.radians(args.pose_error_deg), 3)).as_matrix()
                        E[:3, 3] = rng.normal(0, args.pose_error_mm * 1e-3, 3)
                        T_common = T_common @ E                # the camera is not quite where the arm thinks it is
                T_score = np.eye(4)
            obs = multiframe.Observation.from_paths(name, pose_id, T_common, fres["fr"]["intr"], fres["paths"])
            cmap.add(obs)
            used.append(name)
            pts = obs.points_cam_m @ T_common[:3, :3].T + T_common[:3, 3] if len(obs.points_cam_m) else np.empty((0, 3))
            pts = pts @ T_score[:3, :3].T + T_score[:3, 3]
            singles.append(score_points(spec, pts * 1000.0))
        if len(used) < 2:
            print(f"{sname:>15s} | skipped: only {len(used)} usable frame(s)")
            continue
        fused = cmap.fuse()
        T_score = plate_from_cam(*frame_result(used[0])["gt"]) if sq["common"] == "camera" else np.eye(4)
        to_plate = lambda q: (q @ T_score[:3, :3].T + T_score[:3, 3]) * 1000.0            # noqa: E731
        f_conf = score_points(spec, to_plate(fused.confirmed_points_m))
        f_all = score_points(spec, to_plate(fused.points_m))
        s_mean = mean_of(singles)
        report["sequences"][sname] = {"frames": used, "skipped_unregistered": skipped, "single_frame_mean": s_mean,
                                      "single_frames": singles, "fused_confirmed": f_conf, "fused_unconfirmed_included": f_all,
                                      "fused_points": int(len(fused.points_m)), "confirmed_points": int(fused.confirmed.sum()),
                                      "polylines": [round(float(np.linalg.norm(np.diff(pl, axis=0), axis=1).sum()) * 1000, 1)
                                                    for pl in fused.polylines]}
        f = lambda v: "-" if v is None else f"{v:.3f}"            # noqa: E731
        for label, r in (("single (mean)", s_mean), ("fused confirmed", f_conf), ("fused, all", f_all)):
            cells = (sname if label.startswith("single") else "", len(used) if label.startswith("single") else "", label,
                     f(r["xy_mean_mm"]), f(r["xy_p95_mm"]), f(r["height_mean_mm"]), f(r["recall_main"]),
                     f(r.get("recall_branch_1")), f"{r['false_points']:.1f}" if isinstance(r["false_points"], float) else r["false_points"])
            print(" | ".join(f"{str(c):>15s}" for c in cells))
    out = args.out or root / "data" / "multiframe_eval"
    out.mkdir(parents=True, exist_ok=True)
    tag = args.tag or (args.pose + (f"_err{args.pose_error_mm:g}mm" if args.pose_error_mm else ""))
    (out / f"{frames_dir.name}__{tag}.json").write_text(json.dumps(report, indent=1) + "\n")
    print(f"wrote {out / (frames_dir.name + '__' + tag + '.json')}")
    return EXIT_OK


if __name__ == "__main__":
    raise SystemExit(main())
