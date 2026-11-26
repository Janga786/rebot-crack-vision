"""tools/specimen_benchmark.py — run the crack pipeline over specimen frames and score them (crackvision.specimen_eval).

    ./env.sh python tools/specimen_benchmark.py                       # the synthetic set, the pipeline as configured
    ./env.sh python tools/specimen_benchmark.py --quick               # render (if needed) and score the 8-frame subset
    ./env.sh python tools/specimen_benchmark.py --detector gt         # sanity: the true mask as the detection
    ./env.sh python tools/specimen_benchmark.py --detector empty      # sanity: no detection
    ./env.sh python tools/specimen_benchmark.py --frames DIR --real   # a folder of real captures of the printed plate
    ./env.sh python tools/specimen_benchmark.py --set crack_filter.text_veto=false   # one run with a setting changed

Frames: either a folder of <name>_color.png, <name>_depth.png (16-bit, aligned to colour) and <name>.json (colour
intrinsics, depth scale; for synthetic frames also the true pose and the label image), as written by
crackvision.synth_d405.save_frame; or a run folder of `scripts/capture_live.py` (data/captures/<session>/run_NNN:
session.json + color/ + depth/), which is what --real is for. `--every N` scores every N-th frame of a long run.

For every frame: the crack model (crackvision.live_predictor), the crack gate (crackvision.crack_filter, with
whatever the config enables), the crack -> 3D path stage when present, then crackvision.specimen_eval. Writes one
<name>_eval.json + <name>_eval.png per frame, summary.csv and summary.json into --out (default
data/specimen_eval/<set>__<tag>/), and prints the session table with the pass criteria.

`--check FILE` compares the session's numbers with a stored baseline (tests/fixtures/...): exit 1 when a metric is
worse than the baseline by more than its tolerance. That is the regression test (scripts/synthetic_benchmark.sh).
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image

from crackvision import crack_filter as cf
from crackvision import geometry
from crackvision import specimen as sp
from crackvision import specimen_eval as se
from crackvision.config import ConfigError, add_common_args, load_config
from crackvision.logging_setup import EXIT_OK, EXIT_PRECONDITION, EXIT_RUNTIME, EXIT_USAGE
from crackvision.recording import _read_depth_png

TOOL = "specimen_benchmark"


def apply_overrides(cfg, sets: list[str]) -> dict:
    """--set section.key=value (YAML scalars) into cfg.raw; returns what was applied."""
    import yaml
    done = {}
    for s in sets:
        key, _, val = s.partition("=")
        section, _, name = key.partition(".")
        if not name:
            raise ValueError(f"--set wants section.key=value, got {s!r}")
        cfg.raw.setdefault(section, {})
        cfg.raw[section][name] = yaml.safe_load(val)
        done[key] = cfg.raw[section][name]
    return done


def is_capture_run(d: Path) -> bool:
    """A scripts/capture_live.py run folder (also any crackvision.recording session): session.json + color/ + depth/."""
    return (d / "session.json").is_file() and (d / "color").is_dir() and (d / "depth").is_dir()


def load_frame(d: Path, name: str) -> dict:
    if is_capture_run(d):
        session = json.loads((d / "session.json").read_text())
        meta = {"color_intrinsics": session["color_intrinsics"], "depth_scale_m_per_unit": session["depth_scale_m_per_unit"],
                "synthetic": False, "frame": {"group": d.name}}
        color, depth = d / "color" / f"{name}_color.png", d / "depth" / f"{name}_depth.png"
    else:
        meta = json.loads((d / f"{name}.json").read_text())
        color, depth = d / f"{name}_color.png", d / f"{name}_depth.png"
    intr_d = meta["color_intrinsics"]
    fr = {"name": name, "meta": meta, "intr_dict": intr_d,
          "intr": geometry.Intrinsics.from_stream_dict({"width": intr_d["width"], "height": intr_d["height"], "intrinsics": intr_d}),
          "rgb": np.asarray(Image.open(color).convert("RGB")),
          "depth": _read_depth_png(depth), "scale": float(meta["depth_scale_m_per_unit"]),
          "gt_pose": None, "labels": None, "gt_mask": None}
    if meta.get("pose"):
        fr["gt_pose"] = (np.array(meta["pose"]["R"]), np.array(meta["pose"]["t_m"]))
    if (d / f"{name}_labels.png").is_file():
        fr["labels"] = np.asarray(Image.open(d / f"{name}_labels.png"))
    if (d / f"{name}_gt_mask.png").is_file():
        fr["gt_mask"] = np.asarray(Image.open(d / f"{name}_gt_mask.png")) > 0
    return fr


def arm_at_rest(d: Path, name: str, max_rad_s: float = 0.02) -> bool:
    """A capture-run frame's recorded arm state (frames/<name>.json, written by scripts/capture_live.py): True when
    there is none (bench, arm off) or every joint is slower than max_rad_s."""
    f = d / "frames" / f"{name}.json"
    try:
        arm = json.loads(f.read_text()).get("arm_state")
    except (OSError, json.JSONDecodeError):
        return True
    if not arm or not arm.get("velocity_rad_s"):
        return True
    return max(abs(float(v)) for v in arm["velocity_rad_s"]) < max_rad_s


def frame_names(d: Path) -> list[str]:
    if is_capture_run(d):
        return sorted(p.name[:-len("_color.png")] for p in (d / "color").glob("*_color.png")
                      if (d / "depth" / (p.name[:-len("_color.png")] + "_depth.png")).is_file())
    return sorted(p.name[:-len("_color.png")] for p in d.glob("*_color.png") if (d / (p.name[:-len("_color.png")] + ".json")).is_file())


class PipelineDetector:
    """The crack model + the crack gate as the config (plus --set) has them; the 3D path stage when it exists."""

    def __init__(self, cfg, tta: bool = False):
        from crackvision.live_predictor import LivePredictor
        self.cfg = cfg
        self.params = cf.FilterParams.from_config(cfg)
        self.predictor = LivePredictor(cfg, tta=tta or cf.config_flag(cfg, "tta", False))
        self.predictor.predict_probs(np.zeros((480, 848, 3), np.uint8))          # warm-up (the first CUDA pass)
        from crackvision.live_predictor import refine_scales_from_config
        self.refine_scales = refine_scales_from_config(cfg)
        try:
            from crackvision import crack_path3d
            self.path3d = crack_path3d
        except ImportError:
            self.path3d = None

    def __call__(self, fr: dict) -> se.Detection:
        t0 = time.monotonic()
        prob = self.predictor.predict_probs(fr["rgb"])       # at inference.scales when the config sets them
        t1 = time.monotonic()
        res = cf.analyse(prob, self.params, gray=cf.to_gray(fr["rgb"]), depth_u16=fr["depth"], depth_scale=fr["scale"],
                         intrinsics=fr["intr_dict"], **self.extra_inputs(fr))
        if self.refine_scales and res.accepted:
            res = cf.refine_accepted(res, self.predictor.predict_probs_multiscale(fr["rgb"], self.refine_scales), self.params)
        t2 = time.monotonic()
        paths, t3 = None, t2
        if self.path3d is not None and res.accepted:
            paths = self.path3d.paths_for_eval(res, fr["depth"], fr["scale"], fr["intr"], self.cfg)
            t3 = time.monotonic()
        return se.Detection(mask=res.accepted_mask, components=res.components, component_labels=res.labels, paths3d=paths,
                            runtime_s={"model": round(t1 - t0, 4), "gate": round(t2 - t1, 4), "path3d": round(t3 - t2, 4),
                                       "total": round(t3 - t0, 4)})

    def extra_inputs(self, fr: dict) -> dict:
        """Keyword inputs newer gates need (the colour image for the text veto); empty for the gate as it was."""
        import inspect
        return {"rgb": fr["rgb"]} if "rgb" in inspect.signature(cf.analyse).parameters else {}


def mask_detector(kind: str):
    from scipy import ndimage

    def run(fr: dict) -> se.Detection:
        if kind == "gt":
            if fr["gt_mask"] is None:
                raise ValueError("--detector gt needs frames with a _gt_mask.png (synthetic frames)")
            m = fr["gt_mask"]
        else:
            m = np.zeros(fr["rgb"].shape[:2], bool)
        lab, n = ndimage.label(m, structure=np.ones((3, 3), int))
        comps = [{"id": i, "accepted": True, "reject_reasons": [], "flags": []} for i in range(1, n + 1)]
        return se.Detection(mask=m, components=comps, component_labels=lab, runtime_s={"model": 0.0, "gate": 0.0, "total": 0.0})
    return run


def print_table(agg: dict, criteria: se.Criteria, label: str, groups: dict[str, dict]) -> None:
    print(f"\n== {label}")
    print(f"pass criteria (config/specimen_eval.yaml): main centerline mean <= {criteria.main_centerline_mean_mm} mm and "
          f"p95 <= {criteria.main_centerline_p95_mm} mm; main length recall >= {criteria.main_length_recall:.0%}; "
          f"false-positive survivors <= {criteria.max_false_positive_survivors}; registration reprojection <= "
          f"{criteria.registration_reproj_px} px; tolerance {criteria.tolerance_mm} mm")
    hdr = ("group", "frames", "pass", "regd", "F1", "IoU", "F1tol", "main mean", "main p95", "main rec", "br rec",
           "FP surv", "FP cand", "reproj px", "3D valid", "3D z mm", "3D n deg", "ms/frame")
    print(" | ".join(f"{h:>9s}" for h in hdr))
    for name, a in groups.items():
        m = a["mean"]
        f = lambda v, nd=3: "-" if v is None else f"{v:.{nd}f}"            # noqa: E731
        ms = None if m["runtime_total_s"] is None else m["runtime_total_s"] * 1000
        cells = (name, a["frames"], a["passed"], a["registered"], f(m["mask_f1"]), f(m["mask_iou"]), f(m["mask_f1_tol"]),
                 f(m["main_mean_mm"]), f(m["main_p95_mm"]), f(m["main_recall"]), f(m["branch_recall"]),
                 a["fp_survivors_total"], a["fp_candidates_total"], f(m["reproj_px"]), f(m["path_valid_fraction"]),
                 f(m["path_height_mean_abs_mm"]), f(m["path_normal_deg"], 2), f(ms, 0))
        print(" | ".join(f"{str(c):>9s}" for c in cells))
    if agg["false_positives_by_what"]:
        print("non-crack candidates by what they lie on (candidates / survived / killed by):")
        for k, b in sorted(agg["false_positives_by_what"].items(), key=lambda kv: -kv[1]["candidates"]):
            print(f"  {k:28s} {b['candidates']:4d} / {b['survived']:3d} / {b['killed_by']}")
    print(f"crack components rejected by the gate: {agg['crack_components_rejected_total']}")


def group_reports(reports: list[dict]) -> dict[str, dict]:
    groups: dict[str, list[dict]] = {"all": reports}
    for r in reports:
        fr = r.get("frame_params") or {}
        if r.get("group"):
            groups.setdefault(r["group"], []).append(r)
        if fr.get("group") == "sweep":
            groups.setdefault(f"sweep {int(round(fr['distance_m'] * 100))} cm", []).append(r)
            groups.setdefault(f"sweep tilt {fr['tilt_deg']}", []).append(r)
            groups.setdefault(f"sweep light {fr['light']}", []).append(r)
        if fr.get("negatives"):
            groups.setdefault(f"neg {fr['negatives']}", []).append(r)
    return {k: se.aggregate(v) for k, v in groups.items()}


BASELINE_TOLERANCES = (            # (key, direction, slack): the stored limit = this run's value made worse by `slack`
    ("mean.mask_f1_tol", ">=", 0.03), ("mean.main_recall", ">=", 0.03), ("mean.branch_recall", ">=", 0.05),
    ("mean.main_mean_mm", "<=", 0.10), ("mean.main_p95_mm", "<=", 0.25), ("mean.reproj_px", "<=", 0.15),
    ("fp_survivors_total", "<=", 0), ("crack_components_rejected_total", "<=", 1), ("registered", ">=", 2),
    ("passed", ">=", 3))


def make_baseline(agg: dict, doc: dict) -> dict:
    """Limits for --check from this run: every number may get worse by its slack before the check fails."""
    limits = {}
    for key, op, slack in BASELINE_TOLERANCES:
        section, _, name = key.partition(".")
        val = agg.get(section, {}).get(name) if name else agg.get(section)
        if val is None:
            continue
        limits[key] = {"op": op, "value": round(val - slack if op == ">=" else val + slack, 4), "measured": val}
    return {"schema": "crackvision.specimen_benchmark_baseline/1", "label": doc["label"], "frames_dir": Path(doc["frames_dir"]).name,
            "frames": agg["frames"], "detector": doc["detector"], "config_overrides": doc["config_overrides"],
            "lift_method": doc["lift_method"], "limits": limits,
            "note": "written by tools/specimen_benchmark.py --write-baseline; a metric worse than its limit fails --check"}


def check_baseline(agg: dict, baseline: dict) -> list[str]:
    """Metrics that got worse than the stored baseline by more than its tolerance."""
    problems = []
    for key, spec in baseline.get("limits", {}).items():
        section, _, name = key.partition(".")
        val = agg.get(section, {}).get(name) if name else agg.get(section)
        if val is None:
            problems.append(f"{key}: missing")
        elif spec["op"] == ">=" and val < spec["value"]:
            problems.append(f"{key} = {val} < {spec['value']}")
        elif spec["op"] == "<=" and val > spec["value"]:
            problems.append(f"{key} = {val} > {spec['value']}")
    return problems


def main(argv: list[str] | None = None) -> int:
    p = add_common_args(argparse.ArgumentParser(description=__doc__.split("\n")[0]))
    p.add_argument("--frames", type=Path, default=None, help="default data/synthetic_d405/<specimen>")
    p.add_argument("--specimen", default="crack_01")
    p.add_argument("--quick", action="store_true", help="the 8-frame subset (rendered if missing)")
    p.add_argument("--detector", choices=("pipeline", "gt", "empty"), default="pipeline")
    p.add_argument("--set", action="append", default=[], metavar="section.key=value", help="config override, repeatable")
    p.add_argument("--tag", default=None, help="name of this run (default: detector + overrides)")
    p.add_argument("--out", type=Path, default=None)
    p.add_argument("--limit", type=int, default=None)
    p.add_argument("--every", type=int, default=1, help="score every N-th frame (long capture runs)")
    p.add_argument("--still-only", action="store_true",
                   help="capture runs taken on the arm: only frames whose recorded arm state is at rest "
                        "(every joint under 0.02 rad/s); frames without an arm state are kept")
    p.add_argument("--only", default=None, help="frames whose name contains this")
    p.add_argument("--real", action="store_true", help="real captures: no true pose; an unregistered frame is not scored")
    p.add_argument("--check", type=Path, default=None, help="baseline JSON with limits; exit 1 when worse")
    p.add_argument("--write-baseline", type=Path, default=None, help="write this run's numbers (with slack) as a baseline")
    p.add_argument("--no-overlays", action="store_true")
    p.add_argument("--gt-pose", action="store_true", help="synthetic diagnostics: score through the true pose, not the registered one")
    args = p.parse_args(argv)
    try:
        cfg = load_config(path=args.config, root=args.root)
        applied = apply_overrides(cfg, args.set)
    except (ConfigError, ValueError) as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_USAGE
    root = cfg.root
    try:
        spec = sp.load_specimen(sp.ensure_extracted(root / "specimens", args.specimen))
    except sp.SpecimenError as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_PRECONDITION
    set_name = args.specimen + ("_quick" if args.quick else "")
    frames_dir = args.frames or root / "data" / "synthetic_d405" / set_name
    if not frame_names(frames_dir) and args.frames is None:
        import importlib.util
        spec_ = importlib.util.spec_from_file_location("make_synthetic_set", Path(__file__).with_name("make_synthetic_set.py"))
        mod = importlib.util.module_from_spec(spec_)
        spec_.loader.exec_module(mod)
        rc = mod.main(["--root", str(root), "--specimen", args.specimen] + (["--quick"] if args.quick else []))
        if rc != EXIT_OK:
            return rc
    names = frame_names(frames_dir)
    if args.only:
        names = [n for n in names if args.only in n]
    if args.still_only and is_capture_run(frames_dir):
        names = [n for n in names if arm_at_rest(frames_dir, n)]
    names = names[::max(1, args.every)]
    names = names[:args.limit] if args.limit else names
    if not names:
        print(f"{TOOL}: no frames in {frames_dir}", file=sys.stderr)
        return EXIT_PRECONDITION
    criteria = se.Criteria.from_file(root / "config" / "specimen_eval.yaml")
    tag = args.tag or (args.detector + ("_gtpose" if args.gt_pose else "") + ("" if not applied else "__" + "_".join(f"{k.split('.')[-1]}-{v}" for k, v in applied.items())))
    # a capture run is data/captures/<session>/run_NNN: name it by its session, or every session's run_001 collides
    set_label = f"{frames_dir.parent.name}_{frames_dir.name}" if is_capture_run(frames_dir) else frames_dir.name
    out = args.out or root / "data" / "specimen_eval" / f"{set_label}__{tag}"
    if args.dry_run:
        print(f"dry-run: would score {len(names)} frames from {frames_dir} into {out}")
        return EXIT_OK
    out.mkdir(parents=True, exist_ok=True)
    detector = PipelineDetector(cfg) if args.detector == "pipeline" else mask_detector(args.detector)
    from crackvision import synth_d405 as sd
    reports = []
    t_all = time.monotonic()
    for name in names:
        fr = load_frame(frames_dir, name)
        det = detector(fr)
        synthetic = fr["gt_pose"] is not None and not args.real
        report, aux = se.evaluate_frame(
            spec, fr["rgb"], fr["depth"], fr["scale"], fr["intr"], det, criteria,
            gt_pose=fr["gt_pose"] if synthetic else None, image_labels=fr["labels"] if synthetic else None,
            image_label_names=sd.LABEL_NAMES, negative_labels=sd.NEGATIVE_LABELS if synthetic else (),
            force_gt_pose=args.gt_pose)
        fp = fr["meta"].get("frame") or {}
        report |= {"frame": name, "group": fp.get("group"), "frame_params": fp, "synthetic": bool(fr["meta"].get("synthetic")),
                   "detector": args.detector, "config_overrides": applied}
        if not args.no_overlays or not report.get("pass"):
            se.write_frame_outputs(out, name, spec, fr["rgb"], report, aux)
        else:
            (out / f"{name}_eval.json").write_text(json.dumps(report, indent=1) + "\n")
        reports.append(report)
    se.write_summary_csv(reports, out / "summary.csv")
    groups = group_reports(reports)
    agg = groups["all"]
    label = ("synthetic" if all(r["synthetic"] for r in reports) else
             "saved real frames" if not any(r["synthetic"] for r in reports) else "mixed")
    doc = {"schema": "crackvision.specimen_benchmark/1", "label": label, "frames_dir": str(frames_dir), "tag": tag,
           "detector": args.detector, "config_overrides": applied, "criteria": criteria.__dict__,
           "crack_filter_params": cf.to_doc(cf.analyse(np.zeros((8, 8), np.float32), cf.FilterParams.from_config(cfg)),
                                            cf.FilterParams.from_config(cfg))["params"],
           "lift_method": (cfg.raw.get("path3d", {}) or {}).get("lift_method", "annulus"),
           "groups": groups, "wall_s": round(time.monotonic() - t_all, 1),
           "failed_frames": [{"frame": r["frame"], "why": r["fail_reasons"]} for r in reports if not r.get("pass")]}
    (out / "summary.json").write_text(json.dumps(doc, indent=1) + "\n")
    print_table(agg, criteria, f"{set_label} / {tag}  [{label}]  {len(reports)} frames", groups)
    print(f"wrote {out}/summary.csv, summary.json and the per-frame *_eval.json / *_eval.png")
    if args.write_baseline:
        args.write_baseline.parent.mkdir(parents=True, exist_ok=True)
        args.write_baseline.write_text(json.dumps(make_baseline(agg, doc), indent=1) + "\n")
        print(f"baseline written to {args.write_baseline}")
    if args.check:
        base = json.loads(args.check.read_text())
        if base.get("frames") != agg["frames"]:
            print(f"REGRESSION CHECK NOT VALID: the baseline was made on {base.get('frames')} frames, this run has "
                  f"{agg['frames']} (re-render the set, or write a new baseline)")
            return EXIT_RUNTIME
        problems = check_baseline(agg, base)
        if problems:
            print("REGRESSION against " + str(args.check) + ":\n  " + "\n  ".join(problems))
            return EXIT_RUNTIME
        print(f"no regression against {args.check}")
    return EXIT_OK


if __name__ == "__main__":
    raise SystemExit(main())
