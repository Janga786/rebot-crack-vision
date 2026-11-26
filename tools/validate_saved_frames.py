"""tools/validate_saved_frames.py — re-run the crack model and the crack gate on saved real D405 frames, offline.

    ./env.sh python tools/validate_saved_frames.py --tag before --set crack_filter.text_veto=false   # the gate as on Oct 30
    ./env.sh python tools/validate_saved_frames.py --tag after                                       # the gate as configured now
    ./env.sh python tools/validate_saved_frames.py --no-extra      # the Oct 30 stops only

For the 2026-10-30 search (data/crack_trace/print01_search/, copy in evidence/operator/first-crack-run-2026-10-30/)
it answers three questions with numbers:

  1. Does the model + gate, run again today on the saved colour/depth frame of every stop, give the component table
     the run saved (stop_XX_components.json)? The run voted over the three sharpest frames of a burst and saved
     only the sharpest, so the re-run is single-frame: differences are reported, not hidden.
  2. Does the saved search_result.json follow from those tables (the best accepted component per stop, lifted to
     base_link with the pose the runner measured, stops ranked "not touching the border, then score")? The arm
     state at each stop was not saved with the search, so the pose is taken from the runner's CSV log: the dwell
     where the reference equals the planned stop.
  3. Per component: the value every gate measured, its threshold, pass or fail. `--labels` (default
     tools/validate_saved_frames.labels.json) names what each Oct 30 component is; those names were assigned by
     eye from the overlays and are the only hand-entered input.

`--set section.key=value` changes one config value for the run and `--tag` names the output subfolder, so the same
frames can be scored before and after a change of the gate.

Outputs (default evidence/perception/overnight-2026-11-05/<tag>/): components.csv, components.md, reproduction.json and
one numbered overlay per Oct 30 stop. The overlays of the other frames go to data/validation/overnight-2026-11-05/
(git-ignored: some show people). Nothing here touches hardware; every number is from saved real frames.
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw

from crackvision import crack_filter as cf
from crackvision import kinematics
from crackvision.arm_ik import ArmIK
from crackvision.config import ConfigError, add_common_args, load_config
from crackvision.crack_trace import camera_frames, locate_crack
from crackvision.logging_setup import EXIT_OK, EXIT_PRECONDITION, EXIT_USAGE
from crackvision.recording import _read_depth_png

TOOL = "validate_saved_frames"
OCT30_SEARCH = "data/crack_trace/print01_search"
OCT30_EVIDENCE = "evidence/operator/first-crack-run-2026-10-30"
OCT30_CSV = f"{OCT30_EVIDENCE}/runner_runs/traj_search_20261030T185643Z.csv"
OCT30_PLAN = f"{OCT30_EVIDENCE}/plans_at_archive_time/search.json"
INTRINSICS_FROM = "data/recordings/preflight_20261030T184653Z/session.json"   # same camera, same day, same stream
MATCH_PX = 15.0

# (gate name in the brief, column, threshold text, pass test on the row and the params)
GATES = (
    ("1 confidence", "mean_p", lambda P: f">= {P.min_mean_p}", lambda r, P: r["mean_p"] >= P.min_mean_p),
    ("2 size: length", "length_mm", lambda P: f">= {P.min_length_mm} mm",
     lambda r, P: r["length_mm"] is not None and r["length_mm"] >= P.min_length_mm),
    ("2 size: width", "width_mm", lambda P: f"<= {P.max_width_mm} mm",
     lambda r, P: r["width_mm"] is not None and r["width_mm"] <= P.max_width_mm),
    ("3 flat: ring plane rms", "plane_rms_mm", lambda P: f"<= {P.max_plane_rms_mm} mm",
     lambda r, P: r["plane_rms_mm"] is not None and r["plane_rms_mm"] <= P.max_plane_rms_mm),
    ("3 flat: interior offset", "interior_offset_mm", lambda P: f"|x| <= {P.max_step_mm} mm",
     lambda r, P: r["interior_offset_mm"] is None or abs(r["interior_offset_mm"]) <= P.max_step_mm),
    ("3 flat: surface tilt", "surface_tilt_deg", lambda P: f"<= {P.max_surface_tilt_deg} deg",
     lambda r, P: r["surface_tilt_deg"] is not None and r["surface_tilt_deg"] <= P.max_surface_tilt_deg),
    ("4 distance", "depth_m", lambda P: f"{P.working_range_m[0]}-{P.working_range_m[1]} m",
     lambda r, P: r["depth_m"] is not None and P.working_range_m[0] <= r["depth_m"] <= P.working_range_m[1]),
    ("5 dark line", "ridge_fraction", lambda P: f">= {P.min_ridge_fraction}",
     lambda r, P: r["ridge_fraction"] is not None and r["ridge_fraction"] >= P.min_ridge_fraction),
)
COMPARE_KEYS = ("area_px", "mean_p", "length_mm", "width_mm", "depth_m", "plane_rms_mm", "interior_offset_mm",
                "surface_tilt_deg", "ridge_fraction", "tortuosity", "width_cv")


def load_frame(color: Path, depth: Path | None) -> tuple[np.ndarray, np.ndarray | None]:
    rgb = np.asarray(Image.open(color).convert("RGB"))
    return rgb, (_read_depth_png(depth) if depth and depth.is_file() else None)


def run_gate(predictor, rgb, depth, scale, intr, params) -> tuple[np.ndarray, cf.FilterResult]:
    prob = predictor.predict_probs(rgb)
    res = cf.analyse(prob, params, gray=cf.to_gray(rgb), depth_u16=depth, depth_scale=scale if depth is not None else None,
                     intrinsics=intr if depth is not None else None)
    return prob, res


def numbered_overlay(rgb: np.ndarray, res: cf.FilterResult, labels: dict[int, str], title: str) -> Image.Image:
    img = Image.fromarray(cf.overlay(rgb, res))
    d = ImageDraw.Draw(img)
    d.text((6, 6), title, fill=(255, 255, 0), stroke_width=2, stroke_fill=(0, 0, 0))
    for c in res.components:
        x, y = c["centroid_px"]
        tag = f"#{c['id']} {labels.get(c['id'], '')}".strip()
        tag += "" if c["accepted"] else " REJ:" + ",".join(c["reject_reasons"])
        d.text((min(x + 6, rgb.shape[1] - 200), y + 6), tag, fill=(255, 255, 255), stroke_width=2, stroke_fill=(0, 0, 0))
    return img


def match(new: list[dict], old: list[dict]) -> list[tuple[dict | None, dict | None]]:
    """Pair components by centroid (nearest, within MATCH_PX); unpaired ones come back with None."""
    pairs, used = [], set()
    for a in new:
        best, bd = None, MATCH_PX
        for k, b in enumerate(old):
            dd = float(np.hypot(a["centroid_px"][0] - b["centroid_px"][0], a["centroid_px"][1] - b["centroid_px"][1]))
            if k not in used and dd <= bd:
                best, bd = k, dd
        if best is not None:
            used.add(best)
        pairs.append((a, old[best] if best is not None else None))
    pairs += [(None, b) for k, b in enumerate(old) if k not in used]
    return pairs


def compare_tables(new: list[dict], old: list[dict]) -> dict:
    rows, worst = [], {}
    for a, b in match(new, old):
        if a is None or b is None:
            rows.append({"new_id": a and a["id"], "saved_id": b and b["id"], "paired": False,
                         "accepted_new": a and a["accepted"], "accepted_saved": b and b["accepted"]})
            continue
        diff = {}
        for k in COMPARE_KEYS:
            if a.get(k) is not None and b.get(k) is not None:
                diff[k] = round(float(a[k]) - float(b[k]), 4)
                rel = abs(diff[k]) / max(abs(float(b[k])), 1e-9)
                worst[k] = max(worst.get(k, 0.0), rel)
        rows.append({"new_id": a["id"], "saved_id": b["id"], "paired": True, "accepted_new": a["accepted"],
                     "accepted_saved": b["accepted"], "same_decision": a["accepted"] == b["accepted"],
                     "reasons_new": a["reject_reasons"], "reasons_saved": b["reject_reasons"], "diff": diff})
    return {"pairs": rows, "all_paired": all(r["paired"] for r in rows),
            "same_decisions": all(r.get("same_decision", False) for r in rows),
            "worst_relative_diff": {k: round(v, 4) for k, v in worst.items()}}


# ---- the Oct 30 search ---------------------------------------------------------------------------------------

def measured_stop_poses(csv_path: Path, stops: list[dict]) -> dict[int, dict]:
    """The measured joint angles while the reference rested at each planned stop, from the runner's CSV.
    The CSV's J1 carries the session's reference offset (the first row's j1 start is not 0): it is removed by
    matching J2..J6 of the reference to the plan and reading the constant J1 difference."""
    with open(csv_path) as fh:
        rd = csv.DictReader(fh)
        rows = [r for r in rd]
    t = np.array([float(r["t_s"]) for r in rows])
    ref = np.array([[float(r[f"j{i}_ref"]) for i in range(1, 7)] for r in rows])
    pos = np.array([[float(r[f"j{i}_pos"]) for i in range(1, 7)] for r in rows])
    out = {}
    for st in stops:
        q = np.array(st["q_rad"])
        at = np.abs(ref[:, 1:] - q[1:]).max(axis=1) < 2e-4            # J2..J6 of the reference at the stop
        if not at.any():
            continue
        idx = np.flatnonzero(at)
        j1_off = float(np.median(ref[idx, 0] - q[0]))
        k = idx[len(idx) // 3: -max(len(idx) // 10, 1)]               # skip the arrival transient
        meas = np.median(pos[k], axis=0)
        meas[0] -= j1_off
        out[st["index"]] = {"t0_s": round(float(t[idx[0]]), 2), "t1_s": round(float(t[idx[-1]]), 2),
                            "j1_reference_offset_rad": round(j1_off, 5), "q_measured": meas.round(5).tolist(),
                            "q_planned": q.round(5).tolist(),
                            "error_mrad": ((meas - q) * 1000).round(1).tolist(),
                            "max_abs_error_mrad": round(float(np.abs(meas - q).max() * 1000), 1)}
    return out


def reproduce_search(root: Path, predictor, params, intr: dict, scale: float, labels: dict, out_dir: Path) -> dict:
    sdir = root / OCT30_SEARCH
    saved = json.loads((sdir / "search_result.json").read_text())
    plan = json.loads((root / OCT30_PLAN).read_text())["search"]
    poses = measured_stop_poses(root / OCT30_CSV, plan["stops"])
    ik = ArmIK()
    _, T_opt = camera_frames(kinematics.load_end_effector())
    results, table_rows, repro = [], [], {"stops": []}
    for r in saved["results"]:
        k = r["stop"]
        tag = f"stop_{k:02d}"
        rgb, depth = load_frame(sdir / f"{tag}_color.png", sdir / f"{tag}_depth.png")
        _, res = run_gate(predictor, rgb, depth, scale, intr, params)
        old = json.loads((sdir / f"{tag}_components.json").read_text())
        cmp_ = compare_tables(res.components, old["components"])
        best = res.best
        loc = None
        if best and k in poses:
            T = ik.fk_frame(poses[k]["q_measured"], T_opt)
            loc = locate_crack(res.accepted_mask.astype(np.uint8), depth, scale, intr, T,
                               component=res.component_mask(best["id"]), valid_range_m=params.working_range_m)
        new_loc = None
        if loc:
            new_loc = loc | {"component": best["id"], "score": best["score"], "length_mm": best["length_mm"]}
            results.append({"stop": k, "located": new_loc})
        sl = r.get("located") or {}
        d_target = (float(np.linalg.norm(np.array(new_loc["target_base_m"]) - np.array(sl["target_base_m"]))) * 1000
                    if new_loc and sl.get("target_base_m") else None)
        lab = {int(i): v for i, v in labels.get(tag, {}).items()}
        repro["stops"].append({
            "stop": k, "saved_best_component": sl.get("component"), "rerun_best_component": best and best["id"],
            "rerun_best_is": lab.get(best["id"]) if best else None,
            "saved_target_base_m": sl.get("target_base_m"), "rerun_target_base_m": new_loc and new_loc["target_base_m"],
            "target_difference_mm": None if d_target is None else round(d_target, 2),
            "measured_pose": poses.get(k), "table_vs_saved": cmp_,
            "accepted_rerun": [c["id"] for c in res.accepted], "accepted_saved": [c["id"] for c in old["components"] if c["accepted"]]})
        for c in res.components:
            table_rows.append(component_row(f"oct30/{tag}", c, params, lab.get(c["id"], ""),
                                            picked=bool(best and c["id"] == best["id"])))
        numbered_overlay(rgb, res, lab, f"Oct 30 {tag}: re-run, single frame (red accepted, yellow rejected)").save(
            out_dir / f"oct30_{tag}_rerun.png")
    rank = lambda x: (not x["located"]["touches_border"], x["located"]["score"])   # noqa: E731  (crack_trace's rule)
    best = max(results, key=rank, default=None)
    repro["saved_best_stop"] = saved.get("best_stop")
    repro["rerun_best_stop"] = best and best["stop"]
    repro["saved_final_target_base_m"] = saved.get("target_base_m")
    repro["rerun_final_target_base_m"] = best and best["located"]["target_base_m"]
    repro["stops_planned"], repro["stops_done"] = saved.get("stops_planned"), saved.get("stops_done")
    repro["unvisited_stop_poses"] = {k: v for k, v in poses.items() if k not in {r["stop"] for r in saved["results"]}}
    return {"rows": table_rows, "reproduction": repro}


def component_row(frame: str, c: dict, P: cf.FilterParams, label: str, picked: bool = False) -> dict:
    tp, gr = c.get("text_profile") or {}, c.get("groove") or {}
    row = {"frame": frame, "id": c["id"], "what_by_eye": label, "accepted": c["accepted"], "search_pick": picked,
           "reject_reasons": ",".join(c["reject_reasons"]), "flags": ",".join(c["flags"]),
           "area_px": c["area_px"], "tortuosity": c["tortuosity"], "width_cv": c["width_cv"],
           "ridge_contrast": c.get("ridge_contrast"), "score": c["score"],
           "text_straightness": tp.get("straightness"), "text_dips_per_h": tp.get("dips_per_h"),
           "text_dip_depth": tp.get("dip_depth"), "groove_verdict": gr.get("verdict"),
           "groove_median_mm": gr.get("median_mm"), "groove_p90_mm": gr.get("p90_mm"),
           "groove_threshold_mm": gr.get("threshold_mm"), "dark_width_px": gr.get("dark_width_px")}
    for name, col, thr, test in GATES:
        row[col] = c.get(col)
        row[f"pass[{name}]"] = bool(test(c, P))
    return row


def write_tables(rows: list[dict], P: cf.FilterParams, out_dir: Path, settings: str = "") -> None:
    if not rows:
        return
    with open(out_dir / "components.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0].keys()))
        w.writeheader()
        w.writerows(rows)
    f = lambda v, nd=2: "-" if v is None else (f"{v:.{nd}f}" if isinstance(v, float) else str(v))   # noqa: E731
    mark = lambda ok: "ok" if ok else "**FAIL**"                                                    # noqa: E731
    lines = ["| frame | # | what (by eye) | 1 conf mean p | 2 length mm | 2 width mm | 3 plane rms mm | 3 offset mm | "
             "3 tilt deg | 4 dist m | 5 ridge frac | text: straightness / dips per height / dip depth | groove: verdict "
             "(median / p90 / threshold mm) | flags | result |",
             "|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        cells = [f"{f(r[col], 3 if col in ('mean_p', 'depth_m', 'ridge_fraction') else 2)} "
                 f"{mark(r[f'pass[{name}]'])}" for name, col, _, _ in GATES]
        result = ("ACCEPTED" + (" (search pick)" if r["search_pick"] else "")) if r["accepted"] else \
            "rejected: " + r["reject_reasons"]
        text = f"{f(r['text_straightness'])} / {f(r['text_dips_per_h'])} / {f(r['text_dip_depth'])}"
        groove = (f"{r['groove_verdict']} ({f(r['groove_median_mm'])} / {f(r['groove_p90_mm'])} / "
                  f"{f(r['groove_threshold_mm'])})") if r["groove_verdict"] else "-"
        lines.append(f"| {r['frame']} | {r['id']} | {r['what_by_eye']} | " + " | ".join(cells)
                     + f" | {text} | {groove} | {r['flags'] or '-'} | {result} |")
    thr = "; ".join(f"{name}: {col} {t(P)}" for name, col, t, _ in GATES)
    (out_dir / "components.md").write_text(
        "Per-component gate table, re-run offline on saved real frames (single frame, no burst vote).\n\n"
        f"Gate settings for this run: {settings}.\n\n"
        f"Thresholds: {thr}.\n\n" + "\n".join(lines) + "\n")


# ---- other saved real frames ---------------------------------------------------------------------------------

def extra_frames(root: Path) -> list[tuple[str, Path, Path | None, Path | None]]:
    """(name, colour, depth, saved components.json) of the other raw real D405 frames on this machine."""
    out = []
    for d in sorted((root / "data" / "crack_trace" / "bench").glob("*/")):
        if (d / "color.png").is_file():
            out.append((f"bench/{d.name}", d / "color.png", d / "depth.png", d / "components.json"))
    for d in sorted((root / "data" / "camera").glob("*/")):
        if d.name.startswith("demo_"):
            continue                                     # rendered scenes, not real frames
        src = d / "input" / f"{d.name}.png"
        if not src.is_file() and (d / "color.png").is_file():
            src = d / "color.png"
        dep = d / f"{d.name}_depth.png"
        dep = dep if dep.is_file() else (d / "depth.png" if (d / "depth.png").is_file() else None)
        if src.is_file():
            out.append((f"camera/{d.name}", src, dep, None))
    for d in sorted((root / "data" / "recordings").glob("*/")):
        first = d / "color" / "000000_color.png"
        if first.is_file() and json.loads((d / "session.json").read_text()).get("color_intrinsics", {}).get("width") == 848:
            out.append((f"recordings/{d.name}#0", first, d / "depth" / "000000_depth.png", None))
    return out


def main(argv: list[str] | None = None) -> int:
    p = add_common_args(argparse.ArgumentParser(description=__doc__.split("\n")[0]))
    p.add_argument("--out", type=Path, default=None, help="default evidence/perception/overnight-2026-11-05")
    p.add_argument("--labels", type=Path, default=None)
    p.add_argument("--no-extra", action="store_true", help="only the Oct 30 search stops")
    p.add_argument("--set", action="append", default=[], metavar="section.key=value", help="config override, repeatable")
    p.add_argument("--tag", default=None, help="output subfolder (e.g. before / after)")
    args = p.parse_args(argv)
    try:
        cfg = load_config(path=args.config, root=args.root)
        import yaml
        for item in args.set:
            key, _, val = item.partition("=")
            section, _, name = key.partition(".")
            cfg.raw.setdefault(section, {})[name] = yaml.safe_load(val)
    except ConfigError as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_USAGE
    root = cfg.root
    if not (root / OCT30_SEARCH / "search_result.json").is_file():
        print(f"{TOOL}: {OCT30_SEARCH}/search_result.json not found", file=sys.stderr)
        return EXIT_PRECONDITION
    out_dir = args.out or root / "evidence" / "perception" / "overnight-2026-11-05"
    out_dir = out_dir / args.tag if args.tag else out_dir
    out_dir.mkdir(parents=True, exist_ok=True)
    labels_path = args.labels or Path(__file__).with_suffix(".labels.json")
    labels = json.loads(labels_path.read_text()) if labels_path.is_file() else {}
    session = json.loads((root / INTRINSICS_FROM).read_text())
    intr, scale = session["color_intrinsics"], float(session["depth_scale_m_per_unit"])

    from crackvision.live_predictor import LivePredictor
    params = cf.FilterParams.from_config(cfg)
    predictor = LivePredictor(cfg, tta=cf.config_flag(cfg, "tta", False))

    got = reproduce_search(root, predictor, params, intr, scale, labels, out_dir)
    rows, repro = got["rows"], got["reproduction"]
    repro["intrinsics_from"] = INTRINSICS_FROM
    repro["note"] = ("re-run on the one saved frame per stop without the burst vote; the run itself voted over the "
                     "three sharpest frames of each burst")
    extra_summary = []
    extra_dir = root / "data" / "validation" / "overnight-2026-11-05" / (args.tag or "")     # these frames show people: not tracked
    if not args.no_extra:
        extra_dir.mkdir(parents=True, exist_ok=True)
        for name, color, depth, saved in extra_frames(root):
            rgb, dep = load_frame(color, depth)
            if rgb.shape[:2] != (intr["height"], intr["width"]):
                continue
            _, res = run_gate(predictor, rgb, dep, scale, intr, params)
            lab = {int(i): v for i, v in labels.get(name, {}).items()}
            for c in res.components:
                rows.append(component_row(name, c, params, lab.get(c["id"], "")))
            entry = {"frame": name, "candidates": len(res.components), "accepted": [c["id"] for c in res.accepted],
                     "depth": res.summary["depth"]}
            if saved is not None and saved.is_file():
                entry["table_vs_saved"] = compare_tables(res.components, json.loads(saved.read_text())["components"])
            extra_summary.append(entry)
            numbered_overlay(rgb, res, lab, f"{name}: re-run").save(
                extra_dir / (name.replace("/", "_").replace("#", "_f") + "_rerun.png"))
    settings = (f"text_veto {params.text_veto}, groove_filter {params.groove_filter}"
                + (f"; overrides {args.set}" if args.set else ""))
    write_tables(rows, params, out_dir, settings)
    repro["gate_settings"] = settings
    (out_dir / "reproduction.json").write_text(json.dumps({"oct30_search": repro, "other_frames": extra_summary},
                                                          indent=1) + "\n")

    print(f"Oct 30 search, re-run on saved real frames (single frame per stop):")
    for s in repro["stops"]:
        mp = s["measured_pose"] or {}
        print(f"  stop {s['stop']}: saved pick #{s['saved_best_component']}, re-run pick #{s['rerun_best_component']} "
              f"({s['rerun_best_is'] or 'unlabelled'}); accepted saved {s['accepted_saved']} / re-run {s['accepted_rerun']}; "
              f"same decisions {s['table_vs_saved']['same_decisions']}; target differs "
              f"{s['target_difference_mm']} mm; max joint error at the stop {mp.get('max_abs_error_mrad')} mrad")
    print(f"  best stop: saved {repro['saved_best_stop']}, re-run {repro['rerun_best_stop']}; final target saved "
          f"{repro['saved_final_target_base_m']} / re-run {repro['rerun_final_target_base_m']}")
    for k, v in repro["unvisited_stop_poses"].items():
        print(f"  stop {k} (not captured): reference rested {v['t0_s']}-{v['t1_s']} s, joint error {v['error_mrad']} mrad")
    print(f"wrote {out_dir}/components.csv, components.md, reproduction.json and the Oct 30 overlays"
          + ("" if args.no_extra else f"; other overlays in {extra_dir}"))
    return EXIT_OK


if __name__ == "__main__":
    raise SystemExit(main())
