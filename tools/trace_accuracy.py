#!/usr/bin/env python3
"""tools/trace_accuracy.py — how close the real fingertip came to the real crack, measured from the camera alone.

During a smooth run's trace, crackvision.smooth_run saves colour + depth frames (data/crack_trace/CASE_smooth/
trace_frames/). The wrist camera sees the printed plate (specimens/crack_01) in every one of them and is rigidly
mounted next to the fingertip, so:

  plate pose in the camera     crackvision.specimen_eval.register_plate (outline + the four holes)
  fingertip in the camera      fixed: the tool block's `observed_in_camera_optical_m` (the closed fingertip as the
                               camera sees it, config/robot/end_effector.fitted_2026-11-11.yaml), else the end-
                               effector's tool point mapped into the optical frame
  fingertip in the plate       R^T (p_tip - t)
  -> cross-track distance to the true main centreline (the STL), position along it, height above the plate top.

No forward kinematics and no camera-to-arm calibration enter the result: it checks the whole chain (calibration,
planning, tracking) independently of all of them (2026-11-12 trace-accuracy audit, recommendation 2). The point is
the camera-side edge of the closed finger; its far side can sit up to ~10 mm lower (README of the fitted file).

    ./env.sh python tools/trace_accuracy.py --case spec05          # data/crack_trace/spec05_smooth/trace_frames
    ./env.sh python tools/trace_accuracy.py --frames DIR [--end-effector FILE]
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
import yaml
from PIL import Image

from crackvision import geometry, kinematics
from crackvision import specimen as sp
from crackvision import specimen_eval as se
from crackvision.config import ConfigError, add_common_args, load_config
from crackvision.logging_setup import EXIT_OK, EXIT_PRECONDITION, EXIT_USAGE
from crackvision.recording import _read_depth_png

TOOL = "trace_accuracy"


def tip_in_camera(ee_path: Path) -> tuple[np.ndarray, str]:
    """The fingertip in the colour optical frame (m) and where the number comes from."""
    doc = yaml.safe_load(Path(ee_path).read_text())
    obs = (doc.get("tool") or {}).get("observed_in_camera_optical_m")
    if obs is not None:
        return np.asarray(obs, float), f"{Path(ee_path).name} tool.observed_in_camera_optical_m"
    from crackvision import crack_trace as ct
    ee = kinematics.load_end_effector(ee_path)
    _, T_opt = ct.camera_frames(ee)
    tip = np.asarray(ee.T_gripper_link_tool_tip, float)[:3, 3]
    return (np.linalg.inv(T_opt) @ np.append(tip, 1.0))[:3], f"{Path(ee_path).name} tool point through its camera"


def tip_on_plate(R: np.ndarray, t: np.ndarray, tip_cam: np.ndarray) -> np.ndarray:
    """The camera-frame point in the plate frame (mm; origin at a top corner, z up = above the top)."""
    return (np.asarray(R, float).T @ (np.asarray(tip_cam, float) - np.asarray(t, float))) * 1000.0


def against_centreline(p_mm: np.ndarray, spec: sp.Specimen, cid: str = "main") -> dict:
    xy, _w, _d = spec.centerline(cid).dense(0.5)
    d = np.hypot(xy[:, 0] - p_mm[0], xy[:, 1] - p_mm[1])
    k = int(np.argmin(d))
    arc = float(np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(xy, axis=0).T))])[k])
    return {"cross_track_mm": round(float(d[k]), 2), "arc_mm": round(arc, 1), "height_mm": round(float(p_mm[2]), 2),
            "tip_plate_mm": np.round(p_mm, 2).tolist()}


def measure(frames_dir: Path, spec: sp.Specimen, tip_cam: np.ndarray) -> dict:
    sess = json.loads((frames_dir / "session.json").read_text())
    ci, scale = sess["color_intrinsics"], float(sess["depth_scale_m_per_unit"])
    intr = geometry.Intrinsics.from_stream_dict({"width": ci["width"], "height": ci["height"], "intrinsics": ci})
    rows, overlays = [], {}
    for cf in sorted(frames_dir.glob("*_color.png")):
        stem = cf.name[: -len("_color.png")]
        rgb = np.asarray(Image.open(cf).convert("RGB"))
        depth = _read_depth_png(frames_dir / f"{stem}_depth.png")
        row = {"frame": stem}
        try:
            reg = se.register_plate(rgb, depth, scale, intr, spec)
        except se.RegistrationError as exc:
            rows.append(row | {"registered": False, "why": str(exc)[:160]})
            continue
        three = bool(getattr(reg, "hidden_fiducials", [])) and reg.warnings == [getattr(se, "THREE_HOLE_NOTE", None)]
        if reg.warnings and not three:       # only clean registrations are scored (2026-11-12 review); a 3-hole pose
            # (a hole under the gripper) is scored but flagged ("three_holes"), and summarised apart
            rows.append(row | {"registered": False, "why": "registered with warnings: " + "; ".join(reg.warnings)[:160]})
            continue
        side = frames_dir / f"{stem}.json"
        mode = json.loads(side.read_text()).get("state", {}).get("mode") if side.is_file() else None
        row |= {"registered": True, "method": reg.method, "reproj_px": round(reg.reproj_px_rms, 2),
                "hidden_fiducials": list(getattr(reg, "hidden_fiducials", [])), "three_holes": three, "mode": mode,
                **against_centreline(tip_on_plate(reg.R, reg.t, tip_cam), spec)}
        rows.append(row)
        overlays[stem] = (rgb, intr, reg)
    ok = [r for r in rows if r.get("registered")]
    summ: dict = {"frames": len(rows), "registered": len(ok), "all_frames": _stats(ok),
                  "registered_from_3_holes": sum(1 for r in ok if r.get("three_holes"))}
    # the trace itself: frames taken while the runner played the segment (mode 'path') and near its lowest height
    # (not the hold at the scan pose before it, the transit, the approach or the retract)
    moving = [r for r in ok if r.get("mode") == "path"] or ok
    if moving:          # the trace dominates the moving frames: its height is their median
        level = float(np.median([r["height_mm"] for r in moving]))
        summ["at_hover"] = _stats([r for r in moving if abs(r["height_mm"] - level) <= HOVER_BAND_MM]) | {
            "hover_level_mm": round(level, 1)}
    pick = [r["frame"] for r in ok if r.get("mode") == "path"
            and abs(r["height_mm"] - summ.get("at_hover", {}).get("hover_level_mm", r["height_mm"])) <= HOVER_BAND_MM]
    if pick:
        montage(frames_dir.parent / "trace_accuracy.png", [overlays[k] + (k,) for k in pick], spec, tip_cam, rows)
    return {"summary": summ, "rows": rows}


def montage(out: Path, items: list, spec: sp.Specimen, tip_cam: np.ndarray, rows: list, n: int = 8) -> None:
    """Up to n at-hover frames, each with the TRUE crack (from the registration: the specimen's mask on the plate,
    magenta) and the fingertip (the fixed camera-frame point, green cross) drawn: what the numbers say, visible."""
    import cv2
    by = {r["frame"]: r for r in rows}
    sel = [items[int(k)] for k in np.linspace(0, len(items) - 1, min(n, len(items)))]
    tiles = []
    for rgb, intr, reg, stem in sel:
        img = rgb.copy()
        X, Y = se.plate_xy_of_image(intr, reg.R, reg.t)
        r_, c_, ins = spec.xy_to_pixel(np.nan_to_num(X, nan=-1e6), np.nan_to_num(Y, nan=-1e6))
        m = ins & np.isfinite(X) & spec.mask[r_, c_]
        img[m] = (0.5 * img[m] + 0.5 * np.array([255, 0, 255])).astype(np.uint8)
        r = by[stem]
        # the point of the plate straight below the fingertip (what "on the crack" means), green; the fingertip
        # itself is ~hover above the plate, so in the image it sits elsewhere: small grey mark
        below = np.array([r["tip_plate_mm"][0], r["tip_plate_mm"][1], 0.0]) / 1000.0
        rr, cc = se.project_points(intr, (reg.R @ below + reg.t)[None])
        cv2.drawMarker(img, (int(cc[0]), int(rr[0])), (0, 255, 0), cv2.MARKER_CROSS, 26, 3)
        cv2.circle(img, (int(cc[0]), int(rr[0])), 6, (0, 255, 0), 1)
        rt, ct_ = se.project_points(intr, np.asarray(tip_cam, float)[None])
        cv2.drawMarker(img, (int(ct_[0]), int(rt[0])), (160, 160, 160), cv2.MARKER_TILTED_CROSS, 12, 1)
        cv2.putText(img, f"{stem}: {r['cross_track_mm']:.1f} mm off, {r['height_mm']:.0f} mm up", (8, 24),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)
        tiles.append(cv2.resize(img, (img.shape[1] // 2, img.shape[0] // 2)))
    while len(tiles) % 2:
        tiles.append(np.zeros_like(tiles[0]))
    grid = np.vstack([np.hstack(tiles[i:i + 2]) for i in range(0, len(tiles), 2)])
    from PIL import Image
    Image.fromarray(grid).save(out)


HOVER_BAND_MM = 15.0


def _stats(rs: list[dict]) -> dict:
    if not rs:
        return {"frames": 0}
    ct_ = np.array([r["cross_track_mm"] for r in rs])
    h = np.array([r["height_mm"] for r in rs])
    arc = np.array([r["arc_mm"] for r in rs])
    return {"frames": len(rs),
            "cross_track_mm": {"median": round(float(np.median(ct_)), 2), "p95": round(float(np.percentile(ct_, 95)), 2),
                               "max": round(float(ct_.max()), 2)},
            "height_above_top_mm": {"min": round(float(h.min()), 1), "median": round(float(np.median(h)), 1),
                                    "max": round(float(h.max()), 1)},
            "arc_covered_mm": [round(float(arc.min()), 1), round(float(arc.max()), 1)]}


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0], epilog=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_args(p)
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--case", help="a smooth-run case: data/crack_trace/CASE_smooth/trace_frames")
    g.add_argument("--frames", type=Path, help="a trace_frames directory")
    p.add_argument("--end-effector", type=Path, default=None, help="default: the file in force")
    p.add_argument("--specimen", default="crack_01")
    args = p.parse_args(argv)
    try:
        cfg = load_config(path=args.config, root=args.root)
    except ConfigError as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_USAGE
    d = args.frames or (cfg.root / "data" / "crack_trace" / f"{args.case}_smooth" / "trace_frames")
    if not (d / "session.json").is_file():
        print(f"{TOOL}: no trace frames in {d}", file=sys.stderr)
        return EXIT_PRECONDITION
    spec = sp.load_specimen(sp.ensure_extracted(cfg.root / "specimens", args.specimen))
    ee_path = args.end_effector or kinematics.end_effector_path(cfg.root)
    tip_cam, src = tip_in_camera(ee_path)
    out = measure(d, spec, tip_cam) | {"tip_in_camera_m": tip_cam.round(5).tolist(), "tip_source": src}
    (d.parent / "trace_accuracy.json").write_text(json.dumps(out, indent=1) + "\n")
    s = out["summary"]
    print(f"{TOOL}: {s['registered']} of {s['frames']} trace frames registered (fingertip: {src})")
    for label, key in (("at hover (the trace itself)", "at_hover"), ("all frames", "all_frames")):
        st = s.get(key) or {}
        if st.get("frames"):
            print(f"  {label}, {st['frames']} frames: cross-track to the true centreline median "
                  f"{st['cross_track_mm']['median']} mm, p95 {st['cross_track_mm']['p95']}, max {st['cross_track_mm']['max']}; "
                  f"above the plate top min {st['height_above_top_mm']['min']} mm, median {st['height_above_top_mm']['median']}; "
                  f"crack arc {st['arc_covered_mm']} mm")
    if s["registered"]:
        print("  (the fingertip = the camera-side edge of the closed finger; its far side can be up to ~10 mm lower)")
    print(f"  -> {d.parent / 'trace_accuracy.json'}" + (f", {d.parent / 'trace_accuracy.png'}"
                                                          if (d.parent / "trace_accuracy.png").is_file() else ""))
    return EXIT_OK


if __name__ == "__main__":
    raise SystemExit(main())
