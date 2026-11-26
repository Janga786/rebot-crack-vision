#!/usr/bin/env python3
"""Crack width: the mask's width against the grey-profile width (crackvision.width_profile), with truth.

Synthetic (the 72 sweep frames of data/synthetic_d405/<specimen>, truth = crack.json's width along each centerline,
the frame's exact pose): for every true centerline point (0.1 mm steps) the nearest measured skeleton point within
the evaluation tolerance, as crackvision.specimen_eval does for `width_error_by_true_width_mm`. Compared:

  mask            2 x distance transform - 1 on the gate's accepted mask (what the pipeline reports today)
  mask_refined    the same on the mask refined with inference.refine_scales (crack_filter.refine_accepted)
  profile         width_profile.measure_widths on the gate's mask
  profile_refined ... on the refined mask
  profile_ortho   ... on the refined mask with ortho_boundary

Saved real frames (the 2026-10-30 search stops and the first frame of each still recording; flat paper prints, NO
truth): the same quantities per accepted component, values only.

Writes evidence/perception/accuracy-2026-11-10/width_study.{json,md}. Reads files only; nothing touches hardware.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image
from scipy import ndimage
from scipy.spatial import cKDTree

from crackvision import crack_filter as cf
from crackvision import geometry
from crackvision import specimen as sp
from crackvision import specimen_eval as se
from crackvision import width_profile as wp
from crackvision.config import ConfigError, add_common_args, load_config
from crackvision.logging_setup import EXIT_OK, EXIT_PRECONDITION, EXIT_USAGE
from crackvision.recording import _read_depth_png

TOOL = "width_study"
METHODS = ("mask", "mask_refined", "profile", "profile_refined", "profile_ortho")


def stats(e: np.ndarray) -> dict:
    e = np.asarray(e, float)
    if e.size == 0:
        return {"n": 0}
    return {"n": int(e.size), "bias_mm": round(float(e.mean()), 3), "median_mm": round(float(np.median(e)), 3),
            "mae_mm": round(float(np.abs(e).mean()), 3), "p95_abs_mm": round(float(np.percentile(np.abs(e), 95)), 3)}


OPEN_BELOW_MM = 0.5


def opening_width(spec: sp.Specimen, ln: sp.CenterlineGT, step_mm: float = 0.1, below_mm: float = OPEN_BELOW_MM,
                  half_mm: float = 5.0) -> np.ndarray:
    """The groove's width in the STL's own heightmap, `below_mm` under the nominal surface, across each dense
    centerline point: the run of the cross-section below that level that contains (or is nearest to) the point.
    crack.json's width_mm is the nominal width; the heightmap (0.2 mm grid, sloped walls) opens wider at the top."""
    xy, _, _ = ln.dense(step_mm)
    tang = np.gradient(xy, axis=0)
    tang /= np.maximum(np.linalg.norm(tang, axis=1, keepdims=True), 1e-9)
    nrm = np.stack([-tang[:, 1], tang[:, 0]], axis=1)
    ds = np.arange(-half_mm, half_mm + 1e-9, 0.02)
    px = xy[:, None, 0] + ds[None] * nrm[:, None, 0]
    py = xy[:, None, 1] + ds[None] * nrm[:, None, 1]
    h = ndimage.map_coordinates(spec.heightmap.astype(np.float64), [py / spec.grid_mm, px / spec.grid_mm], order=1, mode="nearest")
    out = np.full(len(xy), np.nan)
    k0 = len(ds) // 2
    for i in range(len(xy)):
        low = h[i] < -below_mm
        if not low.any():
            continue
        lab, n = ndimage.label(low)
        k = lab[k0] or lab[np.nonzero(low)[0][np.argmin(np.abs(np.nonzero(low)[0] - k0))]]
        idx = np.nonzero(lab == k)[0]
        if abs(ds[idx]).min() > 1.0:
            continue
        out[i] = (idx[-1] - idx[0] + 1) * 0.02
    return out


def match(spec: sp.Specimen, intr: geometry.Intrinsics, R, t, pts_xy: np.ndarray, widths: dict[str, np.ndarray],
          tol_mm: float, opening: dict[str, np.ndarray] | None = None) -> list[dict]:
    """One row per true centerline point that has a detected point within tol_mm: truth and each method's width
    at that detected point (nan = the method abstained there)."""
    rows = []
    if len(pts_xy) == 0:
        return rows
    tree = cKDTree(pts_xy)
    for ln in spec.centerlines:
        xy, w, _ = ln.dense(0.1)
        rr, cc = se.project_points(intr, np.column_stack([xy, np.zeros(len(xy))]) * 1e-3 @ R.T + t)
        vis = (rr >= 0) & (rr <= intr.height - 1) & (cc >= 0) & (cc <= intr.width - 1)
        wo = (opening[ln.id] if opening is not None else np.full(len(vis), np.nan))[vis]
        xy, w = xy[vis], w[vis]
        if not len(xy):
            continue
        d, idx = tree.query(xy)
        for k in np.nonzero(d <= tol_mm)[0]:
            rows.append({"line": ln.id, "true": float(w[k]), "true_open": float(wo[k]),
                         **{m: float(v[idx[k]]) for m, v in widths.items()}})
    return rows


def synthetic(cfg, predictor, params, spec_name: str, scales, limit: int | None) -> tuple[list[dict], list[dict]]:
    root = cfg.root
    spec = sp.load_specimen(sp.ensure_extracted(root / "specimens", spec_name))
    d = root / "data" / "synthetic_d405" / spec_name
    names = sorted(p.stem for p in d.glob("sweep_*.json"))
    if limit:
        names = names[:: max(len(names) // limit, 1)][:limit]
    C = se.Criteria()
    opening = {ln.id: opening_width(spec, ln) for ln in spec.centerlines}
    per_frame, pairs = [], {m: [] for m in ("mask", "mask_refined")}
    all_rows = []
    for name in names:
        doc = json.loads((d / f"{name}.json").read_text())
        intr_d = doc["color_intrinsics"]
        intr = geometry.Intrinsics.from_stream_dict({"width": intr_d["width"], "height": intr_d["height"], "intrinsics": intr_d})
        R, t = np.asarray(doc["pose"]["R"], float), np.asarray(doc["pose"]["t_m"], float)
        rgb = np.asarray(Image.open(d / f"{name}_color.png").convert("RGB"))
        d16 = _read_depth_png(d / f"{name}_depth.png")
        gray = cf.to_gray(rgb)
        prob = predictor.predict_probs_multiscale(rgb, (1.0,))
        res = cf.analyse(prob, params, gray=gray, depth_u16=d16, depth_scale=float(doc["depth_scale_m_per_unit"]), intrinsics=intr_d)
        ref = cf.refine_accepted(res, predictor.predict_probs_multiscale(rgb, tuple(scales)), params)
        X, Y = se.plate_xy_of_image(intr, R, t)
        gx = np.hypot(np.gradient(X, axis=1), np.gradient(Y, axis=1))
        gy = np.hypot(np.gradient(X, axis=0), np.gradient(Y, axis=0))
        scale_img = np.sqrt(gx * gy)
        fr = doc["frame"]
        frame_rows = []
        for mask_name, mask in (("mask", res.accepted_mask), ("mask_refined", ref.accepted_mask)):
            if not mask.any():
                continue
            runs = {"profile" if mask_name == "mask" else "profile_refined": wp.WidthParams.from_config(cfg)}
            if mask_name == "mask_refined":
                P2 = wp.WidthParams.from_config(cfg)
                P2.ortho_boundary = True
                runs["profile_ortho"] = P2
            widths, pts_xy = {}, None
            for key, P in runs.items():
                r = wp.measure_widths(gray, mask, xy_mm=(X, Y), params=P)
                if pts_xy is None:
                    pts_xy = np.stack([X[r.rows, r.cols], Y[r.rows, r.cols]], axis=1)
                    widths[mask_name] = r.mask_width_px * scale_img[r.rows, r.cols]
                widths[key] = r.width_mm
            ok = np.isfinite(pts_xy).all(axis=1)
            rows = match(spec, intr, R, t, pts_xy[ok], {k: v[ok] for k, v in widths.items()}, C.tolerance_mm, opening)
            for row in rows:
                row |= {"frame": name, "distance_m": fr["distance_m"], "tilt_deg": fr["tilt_deg"], "on": mask_name}
            frame_rows += rows
        all_rows += frame_rows
        per_frame.append({"frame": name, "distance_m": fr["distance_m"], "tilt_deg": fr["tilt_deg"],
                          "matched_points": {m: sum(1 for r_ in frame_rows if r_["on"] == m) for m in ("mask", "mask_refined")}})
        print(f"{TOOL}: {name} rows {len(frame_rows)}", file=sys.stderr)
    return all_rows, per_frame


def tabulate(rows: list[dict], truth: str = "true") -> dict:
    """bias / MAE of each method by (nominal) true-width bucket, by distance, by tilt; and the profile's coverage.
    truth: "true" (crack.json's nominal width) or "true_open" (the heightmap's opening OPEN_BELOW_MM under the top)."""
    out: dict = {}
    on_of = {"mask": "mask", "profile": "mask", "mask_refined": "mask_refined", "profile_refined": "mask_refined",
             "profile_ortho": "mask_refined"}

    def cell(sel_rows: list[dict], m: str) -> dict:
        rr = [r for r in sel_rows if r["on"] == on_of[m] and m in r]
        v = np.array([r[m] for r in rr], float)
        tr = np.array([r[truth] for r in rr], float)
        okv = np.isfinite(v) & np.isfinite(tr)
        v = np.where(np.isfinite(tr), v, np.nan)
        s = stats(v[okv] - tr[okv])
        s["coverage"] = round(float(okv.sum() / max(np.isfinite(tr).sum(), 1)), 3) if len(v) else None
        if m.startswith("profile") and okv.any():        # the mask's own error on exactly the points the profile measured
            base = np.array([r[on_of[m]] for r in rr], float)
            s["mask_on_same_points"] = stats(base[okv] - tr[okv])
        return s

    groups = {"all": lambda r: True}
    for lo, hi in se.WIDTH_BUCKETS_MM:
        groups[f"true {lo:g}-{hi:g} mm" if hi < 99 else f"true >{lo:g} mm"] = (lambda r, lo=lo, hi=hi: lo <= r["true"] < hi)
    for dist in sorted({r["distance_m"] for r in rows}):
        groups[f"distance {dist:g} m"] = (lambda r, dist=dist: r["distance_m"] == dist)
    for tilt in sorted({r["tilt_deg"] for r in rows}):
        groups[f"tilt {tilt:g} deg"] = (lambda r, tilt=tilt: r["tilt_deg"] == tilt)
    for g, f in groups.items():
        sel = [r for r in rows if f(r)]
        out[g] = {m: cell(sel, m) for m in METHODS}
    return out


def opening_stats(root: Path, spec_name: str) -> dict:
    spec = sp.load_specimen(sp.ensure_extracted(root / "specimens", spec_name))
    out = {}
    for ln in spec.centerlines:
        d = opening_width(spec, ln) - ln.dense(0.1)[1]
        d = d[np.isfinite(d)]
        out[ln.id] = {"mean": round(float(d.mean()), 3), "median": round(float(np.median(d)), 3)}
    return out


def real_frames(root: Path) -> list[tuple[str, Path, Path, Path]]:
    out = []
    search = root / "data" / "crack_trace" / "print01_search"
    rec0 = root / "data" / "recordings" / "preflight_20261030T184653Z" / "session.json"
    for c in sorted(search.glob("stop_*_color.png")):
        out.append((f"oct30/{c.name[:7]}", c, c.with_name(c.name.replace("_color", "_depth")), rec0))
    for rec in sorted((root / "data" / "recordings").glob("*/")):
        cs, ds = sorted((rec / "color").glob("*_color.png")), sorted((rec / "depth").glob("*_depth.png"))
        if cs and ds and (rec / "session.json").is_file():
            out.append((f"recordings/{rec.name}", cs[0], ds[0], rec / "session.json"))
    return out


def real(cfg, predictor, params, scales) -> list[dict]:
    rows = []
    for tag, color, depth, session in real_frames(cfg.root):
        info = json.loads(session.read_text())
        intr, scale = info["color_intrinsics"], float(info["depth_scale_m_per_unit"])
        rgb = np.asarray(Image.open(color).convert("RGB"))
        if rgb.shape[1] != intr["width"]:
            continue
        gray = cf.to_gray(rgb)
        prob = predictor.predict_probs_multiscale(rgb, (1.0,))
        res = cf.analyse(prob, params, gray=gray, depth_u16=_read_depth_png(depth), depth_scale=scale, intrinsics=intr)
        ref = cf.refine_accepted(res, predictor.predict_probs_multiscale(rgb, tuple(scales)), params)
        lab, _ = ndimage.label(ref.accepted_mask, structure=np.ones((3, 3), int))
        for c in res.accepted:
            before = res.labels == c["id"]
            ids = np.unique(lab[before & ref.accepted_mask])
            after = np.isin(lab, ids[ids > 0]) if (ids > 0).any() else before
            mm = c.get("mm_per_px")
            row = {"frame": tag, "component": c["id"], "distance_m": c.get("depth_m"), "mm_per_px": mm}
            for key, mask in (("gate_mask", before), ("refined_mask", after)):
                r = wp.measure_widths(gray, mask, px_mm=mm, params=wp.WidthParams.from_config(cfg))
                okv = np.isfinite(r.width_px)
                s = None if mm is None else float(mm)
                row[key] = {"mask_width_px_median": round(float(np.median(r.mask_width_px)), 2) if len(r.rows) else None,
                            "mask_width_mm_median": None if s is None or not len(r.rows) else round(float(np.median(r.mask_width_px)) * s, 2),
                            "profile_width_px_median": r.summary.get("width_px_median"),
                            "profile_width_mm_median": r.summary.get("width_mm_median"),
                            "profile_width_mm_p10_p90": [r.summary.get("width_mm_p10"), r.summary.get("width_mm_p90")],
                            "profile_measured_fraction": r.summary.get("measured_fraction"),
                            "methods": r.summary.get("methods"), "reasons": r.summary.get("reasons"),
                            "dark_level": r.summary.get("dark_level"),
                            "contrast_median": round(float(np.nanmedian(r.contrast)), 1) if okv.any() else None,
                            "sigma_px_median": round(float(np.nanmedian(r.sigma_px)), 2) if np.isfinite(r.sigma_px).any() else None}
            rows.append(row)
    return rows


def to_md(doc: dict) -> str:
    md = ["# Crack width: mask against grey profile", "",
          f"`tools/width_study.py`, refine scales {doc['refine_scales']}, {doc['synthetic']['frames']} synthetic sweep frames "
          f"(specimen {doc['specimen']}), tolerance {doc['tolerance_mm']} mm. Error = measured - true mouth width, mm.", "",
          "## Synthetic (truth from crack.json)", "",
          "bias / MAE (n; share of matched points measured). `on same` = the mask's own bias / MAE on exactly the points the profile measured.", "",
          "| Group | mask | mask refined | profile on gate mask | (mask on same) | profile on refined mask | (refined mask on same) | profile + ortho on refined |",
          "|---|---|---|---|---|---|---|---|"]

    def c(s: dict, cov: bool = False) -> str:
        if not s or not s.get("n"):
            return "-"
        txt = f"{s['bias_mm']:+.2f} / {s['mae_mm']:.2f} ({s['n']}"
        return txt + (f"; {s['coverage']:.2f})" if cov and s.get("coverage") is not None else ")")

    def row(g: str, t: dict) -> str:
        return (f"| {g} | {c(t['mask'])} | {c(t['mask_refined'])} | {c(t['profile'], True)} | "
                f"{c(t['profile'].get('mask_on_same_points', {}))} | {c(t['profile_refined'], True)} | "
                f"{c(t['profile_refined'].get('mask_on_same_points', {}))} | {c(t['profile_ortho'], True)} |")

    head = md[-2:]
    for g, t in doc["synthetic"]["table"].items():
        md.append(row(g, t))
    md += ["", f"### The same against the STL's own opening {doc['synthetic']['opening_below_mm']} mm under the surface", "",
           f"The heightmap's groove is wider at the top than crack.json's nominal width (opening minus nominal: "
           f"{doc['synthetic']['opening_minus_nominal_mm']}). Groups are still by nominal width.", ""] + head
    for g, t in doc["synthetic"]["table_vs_opening"].items():
        md.append(row(g, t))
    md += ["", "## Saved real frames (flat paper prints; NO truth: values only)", "",
           "| Frame | # | distance m | gate mask: mask width mm | profile width mm (p10-p90; measured share; fit/half) | refined mask: mask width mm | profile width mm (p10-p90; measured share; fit/half) | blur sigma px |",
           "|---|---|---|---|---|---|---|---|"]
    for r in doc["real"]:
        def p(k: dict) -> str:
            lo, hi = k["profile_width_mm_p10_p90"]
            me = k.get("methods") or {}
            return f"{k['profile_width_mm_median']} ({lo}-{hi}; {k['profile_measured_fraction']}; {me.get('fit', 0)}/{me.get('half', 0)})"
        a, b = r["gate_mask"], r["refined_mask"]
        md.append(f"| {r['frame']} | {r['component']} | {r['distance_m']} | {a['mask_width_mm_median']} | {p(a)} | "
                  f"{b['mask_width_mm_median']} | {p(b)} | {b['sigma_px_median']} |")
    return "\n".join(md) + "\n"


def main(argv: list[str] | None = None) -> int:
    p = add_common_args(argparse.ArgumentParser(description=__doc__.split("\n")[0]))
    p.add_argument("--specimen", default="crack_01")
    p.add_argument("--scales", type=float, nargs="+", default=[1.0, 2.0])
    p.add_argument("--limit", type=int, default=None, help="synthetic: at most this many sweep frames")
    p.add_argument("--no-real", action="store_true")
    p.add_argument("--out", type=Path, default=None)
    args = p.parse_args(argv)
    try:
        cfg = load_config(path=args.config, root=args.root)
    except ConfigError as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_USAGE
    if not (cfg.root / "data" / "synthetic_d405" / args.specimen).is_dir():
        print(f"{TOOL}: no synthetic set for {args.specimen} (bash scripts/synthetic_benchmark.sh)", file=sys.stderr)
        return EXIT_PRECONDITION
    from crackvision.live_predictor import LivePredictor
    predictor = LivePredictor(cfg)
    params = cf.FilterParams.from_config(cfg)
    t0 = time.time()
    rows, per_frame = synthetic(cfg, predictor, params, args.specimen, args.scales, args.limit)
    real_rows = [] if args.no_real else real(cfg, predictor, params, args.scales)
    del predictor
    doc = {"schema": "crackvision.width_study/1", "specimen": args.specimen, "refine_scales": args.scales,
           "tolerance_mm": se.Criteria().tolerance_mm, "width_params": wp.WidthParams.from_config(cfg).__dict__,
           "synthetic": {"label": "synthetic", "frames": len(per_frame), "per_frame": per_frame, "table": tabulate(rows),
                         "table_vs_opening": tabulate(rows, "true_open"), "opening_below_mm": OPEN_BELOW_MM,
                         "opening_minus_nominal_mm": opening_stats(cfg.root, args.specimen)},
           "real": real_rows, "real_label": "saved real frames, no truth", "seconds": round(time.time() - t0, 1)}
    out = args.out or cfg.root / "evidence" / "perception" / "accuracy-2026-11-10"
    out.mkdir(parents=True, exist_ok=True)
    (out / "width_study.json").write_text(json.dumps(doc, indent=1, default=lambda o: list(o)) + "\n")
    md = to_md(doc)
    (out / "width_study.md").write_text(md)
    print(md)
    return EXIT_OK


if __name__ == "__main__":
    raise SystemExit(main())
