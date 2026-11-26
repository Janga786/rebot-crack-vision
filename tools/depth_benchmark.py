#!/usr/bin/env python3
"""Depth accuracy on the specimen: bursts, view direction, and multi-view height maps against the STL truth.

Synthetic (default): renders burst views of crack_01 with crackvision.synth_d405 (plate-centred views at 10, 15, 20
and 30 cm with the stereo baseline along and across the crack; stations straight above the crack at 8 and 10 cm;
tilted views), fuses them with crackvision.depth_fusion, and scores against the specimen's own heightmap:

  burst      surface depth error of 1 frame and of the fused burst, valid depth inside the crack;
  view       how much of the main crack's floor one view measures, baseline along vs across, with the prediction of
             crackvision.groove_visibility;
  heightmap  several strategies ("one frame at 20 cm", "burst at 10 cm", "stations above the crack", ...): surface
             RMSE, groove depth recovered, depth-only detection of the crack, false groove area; and the same with
             a pose error per view (what an imperfect hand-eye calibration does).

Real (--real RUN [RUN ...]): each scripts/capture_live.py run folder is one still view of the printed specimen (all
its frames are fused); the pose comes from the four fiducial holes; the same height-map scores are printed. This is
the measurement the synthetic numbers are waiting for.

Every synthetic number rests on the simulated stereo behaviour (9x9 matcher window from librealsense's presets, the
rest assumed). Writes evidence/perception/depth-2026-11-09/depth_benchmark.{json,md}. No camera, no arm.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
import zlib
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np
from scipy import ndimage

from crackvision import depth_fusion as df
from crackvision import depth_groove as dg
from crackvision import geometry
from crackvision import groove_visibility as gv
from crackvision import specimen as sp
from crackvision.config import ConfigError, add_common_args, load_config
from crackvision.logging_setup import EXIT_OK, EXIT_PRECONDITION, EXIT_USAGE

TOOL = "depth_benchmark"
BURST = 8
STATIONS = 7
WINDOW_PX = 9                    # D400 census window (librealsense src/ds/advanced_mode/presets.cpp)
WIDTH_BUCKETS = ((0.0, 1.5), (1.5, 3.0), (3.0, 99.0))
N_UP = np.array([0.0, 0.0, 1.0])


# ---- views --------------------------------------------------------------------------------------------------

def station_points(spec: sp.Specimen, n: int) -> list[tuple[np.ndarray, np.ndarray]]:
    """n points evenly spaced along the main crack (ends excluded) with the local direction."""
    xy, _, _ = spec.centerline("main").dense(0.5)
    idx = np.linspace(0, len(xy) - 1, n + 2)[1:-1].astype(int)
    out = []
    for i in idx:
        a, b = xy[max(i - 10, 0)], xy[min(i + 10, len(xy) - 1)]
        out.append((xy[i], (b - a) / np.linalg.norm(b - a)))
    return out


def view_list(spec: sp.Specimen) -> list[dict]:
    from crackvision import synth_d405 as sd
    views = []
    for d in (0.10, 0.15, 0.20, 0.30):
        for roll, tag in ((0, "along"), (90, "across")):
            R, t = sd.look_at(spec, d, 0.0, 270.0, roll)
            views.append({"name": f"plate_d{int(d * 100):02d}_{tag}", "group": "plate", "distance_m": d, "baseline": tag, "R": R, "t": t})
    for d in (0.08, 0.10):
        for k, (pt, tang) in enumerate(station_points(spec, STATIONS)):
            for tag in ("along", "across"):
                g = tang if tag == "along" else np.array([-tang[1], tang[0]])
                R, t = gv.best_view([pt[0], pt[1], 0.0], [g[0], g[1], 0.0], N_UP, d)
                views.append({"name": f"station{k}_d{int(d * 100):02d}_{tag}", "group": "station", "distance_m": d,
                              "baseline": tag, "station": k, "R": R, "t": t})
    for az in (0, 90, 180, 270):
        R, t = sd.look_at(spec, 0.15, 20.0, float(az), 0)
        views.append({"name": f"tilt20_az{az:03d}_d15", "group": "tilt", "distance_m": 0.15, "baseline": "along", "R": R, "t": t})
    return views


def render_view(job: tuple[str, str, dict, dict, int]) -> str:
    spec_dir, out_dir, intr, view, window = job
    from crackvision import synth_d405 as sd
    spec = sp.load_specimen(Path(spec_dir))
    seed = zlib.crc32(view["name"].encode()) & 0x7FFFFFFF
    r = sd.render(spec, np.array(view["R"]), np.array(view["t"]), intrinsics=intr, depth_model=sd.DepthModel(window_px=window),
                  seed=seed, burst=BURST)
    stack = np.stack([r.depth_u16] + list(r.burst_depth_u16 or []))
    np.savez_compressed(Path(out_dir) / f"{view['name']}.npz", depth=stack, depth_true=r.depth_true_m, labels=r.labels,
                        rgb=r.rgb, R=r.R, t=r.t, scale=r.depth_scale)
    return view["name"]


def load_view(d: Path, name: str, intr: geometry.Intrinsics) -> dict:
    z = np.load(d / f"{name}.npz")
    return {"name": name, "depth": z["depth"], "depth_true": z["depth_true"], "labels": z["labels"], "rgb": z["rgb"],
            "R": z["R"], "t": z["t"], "scale": float(z["scale"]), "intr": intr}


# ---- scoring a height map against the specimen ---------------------------------------------------------------

def truth_on(hm: df.HeightMap, spec: sp.Specimen) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(true height mm, plate label, distance to the nearest crack cell mm) at the height map's cell centres."""
    xs, ys = hm.xy_centres()
    X, Y = np.meshgrid(xs, ys)
    truth = ndimage.map_coordinates(spec.heightmap, [Y / spec.grid_mm, X / spec.grid_mm], order=1, mode="nearest")
    r, c, inside = spec.xy_to_pixel(X, Y)
    lab = np.where(inside, spec.labels[r, c], 0)
    dist = ndimage.distance_transform_edt(lab != sp.LABEL_CRACK) * hm.cell_mm
    return truth.astype(np.float32), lab, dist


def score_height_map(hm: df.HeightMap, spec: sp.Specimen, P: dg.GrooveParams) -> dict:
    truth, lab, dist_crack = truth_on(hm, spec)
    feature = np.isin(lab, (sp.LABEL_CRACK, sp.LABEL_PIT, sp.LABEL_SPALL, sp.LABEL_FIDUCIAL)) | (lab == 0)
    plain = ~ndimage.binary_dilation(feature, iterations=max(1, int(round(1.5 / hm.cell_mm))))
    have = np.isfinite(hm.mean_mm)
    err = (hm.mean_mm - truth)[plain & have]
    det = dg.detect_grooves(hm, P)
    out = {"cells_with_data_fraction": round(float(have[lab > 0].mean()), 4),
           "surface_rmse_mm": round(float(np.sqrt(np.mean(err ** 2))), 4) if err.size else None,
           "surface_bias_mm": round(float(np.mean(err)), 4) if err.size else None,
           "depth_noise_mm": round(det.noise_mm, 4), "groove_threshold_mm": round(det.threshold_mm, 3)}
    for cid in ("main",) + tuple(c.id for c in spec.centerlines if c.id != "main"):
        xy, w, d = spec.centerline(cid).dense(0.5)
        est = dg.profile_along(hm, det.depth_mm, xy, w / 2)
        seen = np.isfinite(est)
        est0 = np.where(seen, est, 0.0)
        hit = dg.profile_along(hm, np.where(det.mask, 1.0, np.nan).astype(np.float32), xy, np.maximum(w / 2, 1.0))
        row = {"length_mm": round(float(0.5 * (len(xy) - 1)), 1), "with_data": round(float(seen.mean()), 4),
               "depth_ratio_median": round(float(np.median(est0 / d)), 3),
               "depth_recovered_70pct": round(float((est0 >= 0.7 * d).mean()), 4),
               "groove_confirmed_1mm": round(float((est0 >= 1.0).mean()), 4),
               "detected_length_fraction": round(float(np.isfinite(hit).mean()), 4), "by_width": {}}
        for lo, hi in WIDTH_BUCKETS:
            m = (w >= lo) & (w < hi)
            if m.sum() >= 5:
                row["by_width"][f"{lo:g}-{hi:g} mm"] = {"share_of_length": round(float(m.mean()), 3),
                                                        "depth_ratio_median": round(float(np.median(est0[m] / d[m])), 3),
                                                        "depth_recovered_70pct": round(float((est0[m] >= 0.7 * d[m]).mean()), 4),
                                                        "detected_length_fraction": round(float(np.isfinite(hit[m]).mean()), 4)}
        out[cid] = row
    false = det.mask & (dist_crack > 1.0) & (lab != sp.LABEL_FIDUCIAL) & (lab > 0)
    out["false_groove_area_mm2"] = round(float(false.sum() * hm.cell_mm ** 2), 2)
    out["detected_components"] = len(det.components)
    return out


def cell_for(views: list[dict], f_px: float, floor_mm: float) -> float:
    """A cell must hold a few depth pixels (HeightMapParams.min_points = 3): twice the coarsest view's pixel
    footprint, shared between the views."""
    foot = max(float(-(v["R"].T @ v["t"])[2]) for v in views) * 1000.0 / f_px
    return round(float(max(floor_mm, np.ceil(2.0 * foot / np.sqrt(len(views)) / 0.05 - 1e-9) * 0.05)), 2)


def frame_for_map(view: dict, n: int, fb: float, R=None, t=None) -> dict:
    f = df.single_frame(view["depth"][0], view["scale"], fb) if n == 1 else df.fuse_burst(view["depth"][:n], view["scale"], fb)
    return {"depth_m": f.depth_m, "valid": f.valid, "sigma_m": f.sigma_m, "intr": view["intr"],
            "R": view["R"] if R is None else R, "t": view["t"] if t is None else t}


def perturbed(R: np.ndarray, t: np.ndarray, rng: np.random.Generator, mm: float, deg: float) -> tuple[np.ndarray, np.ndarray]:
    """The pose with a random error: a rotation of `deg` (1 sigma per axis) about the camera, `mm` per axis."""
    w = np.radians(rng.normal(0.0, deg, 3))
    th = float(np.linalg.norm(w))
    K = np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])
    dR = np.eye(3) if th < 1e-12 else np.eye(3) + np.sin(th) / th * K + (1 - np.cos(th)) / th ** 2 * K @ K
    return dR @ R, dR @ t + rng.normal(0.0, mm * 1e-3, 3)


# ---- the three studies ---------------------------------------------------------------------------------------

def study_burst(views: dict[str, dict], fb: float) -> list[dict]:
    from crackvision import synth_d405 as sd
    rows = []
    for name, v in views.items():
        if not name.startswith("plate_"):
            continue
        row = {"view": name}
        for n in (1, 4, BURST):
            f = df.single_frame(v["depth"][0], v["scale"], fb) if n == 1 else df.fuse_burst(v["depth"][:n], v["scale"], fb)
            surf = (v["labels"] == sd.LABEL_SURFACE) & f.valid
            crack = v["labels"] == sd.LABEL_CRACK
            e = (f.depth_m[surf].astype(np.float64) - v["depth_true"][surf]) * 1000.0
            row[f"n{n}"] = {"surface_rms_mm": round(float(np.sqrt(np.mean(e ** 2))), 4),
                            "crack_pixels_with_depth": round(float(f.valid[crack].mean()), 4) if crack.any() else None,
                            "model_sigma_mm": round(float(np.median(f.sigma_m[surf]) * 1000.0), 4)}
        rows.append(row)
    return rows


def study_view(views: dict[str, dict], spec: sp.Specimen, fb: float, f_px: float, P: dg.GrooveParams, cell: float) -> list[dict]:
    xy, w, d = spec.centerline("main").dense(0.5)
    rows = []
    for name, v in views.items():
        if not name.startswith("plate_"):
            continue
        hm = df.fuse_height_map([frame_for_map(v, BURST, fb)], (0.0, 0.0, spec.length_mm, spec.width_mm),
                                df.HeightMapParams(cell_mm=cell_for([v], f_px, cell)))
        depth = dg.depth_below_surface(hm, P)
        est = dg.profile_along(hm, depth, xy, w / 2)
        est0 = np.where(np.isfinite(est), est, 0.0)
        rep = gv.centerline_report(xy, w, d, v["R"], v["t"], f_px)
        ok = est0 >= 0.7 * d
        rows.append({"view": name, "cell_mm": hm.cell_mm, "predicted_measurable_length_fraction": rep["measurable_length_fraction"],
                     "floor_seen_by_both_fraction_mean": rep["floor_seen_by_both_fraction_mean"],
                     "depth_recovered_70pct": round(float(ok.mean()), 4),
                     "agreement": round(float((ok == rep["measurable"]).mean()), 4),
                     "depth_ratio_median": round(float(np.median(est0 / d)), 3)})
    return rows


def study_limits(f_px: float) -> list[dict]:
    """Geometry only: the narrowest rectangular groove whose floor the camera can measure (five pixels of floor
    seen by both imagers), straight above the groove and 20 mm to the side of it."""
    rows = []
    for d_m in (0.07, 0.10, 0.15, 0.20, 0.30):
        row = {"distance_m": d_m, "mm_per_px": round(d_m * 1000.0 / f_px, 3)}
        for depth in (3.0, 9.0):
            row[f"depth_{depth:g}mm"] = {
                "above_baseline_along": round(gv.min_measurable_width_mm(depth, d_m, f_px, False), 2),
                "above_baseline_across": round(gv.min_measurable_width_mm(depth, d_m, f_px, True), 2),
                "20mm_aside_baseline_along": round(gv.min_measurable_width_mm(depth, d_m, f_px, False, offset_across_mm=20.0), 2)}
        rows.append(row)
    return rows


def strategies(views: dict[str, dict]) -> dict[str, list[tuple[str, int]]]:
    st = lambda d, tag: [(f"station{k}_d{d:02d}_{tag}", BURST) for k in range(STATIONS)]   # noqa: E731
    return {
        "1 frame, plate view 30 cm": [("plate_d30_along", 1)],
        "1 frame, plate view 20 cm": [("plate_d20_along", 1)],
        f"{BURST}-frame burst, plate view 20 cm": [("plate_d20_along", BURST)],
        "1 frame, plate view 10 cm": [("plate_d10_along", 1)],
        f"{BURST}-frame burst, plate view 10 cm, baseline along": [("plate_d10_along", BURST)],
        f"{BURST}-frame burst, plate view 10 cm, baseline across": [("plate_d10_across", BURST)],
        "4 tilted views 20 deg at 15 cm, bursts": [(f"tilt20_az{a:03d}_d15", BURST) for a in (0, 90, 180, 270)],
        f"{STATIONS} stations above the crack at 10 cm, baseline along, bursts": st(10, "along"),
        f"{STATIONS} stations above the crack at 10 cm, baseline across, bursts": st(10, "across"),
        f"{STATIONS} stations above the crack at 8 cm, baseline along, bursts": st(8, "along"),
        f"{STATIONS} stations at 10 cm, baseline along, 1 frame each": [(f"station{k}_d10_along", 1) for k in range(STATIONS)],
    }


def study_heightmap(views: dict[str, dict], spec: sp.Specimen, fb: float, f_px: float, P: dg.GrooveParams, cell: float) -> list[dict]:
    rows = []
    extent = (0.0, 0.0, spec.length_mm, spec.width_mm)
    for label, parts in strategies(views).items():
        if any(n not in views for n, _ in parts):
            continue
        c = cell_for([views[n] for n, _ in parts], f_px, cell)
        hm = df.fuse_height_map([frame_for_map(views[n], k, fb) for n, k in parts], extent, df.HeightMapParams(cell_mm=c))
        rows.append({"strategy": label, "views": len(parts), "pose": "true", "cell_mm": c, **score_height_map(hm, spec, P)})
    label = f"{STATIONS} stations above the crack at 10 cm, baseline along, bursts"
    parts = strategies(views)[label]
    if all(n in views for n, _ in parts):
        c = cell_for([views[n] for n, _ in parts], f_px, cell)
        for mm, deg in ((0.5, 0.2), (1.0, 0.5), (2.0, 1.0)):
            for snap in (False, True):
                rng = np.random.default_rng(11)
                frames = []
                for n, k in parts:
                    Rp, tp = perturbed(views[n]["R"], views[n]["t"], rng, mm, deg)
                    fr = frame_for_map(views[n], k, fb, Rp, tp)
                    frames.append(df.snap_to_plane(fr) if snap else fr)
                hm = df.fuse_height_map(frames, extent, df.HeightMapParams(cell_mm=c))
                rows.append({"strategy": label, "views": len(parts), "cell_mm": c,
                             "pose": f"error {mm} mm, {deg} deg per view" + (", snapped to the plane" if snap else ""),
                             **score_height_map(hm, spec, P)})
    return rows


ABOVE_TOP_MM = 5.0        # nothing on the plate is above its top: points higher are an occluder (finger, hand, cable)
BELOW_FLOOR_MM = 3.0      # ... or deeper than the deepest groove + this: the table / the side wall past the edge


def off_surface_band(fr: dict, spec: sp.Specimen) -> tuple[dict, int]:
    """Real frames only (2026-11-12): invalidate depth that cannot be the plate's top or its grooves in the
    registered plate frame. On the 11-11 frames a few cells along the plate's edge read the table 15 mm below (or an
    occluder above) and turned a ~0.5 mm surface RMSE into 4-18 mm, and groove-depth ratios into 60x."""
    pts, flat, _cos = df.plane_points_mm(fr["depth_m"], fr["valid"], fr["intr"], fr["R"], fr["t"])
    deepest = float(np.max(spec.depth_gt_mm)) if np.size(spec.depth_gt_mm) else 15.0
    bad = (pts[:, 2] > ABOVE_TOP_MM) | (pts[:, 2] < -(deepest + BELOW_FLOOR_MM))
    if not bad.any():
        return fr, 0
    valid = np.array(fr["valid"], copy=True)
    valid.flat[flat[bad]] = False
    return {**fr, "valid": valid}, int(bad.sum())


def study_real(runs: list[Path], spec: sp.Specimen, P: dg.GrooveParams, cell: float, limit: int) -> list[dict]:
    from PIL import Image
    from crackvision import specimen_eval as se
    from crackvision.recording import _read_depth_png
    frames, rows = [], []
    for run in runs:
        session = json.loads((run / "session.json").read_text())
        ci = session["color_intrinsics"]
        intr = geometry.Intrinsics.from_stream_dict({"width": ci["width"], "height": ci["height"], "intrinsics": ci})
        scale = float(session["depth_scale_m_per_unit"])
        fb = df.fb_px_m(ci["fx"])
        dfiles = sorted((run / "depth").glob("*_depth.png"))[:limit]
        cfiles = sorted((run / "color").glob("*_color.png"))
        if not dfiles or not cfiles:
            rows.append({"run": str(run), "error": "no frames"})
            continue
        stack = np.stack([_read_depth_png(f) for f in dfiles])
        fused = df.fuse_burst(stack, scale, fb)
        rgb = np.asarray(Image.open(cfiles[len(cfiles) // 2]).convert("RGB"))
        try:
            reg = se.register_plate(rgb, fused.as_u16(scale), scale, intr, spec)
        except se.RegistrationError as exc:
            rows.append({"run": str(run), "frames": len(stack), "error": f"registration failed: {exc}"})
            continue
        fr = {"depth_m": fused.depth_m, "valid": fused.valid, "sigma_m": fused.sigma_m, "intr": intr, "R": reg.R, "t": reg.t}
        fr = df.snap_to_plane(fr)
        fr, dropped = off_surface_band(fr, spec)
        c1 = cell_for([fr], 0.5 * (intr.fx + intr.fy), cell)
        hm = df.fuse_height_map([fr], (0.0, 0.0, spec.length_mm, spec.width_mm), df.HeightMapParams(cell_mm=c1))
        frames.append(fr)
        centre = -(reg.R.T @ reg.t)
        rows.append({"run": str(run), "frames": len(stack), "resolution": f"{ci['width']}x{ci['height']}", "cell_mm": c1,
                     "plane_snap": fr.get("snap"), "off_surface_points_dropped": dropped,
                     "camera_height_m": round(float(centre[2]), 4), "reproj_px_rms": round(reg.reproj_px_rms, 3),
                     **score_height_map(hm, spec, P)})
    if len(frames) > 1:
        f_px = 0.5 * (frames[0]["intr"].fx + frames[0]["intr"].fy)
        hm = df.fuse_height_map(frames, (0.0, 0.0, spec.length_mm, spec.width_mm),
                                df.HeightMapParams(cell_mm=cell_for(frames, f_px, cell)))
        rows.append({"run": f"all {len(frames)} registered runs fused", **score_height_map(hm, spec, P)})
    return rows


# ---- output --------------------------------------------------------------------------------------------------

def to_md(doc: dict) -> str:
    L = ["# Depth benchmark on the specimen", "", f"`tools/depth_benchmark.py`, label: **{doc['label']}**. "
         f"Height-map cell {doc['cell_mm']} mm, bursts of {BURST}, matcher window {doc.get('window_px', '-')} px.", ""]
    if doc.get("limits"):
        L += ["## Narrowest groove with a measurable floor (geometry; five floor pixels assumed)", "",
              "| Distance | mm/px | 3 mm deep: above, baseline along | above, baseline across | 20 mm aside | 9 mm deep: above, baseline along | above, baseline across | 20 mm aside |",
              "|---|---|---|---|---|---|---|---|"]
        for r in doc["limits"]:
            a, b = r["depth_3mm"], r["depth_9mm"]
            L.append(f"| {r['distance_m']} m | {r['mm_per_px']} | {a['above_baseline_along']} mm | {a['above_baseline_across']} | {a['20mm_aside_baseline_along']} | "
                     f"{b['above_baseline_along']} mm | {b['above_baseline_across']} | {b['20mm_aside_baseline_along']} |")
        L.append("")
    if doc.get("burst"):
        L += ["## Burst averaging (plate-centred views)", "",
              "| View | surface depth rms mm: 1 frame | 4 frames | 8 frames | crack pixels with depth: 1 | 8 |", "|---|---|---|---|---|---|"]
        for r in doc["burst"]:
            L.append(f"| {r['view']} | {r['n1']['surface_rms_mm']} | {r['n4']['surface_rms_mm']} | {r[f'n{BURST}']['surface_rms_mm']} | "
                     f"{r['n1']['crack_pixels_with_depth']} | {r[f'n{BURST}']['crack_pixels_with_depth']} |")
        L.append("")
    if doc.get("view"):
        L += ["## One view: how much of the main crack's floor is measured", "",
              "| View | predicted measurable length (geometry) | depth recovered to 70 % (simulated camera) | agreement | median depth ratio |",
              "|---|---|---|---|---|"]
        for r in doc["view"]:
            L.append(f"| {r['view']} | {r['predicted_measurable_length_fraction']} | {r['depth_recovered_70pct']} | {r['agreement']} | {r['depth_ratio_median']} |")
        L.append("")
    for key, title in (("heightmap", "Height-map strategies"), ("real", "Real captures")):
        if not doc.get(key):
            continue
        L += [f"## {title}", "",
              "| Strategy | pose | cell mm | surface RMSE mm | main: cross-sections with data | main: depth ratio | main: depth >= 70 % | main: detected length | branch: detected | false groove mm² |",
              "|---|---|---|---|---|---|---|---|---|---|"]
        for r in doc[key]:
            if "error" in r:
                L.append(f"| {r.get('run')} | - | - | {r['error']} | | | | | | |")
                continue
            br = [r[k]["detected_length_fraction"] for k in r if isinstance(r[k], dict) and k != "main" and "detected_length_fraction" in r[k]]
            L.append(f"| {r.get('strategy', r.get('run'))} | {r.get('pose', 'fiducials')} | {r.get('cell_mm', '-')} | {r['surface_rmse_mm']} | {r['main']['with_data']} | {r['main']['depth_ratio_median']} | "
                     f"{r['main']['depth_recovered_70pct']} | {r['main']['detected_length_fraction']} | "
                     f"{round(float(np.mean(br)), 3) if br else '-'} | {r['false_groove_area_mm2']} |")
        L.append("")
    return "\n".join(L) + "\n"


def main(argv: list[str] | None = None) -> int:
    p = add_common_args(argparse.ArgumentParser(description=__doc__.split("\n")[0]))
    p.add_argument("--specimen", default="crack_01")
    p.add_argument("--real", type=Path, nargs="+", default=None, help="capture-run folders of the printed specimen (one still view each)")
    p.add_argument("--cell-mm", type=float, default=0.25)
    p.add_argument("--window-px", type=int, default=WINDOW_PX, help="simulated matcher window (synthetic only)")
    p.add_argument("--limit", type=int, default=60, help="--real: frames fused per run")
    p.add_argument("--workers", type=int, default=8)
    p.add_argument("--rerender", action="store_true")
    p.add_argument("--tag", default=None)
    p.add_argument("--out", type=Path, default=None)
    args = p.parse_args(argv)
    try:
        cfg = load_config(path=args.config, root=args.root)
        spec = sp.load_specimen(sp.ensure_extracted(cfg.root / "specimens", args.specimen))
    except (ConfigError, sp.SpecimenError) as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_USAGE
    root = cfg.root
    P = dg.GrooveParams.from_config(cfg)
    out = args.out or root / "evidence" / "perception" / "depth-2026-11-09"
    out.mkdir(parents=True, exist_ok=True)
    stem = "depth_benchmark" + (f"_{args.tag}" if args.tag else "")
    if args.real:
        missing = [r for r in args.real if not (r / "session.json").is_file()]
        if missing:
            print(f"{TOOL}: not a capture run (no session.json): {missing[0]}", file=sys.stderr)
            return EXIT_PRECONDITION
        doc = {"schema": "crackvision.depth_benchmark/1", "label": "saved real frames", "cell_mm": args.cell_mm,
               "real": study_real(args.real, spec, P, args.cell_mm, args.limit)}
        stem += "_real"
    else:
        from crackvision import synth_d405 as sd
        intr_d = sd.load_intrinsics(root)
        intr = geometry.Intrinsics.from_stream_dict({"width": intr_d["width"], "height": intr_d["height"], "intrinsics": intr_d})
        fb = df.fb_px_m(intr_d["fx"])
        cache = root / "data" / "synthetic_d405" / f"{args.specimen}_depth_w{args.window_px}"
        cache.mkdir(parents=True, exist_ok=True)
        vl = view_list(spec)
        todo = [v for v in vl if args.rerender or not (cache / f"{v['name']}.npz").is_file()]
        if todo:
            t0 = time.monotonic()
            jobs = [(str(spec.dir), str(cache), intr_d, {**v, "R": v["R"].tolist(), "t": v["t"].tolist()}, args.window_px) for v in todo]
            with ProcessPoolExecutor(max_workers=args.workers) as ex:
                for name in ex.map(render_view, jobs):
                    pass
            print(f"rendered {len(todo)} views x {BURST} depth frames in {time.monotonic() - t0:.0f} s -> {cache}")
        views = {v["name"]: load_view(cache, v["name"], intr) for v in vl}
        doc = {"schema": "crackvision.depth_benchmark/1", "label": "synthetic", "cell_mm": args.cell_mm,
               "window_px": args.window_px, "burst_frames": BURST, "groove_params": P.__dict__,
               "limits": study_limits(0.5 * (intr.fx + intr.fy)),
               "burst": study_burst(views, fb),
               "view": study_view(views, spec, fb, 0.5 * (intr.fx + intr.fy), P, args.cell_mm),
               "heightmap": study_heightmap(views, spec, fb, 0.5 * (intr.fx + intr.fy), P, args.cell_mm)}
    (out / f"{stem}.json").write_text(json.dumps(doc, indent=1) + "\n")
    md = to_md(doc)
    (out / f"{stem}.md").write_text(md)
    print(md)
    print(f"wrote {out / (stem + '.md')}")
    return EXIT_OK


if __name__ == "__main__":
    raise SystemExit(main())
