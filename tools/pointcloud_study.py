#!/usr/bin/env python3
"""Point clouds from the depth frames: export one to look at, or measure what the surface model buys.

Export (one view):
    ./env.sh python tools/pointcloud_study.py --recording data/recordings/<session> [--frames 15]
    ./env.sh python tools/pointcloud_study.py --synthetic sweep_d15_t00_r000_LA
  writes data/pointclouds/<name>/cloud.ply (colour + depth below the surface per point; open in CloudCompare,
  MeshLab or Open3D), below.png (red = below the surface, blue = above) and report.json.

Study (--study, the default):
  saved real frames  every still 848x480 recording under data/recordings (flat paper prints: nothing has a groove).
                     Surface residual and false groove candidates with ONE plane for the whole view against a
                     local surface (crackvision.pointcloud.local_surface), from 1 frame and from a fused burst.
  synthetic          plain sweep frames of the 140-frame set at 10 / 15 / 20 / 30 cm (tilt 0 and 15 deg): how much
                     of the true crack is found from one depth frame, and how much of the plain surface is called
                     a groove.
  writes evidence/perception/accuracy-2026-11-10/pointcloud_study.{json,md}.

Reads files only.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np
from scipy import ndimage

from crackvision import depth_fusion as df
from crackvision import pointcloud as pc
from crackvision.config import ConfigError, add_common_args, load_config
from crackvision.logging_setup import EXIT_OK, EXIT_USAGE
from crackvision.recording import _read_depth_png

TOOL = "pointcloud_study"


def load_recording(root: Path, frames: int) -> dict:
    doc = json.loads((root / "session.json").read_text())
    intr = doc["color_intrinsics"]
    depth = sorted((root / "depth").glob("*.png"))[:max(frames, 1)]
    color = sorted((root / "color").glob("*.png"))
    stack = np.stack([_read_depth_png(p) for p in depth])
    rgb = cv2.cvtColor(cv2.imread(str(color[0])), cv2.COLOR_BGR2RGB)
    return {"name": root.name, "stack": stack, "scale": float(doc["depth_scale_m_per_unit"]), "intr": intr, "rgb": rgb}


def load_synthetic(d: Path, name: str) -> dict:
    doc = json.loads((d / f"{name}.json").read_text())
    return {"name": name, "stack": _read_depth_png(d / f"{name}_depth.png")[None], "scale": float(doc["depth_scale_m_per_unit"]),
            "intr": doc["color_intrinsics"], "rgb": cv2.cvtColor(cv2.imread(str(d / f"{name}_color.png")), cv2.COLOR_BGR2RGB),
            "labels": cv2.imread(str(d / f"{name}_labels.png"), cv2.IMREAD_UNCHANGED),
            "depth_true": np.load(d / f"{name}_depth_true.npy")}


def analyse(view: dict, P: pc.CloudParams, frames: int | None = None) -> dict:
    """Plane and local surface of one view: the arrays and a summary."""
    stack = view["stack"] if frames is None else view["stack"][:frames]
    fb = df.fb_px_m(view["intr"]["fx"])
    fused = df.fuse_burst(stack, view["scale"], fb) if len(stack) > 1 else df.single_frame(stack[0], view["scale"], fb)
    xyz = pc.organized_cloud(fused.depth_m, view["intr"], fused.valid)
    plane = pc.fit_plane_ransac(xyz, P, sigma_m=fused.sigma_m)
    below_plane = np.where(fused.valid, plane.below_mm(np.nan_to_num(xyz)), np.nan).astype(np.float32)
    ls = pc.local_surface(fused.depth_m, fb, P, valid=fused.valid, frames=len(stack))
    g_plane, c_plane = pc.groove_candidates(below_plane, pc.noise_mm(ls), P)
    g_local, c_local = pc.groove_candidates(ls.below_mm, pc.noise_mm(ls), P)
    g_model, _ = pc.groove_candidates(ls.below_mm, ls.sigma_mm, P)
    near = np.abs(np.nan_to_num(below_plane, nan=99.0)) < 5.0                        # the surface the plane is of
    near = ndimage.binary_erosion(near, iterations=P.local_window_px // 4)             # ... away from its edges
    def rms(a: np.ndarray, m: np.ndarray) -> float | None:
        v = a[m & np.isfinite(a)]
        return round(float(np.sqrt(np.mean(v ** 2))), 4) if len(v) else None
    summary = {"frames": int(len(stack)), "distance_m": round(float(np.nanmedian(xyz[..., 2])), 4),
               "valid_fraction": round(float(fused.valid.mean()), 4), "plane_tilt_deg": round(plane.tilt_deg, 2),
               "plane_inlier_fraction": round(plane.inlier_fraction, 4),
               "residual_rms_mm_one_plane": rms(below_plane, near), "residual_rms_mm_local_surface": rms(ls.below_mm, near),
               "model_sigma_mm": round(float(np.nanmedian(ls.sigma_mm)), 4),
               "plane_px": int(near.sum()),
               "groove_px_one_plane": int((g_plane & near).sum()), "groove_components_one_plane": len(c_plane),
               "groove_px_local_surface": int((g_local & near).sum()),
               "groove_px_local_surface_model_noise_only": int((g_model & near).sum()),
               "roughness_median_mm": round(float(np.nanmedian(ls.rough_mm[near])), 4) if near.any() else None, "groove_components_local_surface": len(c_local)}
    return {"fused": fused, "xyz": xyz, "plane": plane, "below_plane": below_plane, "local": ls, "groove_plane": g_plane,
            "groove_local": g_local, "components_local": c_local, "summary": summary}


def export(view: dict, P: pc.CloudParams, out: Path, frames: int | None) -> dict:
    a = analyse(view, P, frames)
    out.mkdir(parents=True, exist_ok=True)
    n = pc.write_ply(out / "cloud.ply", a["xyz"], view["rgb"],
                     {"below_mm": a["local"].below_mm, "below_plane_mm": a["below_plane"], "sigma_mm": a["local"].sigma_mm})
    gray = cv2.cvtColor(view["rgb"], cv2.COLOR_RGB2GRAY)
    cv2.imwrite(str(out / "below.png"), pc.below_colormap(a["local"].below_mm, gray))
    cv2.imwrite(str(out / "below_one_plane.png"), pc.below_colormap(a["below_plane"], gray))
    doc = {"tool": TOOL, "view": view["name"], "points": n, **a["summary"], "components_local_surface": a["components_local"]}
    (out / "report.json").write_text(json.dumps(doc, indent=1) + "\n")
    return doc


def study_real(root: Path, P: pc.CloudParams, burst: int) -> list[dict]:
    """The 2026-10-30 search stops (one frame each, the paper print about 0.24 m away) and any still recording
    whose view is mostly one plane (at least half of the depth pixels within the plane's band)."""
    from crackvision import synth_d405 as sd
    rows = []
    intr = sd.load_intrinsics(root)
    d = root / "data" / "crack_trace" / "print01_search"
    for c in sorted(d.glob("stop_*_color.png")):
        dp = c.with_name(c.name.replace("_color", "_depth"))
        if not dp.exists():
            continue
        view = {"name": f"2026-10-30 {c.name[:7]}", "stack": _read_depth_png(dp)[None], "scale": 1e-4, "intr": intr,
                "rgb": cv2.cvtColor(cv2.imread(str(c)), cv2.COLOR_BGR2RGB)}
        rows.append({"recording": view["name"], **analyse(view, P)["summary"]})
    for s in sorted((root / "data" / "recordings").glob("*/session.json")):
        doc = json.loads(s.read_text())
        if doc.get("color_intrinsics", {}).get("width") != 848 or doc.get("frame_count", 0) < burst:
            continue
        view = load_recording(s.parent, burst)
        one = analyse(view, P, 1)["summary"]
        if one["plane_inlier_fraction"] < 0.5:
            continue
        rows.append({"recording": s.parent.name, **one})
        rows.append({"recording": s.parent.name, **analyse(view, P, burst)["summary"]})
    return rows


def study_synthetic(root: Path, P: pc.CloudParams) -> list[dict]:
    from crackvision import synth_d405 as sd
    d = root / "data" / "synthetic_d405" / "crack_01"
    rows = []
    for dist in (10, 15, 20, 30):
        for tilt in (0, 15):
            name = f"sweep_d{dist:02d}_t{tilt:02d}_r000_LA"
            if not (d / f"{name}.json").exists():
                continue
            view = load_synthetic(d, name)
            a = analyse(view, P)
            labels, zt = view["labels"], view["depth_true"].astype(np.float64)
            fb = df.fb_px_m(view["intr"]["fx"])
            crack = labels == sd.LABEL_CRACK
            plain = labels == sd.LABEL_SURFACE
            far = plain & ~cv2.dilate(crack.astype(np.uint8), np.ones((15, 15), np.uint8)).astype(bool)
            # the truth below the surface, by the same local-surface fit on the exact depth (crack left out)
            true_below = pc.local_surface(np.where(labels > 0, zt, 0.0), fb, P, exclude=crack).below_mm
            deep = crack & (np.nan_to_num(true_below) >= 1.5)
            row = {"frame": name, "distance_cm": dist, "tilt_deg": tilt, **a["summary"],
                   "deep_crack_px": int(deep.sum())}
            for key, g, below in (("one_plane", a["groove_plane"], a["below_plane"]), ("local_surface", a["groove_local"], a["local"].below_mm)):
                got = deep & np.isfinite(below)
                row[f"deep_crack_found_{key}"] = round(float((g & deep).sum()) / max(int(deep.sum()), 1), 4)
                row[f"plain_called_groove_{key}"] = round(float((g & far).sum()) / max(int(far.sum()), 1), 6)
                row[f"depth_ratio_{key}"] = (round(float(np.median(below[got] / true_below[got])), 3) if got.any() else None)
            row["deep_crack_with_depth"] = round(float((deep & a["fused"].valid).sum()) / max(int(deep.sum()), 1), 4)
            rows.append(row)
    return rows


def to_md(doc: dict) -> str:
    L = ["# Point clouds: one plane against a local surface", ""]
    if doc.get("real"):
        L += ["## Saved real frames (paper print on a desk mat; candidates within 5 mm of the dominant plane)", "",
              "| Frame | Frames | Distance m | Tilt deg | Plane inliers | Residual rms mm: one plane | local surface | noise model mm | "
              "measured roughness mm | False groove px: one plane | local surface, model noise only | local surface |",
              "|---|---|---|---|---|---|---|---|---|---|---|---|"]
        for r in doc["real"]:
            L.append(f"| {r['recording']} | {r['frames']} | {r['distance_m']} | {r['plane_tilt_deg']} | {r['plane_inlier_fraction']} | {r['residual_rms_mm_one_plane']} | "
                     f"{r['residual_rms_mm_local_surface']} | {r['model_sigma_mm']} | {r['roughness_median_mm']} | {r['groove_px_one_plane']} | "
                     f"{r['groove_px_local_surface_model_noise_only']} | {r['groove_px_local_surface']} |")
    if doc.get("synthetic"):
        L += ["", "## Synthetic, one depth frame (simulated chip depth, 5 px window)", "",
              "| Frame | Deep crack px with depth | Found: one plane | local surface | Depth ratio: one plane | local surface | "
              "Plain surface called groove: one plane | local surface |", "|---|---|---|---|---|---|---|---|"]
        for r in doc["synthetic"]:
            L.append(f"| {r['frame']} | {r['deep_crack_with_depth']} | {r['deep_crack_found_one_plane']} | {r['deep_crack_found_local_surface']} | "
                     f"{r['depth_ratio_one_plane']} | {r['depth_ratio_local_surface']} | {r['plain_called_groove_one_plane']} | "
                     f"{r['plain_called_groove_local_surface']} |")
    return "\n".join(L) + "\n"


def main(argv: list[str] | None = None) -> int:
    p = add_common_args(argparse.ArgumentParser(description=__doc__.split("\n")[0]))
    p.add_argument("--recording", type=Path, default=None, help="export: a crackvision.recording session folder")
    p.add_argument("--synthetic", default=None, help="export: a frame name of data/synthetic_d405/crack_01")
    p.add_argument("--frames", type=int, default=15, help="frames fused (recording export, and the study's burst)")
    p.add_argument("--study", action="store_true", help="the study (default when nothing is exported)")
    p.add_argument("--out", type=Path, default=None)
    args = p.parse_args(argv)
    try:
        cfg = load_config(path=args.config, root=args.root)
    except ConfigError as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_USAGE
    root = Path(cfg.root)
    P = pc.CloudParams.from_config(cfg)
    if args.recording or args.synthetic:
        view = (load_recording(args.recording, args.frames) if args.recording
                else load_synthetic(root / "data" / "synthetic_d405" / "crack_01", args.synthetic))
        out = args.out or root / "data" / "pointclouds" / view["name"]
        doc = export(view, P, out, None)
        print(json.dumps(doc, indent=1))
        print(f"{TOOL}: wrote {out}/cloud.ply ({doc['points']} points), below.png, report.json")
        return EXIT_OK
    out_dir = args.out or root / "evidence" / "perception" / "accuracy-2026-11-10"
    out_dir.mkdir(parents=True, exist_ok=True)
    doc = {"tool": TOOL, "params": P.__dict__, "real": study_real(root, P, args.frames), "synthetic": study_synthetic(root, P)}
    (out_dir / "pointcloud_study.json").write_text(json.dumps(doc, indent=1, default=float) + "\n")
    (out_dir / "pointcloud_study.md").write_text(to_md(doc))
    print(to_md(doc))
    return EXIT_OK


if __name__ == "__main__":
    sys.exit(main())
