#!/usr/bin/env python3
"""Can stereo see the groove floor? Image matchers on a true left/right pair, against the simulated chip depth.

Synthetic (default): for each view of the specimen a rectified left/right pair is ray-traced
(crackvision.synth_d405.render_pair) at several exposures. On it:

  chip (simulated)   synth_d405.simulate_depth: the model the 2026-11-05/09 reports used (an assumption)
  sgbm               OpenCV semi-global matching on the normally exposed pair: an image matcher of the chip's kind
  plane x1/x4/x8     crackvision.stereo.match_plane_residual on the pair at 1x, 4x, 8x exposure
  plane merged       the three merged per pixel (stereo.merge_results)

scored on the crack pixels that are truly deeper than --deep-mm under the surface (how many get a value, how deep
they read against the truth) and on the plain surface (how often a groove is invented).

Real (--real DIR): a capture made by scripts/capture_stereo.py (left/right image bursts at several exposures + the
camera's own depth). There is no truth: the tool reports what each matcher measures under the crack mask (the model's
accepted components on the left image, or --dark-mask) and writes pictures.

Writes evidence/perception/accuracy-2026-11-10/stereo_groove[_<tag>].{json,md}. Reads files only.
"""

from __future__ import annotations

import argparse
import json
import sys
import zlib
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import cv2
import numpy as np

from crackvision import specimen as sp
from crackvision import stereo as st
from crackvision.config import ConfigError, add_common_args, load_config
from crackvision.logging_setup import EXIT_OK, EXIT_USAGE

TOOL = "stereo_groove_study"
EXPOSURES = (1.0, 4.0, 8.0)
FLAT_LINE = {"kind": "tape", "p0": [28.0, 86.0], "p1": [112.0, 80.0], "width_mm": 12.0, "seam_mm": 2.5}
"""A flat dark line as wide as the crack, on the plate in every view: what a printed or painted line looks like."""
CHIP_WINDOW = 9


def view_list(spec: sp.Specimen) -> list[dict]:
    from crackvision import synth_d405 as sd
    out = []
    for d, roll, tag in ((0.08, 0, "along"), (0.10, 0, "along"), (0.10, 90, "across"), (0.15, 0, "along")):
        R, t = sd.look_at(spec, d, 0.0, 270.0, roll)
        out.append({"name": f"d{int(d * 100):02d}_{tag}", "distance_m": d, "baseline": tag, "R": R, "t": t})
    return out


def render_job(job: tuple[str, str, dict, float, int]) -> str:
    spec_dir, out_dir, view, exposure, frames = job
    from crackvision import synth_d405 as sd
    spec = sp.load_specimen(Path(spec_dir))
    name = f"{view['name']}_x{int(exposure)}_n{frames}"
    seed = zlib.crc32(view["name"].encode()) & 0x7FFFFFFF
    left, right = sd.render_pair(spec, np.array(view["R"]), np.array(view["t"]),
                                 scene=sd.SceneConfig(exposure=exposure, negatives=[dict(FLAT_LINE)]),
                                 depth_model=sd.DepthModel(window_px=CHIP_WINDOW), seed=seed, frames=frames)
    np.savez_compressed(Path(out_dir) / f"{name}.npz", left=left.rgb, right=right, depth=left.depth_u16,
                        depth_true=left.depth_true_m, labels=left.labels, scale=left.depth_scale,
                        intr=json.dumps(left.intrinsics))
    return name


def sgbm_disparity(left: np.ndarray, right: np.ndarray, d_lo: float, d_hi: float, block: int = 5) -> tuple[np.ndarray, np.ndarray]:
    L = np.clip(st.to_gray(left), 0, 255).astype(np.uint8)
    R = np.clip(st.to_gray(right), 0, 255).astype(np.uint8)
    dmin = max(int(np.floor(d_lo)) - 2, 0)
    nd = int(np.ceil((d_hi + 2 - dmin) / 16.0)) * 16
    m = cv2.StereoSGBM_create(minDisparity=dmin, numDisparities=nd, blockSize=block, P1=8 * block * block,
                              P2=32 * block * block, uniquenessRatio=5, disp12MaxDiff=1, mode=cv2.STEREO_SGBM_MODE_HH)
    d = m.compute(L, R).astype(np.float32) / 16.0
    return d, d > dmin


def score(below: np.ndarray, valid: np.ndarray, true_below: np.ndarray, crack: np.ndarray, surface: np.ndarray,
          deep_mm: float, flat_line: np.ndarray) -> dict:
    deep = crack & (true_below >= deep_mm)
    c, s, f = deep & valid, surface & valid, flat_line & valid
    out = {"deep_pixels": int(deep.sum()), "deep_measured": round(float(c.sum()) / max(int(deep.sum()), 1), 3),
           "surface_measured": round(float(s.sum()) / max(int(surface.sum()), 1), 3),
           "flat_line_pixels": int(flat_line.sum()),
           "flat_line_measured": round(float(f.sum()) / max(int(flat_line.sum()), 1), 3),
           "flat_line_reads_groove": round(float((below[f] >= 1.0).sum()) / max(int(flat_line.sum()), 1), 4)}
    if c.any():
        e = below[c] - true_below[c]
        out |= {"depth_ratio": round(float(np.median(below[c] / true_below[c])), 3),
                "error_median_mm": round(float(np.median(e)), 3),
                "within_1mm_of_measured": round(float((np.abs(e) < 1.0).mean()), 3),
                "within_1mm_of_all": round(float((np.abs(e) < 1.0).sum()) / int(deep.sum()), 3),
                "reads_groove_of_all": round(float((below[c] >= 1.0).sum()) / int(deep.sum()), 3),
                "below_p90_mm": round(float(np.percentile(below[c], 90)), 3),
                "true_p90_mm": round(float(np.percentile(true_below[deep], 90)), 3)}
    if s.any():
        out |= {"surface_rms_mm": round(float(np.sqrt(np.mean(below[s] ** 2))), 3),
                "surface_false_groove": round(float((below[s] >= 1.0).sum()) / int(surface.sum()), 5)}
    return out


def study_view(d: Path, view: dict, P: st.StereoParams, deep_mm: float, frames: int) -> list[dict]:
    from crackvision import synth_d405 as sd
    z = {x: np.load(d / f"{view['name']}_x{int(x)}_n{frames}.npz") for x in EXPOSURES}
    base = z[1.0]
    intr = json.loads(str(base["intr"]))
    fb = intr["fx"] * sd.DepthModel().baseline_m
    labels, zt = base["labels"], base["depth_true"].astype(np.float64)
    chip = base["depth"].astype(np.float64) * float(base["scale"])
    on_plate = np.isin(labels, (sd.LABEL_SURFACE, sd.LABEL_CRACK, sd.LABEL_PIT, sd.LABEL_SPALL, sd.LABEL_TAPE_SEAM))
    plane = st.plane_from_depth(chip, intr, fb, mask=labels == sd.LABEL_SURFACE)
    true_below = plane.below_mm((fb / zt).astype(np.float32))
    crack = labels == sd.LABEL_CRACK
    near = cv2.dilate(crack.astype(np.uint8), np.ones((15, 15), np.uint8)).astype(bool)
    surface = (labels == sd.LABEL_SURFACE) & ~near
    flat_line = labels == sd.LABEL_TAPE_SEAM
    roi = st.dark_line_mask(base["left"]) & on_plate
    rows = []

    def add(method: str, below: np.ndarray, valid: np.ndarray, extra: dict | None = None) -> None:
        rows.append({"view": view["name"], "distance_m": view["distance_m"], "baseline": view["baseline"],
                     "frames": frames, "method": method, **score(below, valid, true_below, crack, surface, deep_mm, flat_line),
                     **(extra or {})})

    with np.errstate(divide="ignore", invalid="ignore"):
        add("chip (simulated)", plane.below_mm(np.where(chip > 0, fb / chip, 1.0).astype(np.float32)), chip > 0)
    d_s, ok_s = sgbm_disparity(base["left"], base["right"], fb / (zt.max() + 0.002), fb / max(zt.min() - 0.002, 0.03))
    add("sgbm x1", plane.below_mm(np.where(ok_s, d_s, 1.0)), ok_s)
    res = []
    for x in EXPOSURES:
        r = st.match_plane_residual(z[x]["left"], z[x]["right"], plane, P, roi=roi)
        res.append(r)
        why = np.bincount(r.reason[crack & (true_below >= deep_mm)], minlength=6)
        add(f"plane x{int(x)}", np.nan_to_num(r.below_mm), r.valid,
            {"reasons": {st.REASONS[i]: round(float(why[i]) / max(int(why.sum()), 1), 3) for i in range(6) if why[i]}})
    m = st.merge_results(res)
    add("plane merged", np.nan_to_num(m.below_mm), m.valid)
    return rows


# ---- a real capture --------------------------------------------------------------------------------------------

def load_capture(root: Path) -> tuple[dict, list[dict]]:
    doc = json.loads((root / "session.json").read_text())
    sets = []
    for s in doc["sets"]:
        d = root / s["name"]
        lefts = sorted(d.glob("left_*.png"))
        sets.append({**s, "left": st.mean_image([cv2.imread(str(p), cv2.IMREAD_UNCHANGED) for p in lefts]),
                     "right": st.mean_image([cv2.imread(str(p), cv2.IMREAD_UNCHANGED) for p in sorted(d.glob("right_*.png"))]),
                     "depth": np.stack([cv2.imread(str(p), cv2.IMREAD_UNCHANGED) for p in sorted(d.glob("depth_*.png"))])
                     if list(d.glob("depth_*.png")) else None, "n": len(lefts)})
    return doc, sets


RING_INNER_PX, RING_OUTER_PX = 8, 40     # the local surface around the crack: this far from its pixels
RING_DEPTH_TOL_M = 0.005                 # ... and within this of the ring's median depth (not the table beside the plate)


def surface_ring(masks: dict, shape: tuple[int, int]) -> np.ndarray:
    """Pixels 8-40 px from the crack components (the accepted ones when there are any): the plate around the crack.
    2026-11-12: with the camera on the arm at 20-30 cm the table fills most of the image, and a plane fitted to the
    whole depth image is the TABLE, 15 mm under the plate top; the groove must be measured against the plate."""
    acc = [m for k, m in masks.items() if "(accepted)" in k] or list(masks.values())
    if not acc:
        return np.zeros(shape, bool)
    u = np.zeros(shape, np.uint8)
    for m in acc:
        u |= m.astype(np.uint8)
    k_in = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * RING_INNER_PX + 1,) * 2)
    k_out = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * RING_OUTER_PX + 1,) * 2)
    return (cv2.dilate(u, k_out) > 0) & ~(cv2.dilate(u, k_in) > 0)


def study_real(root: Path, cfg, P: st.StereoParams, out_dir: Path, dark_mask: bool, tag: str,
               plane_mode: str = "local") -> dict:
    from crackvision import depth_fusion as df
    doc, sets = load_capture(root)
    intr = doc["intrinsics"]
    fb = float(intr["fx"]) * float(doc["baseline_m"])
    ref = next((s for s in sets if s["depth"] is not None), None)
    if ref is None:
        raise ValueError("no set with depth frames: the surface plane comes from the camera's own depth")
    fused = df.fuse_burst(ref["depth"], float(doc["depth_scale"]), fb)
    base = min(sets, key=lambda s: abs(float(np.median(s["left"])) - 128.0))        # the best-exposed set
    if dark_mask:
        g = cv2.GaussianBlur(base["left"], (0, 0), 1.0)
        bg = cv2.medianBlur(np.clip(g, 0, 255).astype(np.uint8), 31).astype(np.float32)
        masks = {"dark": (bg - g) > 0.35 * bg}
    else:
        from crackvision import crack_filter as cf
        from crackvision.live_predictor import LivePredictor
        rgb = np.repeat(np.clip(base["left"], 0, 255).astype(np.uint8)[..., None], 3, axis=2)
        prob = LivePredictor(cfg).predict_probs(rgb)
        fr = cf.analyse(prob, cf.FilterParams.from_config(cfg), gray=cf.to_gray(rgb), depth_u16=fused.as_u16(float(doc["depth_scale"])),
                        depth_scale=float(doc["depth_scale"]), intrinsics=intr)
        masks = {f"component {c['id']} ({'accepted' if c['accepted'] else 'rejected: ' + ','.join(c['reject_reasons'])})":
                 fr.component_mask(c["id"]) for c in fr.components}
    plane_info = {"mode": "global", "pixels": int((fused.depth_m > 0).sum())}
    plane = None
    if plane_mode == "local":
        ring = surface_ring(masks, fused.depth_m.shape) & (fused.depth_m > 0)
        if ring.any():      # the main crack starts at the plate edge: keep the ring off the table 15 mm below
            med = float(np.median(fused.depth_m[ring]))
            ring &= np.abs(fused.depth_m - med) <= RING_DEPTH_TOL_M
        if int(ring.sum()) >= 500:
            try:
                plane = st.plane_from_depth(fused.depth_m, intr, fb, mask=ring)
                plane_info = {"mode": "local ring around the crack", "pixels": int(ring.sum()),
                              "ring_px": [RING_INNER_PX, RING_OUTER_PX]}
            except ValueError:
                plane = None
        if plane is None:
            plane_info["note"] = "too little depth around the crack for a local plane: the whole image was used"
    if plane is None:
        plane = st.plane_from_depth(fused.depth_m, intr, fb)
    with np.errstate(divide="ignore", invalid="ignore"):
        chip_below = plane.below_mm(np.where(fused.valid, fb / np.maximum(fused.depth_m, 1e-6), 1.0).astype(np.float32))
    results = [st.match_plane_residual(s["left"], s["right"], plane, P) for s in sets]
    merged = st.merge_results(results)
    rows = []
    for name, m in masks.items():
        cv_ = fused.valid & m
        row = {"mask": name, "pixels": int(m.sum()),
               "chip": {"measured_fraction": round(float(cv_.sum()) / max(int(m.sum()), 1), 3),
                        "below_median_mm": round(float(np.median(chip_below[cv_])), 3) if cv_.any() else None,
                        "below_p90_mm": round(float(np.percentile(chip_below[cv_], 90)), 3) if cv_.any() else None}}
        for s, r in zip(sets, results):
            row[s["name"]] = st.summarise(r, m)
        row["merged"] = st.summarise(merged, m)
        rows.append(row)
    vis = np.clip(np.nan_to_num(merged.below_mm) / P.max_depth_below_mm, 0, 1)
    pic = cv2.applyColorMap((vis * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
    pic[~merged.valid] = (np.clip(base["left"], 0, 255).astype(np.uint8)[..., None] // 2)[~merged.valid]
    cv2.imwrite(str(out_dir / f"stereo_groove_{tag}_below.png"), pic)
    return {"capture": str(root), "plane_distance_m": round(plane.rho_m, 4), "plane": plane_info,
            "sets": [{"name": s["name"], "exposure_us": s.get("exposure_us"), "frames": s["n"],
                      "left_median_grey": round(float(np.median(s["left"])), 1)} for s in sets], "masks": rows}


# ---- report ---------------------------------------------------------------------------------------------------

def to_md(doc: dict) -> str:
    L = ["# Stereo on the groove: image matchers against the simulated chip", ""]
    if "rows" in doc:
        L += [f"Synthetic, specimen `{doc['specimen']}`, rectified pairs at exposures {list(EXPOSURES)}; crack pixels truly "
              f"deeper than {doc['deep_mm']} mm. `depth ratio` = measured / true depth under the surface (median over the "
              "pixels that got a value); `reads groove` = share of all deep pixels that read at least 1 mm deep.", "",
              "| View | Frames | Method | Deep px measured | Depth ratio | Within 1 mm (of all) | Reads groove (of all) | "
              "p90 measured / true mm | Surface rms mm | Surface false groove | Flat dark line: measured / reads groove |",
              "|---|---|---|---|---|---|---|---|---|---|---|"]
        for r in doc["rows"]:
            L.append(f"| {r['view']} | {r['frames']} | {r['method']} | {r['deep_measured']:.2f} | {r.get('depth_ratio', '-')} | "
                     f"{r.get('within_1mm_of_all', '-')} | {r.get('reads_groove_of_all', '-')} | "
                     f"{r.get('below_p90_mm', '-')} / {r.get('true_p90_mm', '-')} | {r.get('surface_rms_mm', '-')} | "
                     f"{r.get('surface_false_groove', '-')} | {r['flat_line_measured']} / {r['flat_line_reads_groove']} |")
        L += ["", "Why a deep pixel got no value from the plane matcher (share of deep pixels):", ""]
        for r in doc["rows"]:
            if "reasons" in r:
                L.append(f"- {r['view']} n{r['frames']} {r['method']}: {r['reasons']}")
    if "real" in doc:
        rd = doc["real"]
        L += ["", f"## Real capture `{rd['capture']}` (no truth; plane {rd['plane_distance_m']} m away)", "",
              "Sets: " + ", ".join(f"{s['name']} ({s['frames']} frames, median grey {s['left_median_grey']})" for s in rd["sets"]), ""]
        for m in rd["masks"]:
            L.append(f"- **{m['mask']}** ({m['pixels']} px): chip {m['chip']}; " +
                     "; ".join(f"{k} {v}" for k, v in m.items() if k not in ("mask", "pixels", "chip")))
    return "\n".join(L) + "\n"


def main(argv: list[str] | None = None) -> int:
    p = add_common_args(argparse.ArgumentParser(description=__doc__.split("\n")[0]))
    p.add_argument("--specimen", default="crack_01")
    p.add_argument("--real", type=Path, default=None, help="a scripts/capture_stereo.py capture folder")
    p.add_argument("--dark-mask", action="store_true", help="--real: mask = dark lines, without the crack model")
    p.add_argument("--plane", choices=("local", "global"), default="local",
                   help="--real: the surface the groove is measured against: a ring of plate around the crack (default) "
                        "or the dominant plane of the whole depth image (the 2026-11-10 behaviour; wrong when the table "
                        "fills the view)")
    p.add_argument("--deep-mm", type=float, default=1.5)
    p.add_argument("--burst", type=int, default=8, help="also score the mean of this many frames (first 10 cm view)")
    p.add_argument("--workers", type=int, default=8)
    p.add_argument("--rerender", action="store_true")
    p.add_argument("--tag", default=None)
    p.add_argument("--out", type=Path, default=None)
    args = p.parse_args(argv)
    try:
        cfg = load_config(path=args.config, root=args.root)
    except ConfigError as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_USAGE
    root = Path(cfg.root)
    out_dir = args.out or root / "evidence" / "perception" / "accuracy-2026-11-10"
    out_dir.mkdir(parents=True, exist_ok=True)
    P = st.StereoParams.from_config(cfg)
    doc: dict = {"tool": TOOL, "params": P.__dict__}
    if args.real:
        doc["real"] = study_real(args.real, cfg, P, out_dir, args.dark_mask, args.tag or args.real.name, args.plane)
    else:
        spec_dir = sp.ensure_extracted(root / "specimens", args.specimen)
        spec = sp.load_specimen(spec_dir)
        cache = root / "data" / "synthetic_d405" / "stereo_pairs"
        cache.mkdir(parents=True, exist_ok=True)
        views = view_list(spec)
        wanted = [(v, x, 1) for v in views for x in EXPOSURES]
        if args.burst > 1:
            wanted += [(views[1], x, args.burst) for x in EXPOSURES]
        jobs = [(str(spec_dir), str(cache), {**v, "R": v["R"].tolist(), "t": v["t"].tolist()}, x, n) for v, x, n in wanted
                if args.rerender or not (cache / f"{v['name']}_x{int(x)}_n{n}.npz").exists()]
        if jobs:
            print(f"{TOOL}: rendering {len(jobs)} pairs ...", flush=True)
            with ProcessPoolExecutor(max_workers=args.workers) as ex:
                for name in ex.map(render_job, jobs):
                    print(f"  {name}", flush=True)
        rows = []
        for v in views:
            rows += study_view(cache, v, P, args.deep_mm, 1)
        if args.burst > 1:
            rows += study_view(cache, views[1], P, args.deep_mm, args.burst)
        doc |= {"specimen": args.specimen, "deep_mm": args.deep_mm, "rows": rows}
    stem = "stereo_groove" + (f"_{args.tag}" if args.tag else ("_real" if args.real else ""))
    (out_dir / f"{stem}.json").write_text(json.dumps(doc, indent=1, default=float) + "\n")
    (out_dir / f"{stem}.md").write_text(to_md(doc))
    print(to_md(doc))
    return EXIT_OK


if __name__ == "__main__":
    sys.exit(main())
