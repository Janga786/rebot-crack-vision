#!/usr/bin/env python3
"""Outline refinement on the saved real frames: what crack_filter.refine_accepted changes, frame by frame.

For the four 2026-10-30 search stops and the first frame of every still recording: the gate as configured (decisions
on the single-scale probability map), then the accepted mask refined with the multi-scale map
(inference.refine_scales, default here [1.0, 2.0]). Per accepted component: skeleton length and mean width (area /
skeleton length) in pixels and millimetres, before and after. The decisions cannot change (refine_accepted keeps
them by construction); the table shows that too.

Label: saved real frames. Writes evidence/perception/depth-2026-11-09/refine_real.{json,md}.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image

from crackvision import crack_filter as cf
from crackvision.config import ConfigError, add_common_args, load_config
from crackvision.logging_setup import EXIT_OK, EXIT_PRECONDITION, EXIT_USAGE
from crackvision.recording import _read_depth_png

TOOL = "refine_study"


def frames(root: Path) -> list[tuple[str, Path, Path, Path]]:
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


def measure(mask: np.ndarray, mm_per_px: float | None) -> dict:
    from skimage.morphology import skeletonize
    sk = skeletonize(mask)
    length = max(cf._skeleton_length(sk), 1.0)
    w = float(mask.sum()) / length
    return {"area_px": int(mask.sum()), "length_px": round(length, 1), "width_px": round(w, 2),
            "length_mm": None if mm_per_px is None else round(length * mm_per_px, 1),
            "width_mm": None if mm_per_px is None else round(w * mm_per_px, 2)}


def main(argv: list[str] | None = None) -> int:
    from scipy import ndimage
    p = add_common_args(argparse.ArgumentParser(description=__doc__.split("\n")[0]))
    p.add_argument("--scales", type=float, nargs="+", default=[1.0, 2.0])
    p.add_argument("--out", type=Path, default=None)
    args = p.parse_args(argv)
    try:
        cfg = load_config(path=args.config, root=args.root)
    except ConfigError as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_USAGE
    fl = frames(cfg.root)
    if not fl:
        print(f"{TOOL}: no saved frames found", file=sys.stderr)
        return EXIT_PRECONDITION
    from crackvision.live_predictor import LivePredictor
    predictor = LivePredictor(cfg)
    params = cf.FilterParams.from_config(cfg)
    rows = []
    for tag, color, depth, session in fl:
        info = json.loads(session.read_text())
        intr, scale = info["color_intrinsics"], float(info["depth_scale_m_per_unit"])
        rgb = np.asarray(Image.open(color).convert("RGB"))
        if rgb.shape[1] != intr["width"]:
            continue
        d16 = _read_depth_png(depth)
        prob = predictor.predict_probs_multiscale(rgb, (1.0,))
        res = cf.analyse(prob, params, gray=cf.to_gray(rgb), depth_u16=d16, depth_scale=scale, intrinsics=intr)
        ref = cf.refine_accepted(res, predictor.predict_probs_multiscale(rgb, tuple(args.scales)), params)
        lab, _ = ndimage.label(ref.accepted_mask, structure=np.ones((3, 3), int))
        for c in res.accepted:
            before = res.labels == c["id"]
            ids = np.unique(lab[before & ref.accepted_mask])
            after = np.isin(lab, ids[ids > 0]) if (ids > 0).any() else before
            rows.append({"frame": tag, "component": c["id"], "distance_m": c.get("depth_m"),
                         "before": measure(before, c.get("mm_per_px")), "after": measure(after, c.get("mm_per_px")),
                         "after_inside_before_fraction": round(float((after & before).sum() / max(after.sum(), 1)), 3)})
        rows.append({"frame": tag, "decisions": {"accepted": [c["id"] for c in res.accepted],
                                                 "rejected": [c["id"] for c in res.components if not c["accepted"]]},
                     "accepted_px": [int(res.accepted_mask.sum()), int(ref.accepted_mask.sum())]})
    out = args.out or cfg.root / "evidence" / "perception" / "depth-2026-11-09"
    out.mkdir(parents=True, exist_ok=True)
    (out / "refine_real.json").write_text(json.dumps({"schema": "crackvision.refine_study/1", "label": "saved real frames",
                                                      "scales": args.scales, "rows": rows}, indent=1) + "\n")
    md = ["# Outline refinement on the saved real frames", "",
          f"`tools/refine_study.py`, refine scales {args.scales}. Decisions are the single-scale gate's; only the outline of accepted components changes.", "",
          "| Frame | # | distance m | length mm before -> after | width mm before -> after | width px before -> after | share of the new outline inside the old |",
          "|---|---|---|---|---|---|---|"]
    for r in rows:
        if "before" in r:
            b, a = r["before"], r["after"]
            md.append(f"| {r['frame']} | {r['component']} | {r['distance_m']} | {b['length_mm']} -> {a['length_mm']} | "
                      f"{b['width_mm']} -> {a['width_mm']} | {b['width_px']} -> {a['width_px']} | {r['after_inside_before_fraction']} |")
    (out / "refine_real.md").write_text("\n".join(md) + "\n")
    print("\n".join(md))
    return EXIT_OK


if __name__ == "__main__":
    raise SystemExit(main())
