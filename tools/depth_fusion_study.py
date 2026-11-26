#!/usr/bin/env python3
"""What averaging depth frames buys on the real D405, from the still recordings already on disk.

For every recording under data/recordings (848x480 and 1280x720) whose camera did not move:
  - the per-pixel temporal noise by distance, in millimetres and in disparity pixels;
  - the error of an n-frame fused depth (crackvision.depth_fusion.fuse_burst) against the fused depth of the OTHER
    half of the recording (frames interleaved, so slow drift cancels), for n = 1, 2, 4, 8, ...: if the noise is
    independent from frame to frame it falls as 1/sqrt(n);
  - the same for a plain mean of the depth values, and for the median, to show what the disparity average changes.

Every number is from saved real frames. Writes evidence/perception/depth-2026-11-09/fusion_real.{json,md}.
Reads files only; no camera, no arm.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import measure_depth_noise as mdn  # noqa: E402
from crackvision import depth_fusion as df  # noqa: E402
from crackvision.config import ConfigError, add_common_args, load_config  # noqa: E402
from crackvision.logging_setup import EXIT_OK, EXIT_PRECONDITION, EXIT_USAGE  # noqa: E402
from crackvision.recording import _read_depth_png  # noqa: E402

TOOL = "depth_fusion_study"
BINS_M = ((0.07, 0.13), (0.13, 0.20), (0.20, 0.30), (0.30, 0.40), (0.40, 0.50), (0.50, 0.65))
MIN_PIXELS = 1500


def load(rec: Path, limit: int) -> tuple[dict, np.ndarray]:
    info = json.loads((rec / "session.json").read_text())
    files = sorted((rec / "depth").glob("*_depth.png"))[:limit]
    return info, np.stack([_read_depth_png(f) for f in files])


def still_flat(stack_m: np.ndarray) -> np.ndarray:
    """Pixels valid in every frame, on gently sloped surface, that did not move during the recording."""
    valid_all = (stack_m > 0).all(axis=0)
    flat = mdn.flat_mask(np.median(stack_m, axis=0), valid_all)
    if not flat.any():
        return flat
    rng = np.ptp(stack_m, axis=0)
    return flat & (rng < mdn.MOVE_RANGE_FACTOR * max(float(np.median(rng[flat])), 1e-5))


def study(rec: Path, limit: int, tile: int = 16) -> dict | None:
    info, stack = load(rec, limit)
    scale = float(info["depth_scale_m_per_unit"])
    fx = float(info["color_intrinsics"]["fx"])
    fb = df.fb_px_m(fx)
    zm = stack.astype(np.float64) * scale
    mask = still_flat(zm)
    if mask.sum() < MIN_PIXELS:
        return None
    zmean = zm.mean(axis=0)
    zstd = zm.std(axis=0, ddof=1)
    a, b = stack[0::2], stack[1::2]
    ref = df.fuse_burst(b, scale, fb)
    ns = [n for n in (1, 2, 4, 8, 15, 30, 60, 120) if n <= len(a)]
    rows = []
    # what averaging cannot remove: the plane residual on small tiles of one frame and of all frames fused. The
    # surface itself is not perfectly flat, so the fused figure is an upper bound on the camera's fixed pattern.
    full = df.fuse_burst(stack, scale, fb)
    sz1, ss1 = mdn.spatial_noise(zm[len(zm) // 2], tile)
    szn, ssn = mdn.spatial_noise(full.depth_m.astype(np.float64), tile)
    for lo, hi in BINS_M:
        m = mask & (zmean >= lo) & (zmean < hi) & ref.valid
        if m.sum() < MIN_PIXELS:
            continue
        z = float(np.median(zmean[m]))
        sig_mm = float(np.median(zstd[m]) * 1000.0)
        row = {"distance_m": round(z, 3), "pixels": int(m.sum()),
               "single_frame_sigma_mm": round(sig_mm, 4),
               "single_frame_sigma_disparity_px": round(float(np.median(zstd[m] * fb / zmean[m] ** 2)), 4),
               "depth_unit_in_disparity_px": round(scale * fb / z ** 2, 4),
               "one_disparity_level_mm": round(z * z / (fb * 32.0) * 1000.0, 4), "n": {}}
        k1, kn = (sz1 >= lo) & (sz1 < hi), (szn >= lo) & (szn < hi)
        if k1.sum() >= 5 and kn.sum() >= 5:
            row["tile_plane_residual_mm"] = {"tile_px": tile, "one_frame": round(float(np.median(ss1[k1]) * 1000), 4),
                                             "all_frames_fused": round(float(np.median(ssn[kn]) * 1000), 4),
                                             "all_frames_fused_disparity_px": round(float(np.median(ssn[kn] * fb / szn[kn] ** 2)), 4),
                                             "tiles": int(kn.sum())}
        for n in ns:
            f = df.fuse_burst(a[:n], scale, fb)
            mm = m & f.valid
            e = (f.depth_m[mm].astype(np.float64) - ref.depth_m[mm]) * 1000.0
            plain = np.where(a[:n] > 0, a[:n], 0).astype(np.float64).sum(axis=0) / np.maximum((a[:n] > 0).sum(axis=0), 1) * scale
            e_plain = (plain[mm] - ref.depth_m[mm]) * 1000.0
            med = np.median(a[:n].astype(np.float64), axis=0) * scale
            e_med = (med[mm] - ref.depth_m[mm]) * 1000.0
            row["n"][str(n)] = {"rms_mm_vs_other_half": round(float(np.sqrt(np.mean(e ** 2))), 4),
                                "plain_depth_mean_rms_mm": round(float(np.sqrt(np.mean(e_plain ** 2))), 4),
                                "median_rms_mm": round(float(np.sqrt(np.mean(e_med ** 2))), 4)}
        # the single-frame noise and the n-frame noise with the reference's own noise taken out:
        # rms_n^2 = s_n^2 + s_ref^2 and, at n = len(b) (same size as the reference), s_n = s_ref
        r1 = row["n"]["1"]["rms_mm_vs_other_half"]
        s_ref2 = None
        if str(len(b)) in row["n"]:
            s_ref2 = row["n"][str(len(b))]["rms_mm_vs_other_half"] ** 2 / 2.0
        elif ns:
            n_last = ns[-1]
            s_ref2 = row["n"][str(n_last)]["rms_mm_vs_other_half"] ** 2 / (1.0 + len(b) / n_last)   # if 1/n holds at the end
        for n in ns:
            rn = row["n"][str(n)]["rms_mm_vs_other_half"]
            s_n = float(np.sqrt(max(rn ** 2 - s_ref2, 0.0)))
            row["n"][str(n)]["noise_mm_reference_removed"] = round(s_n, 4)
        s1 = row["n"]["1"]["noise_mm_reference_removed"]
        for n in ns:
            row["n"][str(n)]["relative_to_one_frame"] = round(row["n"][str(n)]["noise_mm_reference_removed"] / s1, 3) if s1 > 0 else None
            row["n"][str(n)]["ideal_1_over_sqrt_n"] = round(1.0 / np.sqrt(n), 3)
        row["rms_one_frame_mm"] = r1
        rows.append(row)
    if not rows:
        return None
    return {"recording": rec.name, "resolution": f"{stack.shape[2]}x{stack.shape[1]}", "frames": int(len(stack)),
            "fb_px_m": round(fb, 3), "depth_unit_mm": round(scale * 1000.0, 4), "still_flat_pixels": int(mask.sum()),
            "bins": rows}


def to_md(docs: list[dict]) -> str:
    out = ["# Depth-frame averaging on the real D405 (saved real frames)", "",
           "`tools/depth_fusion_study.py`. Error of an n-frame fused depth against the fused other half of the same "
           "recording, with the reference's own noise removed; `rel` = relative to one frame, ideal = 1/sqrt(n).", ""]
    for d in docs:
        out += [f"## {d['recording']} ({d['resolution']}, {d['frames']} frames, fb {d['fb_px_m']} px m)", ""]
        for r in d["bins"]:
            out += [f"**{r['distance_m']} m** ({r['pixels']} px): single frame {r['single_frame_sigma_mm']} mm = "
                    f"{r['single_frame_sigma_disparity_px']} px of disparity; the 0.1 mm depth unit is "
                    f"{r['depth_unit_in_disparity_px']} px, one disparity level is {r['one_disparity_level_mm']} mm."
                    + (f" Plane residual on {r['tile_plane_residual_mm']['tile_px']} px tiles: one frame "
                       f"{r['tile_plane_residual_mm']['one_frame']} mm, all frames fused "
                       f"{r['tile_plane_residual_mm']['all_frames_fused']} mm "
                       f"({r['tile_plane_residual_mm']['all_frames_fused_disparity_px']} px)."
                       if "tile_plane_residual_mm" in r else ""), "",
                    "| n | noise mm | rel | ideal | plain depth mean, rms vs ref | median, rms vs ref | fused, rms vs ref |",
                    "|---|---|---|---|---|---|---|"]
            for n, v in r["n"].items():
                out.append(f"| {n} | {v['noise_mm_reference_removed']} | {v['relative_to_one_frame']} | {v['ideal_1_over_sqrt_n']} | "
                           f"{v['plain_depth_mean_rms_mm']} | {v['median_rms_mm']} | {v['rms_mm_vs_other_half']} |")
            out.append("")
    return "\n".join(out) + "\n"


def main(argv: list[str] | None = None) -> int:
    p = add_common_args(argparse.ArgumentParser(description=__doc__.split("\n")[0]))
    p.add_argument("--out", type=Path, default=None)
    p.add_argument("--limit", type=int, default=300, help="frames read per recording")
    args = p.parse_args(argv)
    try:
        cfg = load_config(path=args.config, root=args.root)
    except ConfigError as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_USAGE
    recs = [d for d in sorted((cfg.root / "data" / "recordings").glob("*/")) if (d / "session.json").is_file()
            and (d / "depth").is_dir()]
    docs = []
    for rec in recs:
        try:
            doc = study(rec, args.limit)
        except (OSError, ValueError, KeyError) as exc:
            print(f"{TOOL}: {rec.name}: skipped ({exc})", file=sys.stderr)
            continue
        if doc is None:
            print(f"{rec.name}: not enough still, flat pixels; skipped")
            continue
        docs.append(doc)
        for r in doc["bins"]:
            ns = list(r["n"])
            t = r.get("tile_plane_residual_mm")
            print(f"{rec.name} {doc['resolution']} z {r['distance_m']} m: 1 frame {r['n']['1']['noise_mm_reference_removed']} mm"
                  + "".join(f", n={n} x{r['n'][n]['relative_to_one_frame']}" for n in ns[1:])
                  + (f"; tile residual {t['one_frame']} -> {t['all_frames_fused']} mm" if t else ""))
    if not docs:
        print(f"{TOOL}: no usable recording", file=sys.stderr)
        return EXIT_PRECONDITION
    out = args.out or cfg.root / "evidence" / "perception" / "depth-2026-11-09"
    out.mkdir(parents=True, exist_ok=True)
    (out / "fusion_real.json").write_text(json.dumps({"schema": "crackvision.depth_fusion_study/1", "label": "saved real frames",
                                                      "recordings": docs}, indent=1) + "\n")
    (out / "fusion_real.md").write_text(to_md(docs))
    print(f"wrote {out / 'fusion_real.md'}")
    return EXIT_OK


if __name__ == "__main__":
    raise SystemExit(main())
