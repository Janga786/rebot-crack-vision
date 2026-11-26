"""tools/measure_depth_noise.py — D405 depth noise against distance, measured on saved real frames.

    ./env.sh python tools/measure_depth_noise.py            # every 848x480 recording + the Oct 30 search stops

Two measurements, both on flat regions only, both binned by distance:

  temporal  the camera and the scene are still for a 30-frame recording (data/recordings/*): the per-pixel standard
            deviation of depth over the frames. Pixels that are invalid in any frame, that sit on a depth edge, or
            whose depth moved (someone walked through) are dropped. This is the sensor's frame-to-frame noise.
  spatial   one frame: the residual of a least-squares plane on small tiles (default 16 px, so the real surface is
            close to flat over a tile). It contains the temporal noise plus the fixed-pattern error of the stereo
            matcher and any real roughness of the surface, so it is an upper bound and it is what a single-frame
            gate (the groove filter) actually sees.

Both are fitted with the stereo error model sigma_z = k * z^2 (one free number k, in mm of noise per m^2), which is
what the synthetic renderer and the depth thresholds use. Output: evidence/perception/overnight-2026-11-05/
depth_noise.json and depth_noise.md. Every number is from saved real frames; nothing is live.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from scipy import ndimage

from crackvision.config import ConfigError, add_common_args, load_config
from crackvision.logging_setup import EXIT_OK, EXIT_PRECONDITION, EXIT_USAGE
from crackvision.recording import _read_depth_png

TOOL = "measure_depth_noise"
BINS_M = (0.07, 0.10, 0.15, 0.20, 0.25, 0.30, 0.35, 0.40, 0.50, 0.70, 1.00)
EDGE_GRAD_MM_PER_PX = 1.5        # |depth gradient| above this = a depth edge or a steep surface: not a flat region
QUANT_RECORDING = "preflight_20261030T184653Z"   # quantisation and correlation are read from this still recording
MOVE_RANGE_FACTOR = 12.0         # a pixel whose depth range over the recording exceeds this x the median range moved


def load_session(rec: Path) -> tuple[dict, np.ndarray]:
    info = json.loads((rec / "session.json").read_text())
    files = sorted((rec / "depth").glob("*_depth.png"))
    stack = np.stack([_read_depth_png(f) for f in files]).astype(np.float64) * float(info["depth_scale_m_per_unit"])
    return info, stack


def flat_mask(depth_m: np.ndarray, valid: np.ndarray) -> np.ndarray:
    """Valid pixels away from depth edges and invalid holes (3 px margin), on gently sloped surfaces."""
    d = np.where(valid, depth_m, np.nan)
    gy, gx = np.gradient(d)
    grad_mm = np.hypot(gx, gy) * 1000.0
    ok = valid & np.isfinite(grad_mm) & (grad_mm < EDGE_GRAD_MM_PER_PX)
    return ndimage.binary_erosion(ok, iterations=3)


def temporal_noise(stack: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """(mean depth m, temporal std m) at the pixels that are flat, always valid and did not move."""
    valid_all = (stack > 0).all(axis=0)
    mean = stack.mean(axis=0)
    std = stack.std(axis=0, ddof=1)
    rng = np.ptp(stack, axis=0)
    flat = flat_mask(np.median(stack, axis=0), valid_all)
    if not flat.any():
        return np.empty(0), np.empty(0)
    still = rng < MOVE_RANGE_FACTOR * max(float(np.median(rng[flat])), 1e-5)
    keep = flat & still
    return mean[keep], std[keep]


def spatial_noise(depth_m: np.ndarray, tile: int) -> tuple[np.ndarray, np.ndarray]:
    """(tile mean depth m, tile plane-residual std m) over tiles that are entirely flat and valid."""
    flat = flat_mask(depth_m, depth_m > 0)
    h, w = depth_m.shape
    yy, xx = np.mgrid[0:tile, 0:tile]
    A = np.stack([xx.ravel(), yy.ravel(), np.ones(tile * tile)], axis=1).astype(np.float64)
    pinv = np.linalg.pinv(A)
    zs, ss = [], []
    for r in range(0, h - tile + 1, tile):
        for c in range(0, w - tile + 1, tile):
            if not flat[r:r + tile, c:c + tile].all():
                continue
            z = depth_m[r:r + tile, c:c + tile].ravel()
            res = z - A @ (pinv @ z)
            zs.append(float(z.mean()))
            ss.append(float(np.sqrt((res ** 2).sum() / (len(z) - 3))))
    return np.array(zs), np.array(ss)


def quantisation(stack_units: np.ndarray, scale: float, flat: np.ndarray) -> dict | None:
    """The depth map is quantised in disparity, so the step between neighbouring depth values grows as z^2:
    step = z^2 / (fb * S) with S sub-pixel levels per pixel (32 on the D400 series). Fits fb (px*m) from the gaps
    between the distinct raw values seen on flat pixels."""
    vals = np.unique(stack_units[:, flat])
    vals = vals[vals > 0].astype(np.float64) * scale
    if len(vals) < 20:
        return None
    z, step = 0.5 * (vals[1:] + vals[:-1]), np.diff(vals)
    keep = (z > 0.2) & (z < 0.6) & (step < 3.0 * np.median(step[(z > 0.2) & (z < 0.6)]) + 1e-9)
    if keep.sum() < 10:
        return None
    # the smallest gap near each distance is one disparity level: take the lower envelope in 2 cm bins
    zs, ss = [], []
    for lo in np.arange(0.2, 0.6, 0.02):
        m = keep & (z >= lo) & (z < lo + 0.02)
        if m.sum() >= 3:
            zs.append(float(z[m].mean())); ss.append(float(np.percentile(step[m], 25)))
    if len(zs) < 3:
        return None
    zs, ss = np.array(zs), np.array(ss)
    inv_fbS = float((zs ** 2 * ss).sum() / (zs ** 4).sum())            # step = z^2 * inv_fbS
    return {"step_mm_at": {f"{d:.2f} m": round(inv_fbS * d * d * 1000, 4) for d in (0.15, 0.20, 0.25, 0.30, 0.35)},
            "fb_px_m_assuming_32_subpixel_levels": round(1.0 / (32.0 * inv_fbS), 3), "bins_used": int(len(zs)),
            "depth_unit_mm": round(scale * 1000, 4),
            "note": "below about 0.17 m the 0.1 mm depth unit is coarser than one disparity level"}


def correlation(stack_m: np.ndarray, flat: np.ndarray) -> dict:
    """Spatial correlation of the frame-to-frame depth residual (frame minus the temporal mean) against pixel shift,
    and its frame-to-frame correlation: the stereo matcher's error is smooth over several pixels."""
    res = stack_m - stack_m.mean(axis=0)

    def corr(dx: int, dy: int) -> float:
        a = res[:, :res.shape[1] - dy if dy else None, :res.shape[2] - dx if dx else None]
        b = res[:, dy:, dx:]
        f = flat[:flat.shape[0] - dy if dy else None, :flat.shape[1] - dx if dx else None] & flat[dy:, dx:]
        if f.sum() < 100:
            return float("nan")
        return float(np.corrcoef(a[:, f].ravel(), b[:, f].ravel())[0, 1])

    shifts = (1, 2, 4, 6, 8, 12, 16)
    out = {"along_columns_px": {str(d): round(corr(d, 0), 3) for d in shifts},
           "along_rows_px": {str(d): round(corr(0, d), 3) for d in shifts}}
    if flat.sum() >= 100:
        out["frame_to_frame"] = round(float(np.corrcoef(res[:-1][:, flat].ravel(), res[1:][:, flat].ravel())[0, 1]), 3)
    return out


def binned(z: np.ndarray, s: np.ndarray) -> list[dict]:
    rows = []
    for lo, hi in zip(BINS_M[:-1], BINS_M[1:]):
        m = (z >= lo) & (z < hi)
        if m.sum() < 50:
            continue
        v = s[m] * 1000.0
        rows.append({"range_m": [lo, hi], "n": int(m.sum()), "mean_distance_m": round(float(z[m].mean()), 4),
                     "sigma_mm_median": round(float(np.median(v)), 4), "sigma_mm_rms": round(float(np.sqrt(np.mean(v ** 2))), 4),
                     "sigma_mm_p90": round(float(np.percentile(v, 90)), 4)})
    return rows


def fit_k(rows: list[dict], key: str, z_max: float = 0.5) -> dict | None:
    """Least squares of sigma = k z^2 through the bin values up to z_max m (the working range), weighted by sqrt(n)."""
    use = [r for r in rows if r["mean_distance_m"] <= z_max]
    if len(use) < 2:
        return None
    z2 = np.array([r["mean_distance_m"] ** 2 for r in use])
    s = np.array([r[key] for r in use])
    wt = np.sqrt(np.array([r["n"] for r in use], dtype=float))
    k = float((wt * z2 * s).sum() / (wt * z2 * z2).sum())
    pred = k * z2
    return {"k_mm_per_m2": round(k, 4), "bins_used": len(use), "from": key,
            "max_abs_residual_mm": round(float(np.abs(pred - s).max()), 4),
            "sigma_mm_at": {f"{d:.2f} m": round(k * d * d, 4) for d in (0.10, 0.15, 0.20, 0.25, 0.30, 0.35, 0.50)}}


def md_table(title: str, rows: list[dict]) -> str:
    out = [f"**{title}**", "", "| distance m | n | sigma median mm | sigma rms mm | sigma p90 mm |", "|---|---|---|---|---|"]
    out += [f"| {r['range_m'][0]:.2f}-{r['range_m'][1]:.2f} (mean {r['mean_distance_m']:.3f}) | {r['n']} | "
            f"{r['sigma_mm_median']:.3f} | {r['sigma_mm_rms']:.3f} | {r['sigma_mm_p90']:.3f} |" for r in rows]
    return "\n".join(out) + "\n"


def main(argv: list[str] | None = None) -> int:
    p = add_common_args(argparse.ArgumentParser(description=__doc__.split("\n")[0]))
    p.add_argument("--out", type=Path, default=None)
    p.add_argument("--tile", type=int, default=16, help="tile side for the spatial plane residual, px")
    args = p.parse_args(argv)
    try:
        cfg = load_config(path=args.config, root=args.root)
    except ConfigError as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_USAGE
    root = cfg.root
    recs = [d for d in sorted((root / "data" / "recordings").glob("*/")) if (d / "session.json").is_file()
            and json.loads((d / "session.json").read_text()).get("color_intrinsics", {}).get("width") == 848]
    if not recs:
        print(f"{TOOL}: no 848x480 recording under data/recordings", file=sys.stderr)
        return EXIT_PRECONDITION
    tz, ts, sz, ss, per = [], [], [], [], []
    quant, corr = None, None
    for rec in recs:
        info, stack = load_session(rec)
        if rec.name == QUANT_RECORDING:
            valid_all = (stack > 0).all(axis=0)
            flat = flat_mask(np.median(stack, axis=0), valid_all)
            units = np.round(stack / float(info["depth_scale_m_per_unit"])).astype(np.int64)
            quant = quantisation(units, float(info["depth_scale_m_per_unit"]), flat)
            corr = correlation(stack, flat)
        z, s = temporal_noise(stack)
        z1, s1 = spatial_noise(stack[len(stack) // 2], args.tile)
        tz.append(z); ts.append(s); sz.append(z1); ss.append(s1)
        per.append({"recording": rec.name, "frames": int(len(stack)), "temporal_pixels": int(len(z)),
                    "spatial_tiles": int(len(z1)),
                    "temporal_sigma_mm_median": round(float(np.median(s) * 1000), 4) if len(s) else None,
                    "spatial_sigma_mm_median": round(float(np.median(s1) * 1000), 4) if len(s1) else None,
                    "median_distance_m": round(float(np.median(z)), 3) if len(z) else None})
    # single frames of the Oct 30 search (the table and the print at 24-29 cm)
    oz, os_ = [], []
    scale = float(json.loads((recs[0] / "session.json").read_text())["depth_scale_m_per_unit"])
    for f in sorted((root / "data" / "crack_trace" / "print01_search").glob("stop_*_depth.png")):
        z1, s1 = spatial_noise(_read_depth_png(f).astype(np.float64) * scale, args.tile)
        oz.append(z1); os_.append(s1)
        per.append({"frame": f"oct30/{f.stem}", "spatial_tiles": int(len(z1)),
                    "spatial_sigma_mm_median": round(float(np.median(s1) * 1000), 4) if len(s1) else None,
                    "median_distance_m": round(float(np.median(z1)), 3) if len(z1) else None})
    t_rows = binned(np.concatenate(tz), np.concatenate(ts))
    s_rows = binned(np.concatenate(sz + oz), np.concatenate(ss + os_))
    t_fit = fit_k(t_rows, "sigma_mm_median")
    doc_k = t_fit["k_mm_per_m2"] if t_fit else None
    doc = {"schema": "crackvision.depth_noise/1", "source": "saved real frames (D405 <D405-serial-redacted>, 848x480, depth aligned to colour)",
           "tile_px": args.tile, "edge_grad_mm_per_px": EDGE_GRAD_MM_PER_PX,
           "temporal": {"bins": t_rows, "fit": t_fit},
           "spatial": {"bins": s_rows, "fit": fit_k(s_rows, "sigma_mm_median")},
           "quantisation": quant, "residual_correlation": corr,
           "disparity_sigma_px": (round(doc_k * quant["fb_px_m_assuming_32_subpixel_levels"] / 1000.0, 4)
                                  if quant and doc_k else None),
           "per_source": per,
           "model": "sigma_z = k * z^2 (z in m, sigma in mm); fitted through the bin medians up to 0.5 m"}
    out_dir = args.out or root / "evidence" / "perception" / "overnight-2026-11-05"
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "depth_noise.json").write_text(json.dumps(doc, indent=1) + "\n")
    tf, sf = doc["temporal"]["fit"], doc["spatial"]["fit"]
    md = ("D405 depth noise on flat regions, from saved real frames (label: **saved real frames**).\n\n"
          + md_table("Temporal: per-pixel std over a still 30-frame recording", t_rows) + "\n"
          + md_table(f"Spatial: plane residual on {args.tile} px tiles of one frame (upper bound)", s_rows) + "\n"
          + f"Fit sigma_z = k z^2: temporal k = {tf and tf['k_mm_per_m2']} mm/m^2, spatial k = {sf and sf['k_mm_per_m2']} mm/m^2.\n\n"
          + f"Disparity quantisation ({QUANT_RECORDING}): {json.dumps(quant)}\n\n"
          + f"Equivalent disparity noise: {doc['disparity_sigma_px']} px.\n\n"
          + f"Correlation of the frame-to-frame residual against pixel shift: {json.dumps(corr)}\n")
    (out_dir / "depth_noise.md").write_text(md)
    print(md)
    for label, f in (("temporal", tf), ("spatial", sf)):
        if f:
            print(f"{label}: k = {f['k_mm_per_m2']} mm/m^2 ({f['bins_used']} bins, worst residual "
                  f"{f['max_abs_residual_mm']} mm): {f['sigma_mm_at']}")
    print(f"wrote {out_dir}/depth_noise.json and depth_noise.md")
    return EXIT_OK


if __name__ == "__main__":
    raise SystemExit(main())
