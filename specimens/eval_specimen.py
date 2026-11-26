"""specimens/eval_specimen.py — score a D405 capture of a printed specimen against its ground truth.

    ./env.sh python scripts/camera.py snap --name crack_01_20cm
    ./env.sh python specimens/eval_specimen.py --case crack_01_20cm --specimen crack_01
    ./env.sh python specimens/eval_specimen.py --case calib_20cm --specimen calibration --no-pred

Reads what `snap` saved: data/camera/<case>/{input/<case>.png, <case>_depth.png, snap.json} and the pipeline's mask,
data/predictions/<case>.png. Registers the plate through the fiducials (fallback: ICP against the STL), maps every
image pixel onto the plate, and reports:
  1. mask IoU / F1 and the centerline distance, against mask.png warped into the image
  2. cavity depth along the centerline (geometry.measure_cavity_depth) against the ground truth
  3. the invalid-depth fraction inside the crack
Writes data/specimen_eval/<case>__<specimen>.json and _overlay.png. All rasters stay in the image frame (INTERFACES
§0.5). Plate frame and raster rule: specimens/generate.py. Poses here are `p_cam = R @ p_plate + t`, in metres.
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import dataclass, field
from pathlib import Path

import cv2
import numpy as np
from PIL import Image
from scipy import ndimage
from scipy.spatial import cKDTree
from skimage.morphology import skeletonize

from crackvision import geometry, naming
from crackvision.config import ConfigError, add_common_args, load_config
from crackvision.logging_setup import EXIT_OK, EXIT_PRECONDITION, EXIT_USAGE, RunSummary, setup_logging
from crackvision.recording import _read_depth_png

TOOL = "specimens_eval"
MAX_FIDUCIAL_RMS_MM = 2.0
PAIR_TOLERANCE_MM = 3.0
ICP_MAX_COST_RATIO = 0.6       # the winner must beat the 180-degree alternative by this factor
ICP_WARNING = "ICP fallback: the flat plate constrains in-plane position only weakly; check the overlay before " \
              "trusting mask or depth scores"
WIDTH_BINS_MM = ((0.0, 1.0), (1.0, 2.0), (2.0, 4.0), (4.0, 99.0))


class Precondition(Exception):
    """The inputs cannot be evaluated; exit 3."""


@dataclass
class Capture:
    rgb: np.ndarray
    depth: np.ndarray
    scale: float
    intr: geometry.Intrinsics
    pred: np.ndarray | None


@dataclass
class Registration:
    R: np.ndarray
    t: np.ndarray
    method: str
    rms_mm: float
    warnings: list[str] = field(default_factory=list)
    fiducials_rc: list[list[float]] = field(default_factory=list)


def load_capture(root: Path, case: str, use_pred: bool) -> Capture:
    case_dir = root / "data" / "camera" / case
    record_path = case_dir / "snap.json"
    if not record_path.is_file():
        raise Precondition(f"{record_path} not found; capture with scripts/camera.py snap --name {case}")
    info = json.loads(record_path.read_text())["session_info"]
    scale, intr = info.get("depth_scale_m_per_unit"), info.get("color_intrinsics")
    depth_path = case_dir / f"{case}_depth.png"
    if not scale or not intr or not depth_path.is_file():
        raise Precondition(f"{case} has no depth (image-only snap?): this evaluation needs depth, scale and intrinsics")
    if info.get("aligned_to") != "color":
        raise Precondition(f"{case}: depth is not aligned to colour (aligned_to = {info.get('aligned_to')!r})")
    rgb = np.asarray(Image.open(case_dir / "input" / f"{case}.png").convert("RGB"))
    depth = _read_depth_png(depth_path)
    pred = None
    if use_pred:
        pred_path = root / naming.prediction_path(case)
        if not pred_path.is_file():
            raise Precondition(f"{pred_path} not found: snap ran with --no-model? Or pass --no-pred")
        pred = np.asarray(Image.open(pred_path)) > 0
    if depth.shape != rgb.shape[:2] or (pred is not None and pred.shape != depth.shape):
        raise Precondition(f"{case}: colour, depth and mask rasters differ in shape (INTERFACES §0.5)")
    intrinsics = geometry.Intrinsics.from_stream_dict(
        {"width": intr["width"], "height": intr["height"], "intrinsics": intr})
    return Capture(rgb, depth, float(scale), intrinsics, pred)


# ---- registration --------------------------------------------------------------------------------------------

def kabsch(a: np.ndarray, b: np.ndarray) -> tuple[np.ndarray, np.ndarray, float]:
    """Proper rigid transform with b ~ R @ a + t, and its rms residual."""
    ca, cb = a.mean(axis=0), b.mean(axis=0)
    u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
    d = np.sign(np.linalg.det(vt.T @ u.T))
    R = vt.T @ np.diag([1.0, 1.0, d]) @ u.T
    t = cb - R @ ca
    return R, t, float(np.sqrt(np.mean(np.sum((R @ a.T).T + t - b, axis=1) ** 2)))


def faces_camera(R: np.ndarray, t: np.ndarray) -> bool:
    """The plate's +z must point at the camera: for coplanar points a mirrored match is a proper rotation too."""
    return float(R[:, 2] @ t) < 0


def fiducial_candidates(rgb: np.ndarray, mm_per_px: float, dia_mm: float) -> np.ndarray:
    """(row, col) of small round dark blobs, strongest first, sub-pixel."""
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    dia_px = dia_mm / mm_per_px
    k = 2 * int(np.ceil(1.2 * dia_px)) + 1
    hat = cv2.morphologyEx(gray, cv2.MORPH_BLACKHAT, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
    level = max(float(np.percentile(hat, 99)) * 0.6, float(hat.mean() + 3 * hat.std()), 12.0)
    n, labels, stats, centroids = cv2.connectedComponentsWithStats((hat >= level).astype(np.uint8), connectivity=8)
    full_area = np.pi * (dia_px / 2) ** 2
    found = []
    for i in range(1, n):
        area, w, h = stats[i, cv2.CC_STAT_AREA], stats[i, cv2.CC_STAT_WIDTH], stats[i, cv2.CC_STAT_HEIGHT]
        if not max(2.0, 0.04 * full_area) <= area <= 1.6 * full_area:
            continue
        if max(w, h) > 2.2 * min(w, h) or area < 0.4 * w * h or max(w, h) > 1.5 * dia_px + 1:
            continue
        # the dark core, not the whole blob: under directional light the shaded dimple wall drags the centroid sideways
        blob = labels == i
        strength = hat[blob]
        rows, cols = np.nonzero(blob)
        core = strength >= 0.75 * strength.max()
        found.append((float(strength.mean()), float(rows[core].mean()), float(cols[core].mean())))
    found.sort(reverse=True)
    return np.array([(r, c) for _, r, c in found[:40]]).reshape(-1, 2)


def ring_points(cap: Capture, rc: np.ndarray, mm_per_px: float) -> tuple[np.ndarray, np.ndarray]:
    """3D position of each candidate pixel at the median depth of a ring around it: a dimple has no depth of its own."""
    ri, ro = int(np.ceil(3.0 / mm_per_px)), int(np.ceil(5.0 / mm_per_px))
    pts, keep = [], []
    for k, (r, c) in enumerate(rc):
        r_i, c_i = int(round(r)), int(round(c))
        sample = geometry.sample_surface_depth_annulus(cap.depth, np.zeros(cap.depth.shape, bool), r_i, c_i, cap.scale,
                                                       ri, ro)
        if sample.valid:
            pts.append(geometry.deproject_pixels(cap.intr, r, c, sample.depth_m))
            keep.append(k)
    return np.array(pts).reshape(-1, 3), np.array(keep, dtype=int)


def match_fiducials(cand: np.ndarray, plate: np.ndarray) -> tuple[list[int], float] | None:
    """Assign candidates to the four plate points by pairwise distances; the best-fitting camera-facing assignment."""
    tol = PAIR_TOLERANCE_MM * 1e-3
    d_plate = np.linalg.norm(plate[:, None] - plate[None], axis=2)
    d_cand = np.linalg.norm(cand[:, None] - cand[None], axis=2)
    best: tuple[list[int], float] | None = None

    def extend(chosen: list[int]) -> None:
        nonlocal best
        k = len(chosen)
        if k == len(plate):
            R, t, rms = kabsch(plate, cand[chosen])
            if faces_camera(R, t) and (best is None or rms < best[1]):
                best = (list(chosen), rms)
            return
        for i in range(len(cand)):
            if i not in chosen and all(abs(d_cand[i, chosen[j]] - d_plate[k, j]) < tol for j in range(k)):
                extend(chosen + [i])

    extend([])
    return best


def plate_coordinates(intr: geometry.Intrinsics, R: np.ndarray, t: np.ndarray, z_plate_m: float = 0.0
                      ) -> tuple[np.ndarray, np.ndarray]:
    """Plate (x, y) mm of every image pixel's ray on the plane z = z_plate_m; uses the repo's distortion model."""
    rr, cc = np.indices((intr.height, intr.width))
    rays = geometry.deproject_pixels(intr, rr, cc, 1.0)
    n = R[:, 2]
    s = (n @ t + z_plate_m) / (rays @ n)
    plate = (rays * s[..., None] - t) @ R
    return plate[..., 0] * 1000, plate[..., 1] * 1000


def register_fiducials(cap: Capture, doc: dict, mm_per_px: float) -> Registration | None:
    fids = doc["fiducials"]
    plate = np.array([[f["x_mm"], f["y_mm"], 0.0] for f in fids]) * 1e-3
    rc = fiducial_candidates(cap.rgb, mm_per_px, fids[0]["diameter_mm"])
    if len(rc) < len(fids):
        return None
    cand, kept = ring_points(cap, rc, mm_per_px)
    if len(cand) < len(fids):
        return None
    hit = match_fiducials(cand, plate)
    if hit is None or hit[1] * 1000 > MAX_FIDUCIAL_RMS_MM:
        return None
    chosen, rms = hit
    R, t, rms = kabsch(plate, cand[chosen])
    picks = rc[kept[chosen]]

    # Refine: the plate plane is far better determined than four ring medians. Put the rays through it, then refit.
    X, Y = plate_coordinates(cap.intr, R, t)
    L, W = doc["plate"]["length_mm"], doc["plate"]["width_mm"]
    region = (X > 5) & (X < L - 5) & (Y > 5) & (Y < W - 5)
    rows, cols = np.nonzero(region)
    pts, ok, _ = geometry.deproject_pixels_from_image(cap.intr, rows, cols, cap.depth, cap.scale)
    pts = pts[ok]
    if len(pts) >= 100:
        fit = geometry.fit_plane(pts)
        for _ in range(2):
            pts = pts[np.abs((pts - fit.centroid) @ fit.normal) < max(2 * fit.rms_residual_m, 2e-4)]
            fit = geometry.fit_plane(pts)
        rays = geometry.deproject_pixels(cap.intr, picks[:, 0], picks[:, 1], 1.0)
        s = (fit.centroid @ fit.normal) / (rays @ fit.normal)
        R2, t2, rms2 = kabsch(plate, rays * s[:, None])
        if faces_camera(R2, t2):
            R, t, rms = R2, t2, rms2
    return Registration(R, t, "fiducials", rms * 1000, fiducials_rc=np.round(picks, 2).tolist())


def dominant_planes(pts: np.ndarray, rng: np.random.Generator) -> list[tuple[np.ndarray, np.ndarray]]:
    """(normal toward the camera, inlier points) of up to two large planes: the plate top and the table under it."""
    out = []
    remaining = pts
    for _ in range(2):
        if len(remaining) < max(500, 0.1 * len(pts)):
            break
        best = None
        for _ in range(200):
            a, b, c = remaining[rng.choice(len(remaining), 3, replace=False)]
            n = np.cross(b - a, c - a)
            if np.linalg.norm(n) < 1e-9:
                continue
            n /= np.linalg.norm(n)
            count = int((np.abs((remaining - a) @ n) < 0.0015).sum())
            if best is None or count > best[0]:
                best = (count, n, a)
        if best is None:
            break
        _, n, a = best
        for _ in range(3):                  # three random points give a noisy normal: refit on the inliers
            fit = geometry.fit_plane(remaining[np.abs((remaining - a) @ n) < 0.0015])
            n, a = fit.normal, fit.centroid
        n = -n if n @ a > 0 else n
        near = np.abs((remaining - a) @ n) < 0.0015
        out.append((n, remaining[near]))
        remaining = remaining[np.abs((remaining - a) @ n) >= 0.003]
    return out


def register_icp(cap: Capture, doc: dict, stl: Path) -> Registration | None:
    """Plate plane + outline for a start, then ICP against the STL from both 180-degree-related starts."""
    import trimesh

    L, W = doc["plate"]["length_mm"], doc["plate"]["width_mm"]
    valid = geometry.classify_depth(cap.depth, cap.scale).valid
    rows, cols = np.nonzero(valid)
    rng = np.random.default_rng(0)
    pick = rng.choice(len(rows), min(len(rows), 60000), replace=False)
    pts, ok, _ = geometry.deproject_pixels_from_image(cap.intr, rows[pick], cols[pick], cap.depth, cap.scale)
    pts = pts[ok]
    if len(pts) < 1000:
        return None
    planes = dominant_planes(pts, rng)
    if not planes:
        return None
    n, inliers = min(planes, key=lambda p: abs(float(p[0] @ p[1].mean(axis=0))))    # nearest plane: the plate's top
    e1 = np.cross(n, [0.0, 1.0, 0.0])
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(n, e1)
    origin = inliers.mean(axis=0)
    flat = np.stack([(inliers - origin) @ e1, (inliers - origin) @ e2], axis=1)
    (cx, cy), (w, h), angle = cv2.minAreaRect((flat * 1000).astype(np.float32))
    theta = np.radians(angle + (90.0 if h > w else 0.0))
    u = np.cos(theta) * e1 + np.sin(theta) * e2
    centre = origin + (cx * e1 + cy * e2) * 1e-3

    mesh = trimesh.load(stl)
    target = mesh.vertices[mesh.vertices[:, 2] > -doc["plate"]["thickness_mm"] + 0.5]
    height = (pts - centre) @ n
    in_rect = (np.abs((pts - centre) @ u) < 0.5e-3 * L + 2e-3) & (np.abs((pts - centre) @ np.cross(n, u)) < 0.5e-3 * W + 2e-3)
    a = pts[in_rect & (height > -0.014) & (height < 0.002)] * 1000
    fits = []
    for sign in (1.0, -1.0):
        x = sign * u
        R0 = np.stack([x, np.cross(n, x), n], axis=1)
        T = np.eye(4)                                       # camera mm -> plate mm
        T[:3, :3] = R0.T
        T[:3, 3] = -R0.T @ (centre * 1000) + [L / 2, W / 2, 0.0]
        matrix, _, cost = trimesh.registration.icp(a, target, initial=T, max_iterations=30, scale=False, reflection=False)
        fits.append((float(cost), matrix))
    fits.sort(key=lambda f: f[0])
    if fits[0][0] > ICP_MAX_COST_RATIO * fits[1][0]:
        # Only the crack tells the two orientations apart. Scoring against a flipped truth would be silent garbage.
        raise Precondition(f"ICP cannot tell the plate's orientation (costs {fits[0][0]:.3f} vs {fits[1][0]:.3f} mm): "
                           "move closer, or print the two-colour plan so the fiducials are visible")
    Tinv = np.linalg.inv(fits[0][1])
    return Registration(Tinv[:3, :3], Tinv[:3, 3] * 1e-3, "icp", fits[0][0], warnings=[ICP_WARNING])


# ---- scoring -------------------------------------------------------------------------------------------------

def warp_mask(mask: np.ndarray, X: np.ndarray, Y: np.ndarray, doc: dict, mm_per_px: float) -> np.ndarray:
    """mask.png in the image raster: coverage over one image pixel, then >= 0.5."""
    ppm = doc["raster"]["px_per_mm"]
    k = 2 * int(round(mm_per_px * ppm / 2)) + 1      # odd: an even box shifts the raster by half a pixel
    cover = cv2.blur(mask.astype(np.float32), (k, k))
    mapx = (X * ppm - 0.5).astype(np.float32)
    mapy = ((doc["plate"]["width_mm"] - Y) * ppm - 0.5).astype(np.float32)
    return cv2.remap(cover, mapx, mapy, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0) >= 0.5


def _ratio(a: float, b: float) -> float | None:
    return round(float(a) / float(b), 4) if b else None


def mask_scores(pred: np.ndarray, gt: np.ndarray, inside: np.ndarray, tolerance_px: int = 2) -> dict:
    pred, gt = pred & inside, gt & inside
    tp, fp, fn = (pred & gt).sum(), (pred & ~gt).sum(), (~pred & gt).sum()
    st = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * tolerance_px + 1, 2 * tolerance_px + 1))
    grow = lambda m: cv2.dilate(m.astype(np.uint8), st) > 0     # noqa: E731
    near_p, near_r = (pred & grow(gt)).sum(), (gt & grow(pred)).sum()
    precision_t, recall_t = _ratio(near_p, pred.sum()), _ratio(near_r, gt.sum())
    f1_t = None
    if precision_t is not None and recall_t is not None and precision_t + recall_t > 0:
        f1_t = round(2 * precision_t * recall_t / (precision_t + recall_t), 4)
    return {"iou": _ratio(tp, tp + fp + fn), "f1": _ratio(2 * tp, 2 * tp + fp + fn), "precision": _ratio(tp, tp + fp),
            "recall": _ratio(tp, tp + fn), f"f1_within_{tolerance_px}px": f1_t, "pred_px": int(pred.sum()),
            "gt_px": int(gt.sum()), "false_positive_fraction": _ratio(fp, inside.sum())}


def _stats_mm(d: np.ndarray) -> dict | None:
    if d.size == 0:
        return None
    return {"mean": round(float(d.mean()), 3), "median": round(float(np.median(d)), 3),
            "p95": round(float(np.percentile(d, 95)), 3)}


def centerline_scores(pred: np.ndarray, inside: np.ndarray, X: np.ndarray, Y: np.ndarray, doc: dict) -> dict | None:
    """Skeleton of the predicted mask vs the true centerlines, both directions, mm in the plate plane."""
    lines = [np.array(c["points_mm"]) for c in doc["centerlines"]]
    if not lines:
        return None
    gt_pts = np.concatenate(lines)
    gt_pts = gt_pts[(gt_pts[:, 0] >= X[inside].min()) & (gt_pts[:, 0] <= X[inside].max())
                    & (gt_pts[:, 1] >= Y[inside].min()) & (gt_pts[:, 1] <= Y[inside].max())]
    skel = skeletonize(pred & inside)
    if not skel.any() or len(gt_pts) == 0:
        return {"pred_to_gt_mm": None, "gt_to_pred_mm": None}
    pts = np.stack([X[skel], Y[skel]], axis=1)
    return {"pred_to_gt_mm": _stats_mm(cKDTree(gt_pts).query(pts)[0]),
            "gt_to_pred_mm": _stats_mm(cKDTree(pts).query(gt_pts)[0])}


def depth_rows(cap: Capture, doc: dict, gt: np.ndarray, X: np.ndarray, Y: np.ndarray, inside: np.ndarray,
               mm_per_px: float) -> list[dict]:
    """measure_cavity_depth at every true centerline point in view."""
    rows, cols = np.nonzero(inside)
    if len(rows) == 0:
        return []
    tree = cKDTree(np.stack([X[rows, cols], Y[rows, cols]], axis=1))
    k = 2 * int(np.ceil(2.0 / mm_per_px)) + 1
    known = gt | (cap.pred if cap.pred is not None else False)
    exclude = cv2.dilate(known.astype(np.uint8), np.ones((k, k), np.uint8)) > 0
    # the table lies a plate thickness below the top: the ring must never reach past the edge
    exclude |= ~ndimage.binary_erosion(inside, iterations=2)
    out = []
    for line in doc["centerlines"]:
        pts = np.array(line["points_mm"])
        dist, idx = tree.query(pts, distance_upper_bound=2 * mm_per_px)
        hit = np.isfinite(dist)
        interior = gt.copy()
        interior[rows[idx[hit]], cols[idx[hit]]] = True
        for i in np.flatnonzero(hit):
            r, c, w = int(rows[idx[i]]), int(cols[idx[i]]), float(line["width_mm"][i])
            inner = int(np.ceil((w / 2 + 1.0) / mm_per_px))
            s = geometry.measure_cavity_depth(cap.depth, exclude, interior, r, c, cap.intr, cap.scale, inner,
                                              inner + max(int(np.ceil(3.0 / mm_per_px)), 4))
            out.append({"line": line["id"], "width_mm": w, "gt_mm": float(line["depth_mm"][i]),
                        "measured_mm": s.cavity_depth_m * 1000 if s.valid else None, "reason": s.reason,
                        "invalid_fraction": s.invalid_fraction})
    return out


def depth_summary(rows: list[dict]) -> dict:
    valid = [r for r in rows if r["measured_mm"] is not None]
    summary = {"points_in_view": len(rows), "points_measured": len(valid)}
    if valid:
        err = np.array([r["measured_mm"] - r["gt_mm"] for r in valid])
        summary.update(bias_mm=round(float(err.mean()), 3), mae_mm=round(float(np.abs(err).mean()), 3),
                       rmse_mm=round(float(np.sqrt((err ** 2).mean())), 3))
    fractions = [r["invalid_fraction"] for r in rows if np.isfinite(r["invalid_fraction"])]
    if fractions:
        summary["mean_invalid_fraction"] = round(float(np.mean(fractions)), 4)
    return summary


def report_depth(rows: list[dict]) -> dict:
    by_width = {}
    for lo, hi in WIDTH_BINS_MM:
        subset = [r for r in rows if lo <= r["width_mm"] < hi]
        if subset:
            by_width[f"{lo:g}-{hi:g}" if hi < 99 else f">={lo:g}"] = depth_summary(subset)
    lines = {name: depth_summary([r for r in rows if r["line"] == name]) for name in dict.fromkeys(r["line"] for r in rows)}
    return {"overall": depth_summary(rows), "by_width_mm": by_width, "by_centerline": lines}


def write_overlay(cap: Capture, gt: np.ndarray, reg: Registration, path: Path) -> None:
    """Truth in red, prediction in green, both = yellow: look here first when a score seems wrong."""
    img = cap.rgb.astype(np.float32).copy()
    pred = cap.pred if cap.pred is not None else np.zeros(gt.shape, bool)
    img[gt, 0] = 0.4 * img[gt, 0] + 153
    img[pred, 1] = 0.4 * img[pred, 1] + 153
    out = np.clip(img, 0, 255).astype(np.uint8)
    for r, c in reg.fiducials_rc:
        cv2.circle(out, (int(round(c)), int(round(r))), 7, (0, 160, 255), 1, cv2.LINE_AA)
    Image.fromarray(out).save(path)


def evaluate(cap: Capture, doc: dict, spec_dir: Path, allow_icp: bool = True) -> tuple[dict, Registration, np.ndarray]:
    valid_z = geometry.classify_depth(cap.depth, cap.scale).depth_m
    if not np.isfinite(valid_z).any():
        raise Precondition("no valid depth in the capture")
    mm_per_px = 1000.0 * float(np.nanmedian(valid_z)) / (0.5 * (cap.intr.fx + cap.intr.fy))

    reg = register_fiducials(cap, doc, mm_per_px)
    if reg is None and allow_icp:
        reg = register_icp(cap, doc, spec_dir / f"{doc['name']}.stl")
    if reg is None:
        raise Precondition("registration failed: fiducials not found" + ("" if not allow_icp else ", ICP had no plate"))

    X, Y = plate_coordinates(cap.intr, reg.R, reg.t)
    L, W = doc["plate"]["length_mm"], doc["plate"]["width_mm"]
    inside = (X >= 0) & (X <= L) & (Y >= 0) & (Y <= W)
    mask = np.asarray(Image.open(spec_dir / "mask.png")) > 0
    gt = warp_mask(mask, X, Y, doc, mm_per_px) & inside

    classified = geometry.classify_depth(cap.depth, cap.scale)
    surface = inside & ~(cv2.dilate(gt.astype(np.uint8), np.ones((9, 9), np.uint8)) > 0)
    rows = depth_rows(cap, doc, gt, X, Y, inside, mm_per_px)
    report = {
        "schema": "crackvision.specimen_eval/1", "specimen": doc["name"], "kind": doc["kind"],
        "registration": {"method": reg.method, "rms_mm": round(reg.rms_mm, 3), "warnings": reg.warnings,
                         "R": np.round(reg.R, 6).tolist(), "t_m": np.round(reg.t, 6).tolist(),
                         "fiducials_rc": reg.fiducials_rc},
        "mm_per_px": round(mm_per_px, 4),
        "plate_px_in_view": int(inside.sum()),
        "invalid_depth": {"inside_crack": _ratio((~classified.valid & gt).sum(), gt.sum()),
                          "on_surface": _ratio((~classified.valid & surface).sum(), surface.sum())},
        "cavity_depth": report_depth(rows),
    }
    if cap.pred is not None:
        report["mask"] = mask_scores(cap.pred, gt, inside)
        report["centerline"] = centerline_scores(cap.pred, inside, X, Y, doc)
    return report, reg, gt


def print_report(r: dict) -> None:
    reg = r["registration"]
    print(f"registration: {reg['method']}, residual {reg['rms_mm']:.2f} mm, {r['mm_per_px']:.3f} mm/px")
    for warning in reg["warnings"]:
        print(f"  WARNING {warning}")
    if "mask" in r:
        print(f"mask: {json.dumps(r['mask'])}")
        print(f"centerline: {json.dumps(r['centerline'])}")
    print(f"invalid depth: {json.dumps(r['invalid_depth'])}")
    print(f"cavity depth: {json.dumps(r['cavity_depth']['overall'])}")
    for label, row in r["cavity_depth"]["by_width_mm"].items():
        print(f"  width {label} mm: {json.dumps(row)}")
    if r["kind"] == "calibration":
        for label, row in r["cavity_depth"]["by_centerline"].items():
            print(f"  {label}: {json.dumps(row)}")


def build_parser() -> argparse.ArgumentParser:
    p = add_common_args(argparse.ArgumentParser(description=__doc__.split("\n")[0]))
    p.add_argument("--case", required=True, help="the snap case id")
    p.add_argument("--specimen", required=True, help="a folder under specimens/out")
    p.add_argument("--specimen-dir", type=Path, default=None, help="default specimens/out")
    p.add_argument("--no-pred", action="store_true", help="depth only: no prediction mask (e.g. the calibration plate)")
    p.add_argument("--no-icp", action="store_true", help="fail rather than fall back to ICP")
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        project = load_config(path=args.config, root=args.root)
    except ConfigError as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_USAGE
    logger = setup_logging(TOOL, project, verbose=args.verbose, quiet=args.quiet)
    summary = RunSummary()
    spec_dir = (args.specimen_dir or project.root / "specimens" / "out") / args.specimen
    try:
        if not (spec_dir / "crack.json").is_file():
            raise Precondition(f"{spec_dir / 'crack.json'} not found; run specimens/generate.py first")
        doc = json.loads((spec_dir / "crack.json").read_text())
        cap = load_capture(project.root, args.case, not args.no_pred)
        report, reg, gt = evaluate(cap, doc, spec_dir, allow_icp=not args.no_icp)
    except Precondition as exc:
        logger.error("%s", exc)
        summary.add_error(str(exc))
        summary.write(project, TOOL, "failed", EXIT_PRECONDITION)
        return EXIT_PRECONDITION
    report["case"] = args.case
    print_report(report)
    if args.dry_run:
        logger.info("dry run: nothing written")
    else:
        out_dir = project.root / "data" / "specimen_eval"
        out_dir.mkdir(parents=True, exist_ok=True)
        (out_dir / f"{args.case}__{args.specimen}.json").write_text(json.dumps(report, indent=1) + "\n", encoding="utf-8")
        write_overlay(cap, gt, reg, out_dir / f"{args.case}__{args.specimen}_overlay.png")
        print(f"wrote {out_dir / (args.case + '__' + args.specimen)}.json and _overlay.png")
    summary.write(project, TOOL, "ok", EXIT_OK)
    return EXIT_OK


if __name__ == "__main__":
    raise SystemExit(main())
