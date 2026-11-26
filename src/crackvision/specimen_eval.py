"""crackvision.specimen_eval — score a crack detection on a printed specimen against its exact truth, in plate mm.

One frame in (colour, aligned depth, intrinsics, the pipeline's detection), one report out:

  registration  the four dark fiducial holes are found in the colour image, told apart by the plate's asymmetric
                pattern, the pose is solved with PnP and refined on a RANSAC plane through the plate's depth.
                Fewer than four holes, or an assignment that is not clearly the best: RegistrationError. Never a guess.
  mask          precision / recall / F1 / IoU against mask.png, and the same with a 1 mm boundary tolerance
  centerline    distances between the detected centerline and the true ones, both directions (mean, p95, max), and
                the length recall (share of the true centerline within 1 mm of a detection) for each true line
  width         detected width against width_mm, in buckets of the true width
  path 3D       (when the pipeline gives lifted 3D points) height above the plate's top plane, and the normal's angle
  groove depth  measured cavity depth against depth_gt where the crack is at least 2 mm wide, and the share of crack
                pixels with no depth at all
  false positives  every candidate component is named by what it lies on (crack, pit, spall, fiducial, plain
                surface, off the plate; text / bright line / tape / cable / shadow edge when the frame's label image
                says so) and by which gate rejected it. A non-crack component that survives every gate is a failure.

Everything is mapped through the registered pose onto the plate's top plane (z = 0) and compared in the plate
frame of crack.json. `Criteria` holds the pass thresholds (config/specimen_eval.yaml) and is written into every
result. Poses are `p_cam = R @ p_plate + t` in metres, as in specimens/eval_specimen.py, whose registration idea
(ring depth around each hole, Kabsch, plane refit) this module keeps and extends.
"""

from __future__ import annotations

import itertools
import json
import math
import time
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

from crackvision import geometry
from crackvision.crack_path3d import ransac_plane
from crackvision.specimen import (LABEL_CRACK, LABEL_FIDUCIAL, LABEL_PIT, LABEL_SPALL, LABEL_SURFACE, Specimen)

SCHEMA = "crackvision.specimen_eval/2"
WIDTH_BUCKETS_MM = ((0.0, 1.0), (1.0, 2.0), (2.0, 3.0), (3.0, 99.0))
NOISE_K_MM_PER_M2 = 5.46            # measured (tools/measure_depth_noise.py): sigma_z = k z^2
PLATE_LABEL_NAMES = {0: "off_plate", LABEL_SURFACE: "plain_surface", LABEL_CRACK: "crack", LABEL_PIT: "pit",
                     LABEL_SPALL: "spall", LABEL_FIDUCIAL: "fiducial"}


@dataclass
class Criteria:
    """Pass thresholds for one frame. Proposed values; change them in config/specimen_eval.yaml."""
    main_centerline_mean_mm: float = 1.0
    main_centerline_p95_mm: float = 2.0
    main_length_recall: float = 0.90
    max_false_positive_survivors: int = 0
    registration_reproj_px: float = 1.0
    tolerance_mm: float = 1.0                 # the boundary tolerance and the length-recall distance
    min_groove_width_mm: float = 2.0

    @classmethod
    def from_file(cls, path: Path | None) -> "Criteria":
        if path is None or not Path(path).is_file():
            return cls()
        import yaml
        raw = yaml.safe_load(Path(path).read_text()) or {}
        known = {f for f in cls.__dataclass_fields__}
        return cls(**{k: v for k, v in (raw.get("criteria", raw) or {}).items() if k in known})


class RegistrationError(Exception):
    """The plate could not be registered. The frame is not scored against a guessed pose."""


@dataclass
class Registration:
    R: np.ndarray
    t: np.ndarray
    method: str
    fiducials_rc: np.ndarray               # (4, 2) detected (row, col) in fiducial-id order (a hidden one: projected)
    reproj_px_rms: float
    reproj_px_max: float
    pnp_reproj_px_rms: float
    plane_rms_mm: float | None
    plane_inliers: int
    pnp_vs_plane_normal_deg: float | None
    candidates: int
    warnings: list[str] = field(default_factory=list)
    parallax_shift_mm: float = 0.0          # largest correction applied to a fiducial centre (see register_plate)
    hidden_fiducials: list = field(default_factory=list)   # ids hidden by the gripper (the pose from the other 3)

    def summary(self) -> dict:
        return {"method": self.method, "reproj_px_rms": round(self.reproj_px_rms, 3),
                "reproj_px_max": round(self.reproj_px_max, 3), "pnp_reproj_px_rms": round(self.pnp_reproj_px_rms, 3),
                "plane_rms_mm": None if self.plane_rms_mm is None else round(self.plane_rms_mm, 3),
                "plane_inliers": self.plane_inliers,
                "pnp_vs_plane_normal_deg": None if self.pnp_vs_plane_normal_deg is None else round(self.pnp_vs_plane_normal_deg, 2),
                "candidates": self.candidates, "parallax_shift_mm": self.parallax_shift_mm,
                "hidden_fiducials": list(self.hidden_fiducials), "fiducials_rc": np.round(self.fiducials_rc, 2).tolist(),
                "R": np.round(self.R, 6).tolist(), "t_m": np.round(self.t, 6).tolist(), "warnings": self.warnings}


# ---- camera model helpers ------------------------------------------------------------------------------------

def rays_of_pixels(intr: geometry.Intrinsics, rows, cols) -> np.ndarray:
    """(..., 3) rays (x, y, 1) of pixels, with the repo's distortion model."""
    return geometry.deproject_pixels(intr, rows, cols, 1.0)


def project_points(intr: geometry.Intrinsics, pts_cam: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """(rows, cols) of camera-frame points: the exact inverse of geometry.deproject_pixels, by fixed-point iteration
    (the D405's distortion is a few thousandths, so five rounds converge far below a hundredth of a pixel)."""
    p = np.asarray(pts_cam, float)
    x, y = p[..., 0] / p[..., 2], p[..., 1] / p[..., 2]
    cols, rows = x * intr.fx + intr.ppx, y * intr.fy + intr.ppy
    for _ in range(6):
        r = geometry.deproject_pixels(intr, rows, cols, 1.0)
        cols = cols + (x - r[..., 0]) * intr.fx
        rows = rows + (y - r[..., 1]) * intr.fy
    return rows, cols


def plate_xy_of_image(intr: geometry.Intrinsics, R: np.ndarray, t: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Plate (x, y) mm where every image pixel's ray meets the plate's top plane z = 0."""
    rr, cc = np.indices((intr.height, intr.width))
    rays = rays_of_pixels(intr, rr, cc)
    n = R[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        s = (n @ t) / (rays @ n)
    plate = (rays * s[..., None] - t) @ R * 1000.0
    bad = ~np.isfinite(s) | (s <= 0)
    X, Y = plate[..., 0], plate[..., 1]
    X[bad], Y[bad] = np.nan, np.nan
    return X, Y


def image_coords_of_plate(spec: Specimen, intr: geometry.Intrinsics, R: np.ndarray, t: np.ndarray, coarse: int = 8
                          ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(map_rows, map_cols, in_view) of the plate raster's pixel centres on the plane z = 0. The projection is
    evaluated on every `coarse`-th pixel centre and interpolated bilinearly in between: it is a smooth map, and at a
    0.8 mm lattice the interpolation error is far below a hundredth of an image pixel."""
    X, Y = spec.pixel_centres()
    h, w = X.shape
    ri = np.unique(np.concatenate([np.arange(0, h, coarse), [h - 1]]))
    ci = np.unique(np.concatenate([np.arange(0, w, coarse), [w - 1]]))
    Xc, Yc = X[np.ix_(ri, ci)], Y[np.ix_(ri, ci)]
    pc = np.stack([Xc, Yc, np.zeros_like(Xc)], axis=-1) * 1e-3 @ R.T + t
    rows_c, cols_c = project_points(intr, pc)
    fr = np.interp(np.arange(h), ri, np.arange(len(ri)))
    fc = np.interp(np.arange(w), ci, np.arange(len(ci)))
    grid = np.meshgrid(fr, fc, indexing="ij")
    rows = ndimage.map_coordinates(rows_c, grid, order=1, mode="nearest")
    cols = ndimage.map_coordinates(cols_c, grid, order=1, mode="nearest")
    zc = ndimage.map_coordinates(pc[..., 2], grid, order=1, mode="nearest")
    in_view = (zc > 0) & (rows >= 0) & (rows <= intr.height - 1) & (cols >= 0) & (cols <= intr.width - 1)
    return rows.astype(np.float32), cols.astype(np.float32), in_view


def kabsch(a: np.ndarray, b: np.ndarray) -> tuple[np.ndarray, np.ndarray, float]:
    """Proper rigid transform with b ~ R @ a + t, and its rms residual."""
    ca, cb = a.mean(axis=0), b.mean(axis=0)
    u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
    d = np.sign(np.linalg.det(vt.T @ u.T))
    R = vt.T @ np.diag([1.0, 1.0, d]) @ u.T
    t = cb - R @ ca
    return R, t, float(np.sqrt(np.mean(np.sum(((R @ a.T).T + t - b) ** 2, axis=1))))


# ---- registration ------------------------------------------------------------------------------------------

def fiducial_candidates(rgb: np.ndarray, dia_px: float, max_candidates: int = 60) -> np.ndarray:
    """(N, 3) [row, col, score] of small round dark blobs, best first. The centre is the blob's dark core: under
    directional light the shaded wall of a hole drags a plain centroid sideways (specimens/eval_specimen.py).

    The black-hat response is thresholded at three levels and the blobs of all three are merged: a hole in shadow
    has a fraction of a lit hole's contrast and only separates from its surroundings at a low level, while at a low
    level alone the lit surface's pits and shading flood the list. The pattern match sorts the extra blobs out."""
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    k = max(5, 2 * int(math.ceil(1.2 * dia_px)) + 1)
    hat = cv2.morphologyEx(gray, cv2.MORPH_BLACKHAT, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
    top = max(float(np.percentile(hat, 99)) * 0.5, float(hat.mean() + 3 * hat.std()), 12.0)
    full = math.pi * (dia_px / 2) ** 2
    found: list[tuple[float, float, float]] = []
    for level in (top, max(0.6 * top, 10.0), max(0.35 * top, 8.0)):
        n, labels, stats, _ = cv2.connectedComponentsWithStats((hat >= level).astype(np.uint8), connectivity=8)
        for i in range(1, n):
            area, w, h = stats[i, cv2.CC_STAT_AREA], stats[i, cv2.CC_STAT_WIDTH], stats[i, cv2.CC_STAT_HEIGHT]
            if not max(2.0, 0.05 * full) <= area <= 1.8 * full + 4:
                continue
            if max(w, h) > 2.2 * min(w, h) + 1 or area < 0.4 * w * h or max(w, h) > 1.6 * dia_px + 2:
                continue
            x0, y0 = stats[i, cv2.CC_STAT_LEFT], stats[i, cv2.CC_STAT_TOP]
            blob = labels[y0:y0 + h, x0:x0 + w] == i
            strength = hat[y0:y0 + h, x0:x0 + w].astype(np.float64) * blob
            core = strength >= 0.6 * strength.max()
            wsum = float(strength[core].sum())
            rows, cols = np.nonzero(core)
            r = float((rows * strength[core]).sum() / wsum) + y0
            c = float((cols * strength[core]).sum() / wsum) + x0
            if any(math.hypot(r - fr, c - fc) < 0.6 * dia_px for _, fr, fc in found):
                continue                                     # the same blob, already found at a higher level
            roundness = min(w, h) / max(w, h)
            size_fit = math.exp(-abs(math.log(max(area, 1.0) / max(0.75 * full, 1.0))))
            found.append((float(strength.max()) * roundness * size_fit, r, c))
    found.sort(reverse=True)
    return np.array([(r, c, s) for s, r, c in found[:max_candidates]]).reshape(-1, 3)


def _ring_depth(depth_m: np.ndarray, r: float, c: float, r_in: float, r_out: float) -> float | None:
    """Median valid depth in a ring around (r, c): a hole has no trustworthy depth of its own."""
    h, w = depth_m.shape
    R = int(math.ceil(r_out))
    r0, r1, c0, c1 = max(int(r) - R, 0), min(int(r) + R + 1, h), max(int(c) - R, 0), min(int(c) + R + 1, w)
    rr, cc = np.mgrid[r0:r1, c0:c1]
    d = np.hypot(rr - r, cc - c)
    v = depth_m[r0:r1, c0:c1][(d >= r_in) & (d <= r_out)]
    v = v[np.isfinite(v)]
    return float(np.median(v)) if len(v) >= 6 else None


# ---- the plate's outline first (2026-11-12) -------------------------------------------------------------------
# On the real 2026-11-11 frames the whole-image fiducial search registered 4 of 12 views of the printed plate, 3 of
# them wrongly: the 3 mm holes are 5-7 px dots on a speckled print, among dozens of look-alike specks. The plate
# itself is the most obvious thing in the view (a light 150 x 100 mm rectangle 15 mm above a dark table), so it is
# found first, then each hole is looked for only where the outline puts it.

OUTLINE_SIZE_TOL = 0.25          # (kept for reference; the gate below is per side since the 2026-11-12 review)
OUTLINE_SIDE_TOL = 0.05          # every side within 5 % of its nominal length (12 real frames: <= 2.0 %)
HOLE_TEXTURE_PCT = 99.0          # a hole must be darker (black-hat) than this percentile of the plate's own texture
HOLE_REL = 0.4                   # ... and at least this fraction of the strongest of the four
HOLE_MIN_PCT = 6.0               # ... and at least this much (%) darker than its surroundings
OUTLINE_AGREE_MM = 4.0           # the holes' pose must put the plate's corners this close to the outline's
OUTLINE_MIN_FILL = 0.75          # region area / its enclosing rectangle
FIDUCIAL_SEARCH_MM = 4.0         # a hole is looked for this far around where the outline puts it
OUTLINE_MAX_RANGE_M = 0.5        # the plate is never further than this (the D405's sweet spot; the floor is ~1 m)


def cnt_of(comp: np.ndarray) -> np.ndarray:
    cnts, _ = cv2.findContours(comp.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    return max(cnts, key=cv2.contourArea).reshape(-1, 2).astype(np.float64)


def _line_intersection(l1, l2) -> np.ndarray | None:
    (vx1, vy1, x1, y1), (vx2, vy2, x2, y2) = l1, l2
    den = vx1 * vy2 - vy1 * vx2
    if abs(den) < 1e-9:
        return None
    s_ = ((x2 - x1) * vy2 - (y2 - y1) * vx2) / den
    return np.array([x1 + s_ * vx1, y1 + s_ * vy1])


def _quad_corners(hull: np.ndarray, contour: np.ndarray) -> np.ndarray:
    """The plate's four image corners (x, y): the hull vertex nearest each corner of the minimum-area box (robust
    under mild perspective), then each side refined by a line fitted to the contour points along its middle part,
    and the corners re-taken as the intersections of neighbouring sides."""
    hv = hull.reshape(-1, 2).astype(np.float64)
    box = cv2.boxPoints(cv2.minAreaRect(hull.astype(np.float32))).astype(np.float64)
    quad = _order_quad(np.array([hv[np.argmin(np.linalg.norm(hv - b, axis=1))] for b in box]))
    lines = []
    for i in range(4):
        a, b = quad[i], quad[(i + 1) % 4]
        ab = b - a
        L = float(np.linalg.norm(ab))
        if L < 10:
            return quad
        u = ab / L
        nrm = np.array([-u[1], u[0]])
        rel = contour - a
        along, off = rel @ u, rel @ nrm
        sel = (along > 0.15 * L) & (along < 0.85 * L) & (np.abs(off) < max(3.0, 0.03 * L))
        if sel.sum() < 8:
            return quad
        vx, vy, x0, y0 = cv2.fitLine(contour[sel].astype(np.float32), cv2.DIST_HUBER, 0, 0.01, 0.01).ravel()
        lines.append((float(vx), float(vy), float(x0), float(y0)))
    out = []
    for i in range(4):
        p = _line_intersection(lines[i - 1], lines[i])
        if p is None or np.linalg.norm(p - quad[i]) > 15:
            return quad
        out.append(p)
    return np.array(out)


def _order_quad(pts: np.ndarray) -> np.ndarray:
    c = pts.mean(axis=0)
    ang = np.arctan2(pts[:, 1] - c[1], pts[:, 0] - c[0])
    return pts[np.argsort(ang)]


RAISED_MIN_GREY = 25             # ... and not black (the table): a plate in a 50 % shadow stays far above this
RAISED_BAND_MM = (5.0, 25.0)     # a seed: what stands roughly a plate's height above the table ...
RAISED_PLANE_MM = 3.0            # ... then only what lies within this of the seed's OWN plane (the top, not the wall)


def _raised_above_table(depth_m: np.ndarray, intr: geometry.Intrinsics, near: np.ndarray,
                        rng: np.random.Generator) -> np.ndarray | None:
    """The plate's top by depth: pixels 5-25 mm above the dominant plane of the near depth (the table), or None if there is no such plane or
    nothing stands above it (e.g. the plate itself fills the view)."""
    rr, cc = np.nonzero(near)
    if len(rr) < 2000:
        return None
    pick = rng.choice(len(rr), min(len(rr), 8000), replace=False)
    pts = rays_of_pixels(intr, rr[pick], cc[pick]) * depth_m[rr[pick], cc[pick]][:, None]
    zmed = float(np.median(pts[:, 2]))
    thr = max(3.0 * NOISE_K_MM_PER_M2 * zmed ** 2, 1.5) * 1e-3
    pl = ransac_plane(pts, thr, rng, iters=200)
    if pl is None:
        return None
    nrm, a, inl = pl                                         # unit normal facing the camera
    # the dominant plane may be the PLATE when it fills much of the view: take a second plane from the rest, and
    # call "table" the one the other stands above (by about the plate's height)
    rest = pts[~inl]
    if len(rest) >= 300:
        pl2 = ransac_plane(rest, thr, rng, iters=200)
        if pl2 is not None and pl2[2].sum() >= 300:
            n2, a2, inl2 = pl2
            h21 = float(np.median((rest[inl2] - a) @ nrm)) * 1000.0      # plane 2 above plane 1, mm
            if -RAISED_BAND_MM[1] <= h21 <= -RAISED_BAND_MM[0]:         # plane 1 stands above plane 2: plane 2 = table
                nrm, a = n2, a2
    allp = rays_of_pixels(intr, rr, cc) * depth_m[rr, cc][:, None]
    h = ((allp - a) @ nrm) * 1000.0                          # mm toward the camera = above the table
    sel = (h >= RAISED_BAND_MM[0]) & (h <= RAISED_BAND_MM[1])
    if sel.sum() < 400:
        return None
    seed = allp[sel]
    pk = rng.choice(len(seed), min(len(seed), 6000), replace=False)
    top = ransac_plane(seed[pk], RAISED_PLANE_MM * 1e-3 / 2, rng, iters=200)   # the plate's top, tilted or not
    if top is None:
        return None
    n2, a2, _ = top
    keep = sel & (np.abs((allp - a2) @ n2) <= RAISED_PLANE_MM * 1e-3)
    out = np.zeros(depth_m.shape, bool)
    out[rr[keep], cc[keep]] = True
    return out if out.sum() >= 400 else None


OCCLUDER_GAP_M = 0.025           # the gripper: at least this far in front of the plate's plane ...
OCCLUDER_MIN_PX = 150            # ... with this many pixels of valid depth (its black body reads mostly no depth)
OCCLUDER_BODY_PX = 10            # ... and the no-depth dark pixels within this of them (its black body)


def _points_of(depth_m: np.ndarray, intr: geometry.Intrinsics) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """(rows, cols, (N, 3) camera points) of every valid-depth pixel: once per frame (2026-11-12 review: computed
    per candidate region, it made registration ~3x slower)."""
    rr, cc = np.nonzero(np.isfinite(depth_m))
    return rr, cc, rays_of_pixels(intr, rr, cc) * depth_m[rr, cc][:, None]


def _front_pieces(depth_m, gray, intr, nrm, a, pts):
    """(front, candidate, labels) of what stands >= OCCLUDER_GAP_M in front of a plane, or None."""
    finite = np.isfinite(depth_m)
    rr, cc, P = pts if pts is not None else _points_of(depth_m, intr)
    h = (P - a) @ nrm
    front = np.zeros(depth_m.shape, bool)
    front[rr[h > OCCLUDER_GAP_M], cc[h > OCCLUDER_GAP_M]] = True
    if front.sum() < OCCLUDER_MIN_PX:
        return None
    # the gripper's no-depth black body only right next to its measured part: the black table reads no depth in
    # patches too, and joined through those the "gripper" reached plate edges it never covered (masking real holes).
    # OpenCV morphology (scipy's made registration ~2x slower, 2026-11-12 review)
    cross = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))
    body = cv2.morphologyEx(front.astype(np.uint8), cv2.MORPH_CLOSE, cross, iterations=4).astype(bool)
    grown = cv2.dilate(body.astype(np.uint8), cross, iterations=OCCLUDER_BODY_PX).astype(bool)
    cand = body | (~finite & (gray < 60) & grown)
    lab, n = ndimage.label(cand)
    if n == 0:
        return None
    return front, cand, lab


def _occluder(depth_m: np.ndarray, gray: np.ndarray, intr: geometry.Intrinsics, plane: tuple,
              comp: np.ndarray, pts: tuple | None = None, cache: dict | None = None) -> np.ndarray | None:
    """What stands in front of the plate and touches it: the gripper in a trace frame. Pixels at least 25 mm in
    front of the plate's PLANE (not merely nearer: in an oblique view the far table is nearer than the plate's
    middle), plus the dark no-depth pixels right next to them (the gripper's black body), in the connected
    pieces that touch the plate region. None if nothing does."""
    nrm, a = plane                                   # unit normal facing the camera
    # candidates on (nearly) the same plane see the same gripper: once per plane (1 mm, 0.01) per frame
    key = (tuple(np.round(nrm, 2)), round(float(a @ nrm), 3))
    if cache is not None and key in cache:
        got = cache[key]
    else:
        got = _front_pieces(depth_m, gray, intr, nrm, a, pts)
        if cache is not None:
            cache[key] = got
    if got is None:
        return None
    front, cand, lab = got
    cross = cv2.getStructuringElement(cv2.MORPH_CROSS, (3, 3))
    near_comp = cv2.dilate(comp.astype(np.uint8), cross, iterations=3).astype(bool)
    touch = np.unique(lab[near_comp & cand])
    touch = touch[touch > 0]
    keep = [i for i in touch if (front & (lab == i)).sum() >= OCCLUDER_MIN_PX]
    if not keep:
        return None
    return np.isin(lab, keep)


def plate_outline(rgb: np.ndarray, depth_m: np.ndarray, intr: geometry.Intrinsics, spec: Specimen,
                  seed: int = 0) -> dict:
    """The plate as the bright, plate-sized, rectangular region at one depth: its four image corners (x, y), its top
    plane (camera frame) and the corners on that plane. Raises RegistrationError when no region qualifies."""
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    g = cv2.GaussianBlur(gray, (5, 5), 0)
    otsu, _ = cv2.threshold(g, 0, 255, cv2.THRESH_BINARY + cv2.THRESH_OTSU)
    f = 0.5 * (intr.fx + intr.fy)
    rng = np.random.default_rng(seed)
    best, why = None, []
    pts_all_frame, occ_cache = None, {}
    kern = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    finite = np.isfinite(depth_m)
    if not finite.any():
        raise RegistrationError("no valid depth")
    near_enough = finite & (np.nan_to_num(depth_m, nan=9.0) < min(OUTLINE_MAX_RANGE_M, float(np.nanpercentile(depth_m, 50)) + 0.15))
    # candidate regions: several brightness levels (with a white floor in view Otsu lands above the grey print and
    # cuts it apart) AND, independent of the light, what stands a plate's height above the table, on its own plane (a hard shadow edge
    # across the plate split every brightness region in 11 of 48 shadowed variants of the real frames, 2026-11-12)
    masks = []
    for level in sorted({int(otsu), int(0.75 * otsu), int(0.5 * otsu), 50, 70, 90, 120}):
        if level >= 25:     # bright AND near: a white floor a metre below would otherwise join the plate
            masks.append(cv2.morphologyEx(((g >= level) & near_enough).astype(np.uint8), cv2.MORPH_OPEN, kern))
    raised = _raised_above_table(depth_m, intr, near_enough, rng)
    if raised is not None:   # minus the black table's flying depth pixels at the plate's edge (a shadowed plate is >> 25)
        masks.append(cv2.morphologyEx((raised & (g >= RAISED_MIN_GREY)).astype(np.uint8), cv2.MORPH_OPEN,
                                      cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9))))
    for bright in masks:
        n, labels, stats, _ = cv2.connectedComponentsWithStats(bright, connectivity=8)
        for i in range(1, n):
            if stats[i, cv2.CC_STAT_AREA] < 400:
                continue
            comp = labels == i
            z = depth_m[comp]
            z = z[np.isfinite(z)]
            if len(z) < 200:
                continue
            zc = float(np.median(z))
            # one PLANE (the views are up to ~20 deg oblique: a 150 mm plate spans several cm of depth): the bright
            # pixels within a few mm of their dominant plane; the floor is far off it, the table 15 mm under it
            rr_, cc_ = np.nonzero(comp & np.isfinite(depth_m))
            pick = rng.choice(len(rr_), min(len(rr_), 6000), replace=False)
            pp = rays_of_pixels(intr, rr_[pick], cc_[pick]) * depth_m[rr_[pick], cc_[pick]][:, None]
            pl = ransac_plane(pp, max(3.0 * NOISE_K_MM_PER_M2 * zc ** 2, 1.0) * 1e-3, rng, iters=150)
            if pl is None:
                continue
            nrm_, a_, _inl = pl
            allr, allc = np.nonzero(comp & np.isfinite(depth_m))
            pts_all = rays_of_pixels(intr, allr, allc) * depth_m[allr, allc][:, None]
            near = np.abs((pts_all - a_) @ nrm_) < 0.006
            comp = np.zeros_like(comp)
            comp[allr[near], allc[near]] = True
            comp = ndimage.binary_fill_holes(cv2.morphologyEx(comp.astype(np.uint8), cv2.MORPH_OPEN, kern).astype(bool))
            if comp.sum() < 400:
                continue
            if pts_all_frame is None:
                pts_all_frame = _points_of(depth_m, intr)
            occ = _occluder(depth_m, gray, intr, (nrm_, a_), comp, pts_all_frame, occ_cache)
            if occ is not None:
                # the gripper across the plate (trace frames): the plate's pieces on either side of it, on the same
                # plane, are one plate; the hull bridges the hidden part (the plate is convex)
                lab_m, _n = ndimage.label(bright.astype(bool) | occ)
                ids = np.unique(lab_m[comp])
                region = np.isin(lab_m, ids[ids > 0]) & ~occ & np.isfinite(depth_m)
                rr2, cc2 = np.nonzero(region)
                on = np.abs((rays_of_pixels(intr, rr2, cc2) * depth_m[rr2, cc2][:, None] - a_) @ nrm_) < 0.006
                merged = np.zeros_like(comp)
                merged[rr2[on], cc2[on]] = True
                merged = ndimage.binary_fill_holes(cv2.morphologyEx(merged.astype(np.uint8), cv2.MORPH_OPEN, kern).astype(bool))
                pieces = [c for c in cv2.findContours(merged.astype(np.uint8), cv2.RETR_EXTERNAL,
                                                      cv2.CHAIN_APPROX_NONE)[0] if cv2.contourArea(c) >= 200]
                if not pieces:
                    continue
                comp = merged
                cnt = np.vstack(pieces)
                cpts = cnt.reshape(-1, 2)
                cnt_fit = cpts[~ndimage.binary_dilation(occ, iterations=4)[cpts[:, 1], cpts[:, 0]]].astype(np.float64)
            else:
                cnts, _ = cv2.findContours(comp.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
                cnt = max(cnts, key=cv2.contourArea)
                cnt_fit = cnt.reshape(-1, 2).astype(np.float64)
            hull = cv2.convexHull(cnt)                   # the crack's notch at the edge is inside the hull
            x0, y0, bw, bh = cv2.boundingRect(hull)
            if bw < 10 or bh < 10:
                continue
            if x0 <= 1 or y0 <= 1 or x0 + bw >= g.shape[1] - 1 or y0 + bh >= g.shape[0] - 1:
                why.append("cut by the image edge")
                continue
            quad = _quad_corners(hull, cnt_fit)
            hull_area = float(cv2.contourArea(hull))
            quad_fill = float(cv2.contourArea(quad.astype(np.float32))) / max(hull_area, 1.0)   # 4 corners explain it
            seen = comp
            if occ is not None:                          # hidden by the gripper counts, inside the hull only
                hm = np.zeros(comp.shape, np.uint8)
                cv2.fillConvexPoly(hm, hull.reshape(-1, 2).astype(np.int32), 1)
                seen = comp | (occ & hm.astype(bool))
            fill = float(seen.sum()) / max(hull_area, 1.0)                     # the crack + holes take some out
            rays_q = rays_of_pixels(intr, quad[:, 1], quad[:, 0])
            c3 = rays_q * ((a_ @ nrm_) / (rays_q @ nrm_))[:, None]            # the corners on the plate's plane
            sides = [float(np.linalg.norm(c3[i] - c3[(i + 1) % 4])) * 1000 for i in range(4)]
            L, W = (sides[0] + sides[2]) / 2, (sides[1] + sides[3]) / 2
            if W > L:
                L, W = W, L
            err = abs(L - spec.length_mm) / spec.length_mm + abs(W - spec.width_mm) / spec.width_mm
            # EVERY side on its own (round 2 of the review: averaging opposite sides let an outline with one side
            # 14 % short through, and four specks near its shifted holes "confirmed" a pose 2 mm off). Measured in 3D
            # on the plate's plane, so perspective does not matter: real frames are within 2 %.
            long_first = (sides[0] + sides[2]) >= (sides[1] + sides[3])
            nominal = [spec.length_mm, spec.width_mm] * 2 if long_first else [spec.width_mm, spec.length_mm] * 2
            size_bad = any(abs(sd_ - nm) / nm > OUTLINE_SIDE_TOL for sd_, nm in zip(sides, nominal))
            if size_bad or quad_fill < 0.93 or fill < 0.75:
                why.append(f"{L:.0f}x{W:.0f} mm, 4-corner fill {quad_fill:.2f}")
                continue
            if best is None or err < best[0]:
                best = (err, comp, hull, zc, cnt_fit)
    if best is None:
        raise RegistrationError("no bright plate-sized rectangle in view" + (f" (regions: {'; '.join(sorted(set(why), key=len)[-6:])})" if why else ""))
    _err, comp, hull, zc, cnt_fit = best
    quad = _quad_corners(hull, cnt_fit)
    # the plate's top plane from depth inside the (eroded) region
    inner = ndimage.binary_erosion(comp, iterations=6)
    rows, cols = np.nonzero(inner & np.isfinite(depth_m))
    if len(rows) < 200:
        raise RegistrationError("too little depth on the plate for its plane")
    sel = rng.choice(len(rows), min(len(rows), 20000), replace=False)
    pts = rays_of_pixels(intr, rows[sel], cols[sel]) * depth_m[rows[sel], cols[sel]][:, None]
    plane = ransac_plane(pts, max(3.0 * NOISE_K_MM_PER_M2 * zc ** 2, 0.4) * 1e-3, rng, iters=250)
    if plane is None:
        raise RegistrationError("no plane on the plate region")
    nrm, a, inl = plane
    rays = rays_of_pixels(intr, quad[:, 1], quad[:, 0])
    corners3 = rays * ((a @ nrm) / (rays @ nrm))[:, None]
    return {"corners_xy": quad, "corners3": corners3, "plane": (nrm, a), "region": comp, "depth_m": zc,
            "plane_inliers": int(inl.sum())}


def _outline_poses(spec: Specimen, corners3: np.ndarray) -> list[tuple[float, np.ndarray, np.ndarray]]:
    """Plate poses (rms m, R, t) that map the plate's corners onto the outline's: every cyclic order and both
    directions, kept if the long side lands on the long side and the plate's +z faces the camera."""
    L, W = spec.length_mm * 1e-3, spec.width_mm * 1e-3
    plate_c = np.array([[0, 0, 0], [L, 0, 0], [L, W, 0], [0, W, 0]], float)
    out = []
    for direction in (1, -1):
        seq = corners3[::direction]
        for k in range(4):
            cand = np.roll(seq, k, axis=0)
            R, t, rms = kabsch(plate_c, cand)
            if float(R[:, 2] @ t) < 0 and rms < 0.012:
                out.append((rms, R, t))
    return out


def _crack_contrast(gray: np.ndarray, intr: geometry.Intrinsics, spec: Specimen, R: np.ndarray, t: np.ndarray,
                    exclude: np.ndarray | None = None) -> float:
    """Mean grey of the plain plate minus mean grey where this pose puts the crack: large for the right pose.
    `exclude`: pixels to leave out (the black gripper would otherwise count as 'crack' for a wrong pose)."""
    X, Y = plate_xy_of_image(intr, R, t)
    ok = np.isfinite(X) & np.isfinite(Y)
    r, c, inside = spec.xy_to_pixel(np.nan_to_num(X, nan=-1e6), np.nan_to_num(Y, nan=-1e6))
    on = ok & inside
    lab = np.zeros(gray.shape, np.uint8)
    lab[on] = spec.labels[r[on], c[on]]
    crack, plain = lab == LABEL_CRACK, lab == LABEL_SURFACE
    if exclude is not None:
        crack, plain = crack & ~exclude, plain & ~exclude
    if crack.sum() < 20 or plain.sum() < 200:
        return -1e9
    return float(gray[plain].mean() - gray[crack].mean())


THREE_HOLE_NOTE = "pose from 3 holes (one under the gripper): ~1.2 mm at the plate's corners, less inside"
HOLE_RIVAL = 0.85                # a second blob this dark (vs the peak) and hole-sized near a hole: ambiguous


def _fiducials_near(hat: np.ndarray, intr: geometry.Intrinsics, spec: Specimen, R: np.ndarray, t: np.ndarray,
                    radius_px: float, dia_px: float = 0.0) -> tuple[np.ndarray, np.ndarray]:
    """For each fiducial, the darkest-core blob (black-hat) within radius_px of where (R, t) puts it:
    ((4, 2) row/col, (4,) strength)."""
    plate = np.column_stack([spec.fiducials_mm, np.zeros(len(spec.fiducials_mm))]) * 1e-3
    rr, cc = project_points(intr, plate @ R.T + t)
    H, W = hat.shape
    picks, strength = [], []
    rad = int(math.ceil(radius_px))
    for r0, c0 in zip(rr, cc):
        if not (0 <= r0 < H and 0 <= c0 < W):
            picks.append((r0, c0)); strength.append(0.0)
            continue
        y0, y1 = max(int(r0) - rad, 0), min(int(r0) + rad + 1, H)
        x0, x1 = max(int(c0) - rad, 0), min(int(c0) + rad + 1, W)
        win = hat[y0:y1, x0:x1].astype(np.float64)
        yy, xx = np.mgrid[y0:y1, x0:x1]
        win = np.where(np.hypot(yy - r0, xx - c0) <= radius_px, win, 0.0)
        m = float(win.max())
        if m <= 0:
            picks.append((r0, c0)); strength.append(0.0)
            continue
        # the blob at the peak only; a second strong blob in the window (a speck or pit next to the hole) makes the
        # pick ambiguous: not found (2026-11-12 review: the centroid of both, or of the wrong one, gave poses 1-2 mm
        # off, unwarned)
        lab_w, n_w = ndimage.label(win >= 0.6 * m)
        iy, ix = np.unravel_index(int(np.argmax(win)), win.shape)
        wy, wx = np.mgrid[0:win.shape[0], 0:win.shape[1]]
        # the hole's own area around the peak (a faint hole breaks into fragments; their centroid is the hole's)
        core = (win >= 0.6 * m) & (np.hypot(wy - iy, wx - ix) <= max(dia_px, 2.0))
        ambiguous = False
        for j in range(1, n_w + 1):     # real holes: side blobs <= 0.81 of the peak (12 frames); a hole-like speck ~1
            bj = (lab_w == j) & ~core
            if not bj.any():
                continue
            yj, xj = np.nonzero(bj)
            if (float(win[bj].max()) >= HOLE_RIVAL * m and bj.sum() >= 0.4 * core.sum()
                    and np.hypot(yj.mean() - iy, xj.mean() - ix) >= dia_px):
                ambiguous = True
        if ambiguous:
            picks.append((r0, c0)); strength.append(0.0)
            continue
        wsum = float(win[core].sum())
        picks.append((float((yy[core] * win[core]).sum() / wsum), float((xx[core] * win[core]).sum() / wsum)))
        strength.append(m)
    return np.array(picks), np.array(strength)


def _outline_disagreement_mm(reg: "Registration", out: dict, intr: geometry.Intrinsics, spec: Specimen,
                             mm_per_px: float) -> float:
    """Largest distance (mm, at the plate's depth) from a plate corner projected with reg's pose to the nearest
    corner of the detected outline."""
    plate_c = np.array([[0, 0, 0], [spec.length_mm, 0, 0], [spec.length_mm, spec.width_mm, 0],
                        [0, spec.width_mm, 0]]) * 1e-3
    rr, cc = project_points(intr, plate_c @ reg.R.T + reg.t)
    q = out["corners_xy"]
    d = sorted(float(np.min(np.hypot(rr[i] - q[:, 1], cc[i] - q[:, 0]))) * mm_per_px for i in range(4))
    # the SECOND largest: 3 of 4 corners must agree. One outline corner lost in a dim corner of the image is the
    # outline's fault (review round 2), while a pose spoiled by mistaken holes moves most of the corners.
    return d[2]


def register_plate_outline(rgb: np.ndarray, depth_m: np.ndarray, intr: geometry.Intrinsics, spec: Specimen, *,
                           seed: int = 0, parallax_correction: bool = True, max_pattern_rms_mm: float = 1.0,
                           allow_coarse: bool = False) -> Registration:
    """Outline -> the two 180-degree poses -> the crack decides which -> each hole found near where that pose puts it
    -> the precise pose from the four holes (_pose_from_picks). If the holes cannot be confirmed, the pose from the
    outline itself, with a warning (a few mm)."""
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    out = plate_outline(rgb, depth_m, intr, spec, seed=seed)
    poses = _outline_poses(spec, out["corners3"])
    if not poses:
        raise RegistrationError("the bright rectangle does not fit the plate's 150 x 100 mm corners")
    # the gripper in front of the plate (trace frames), found once: left out of the orientation test and the holes
    occ = _occluder(depth_m, gray, intr, out["plane"], out["region"])
    occ_wide = ndimage.binary_dilation(occ, iterations=3) if occ is not None else None
    scored = sorted(((_crack_contrast(gray, intr, spec, R, t, occ_wide), rms, R, t) for rms, R, t in poses),
                    key=lambda x: -x[0])
    contrast, rms_o, R, t = scored[0]
    second = max((s_[0] for s_ in scored[1:]), default=-1e9)
    warnings = []
    if contrast < 8.0:
        raise RegistrationError(f"the crack is not where the outline's best pose puts it (contrast {contrast:.1f} grey levels)")
    if second > 0.7 * contrast:
        warnings.append(f"orientation from the crack is not clear-cut ({contrast:.1f} vs {second:.1f} grey levels)")
    mm_per_px = 1000.0 * out["depth_m"] / (0.5 * (intr.fx + intr.fy))
    dia_px = spec.fiducial_diameter_mm / mm_per_px
    k = max(5, 2 * int(math.ceil(1.2 * dia_px)) + 1)
    # how much darker than its own surroundings, in % (black-hat / closing): a hole in a shadow or under a dim lamp
    # is as dark RELATIVE to its neighbourhood as one in full light (2026-11-12 review round 2: raw black-hat values
    # follow the light, and a half-image shadow refused frames that registered correctly)
    closed = cv2.morphologyEx(gray, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (k, k)))
    hat = 100.0 * (closed.astype(np.float32) - gray.astype(np.float32)) / np.maximum(closed.astype(np.float32), 16.0)
    # the gripper in front of the plate (trace frames): its black body and its edge are neither holes nor plain
    # plate surface (2026-11-12: a hole pick dragged onto the gripper's edge gave poses 1.1 mm off, unwarned)
    hidden = None
    if occ is not None:
        hidden = ndimage.binary_dilation(occ, iterations=max(4, int(round(dia_px))))
        hat[hidden] = 0.0
    radius = max(FIDUCIAL_SEARCH_MM / mm_per_px, 4.0)
    # 2026-11-12 review: the p90 of the print's texture let specks pass as holes, and a shifted outline then got
    # "confirmed" by four specks: a hole must be darker than nearly all of the PLAIN surface's texture (the crack,
    # pits and holes left out, from the coarse pose) and comparable to the other holes
    X, Y = plate_xy_of_image(intr, R, t)
    okxy = np.isfinite(X) & np.isfinite(Y)
    r_, c_, ins = spec.xy_to_pixel(np.nan_to_num(X, nan=-1e6), np.nan_to_num(Y, nan=-1e6))
    lab = np.where(okxy & ins, spec.labels[r_, c_], 0)
    plain_m = ndimage.binary_erosion(lab == LABEL_SURFACE, iterations=3) & ~ndimage.binary_dilation(
        np.isin(lab, (LABEL_CRACK, LABEL_PIT, LABEL_SPALL, LABEL_FIDUCIAL)), iterations=max(3, int(round(2 * dia_px))))
    if hidden is not None:
        plain_m &= ~hidden
    plain = hat[plain_m]
    floor_ = max(float(np.percentile(plain, HOLE_TEXTURE_PCT)) if plain.size > 500 else HOLE_MIN_PCT, HOLE_MIN_PCT)

    def holes(Rc, tc):
        pk, st = _fiducials_near(hat, intr, spec, Rc, tc, radius, dia_px)
        return pk, st, (st > floor_) & (st >= HOLE_REL * max(float(st.max()), 1e-9))
    picks, strength, found = holes(R, t)
    # the other 180-degree pose: two of its four hole positions coincide with real holes (the pattern is symmetric
    # but for one corner), so only the two that differ can tell the poses apart. Refuse when those are as convincing
    # for the other pose AND the crack does not decide clearly either.
    for c2, _r2, R2, t2 in scored[1:]:
        if math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(R2.T @ R) - 1) / 2)))) < 90:
            continue
        p2, st2, f2 = holes(R2, t2)
        differ = np.array([np.min(np.hypot(*(picks - q).T)) > radius for q in p2])     # flipped holes not on ours
        mine = np.array([np.min(np.hypot(*(p2 - q).T)) > radius for q in picks])
        holes_ambiguous = differ.any() and f2[differ].all() and st2[differ].sum() > 0.67 * strength[mine].sum()
        if holes_ambiguous and c2 > 0.5 * contrast:
            raise RegistrationError(f"both 180-degree poses fit: the distinguishing holes (strength "
                                    f"{strength[mine].sum():.0f} vs {st2[differ].sum():.0f}) and the crack (contrast "
                                    f"{contrast:.1f} vs {c2:.1f}) do not decide: refusing to guess")
        break
    use = None
    if hidden is not None:
        # a hole whose search disk reaches the gripper is HIDDEN, found or not: half its dark response is masked and
        # its pick would be pulled off (2026-11-12 review: 2 mm picks, 1.1 mm poses, unwarned). One hidden hole:
        # the pose from the other three, if all three are found; more: refuse.
        pr, pc = project_points(intr, np.column_stack([spec.fiducials_mm, np.zeros(len(found))]) * 1e-3 @ R.T + t)
        dist = ndimage.distance_transform_edt(~hidden)
        near_g = np.array([not (0 <= int(round(r_)) < hidden.shape[0] and 0 <= int(round(c_)) < hidden.shape[1])
                           or dist[int(round(r_)), int(round(c_))] <= radius + dia_px for r_, c_ in zip(pr, pc)])
        if near_g.sum() == 1 and found[~near_g].all():
            use = np.flatnonzero(~near_g)
            # three holes average less and the corners extrapolate further: ~1.2 mm at the plate's corners on real
            # frames (four holes: ~0.5), so not labelled precise (2026-11-12 review)
            warnings.append(THREE_HOLE_NOTE)
        elif near_g.any():
            warnings.append(f"{int(near_g.sum())} hole(s) at the gripper's edge")
            found = found & ~near_g
    if (found.all() and use is None) or use is not None:
        try:
            reg = _pose_from_picks(picks, depth_m, intr, spec, dia_px, len(picks), seed=seed,
                                   parallax_correction=parallax_correction, max_pattern_rms_mm=max_pattern_rms_mm,
                                   warnings=warnings, method="outline+fiducials", use=use)
            off = _outline_disagreement_mm(reg, out, intr, spec, mm_per_px)
            if off > OUTLINE_AGREE_MM:
                raise RegistrationError(f"the holes' pose puts a plate corner {off:.1f} mm from the outline's "
                                        f"(limit {OUTLINE_AGREE_MM} mm): a hole was probably mistaken")
            return reg
        except RegistrationError as exc:
            warnings.append(f"holes near the outline did not give a clean pose ({exc})")
    else:
        warnings.append(f"{int((~found).sum())} of 4 holes not found near the outline (strength "
                        f"{np.round(strength, 1).tolist()} vs texture {floor_:.1f})")
    if not allow_coarse:
        raise RegistrationError("the plate's outline was found, but not its four holes: " + "; ".join(warnings))
    # the outline's own pose: corners on the depth plane (a few mm; the edge and the side wall blur the corners)
    warnings.append("pose from the plate's outline only (corners, +-3 mm): not for millimetre scoring")
    plate_c = np.array([[0, 0, 0], [spec.length_mm, 0, 0], [spec.length_mm, spec.width_mm, 0], [0, spec.width_mm, 0]]) * 1e-3
    rr, cc = project_points(intr, plate_c @ R.T + t)
    e = np.array([np.min(np.hypot(rr[i] - out["corners_xy"][:, 1], cc[i] - out["corners_xy"][:, 0])) for i in range(4)])
    return Registration(R, t, "outline", picks, float(np.sqrt(np.mean(e ** 2))), float(e.max()), float(np.sqrt(np.mean(e ** 2))),
                        None, out["plane_inliers"], None, 0, warnings)


def register_plate(rgb: np.ndarray, depth_u16: np.ndarray | None, depth_scale: float | None,
                   intr: geometry.Intrinsics, spec: Specimen, *, seed: int = 0, max_candidates: int = 60,
                   pair_tolerance_mm: float = 4.0, parallax_correction: bool = True,
                   max_pattern_rms_mm: float = 1.0, method: str = "auto") -> Registration:
    """The plate's pose. method 'auto' (default since 2026-11-12): the outline first (register_plate_outline), the
    whole-image fiducial pattern search if the outline fails; 'pattern' / 'outline': only that one."""
    if depth_u16 is None or depth_scale is None or not np.asarray(depth_u16).any():
        raise RegistrationError("no depth: the plate cannot be registered (the image scale is unknown)")
    if method in ("auto", "outline"):
        depth_m0 = geometry.classify_depth(depth_u16, depth_scale).depth_m
        try:
            return register_plate_outline(rgb, depth_m0, intr, spec, seed=seed, parallax_correction=parallax_correction,
                                          max_pattern_rms_mm=max_pattern_rms_mm)
        except RegistrationError as exc:
            if method == "outline":
                raise
            outline_why = str(exc)
        try:
            reg = register_plate(rgb, depth_u16, depth_scale, intr, spec, seed=seed, max_candidates=max_candidates,
                                 pair_tolerance_mm=pair_tolerance_mm, parallax_correction=parallax_correction,
                                 max_pattern_rms_mm=max_pattern_rms_mm, method="pattern")
        except RegistrationError as exc:
            raise RegistrationError(f"outline: {outline_why}; fiducial pattern: {exc}") from exc
        reg.warnings.append(f"outline failed ({outline_why}); pose from the whole-image fiducial pattern")
        return reg
    if depth_u16 is None or depth_scale is None or not np.asarray(depth_u16).any():
        raise RegistrationError("no depth: the plate cannot be registered (the image scale is unknown)")
    depth_m = geometry.classify_depth(depth_u16, depth_scale).depth_m
    if not np.isfinite(depth_m).any():
        raise RegistrationError("no valid depth in the working range")
    f = 0.5 * (intr.fx + intr.fy)
    mm_per_px = 1000.0 * float(np.nanmedian(depth_m)) / f
    dia_px = spec.fiducial_diameter_mm / mm_per_px
    cand = fiducial_candidates(rgb, dia_px, max_candidates)
    plate = np.column_stack([spec.fiducials_mm, np.zeros(len(spec.fiducials_mm))]) * 1e-3
    nfid = len(plate)
    if len(cand) < nfid:
        raise RegistrationError(f"only {len(cand)} fiducial candidate(s) in the image; all {nfid} holes must be in view")
    # 3D position of each candidate from the surface depth around it
    pts3, keep = [], []
    for k, (r, c, _) in enumerate(cand):
        z = _ring_depth(depth_m, r, c, 1.0 * dia_px + 1, 2.2 * dia_px + 2)
        if z is not None:
            pts3.append(rays_of_pixels(intr, r, c) * z)
            keep.append(k)
    if len(keep) < nfid:
        raise RegistrationError(f"only {len(keep)} of {len(cand)} fiducial candidates have surface depth around them; "
                                f"{nfid} are needed")
    pts3, keep = np.array(pts3), np.array(keep)
    tol = pair_tolerance_mm * 1e-3
    d_plate = np.linalg.norm(plate[:, None] - plate[None], axis=2)
    d_cand = np.linalg.norm(pts3[:, None] - pts3[None], axis=2)
    # every four blobs whose six pairwise distances match the plate's, fiducial-id order (the asymmetric corner makes
    # the order unique); vectorised over the candidates so a few hundred blobs cost nothing
    fits: list[tuple[float, tuple[int, ...], np.ndarray]] = []
    close = lambda col, dd: np.abs(d_cand[:, col] - dd) < tol                # noqa: E731
    centre_plate = np.array([spec.length_mm / 2, spec.width_mm / 2, 0.0]) * 1e-3
    for i0, i1 in np.argwhere(np.abs(d_cand - d_plate[0, 1]) < tol):
        for i2 in np.flatnonzero(close(i0, d_plate[0, 2]) & close(i1, d_plate[1, 2])):
            for i3 in np.flatnonzero(close(i0, d_plate[0, 3]) & close(i1, d_plate[1, 3]) & close(i2, d_plate[2, 3])):
                chosen = (int(i0), int(i1), int(i2), int(i3))
                if len(set(chosen)) < nfid:
                    continue
                Rk, tk, rms = kabsch(plate, pts3[list(chosen)])
                if float(Rk[:, 2] @ tk) < 0:                                  # the plate's +z faces the camera
                    fits.append((rms, chosen, Rk @ centre_plate + tk))
    if not fits:
        raise RegistrationError(f"{len(cand)} dark blobs found, but no four of them match the plate's fiducial "
                                f"pattern within {pair_tolerance_mm} mm: are all four holes in view and lit?")
    fits.sort(key=lambda f: f[0])
    # a second match within 1.5x of the best one's residual that puts the plate somewhere else: refuse. (One that
    # differs by a neighbouring blob and lands the plate in the same place is the same answer.) More than about 60
    # candidates makes such accidental matches common (measured on the synthetic set), hence the cap above.
    for rms, _, centre in fits[1:]:
        if rms < 1.5 * fits[0][0] and float(np.linalg.norm(centre - fits[0][2])) > 3e-3:
            raise RegistrationError(f"the fiducial pattern fits in two places (residuals {fits[0][0] * 1000:.2f} and "
                                    f"{rms * 1000:.2f} mm, {np.linalg.norm(centre - fits[0][2]) * 1000:.0f} mm apart): "
                                    "refusing to guess the plate's pose")
    chosen = list(fits[0][1])
    picks = cand[keep[chosen], :2]                              # (row, col), fiducial-id order
    return _pose_from_picks(picks, depth_m, intr, spec, dia_px, len(cand), seed=seed,
                            parallax_correction=parallax_correction, max_pattern_rms_mm=max_pattern_rms_mm)


def _pose_from_picks(picks: np.ndarray, depth_m: np.ndarray, intr: geometry.Intrinsics, spec: Specimen,
                     dia_px: float, n_candidates: int, *, seed: int = 0, parallax_correction: bool = True,
                     max_pattern_rms_mm: float = 1.0, warnings: list[str] | None = None,
                     method: str = "pnp+plane", use: np.ndarray | None = None) -> Registration:
    """The precise pose from the four fiducial picks (row, col; fiducial-id order): PnP, the depth plane through the
    plate's top inside the fiducials, the fiducial rays on that plane (+ the two-colour parallax correction)."""
    plate = np.column_stack([spec.fiducials_mm, np.zeros(len(spec.fiducials_mm))]) * 1e-3
    picks_all = np.asarray(picks, float)
    if use is not None:          # a hole hidden by the gripper: the pose from the other three
        use = np.asarray(use, int)
        plate, picks = plate[use], picks_all[use]
    nfid = len(plate)
    warnings = list(warnings or [])
    plate0 = plate.copy()
    rays = rays_of_pixels(intr, picks[:, 0], picks[:, 1])
    # PnP on the normalised rays (identity camera matrix: the distortion is already removed)
    img = np.ascontiguousarray(rays[:, :2], dtype=np.float64).reshape(-1, 1, 2)
    obj = np.ascontiguousarray(plate, dtype=np.float64).reshape(-1, 1, 3)
    sols = []
    try:
        n_sol, rvecs, tvecs, _ = cv2.solvePnPGeneric(obj, img, np.eye(3), None,
                                                     flags=cv2.SOLVEPNP_IPPE if nfid >= 4 else cv2.SOLVEPNP_SQPNP)
        sols = [(cv2.Rodrigues(rv)[0], tv.ravel()) for rv, tv in zip(rvecs, tvecs)]
    except cv2.error:
        ok, rv, tv = cv2.solvePnP(obj, img, np.eye(3), None, flags=cv2.SOLVEPNP_ITERATIVE)
        if ok:
            sols = [(cv2.Rodrigues(rv)[0], tv.ravel())]
    sols = [(Rp, tp) for Rp, tp in sols if float(Rp[:, 2] @ tp) < 0]
    if not sols:
        raise RegistrationError("PnP found no pose with the plate facing the camera")

    def reproj(Rp: np.ndarray, tp: np.ndarray) -> np.ndarray:
        rr, cc = project_points(intr, plate @ Rp.T + tp)
        return np.hypot(rr - picks[:, 0], cc - picks[:, 1])

    # the depth plane through the plate's top, inside the fiducial quadrilateral
    quad = np.array([[c, r] for r, c in picks], dtype=np.float32)
    region = np.zeros(depth_m.shape, np.uint8)
    cv2.fillConvexPoly(region, cv2.convexHull(quad).astype(np.int32), 1)
    region = ndimage.binary_erosion(region.astype(bool), iterations=max(2, int(round(dia_px))))
    rows, cols = np.nonzero(region & np.isfinite(depth_m))
    plane = None
    if len(rows) >= 200:
        rng = np.random.default_rng(seed)
        sel = rng.choice(len(rows), min(len(rows), 20000), replace=False)
        p = rays_of_pixels(intr, rows[sel], cols[sel]) * depth_m[rows[sel], cols[sel]][:, None]
        zmed = float(np.median(p[:, 2]))
        thresh = max(3.0 * NOISE_K_MM_PER_M2 * zmed ** 2, 0.4) * 1e-3
        plane = ransac_plane(p, thresh, rng, iters=250)
    Rb, tb = min(sols, key=lambda s: float(np.sqrt(np.mean(reproj(*s) ** 2))))
    pnp_rms = float(np.sqrt(np.mean(reproj(Rb, tb) ** 2)))
    if plane is None:
        warnings.append("no depth plane inside the fiducials: pose from PnP only")
        e = reproj(Rb, tb)
        return Registration(Rb, tb, "pnp", picks, float(np.sqrt(np.mean(e ** 2))), float(e.max()), pnp_rms, None, 0,
                            None, n_candidates, warnings)
    n, a, inl = plane
    # the PnP solution that agrees with the depth plane (IPPE's two poses differ in tilt)
    Rb, tb = max(sols, key=lambda s: float(s[0][:, 2] @ n))
    ang = math.degrees(math.acos(min(1.0, abs(float(Rb[:, 2] @ n)))))
    hits = rays * ((a @ n) / (rays @ n))[:, None]               # the fiducial rays on the plane
    R2, t2, rms2 = kabsch(plate, hits)
    shift_mm = 0.0
    if parallax_correction and not spec.single_color:
        # What the image shows of a two-colour hole is its dark part, which starts color_change_depth below the
        # rim. Seen off-axis, that part is the rim circle cut by the same circle shifted by depth * tan(view
        # angle): a lens whose centre sits half that shift toward the camera's foot point. Put the expected dark
        # centres, not the hole centres, where the detections are (two rounds: the shift depends on the pose).
        for _ in range(2):
            cam = -(R2.T @ t2)                                  # camera centre in the plate frame, m
            shift = 0.5 * spec.color_change_depth_mm * 1e-3 * (cam[:2] - plate0[:, :2]) / max(cam[2], 1e-6)
            plate = plate0 + np.column_stack([shift, np.zeros(nfid)])
            R2, t2, rms2 = kabsch(plate, hits)
        shift_mm = float(np.linalg.norm(shift, axis=1).max()) * 1000.0
    if float(R2[:, 2] @ t2) >= 0:
        raise RegistrationError("the depth plane gives a pose with the plate facing away from the camera")
    e = reproj(R2, t2)
    if rms2 * 1000 > max_pattern_rms_mm:
        # four blobs that match the pattern only roughly: one of them is something else near a hole
        raise RegistrationError(f"the four blobs fit the plate's fiducial pattern only to {rms2 * 1000:.2f} mm "
                                f"(limit {max_pattern_rms_mm} mm): one of them is probably not a fiducial")
    plane_rms = float(np.sqrt(np.mean(((p[inl] - a) @ n) ** 2))) * 1000.0
    hidden_ids: list[int] = []
    if use is not None:          # report all four, the hidden one where the pose puts it
        full = np.column_stack([spec.fiducials_mm, np.zeros(len(spec.fiducials_mm))]) * 1e-3
        hr, hc = project_points(intr, full @ R2.T + t2)
        hidden_ids = [i for i in range(len(full)) if i not in set(use.tolist())]
        picks = picks_all.copy()
        picks[hidden_ids] = np.column_stack([hr, hc])[hidden_ids]
    return Registration(R2, t2, method, picks, float(np.sqrt(np.mean(e ** 2))), float(e.max()), pnp_rms,
                        plane_rms, int(inl.sum()), ang, n_candidates, warnings, parallax_shift_mm=round(shift_mm, 3),
                        hidden_fiducials=hidden_ids)


# ---- scoring -------------------------------------------------------------------------------------------------

@dataclass
class Detection:
    """What the pipeline produced for one frame."""
    mask: np.ndarray                              # bool (H, W): the accepted crack mask
    components: list[dict] | None = None          # crack_filter rows of every candidate (accepted or not)
    component_labels: np.ndarray | None = None    # int (H, W): candidate ids
    paths3d: list[dict] | None = None             # [{"kind", "points_cam_m" (N, 3), "normals_cam" (N, 3)}]
    runtime_s: dict = field(default_factory=dict)


def _stats(d: np.ndarray) -> dict | None:
    d = np.asarray(d, float)
    d = d[np.isfinite(d)]
    if d.size == 0:
        return None
    return {"n": int(d.size), "mean": round(float(d.mean()), 3), "p95": round(float(np.percentile(d, 95)), 3),
            "max": round(float(d.max()), 3)}


def _ratio(a: float, b: float) -> float | None:
    return round(float(a) / float(b), 4) if b else None


def _disk(radius_px: int) -> np.ndarray:
    return cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (2 * radius_px + 1, 2 * radius_px + 1))


def mask_metrics(det_img: np.ndarray, gt_img: np.ndarray, on_plate: np.ndarray, area_mm2: np.ndarray,
                 det_plate: np.ndarray, gt_plate: np.ndarray, in_view: np.ndarray, tol_px: int) -> dict:
    """Precision / recall / F1 / IoU of the detection against the true crack mouth, on the plate.

    The strict numbers are counted over image pixels (the detection's own raster: nothing is resampled, so a
    detection equal to the truth scores exactly 1), each weighted by the area it covers on the plate, so they are
    ratios of mm^2. The tolerant numbers allow `tol_px` plate-raster pixels (1 mm) at the boundary and are counted
    in the plate raster."""
    w = np.where(on_plate, np.nan_to_num(area_mm2), 0.0)
    det, gt = det_img & on_plate, gt_img & on_plate
    tp, fp, fn = float(w[det & gt].sum()), float(w[det & ~gt].sum()), float(w[~det & gt].sum())
    any_ = bool(det.any() or gt.any())
    dp, gp = det_plate & in_view, gt_plate & in_view
    grow = lambda m: cv2.dilate(m.astype(np.uint8), _disk(tol_px)) > 0        # noqa: E731
    # an empty detection scores zero, not "undefined": a frame the model missed must pull the average down
    p_t = _ratio((dp & grow(gp)).sum(), dp.sum()) if dp.any() else (0.0 if any_ else None)
    r_t = _ratio((gp & grow(dp)).sum(), gp.sum()) if gp.any() else (0.0 if any_ else None)
    f_t = (round(2 * p_t * r_t / (p_t + r_t), 4) if (p_t and r_t) else 0.0) if any_ else None
    return {"precision": (_ratio(tp, tp + fp) if det.any() else 0.0) if any_ else None,
            "recall": (_ratio(tp, tp + fn) if gt.any() else 0.0) if any_ else None,
            "f1": _ratio(2 * tp, 2 * tp + fp + fn) if any_ else None, "iou": _ratio(tp, tp + fp + fn) if any_ else None,
            "precision_tol": p_t, "recall_tol": r_t, "f1_tol": f_t,
            "det_mm2": round(tp + fp, 2), "gt_mm2": round(tp + fn, 2)}


def evaluate_frame(spec: Specimen, rgb: np.ndarray, depth_u16: np.ndarray, depth_scale: float,
                   intr: geometry.Intrinsics, det: Detection, criteria: Criteria | None = None, *,
                   gt_pose: tuple[np.ndarray, np.ndarray] | None = None, image_labels: np.ndarray | None = None,
                   image_label_names: dict[int, str] | None = None, negative_labels: tuple[int, ...] = (),
                   use_gt_pose_if_unregistered: bool = True, force_gt_pose: bool = False) -> tuple[dict, dict]:
    """Score one frame. Returns (report, aux): aux holds the rasters the overlay needs.

    With `gt_pose` (synthetic frames) the registration error against it is reported, and a frame whose
    registration fails is still scored through the true pose (flagged `pose_used: "gt"`); a real frame whose
    registration fails is not scored: its report carries the error and `scored: false`."""
    C = criteria or Criteria()
    t0 = time.monotonic()
    report: dict[str, Any] = {"schema": SCHEMA, "specimen": spec.name, "criteria": asdict(C)}
    reg, reg_err = None, None
    try:
        reg = register_plate(rgb, depth_u16, depth_scale, intr, spec)
        report["registration"] = reg.summary() | {"ok": True}
    except RegistrationError as exc:
        reg_err = str(exc)
        report["registration"] = {"ok": False, "error": reg_err}
    if reg is not None and gt_pose is not None:
        Rg, tg = gt_pose
        dR = reg.R @ Rg.T
        report["registration"]["vs_gt"] = {
            "rotation_deg": round(math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(dR) - 1) / 2)))), 3),
            "translation_mm": round(float(np.linalg.norm(reg.t - tg)) * 1000, 3),
            "plate_centre_mm": round(float(np.linalg.norm(
                (reg.R - Rg) @ np.array([spec.length_mm / 2, spec.width_mm / 2, 0]) * 1e-3 + reg.t - tg)) * 1000, 3)}
    if force_gt_pose and gt_pose is not None:               # diagnostics: score through the exact pose
        (R, t), pose_used = gt_pose, "gt (forced)"
    elif reg is not None:
        R, t, pose_used = reg.R, reg.t, "registered"
    elif gt_pose is not None and use_gt_pose_if_unregistered:
        (R, t), pose_used = gt_pose, "gt"
    else:
        report |= {"scored": False, "pose_used": None, "pass": False,
                   "fail_reasons": [f"registration failed: {reg_err}"]}
        return report, {}
    report |= {"scored": True, "pose_used": pose_used}

    ppm = spec.px_per_mm
    tol_px = int(round(C.tolerance_mm * ppm))
    map_r, map_c, in_view = image_coords_of_plate(spec, intr, R, t)
    det_plate = cv2.remap(det.mask.astype(np.float32), map_c, map_r, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT,
                          borderValue=0) >= 0.5
    report["plate_in_view_fraction"] = round(float(in_view.mean()), 4)

    # ---- which component is what -------------------------------------------------------------------------
    X, Y = plate_xy_of_image(intr, R, t)                     # plate mm of every image pixel
    pr, pc, on_plate = spec.xy_to_pixel(np.nan_to_num(X, nan=-1.0), np.nan_to_num(Y, nan=-1.0))
    on_plate &= np.isfinite(X)
    plate_label_img = np.where(on_plate, spec.labels[pr, pc], 0)
    near_gt = cv2.dilate(spec.mask.astype(np.uint8), _disk(tol_px)) > 0
    near_gt_img = on_plate & near_gt[pr, pc]
    gt_img = on_plate & spec.mask[pr, pc]                    # the true crack mouth at every image pixel's centre
    # mm per pixel on the plate plane along image x and y, and the plate area one pixel covers
    gx = np.hypot(np.gradient(X, axis=1), np.gradient(Y, axis=1))
    gy = np.hypot(np.gradient(X, axis=0), np.gradient(Y, axis=0))
    report["mask"] = mask_metrics(det.mask, gt_img, on_plate, gx * gy, det_plate, spec.mask, in_view, tol_px)
    comps = []
    crack_ids: set[int] = set()
    if det.components is not None and det.component_labels is not None:
        for c in det.components:
            m = det.component_labels == c["id"]
            n = int(m.sum())
            if n == 0:
                continue
            frac_gt = float(near_gt_img[m].mean())
            what = None
            if frac_gt >= 0.5:
                what = "crack"
            elif image_labels is not None and negative_labels:
                counts = {k: int((image_labels[m] == k).sum()) for k in negative_labels}
                k, v = max(counts.items(), key=lambda kv: kv[1])
                if v >= 0.1 * n:                              # a thin line under a fat mask covers little of it
                    what = (image_label_names or {}).get(k, str(k))
            if what is None:
                vals, cnt = np.unique(plate_label_img[m], return_counts=True)
                order = np.argsort(-cnt)
                top = int(vals[order[0]])
                # a small decoy inside a mostly-plain component still names it (a pit under a blob)
                for k in (LABEL_FIDUCIAL, LABEL_PIT, LABEL_SPALL):
                    if (plate_label_img[m] == k).sum() >= 0.25 * n:
                        top = k
                        break
                what = PLATE_LABEL_NAMES.get(top, str(top))
                if top == 0 and image_labels is not None:
                    v2, c2 = np.unique(image_labels[m], return_counts=True)
                    what = "off_plate:" + (image_label_names or {}).get(int(v2[np.argmax(c2)]), "?")
            if what == "crack":
                crack_ids.add(c["id"])
            comps.append({"id": c["id"], "what": what, "accepted": bool(c["accepted"]),
                          "reject_reasons": list(c.get("reject_reasons", [])), "flags": list(c.get("flags", [])),
                          "area_px": n, "fraction_on_crack": round(frac_gt, 3), "mean_p": c.get("mean_p"),
                          "length_mm": c.get("length_mm"), "width_mm": c.get("width_mm")})
    survivors = [c for c in comps if c["accepted"] and c["what"] != "crack"]
    by_what: dict[str, dict] = {}
    for c in comps:
        if c["what"] == "crack":
            continue
        b = by_what.setdefault(c["what"], {"candidates": 0, "survived": 0, "killed_by": {}})
        b["candidates"] += 1
        if c["accepted"]:
            b["survived"] += 1
        for r in c["reject_reasons"]:
            b["killed_by"][r] = b["killed_by"].get(r, 0) + 1
    report["components"] = comps
    report["false_positives"] = {"non_crack_candidates": sum(1 for c in comps if c["what"] != "crack"),
                                 "survivors": len(survivors),
                                 "survivor_list": [{"id": c["id"], "what": c["what"]} for c in survivors],
                                 "by_what": by_what,
                                 "crack_candidates": sum(1 for c in comps if c["what"] == "crack"),
                                 "crack_rejected": [{"id": c["id"], "reject_reasons": c["reject_reasons"]}
                                                    for c in comps if c["what"] == "crack" and not c["accepted"]]}

    # ---- centerline ------------------------------------------------------------------------------------------
    from skimage.morphology import skeletonize
    # the detected centerline of the crack: accepted components that lie on the crack (a false positive elsewhere
    # is counted above, it must not also be averaged into the crack's centerline error)
    if det.component_labels is not None and det.components is not None:
        crack_det = det.mask & np.isin(det.component_labels, list(crack_ids))
    else:
        crack_det = det.mask & near_gt_img
    edt = ndimage.distance_transform_edt(det.mask)
    scale_img = np.sqrt(gx * gy)                             # local mm per pixel: geometric mean of the two steps
    crack_paths = []
    if det.paths3d:
        # what the planner consumes: the path stage's ordered polylines (spurs pruned, main and branches)
        near = ndimage.binary_dilation(crack_det, iterations=1)
        h_, w_ = det.mask.shape
        for pth in det.paths3d:
            px = np.asarray(pth["pixels_rc"], float)
            ri = np.clip(np.rint(px[:, 0]).astype(int), 0, h_ - 1)
            ci = np.clip(np.rint(px[:, 1]).astype(int), 0, w_ - 1)
            if near[ri, ci].mean() >= 0.5:
                crack_paths.append(pth)
        if crack_paths:
            px = np.concatenate([np.asarray(p_["pixels_rc"], float) for p_ in crack_paths])
            rays = rays_of_pixels(intr, px[:, 0], px[:, 1])
            sdist = (R[:, 2] @ t) / (rays @ R[:, 2])
            det_pts = ((rays * sdist[:, None] - t) @ R * 1000.0)[:, :2]
            ri = np.clip(np.rint(px[:, 0]).astype(int), 0, h_ - 1)
            ci = np.clip(np.rint(px[:, 1]).astype(int), 0, w_ - 1)
            wpath = np.concatenate([np.asarray(p_["width_mm"], float) for p_ in crack_paths])
            det_width = np.where(np.isfinite(wpath), wpath, (2.0 * edt[ri, ci] - 1.0) * scale_img[ri, ci])
        else:
            det_pts, det_width = np.empty((0, 2)), np.empty(0)
        centerline_source = "paths"
    else:
        skel = skeletonize(crack_det)
        sr, sc = np.nonzero(skel & np.isfinite(X))
        det_pts = np.stack([X[sr, sc], Y[sr, sc]], axis=1) if len(sr) else np.empty((0, 2))
        det_width = (2.0 * edt[sr, sc] - 1.0) * scale_img[sr, sc] if len(sr) else np.empty(0)
        centerline_source = "skeleton"
    lines_rep, all_gt, all_gt_line = {}, [], []
    tree_det = cKDTree(det_pts) if len(det_pts) else None
    width_rows = []
    for ln in spec.centerlines:
        xy, w, _ = ln.dense(0.1)
        rr_, cc_ = project_points(intr, np.column_stack([xy, np.zeros(len(xy))]) * 1e-3 @ R.T + t)
        vis = (rr_ >= 0) & (rr_ <= intr.height - 1) & (cc_ >= 0) & (cc_ <= intr.width - 1)
        xy, w = xy[vis], w[vis]
        entry: dict[str, Any] = {"length_in_view_mm": round(0.1 * len(xy), 1), "length_total_mm": round(ln.length_mm, 1)}
        if len(xy) and tree_det is not None:
            d, idx = tree_det.query(xy)
            entry["gt_to_det_mm"] = _stats(d)
            entry["length_recall"] = round(float((d <= C.tolerance_mm).mean()), 4)
            hit = d <= C.tolerance_mm
            for wg, wd in zip(w[hit], det_width[idx[hit]]):
                width_rows.append((ln.id, float(wg), float(wd)))
        elif len(xy):
            entry["gt_to_det_mm"] = None
            entry["length_recall"] = 0.0
        else:
            entry["gt_to_det_mm"], entry["length_recall"] = None, None
        lines_rep[ln.id] = entry
        all_gt.append(xy)
        all_gt_line += [ln.id] * len(xy)
    gt_all = np.concatenate(all_gt) if all_gt else np.empty((0, 2))
    if len(gt_all) and len(det_pts):
        d, idx = cKDTree(gt_all).query(det_pts)
        nearest_line = np.array(all_gt_line)[idx]
        for ln in spec.centerlines:
            lines_rep[ln.id]["det_to_gt_mm"] = _stats(d[nearest_line == ln.id])
        overall_det_to_gt = _stats(d)
    else:
        for ln in spec.centerlines:
            lines_rep[ln.id]["det_to_gt_mm"] = None
        overall_det_to_gt = None
    report["centerline"] = {"lines": lines_rep, "det_to_gt_mm": overall_det_to_gt,
                            "detected_points": int(len(det_pts)), "source": centerline_source,
                            "note": "det_to_gt: each detected centerline pixel to the nearest true centerline (assigned "
                                    "to that line); gt_to_det: each true point (0.1 mm steps, in view) to the nearest "
                                    "detected pixel; length_recall: share of gt_to_det within the tolerance"}

    # ---- width -----------------------------------------------------------------------------------------------
    wb = {}
    for lo, hi in WIDTH_BUCKETS_MM:
        e = np.array([wd - wg for _, wg, wd in width_rows if lo <= wg < hi])
        key = f"{lo:g}-{hi:g}" if hi < 99 else f">{lo:g}"
        wb[key] = ({"n": int(e.size), "bias_mm": round(float(e.mean()), 3), "mae_mm": round(float(np.abs(e).mean()), 3),
                    "p95_abs_mm": round(float(np.percentile(np.abs(e), 95)), 3)} if e.size else {"n": 0})
    report["width_error_by_true_width_mm"] = wb

    # ---- 3D path ---------------------------------------------------------------------------------------------
    if det.paths3d:
        def path_stats(Rp: np.ndarray, tp: np.ndarray) -> dict:
            zs, ang, dxy, total, ok, groove = [], [], [], 0, 0, []
            for pth in crack_paths:
                v = np.asarray(pth["valid"], bool)
                total += len(v)
                ok += int(v.sum())
                if not v.any():
                    continue
                pts = (np.asarray(pth["points_cam_m"], float)[v] - tp) @ Rp * 1000.0
                zs.append(pts[:, 2])
                if len(gt_all):
                    dxy.append(cKDTree(gt_all).query(pts[:, :2])[0])
                nrm = np.asarray(pth["normals_cam"], float)[v] @ Rp
                ang.append(np.degrees(np.arccos(np.clip(np.abs(nrm[:, 2]) / np.linalg.norm(nrm, axis=1), 0, 1))))
                g = np.asarray(pth.get("groove_depth_mm", np.full(len(v), np.nan)), float)[v]
                groove.append(g[np.isfinite(g)])
            z = np.concatenate(zs) if zs else np.empty(0)
            gd = np.concatenate(groove) if groove else np.empty(0)
            return {"points": total, "valid_fraction": _ratio(ok, total),
                    "height_above_plate_mm": ({"mean_signed": round(float(z.mean()), 3), **(_stats(np.abs(z)) or {})}
                                              if z.size else None),
                    "xy_to_true_centerline_mm": _stats(np.concatenate(dxy)) if dxy else None,
                    "normal_angle_deg": _stats(np.concatenate(ang)) if ang else None,
                    "groove_depth_reported_mm": ({"n": int(gd.size), "median": round(float(np.median(gd)), 3),
                                                  "max": round(float(gd.max()), 3)} if gd.size else None)}
        report["path3d"] = {"method": det.paths3d[0].get("method"), "vs_pose_used": path_stats(R, t)}
        if gt_pose is not None:
            report["path3d"]["vs_gt_pose"] = path_stats(*gt_pose)

    # ---- groove depth ----------------------------------------------------------------------------------------
    report["groove_depth"] = groove_depth(spec, depth_u16, depth_scale, intr, R, t, X, Y, on_plate, pr, pc, det.mask, C)

    # ---- verdict ---------------------------------------------------------------------------------------------
    main = lines_rep.get("main", {})
    md = main.get("det_to_gt_mm")
    checks = {
        "main_centerline_mean_mm": (md["mean"] if md else None, C.main_centerline_mean_mm, "<="),
        "main_centerline_p95_mm": (md["p95"] if md else None, C.main_centerline_p95_mm, "<="),
        "main_length_recall": (main.get("length_recall"), C.main_length_recall, ">="),
        "false_positive_survivors": (len(survivors), C.max_false_positive_survivors, "<="),
        "registration_reproj_px": (reg.reproj_px_rms if reg is not None else None, C.registration_reproj_px, "<="),
    }
    fails = []
    for name, (val, thr, op) in checks.items():
        ok = val is not None and (val <= thr if op == "<=" else val >= thr)
        if not ok:
            fails.append(f"{name} = {val} (need {op} {thr})")
    report["checks"] = {k: {"value": None if v[0] is None else round(float(v[0]), 4), "threshold": v[1], "op": v[2]}
                        for k, v in checks.items()}
    report["pass"] = not fails
    report["fail_reasons"] = fails
    report["runtime_s"] = {**det.runtime_s, "evaluate": round(time.monotonic() - t0, 3)}
    aux = {"det_plate": det_plate, "in_view": in_view, "map_r": map_r, "map_c": map_c, "det_pts": det_pts, "reg": reg}
    return report, aux


def groove_depth(spec: Specimen, depth_u16: np.ndarray, scale: float, intr: geometry.Intrinsics, R, t, X, Y,
                 on_plate: np.ndarray, pr: np.ndarray, pc: np.ndarray, det_mask: np.ndarray, C: Criteria) -> dict:
    """Cavity depth (geometry.measure_cavity_depth) at the true centerline points whose crack is wide enough,
    against the truth; and the share of true crack pixels with no depth."""
    gt_img = on_plate & spec.mask[pr, pc]
    valid = geometry.classify_depth(depth_u16, scale).valid
    out: dict[str, Any] = {"crack_pixels_in_view": int(gt_img.sum()),
                           "no_depth_fraction_in_crack": _ratio((gt_img & ~valid).sum(), gt_img.sum()),
                           "no_depth_fraction_on_surface": _ratio((on_plate & ~gt_img & ~valid).sum(), (on_plate & ~gt_img).sum())}
    if not gt_img.any():
        return out
    f = 0.5 * (intr.fx + intr.fy)
    zmed = float(np.nanmedian(np.where(on_plate & valid, depth_u16 * scale, np.nan))) if (on_plate & valid).any() else None
    if zmed is None:
        return out
    mm_per_px = 1000.0 * zmed / f
    k = 2 * int(math.ceil(2.0 / mm_per_px)) + 1
    exclude = cv2.dilate((gt_img | det_mask).astype(np.uint8), np.ones((k, k), np.uint8)) > 0
    exclude |= ~ndimage.binary_erosion(on_plate, iterations=2)       # the ring must not reach past the plate's edge
    rows = []
    for ln in spec.centerlines:
        xy, w, dgt = ln.dense(0.5)
        sel = w >= C.min_groove_width_mm
        if not sel.any():
            continue
        rr, cc = project_points(intr, np.column_stack([xy[sel], np.zeros(int(sel.sum()))]) * 1e-3 @ R.T + t)
        for r, c, wi, di in zip(rr, cc, w[sel], dgt[sel]):
            ri, ci = int(round(r)), int(round(c))
            if not (0 <= ri < intr.height and 0 <= ci < intr.width):
                continue
            inner = int(math.ceil((wi / 2 + 1.0) / mm_per_px))
            s = geometry.measure_cavity_depth(depth_u16, exclude, gt_img, ri, ci, intr, scale, inner,
                                              inner + max(int(math.ceil(3.0 / mm_per_px)), 4))
            rows.append((ln.id, float(wi), float(di), s.cavity_depth_m * 1000 if s.valid else None))
    meas = np.array([(g, m) for _, _, g, m in rows if m is not None])
    out |= {"points_wide_enough": len(rows), "points_measured": int(len(meas))}
    if len(meas):
        err = meas[:, 1] - meas[:, 0]
        out |= {"bias_mm": round(float(err.mean()), 3), "mae_mm": round(float(np.abs(err).mean()), 3),
                "rmse_mm": round(float(np.sqrt((err ** 2).mean())), 3),
                "true_depth_mm_mean": round(float(meas[:, 0].mean()), 3),
                "measured_depth_mm_mean": round(float(meas[:, 1].mean()), 3)}
    return out


# ---- outputs -------------------------------------------------------------------------------------------------

def write_overlay(spec: Specimen, rgb: np.ndarray, report: dict, aux: dict, path: Path, px_per_mm: int = 5) -> None:
    """The frame rectified into the plate frame: truth outline red, detection green, both yellow; true centerlines
    white, detected centerline pixels blue, fiducials cyan; the key numbers and the verdict."""
    from PIL import Image, ImageDraw
    step = int(round(spec.px_per_mm / px_per_mm))
    mr, mc = aux["map_r"][::step, ::step], aux["map_c"][::step, ::step]
    base = cv2.remap(rgb, mc, mr, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=(40, 40, 40))
    base = (0.75 * base.astype(np.float32) + 20).astype(np.float32)
    det, gt = aux["det_plate"][::step, ::step], spec.mask[::step, ::step]
    base[det & ~gt] = 0.35 * base[det & ~gt] + 0.65 * np.array([0, 220, 0])
    base[det & gt] = 0.35 * base[det & gt] + 0.65 * np.array([235, 220, 0])
    edge = gt & ~ndimage.binary_erosion(gt)
    base[edge] = (255, 40, 40)
    img = Image.fromarray(np.clip(base, 0, 255).astype(np.uint8))
    d = ImageDraw.Draw(img)
    H = img.size[1]
    to_px = lambda xy: [(float(x) * px_per_mm, H - float(y) * px_per_mm) for x, y in xy]     # noqa: E731
    for ln in spec.centerlines:
        d.line(to_px(ln.xy_mm), fill=(255, 255, 255), width=1)
    for x, y in aux["det_pts"][:: max(1, len(aux["det_pts"]) // 4000)]:
        px, py = x * px_per_mm, H - y * px_per_mm
        d.point((px, py), fill=(60, 120, 255))
    for x, y in spec.fiducials_mm:
        px, py = x * px_per_mm, H - y * px_per_mm
        d.ellipse([px - 9, py - 9, px + 9, py + 9], outline=(0, 230, 255), width=1)
    m, reg = report["mask"], report["registration"]
    main = report["centerline"]["lines"].get("main", {})
    md = main.get("det_to_gt_mm") or {}
    lines = [f"{report.get('frame', '')}  {'PASS' if report['pass'] else 'FAIL'}  pose: {report['pose_used']}",
             f"mask F1 {m['f1']} IoU {m['iou']}  (1 mm tol F1 {m['f1_tol']})",
             f"main: mean {md.get('mean')} p95 {md.get('p95')} mm, recall {main.get('length_recall')}",
             f"FP survivors {report['false_positives']['survivors']}  reproj "
             f"{reg.get('reproj_px_rms') if reg.get('ok') else 'REGISTRATION FAILED'} px"]
    for i, s in enumerate(lines + ([] if report["pass"] else ["; ".join(report["fail_reasons"])[:130]])):
        d.text((6, 4 + 13 * i), s, fill=(255, 255, 0), stroke_width=2, stroke_fill=(0, 0, 0))
    img.save(path)


SUMMARY_COLUMNS = ("frame", "group", "pass", "pose_used", "reg_ok", "reproj_px", "reg_rot_err_deg", "reg_centre_err_mm",
                   "mask_precision", "mask_recall", "mask_f1", "mask_iou", "mask_f1_tol", "main_mean_mm", "main_p95_mm",
                   "main_max_mm", "main_recall", "branch_recall", "fp_candidates", "fp_survivors", "fp_survivor_what",
                   "crack_rejected", "width_bias_lt1", "width_bias_1_2", "width_bias_2_3", "width_bias_gt3",
                   "path_valid_fraction", "path_height_mean_abs_mm", "path_height_p95_mm", "path_normal_deg", "groove_mae_mm", "groove_bias_mm", "groove_measured",
                   "no_depth_in_crack", "runtime_model_s", "runtime_gate_s", "runtime_total_s", "fail_reasons")


def summary_row(report: dict) -> dict:
    """One CSV row of a frame report (missing values stay empty)."""
    reg = report.get("registration", {})
    row: dict[str, Any] = {"frame": report.get("frame"), "group": report.get("group"), "pass": report.get("pass"),
                           "pose_used": report.get("pose_used"), "reg_ok": reg.get("ok"),
                           "reproj_px": reg.get("reproj_px_rms"),
                           "reg_rot_err_deg": (reg.get("vs_gt") or {}).get("rotation_deg"),
                           "reg_centre_err_mm": (reg.get("vs_gt") or {}).get("plate_centre_mm"),
                           "fail_reasons": "; ".join(report.get("fail_reasons", []))}
    if not report.get("scored"):
        return row
    m, cl, fp = report["mask"], report["centerline"]["lines"], report["false_positives"]
    main, br = cl.get("main", {}), next((v for k, v in cl.items() if k != "main"), {})
    md = main.get("det_to_gt_mm") or {}
    wb = report["width_error_by_true_width_mm"]
    p3 = (report.get("path3d") or {}).get("vs_pose_used") or {}
    gd = report.get("groove_depth", {})
    rt = report.get("runtime_s", {})
    row |= {"mask_precision": m["precision"], "mask_recall": m["recall"], "mask_f1": m["f1"], "mask_iou": m["iou"],
            "mask_f1_tol": m["f1_tol"], "main_mean_mm": md.get("mean"), "main_p95_mm": md.get("p95"),
            "main_max_mm": md.get("max"), "main_recall": main.get("length_recall"),
            "branch_recall": br.get("length_recall"), "fp_candidates": fp["non_crack_candidates"],
            "fp_survivors": fp["survivors"], "fp_survivor_what": ",".join(s["what"] for s in fp["survivor_list"]),
            "crack_rejected": len(fp["crack_rejected"]),
            "width_bias_lt1": wb["0-1"].get("bias_mm"), "width_bias_1_2": wb["1-2"].get("bias_mm"),
            "width_bias_2_3": wb["2-3"].get("bias_mm"), "width_bias_gt3": wb[">3"].get("bias_mm"),
            "path_valid_fraction": p3.get("valid_fraction"),
            "path_height_mean_abs_mm": (p3.get("height_above_plate_mm") or {}).get("mean"),
            "path_height_p95_mm": (p3.get("height_above_plate_mm") or {}).get("p95"),
            "path_normal_deg": (p3.get("normal_angle_deg") or {}).get("mean"),
            "groove_mae_mm": gd.get("mae_mm"), "groove_bias_mm": gd.get("bias_mm"),
            "groove_measured": gd.get("points_measured"), "no_depth_in_crack": gd.get("no_depth_fraction_in_crack"),
            "runtime_model_s": rt.get("model"), "runtime_gate_s": rt.get("gate"), "runtime_total_s": rt.get("total")}
    return row


def write_summary_csv(reports: list[dict], path: Path) -> None:
    import csv
    with open(path, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(SUMMARY_COLUMNS))
        w.writeheader()
        for r in reports:
            w.writerow({k: summary_row(r).get(k, "") for k in SUMMARY_COLUMNS})


def aggregate(reports: list[dict]) -> dict:
    """Session numbers: counts, and the mean of each per-frame metric over the frames that have it."""
    rows = [summary_row(r) for r in reports]
    scored = [r for r in rows if r.get("mask_f1") is not None or r.get("fp_survivors") is not None]

    def mean(key: str) -> float | None:
        v = [float(r[key]) for r in scored if r.get(key) not in (None, "")]
        return round(float(np.mean(v)), 4) if v else None

    def worst(key: str) -> float | None:
        v = [float(r[key]) for r in scored if r.get(key) not in (None, "")]
        return round(float(np.max(v)), 4) if v else None

    what: dict[str, dict] = {}
    for rep in reports:
        for k, b in (rep.get("false_positives") or {}).get("by_what", {}).items():
            a = what.setdefault(k, {"candidates": 0, "survived": 0, "killed_by": {}})
            a["candidates"] += b["candidates"]
            a["survived"] += b["survived"]
            for r_, n in b["killed_by"].items():
                a["killed_by"][r_] = a["killed_by"].get(r_, 0) + n
    return {"frames": len(rows), "scored": len(scored), "passed": sum(1 for r in rows if r.get("pass")),
            "registered": sum(1 for r in rows if r.get("reg_ok")),
            "frames_with_fp_survivors": sum(1 for r in scored if (r.get("fp_survivors") or 0) > 0),
            "fp_survivors_total": int(sum((r.get("fp_survivors") or 0) for r in scored)),
            "fp_candidates_total": int(sum((r.get("fp_candidates") or 0) for r in scored)),
            "crack_components_rejected_total": int(sum((r.get("crack_rejected") or 0) for r in scored)),
            "false_positives_by_what": what,
            "mean": {k: mean(k) for k in ("mask_precision", "mask_recall", "mask_f1", "mask_iou", "mask_f1_tol",
                                          "main_mean_mm", "main_p95_mm", "main_recall", "branch_recall", "reproj_px",
                                          "reg_rot_err_deg", "reg_centre_err_mm", "width_bias_lt1", "width_bias_1_2",
                                          "width_bias_2_3", "width_bias_gt3", "path_valid_fraction",
                                          "path_height_mean_abs_mm", "path_height_p95_mm", "path_normal_deg", "groove_mae_mm", "groove_bias_mm", "no_depth_in_crack",
                                          "runtime_model_s", "runtime_gate_s", "runtime_total_s")},
            "worst": {k: worst(k) for k in ("main_mean_mm", "main_p95_mm", "main_max_mm", "reproj_px",
                                            "reg_centre_err_mm", "runtime_total_s")}}


def write_frame_outputs(out_dir: Path, name: str, spec: Specimen, rgb: np.ndarray, report: dict, aux: dict) -> None:
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / f"{name}_eval.json").write_text(json.dumps(report, indent=1) + "\n")
    if aux:
        write_overlay(spec, rgb, report, aux, out_dir / f"{name}_eval.png")
