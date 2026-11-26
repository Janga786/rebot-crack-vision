"""crackvision.crack_path3d — a filtered crack mask to ordered 3D paths on the surface (what the planner traces).

The chain mask -> skeleton -> graph -> main path and branches -> surface points already exists
(`crackvision.skeleton_graph`, `crackvision.paths`, `crackvision.lift3d`, `crackvision.path3d`), and
`crackvision.crack_trace plan` consumes its `crackvision.paths3d/1` document. This module keeps that interface and
adds three things:

  band-plane lifting   `lift3d` takes the surface depth at each centerline pixel from a fixed ring of 3 to 8 px
                       around it. On a crack wider than the ring (a 4 mm crack is 17 px wide at 10 cm) the ring lies
                       inside the groove and the point is lost; and a ring median follows the surface texture.
                       Here the surface is a **local plane**: RANSAC through the depth pixels of a band beside the
                       crack (a margin away from the mask, no mask pixel in it), one plane per window of arc length,
                       blended between windows. Each centerline pixel's ray is intersected with its plane. The point
                       is on the surface, never in the groove, and the plane's normal is the surface normal.
  width in mm          twice the mask's distance transform at the centerline, measured between the two rays across
                       the crack on the local plane (so tilt and distance are both accounted for).
  groove depth         how far the mask's interior lies behind the local plane, reported per path. It is never used
                       for the path.

`lift_polyline_band` returns a `lift3d.LiftedPolyline`, so `crackvision.path3d` can use it in place of
`lift3d.lift_polyline` when config `path3d.lift_method: band_plane` is set (default `annulus`: unchanged).
`paths_for_eval` is the same chain in the camera frame, for the specimen harness.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any, Sequence

import numpy as np
from scipy import ndimage
from scipy.spatial import cKDTree

from crackvision import geometry, lift3d

NOISE_K_MM_PER_M2 = 5.46            # measured (tools/measure_depth_noise.py): sigma_z = k z^2
NO_SURFACE_BAND = "no_surface_band"
LIFT_METHODS = ("annulus", "band_plane")


@dataclass
class BandParams:
    """Sizes in millimetres on the surface; converted with the depth around the crack."""
    margin_mm: float = 1.0          # the band starts this far outside the mask (mask edge errors, flying pixels)
    band_mm: float = 6.0            # ... and is this wide
    window_mm: float = 24.0         # arc length one local plane covers; windows overlap by half
    min_band_points: int = 40       # fewer valid depth pixels than this in a window: no plane there
    ransac_iters: int = 120
    ransac_sigma: float = 3.0       # inlier distance = this x the depth noise at that range ...
    ransac_min_mm: float = 0.3      # ... but at least this
    smooth_px: float = 1.5          # Gaussian smoothing of the centerline along itself, in path steps
    min_spur_mm: float = 2.0        # spurs shorter than this are pruned (never below the config's pixel threshold)
    valid_range_m: tuple[float, float] = geometry.DEFAULT_VALID_DEPTH_RANGE_M
    max_gap_px: int = 5
    min_segment_points: int = 3
    pixel_sigma_px: float = 1.0

    @classmethod
    def from_config(cls, cfg: Any) -> "BandParams":
        raw = cfg if isinstance(cfg, dict) else (getattr(cfg, "raw", {}) or {})
        section = dict(raw.get("crack_path3d", {}) or {})
        known = {f for f in cls.__dataclass_fields__}
        kw = {k: v for k, v in section.items() if k in known}
        if "valid_range_m" in kw:
            kw["valid_range_m"] = tuple(float(v) for v in kw["valid_range_m"])
        return cls(**kw)


def lift_method_from_config(cfg: Any) -> str:
    raw = cfg if isinstance(cfg, dict) else (getattr(cfg, "raw", {}) or {})
    m = str((raw.get("path3d", {}) or {}).get("lift_method", "annulus"))
    if m not in LIFT_METHODS:
        raise ValueError(f"path3d.lift_method {m!r}: expected one of {LIFT_METHODS}")
    return m


# ---- planes ------------------------------------------------------------------------------------------------

def ransac_plane(pts: np.ndarray, thresh_m: float, rng: np.random.Generator, iters: int = 120, min_points: int = 30
                 ) -> tuple[np.ndarray, np.ndarray, np.ndarray] | None:
    """(unit normal facing the camera, a point on the plane, inlier mask) of the dominant plane through `pts`
    (camera frame), refitted twice on its inliers; None with too few points or inliers."""
    if len(pts) < min_points:
        return None
    sub = pts if len(pts) <= 800 else pts[rng.choice(len(pts), 800, replace=False)]     # scoring set
    tri = sub[rng.integers(0, len(sub), (iters, 3))]
    nrm = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    ln = np.linalg.norm(nrm, axis=1)
    ok = ln > 1e-12
    if not ok.any():
        return None
    nrm, tri = nrm[ok] / ln[ok, None], tri[ok]
    # distances of the scoring set to every candidate plane at once: (candidates, points)
    dist = np.abs(sub @ nrm.T - np.einsum("ij,ij->i", tri[:, 0], nrm)[None, :])
    k = int(np.argmax((dist < thresh_m).sum(axis=0)))
    n, a = nrm[k], tri[k, 0]
    inl = np.abs((pts - a) @ n) < thresh_m
    for _ in range(2):
        if inl.sum() < min_points:
            return None
        fit = geometry.fit_plane(pts[inl])
        n, a = fit.normal, fit.centroid
        inl = np.abs((pts - a) @ n) < thresh_m
    if inl.sum() < min_points:
        return None
    n = -n if n @ a > 0 else n                              # toward the camera
    return n, a, inl


def noise_threshold_m(z_m: float, P: BandParams) -> float:
    return max(P.ransac_sigma * NOISE_K_MM_PER_M2 * z_m * z_m, P.ransac_min_mm) * 1e-3


# ---- the centerline ----------------------------------------------------------------------------------------

def smooth_polyline(points_rc: np.ndarray, sigma: float) -> np.ndarray:
    """Gaussian smoothing of a dense pixel polyline along itself (sub-pixel result, end points kept)."""
    p = np.asarray(points_rc, dtype=np.float64)
    if sigma <= 0 or len(p) < 5:
        return p
    out = np.stack([ndimage.gaussian_filter1d(p[:, k], sigma, mode="nearest") for k in range(2)], axis=1)
    out[0], out[-1] = p[0], p[-1]
    return out


def arc_length_px(p: np.ndarray) -> np.ndarray:
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(p, axis=0), axis=1))])


@dataclass
class BandLift:
    """One polyline lifted onto its local surface planes, camera frame."""
    pixels_rc: np.ndarray           # (N, 2) float, smoothed
    valid: np.ndarray               # (N,) bool
    reason: np.ndarray              # (N,) object
    p_cam: np.ndarray               # (N, 3) m, NaN where invalid
    n_cam: np.ndarray               # (N, 3) unit, toward the camera
    plane_rms_m: np.ndarray         # (N,) inlier rms of the plane(s) used
    band_points: np.ndarray         # (N,) depth pixels behind the plane(s) used
    width_mm: np.ndarray            # (N,) NaN where invalid
    groove_depth_mm: np.ndarray     # (N,) 95th percentile of the mask interior behind the plane near the point; NaN = no depth
    mm_per_px: float
    windows: list[dict]


def lift_band(points_rc: Sequence[tuple[float, float]], depth_u16: np.ndarray, mask_bool: np.ndarray,
              intrinsics: geometry.Intrinsics, depth_scale: float, params: BandParams | None = None, *,
              exclude_mask: np.ndarray | None = None, seed: int = 0) -> BandLift:
    """Lift one dense polyline onto local surface planes fitted beside the crack (see the module docstring).

    `mask_bool` is the crack mask the polyline came from (its distance transform gives the width);
    `exclude_mask` is everything that must not count as surface (default: the same mask), e.g. every candidate
    component and the raw argmax mask."""
    P = params or BandParams()
    rng = np.random.default_rng(seed)
    pts = np.asarray(points_rc, dtype=np.float64).reshape(-1, 2)
    n = len(pts)
    mask_bool = np.asarray(mask_bool, bool)
    excl = mask_bool if exclude_mask is None else (np.asarray(exclude_mask, bool) | mask_bool)
    h, w = mask_bool.shape
    cls = geometry.classify_depth(depth_u16, depth_scale, P.valid_range_m)
    out = BandLift(pixels_rc=smooth_polyline(pts, P.smooth_px), valid=np.zeros(n, bool),
                   reason=np.full(n, NO_SURFACE_BAND, dtype=object), p_cam=np.full((n, 3), np.nan),
                   n_cam=np.full((n, 3), np.nan), plane_rms_m=np.full(n, np.nan), band_points=np.zeros(n, int),
                   width_mm=np.full(n, np.nan), groove_depth_mm=np.full(n, np.nan), mm_per_px=float("nan"), windows=[])
    if n == 0:
        return out
    # a first scale from the valid depth near the path
    r0, r1 = max(int(pts[:, 0].min()) - 40, 0), min(int(pts[:, 0].max()) + 41, h)
    c0, c1 = max(int(pts[:, 1].min()) - 40, 0), min(int(pts[:, 1].max()) + 41, w)
    sub_valid = cls.valid[r0:r1, c0:c1] & ~excl[r0:r1, c0:c1]
    if sub_valid.sum() < P.min_band_points:
        return out
    z0 = float(np.median(cls.depth_m[r0:r1, c0:c1][sub_valid]))
    f = 0.5 * (intrinsics.fx + intrinsics.fy)
    mmpp = 1000.0 * z0 / f
    out.mm_per_px = mmpp
    margin_px, band_px = P.margin_mm / mmpp, P.band_mm / mmpp
    reach = int(math.ceil(margin_px + band_px)) + 2
    r0, r1 = max(int(pts[:, 0].min()) - reach - 30, 0), min(int(pts[:, 0].max()) + reach + 31, h)
    c0, c1 = max(int(pts[:, 1].min()) - reach - 30, 0), min(int(pts[:, 1].max()) + reach + 31, w)
    dist_excl = ndimage.distance_transform_edt(~excl[r0:r1, c0:c1])          # px to anything that is not surface
    dist_mask = ndimage.distance_transform_edt(~mask_bool[r0:r1, c0:c1])     # px to this crack
    band = (dist_excl > margin_px) & (dist_mask <= margin_px + band_px + 1) & (dist_mask > margin_px) \
        & cls.valid[r0:r1, c0:c1]
    br, bc = np.nonzero(band)
    if len(br) < P.min_band_points:
        return out
    br, bc = br + r0, bc + c0
    tree = cKDTree(pts)
    d_near, i_near = tree.query(np.stack([br, bc], axis=1).astype(np.float64))
    width_px = 2.0 * ndimage.distance_transform_edt(mask_bool[r0:r1, c0:c1])[
        np.clip(np.rint(pts[:, 0]).astype(int) - r0, 0, r1 - r0 - 1), np.clip(np.rint(pts[:, 1]).astype(int) - c0, 0, c1 - c0 - 1)] - 1.0
    width_px = np.maximum(width_px, 1.0)
    keep = d_near <= width_px[i_near] / 2 + margin_px + band_px + 1.5
    br, bc, i_near = br[keep], bc[keep], i_near[keep]
    band_xyz = geometry.deproject_pixels(intrinsics, br, bc, cls.depth_m[br, bc])
    s = arc_length_px(pts) * mmpp                                            # mm along the path
    half = P.window_mm / 2.0
    n_win = max(1, int(math.ceil(s[-1] / half)) + 1)
    centres = np.linspace(0.0, s[-1], n_win) if n_win > 1 else np.array([s[-1] / 2])
    step = (centres[1] - centres[0]) if n_win > 1 else max(s[-1], 1.0)
    planes: list[tuple[np.ndarray, np.ndarray, float, int] | None] = []
    for k, c in enumerate(centres):
        sel = np.abs(s[i_near] - c) <= max(half, step)
        pl = None
        if sel.sum() >= P.min_band_points:
            pp = band_xyz[sel]
            fit = ransac_plane(pp, noise_threshold_m(float(np.median(pp[:, 2])), P), rng, P.ransac_iters, P.min_band_points)
            if fit is not None:
                nrm, a, inl = fit
                pl = (nrm, a, float(np.sqrt(np.mean(((pp[inl] - a) @ nrm) ** 2))), int(inl.sum()))
        planes.append(pl)
        out.windows.append({"centre_mm": round(float(c), 2), "band_points": int(sel.sum()),
                            "inliers": pl[3] if pl else 0, "rms_mm": round(pl[2] * 1000, 3) if pl else None,
                            "normal_cam": pl[0].round(5).tolist() if pl else None})
    if not any(planes):
        return out
    valid_idx = np.array([k for k, p in enumerate(planes) if p is not None])
    rays = geometry.deproject_pixels(intrinsics, out.pixels_rc[:, 0], out.pixels_rc[:, 1], 1.0)
    # across-crack direction in the image, for the width
    tang = np.gradient(out.pixels_rc, axis=0) if n > 1 else np.array([[0.0, 1.0]])
    tang /= np.maximum(np.linalg.norm(tang, axis=1, keepdims=True), 1e-9)
    across = np.stack([-tang[:, 1], tang[:, 0]], axis=1)
    # every point uses its two neighbouring windows, weighted by arc position; a window without a plane hands its
    # weight to the other, and where neither has one the nearest window that has (no further than one window away)
    has = np.array([pl is not None for pl in planes])
    N = np.array([pl[0] if pl is not None else np.zeros(3) for pl in planes])
    D = np.array([float(pl[1] @ pl[0]) if pl is not None else 0.0 for pl in planes])       # plane: N . p = D
    RMS = np.array([pl[2] if pl is not None else 0.0 for pl in planes])
    CNT = np.array([pl[3] if pl is not None else 0 for pl in planes])
    u = s / step if n_win > 1 else np.zeros(n)
    k0 = np.clip(np.floor(u).astype(int), 0, n_win - 1)
    k1 = np.minimum(k0 + 1, n_win - 1)
    w1 = np.where(k1 != k0, u - k0, 0.0)
    w0 = 1.0 - w1
    w0, w1 = w0 * has[k0], w1 * has[k1]
    none = (w0 + w1) <= 1e-9
    if none.any():
        nearest = valid_idx[np.argmin(np.abs(valid_idx[None, :] - u[none, None]), axis=1)]
        close = np.abs(centres[nearest] - s[none]) <= P.window_mm
        k0[none] = nearest
        w0[none] = np.where(close, 1.0, 0.0)
    tot = w0 + w1
    usable = tot > 1e-9
    w0, w1 = np.where(usable, w0 / np.maximum(tot, 1e-12), 0.0), np.where(usable, w1 / np.maximum(tot, 1e-12), 0.0)

    def hit(ray: np.ndarray, k: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        den = np.einsum("ij,ij->i", ray, N[k])
        good = np.abs(den) > 1e-6
        return ray * (D[k] / np.where(good, den, 1.0))[:, None], good

    p0, g0 = hit(rays, k0)
    p1, g1 = hit(rays, k1)
    p_acc = w0[:, None] * p0 + w1[:, None] * p1
    n_acc = w0[:, None] * N[k0] + w1[:, None] * N[k1]
    ok = usable & (g0 | (w0 <= 1e-9)) & (g1 | (w1 <= 1e-9)) & (p_acc[:, 2] > 0) & (np.linalg.norm(n_acc, axis=1) > 1e-9)
    hw = width_px / 2.0                                     # the two mask edges across the crack, on the same planes
    edge = [geometry.deproject_pixels(intrinsics, out.pixels_rc[:, 0] + sg * hw * across[:, 0],
                                      out.pixels_rc[:, 1] + sg * hw * across[:, 1], 1.0) for sg in (-1.0, 1.0)]
    wid = np.zeros(n)
    for k, wt in ((k0, w0), (k1, w1)):
        qa, _ = hit(edge[0], k)
        qb, _ = hit(edge[1], k)
        wid += wt * np.linalg.norm(qb - qa, axis=1) * 1000.0
    out.valid[ok] = True
    out.reason[ok] = ""
    out.p_cam[ok] = p_acc[ok]
    out.n_cam[ok] = n_acc[ok] / np.linalg.norm(n_acc[ok], axis=1, keepdims=True)
    out.plane_rms_m[ok] = (w0 * RMS[k0] + w1 * RMS[k1])[ok]
    out.band_points[ok] = (CNT[k0] * (w0 > 1e-9) + CNT[k1] * (w1 > 1e-9))[ok]
    out.width_mm[ok] = wid[ok]
    _groove_depth(out, cls, mask_bool, intrinsics, width_px)
    return out


def _groove_depth(out: BandLift, cls: geometry.DepthClassification, mask: np.ndarray, intr: geometry.Intrinsics,
                  width_px: np.ndarray) -> None:
    """Per valid point: the 95th percentile of how far the mask's valid-depth pixels within half a width of the
    point lie behind the local plane. A lower bound (the floor may be hidden); NaN where the groove has no depth."""
    h, w = mask.shape
    for i in np.flatnonzero(out.valid):
        r, c = out.pixels_rc[i]
        R = int(math.ceil(max(width_px[i] / 2.0, 1.5)))
        r0, r1, c0, c1 = max(int(r) - R, 0), min(int(r) + R + 1, h), max(int(c) - R, 0), min(int(c) + R + 1, w)
        m = mask[r0:r1, c0:c1] & cls.valid[r0:r1, c0:c1]
        if m.sum() < 3:
            continue
        rr, cc = np.nonzero(m)
        p = geometry.deproject_pixels(intr, rr + r0, cc + c0, cls.depth_m[r0:r1, c0:c1][m])
        behind = -((p - out.p_cam[i]) @ out.n_cam[i])       # n points to the camera: behind the surface = negative side
        out.groove_depth_mm[i] = float(np.percentile(behind, 95)) * 1000.0


# ---- drop-in for lift3d.lift_polyline ------------------------------------------------------------------------

def lift_polyline_band(points_rc: Sequence[tuple[int, int]], depth_u16: np.ndarray, mask_bool: np.ndarray,
                       intrinsics: geometry.Intrinsics, depth_scale: float, T_base_link_optical: np.ndarray,
                       calib: "lift3d.CalibSigmas", params: "lift3d.LiftParams | None" = None,
                       band: BandParams | None = None) -> "lift3d.LiftedPolyline":
    """`lift3d.lift_polyline`'s signature and result, with the surface from `lift_band`. The centerline pixels
    stay the integer pixels of paths.json (the document's rows/cols); positions use the smoothed centerline."""
    lp = params or lift3d.LiftParams()
    P = band or BandParams()
    P = BandParams(**{**P.__dict__, "valid_range_m": lp.valid_range_m, "max_gap_px": lp.max_gap_px,
                      "min_segment_points": lp.min_segment_points, "pixel_sigma_px": lp.pixel_sigma_px})
    pts = np.asarray(list(points_rc), dtype=np.int64).reshape(-1, 2)
    n = len(pts)
    bl = lift_band(pts, depth_u16, mask_bool, intrinsics, depth_scale, P)
    T = np.asarray(T_base_link_optical, dtype=np.float64)
    R = T[:3, :3]
    valid, reason = bl.valid.copy(), bl.reason.copy()
    p_optical = bl.p_cam.copy()
    depth_m = p_optical[:, 2].copy()
    p_base = np.full((n, 3), np.nan)
    n_base = np.full((n, 3), np.nan)
    cov_base = np.full((n, 3, 3), np.nan)
    sigma_normal = np.full(n, np.nan)
    frac = np.where(valid, 1.0, 0.0)
    for i in np.flatnonzero(valid):
        x, y, z = p_optical[i]
        p_base[i] = R @ p_optical[i] + T[:3, 3]
        n_base[i] = R @ bl.n_cam[i]
        # the plane averages many depth pixels, but their errors are correlated over ~8 px: count independent ones
        n_eff = max(bl.band_points[i] / 64.0, 1.0)
        sigma_z = max(float(bl.plane_rms_m[i]), float(geometry.depth_uncertainty_m(z, intrinsics.fx))) / math.sqrt(n_eff)
        J = np.array([[z / intrinsics.fx, 0.0, x / z], [0.0, z / intrinsics.fy, y / z], [0.0, 0.0, 1.0]])
        cov_pix = np.diag([P.pixel_sigma_px ** 2, P.pixel_sigma_px ** 2, sigma_z ** 2])
        calib_term = calib.cam_pos_m ** 2 + (float(np.linalg.norm(p_optical[i])) * calib.cam_rot_rad) ** 2
        cov_base[i] = R @ (J @ cov_pix @ J.T) @ R.T + calib_term * np.eye(3)
        sigma_normal[i] = float(bl.plane_rms_m[i]) / (0.5 * P.window_mm * 1e-3)
    interpolated = np.zeros(n, bool)
    normal_rms = bl.plane_rms_m.copy()
    gap = lift3d.LiftParams(max_gap_px=P.max_gap_px, min_segment_points=P.min_segment_points)
    segments, dropped = lift3d._apply_gap_policy(valid, reason, interpolated, depth_m, p_optical, p_base, n_base,
                                                 normal_rms, sigma_normal, cov_base, gap, np.linalg.inv(T))
    return lift3d.LiftedPolyline(rows=pts[:, 0].copy(), cols=pts[:, 1].copy(), valid=valid, reason=reason,
                                 interpolated=interpolated, depth_m=depth_m, fraction_valid=frac, p_optical=p_optical,
                                 p_base=p_base, n_base=n_base, normal_rms_m=normal_rms, sigma_normal_rad=sigma_normal,
                                 cov_base=cov_base, segments=segments, dropped_segments=dropped)


# ---- the chain in the camera frame (specimen harness, bench use without the arm) --------------------------------

def extract_polylines(mask: np.ndarray, cfg: Any, mm_per_px: float | None = None, P: BandParams | None = None
                      ) -> list[dict]:
    """Ordered dense pixel polylines of a mask: [{"component", "kind", "branch_index", "pixels_rc" (N, 2) int}],
    through the existing skeleton graph and path decomposition (main path = graph diameter, then branches)."""
    from skimage.morphology import skeletonize
    from crackvision import paths as paths_mod
    from crackvision.skeleton_graph import spur_threshold_from_config
    skel = skeletonize(np.asarray(mask, bool))
    if not skel.any():
        return []
    spur = spur_threshold_from_config(cfg)
    if mm_per_px and P is not None:
        spur = max(spur, int(round(P.min_spur_mm / mm_per_px)))
    doc = paths_mod.build_case_paths(skel, "frame", min_spur_length_px=spur,
                                     rdp_tolerance_px=paths_mod.rdp_tolerance_from_config(cfg))
    out = []
    for comp in doc["components"]:
        polys = [("main", None, comp["main_path"])] + [("branch", k, b) for k, b in enumerate(comp["branches"])]
        for kind, bi, pl in polys:
            px = np.array([[p["row"], p["col"]] for p in pl["dense"]], dtype=np.int64)
            if len(px) >= 2:
                out.append({"component": comp["component_id"], "kind": kind, "branch_index": bi, "pixels_rc": px})
    return out


def paths_for_eval(res: Any, depth_u16: np.ndarray, depth_scale: float, intrinsics: geometry.Intrinsics, cfg: Any,
                   method: str | None = None) -> list[dict]:
    """The accepted mask of a `crack_filter.FilterResult` -> lifted polylines in the camera frame:
    [{"kind", "pixels_rc", "valid", "points_cam_m", "normals_cam", "width_mm", "groove_depth_mm", "method"}].
    `method` defaults to config path3d.lift_method (annulus = lift3d as it is, band_plane = lift_band)."""
    method = method or lift_method_from_config(cfg)
    P = BandParams.from_config(cfg)
    mask = np.asarray(res.accepted_mask, bool)
    if not mask.any() or depth_u16 is None:
        return []
    cls = geometry.classify_depth(depth_u16, depth_scale, P.valid_range_m)
    z = cls.depth_m[ndimage.binary_dilation(mask, iterations=12) & ~mask & cls.valid]
    mmpp = 1000.0 * float(np.median(z)) / (0.5 * (intrinsics.fx + intrinsics.fy)) if z.size else None
    excl = mask | np.asarray(res.candidate, bool)
    out = []
    for pl in extract_polylines(mask, cfg, mmpp, P if method == "band_plane" else None):
        px = pl["pixels_rc"]
        if method == "band_plane":
            bl = lift_band(px, depth_u16, mask, intrinsics, depth_scale, P, exclude_mask=excl)
            out.append({**pl, "method": method, "pixels_rc": bl.pixels_rc, "valid": bl.valid, "points_cam_m": bl.p_cam,
                        "normals_cam": bl.n_cam, "width_mm": bl.width_mm, "groove_depth_mm": bl.groove_depth_mm})
        else:
            lifted = lift3d.lift_polyline([tuple(p) for p in px], depth_u16, excl, intrinsics, depth_scale, np.eye(4),
                                          lift3d.CalibSigmas(cam_pos_m=0.0, cam_rot_rad=0.0))
            nrm = lifted.n_base.copy()
            out.append({**pl, "method": method, "pixels_rc": px.astype(float), "valid": lifted.valid.copy(),
                        "points_cam_m": lifted.p_base.copy(), "normals_cam": nrm,
                        "width_mm": np.full(len(px), np.nan), "groove_depth_mm": np.full(len(px), np.nan)})
    return out
