"""crackvision.pointcloud — the depth image as a point cloud: the surface, what lies below it, and a file to look at.

One depth frame (or a fused burst, crackvision.depth_fusion.fuse_burst) from ONE view, no camera pose needed:

  organized_cloud         every valid depth pixel as a 3D point, kept in image layout (H, W, 3), so that a point,
                          its colour and the crack model's probability share one (row, col).
  fit_plane_ransac        the dominant plane of the cloud by RANSAC and a trimmed refit: robust to the groove, the
                          table next to the plate, a cable. Residuals are perpendicular distances in millimetres.
  local_surface           the surface as it really is: a sheet of paper curls and a print warps, so a single plane
                          leaves a residual that looks like a shallow groove or bump. Here every pixel gets its own
                          plane, fitted to the disparities in a window around it with whatever sticks out left
                          out, and repeated. Done in disparity because that is where the stereo noise has one size.
  below_surface           depth below that surface per pixel (mm, positive = groove), with the noise sigma of each
                          pixel: together a z-score image aligned with the colour frame.
  groove_candidates       connected pixels significantly below the surface, long enough to be a crack.
  normals                 surface normals from the cloud's own neighbours (a groove wall shows as a tilted normal).
  write_ply / read_ply    binary PLY with colour and any per-point scalar (e.g. depth below the surface), for
                          CloudCompare / MeshLab / Open3D.

This is the single-view counterpart of depth_fusion.fuse_height_map + depth_groove (which need known poses), and
the same idea as crack_filter's groove test, but for the whole image at once and with a surface that may bend.
What a depth pixel can show of a groove at all is in crackvision.groove_visibility and, for image matchers on real
shading, tools/stereo_groove_study.py: a narrow or black groove reads as its rim.

Nothing here reads the camera or changes a recorded file.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from scipy import ndimage

from crackvision import geometry
from crackvision.depth_fusion import model_sigma_m


@dataclass
class CloudParams:
    ransac_iters: int = 300
    ransac_sigma_k: float = 3.0            # inlier band: k x the median depth sigma ...
    ransac_floor_mm: float = 0.3           # ... and at least this
    local_window_px: int = 61              # the window each pixel's own plane is fitted in (wider than any crack)
    local_iters: int = 3
    local_outlier_k: float = 2.5           # disparities further than k robust sigmas from the fit leave it ...
    local_floor_mm: float = 0.3            # ... but never ones closer than this (surface texture is not an outlier)
    local_min_support: float = 0.25        # share of the window that must take part
    groove_min_mm: float = 1.0
    groove_sigma_k: float = 4.0
    groove_min_length_px: int = 25
    groove_join_px: int = 2                # depth dropouts split a groove: pieces this close count as one
    evidence_groove_share: float = 0.10    # component_evidence: this share of a mask below the surface = groove
    evidence_raised_share: float = 0.30
    evidence_min_measured: float = 0.5     # "flat" needs depth on this share of the mask ...
    evidence_flat_max_mm: float = 1.5      # ... a threshold no larger than this ...
    evidence_min_dark_width_px: float = 7.0   # ... and a dark line at least this wide (crack_filter's limit)

    @classmethod
    def from_config(cls, cfg: Any) -> "CloudParams":
        raw = (getattr(cfg, "raw", None) or {}).get("pointcloud", {}) or {}
        d = cls()
        return cls(**{k: type(getattr(d, k))(raw.get(k, getattr(d, k))) for k in d.__dataclass_fields__})


@dataclass
class Plane:
    normal: np.ndarray             # unit, pointing from the surface to the camera (n_z < 0 in the optical frame)
    d_m: float                     # normal . p = d_m on the plane
    inliers: np.ndarray            # bool (H, W)
    rms_mm: float                  # of the inliers
    inlier_fraction: float         # of the valid points
    tilt_deg: float                # between the plane normal and the optical axis

    def below_mm(self, xyz: np.ndarray) -> np.ndarray:
        """Perpendicular distance behind the plane (mm; positive = further from the camera = a groove)."""
        return ((self.d_m - xyz @ self.normal) * 1000.0).astype(np.float32)


def as_intrinsics(intr: Any) -> geometry.Intrinsics:
    if isinstance(intr, geometry.Intrinsics):
        return intr
    return geometry.Intrinsics.from_stream_dict({"width": intr["width"], "height": intr["height"], "intrinsics": intr})


def organized_cloud(depth_m: np.ndarray, intr: Any, valid: np.ndarray | None = None) -> np.ndarray:
    """(H, W, 3) float32 points in the camera's optical frame (metres), nan where there is no depth."""
    z = np.asarray(depth_m, np.float64)
    ok = z > 0 if valid is None else (np.asarray(valid, bool) & (z > 0))
    rr, cc = np.indices(z.shape, dtype=np.float64)
    xyz = geometry.deproject_pixels(as_intrinsics(intr), rr, cc, np.where(ok, z, 1.0))
    xyz = np.where(ok[..., None], xyz, np.nan)
    return xyz.astype(np.float32)


def fit_plane_ransac(xyz: np.ndarray, P: CloudParams | None = None, *, sigma_m: np.ndarray | None = None,
                     mask: np.ndarray | None = None, seed: int = 0) -> Plane:
    """The dominant plane of an organized cloud. `mask` limits the points that vote (not the inlier image)."""
    P = P or CloudParams()
    ok = np.isfinite(xyz[..., 2])
    vote = ok if mask is None else ok & mask
    pts = xyz[vote].astype(np.float64)
    if len(pts) < 100:
        raise ValueError("too few points for a plane")
    rng = np.random.default_rng(seed)
    med_sigma = float(np.median(sigma_m[vote])) if sigma_m is not None else 0.0
    thr = max(P.ransac_sigma_k * med_sigma, P.ransac_floor_mm * 1e-3)
    sub = pts[rng.choice(len(pts), min(len(pts), 6000), replace=False)]
    tri = sub[rng.integers(0, len(sub), (P.ransac_iters, 3))]
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    norm = np.linalg.norm(n, axis=1)
    good = norm > 1e-12
    n, tri = n[good] / norm[good, None], tri[good]
    d = np.einsum("ij,ij->i", n, tri[:, 0])
    count = (np.abs(sub @ n.T - d) <= thr).sum(axis=0)
    k = int(count.argmax())
    nb, db = n[k], float(d[k])
    keep = np.abs(pts @ nb - db) <= thr
    for _ in range(4):                                         # trimmed least squares on all voting points
        if keep.sum() < 50:
            break
        c = pts[keep].mean(axis=0)
        _, _, vt = np.linalg.svd(pts[keep] - c, full_matrices=False)
        nb = vt[2]
        db = float(nb @ c)
        keep = np.abs(pts @ nb - db) <= thr
    if nb[2] > 0:
        nb, db = -nb, -db
    res = np.full(ok.shape, np.nan)
    res[ok] = xyz[ok].astype(np.float64) @ nb - db
    inl = ok & (np.abs(res) <= thr)
    return Plane(normal=nb, d_m=db, inliers=inl, rms_mm=float(np.sqrt(np.mean(res[inl] ** 2)) * 1000.0) if inl.any() else float("nan"),
                 inlier_fraction=float(inl.sum()) / max(int(ok.sum()), 1),
                 tilt_deg=float(np.degrees(np.arccos(min(abs(float(nb[2])), 1.0)))))


@dataclass
class LocalSurface:
    disparity: np.ndarray          # float32 (H, W): the fitted surface, nan where the window has too little support
    below_mm: np.ndarray           # float32: measured depth minus the surface's, along the optical axis (+ = groove)
    sigma_mm: np.ndarray           # float32: the depth noise at each pixel (model)
    rough_mm: np.ndarray           # float32: how rough the measured surface is around each pixel (see local_surface)
    rough_down_mm: np.ndarray      # float32: the same from the BELOW side of the residual (what "raised" must beat)
    used: np.ndarray               # bool: pixels that took part in the last fit (the surface itself)
    noise_px: float                # robust sigma of the surface pixels' disparity residual


def _box(a: np.ndarray, w: int) -> np.ndarray:
    return cv2.boxFilter(a, cv2.CV_64F, (w, w), normalize=True, borderType=cv2.BORDER_REFLECT)


def local_surface(depth_m: np.ndarray, fb_px_m: float, P: CloudParams | None = None, *, valid: np.ndarray | None = None,
                  exclude: np.ndarray | None = None, frames: int = 1, disparity_sigma_px: float = 0.0436,
                  fixed_pattern_px: float = 0.020) -> LocalSurface:
    """Each pixel's own surface plane from the disparities around it; what sticks out is left out of the fit.

    exclude: pixels never used for the surface (e.g. the crack model's mask, grown). frames: how many frames the
    depth is the mean of (for the noise sigma only)."""
    P = P or CloudParams()
    z = np.asarray(depth_m, np.float64)
    ok = (z > 0) if valid is None else (np.asarray(valid, bool) & (z > 0))
    H, W = z.shape
    d = np.where(ok, fb_px_m / np.where(ok, z, 1.0), 0.0)
    yy, xx = np.indices((H, W), dtype=np.float64)
    xs, ys = (xx - W / 2) / W, (yy - H / 2) / W               # scaled coordinates keep the moments well conditioned
    w = ok.copy()
    if exclude is not None:
        w &= ~np.asarray(exclude, bool)
    win = int(P.local_window_px) | 1
    floor = float(np.hypot(disparity_sigma_px / np.sqrt(max(frames, 1)), fixed_pattern_px))
    # a first, robust idea of the surface: the median over the window (on a 4x coarser grid). A plane fitted to
    # everything would be pulled toward a groove and then throw out the surface next to it.
    step = 4
    small = d[::step, ::step]
    small_ok = ok[::step, ::step]
    fill = float(np.median(small[small_ok])) if small_ok.any() else 0.0
    med = ndimage.median_filter(np.where(small_ok, small, fill), size=max(win // step, 3) | 1, mode="nearest")
    med = cv2.resize(med, (W, H), interpolation=cv2.INTER_LINEAR)
    gate_floor = P.local_floor_mm * 1e-3 * np.maximum(med, 1e-6) ** 2 / fb_px_m      # mm -> disparity at this depth
    r0 = d - med
    sel = w
    noise = max(1.4826 * float(np.median(np.abs(r0[sel] - np.median(r0[sel])))), floor) if sel.any() else floor
    w = w & (np.abs(r0) <= np.maximum(P.local_outlier_k * noise, gate_floor))
    surf = np.full((H, W), np.nan)
    for it in range(max(int(P.local_iters), 1)):
        wf = w.astype(np.float64)
        sw = _box(wf, win)
        swn = np.maximum(sw, 1e-9)
        mx, my, md = _box(wf * xs, win) / swn, _box(wf * ys, win) / swn, _box(wf * d, win) / swn
        cxx = _box(wf * xs * xs, win) / swn - mx * mx
        cxy = _box(wf * xs * ys, win) / swn - mx * my
        cyy = _box(wf * ys * ys, win) / swn - my * my
        cxd = _box(wf * xs * d, win) / swn - mx * md
        cyd = _box(wf * ys * d, win) / swn - my * md
        det = cxx * cyy - cxy * cxy
        okdet = det > 1e-12
        a = np.where(okdet, (cxd * cyy - cyd * cxy) / np.where(okdet, det, 1.0), 0.0)
        b = np.where(okdet, (cyd * cxx - cxd * cxy) / np.where(okdet, det, 1.0), 0.0)
        surf = np.where(sw >= P.local_min_support, md + a * (xs - mx) + b * (ys - my), np.nan)
        r = d - surf
        sel = w & np.isfinite(r)
        if not sel.any():
            break
        mid = float(np.median(r[sel]))
        noise = max(1.4826 * float(np.median(np.abs(r[sel] - mid))), floor)
        w = ok & np.isfinite(r) & (np.abs(r - mid) <= np.maximum(P.local_outlier_k * noise, gate_floor))
        if exclude is not None:
            w &= ~np.asarray(exclude, bool)
    with np.errstate(divide="ignore", invalid="ignore"):
        z_s = fb_px_m / surf
        below = np.where(ok & np.isfinite(surf) & (surf > 0), (z - z_s) * 1000.0, np.nan)
    sigma = np.where(ok, model_sigma_m(z, fb_px_m, disparity_sigma_px, frames, fixed_pattern_px) * 1000.0, np.nan)
    # How rough the surface reads around each pixel, from the RAISED side of the residual only (mirrored): noise
    # and a texture-less surface scatter to both sides, a groove only downward, so a groove does not hide itself.
    # On the real desk mat (black, no texture: 2026-10-30 frames) the chip's depth wanders by millimetres while
    # the noise model, measured on textured paper, says 0.4 mm.
    up = np.where(np.isfinite(below), np.clip(-below, 0.0, 5.0), 0.0)
    okf = np.isfinite(below).astype(np.float64)
    rough = np.sqrt(np.maximum(2.0 * _box(up * up, win), 0.0) / np.maximum(_box(okf, win), 1e-9))
    rough = np.where(np.isfinite(below), rough, np.nan)
    down = np.where(np.isfinite(below), np.clip(below, 0.0, 5.0), 0.0)        # and mirrored, for raised things
    rough_dn = np.sqrt(np.maximum(2.0 * _box(down * down, win), 0.0) / np.maximum(_box(okf, win), 1e-9))
    rough_dn = np.where(np.isfinite(below), rough_dn, np.nan)
    return LocalSurface(disparity=surf.astype(np.float32), below_mm=below.astype(np.float32),
                        sigma_mm=sigma.astype(np.float32), rough_mm=rough.astype(np.float32),
                        rough_down_mm=rough_dn.astype(np.float32), used=w, noise_px=float(noise))

    
def noise_mm(ls: LocalSurface) -> np.ndarray:
    """The larger of the model's depth noise and the surface's own measured roughness: what a groove must beat."""
    return np.fmax(ls.sigma_mm, ls.rough_mm)


def groove_candidates(below_mm: np.ndarray, sigma_mm: np.ndarray, P: CloudParams | None = None) -> tuple[np.ndarray, list[dict]]:
    """Pixels at least groove_min_mm and groove_sigma_k sigmas below the surface, in components at least
    groove_min_length_px long. Returns (mask, components). For sigma_mm pass `noise_mm(local_surface(...))`."""
    P = P or CloudParams()
    with np.errstate(invalid="ignore"):
        cand = np.isfinite(below_mm) & (below_mm >= P.groove_min_mm) & (below_mm >= P.groove_sigma_k * sigma_mm)
    joined = cand
    if P.groove_join_px > 0:
        joined = ndimage.binary_dilation(cand, structure=np.ones((3, 3), bool), iterations=int(P.groove_join_px))
    lab, _ = ndimage.label(joined, structure=np.ones((3, 3), int))
    keep = np.zeros(cand.shape, bool)
    comps = []
    for i, sl in enumerate(ndimage.find_objects(lab), start=1):
        if sl is None:
            continue
        m = (lab[sl] == i) & cand[sl]
        extent = max(sl[0].stop - sl[0].start, sl[1].stop - sl[1].start)
        if extent < P.groove_min_length_px:
            continue
        keep[sl] |= m
        v = below_mm[sl][m]
        comps.append({"id": len(comps) + 1, "pixels": int(m.sum()), "extent_px": int(extent),
                      "below_median_mm": round(float(np.median(v)), 3), "below_p90_mm": round(float(np.percentile(v, 90)), 3),
                      "rows": [int(sl[0].start), int(sl[0].stop)], "cols": [int(sl[1].start), int(sl[1].stop)]})
    return keep, comps


def component_evidence(ls: LocalSurface, mask: np.ndarray, P: CloudParams | None = None, *,
                       dark_width_px: float | None = None) -> dict:
    """What the depth says about one detected component (a crack candidate's mask), against the local surface:

      groove    at least evidence_groove_share of the mask lies significantly below the surface
      raised    at least evidence_raised_share lies significantly above it (a cable, an object)
      flat      depth covers the mask, nothing is below, and a groove of flat_max_mm could have been seen here
                (the noise allows it and the dark line is wide enough for the matcher: dark_width_px)
      unknown   anything else: too little depth, a surface too rough to judge, a line too narrow to resolve

    "Significantly" = groove_min_mm and groove_sigma_k x the larger of the model noise and the surface's own
    measured roughness around the pixel (taken from the opposite side of the residual, so that neither a groove
    nor a raised object raises its own threshold). The model's mask is fatter than the groove, hence shares, not medians."""
    P = P or CloudParams()
    m = np.asarray(mask, bool)
    n = int(m.sum())
    if n == 0:
        return {"verdict": "unknown", "pixels": 0}
    below, noise = ls.below_mm[m], noise_mm(ls)[m]
    ok = np.isfinite(below)
    measured = float(ok.sum()) / n
    if not ok.any():
        return {"verdict": "unknown", "pixels": n, "measured_fraction": 0.0, "why": "no depth"}
    thr = np.maximum(P.groove_min_mm, P.groove_sigma_k * noise[ok])
    thr_up = np.maximum(P.groove_min_mm, P.groove_sigma_k * np.fmax(ls.sigma_mm, ls.rough_down_mm)[m][ok])
    deep = float((below[ok] >= thr).sum()) / n
    high = float((below[ok] <= -thr_up).sum()) / n
    thr_med = float(np.median(thr))                 # what a groove would have had to beat here
    out = {"pixels": n, "measured_fraction": round(measured, 3), "below_share": round(deep, 4), "raised_share": round(high, 4),
           "threshold_mm": round(thr_med, 3), "below_p90_mm": round(float(np.percentile(below[ok], 90)), 3),
           "below_median_mm": round(float(np.median(below[ok])), 3), "roughness_mm": round(float(np.nanmedian(ls.rough_mm[m])), 3)}
    if deep >= P.evidence_groove_share:
        return {"verdict": "groove", **out}
    if high >= P.evidence_raised_share:
        return {"verdict": "raised", **out}
    if measured < P.evidence_min_measured:
        return {"verdict": "unknown", "why": "too little depth", **out}
    if thr_med > P.evidence_flat_max_mm:
        return {"verdict": "unknown", "why": "surface too rough or too far to judge", **out}
    if dark_width_px is None or dark_width_px < P.evidence_min_dark_width_px:
        return {"verdict": "unknown", "why": "too narrow for the matcher", **out}
    return {"verdict": "flat", **out}


def normals(xyz: np.ndarray, smooth_px: float = 1.5) -> np.ndarray:
    """(H, W, 3) unit normals toward the camera from the cloud's own row/column neighbours (nan where a neighbour
    is missing). smooth_px blurs the points first: one frame's depth noise tilts raw normals by tens of degrees."""
    p = xyz.astype(np.float64)
    ok = np.isfinite(p[..., 2])
    if smooth_px > 0:
        wgt = ndimage.gaussian_filter(ok.astype(np.float64), smooth_px)
        p = np.stack([ndimage.gaussian_filter(np.where(ok, p[..., k], 0.0), smooth_px) / np.maximum(wgt, 1e-9)
                      for k in range(3)], axis=2)
        p[wgt < 0.5] = np.nan
    du = np.full_like(p, np.nan)
    dv = np.full_like(p, np.nan)
    du[:, 1:-1] = p[:, 2:] - p[:, :-2]
    dv[1:-1, :] = p[2:, :] - p[:-2, :]
    n = np.cross(du, dv)
    norm = np.linalg.norm(n, axis=2, keepdims=True)
    with np.errstate(invalid="ignore", divide="ignore"):
        n = n / norm
    n = np.where(n[..., 2:3] > 0, -n, n)
    n[~ok] = np.nan
    return n.astype(np.float32)


def normal_angle_deg(nrm: np.ndarray, reference: np.ndarray) -> np.ndarray:
    """Angle between each normal and a reference direction (e.g. the plane's normal)."""
    c = np.clip(np.abs(nrm @ np.asarray(reference, np.float64)), 0.0, 1.0)
    return np.degrees(np.arccos(c)).astype(np.float32)


# ---- files -----------------------------------------------------------------------------------------------------

def write_ply(path: Path | str, xyz: np.ndarray, rgb: np.ndarray | None = None,
              scalars: dict[str, np.ndarray] | None = None, mask: np.ndarray | None = None) -> int:
    """Binary little-endian PLY of the valid points (metres): x y z, red green blue, then one float per scalar.
    Returns the number of points written."""
    ok = np.isfinite(xyz[..., 2])
    if mask is not None:
        ok &= mask
    pts = xyz[ok].astype("<f4")
    cols = [("x", "<f4"), ("y", "<f4"), ("z", "<f4")]
    if rgb is not None:
        cols += [("red", "u1"), ("green", "u1"), ("blue", "u1")]
    names = list((scalars or {}).keys())
    cols += [(n, "<f4") for n in names]
    rec = np.zeros(len(pts), dtype=cols)
    rec["x"], rec["y"], rec["z"] = pts[:, 0], pts[:, 1], pts[:, 2]
    if rgb is not None:
        c = np.asarray(rgb)[ok]
        rec["red"], rec["green"], rec["blue"] = c[:, 0], c[:, 1], c[:, 2]
    for n in names:
        rec[n] = np.nan_to_num(np.asarray(scalars[n], np.float32)[ok], nan=0.0)
    ply_type = {"<f4": "float", "u1": "uchar"}
    head = ["ply", "format binary_little_endian 1.0", "comment crackvision.pointcloud, metres, camera optical frame",
            f"element vertex {len(rec)}"] + [f"property {ply_type[t]} {n}" for n, t in cols] + ["end_header"]
    with open(path, "wb") as f:
        f.write(("\n".join(head) + "\n").encode("ascii"))
        f.write(rec.tobytes())
    return int(len(rec))


def read_ply(path: Path | str) -> dict[str, np.ndarray]:
    """The columns of a PLY written by write_ply (binary little-endian, vertex element only)."""
    with open(path, "rb") as f:
        cols, n = [], 0
        line = f.readline().decode("ascii").strip()
        if line != "ply":
            raise ValueError("not a PLY file")
        while True:
            line = f.readline().decode("ascii").strip()
            if line.startswith("element vertex"):
                n = int(line.split()[-1])
            elif line.startswith("property"):
                _, t, name = line.split()
                cols.append((name, {"float": "<f4", "uchar": "u1"}[t]))
            elif line == "end_header":
                break
        rec = np.frombuffer(f.read(n * struct.calcsize("".join({"<f4": "f", "u1": "B"}[t] for _, t in cols))),
                            dtype=cols, count=n)
    return {name: rec[name] for name, _ in cols}


def below_colormap(below_mm: np.ndarray, gray: np.ndarray | None = None, full_scale_mm: float = 3.0) -> np.ndarray:
    """BGR picture of depth below the surface: blue = raised, white = on the surface, red = below (full_scale_mm
    saturates); pixels without depth show the grey image, darkened."""
    v = np.clip(np.nan_to_num(below_mm) / full_scale_mm, -1.0, 1.0)
    out = np.empty(v.shape + (3,), np.uint8)
    out[..., 2] = np.where(v >= 0, 255, 255 * (1 + v))        # red channel
    out[..., 1] = 255 * (1 - np.abs(v))
    out[..., 0] = np.where(v <= 0, 255, 255 * (1 - v))
    bad = ~np.isfinite(below_mm)
    if gray is not None:
        out[bad] = (np.clip(np.asarray(gray, np.float32), 0, 255).astype(np.uint8)[..., None] // 3)[bad]
    else:
        out[bad] = 0
    return out
