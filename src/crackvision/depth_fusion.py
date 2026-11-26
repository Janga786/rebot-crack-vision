"""crackvision.depth_fusion — more than one depth frame into one better surface.

A single D405 depth frame carries about 0.044 px of disparity noise (sigma_z = 5.46 mm/m^2 * z^2 at 848x480,
tools/measure_depth_noise.py), quantised to 1/32 px and to the 0.1 mm depth unit, and has holes that come and go
at depth edges. Two ways to do better, both offline and independent of the crack model:

  fuse_burst      frames from ONE camera pose -> one depth image. The average is taken in disparity, where the
                  stereo error is the same size at every distance and symmetric (the mean of 1/d is biased), after
                  a per-pixel median/MAD rejection of flying pixels. The error is uncorrelated from frame to frame
                  on the real camera (docs/DEPTH_ACCURACY_2026-11-09.md), so n frames give about 1/sqrt(n) of the
                  noise; and the frame noise dithers the two quantisations, so the mean resolves finer steps than
                  one frame.
  fuse_height_map frames from SEVERAL known poses -> a height map over a plane's own xy grid (the specimen's plate
                  frame, or any plane frame). Every valid depth pixel becomes a 3D point and falls into a cell; a
                  cell keeps a robust mean, a count, and a low percentile. A groove floor is seen only from views
                  that look straight into it (crackvision.groove_visibility), so the low percentile, not the mean,
                  is the estimate of how deep a groove is.

Pose convention as crackvision.synth_d405 and specimen_eval: p_cam = R @ p_plane + t, metres. Heights are along the
plane frame's +z (out of the surface), in millimetres: a groove is negative.

Nothing here reads the camera or changes a recorded file.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Sequence

import numpy as np

from crackvision import geometry

D405_BASELINE_M = 7.984 / 436.2304382324219
"""focal length x baseline measured from the disparity quantisation at 848x480 (7.984 px m), over that mode's
focal length: 18.30 mm. The D405's nominal baseline is 18 mm."""


def fb_px_m(fx_px: float) -> float:
    """Focal length x baseline (px m) of the depth stream whose colour focal length is fx_px."""
    return float(fx_px) * D405_BASELINE_M


@dataclass
class BurstParams:
    min_valid_fraction: float = 0.5        # a pixel needs depth in at least this share of the frames
    outlier_k: float = 3.5                 # a sample further than k robust sigmas from the pixel's median is dropped
    disparity_sigma_px: float = 0.0436     # the model's single-frame noise, for the reported standard error
    fixed_pattern_px: float = 0.020        # what no number of frames from one pose removes (measured upper bound:
                                           # tile plane residual of 30 fused real frames at 0.35 m, 0.26-0.32 mm)

    @classmethod
    def from_config(cls, cfg: Any) -> "BurstParams":
        raw = (getattr(cfg, "raw", None) or {}).get("depth_fusion", {}) or {}
        d = cls()
        return cls(**{k: type(getattr(d, k))(raw.get(k, getattr(d, k))) for k in d.__dataclass_fields__})


@dataclass
class FusedDepth:
    depth_m: np.ndarray            # float32 (H, W), 0 where there is none
    valid: np.ndarray              # bool
    count: np.ndarray              # uint16: frames used at each pixel
    sigma_m: np.ndarray            # float32: standard error of depth_m from the pixel's own scatter (model-floored)
    frames: int
    fb_px_m: float

    def as_u16(self, scale: float) -> np.ndarray:
        """The fused depth in a recording's units (rounded): for code that takes a uint16 depth image."""
        return np.where(self.valid, np.clip(np.round(self.depth_m / scale), 0, 65535), 0).astype(np.uint16)


def model_sigma_m(z_m, fb: float, disparity_sigma_px: float = 0.0436, frames: int = 1, fixed_pattern_px: float = 0.0):
    """Depth standard deviation of an n-frame mean: z^2 / fb * sqrt(sigma_d^2 / n + fixed^2)."""
    return (np.asarray(z_m, dtype=np.float64) ** 2 / fb
            * np.sqrt(disparity_sigma_px ** 2 / max(int(frames), 1) + fixed_pattern_px ** 2))


def fuse_burst(depth_stack: np.ndarray, scale: float, fb: float, P: BurstParams | None = None) -> FusedDepth:
    """(N, H, W) depth frames from one pose (uint16 in units of `scale` metres, 0 = none) -> one fused depth."""
    P = P or BurstParams()
    stack = np.asarray(depth_stack)
    if stack.ndim != 3 or stack.shape[0] < 1:
        raise ValueError(f"expected (N, H, W) depth frames, got {stack.shape}")
    n = stack.shape[0]
    ok = stack > 0
    z = stack.astype(np.float64) * float(scale)
    with np.errstate(divide="ignore", invalid="ignore"):
        d = np.where(ok, fb / z, np.nan)
        cnt0 = ok.sum(axis=0)
        some = cnt0 > 0
        med = np.full(stack.shape[1:], np.nan)
        med[some] = np.nanmedian(d[:, some], axis=0)
        mad = np.full(stack.shape[1:], np.nan)
        mad[some] = np.nanmedian(np.abs(d[:, some] - med[some]), axis=0)
        # the gate is never tighter than the frame noise or one step of the depth unit (in disparity): at close
        # range the samples sit on a few discrete values and the MAD alone can be zero
        step = float(scale) * med * med / fb
        rs = np.maximum(np.maximum(1.4826 * mad, P.disparity_sigma_px), np.where(np.isfinite(step), step, 0.0))
        keep = ok & (np.abs(d - med) <= P.outlier_k * rs)
        cnt = keep.sum(axis=0)
        dsum = np.where(keep, d, 0.0).sum(axis=0)
        mean = np.where(cnt > 0, dsum / np.maximum(cnt, 1), np.nan)
        var = np.where(keep, (d - mean) ** 2, 0.0).sum(axis=0) / np.maximum(cnt - 1, 1)
    need = max(1, int(np.ceil(P.min_valid_fraction * n)))
    valid = (cnt >= need) & np.isfinite(mean) & (mean > 0)
    depth = np.where(valid, fb / np.where(valid, mean, 1.0), 0.0)
    # standard error in disparity: the pixel's own scatter, not below the model's (a 2-frame scatter is itself noisy)
    se_d = np.sqrt(np.maximum(var, P.disparity_sigma_px ** 2) / np.maximum(cnt, 1) + P.fixed_pattern_px ** 2)
    sigma = np.where(valid, depth ** 2 / fb * se_d, 0.0)
    return FusedDepth(depth_m=depth.astype(np.float32), valid=valid, count=cnt.astype(np.uint16),
                      sigma_m=sigma.astype(np.float32), frames=n, fb_px_m=float(fb))


def single_frame(depth_u16: np.ndarray, scale: float, fb: float, P: BurstParams | None = None) -> FusedDepth:
    """One frame in the same container (its sigma is the model's)."""
    P = P or BurstParams()
    valid = np.asarray(depth_u16) > 0
    z = np.asarray(depth_u16).astype(np.float64) * float(scale)
    return FusedDepth(depth_m=np.where(valid, z, 0.0).astype(np.float32), valid=valid, count=valid.astype(np.uint16),
                      sigma_m=np.where(valid, model_sigma_m(z, fb, P.disparity_sigma_px), 0.0).astype(np.float32),
                      frames=1, fb_px_m=float(fb))


# ---- several poses: a height map in the plane's frame ---------------------------------------------------------

@dataclass
class HeightMapParams:
    cell_mm: float = 0.25
    low_percentile: float = 10.0           # the "floor" statistic of a cell
    min_points: int = 3                    # a cell with fewer points has no value
    outlier_k: float = 3.0                 # points further than k sigma from the cell's median leave the robust mean
    max_view_angle_deg: float = 60.0       # a ray further than this from the plane's normal is not used


@dataclass
class HeightMap:
    x0_mm: float
    y0_mm: float
    cell_mm: float
    mean_mm: np.ndarray            # float32 (ny, nx): robust mean height, nan = no data. Row 0 is the lowest y.
    low_mm: np.ndarray             # float32: the low percentile (the deepest surface the views agree on)
    sigma_mm: np.ndarray           # float32: standard error of mean_mm
    count: np.ndarray              # int32: points in the cell
    views: np.ndarray              # int16: distinct frames that contributed

    @property
    def shape(self) -> tuple[int, int]:
        return self.mean_mm.shape

    def xy_centres(self) -> tuple[np.ndarray, np.ndarray]:
        ny, nx = self.shape
        return self.x0_mm + (np.arange(nx) + 0.5) * self.cell_mm, self.y0_mm + (np.arange(ny) + 0.5) * self.cell_mm

    def sample(self, x_mm, y_mm, which: str = "mean") -> np.ndarray:
        """Nearest-cell value at plane points (nan outside or where empty)."""
        a = {"mean": self.mean_mm, "low": self.low_mm, "sigma": self.sigma_mm}[which]
        c = np.floor((np.asarray(x_mm, float) - self.x0_mm) / self.cell_mm).astype(int)
        r = np.floor((np.asarray(y_mm, float) - self.y0_mm) / self.cell_mm).astype(int)
        ok = (r >= 0) & (r < a.shape[0]) & (c >= 0) & (c < a.shape[1])
        out = np.full(np.shape(c), np.nan, dtype=np.float32)
        out[ok] = a[r[ok], c[ok]]
        return out


def plane_points_mm(depth_m: np.ndarray, valid: np.ndarray, intr: geometry.Intrinsics, R: np.ndarray, t: np.ndarray
                    ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """The valid depth pixels as points in the plane frame (mm), their flat pixel indices, and the cosine between
    each viewing ray and the plane normal."""
    rr, cc = np.nonzero(valid)
    p_cam = geometry.deproject_pixels(intr, rr.astype(np.float64), cc.astype(np.float64), depth_m[rr, cc].astype(np.float64))
    p_cam = np.asarray(p_cam).reshape(-1, 3)
    p_pl = (p_cam - np.asarray(t, float)) @ np.asarray(R, float)          # R^T (p - t), row-wise
    rays = p_cam / np.linalg.norm(p_cam, axis=1, keepdims=True)
    cos = np.abs(rays @ np.asarray(R, float)[:, 2])                         # the plane normal in the camera frame
    return p_pl * 1000.0, rr * depth_m.shape[1] + cc, cos


def snap_to_plane(frame: dict, band_mm: float = 5.0, iters: int = 6, max_points: int = 60000, seed: int = 0) -> dict:
    """The frame with its pose corrected so that the surface it sees lies on z = 0 of the plane frame.

    A pose from the arm (or from fiducials) is wrong by a little in all six directions. Three of them, the height
    and the two tilts, are visible in the frame's own depth: fit a plane to its points near z = 0 (trimmed least
    squares) and rotate/shift the pose by the smallest motion that puts that plane on z = 0. The in-plane shift and
    the rotation about the normal cannot be seen on a flat surface and are left as they are. Returns a copy with
    "R", "t" replaced and "snap" = {tilt_deg, offset_mm, rms_mm, points}; the frame is returned unchanged (with
    "snap": None) when there are too few points."""
    pts, _, _ = plane_points_mm(frame["depth_m"], frame["valid"], frame["intr"], frame["R"], frame["t"])
    pts = pts[np.abs(pts[:, 2]) <= band_mm]
    if len(pts) < 200:
        return {**frame, "snap": None}
    if len(pts) > max_points:
        pts = pts[np.random.default_rng(seed).choice(len(pts), max_points, replace=False)]
    keep = np.ones(len(pts), bool)
    coef = np.zeros(3)
    for _ in range(iters):
        A = np.column_stack([pts[keep, 0], pts[keep, 1], np.ones(int(keep.sum()))])
        coef, *_ = np.linalg.lstsq(A, pts[keep, 2], rcond=None)
        res = pts[:, 2] - (pts[:, 0] * coef[0] + pts[:, 1] * coef[1] + coef[2])
        mid = float(np.median(res[keep]))
        mad = 1.4826 * float(np.median(np.abs(res[keep] - mid)))
        keep = np.abs(res - mid) <= max(2.5 * mad, 0.02)
        if keep.sum() < 200:
            return {**frame, "snap": None}
    n = np.array([-coef[0], -coef[1], 1.0])
    n /= np.linalg.norm(n)
    c = np.array([pts[keep, 0].mean(), pts[keep, 1].mean(), 0.0])
    c[2] = coef[0] * c[0] + coef[1] * c[1] + coef[2]
    v = np.cross(n, [0.0, 0.0, 1.0])                              # the smallest rotation taking n to +z
    sn, cs = float(np.linalg.norm(v)), float(n[2])
    if sn < 1e-12:
        Q = np.eye(3)
    else:
        k = v / sn
        K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        Q = np.eye(3) + sn * K + (1 - cs) * K @ K
    s_mm = np.array([c[0], c[1], 0.0]) - Q @ c                    # p_new = Q p_old + s
    R_new = np.asarray(frame["R"], float) @ Q.T
    t_new = np.asarray(frame["t"], float) - R_new @ (s_mm * 1e-3)
    res = pts[keep, 2] - (pts[keep, 0] * coef[0] + pts[keep, 1] * coef[1] + coef[2])
    return {**frame, "R": R_new, "t": t_new,
            "snap": {"tilt_deg": round(float(np.degrees(np.arcsin(min(sn, 1.0)))), 4), "offset_mm": round(float(c[2]), 4),
                     "rms_mm": round(float(np.sqrt(np.mean(res ** 2))), 4), "points": int(keep.sum())}}


def fuse_height_map(frames: Sequence[dict], extent_mm: tuple[float, float, float, float],
                    P: HeightMapParams | None = None) -> HeightMap:
    """Frames {depth_m, valid, sigma_m (optional), intr, R, t} -> a height map over extent_mm = (x0, y0, x1, y1).

    Per cell: the points of all frames that fall into it; their median; the mean of those within outlier_k sigma
    of the median (sigma = each point's own depth sigma, or the cell's MAD when larger); the low percentile; the
    number of points and of distinct frames."""
    P = P or HeightMapParams()
    x0, y0, x1, y1 = (float(v) for v in extent_mm)
    nx, ny = int(np.ceil((x1 - x0) / P.cell_mm)), int(np.ceil((y1 - y0) / P.cell_mm))
    if nx <= 0 or ny <= 0:
        raise ValueError(f"empty extent {extent_mm}")
    cos_min = float(np.cos(np.radians(P.max_view_angle_deg)))
    cells, heights, sigmas, fids = [], [], [], []
    for k, fr in enumerate(frames):
        pts, flat, cos = plane_points_mm(fr["depth_m"], fr["valid"], fr["intr"], fr["R"], fr["t"])
        c = np.floor((pts[:, 0] - x0) / P.cell_mm).astype(np.int64)
        r = np.floor((pts[:, 1] - y0) / P.cell_mm).astype(np.int64)
        ok = (c >= 0) & (c < nx) & (r >= 0) & (r < ny) & (cos >= cos_min)
        sg = fr.get("sigma_m")
        s = (np.asarray(sg).ravel()[flat] * 1000.0) if sg is not None else np.full(len(pts), np.nan)
        cells.append((r * nx + c)[ok]); heights.append(pts[ok, 2]); sigmas.append(s[ok])
        fids.append(np.full(int(ok.sum()), k, dtype=np.int32))
    n_cells = nx * ny
    mean = np.full(n_cells, np.nan, dtype=np.float32)
    low = np.full(n_cells, np.nan, dtype=np.float32)
    sig = np.full(n_cells, np.nan, dtype=np.float32)
    count = np.zeros(n_cells, dtype=np.int32)
    views = np.zeros(n_cells, dtype=np.int16)
    if cells and sum(len(c) for c in cells):
        cell, h, s, f = (np.concatenate(a) for a in (cells, heights, sigmas, fids))
        order = np.lexsort((h, cell))
        cell, h, s, f = cell[order], h[order], s[order], f[order]
        ids, start, n = np.unique(cell, return_index=True, return_counts=True)
        count[ids] = n
        # median and low percentile by position inside each (sorted) run
        def at_fraction(q: float) -> np.ndarray:
            pos = start + q * (n - 1)
            lo = np.floor(pos).astype(np.int64)
            hi = np.minimum(lo + 1, start + n - 1)
            w = pos - lo
            return h[lo] * (1 - w) + h[hi] * w
        med = at_fraction(0.5)
        lowv = at_fraction(P.low_percentile / 100.0)
        run = np.repeat(np.arange(len(ids)), n)
        dev = np.abs(h - med[run])
        # the cell's robust scatter: MAD by a second sort of the deviations
        o2 = np.lexsort((dev, run))
        dmed = dev[o2][start + (n - 1) // 2]
        s_pt = np.where(np.isfinite(s), s, 0.0)
        gate = P.outlier_k * np.maximum(np.maximum(s_pt, 1.4826 * dmed[run]), 0.02)
        inl = dev <= gate
        w = np.where(np.isfinite(s) & (s > 0), 1.0 / np.maximum(s, 1e-3) ** 2, 1.0) * inl
        wsum = np.bincount(run, weights=w, minlength=len(ids))
        m = np.bincount(run, weights=w * h, minlength=len(ids)) / np.maximum(wsum, 1e-12)
        n_in = np.bincount(run, weights=inl.astype(float), minlength=len(ids))
        spread = np.sqrt(np.bincount(run, weights=inl * (h - m[run]) ** 2, minlength=len(ids)) / np.maximum(n_in - 1, 1))
        model = np.sqrt(1.0 / np.maximum(wsum, 1e-12))
        se = np.maximum(model, spread / np.sqrt(np.maximum(n_in, 1)))
        # distinct frames per cell
        fo = np.lexsort((f, run))
        fs, rs_ = f[fo], run[fo]
        newf = np.ones(len(fs), bool)
        newf[1:] = (fs[1:] != fs[:-1]) | (rs_[1:] != rs_[:-1])
        nviews = np.bincount(rs_, weights=newf.astype(float), minlength=len(ids))
        enough = n >= P.min_points
        mean[ids[enough]] = m[enough]
        low[ids[enough]] = lowv[enough]
        sig[ids[enough]] = se[enough]
        views[ids] = nviews.astype(np.int16)
    shape = (ny, nx)
    return HeightMap(x0_mm=x0, y0_mm=y0, cell_mm=float(P.cell_mm), mean_mm=mean.reshape(shape), low_mm=low.reshape(shape),
                     sigma_mm=sig.reshape(shape), count=count.reshape(shape), views=views.reshape(shape))
