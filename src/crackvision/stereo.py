"""crackvision.stereo — our own stereo matching on the D405's left/right images, relative to the surface plane.

Why: the camera's on-chip matcher compares 9x9 windows of each single frame. On a rendered left/right pair of the
specimen (tools/stereo_groove_study.py) a window matcher of that kind, and OpenCV's semi-global matcher, both lock
onto the groove's MOUTH EDGES, which lie at the height of the surface: the black floor between them has nothing to
match, so the groove reads as shallow or as the rim. Three things the chip cannot do and this module can:

  1. match relative to the surface plane. The right image is first warped by the plane's own disparity (exactly
     affine in pixel coordinates for a plane), so the surface has residual 0 everywhere and the search covers only
     "a little above" to "max_depth_below_mm under" the surface: a groove floor is a residual, not a 4 px jump next
     to an 80 px disparity.
  2. match only what is properly exposed. Pixels that are saturated or black in either image carry no weight
     (masked zero-mean normalised cross-correlation). In a LONG exposure the surface saturates and drops out, and a
     window inside the groove is correlated on the floor's own texture alone, without the mouth edges.
  3. match the mean of a burst. Image noise averages as 1/sqrt(n) from a still camera; the chip matches each frame
     separately.

And it says where it could not measure: no texture, a low or ambiguous correlation peak, or a failed left-right
check gives "no value", never the rim's depth.

Conventions: `left` and `right` are RECTIFIED grey images of the same size (the D405's "Infrared 1" / "Infrared 2"
streams, or two renders one baseline apart); the right imager sits at +x of the left, so a point at depth z has
x_right = x_left - fb / z. A plane is (a, b, c) with disparity = a * col + b * row + c (px). Depth is along the
optical axis in metres; "below" is the perpendicular distance under the plane in millimetres (positive = groove).

Nothing here reads the camera.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Sequence

import cv2
import numpy as np


@dataclass
class StereoParams:
    window_px: int = 9                     # correlation window along the baseline (columns, odd)
    window_rows: int = 1                   # ... and across it (0 = the same). A groove along the baseline has its
                                           # depth changing from row to row: fewer rows mix fewer depths
    step_px: float = 0.25                  # residual disparity search step
    max_depth_below_mm: float = 14.0       # search this far under the plane ...
    max_height_above_mm: float = 2.0       # ... and this far above it
    low_level: float = 6.0                 # grey levels at or below this carry no weight (black)
    high_level: float = 248.0              # ... and at or above this (saturated)
    min_window_valid: float = 0.5          # share of the window that must carry weight in both images
    min_texture: float = 1.5               # grey-level std of the weighted window, in both images
    min_score: float = 0.6                 # correlation at the peak
    min_margin: float = 0.05               # peak minus the best score further than 1 px of residual away
    lr_tol_px: float = 0.75                # left-right consistency
    aggregate_px: int = 0                  # optional box aggregation of the score volume (0 = none)

    @classmethod
    def from_config(cls, cfg: Any) -> "StereoParams":
        raw = (getattr(cfg, "raw", None) or {}).get("stereo", {}) or {}
        d = cls()
        return cls(**{k: type(getattr(d, k))(raw.get(k, getattr(d, k))) for k in d.__dataclass_fields__})


@dataclass
class PlaneDisparity:
    a: float                               # d(col, row) = a * col + b * row + c
    b: float
    c: float
    fb_px_m: float
    fx: float
    fy: float
    ppx: float
    ppy: float

    def at(self, shape: tuple[int, int]) -> np.ndarray:
        rr, cc = np.indices(shape, dtype=np.float32)
        return (self.a * cc + self.b * rr + self.c).astype(np.float32)

    @property
    def rho_m(self) -> float:
        """Perpendicular distance from the left imager's centre to the plane."""
        v = np.array([self.a * self.fx, self.b * self.fy, self.c + self.a * self.ppx + self.b * self.ppy])
        return float(self.fb_px_m / np.linalg.norm(v))

    @property
    def normal(self) -> np.ndarray:
        v = np.array([self.a * self.fx, self.b * self.fy, self.c + self.a * self.ppx + self.b * self.ppy])
        return v / np.linalg.norm(v)

    def below_mm(self, disparity: np.ndarray) -> np.ndarray:
        """Perpendicular distance under the plane (mm) of the point each pixel sees at `disparity`."""
        with np.errstate(divide="ignore", invalid="ignore"):
            return (self.rho_m * (self.at(disparity.shape) / disparity - 1.0) * 1000.0).astype(np.float32)

    def residual_for_below(self, below_mm: float, d_plane: float) -> float:
        """Residual disparity (px, negative = further) of a point below_mm under the plane where the plane reads
        d_plane."""
        return float(d_plane / (1.0 + below_mm * 1e-3 / self.rho_m) - d_plane)


@dataclass
class StereoResult:
    disparity: np.ndarray          # float32 (H, W): plane + residual, nan where there is no measurement
    residual: np.ndarray           # float32: disparity minus the plane's (0 on the surface, negative in a groove)
    depth_m: np.ndarray            # float32: fb / disparity, 0 where invalid
    below_mm: np.ndarray           # float32: perpendicular depth under the plane, nan where invalid
    valid: np.ndarray              # bool
    score: np.ndarray              # float32: correlation at the peak
    margin: np.ndarray             # float32: peak minus the runner-up away from the peak
    texture: np.ndarray            # float32: weighted grey-level std of the left window
    reason: np.ndarray             # uint8: 0 ok, 1 not exposed, 2 no texture, 3 low score, 4 ambiguous, 5 left-right
    plane: PlaneDisparity

REASONS = {0: "ok", 1: "not_exposed", 2: "no_texture", 3: "low_score", 4: "ambiguous", 5: "left_right"}


def to_gray(img: np.ndarray) -> np.ndarray:
    a = np.asarray(img)
    if a.ndim == 3:
        a = a[..., :3].astype(np.float32) @ np.array([0.299, 0.587, 0.114], dtype=np.float32)
    return a.astype(np.float32)


def mean_image(frames: Sequence[np.ndarray]) -> np.ndarray:
    """The mean of a burst of images from a still camera, as float32 grey (noise falls as 1/sqrt(n))."""
    acc = None
    for f in frames:
        g = to_gray(f).astype(np.float64)
        acc = g if acc is None else acc + g
    if acc is None:
        raise ValueError("no frames")
    return (acc / len(frames)).astype(np.float32)


# ---- the surface plane ----------------------------------------------------------------------------------------

def _robust_affine(cc: np.ndarray, rr: np.ndarray, d: np.ndarray, iters: int = 8, floor: float = 0.05) -> np.ndarray:
    keep = np.ones(len(d), bool)
    coef = np.array([0.0, 0.0, float(np.median(d))])
    for _ in range(iters):
        if keep.sum() < 50:
            raise ValueError("too few points for a plane")
        A = np.column_stack([cc[keep], rr[keep], np.ones(int(keep.sum()))])
        coef, *_ = np.linalg.lstsq(A, d[keep], rcond=None)
        res = d - (coef[0] * cc + coef[1] * rr + coef[2])
        mid = float(np.median(res[keep]))
        mad = 1.4826 * float(np.median(np.abs(res[keep] - mid)))
        keep = np.abs(res - mid) <= max(2.5 * mad, floor)
    return coef


def plane_from_depth(depth_m: np.ndarray, intr: dict, fb_px_m: float, mask: np.ndarray | None = None,
                     max_points: int = 80000, seed: int = 0) -> PlaneDisparity:
    """The dominant plane of a depth image (the camera's own, aligned to the left imager) as a disparity plane.
    `mask` limits the fit (e.g. to the plate); a trimmed fit ignores grooves, holes and what lies off the plane."""
    ok = np.asarray(depth_m) > 0
    if mask is not None:
        ok &= mask
    rr, cc = np.nonzero(ok)
    if len(rr) < 200:
        raise ValueError("too little depth for a plane")
    if len(rr) > max_points:
        pick = np.random.default_rng(seed).choice(len(rr), max_points, replace=False)
        rr, cc = rr[pick], cc[pick]
    d = fb_px_m / np.asarray(depth_m, np.float64)[rr, cc]
    a, b, c = _robust_affine(cc.astype(np.float64), rr.astype(np.float64), d)
    return PlaneDisparity(float(a), float(b), float(c), float(fb_px_m), float(intr["fx"]), float(intr["fy"]),
                          float(intr["ppx"]), float(intr["ppy"]))


def plane_from_pair(left: np.ndarray, right: np.ndarray, intr: dict, fb_px_m: float, depth_range_m: tuple[float, float],
                    mask: np.ndarray | None = None, block: int = 9) -> PlaneDisparity:
    """The dominant plane from the image pair itself (semi-global matching, then a trimmed affine fit): for when
    there is no depth image, or to check it. Needs a normally exposed pair."""
    L = np.clip(to_gray(left), 0, 255).astype(np.uint8)
    R = np.clip(to_gray(right), 0, 255).astype(np.uint8)
    d_lo, d_hi = fb_px_m / depth_range_m[1], fb_px_m / depth_range_m[0]
    dmin = max(int(np.floor(d_lo)) - 2, 0)
    nd = int(np.ceil((d_hi + 2 - dmin) / 16.0)) * 16
    m = cv2.StereoSGBM_create(minDisparity=dmin, numDisparities=nd, blockSize=block, P1=8 * block * block,
                              P2=32 * block * block, uniquenessRatio=10, disp12MaxDiff=1)
    d = m.compute(L, R).astype(np.float32) / 16.0
    ok = d > dmin
    ok[:, :dmin + nd] = False                       # columns the right image cannot cover
    if mask is not None:
        ok &= mask
    rr, cc = np.nonzero(ok)
    if len(rr) < 200:
        raise ValueError("semi-global matching found too little for a plane")
    a, b, c = _robust_affine(cc.astype(np.float64), rr.astype(np.float64), d[rr, cc].astype(np.float64), floor=0.25)
    return PlaneDisparity(float(a), float(b), float(c), float(fb_px_m), float(intr["fx"]), float(intr["fy"]),
                          float(intr["ppx"]), float(intr["ppy"]))


# ---- matching ----------------------------------------------------------------------------------------------

def _box(a: np.ndarray, w) -> np.ndarray:
    k = (w, w) if np.isscalar(w) else tuple(w)               # (columns, rows)
    return cv2.boxFilter(a, cv2.CV_32F, k, normalize=True, borderType=cv2.BORDER_REFLECT)


def _shift_cols(a: np.ndarray, s: float, grid: tuple[np.ndarray, np.ndarray]) -> np.ndarray:
    """a sampled at column + s (bilinear; outside = 0)."""
    xs, ys = grid
    return cv2.remap(a, xs + np.float32(s), ys, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)


def exposure_weights(img: np.ndarray, P: StereoParams, high: float | None = None, low: float | None = None) -> np.ndarray:
    hi = P.high_level if high is None else high
    lo = P.low_level if low is None else low
    return ((img > lo) & (img < hi)).astype(np.float32)


def match_plane_residual(left: np.ndarray, right: np.ndarray, plane: PlaneDisparity, P: StereoParams | None = None,
                         *, roi: np.ndarray | None = None, high_level: float | None = None,
                         low_level: float | None = None) -> StereoResult:
    """Dense disparity of `left` relative to `plane` by masked ZNCC over a small window.

    roi: bool image; results outside it are invalid (the search still runs on the bounding box only).
    high_level / low_level override the exposure limits (e.g. high_level just under the surface's grey level makes
    the groove's interior the only thing that is matched)."""
    P = P or StereoParams()
    L, R = to_gray(left), to_gray(right)
    if L.shape != R.shape:
        raise ValueError(f"left {L.shape} and right {R.shape} differ")
    H, W = L.shape
    if roi is None:
        r0, r1, c0, c1 = 0, H, 0, W
    else:
        rr, cc = np.nonzero(roi)
        if len(rr) == 0:
            raise ValueError("empty roi")
        pad = P.window_px + 2
        r0, r1 = max(int(rr.min()) - pad, 0), min(int(rr.max()) + pad + 1, H)
        c0, c1 = max(int(cc.min()) - pad, 0), min(int(cc.max()) + pad + 1, W)
    dpl_full = plane.at((H, W))
    ys_f, xs_f = np.indices((H, W), dtype=np.float32)
    # the right image as the left would see the plane: Rw(x) = R(x - d_plane(x))
    Rw = cv2.remap(R, xs_f - dpl_full, ys_f, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    wR_full = cv2.remap(exposure_weights(R, P, high_level, low_level), xs_f - dpl_full, ys_f, cv2.INTER_LINEAR,
                        borderMode=cv2.BORDER_CONSTANT, borderValue=0)
    wR_full = (wR_full > 0.999).astype(np.float32)
    # a margin of columns so that shifted samples exist
    d_mid = float(np.median(dpl_full[r0:r1, c0:c1]))
    s_deep = -plane.residual_for_below(P.max_depth_below_mm, d_mid)          # > 0: a deeper point is at Rw(x + s)
    s_high = -plane.residual_for_below(-P.max_height_above_mm, d_mid)        # < 0
    shifts = np.arange(np.floor(s_high / P.step_px), np.ceil(s_deep / P.step_px) + 1) * P.step_px
    mcol = int(np.ceil(max(abs(shifts[0]), abs(shifts[-1])))) + P.window_px
    e0, e1 = max(c0 - mcol, 0), min(c1 + mcol, W)
    Lc, Rc = L[r0:r1, e0:e1], Rw[r0:r1, e0:e1]
    wL, wRc = exposure_weights(Lc, P, high_level, low_level), wR_full[r0:r1, e0:e1]
    h, w = Lc.shape
    grid = (np.indices((h, w), dtype=np.float32)[1], np.indices((h, w), dtype=np.float32)[0])
    win = (int(P.window_px) | 1, int(P.window_rows or P.window_px) | 1)
    vol = np.full((len(shifts), h, w), -1.0, dtype=np.float32)
    texL = np.zeros((h, w), np.float32)
    tex_at = np.zeros((len(shifts), h, w), np.float32)                         # min(left, right) std per shift
    sup_at = np.zeros((len(shifts), h, w), np.float32)
    for k, s in enumerate(shifts):
        Rs = _shift_cols(Rc, s, grid)
        m = wL * (_shift_cols(wRc, s, grid) > 0.999)
        n = _box(m, win)
        nn = np.maximum(n, 1e-6)
        mL, mR = _box(m * Lc, win) / nn, _box(m * Rs, win) / nn
        vL = np.maximum(_box(m * Lc * Lc, win) / nn - mL * mL, 0.0)
        vR = np.maximum(_box(m * Rs * Rs, win) / nn - mR * mR, 0.0)
        cov = _box(m * Lc * Rs, win) / nn - mL * mR
        z = cov / np.sqrt(np.maximum(vL, 1e-6) * np.maximum(vR, 1e-6))
        ok = (n >= P.min_window_valid) & (m > 0)
        vol[k] = np.where(ok, np.clip(z, -1.0, 1.0), -1.0)
        tex_at[k] = np.sqrt(np.minimum(vL, vR))
        sup_at[k] = n * m
    if P.aggregate_px and P.aggregate_px > 1:
        for k in range(len(shifts)):
            vol[k] = _box(vol[k], int(P.aggregate_px) | 1)
    k_best = vol.argmax(axis=0)
    yy, xx = np.indices((h, w))
    peak = vol[k_best, yy, xx]
    texL = tex_at[k_best, yy, xx]
    sup = sup_at[k_best, yy, xx]
    # sub-step peak by a parabola through the neighbours
    kc = np.clip(k_best, 1, len(shifts) - 2)
    y0, y1, y2 = vol[kc - 1, yy, xx], vol[kc, yy, xx], vol[kc + 1, yy, xx]
    den = y0 - 2 * y1 + y2
    frac = np.where((np.abs(den) > 1e-6) & (k_best == kc), 0.5 * (y0 - y2) / np.where(np.abs(den) > 1e-6, den, 1.0), 0.0)
    s_best = shifts[kc] + np.clip(frac, -0.5, 0.5) * P.step_px
    s_best = np.where(k_best == kc, s_best, shifts[k_best])
    # the runner-up further than 1 px away
    guard = int(round(1.0 / P.step_px))
    ks = np.arange(len(shifts))[:, None, None]
    away = np.abs(ks - k_best[None]) > guard
    second = np.where(away, vol, -1.0).max(axis=0)
    margin = peak - second
    # left-right: the best shift of the right pixel each left pixel lands on must agree
    best_r = np.full((h, w), -2.0, np.float32)
    s_r = np.zeros((h, w), np.float32)
    for k, s in enumerate(shifts):
        si = int(round(float(s)))
        v = np.full((h, w), -1.0, np.float32)                 # score of right pixel x' = x + s with shift s
        if si >= 0:
            v[:, si:] = vol[k][:, :w - si] if si else vol[k]
        else:
            v[:, :w + si] = vol[k][:, -si:]
        better = v > best_r
        best_r = np.where(better, v, best_r)
        s_r = np.where(better, np.float32(s), s_r)
    xr = np.clip(np.rint(xx + s_best).astype(int), 0, w - 1)
    lr_ok = np.abs(s_r[yy, xr] - s_best) <= P.lr_tol_px + P.step_px

    reason = np.zeros((h, w), np.uint8)
    reason[~lr_ok] = 5
    reason[margin < P.min_margin] = 4
    reason[peak < P.min_score] = 3
    reason[texL < P.min_texture] = 2
    reason[sup <= 0] = 1
    edge = (k_best == 0) | (k_best == len(shifts) - 1)       # a peak at the end of the search range is not a peak
    reason[edge & (reason == 0)] = 4
    ok = reason == 0

    def full(a: np.ndarray, fill: float, dtype) -> np.ndarray:
        out = np.full((H, W), fill, dtype=dtype)
        out[r0:r1, c0:c1] = a[:, c0 - e0:c1 - e0]
        return out

    residual_c = (-s_best).astype(np.float32)
    ok_f = full(ok, False, bool)
    if roi is not None:
        ok_f &= roi
    residual = np.where(ok_f, full(residual_c, np.nan, np.float32), np.nan).astype(np.float32)
    disparity = (dpl_full + residual).astype(np.float32)
    with np.errstate(divide="ignore", invalid="ignore"):
        depth = np.where(ok_f & (disparity > 0), plane.fb_px_m / disparity, 0.0).astype(np.float32)
    below = np.where(ok_f, plane.below_mm(np.where(ok_f, disparity, 1.0)), np.nan).astype(np.float32)
    reason_f = full(reason, 1, np.uint8)
    if roi is not None:
        reason_f[~roi & (reason_f == 0)] = 1
    return StereoResult(disparity=disparity, residual=residual, depth_m=depth, below_mm=below, valid=ok_f,
                        score=full(peak, -1.0, np.float32), margin=full(margin, 0.0, np.float32),
                        texture=full(texL, 0.0, np.float32), reason=reason_f, plane=plane)


def merge_results(results: Sequence[StereoResult]) -> StereoResult:
    """Several results of the same view (different exposures, window sizes) into one: per pixel the valid result
    with the highest score x margin wins. All must share the plane."""
    if not results:
        raise ValueError("nothing to merge")
    q = np.stack([np.where(r.valid, r.score * np.maximum(r.margin, 0.0), -1.0) for r in results])
    pick = q.argmax(axis=0)
    yy, xx = np.indices(pick.shape)

    def take(name: str) -> np.ndarray:
        return np.stack([getattr(r, name) for r in results])[pick, yy, xx]

    return StereoResult(disparity=take("disparity"), residual=take("residual"), depth_m=take("depth_m"),
                        below_mm=take("below_mm"), valid=take("valid"), score=take("score"), margin=take("margin"),
                        texture=take("texture"), reason=take("reason"), plane=results[0].plane)


def dark_line_mask(gray: np.ndarray, rel: float = 0.35, background_px: int = 31, grow_px: int = 2) -> np.ndarray:
    """Pixels clearly darker than their surroundings (a median over background_px): groove candidates of any
    kind, real or printed. This is where the plane matcher is worth running; the surface is the chip's job."""
    g = cv2.GaussianBlur(to_gray(gray), (0, 0), 1.0)
    bg = cv2.medianBlur(np.clip(g, 0, 255).astype(np.uint8), int(background_px) | 1).astype(np.float32)
    m = (bg - g) > rel * np.maximum(bg, 1.0)
    if grow_px > 0:
        m = cv2.dilate(m.astype(np.uint8), np.ones((2 * grow_px + 1,) * 2, np.uint8)).astype(bool)
    return m


def match_groove(pairs: Sequence[tuple[np.ndarray, np.ndarray]], plane: PlaneDisparity, P: StereoParams | None = None,
                 roi: np.ndarray | None = None) -> StereoResult:
    """The groove measurement from one view: every (left, right) pair of an exposure bracket (each a single frame
    or the mean of a burst) matched against the plane inside `roi` (default: the dark lines of the pair whose
    median grey is nearest mid-scale), merged per pixel. A pixel no exposure could match stays without a value."""
    if not pairs:
        raise ValueError("no pairs")
    if roi is None:
        ref = min(pairs, key=lambda lr: abs(float(np.median(to_gray(lr[0]))) - 128.0))
        roi = dark_line_mask(ref[0])
    if not roi.any():
        raise ValueError("no dark-line candidates in the view")
    return merge_results([match_plane_residual(l, r, plane, P, roi=roi) for l, r in pairs])


def groove_support_level(left: np.ndarray, crack_mask: np.ndarray, surround_px: int = 12) -> float | None:
    """A grey level between the groove's interior and the surface around it (the midpoint of the two medians), for
    `high_level`: with it only pixels darker than the surface take part, so the mouth edges do not. None when the
    interior is not clearly darker (then there is no reason to restrict the support)."""
    g = to_gray(left)
    m = np.asarray(crack_mask, bool)
    if not m.any():
        return None
    ring = cv2.dilate(m.astype(np.uint8), np.ones((2 * surround_px + 1,) * 2, np.uint8)).astype(bool) & ~m
    if not ring.any():
        return None
    inside, outside = float(np.percentile(g[m], 25)), float(np.median(g[ring]))
    if outside - inside < 20.0:
        return None
    return 0.5 * (inside + outside)


GROOVE_MIN_MM = 1.0
GROOVE_SHARE = 0.15            # at least this share of the mask reads GROOVE_MIN_MM or deeper: a groove
FLAT_SHARE = 0.05              # at most this share does, with FLAT_MEASURED of the mask measured: flat
FLAT_MEASURED = 0.40
"""From tools/stereo_groove_study.py (synthetic pairs, 8-15 cm, exposure bracket 1x/4x/8x): the true groove has
27-54 % of its deep pixels reading 1 mm or more, a flat dark line of the same width 0.02-4 % with 64-94 % of it
measured. Not yet checked on the real print."""


def summarise(result: StereoResult, mask: np.ndarray) -> dict:
    """What the matcher measured under a mask (a crack component): how much of it, how deep, why not, and a
    verdict: "groove", "flat", or "unknown" (too little measured to say)."""
    m = np.asarray(mask, bool)
    n = int(m.sum())
    if n == 0:
        return {"pixels": 0, "verdict": "unknown"}
    v = result.below_mm[m & result.valid]
    why = np.bincount(result.reason[m], minlength=6)
    measured = float(len(v)) / n
    share = float((v >= GROOVE_MIN_MM).sum()) / n
    verdict = "groove" if share >= GROOVE_SHARE else ("flat" if share <= FLAT_SHARE and measured >= FLAT_MEASURED else "unknown")
    out = {"pixels": n, "measured_fraction": round(measured, 4), "reads_groove_fraction": round(share, 4),
           "verdict": verdict, "reasons": {REASONS[i]: round(float(why[i]) / n, 4) for i in range(6) if why[i]}}
    if len(v):
        out |= {"below_median_mm": round(float(np.median(v)), 3), "below_p90_mm": round(float(np.percentile(v, 90)), 3),
                "below_max_mm": round(float(v.max()), 3)}
    return out
