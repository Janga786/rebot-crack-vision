"""crackvision.width_profile — crack width from the grey-level profile across it, to a fraction of a pixel.

Why: the width the pipeline reports is read off the model's mask (2 x distance transform - 1 on the skeleton). The
mask is a network's outline: trained on widened labels, it is one to three pixels fat on every side
(docs/DEPTH_ACCURACY_2026-11-09.md §4, Ma et al. 2024), and it is quantised to whole pixels. The image itself knows
better: across a crack the grey level drops from the surface to the crack's dark and comes back, and where it
crosses half way is the edge, wherever the mask drew it. The mask is used only to say WHERE a crack is and which
way it runs.

For each skeleton point of `mask`:
  1. direction: principal axis of the skeleton pixels within `dir_radius_px` (PCA); the normal is across it.
  2. profile: the grey image sampled along the normal every `step_px` (bilinear), averaged over a few parallel
     lines along the crack to cut noise.
  3. levels: the surface on each side = median of that side's flank (outside the mask, so a fat mask helps);
     the dark level = the profile's minimum.
  4. edges, one of two ways:
     fit    least-squares fit of a blurred dark bar: surface_left + (dark - surface_left) Phi((x - e1) / s)
            + (surface_right - dark) Phi((x - e2) / s), unknowns e1, e2 and the blur s. Each side has its own
            surface level, so a shadow or a lighter flank on one side does not move the other edge. The bar's
            `dark` is fitted as well only where the profile's minimum comes within `plateau_tol` of the reference
            dark level of the whole crack (`dark_level`, or the 10th percentile of all profile minima): there the
            floor is nearly seen. Where it does not (a bar narrower than the blur), only (depth x width) can be
            seen, so `dark` is held at the reference; without it the width would tend to the blur's own 2.35 s.
     half   where the profile crosses half way between a side's surface level and the minimum: model-free, used
            where the floor is seen but the profile is not a blurred bar (fit residual above `max_fit_residual`:
            a lit groove floor, a neighbouring line). Biased wide by up to about 0.3 px near 3 s wide.
  5. quality: contrast (surface - minimum), contrast over the flank noise, fit residual. A cross-section that fails
     a check gets nan, not a guess: low contrast, no crossing before the flank, a fit that does not converge or
     leaves a large residual, a centre far from the skeleton.

`ortho_boundary` (off): the OrthoBoundary idea of Li et al. 2024 (Autom. Constr.): after a first pass the two edge
curves are known; the direction at the skeleton point is averaged with the directions of the two edges there and the
normal is cast again. tools/width_study.py says what it changed.

What it measures on a real groove: the DARK MOUTH as the camera sees it. Seen at an angle a groove's far wall is lit
and its near rim hides part of the floor, so the dark bar is not exactly the mouth; and the reference dark assumes
some stretch of the crack is wide enough to show its floor.

Nothing here reads the camera.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

import numpy as np
from scipy import ndimage, optimize, special
from scipy.spatial import cKDTree

METHOD_NONE, METHOD_HALF, METHOD_FIT = 0, 1, 2
METHOD_NAMES = {METHOD_NONE: "none", METHOD_HALF: "half", METHOD_FIT: "fit"}
REASONS = {0: "ok", 1: "junction_or_end", 2: "low_contrast", 3: "no_edge", 4: "bad_fit", 5: "off_centre", 6: "out_of_image"}


@dataclass
class WidthParams:
    step_px: float = 0.25                  # sampling step along the normal
    dir_radius_px: float = 7.0             # skeleton neighbourhood of the direction estimate
    tangent_avg_px: float = 1.5            # profiles averaged over +- this along the crack
    flank_gap_px: float = 2.5              # the flank starts this far outside the mask's edge ...
    flank_len_px: float = 6.0              # ... and is this long
    max_half_px: float = 40.0              # longest half-profile
    min_contrast: float = 15.0             # grey levels, surface minus minimum
    min_snr: float = 5.0                   # contrast over the flanks' robust noise
    plateau_tol: float = 0.15              # minimum within this share of the contrast from the reference dark: resolved
    dark_level: float = -1.0               # reference dark grey level; < 0 = estimate from this mask's profiles
    dark_percentile: float = 10.0          # ... as this percentile of the profile minima
    max_fit_residual: float = 0.08         # fit rms over contrast
    sigma_bounds_px: tuple[float, float] = (0.3, 3.0)
    max_centre_offset_px: float = 4.0      # a bar centred further than this (plus half the mask) from the skeleton is another line
    junction_guard_px: float = 3.0         # no measurement this close to a junction or an end point
    stride: int = 1                        # measure every n-th skeleton pixel
    ortho_boundary: bool = False

    @classmethod
    def from_config(cls, cfg: Any) -> "WidthParams":
        raw = (getattr(cfg, "raw", None) or {}).get("width_profile", {}) or {}
        d = cls()
        out = {}
        for k in d.__dataclass_fields__:
            v, dv = raw.get(k, getattr(d, k)), getattr(d, k)
            out[k] = tuple(float(x) for x in v) if isinstance(dv, tuple) else type(dv)(v)
        return cls(**out)


@dataclass
class WidthResult:
    rows: np.ndarray               # (N,) skeleton pixel of each cross-section
    cols: np.ndarray
    width_px: np.ndarray           # float32 (N,), nan = abstained
    width_mm: np.ndarray           # float32 (N,), nan when no scale was given or abstained
    edge_rc: np.ndarray            # float32 (N, 2, 2): the two edge points (row, col), nan = abstained
    centre_offset_px: np.ndarray   # float32: the bar's centre along the normal, relative to the skeleton pixel
    method: np.ndarray             # uint8: METHOD_*
    reason: np.ndarray             # uint8: REASONS
    contrast: np.ndarray           # float32: surface minus profile minimum
    snr: np.ndarray                # float32
    residual: np.ndarray           # float32: fit rms / contrast (nan for `half`)
    sigma_px: np.ndarray           # float32: fitted blur (nan for `half`)
    mask_width_px: np.ndarray      # float32: 2 x distance transform - 1 at the same pixel (what was reported before)
    dark_level: float
    summary: dict = field(default_factory=dict)


def _phi(x: np.ndarray) -> np.ndarray:
    return 0.5 * (1.0 + special.erf(x / np.sqrt(2.0)))


def bar_model(x: np.ndarray, e1: float, e2: float, sigma: float, s_left: float, s_right: float, dark: float) -> np.ndarray:
    """A dark bar between edges e1 < e2 on a surface of level s_left / s_right, blurred by a Gaussian of sigma."""
    return s_left + (dark - s_left) * _phi((x - e1) / sigma) + (s_right - dark) * _phi((x - e2) / sigma)


def _skeleton(mask: np.ndarray) -> np.ndarray:
    from skimage.morphology import skeletonize
    return skeletonize(np.asarray(mask, bool))


def _directions(pts: np.ndarray, all_pts: np.ndarray, radius: float) -> np.ndarray:
    """Unit tangent (d_row, d_col) at each of pts from the PCA of all_pts within radius."""
    tree = cKDTree(all_pts)
    out = np.zeros((len(pts), 2))
    for i, nb in enumerate(tree.query_ball_point(pts, radius)):
        q = all_pts[nb]
        if len(q) < 3:
            out[i] = (0.0, 1.0)
            continue
        q = q - q.mean(axis=0)
        w, v = np.linalg.eigh(q.T @ q)
        out[i] = v[:, 1]
    return out


def _sample_profiles(gray: np.ndarray, pts: np.ndarray, tang: np.ndarray, xs: np.ndarray, tangent_avg: float
                     ) -> tuple[np.ndarray, np.ndarray]:
    """(profiles (N, K), inside (N, K)): gray along each point's normal at offsets xs, averaged along the tangent."""
    normal = np.stack([-tang[:, 1], tang[:, 0]], axis=1)                 # (d_row, d_col)
    ts = np.array([0.0]) if tangent_avg <= 0 else np.linspace(-tangent_avg, tangent_avg, 2 * int(np.ceil(tangent_avg)) + 1)
    acc = np.zeros((len(pts), len(xs)))
    H, W = gray.shape
    inside = np.ones((len(pts), len(xs)), bool)
    for tshift in ts:
        base = pts + tshift * tang
        rr = base[:, 0:1] + xs[None] * normal[:, 0:1]
        cc = base[:, 1:2] + xs[None] * normal[:, 1:2]
        inside &= (rr >= 0) & (rr <= H - 1) & (cc >= 0) & (cc <= W - 1)
        acc += ndimage.map_coordinates(gray, [rr, cc], order=1, mode="nearest")
    return acc / len(ts), inside


def _cross(prof: np.ndarray, xs: np.ndarray, k0: int, step: int, level: float, k_stop: int) -> float | None:
    """Walking from k0 in direction step: the offset where prof first rises through level (linear), or None."""
    k = k0
    while k != k_stop:
        kn = k + step
        if prof[kn] >= level > prof[k]:
            f = (level - prof[k]) / (prof[kn] - prof[k])
            return float(xs[k] + f * (xs[kn] - xs[k]))
        k = kn
    return None


def _measure_pass(gray: np.ndarray, pts: np.ndarray, tang: np.ndarray, half_mask: np.ndarray, P: WidthParams,
                  dark_ref: float | None) -> dict:
    n = len(pts)
    L = float(min(P.max_half_px, half_mask.max() + P.flank_gap_px + P.flank_len_px + 1.0)) if n else 1.0
    xs = np.arange(-np.ceil(L / P.step_px), np.ceil(L / P.step_px) + 1) * P.step_px
    prof, inside = _sample_profiles(gray, pts, tang, xs, P.tangent_avg_px)
    sm = ndimage.gaussian_filter1d(prof, 0.5 / P.step_px, axis=1, mode="nearest")
    out = {k: np.full(n, np.nan, np.float32) for k in ("e1", "e2", "contrast", "snr", "residual", "sigma", "pmin", "sl", "sr")}
    out["method"] = np.zeros(n, np.uint8)
    out["reason"] = np.zeros(n, np.uint8)
    out["xs"], out["prof"] = xs, prof
    core = []
    for i in range(n):
        inner = half_mask[i] + P.flank_gap_px
        fl = (xs <= -inner) & (xs >= -inner - P.flank_len_px)
        fr = (xs >= inner) & (xs <= inner + P.flank_len_px)
        mid = np.abs(xs) <= inner
        if not inside[i, fl | fr | mid].all() or fl.sum() < 3 or fr.sum() < 3:
            out["reason"][i] = 6
            core.append(None)
            continue
        sl, sr = float(np.median(prof[i, fl])), float(np.median(prof[i, fr]))
        noise = 1.4826 * float(np.median(np.abs(np.concatenate([prof[i, fl] - sl, prof[i, fr] - sr])))) + 1e-6
        km = np.nonzero(mid)[0]
        k0 = int(km[np.argmin(sm[i, km])])
        pmin = float(sm[i, k0])
        contrast = 0.5 * (sl + sr) - pmin
        out["contrast"][i], out["snr"][i], out["pmin"][i] = contrast, contrast / noise, pmin
        out["sl"][i], out["sr"][i] = sl, sr
        if contrast < P.min_contrast or contrast / noise < P.min_snr or min(sl, sr) - pmin < 0.5 * P.min_contrast:
            out["reason"][i] = 2
            core.append(None)
            continue
        core.append((k0, int(np.nonzero(fl)[0][0]), int(np.nonzero(fr)[0][-1])))
    ok_min = out["pmin"][np.isfinite(out["pmin"]) & (out["reason"] == 0)]
    if dark_ref is None:
        dark_ref = float(np.percentile(ok_min, P.dark_percentile)) if len(ok_min) else float("nan")
    out["dark"] = dark_ref
    for i in range(n):
        if core[i] is None:
            continue
        k0, ka, kb = core[i]
        sl, sr, pmin = float(out["sl"][i]), float(out["sr"][i]), float(out["pmin"][i])
        s_mean = 0.5 * (sl + sr)
        resolved = (pmin - dark_ref) <= P.plateau_tol * max(s_mean - dark_ref, 1e-6)
        e1 = e2 = None
        sel = slice(ka, kb + 1)
        x, y = xs[sel], prof[i, sel]
        dark0 = min(dark_ref, pmin)
        # start: centre at the minimum, width from the missing light (which the blur does not change)
        base = np.where(x < xs[k0], sl, sr)
        w0 = float(np.clip(np.sum(np.clip(base - y, 0, None)) * P.step_px / max(s_mean - dark0, 1e-6), 0.2, x[-1] - x[0]))
        c0 = float(xs[k0])
        lo = [x[0], x[0], P.sigma_bounds_px[0]]
        hi = [x[-1], x[-1], P.sigma_bounds_px[1]]
        p0 = list(np.clip([c0 - w0 / 2, c0 + w0 / 2, 1.0], lo, hi))
        if resolved:                                   # the floor is (nearly) seen: its level is fitted too
            d_lo = min(pmin - P.plateau_tol * (s_mean - pmin) - 1.0, dark0 - 1.0)
            lo, hi, p0 = lo + [d_lo], hi + [pmin + 1e-3], p0 + [0.5 * (d_lo + pmin)]
            fun = lambda p: bar_model(x, p[0], p[1], p[2], sl, sr, p[3]) - y
            scale = [1.0, 1.0, 0.5, max(0.1 * (s_mean - pmin), 1.0)]
        else:
            fun = lambda p: bar_model(x, p[0], p[1], p[2], sl, sr, dark0) - y
            scale = [1.0, 1.0, 0.5]
        try:
            fit = optimize.least_squares(fun, p0, bounds=(lo, hi), x_scale=scale, max_nfev=80)
            res = float(np.sqrt(np.mean(fit.fun ** 2))) / max(s_mean - pmin, 1e-6)
            fit_ok = fit.x[1] > fit.x[0] and res <= P.max_fit_residual
        except ValueError:
            res, fit_ok = float("nan"), False
        if fit_ok:
            e1, e2 = float(fit.x[0]), float(fit.x[1])
            out["residual"][i], out["sigma"][i] = res, fit.x[2]
            out["method"][i] = METHOD_FIT
        elif resolved:
            # the profile is not a blurred bar (a lit groove floor, a second line): the model-free edges
            e1 = _cross(sm[i], xs, k0, -1, 0.5 * (sl + pmin), ka)
            e2 = _cross(sm[i], xs, k0, +1, 0.5 * (sr + pmin), kb)
            if e1 is None or e2 is None:
                out["reason"][i] = 3
                continue
            out["residual"][i] = res
            out["method"][i] = METHOD_HALF
        else:
            out["residual"][i] = res
            out["reason"][i] = 4
            continue
        if abs(0.5 * (e1 + e2)) > P.max_centre_offset_px + half_mask[i]:
            out["method"][i], out["reason"][i] = METHOD_NONE, 5
            continue
        out["e1"][i], out["e2"][i] = e1, e2
    return out


def measure_widths(gray: np.ndarray, mask: np.ndarray, *, px_mm: float | np.ndarray | None = None,
                   xy_mm: tuple[np.ndarray, np.ndarray] | None = None, params: WidthParams | None = None) -> WidthResult:
    """Width of the dark line under `mask` at each of its skeleton pixels.

    gray: (H, W) grey image (any float or uint8; an RGB image is converted). mask: bool, where the crack is.
    px_mm: millimetres per pixel, one number or an (H, W) image (read at the skeleton pixel).
    xy_mm: instead, two (H, W) images giving the surface's (x, y) in mm at every pixel: the width is then the
           distance between the two edge points on the surface, which is right for a tilted view as well."""
    P = params or WidthParams()
    g = np.asarray(gray)
    if g.ndim == 3:
        g = g[..., :3].astype(np.float64) @ np.array([0.299, 0.587, 0.114])
    g = g.astype(np.float64)
    m = np.asarray(mask, bool)
    skel = _skeleton(m)
    edt = ndimage.distance_transform_edt(m)
    all_pts = np.argwhere(skel).astype(np.float64)
    empty = np.empty(0, np.float32)
    if len(all_pts) == 0:
        return WidthResult(rows=np.empty(0, int), cols=np.empty(0, int), width_px=empty, width_mm=empty,
                           edge_rc=np.empty((0, 2, 2), np.float32), centre_offset_px=empty, method=np.empty(0, np.uint8),
                           reason=np.empty(0, np.uint8), contrast=empty, snr=empty, residual=empty, sigma_px=empty,
                           mask_width_px=empty, dark_level=float("nan"), summary={"points": 0, "measured": 0})
    # junctions and end points: the direction is not defined there
    deg = ndimage.convolve(skel.astype(np.uint8), np.ones((3, 3), np.uint8), mode="constant") - 1
    special_px = skel & ((deg >= 3) | (deg <= 1))
    if special_px.any() and P.junction_guard_px > 0:
        near_special = ndimage.distance_transform_edt(~special_px) <= P.junction_guard_px
    else:
        near_special = special_px
    pts = all_pts[::max(int(P.stride), 1)]
    ri, ci = pts[:, 0].astype(int), pts[:, 1].astype(int)
    tang = _directions(pts, all_pts, P.dir_radius_px)
    half = edt[ri, ci].astype(np.float64)
    dark_ref = None if P.dark_level < 0 else float(P.dark_level)
    r = _measure_pass(g, pts, tang, half, P, dark_ref)
    normal = np.stack([-tang[:, 1], tang[:, 0]], axis=1)
    if P.ortho_boundary:
        ok = r["method"] > 0
        if ok.sum() >= 6:
            ea = pts[ok] + r["e1"][ok, None] * normal[ok]
            eb = pts[ok] + r["e2"][ok, None] * normal[ok]
            ta = _directions(ea, ea, P.dir_radius_px)
            tb = _directions(eb, eb, P.dir_radius_px)
            t3 = tang.copy()
            for src in (ta, tb):                                   # signs aligned with the skeleton's tangent
                s = np.sign(np.sum(src * tang[ok], axis=1, keepdims=True))
                t3[ok] += np.where(s == 0, 1.0, s) * src
            t3 /= np.linalg.norm(t3, axis=1, keepdims=True)
            tang = t3
            r = _measure_pass(g, pts, tang, half, P, r["dark"] if dark_ref is None else dark_ref)
            normal = np.stack([-tang[:, 1], tang[:, 0]], axis=1)
    guard = near_special[ri, ci]
    method, reason = r["method"].copy(), r["reason"].copy()
    method[guard] = METHOD_NONE
    reason[guard] = 1
    okm = method > 0
    e1 = np.where(okm, r["e1"], np.nan)
    e2 = np.where(okm, r["e2"], np.nan)
    width_px = (e2 - e1).astype(np.float32)
    edge = np.stack([pts + e1[:, None] * normal, pts + e2[:, None] * normal], axis=1).astype(np.float32)
    width_mm = np.full(len(pts), np.nan, np.float32)
    if xy_mm is not None:
        X, Y = (np.asarray(a, np.float64) for a in xy_mm)
        if okm.any():
            pa, pb = edge[okm, 0].astype(np.float64), edge[okm, 1].astype(np.float64)
            xa, ya = (ndimage.map_coordinates(a, [pa[:, 0], pa[:, 1]], order=1, mode="nearest") for a in (X, Y))
            xb, yb = (ndimage.map_coordinates(a, [pb[:, 0], pb[:, 1]], order=1, mode="nearest") for a in (X, Y))
            width_mm[okm] = np.hypot(xa - xb, ya - yb)
    elif px_mm is not None:
        s = np.asarray(px_mm, np.float64)
        width_mm = (width_px * (s[ri, ci] if s.ndim == 2 else float(s))).astype(np.float32)
    v = width_px[okm]
    summary = {"points": int(len(pts)), "measured": int(okm.sum()),
               "measured_fraction": round(float(okm.mean()), 4),
               "methods": {METHOD_NAMES[k]: int((method == k).sum()) for k in (METHOD_HALF, METHOD_FIT)},
               "reasons": {REASONS[k]: int((reason == k).sum()) for k in REASONS if k and (reason == k).any()},
               "dark_level": None if not np.isfinite(r["dark"]) else round(float(r["dark"]), 2)}
    if len(v):
        summary |= {"width_px_median": round(float(np.median(v)), 3), "width_px_mean": round(float(v.mean()), 3),
                    "width_px_p10": round(float(np.percentile(v, 10)), 3), "width_px_p90": round(float(np.percentile(v, 90)), 3)}
        vm = width_mm[okm & np.isfinite(width_mm)]
        if len(vm):
            summary |= {"width_mm_median": round(float(np.median(vm)), 3), "width_mm_mean": round(float(vm.mean()), 3),
                        "width_mm_p10": round(float(np.percentile(vm, 10)), 3),
                        "width_mm_p90": round(float(np.percentile(vm, 90)), 3)}
    return WidthResult(rows=ri, cols=ci, width_px=width_px, width_mm=width_mm, edge_rc=edge,
                       centre_offset_px=(0.5 * (e1 + e2)).astype(np.float32), method=method, reason=reason,
                       contrast=r["contrast"], snr=r["snr"], residual=np.where(method == METHOD_FIT, r["residual"], np.nan).astype(np.float32),
                       sigma_px=np.where(method == METHOD_FIT, r["sigma"], np.nan).astype(np.float32),
                       mask_width_px=(2.0 * half - 1.0).astype(np.float32), dark_level=float(r["dark"]), summary=summary)
