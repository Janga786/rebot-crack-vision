"""crackvision.depth_groove — find and measure grooves in a fused height map, from depth alone.

Input: a crackvision.depth_fusion.HeightMap (a plane's own grid, heights in mm, groove = negative). Nothing here
looks at colour, so a printed line, a tape seam or a shadow gives no response, and a real groove is found under any
light. It answers two questions the colour model cannot: "is there a real groove here?" and "how deep is it?".

  depth_below_surface   the local surface is the median of the cells' mean height in a window several times wider
                        than a crack; the depth is that surface minus the cell's LOW percentile (the deepest
                        surface the views agree on). The same idea as the black-hat / "descended pattern" detectors
                        used on 3D laser pavement profiles (Zhang, Wang, Ai 2017, J. Comput. Civ. Eng. 31(4)).
  detect_grooves        cells deeper than max(min_depth_mm, k robust sigmas of the map's own depth noise), kept when
                        their connected component is long enough to be a crack and not a pit.
  profile_along         the groove depth at each point of a centerline: the deepest cell in its cross-section.

What depth cannot do is set out in crackvision.groove_visibility: a groove narrower than about five pixels at the
camera's distance returns the rim, not the floor. `detect_grooves` therefore reports a LOWER bound on depth and
finds nothing where the crack is hairline; absence of a groove here is not evidence of a flat line unless the
line is wide enough (`resolvable_width_mm`).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Any

import numpy as np
from scipy import ndimage

from crackvision.depth_fusion import HeightMap


@dataclass
class GrooveParams:
    surface_window_mm: float = 12.0        # the local surface: median over this window (wider than any crack here)
    min_depth_mm: float = 1.0              # shallower than this is surface texture, a pit or a spall, not a crack
    sigma_k: float = 5.0                   # ... and at least this many robust sigmas of the map's depth noise
    min_length_mm: float = 6.0             # a component's larger extent; pits and noise specks are shorter
    min_views: int = 1

    @classmethod
    def from_config(cls, cfg: Any) -> "GrooveParams":
        raw = (getattr(cfg, "raw", None) or {}).get("depth_groove", {}) or {}
        d = cls()
        return cls(**{k: type(getattr(d, k))(raw.get(k, getattr(d, k))) for k in d.__dataclass_fields__})


@dataclass
class GrooveDetection:
    depth_mm: np.ndarray           # float32 (ny, nx): depth below the local surface, nan where there is no data
    mask: np.ndarray               # bool: cells of the kept components
    threshold_mm: float
    noise_mm: float                # robust sigma of depth_mm over the map
    components: list[dict]


def _nan_median_filter(a: np.ndarray, size: int) -> np.ndarray:
    """Median over a size x size window ignoring nan (nan where the window holds too little data)."""
    filled = np.where(np.isfinite(a), a, np.nanmedian(a) if np.isfinite(a).any() else 0.0)
    med = ndimage.median_filter(filled, size=size, mode="nearest")
    support = ndimage.uniform_filter(np.isfinite(a).astype(np.float32), size=size, mode="nearest")
    return np.where(support >= 0.25, med, np.nan)


def depth_below_surface(hm: HeightMap, P: GrooveParams | None = None) -> np.ndarray:
    """Per cell: the local surface height minus the cell's low percentile (mm, positive = below the surface)."""
    P = P or GrooveParams()
    size = max(3, int(round(P.surface_window_mm / hm.cell_mm)) | 1)
    surface = _nan_median_filter(hm.mean_mm, size)
    return (surface - hm.low_mm).astype(np.float32)


def detect_grooves(hm: HeightMap, P: GrooveParams | None = None) -> GrooveDetection:
    P = P or GrooveParams()
    depth = depth_below_surface(hm, P)
    ok = np.isfinite(depth) & (hm.views >= P.min_views)
    if not ok.any():
        return GrooveDetection(depth, np.zeros(depth.shape, bool), float("nan"), float("nan"), [])
    v = depth[ok]
    med = float(np.median(v))
    noise = float(1.4826 * np.median(np.abs(v - med)))
    thr = max(P.min_depth_mm, med + P.sigma_k * noise)
    cand = ok & (depth >= thr)
    lab, n = ndimage.label(cand, structure=np.ones((3, 3), int))
    keep = np.zeros(depth.shape, bool)
    comps = []
    for i, sl in enumerate(ndimage.find_objects(lab), start=1):
        if sl is None:
            continue
        m = lab[sl] == i
        extent = max(sl[0].stop - sl[0].start, sl[1].stop - sl[1].start) * hm.cell_mm
        if extent < P.min_length_mm:
            continue
        keep[sl] |= m
        d = depth[sl][m]
        comps.append({"id": len(comps) + 1, "cells": int(m.sum()), "area_mm2": round(float(m.sum() * hm.cell_mm ** 2), 2),
                      "extent_mm": round(float(extent), 2), "depth_median_mm": round(float(np.median(d)), 3),
                      "depth_p90_mm": round(float(np.percentile(d, 90)), 3),
                      "x_mm": [round(hm.x0_mm + sl[1].start * hm.cell_mm, 2), round(hm.x0_mm + sl[1].stop * hm.cell_mm, 2)],
                      "y_mm": [round(hm.y0_mm + sl[0].start * hm.cell_mm, 2), round(hm.y0_mm + sl[0].stop * hm.cell_mm, 2)]})
    return GrooveDetection(depth, keep, float(thr), noise, comps)


def profile_along(hm: HeightMap, depth_mm: np.ndarray, points_mm: np.ndarray, half_width_mm) -> np.ndarray:
    """The deepest cell within half_width_mm (scalar or per point, at least one cell) of each centerline point:
    the groove depth there, nan where no cell in the cross-section has data."""
    pts = np.asarray(points_mm, float)
    hw = np.broadcast_to(np.asarray(half_width_mm, float), (len(pts),))
    ny, nx = depth_mm.shape
    out = np.full(len(pts), np.nan, dtype=np.float32)
    for i, ((x, y), r) in enumerate(zip(pts, hw)):
        r = max(float(r), hm.cell_mm)
        k = int(np.ceil(r / hm.cell_mm))
        c0 = int(np.floor((x - hm.x0_mm) / hm.cell_mm))
        r0 = int(np.floor((y - hm.y0_mm) / hm.cell_mm))
        rs, re, cs, ce = max(r0 - k, 0), min(r0 + k + 1, ny), max(c0 - k, 0), min(c0 + k + 1, nx)
        if rs >= re or cs >= ce:
            continue
        yy, xx = np.mgrid[rs:re, cs:ce]
        near = np.hypot((xx + 0.5) * hm.cell_mm + hm.x0_mm - x, (yy + 0.5) * hm.cell_mm + hm.y0_mm - y) <= r + 0.5 * hm.cell_mm
        vals = depth_mm[rs:re, cs:ce][near]
        vals = vals[np.isfinite(vals)]
        if len(vals):
            out[i] = float(vals.max())
    return out


def resolvable_width_mm(distance_m: float, f_px: float, min_px: float = 5.0) -> float:
    """A groove narrower than this at this distance returns the rim's depth: its absence in the map says nothing."""
    return float(min_px * distance_m * 1000.0 / f_px)
