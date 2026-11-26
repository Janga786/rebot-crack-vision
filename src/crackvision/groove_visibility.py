"""crackvision.groove_visibility — where a stereo camera can measure the floor of a groove at all.

A crack with real depth is a narrow, deep slot. A stereo camera reports the floor's depth only where BOTH imagers
see the floor, and where that strip is wide enough in the image for the matcher to lock onto it instead of the
rim. Both conditions are plain geometry:

  * An imager that looks into the groove at slope a across it (a = sideways offset / height, 0 = straight down the
    wall direction) loses a strip of floor d * |a| wide next to the wall on its own side. Two imagers lose the
    union. Offsets ALONG the groove cost nothing.
  * So the floor strip both see is the width minus what each side loses. With the baseline ACROSS the groove
    the two imagers' slopes differ by baseline / height (0.18 at 10 cm for the D405's 18 mm) whatever the camera
    does; with the baseline ALONG the groove they are equal, and zero when the camera is straight above.
  * The strip then has to cover min_floor_px pixels. The D400 ASIC matches 9x9 census windows (librealsense
    presets.cpp); Intel's R200 paper reports that a 7x7 census "merges gaps of less than 5 pixels" (Keselman et al.
    2017, arXiv:1705.05548). min_floor_px = 5 is that figure and is the one ASSUMPTION here; the real print decides.

This is why a groove reads too shallow from an oblique or distant view, and it gives the view to take when the depth
matters: straight above the crack, the image's x axis (the baseline) along it, and close.

Rectangular-slot model: a V-shaped or rough crack is seen less deep than its deepest point, so every "visible"
answer here is an upper bound on what the camera returns.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from crackvision.depth_fusion import D405_BASELINE_M

MIN_FLOOR_PX = 5.0


@dataclass
class FloorView:
    visible_mm: np.ndarray         # width of the floor strip both imagers see
    fraction: np.ndarray           # visible_mm / width
    slope_left: np.ndarray         # sideways offset / height of the left imager, across the groove
    slope_right: np.ndarray
    floor_px: np.ndarray           # the strip's width in the image, pixels
    measurable: np.ndarray         # bool: floor_px >= min_floor_px


def floor_view(width_mm, depth_mm, point_mm, groove_dir, normal, cam_centre_mm, cam_x_axis, f_px: float,
               baseline_mm: float = D405_BASELINE_M * 1000.0, min_floor_px: float = MIN_FLOOR_PX) -> FloorView:
    """Visibility of the floor of a rectangular groove (width, depth at each of N points) from one stereo pose.

    point_mm (N, 3): groove centre at the surface; groove_dir (N, 3) or (3,): the groove's direction in the surface;
    normal (3,): out of the surface; cam_centre_mm (3,): the left imager (the depth origin); cam_x_axis (3,): the
    camera's +x in the same frame (the right imager sits at +baseline along it). All in one frame, millimetres."""
    w = np.atleast_1d(np.asarray(width_mm, float))
    d = np.atleast_1d(np.asarray(depth_mm, float))
    P = np.atleast_2d(np.asarray(point_mm, float))
    n = np.asarray(normal, float) / np.linalg.norm(normal)
    g = np.atleast_2d(np.asarray(groove_dir, float))
    g = g - (g @ n)[:, None] * n
    g = g / np.linalg.norm(g, axis=1, keepdims=True)
    c = np.cross(n, g)                                           # across the groove, in the surface
    left = np.asarray(cam_centre_mm, float)
    right = left + baseline_mm * np.asarray(cam_x_axis, float) / np.linalg.norm(cam_x_axis)

    def offsets(centre: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        v = centre - P
        return np.einsum("ij,ij->i", v, np.broadcast_to(c, v.shape)), np.maximum(v @ n, 1e-9)

    sL, hL = offsets(left)
    sR, hR = offsets(right)
    aL, aR = sL / hL, sR / hR
    # exact for a rectangular slot: an imager further to one side than that wall hides (offset beyond the wall) * d / h
    hid_plus = np.maximum(np.maximum((sL - w / 2) / hL, (sR - w / 2) / hR), 0.0) * d
    hid_minus = np.maximum(np.maximum((-sL - w / 2) / hL, (-sR - w / 2) / hR), 0.0) * d
    vis = np.clip(w - hid_plus - hid_minus, 0.0, None)
    # the strip in the image: at the floor's range, foreshortened by the view angle across the groove
    rng = (hL + d) * np.sqrt(1.0 + aL ** 2)
    px = vis / np.sqrt(1.0 + aL ** 2) * f_px / np.maximum(rng, 1e-9)
    with np.errstate(divide="ignore", invalid="ignore"):
        frac = np.where(w > 0, vis / w, 0.0)
    return FloorView(visible_mm=vis, fraction=frac, slope_left=aL, slope_right=aR, floor_px=px,
                     measurable=(px >= min_floor_px) & (hL > 0))


def min_measurable_width_mm(depth_mm: float, distance_m: float, f_px: float, baseline_across: bool,
                            offset_across_mm: float = 0.0, baseline_mm: float = D405_BASELINE_M * 1000.0,
                            min_floor_px: float = MIN_FLOOR_PX) -> float:
    """The narrowest rectangular groove of this depth whose floor the camera can measure from `distance_m` straight
    above a point `offset_across_mm` to the side of the groove (0 = the left imager exactly above it)."""
    h = distance_m * 1000.0
    sL = offset_across_mm
    sR = sL + (baseline_mm if baseline_across else 0.0)
    aL = sL / h

    def floor_px(w: float) -> float:
        hid = (max(sL - w / 2, sR - w / 2, 0.0) + max(-sL - w / 2, -sR - w / 2, 0.0)) * depth_mm / h
        return max(w - hid, 0.0) / np.sqrt(1.0 + aL ** 2) * f_px / ((h + depth_mm) * np.sqrt(1.0 + aL ** 2))

    lo, hi = 0.0, 1000.0
    for _ in range(60):                                          # floor_px grows with the width
        mid = 0.5 * (lo + hi)
        lo, hi = (lo, mid) if floor_px(mid) >= min_floor_px else (mid, hi)
    return float(hi)


def best_view(point_mm, groove_dir, normal, distance_m: float) -> tuple[np.ndarray, np.ndarray]:
    """(R, t) of the view that sees deepest into the groove at one point: straight above it at distance_m, the
    image's x axis (the stereo baseline) along the groove. p_cam = R @ p + t, metres; inputs in millimetres."""
    n = np.asarray(normal, float) / np.linalg.norm(normal)
    g = np.asarray(groove_dir, float)
    g = g - (g @ n) * n
    g = g / np.linalg.norm(g)
    z_axis = -n
    x_axis = g
    y_axis = np.cross(z_axis, x_axis)
    R = np.stack([x_axis, y_axis, z_axis])
    centre = np.asarray(point_mm, float) * 1e-3 + n * distance_m
    return R, -R @ centre


def centerline_report(points_mm: np.ndarray, width_mm: np.ndarray, depth_mm: np.ndarray, R: np.ndarray, t: np.ndarray,
                      f_px: float, min_floor_px: float = MIN_FLOOR_PX) -> dict:
    """For a centerline on the plane z = 0 (points (N, 2) mm with width and depth at each) seen from pose (R, t):
    how much of its length has a floor the camera can measure, and the floor strip's size."""
    pts = np.column_stack([points_mm, np.zeros(len(points_mm))])
    tang = np.gradient(pts, axis=0)
    tang[:, 2] = 0.0
    tang /= np.maximum(np.linalg.norm(tang, axis=1, keepdims=True), 1e-12)
    centre = -(np.asarray(R).T @ np.asarray(t)) * 1000.0
    v = floor_view(width_mm, depth_mm, pts, tang, np.array([0.0, 0.0, 1.0]), centre, np.asarray(R)[0], f_px,
                   min_floor_px=min_floor_px)
    seg = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    wgt = np.concatenate([[seg[0] / 2], (seg[:-1] + seg[1:]) / 2, [seg[-1] / 2]]) if len(seg) > 1 else np.ones(len(pts))
    total = float(wgt.sum())
    return {"length_mm": round(total, 2),
            "measurable_length_fraction": round(float((wgt * v.measurable).sum() / total), 4),
            "floor_seen_by_both_fraction_mean": round(float((wgt * v.fraction).sum() / total), 4),
            "floor_px_median": round(float(np.median(v.floor_px)), 3),
            "measurable": v.measurable, "floor_px": v.floor_px, "fraction": v.fraction}
