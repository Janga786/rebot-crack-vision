"""tests/test_crack_path3d.py — band-plane lifting of crack centerlines (crackvision.crack_path3d).

A tilted plane seen by an ideal pinhole, with a groove cut into it along a wavy line: the exact surface point,
normal, width and groove depth are known at every centerline pixel. Synthetic; no model, no camera.
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from crackvision import crack_path3d as cp
from crackvision import geometry, lift3d, tool_waypoints

INTR = geometry.Intrinsics(width=320, height=240, fx=300.0, fy=300.0, ppx=160.0, ppy=120.0, model="none",
                           coeffs=(0.0,) * 5)
SCALE = 1e-4
NORMAL = np.array([0.20, -0.10, -1.0]) / np.linalg.norm([0.20, -0.10, -1.0])     # toward the camera
POINT = np.array([0.0, 0.0, 0.20])                                              # the plane passes 20 cm ahead


def scene(half_width_px: float, groove_mm: float = 4.0, noise_mm: float = 0.0, hole: bool = False, seed: int = 0):
    """(depth_u16, mask, centerline pixels (N, 2) int, exact surface points (N, 3)) of a grooved tilted plane."""
    rr, cc = np.indices((INTR.height, INTR.width))
    rays = geometry.deproject_pixels(INTR, rr, cc, 1.0)
    s = (POINT @ NORMAL) / (rays @ NORMAL)                  # depth of the plane along each ray (z = s since ray z = 1)
    cols = np.arange(40, 280)
    rows = np.rint(120 + 25 * np.sin((cols - 40) / 38.0)).astype(int)
    line = np.stack([rows, cols], axis=1)
    from scipy import ndimage
    centre = np.zeros(s.shape, bool)
    centre[rows, cols] = True
    mask = ndimage.distance_transform_edt(~centre) <= half_width_px
    depth = s.copy()
    depth[mask] += groove_mm * 1e-3                         # the groove floor, behind the surface
    if noise_mm:
        depth += np.random.default_rng(seed).normal(0, noise_mm * 1e-3, depth.shape)
    d16 = np.round(depth / SCALE).astype(np.uint16)
    if hole:
        d16[mask] = 0                                       # the camera returns nothing in the groove
    truth = rays[rows, cols] * s[rows, cols][:, None]
    return d16, mask, line, truth


def test_points_lie_on_the_surface_not_in_the_groove():
    d16, mask, line, truth = scene(half_width_px=3.0, groove_mm=4.0, noise_mm=0.2)
    bl = cp.lift_band(line, d16, mask, INTR, SCALE)
    assert bl.valid.mean() > 0.98
    off = (bl.p_cam[bl.valid] - POINT) @ NORMAL             # signed distance from the true plane
    assert np.abs(off).max() < 0.25e-3 and abs(off.mean()) < 0.05e-3
    # the centerline is smoothed along itself: a few tenths of a pixel sideways, never into the groove's depth
    assert np.linalg.norm(bl.p_cam[bl.valid] - truth[bl.valid], axis=1).max() < 1.2e-3
    ang = np.degrees(np.arccos(np.clip(bl.n_cam[bl.valid] @ NORMAL, -1, 1)))
    assert ang.max() < 1.0
    assert (np.einsum("ij,ij->i", bl.n_cam[bl.valid], bl.p_cam[bl.valid]) < 0).all()     # normals face the camera


def test_width_and_groove_depth_are_reported_separately():
    d16, mask, line, _ = scene(half_width_px=4.0, groove_mm=5.0)
    bl = cp.lift_band(line, d16, mask, INTR, SCALE)
    v = bl.valid
    mm_per_px = 200.0 / 300.0                               # at 20 cm with f = 300 px (the tilt adds a few percent)
    assert np.median(bl.width_mm[v]) == pytest.approx(2 * 4.0 * mm_per_px, rel=0.12)
    assert np.nanmedian(bl.groove_depth_mm[v]) == pytest.approx(5.0, abs=0.4)
    # no depth in the groove: the path is unaffected, the groove depth says "unknown"
    d16h, maskh, lineh, _ = scene(half_width_px=4.0, groove_mm=5.0, hole=True)
    blh = cp.lift_band(lineh, d16h, maskh, INTR, SCALE)
    assert blh.valid.mean() > 0.98 and np.isnan(blh.groove_depth_mm).all()
    assert np.abs((blh.p_cam[blh.valid] - POINT) @ NORMAL).max() < 0.1e-3


def test_a_wide_crack_defeats_the_fixed_ring_but_not_the_band():
    d16, mask, line, _ = scene(half_width_px=10.0, groove_mm=6.0)       # 20 px wide: lift3d's ring is 3-8 px
    old = lift3d.lift_polyline([tuple(p) for p in line], d16, mask, INTR, SCALE, np.eye(4),
                               lift3d.CalibSigmas(cam_pos_m=0.0, cam_rot_rad=0.0))
    assert old.valid.mean() < 0.05
    bl = cp.lift_band(line, d16, mask, INTR, SCALE)
    assert bl.valid.mean() > 0.98
    assert np.abs((bl.p_cam[bl.valid] - POINT) @ NORMAL).max() < 0.1e-3


def test_no_surface_beside_the_crack_means_no_point():
    d16, mask, line, _ = scene(half_width_px=3.0)
    d16[:] = 0
    bl = cp.lift_band(line, d16, mask, INTR, SCALE)
    assert not bl.valid.any() and set(bl.reason) == {cp.NO_SURFACE_BAND}
    assert np.isnan(bl.p_cam).all()                          # never a point at the camera origin


def test_drop_in_for_lift3d_and_waypoints():
    d16, mask, line, truth = scene(half_width_px=3.0, noise_mm=0.1)
    T = np.eye(4)
    T[:3, :3] = np.array([[0.0, -1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, 1.0]])
    T[:3, 3] = [0.3, 0.1, 0.5]
    calib = lift3d.CalibSigmas(cam_pos_m=0.002, cam_rot_rad=math.radians(0.5))
    lifted = cp.lift_polyline_band([tuple(p) for p in line], d16, mask, INTR, SCALE, T, calib)
    assert isinstance(lifted, lift3d.LiftedPolyline) and lifted.valid.mean() > 0.98
    assert np.array_equal(lifted.rows, line[:, 0]) and np.array_equal(lifted.cols, line[:, 1])
    v = lifted.valid
    assert np.allclose(lifted.p_base[v], lifted.p_optical[v] @ T[:3, :3].T + T[:3, 3], atol=1e-9)
    assert len(lifted.segments) == 1 and lifted.segments[0] == (0, len(line) - 1)
    assert np.isfinite(lifted.cov_base[v]).all() and (np.linalg.eigvalsh(lifted.cov_base[v][0]) > 0).all()
    wps = tool_waypoints.segment_waypoints(lifted, lifted.segments[0], np.array([0.0, 0.0, 1.0]), 0.005,
                                           tool_waypoints.WaypointParams())
    assert {w.phase for w in wps} >= {"trace"} and len(wps) > 10


def test_lift_method_flag():
    assert cp.lift_method_from_config({}) == "annulus"                      # default: lift3d, unchanged
    assert cp.lift_method_from_config({"path3d": {"lift_method": "band_plane"}}) == "band_plane"
    with pytest.raises(ValueError):
        cp.lift_method_from_config({"path3d": {"lift_method": "magic"}})
    P = cp.BandParams.from_config({"crack_path3d": {"band_mm": 4.0, "valid_range_m": [0.05, 0.4], "junk": 1}})
    assert P.band_mm == 4.0 and P.valid_range_m == (0.05, 0.4) and P.margin_mm == 1.0


def test_ransac_plane_ignores_outliers():
    rng = np.random.default_rng(1)
    xy = rng.uniform(-0.05, 0.05, (600, 2))
    z = 0.2 + 0.1 * xy[:, 0] - 0.05 * xy[:, 1] + rng.normal(0, 0.0002, 600)
    pts = np.column_stack([xy, z])
    pts[:150, 2] += rng.uniform(0.003, 0.01, 150)            # a quarter of the points sit in a groove
    n, a, inl = cp.ransac_plane(pts, 0.0008, rng)
    true = np.array([0.1, -0.05, -1.0]) / np.linalg.norm([0.1, -0.05, -1.0])
    assert math.degrees(math.acos(min(1.0, float(n @ true)))) < 0.5
    assert inl[:150].mean() < 0.05 and inl[150:].mean() > 0.95
    assert cp.ransac_plane(pts[:10], 0.0008, rng) is None


def test_polylines_main_branch_and_spur_pruning():
    m = np.zeros((120, 200), bool)
    m[58:63, 20:180] = True                                  # the main crack, 160 px
    for k in range(50):                                      # a branch going up from x = 100
        m[58 - k - 2:58 - k + 1, 100 + k // 2:100 + k // 2 + 4] = True
    m[63:71, 60:64] = True                                   # a stub 8 px long
    cfg = {}
    polys = cp.extract_polylines(m, cfg)
    kinds = [p["kind"] for p in polys]
    assert kinds.count("main") == 1 and kinds.count("branch") >= 1
    main = next(p for p in polys if p["kind"] == "main")
    assert len(main["pixels_rc"]) > 140
    # with a millimetre spur threshold (3 mm at 0.25 mm per pixel = 12 px) the stub goes, the branch stays
    pruned = cp.extract_polylines(m, cfg, mm_per_px=0.25, P=cp.BandParams(min_spur_mm=3.0))
    assert sum(len(p["pixels_rc"]) for p in pruned) < sum(len(p["pixels_rc"]) for p in polys)
    assert any(p["kind"] == "branch" and len(p["pixels_rc"]) > 30 for p in pruned)
