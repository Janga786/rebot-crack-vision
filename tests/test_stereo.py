"""crackvision.stereo: plane-relative masked matching on small analytic pairs (no renderer, no camera)."""

import numpy as np
import pytest
from scipy import ndimage

from crackvision import stereo as st

INTR = {"fx": 430.0, "fy": 430.0, "ppx": 100.0, "ppy": 40.0}
FB = 430.0 * 0.018


def texture(shape, seed, mean=120.0, amp=30.0, blur=1.0):
    g = ndimage.gaussian_filter(np.random.default_rng(seed).normal(0, 1, shape), blur)
    return (mean + amp * g / g.std()).astype(np.float32)


def shift_cols(img, d):
    """img sampled at column + d (linear): the right image of a fronto-parallel surface at disparity d."""
    cols = np.arange(img.shape[1], dtype=np.float64) + d
    return np.stack([np.interp(cols, np.arange(img.shape[1]), row) for row in img]).astype(np.float32)


def pair(d0=80.25, groove=3.0, rows=(30, 46), floor_mean=60.0, floor_amp=14.0, surface_level=None, seed=0):
    """A surface at disparity d0 with a strip (a groove along the baseline) whose floor is `groove` px further."""
    H, W = 80, 220
    surf = texture((H, W + 90), seed) if surface_level is None else np.full((H, W + 90), surface_level, np.float32)
    floor = texture((H, W + 90), seed + 1, floor_mean, floor_amp) if floor_amp else np.full((H, W + 90), floor_mean, np.float32)
    left = surf.copy()
    left[rows[0]:rows[1]] = floor[rows[0]:rows[1]]
    right = shift_cols(surf, d0)
    right[rows[0]:rows[1]] = shift_cols(floor, d0 - groove)[rows[0]:rows[1]]
    strip = np.zeros((H, W), bool)
    strip[rows[0] + 1:rows[1] - 1, 95:W - 15] = True          # columns left of the disparity have no right image
    plane = st.PlaneDisparity(0.0, 0.0, d0, FB, **INTR)
    return left[:, :W], right[:, :W], plane, strip


def test_surface_is_zero_and_groove_is_its_residual():
    left, right, plane, strip = pair()
    P = st.StereoParams()
    r = st.match_plane_residual(left, right, plane, P)
    surface = np.zeros_like(strip)
    surface[5:25, 95:205] = True
    assert r.valid[surface].mean() > 0.85
    assert abs(np.median(r.residual[surface & r.valid])) < 0.05
    assert r.valid[strip].mean() > 0.85
    assert np.median(r.residual[strip & r.valid]) == pytest.approx(-3.0, abs=0.1)
    # millimetres follow the plane's geometry: z = fb / d, perpendicular distance for a fronto-parallel plane
    z_s, z_f = FB / 80.25, FB / 77.25
    assert np.median(r.below_mm[strip & r.valid]) == pytest.approx((z_f - z_s) * 1000.0, rel=0.05)
    assert np.median(r.depth_m[strip & r.valid]) == pytest.approx(z_f, rel=0.01)


def test_saturated_surface_drops_out_and_the_floor_is_still_measured():
    left, right, plane, strip = pair(surface_level=255.0)
    r = st.match_plane_residual(left, right, plane, st.StereoParams())
    surface = np.zeros_like(strip)
    surface[5:25, 95:205] = True
    assert not r.valid[surface].any()
    assert (r.reason[surface] == 1).all()                      # not exposed
    assert r.valid[strip].mean() > 0.85
    assert np.median(r.residual[strip & r.valid]) == pytest.approx(-3.0, abs=0.1)


def test_black_floor_gives_no_value_instead_of_the_rim():
    left, right, plane, strip = pair(floor_mean=2.0, floor_amp=0.0)
    r = st.match_plane_residual(left, right, plane)
    inner = np.zeros_like(strip)
    inner[33:43, 95:205] = True
    assert not r.valid[inner].any()
    assert set(np.unique(r.reason[inner])) <= {1, 2}


def test_flat_floor_without_texture_is_no_texture():
    left, right, plane, strip = pair(floor_mean=60.0, floor_amp=0.0)
    r = st.match_plane_residual(left, right, plane, st.StereoParams(window_rows=1))
    inner = np.zeros_like(strip)
    inner[33:43, 95:205] = True
    assert r.valid[inner].mean() < 0.02


def test_roi_limits_the_result():
    left, right, plane, strip = pair()
    r = st.match_plane_residual(left, right, plane, roi=strip)
    assert not r.valid[~strip].any()
    assert r.valid[strip].mean() > 0.8
    assert (r.reason[:, :70] == 1).all()                       # no right image there: "not exposed", never a guess
    with pytest.raises(ValueError):
        st.match_plane_residual(left, right, plane, roi=np.zeros_like(strip))


def test_plane_from_depth_recovers_a_tilted_plane():
    H, W = 120, 200
    rr, cc = np.indices((H, W), dtype=np.float64)
    n = np.array([0.15, -0.1, 1.0])
    n /= np.linalg.norm(n)
    rho = 0.12
    x, y = (cc - INTR["ppx"]) / INTR["fx"], (rr - INTR["ppy"]) / INTR["fy"]
    z = rho / (n[0] * x + n[1] * y + n[2])
    z_noisy = z + np.random.default_rng(0).normal(0, 2e-5, z.shape)
    z_noisy[50:60, 20:180] += 0.004                             # a groove must not move the plane
    plane = st.plane_from_depth(z_noisy, INTR, FB)
    assert plane.rho_m == pytest.approx(rho, rel=2e-3)
    assert np.degrees(np.arccos(abs(plane.normal @ n))) < 0.1
    below = plane.below_mm((FB / z_noisy).astype(np.float32))
    assert abs(np.median(below[:40])) < 0.02
    assert np.median(below[50:60, 20:180]) == pytest.approx(4.0 * n[2], rel=0.05)   # axis depth x cos = perpendicular


def test_merge_takes_the_exposure_that_measured():
    left, right, plane, strip = pair()
    P = st.StereoParams()
    normal = st.match_plane_residual(left, right, plane, P, high_level=90.0, low_level=85.0)   # nothing exposed
    good = st.match_plane_residual(left, right, plane, P)
    m = st.merge_results([normal, good])
    assert m.valid.sum() == good.valid.sum()
    assert np.allclose(m.residual[m.valid], good.residual[good.valid])


def test_match_groove_and_verdicts():
    left, right, plane, strip = pair(floor_mean=45.0, floor_amp=10.0)
    r = st.match_groove([(left, right)], plane, st.StereoParams(), roi=strip)
    s = st.summarise(r, strip)
    assert s["verdict"] == "groove" and s["below_median_mm"] == pytest.approx(3.74, abs=0.3)
    flat_l, flat_r, plane2, strip2 = pair(groove=0.0, floor_mean=45.0, floor_amp=10.0)
    s2 = st.summarise(st.match_groove([(flat_l, flat_r)], plane2, roi=strip2), strip2)
    assert s2["verdict"] == "flat" and abs(s2["below_median_mm"]) < 0.5
    dark_l, dark_r, plane3, strip3 = pair(floor_mean=2.0, floor_amp=0.0)
    s3 = st.summarise(st.match_groove([(dark_l, dark_r)], plane3, roi=strip3), strip3)
    assert s3["verdict"] == "unknown"
    assert st.summarise(r, np.zeros_like(strip))["verdict"] == "unknown"


def test_dark_line_mask_and_support_level():
    g = np.full((80, 200), 190.0, np.float32)
    g[38:43] = 30.0
    m = st.dark_line_mask(g, grow_px=0)
    assert m[39:42].all() and not m[:30].any() and not m[50:].any()
    line = np.zeros(g.shape, bool)
    line[38:43] = True
    assert st.groove_support_level(g, line) == pytest.approx(110.0, abs=1.0)
    assert st.groove_support_level(np.full_like(g, 150.0), line) is None


def test_mean_image_and_shape_check():
    a, b = np.full((4, 4), 10, np.uint8), np.full((4, 4, 3), 20, np.uint8)
    assert st.mean_image([a, b]) == pytest.approx(15.0)
    left, right, plane, _ = pair()
    with pytest.raises(ValueError):
        st.match_plane_residual(left, right[:, :-1], plane)
