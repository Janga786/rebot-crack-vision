"""crackvision.groove_visibility against a brute-force line-of-sight check in the groove's cross-section."""

import numpy as np
import pytest

from crackvision import groove_visibility as gv

F_PX = 436.23
N = np.array([0.0, 0.0, 1.0])


def brute_force_visible_mm(w, d, imagers_sh, samples=20001):
    """Floor points u in [-w/2, w/2] at depth d; an imager at cross offset s and height h sees u when the sight
    line crosses the surface inside the mouth."""
    u = np.linspace(-w / 2, w / 2, samples)
    ok = np.ones(samples, bool)
    for s, h in imagers_sh:
        cross = u + (s - u) * d / (h + d)
        ok &= np.abs(cross) < w / 2
    return float(ok.mean() * w)


@pytest.mark.parametrize("w,d,h,off,across", [
    (2.0, 5.0, 100.0, 0.0, True), (2.0, 5.0, 100.0, 0.0, False), (1.0, 8.0, 150.0, 12.0, True),
    (3.0, 10.0, 80.0, -25.0, False), (0.6, 2.5, 100.0, 3.0, True), (4.0, 11.0, 300.0, 40.0, True),
])
def test_floor_strip_matches_brute_force(w, d, h, off, across):
    b = gv.D405_BASELINE_M * 1000.0
    groove_dir = np.array([1.0, 0.0, 0.0])                      # groove along x, "across" is y
    cam = np.array([0.0, off, h])
    cam_x = np.array([0.0, 1.0, 0.0]) if across else np.array([1.0, 0.0, 0.0])
    v = gv.floor_view(w, d, np.zeros((1, 3)), groove_dir, N, cam, cam_x, F_PX)
    imagers = [(off, h), (off + (b if across else 0.0), h)]
    assert float(v.visible_mm[0]) == pytest.approx(brute_force_visible_mm(w, d, imagers), abs=2e-3)


def test_baseline_along_the_groove_sees_the_whole_floor_from_straight_above():
    along = gv.floor_view(1.0, 8.0, np.zeros((1, 3)), [1, 0, 0], N, [0, 0, 100.0], [1, 0, 0], F_PX)
    across = gv.floor_view(1.0, 8.0, np.zeros((1, 3)), [1, 0, 0], N, [0, 0, 100.0], [0, 1, 0], F_PX)
    assert float(along.fraction[0]) == pytest.approx(1.0)
    assert float(across.fraction[0]) < 0.0 + 1e-9 or float(across.visible_mm[0]) < float(along.visible_mm[0])
    assert float(across.visible_mm[0]) == pytest.approx(max(1.0 - 8.0 * (18.302 - 0.5) / 100.0, 0.0), abs=1e-3)


def test_minimum_measurable_width_grows_with_distance_and_with_a_baseline_across():
    near = gv.min_measurable_width_mm(5.0, 0.08, F_PX, baseline_across=False)
    far = gv.min_measurable_width_mm(5.0, 0.30, F_PX, baseline_across=False)
    across = gv.min_measurable_width_mm(5.0, 0.08, F_PX, baseline_across=True)
    assert near == pytest.approx(5.0 * (80.0 + 5.0) / F_PX, rel=1e-3)        # five pixels at the floor's range
    assert far > 3.0 * near and across > near
    v = gv.floor_view(near * 1.01, 5.0, np.zeros((1, 3)), [1, 0, 0], N, [0, 0, 80.0], [1, 0, 0], F_PX)
    assert bool(v.measurable[0])
    v = gv.floor_view(near * 0.97, 5.0, np.zeros((1, 3)), [1, 0, 0], N, [0, 0, 80.0], [1, 0, 0], F_PX)
    assert not bool(v.measurable[0])


def test_best_view_is_above_the_point_with_the_baseline_along_the_groove():
    R, t = gv.best_view([40.0, 50.0, 0.0], [1.0, 1.0, 0.0], N, 0.09)
    centre = -R.T @ t
    assert centre == pytest.approx([0.040, 0.050, 0.090])
    assert R[2] == pytest.approx([0, 0, -1]) and R[0] == pytest.approx(np.array([1, 1, 0]) / np.sqrt(2))
    assert np.linalg.det(R) == pytest.approx(1.0)
    v = gv.floor_view(1.2, 9.0, [[40.0, 50.0, 0.0]], [1.0, 1.0, 0.0], N, centre * 1000, R[0], F_PX)
    assert float(v.fraction[0]) == pytest.approx(1.0)


def test_centerline_report_weights_by_length():
    pts = np.column_stack([np.linspace(0, 100, 101), np.full(101, 50.0)])
    width = np.where(pts[:, 0] < 50, 3.0, 0.5)
    depth = np.full(101, 6.0)
    R, t = gv.best_view([50.0, 50.0, 0.0], [1.0, 0.0, 0.0], N, 0.10)
    rep = gv.centerline_report(pts, width, depth, R, t, F_PX)
    assert rep["length_mm"] == pytest.approx(100.0)
    assert 0.45 < rep["measurable_length_fraction"] < 0.55       # the 3 mm half, not the 0.5 mm half
