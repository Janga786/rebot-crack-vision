"""crackvision.live_viz: the geometry the live view draws (pure functions; the viewer itself is not started)."""

from __future__ import annotations

import numpy as np
import pytest

pytest.importorskip("rerun")
from crackvision import handeye as he  # noqa: E402
from crackvision import live_viz as lv  # noqa: E402

INTR = {"width": 848, "height": 480, "fx": 436.2, "fy": 435.8, "ppx": 418.7, "ppy": 248.6,
        "model": "distortion.inverse_brown_conrady", "coeffs": [-0.0539, 0.0561, 0.0005, 0.0003, -0.0178]}


def _looking_down(at=(0.3, 0.0, 0.0), height=0.2):
    """A camera `height` above `at`, optical z pointing down (-z of base)."""
    R = np.array([[0.0, -1.0, 0.0], [-1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
    return he.make_T(R, np.array(at) + np.array([0, 0, height]))


def test_a_point_straight_below_the_camera_projects_to_the_principal_point():
    px = lv.project(INTR, _looking_down(), np.array([[0.3, 0.0, 0.0]]))
    assert px.shape == (1, 2)
    assert np.allclose(px[0], [INTR["ppx"], INTR["ppy"]], atol=1e-6)


def test_points_behind_the_camera_are_dropped():
    px = lv.project(INTR, _looking_down(), np.array([[0.3, 0.0, 0.5], [0.3, 0.0, 0.0]]))
    assert len(px) == 1


def test_projection_matches_the_repo_lens_model():
    T = _looking_down()
    p = np.array([[0.33, 0.02, 0.015]])
    pc = he.apply_T(he.inv_T(T), p)
    assert np.allclose(lv.project(INTR, T, p), he.project_points(INTR, pc))


def test_tip_vs_path_height_and_offset():
    path = np.array([[0.30, -0.05, 0.02], [0.30, 0.05, 0.02]])           # a straight crack along y on a 2 cm plate
    m = lv.tip_vs_path(np.array([0.303, 0.01, 0.06]), path)
    assert m["height_m"] == pytest.approx(0.04)
    assert m["off_line_m"] == pytest.approx(0.003)
    assert np.allclose(m["nearest"], [0.30, 0.01, 0.02])


def test_tip_vs_path_past_the_end_measures_to_the_end():
    path = np.array([[0.30, -0.05, 0.02], [0.30, 0.05, 0.02]])
    m = lv.tip_vs_path(np.array([0.30, 0.08, 0.05]), path)
    assert m["off_line_m"] == pytest.approx(0.03)


def test_tip_vs_path_needs_a_path():
    assert lv.tip_vs_path(np.zeros(3), np.zeros((1, 3))) is None


def test_depth_range_follows_the_scene():
    ds = 1e-4
    depth = np.full((480, 848), int(0.22 / ds), np.uint16)
    depth[200:220, :] = int(0.225 / ds)                                  # a groove 5 mm deeper
    depth[:10, :] = 0                                                    # no depth
    lo, hi = lv.depth_range(depth, ds)
    assert 0.20 < lo < 0.22 < 0.225 < hi < 0.25


def test_depth_range_without_depth_is_the_default():
    assert lv.depth_range(np.zeros((10, 10), np.uint16), 1e-4) == [0.05, 0.6]


def test_the_run_never_waits_for_a_stalled_view(tmp_path):
    """2026-11-15: a locked screen stopped the viewer reading. The run's calls must only queue, and close() must
    return in bounded time even if the logging is stuck."""
    import threading
    import time
    v = lv.LiveViz(None, np.eye(4), save=tmp_path / "t.rrd", spawn=False, loop=True)
    stuck = threading.Event()

    def slow_log(*a, **k):
        stuck.wait(5.0)                     # the view's logging hangs (a viewer that does not read)
    v._log = slow_log
    t0 = time.monotonic()
    for i in range(200):
        v.text(f"event {i}")
        v.on_event("sweep stop 1/3: crack seen", {"length_mm": 140})
        v.segment(i, "sweep", np.zeros((5, 3)))
    assert time.monotonic() - t0 < 0.5                       # the run's thread was never held up
    t1 = time.monotonic()
    v.close(timeout_s=0.5)
    assert time.monotonic() - t1 < 3.0
    stuck.set()


def test_replay_mode_logs_on_the_calling_thread(tmp_path):
    v = lv.LiveViz(None, np.eye(4), save=tmp_path / "r.rrd", spawn=False, loop=False)
    seen = []
    v._log = lambda path, *e, **k: seen.append(path)
    v.text("hello")
    assert "log" in seen
    v.close()


def _plate_with_groove(groove_mm=3.0, z0=0.18, width_px=10, noise_m=0.0002, seed=0):
    """A flat plate 18 cm away with a horizontal groove; uint16 depth at 1e-4 m per unit."""
    rng = np.random.default_rng(seed)
    z = np.full((240, 320), z0) + rng.normal(0, noise_m, (240, 320))
    rows = slice(118, 118 + width_px)
    z[rows, 60:260] += groove_mm / 1000
    mask = np.zeros(z.shape, bool)
    mask[rows, 60:260] = True
    return np.round(z / 1e-4).astype(np.uint16), mask


INTR_SMALL = {"width": 320, "height": 240, "fx": 220.0, "fy": 220.0, "ppx": 160.0, "ppy": 120.0}


def test_groove_layers_finds_a_real_groove_and_says_so():
    depth, mask = _plate_with_groove(3.0)
    g = lv.groove_layers(depth, 1e-4, INTR_SMALL, mask)
    assert g["evidence"]["verdict"] == "groove"
    assert g["evidence"]["below_median_mm"] > 2.0
    assert g["candidates"][mask].mean() > 0.5               # the depth-only groove lies on the crack
    assert not g["candidates"][:100].any()                   # and not on the flat plate
    assert g["image"].shape == (240, 320, 3)


def test_groove_layers_a_flat_line_is_not_a_groove():
    depth, mask = _plate_with_groove(0.0)
    g = lv.groove_layers(depth, 1e-4, INTR_SMALL, mask)
    assert g["evidence"]["verdict"] != "groove"
    assert not g["candidates"].any()


def test_groove_layers_fuses_a_burst():
    frames = [_plate_with_groove(1.2, noise_m=0.0006, seed=s)[0] for s in range(8)]
    _, mask = _plate_with_groove(1.2)
    one = lv.groove_layers(frames[0], 1e-4, INTR_SMALL, mask)
    many = lv.groove_layers(np.stack(frames), 1e-4, INTR_SMALL, mask)
    assert many["frames"] == 8 and one["frames"] == 1
    assert np.nanstd(many["below_mm"][:100]) < np.nanstd(one["below_mm"][:100])     # fusion lowers the noise


def test_outline_of_a_mask_is_closed():
    m = np.zeros((50, 50), bool)
    m[10:20, 10:40] = True
    (c,) = lv.outline(m)
    assert np.allclose(c[0], c[-1])
