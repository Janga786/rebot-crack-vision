"""crackvision.depth_fusion: burst averaging in disparity and the multi-view height map."""

import numpy as np
import pytest

from crackvision import depth_fusion as df
from crackvision import geometry

FB = 7.984
SCALE = 1e-4


def _noisy_stack(z_true: np.ndarray, n: int, sigma_px: float, seed: int = 0) -> np.ndarray:
    rng = np.random.default_rng(seed)
    d = FB / z_true + rng.normal(0.0, sigma_px, (n, *z_true.shape))
    d = np.round(d * 32) / 32
    return np.round(FB / d / SCALE).astype(np.uint16)


def test_fb_scales_with_the_focal_length_and_gives_the_d405_baseline():
    assert df.fb_px_m(436.2304382324219) == pytest.approx(7.984)
    assert df.D405_BASELINE_M == pytest.approx(0.0183, abs=2e-4)
    assert df.fb_px_m(654.3456) == pytest.approx(7.984 * 1.5, rel=1e-3)


def test_burst_noise_falls_about_as_one_over_root_n():
    z = np.full((60, 80), 0.25)
    one = df.fuse_burst(_noisy_stack(z, 1, 0.0436), SCALE, FB)
    many = df.fuse_burst(_noisy_stack(z, 16, 0.0436), SCALE, FB)
    e1 = float(np.std(one.depth_m[one.valid] - 0.25))
    e16 = float(np.std(many.depth_m[many.valid] - 0.25))
    assert many.valid.all() and one.valid.all()
    assert e16 < 0.35 * e1                       # ideal 0.25; quantisation leaves a little
    assert abs(float(np.mean(many.depth_m)) - 0.25) < 3e-5


def test_burst_resolves_a_step_smaller_than_one_disparity_level():
    """At 0.30 m one disparity level is 0.35 mm. A 0.15 mm step is invisible in most single frames and plain in
    the mean of 30, because the frame noise dithers the quantiser."""
    z = np.full((40, 80), 0.3000)
    z[:, 40:] += 0.00015
    f = df.fuse_burst(_noisy_stack(z, 30, 0.0436, seed=3), SCALE, FB)
    step = float(f.depth_m[:, 40:].mean() - f.depth_m[:, :40].mean())
    assert step == pytest.approx(0.00015, abs=0.00004)


def test_a_flying_pixel_is_rejected_and_a_mostly_invalid_pixel_has_no_depth():
    z = np.full((10, 10), 0.20)
    stack = _noisy_stack(z, 9, 0.02, seed=1)
    stack[4, 5, 5] = int(0.26 / SCALE)           # one frame sees the background at this pixel
    stack[:6, 2, 2] = 0                          # valid in 3 of 9 frames only
    f = df.fuse_burst(stack, SCALE, FB)
    assert abs(float(f.depth_m[5, 5]) - 0.20) < 2e-4 and int(f.count[5, 5]) == 8
    assert not f.valid[2, 2] and f.depth_m[2, 2] == 0
    assert f.as_u16(SCALE)[2, 2] == 0 and abs(int(f.as_u16(SCALE)[0, 0]) - 2000) <= 2


def test_close_range_samples_on_two_depth_units_are_all_kept():
    """At 0.10 m the 0.1 mm depth unit is about 0.07 px of disparity: the samples take two or three values and
    their MAD can be zero. None of them is an outlier."""
    z = np.full((20, 20), 0.1000)
    stack = _noisy_stack(z, 12, 0.0436, seed=5)
    f = df.fuse_burst(stack, SCALE, FB)
    assert (f.count == 12).all()


def test_sigma_reports_the_fixed_pattern_floor():
    z = np.full((8, 8), 0.30)
    f = df.fuse_burst(_noisy_stack(z, 30, 0.0436), SCALE, FB, df.BurstParams(fixed_pattern_px=0.02))
    floor = 0.30 ** 2 / FB * 0.02
    assert float(f.sigma_m.min()) >= floor * 0.999
    assert float(np.median(f.sigma_m)) < 1.25 * floor
    assert df.model_sigma_m(0.3, FB, frames=4) == pytest.approx(0.3 ** 2 / FB * 0.0436 / 2)


def _intr() -> geometry.Intrinsics:
    d = {"width": 160, "height": 120, "fx": 200.0, "fy": 200.0, "ppx": 79.5, "ppy": 59.5,
         "model": "distortion.none", "coeffs": [0, 0, 0, 0, 0]}
    return geometry.Intrinsics.from_stream_dict({"width": 160, "height": 120, "intrinsics": d})


def _render_plane_with_groove(intr, R, t, groove_x=(9.0, 11.0), depth_mm=3.0):
    """Exact depth of the plane z = 0 with a rectangular groove along y, seen straight on or tilted (ray-plane
    intersection, then the groove floor where the ray's plane point falls inside the groove: thin-groove
    approximation that is exact for a camera looking along -z)."""
    rr, cc = np.indices((intr.height, intr.width), dtype=np.float64)
    rays = geometry.deproject_pixels(intr, rr, cc, 1.0).reshape(-1, 3)
    centre = -R.T @ t
    u = rays @ R                                  # plate-frame directions
    lam = (0.0 - centre[2]) / u[:, 2]
    p = centre + u * lam[:, None]
    inside = (p[:, 0] * 1000 > groove_x[0]) & (p[:, 0] * 1000 < groove_x[1])
    lam2 = (-depth_mm * 1e-3 - centre[2]) / u[:, 2]
    lam = np.where(inside, lam2, lam)
    return (lam * rays[:, 2]).reshape(intr.height, intr.width)


def test_height_map_recovers_a_plane_and_a_groove_from_two_views():
    intr = _intr()
    frames = []
    for cx in (0.008, 0.012):
        R = np.diag([1.0, -1.0, -1.0])            # camera above the plane looking down (-z), image y = -plate y
        centre = np.array([cx, 0.006, 0.10])
        t = -R @ centre
        z = _render_plane_with_groove(intr, R, t)
        frames.append({"depth_m": z.astype(np.float32), "valid": np.ones(z.shape, bool), "intr": intr, "R": R, "t": t,
                       "sigma_m": np.full(z.shape, 5e-5, np.float32)})
    hm = df.fuse_height_map(frames, (0.0, 0.0, 20.0, 12.0), df.HeightMapParams(cell_mm=0.5, min_points=2))
    xs, ys = hm.xy_centres()
    surface = hm.mean_mm[:, (xs < 8.0) | (xs > 12.0)]
    groove = hm.low_mm[:, (xs > 9.5) & (xs < 10.5)]
    assert np.nanmax(np.abs(surface)) < 0.01
    assert np.nanmedian(groove) == pytest.approx(-3.0, abs=0.05)
    assert int(hm.views.max()) == 2 and int(hm.count.min()) >= 0
    assert hm.sample([10.0], [6.0], "low")[0] == pytest.approx(-3.0, abs=0.05)
    assert np.isnan(hm.sample([50.0], [6.0])[0])


def test_height_map_ignores_grazing_rays_and_empty_input():
    intr = _intr()
    R = np.diag([1.0, -1.0, -1.0])
    t = -R @ np.array([0.01, 0.006, 0.10])
    z = _render_plane_with_groove(intr, R, t)
    fr = {"depth_m": z.astype(np.float32), "valid": np.zeros(z.shape, bool), "intr": intr, "R": R, "t": t}
    hm = df.fuse_height_map([fr], (0.0, 0.0, 20.0, 12.0))
    assert np.isnan(hm.mean_mm).all() and int(hm.count.sum()) == 0
    with pytest.raises(ValueError):
        df.fuse_height_map([fr], (0.0, 0.0, 0.0, 12.0))


def test_snap_to_plane_removes_height_and_tilt_error_of_a_pose():
    intr = _intr()
    R = np.diag([1.0, -1.0, -1.0])
    t = -R @ np.array([0.01, 0.006, 0.10])
    z = _render_plane_with_groove(intr, R, t)
    # the pose handed in is wrong by 1 degree about camera x and 1.5 mm along the optical axis
    a = np.radians(1.0)
    dR = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    fr = {"depth_m": z.astype(np.float32), "valid": np.ones(z.shape, bool), "intr": intr, "R": dR @ R,
          "t": dR @ t + np.array([0.0, 0.0, 0.0015])}
    before, _, _ = df.plane_points_mm(fr["depth_m"], fr["valid"], intr, fr["R"], fr["t"])
    out = df.snap_to_plane(fr)
    after, _, _ = df.plane_points_mm(out["depth_m"], out["valid"], intr, out["R"], out["t"])
    surf = np.abs(after[:, 2]) < 1.0
    assert np.abs(before[:, 2]).max() > 1.0
    assert float(np.sqrt(np.mean(after[surf, 2] ** 2))) < 0.01
    assert out["snap"]["tilt_deg"] == pytest.approx(1.0, abs=0.05) and np.linalg.det(out["R"]) == pytest.approx(1.0)
    none = df.snap_to_plane({**fr, "valid": np.zeros(z.shape, bool)})
    assert none["snap"] is None and none["R"] is fr["R"]
