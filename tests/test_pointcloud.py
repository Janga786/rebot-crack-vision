"""crackvision.pointcloud: plane, local surface, groove candidates, normals and PLY on analytic depth images."""

import numpy as np
import pytest

from crackvision import pointcloud as pc

INTR = {"width": 320, "height": 200, "fx": 430.0, "fy": 430.0, "ppx": 160.0, "ppy": 100.0,
        "model": "distortion.inverse_brown_conrady", "coeffs": [0.0] * 5}
FB = 430.0 * 0.0183


def plane_depth(n, rho, shape=(200, 320)):
    n = np.asarray(n, float) / np.linalg.norm(n)
    rr, cc = np.indices(shape, dtype=np.float64)
    x, y = (cc - INTR["ppx"]) / INTR["fx"], (rr - INTR["ppy"]) / INTR["fy"]
    return rho / (n[0] * x + n[1] * y + n[2]), n


def noisy(z, sigma_px, seed=0):
    d = FB / z + np.random.default_rng(seed).normal(0, sigma_px, z.shape)
    return FB / d


def test_cloud_is_organized_and_nan_where_invalid():
    z, _ = plane_depth([0, 0, 1], 0.2)
    z[10:20, 30:40] = 0
    xyz = pc.organized_cloud(z, INTR)
    assert xyz.shape == (200, 320, 3)
    assert np.isnan(xyz[12, 33]).all()
    assert xyz[100, 160] == pytest.approx([0.0, 0.0, 0.2], abs=1e-6)
    assert xyz[100, 260, 0] == pytest.approx(0.2 * 100 / 430.0, rel=1e-5)


def test_ransac_plane_ignores_a_groove_and_a_second_surface():
    z, n = plane_depth([0.2, -0.1, 1.0], 0.15)
    z = noisy(z, 0.04)
    z[95:105, 40:280] += 0.004                                  # groove
    z[150:, :] += 0.012                                         # the table beside the plate
    xyz = pc.organized_cloud(z, INTR)
    plane = pc.fit_plane_ransac(xyz, seed=1)
    assert np.degrees(np.arccos(abs(plane.normal @ n))) < 0.3
    assert plane.normal[2] < 0                                  # toward the camera
    below = plane.below_mm(np.nan_to_num(xyz))
    assert abs(np.median(below[:90])) < 0.05
    assert np.median(below[95:105, 40:280]) == pytest.approx(4.0 * abs(n[2]), rel=0.1)
    assert not plane.inliers[97:103, 60:260].any()
    assert plane.tilt_deg == pytest.approx(np.degrees(np.arccos(n[2])), abs=0.3)
    with pytest.raises(ValueError):
        pc.fit_plane_ransac(np.full((10, 10, 3), np.nan, np.float32))


def bent_sheet(shape=(200, 320)):
    """A sheet that curls: 3 mm of sag across the view, about 0.2 m away."""
    rr, cc = np.indices(shape, dtype=np.float64)
    return 0.2 + 0.003 * ((cc - 160) / 160.0) ** 2 + 0.002 * ((rr - 100) / 100.0) ** 2


def test_local_surface_follows_a_bent_sheet_where_one_plane_cannot():
    z = noisy(bent_sheet(), 0.03)
    xyz = pc.organized_cloud(z, INTR)
    plane = pc.fit_plane_ransac(xyz)
    ls = pc.local_surface(z, FB)
    inner = np.zeros(z.shape, bool)
    inner[40:160, 40:280] = True
    one_plane = plane.below_mm(np.nan_to_num(xyz))[inner]
    assert np.sqrt(np.mean(one_plane ** 2)) > 0.5
    assert np.sqrt(np.nanmean(ls.below_mm[inner] ** 2)) < 0.2
    # each pixel's surface is a plane over the window: on this much bend its centre reads about 0.1 mm off
    assert abs(np.nanmedian(ls.below_mm[inner])) < 0.15


def test_groove_is_found_on_the_bent_sheet_and_nothing_else():
    z = bent_sheet()
    z[98:104, 40:280] += 0.003
    z = noisy(z, 0.03, seed=3)
    z[90:112, 150:153] = 0                                      # a dropout splits the groove's depth
    ls = pc.local_surface(z, FB)
    mask, comps = pc.groove_candidates(ls.below_mm, pc.noise_mm(ls))
    assert len(comps) == 1
    assert mask[99:103, 50:140].mean() > 0.9 and mask[99:103, 165:270].mean() > 0.9
    assert not mask[:90].any() and not mask[112:].any()
    assert comps[0]["below_median_mm"] == pytest.approx(3.0, abs=0.3)
    # the groove did not pull the surface down next to itself
    assert abs(np.nanmedian(ls.below_mm[85:95, 50:270])) < 0.2     # (0.1 mm of it is the sheet's bend)


def test_a_surface_the_chip_cannot_measure_raises_its_own_threshold():
    """Left half: clean. Right half: the depth wanders by a millimetre in smooth blobs (a texture-less desk mat).
    With the model's noise alone the blobs are grooves; with the measured roughness they are not."""
    from scipy import ndimage
    z, _ = plane_depth([0, 0, 1], 0.25)
    blobs = ndimage.gaussian_filter(np.random.default_rng(5).normal(0, 1, z.shape), 5.0)
    blobs *= 0.0015 / blobs.std()
    z = noisy(z, 0.03)
    z[:, 160:] += blobs[:, 160:]
    ls = pc.local_surface(z, FB)
    model_only, _ = pc.groove_candidates(ls.below_mm, ls.sigma_mm)
    with_rough, _ = pc.groove_candidates(ls.below_mm, pc.noise_mm(ls))
    assert model_only[:, 200:].sum() > 500
    assert with_rough[:, 200:].sum() < 0.05 * model_only[:, 200:].sum()
    assert np.nanmedian(ls.rough_mm[:, 220:]) > 3 * np.nanmedian(ls.rough_mm[:, :100])
    assert not with_rough[:, :120].any()


def test_exclude_keeps_pixels_out_of_the_surface_fit():
    z, _ = plane_depth([0, 0, 1], 0.2)
    z[90:110] += 0.0002                                         # too shallow to be rejected as an outlier
    ex = np.zeros(z.shape, bool)
    ex[85:115] = True
    assert np.nanmedian(pc.local_surface(z, FB, exclude=ex).below_mm[95:105, 60:260]) == pytest.approx(0.2, abs=0.03)
    assert not pc.local_surface(z, FB, exclude=ex).used[ex].any()


def test_normals_of_a_plane_and_of_a_wall():
    z, n = plane_depth([0.3, 0.0, 1.0], 0.2)
    nrm = pc.normals(pc.organized_cloud(z, INTR), smooth_px=0)
    ang = pc.normal_angle_deg(nrm[20:180, 20:300], n)
    assert np.nanmax(ang) < 0.5
    assert np.isnan(nrm[0, 0]).all()


def test_ply_round_trip(tmp_path):
    z, _ = plane_depth([0, 0, 1], 0.2)
    z[:50] = 0
    xyz = pc.organized_cloud(z, INTR)
    rgb = np.zeros(z.shape + (3,), np.uint8)
    rgb[..., 0] = 200
    below = np.full(z.shape, 1.5, np.float32)
    n = pc.write_ply(tmp_path / "c.ply", xyz, rgb, {"below_mm": below})
    assert n == 150 * 320
    back = pc.read_ply(tmp_path / "c.ply")
    assert set(back) == {"x", "y", "z", "red", "green", "blue", "below_mm"}
    assert len(back["x"]) == n and back["z"] == pytest.approx(0.2, abs=1e-6)
    assert (back["red"] == 200).all() and back["below_mm"] == pytest.approx(1.5)
    head = (tmp_path / "c.ply").read_bytes()[:200].decode("ascii", "ignore")
    assert head.startswith("ply\nformat binary_little_endian 1.0") and f"element vertex {n}" in head


def test_colormap_marks_missing_depth():
    below = np.array([[0.0, 3.0, -3.0, np.nan]], np.float32)
    pic = pc.below_colormap(below, gray=np.full((1, 4), 90.0))
    assert tuple(pic[0, 0]) == (255, 255, 255)
    assert tuple(pic[0, 1]) == (0, 0, 255) and tuple(pic[0, 2]) == (255, 0, 0)     # BGR: red below, blue above
    assert tuple(pic[0, 3]) == (30, 30, 30)


def test_component_evidence_verdicts():
    z, _ = plane_depth([0, 0, 1], 0.2)
    z[98:104, 40:280] += 0.003                                   # a groove
    z[40:46, 40:280] -= 0.003                                   # a cable
    z = noisy(z, 0.03, seed=7)
    z[150:156, 40:280] = 0                                      # a line with no depth at all
    ls = pc.local_surface(z, FB)

    def band(r0, r1):
        m = np.zeros(z.shape, bool)
        m[r0:r1, 50:270] = True
        return m

    fat = pc.component_evidence(ls, band(94, 108), dark_width_px=9.0)      # the model's mask is fatter than the groove
    assert fat["verdict"] == "groove" and fat["below_share"] > 0.3 and fat["below_p90_mm"] == pytest.approx(3.0, abs=0.4)
    assert pc.component_evidence(ls, band(38, 48), dark_width_px=9.0)["verdict"] == "raised"
    assert pc.component_evidence(ls, band(125, 133), dark_width_px=9.0)["verdict"] == "flat"
    narrow = pc.component_evidence(ls, band(125, 133), dark_width_px=3.0)
    assert narrow["verdict"] == "unknown" and "narrow" in narrow["why"]
    assert pc.component_evidence(ls, band(125, 133))["verdict"] == "unknown"          # width not known
    assert pc.component_evidence(ls, band(151, 155), dark_width_px=9.0)["verdict"] == "unknown"
    assert pc.component_evidence(ls, np.zeros(z.shape, bool))["verdict"] == "unknown"
