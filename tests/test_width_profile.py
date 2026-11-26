"""crackvision.width_profile on analytic images: dark bars of known width, blurred and noisy.

The bounds are what the module measured on these images (median error at most 0.08 px with the dark level known,
worst at 45 degrees), with margin.
"""

from __future__ import annotations

import numpy as np
import pytest
from scipy import ndimage

from crackvision import width_profile as wp

SURFACE, DARK = 200.0, 40.0


def bar_image(width: float, angle_deg: float, *, sigma: float = 0.9, noise: float = 2.0, fat: float = 2.0,
              right_level: float | None = None, curve: float = 0.0, taper: tuple[float, float] | None = None,
              shape: tuple[int, int] = (120, 160), seed: int = 0, ss: int = 4) -> tuple[np.ndarray, np.ndarray]:
    """(grey image, a mask `fat` pixels wider on each side than the bar): a dark bar through the image centre."""
    H, W = shape
    yy, xx = np.mgrid[0:H * ss, 0:W * ss]
    yy, xx = (yy + 0.5) / ss - 0.5, (xx + 0.5) / ss - 0.5
    a = np.radians(angle_deg)
    u = (xx - W / 2) * np.cos(a) + (yy - H / 2) * np.sin(a)
    d = -(xx - W / 2) * np.sin(a) + (yy - H / 2) * np.cos(a) + 0.3 - curve * u * u
    w = width if taper is None else np.interp(u, [-W / 2, W / 2], taper)
    level = np.where(d > 0, SURFACE if right_level is None else right_level, SURFACE)
    img = np.where(np.abs(d) <= w / 2, DARK, level).reshape(H, ss, W, ss).mean(axis=(1, 3))
    dd = d.reshape(H, ss, W, ss).mean(axis=(1, 3))
    wm = w if np.isscalar(w) else w.reshape(H, ss, W, ss).mean(axis=(1, 3))
    img = ndimage.gaussian_filter(img, sigma) + np.random.default_rng(seed).normal(0, noise, (H, W))
    return img, np.abs(dd) <= np.maximum(wm / 2 + fat, 1.0)


def measured(r: wp.WidthResult) -> np.ndarray:
    return r.width_px[np.isfinite(r.width_px)]


@pytest.mark.parametrize("sigma", [0.7, 1.2])
@pytest.mark.parametrize("width", [0.5, 1.0, 2.0, 3.0, 5.0, 8.0])
@pytest.mark.parametrize("angle", [0.0, 20.0, 45.0, 90.0])
def test_width_of_a_bar_with_known_dark_level(width, angle, sigma):
    img, mask = bar_image(width, angle, sigma=sigma)
    r = wp.measure_widths(img, mask, params=wp.WidthParams(dark_level=DARK))
    v = measured(r)
    assert len(v) >= 0.6 * len(r.width_px)
    assert abs(np.median(v) - width) <= 0.15
    assert np.abs(v - width).mean() <= 0.15
    # the mask this was found under is 4 px too wide: the profile does not inherit that
    assert np.median(r.mask_width_px) >= width + 2.0


def test_narrow_bar_needs_the_reference_dark_and_gets_it_from_a_wide_stretch():
    # a crack that tapers from 6 px to 1 px: the wide end shows the floor, which calibrates the thin end
    img, mask = bar_image(0.0, 0.0, taper=(6.0, 1.0), shape=(100, 240))
    r = wp.measure_widths(img, mask)
    assert abs(r.dark_level - DARK) <= 6.0
    ok = np.isfinite(r.width_px)
    true = np.interp(r.cols[ok] - 120.0, [-120.0, 120.0], [6.0, 1.0])
    err = r.width_px[ok] - true
    assert ok.mean() >= 0.8
    assert abs(np.median(err)) <= 0.15 and np.abs(err).mean() <= 0.2
    thin = true < 2.0
    assert thin.sum() > 20 and np.abs(err[thin]).mean() <= 0.25
    assert (r.method[ok][thin] == wp.METHOD_FIT).all()


def test_unresolved_bar_of_constant_width_is_overestimated_without_a_reference():
    # documented limit: nothing in a 3 px bar under sigma 0.9 says how dark its floor really is
    img, mask = bar_image(3.0, 20.0)
    auto = np.median(measured(wp.measure_widths(img, mask)))
    known = np.median(measured(wp.measure_widths(img, mask, params=wp.WidthParams(dark_level=DARK))))
    assert abs(known - 3.0) <= 0.1
    assert 3.0 < auto <= 3.4


def test_asymmetric_flanks_do_not_move_the_edges():
    img, mask = bar_image(4.0, 30.0, right_level=140.0)
    r = wp.measure_widths(img, mask, params=wp.WidthParams(dark_level=DARK))
    v = measured(r)
    assert len(v) >= 0.6 * len(r.width_px)
    assert abs(np.median(v) - 4.0) <= 0.15


def test_curved_bar():
    img, mask = bar_image(4.0, 10.0, curve=0.004)
    for ortho in (False, True):
        v = measured(wp.measure_widths(img, mask, params=wp.WidthParams(dark_level=DARK, ortho_boundary=ortho)))
        assert abs(np.median(v) - 4.0) <= 0.2
        assert np.abs(v - 4.0).mean() <= 0.25


def test_low_contrast_abstains():
    rng = np.random.default_rng(1)
    img = 200.0 + rng.normal(0, 2.0, (80, 120))
    mask = np.zeros((80, 120), bool)
    mask[38:43, 10:110] = True
    r = wp.measure_widths(img, mask)
    assert not np.isfinite(r.width_px).any()
    assert r.summary["measured"] == 0 and r.summary["reasons"].get("low_contrast", 0) > 0


def test_two_lines_side_by_side_are_not_merged():
    img, mask = bar_image(3.0, 0.0, noise=1.0)
    img2, _ = bar_image(3.0, 0.0, noise=1.0, seed=1)
    P = wp.WidthParams(dark_level=DARK)
    # a second dark line 16 px away is outside the flank: no effect
    v = measured(wp.measure_widths(np.minimum(img, np.roll(img2, 16, axis=0)), mask, params=P))
    assert len(v) > 100 and abs(np.median(v) - 3.0) <= 0.15
    # 9 px away it lies in one flank: that side's surface level is unknown, so the cross-sections abstain or
    # measure the one bar; they never report the two as one wide crack
    v = measured(wp.measure_widths(np.minimum(img, np.roll(img2, 9, axis=0)), mask, params=P))
    assert len(v) == 0 or np.percentile(v, 90) <= 3.6


def test_millimetres_from_a_scale_and_from_a_surface_map():
    img, mask = bar_image(5.0, 0.0)
    P = wp.WidthParams(dark_level=DARK)
    r = wp.measure_widths(img, mask, px_mm=0.25, params=P)
    ok = np.isfinite(r.width_px)
    assert np.allclose(r.width_mm[ok], r.width_px[ok] * 0.25, atol=1e-5)
    # a surface map with different scales along rows and columns: the bar runs along the columns, so its width is
    # across the rows
    rr, cc = np.indices(img.shape, dtype=np.float64)
    r2 = wp.measure_widths(img, mask, xy_mm=(cc * 0.5, rr * 0.2), params=P)
    assert abs(np.nanmedian(r2.width_mm) - 5.0 * 0.2) <= 0.03
    assert r2.summary["width_mm_median"] == pytest.approx(float(np.nanmedian(r2.width_mm)), abs=1e-3)


def test_rgb_input_empty_mask_and_config():
    img, mask = bar_image(4.0, 0.0)
    rgb = np.repeat(np.clip(img, 0, 255).astype(np.uint8)[..., None], 3, axis=2)
    v = measured(wp.measure_widths(rgb, mask, params=wp.WidthParams(dark_level=DARK)))
    assert abs(np.median(v) - 4.0) <= 0.2
    r = wp.measure_widths(img, np.zeros_like(mask))
    assert len(r.rows) == 0 and r.summary == {"points": 0, "measured": 0}

    class Cfg:
        raw = {"width_profile": {"min_contrast": 30, "sigma_bounds_px": [0.5, 2.0], "ortho_boundary": True}}

    P = wp.WidthParams.from_config(Cfg())
    assert P.min_contrast == 30.0 and P.sigma_bounds_px == (0.5, 2.0) and P.ortho_boundary is True
    assert wp.WidthParams.from_config(object()) == wp.WidthParams()


def test_bar_model_is_a_bar():
    x = np.linspace(-10, 10, 201)
    y = wp.bar_model(x, -2.0, 2.0, 0.5, 200.0, 150.0, 40.0)
    assert y[0] == pytest.approx(200.0, abs=1e-6) and y[-1] == pytest.approx(150.0, abs=1e-6)
    assert y[100] == pytest.approx(40.0, abs=0.1)
