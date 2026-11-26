"""tests/test_cavity_depth.py — geometry.measure_cavity_depth on known synthetic grooves."""

from __future__ import annotations

import numpy as np
import pytest

from crackvision import geometry

SCALE = 0.0001
INTR = geometry.Intrinsics(640, 480, 500.0, 500.0, 320.0, 240.0, "none", (0.0,) * 5)


def groove(depth_mm: float, half_px: int = 12, tilt: float = 0.0, z0: float = 0.2, noise_m: float = 0.0):
    """Plane z = z0 + tilt * x_m with a flat-floored vertical groove along the rows, as uint16 + its mask."""
    rr, cc = np.indices((480, 640))
    x0 = (cc - INTR.ppx) / INTR.fx
    mask = np.abs(cc - 320) <= half_px
    # each ray meets the plane at z0 / (1 - tilt x0); the floor is the parallel plane depth_mm behind it
    offset = np.where(mask, depth_mm * 1e-3 * np.sqrt(1 + tilt**2), 0.0)
    z = (z0 + offset) / (1 - tilt * x0)
    if noise_m:
        z = z + np.random.default_rng(0).normal(0, noise_m, z.shape)
    return np.round(z / SCALE).astype(np.uint16), mask


def measure(depth, mask, **kw):
    exclude = np.abs(np.arange(640)[None, :] - 320) <= 14
    exclude = np.broadcast_to(exclude, depth.shape)
    return geometry.measure_cavity_depth(depth, exclude, mask, 240, 320, INTR, SCALE, 15, 30, **kw)


@pytest.mark.parametrize("tilt", [0.0, 0.3, -0.5])
def test_recovers_depth_on_a_tilted_surface(tilt):
    depth, mask = groove(6.0, tilt=tilt)
    s = measure(depth, mask)
    assert s.valid and s.reason == ""
    assert s.cavity_depth_m * 1000 == pytest.approx(6.0, abs=0.05)
    assert s.invalid_fraction == 0.0


def test_noise_and_flying_pixels_do_not_move_the_answer():
    depth, mask = groove(5.0, noise_m=0.0002)
    depth[240, 300] = 40000                      # a far outlier in the ring
    s = measure(depth, mask)
    assert s.cavity_depth_m * 1000 == pytest.approx(5.0 + 1.645 * 0.2, abs=0.1)     # the percentile reads noise high


def test_partial_dropout_is_counted():
    depth, mask = groove(6.0)
    rows, cols = np.nonzero(mask)
    drop = np.random.default_rng(1).random(len(rows)) < 0.5
    depth[rows[drop], cols[drop]] = 0
    s = measure(depth, mask)
    assert s.valid
    assert 0.35 < s.invalid_fraction < 0.65


def test_a_few_surviving_pixels_are_invalid_not_shallow():
    depth, mask = groove(6.0)
    rows, cols = np.nonzero(mask)
    drop = np.random.default_rng(1).random(len(rows)) < 0.9
    depth[rows[drop], cols[drop]] = 0
    s = measure(depth, mask)
    assert not s.valid and s.reason == geometry.REASON_INSUFFICIENT_INTERIOR_VALID


def test_total_dropout_is_invalid_not_zero_depth():
    depth, mask = groove(6.0)
    depth[mask] = 0
    s = measure(depth, mask)
    assert not s.valid and np.isnan(s.cavity_depth_m)
    assert s.reason == geometry.REASON_NO_VALID_INTERIOR_DEPTH
    assert s.invalid_fraction == 1.0


def test_no_surface_is_invalid():
    depth, mask = groove(6.0)
    s = geometry.measure_cavity_depth(depth, np.ones(depth.shape, bool), mask, 240, 320, INTR, SCALE, 15, 30)
    assert not s.valid and s.reason == geometry.REASON_NO_ANNULUS_CANDIDATES


def test_no_interior_is_invalid():
    depth, _ = groove(6.0)
    s = measure(depth, np.zeros(depth.shape, bool))
    assert not s.valid and s.reason == geometry.REASON_NO_INTERIOR_PIXELS
