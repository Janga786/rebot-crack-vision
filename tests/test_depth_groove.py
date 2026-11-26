"""crackvision.depth_groove on hand-made height maps."""

import numpy as np
import pytest

from crackvision import depth_fusion as df
from crackvision import depth_groove as dg


def _hm(mean: np.ndarray, low: np.ndarray | None = None, cell: float = 0.5) -> df.HeightMap:
    low = mean if low is None else low
    return df.HeightMap(x0_mm=0.0, y0_mm=0.0, cell_mm=cell, mean_mm=mean.astype(np.float32), low_mm=low.astype(np.float32),
                        sigma_mm=np.full(mean.shape, 0.02, np.float32), count=np.full(mean.shape, 9, np.int32),
                        views=np.full(mean.shape, 2, np.int16))


def _plate(seed=0, noise=0.03):
    rng = np.random.default_rng(seed)
    return rng.normal(0.0, noise, (120, 200))                    # 60 x 100 mm at 0.5 mm cells


def test_a_groove_is_found_and_a_pit_and_a_tilt_are_not():
    z = _plate()
    xs = np.arange(200) * 0.5
    z += 0.01 * xs[None, :]                                       # a 1 mm rise over the plate: not a groove
    low = z.copy()
    low[58:62, 20:180] -= 4.0                                     # groove: 2 mm wide, 80 mm long, 4 mm deep
    low[20:23, 30:33] -= 2.0                                      # pit: 1.5 mm across
    det = dg.detect_grooves(_hm(z, low))
    assert len(det.components) == 1
    c = det.components[0]
    assert c["extent_mm"] == pytest.approx(80.0, abs=1.0) and c["depth_median_mm"] == pytest.approx(4.0, abs=0.2)
    assert det.mask[60, 100] and not det.mask[21, 31] and not det.mask[5, 190]
    assert det.threshold_mm >= 1.0 and det.noise_mm < 0.1


def test_flat_noise_gives_nothing_and_no_data_gives_nan():
    det = dg.detect_grooves(_hm(_plate(1, noise=0.2)))
    assert det.components == [] and not det.mask.any()
    z = np.full((40, 40), np.nan)
    det = dg.detect_grooves(_hm(z))
    assert det.components == [] and np.isnan(det.threshold_mm)


def test_the_threshold_rises_with_the_maps_own_noise():
    quiet = dg.detect_grooves(_hm(_plate(2, 0.02)))
    rough = dg.detect_grooves(_hm(_plate(2, 0.5)))
    assert quiet.threshold_mm == pytest.approx(1.0) and rough.threshold_mm > 2.0


def test_profile_along_reads_the_deepest_cell_of_each_cross_section():
    z = _plate(3, 0.0)
    low = z.copy()
    low[58:62, :] -= np.linspace(2.0, 6.0, 200)[None, :]
    hm = _hm(z, low)
    depth = dg.depth_below_surface(hm)
    pts = np.column_stack([np.linspace(5, 95, 10), np.full(10, 30.0)])
    prof = dg.profile_along(hm, depth, pts, 1.0)
    assert prof == pytest.approx(2.0 + 4.0 * pts[:, 0] / 100.0, abs=0.08)
    off = dg.profile_along(hm, depth, np.array([[50.0, 10.0], [500.0, 30.0]]), 1.0)
    assert off[0] == pytest.approx(0.0, abs=1e-6) and np.isnan(off[1])


def test_resolvable_width():
    assert dg.resolvable_width_mm(0.10, 436.23) == pytest.approx(1.146, abs=0.01)
    assert dg.resolvable_width_mm(0.30, 436.23) == pytest.approx(3.44, abs=0.01)
