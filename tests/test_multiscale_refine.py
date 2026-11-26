"""Multi-scale probability maps and outline refinement that keeps the gate's decisions."""

import numpy as np
import pytest

from crackvision import crack_filter as cf
from crackvision.live_predictor import LivePredictor, refine_scales_from_config, scales_from_config


class _Cfg:
    def __init__(self, raw):
        self.raw = raw


def _stub(fn) -> LivePredictor:
    """A LivePredictor without the network: predict_with_probs is `fn`."""
    lp = LivePredictor.__new__(LivePredictor)
    lp.scales, lp.scale_merge = (1.0,), "mean"
    lp.predict_with_probs = lambda rgb: (None, fn(rgb))
    return lp


def test_scales_from_config_defaults_and_values():
    assert scales_from_config(_Cfg({})) == ((1.0,), "mean")
    assert scales_from_config(_Cfg({"inference": {"scales": [1, 2.0], "scale_merge": "max"}})) == ((1.0, 2.0), "max")
    assert scales_from_config(_Cfg({"inference": {"scales": 1.5}})) == ((1.5,), "mean")
    assert refine_scales_from_config(_Cfg({})) is None
    assert refine_scales_from_config(_Cfg({"inference": {"refine_scales": [1.0, 2.0]}})) == (1.0, 2.0)


def test_multiscale_runs_the_network_at_each_size_and_returns_the_frame_size():
    seen = []

    def fn(rgb):
        seen.append(rgb.shape[:2])
        return np.full(rgb.shape[:2], 0.2 if rgb.shape[0] == 40 else 0.8, np.float32)

    lp = _stub(fn)
    rgb = np.zeros((40, 60, 3), np.uint8)
    mean = lp.predict_probs_multiscale(rgb, (1.0, 2.0), "mean")
    assert seen == [(40, 60), (80, 120)] and mean.shape == (40, 60) and mean.dtype == np.float32
    assert float(mean.mean()) == pytest.approx(0.5, abs=1e-5)
    assert float(lp.predict_probs_multiscale(rgb, (1.0, 2.0), "max").min()) == pytest.approx(0.8, abs=1e-5)
    with pytest.raises(ValueError):
        lp.predict_probs_multiscale(rgb, (1.0, 2.0), "median")
    with pytest.raises(ValueError):
        lp.predict_probs_multiscale(rgb, (0.0,))


def test_predict_probs_follows_the_configured_scales_and_is_single_scale_by_default():
    calls = []

    def fn(rgb):
        calls.append(rgb.shape[:2])
        return np.zeros(rgb.shape[:2], np.float32)

    lp = _stub(fn)
    lp.predict_probs(np.zeros((20, 30, 3), np.uint8))
    assert calls == [(20, 30)]
    lp.scales = (1.0, 1.5)
    lp.predict_probs(np.zeros((20, 30, 3), np.uint8))
    assert calls[1:] == [(20, 30), (30, 45)]


def _line(shape, r0, r1, c0, c1, p):
    m = np.zeros(shape, np.float32)
    m[r0:r1, c0:c1] = p
    return m


def test_refine_keeps_decisions_and_takes_the_thinner_longer_outline():
    shape = (120, 300)
    # the gate's map: a fat crack (rows 20-31, cols 30-200) and a second, low-confidence candidate that is rejected
    prob = np.maximum(_line(shape, 20, 31, 30, 200, 0.95), _line(shape, 80, 86, 30, 200, 0.75))
    prob[82, 100] = 0.95                                         # a seed so that the second one is a candidate
    res = cf.analyse(prob, cf.FilterParams(text_veto=False))
    acc = [c["id"] for c in res.accepted]
    rej = [c["id"] for c in res.components if not c["accepted"]]
    assert len(acc) == 1 and len(rej) == 1
    # the refinement map: the crack thinner and 60 px longer, and the rejected line at full confidence
    fine = np.maximum(_line(shape, 24, 27, 30, 260, 0.95), _line(shape, 80, 86, 30, 200, 0.95))
    out = cf.refine_accepted(res, fine, cf.FilterParams(text_veto=False))
    m = out.accepted_mask
    assert m[25, 250] and not m[21, 100]                         # longer, thinner
    assert not m[80:86].any()                                    # the rejected candidate stays out
    assert [c["id"] for c in out.accepted] == acc and out.components is res.components
    assert out.summary["refined"]["accepted_px_after"] == int(m.sum()) < out.summary["refined"]["accepted_px_before"] + 1


def test_refine_keeps_the_original_outline_when_the_second_map_has_nothing_there():
    shape = (60, 200)
    prob = _line(shape, 20, 26, 20, 180, 0.95)
    res = cf.analyse(prob, cf.FilterParams(text_veto=False))
    out = cf.refine_accepted(res, np.zeros(shape, np.float32))
    assert np.array_equal(out.accepted_mask, res.accepted_mask)
    assert out.summary["refined"]["components_kept_as_they_were"] == 1
    empty = cf.analyse(np.zeros(shape, np.float32), cf.FilterParams(text_veto=False))
    assert cf.refine_accepted(empty, prob) is empty


def test_refine_keeps_the_original_when_the_refined_crack_is_split_or_partial():
    """2026-11-12 review: a refined outline that is two pieces, or covers only a stub of the crack, must not replace
    it (the trace would follow a piece)."""
    shape = (60, 300)
    prob = _line(shape, 20, 26, 20, 260, 0.95)
    res = cf.analyse(prob, cf.FilterParams(text_veto=False))
    assert len(res.accepted) == 1
    split = np.maximum(_line(shape, 22, 24, 20, 120, 0.95), _line(shape, 22, 24, 140, 260, 0.95))
    out = cf.refine_accepted(res, split, cf.FilterParams(text_veto=False))
    assert np.array_equal(out.accepted_mask, res.accepted_mask)
    assert out.summary["refined"]["kept_because"] == {"split": 1}
    stub = _line(shape, 22, 24, 20, 60, 0.95)
    out = cf.refine_accepted(res, stub, cf.FilterParams(text_veto=False))
    assert np.array_equal(out.accepted_mask, res.accepted_mask)
    assert out.summary["refined"]["kept_because"] == {"partial": 1}
    whole = _line(shape, 22, 24, 20, 260, 0.95)                     # one piece along all of it: taken
    out = cf.refine_accepted(res, whole, cf.FilterParams(text_veto=False))
    assert out.accepted_mask.sum() < res.accepted_mask.sum() and out.summary["refined"]["components_kept_as_they_were"] == 0
