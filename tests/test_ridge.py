"""crackvision.ridge on analytic images: the line filter, the second opinion, gap bridging, clDice."""

from __future__ import annotations

import numpy as np
import pytest
from scipy import ndimage

from crackvision import ridge


def _canvas(h=120, w=200, level=180.0):
    return np.full((h, w), level, np.float32)


def _blur(a, s=0.7):
    return ndimage.gaussian_filter(a, s)


def test_response_on_dark_line_not_on_step_or_bright_line():
    g = _canvas()
    g[30:34, 20:180] = 60.0                    # dark line, 4 px wide, contrast 120
    g[60:64, 20:180] = 250.0                   # bright line
    g[90:, :] = 60.0                           # step edge
    r = ridge.dark_ridge_response(_blur(g))
    dark = float(r[31:33, 40:160].min())
    assert dark > 0.25 * 120
    assert float(r[55:70, 40:160].max()) < 0.1 * dark          # bright line and its flanks
    assert float(r[80:100, 40:160].max()) < 0.1 * dark         # the step
    assert float(r[5:20, 40:160].max()) == pytest.approx(0.0, abs=1e-3)


def test_response_peaks_at_matching_scale():
    g = _canvas()
    g[40:46, 20:180] = 80.0                    # 6 px wide: sigma 3
    r, s = ridge.dark_ridge_response(_blur(g), (1.0, 3.0, 6.0), return_scale=True)
    assert float(np.median(s[42:44, 60:140])) == 3.0
    assert 0.3 * 100 < float(np.median(r[42:44, 60:140])) <= 0.48 * 100     # centre line falls between two rows
    assert ridge.sigmas_for_width(2.0, 8.0, 3) == pytest.approx((1.0, 2.0, 4.0), abs=0.01)


def test_response_agrees_with_skimage_on_where_the_line_is():
    from skimage.filters import sato
    g = _canvas(80, 120)
    rr = np.arange(10, 110)
    for k in range(-1, 2):
        g[(20 + 0.3 * rr).astype(int) + k, rr] = 70.0
    g = _blur(g)
    ours = ridge.dark_ridge_response(g, (1.0, 2.0))
    theirs = sato(g, sigmas=(1.0, 2.0), black_ridges=True)
    cols = np.arange(20, 100)                  # the strongest row of each column: the same centre line
    assert np.abs(ours[:, cols].argmax(0) - theirs[:, cols].argmax(0)).max() <= 1


def test_blob_scores_below_line():
    g = _canvas()
    g[30:34, 20:180] = 60.0
    yy, xx = np.indices(g.shape)
    g[np.hypot(yy - 90, xx - 100) <= 2.2] = 60.0
    r = ridge.dark_ridge_response(_blur(g))
    assert float(r[84:96, 94:106].max()) < 0.5 * float(r[31:33, 60:140].min())


def test_component_support():
    g = _canvas()
    g[30:34, 20:180] = 60.0
    r = ridge.dark_ridge_response(_blur(g))
    labels = np.zeros(g.shape, np.int32)
    labels[29:35, 20:180] = 1                  # on the line
    labels[70:76, 20:180] = 2                  # on nothing
    s = ridge.component_support(labels, [{"id": 1}, {"id": 2}], r)
    assert s[1]["ridge_support"] > 0.9
    assert s[2]["ridge_support"] == 0.0


def _line_with_gap(gap=(97, 103), contrast_in_gap=True):
    g = _canvas()
    g[58:62, 20:180] = 60.0
    mask = np.zeros(g.shape, bool)
    mask[57:63, 20:gap[0]] = True
    mask[57:63, gap[1]:180] = True
    if not contrast_in_gap:
        g[50:70, gap[0]:gap[1]] = 180.0
    return _blur(g), mask


def test_bridge_joins_a_6px_gap():
    g, mask = _line_with_gap()
    r = ridge.dark_ridge_response(g)
    out = ridge.bridge_gaps(mask, r)
    assert out.bridges and not out.refused
    n_before = ndimage.label(mask, structure=np.ones((3, 3)))[1]
    n_after = ndimage.label(out.mask, structure=np.ones((3, 3)))[1]
    assert (n_before, n_after) == (2, 1)
    assert out.added.sum() <= 3 * 8 + 6 and (out.mask & mask).sum() == mask.sum()
    rr, cc = np.nonzero(out.added)
    assert rr.min() >= 57 and rr.max() <= 62 and cc.min() >= 95 and cc.max() <= 104


def test_bridge_refuses_gap_without_evidence():
    g, mask = _line_with_gap(contrast_in_gap=False)
    out = ridge.bridge_gaps(mask, ridge.dark_ridge_response(g))
    assert not out.bridges and not out.added.any()
    assert {x["why"] for x in out.refused} == {"no_ridge"}


def test_bridge_refuses_long_gap_and_respects_mm_limit():
    g, mask = _line_with_gap(gap=(80, 120))
    r = ridge.dark_ridge_response(g)
    assert not ridge.bridge_gaps(mask, r).bridges                      # 40 px > 25 px
    g2, m2 = _line_with_gap()
    r2 = ridge.dark_ridge_response(g2)
    assert not ridge.bridge_gaps(m2, r2, mm_per_px=2.0).bridges        # 6 px = 12 mm > 6 mm
    assert ridge.bridge_gaps(m2, r2, mm_per_px=0.3).bridges


def test_bridge_stays_clear_of_text_like_fragments():
    # a crack piece ending next to a row of short dark strokes (letters) that the gate rejected: even with a dark
    # stroke continuing the line, no bridge enters the guard around rejected components
    g = _canvas()
    g[58:62, 20:90] = 60.0
    mask = np.zeros(g.shape, bool)
    mask[57:63, 20:90] = True
    blocked = np.zeros(g.shape, bool)
    for c in range(96, 180, 9):
        g[55:65, c:c + 4] = 60.0
        blocked[55:65, c:c + 4] = True
    g[58:62, 90:96] = 60.0                                             # dark all the way to the first letter
    r = ridge.dark_ridge_response(_blur(g))
    out = ridge.bridge_gaps(mask, r, blocked=blocked)
    assert not out.added.any()
    # the same strokes as short fragments (not text) may be reached: only the first, and nothing blocked is entered
    frag = blocked.copy()
    out2 = ridge.bridge_gaps(mask, r, fragments=frag)
    assert out2.added.any()
    lab = ndimage.label(frag)[0]
    assert set(np.unique(lab[out2.mask & frag])) <= {0, 1}


def test_bridge_does_not_join_parallel_lines():
    g = _canvas()
    g[40:44, 20:100] = 60.0
    g[52:56, 20:180] = 60.0
    mask = np.zeros(g.shape, bool)
    mask[39:45, 20:100] = True
    mask[51:57, 20:180] = True
    out = ridge.bridge_gaps(mask, ridge.dark_ridge_response(_blur(g)))
    assert not out.added.any()


def test_bridge_result_uses_gate_decisions():
    from types import SimpleNamespace
    g, mask = _line_with_gap()
    labels = ndimage.label(mask, structure=np.ones((3, 3)))[0].astype(np.int32)
    comps = [{"id": 1, "accepted": True, "reject_reasons": [], "mm_per_px": 0.3},
             {"id": 2, "accepted": False, "reject_reasons": ["too_short_mm"], "mm_per_px": 0.3}]
    res = SimpleNamespace(labels=labels, candidate=mask, accepted_mask=labels == 1, components=comps,
                          accepted=[comps[0]])
    out = ridge.bridge_result(res, g)
    assert (out.mask & (labels == 2)).sum() == (labels == 2).sum()      # the short fragment was reached and added
    comps[1]["reject_reasons"] = ["text_like"]
    out = ridge.bridge_result(res, g)
    assert not out.added.any()


def test_extend_follows_the_ridge_and_stops():
    g = _canvas()
    cc = np.arange(20, 150)
    rr = (60 + 8 * np.sin(cc / 25.0)).astype(int)
    for k in (-1, 0, 1):
        g[rr + k, cc] = 70.0                                            # a curved dark line to column 150
    g = _blur(g)
    mask = np.zeros(g.shape, bool)
    for k in range(-2, 3):
        mask[rr[:80] + k, cc[:80]] = True                               # the mask covers it to column 100
    r = ridge.dark_ridge_response(g)
    P = ridge.RidgeParams(max_extend_px=100.0)
    out = ridge.extend_ends(mask, r, P=P)
    ac = np.nonzero(out.added)[1]
    assert 138 <= ac.max() <= 153                                       # to (nearly) the line's end, not beyond
    assert ac.min() >= 97                                               # nothing at the other end (the line ends there)
    d = ndimage.distance_transform_edt(g > 120)                         # distance to the dark line
    assert d[out.added].max() <= 3.0 and d[out.added].mean() <= 1.0     # the added pixels lie on or beside it
    short = ridge.extend_ends(mask, r)                                  # default 40 px limit
    assert np.nonzero(short.added)[1].max() <= 100 + 40 + 2
    prob = np.zeros(g.shape, np.float32)
    prob[:, :120] = 0.3                                                 # the network gives nothing past column 120
    stop = ridge.extend_ends(mask, r, prob, P=P)
    assert np.nonzero(stop.added)[1].max() <= 121
    blocked = np.zeros(g.shape, bool)
    blocked[50:75, 112:116] = True
    assert np.nonzero(ridge.extend_ends(mask, r, blocked=blocked, P=P).added)[1].max() <= 109


def test_extend_adds_nothing_on_a_flat_surface():
    g = _canvas() + np.random.default_rng(0).normal(0, 2.0, (120, 200)).astype(np.float32)
    g[58:62, 20:100] = 60.0
    mask = np.zeros(g.shape, bool)
    mask[57:63, 20:100] = True
    out = ridge.extend_ends(mask, ridge.dark_ridge_response(_blur(g)))
    assert not out.added.any()


def test_cldice():
    t = np.zeros((60, 120), bool)
    t[28:32, 10:110] = True
    assert ridge.cldice(t, t)["cldice"] == pytest.approx(1.0)
    half = t.copy()
    half[:, 60:] = False
    d = ridge.cldice(half, t)
    assert d["tprec"] == pytest.approx(1.0) and d["tsens"] == pytest.approx(0.5, abs=0.03)
    assert d["cldice"] == pytest.approx(2 / 3, abs=0.03)
    off = np.roll(t, 20, axis=0)
    assert ridge.cldice(off, t)["cldice"] == 0.0
    fat = ndimage.binary_dilation(t, iterations=4)
    assert ridge.cldice(fat, t)["cldice"] > 0.95                         # a fat mask keeps its topology score
    assert ridge.cldice(np.zeros_like(t), t)["cldice"] == 0.0
    assert ridge.cldice(np.roll(t, 1, axis=0), t, tolerance_px=1)["cldice"] == pytest.approx(1.0)
