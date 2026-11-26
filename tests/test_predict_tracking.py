"""tools/control_research/predict_tracking.py, the parts that need no logged data (2026-11-17): the runner's monotone-cubic
reference and the reversal counter. The twin itself needs D.pkl (tools/control_research/run_all.sh) and is checked by
validate_predictor.py against the two real runs."""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "tools" / "control_research"))
_dont, sys.dont_write_bytecode = sys.dont_write_bytecode, True      # kin.py imports ~/rebot_setup/gravity.py: no .pyc there
try:
    import predict_tracking as P  # noqa: E402
finally:
    sys.dont_write_bytecode = _dont


def _pts():
    t = np.array([0.0, 1.0, 2.0, 4.0, 5.0, 7.0])
    q = np.zeros((6, 6))
    q[:, 1] = [0.0, 0.2, 0.5, 0.5, 0.3, 0.1]        # up, flat, down
    q[:, 2] = [0.0, 0.0, 0.1, 0.2, 0.3, 0.3]
    q[:, 0] = np.linspace(-0.1, 0.1, 6)
    return t, q


def test_reference_hits_the_points_and_has_zero_end_slopes():
    t, q = _pts()
    ref, vref = P.reference_at(t, q, 2.0, t[:-1] * 2.0)          # at the knots (played twice as slowly)
    np.testing.assert_allclose(ref, q[:-1], atol=1e-12)
    assert np.all(np.abs(vref[0]) < 1e-12)
    ref_end, v_end = P.reference_at(t, q, 2.0, np.array([t[-1] * 2.0 - 1e-9]))
    np.testing.assert_allclose(ref_end[0], q[-1], atol=1e-6)
    assert np.all(np.abs(v_end[0]) < 1e-6)


def test_reference_is_monotone_between_points_and_velocity_is_its_derivative():
    t, q = _pts()
    tau = np.arange(0, 14 - 1e-9, 0.005)
    ref, vref = P.reference_at(t, q, 2.0, tau)
    assert np.all(np.diff(ref[:, 2]) >= -1e-12)                  # J3 only rises: no overshoot
    assert ref[:, 1].max() <= 0.5 + 1e-12                        # J2 never passes its extremum
    num = np.gradient(ref, tau, axis=0)
    np.testing.assert_allclose(vref[2:-2], num[2:-2], atol=1e-3)   # the numerical gradient is off by a little at the knots


def test_j1_offset_shifts_only_j1():
    t, q = _pts()
    a, _ = P.reference_at(t, q, 1.0, np.array([0.5, 3.0]))
    b, _ = P.reference_at(t, q, 1.0, np.array([0.5, 3.0]), j1_offset=0.006)
    np.testing.assert_allclose(b[:, 0] - a[:, 0], 0.006, atol=1e-12)
    np.testing.assert_allclose(b[:, 1:], a[:, 1:], atol=1e-12)


def test_reversals_need_an_excursion_of_the_hysteresis():
    x = np.concatenate([np.linspace(0, 0.02, 50), np.linspace(0.02, 0.0, 50), np.linspace(0.0, 0.02, 50)])
    assert P.reversals(x, 0.003) == 2
    assert P.reversals(np.cumsum(np.full(100, 1e-4)), 0.003) == 0
    wiggle = np.cumsum(np.tile([1e-3, -1e-3], 50)) + np.linspace(0, 0.02, 100)   # 1 mrad ripple on a rising ramp
    assert P.reversals(wiggle, 0.003) == 0
