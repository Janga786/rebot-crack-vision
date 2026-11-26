"""crackvision.trace_tracker_live (2026-11-18): the live trace tracker, its correction basis, the replay harness's
comparison, and smooth_run's opt-in wiring (off = the trace segment exactly as before).

Synthetic: a straight 80 mm hover path in front of the arm (tilt 0), the trajectory along it from ArmIK, a fake
measurer that "sees" the fingertip against a crack offset from the plan by a known bias."""
from __future__ import annotations

import json
import time
from pathlib import Path

import numpy as np
import pytest

from crackvision import crack_trace as ct
from crackvision import kinematics
from crackvision import trace_tracker as tt
from crackvision import trace_tracker_live as ttl
from crackvision.arm_ik import ArmIK

ROOT = Path(__file__).resolve().parents[1]
EE = ROOT / "config" / "robot" / "end_effector.handeye_20261115.yaml"
TIP = np.array([0.0082, 0.0358, 0.1382])


# ---- a synthetic trace -----------------------------------------------------------------------------------------------

@pytest.fixture(scope="module")
def arm():
    if not EE.exists():
        pytest.skip("end-effector file not present")
    ee = kinematics.load_end_effector(EE)
    ik = ArmIK(end_effector=ee)
    _, T_opt = ct.camera_frames(ee)
    return ik, T_opt


@pytest.fixture(scope="module")
def trace(arm):
    """(t, q, plan): 10 samples descending 20 mm onto the start, then 80 mm along y at 45 mm hover, then 10 up."""
    ik, T_opt = arm
    n = np.array([0.0, 0.0, 1.0])
    surf = np.column_stack([np.full(81, 0.29), np.linspace(-0.04, 0.04, 81), np.full(81, 0.015)])
    hover = 0.045
    tips = surf + hover * n
    down = np.array([ct.tilted(n, p, 0.0) for p in surf])
    pts = np.vstack([tips[0] + np.outer(np.linspace(0.02, 0.0, 11)[:-1], n), tips,
                     tips[-1] + np.outer(np.linspace(0.0, 0.02, 11)[1:], n)])
    pnt = np.vstack([np.tile(down[0], (10, 1)), down, np.tile(down[-1], (10, 1))])
    q0 = ik.solve_global(pts[0], pnt[0]).q
    q = ik.follow(pts, pnt, q0, max_joint_step_rad=0.15)
    t = np.arange(len(q)) * 0.1
    plan = tt.PlannedTrace(surface_m=surf, normal=n, hover_m=hover)
    return t, q, plan


def _state(t_ns, q, ref=None, **kw):
    return {"wall_time_ns": int(t_ns), "positions_rad": list(map(float, q)), "ref_rad": list(map(float, q if ref is None else ref)),
            "mode": "path", "chain_index": 4} | kw


# ---- states -----------------------------------------------------------------------------------------------------------

def test_state_history_interpolates_and_refuses_what_it_cannot_know():
    h = ttl.StateHistory()
    q0, q1 = np.zeros(6), np.arange(6) * 0.01
    assert h.add(_state(1_000_000_000, q0)) and h.add(_state(1_050_000_000, q1))
    assert not h.add(_state(1_050_000_000, q1))                         # the same state twice: kept once
    s, why = h.at(1_020_000_000)
    assert why == "" and s.method == "interp"
    np.testing.assert_allclose(s.positions, 0.4 * q1, atol=1e-12)       # 20 of 50 ms
    np.testing.assert_allclose(s.ref, 0.4 * q1, atol=1e-12)
    assert s.weight == pytest.approx(0.4)
    assert h.at(990_000_000)[0] is None                                  # before the first state
    s, _ = h.at(1_100_000_000)                                           # 50 ms after the newest: hold_last
    assert s is not None and s.method == "hold_last"
    assert h.at(1_200_000_000)[0] is None                                # 150 ms after: refused
    h.add(_state(1_400_000_000, q0))                                     # a 350 ms gap
    assert h.at(1_200_000_000)[0] is None and "no arm state" in h.at(1_200_000_000)[1]
    h.add(_state(1_025_000_000, q0))                                     # out of order: inserted in place
    assert h.t == sorted(h.t)


def test_state_history_interpolates_the_applied_correction_and_the_nominal_reference():
    h = ttl.StateHistory()
    h.add(_state(0, np.zeros(6), trace_correction={"c_mm": 0.0, "h_mm": 0.0}, ref_nominal_rad=[0.0] * 6))
    h.add(_state(100, np.zeros(6), trace_correction={"c_mm": 2.0, "h_mm": 1.0}, ref_nominal_rad=[0.1] * 6))
    s, _ = h.at(25)
    assert s.applied == pytest.approx((0.5, 0.25))
    np.testing.assert_allclose(s.ref_nominal, 0.025)
    assert ttl.state_correction({"trace_correction": {"c_applied_mm": 1.5, "h_applied_mm": 0.0}}) == (1.5, 0.0)
    runner = {"wall_time_ns": 5, "positions_rad": [0.0] * 6, "ref_rad": [0.01] * 6,       # the runner's 2026-11-18 form
              "trace_correction": {"active": True, "state": "fresh", "c_mm": -2.5, "h_mm": 0.0, "c_target_mm": -3.0,
                                   "h_target_mm": 0.0, "ref_plan_rad": [0.0] * 6, "offset_rad": [0.01] * 6}}
    s2 = ttl.recorded_state_at(runner)
    assert s2.applied == (-2.5, 0.0) and np.allclose(s2.ref_nominal, 0.0) and np.allclose(s2.ref, 0.01)
    idle = dict(runner, trace_correction={"active": False, "state": "off", "c_mm": 0.0, "h_mm": 0.0, "ref_plan_rad": None})
    assert ttl.recorded_state_at(idle).ref_nominal is None
    assert ttl.state_correction({"trace_correction": {"c_mm": float("nan")}}) is None
    assert ttl.state_correction({"x": 1}) is None


def test_runner_csv_is_put_on_the_wall_clock_from_the_recorded_states(tmp_path):
    names = [f"j{i}" for i in range(1, 8)]
    T = np.arange(0, 2.0, 0.005)
    off_wall = 1_700_000_000.25
    j1_off = 0.0059
    rows = []
    for t in T:
        q = 0.1 * np.sin(t + np.arange(6))
        r = [f"{t:.4f}", "path", 0]
        for j in range(7):
            v = q[j] if j < 6 else 0.0
            v = v + (j1_off if j == 0 else 0.0)
            r += [f"{v:+.4f}", f"{v:+.5f}", "0", "0", "0"]
        rows.append(",".join(map(str, r)))
    head = "t_s,mode,seg," + ",".join(f"{n}_{c}" for n in names for c in ("ref", "pos", "vel", "torq", "ff"))
    f = tmp_path / "traj_x_first_Z.csv"
    f.write_text(head + "\n" + "\n".join(rows) + "\n")
    (tmp_path / "traj_x_first_Z.json").write_text(json.dumps({"j1_offset": j1_off}))
    anchors = []
    for k in (37, 151, 288):                                             # states published at those cycles
        q = 0.1 * np.sin(T[k] + np.arange(6))
        anchors.append({"wall_time_ns": int(round((T[k] + off_wall) * 1e9)), "positions_rad": np.round(q, 5).tolist(),
                        "ref_rad": np.round(q, 4).tolist()})
    h, info = ttl.states_from_runner_csv(f, anchors)
    assert info["offset_s"] == pytest.approx(off_wall, abs=1e-6) and info["anchors_used"] == 3
    s, _ = h.at(int(round((T[100] + 0.0025 + off_wall) * 1e9)))
    want = 0.5 * (0.1 * np.sin(T[100] + np.arange(6)) + 0.1 * np.sin(T[101] + np.arange(6)))
    np.testing.assert_allclose(s.positions, want, atol=2e-5)            # J1 offset removed, interpolated


# ---- basis ------------------------------------------------------------------------------------------------------------

def test_basis_moves_the_fingertip_by_c_and_h_inside_the_window_and_by_nothing_outside(arm, trace):
    ik, T_opt = arm
    t, q, plan = trace
    block, diag = ttl.correction_basis(ik, T_opt, TIP, t, q, plan, method="pose", ramp_s=1.0)
    a, b = diag["window_index"]
    assert 9 <= a <= 10 and 90 <= b <= 91                                # the descent and the lift are outside
    assert block["schema"] == ttl.SCHEMA_BASIS and len(block["basis_c"]) == len(t)
    chk = ttl.check_basis(block, ik, T_opt, TIP, q, plan)
    assert chk["max_error_mm_window"] < 0.2
    assert chk["max_displacement_outside_mm"] == 0.0
    assert chk["max_rotation_mrad"] < 0.5                                # orientation held
    bc = np.asarray(block["basis_c"])
    assert np.all(bc[:a] == 0) and np.all(bc[b + 1:] == 0)
    pos, _ = ttl.correction_basis(ik, T_opt, TIP, t, q, plan, method="position")
    assert ttl.check_basis(pos, ik, T_opt, TIP, q, plan)["max_rotation_mrad"] > 5.0     # position only: it turns


def test_basis_block_is_what_the_runner_accepts_and_its_limits_respect_the_joint_bound(arm, trace):
    ik, T_opt = arm
    t, q, plan = trace
    t = np.round(t, 6)
    runner = {"c_mm": [-5.0, 5.0], "h_mm": [0.0, 5.0], "joint_offset_max_mrad": 40.0}
    for axes in ("c", "ch"):
        block, diag = ttl.correction_basis(ik, T_opt, TIP, t, q, plan, axes=axes, runner=runner)
        assert set(block) == {"schema", "units", "joint_names", "t_s", "basis_c", "basis_h", "window_s", "limits",
                              "provenance"}
        assert block["joint_names"] == ["j1", "j2", "j3", "j4", "j5", "j6"]
        assert block["units"] == {"c": "mm", "h": "mm", "basis": "rad_per_mm"}
        assert all(w in block["t_s"] for w in block["window_s"])          # snapped to point times
        k0, k1 = (block["t_s"].index(w) for w in block["window_s"])
        rows = np.hstack([np.asarray(block["basis_c"]), np.asarray(block["basis_h"])])
        assert not rows[: k0 + 1].any() and not rows[k1:].any()           # exactly 0 at and outside the window ends
        assert max(diag["offset_bound_mrad"]) <= 0.9 * 40.0 + 1e-6
        assert block["limits"]["h_mm"] == ([0.0, 0.0] if axes == "c" else block["limits"]["h_mm"])
        assert block["limits"]["h_mm"][0] == 0.0 and block["limits"]["c_mm"][0] <= 0.0 <= block["limits"]["c_mm"][1]
    tight = ttl.basis_limits(np.full((3, 6), 0.02), np.full((3, 6), 0.01), "ch", runner)   # 20 mrad per mm: a bad pose
    assert tight["c_mm"][1] == pytest.approx(1.8, abs=1e-3) and tight["h_mm"] == [0.0, 0.0]
    import sys
    rs = Path.home() / "rebot_setup" / "trace_correction.py"
    if not rs.exists():
        pytest.skip("the runner's trace_correction.py is not here")
    # the runner's module, loaded WITHOUT bytecode: a repo test must not write ~/rebot_setup/__pycache__ (2026-11-18)
    import importlib.util
    dont, sys.dont_write_bytecode = sys.dont_write_bytecode, True
    try:
        ms = importlib.util.spec_from_file_location("runner_trace_correction", rs)
        tcm = importlib.util.module_from_spec(ms)
        ms.loader.exec_module(tcm)
    finally:
        sys.dont_write_bytecode = dont
    cfg = {"c_mm": [-5.0, 5.0], "h_mm": [0.0, 5.0], "joint_offset_max_mrad": 40.0}
    for axes in ("c", "ch"):
        block, _ = ttl.correction_basis(ik, T_opt, TIP, t, q, plan, axes=axes, runner=runner)
        B = tcm.parse_basis(json.loads(json.dumps(block)), [float(x) for x in t], cfg)
        assert B.h == ((0.0, 0.0) if axes == "c" else (0.0, block["limits"]["h_mm"][1]))


def test_ramp_weight_is_a_raised_cosine_inside_the_window():
    t = np.linspace(0, 10, 1001)
    w = ttl.ramp_weight(t, 2.0, 8.0, 1.0)
    assert w[t < 2.0].max() == 0.0 and w[t > 8.0].max() == 0.0
    assert w[(t >= 3.0) & (t <= 7.0)].min() == pytest.approx(1.0)
    assert w[np.argmin(abs(t - 2.5))] == pytest.approx(0.5, abs=1e-6)
    assert np.all(np.diff(w[(t >= 2.0) & (t <= 3.0)]) >= 0)


def test_basis_on_spec07s_recorded_trace(arm):
    ik, T_opt = arm
    run = ROOT / "data" / "crack_trace" / "spec07_smooth"
    if not (run / "seg_004.json").exists():
        pytest.skip("spec07 recorded trace not present")
    seg = json.loads((run / "seg_004.json").read_text())
    t = np.array([p["t_s"] for p in seg["points"]])
    q = np.array([p["positions"] for p in seg["points"]])
    plan = tt.PlannedTrace.from_smooth_run(json.loads((run / "smooth_run.json").read_text()))
    block, diag = ttl.correction_basis(ik, T_opt, TIP, t, q, plan)
    chk = ttl.check_basis(block, ik, T_opt, TIP, q, plan)
    assert chk["max_error_mm_window"] < 0.15 and chk["max_displacement_outside_mm"] == 0.0
    assert 5.0 < block["window_s"][0] < 6.0 and 15.0 < block["window_s"][1] < 16.0
    assert diag["cond_max"] < 20
    # the largest joint offset the runner's pre-flight will see at the corners (|c| 5, h 6 mm): under 50 mrad
    bc, bh = np.abs(np.asarray(block["basis_c"])), np.abs(np.asarray(block["basis_h"]))
    assert (5 * bc + 6 * bh).max() < 0.05


# ---- the tracker, with a fake camera ----------------------------------------------------------------------------------

class FakeMeasurer:
    """'Sees' the fingertip at FK(q_meas of the frame) against a crack that is the planned path moved RIGHT by bias_c
    (so the planned fingertip is bias_c LEFT of it) and a surface bias_h lower than planned (the fingertip is bias_h
    higher than planned)."""

    order, roi_source, radius = "fake", "fake", 0.0

    def __init__(self, arm, plan, bias_c=3.0, bias_h=-4.0, sigma=0.5):
        self.ik, self.T_opt = arm
        self.plan, self.bc, self.bh, self.sigma = plan, bias_c, bias_h, sigma
        self.q_of: dict[str, np.ndarray] = {}
        self.bad: set[str] = set()
        self.boom: set[str] = set()

    def measure(self, key, rgb, depth, scale, ci, travel_cam):
        if key in self.boom:
            raise RuntimeError("model fell over")
        p = tt.tip_in_base(self.ik, self.T_opt, self.q_of[key], TIP)
        loc = self.plan.locate(p)
        near = self.plan.tool_m[np.argmin(np.linalg.norm(self.plan.tool_m - p, axis=1))]
        c = float((p - near) @ loc["left"]) * 1000 + self.bc + (10.0 if key in self.bad else 0.0)
        h = self.plan.hover_m * 1000 + float((p - near) @ loc["normal"]) * 1000 + self.bh
        m = tt.Measurement(ok=True, cross_track_mm=c, height_mm=h, var_ct=self.sigma ** 2, var_h=0.09)
        return ttl.MeasureResult(m, "fake", [{"stage": "fake", "model_calls": []}], False)


def _frames(t, q, every=4):
    for k in range(0, len(t), every):
        yield k, ttl.FrameIn(key=f"{k:04d}", rgb=np.zeros((2, 2, 3), np.uint8), depth_u16=np.zeros((2, 2), np.uint16),
                             depth_scale=1e-4, color_intrinsics={}, capture_wall_ns=int(1e18 + t[k] * 1e9))


class Clock:
    """The tracker's clock in a test: each frame is processed 0.25 s after its capture."""

    def __init__(self):
        self.now = 0

    def __call__(self):
        return self.now


def _tracker(arm, plan, meas, states, **kw):
    ik, T_opt = arm
    clock = Clock()
    tr = ttl.LiveTracker(plan=plan, ik=ik, T_opt=T_opt, tip_cam=TIP, measurer=meas, states=states,
                         state_wait_s=0.0, clock_ns=clock, **kw)
    proc = tr.process

    def process(fr):
        clock.now = fr.capture_wall_ns + 250_000_000
        return proc(fr)
    tr.process = process
    return tr


def test_shadow_estimates_the_bias_and_writes_nothing(arm, trace, tmp_path):
    t, q, plan = trace
    meas = FakeMeasurer(arm, plan)
    h = ttl.StateHistory()
    for k in range(len(t)):
        h.add(_state(1e18 + t[k] * 1e9, q[k]))
    tr = _tracker(arm, plan, meas, h, mode="shadow", log_path=tmp_path / "live.jsonl")
    for k, fr in _frames(t, q):
        meas.q_of[fr.key] = q[k]
        tr.process(fr)
    recs = [json.loads(x) for x in (tmp_path / "live.jsonl").read_text().splitlines()]
    on = [r for r in recs if r.get("filter")]
    assert len(on) >= 15 and all(r["ok"] for r in recs)
    assert on[-1]["filter"]["b_post"][0] == pytest.approx(3.0, abs=0.01)
    assert on[-1]["filter"]["b_post"][1] == pytest.approx(-4.0, abs=0.01)
    assert on[-1]["decision"]["pass"] and on[-1]["decision"]["target_c_mm"] == pytest.approx(-3.0, abs=0.01)
    assert not (tmp_path / ttl.COMMAND_FILE).exists() and "written" not in on[-1]["decision"]
    assert {"capture_ns", "state_ns", "start_ns", "output_ns", "latency_ms"} <= set(on[-1]["t"])


def _apply_run(arm, trace, tmp_path, c_applied, how):
    """The runner has applied c_applied (mm) through the basis; the arm follows the corrected command exactly."""
    ik, T_opt = arm
    t, q, plan = trace
    block, _ = ttl.correction_basis(ik, T_opt, TIP, t, q, plan)
    bc = np.asarray(block["basis_c"])
    meas = FakeMeasurer(arm, plan)
    h = ttl.StateHistory()
    for k in range(len(t)):
        q_cmd = q[k] + c_applied * bc[k]
        extra = {"trace_correction": {"c_mm": c_applied, "h_mm": 0.0}}
        if how == "published":
            extra["ref_nominal_rad"] = q[k].tolist()
        h.add(_state(1e18 + t[k] * 1e9, q_cmd, **extra))
        meas.q_of[f"{k:04d}"] = q_cmd
    w = ttl.CorrectionWriter(tmp_path, "seg_004.json")
    tr = _tracker(arm, plan, meas, h, mode="apply", writer=w,
                  nominal=ttl.NominalTrace(t, q, plan, ik, T_opt, TIP) if how == "lookup" else None)
    for _k, fr in _frames(t, q):
        tr.process(fr)
    return tr, w


@pytest.mark.parametrize("how", ["lookup", "published"])
def test_apply_bookkeeping_keeps_estimating_the_same_bias_with_a_correction_applied(arm, trace, tmp_path, how):
    tr, w = _apply_run(arm, trace, tmp_path, -3.0, how)
    on = [r for r in tr.records if r.get("filter")]
    # the camera now sees the fingertip ON the crack (c_meas ~ 0 on the plateau), the bias is still +3
    plateau = [r for r in on if abs(r["applied"]["cmd_c_mm"] + 3.0) < 0.05]
    assert len(plateau) >= 8 and max(abs(r["c_meas"]) for r in plateau) < 0.15
    assert on[-1]["filter"]["b_post"][0] == pytest.approx(3.0, abs=0.15)
    doc = json.loads((tmp_path / ttl.COMMAND_FILE).read_text())
    assert doc["schema"] == ttl.SCHEMA_CMD and doc["segment"] == "seg_004.json"
    assert doc["c_mm"] == pytest.approx(-3.0, abs=0.15) and doc["h_mm"] == 0.0     # cross-track only by default
    assert [d["seq"] for d in w.written] == list(range(1, len(w.written) + 1))


def test_nominal_lookup_undoes_the_correction(arm, trace):
    ik, T_opt = arm
    t, q, plan = trace
    block, _ = ttl.correction_basis(ik, T_opt, TIP, t, q, plan)
    nom = ttl.NominalTrace(t, q, plan, ik, T_opt, TIP)
    for k in (30, 50, 70):
        bc, bh = ttl.basis_at(block, t[k] + 0.03)
        qk = q[k] + 0.3 * (q[k + 1] - q[k])
        qn, tq = nom.nominal(qk + 4.0 * bc + 3.0 * bh)
        assert tq == pytest.approx(t[k] + 0.03, abs=0.004)
        d = (tt.tip_in_base(ik, T_opt, qn, TIP) - tt.tip_in_base(ik, T_opt, qk, TIP)) * 1000
        assert np.linalg.norm(d) < 0.1


def test_gates_min_used_sigma_gated_age_corridor_and_height_never_down(arm, trace, tmp_path):
    t, q, plan = trace
    meas = FakeMeasurer(arm, plan, bias_c=-8.0, bias_h=+2.0)            # beyond the corridor; fingertip too HIGH
    h = ttl.StateHistory()
    for k in range(len(t)):
        h.add(_state(1e18 + t[k] * 1e9, q[k]))
        meas.q_of[f"{k:04d}"] = q[k]
    meas.bad = {"0060"}
    w = ttl.CorrectionWriter(tmp_path, "seg_004.json")
    tr = _tracker(arm, plan, meas, h, mode="apply", axes="ch", writer=w)
    for _k, fr in _frames(t, q):
        tr.process(fr)
    on = [r for r in tr.records if r.get("filter")]
    first = on[0]["decision"]
    assert not first["pass"] and any("< 2 cross-track" in x for x in first["why"])     # one measurement is not enough
    bad = next(r for r in on if r["frame"] == "0060")
    assert bad["filter"]["status"][0] == "gated" and not bad["decision"]["pass"]
    assert "written" not in bad["decision"]
    after = [r for r in on if int(r["frame"]) > 60][:3]                  # 3 used measurements after a rejection
    assert [r["decision"]["pass"] for r in after] == [False, False, True]
    assert "since the last rejected one" in after[0]["decision"]["why"][0]
    last = on[-1]["decision"]
    assert last["pass"] and last["saturated_c"] and last["target_c_mm"] == 5.0           # +8 wanted, corridor 5
    assert last["target_h_mm"] == 0.0 and last["target_h_unclamped_mm"] < 0                # never lowers the fingertip
    assert all(d["h_mm"] >= 0.0 for d in w.written)
    # an old estimate is not written
    tr2 = _tracker(arm, plan, meas, h, mode="apply", writer=ttl.CorrectionWriter(tmp_path, "s"),
                   gates=ttl.GateParams(max_age_s=1e-9))
    for _k, fr in _frames(t, q):
        tr2.process(fr)
    assert tr2.counts["written"] == 0


def test_the_tracker_uses_the_history_it_is_given_even_while_it_is_still_empty(arm, trace):
    """2026-11-18 sim: `states or StateHistory()` swapped the poller's (then empty, so falsy) history for a new one."""
    t, q, plan = trace
    h = ttl.StateHistory()
    tr = _tracker(arm, plan, FakeMeasurer(arm, plan), h, mode="shadow")
    assert tr.states is h
    h.add(_state(1e18 + t[40] * 1e9, q[40]))
    h.add(_state(1e18 + t[41] * 1e9, q[41]))
    tr.meas.q_of["0040"] = q[40]
    fr = ttl.FrameIn(key="0040", rgb=None, depth_u16=None, depth_scale=1e-4, color_intrinsics={},
                     capture_wall_ns=int(1e18 + t[40] * 1e9 + 1e7))
    assert tr.process(fr)["ok"]


def test_a_failing_frame_gives_no_estimate_and_never_raises(arm, trace, tmp_path):
    t, q, plan = trace
    meas = FakeMeasurer(arm, plan)
    meas.boom = {"0040"}
    h = ttl.StateHistory()
    for k in range(len(t)):
        h.add(_state(1e18 + t[k] * 1e9, q[k]))
        meas.q_of[f"{k:04d}"] = q[k]
    tr = _tracker(arm, plan, meas, h, mode="shadow")
    for _k, fr in _frames(t, q):
        tr.process(fr)
    rec = next(r for r in tr.records if r["frame"] == "0040")
    assert rec["ok"] is False and "model fell over" in rec["why"]
    fr = ttl.FrameIn(key="late", rgb=None, depth_u16=None, depth_scale=1e-4, color_intrinsics={},
                     capture_wall_ns=int(1e18 + 999e9))                       # no arm state that late
    rec = tr.process(fr)
    assert rec["ok"] is False and rec["why"].startswith("state:")
    assert tr.counts["failed"] == 2
    after = [r for r in tr.records if r.get("filter") and int(r["frame"]) > 40]
    assert after and after[-1]["filter"]["b_post"][0] == pytest.approx(3.0, abs=0.05)   # later frames still fine


def test_tracker_thread_never_blocks_the_caller_and_logs_skipped_frames(tmp_path):
    class Slow:
        def __init__(self):
            self.seen = []

        def process(self, fr):
            time.sleep(0.2)
            self.seen.append(fr.key)

        def _log(self, rec):
            self.seen.append("log:" + rec["frame"])
    tr = Slow()
    th = ttl.TrackerThread(tr)
    t0 = time.monotonic()
    for k in range(6):
        th.submit(ttl.FrameIn(key=str(k), rgb=None, depth_u16=None, depth_scale=1, color_intrinsics={},
                              capture_wall_ns=k))
    assert time.monotonic() - t0 < 0.05                                  # six submits, no waiting
    assert th.stop(timeout_s=3.0)
    assert "5" in tr.seen and th.skipped                                 # the newest is always processed
    assert all(f"log:{k}" in tr.seen for k in th.skipped)


def test_roi_crop_window_has_a_constant_size_and_stays_in_the_image():
    """A constant crop keeps the model's tile shapes constant (cuDNN autotunes every new shape for ~1 s)."""
    from crackvision.config import load_config
    m = ttl.CrackMasks(load_config(root=ROOT))
    for (r, c, rad) in ((240, 424, 80), (30, 20, 90), (470, 840, 67), (240, 424, 140)):
        rr, cc = np.indices((480, 848))
        roi = (rr - r) ** 2 + (cc - c) ** 2 <= rad ** 2
        r0, r1, c0, c1 = m.crop_box(roi)
        assert 0 <= r0 < r1 <= 480 and 0 <= c0 < c1 <= 848
        side = ttl.CROP_PX if 2 * rad + 1 + 96 <= ttl.CROP_PX else 32 * int(np.ceil((2 * rad + 1 + 96) / 32))
        assert (r1 - r0, c1 - c0) == (min(side, 480), min(side, 848))
        rin, cin = np.nonzero(roi)
        if side <= 480:
            assert r0 <= rin.min() and rin.max() < r1 and c0 <= cin.min() and cin.max() < c1   # the whole disc


# ---- the replay harness's comparison (no model) ---------------------------------------------------------------------

def _replay_module():
    import importlib.util
    ms = importlib.util.spec_from_file_location("trace_tracker_replay", ROOT / "tools" / "trace_tracker_replay.py")
    m = importlib.util.module_from_spec(ms)
    ms.loader.exec_module(m)
    return m


def test_replay_compare_reads_the_offline_evaluation_and_finds_differences():
    f = ROOT / "evidence" / "perception" / "trace-tracker-2026-11-17" / "spec07_frames.json"
    if not f.exists():
        pytest.skip("2026-11-17 evidence not present")
    rp = _replay_module()
    off = rp.offline_per_frame(f, rp.load_eval_module())
    assert off["_hover_mm"] == pytest.approx(45.0, abs=0.01)
    on = [k for k, v in off.items() if not k.startswith("_") and v["on_trace"]]
    assert len(on) == 27 and off["0013"]["b_post"] is not None
    same = rp.compare(off, off, "a", "b")
    assert all(d["max_abs"] == 0 for d in same["max_abs_diff"].values()) and not same["mismatch"]
    pert = json.loads(json.dumps(off))
    pert["0020"]["c_meas"] += 0.25
    assert off["0021"]["status"] == ["gated", "used"]                    # the one frame the offline filter gated
    pert["0022"]["status"] = ["reset", "used"]
    d = rp.compare(off, pert, "a", "b")
    assert d["max_abs_diff"]["c_meas"]["max_abs"] == pytest.approx(0.25) and d["max_abs_diff"]["c_meas"]["at"] == "0020"
    assert d["mismatch"]["status"]
    side = {"state": {"wall_time_ns": 10_000_000_000}, "state_skew_ms": -25.3}
    assert rp.capture_ns(side) == 10_025_300_000


# ---- smooth_run: opt-in, off = unchanged ----------------------------------------------------------------------------

def _sr_args(*extra):
    from crackvision import smooth_run as sr
    return sr.build_parser().parse_args(["--case", "x", "--chain-dir", "/nonexistent/c", "--state-file",
                                         "/nonexistent/s", "--first", "/nonexistent/f", *extra])


def test_smooth_run_tracker_options_default_off():
    a = _sr_args()
    assert a.trace_tracker == "off" and a.trace_tracker_axes == "c" and a.sim_specimen_shift is None
    assert a.trace_tracker_stages == "roi_first" and a.trace_tracker_roi == "crop"
    with pytest.raises(SystemExit):
        _sr_args("--trace-tracker", "on")
    with pytest.raises(SystemExit):
        _sr_args("--trace-tracker-axes", "h")


def test_smooth_run_refuses_tracker_without_frames_and_shift_without_specimen(monkeypatch):
    from crackvision import smooth_run as sr
    called = []
    monkeypatch.setattr(sr, "Run", lambda *a, **k: called.append(1))
    base = ["--case", "x", "--chain-dir", "/nonexistent/c", "--state-file", "/nonexistent/s", "--first", "/nonexistent/f"]
    assert sr.main(base + ["--trace-tracker", "shadow", "--no-trace-frames"]) != 0
    assert sr.main(base + ["--sim-specimen-shift", "4", "0", "0"]) != 0
    assert sr.main(base + ["--sim-glitch-frames", "5", "7", "10"]) != 0
    assert sr.main(base + ["--sim-tracker-stop-after", "9"]) != 0
    assert not called


def test_trace_segment_with_the_tracker_off_is_the_recorded_spec07_segment(monkeypatch, tmp_path):
    """The trace segment smooth_run writes with --trace-tracker off (the default), from spec07's recorded plan, is
    byte for byte the segment it wrote on 2026-11-15 (apart from the creation time), and the record gets no key."""
    from crackvision import smooth_run as sr
    run = ROOT / "data" / "crack_trace" / "spec07_smooth"
    if not (run / "seg_004.json").exists():
        pytest.skip("spec07 recorded trace not present")
    rec_seg = json.loads((run / "seg_004.json").read_text())
    t = np.array([p["t_s"] for p in rec_seg["points"]])
    q = np.array([p["positions"] for p in rec_seg["points"]])
    r = sr.Run.__new__(sr.Run)
    r.args = _sr_args()
    r.record = {"trace": rec_seg["crack_trace"]}
    r.chain, r.out = tmp_path / "chain", tmp_path / "out"
    r.chain.mkdir(), r.out.mkdir()
    r.seg, r.viz, r.tracker = 3, None, None
    extra = r.trace_segment_extra(t, q)
    assert extra == {"crack_trace": rec_seg["crack_trace"]} and r.tracker is None
    assert set(r.record) == {"trace"}
    r.write_seg(t, q, "crack_task", rec_seg["notes"], extra=extra, kind="trace")
    new = json.loads((r.chain / "seg_004.json").read_text())
    new.pop("created_utc"), rec_seg.pop("created_utc")
    assert new == rec_seg
    assert (r.chain / "seg_004.json").read_bytes() == (r.out / "seg_004.json").read_bytes()
    a = dict(json.loads((run / "seg_004.json").read_text()), created_utc=json.loads((r.chain / "seg_004.json").read_text())["created_utc"])
    assert (r.chain / "seg_004.json").read_text() == json.dumps(a, indent=1) + "\n"


def test_trace_segment_with_apply_carries_the_basis_and_shadow_does_not(monkeypatch, tmp_path):
    from crackvision import smooth_run as sr
    run = ROOT / "data" / "crack_trace" / "spec07_smooth"
    if not (run / "seg_004.json").exists() or not EE.exists():
        pytest.skip("spec07 recorded trace not present")
    monkeypatch.setenv("CRACKVISION_END_EFFECTOR", str(EE))
    rec_seg = json.loads((run / "seg_004.json").read_text())
    t = np.array([p["t_s"] for p in rec_seg["points"]])
    q = np.array([p["positions"] for p in rec_seg["points"]])
    import logging
    for mode in ("shadow", "apply"):
        r = sr.Run.__new__(sr.Run)
        r.args = _sr_args("--trace-tracker", mode)
        r.record = {"trace": rec_seg["crack_trace"], "events": []}
        r.chain, r.out, r.state = tmp_path / f"c_{mode}", tmp_path / f"o_{mode}", tmp_path / "state.json"
        r.chain.mkdir(), r.out.mkdir()
        r.seg, r.viz, r.tracker, r.t0_ns, r.log = 3, None, None, time.time_ns(), logging.getLogger("t")
        r.cfg = type("C", (), {"root": ROOT, "raw": {}})()
        r.predictor, r.model_lock = None, __import__("threading").Lock()
        extra = r.trace_segment_extra(t, q)
        try:
            assert extra["crack_trace"] == rec_seg["crack_trace"]
            assert ("trace_correction" in extra) == (mode == "apply")
            assert r.tracker is not None and r.record["trace_tracker"]["mode"] == mode
            if mode == "apply":
                b = extra["trace_correction"]
                assert b["schema"] == ttl.SCHEMA_BASIS and len(b["basis_c"]) == len(t)
                assert b["t_s"] == [p["t_s"] for p in rec_seg["points"]]
                assert r.tracker.tr.writer.segment == "seg_004.json"
        finally:
            r.tracker.stop(1.0)
            r.tracker_poller.stop()


# ---- tools/control_research/chain_check.py --flags "... --trace-correction F" ----------------------------------------

def test_chain_check_passes_the_trace_correction_flag_to_the_runner_check():
    """Run in the runner's own interpreter (chain_check imports demo_move and arm_guard from ~/rebot_setup)."""
    import os
    import subprocess
    py = Path.home() / "miniconda3" / "envs" / "rebot" / "bin" / "python"
    cfg = ROOT / "config" / "robot" / "trace_correction.yaml"
    if not (py.exists() and cfg.exists() and (Path.home() / "rebot_setup" / "trace_correction.py").exists()):
        pytest.skip("the runner's environment / trace_correction is not here")
    code = (
        "import importlib.util, json, sys\n"
        f"ms = importlib.util.spec_from_file_location('cc', {str(ROOT / 'tools' / 'control_research' / 'chain_check.py')!r})\n"
        "cc = importlib.util.module_from_spec(ms); ms.loader.exec_module(cc)\n"
        "import demo_move as dm\n"
        f"used = cc.configure(dm, '--trace-correction {cfg}')\n"
        "on = dict(dm.TC_CONFIG)\n"
        "cc.configure(dm, '')\n"
        "print(json.dumps({'on': on, 'sha': used.get('trace_correction_sha256'), 'off': dict(dm.TC_CONFIG)}))\n")
    env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"} | {"PYTHONDONTWRITEBYTECODE": "1"}  # no runner .pyc
    r = subprocess.run([str(py), "-c", code], capture_output=True, text=True, timeout=120, env=env, cwd=str(ROOT))
    if r.returncode != 0:
        pytest.skip(f"the runner is not importable here: {r.stderr.strip().splitlines()[-1:]}")
    out = json.loads(r.stdout.strip().splitlines()[-1])
    assert list(out["on"]["c_mm"]) == [-5.0, 5.0] and out["on"]["joint_offset_max_mrad"] == 40.0
    assert len(out["sha"]) == 64
    assert out["off"] == {}                          # without the flag: off, as the runner without it


# ---- 2026-11-18 audit: replay states from <run>.tc.csv (P4), the simulated runner's clock, frame time (P5) ----------

def _write_runner_csv(path: Path, T: np.ndarray, Q: np.ndarray, j1_off: float = 0.0) -> None:
    head = "t_s,mode,seg," + ",".join(f"j{i}_{c}" for i in range(1, 8) for c in ("ref", "pos", "vel", "torq", "ff"))
    rows = []
    for t, q in zip(T, Q):
        r = [f"{t:.4f}", "path", "0"]
        for j in range(7):
            v = (q[j] if j < 6 else 0.0) + (j1_off if j == 0 else 0.0)
            r += [f"{v:+.6f}", f"{v:+.6f}", "0", "0", "0"]
        rows.append(",".join(r))
    path.write_text(head + "\n" + "\n".join(rows) + "\n")
    path.with_suffix(".json").write_text(json.dumps({"j1_offset": j1_off}))


def _write_tc_csv(path: Path, T: np.ndarray, Qplan: np.ndarray, c_mm: float, j1_off: float = 0.0) -> None:
    head = ("t_s,mode,seg,segment,t_traj_s,in_window,state,c_target_mm,h_target_mm,c_mm,h_mm,seq,age_s,"
            + ",".join(f"j{i}_plan,j{i}_off" for i in range(1, 7)))
    rows = []
    for t, q in zip(T, Qplan):
        r = [f"{t:.4f}", "path", "0", "seg_004.json", f"{t:.4f}", "1", "fresh", f"{c_mm:+.4f}", "+0.0000",
             f"{c_mm:+.4f}", "+0.0000", "3", "0.2"]
        for j in range(6):
            r += [f"{q[j] + (j1_off if j == 0 else 0.0):+.6f}", "+0.0000000"]
        rows.append(",".join(r))
    rows.append(",".join([f"{T[-1]:.4f}", "path", "0", "seg_004.json", "", "0", "zeroed:stop", "+0.0000", "+0.0000",
                          "+0.0000", "+0.0000", "", ""] + ["+0.000000", "+0.0000000"] * 6))   # a zeroing row
    path.write_text(head + "\n" + "\n".join(rows) + "\n")


def test_replay_states_carry_the_plan_from_the_tc_csv_so_an_applied_correction_is_not_bias(arm, trace, tmp_path):
    """A later apply-mode run replayed from its CSV: the main CSV's ref is the CORRECTED command. Without the
    <run>.tc.csv plan columns the replay would take the corrected command for the plan and lose the bias it
    corrected; with them it estimates the same +3 mm the live tracker did."""
    ik, T_opt = arm
    t, q, plan = trace
    block, _ = ttl.correction_basis(ik, T_opt, TIP, t, q, plan)
    q_cmd = q + (-3.0) * np.asarray(block["basis_c"])
    off_wall, j1_off = 1e9, 0.0059
    f = tmp_path / "traj_x_first_20261118T100000Z.csv"
    _write_runner_csv(f, t, q_cmd, j1_off)
    anchors = [{"wall_time_ns": int(round((t[k] + off_wall) * 1e9)), "positions_rad": np.round(q_cmd[k], 6).tolist(),
                "ref_rad": np.round(q_cmd[k], 6).tolist()} for k in (12, 40, 77)]

    def run(states):
        meas = FakeMeasurer(arm, plan)
        for k in range(len(t)):
            meas.q_of[f"{k:04d}"] = q_cmd[k]
        tr = _tracker(arm, plan, meas, states, mode="shadow")
        for _k, fr in _frames(t, q):
            tr.process(fr)
        return [r for r in tr.records if r.get("filter")]
    h0, info0 = ttl.states_from_runner_csv(f, anchors)
    assert "tc_csv" not in info0
    without = run(h0)
    # the old replay: the corrected command taken for the plan puts the reference 3 mm off the planned path, so most
    # corrected frames fail the 2 mm on-trace test and the bias comes out wrong
    _write_tc_csv(f.with_name(f.name[:-4] + ".tc.csv"), t, q, -3.0, j1_off)
    h1, info1 = ttl.states_from_runner_csv(f, anchors)
    assert info1["tc_rows_joined"] == len(t) and info1["offset_s"] == pytest.approx(info0["offset_s"])
    with_tc = run(h1)
    assert with_tc[-1]["filter"]["b_post"][0] == pytest.approx(3.0, abs=0.15)
    assert len(without) < len(with_tc) and abs(without[-1]["filter"]["b_post"][0] - 3.0) > 0.4
    assert with_tc[-1]["nominal"]["how"] == "published" and with_tc[-1]["applied"]["state_c_mm"] == pytest.approx(-3.0)
    np.testing.assert_allclose(with_tc[-1]["state"]["ref_nominal_rad"], q[int(with_tc[-1]["frame"])], atol=2e-6)
    h2, info2 = ttl.states_from_runner_csv(f, anchors, tc_csv=False)    # explicitly without: as before
    assert "tc_csv" not in info2 and "ref_nominal_rad" not in h2.s[0]


def test_simulated_runner_csv_clock_is_mapped_piecewise_and_a_real_one_keeps_one_offset(tmp_path):
    T = np.arange(0, 6.0, 0.005)
    Q = np.column_stack([0.2 * np.sin(0.7 * T + k) for k in range(6)])
    f = tmp_path / "traj_s_first_20261118T000000Z_SIM.csv"
    _write_runner_csv(f, T, Q)
    wall = lambda x: 1.7e9 + x + 0.35 * x ** 1.5                       # noqa: E731  simulated time falls behind
    ks = (100, 300, 520, 800, 1050)
    anchors = [{"wall_time_ns": int(round(wall(T[k]) * 1e9)), "positions_rad": np.round(Q[k], 6).tolist(),
                "ref_rad": np.round(Q[k], 6).tolist()} for k in ks]
    h, info = ttl.states_from_runner_csv(f, anchors)
    assert info["clock"] == "piecewise" and info["residual_ms_max_single_offset"] > 100 and info["residual_ms_max"] < 1
    s, _ = h.at(int(round(wall(T[700]) * 1e9)))
    np.testing.assert_allclose(s.positions, Q[700], atol=0.01)
    f2 = tmp_path / "traj_r_first_20261118T000000Z.csv"
    _write_runner_csv(f2, T, Q)
    anchors2 = [dict(a, wall_time_ns=int(round((T[k] + 1.7e9 + 0.002 * (i % 2)) * 1e9))) for i, (k, a) in enumerate(zip(ks, anchors))]
    h2, info2 = ttl.states_from_runner_csv(f2, anchors2)                  # 2 ms jitter: one offset, as before
    assert "clock" not in info2 and info2["residual_ms_max"] <= 2.01


def test_capture_offset_default_is_the_stamp_and_an_offset_moves_the_state_and_the_age(arm, trace, tmp_path):
    t, q, plan = trace
    h = ttl.StateHistory()
    for k in range(len(t)):
        h.add(_state(1e18 + t[k] * 1e9, q[k]))

    def run(**kw):
        meas = FakeMeasurer(arm, plan)
        for k in range(len(t)):
            meas.q_of[f"{k:04d}"] = q[k]
        tr = _tracker(arm, plan, meas, h, mode="shadow", **kw)
        for _k, fr in _frames(t, q):
            tr.process(fr)
        return tr
    strip = lambda r: {k: v for k, v in r.items() if k != "t"}             # noqa: E731
    a, b = run(), run(capture_offset_ms=0.0)
    assert [strip(r) for r in a.records] == [strip(r) for r in b.records]
    assert "capture_offset_ms" not in a.summary() and "capture_offset_ms" not in a.records[0]["t"]
    c = run(capture_offset_ms=50.0)
    r = next(x for x in c.records if x.get("filter"))
    assert r["t"]["capture_offset_ms"] == 50.0 and r["t"]["capture_used_ns"] == r["t"]["capture_ns"] - 50_000_000
    assert r["state"]["t_before_ns"] <= r["t"]["capture_used_ns"] <= r["state"]["t_after_ns"]
    assert r["decision"]["age_s"] == pytest.approx(0.30, abs=1e-6)        # processed 0.25 s after the stamp, +50 ms
    assert c.summary()["capture_offset_ms"] == 50.0
    for bad in (-1.0, 500.0, float("nan")):
        with pytest.raises(ValueError):
            run(capture_offset_ms=bad)


def test_device_clock_is_logged_beside_the_arrival_time_and_never_raises():
    from types import SimpleNamespace
    from crackvision import smooth_run as sr
    host = 1_794_990_547_000_000_000
    f = SimpleNamespace(color_timestamp=(host - 52_000_000) / 1e9, color_timestamp_domain="global_time",
                        depth_timestamp=(host - 52_000_000) / 1e9, depth_timestamp_domain="global_time",
                        color_frame_number=812)
    d = sr.device_clock(f, host)
    assert d["host_minus_color_ms"] == pytest.approx(52.0, abs=0.01) and d["color_domain"] == "global_time"
    hw = sr.device_clock(SimpleNamespace(color_timestamp=1234.5, color_timestamp_domain="hardware_clock"), host)
    assert "host_minus_color_ms" not in hw and hw["color_s"] == 1234.5
    assert sr.device_clock(SimpleNamespace(), host) is None

    class Broken:
        @property
        def color_timestamp(self):
            raise RuntimeError("no metadata")
    assert sr.device_clock(Broken(), host) is None


# ---- 2026-11-18 audit: the tracker never keeps the arm at the scan pose (P6); --trace-tracker-max-age-s (P7) --------

def test_a_refused_trace_stops_the_tracker_without_waiting_for_it(tmp_path):
    """The worker still warming up (here: 30 s) when the runner refuses the trace: the smooth run must go on to
    hold()/finish() at once, never write a correction after that, and record that it did not wait."""
    from crackvision import smooth_run as sr
    import threading

    class Poller:
        def __init__(self):
            self._stop, self.reads = threading.Event(), 0

        def stop(self):
            raise AssertionError("must not be joined")
    warm = threading.Event()
    inner = type("T", (), {"writer": object(), "summary": lambda self: {"counts": {"frames": 0, "on_trace": 0, "measured": 0},
                                                                         "written": 0, "latency_ms": {"median": None}}})()
    th = ttl.TrackerThread(inner, warmup=lambda: warm.wait(30.0))
    r = sr.Run.__new__(sr.Run)
    r.record, r.tracker, r.tracker_poller = {"events": [], "trace_frames": {"stopped": "the runner refused the trace segment"}}, th, Poller()
    r.t0_ns, r.viz = time.time_ns(), None
    t0 = time.monotonic()
    r.end_tracker_after_trace()
    assert time.monotonic() - t0 < 0.5
    assert r.tracker is None and inner.writer is None and r.record["trace_tracker"]["stopped_without_waiting"]
    assert r.record["trace_tracker"]["finished"] is False
    warm.set()
    th.th.join(2.0)
    assert not th.th.is_alive()                                         # the daemon worker ends by itself


def test_a_finished_trace_still_waits_for_the_last_frame():
    from crackvision import smooth_run as sr
    calls = []
    r = sr.Run.__new__(sr.Run)
    r.record, r.tracker = {"trace_frames": {"stopped": "trace done"}}, object()
    r.stop_tracker = lambda wait=True: calls.append(wait)
    r.end_tracker_after_trace()
    r.record["trace_frames"]["stopped"] = "the arm left the chain (mode park)"
    r.end_tracker_after_trace()
    assert calls == [True, False]


def test_max_age_is_refused_above_1_5_s_on_the_arm(monkeypatch):
    from crackvision import smooth_run as sr
    called = []
    monkeypatch.setattr(sr, "Run", lambda *a, **k: type("R", (), {"main": lambda self: called.append(1) or 0})())
    base = ["--case", "x", "--chain-dir", "/nonexistent/c", "--state-file", "/nonexistent/s", "--first", "/nonexistent/f",
            "--trace-tracker", "apply"]
    for bad in ("3", "1.51", "nan", "0", "-1"):
        assert sr.main(base + ["--trace-tracker-max-age-s", bad]) != 0, bad
    for bad in ("-5", "250", "nan"):
        assert sr.main(base + ["--trace-tracker-latency-ms", bad]) != 0, bad
    assert not called
    assert sr.main(base + ["--trace-tracker-max-age-s", "1.5"]) == 0
    assert sr.main(base + ["--trace-tracker-max-age-s", "3", "--sim-specimen", "0.29", "0", "90"]) == 0
    assert sr.main(base + ["--trace-tracker-latency-ms", "50"]) == 0
    assert len(called) == 3
