"""crackvision.crack_trace: scan pose, the settle detector on the runner's state file, trace planning, projection."""

from __future__ import annotations

import json
import logging
import os
import threading
import time
from pathlib import Path

import numpy as np
import pytest

from crackvision import crack_trace as ct
from crackvision import kinematics
from crackvision.arm_ik import ArmIK

LOG = logging.getLogger("test_crack_trace")
Q_SCAN = np.array([-0.023, -1.283, -1.136, 1.162, 0.006, 0.023])


def state(q, kind="trajectory", vel=0.0, mode="path", wall=None):
    return {"schema": ct.STATE_SCHEMA, "wall_time_ns": wall if wall is not None else time.time_ns(), "mode": mode,
            "seg": 1, "segment_kind": kind, "joint_names": [f"joint{i}" for i in range(1, 7)],
            "positions_rad": list(map(float, q)), "ref_rad": list(map(float, q)), "velocity_rad_s": [vel] * 6}


def test_scan_pose_looks_at_the_target_from_the_view_distance():
    target = np.array([0.30, 0.0, 0.0])
    q, info = ct.scan_pose(target, np.array([0, 0, 1.0]), 0.25)
    ik = ArmIK()
    _, T_opt = ct.camera_frames(kinematics.load_end_effector())
    T = ik.fk_frame(q, T_opt)
    np.testing.assert_allclose(T[:3, 3], target + [0, 0, 0.25], atol=1e-3)
    assert T[:3, 2] @ np.array([0, 0, -1.0]) > np.cos(np.radians(0.5))   # optical +z looks straight down
    assert info["gripper_link_z_m"] > ct.TIP_Z_MIN_M


def test_settled_needs_rest_at_the_scan_pose_inside_the_dwell():
    assert ct.settled([state(Q_SCAN)] * 3, Q_SCAN, 0.04, 0.05)
    assert not ct.settled([], Q_SCAN, 0.04, 0.05)
    assert not ct.settled([state(Q_SCAN, kind="approach")], Q_SCAN, 0.04, 0.05)
    assert not ct.settled([state(Q_SCAN, vel=0.2)], Q_SCAN, 0.04, 0.05)
    assert not ct.settled([state(Q_SCAN + 0.1)], Q_SCAN, 0.04, 0.05)
    assert not ct.settled([state(Q_SCAN), state(Q_SCAN + 0.01)], Q_SCAN, 0.04, 0.05)   # still creeping


def _publisher(path, script):
    def run():
        for s, dt in script:
            tmp = str(path) + ".tmp"
            with open(tmp, "w") as fh:
                json.dump(dict(s, wall_time_ns=time.time_ns()), fh)
            os.replace(tmp, path)
            time.sleep(dt)
    th = threading.Thread(target=run, daemon=True)
    th.start()
    return th


def test_wait_settled_returns_once_the_arm_rests(tmp_path):
    f = tmp_path / "arm_state.json"
    script = [(state(Q_SCAN * 0.5, kind="approach", vel=0.3), 0.02)] * 10 + [(state(Q_SCAN), 0.02)] * 60
    _publisher(f, script)
    s = ct.wait_settled(f, Q_SCAN, timeout_s=5, hold_s=0.3, poll_s=0.01)
    assert s["segment_kind"] == "trajectory"


def test_wait_settled_gives_up_when_the_arm_returns(tmp_path):
    f = tmp_path / "arm_state.json"
    _publisher(f, [(state(Q_SCAN * 0.5, kind="approach", vel=0.3), 0.02)] * 5
               + [(state(Q_SCAN * 0.5, kind="return", vel=0.3), 0.02)] * 20)
    with pytest.raises(TimeoutError, match="left the scan pose"):
        ct.wait_settled(f, Q_SCAN, timeout_s=5, hold_s=0.3, poll_s=0.01)


def test_wait_settled_times_out_without_a_state_file(tmp_path):
    with pytest.raises(TimeoutError):
        ct.wait_settled(tmp_path / "none.json", Q_SCAN, timeout_s=0.2, poll_s=0.01)


def _paths3d_line(z=0.0, n=60, sigma=0.005):
    ys = np.linspace(-0.05, 0.05, n)
    pts = np.stack([0.30 + 0.01 * np.sin(ys * 40), ys, np.full(n, z)], 1)
    wps = [{"phase": "trace", "surface_point_m": p.tolist(), "normal_base": [0, 0, 1.0],
            "sigma_along_normal_m": sigma} for p in pts]
    return {"components": [{"component_id": 0, "polylines": [{"kind": "main", "segments": [{"waypoints": wps}]}]}]}, pts


def _plan(doc, **kw):
    args = dict(hover_m=0.05, approach_m=0.04, trace_speed=0.02, transit_speed=0.04, max_tilt_deg=30.0,
                min_length_m=0.01, all_paths=False, max_segments=3, smooth=1, flat=True, speed_fraction=0.6, log=LOG)
    return ct.plan_trace(doc, **(args | kw))


def test_plan_trace_follows_the_crack_above_the_floor():
    doc, pts = _paths3d_line()
    t, q, plan = _plan(doc)
    seg = plan["segments"][0]
    np.testing.assert_allclose(np.array(seg["surface_points_m"]), pts, atol=1e-5)   # stored rounded to 0.01 mm
    assert seg["hover_m"] >= ct.TIP_Z_MIN_M                    # on the table, the floor sets the hover
    ik = ArmIK()
    tips = np.array([ik.fk(qq)[:3, 3] for qq in q])
    d = np.linalg.norm(tips[:, None, :] - np.array(seg["tool_points_m"])[None], axis=2).min(axis=0)
    assert d.max() < 0.002                                     # every planned tool point is visited
    assert plan["report"]["min_gripper_z_m"] >= ct.TIP_Z_MIN_M - 0.005
    assert max(plan["report"]["peak_speed_fraction_of_cap"]) <= 0.6 + 1e-6


def test_hover_covers_three_sigma_of_the_calibration_uncertainty():
    doc, _ = _paths3d_line(z=0.10, sigma=0.03)                  # a raised surface: the floor does not bind
    _, _, plan = _plan(doc, hover_m=0.02)
    assert plan["segments"][0]["hover_m"] >= 0.09 - 1e-9


def test_short_cracks_are_skipped():
    doc, _ = _paths3d_line()
    with pytest.raises(ct.IKError, match="no crack segment"):
        _plan(doc, min_length_m=0.5)


def test_tilted_leans_away_from_the_base():
    d = ct.tilted(np.array([0, 0, 1.0]), np.array([0.3, 0.0, 0.0]), 20)
    assert d[2] == pytest.approx(-np.cos(np.radians(20)))
    assert d[0] == pytest.approx(np.sin(np.radians(20)))
    np.testing.assert_allclose(ct.tilted(np.array([0, 0, 1.0]), np.array([0.3, 0, 0]), 0), [0, 0, -1])


def test_project_inverts_a_pinhole():
    T = np.eye(4)
    intr = {"fx": 400.0, "fy": 400.0, "ppx": 320.0, "ppy": 240.0}
    uv = ct.project(T, intr, np.array([[0.1, -0.05, 0.5]]))
    np.testing.assert_allclose(uv[0], [320 + 400 * 0.2, 240 - 400 * 0.1])


def test_locate_crack_lifts_the_centroid_with_the_surface_depth_and_the_pose():
    h, w = 480, 848
    mask = np.zeros((h, w), np.uint8)
    mask[200:204, 300:500] = 1                                   # a 200 x 4 px crack, centred at (399.5, 201.5)
    depth = np.full((h, w), 2500, np.uint16)                     # 0.25 m at 1e-4 m / unit
    T = np.eye(4)
    T[:3, 3] = [0.3, 0.0, 0.25]
    T[:3, :3] = np.array([[0, -1, 0], [-1, 0, 0], [0, 0, -1.0]])   # optical z looks down
    intr = {"fx": 436.0, "fy": 436.0, "ppx": 424.0, "ppy": 240.0}
    r = ct.locate_crack(mask, depth, 1e-4, intr, T)
    assert r["depth_m"] == pytest.approx(0.25)
    u, v = 399.5, 201.5
    expect = T @ np.array([(u - 424) / 436 * 0.25, (v - 240) / 436 * 0.25, 0.25, 1.0])
    np.testing.assert_allclose(r["target_base_m"], expect[:3].round(4), atol=1e-4)
    assert abs(r["target_base_m"][2]) < 1e-3 and not r["touches_border"]
    assert r["extent_base_m"] == pytest.approx(200 / 436 * 0.25, rel=0.02)


def test_locate_crack_flags_the_border_and_refuses_tiny_or_depthless_cracks():
    h, w = 480, 848
    depth = np.full((h, w), 2500, np.uint16)
    intr = {"fx": 436.0, "fy": 436.0, "ppx": 424.0, "ppy": 240.0}
    edge = np.zeros((h, w), np.uint8)
    edge[200:204, 0:200] = 1
    assert ct.locate_crack(edge, depth, 1e-4, intr, np.eye(4))["touches_border"]
    tiny = np.zeros((h, w), np.uint8)
    tiny[200:202, 300:310] = 1
    assert ct.locate_crack(tiny, depth, 1e-4, intr, np.eye(4)) is None
    mid = np.zeros((h, w), np.uint8)
    mid[200:204, 300:500] = 1
    assert ct.locate_crack(mid, np.zeros((h, w), np.uint16), 1e-4, intr, np.eye(4)) is None


def test_plan_search_stops_are_continuous_clear_and_rest_where_they_say():
    t, q, stops = ct.plan_search([0.26, 0.36], [-0.15, 0.0, 0.15], 0.25, 3.0)
    assert len(stops) == 6
    assert np.all(np.diff(t) > 0)
    v = np.abs(np.diff(q, axis=0)) / np.diff(t)[:, None]
    assert (v <= 0.6 * np.array([0.6, 0.6, 0.6, 1.2, 1.2, 1.2]) + 1e-6).all()
    assert np.abs(np.diff(q, axis=0)).max() < 0.1               # no jump between samples (the stop pose = leg arrival)
    for s in stops:
        i = np.searchsorted(t, 0.5 * (s["t0"] + s["t1"]))
        np.testing.assert_allclose(q[i], s["q"], atol=1e-9)     # at rest at the stop's pose for the whole dwell
        assert s["t1"] - s["t0"] == pytest.approx(3.0, abs=0.06)


def test_plan_search_refuses_an_unreachable_area():
    with pytest.raises(ct.IKError, match="reachable"):
        ct.plan_search([1.2, 1.4], [0.0, 0.1], 0.25, 2.0)


def test_render_view_puts_the_print_on_the_plane_with_exact_depth():
    ik = ArmIK()
    q, _ = ct.scan_pose(np.array([0.30, 0.0, 0.0]), np.array([0, 0, 1.0]), 0.25, ik)
    ci = {"width": 848, "height": 480, "fx": 436.0, "fy": 436.0, "ppx": 424.0, "ppy": 240.0}
    photo = np.full((100, 200, 3), 50, np.uint8)
    rgb, depth, cov = ct.render_view(photo, q, ci, 1e-4, np.array([0.30, 0.0, 0.0]), np.array([0, 0, 1.0]), 0.20, ik)
    assert 0.1 < cov < 0.3 and rgb.shape == (480, 848, 3)
    assert abs(int(depth[240, 424]) * 1e-4 - 0.25) < 0.01


def test_read_state_ignores_a_state_file_older_than_the_capture_start(tmp_path):
    """audit 2026-10-29 item 3: a stale arm_state.json from an earlier run is never taken for the pose now."""
    f = tmp_path / "arm_state.json"
    old = time.time_ns() - 60 * 10**9
    f.write_text(json.dumps(state(Q_SCAN, wall=old)))
    os.utime(f, ns=(old, old))
    t_start = time.time_ns()
    assert ct.read_state(f) is not None                       # without a start time: as before
    assert ct.read_state(f, t_start) is None                  # older mtime -> ignored
    f.write_text(json.dumps(state(Q_SCAN, wall=old)))         # fresh mtime but an old timestamp inside -> ignored
    assert ct.read_state(f, t_start) is None
    t0 = time.time_ns()                                       # capture starts, then the runner writes a state whose
    f.write_text(json.dumps(state(Q_SCAN)))                   # mtime sits a few ms BEHIND the wall clock (the fs clock
    os.utime(f, ns=(t0 - 5 * 10**6, t0 - 5 * 10**6))          # lags ~1 ms, measured 2026-10-29) -> still used
    assert ct.read_state(f, t0) is not None
    f.write_text(json.dumps(state(Q_SCAN)))                   # fresh file, fresh timestamp -> used
    assert ct.read_state(f, t_start) is not None


def test_wait_settled_does_not_settle_on_a_stale_state_file(tmp_path):
    f = tmp_path / "arm_state.json"
    old = time.time_ns() - 60 * 10**9
    f.write_text(json.dumps(state(Q_SCAN, mode="final_hold", wall=old)))   # the end of an earlier run
    os.utime(f, ns=(old, old))
    with pytest.raises(TimeoutError, match="left the scan pose"):            # read as now: wrong
        ct.wait_settled(f, Q_SCAN, timeout_s=0.4, hold_s=0.3, poll_s=0.01)
    with pytest.raises(TimeoutError, match="did not settle"):                # ignored: keeps waiting
        ct.wait_settled(f, Q_SCAN, timeout_s=0.4, hold_s=0.3, poll_s=0.01, not_before_ns=time.time_ns())


# ---- 2026-11-10 readiness fixes: gravity sag, missed stops, camera dropouts, stale first frame, ready marker ------

def sagging(q, sag, **kw):
    """The runner's reference rests on q while J2 hangs `sag` rad under it (2026-10-30: 43.0 and 80.6 mrad)."""
    s = state(np.asarray(q) + np.array([0, sag, 0, 0, 0, 0]), **kw)
    s["ref_rad"] = list(map(float, q))
    return s


def test_a_sagging_joint_still_counts_as_settled_while_the_reference_rests_on_the_pose():
    assert ct.settled([sagging(Q_SCAN, 0.0806)] * 3, Q_SCAN, 0.04, 0.05)          # the stop skipped on 2026-10-30
    assert not ct.settled([sagging(Q_SCAN, 0.13)] * 3, Q_SCAN, 0.04, 0.05)        # beyond what the runner allows
    moving_ref = sagging(Q_SCAN, 0.0)
    moving_ref["ref_rad"][0] += 0.05                                              # the reference is elsewhere
    assert not ct.settled([moving_ref] * 3, Q_SCAN, 0.04, 0.05)
    old = sagging(Q_SCAN, 0.0806)
    del old["ref_rad"]                                                            # an older runner: the old limit
    assert not ct.settled([old] * 3, Q_SCAN, 0.04, 0.05)
    assert not ct.settled([sagging(Q_SCAN, 0.08, vel=0.2)] * 3, Q_SCAN, 0.04, 0.05)


def test_wait_settled_accepts_the_sag_and_says_when_a_stop_was_passed(tmp_path):
    f = tmp_path / "arm_state.json"
    _publisher(f, [(sagging(Q_SCAN, 0.0806), 0.02)] * 60)
    assert ct.wait_settled(f, Q_SCAN, timeout_s=5, tol_rad=0.05, hold_s=0.3, poll_s=0.01)["segment_kind"] == "trajectory"
    g = tmp_path / "arm_state2.json"
    later = Q_SCAN + 0.3
    _publisher(g, [(state(later), 0.02)] * 60)
    t0 = time.monotonic()
    with pytest.raises(ct.StopPassed):
        ct.wait_settled(g, Q_SCAN, timeout_s=5, hold_s=0.3, poll_s=0.01, later=[Q_SCAN + 0.6, later])
    assert time.monotonic() - t0 < 1.0                                            # at once, not at the timeout


def test_the_timeout_counts_from_the_start_of_the_run_when_asked(tmp_path):
    f = tmp_path / "arm_state.json"
    hold = state(Q_SCAN * 0, kind=None, mode="hold")                              # the operator has not pressed Enter
    _publisher(f, [(hold, 0.02)] * 30 + [(state(Q_SCAN), 0.02)] * 60)
    with pytest.raises(TimeoutError):
        ct.wait_settled(f, Q_SCAN, timeout_s=0.3, hold_s=0.2, poll_s=0.01)
    g = tmp_path / "arm_state2.json"
    _publisher(g, [(hold, 0.02)] * 30 + [(state(Q_SCAN), 0.02)] * 60)
    assert ct.wait_settled(g, Q_SCAN, timeout_s=0.3, hold_s=0.2, poll_s=0.01, start_wait_s=5.0)


class _ScriptedCam:
    def __init__(self, script):
        self.script, self.closed, self.last_error = list(script), False, "unplugged"

    def read(self, timeout_s=1.0):
        return self.script.pop(0) if self.script else None


def test_read_burst_returns_what_came_and_never_raises():
    assert ct.read_burst(_ScriptedCam(["a", None, "b", "c"]), 3) == ["a", "b", "c"]
    assert ct.read_burst(_ScriptedCam(["a", None, None]), 3, timeout_s=0.2) == ["a"]


def _capture_args(tmp_path, scan, state_file, **kw):
    import argparse
    base = dict(scan=scan, case="t1", state_file=state_file, timeout_s=5.0, burst=6, no_filter=True, tta=False, replay=None,
                serial=None, width=None, height=None, fps=None, warmup=3, hd=False, dry_run=False, quiet=True,
                ready_file=tmp_path / "capture.ready")
    return argparse.Namespace(**(base | kw))


def _live_capture(tmp_project, tmp_path, monkeypatch, rs):
    from crackvision import d405_live as dl
    monkeypatch.setattr(dl, "_import_rs", lambda: rs)
    seen = {}

    def fake_perception(cfg, case_id, src, quiet=True):
        (cfg.root / "data" / "paths").mkdir(parents=True, exist_ok=True)
        (cfg.root / "data" / "paths" / f"{case_id}_paths.json").write_text(json.dumps({"components": [{}]}))
        seen["src"] = src
        return 0

    monkeypatch.setattr(ct, "run_perception", fake_perception)
    scan = tmp_path / "scan.json"
    scan.write_text(json.dumps({"scan": {"q_rad": Q_SCAN.tolist()}}))
    f = tmp_path / "arm_state.json"
    _publisher(f, [(sagging(Q_SCAN, 0.06), 0.02)] * 400)                           # rests there, sagging 60 mrad
    rc = ct.cmd_capture(tmp_project, _capture_args(tmp_path, scan, f), LOG)
    rec = tmp_project.root / "data" / "camera" / "t1" / "crack_trace_capture.json"
    return rc, (json.loads(rec.read_text()) if rec.exists() else None)


def test_live_scan_capture_flushes_old_frames_and_marks_ready(tmp_project, tmp_path, monkeypatch):
    from fake_rs import FakeRS
    rs = FakeRS()
    rc, rec = _live_capture(tmp_project, tmp_path, monkeypatch, rs)
    assert rc == 0 and rec is not None
    assert json.loads((tmp_path / "capture.ready").read_text())["ready"] == "capture"
    # warm-up 3 + the frame taken at open + FLUSH_FRAMES - 1 more are gone before the burst's 6 frames
    assert rs.pipelines[0].n == 3 + ct.FLUSH_FRAMES + 6
    assert abs(rec["state"]["positions_rad"][1] - (Q_SCAN[1] + 0.06)) < 1e-6        # the MEASURED pose is what is kept


def test_live_scan_capture_survives_the_cable_falling_out_mid_burst(tmp_project, tmp_path, monkeypatch):
    from fake_rs import FakeRS

    class DiesOnce(FakeRS):
        def pipeline(self):
            if self.pipelines:
                self.dead_after = None                                             # the reseated cable holds
            return super().pipeline()

    rs = DiesOnce(dead_after=3 + ct.FLUSH_FRAMES + 2)                              # two frames into the burst
    rc, rec = _live_capture(tmp_project, tmp_path, monkeypatch, rs)
    assert rc == 0 and rec is not None
    assert len(rs.pipelines) == 2 and rs.pipelines[1].n >= 6


def test_scan_capture_without_a_camera_stops_before_ready(tmp_project, tmp_path, monkeypatch):
    from crackvision import d405_live as dl
    from fake_rs import FakeRS
    monkeypatch.setattr(dl, "_import_rs", lambda: FakeRS(devices=[]))
    scan = tmp_path / "scan.json"
    scan.write_text(json.dumps({"scan": {"q_rad": Q_SCAN.tolist()}}))
    rc = ct.cmd_capture(tmp_project, _capture_args(tmp_path, scan, tmp_path / "arm_state.json"), LOG)
    assert rc == ct.EXIT_PRECONDITION
    assert not (tmp_path / "capture.ready").exists()                               # the script will not start the arm


# ---- 2026-11-17: optional reverse / tilts arguments of plan_trace (defaults reproduce today's output) ----------------

def test_plan_trace_defaults_still_reproduce_the_recorded_spec07_trace(monkeypatch):
    """data/crack_trace/spec07_smooth/seg_004.json was made by the planner before reverse/tilts existed (it played on the
    arm on 2026-11-15, with the hand-eye end-effector file of that day, not the CAD pin the tests use); the default call
    must still give it."""
    root = Path(__file__).resolve().parents[1] / "data"
    ee = root.parent / "config" / "robot" / "end_effector.handeye_20261115.yaml"
    if not ee.exists():
        pytest.skip("hand-eye end-effector file not present")
    monkeypatch.setenv("CRACKVISION_END_EFFECTOR", str(ee))
    f_doc, f_prev, f_seg = (root / "paths3d" / "spec07_paths3d.json", root / "crack_trace" / "spec07_smooth" / "seg_003.json",
                            root / "crack_trace" / "spec07_smooth" / "seg_004.json")
    if not (f_doc.exists() and f_prev.exists() and f_seg.exists()):
        pytest.skip("spec07 recorded files not present")
    q_start = np.array(json.loads(f_prev.read_text())["points"][-1]["positions"])
    t, q, plan = ct.plan_trace(json.loads(f_doc.read_text()), hover_m=0.045, approach_m=0.04, trace_speed=0.02,
                               transit_speed=0.05, max_tilt_deg=30.0, min_length_m=0.01, all_paths=False, max_segments=1,
                               smooth=5, flat=True, speed_fraction=0.6, log=LOG, component=0, q_start=q_start, sigma_k=2.0)
    rec = json.loads(f_seg.read_text())["points"]
    np.testing.assert_allclose(q, np.array([p["positions"] for p in rec]), atol=2e-6)
    np.testing.assert_allclose(t, np.array([p["t_s"] for p in rec]), atol=1e-4)
    t2, q2, plan2 = ct.plan_trace(json.loads(f_doc.read_text()), hover_m=0.045, approach_m=0.04, trace_speed=0.02,
                                  transit_speed=0.05, max_tilt_deg=30.0, min_length_m=0.01, all_paths=False, max_segments=1,
                                  smooth=5, flat=True, speed_fraction=0.6, log=LOG, component=0, q_start=q_start,
                                  sigma_k=2.0, reverse=False, tilts=None)
    assert np.array_equal(q, q2) and np.array_equal(t, t2) and plan["segments"] == plan2["segments"]


def test_reverse_traces_the_crack_from_its_other_end():
    doc, pts = _paths3d_line()
    _, _, base = _plan(doc)
    _, _, rev = _plan(doc, reverse=True)
    a, b = base["segments"][0], rev["segments"][0]
    np.testing.assert_allclose(np.array(b["surface_points_m"]), np.array(a["surface_points_m"])[::-1], atol=2e-5)
    np.testing.assert_allclose(np.array(b["tool_points_m"]), np.array(a["tool_points_m"])[::-1], atol=2e-5)
    assert b["hover_m"] == a["hover_m"] and b["length_m"] == a["length_m"]


def test_tilts_forces_the_tool_tilt_and_reports_why_it_failed():
    doc, _ = _paths3d_line()
    _, _, base = _plan(doc)
    assert base["segments"][0]["tilt_deg"] == 0.0               # today's order: 0 first
    t0, q0, p0 = _plan(doc, tilts=[0.0])
    t1, q1, _ = _plan(doc)
    assert np.array_equal(q0, q1) and np.array_equal(t0, t1)    # forcing the tilt that wins anyway changes nothing
    _, _, p20 = _plan(doc, tilts=[20.0])
    assert p20["segments"][0]["tilt_deg"] == 20.0
    with pytest.raises(ct.IKError, match=r"cannot be traced at tilt \[85.0\] deg: "):
        _plan(doc, tilts=[85.0])


# ---- 2026-11-18 audit P2: the plate plane of a nearly straight crack -------------------------------------------------

def _straight_noisy(seed=103, wiggle_mm=0.5, yaw_deg=100.0, n=80, length=0.10):
    """A 100 mm crack that is nearly straight (0.5 mm wiggle) with depth-like scatter (0.2 mm sideways, 0.3 mm
    along z): the crack-only plane fit tilts by ~10-20 deg about the crack's axis. Depth normals straight up."""
    rng = np.random.default_rng(seed)
    s = np.linspace(-length / 2, length / 2, n)
    th = np.radians(yaw_deg)
    d, side = np.array([np.cos(th), np.sin(th), 0.0]), np.array([-np.sin(th), np.cos(th), 0.0])
    u = np.linspace(-1, 1, n)
    pts = (np.array([0.28, 0.0, 0.015]) + np.outer(s, d)
           + np.outer(wiggle_mm / 1000 * np.sin(2.5 * u + 1.0) + rng.normal(0, 0.0002, n), side))
    pts[:, 2] += rng.normal(0, 0.0003, n)
    wps = [{"phase": "trace", "surface_point_m": p.tolist(), "normal_base": [0, 0, 1.0],
            "sigma_along_normal_m": 0.005} for p in pts]
    return {"components": [{"component_id": 1, "polylines": [{"kind": "main", "segments": [{"waypoints": wps}]}]}]}, pts


def test_a_nearly_straight_crack_takes_the_depth_surface_normal_and_the_tracker_uses_it(monkeypatch, caplog):
    from crackvision import trace_tracker as tt
    doc, pts = _straight_noisy()
    thin, noisy = ct._plane_conditioning(pts)
    assert thin < ct.PLANE_FIT_THIN and noisy > ct.PLANE_FIT_NOISY
    _, n_fit, _ = ct._plane_fit(pts, np.array([0, 0, 1.0]))
    assert np.degrees(np.arccos(n_fit[2])) > 5.0                         # the crack-only fit is off
    kw = dict(hover_m=0.045, approach_m=0.04, trace_speed=0.02, transit_speed=0.05, max_tilt_deg=30.0,
              min_length_m=0.01, all_paths=False, max_segments=1, smooth=5, flat=True, speed_fraction=0.6)
    with caplog.at_level(logging.WARNING, logger=LOG.name):
        t, q, plan = ct.plan_trace(doc, log=LOG, **kw)
    assert sum("mean depth-surface normal" in r.getMessage() for r in caplog.records) == 1
    s0 = plan["segments"][0]
    np.testing.assert_allclose(s0["plane_normal"], [0, 0, 1.0], atol=1e-12)
    assert s0["plane_fallback"]["normal_from"] == "depth_surface_mean" and s0["plane_fallback"]["angle_to_fit_deg"] > 5
    ik = ArmIK()
    tips = np.array([ik.fk(qq)[:3, 3] for qq in q])
    on = (np.abs((tips[:, :2] - pts.mean(0)[:2]) @ (pts[-1, :2] - pts[0, :2]) / np.linalg.norm(pts[-1, :2] - pts[0, :2])) < 0.03) \
        & (np.abs(tips[:, 2] - 0.015 - s0["hover_m"]) < 0.02)
    assert on.sum() > 20
    side = np.array([np.min(np.linalg.norm(pts[:, :2] - p[:2], axis=1)) for p in tips[on]]) * 1000
    assert np.median(side) < 1.0                                          # on the crack, not 2-20 mm beside it
    assert np.abs(tips[on, 2] - 0.015 - s0["hover_m"]).max() < 0.0005     # at the hover height
    P = tt.PlannedTrace.from_smooth_run({"trace": {"segments": [{k: v for k, v in s0.items() if k != "tool_points_m"}]}})
    np.testing.assert_allclose(P.normal, s0["plane_normal"], atol=1e-12)  # the tracker's plane = the planner's
    assert np.median([P.locate(p)["distance_m"] for p in tips[on]]) < 1e-4
    # the same crack with the gates off: the old crack-only fit (and no extra key)
    monkeypatch.setattr(ct, "PLANE_FIT_THIN", -1.0)
    _, _, old = ct.plan_trace(doc, log=LOG, **kw)
    assert "plane_normal" not in old["segments"][0] and "plane_fallback" not in old["segments"][0]


def test_a_well_conditioned_crack_plans_exactly_as_before(monkeypatch):
    """The default branch: the record has no new key, and the trajectory is bit-identical with the gates off (the
    pre-2026-11-18 code path); the tracker refits the plane as before."""
    from crackvision import trace_tracker as tt
    doc, pts = _paths3d_line()
    noisy = [dict(w, surface_point_m=(np.asarray(w["surface_point_m"]) + [0.01 * np.sin(k / 9.5), 0, 3e-4 * np.sin(13 * k)]).tolist())
             for k, w in enumerate(doc["components"][0]["polylines"][0]["segments"][0]["waypoints"])]
    doc["components"][0]["polylines"][0]["segments"][0]["waypoints"] = noisy
    assert ct._plane_conditioning(np.array([w["surface_point_m"] for w in noisy]))[0] > ct.PLANE_FIT_THIN
    t, q, plan = _plan(doc)
    monkeypatch.setattr(ct, "PLANE_FIT_THIN", -1.0)
    t0, q0, plan0 = _plan(doc)
    assert np.array_equal(t, t0) and np.array_equal(q, q0) and plan == plan0
    assert "plane_normal" not in plan["segments"][0]
    s0 = plan["segments"][0]
    p = np.asarray(s0["surface_points_m"])
    n = np.linalg.svd(p - p.mean(0))[2][2]
    np.testing.assert_allclose(tt.PlannedTrace.from_smooth_run({"trace": {"segments": [s0]}}).normal, n if n[2] > 0 else -n)


def test_every_recorded_paths3d_segment_keeps_the_crack_only_fit():
    """The gates were chosen so that no recorded segment (real or rendered) passes both: their trajectories stay
    bit-identical (docs/perception/TRACE_TRACKER.md, 'Plate plane')."""
    root = Path(__file__).resolve().parents[1] / "data" / "paths3d"
    files = sorted(root.glob("*_paths3d.json"))
    if not files:
        pytest.skip("no recorded paths3d documents")
    n = 0
    for f in files:
        doc = json.loads(f.read_text())
        for s in ct.crack_segments(doc, 0.01, True) if "components" in doc else []:
            thin, noisy = ct._plane_conditioning(s["points"])
            assert not (thin < ct.PLANE_FIT_THIN and noisy > ct.PLANE_FIT_NOISY), (f.name, thin, noisy)
            n += 1
    assert n >= 50
