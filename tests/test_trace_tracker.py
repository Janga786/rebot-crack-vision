"""crackvision.trace_tracker: signed tool-to-crack geometry, the crack-only measurement and its variance, the bias
Kalman filter, the shadow closed-loop arithmetic, the encoder part, and one real frame (no model checkpoint)."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from crackvision import trace_tracker as tt

REPO = Path(__file__).resolve().parents[1]


def line(a, b, n=200):
    a, b = np.asarray(a, float), np.asarray(b, float)
    return a + (b - a) * np.linspace(0, 1, n)[:, None]


# ---- geometry -------------------------------------------------------------------------------------------------

def test_sign_convention_on_a_straight_crack():
    poly = line([0, 0, 0], [100, 0, 0])
    g = tt.tool_to_crack([30, 2, 40], [0, 0, 0], [0, 0, 1], poly)
    assert g.cross_track == pytest.approx(2.0) and g.height == pytest.approx(40.0) and g.arc == pytest.approx(30.0)
    assert np.allclose(g.left, [0, 1, 0]) and g.along_gap == 0.0 and not g.reversed
    # travelling the other way: the same tip is now RIGHT of the crack, and the arc counts from the other end
    g2 = tt.tool_to_crack([30, 2, 40], [0, 0, 0], [0, 0, 1], poly, travel_dir=[-1, 0, 0])
    assert g2.cross_track == pytest.approx(-2.0) and g2.arc == pytest.approx(70.0) and g2.reversed
    # a tip below the plane has a negative height; the foot is the same
    g3 = tt.tool_to_crack([30, -3, -5], [0, 0, 0], [0, 0, 1], poly)
    assert g3.height == pytest.approx(-5.0) and g3.cross_track == pytest.approx(-3.0)


def test_geometry_is_frame_independent():
    poly = line([0, 0, 0], [80, 10, 0])
    tip = np.array([40, 9, 35.0])
    g = tt.tool_to_crack(tip, [0, 0, 0], [0, 0, 1], poly, [1, 0, 0])
    R = Rotation.from_euler("xyz", [20, -35, 70], degrees=True).as_matrix()
    t = np.array([0.1, -3.0, 250.0])
    tr = lambda p: (R @ np.asarray(p, float).T).T + t       # noqa: E731
    g2 = tt.tool_to_crack(tr(tip), tr([0, 0, 0]), R @ [0, 0, 1], tr(poly), R @ [1, 0, 0])
    assert g2.cross_track == pytest.approx(g.cross_track, abs=1e-9) and g2.height == pytest.approx(g.height, abs=1e-9)
    assert g2.arc == pytest.approx(g.arc, abs=1e-9)


def test_polyline_off_the_plane_is_projected_onto_it():
    poly = line([0, 0, 5], [100, 0, 5])               # 5 above the plane (e.g. lifted with a different plane)
    g = tt.tool_to_crack([50, -4, 30], [0, 0, 0], [0, 0, 1], poly)
    assert g.cross_track == pytest.approx(-4.0) and g.height == pytest.approx(30.0)


def test_curved_crack_sign_and_arc():
    th = np.linspace(-np.pi / 2, 0, 400)               # quarter circle, radius 50, centre (0, 50): travel = CCW
    poly = np.column_stack([50 * np.cos(th), 50 + 50 * np.sin(th), np.zeros_like(th)])
    # a tip 3 mm inside the circle (toward the centre) at 30 deg along: inside = left for a CCW travel
    a = -np.pi / 2 + np.radians(30)
    tip = np.array([47 * np.cos(a), 50 + 47 * np.sin(a), 20.0])
    g = tt.tool_to_crack(tip, [0, 0, 0], [0, 0, 1], poly, tangent_window=2.0)
    assert g.cross_track == pytest.approx(3.0, abs=0.02)
    assert g.arc == pytest.approx(50 * np.radians(30), abs=0.1)
    assert g.curvature == pytest.approx(1 / 50, rel=0.05)


def test_on_a_jagged_crack_the_offset_is_the_signed_distance():
    x = np.arange(0, 60.0, 0.5)
    poly = np.column_stack([x, 0.6 * (np.arange(len(x)) % 2), np.zeros_like(x)])     # zig-zag, 0.5 mm steps
    for tip in ([20.2, 4.0, 30.0], [33.7, -3.0, 30.0]):
        g = tt.tool_to_crack(tip, [0, 0, 0], [0, 0, 1], poly)
        _, _, _, d = tt.nearest_on_polyline(poly, np.array(tip[:2] + [0.0]))
        assert abs(g.cross_track) == pytest.approx(d) and np.sign(g.cross_track) == np.sign(tip[1])


def test_past_the_end_is_extrapolated_along_the_end_tangent():
    poly = line([0, 0, 0], [50, 0, 0])
    g = tt.tool_to_crack([62, -1.5, 30], [0, 0, 0], [0, 0, 1], poly)
    assert g.along_gap == pytest.approx(12.0) and g.cross_track == pytest.approx(-1.5)
    assert g.arc == pytest.approx(50.0)
    g0 = tt.tool_to_crack([-7, 2, 30], [0, 0, 0], [0, 0, 1], poly)
    assert g0.along_gap == pytest.approx(7.0) and g0.cross_track == pytest.approx(2.0) and g0.arc == 0.0


# ---- the crack-only measurement --------------------------------------------------------------------------------

def cam_piece(a_mm, b_mm, n=120, normal=(0, 0, -1), group=0, label="p"):
    pts = line(a_mm, b_mm, n)
    return tt.CrackPiece(points_mm=pts, normals=np.tile(np.asarray(normal, float), (n, 1)),
                         plane_rms_mm=np.full(n, 0.2), band_points=np.full(n, 400.0), label=label, group=group)


def test_measurement_on_a_plane_facing_the_camera():
    # camera frame: plate 180 mm away (z), normal toward the camera (-z); crack along camera +x
    pc = cam_piece([-40, 30, 180], [40, 30, 180])
    tip = np.array([0.0, 27.0, 140.0]) / 1000          # 40 mm above the plate, 3 mm toward -y of the crack
    m = tt.measure_crack_only(tip, [pc], fx=436.0, travel_dir_cam=[1, 0, 0])
    assert m.ok and m.height_mm == pytest.approx(40.0, abs=1e-6)
    # n = -z, t = +x: left = n x t = -y; the tip is 3 mm toward -y -> +3 (left)
    assert m.cross_track_mm == pytest.approx(3.0, abs=1e-6)
    assert 0.3 < np.sqrt(m.var_ct) < 1.5 and 0.3 < np.sqrt(m.var_h) < 1.5
    assert m.terms_ct["extrapolation"] == 0 and m.terms_ct["branch"] == 0
    m2 = tt.measure_crack_only(tip, [pc], fx=436.0, travel_dir_cam=[-1, 0, 0])
    assert m2.cross_track_mm == pytest.approx(-3.0, abs=1e-6)


def test_the_nearest_branch_wins_and_a_close_second_one_adds_variance():
    main = cam_piece([-40, 30, 180], [40, 30, 180], group=0, label="main")
    far = cam_piece([-40, 45, 180], [40, 45, 180], group=1, label="far")          # 15 mm away
    near2 = cam_piece([-40, 25, 180], [40, 25, 180], group=1, label="near2")      # 2 mm away on the other side
    tip = np.array([0.0, 27.0, 140.0]) / 1000
    m1 = tt.measure_crack_only(tip, [far, main], fx=436.0, travel_dir_cam=[1, 0, 0])
    assert m1.piece.startswith("main") and m1.terms_ct["branch"] == 0
    m2 = tt.measure_crack_only(tip, [near2, main, far], fx=436.0, travel_dir_cam=[1, 0, 0])
    assert m2.piece.startswith("near2") and m2.cross_track_mm == pytest.approx(-2.0, abs=1e-6)
    assert m2.terms_ct["branch"] > 5.0                  # the 3 mm main is almost as near: (5 mm apart)^2 x weight
    assert m2.var_ct > m1.var_ct + 5.0


def test_variance_grows_with_the_hidden_gap_and_the_range():
    tip = np.array([0.0, 27.0, 140.0]) / 1000
    full = tt.measure_crack_only(tip, [cam_piece([-40, 30, 180], [40, 30, 180])], fx=436.0, travel_dir_cam=[1, 0, 0])
    short = tt.measure_crack_only(tip, [cam_piece([-40, 30, 180], [-8, 30, 180])], fx=436.0, travel_dir_cam=[1, 0, 0])
    assert short.ok and short.gap_mm == pytest.approx(8.0) and short.cross_track_mm == pytest.approx(3.0, abs=1e-6)
    assert short.var_ct > full.var_ct and short.terms_ct["extrapolation"] > 0
    assert short.var_h > full.var_h                       # the plane is used farther from where it was fitted
    farther = tt.measure_crack_only(np.array([0.0, 27.0, 240.0]) / 1000,
                                    [cam_piece([-40, 30, 280], [40, 30, 280])], fx=436.0, travel_dir_cam=[1, 0, 0])
    assert farther.terms_ct["pixel"] > full.terms_ct["pixel"] and farther.var_h_sys > full.var_h_sys > 0
    assert full.var_h_sys == pytest.approx((0.005 * np.hypot(30, 180)) ** 2, rel=1e-3)   # range-scale: apart from var_h
    gone = tt.measure_crack_only(tip, [cam_piece([-40, 30, 180], [-25, 30, 180])], fx=436.0, travel_dir_cam=[1, 0, 0])
    assert not gone.ok and "past the visible end" in gone.why
    off = tt.measure_crack_only(tip, [cam_piece([-40, 60, 180], [40, 60, 180])], fx=436.0)
    assert not off.ok and "from the foot point" in off.why
    assert not tt.measure_crack_only(tip, [], fx=436.0).ok


def test_oblique_view_moves_the_crack_with_a_range_error():
    """A plane offset moves the crack point along its (oblique) view ray: the cross-track term follows r.left."""
    tip = np.array([0.0, 27.0, 140.0]) / 1000
    across = tt.measure_crack_only(tip, [cam_piece([-40, 30, 180], [40, 30, 180])], fx=436.0)       # ray has y
    along = tt.measure_crack_only(np.array([27.0, 0.0, 140.0]) / 1000,
                                  [cam_piece([30, -40, 180], [30, 40, 180])], fx=436.0)              # same, rotated
    assert across.terms_ct["plane_offset"] == pytest.approx(along.terms_ct["plane_offset"], rel=1e-6)
    centred = tt.measure_crack_only(np.array([0.0, -3.0, 140.0]) / 1000,
                                    [cam_piece([-40, 0, 180], [40, 0, 180])], fx=436.0)             # ray along z
    assert centred.terms_ct["plane_offset"] < 1e-6 < across.terms_ct["plane_offset"]


def test_pieces_from_lift_splits_at_invalid_runs():
    n = 30
    pts = np.column_stack([np.linspace(0, 0.03, n), np.zeros(n), np.full(n, 0.18)])
    valid = np.ones(n, bool)
    valid[10:13] = False
    valid[28] = False
    pcs = tt.pieces_from_lift(pts, np.tile([0, 0, -1.0], (n, 1)), valid, np.full(n, 2e-4), np.full(n, 100))
    assert [len(p.points_mm) for p in pcs] == [10, 15]
    assert pcs[0].points_mm[0, 2] == pytest.approx(180.0) and pcs[0].plane_rms_mm[0] == pytest.approx(0.2)


# ---- the Kalman filter -----------------------------------------------------------------------------------------

def seq(K, bias, sigma, rng, joint=None):
    joint = np.zeros((K, 2)) if joint is None else joint
    m = joint + bias + rng.normal(0, sigma, (K, 2))
    return m, np.full((K, 2), sigma ** 2), joint


def test_filter_converges_to_a_constant_bias_through_a_known_joint_part():
    rng = np.random.default_rng(0)
    K = 40
    joint = np.column_stack([3 * np.sin(np.arange(K)), 5 * np.cos(0.7 * np.arange(K))])
    m, v, j = seq(K, np.array([3.0, -5.0]), 0.8, rng, joint)
    F = tt.run_filter(m, v, j, np.full(K, 5.0), np.full(K, 0.4), tt.KFParams(q_per_mm=(0.003, 0.003)))
    assert np.allclose(F["b_post"][-1], [3.0, -5.0], atol=0.6)
    assert np.all(np.sqrt(F["P_post"][-1]) < 0.4)
    assert np.allclose(F["total_post"], j + F["b_post"])


def test_filter_tracks_a_slow_drift():
    rng = np.random.default_rng(1)
    K = 60
    drift = np.column_stack([np.linspace(-2, 4, K), 3 * np.sin(np.linspace(0, np.pi, K))])
    m = drift + rng.normal(0, 0.5, (K, 2))
    F = tt.run_filter(m, np.full((K, 2), 0.25), np.zeros((K, 2)), np.full(K, 5.0), np.full(K, 0.4),
                      tt.KFParams(q_per_mm=(0.05, 0.05)))
    err = F["b_post"][10:] - drift[10:]
    assert np.sqrt(np.mean(err ** 2)) < 0.5


def test_an_outlier_is_gated_not_followed():
    rng = np.random.default_rng(2)
    K = 30
    m, v, j = seq(K, np.array([2.0, 1.0]), 0.5, rng)
    m[15] += [12.0, 0.0]                                  # a wrong branch: 12 mm off on the cross-track only
    F = tt.run_filter(m, v, j, np.full(K, 5.0), np.full(K, 0.4), tt.KFParams(q_per_mm=(0.01, 0.01)))
    assert F["status"][15][0] == "gated" and F["status"][15][1] == "used"
    assert abs(F["b_post"][15, 0] - F["b_post"][14, 0]) < 1e-12
    assert abs(F["b_post"][-1, 0] - 2.0) < 0.6
    s = tt.nis_stats(F["nis"], F["status"])
    assert s["cross_track"]["gated"] == 1 and s["height"]["gated"] == 0


def test_a_real_jump_is_reacquired_after_repeated_rejections():
    K = 20
    m = np.zeros((K, 2))
    m[10:, 0] = 15.0                                      # the bias really jumps by 15 mm
    F = tt.run_filter(m, np.full((K, 2), 0.25), np.zeros((K, 2)), np.full(K, 5.0), np.full(K, 0.4),
                      tt.KFParams(q_per_mm=(0.01, 0.01), reset_after=3))
    st = [s[0] for s in F["status"]]
    assert st[10:13] == ["gated"] * 3 and st[13] == "reset"
    assert F["b_post"][-1, 0] == pytest.approx(15.0, abs=0.1)


def test_nis_is_near_one_when_the_variances_are_right():
    rng = np.random.default_rng(3)
    nis = []
    q, K = 0.04, 40
    for _ in range(200):
        walk = np.cumsum(rng.normal(0, np.sqrt(q * 5.0), (K, 2)), axis=0) + rng.normal(0, 10, (1, 2))
        m = walk + rng.normal(0, 0.7, (K, 2))
        F = tt.run_filter(m, np.full((K, 2), 0.49), np.zeros((K, 2)), np.full(K, 5.0), np.full(K, 0.4),
                          tt.KFParams(q_per_mm=(q, q), joint_sigma_mm=0.0, gate_chi2=1e9))
        nis.append(F["nis"][1:])
    assert np.mean(nis) == pytest.approx(1.0, abs=0.05)


# ---- shadow replay ---------------------------------------------------------------------------------------------

def test_shadow_replay_arithmetic():
    y = np.array([4.0, 4.0, 5.0, 5.0])
    j = np.array([1.0, 0.0, 2.0, 0.0])
    b = np.array([3.0, 4.0, 3.0, 5.0])
    e, u = tt.shadow_replay(y, j, b, 1, "bias")
    assert u.tolist() == [0.0, -3.0, -4.0, -3.0] and e.tolist() == [4.0, 1.0, 1.0, 2.0]
    e, u = tt.shadow_replay(y, j, b, 1, "bias_joint_removed")
    assert e.tolist() == [3.0, 1.0, -1.0, 2.0]
    e, u = tt.shadow_replay(y, j, b, 2, "total")
    assert u.tolist() == [0.0, 0.0, -4.0, -4.0] and e.tolist() == [4.0, 4.0, 1.0, 1.0]
    e, u = tt.shadow_replay(y, j, b, 1, "bias", max_step=1.5, corridor=2.5)
    assert u.tolist() == [0.0, -1.5, -2.5, -2.5]
    bn = b.copy()
    bn[1] = np.nan                                         # no estimate: the correction holds
    _, u = tt.shadow_replay(y, j, bn, 1, "bias")
    assert u.tolist() == [0.0, -3.0, -3.0, -3.0]
    with pytest.raises(ValueError):
        tt.shadow_replay(y, j, b, 1, "nope")
    st = tt.abs_stats(np.array([1.0, -2.0, np.nan, 3.0]))
    assert st["n"] == 3 and st["max_abs"] == 3.0 and st["median_abs"] == 2.0


# ---- encoder part ----------------------------------------------------------------------------------------------

def test_encoder_part_uses_the_pipelines_chain():
    from crackvision import crack_trace as ct
    from crackvision import kinematics
    from crackvision.arm_ik import ArmIK
    ee = kinematics.load_end_effector(REPO / "config" / "robot" / "end_effector.handeye_20261115.yaml")
    ik = ArmIK(end_effector=ee)
    _, T_opt = ct.camera_frames(ee)
    tip = np.array([0.0082, 0.0358, 0.1382])
    q = np.array([0.19, -1.71, -1.34, 1.14, 0.05, 0.02])
    c, h, d = tt.encoder_part(ik, T_opt, q, q, tip, [0, 1, 0], [0, 0, 1])
    assert c == 0 and h == 0 and np.allclose(d, 0)
    # the tool point of the file IS the observed fingertip mapped through its camera: both ways agree to < 0.1 mm
    assert np.linalg.norm(tt.tip_in_base(ik, T_opt, q, tip) - ik.fk(q)[:3, 3]) < 1e-4
    dq = np.array([0.002, 0, 0, 0, 0, 0])                 # J1 by 2 mrad: the tip moves sideways ~ r x 2 mrad
    c, h, d = tt.encoder_part(ik, T_opt, q + dq, q, tip, [0, 1, 0], [0, 0, 1])
    p = tt.tip_in_base(ik, T_opt, q, tip)
    assert np.linalg.norm(d) == pytest.approx(np.hypot(p[0], p[1]) * 2.0, rel=0.02)
    assert abs(h) < 0.05


def test_planned_trace_locates_the_reference_tool_point():
    pts = line([0.30, 0.05, 0.02], [0.30, -0.05, 0.02], 51)
    pts[:, 0] += 0.004 * (1 - (np.linspace(-1, 1, 51)) ** 2)    # bowed in the table plane (a line has no plane)
    rec = {"trace": {"segments": [{"surface_points_m": pts.tolist(), "hover_m": 0.045}]}}
    pl = tt.PlannedTrace.from_smooth_run(rec)
    assert np.allclose(pl.normal, [0, 0, 1])
    loc = pl.locate([0.305, 0.0, 0.065])
    assert loc["distance_m"] == pytest.approx(0.001, abs=1e-6) and loc["arc_m"] == pytest.approx(0.0502, abs=2e-4)
    assert np.allclose(loc["tangent"], [0, -1, 0]) and np.allclose(loc["left"], [1, 0, 0]) and not loc["at_end"]
    assert pl.locate([0.30, 0.05, 0.10])["at_end"]        # above the first point: the approach, not the trace


# ---- one real frame (no model): the measurement on the registered specimen mask --------------------------------

def test_real_frame_measurement_matches_a_known_tip():
    from PIL import Image
    from crackvision import geometry
    from crackvision import specimen as sp
    from crackvision import specimen_eval as se
    from crackvision.config import load_config
    from crackvision.recording import _read_depth_png
    run = REPO / "tests" / "fixtures" / "real_plate_2026-11-11" / "scan_spec04" / "run_001"
    s = json.loads((run / "session.json").read_text())
    ci = s["color_intrinsics"]
    intr = geometry.Intrinsics.from_stream_dict({"width": ci["width"], "height": ci["height"], "intrinsics": ci})
    rgb = np.asarray(Image.open(run / "color" / "000000_color.png").convert("RGB"))
    depth = _read_depth_png(run / "depth" / "000000_depth.png")
    spec = sp.load_specimen(sp.ensure_extracted(REPO / "specimens", "crack_01"))
    reg = se.register_plate(rgb, depth, s["depth_scale_m_per_unit"], intr, spec)
    ms = importlib.util.spec_from_file_location("trace_tracker_eval", REPO / "tools" / "trace_tracker_eval.py")
    ev = importlib.util.module_from_spec(ms)
    ms.loader.exec_module(ev)
    mask = ev.truth_mask(spec, intr, reg)
    cfg = load_config(path=REPO / "data" / "crack_trace" / "spec07_smooth" / "project.specimen.yaml", root=REPO)
    pieces = ev.lift_pieces(mask, np.zeros_like(mask), depth, s["depth_scale_m_per_unit"], intr, cfg)
    main3 = ev.main_centreline3(spec)
    for arc, off, hov in ((60.0, 3.0, 40.0), (100.0, -2.0, 50.0)):
        p = tt.point_at_arc(main3, arc)
        t = tt.local_tangent(main3, arc, 4.0)
        left = np.cross([0, 0, 1.0], t)
        tip_plate = p + off * left + np.array([0, 0, hov])
        tip_cam = reg.R @ (tip_plate / 1000) + reg.t
        m = tt.measure_crack_only(tip_cam, pieces, intr.fx, reg.R @ t)
        assert m.ok, m.why
        assert m.cross_track_mm == pytest.approx(off, abs=1.0), m.summary()
        assert m.height_mm == pytest.approx(hov, abs=1.0), m.summary()
        assert 0.3 < np.sqrt(m.var_ct) < 3.0


# ---- tools/trace_tracker_eval.py on runs without frames on the trace (2026-11-18 audit P3) -----------------------

def _eval_module():
    ms = importlib.util.spec_from_file_location("trace_tracker_eval_p3", REPO / "tools" / "trace_tracker_eval.py")
    ev = importlib.util.module_from_spec(ms)
    ms.loader.exec_module(ev)
    return ev


def test_eval_skips_a_case_with_no_frame_on_the_trace_and_still_writes_the_others(tmp_path, monkeypatch):
    """A refused / aborted trace (no on-trace frame) crashed the whole call (1-D arrays) and lost every case; a case
    without a registered on-trace frame crashed the synthetic part. Now: skipped with a warning, the rest written."""
    import copy
    ev = _eval_module()
    good = json.loads((REPO / "evidence" / "perception" / "trace-tracker-2026-11-17" / "spec07_frames.json").read_text())
    aborted = copy.deepcopy(good)
    for row in aborted["rows"]:
        row["on_trace"] = False
    noreg = copy.deepcopy(good)
    for row in noreg["rows"]:
        row["registered"] = False
    runs = {"aborted": aborted, "spec07": good, "noreg": noreg}
    monkeypatch.setattr(ev, "check_case", lambda c, root=None: None)
    monkeypatch.setattr(ev, "run_case", lambda case, *a_, **k_: copy.deepcopy(runs[case]))
    out = tmp_path / "o1"
    assert ev.main(["--cases", "aborted", "spec07", "--no-synthetic", "--out", str(out)]) == 0
    rep = json.loads((out / "trace_tracker_eval.json").read_text())
    assert list(rep["cases"]) == ["spec07"] and "no frame on the trace" in rep["skipped_cases"]["aborted"]
    assert (out / "spec07_timeseries.png").is_file() and (out / "aborted_frames.json").is_file()
    assert rep["cases"]["spec07"]["measurement_accuracy"]["on_trace_frames"] == sum(r["on_trace"] for r in good["rows"])
    out = tmp_path / "o2"                                         # with the synthetic part: no registered frame
    assert ev.main(["--cases", "noreg", "--out", str(out)]) == 0
    rep = json.loads((out / "trace_tracker_eval.json").read_text())
    assert "noreg" in rep["cases"] and "registered frame" in rep["synthetic"]["skipped"]
    out = tmp_path / "o3"                                         # nothing to evaluate: exit 1, the JSON says why
    assert ev.main(["--cases", "aborted", "--out", str(out)]) == 1
    rep = json.loads((out / "trace_tracker_eval.json").read_text())
    assert rep["cases"] == {} and "aborted" in rep["skipped_cases"]
