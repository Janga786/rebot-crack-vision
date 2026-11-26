"""crackvision.handeye: the five AX = XB methods (numpy) against exact data and against real cv2.calibrateHandEye,
the residual measures, outlier rejection, and one synthetic session through the solve and validate CLI.

Every number checked here is synthetic."""

from __future__ import annotations

import importlib.util
import json
import math
import os
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml
from scipy.spatial.transform import Rotation

from crackvision import handeye as he
from crackvision import kinematics
from crackvision.logging_setup import EXIT_OK, EXIT_PRECONDITION, EXIT_RUNTIME, EXIT_USAGE

REPO = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("handeye_sim", REPO / "tools" / "handeye_sim.py")
sim = importlib.util.module_from_spec(spec)
sys.modules["handeye_sim"] = sim
spec.loader.exec_module(sim)

LEROBOT_PY = Path.home() / "miniconda3" / "envs" / "lerobot" / "bin" / "python"
CV_SCRIPT = """
import sys, json, numpy as np, cv2
d = np.load(sys.argv[1])
out = {}
for name in ("TSAI", "PARK", "HORAUD", "ANDREFF", "DANIILIDIS"):
    R, t = cv2.calibrateHandEye(list(d["Rg"]), list(d["tg"]), list(d["Rc"]), list(d["tc"]),
                                method=getattr(cv2, "CALIB_HAND_EYE_" + name))
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = np.asarray(t).ravel()
    out[name.lower()] = T.tolist()
json.dump({"cv2": cv2.__version__, "T": out}, open(sys.argv[2], "w"))
"""

X_TRUE = he.make_T(Rotation.from_euler("xyz", [3.0, -0.3, 0.1]).as_matrix(), [-0.08, -0.01, -0.06])
T_BB = he.make_T(Rotation.from_euler("xyz", [math.pi, 0.02, -1.5]).as_matrix(), [0.3, 0.05, 0.0])


def dataset(seed: int, n: int, max_rot_deg: float, noise_rot: float = 0.0, noise_t: float = 0.0):
    """Gripper poses with random rotations up to max_rot_deg from identity, and the board poses a camera mounted
    at X_TRUE would see (optionally noisy)."""
    rng = np.random.default_rng(seed)
    Hg, Hc = [], []
    for _ in range(n):
        ax = rng.normal(size=3)
        ax /= np.linalg.norm(ax)
        G = he.make_T(Rotation.from_rotvec(ax * math.radians(rng.uniform(0, max_rot_deg))).as_matrix(),
                      rng.uniform(-0.2, 0.2, 3) + [0.3, 0.0, 0.3])
        C = he.inv_T(G @ X_TRUE) @ T_BB
        if noise_rot:
            C = C @ he.make_T(Rotation.from_rotvec(rng.normal(0, noise_rot, 3)).as_matrix(), rng.normal(0, noise_t, 3))
        Hg.append(G)
        Hc.append(C)
    return Hg, Hc


@pytest.mark.parametrize("max_rot", [55.0, 170.0])
@pytest.mark.parametrize("method", he.METHODS)
def test_every_method_recovers_the_transform_from_exact_data(method, max_rot):
    Hg, Hc = dataset(3, 12, max_rot)
    X, info = he.calibrate_hand_eye(Hg, Hc, method, backend="numpy")
    d_m, d_rad = he.transform_difference(X, X_TRUE)
    assert d_m < 1e-9 and d_rad < 1e-9 and info["backend"] == "numpy"
    res = he.axxb_residuals(Hg, Hc, X)
    assert res["rotation_deg"]["max"] < 1e-6 and res["translation_mm"]["max"] < 1e-6
    assert he.board_in_base(Hg, Hc, X, np.eye(3))["corner_spread_mm"]["max"] < 1e-6


def test_tsai_leaves_out_pairs_outside_17_to_116_degrees_like_opencv_4_13():
    Hg, Hc = dataset(4, 15, 170.0, 0.003, 0.001)
    angles = [math.degrees(he.rot_angle_rad(A[:3, :3])) for A, _ in he.motion_pairs(Hg, Hc)]
    assert max(angles) > 120 and min(angles) < 17
    X = he.calibrate_tsai(Hg, Hc)
    d_m, d_rad = he.transform_difference(X, X_TRUE)
    assert d_m < 0.003 and math.degrees(d_rad) < 0.5
    tiny = dataset(5, 4, 8.0)                                   # every relative rotation is below the window
    with pytest.raises(he.HandEyeError):
        he.calibrate_tsai(*tiny)


@pytest.mark.skipif(not LEROBOT_PY.is_file(), reason=f"no interpreter with cv2.calibrateHandEye at {LEROBOT_PY}")
def test_numpy_methods_agree_with_real_cv2_calibrate_hand_eye(tmp_path):
    """The same synthetic datasets through OpenCV's own calibrateHandEye, in the lerobot conda env (read-only use,
    isolated: no PYTHONPATH, no user site). This env's OpenCV 5.0.0 has no calibrateHandEye."""
    script = tmp_path / "cv_handeye.py"
    script.write_text(CV_SCRIPT)
    env = {k: v for k, v in os.environ.items() if k != "PYTHONPATH"} | {"PYTHONNOUSERSITE": "1"}
    probe = subprocess.run([str(LEROBOT_PY), "-I", "-c", "import cv2; print(hasattr(cv2, 'calibrateHandEye'))"],
                           capture_output=True, text=True, env=env)
    if probe.returncode != 0 or probe.stdout.strip() != "True":
        pytest.skip("that interpreter's cv2 has no calibrateHandEye")
    worst = {m: (0.0, 0.0) for m in he.METHODS}
    for kw in (dict(seed=1, n=12, max_rot_deg=55), dict(seed=2, n=15, max_rot_deg=55, noise_rot=0.003, noise_t=0.001),
               dict(seed=3, n=12, max_rot_deg=170), dict(seed=4, n=15, max_rot_deg=170, noise_rot=0.003, noise_t=0.001)):
        Hg, Hc = dataset(**kw)
        np.savez(tmp_path / "in.npz", Rg=[H[:3, :3] for H in Hg], tg=[H[:3, 3].reshape(3, 1) for H in Hg],
                 Rc=[H[:3, :3] for H in Hc], tc=[H[:3, 3].reshape(3, 1) for H in Hc])
        subprocess.run([str(LEROBOT_PY), "-I", str(script), str(tmp_path / "in.npz"), str(tmp_path / "out.json")],
                       check=True, env=env, capture_output=True)
        cv = json.loads((tmp_path / "out.json").read_text())
        for m in he.METHODS:
            d_m, d_rad = he.transform_difference(he._NUMPY_METHODS[m](Hg, Hc), np.array(cv["T"][m]))
            worst[m] = (max(worst[m][0], d_m * 1000), max(worst[m][1], math.degrees(d_rad)))
    for m, (mm, deg) in worst.items():
        assert mm < 1e-6 and deg < 1e-4, f"{m}: numpy differs from cv2 {cv['cv2']} by {mm:.2e} mm / {deg:.2e} deg"


def test_backend_auto_uses_numpy_where_opencv_has_no_handeye():
    Hg, Hc = dataset(1, 8, 60.0)
    X, info = he.calibrate_hand_eye(Hg, Hc, "park")
    if he.opencv_has_handeye():
        assert info["backend"] == "opencv" and info["numpy_vs_opencv"]["translation_mm"] < 0.01
    else:
        assert info["backend"] == "numpy"
    with pytest.raises(he.HandEyeError):
        he.calibrate_hand_eye(Hg[:2], Hc[:2], "park")
    with pytest.raises(he.HandEyeError):
        he.calibrate_hand_eye(Hg, Hc, "nonsense")


def _views(Hg, Hc, board):
    """Views with exact detections of every corner, as load_view would build them."""
    intr = {"width": 848, "height": 480, "fx": 436.0, "fy": 436.0, "ppx": 424.0, "ppy": 240.0, "model": "none",
            "coeffs": [0.0] * 5}
    out = []
    for k, (G, C) in enumerate(zip(Hg, Hc)):
        px = he.project_points(intr, he.apply_T(C, board.corners_m()))
        det = he.Detection(np.arange(board.n_corners), px, 18)
        pose = he.BoardPose(C, 0.05, 0.1, det.n, np.zeros((det.n, 2)), 0.0)
        out.append(he.View(f"p{k + 1:02d}", "solve", np.zeros(6), G, intr, det, pose))
    return out


def test_an_outlier_view_is_rejected_and_the_floor_on_views_holds():
    board = he.load_board()
    Hg, Hc = dataset(7, 14, 70.0, 0.0005, 0.0002)
    Hc[5] = Hc[5] @ he.make_T(Rotation.from_rotvec([0.0, 0.12, 0.0]).as_matrix(), [0.015, 0.0, 0.0])   # a bad view
    res = he.solve_views(_views(Hg, Hc, board), board, he.SolveOptions(refine=False, min_views=10))
    assert [r["pose_id"] for r in res["rejected"]] == ["p06"]
    assert "p06" not in res["inliers"] and len(res["inliers"]) == 13
    assert res["views"]["p06"]["used"] is False and "outlier" in res["views"]["p06"]["reason"]
    d_m, d_rad = he.transform_difference(res["X"], X_TRUE)
    assert d_m < 0.002 and math.degrees(d_rad) < 0.2
    kept = he.solve_views(_views(Hg, Hc, board), board, he.SolveOptions(refine=False, min_views=14))
    assert len(kept["inliers"]) == 14 and not kept["rejected"], "never below the stated minimum number of views"


def test_views_failing_the_detection_gates_are_named_and_too_few_views_is_refused():
    board = he.load_board()
    Hg, Hc = dataset(8, 12, 70.0)
    views = _views(Hg, Hc, board)
    views[0].detection = he.Detection(np.arange(5), views[0].detection.corners_px[:5], 4)
    views[1].pose = he.BoardPose(Hc[1], 0.9, 2.0, 25, np.zeros((25, 2)), 0.0)
    res = he.solve_views(views, board, he.SolveOptions(refine=False))
    assert "only 5 corners" in res["views"]["p01"]["reason"] and "reprojection" in res["views"]["p02"]["reason"]
    assert len(res["inliers"]) == 10
    with pytest.raises(he.HandEyeError, match="views pass the detection gates"):
        he.solve_views(views[:9], board, he.SolveOptions(refine=False))


def test_pose_set_quality_sees_a_degenerate_rotation_set():
    good, _ = dataset(9, 10, 70.0)
    assert he.pose_set_quality(good)["axis_diversity"] > 0.25
    flat = [he.make_T(Rotation.from_rotvec([0.0, 0.0, a]).as_matrix(), [0.3, 0.0, 0.3]) for a in np.linspace(0.2, 1.4, 8)]
    assert he.pose_set_quality(flat)["axis_diversity"] < 1e-6       # every rotation about one axis


def test_camera_link_block_round_trips_through_the_nominal_optical_transform():
    xyz, rpy, T_cl = he.camera_link_xyz_rpy(X_TRUE)
    back = kinematics.transform_from_xyz_rpy(xyz, rpy) @ he.nominal_T_camera_link_optical()
    assert np.abs(back - X_TRUE).max() < 1e-12
    cad = he.cad_T_gripper_optical()
    cmp_ = he.compare_to_cad(cad, cad)
    assert cmp_["translation_mm"] == 0 and cmp_["rotation_deg"] == 0 and not cmp_["beyond_adr014_flag"]


# ---- one synthetic session through the CLI (the same code path as tomorrow) ----------------------------------------

@pytest.fixture(scope="module")
def session(tmp_path_factory):
    root = tmp_path_factory.mktemp("handeye_root")
    (root / "config").mkdir()
    (root / "config" / "project.yaml").write_text((REPO / "config" / "project.yaml").read_text())
    (root / "src" / "crackvision").mkdir(parents=True)
    world = sim.load_world()
    sdir = he.session_dir(root, "syn01")
    truth = sim.write_session(world, sdir, seed=1, scenario=sim.SCENARIOS["nominal"])
    return {"root": root, "sdir": sdir, "truth": truth, "world": world}


def test_synthetic_session_solve_recovers_the_hidden_transform(session, capsys):
    """SYNTHETIC: CAD mount moved by a few mm / deg, 1 mrad joint noise, the arm resting 1.4x the predicted sag below
    every planned pose, blur + sensor noise. Stated bound for this seed: 2.5 mm, 0.3 deg."""
    root, sdir = session["root"], session["sdir"]
    ee_sha = he.sha256_file(kinematics.DEFAULT_END_EFFECTOR)
    rc = he.main(["--root", str(root), "-q", "solve", "--session", "syn01", "--board", str(he.DEFAULT_BOARD)])
    out = capsys.readouterr().out
    assert rc == EXIT_OK, out
    rep = json.loads((sdir / "handeye_report.json").read_text())
    assert rep["schema"] == he.REPORT_SCHEMA and rep["synthetic"] is True and rep["n_used"] >= 15
    X = np.array(rep["result"]["T_gripper_link_camera_color_optical_frame"]["matrix"])
    e_mm, e_deg = sim.errors(X, session["truth"]["X"])
    c_mm, c_deg = sim.errors(session["world"]["X_cad"], session["truth"]["X"])
    assert e_mm < 2.5 and e_deg < 0.3, f"recovered to {e_mm:.2f} mm / {e_deg:.3f} deg"
    assert c_mm > 2 * e_mm and c_deg > 5 * e_deg, "the solve must beat the CAD prior it never started from"
    for m in he.METHODS:                                       # every method is reported, with its residuals
        e = rep["methods"][m]
        assert {"axxb", "board_corner_spread_mm", "vs_cad", "backend"} <= set(e)
    assert rep["chosen"]["method"] in he.METHODS and "lowest rms spread" in rep["chosen"]["why"]
    cad_mm, _ = sim.errors(he.cad_T_gripper_optical(kinematics.DEFAULT_END_EFFECTOR), session["truth"]["X"])
    assert rep["result"]["vs_cad"]["translation_mm"] == pytest.approx(cad_mm, abs=3.0)   # vs_cad = the CAD base file
    assert abs(rep["result"]["board_in_base"]["centre_m"][2]) < 0.004, "the board must come out on the table (z = 0)"
    assert rep["result"]["board_in_base"]["tilt_from_level_deg"] < 0.8
    assert "difference from the CAD mount" in out and "RESULT" in out
    # the measured file: a new file, loadable, only wrist_camera differs; end_effector.yaml untouched
    ypath = Path(rep["outputs"]["end_effector_yaml"]["path"])
    assert ypath.name == "end_effector.handeye_SYNTHETIC.yaml" and ypath.parent == sdir, \
        "a synthetic session must never leave a measured-looking file in config/robot"
    assert he.sha256_file(kinematics.DEFAULT_END_EFFECTOR) == ee_sha
    ee = kinematics.load_end_effector(ypath)
    assert ee.wrist_camera_value_status == "measured" and ee.tool_value_status == "nominal"
    back = np.asarray(ee.T_gripper_link_camera_link) @ he.nominal_T_camera_link_optical()
    assert he.transform_difference(back, X)[0] < 2e-6
    assert 1e-4 <= ee.camera_sigma_pos_m < 0.005 and ee.camera_sigma_rot_rad < math.radians(1.0)
    new, old = yaml.safe_load(ypath.read_text()), yaml.safe_load(kinematics.DEFAULT_END_EFFECTOR.read_text())
    assert {k: v for k, v in new.items() if k != "wrist_camera"} == {k: v for k, v in old.items() if k != "wrist_camera"}
    wc = new["wrist_camera"]
    assert wc["provenance"] == "handeye_charuco" and wc["frame"] == "camera_link" and wc["mount"] == old["wrist_camera"]["mount"]
    assert wc["derived"]["handeye"]["session"] == "syn01" and wc["derived"]["handeye"]["validation"]["status"] == "not_run"
    assert "SYNTHETIC" in wc["source"]


def test_synthetic_session_validation_reports_new_against_cad_and_updates_the_uncertainty(session, capsys):
    root, sdir = session["root"], session["sdir"]
    rc = he.main(["--root", str(root), "-q", "validate", "--session", "syn01", "--board", str(he.DEFAULT_BOARD)])
    out = capsys.readouterr().out
    assert rc == EXIT_OK, out
    val = json.loads((sdir / "validation_report.json").read_text())
    assert val["pass"] is True and len(val["views_used"]) == 4
    new, cad = val["new_transform"]["corner_spread_mm"], val["cad_transform"]["corner_spread_mm"]
    assert new["max"] < 3.0 and cad["max"] > 3 * new["max"], "the new transform must make the corners coincide; CAD not"
    assert "PASS" in out and "CAD transform" in out and "new transform" in out
    rep = json.loads((sdir / "handeye_report.json").read_text())
    wc = yaml.safe_load(Path(rep["outputs"]["end_effector_yaml"]["path"]).read_text())["wrist_camera"]
    assert wc["derived"]["handeye"]["validation"]["status"] == "passed"
    assert "held-out" in wc["uncertainty"]["source"]
    assert wc["uncertainty"]["position_sigma_m"] == pytest.approx(val["uncertainty"]["position_sigma_m"], abs=1e-6)
    strict = he.main(["--root", str(root), "-q", "--dry-run", "validate", "--session", "syn01", "--board",
                      str(he.DEFAULT_BOARD), "--threshold-mm", "0.05"])
    assert strict == EXIT_RUNTIME and "FAIL" in capsys.readouterr().out


def test_solve_refuses_to_write_end_effector_yaml_and_reports_a_missing_session(session, capsys):
    root = session["root"]
    rc = he.main(["--root", str(root), "-q", "solve", "--session", "syn01", "--board", str(he.DEFAULT_BOARD),
                  "--out-yaml", str(root / "config" / "robot" / "end_effector.yaml")])
    assert rc == EXIT_USAGE
    assert he.main(["--root", str(root), "-q", "solve", "--session", "nope", "--board", str(he.DEFAULT_BOARD)]) == EXIT_PRECONDITION
    assert he.main(["--root", str(root), "-q", "validate", "--session", "nope", "--board", str(he.DEFAULT_BOARD)]) == EXIT_PRECONDITION


def test_a_measured_check_square_scales_the_board_and_is_remembered(session, capsys):
    root, sdir = session["root"], session["sdir"]
    board, scale = he.session_board(sdir, he.DEFAULT_BOARD, 50.25)
    assert scale["print_scale"] == pytest.approx(1.005) and board.square_m == pytest.approx(0.03 * 1.005)
    again, scale2 = he.session_board(sdir, he.DEFAULT_BOARD, None)
    assert scale2["measured"] and again.print_scale == pytest.approx(1.005)
    with pytest.raises(he.HandEyeError, match="reprint"):
        he.session_board(sdir, he.DEFAULT_BOARD, 46.0)
    he.session_board(sdir, he.DEFAULT_BOARD, 50.0)             # put the session back to an exact print
