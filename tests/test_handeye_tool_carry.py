"""The hand-eye result keeps the fingertip of the end-effector in force (2026-11-12). The 2026-11-11 fit located the
fingertip as the wrist camera sees it and mapped it into gripper_link through ITS camera pose; the hand-eye solve
re-maps that observation through the measured camera pose, instead of silently falling back to the CAD tip (the
gripper_link origin, ~5 cm from the real fingertip)."""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest
import yaml

from crackvision import handeye as he
from crackvision import kinematics

REPO = Path(__file__).resolve().parents[1]
CAD = REPO / "config" / "robot" / "end_effector.yaml"
FITTED = REPO / "config" / "robot" / "end_effector.fitted_2026-11-11.yaml"


def X_of(path: Path) -> np.ndarray:
    return he.cad_T_gripper_optical(path)


def test_the_fitted_file_records_the_camera_frame_observation():
    tool = yaml.safe_load(FITTED.read_text())["tool"]
    obs = np.array(tool[he.TOOL_OBSERVATION_KEY] + [1.0])
    # its xyz is that observation through the fitted camera pose of the same file (to the 0.1 mm it was rounded to)
    assert np.allclose((X_of(FITTED) @ obs)[:3], tool["xyz_m"], atol=1e-4)


def test_remap_with_the_same_camera_gives_the_same_tip():
    block, info = he.carried_tool_block(FITTED, CAD, X_of(FITTED))
    assert info["action"] == "remapped" and info["moved_mm"] < 0.1
    assert block["provenance"] == "handeye_remapped" and block[he.TOOL_OBSERVATION_KEY] == [0.0082, 0.0358, 0.1382]


def test_remap_follows_a_different_camera_pose():
    X = X_of(FITTED).copy()
    X[:3, 3] += [0.004, -0.002, 0.003]                                   # the hand-eye camera 5.4 mm elsewhere
    block, info = he.carried_tool_block(FITTED, CAD, X)
    obs = np.array(yaml.safe_load(FITTED.read_text())["tool"][he.TOOL_OBSERVATION_KEY] + [1.0])
    assert np.allclose(block["xyz_m"], (X @ obs)[:3], atol=1e-6)
    assert info["moved_mm"] == pytest.approx(np.linalg.norm([4, -2, 3]), abs=0.15)


def test_no_source_or_the_cad_block_keeps_the_base(tmp_path):
    assert he.carried_tool_block(None, CAD, X_of(CAD))[1]["action"] == "kept_base"
    block, info = he.carried_tool_block(CAD, CAD, X_of(CAD))
    assert block is None and info["action"] == "same_as_base"
    other = tmp_path / "ee.yaml"                                          # a tool block without an observation
    doc = yaml.safe_load(CAD.read_text())
    doc["tool"]["xyz_m"] = [0.01, 0.0, 0.02]
    other.write_text(yaml.safe_dump(doc))
    block, info = he.carried_tool_block(other, CAD, X_of(CAD))
    assert info["action"] == "carried_unchanged" and block["xyz_m"] == [0.01, 0.0, 0.02]


def test_written_file_carries_the_tool_and_loads(tmp_path):
    X = X_of(FITTED)
    block, _ = he.carried_tool_block(FITTED, CAD, X)
    out = tmp_path / "end_effector.handeye_T.yaml"
    unc = {"position_sigma_m": 0.002, "rotation_sigma_rad": 0.004, "source": "test"}
    w = he.write_end_effector_yaml(out, CAD, X, uncertainty=unc, source="test", handeye={"session": "t"}, tool_block=block)
    ee = kinematics.load_end_effector(out)
    assert np.allclose(ee.T_gripper_link_tool_tip[:3, 3], block["xyz_m"]) and w["tool_xyz_m"] == block["xyz_m"]
    assert ee.wrist_camera_value_status == "measured" and ee.tool_value_status == "nominal"
    new, base = yaml.safe_load(out.read_text()), yaml.safe_load(CAD.read_text())
    assert {k for k in base if new.get(k) != base[k]} == {"tool", "wrist_camera"}
    # without a tool block: the base file's tool, as before 2026-11-12
    out2 = tmp_path / "end_effector.handeye_T2.yaml"
    he.write_end_effector_yaml(out2, CAD, X, uncertainty=unc, source="test", handeye={"session": "t"})
    assert yaml.safe_load(out2.read_text())["tool"] == base["tool"]


def test_tool_source_follows_the_file_in_force(tmp_project, monkeypatch):
    monkeypatch.setenv(kinematics.END_EFFECTOR_ENV, str(FITTED))
    assert he.tool_source_path(tmp_project, None) == FITTED
    assert he.tool_source_path(tmp_project, "cad") is None
    assert he.tool_source_path(tmp_project, str(CAD)) == CAD


def test_approach_screen_finds_a_direction_dependent_residual(tmp_path):
    """approach_signs reads the played batch files; approach_split flags a joint whose + arrivals sit > 0.5 mm off
    its - arrivals (what backlash beyond the encoders would look like)."""
    import json
    plan = tmp_path / "plan"
    plan.mkdir()
    qs = [[0.1 * (-1) ** k, -0.5, -0.6, 0.8, 0.0, 0.0] for k in range(10)]
    stops = [{"index": k, "pose_id": f"p{k + 1:02d}", "q_rad": q} for k, q in enumerate(qs)]
    (plan / "solve_r1_01.json").write_text(json.dumps({"handeye": {"stops": stops}}))
    (plan / "solve_r1_manifest.json").write_text("{}")
    signs = he.approach_signs(tmp_path)
    assert signs["p01"]["sign"][0] == 1 and signs["p02"]["sign"][0] == -1 and signs["p02"]["sign"][1] == 0
    views = {f"p{k + 1:02d}": {"used": True, "board_residual_mm": 1.2 if k % 2 == 0 else 0.2} for k in range(10)}
    split = he.approach_split(signs, views)
    assert split["j1"]["flag"] and split["j1"]["diff_mm"] == pytest.approx(1.0)
    assert "diff_mm" not in split["j2"]          # J2 arrived from below only once (from the fold): no comparison
