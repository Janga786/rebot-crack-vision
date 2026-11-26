"""Which end-effector file is in force (crackvision.kinematics.end_effector_path): the CAD file by default, a new
calibration file only when the config or the environment selects it, and never a silent fall-back."""

from __future__ import annotations

import shutil
from pathlib import Path

import numpy as np
import pytest
import yaml

from crackvision import kinematics

REPO = Path(__file__).resolve().parents[1]


def test_default_is_what_project_yaml_selects(monkeypatch):
    """The shipped project.yaml's selection is what the pipeline loads. 2026-11-11: the interim fit (nominal);
    2026-11-15: the hand-eye result he01 (measured, kept by the operator although validate failed its 3 mm bar).
    No key = CAD stays covered by test_project_yaml_key_is_resolved_against_the_root."""
    monkeypatch.delenv(kinematics.END_EFFECTOR_ENV, raising=False)
    shipped = yaml.safe_load((REPO / "config" / "project.yaml").read_text())["calibration"]["end_effector"]
    assert kinematics.end_effector_path().resolve() == (REPO / shipped).resolve()
    status = kinematics.load_end_effector().wrist_camera_value_status
    # a hand-eye file carries the measured camera; anything else (CAD prior, interim fit) is nominal
    assert status == ("measured" if ".handeye_" in Path(shipped).name else "nominal")


def test_environment_variable_selects_another_file(tmp_path, monkeypatch):
    other = tmp_path / "end_effector.handeye_test.yaml"
    cfg = yaml.safe_load(kinematics.DEFAULT_END_EFFECTOR.read_text())
    cfg["wrist_camera"]["xyz_m"] = [-0.0800, -0.0100, -0.0650]          # still nominal: only the numbers differ
    other.write_text(yaml.safe_dump(cfg))
    cad = kinematics.load_end_effector()
    monkeypatch.setenv(kinematics.END_EFFECTOR_ENV, str(other))
    assert kinematics.end_effector_path() == other
    ee = kinematics.load_end_effector()
    assert np.allclose(ee.T_gripper_link_camera_link[:3, 3], [-0.0800, -0.0100, -0.0650])
    assert not np.allclose(ee.T_gripper_link_camera_link, cad.T_gripper_link_camera_link)
    from crackvision import arm_ik
    names = [b[0] for b in arm_ik.body_boxes(arm_ik.ArmIK())]            # the planner's clearance boxes follow it
    assert "camera_housing_link" in names and "camera_mount_link" in names
    assert kinematics.load_end_effector(kinematics.DEFAULT_END_EFFECTOR).sha256 == cad.sha256    # an explicit path wins


def test_a_selected_file_that_is_missing_is_an_error(tmp_path, monkeypatch):
    monkeypatch.setenv(kinematics.END_EFFECTOR_ENV, str(tmp_path / "nope.yaml"))
    with pytest.raises(kinematics.KinematicsError, match="does not exist"):
        kinematics.end_effector_path()


def test_project_yaml_key_is_resolved_against_the_root(tmp_path, monkeypatch):
    monkeypatch.delenv(kinematics.END_EFFECTOR_ENV, raising=False)
    (tmp_path / "config" / "robot").mkdir(parents=True)
    shutil.copy(kinematics.DEFAULT_END_EFFECTOR, tmp_path / "config" / "robot" / "end_effector.handeye_x.yaml")
    (tmp_path / "config" / "project.yaml").write_text("calibration:\n  end_effector: config/robot/end_effector.handeye_x.yaml\n")
    assert kinematics.end_effector_path(tmp_path) == tmp_path / "config" / "robot" / "end_effector.handeye_x.yaml"
    (tmp_path / "config" / "project.yaml").write_text("paths: {}\n")
    assert kinematics.end_effector_path(tmp_path) == tmp_path / "config" / "robot" / "end_effector.yaml"
