"""crackvision.gravity_model.worst_ff_gravity: the runner's --gravity-model sag-box check (demo_move.py
gravity_sag_check), ahead of time, so smooth_run refuses a trace that reaches too far before sending it."""

from __future__ import annotations

from pathlib import Path

import numpy as np

from crackvision import gravity_model as gmod
from crackvision import kinematics
from crackvision.arm_ik import ArmIK

REPO = Path(__file__).resolve().parents[1]


def _tip_down(x, y, z):
    return ArmIK().solve_global([x, y, z], [0.0, 0.0, -1.0]).q


def test_near_trace_passes_and_far_trace_is_over_the_j2_cap(monkeypatch):
    monkeypatch.setenv(kinematics.END_EFFECTOR_ENV, str(REPO / "config" / "robot" / "end_effector.fitted_2026-11-11.yaml"))
    near = gmod.worst_ff_gravity(np.array([_tip_down(0.24, 0.0, 0.10)]))
    far = gmod.worst_ff_gravity(np.array([_tip_down(0.34, 0.0, 0.10)]))
    assert near["over"] == [] and near["j2"]["margin_nm"] > 1.0
    assert far["over"] == ["j2"] and far["j2"]["nm"] > gmod.FF_CAP["j2"]


def test_the_sag_box_only_adds_margin():
    q = np.array([[0.0, -1.2, -0.9, 0.8, 0.0, 0.0]])
    plain = gmod.worst_ff_gravity(q, sag_rad=0.0)
    boxed = gmod.worst_ff_gravity(q)
    for n in ("j2", "j3", "j4"):
        assert boxed[n]["nm"] >= plain[n]["nm"] - 1e-12


def test_the_models_per_joint_scale_is_applied(tmp_path):
    """The runner multiplies the model's torque by its `scale` (demo_move GRAV_SCALE); so does the pre-check."""
    text = gmod.DEFAULT_MODEL.read_text()
    halved = tmp_path / "gm.yaml"
    halved.write_text(text.replace('"j2": 1.0', '"j2": 0.5', 1))
    assert halved.read_text() != text, "the model file's scale block changed format"
    q = np.array([[0.0, -1.2, -0.9, 0.8, 0.0, 0.0]])
    base = gmod.worst_ff_gravity(q, sag_rad=0.0)
    half = gmod.worst_ff_gravity(q, sag_rad=0.0, model_path=halved)
    assert abs(half["j2"]["nm"] - 0.5 * base["j2"]["nm"]) < 1e-9
    assert abs(half["j3"]["nm"] - base["j3"]["nm"]) < 1e-12
