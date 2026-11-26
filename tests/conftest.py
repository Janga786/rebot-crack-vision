"""tests/conftest.py — throwaway project root fixture. Built by TC-007, extended by TC-014.

Every test that needs a Config gets one rooted under pytest's own tmp_path, so nothing under this
repo's real data/ is ever read or written by the test suite.
"""

from __future__ import annotations

import shutil
from pathlib import Path

import pytest

from crackvision.config import Config, load_config

_REAL_PROJECT_YAML = Path(__file__).resolve().parents[1] / "config" / "project.yaml"

# The suite tests against the CAD end-effector (the documented default and what every fixture was built with), not
# the fit in force for the arm (config/project.yaml calibration.end_effector); tests about the selection itself set
# or clear CRACKVISION_END_EFFECTOR with monkeypatch.
import os as _os
_os.environ.setdefault("CRACKVISION_END_EFFECTOR",
                       str(Path(__file__).resolve().parents[1] / "config" / "robot" / "end_effector.yaml"))
_PINNED_END_EFFECTOR = _os.environ["CRACKVISION_END_EFFECTOR"]


@pytest.fixture(autouse=True)
def _restore_end_effector_env(monkeypatch):
    """Code under test may select an end-effector for its process (tools/make_handeye_poses.use_end_effector sets
    CRACKVISION_END_EFFECTOR); whatever a test leaves behind is undone, so the next test sees the CAD pin again."""
    monkeypatch.setenv("CRACKVISION_END_EFFECTOR", _PINNED_END_EFFECTOR)
    yield


def pin_test_defaults(project_yaml: Path) -> None:
    """Fixtures test the documented defaults, not today's run settings: a run-time switch in config/project.yaml
    (crack_filter.groove_filter, path3d.lift_method) must not change what the fixtures expect."""
    import yaml
    doc = yaml.safe_load(project_yaml.read_text()) or {}
    doc.setdefault("crack_filter", {})["groove_filter"] = False
    doc.setdefault("path3d", {})["lift_method"] = "annulus"
    inference = doc.get("inference") or {}
    inference.pop("refine_scales", None)          # the documented default: one pass (2026-11-12: on in the real config)
    doc["inference"] = inference
    project_yaml.write_text(yaml.safe_dump(doc, sort_keys=False))


@pytest.fixture
def tmp_project(tmp_path: Path) -> Config:
    """Build a throwaway project root: config/project.yaml (a copy of the real one) + the data/ tree."""
    (tmp_path / "config").mkdir(parents=True, exist_ok=True)
    shutil.copy(_REAL_PROJECT_YAML, tmp_path / "config" / "project.yaml")
    pin_test_defaults(tmp_path / "config" / "project.yaml")

    cfg = load_config(root=tmp_path)
    for directory in cfg.paths.values():
        Path(directory).mkdir(parents=True, exist_ok=True)
    return cfg
