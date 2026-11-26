"""tools/make_specimen_trace.py: the plate placement, the planner input and the J2 torque profile (no rehearsal here)."""

from __future__ import annotations

import importlib.util
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("trimesh")

from crackvision import gravity_model as gmod
from crackvision import specimen as sp

REPO = Path(__file__).resolve().parents[1]


@pytest.fixture(scope="module")
def tool():
    spec = importlib.util.spec_from_file_location("make_specimen_trace", REPO / "tools" / "make_specimen_trace.py")
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


@pytest.fixture(scope="module")
def spec():
    return sp.load_specimen(sp.ensure_extracted(REPO / "specimens", "crack_01"))


def test_plate_pose_puts_the_centre_and_the_top_where_asked(tool, spec):
    R, o = tool.plate_pose(spec, 0.30, -0.05, 90.0, 0.015)
    centre = o + R @ np.array([0.075, 0.05, 0.0])
    assert np.allclose(centre, [0.30, -0.05, 0.015])
    assert np.allclose(R @ [1, 0, 0], [0, 1, 0], atol=1e-12)            # plate +x along base +y at 90 deg
    pts = tool.centerline_base(spec, "main", R, o, 2.0)
    assert np.allclose(pts[:, 2], 0.015) and 70 < len(pts) < 90          # 159 mm at 2 mm steps, on the plate's top
    doc = tool.paths3d_doc(pts)
    wps = doc["components"][0]["polylines"][0]["segments"][0]["waypoints"]
    assert doc["components"][0]["polylines"][0]["kind"] == "main" and {w["phase"] for w in wps} == {"trace"}
    assert wps[0]["normal_base"] == [0.0, 0.0, 1.0]


def test_whole_run_starts_and_ends_at_the_fold(tool):
    q = np.array([[0.1, -1.2, -1.0, 1.0, 0.0, 0.0], [0.2, -1.3, -1.1, 1.0, 0.0, 0.0]])
    run = tool.whole_run(q, n=10)
    assert np.allclose(run[0], 0) and np.allclose(run[-1], 0) and len(run) == 22
    assert np.allclose(run[9], q[0]) and np.allclose(run[12], q[1])


def test_j2_profile_is_the_gravity_model(tool):
    ug = gmod.UrdfGravity()
    extra = gmod.extra_bodies(gmod.load_model())
    q = np.array([[0.0, -1.3, -1.1, 1.1, 0.0, 0.0], [0.0, -1.6, -1.4, 1.1, 0.0, 0.0]])
    prof = tool.j2_profile(ug, extra, q)
    direct = np.abs(ug.hold_torques(q, extra=extra)[:, 1])
    assert prof["trace_peak_nm"] == pytest.approx(float(direct.max()), abs=1e-3)
    assert prof["whole_run_peak_nm"] >= prof["trace_peak_nm"] - 1e-9
    assert prof["cap_nm"] == gmod.FF_CAP["j2"] == 10.0
    assert prof["fraction_of_cap"] == pytest.approx(prof["whole_run_peak_nm"] / 10.0, abs=1e-3)
    assert prof["margin_nm"] == pytest.approx(10.0 - prof["whole_run_peak_nm"], abs=1e-3)


def test_rehearse_can_only_rehearse(tool, monkeypatch, tmp_path):
    seen = {}

    def fake_run(cmd, **kw):
        seen["cmd"], seen["env"] = cmd, kw["env"]
        class R:  # noqa: D401
            returncode, stdout, stderr = 0, ("pre-checks OK\narm_guard pre-flight OK: 100 command cycles x 7 motors accepted; "
                                             "keep-out margin >= 15 mm\noutcome: completed\nmax |ref-pos| per joint: j1 0.0; max gap 1 ms\n"), ""
        return R()

    monkeypatch.setattr(tool.subprocess, "run", fake_run)
    res = tool.rehearse(tmp_path / "t.json", 2.0, "--gains j2=100/4,j3=80/4")
    assert seen["cmd"][1] == "--rehearse" and seen["cmd"][0].endswith("run-trajectory.sh")
    assert seen["env"]["DEMO_EXTRA"] == "--gains j2=100/4,j3=80/4" and "PYTHONPATH" not in seen["env"]
    assert res["ok"] and res["outcome"] == "completed" and res["keepout_margin_mm"] == 15
