"""tools/trace_accuracy.py: the fingertip against the true crack from the camera alone (registration + the fixed
fingertip-in-camera point), checked on a rendered view whose pose is known."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest

from crackvision import specimen as sp
from crackvision import synth_d405 as sd
from crackvision.recording import _write_depth_png

REPO = Path(__file__).resolve().parents[1]
ms = importlib.util.spec_from_file_location("trace_accuracy", REPO / "tools" / "trace_accuracy.py")
ta = importlib.util.module_from_spec(ms)
ms.loader.exec_module(ta)


@pytest.fixture(scope="module")
def spec():
    return sp.load_specimen(sp.ensure_extracted(REPO / "specimens", "crack_01"))


def test_the_fitted_file_gives_the_observed_fingertip():
    tip, src = ta.tip_in_camera(REPO / "config" / "robot" / "end_effector.fitted_2026-11-11.yaml")
    assert np.allclose(tip, [0.0082, 0.0358, 0.1382]) and "observed" in src
    cad, src2 = ta.tip_in_camera(REPO / "config" / "robot" / "end_effector.yaml")
    assert "through its camera" in src2 and 0.05 < np.linalg.norm(cad) < 0.2


def test_fingertip_on_a_rendered_trace_view(spec, tmp_path):
    from PIL import Image
    R, t = sd.look_at(spec, 0.20)
    r = sd.render(spec, R, t, seed=3, supersample=1)
    d = tmp_path / "trace_frames"
    d.mkdir()
    Image.fromarray(r.rgb).save(d / "0000_color.png")
    _write_depth_png(r.depth_u16, d / "0000_depth.png")
    (d / "session.json").write_text(json.dumps({"color_intrinsics": r.intrinsics, "depth_scale_m_per_unit": r.depth_scale}))
    # a fingertip 6 cm above a point of the main crack, expressed in this camera's frame
    xy, _, _ = spec.centerline("main").dense(0.5)
    target = np.array([xy[150, 0], xy[150, 1], 60.0]) / 1000.0
    tip_cam = R @ target + t
    out = ta.measure(d, spec, tip_cam)
    row = out["rows"][0]
    assert row["registered"], row
    assert row["cross_track_mm"] < 1.0 and abs(row["height_mm"] - 60.0) < 1.0, row
    assert abs(row["arc_mm"] - 75.0) < 2.0          # 150 samples at 0.5 mm along the centreline
