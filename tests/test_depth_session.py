"""crackvision.depth_session: the arm-held depth test on the 3D-printed plate (planning, geometry, the simulated
camera's registration, the report). The whole chained session is rehearsed by `scripts/crack_pipeline.sh depth-sim`
(simulated runner + rendered specimen); these tests cover the pieces without the runner."""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest

from crackvision import crack_trace as ct
from crackvision import depth_session as ds
from crackvision import kinematics
from crackvision.arm_ik import ArmIK, IKError, check_motion_clearance

REPO = Path(__file__).resolve().parents[1]


@pytest.fixture(autouse=True)
def _fitted_end_effector(monkeypatch):
    """The session plans with the end-effector in force; on the arm that is the 2026-11-11 fit (or the hand-eye
    result), whose fingertip and camera decide the closest safe view."""
    monkeypatch.setenv(kinematics.END_EFFECTOR_ENV, str(REPO / "config" / "robot" / "end_effector.fitted_2026-11-11.yaml"))


def test_view_offsets_shift_across_the_crack():
    across = np.array([1.0, 0.0])
    v = {x["name"]: x for x in ds.view_offsets(list(ds.VIEW_ORDER), across)}
    assert [v[n]["height_m"] for n in ("h30", "h25", "h20")] == [0.30, 0.25, 0.20]
    assert np.allclose(v["h20_a"]["offset_xy"], [ds.SHIFT_M, 0.0]) and np.allclose(v["h20_b"]["offset_xy"], [-ds.SHIFT_M, 0.0])
    with pytest.raises(ValueError):
        ds.view_offsets(["h12"], across)


@pytest.mark.parametrize("centre,yaw", [((0.27, 0.0), 90.0), ((0.25, 0.05), 0.0), ((0.25, -0.05), 90.0)])
def test_every_view_is_reachable_and_clear(centre, yaw):
    ik = ArmIK()
    a = math.radians(yaw)
    across = np.array([math.cos(a + math.pi / 2), math.sin(a + math.pi / 2)])
    plan = ds.plan_views(ik, np.array(centre), ds.view_offsets(list(ds.VIEW_ORDER), across))
    _, T_opt = ct.camera_frames(kinematics.load_end_effector())
    for v in plan:
        T = ik.fk_frame(v["q"], T_opt)
        assert np.linalg.norm(T[:3, 3] - v["camera_m"]) < 0.005, v["name"]
        assert T[2, 2] < -0.999, f"{v['name']}: the camera must look straight down"
        q = np.vstack([v["q"], v["q"]]) if v["leg"] is None else v["leg"][1]
        clr = check_motion_clearance(ik, q)
        assert clr["min_gripper_z_m"] >= ct.TIP_Z_MIN_M, v["name"]
        # the fingertip (13.8 cm along the view) stays well above the plate top at every view
        assert ik.fk(v["q"])[2, 3] - ds.PLATE_TOP_Z_M > 0.04, v["name"]


def test_a_view_too_close_for_the_fingertip_is_refused():
    with pytest.raises(IKError):
        ds.plan_views(ArmIK(), np.array([0.27, 0.0]), [{"name": "h12", "height_m": 0.12, "offset_xy": np.zeros(2)},
                                                       {"name": "h10", "height_m": 0.10, "offset_xy": np.zeros(2)}])


class _Reg:
    def __init__(self, R, t):
        self.R, self.t = R, t


def test_plate_in_base_inverts_the_plate_pose():
    """A registration (p_cam = R p_plate + t) seen through T_base_opt puts the plate back where it was laid."""
    T_bp = ds.T_base_plate((0.28, 0.01), math.radians(80.0), ds.PLATE_TOP_Z_M)
    ik = ArmIK()
    _, T_opt = ct.camera_frames(kinematics.load_end_effector())
    q = ds.plan_views(ik, np.array([0.28, 0.01]), ds.view_offsets(["h20"], np.array([1.0, 0.0])))[0]["q"]
    T_base_opt = ik.fk_frame(q, T_opt)
    T_cp = np.linalg.inv(T_base_opt) @ T_bp
    p = ds.plate_in_base(_Reg(T_cp[:3, :3], T_cp[:3, 3]), T_base_opt)
    assert np.allclose(p["centre_m"], [0.28, 0.01, ds.PLATE_TOP_Z_M], atol=1e-5)
    assert p["tilt_deg"] < 1e-3 and abs(p["yaw_long_side_deg"] - 80.0) < 1e-3
    d = np.array(p["crack_dir_xy"])
    assert abs(np.linalg.norm(d) - 1.0) < 1e-3


def test_simulated_camera_registers_the_plate_where_it_lies(tmp_path):
    """The rendered specimen at an arm-held 20 cm view: the fiducials register and the plate lands within 2 mm of
    where it was laid (the geometry conventions of synth_d405, specimen_eval and FK agree)."""
    ik = ArmIK()
    lay = (0.272, 0.006, 90.0)
    q = ds.plan_views(ik, np.array([0.27, 0.0]), ds.view_offsets(["h20"], np.array([1.0, 0.0])))[0]["q"]
    state = tmp_path / "arm_state.json"
    import time
    state.write_text(json.dumps({"schema": ct.STATE_SCHEMA, "wall_time_ns": time.time_ns(), "mode": "chain_hold", "positions_rad": q.tolist(),
                                 "ref_rad": q.tolist(), "velocity_rad_s": [0.0] * 6, "chain_index": 0}))
    import logging
    cam = ds.SimDepthCamera(state, 0, ds.T_base_plate(lay[:2], math.radians(lay[2]), ds.PLATE_TOP_Z_M), REPO,
                            logging.getLogger("t"))
    frames, info = cam.burst(4)
    assert len(frames) == 4 and info["color_intrinsics"]["width"] == 848
    sess = ds.Session.__new__(ds.Session)
    sess.cfg = type("C", (), {"root": REPO})()
    _, T_opt = ct.camera_frames(kinematics.load_end_effector())
    p = sess.register(frames, info, ik.fk_frame(q, T_opt))
    assert p["registered"], p
    assert np.linalg.norm(np.array(p["centre_m"][:2]) - np.array(lay[:2])) < 0.002, p["centre_m"]
    assert abs(p["top_z_m"] - ds.PLATE_TOP_Z_M) < 0.002 and p["tilt_deg"] < 0.5
    assert p["surface"]["fused"]["rms_mm"] < p["surface"]["one_frame"]["rms_mm"]


def test_report_reads_a_record_without_analysis(tmp_path):
    rec = {"case": "t1", "created_utc": "x", "end_effector": {"file": "config/robot/end_effector.yaml"},
           "result": "completed", "views": [
               {"name": "h20", "burst": {"frames": 30}, "plate": {"registered": True, "centre_m": [0.27, 0.0, 0.015],
                "top_z_m": 0.015, "tilt_deg": 0.1, "registration": {"reproj_px_rms": 0.2},
                "surface": {"one_frame": {"rms_mm": 0.3}, "fused": {"rms_mm": 0.1, "valid_fraction": 0.99}}}},
               {"name": "h25", "burst": {"frames": 30}, "plate": {"registered": True, "centre_m": [0.273, 0.002, 0.016],
                "top_z_m": 0.016, "tilt_deg": 0.2, "registration": {"reproj_px_rms": 0.2}, "surface": {}}},
               {"name": "h30", "burst": {"error": "no complete burst"}}]}
    md = ds.report_md(rec, tmp_path)
    assert "| h20 | 30 | - / - | yes |" in md and "no complete burst" in md
    assert "x 3.0 mm, y 2.0 mm" in md                      # the calibration check from the plate's spread


def test_bench_table_handles_errors_and_widths():
    doc = {"real": [{"run": "/a/h20/burst", "camera_height_m": 0.21, "surface_rmse_mm": 0.1,
                     "main": {"depth_ratio_median": 0.4, "depth_recovered_70pct": 0.2, "detected_length_fraction": 0.5,
                              "by_width": {"0-1.5 mm": {"depth_ratio_median": 0.1}, "3-99 mm": {"depth_ratio_median": 0.6}}},
                     "false_groove_area_mm2": 3.0},
                    {"run": "/a/h30/burst", "error": "registration failed: x"}]}
    L = ds.bench_table(doc)
    assert any("h20/burst" in x and "0.1 / - / 0.6" in x for x in L)
    assert any("h30/burst" in x and "registration failed" in x for x in L)


def test_a_camera_lost_after_the_check_ends_the_session_and_sends_the_arm_home(tmp_path):
    import logging
    import types
    s = ds.Session.__new__(ds.Session)
    s.args = types.SimpleNamespace(case="t", no_recentre=False)
    s.log, s.chain, s.out, s.seg = logging.getLogger("t"), tmp_path / "chain", tmp_path / "out", 0
    s.record = {"events": [], "views": []}
    import time
    s.t0_ns = time.time_ns()
    s.hold = lambda q, first=False: {}
    s.capture_view = lambda v: {"name": v["name"], "burst": {"error": "no complete burst"}, "stereo": {"error": "x"}}
    written = []
    s.write_seg = lambda *a, **k: written.append(a)
    plan = [{"name": "h30", "camera_m": np.zeros(3), "q": np.zeros(6), "leg": None},
            {"name": "h25", "camera_m": np.zeros(3), "q": np.zeros(6), "leg": (np.zeros(2), np.zeros((2, 6)))}]
    rc = s._run(plan, np.array([0.25, 0.0]), np.array([1.0, 0.0]))
    assert rc != 0 and not written, "no further segment after a view without any frames"
    assert (tmp_path / "chain" / "finish").read_text().startswith("camera lost")


def test_sim_camera_pastes_the_real_gripper_at_the_fingertip():
    """The simulated wrist camera shows the real gripper (rigid mount: the same pixels in every frame), at 848x480
    and scaled at 1280x720, in colour and in depth (nearer than 15 cm)."""
    from pathlib import Path
    import numpy as np
    from crackvision import depth_session as ds
    repo = Path(__file__).resolve().parents[1]
    cam = ds.SimDepthCamera.__new__(ds.SimDepthCamera)
    cam.gripper = dict(np.load(repo / "specimens" / "gripper_view" / "gripper_848x480.npz"))
    for H, W in ((480, 848), (720, 1280)):
        rgb = np.full((H, W, 3), 200, np.uint8)
        d = np.full((H, W), 2500, np.uint16)                 # 0.25 m at 1e-4 m per unit
        cam._paste_gripper(rgb, d, 1e-4)
        k = W / 848
        below_tip = (int(420 * k), int(449 * k))
        assert rgb[below_tip].mean() < 120                   # the black finger
        assert 0 <= d[below_tip] * 1e-4 < 0.15
        assert rgb[int(100 * k), int(100 * k)].mean() == 200     # elsewhere untouched
