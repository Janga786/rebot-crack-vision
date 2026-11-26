"""config/calibration/handeye_poses.json and the trajectories built from it: every pose and every sample of every
move is re-checked here with the repo's own reference code (kinematics, arm_ik, the gravity survey's Checker,
gravity_model), independently of the vectorised checks the generator used."""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from crackvision import gravity_model as gmod
from crackvision import handeye as he
from crackvision import kinematics
from crackvision.arm_ik import (RUNNER_SPEED_CAP_RAD_S, TRAJECTORY_SCHEMA, ArmIK, check_motion_clearance, min_body_z,
                                peak_speed_fraction, slow_to_fit)
from crackvision.crack_trace import camera_frames

REPO = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("make_handeye_poses", REPO / "tools" / "make_handeye_poses.py")
mhp = importlib.util.module_from_spec(spec)
sys.modules["make_handeye_poses"] = mhp
spec.loader.exec_module(mhp)

POSES = REPO / "config" / "calibration" / "handeye_poses.json"


@pytest.fixture(scope="module")
def doc():
    return json.loads(POSES.read_text())


def pose_list_end_effector(doc) -> Path:
    f = Path((doc["camera"].get("end_effector") or {}).get("file") or kinematics.DEFAULT_END_EFFECTOR)
    return f if f.is_absolute() else REPO / f


@pytest.fixture(autouse=True)
def _pose_list_end_effector(doc, monkeypatch):
    """The poses were chosen with the end-effector the list names (2026-11-12: the fitted camera, not CAD); every
    check here uses that one, camera AND collision boxes, as the generator did."""
    monkeypatch.setenv(kinematics.END_EFFECTOR_ENV, str(pose_list_end_effector(doc)))


@pytest.fixture(scope="module")
def scene(doc):
    return mhp.scene_from_doc(doc)


def test_the_list_names_the_end_effector_it_was_chosen_with(doc):
    eed = doc["camera"]["end_effector"]
    assert kinematics.file_sha256(pose_list_end_effector(doc)) == eed["sha256"]
    assert eed["wrist_camera_value_status"] in ("nominal", "measured")


def test_scene_from_doc_refuses_a_changed_end_effector(doc, tmp_path):
    import copy
    changed = tmp_path / "ee.yaml"
    changed.write_text(pose_list_end_effector(doc).read_text() + "\n# edited\n")
    d2 = copy.deepcopy(doc)
    d2["camera"]["end_effector"]["file"] = str(changed)
    with pytest.raises(mhp.IKError, match="changed since the pose list was generated"):
        mhp.scene_from_doc(d2)


@pytest.fixture(scope="module")
def gravity():
    ug = gmod.UrdfGravity()
    return ug, gmod.extra_bodies(gmod.load_model())


def test_the_list_has_15_to_20_solve_poses_and_held_out_validation_poses(doc):
    assert doc["schema"] == mhp.POSES_SCHEMA
    solve = [p for p in doc["poses"] if p["role"] == "solve"]
    val = [p for p in doc["poses"] if p["role"] == "validation"]
    assert 15 <= len(solve) <= 20 and len(val) >= 3
    ids = [p["id"] for p in doc["poses"]]
    assert len(set(ids)) == len(ids)
    assert all(p["all_checks_pass"] for p in doc["poses"])
    for v in val:                                   # a validation pose is not a copy of a solve pose
        assert min(np.abs(np.array(v["q_rad"]) - np.array(s["q_rad"])).max() for s in solve) > 0.05
    assert doc["placement"]["centre_m"][:2] == [0.30, 0.0] and doc["placement"]["board_z_m"] == 0.0
    assert doc["board"]["sha256"] == he.sha256_file(REPO / doc["board"]["file"])
    assert doc["camera"]["color_intrinsics"]["width"] == 848 and doc["camera"]["end_effector"]["wrist_camera_value_status"] == "nominal"


def test_every_pose_passes_the_existing_checks_with_unchanged_limits(doc, scene, gravity):
    ug, extra = gravity
    chain = kinematics.load_chain()
    limits = {j.name: (j.lower, j.upper) for j in chain.joints if j.type != "fixed"}
    ik, ikg = ArmIK(), ArmIK(tool="gripper_link")
    _, T_opt = camera_frames(kinematics.load_end_effector())
    kp = np.array([gmod.KP[k] for k in gmod.ARM])
    scale = np.array([gmod.RUNNER_SCALE[k] for k in gmod.ARM])
    worst_torque = worst_sag = 0.0
    for p in doc["poses"]:
        q = np.array(p["q_rad"])
        for k, (lo, hi) in enumerate(limits.values()):                     # URDF limits, the planners' 0.05 rad margin
            assert lo + 0.05 <= q[k] <= hi - 0.05, p["id"]
        T = chain.fk(list(q))                                              # FK: three implementations agree
        assert np.abs(T - ikg.fk(q)).max() < 1e-9
        assert T[2, 3] >= 0.135, f"{p['id']}: gripper_link below the planners' floor"
        z, box = min_body_z(ik, q)
        assert z >= 0.03, f"{p['id']}: {box} {z:.3f} m above the table"
        assert scene.checker.problems(q) == [], p["id"]                    # guard windows + keep-outs (+1 cm)
        clr = check_motion_clearance(ik, np.vstack([q, q]))                # fold -> pose -> fold as the runner plays it
        assert clr["min_body_z_m"] >= 0.03
        # IK/FK consistency: the pose is an ArmIK solution of its recorded camera target
        r = ik.solve(p["camera_position_m"], q, p["optical_axis_base"], T_tip=camera_frames(kinematics.load_end_effector())[0],
                     tol_pos_m=2e-4, tol_point_rad=2e-3)
        assert r.ok and np.abs(r.q - q).max() < 5e-3, p["id"]
        cam = ik.fk_frame(q, T_opt)
        assert np.abs(cam[:3, 3] - p["camera_position_m"]).max() < 1e-4 and np.abs(cam[:3, 2] - p["optical_axis_base"]).max() < 1e-4
        g = ug.hold_torques(q[None], extra)[0]                             # the brief's own formula
        assert abs(g[1]) <= 0.85 * gmod.FF_CAP["j2"], f"{p['id']}: J2 gravity {g[1]:.2f} Nm"
        sag = (g - ug.hold_torques(q[None])[0] * scale) / kp
        assert abs(sag[1]) * 1000 <= doc["limits"]["predicted_j2_sag_limit_mrad"] + 1e-6 <= 50.0
        assert p["checks"]["j2_torque"]["nm"] == pytest.approx(g[1], abs=2e-3)
        assert p["checks"]["predicted_sag_mrad"]["j2"] == pytest.approx(sag[1] * 1000, abs=0.06)
        q_sag = q.copy()
        q_sag[1:4] -= 1.5 * sag[1:4]                                        # still clear when sagged 1.5x the prediction
        assert scene.checker.problems(q_sag, margin=0.0) == [], p["id"]
        worst_torque, worst_sag = max(worst_torque, abs(g[1])), max(worst_sag, abs(sag[1]) * 1000)
    s = doc["summary"]
    assert max(s["worst_abs_j2_torque_nm"], doc["validation_summary"]["worst_abs_j2_torque_nm"]) == pytest.approx(worst_torque, abs=2e-3)
    assert max(s["worst_abs_predicted_j2_sag_mrad"], doc["validation_summary"]["worst_abs_predicted_j2_sag_mrad"]) == pytest.approx(worst_sag, abs=0.06)


def test_the_committed_records_reproduce_exactly(doc):
    assert mhp.verify(argparse.Namespace(poses=POSES)) == []


def test_views_see_the_board_at_a_usable_distance_and_angle(doc):
    for p in doc["poses"]:
        assert 0.15 <= p["distance_to_board_centre_m"] <= 0.35
        assert p["tilt_from_board_normal_deg"] <= 45.0
        assert p["view"]["charuco_corners_detected_sim"] >= 16 and p["view"]["corners_in_image"] >= 16
    solve = [p for p in doc["poses"] if p["role"] == "solve"]
    d = [p["distance_to_board_centre_m"] for p in solve]
    assert max(d) - min(d) >= 0.08, "a range of distances"
    assert sum(p["view"]["whole_board_in_view"] for p in solve) >= len(solve) - 2


def test_gripper_rotations_spread_at_least_30_deg_about_three_axes(doc):
    solve = [p for p in doc["poses"] if p["role"] == "solve"]
    ikg = ArmIK(tool="gripper_link")
    R = np.array([ikg.fk(np.array(p["q_rad"]))[:3, :3] for p in solve])
    sp = mhp.rotation_spread(R)
    assert sp == doc["summary"]["rotation_spread_gripper"]
    assert min(sp["principal_axes_range_deg"]) >= 30.0, sp
    assert min(sp["about_base_xyz_range_deg"]) >= 30.0, sp
    pw = sp["pairwise_relative_rotation_deg"]
    assert pw["max"] <= 116.0 and pw["pairs_in_tsai_window"] >= 0.8 * pw["pairs"]
    # an independent measure: the relative-rotation axes are not near-parallel
    Hg = [he.make_T(r, [0, 0, 0]) for r in R]
    assert he.pose_set_quality(Hg)["axis_diversity"] > 0.2


@pytest.fixture(scope="module")
def plans(tmp_path_factory):
    out = tmp_path_factory.mktemp("plan")
    base = dict(poses=POSES, dwell_s=mhp.DWELL_S, out_dir=out, prefix=None, rehearse=False, slows=[1.0])
    solve = mhp.plan(argparse.Namespace(role="solve", ids=None, batch_size=5, **base))
    val = mhp.plan(argparse.Namespace(role="validation", ids=None, batch_size=5, **base))
    return out, solve, val


def test_batches_cover_every_pose_once_and_each_file_is_a_valid_runner_trajectory(doc, plans):
    out, solve, val = plans
    seen = [pid for f in solve["files"] for pid in f["poses"]]
    assert sorted(seen) == sorted(p["id"] for p in doc["poses"] if p["role"] == "solve")
    assert sorted(pid for f in val["files"] for pid in f["poses"]) == sorted(p["id"] for p in doc["poses"] if p["role"] == "validation")
    assert all(len(f["poses"]) <= 5 for f in solve["files"])
    by_id = {p["id"]: p["q_rad"] for p in doc["poses"]}
    for f in solve["files"] + val["files"]:
        traj = json.loads(Path(f["path"]).read_text())
        assert traj["schema"] == TRAJECTORY_SCHEMA and traj["joint_names"] == [f"joint{i}" for i in range(1, 7)]
        t = np.array([p["t_s"] for p in traj["points"]])
        q = np.array([p["positions"] for p in traj["points"]])
        assert t[0] == 0 and (np.diff(t) > 0).all()
        stops = traj["handeye"]["stops"]
        assert [s["pose_id"] for s in stops] == f["poses"]
        for s in stops:                                       # the file rests exactly on the pose for the whole dwell
            assert s["q_rad"] == by_id[s["pose_id"]]
            m = (t >= s["t0_s"] - 1e-9) & (t <= s["t1_s"] + 1e-9)
            assert m.sum() >= 2 and np.abs(q[m] - np.array(s["q_rad"])).max() < 1e-9
            assert s["t1_s"] - s["t0_s"] == pytest.approx(mhp.DWELL_S)
        assert np.allclose(q[0], stops[0]["q_rad"]) and np.allclose(q[-1], stops[-1]["q_rad"])


def test_every_sample_of_every_file_is_clear_slow_enough_and_light_on_j2(scene, gravity, plans):
    ug, extra = gravity
    ik = ArmIK()
    _out, solve, val = plans
    for f in solve["files"] + val["files"]:
        traj = json.loads(Path(f["path"]).read_text())
        t = np.array([p["t_s"] for p in traj["points"]])
        q = np.array([p["positions"] for p in traj["points"]])
        assert peak_speed_fraction(t, q).max() <= 0.6 + 1e-6
        assert slow_to_fit(t, q, 0.6)[1] == 1.0
        # the runner's own interpolation (monotone cubic) cannot exceed the planned-speed caps either
        v = np.abs(np.diff(q, axis=0)) / np.diff(t)[:, None]
        assert (1.5 * v.max(axis=0) <= RUNNER_SPEED_CAP_RAD_S).all()
        clr = check_motion_clearance(ik, q)                       # includes the fold approach and the return
        assert clr["min_body_z_m"] >= 0.03 and clr["min_gripper_z_m"] >= 0.135
        full = np.vstack([scene.approach_path(q[0]), q, scene.approach_path(q[-1])[::-1]])
        for qq in full[::3]:
            if np.abs(qq).max() > 1e-9:
                assert scene.checker.problems(qq, margin=0.0) == []
        g2 = ug.hold_torques(full, extra)[:, 1]
        assert np.abs(g2).max() <= 0.85 * gmod.FF_CAP["j2"]
        assert f["max_abs_j2_torque_nm"] == pytest.approx(float(np.abs(g2).max()), abs=2e-3)
        assert ((q >= scene.lo - 1e-9) & (q <= scene.hi + 1e-9)).all(), "0.05 rad inside the joint limits"


def test_batch_size_one_and_a_requeued_subset(doc, tmp_path):
    base = dict(poses=POSES, dwell_s=mhp.DWELL_S, out_dir=tmp_path, rehearse=False, slows=[1.0])
    one = mhp.plan(argparse.Namespace(role="solve", ids="p03,p11,p07", batch_size=1, prefix="solo", **base))
    assert [f["poses"] for f in one["files"]] and all(len(f["poses"]) == 1 for f in one["files"])
    assert sorted(pid for f in one["files"] for pid in f["poses"]) == ["p03", "p07", "p11"]
    sub = mhp.plan(argparse.Namespace(role="solve", ids="p03,p11,p07", batch_size=5, prefix="r2", **base))
    assert sorted(pid for f in sub["files"] for pid in f["poses"]) == ["p03", "p07", "p11"]
    assert (tmp_path / "r2_manifest.json").is_file() and not sub["rehearsed"]
    with pytest.raises(mhp.IKError, match="unknown pose"):
        mhp.plan(argparse.Namespace(role="solve", ids="p99", batch_size=5, prefix="x", **base))


def test_rehearse_can_only_ever_call_the_runner_with_rehearse(monkeypatch, tmp_path):
    calls = []

    class Done:
        returncode, stderr = 0, ""
        stdout = ("arm_guard pre-flight OK: 7419 command cycles x 7 motors accepted; keep-out margin >= 37 mm\n"
                  "outcome: completed\nmax |ref-pos| per joint: j1 0.007; max gap 14.0 ms; csv x\n")

    monkeypatch.setattr(mhp.subprocess, "run", lambda cmd, **kw: (calls.append((cmd, kw["env"])), Done())[1])
    monkeypatch.setenv("DEMO_EXTRA", "--state-file /tmp/x.json --gains j2=100/4,j3=80/4")
    r = mhp.rehearse(tmp_path / "t.json", 2.0)
    cmd, env = calls[0]
    assert cmd[1] == "--rehearse" and cmd[0].endswith("run-trajectory.sh") and cmd[-1] == "2"
    assert env["DEMO_EXTRA"] == "--gains j2=100/4,j3=80/4" == r["demo_extra"], "gains go through, --state-file does not"
    assert r["ok"] and r["outcome"] == "completed" and r["keepout_margin_mm"] == 37 and not r["guard_fault"]
    Done.stdout = "GUARD FAULT: keep-out\noutcome: aborted_guard\n"
    assert not mhp.rehearse(tmp_path / "t.json", 1.0)["ok"]


def test_tonights_rehearsals_if_the_plan_directory_is_still_there():
    """data/handeye/plan is git-ignored and regenerated; when present, its manifests must show every file rehearsed
    at x1 and x2 with `outcome: completed`, the guard pre-flight clean and no guard fault."""
    found = sorted((REPO / "data" / "handeye" / "plan").glob("*_manifest.json"))
    if not found:
        pytest.skip("no data/handeye/plan (run scripts/handeye.sh plan)")
    for path in found:
        m = json.loads(path.read_text())
        if not m.get("rehearsed"):
            pytest.skip(f"{path.name} was planned without --rehearse")
        assert m["poses_file_sha256"] == he.sha256_file(POSES), "the plan is older than the pose list: handeye.sh plan"
        for f in m["files"]:
            assert sorted(r["slow"] for r in f["rehearsal"]) == [1.0, 2.0]
            for r in f["rehearsal"]:
                assert r["ok"] and r["outcome"] == "completed" and r["guard_preflight_ok"] and not r["guard_fault"]
