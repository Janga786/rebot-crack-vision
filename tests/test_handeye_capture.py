"""crackvision.handeye_capture: a stop is captured when the arm is STATIONARY (not when it reached the commanded
pose), the measured joint angles are what is recorded, and a pose without a real image is never recorded as done.

The arm is a thread that writes rebot.arm_state/1 files as demo_move.py --state-file does; the camera is a fake with
the ResilientCamera interface, and the real ResilientCamera over a fake source."""

from __future__ import annotations

import importlib.util
import json
import os
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np
import pytest

from crackvision import handeye as he
from crackvision import handeye_capture as hc
from crackvision.arm_ik import ArmIK
from crackvision.logging_setup import EXIT_OK, EXIT_PRECONDITION
from crackvision.recording import CaptureFrame, _read_depth_png

REPO = Path(__file__).resolve().parents[1]
POSES = json.loads((REPO / "config" / "calibration" / "handeye_poses.json").read_text())
BY_ID = {p["id"]: p for p in POSES["poses"]}
INTR = POSES["camera"]["color_intrinsics"]
INFO = {"color_intrinsics": INTR, "depth_scale_m_per_unit": 1e-4, "aligned_to": "color",
        "device": {"serial": "fake", "usb_type": "3.2", "name": "fake"}}
FAST = hc.StillParams(hold_s=0.25)
SAG = np.array([0.0, -0.09, 0.012, 0.006, 0.0, 0.0])          # the 2026-10-30 search: J2 89 mrad off the commanded pose


def stops_of(*ids: str) -> list[dict]:
    return [{"index": k, "pose_id": i, "q_rad": BY_ID[i]["q_rad"], "t0_s": 0.0, "t1_s": 4.0} for k, i in enumerate(ids)]


def state(ref, pos=None, *, kind="trajectory", mode="path", vel=0.0, wall=None, with_ref=True) -> dict:
    d = {"schema": hc.STATE_SCHEMA, "script_version": "test", "wall_time_ns": time.time_ns() if wall is None else wall,
         "simulated": True, "t_s": 0.0, "mode": mode, "seg": 1, "segment_kind": kind,
         "joint_names": [f"joint{i}" for i in range(1, 7)],
         "positions_rad": [float(v) for v in (ref if pos is None else pos)], "velocity_rad_s": [vel] * 6}
    if with_ref:
        d["ref_rad"] = [float(v) for v in ref]
    return d


class Arm(threading.Thread):
    """Publishes a scripted sequence [(seconds, kwargs for state()) ...] to the state file, 50 times a second."""

    def __init__(self, path: Path, script: list[tuple[float, dict]]) -> None:
        super().__init__(daemon=True)
        self.path, self.script = path, script

    def run(self) -> None:
        for seconds, kw in self.script:
            t_end = time.monotonic() + seconds
            while time.monotonic() < t_end:
                pos = kw.get("pos")
                if callable(pos):
                    kw2 = dict(kw, pos=pos(time.monotonic()))
                else:
                    kw2 = kw
                tmp = self.path.with_name(self.path.name + ".tmp")
                tmp.write_text(json.dumps(state(**kw2)))
                os.replace(tmp, self.path)
                time.sleep(0.02)


class FakeCam:
    """The ResilientCamera interface: read() gives a frame, or None while `down()` says the cable is out."""

    def __init__(self, image: np.ndarray | None = None, down=lambda: False) -> None:
        self.image = np.full((480, 848, 3), 128, np.uint8) if image is None else image
        self.depth = np.full((480, 848), 3000, np.uint16)
        self.down, self.n, self.connected, self.session_info = down, 0, True, INFO
        self.usb_type, self.dropouts, self.last_error = "3.2", [], None

    def read(self, timeout_s: float | None = 2.0) -> CaptureFrame | None:
        if self.down():
            self.connected, self.last_error = False, "fake: unplugged"
            time.sleep(0.03)
            return None
        self.connected = True
        time.sleep(0.012)
        self.n += 1
        img = self.image.copy()
        img[0, 0, 0] = self.n % 251                      # every frame is a different array
        return CaptureFrame(frame_index=self.n, color_rgb=img, depth_u16=self.depth, color_timestamp=self.n / 30,
                            color_timestamp_domain="system_time", depth_timestamp=self.n / 30,
                            depth_timestamp_domain="system_time", color_frame_number=self.n, depth_frame_number=self.n,
                            host_monotonic_ns=time.monotonic_ns())


@pytest.fixture(scope="module")
def board():
    return he.load_board()


def run_batch(tmp_path, board, cam, stops, script, **kw):
    sf = tmp_path / "arm_state.json"
    arm = Arm(sf, script)
    said: list[str] = []
    arm.start()
    res = hc.capture_batch(cam, stops, tmp_path / "s", "solve", board, sf, burst=4, keep=2, params=FAST, timeout_s=20.0,
                           stale_s=1.5, say=said.append, **kw)
    arm.join(timeout=10)
    return res, said


# ---- the stop detector ---------------------------------------------------------------------------------------------

def test_a_sagging_arm_is_still_and_at_its_stop_although_it_never_reached_the_commanded_pose():
    stops = stops_of("p01", "p08")
    q = np.array(stops[1]["q_rad"])
    tr = hc.StopTracker(stops, hc.StillParams(hold_s=0.5))
    t0 = 1_000_000_000_000
    for k in range(14):
        tr.update(state(q, q + SAG + 1e-4 * np.sin(k), wall=t0 + k * 50_000_000))
    assert tr.stop == 1, "the stop is the one the runner's reference rests on"
    assert np.abs(SAG).max() > 0.05, "this pose would have failed crack_trace's 0.05 rad settle test"
    assert tr.still_at(t0 + 13 * 50_000_000) and not tr.still_at(t0 + 5 * 50_000_000)
    assert tr.still_since_ns == t0


def test_moving_wrong_segment_or_a_gap_is_not_still():
    stops = stops_of("p01", "p08")
    q = np.array(stops[0]["q_rad"])
    t0 = 2_000_000_000_000
    tr = hc.StopTracker(stops, hc.StillParams(hold_s=0.3))
    for k in range(10):                                   # creeping 1 mrad per sample: never still for 0.3 s
        tr.update(state(q, q + SAG + 0.001 * k, wall=t0 + k * 50_000_000))
    assert not tr.still_at(t0 + 9 * 50_000_000)
    tr = hc.StopTracker(stops, hc.StillParams(hold_s=0.3))
    for k in range(10):
        tr.update(state(q, q, vel=0.2, wall=t0 + k * 50_000_000))
    assert tr.stop is None and not tr.run
    tr = hc.StopTracker(stops, hc.StillParams(hold_s=0.3))
    for k in range(10):                                   # resting at the stop's angles, but on the approach
        tr.update(state(q, q, kind="approach", wall=t0 + k * 50_000_000))
    assert tr.stop is None
    tr = hc.StopTracker(stops, hc.StillParams(hold_s=0.3))
    for k in range(10):                                   # the reference is between two stops (a transit)
        tr.update(state(0.5 * (q + np.array(stops[1]["q_rad"])), q, wall=t0 + k * 50_000_000))
    assert tr.stop is None
    tr = hc.StopTracker(stops, hc.StillParams(hold_s=0.3))
    for k in range(6):
        tr.update(state(q, q, wall=t0 + k * 50_000_000))
    tr.update(state(q, q, wall=t0 + 6 * 50_000_000 + 2_000_000_000))      # a 2 s hole in the stream
    assert tr.still_since_ns == t0 + 6 * 50_000_000 + 2_000_000_000


def test_one_spiking_velocity_reading_does_not_end_a_still_period_two_in_a_row_do():
    stops = stops_of("p01")
    q = np.array(stops[0]["q_rad"])
    t0 = 3_000_000_000_000
    tr = hc.StopTracker(stops, hc.StillParams(hold_s=0.3))
    for k in range(12):
        tr.update(state(q, q + SAG, vel=0.4 if k == 6 else 0.0, wall=t0 + k * 50_000_000))
    assert tr.still_since_ns == t0 and len(tr.run) == 12
    for k in range(12, 14):
        tr.update(state(q, q + SAG, vel=0.4, wall=t0 + k * 50_000_000))
    assert not tr.run


def test_without_ref_rad_the_nearest_stop_within_015_rad_and_unambiguous():
    stops = stops_of("p01", "p08")
    tr = hc.StopTracker(stops)
    q = np.array(stops[1]["q_rad"])
    assert tr.identify(state(q, q + SAG, with_ref=False)) == 1
    assert tr.identify(state(q, q + 2.5 * SAG, with_ref=False)) is None          # 0.225 rad away: not ours
    twins = [dict(stops[0]), dict(stops[0], pose_id="x", q_rad=(np.array(stops[0]["q_rad"]) + 0.05).tolist())]
    assert hc.StopTracker(twins).identify(state(q, np.array(twins[0]["q_rad"]) + 0.02, with_ref=False)) is None
    tr.update(state(q, q, kind="return", mode="path"))
    assert not tr.run_over                                 # a return before any trajectory state is not "over"
    tr.update(state(q, q))
    tr.update(state(q, q, kind="return"))
    assert tr.run_over
    tr2 = hc.StopTracker(stops)
    tr2.update(state(q, q, kind=None, mode="guard_hold"))
    assert tr2.run_over


def test_stale_state_files_are_ignored(tmp_path):
    sf = tmp_path / "s.json"
    sf.write_text(json.dumps(state(np.zeros(6), wall=1_000)))
    assert hc.read_state(sf, not_before_ns=time.time_ns()) is None
    assert hc.read_state(sf) is not None
    sf.write_text("{not json")
    assert hc.read_state(sf) is None and hc.read_state(tmp_path / "missing.json") is None


# ---- one batch -----------------------------------------------------------------------------------------------------

def test_both_stops_are_captured_with_the_measured_pose_and_everything_is_on_disk(tmp_path, board):
    stops = stops_of("p01", "p08")
    q0, q1 = np.array(stops[0]["q_rad"]), np.array(stops[1]["q_rad"])
    script = [(0.3, dict(ref=np.zeros(6), kind="approach")),
              (1.2, dict(ref=q0, pos=q0 + SAG)),
              (0.4, dict(ref=0.5 * (q0 + q1), pos=0.5 * (q0 + q1), vel=0.3)),
              (1.2, dict(ref=q1, pos=q1 + SAG)),
              (0.6, dict(ref=np.zeros(6), kind="return"))]
    res, said = run_batch(tmp_path, board, FakeCam(), stops, script)
    assert res.captured == ["p01", "p08"] and res.missed == [] and res.reason == "every stop captured"
    for st, q in zip(stops, (q0, q1)):
        d = tmp_path / "s" / "solve" / st["pose_id"]
        doc = json.loads((d / "view.json").read_text())
        assert doc["schema"] == he.VIEW_SCHEMA and doc["pose_id"] == st["pose_id"] and doc["role"] == "solve"
        assert np.allclose(doc["q_measured_rad"], q + SAG, atol=2e-4), "the MEASURED pose is recorded, not the planned"
        assert np.allclose(doc["measured_minus_planned_rad"], SAG, atol=2e-4)
        assert doc["q_planned_rad"] == st["q_rad"] and doc["q_reference_rad"] == pytest.approx(st["q_rad"])
        assert np.allclose(doc["T_base_link_gripper_link"], ArmIK(tool="gripper_link").fk(doc["q_measured_rad"]), atol=1e-8)
        assert doc["n_state_samples"] >= 3 and max(doc["q_measured_ptp_rad"]) < 0.003 and "q_measured_std_rad" in doc
        assert doc["color_intrinsics"] == INTR and doc["depth_scale_m_per_unit"] == 1e-4
        assert doc["burst"]["n_frames"] == 4 and len(doc["frames"]) == 2
        assert doc["frames"][0]["sharpness"] >= doc["frames"][1]["sharpness"]
        assert doc["burst"]["first_frame_wall_time_ns"] - doc["state_wall_time_ns"][0] < 200_000_000
        assert doc["charuco"]["corners"] == 0 and doc["charuco"]["of"] == 25     # a grey frame: no board
        assert (d / "color.png").is_file() and (d / "color_1.png").is_file()
        depth = _read_depth_png(d / "depth.png")
        assert depth.dtype == np.uint16 and depth.shape == (480, 848) and depth[0, 0] == 3000
        assert hc.view_done(tmp_path / "s", "solve", st["pose_id"]) is not None
    assert res.low_corners == ["p01", "p08"] and any("BOARD NOT SEEN" in m for m in said)
    assert any("measured - planned J2 -90 mrad" in m for m in said)
    # resume: nothing is captured twice
    res2, _ = run_batch(tmp_path, board, FakeCam(), stops, script[:1])
    assert res2.skipped_done == ["p01", "p08"] and res2.captured == [] and res2.missed == []


def test_a_camera_dropout_never_records_a_pose_blind_and_later_stops_are_captured(tmp_path, board):
    stops = stops_of("p01", "p08")
    q0, q1 = np.array(stops[0]["q_rad"]), np.array(stops[1]["q_rad"])
    t_start = time.monotonic()
    cam = FakeCam(down=lambda: time.monotonic() - t_start < 1.9)        # unplugged during the whole first stop
    script = [(0.3, dict(ref=np.zeros(6), kind="approach")), (1.3, dict(ref=q0, pos=q0 + SAG)),
              (0.4, dict(ref=0.5 * (q0 + q1), pos=0.5 * (q0 + q1), vel=0.3)), (1.6, dict(ref=q1, pos=q1 + SAG)),
              (0.6, dict(ref=np.zeros(6), kind="return"))]
    res, said = run_batch(tmp_path, board, cam, stops, script)
    assert res.captured == ["p08"] and res.missed == ["p01"]
    assert hc.view_done(tmp_path / "s", "solve", "p01") is None
    assert not (tmp_path / "s" / "solve" / "p01" / "view.json").exists()
    assert any("CAMERA DISCONNECTED" in m for m in said) and any("p01" in m and "NOT recorded" in m for m in said)
    assert any("camera reconnected" in m for m in said)
    assert "run is over" in res.reason


def test_an_arm_that_never_comes_to_rest_is_not_captured(tmp_path, board):
    stops = stops_of("p01")
    q0 = np.array(stops[0]["q_rad"])
    wobble = lambda t: q0 + SAG + 0.004 * np.sin(12.0 * t)             # 8 mrad peak to peak at 2 Hz
    script = [(1.5, dict(ref=q0, pos=wobble)), (0.5, dict(ref=np.zeros(6), kind="return"))]
    res, _ = run_batch(tmp_path, board, FakeCam(), stops, script)
    assert res.captured == [] and res.missed == ["p01"] and "run is over" in res.reason
    assert not (tmp_path / "s" / "solve" / "p01").exists() or not any((tmp_path / "s" / "solve" / "p01").iterdir())


def test_the_capture_ends_when_the_runner_stops_publishing(tmp_path, board):
    stops = stops_of("p01")
    script = [(0.5, dict(ref=np.zeros(6), kind="approach"))]            # then silence: the runner died
    t0 = time.monotonic()
    res, _ = run_batch(tmp_path, board, FakeCam(), stops, script)
    assert res.missed == ["p01"] and "stopped updating" in res.reason and time.monotonic() - t0 < 6.0


def test_a_view_without_its_record_is_not_done(tmp_path, board):
    stops = stops_of("p03")
    frames = [(FakeCam().read(), time.time_ns())]
    states = [state(stops[0]["q_rad"]) for _ in range(3)]
    hc.write_view(tmp_path, "solve", stops[0], frames, states, INFO, board)
    assert hc.view_done(tmp_path, "solve", "p03") is not None
    (tmp_path / "solve" / "p03" / "color.png").unlink()                  # an image is missing
    assert hc.view_done(tmp_path, "solve", "p03") is None
    with pytest.raises(ValueError):
        hc.write_view(tmp_path, "solve", stops[0], [], states, INFO, board)


# ---- the real ResilientCamera, a synthetic board camera and the replayed arm ---------------------------------------

def _sim_tool():
    spec = importlib.util.spec_from_file_location("handeye_sim", REPO / "tools" / "handeye_sim.py")
    mod = sys.modules.get("handeye_sim") or importlib.util.module_from_spec(spec)
    if "handeye_sim" not in sys.modules:
        sys.modules["handeye_sim"] = mod
        spec.loader.exec_module(mod)
    return mod


def test_end_to_end_with_the_real_resilient_camera_a_dropout_and_a_sagging_replayed_arm(tmp_path, board):
    """SYNTHETIC. The real crackvision.resilient_camera.ResilientCamera over a camera that renders the board from
    the arm's current pose and loses its cable once; the arm is tools/handeye_sim.py replay-state (measured pose
    1.4x the predicted sag below the reference). The stop that passed during the outage is not recorded; the others
    carry the board and the sagged pose."""
    rc_mod = pytest.importorskip("crackvision.resilient_camera")
    import yaml
    sim = _sim_tool()
    world = sim.load_world()
    truth = sim.truth_for_seed(world, 5)
    marker = tmp_path / "cam.dropped"
    cam_spec = {"T_gripper_link_camera_color_optical_frame": truth["X"].tolist(), "T_base_link_board": truth["T_bb"].tolist(),
                "color_intrinsics": INTR, "supersample": 1, "seed": 5,
                "drop": {"after_frames": 45, "down_s": 2.5, "marker": str(marker)}}
    stops = stops_of("p01", "p02", "p03")
    t, q = [0.0], [np.array(stops[0]["q_rad"])]
    for k, st in enumerate(stops):                                       # 2.2 s dwell, 1 s linear moves
        if k:
            for u in np.linspace(0.1, 1.0, 10):
                t.append(t[-1] + 0.1)
                q.append(q_prev + (np.array(st["q_rad"]) - q_prev) * u)
        t.append(t[-1] + 2.2)
        q.append(np.array(st["q_rad"]))
        q_prev = np.array(st["q_rad"])
    traj = tmp_path / "mini.json"
    traj.write_text(json.dumps({"points": [{"t_s": round(a, 3), "positions": b.tolist()} for a, b in zip(t, q)]}))
    sf = tmp_path / "arm_state.json"
    layout = yaml.safe_load(Path(board.path).read_text())["page"]
    page = he.render_page(board, layout)
    events: list[dict] = []
    cam = rc_mod.ResilientCamera(lambda: hc.SimBoardCamera(cam_spec, sf, board, layout, page), log=lambda m: None,
                                 backoff_s=(0.3, 0.6), on_event=events.append)
    arm = threading.Thread(target=sim.replay_state, args=(traj, sf), daemon=True,
                           kwargs=dict(lead_s=0.4, approach_s=0.8, sag=world["sag"], settle_tau_s=0.1))
    said: list[str] = []
    with cam:
        assert cam.wait_connected(timeout_s=5.0) and cam.usb_type == "3.2"
        arm.start()
        res = hc.capture_batch(cam, stops, tmp_path / "s", "solve", board, sf, burst=5, keep=2,
                               params=hc.StillParams(hold_s=0.3), timeout_s=40.0, stale_s=3.0, say=said.append)
    arm.join(timeout=20)
    assert [e["event"] for e in events].count("dropout") == 1 and len(cam.dropouts) == 1 == len(res.dropouts)
    assert res.captured and res.missed, (res, said)
    assert sorted(res.captured + res.missed) == ["p01", "p02", "p03"]
    assert any("CAMERA DISCONNECTED" in m for m in said)
    for pid in res.missed:
        assert hc.view_done(tmp_path / "s", "solve", pid) is None
    views = [he.load_view(tmp_path / "s" / "solve" / pid, board) for pid in res.captured]
    for v in views:
        assert v.detection.n >= 20 and v.pose is not None and v.pose.rms_px < 0.5 and v.doc["synthetic"] is True
        planned = np.array(BY_ID[v.pose_id]["q_rad"])
        want = planned.copy()
        want[1:4] -= 1.4 * world["sag"](planned)[1:4]
        assert np.abs(v.q_rad - want).max() < 0.003, "the recorded pose is where the arm rested, not the planned one"
        # the image and the recorded pose belong together: the board lands where the hidden truth says
        T_bb = v.T_base_gripper @ truth["X"] @ v.pose.T_cam_board
        assert he.transform_difference(T_bb, truth["T_bb"])[0] < 0.004


def test_status_lists_what_is_missing(tmp_path, board, capsys):
    root = tmp_path
    (root / "config").mkdir()
    (root / "config" / "project.yaml").write_text((REPO / "config" / "project.yaml").read_text())
    (root / "src" / "crackvision").mkdir(parents=True)
    sdir = he.session_dir(root, "s1")
    frames = [(FakeCam().read(), time.time_ns())]
    for pid in ("p01", "p02"):
        hc.write_view(sdir, "solve", stops_of(pid)[0], frames, [state(BY_ID[pid]["q_rad"]) for _ in range(3)], INFO, board)
    assert hc.main(["--root", str(root), "-q", "status", "--session", "s1", "--ids-only"]) == EXIT_OK
    missing = capsys.readouterr().out.strip().split(",")
    assert "p01" not in missing and "p03" in missing and len(missing) == sum(p["role"] == "solve" for p in POSES["poses"]) - 2
    assert hc.main(["--root", str(root), "-q", "status", "--session", "s1"]) == EXIT_PRECONDITION
    out = capsys.readouterr().out
    assert "2 of 18 poses captured" in out and "p03: MISSING" in out and "too few corners" in out
    assert hc.main(["--root", str(root), "-q", "status", "--session", "s1", "--role", "validation", "--ids-only"]) == EXIT_OK
    assert capsys.readouterr().out.strip().split(",") == [p["id"] for p in POSES["poses"] if p["role"] == "validation"]


def test_the_shell_script_parses_and_only_moves_the_arm_through_run_trajectory():
    script = REPO / "scripts" / "handeye.sh"
    assert subprocess.run(["bash", "-n", str(script)]).returncode == 0
    text = script.read_text()
    code = [ln for ln in text.splitlines() if not ln.lstrip().startswith("#")]
    assert not any("demo_move.py" in ln or "motorbridge" in ln for ln in code)
    runner = [ln for ln in code if "run-trajectory.sh" in ln and "[ -x" not in ln]
    assert len(runner) == 1 and "run-trajectory.sh\" \"$traj\" \"$slow\"" in runner[0], "one place starts the runner"
    assert "--check" not in runner[0], "the runner's --check opens the motor bus: never used here"
    assert "--gains j2=100/4,j3=80/4" in text and "--state-file $STATE" in text
    usage = subprocess.run(["bash", str(script)], capture_output=True, text=True)
    assert usage.returncode == 2 and "capture SESSION" in usage.stdout
