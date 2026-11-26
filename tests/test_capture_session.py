"""tests/test_capture_session.py — the dropout-safe capture tool with no hardware: a fake pyrealsense2 whose
cable falls out (tests/fake_rs_dropout.py), replayed recordings, a stub crack model, and two subprocess runs of
scripts/capture_live.py that are stopped with SIGKILL (mid-write) and SIGINT (Ctrl-C)."""

from __future__ import annotations

import hashlib
import json
import os
import signal
import socket
import subprocess
import sys
import threading
import time
import urllib.error
import urllib.request
from pathlib import Path

import numpy as np
import pytest
from PIL import Image

from crackvision import camera_pipeline as cp
from crackvision import capture_session as cs
from crackvision import d405_live as dl
from crackvision import realsense_capture as rc
from crackvision.recording import CaptureFrame, RecordingReader, RecordingWriter, _read_depth_png
from fake_rs_dropout import FlakyRS, make_frame

REPO = Path(__file__).resolve().parents[1]
FAST = ("--no-preview", "--no-arm-state", "--backoff", "0.01,0.02", "--warmup", "2")


def _run(cfg, *args) -> int:
    return cs.main(["--root", str(cfg.root), "-q", *args])


def _run_dir(cfg, session: str, run: int = 1) -> Path:
    return cfg.root / "data" / "captures" / session / f"run_{run:03d}"


def _sidecars(run_dir: Path) -> list[dict]:
    return [json.loads(p.read_text()) for p in sorted((run_dir / "frames").glob("*.json"))]


def _events(run_dir: Path) -> list[dict]:
    return [json.loads(line) for line in (run_dir / "events.jsonl").read_text().splitlines()]


def _recording(root: Path, n: int = 30, w: int = 320, h: int = 240, noise: bool = False, gray: int = 40) -> Path:
    """A crackvision.recording session: uniform dark frames (or noise, slow to encode) 1/30 s apart."""
    intr = {"fx": 300.0, "fy": 300.0, "ppx": w / 2, "ppy": h / 2, "model": "brown_conrady", "coeffs": [0.0] * 5,
            "width": w, "height": h}
    rng = np.random.default_rng(7)
    with RecordingWriter(root, session=root.name, device={"serial": "S", "firmware": "5.17.0.10", "usb_type": "3.2"},
                         color={"width": w, "height": h, "fps": 30, "format": "rgb8"},
                         depth={"width": w, "height": h, "fps": 30, "format": "z16"}, color_intrinsics=intr,
                         depth_scale_m_per_unit=1e-4, extrinsics_depth_to_color=rc._synthetic_extrinsics(),
                         compress_level=1) as wr:
        for i in range(n):
            rgb = (rng.integers(0, 255, (h, w, 3), dtype=np.uint8) if noise else np.full((h, w, 3), gray, np.uint8))
            depth = (rng.integers(1, 60000, (h, w), dtype=np.uint16) if noise else np.full((h, w), 2000 + i, np.uint16))
            wr.write_frame(CaptureFrame(i, rgb, depth, i / 30, "hardware_clock", i / 30, "hardware_clock", i + 1, i + 1,
                                        int(i * 1e9 / 30)))
    return root


@pytest.fixture
def flaky(monkeypatch):
    """Install a FlakyRS as the pyrealsense2 the tool imports; returns the factory."""
    def install(plan=(), **kwargs) -> FlakyRS:
        rs = FlakyRS(plan=plan, frame_period_s=0.002, **kwargs)
        monkeypatch.setattr(dl, "_import_rs", lambda: rs)
        return rs
    return install


def _tree(run_dir: Path) -> dict[str, str]:
    return {p.relative_to(run_dir).as_posix(): hashlib.sha256(p.read_bytes()).hexdigest()
            for p in sorted(run_dir.rglob("*")) if p.is_file()}


# ---- run folders -------------------------------------------------------------------------------------------

def test_runs_are_auto_numbered_and_an_earlier_run_is_never_touched(tmp_path):
    first = cs.next_run_dir(tmp_path, "bench")
    assert first == tmp_path / "bench" / "run_001"
    (first / "keep.txt").write_text("mine")
    second = cs.next_run_dir(tmp_path, "bench")
    assert second.name == "run_002" and (first / "keep.txt").read_text() == "mine" and list(second.iterdir()) == []
    (tmp_path / "bench" / "run_007").mkdir()
    assert cs.next_run_dir(tmp_path, "bench").name == "run_008"                # one past the highest, gaps stay
    assert cs.next_run_dir(tmp_path, "other").name == "run_001"
    assert cs.existing_runs(tmp_path / "bench") == [1, 2, 7, 8]
    for bad in ("../x", "a/b", "", ".hidden", "run_003", "x" * 90, "a b"):
        assert not cs.valid_session_name(bad)
        with pytest.raises(ValueError):
            cs.next_run_dir(tmp_path, bad)
    assert cs.valid_session_name("bench-1_2026.11.05")


# ---- the frame writer --------------------------------------------------------------------------------------

def _job(i: int, w: int = 64, h: int = 48) -> cs.FrameJob:
    return cs.FrameJob(i, make_frame(i, w, h), {"frame_index": i, "arm_state": None})


def test_writer_files_read_back_bit_exact_and_nothing_is_left_in_tmp(tmp_path):
    writer = cs.FrameWriter(tmp_path, workers=3, queue_size=16)
    assert all(writer.submit(_job(i)) for i in range(10))
    writer.close()
    assert writer.written == 10 and writer.failed == 0 and writer.pending == 0
    assert sorted(p.name for p in (tmp_path / "frames").iterdir()) == [f"{i:06d}.json" for i in range(10)]
    assert list((tmp_path / cs.TMP_DIR).iterdir()) == []
    for i in (0, 9):
        frame = make_frame(i)
        side = json.loads((tmp_path / "frames" / f"{i:06d}.json").read_text())
        assert side["files"] == {"color": f"color/{i:06d}_color.png", "depth": f"depth/{i:06d}_depth.png"}
        assert np.array_equal(_read_depth_png(tmp_path / side["files"]["depth"]), frame.depth_u16)
        assert np.array_equal(np.asarray(Image.open(tmp_path / side["files"]["color"])), frame.color_rgb)
    with pytest.raises(RuntimeError):
        writer.submit(_job(11))


def test_writer_never_overwrites_a_saved_frame(tmp_path):
    writer = cs.FrameWriter(tmp_path, workers=1)
    writer.write(_job(3))
    before = _tree(tmp_path)
    with pytest.raises(FileExistsError):
        writer.write(cs.FrameJob(3, make_frame(99), {"frame_index": 3}))
    (tmp_path / "frames" / "000004.json").write_text("{}")                     # even a stray sidecar blocks its number
    with pytest.raises(FileExistsError):
        writer.write(_job(4))
    writer.close()
    assert {k: v for k, v in _tree(tmp_path).items() if "000003" in k} == before
    assert not (tmp_path / "color" / "000004_color.png").exists()


def test_a_write_that_fails_half_way_leaves_no_file_behind(tmp_path, monkeypatch):
    real = cs._write_depth_png
    errors: list[tuple[int, str]] = []

    def half_then_fail(arr, path, level=None):
        if arr[0, 0] == 1002:                                                  # frame 2
            Path(path).write_bytes(b"\x89PNG half a file")
            raise OSError(28, "No space left on device")
        real(arr, path, level)

    monkeypatch.setattr(cs, "_write_depth_png", half_then_fail)
    writer = cs.FrameWriter(tmp_path, workers=2, on_error=lambda job, exc: errors.append((job.index, str(exc))))
    for i in range(5):
        assert writer.submit(_job(i))
    writer.close()
    assert writer.written == 4 and writer.failed == 1
    assert errors == [(2, "[Errno 28] No space left on device")]
    names = sorted(p.name for folder in ("color", "depth", "frames") for p in (tmp_path / folder).iterdir())
    assert not any("000002" in n for n in names) and len(names) == 12          # not even its colour image
    assert list((tmp_path / cs.TMP_DIR).iterdir()) == []


def test_a_full_queue_skips_the_frame_instead_of_blocking(tmp_path, monkeypatch):
    gate = threading.Event()
    real = cs.FrameWriter.write

    def slow(self, job):
        gate.wait(5)
        return real(self, job)

    monkeypatch.setattr(cs.FrameWriter, "write", slow)
    writer = cs.FrameWriter(tmp_path, workers=1, queue_size=2)
    t0 = time.monotonic()
    accepted = [writer.submit(_job(i)) for i in range(8)]
    assert time.monotonic() - t0 < 1.0                                          # submit never waits for the disk
    assert accepted.count(True) in (2, 3) and accepted[-1] is False            # 2 queued (+1 if the worker took one)
    gate.set()
    writer.close()
    assert writer.written == accepted.count(True)


def test_abandon_drops_what_is_queued_and_reports_it(tmp_path, monkeypatch):
    gate = threading.Event()
    real = cs.FrameWriter.write
    monkeypatch.setattr(cs.FrameWriter, "write", lambda self, job: (gate.wait(5), real(self, job))[1])
    writer = cs.FrameWriter(tmp_path, workers=1, queue_size=8)
    for i in range(6):
        writer.submit(_job(i))
    time.sleep(0.05)                                                            # the worker holds frame 0
    dropped = writer.abandon()
    gate.set()
    for t in writer._threads:
        t.join(timeout=5)
    assert dropped == 5 and writer.abandoned == 5 and writer.written == 1
    assert sorted(p.name for p in (tmp_path / "frames").iterdir()) == ["000000.json"]


def test_save_rate_keeps_every_sixth_frame_of_thirty():
    rate = cs.SaveRate(5.0, 30.0)
    times = [i / 30 + (0.004 if i % 2 else -0.004) for i in range(60)]         # 30 fps with +-4 ms of jitter
    kept = [i for i, t in enumerate(times) if rate.due(t)]
    assert kept == list(range(0, 60, 6))
    assert rate.due(times[-1] + 30.0)                                           # after a gap: at once
    assert rate.due(5.0)                                                        # the clock went backwards: restart
    assert not rate.due(5.05) and rate.due(5.2)
    assert all(cs.SaveRate(0, 30).due(t) for t in times[:5])                    # 0 = every frame
    assert all(cs.SaveRate(60, 30).due(t) for t in times[:5])                   # faster than the camera = every frame


def test_event_log_is_append_only(tmp_path):
    log = cs.EventLog(tmp_path / "events.jsonl")
    log.emit("a", n=1)
    log.close()
    log = cs.EventLog(tmp_path / "events.jsonl")
    log.emit("b", n=2)
    log.close()
    log.write({"event": "after close"})                                         # ignored, no exception
    events = [json.loads(line) for line in (tmp_path / "events.jsonl").read_text().splitlines()]
    assert [(e["event"], e["n"]) for e in events] == [("a", 1), ("b", 2)] and events[0]["t_utc"].endswith("Z")


# ---- arm state ---------------------------------------------------------------------------------------------

def _publish_state(path: Path, wall_ns: int, q0: float = 0.25, schema: str = "rebot.arm_state/1") -> None:
    doc = {"schema": schema, "script_version": "test", "wall_time_ns": wall_ns, "simulated": True, "t_s": 1.0,
           "mode": "trajectory", "seg": 1, "segment_kind": "trajectory",
           "joint_names": [f"joint{i}" for i in range(1, 7)], "positions_rad": [q0, -0.1, 0.2, 0.0, 0.3, 0.0],
           "ref_rad": [q0, -0.1, 0.2, 0.0, 0.3, 0.0], "velocity_rad_s": [0.01] * 6, "gripper_rad": 0.0}
    tmp = path.with_name(path.name + ".tmp")
    tmp.write_text(json.dumps(doc))
    os.replace(tmp, path)


def test_arm_state_reader_fresh_stale_absent_and_foreign(tmp_path):
    path = tmp_path / "arm_state.json"
    reader = cs.ArmStateReader(path, max_age_s=0.5)
    assert reader.read() is None and "not there" in reader.describe()
    now = time.time_ns()
    _publish_state(path, now - 20_000_000)
    state = reader.read(now)
    assert state["positions_rad"][0] == 0.25 and state["velocity_rad_s"] == [0.01] * 6
    assert state["segment_kind"] == "trajectory" and state["wall_time_ns"] == now - 20_000_000
    assert state["age_s"] == pytest.approx(0.02)
    assert "live" in reader.describe()
    _publish_state(path, now - 2_000_000_000)                                   # 2 s old: a stale pose is never used
    assert reader.read(now) is None and "stale" in reader.describe()
    _publish_state(path, now, schema="something/else")
    assert reader.read(now) is None
    path.write_text("{ not json")
    assert reader.read(now) is None
    assert cs.ArmStateReader(None).read() is None and "off" in cs.ArmStateReader(None).describe()


def test_the_tool_never_imports_motor_code():
    code = ("import sys, crackvision.capture_session, crackvision.resilient_camera;"
            "print(sorted(m for m in sys.modules if m.split('.')[0] in "
            "('motorbridge', 'arm_guard', 'serial', 'can', 'demo_move', 'pyrealsense2')))")
    out = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True, cwd=REPO, check=True)
    assert out.stdout.strip() == "[]"                                    # and pyrealsense2 only when it captures


# ---- the tool against a camera whose cable falls out -------------------------------------------------------------

def test_capture_survives_two_dropouts_in_one_run_folder(tmp_project, flaky, capsys):
    rs = flaky([{"frames": 15, "absent_s": 0.05, "usb": "2.1"}, {"frames": 12, "absent_s": 0.03, "usb": "3.2"}])
    assert _run(tmp_project, "--session", "t1", "--all-frames", "--frames", "40", *FAST) == 0
    run = _run_dir(tmp_project, "t1")
    sides = _sidecars(run)
    # connection 1: 15 framesets = 2 warm-up + 13 frames; connection 2 (back on USB 2.1): 12 = 2 + 10; then the rest
    assert [s["frame_index"] for s in sides] == list(range(40))                 # the numbering continues
    assert [s["capture_index"] for s in sides] == list(range(40))
    assert [s["connection"] for s in sides] == [1] * 13 + [2] * 10 + [3] * 17
    assert [s["usb_type"] for s in sides] == ["3.2"] * 13 + ["2.1"] * 10 + ["3.2"] * 17
    assert sorted(p.name for p in (run / "color").iterdir()) == [f"{i:06d}_color.png" for i in range(40)]
    assert sorted(p.name for p in (run / "depth").iterdir()) == [f"{i:06d}_depth.png" for i in range(40)]
    assert list((run / cs.TMP_DIR).iterdir()) == []
    s = sides[20]
    assert s["schema"] == cs.FRAME_SCHEMA and s["run_id"] == "t1/run_001" and s["arm_state"] is None
    assert s["color_timestamp_domain"] == "hardware_clock" and 999.0 < s["color_timestamp"] < 1001.0
    assert abs(s["host_wall_time_ns"] - time.time_ns()) < 60e9 and s["host_monotonic_ns"] > 0
    assert s["host_wall_utc"].endswith("Z") and s["extra"]["exposure_us"] == 1500

    events = _events(run)
    kinds = [e["event"] for e in events]
    assert kinds[0] == "run_start" and kinds[-1] == "run_end"
    assert [k for k in kinds if k not in ("connect_failed",)] == [
        "run_start", "connected", "dropout", "reconnected", "usb2_warning", "dropout", "reconnected", "run_end"]
    assert "connect_failed" in kinds                                             # the cable stayed out past a retry
    drops = [e for e in events if e["event"] == "dropout"]
    assert all("Device disconnected" in d["error"] and d["t_utc"].endswith("Z") for d in drops)
    back = [e for e in events if e["event"] == "reconnected"]
    assert [b["usb_type"] for b in back] == ["2.1", "3.2"] and all(b["down_s"] > 0 for b in back)
    assert events[-1]["saved"] == 40 and events[-1]["dropouts"] == 2 and events[-1]["status"] == "finished"

    doc = json.loads((run / "session.json").read_text())
    assert doc["schema"] == cs.RUN_SCHEMA and doc["status"] == "finished" and doc["end_reason"] == "--frames 40 reached"
    assert doc["frame_count"] == 40 and doc["counts"]["saved"] == 40 and doc["counts"]["connections"] == 3
    assert doc["depth_scale_m_per_unit"] == 1e-4 and doc["color_intrinsics"]["fx"] == 430.0
    assert doc["color"] == {"width": 848, "height": 480, "fps": 30, "format": "rgb8"} and doc["aligned_to"] == "color"
    assert doc["requested"]["width"] == 848 and doc["requested"]["warmup_frames"] == 2
    assert doc["device"]["serial"] == "123456789012" and doc["usb"]["type"] == "3.2" and doc["usb"]["usb3"]
    assert [w["usb_type"] for w in doc["usb"]["warnings"]] == ["2.1"] and doc["usb"]["warnings"][0]["connection"] == 2
    assert [c["usb_type"] for c in doc["connections"]] == ["3.2", "2.1", "3.2"]
    assert [c["first_capture_index"] for c in doc["connections"]] == [0, 13, 23]
    assert len(doc["dropouts"]) == 2
    assert all(set(d) == {"t_utc", "error", "reconnected_utc", "down_s"} and d["down_s"] > 0 for d in doc["dropouts"])

    out, err = capsys.readouterr()
    assert "USB 2.1 LINK" in err and err.count("#####") >= 2                     # the banner, on stderr
    assert "camera connected:" in out and out.count("camera RECONNECTED:") == 2 and "USB 2.1 (NOT USB 3)" in out
    assert "2 dropout(s)" in out and "40 saved" in out
    assert rs.unplugs == 2 and all(p.stopped for p in rs.pipelines[:2])


def test_a_second_invocation_makes_the_next_run_and_leaves_the_first_alone(tmp_project, flaky):
    flaky()
    assert _run(tmp_project, "--session", "again", "--all-frames", "--frames", "5", *FAST) == 0
    before = _tree(_run_dir(tmp_project, "again", 1))
    assert _run(tmp_project, "--session", "again", "--all-frames", "--frames", "3", *FAST) == 0
    assert _tree(_run_dir(tmp_project, "again", 1)) == before
    second = _sidecars(_run_dir(tmp_project, "again", 2))
    assert [s["frame_index"] for s in second] == [0, 1, 2] and second[0]["run_id"] == "again/run_002"


def test_camera_absent_at_start_is_waited_for(tmp_project, flaky, capsys):
    rs = flaky()
    rs.plugged, rs.back_at = False, time.monotonic() + 0.15
    assert _run(tmp_project, "--session", "late", "--all-frames", "--frames", "4", *FAST) == 0
    kinds = [e["event"] for e in _events(_run_dir(tmp_project, "late"))]
    assert kinds[1] == "connect_failed" and "connected" in kinds and "dropout" not in kinds
    assert "no camera yet" in capsys.readouterr().out
    assert len(_sidecars(_run_dir(tmp_project, "late"))) == 4


def test_usb2_at_start_gets_the_banner_and_is_recorded(tmp_project, monkeypatch, capsys):
    from fake_rs import FakeDevice
    rs = FlakyRS(devices=[FakeDevice(usb="2.1")], frame_period_s=0.002)
    monkeypatch.setattr(dl, "_import_rs", lambda: rs)
    assert _run(tmp_project, "--session", "usb2", "--all-frames", "--frames", "3", *FAST) == 0
    doc = json.loads((_run_dir(tmp_project, "usb2") / "session.json").read_text())
    assert doc["usb"] == {"type": "2.1", "usb3": False, "warnings": doc["usb"]["warnings"]}
    assert len(doc["usb"]["warnings"]) == 1 and doc["usb"]["warnings"][0]["streaming"] is True
    out, err = capsys.readouterr()
    assert "WARNING: THE D405 IS ON A USB 2.1 LINK" in err and "NOT USB 3" in out


def test_frames_carry_the_arm_state_when_it_is_fresh_and_null_when_not(tmp_project, flaky, tmp_path):
    flaky()
    state = tmp_path / "arm_state.json"
    common = ("--all-frames", "--frames", "6", "--no-preview", "--warmup", "0", "--state-file", str(state))
    _publish_state(state, time.time_ns(), q0=0.5)
    assert _run(tmp_project, "--session", "arm", *common, "--state-max-age", "600") == 0
    sides = _sidecars(_run_dir(tmp_project, "arm"))
    assert all(s["arm_state"]["positions_rad"] == [0.5, -0.1, 0.2, 0.0, 0.3, 0.0] for s in sides)
    arm = sides[0]["arm_state"]
    assert arm["velocity_rad_s"] == [0.01] * 6 and arm["segment_kind"] == "trajectory"
    assert arm["schema"] == "rebot.arm_state/1"
    assert 0 <= arm["age_s"] < 600 and arm["wall_time_ns"] <= sides[0]["host_wall_time_ns"]
    doc = json.loads((_run_dir(tmp_project, "arm") / "session.json").read_text())
    assert doc["counts"]["with_arm_state"] == 6 and doc["arm_state_file"] == str(state)

    _publish_state(state, time.time_ns() - 5_000_000_000)                       # the runner stopped 5 s ago
    assert _run(tmp_project, "--session", "arm", *common) == 0
    assert all(s["arm_state"] is None for s in _sidecars(_run_dir(tmp_project, "arm", 2)))
    assert _run(tmp_project, "--session", "arm", *common, "--no-arm-state") == 0
    assert json.loads((_run_dir(tmp_project, "arm", 3) / "session.json").read_text())["arm_state_file"] is None


# ---- replays: save rate, the run as a recording, simulated dropouts ------------------------------------------

def test_save_fps_keeps_one_frame_in_six_and_the_run_reads_back_as_a_recording(tmp_project, tmp_path):
    rec = _recording(tmp_path / "rec", n=30)
    assert _run(tmp_project, "--session", "rate", "--replay", str(rec), "--replay-fps", "0", "--no-preview",
                "--no-arm-state") == 0                                           # default --save-fps 5
    run = _run_dir(tmp_project, "rate")
    sides = _sidecars(run)
    assert [s["capture_index"] for s in sides] == [0, 6, 12, 18, 24]
    assert [s["frame_index"] for s in sides] == [0, 1, 2, 3, 4]
    doc = json.loads((run / "session.json").read_text())
    assert doc["end_reason"] == "the replay ended" and doc["source"] == "replay" and doc["save"]["save_fps"] == 5.0
    assert doc["counts"]["captured"] == 30 and doc["frame_count"] == 5

    reader = RecordingReader(run)                                               # the repo's own reader
    assert len(reader) == 5 and reader.session_info["depth_scale_m_per_unit"] == 1e-4
    frame = reader.read_frame(2)
    assert frame.depth_u16[0, 0] == 2012 and frame.color_rgb.shape == (240, 320, 3) and frame.frame_index == 2
    assert _run(tmp_project, "--session", "chain", "--replay", str(run), "--replay-fps", "0", "--all-frames",
                "--no-preview", "--no-arm-state") == 0                           # a run replays through the tool itself
    assert len(_sidecars(_run_dir(tmp_project, "chain"))) == 5


def test_replay_with_simulated_dropouts_is_a_dry_run_of_the_reconnect(tmp_project, tmp_path, capsys):
    rec = _recording(tmp_path / "rec", n=12)
    assert _run(tmp_project, "--session", "dry", "--replay", str(rec), "--loop", "--replay-fps", "0", "--all-frames",
                "--replay-drop-every", "5", "--frames", "14", "--no-preview", "--no-arm-state",
                "--backoff", "0.01") == 0
    doc = json.loads((_run_dir(tmp_project, "dry") / "session.json").read_text())
    assert len(doc["dropouts"]) == 2 and doc["counts"]["connections"] == 3 and doc["frame_count"] == 14
    assert "simulated dropout" in doc["dropouts"][0]["error"]
    assert capsys.readouterr().out.count("camera RECONNECTED:") == 2


def test_queue_full_frames_are_skipped_counted_and_reported(tmp_project, tmp_path, monkeypatch, capsys):
    rec = _recording(tmp_path / "rec", n=40, w=64, h=48)
    real = cs._write_depth_png
    monkeypatch.setattr(cs, "_write_depth_png",
                        lambda arr, path, level=None: (time.sleep(0.03), real(arr, path, level))[1])
    assert _run(tmp_project, "--session", "full", "--replay", str(rec), "--replay-fps", "0", "--all-frames",
                "--workers", "1", "--queue", "1", "--no-preview", "--no-arm-state") == 0
    run = _run_dir(tmp_project, "full")
    doc = json.loads((run / "session.json").read_text())
    counts = doc["counts"]
    assert counts["captured"] == 40 and counts["skipped_queue_full"] > 0 and counts["write_errors"] == 0
    assert counts["saved"] + counts["skipped_queue_full"] == 40                  # every frame is saved or counted
    sides = _sidecars(run)
    assert [s["frame_index"] for s in sides] == list(range(counts["saved"]))     # no hole in the saved numbering
    assert f"{counts['skipped_queue_full']} skipped (writer queue full)" in capsys.readouterr().out


def test_write_errors_fail_the_run_but_keep_what_was_written(tmp_project, tmp_path, monkeypatch, capsys):
    rec = _recording(tmp_path / "rec", n=8, w=64, h=48)
    real = cs._write_depth_png

    def full_disk(arr, path, level=None):
        if arr[0, 0] >= 2005:
            raise OSError(28, "No space left on device")
        real(arr, path, level)

    monkeypatch.setattr(cs, "_write_depth_png", full_disk)
    assert _run(tmp_project, "--session", "enospc", "--replay", str(rec), "--replay-fps", "0", "--all-frames",
                "--no-preview", "--no-arm-state") == 1
    run = _run_dir(tmp_project, "enospc")
    assert [s["frame_index"] for s in _sidecars(run)] == [0, 1, 2, 3, 4]
    assert len(list((run / "color").iterdir())) == 5 and list((run / cs.TMP_DIR).iterdir()) == []
    doc = json.loads((run / "session.json").read_text())
    assert doc["counts"]["write_errors"] == 3 and doc["frame_count"] == 5
    assert "3 write error(s)" in capsys.readouterr().out


# ---- CLI edges ---------------------------------------------------------------------------------------------

def test_usage_errors_and_dry_run_write_nothing(tmp_project, tmp_path, flaky, capsys):
    flaky()
    captures = tmp_project.root / "data" / "captures"
    for bad in (["--session", "../evil"], ["--session", "a/b"], ["--frames", "0"], ["--loop"], ["--save-fps", "-1"],
                ["--workers", "0"], ["--replay-drop-every", "3"]):
        assert _run(tmp_project, *bad, "--no-preview") == 2
    assert _run(tmp_project, "--replay", str(tmp_path / "nothing"), "--no-preview") == 3
    assert _run(tmp_project, "--session", "x", "--min-free-gb", "1e9", "--no-preview") == 3    # the disk guard
    assert _run(tmp_project, "--session", "x", "--dry-run") == 0
    assert "would create data/captures/x/run_001" in capsys.readouterr().out
    assert not captures.exists() or not any(captures.iterdir())


def test_pyrealsense2_missing_is_a_precondition_failure(tmp_project, monkeypatch, capsys):
    def no_sdk():
        raise ImportError("No module named 'pyrealsense2'")
    monkeypatch.setattr(dl, "_import_rs", no_sdk)
    assert _run(tmp_project, "--session", "x", "--no-preview") == 3
    assert "pyrealsense2 is not importable" in capsys.readouterr().err


# ---- preview and model -------------------------------------------------------------------------------------

def _free_port() -> int:
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        return s.getsockname()[1]


def _get(url: str) -> dict:
    return json.loads(urllib.request.urlopen(url, timeout=5).read())


def _wait_for(predicate, timeout_s: float = 20.0, what: str = "condition"):
    t_end = time.monotonic() + timeout_s
    while time.monotonic() < t_end:
        try:
            value = predicate()
        except (urllib.error.URLError, ConnectionError, OSError):
            value = None
        if value:
            return value
        time.sleep(0.05)
    raise AssertionError(f"timed out waiting for {what}")


def _stream_frame(base: str, skip: int = 3) -> np.ndarray:
    """The (skip+1)-th JPEG of the MJPEG stream, decoded to RGB."""
    with urllib.request.urlopen(base + "/stream", timeout=10) as resp:
        for i in range(skip + 1):
            length = 0
            while True:
                line = resp.readline()
                if line.lower().startswith(b"content-length:"):
                    length = int(line.split(b":")[1])
                if line == b"\r\n" and length:
                    break
            jpeg = resp.read(length)
    import io
    return np.asarray(Image.open(io.BytesIO(jpeg)).convert("RGB"))


def _stub_model(monkeypatch, delay_s: float = 0.0, fail: Exception | None = None) -> list:
    calls: list[tuple] = []

    class StubPredictor:
        device = "stub"

        def __init__(self, cfg, tta=False):
            if fail is not None:
                raise fail

        def predict_probs(self, rgb):
            calls.append(rgb.shape)
            time.sleep(delay_s)
            prob = np.zeros(rgb.shape[:2], np.float32)
            prob[150:156, 60:260] = 0.97                                        # one thin, confident "crack"
            return prob

    import crackvision.live_predictor as lp
    monkeypatch.setattr(lp, "LivePredictor", StubPredictor)
    return calls


@pytest.fixture
def background(monkeypatch):
    """Run the tool in a thread; `finish()` asks its run to stop (what Ctrl-C does) and returns the exit code."""
    runs: list[cs.CaptureRun] = []

    class Spy(cs.CaptureRun):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            runs.append(self)

    monkeypatch.setattr(cs, "CaptureRun", Spy)
    state: dict = {}

    def start(cfg, *args):
        state["thread"] = threading.Thread(target=lambda: state.update(code=_run(cfg, *args, "--seconds", "120")),
                                           daemon=True)
        state["thread"].start()

        def finish() -> int:
            _wait_for(lambda: runs, what="the run to start")
            runs[-1].request_stop("test done")
            state["thread"].join(timeout=60)
            assert not state["thread"].is_alive()
            return state["code"]
        return finish
    return start


def test_preview_page_status_and_overlay_toggle(tmp_project, tmp_path, monkeypatch, background):
    rec = _recording(tmp_path / "rec", n=10, gray=40)
    calls = _stub_model(monkeypatch)
    port = _free_port()
    base = f"http://127.0.0.1:{port}"
    finish = background(tmp_project, "--session", "view", "--replay", str(rec), "--loop", "--all-frames",
                        "--port", str(port), "--preview-fps", "30", "--no-arm-state")
    try:
        status = _wait_for(lambda: (s := _get(base + "/status"))["model"] == "ready" and s["accepted"] is not None
                           and s, what="the model's first pass")
        assert status["state"] == "live" and status["connected"] and status["usb_type"] == "3.2" and status["usb3"]
        assert status["overlay"] is True and status["dropouts"] == 0 and status["run_id"] == "view/run_001"
        assert status["candidates"] == 1 and status["saved"] >= 0 and status["skipped_queue_full"] == 0
        page = urllib.request.urlopen(base + "/", timeout=5).read().decode()
        assert "/stream" in page and "/toggle" in page and "/status" in page
        on = _stream_frame(base)
        assert on.shape == (240, 320, 3)
        assert on[153, 160, 0] > 110 and on[153, 160, 2] < 60                   # the component, painted (red or yellow)
        assert abs(int(on[200, 160, 0]) - 40) < 12                              # the plain frame elsewhere

        assert _get(base + "/toggle")["overlay"] is False                       # the page's button
        off = _stream_frame(base)
        assert abs(int(off[153, 160, 0]) - 40) < 12                             # no overlay any more
        n_off = len(calls)
        time.sleep(0.4)
        assert len(calls) <= n_off + 1                                          # and the model rests while it is off
        assert _get(base + "/toggle?on=1")["overlay"] is True and _get(base + "/toggle?on=1")["overlay"] is True
        assert _stream_frame(base)[153, 160, 0] > 110
        assert _get(base + "/stats")["run_id"] == "view/run_001"                # camera.py live's endpoint still works
        with pytest.raises(urllib.error.HTTPError):
            urllib.request.urlopen(base + "/snapshot", timeout=5)
        saved = _wait_for(lambda: (s := _get(base + "/status"))["saved"] > 20 and s, what="20 saved frames")
        assert saved["queued"] <= 4 + saved["captured"] - saved["saved"]
    finally:
        code = finish()
    assert code == 0
    assert len(_sidecars(_run_dir(tmp_project, "view"))) > 20                   # it saved all along


def test_no_overlay_starts_off_and_no_model_never_loads_it(tmp_project, tmp_path, monkeypatch, background):
    rec = _recording(tmp_path / "rec", n=6)
    calls = _stub_model(monkeypatch)
    port = _free_port()
    base = f"http://127.0.0.1:{port}"
    finish = background(tmp_project, "--session", "off", "--replay", str(rec), "--loop", "--all-frames",
                        "--port", str(port), "--no-overlay", "--no-arm-state")
    try:
        status = _wait_for(lambda: (s := _get(base + "/status"))["model"] == "ready" and s, what="the model")
        time.sleep(0.3)
        assert status["overlay"] is False and calls == []                        # loaded, idle
        assert _get(base + "/toggle")["overlay"] is True
        _wait_for(lambda: len(calls) > 0, what="a model pass after the toggle")
    finally:
        assert finish() == 0

    port = _free_port()
    finish = background(tmp_project, "--session", "off", "--replay", str(rec), "--loop", "--all-frames",
                        "--port", str(port), "--no-model", "--no-arm-state")
    try:
        status = _wait_for(lambda: (s := _get(f"http://127.0.0.1:{port}/status"))["captured"] > 5 and s,
                           what="the preview")
        calls.clear()
        assert status["model"] == "off" and status["overlay"] is False
        assert _get(f"http://127.0.0.1:{port}/toggle")["model"] == "off"          # the button cannot conjure a model
        time.sleep(0.3)
    finally:
        assert finish() == 0
    assert calls == []


def test_a_model_that_cannot_load_only_costs_the_overlay(tmp_project, tmp_path, monkeypatch, capsys):
    rec = _recording(tmp_path / "rec", n=20)
    _stub_model(monkeypatch, fail=FileNotFoundError("model files missing: ['checkpoint_ep0500.pth']"))
    assert _run(tmp_project, "--session", "nomodel", "--replay", str(rec), "--replay-fps", "0", "--all-frames",
                "--port", str(_free_port()), "--no-arm-state") == 0
    run = _run_dir(tmp_project, "nomodel")
    assert len(_sidecars(run)) == 20
    assert "CRACK MODEL NOT AVAILABLE" in capsys.readouterr().err
    assert any(e["event"] == "model_unavailable" and "model files missing" in e["error"] for e in _events(run))


def test_a_slow_model_does_not_slow_the_capture(tmp_project, tmp_path, monkeypatch):
    rec = _recording(tmp_path / "rec", n=30)
    calls = _stub_model(monkeypatch, delay_s=0.4)
    t0 = time.monotonic()
    assert _run(tmp_project, "--session", "slow", "--replay", str(rec), "--replay-fps", "60", "--all-frames",
                "--port", str(_free_port()), "--no-arm-state") == 0
    elapsed = time.monotonic() - t0
    assert len(_sidecars(_run_dir(tmp_project, "slow"))) == 30                  # every frame, at the camera's pace
    assert elapsed < 0.4 * 30 / 2 and 1 <= len(calls) < 10                       # the model saw only a few of them


def test_a_busy_preview_port_moves_on_and_never_stops_the_capture(tmp_project, tmp_path, capsys):
    rec = _recording(tmp_path / "rec", n=5)
    with socket.socket() as busy:
        busy.bind(("127.0.0.1", 0))
        busy.listen(1)
        port = busy.getsockname()[1]
        assert _run(tmp_project, "--session", "port", "--replay", str(rec), "--replay-fps", "0", "--all-frames",
                    "--port", str(port), "--no-model", "--no-arm-state") == 0
    out = capsys.readouterr().out
    assert f"http://127.0.0.1:{port}/" not in out and "preview    http://127.0.0.1:" in out
    assert len(_sidecars(_run_dir(tmp_project, "port"))) == 5


# ---- the real script, killed and interrupted ---------------------------------------------------------------------

def _spawn(root: Path, rec: Path, session: str, *extra: str) -> subprocess.Popen:
    return subprocess.Popen(
        [sys.executable, str(REPO / "scripts" / "capture_live.py"), "--root", str(root), "--session", session,
         "--replay", str(rec), "--loop", "--replay-fps", "0", "--all-frames", "--no-preview", "--no-arm-state", *extra],
        cwd=REPO, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def _assert_only_complete_files(run: Path) -> int:
    """Every visible file decodes fully and every sidecar's images are there. Returns the number of frames."""
    for png in [*(run / "color").iterdir(), *(run / "depth").iterdir()]:
        with Image.open(png) as img:
            img.load()                                                           # raises on a truncated PNG
            assert img.size == (848, 480), png
    sides = sorted((run / "frames").iterdir())
    for side in sides:
        doc = json.loads(side.read_text())
        assert doc["frame_index"] == int(side.stem) and doc["schema"] == cs.FRAME_SCHEMA
        assert _read_depth_png(run / doc["files"]["depth"]).shape == (480, 848)
        assert np.asarray(Image.open(run / doc["files"]["color"])).shape == (480, 848, 3)
    for line in (run / "events.jsonl").read_text().splitlines():
        json.loads(line)
    json.loads((run / "session.json").read_text())
    return len(sides)


def test_sigkill_mid_write_leaves_only_complete_files(tmp_project, tmp_path):
    """The process is killed while four threads are encoding PNGs: the half-written files are in .tmp/ and
    nothing in color/, depth/ or frames/ is partial. The next invocation starts run_002 and touches nothing."""
    rec = _recording(tmp_path / "rec", n=6, w=848, h=480, noise=True)           # noise: about 100 ms per frame pair
    proc = _spawn(tmp_project.root, rec, "killed")
    run = _run_dir(tmp_project, "killed")
    try:
        _wait_for(lambda: (run / "frames").is_dir() and len(list((run / "frames").iterdir())) >= 8, 60, "8 frames")
        proc.send_signal(signal.SIGKILL)
        proc.wait(timeout=10)
    finally:
        proc.kill()
        proc.stdout.close()
    assert proc.returncode == -signal.SIGKILL
    leftovers = list((run / cs.TMP_DIR).iterdir())
    assert leftovers, "the kill did not land during a write; the test proved nothing"
    saved = _assert_only_complete_files(run)
    assert saved >= 8
    assert json.loads((run / "session.json").read_text())["status"] == "running"   # killed: never got to say more
    reader = RecordingReader(run)
    assert len(reader) == saved and reader.read_frame(saved - 1).depth_u16.shape == (480, 848)

    before = _tree(run)
    assert _run(tmp_project, "--session", "killed", "--replay", str(rec), "--replay-fps", "0", "--all-frames",
                "--frames", "3", "--no-preview", "--no-arm-state") == 0
    assert _tree(run) == before                                                  # the killed run is left as it was
    assert len(_sidecars(_run_dir(tmp_project, "killed", 2))) == 3


def test_ctrl_c_stops_cleanly_and_writes_what_was_queued(tmp_project, tmp_path):
    rec = _recording(tmp_path / "rec", n=6, w=848, h=480, noise=True)
    proc = _spawn(tmp_project.root, rec, "ctrlc")
    run = _run_dir(tmp_project, "ctrlc")
    try:
        _wait_for(lambda: (run / "frames").is_dir() and len(list((run / "frames").iterdir())) >= 5, 60, "5 frames")
        proc.send_signal(signal.SIGINT)
        out, _ = proc.communicate(timeout=60)
    finally:
        proc.kill()
    assert proc.returncode == 0, out
    assert "stopping: Ctrl-C" in out and "finished (Ctrl-C)" in out
    doc = json.loads((run / "session.json").read_text())
    assert doc["status"] == "finished" and doc["end_reason"] == "Ctrl-C"
    saved = _assert_only_complete_files(run)
    counts = doc["counts"]
    assert saved == counts["saved"] == doc["frame_count"]
    assert counts["not_written_at_exit"] == 0 and counts["queued"] == 0
    assert counts["saved"] + counts["skipped_queue_full"] == counts["captured"]  # all-frames: saved or counted
    assert list((run / cs.TMP_DIR).iterdir()) == []
    assert [e["event"] for e in _events(run)][-1] == "run_end"


_HANGING_DRIVER = '''
import sys, time
sys.path.insert(0, {tests!r})
from fake_rs_dropout import FlakyRS
from crackvision import capture_session as cs, d405_live as dl


class Hanging(FlakyRS):
    """After 25 framesets the camera stops answering and wait_for_frames blocks, as librealsense does while it
    searches for a device that was unplugged."""

    def pipeline(self):
        p = super().pipeline()
        inner = p.wait_for_frames

        def wait(timeout_ms=5000):
            if p.n >= 25:
                time.sleep(120)
            return inner(timeout_ms)
        p.wait_for_frames = wait
        return p


rs = Hanging(frame_period_s=0.005)
dl._import_rs = lambda: rs
cs.cli(sys.argv[1:])
'''


def test_ctrl_c_while_the_camera_call_hangs_exits_at_once_with_everything_on_disk(tmp_project, tmp_path):
    """The camera thread is blocked inside the driver (a camera that just died): the stall is announced, Ctrl-C
    is still handled by the main thread, the saved frames are complete and the process does not wait 120 s."""
    driver = tmp_path / "driver.py"
    driver.write_text(_HANGING_DRIVER.format(tests=str(REPO / "tests")))
    log = tmp_path / "out.log"
    with open(log, "w") as fh:
        proc = subprocess.Popen([sys.executable, str(driver), "--root", str(tmp_project.root), "--session", "hang",
                                 "--all-frames", "--no-preview", "--no-arm-state", "--warmup", "2",
                                 "--frame-timeout", "0.5"], cwd=REPO, stdout=fh, stderr=subprocess.STDOUT)
        try:
            _wait_for(lambda: "NO FRAMES" in log.read_text(), 60, "the stall warning")
            t0 = time.monotonic()
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=60)
            elapsed = time.monotonic() - t0
        finally:
            proc.kill()
    out = log.read_text()
    assert proc.returncode == 0, out
    assert elapsed < 15, out                                                     # frame timeout + 3 s of grace
    assert "still waiting inside librealsense" in out and "stopping: Ctrl-C" in out
    run = _run_dir(tmp_project, "hang")
    doc = json.loads((run / "session.json").read_text())
    assert doc["status"] == "finished" and doc["end_reason"] == "Ctrl-C"
    assert doc["frame_count"] == 23 and len(_sidecars(run)) == 23               # 25 framesets - 2 warm-up
    assert list((run / cs.TMP_DIR).iterdir()) == []
