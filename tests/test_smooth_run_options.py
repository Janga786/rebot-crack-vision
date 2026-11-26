"""smooth_run --trace-tilt (2026-11-18, opt-in) and tools/control_research/ab_compare.py --trace.

Default: the trace is planned with exactly the call made before the option existed (no `tilts` argument), so the
trajectory is bit-identical; this is checked against the recorded spec07 trace (planned and played on 2026-11-15)."""
from __future__ import annotations

import csv
import json
import sys
from pathlib import Path

import numpy as np
import pytest

from crackvision import crack_trace as ct
from crackvision import smooth_run as sr

ROOT = Path(__file__).resolve().parents[1]
REQ = ["--case", "x", "--chain-dir", "/nonexistent/c", "--state-file", "/nonexistent/s", "--first", "/nonexistent/f"]


def _args(*extra):
    return sr.build_parser().parse_args(REQ + list(extra))


def test_trace_tilt_is_off_by_default_and_the_call_has_no_tilts():
    a = _args()
    assert a.trace_tilt is None
    kw = sr.trace_plan_kwargs(a, np.zeros(6), 3, None)
    assert "tilts" not in kw
    # the call before 2026-11-18, keyword for keyword
    assert kw == dict(hover_m=0.05, approach_m=0.04, trace_speed=0.02, transit_speed=0.05, max_tilt_deg=30.0,
                      min_length_m=0.01, all_paths=False, max_segments=1, smooth=5, flat=True, speed_fraction=0.6,
                      log=None, component=3, q_start=kw["q_start"], sigma_k=3.0)


def test_trace_tilt_forces_one_tilt_and_refuses_values_outside_0_30(capsys):
    assert sr.trace_plan_kwargs(_args("--trace-tilt", "30"), np.zeros(6), None, None)["tilts"] == [30.0]
    assert sr.trace_plan_kwargs(_args("--trace-tilt", "0"), np.zeros(6), None, None)["tilts"] == [0.0]
    for bad in ("31", "-5", "nan"):
        with pytest.raises(SystemExit):
            _args("--trace-tilt", bad)


def _spec07(monkeypatch):
    ee = ROOT / "config" / "robot" / "end_effector.handeye_20261115.yaml"
    d = ROOT / "data"
    f_doc, f_prev, f_seg = (d / "paths3d" / "spec07_paths3d.json", d / "crack_trace" / "spec07_smooth" / "seg_003.json",
                            d / "crack_trace" / "spec07_smooth" / "seg_004.json")
    if not (ee.exists() and f_doc.exists() and f_prev.exists() and f_seg.exists()):
        pytest.skip("spec07 recorded files not present")
    monkeypatch.setenv("CRACKVISION_END_EFFECTOR", str(ee))
    q_start = np.array(json.loads(f_prev.read_text())["points"][-1]["positions"])
    return json.loads(f_doc.read_text()), q_start, json.loads(f_seg.read_text())["points"]


def test_default_smooth_run_call_reproduces_the_recorded_spec07_trace(monkeypatch):
    """spec07 ran with SMOOTH_ARGS='--hover-m 0.04 --hover-sigma-k 2' (component 0)."""
    doc, q_start, rec = _spec07(monkeypatch)
    a = _args("--hover-m", "0.04", "--hover-sigma-k", "2")
    import logging
    t, q, plan = ct.plan_trace(doc, **sr.trace_plan_kwargs(a, q_start, 0, logging.getLogger("t")))
    np.testing.assert_allclose(q, np.array([p["positions"] for p in rec]), atol=2e-6)
    np.testing.assert_allclose(t, np.array([p["t_s"] for p in rec]), atol=1e-4)
    assert plan["segments"][0]["tilt_deg"] == 0.0


def test_trace_tilt_30_plans_spec07_at_30_deg_leaning_away_from_the_base(monkeypatch):
    doc, q_start, _ = _spec07(monkeypatch)
    import logging
    a = _args("--hover-m", "0.04", "--hover-sigma-k", "2", "--trace-tilt", "30")
    t, q, plan = ct.plan_trace(doc, **sr.trace_plan_kwargs(a, q_start, 0, logging.getLogger("t")))
    s = plan["segments"][0]
    assert s["tilt_deg"] == 30.0 and s["hover_m"] == pytest.approx(0.045)
    assert np.abs(q[0] - q_start).max() < 1e-3                          # still starts at the held scan pose
    assert plan["clearance"]["min_gripper_z_m"] >= ct.TIP_Z_MIN_M        # floor + 15 mm, as every trace


# ---- ab_compare.py --trace ------------------------------------------------------------------------------------------

def _import_ab():
    p = str(ROOT / "tools" / "control_research")
    if p not in sys.path:
        sys.path.insert(0, p)
    dont, sys.dont_write_bytecode = sys.dont_write_bytecode, True      # no .pyc into ~/rebot_setup/__pycache__
    try:
        import ab_compare  # noqa: F401  (kin.py imports the runner's gravity.py from ~/rebot_setup)
    except Exception as exc:  # noqa: BLE001
        pytest.skip(f"ab_compare not importable here: {exc}")
    finally:
        sys.dont_write_bytecode = dont
    return ab_compare


def test_path_blocks_splits_the_chain_at_the_holds():
    ab = _import_ab()
    mode = ["settle", "wait_go", "path", "path", "chain_hold", "path", "chain_hold", "chain_hold", "path", "path",
            "final_hold"]
    assert ab.path_blocks(mode) == [(2, 4), (5, 6), (8, 10)]


def _write_chain_run(tmp_path, ab):
    """A tiny chain run: first file, one crack_task segment, the return; error = 2 mrad on J2 during the trace only."""
    seg_t = np.linspace(0, 4.0, 41)
    pos = np.zeros((41, 6)); pos[:, 0] = np.linspace(0, 0.3, 41)            # J1 sweeps: the gripper moves at a steady speed
    seg = tmp_path / "seg_001.json"
    seg.write_text(json.dumps({"points": [{"t_s": float(t), "positions": p.tolist()} for t, p in zip(seg_t, pos)],
                               "crack_trace": {"segments": [{"length_m": 0.1}]}}))
    import hashlib
    rows, k = [], 0
    def add(mode, q, err=0.0):
        nonlocal k
        r = [f"{k * 0.005:.4f}", mode, 0]
        for j in range(7):
            ref = q[j] if j < 6 else 0.0
            p = ref - (err if j == 1 else 0.0)
            r += [f"{ref:+.4f}", f"{p:+.5f}", "+0.0000", "+0.000", "+0.000"]
        rows.append(r); k += 1
    for _ in range(100):
        add("path", np.zeros(6))
    for _ in range(300):
        add("chain_hold", np.zeros(6))
    tt = np.arange(0, 8.0, 0.005)                                           # slow 2: 8 s played
    for t in tt:
        add("path", np.array([np.interp(t / 2, seg_t, pos[:, i]) for i in range(6)]), err=0.002)
    for _ in range(100):
        add("chain_hold", pos[-1])
    for _ in range(50):
        add("path", pos[-1] * 0.5)
    names = ["j1", "j2", "j3", "j4", "j5", "j6", "j7"]
    f = tmp_path / "traj_test_first_X.csv"
    with open(f, "w", newline="") as fh:
        w = csv.writer(fh)
        w.writerow(["t_s", "mode", "seg"] + [f"{n}_{c}" for n in names for c in ("ref", "pos", "vel", "torq", "ff")])
        w.writerows(rows)
    (tmp_path / "traj_test_first_X.json").write_text(json.dumps(
        {"slow": 2.0, "chain": [{"file": str(seg), "problems": [], "purpose": "crack_task", "duration_s": 8.0,
                                 "sha256": hashlib.sha256(seg.read_bytes()).hexdigest()}]}))
    return f


def test_trace_summary_measures_the_trace_window_only(tmp_path):
    ab = _import_ab()
    f = _write_chain_run(tmp_path, ab)
    o = ab.trace_summary(str(f))
    assert o["joints"]["j2"]["rms"] == pytest.approx(2.0, abs=0.05)        # the trace's own 2 mrad
    assert o["joints"]["j2"]["mean"] == pytest.approx(2.0, abs=0.05)
    assert o["joints"]["j1"]["rms"] < 0.1                                  # only the csv rounding (0.1 mrad ref)
    assert o["capture_holds"]["n"] == 1 and o["capture_holds"]["j2"] < 0.05     # (it ends on the first trace rows)
    assert "differs" not in o["seg"]
    assert 0.0 <= o["window_s"][0] < o["window_s"][1] <= 8.0


# ---- scripts/crack_pipeline.sh smooth: a case name that already holds a run is refused (2026-11-18 audit P8) ---------

def _stub_smooth(tmp_path, case, *, record: str | None, overwrite: bool = False):
    """The launcher with a stub env.sh (marks that smooth_run would have started, then exits without the ready
    file) and a stub runner (marks that the arm would have started)."""
    import os
    import subprocess
    repo, runner = tmp_path / "repo", tmp_path / "runner"
    (repo / "scripts").mkdir(parents=True)
    (repo / "data" / "crack_trace").mkdir(parents=True)
    (runner / "runs").mkdir(parents=True)
    (repo / "scripts" / "crack_pipeline.sh").write_text((ROOT / "scripts" / "crack_pipeline.sh").read_text())
    (repo / "env.sh").write_text(f"#!/usr/bin/env bash\ntouch {tmp_path}/orchestrator_started\nexit 3\n")
    (runner / "run-trajectory.sh").write_text(f"#!/usr/bin/env bash\ntouch {tmp_path}/runner_started\nexit 0\n")
    for f in (repo / "env.sh", runner / "run-trajectory.sh"):
        f.chmod(0o755)
    d = repo / "data" / "crack_trace" / f"{case}_smooth"
    if record:
        (d / Path(record).parent).mkdir(parents=True, exist_ok=True)
        (d / record).write_text("{}\n")
        (d / "stop_00_color.png").write_text("keep me")
    env = {k: v for k, v in os.environ.items() if k not in ("DEMO_EXTRA", "OVERWRITE", "SMOOTH_ARGS")} | {
        "REBOT_RUNNER": str(runner), "CAPTURE_READY_S": "5"} | ({"OVERWRITE": "1"} if overwrite else {})
    r = subprocess.run(["bash", str(repo / "scripts" / "crack_pipeline.sh"), "smooth", case, "2"], capture_output=True,
                       text=True, env=env, timeout=60)
    return r, d


@pytest.mark.parametrize("record", ["smooth_run.json", "trace_frames/session.json"])
def test_smooth_refuses_a_case_name_that_holds_a_run_before_anything_starts(tmp_path, record):
    r, d = _stub_smooth(tmp_path, "tr18_ff0", record=record)
    assert r.returncode == 2, r.stdout + r.stderr
    assert "already holds a run" in r.stderr and "OVERWRITE=1" in r.stderr and "Nothing was started" in r.stderr
    assert not (tmp_path / "orchestrator_started").exists() and not (tmp_path / "runner_started").exists()
    assert (d / record).is_file() and (d / "stop_00_color.png").read_text() == "keep me"


def test_smooth_starts_for_a_new_case_or_with_overwrite(tmp_path):
    r, _ = _stub_smooth(tmp_path / "a", "tr18_new", record=None)
    assert "already holds a run" not in r.stderr and (tmp_path / "a" / "orchestrator_started").exists()
    assert not (tmp_path / "a" / "runner_started").exists()           # the stub never got ready: arm NOT started
    r, _ = _stub_smooth(tmp_path / "b", "tr18_ff0", record="smooth_run.json", overwrite=True)
    assert "already holds a run" not in r.stderr and (tmp_path / "b" / "orchestrator_started").exists()
