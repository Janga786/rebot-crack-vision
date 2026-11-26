"""crackvision.runner_runs and every tool that finds a runner log by name (2026-11-18 audit P1): the side files
<run>.aux.csv / <run>.tc.csv are never taken for a run, the newest run is the newest UTC stamp, an ambiguous name stops
with the reason, and the file chosen is said."""
from __future__ import annotations

import importlib.util
import os
import subprocess
import sys
import time
from pathlib import Path

import pytest

from crackvision import runner_runs as rr

REPO = Path(__file__).resolve().parents[1]
HEADER = ("t_s,mode,seg," + ",".join(f"j{i}_{k}" for i in range(1, 8) for k in ("ref", "pos", "vel", "torq", "ff"))
          + "\n")


def _main(d: Path, name: str, mtime: float | None = None, sim: bool = False) -> Path:
    """A main log + its summary + both side files (aux written AFTER the main log, as the runner does)."""
    d.mkdir(parents=True, exist_ok=True)
    base = d / (name + ("_SIM" if sim else ""))
    row = "0.0000,path,0," + ",".join("+0.0010" for _ in range(35)) + "\n"
    (base.with_name(base.name + ".csv")).write_text(HEADER + row + row)
    (base.with_name(base.name + ".json")).write_text('{"slow": 2}\n')
    aux_h = "t_s,mode," + ",".join(f"j{i}_{k}" for i in range(1, 8) for k in ("t_mos", "t_rotor", "obs_ff", "dahl_u"))
    (base.with_name(base.name + ".aux.csv")).write_text(aux_h + "\n0.000,settle," + ",".join("30.0,28.0,," for _ in range(7)) + "\n")
    (base.with_name(base.name + ".tc.csv")).write_text("t_s,mode,seg,segment\n")
    if mtime is not None:
        for f in d.glob(base.name + ".*"):
            os.utime(f, (mtime, mtime))
    return base.with_name(base.name + ".csv")


@pytest.fixture()
def runs(tmp_path):
    d = tmp_path / "runs"
    old = _main(d, "traj_box_20261025T215102Z", mtime=time.time())          # older stamp, NEWER file time
    a = _main(d, "traj_box_20261118T150000Z", mtime=time.time() - 300)
    b = _main(d, "traj_box_20261118T151000Z", mtime=time.time() - 200)
    tr = _main(d, "traj_tr18_ff0_first_20261118T100000Z")
    tl = _main(d, "traj_tr18_tilt30_first_20261118T110000Z")
    return d, {"old": old, "a": a, "b": b, "tr": tr, "tl": tl}


def test_side_files_are_never_a_run_and_the_newest_stamp_wins(runs):
    d, f = runs
    assert rr.find_run_csv("traj_box", [d], log=None) == f["b"]                    # not the newer-mtime old run
    assert rr.find_run_csv("traj_tr18_ff0_first", [d], log=None) == f["tr"]        # not its .aux.csv / .tc.csv
    assert rr.find_run_csv("traj_tr18_tilt30_first", [d], log=None) == f["tl"]
    assert rr.find_run_csv(str(f["a"]), [d], log=None) == f["a"]                   # a path is taken as given
    assert rr.is_side_file(f["b"].with_name(f["b"].name[:-4] + ".tc.csv")) and rr.is_main_csv(f["b"])
    assert rr.split_run_name("traj_x_first_20261118T151000Z_SIM.csv") == ("traj_x_first", "20261118T151000Z", True)
    assert rr.side_file(f["b"], "aux").name == "traj_box_20261118T151000Z.aux.csv"


def test_nothing_ambiguous_or_a_side_file_stops_with_the_reason(runs):
    d, f = runs
    with pytest.raises(rr.RunLookupError, match="no runner log"):
        rr.find_run_csv("traj_nope", [d], log=None)
    with pytest.raises(rr.RunLookupError, match="fits 2 different runs.*traj_tr18_ff0_first.*traj_tr18_tilt30_first"):
        rr.find_run_csv("traj_tr18", [d], log=None)
    with pytest.raises(rr.RunLookupError, match="side file"):
        rr.find_run_csv(str(f["b"].with_name(f["b"].name[:-4] + ".aux.csv")), [d], log=None)
    _main(d / "x", "traj_twin_20261118T100000Z")
    _main(d / "y", "traj_twin_20261118T100000Z")
    with pytest.raises(rr.RunLookupError, match="same time"):
        rr.find_run_csv("traj_twin", [d / "x", d / "y"], log=None)
    said = []
    rr.find_run_csv("traj_box", [d], log=said.append)
    assert said and "traj_box_20261118T151000Z.csv" in said[0] and "newest of 3" in said[0]


def test_case_lookup_real_only_and_whole_token(tmp_path):
    d = tmp_path / "runs"
    real = _main(d, "traj_spec05_first_20261115T010457Z")
    _main(d, "traj_spec05_first_20261118T000000Z", sim=True)
    _main(d, "traj_spec05b_first_20261118T000000Z")                          # contains 'spec05' but another case
    assert rr.find_run_csv("spec05", [d], contains=True, real_only=True, log=None) == real


def test_case_whose_name_starts_another_case(tmp_path):
    """2026-11-18 session: cases tr18_tilt30 and tr18_tilt30_laws; the shorter one resolved to "2 different runs"."""
    d = tmp_path / "runs"
    a = _main(d, "traj_tr18_tilt30_first_20261118T215732Z")
    b = _main(d, "traj_tr18_tilt30_laws_first_20261118T220006Z")
    assert rr.find_run_csv("tr18_tilt30", [d], contains=True, real_only=True, log=None) == a
    assert rr.find_run_csv("tr18_tilt30_laws", [d], contains=True, real_only=True, log=None) == b
    _main(d, "traj_tr18_tilt30_20261118T230000Z")          # now two bases are the case's own: ambiguous again
    with pytest.raises(rr.RunLookupError):
        rr.find_run_csv("tr18_tilt30", [d], contains=True, real_only=True, log=None)


def test_load_py_resolves_names_with_side_files_present(runs):
    """tools/control_research/load.py (ab_compare.py's loader): the auditor's crash (`'j1_ref' is not in list` from an
    aux file) and the silent wrong pick of `traj_box` are gone; the chosen file is said."""
    d, f = runs
    sys.path.insert(0, str(REPO / "tools" / "control_research"))
    try:
        ms = importlib.util.spec_from_file_location("load_under_test", REPO / "tools" / "control_research" / "load.py")
        load = importlib.util.module_from_spec(ms)
        ms.loader.exec_module(load)
    finally:
        sys.path.remove(str(REPO / "tools" / "control_research"))
    load.RUNS = str(d)
    assert load.load("traj_tr18_ff0_first")["path"] == str(f["tr"])
    assert load.load("traj_box")["path"] == str(f["b"])
    with pytest.raises(SystemExit, match="fits 2 different runs"):
        load.load("traj_tr18")


def test_ab_compare_as_the_runbook_calls_it_names_the_file(runs, tmp_path):
    """`python3 ab_compare.py traj_box` with REBOT_RUNNER pointing at a runs folder holding aux / tc files: it takes
    the newest main log and says so (kin.py needs the runner's gravity.py: skipped where it is missing)."""
    d, f = runs
    if not (Path.home() / "rebot_setup" / "gravity.py").exists():
        pytest.skip("no runner gravity.py")
    env = os.environ | {"REBOT_RUNNER": str(d.parent), "PYTHONDONTWRITEBYTECODE": "1"}
    r = subprocess.run([sys.executable, str(REPO / "tools" / "control_research" / "ab_compare.py"), "traj_box"],
                       capture_output=True, text=True, env=env, timeout=120, cwd=str(tmp_path))
    assert f"run log for 'traj_box': {f['b']} (newest of 3)" in r.stderr, r.stderr[-800:]
    assert "traj_box_20261118T151000Z.csv" in r.stdout, r.stdout[-800:] + r.stderr[-800:]


def test_arm_run_summary_and_replay_lookups(tmp_path, monkeypatch):
    d = tmp_path / "runs"
    real = _main(d, "traj_spec09_first_20261118T120000Z")
    ms = importlib.util.spec_from_file_location("ars", REPO / "tools" / "arm_run_summary.py")
    ars = importlib.util.module_from_spec(ms)
    ms.loader.exec_module(ars)
    assert ars.newest_for("spec09", d) == real
    assert ars.newest_for("nothing_here", d) is None
    monkeypatch.setenv("REBOT_RUNNER", str(tmp_path))
    sim = _main(tmp_path / "runs_sim", "traj_smoothsim_20261118T081915Z_first_20261118T081924Z", sim=True)
    ms = importlib.util.spec_from_file_location("ttr", REPO / "tools" / "trace_tracker_replay.py")
    ttr = importlib.util.module_from_spec(ms)
    ms.loader.exec_module(ttr)
    assert ttr.find_runner_csv("spec09") == real                                  # runs/
    assert ttr.find_runner_csv("smoothsim_20261118T081915Z") == sim              # runs_sim/ (not its .tc.csv)
    assert ttr.find_runner_csv("smoothsim_20261118T081915Z", ttr.runner_dirs(tmp_path / "runs_sim")) == sim
    assert ttr.find_runner_csv("smoothsim_20261118T081915Z", ttr.runner_dirs(tmp_path)) == sim
    assert ttr.find_runner_csv("none") is None
