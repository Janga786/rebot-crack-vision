"""Offline tests for demo_move.py --chain (2026-11-11): segments appended while the arm holds, refusals, the wait
timeout, a hung check, the guard pre-flight of the way home, a stale chain directory. fakebus + the real guard config
(--guard-sim); a chain run is paced in real time, so each test takes some seconds. No hardware.
  env -u PYTHONPATH ~/miniconda3/envs/rebot/bin/python -m unittest test_chain_mode
"""
from __future__ import annotations

import json
import tempfile
import threading
import time
import unittest
from pathlib import Path

import demo_move as d
from test_guarded_runs import SMOKE, TMP, run_sim

_pts = json.loads(SMOKE.read_text())["points"]
A = list(_pts[len(_pts) // 2]["positions"])          # a raised pose of the smoke_raise trajectory
B = [A[0] + 0.15] + A[1:]


def traj(points: list) -> dict:
    doc = json.loads(SMOKE.read_text())
    doc["points"] = [{"t_s": t, "positions": q} for t, q in points]
    return doc


def write_traj(path: Path, points: list) -> Path:
    tmp = path.with_name("." + path.name + ".tmp")
    tmp.write_text(json.dumps(traj(points)))
    tmp.replace(path)
    return path


class Driver(threading.Thread):
    """Plays the orchestrator: at each hold `done == k` it writes plan[k] (a list of points, or "finish", or None =
    write nothing)."""

    def __init__(self, chain: Path, plan: list):
        super().__init__(daemon=True)
        self.chain, self.plan = chain, plan

    def run(self) -> None:
        t_end = time.monotonic() + 120
        k_done = -1
        while time.monotonic() < t_end:
            try:
                st = json.loads((self.chain / "status.json").read_text())
            except (OSError, ValueError):
                st = {}
            if st.get("state") == "returning":
                return
            if st.get("state") == "holding" and st.get("done", -1) > k_done:
                k_done = st["done"]
                if k_done >= len(self.plan):
                    return
                step = self.plan[k_done]
                if step == "finish":
                    (self.chain / "finish").write_text("test\n")
                elif step is not None:
                    write_traj(self.chain / f"seg_{k_done + 1:03d}.json", step)
            time.sleep(0.05)


def chain_run(plan: list, wait: float = 20.0):
    chain = Path(tempfile.mkdtemp(dir=TMP.name)) / "chain"
    first = Path(tempfile.mkdtemp(dir=TMP.name)) / "first.json"
    write_traj(first, [(0.0, A), (0.5, A)])
    drv = Driver(chain, plan)
    drv.start()
    rc, logs, summary = run_sim("--trajectory", str(first), "--chain", str(chain), "--chain-wait", str(wait))
    drv.join(timeout=1)
    return rc, logs, summary, chain


class ChainMode(unittest.TestCase):
    def test_segment_accepted_then_finish(self):
        rc, logs, summary, chain = chain_run([[(0.0, A), (2.0, B)], "finish"])
        self.assertEqual(summary["outcome"], "completed", logs[-8:])
        self.assertEqual(summary["chain_end"], "finish")
        self.assertTrue((chain / "seg_001.accepted.json").exists())
        info = summary["chain"][0]
        self.assertEqual(info["problems"], [])
        self.assertIn("return_min_keepout_m", info["guard"])
        self.assertTrue(any("seg_001.json accepted" in x for x in logs))

    def test_far_start_refused_hold_goes_on_next_index_plays(self):
        far = [x + 0.3 for x in A]
        rc, logs, summary, chain = chain_run([[(0.0, far), (2.0, far)], [(0.0, A), (2.0, B)], "finish"])
        self.assertEqual(summary["outcome"], "completed", logs[-8:])
        ref = json.loads((chain / "seg_001.refused.json").read_text())
        self.assertTrue(any("from the pose held now" in p for p in ref["problems"]))
        self.assertTrue((chain / "seg_002.accepted.json").exists())

    def test_no_next_segment_returns_to_the_fold(self):
        rc, logs, summary, chain = chain_run([None], wait=5.0)
        self.assertEqual(summary["outcome"], "completed", logs[-8:])
        self.assertIn("no next segment", summary["chain_end"])

    def test_hung_check_is_a_refusal(self):
        real, timeout = d.chain_validate, d.CHAIN_CHECK_TIMEOUT_S

        def slow(*a, **k):
            time.sleep(4.0)
            return real(*a, **k)
        d.chain_validate, d.CHAIN_CHECK_TIMEOUT_S = slow, 1.0
        try:
            rc, logs, summary, chain = chain_run([[(0.0, A), (2.0, B)], "finish"])
        finally:
            d.chain_validate, d.CHAIN_CHECK_TIMEOUT_S = real, timeout
        self.assertEqual(summary["outcome"], "completed", logs[-8:])
        ref = json.loads((chain / "seg_001.refused.json").read_text())
        self.assertIn("did not finish", ref["problems"][0])

    def test_way_home_is_guard_preflighted(self):
        real = d.chain_preflight
        calls = {"n": 0}

        def fake(path, measured, gm):
            pf = real(path, measured, gm)
            if isinstance(path, d.ReturnPath):
                calls["n"] += 1
                if calls["n"] >= 2:          # the startup check of the first segment's return passes; seg_001's fails
                    pf["problems"] = list(pf["problems"]) + ["test: keep-out on the way home"]
            return pf
        d.chain_preflight = fake
        try:
            rc, logs, summary, chain = chain_run([[(0.0, A), (2.0, B)], "finish"])
        finally:
            d.chain_preflight = real
        ref = json.loads((chain / "seg_001.refused.json").read_text())
        self.assertTrue(any("return to the fold" in p for p in ref["problems"]))
        self.assertEqual(summary["outcome"], "completed")

    def test_stale_chain_directory_refused_before_enabling(self):
        chain = Path(tempfile.mkdtemp(dir=TMP.name)) / "chain"
        chain.mkdir()
        write_traj(chain / "seg_001.json", [(0.0, A), (1.0, A)])
        first = Path(tempfile.mkdtemp(dir=TMP.name)) / "first.json"
        write_traj(first, [(0.0, A), (0.5, A)])
        rc, logs, summary = run_sim("--trajectory", str(first), "--chain", str(chain))
        self.assertEqual(summary["outcome"], "refused")
        self.assertIn("not empty", summary["refusal"])

    def test_chain_needs_a_trajectory(self):
        self.assertEqual(d.run(["--simulate", "--chain", "/tmp/x"]), 2)


if __name__ == "__main__":
    unittest.main()
