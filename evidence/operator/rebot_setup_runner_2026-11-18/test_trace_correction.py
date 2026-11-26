"""Offline tests for the 2026-11-18 bounded trace correction (trace_correction.py) and its use in demo_move.py
--trace-correction: the strict config / basis / command checks, the scalar state machine (clamp, rate, hold, decay,
zero), the basis interpolated exactly like the reference, the gravity slope bound, the envelope pre-flight, the
corrected command in a simulated --chain run (with failure injection), and that without the flag the command stream
and the run CSV are byte-identical to the pre-change runner. fakebus + the real guard config (--guard-sim); chain runs
are paced in real time (each takes 10-30 s). No hardware.

  env -u PYTHONPATH ~/miniconda3/envs/rebot/bin/python -m unittest test_trace_correction
"""
from __future__ import annotations

import csv
import io
import contextlib
import json
import math
import os
import random
import tempfile
import threading
import time
import unittest
from pathlib import Path

import demo_move as d
import fakebus
import first_move_j1 as fm
import trace_correction as tc
from test_chain_mode import A, traj
from test_demo_move import REPO_MODEL, model_file
from test_ff_laws import FIRST, SMOKE, Recorder, friction_file, guard_trip_at, load_module, observer_file, stop_at

HERE = Path(__file__).resolve().parent
TMP = tempfile.TemporaryDirectory(prefix="trace_correction_tests_")
PRE_CHANGE = HERE / "backup_pre_trace_correction_2026-11-18" / "demo_move.py"
REPO_CFG = Path.home() / "Projects" / "rebot_crack_vision" / "config" / "robot" / "trace_correction.yaml"
GMODEL = str(REPO_MODEL) if REPO_MODEL.exists() else None
CFG = {"c_mm": [-5.0, 5.0], "h_mm": [0.0, 5.0], "rate_mm_s": 4.0, "hold_after_s": 1.5, "decay_after_s": 3.0,
       "joint_offset_max_mrad": 40.0, "poll_hz": 20.0}
BC = [0.002, 0.001, -0.001, 0.0005, 0.0, 0.0]          # rad / mm at full ramp
BH = [0.0, -0.002, 0.0015, 0.001, 0.0, 0.0]
SEG_T = [0.25 * k for k in range(49)]                   # a 12 s segment, a point every 0.25 s
WINDOW = (1.0, 11.0)


def tmpdir() -> Path:
    return Path(tempfile.mkdtemp(dir=TMP.name))


def cfg_file(**over) -> str:
    p = tmpdir() / "trace_correction.yaml"
    p.write_text("# test\n" + json.dumps({"schema": tc.CONFIG_SCHEMA} | CFG | over, indent=1) + "\n")
    return str(p)


def ramp(t: float, w=WINDOW, r: float = 1.0) -> float:
    if not w[0] < t < w[1]:
        return 0.0
    s = min((t - w[0]) / r, (w[1] - t) / r, 1.0)
    return 0.5 - 0.5 * math.cos(math.pi * s)


def basis_block(times=SEG_T, window=WINDOW, bc=BC, bh=BH, **over) -> dict:
    return {"schema": tc.BASIS_SCHEMA, "units": dict(tc.BASIS_UNITS), "joint_names": list(tc.JOINTS),
            "t_s": list(times), "basis_c": [[ramp(t, window) * x for x in bc] for t in times],
            "basis_h": [[ramp(t, window) * x for x in bh] for t in times], "window_s": list(window),
            "limits": {"c_mm": [-5.0, 5.0], "h_mm": [0.0, 6.0]}} | over


def seg_points() -> list:
    return [(t, [A[0] + 0.01 * t] + A[1:]) for t in SEG_T]


def seg_doc(block=None) -> dict:
    doc = traj(seg_points())
    if block is not None:
        doc["trace_correction"] = block
    return doc


def write_json(path: Path, doc) -> None:
    tmp = path.with_name("." + path.name + ".tmp")
    tmp.write_bytes(doc if isinstance(doc, bytes) else json.dumps(doc).encode())
    os.replace(tmp, path)


def cmd(seq: int, c: float, h: float, segment: str = "seg_001.json", **over) -> dict:
    now = time.time_ns()
    return {"schema": tc.CMD_SCHEMA, "seq": seq, "segment": segment, "c_mm": c, "h_mm": h,
            "t_meas_unix_ns": now - 50_000_000, "t_write_unix_ns": now, "sigma_c_mm": 0.5, "sigma_h_mm": 0.3} | over


class ChainDriver(threading.Thread):
    """The orchestrator + the tracker: writes seg_001.json (a doc) at the first hold, then 'finish' at the next.
    writer: list of (t_rel_s, doc | bytes | callable -> doc) written to trace_correction.json, t_rel counted from the
    moment seg_001.accepted.json appears (the segment starts playing then)."""

    def __init__(self, chain: Path, seg, writer=(), finish: bool = True):
        super().__init__(daemon=True)
        self.chain, self.seg, self.writer, self.finish = chain, seg, list(writer), finish
        self.t_accept = None

    def run(self) -> None:
        t_end = time.monotonic() + 150
        k_done, wrote = -1, False
        while time.monotonic() < t_end:
            try:
                st = json.loads((self.chain / "status.json").read_text())
            except (OSError, ValueError):
                st = {}
            if st.get("state") == "returning":
                return
            if st.get("state") == "holding" and st.get("done", -1) > k_done:
                k_done = st["done"]
                if k_done == 0:
                    write_json(self.chain / "seg_001.json", self.seg)
                elif self.finish:
                    (self.chain / "finish").write_text("test\n")
            if not wrote and (self.chain / "seg_001.accepted.json").exists():
                wrote, self.t_accept = True, time.monotonic()
                for t_rel, doc in self.writer:
                    dt = self.t_accept + t_rel - time.monotonic()
                    if dt > 0:
                        time.sleep(dt)
                    write_json(self.chain / tc.CMD_FILE, doc() if callable(doc) else doc)
            time.sleep(0.02)


def chain_run(seg, *flags, writer=(), setup=None, slow: float = 1.0, wait: float = 20.0):
    """A --chain session on fakebus + the guard: first = a 0.5 s hold at A, seg_001 = seg, then finish."""
    out, chain = tmpdir(), tmpdir() / "chain"
    first = tmpdir() / "first.json"
    write_json(first, traj([(0.0, A), (0.5, A)]))
    drv = ChainDriver(chain, seg, writer)
    drv.start()
    logs: list[str] = []
    bus = fakebus.FakeBus()
    rt = fm.Runtime(clock=bus.clock, sleep=bus.clock.sleep, tty_reader=lambda p: None, out_dir=out, mb=bus.mod,
                    simulated=True, check_host=False, require_confirmation=False, install_signals=False,
                    log=logs.append)
    buses = []

    def _setup(b):
        buses.append(b)
        if setup is not None:
            setup(b, rt)
    state = out / "arm_state.json"
    args = ["--simulate", "--guard-sim", "--operator-go", "go (test)", "--trajectory", str(first), "--slow", str(slow),
            "--chain", str(chain), "--chain-wait", str(wait), "--wait-go", str(out / "GO"), "--sim-auto-go", "1",
            "--state-file", str(state), *flags]
    rc = d.run(args, rt=rt, bus_factory=None, sim_setup=_setup)
    drv.join(timeout=2)
    summary = json.loads(next(out.glob("*_SIM.json")).read_text())
    return rc, logs, summary, chain, (buses[0] if buses else None), state


def read_csv(path) -> list[dict]:
    with open(path, newline="") as fh:
        return list(csv.DictReader(fh))


# ---- pure: config ------------------------------------------------------------------------------------------------
class Config(unittest.TestCase):
    def test_repo_file_loads_with_the_documented_values(self):
        if not REPO_CFG.exists():
            self.skipTest("no repo config")
        cfg, sha = tc.load_config(REPO_CFG)
        self.assertEqual(cfg, {"c_mm": (-5.0, 5.0), "h_mm": (0.0, 5.0), "rate_mm_s": 4.0, "hold_after_s": 1.5,
                               "decay_after_s": 3.0, "joint_offset_max_mrad": 40.0, "poll_hz": 20.0})
        self.assertEqual(len(sha), 64)

    def test_hard_limits_and_bad_files_are_refused(self):
        bad = [dict(c_mm=[-6.5, 5.0]), dict(c_mm=[1.0, 5.0]), dict(c_mm=[-5.0, -1.0]), dict(c_mm=[5.0, -5.0]),
               dict(h_mm=[-1.0, 5.0]), dict(h_mm=[1.0, 5.0]), dict(h_mm=[0.0, 8.5]), dict(rate_mm_s=5.5),
               dict(rate_mm_s=0.0), dict(rate_mm_s=True), dict(hold_after_s=0.1), dict(hold_after_s=6.0),
               dict(decay_after_s=1.0), dict(decay_after_s=11.0), dict(joint_offset_max_mrad=61.0),
               dict(joint_offset_max_mrad=0.0), dict(poll_hz=25.0), dict(poll_hz=0.0), dict(c_mm=[-5.0, float("nan")]),
               dict(extra_key=1), dict(schema="crackvision.trace_correction/2")]
        for over in bad:
            with self.assertRaises(ValueError, msg=over):
                tc.load_config(cfg_file(**over))
        for key in CFG:
            doc = {"schema": tc.CONFIG_SCHEMA} | {k: v for k, v in CFG.items() if k != key}
            p = tmpdir() / "c.yaml"
            p.write_text(json.dumps(doc))
            with self.assertRaises(ValueError, msg=key):
                tc.load_config(p)
        cfg, _ = tc.load_config(cfg_file(c_mm=[-6.0, 6.0], h_mm=[0.0, 8.0], rate_mm_s=5.0, joint_offset_max_mrad=60.0))
        self.assertEqual(cfg["c_mm"], (-6.0, 6.0))                     # exactly at the hard limits: accepted


# ---- pure: basis --------------------------------------------------------------------------------------------------
class BasisChecks(unittest.TestCase):
    def setUp(self):
        self.cfg, _ = tc.load_config(cfg_file())

    def test_good_basis_and_its_corridor(self):
        b = tc.parse_basis(basis_block(), SEG_T, self.cfg)
        self.assertEqual(b.c, (-5.0, 5.0))
        self.assertEqual(b.h, (0.0, 5.0))                              # the tighter of config 5 and basis 6
        self.assertEqual(b.window_s, WINDOW)
        self.assertAlmostEqual(b.bound_rad["j2"], 5 * 0.001 + 5 * 0.002, places=12)
        b2 = tc.parse_basis(basis_block(limits={"c_mm": [-2.0, 3.0], "h_mm": [0.0, 1.0]}), SEG_T, self.cfg)
        self.assertEqual((b2.c, b2.h), ((-2.0, 3.0), (0.0, 1.0)))

    def test_bad_blocks_are_refused(self):
        good = basis_block()
        nan_row = json.loads(json.dumps(good))
        nan_row["basis_c"][20][1] = float("nan")
        blown = json.loads(json.dumps(good))
        blown["basis_c"][20] = [x * 1000 for x in blown["basis_c"][20]]   # a singular pose: 1000x one row
        outside = json.loads(json.dumps(good))
        outside["basis_h"][2][3] = 1e-6                                   # t = 0.5 s, before the window
        edge = json.loads(json.dumps(good))
        edge["basis_c"][4][0] = 1e-6                                      # t = 1.0 s = the window start: must be 0
        cases = {"schema": good | {"schema": "x"}, "units": good | {"units": {"c": "m", "h": "mm", "basis": "rad_per_mm"}},
                 "joint_names": good | {"joint_names": ["j1", "j2"]}, "t_s": good | {"t_s": SEG_T[:-1]},
                 "t_s value": good | {"t_s": [t + (0.01 if k == 7 else 0.0) for k, t in enumerate(SEG_T)]},
                 "rows": good | {"basis_c": good["basis_c"][:-1]}, "row width": good | {"basis_h": [r[:5] for r in good["basis_h"]]},
                 "non-finite": nan_row, "blown-up row": blown, "outside window": outside, "window edge": edge,
                 "window not a point": good | {"window_s": [1.1, 11.0]}, "window order": good | {"window_s": [11.0, 1.0]},
                 "limits without 0": good | {"limits": {"c_mm": [1.0, 5.0], "h_mm": [0.0, 5.0]}},
                 "limits h lower": good | {"limits": {"c_mm": [-5.0, 5.0], "h_mm": [1.0, 5.0]}},
                 "limits missing": {k: v for k, v in good.items() if k != "limits"}, "unknown key": good | {"gain": 1},
                 "not an object": [1, 2]}
        for name, block in cases.items():
            with self.assertRaises(ValueError, msg=name) as cm:
                tc.parse_basis(block, SEG_T, self.cfg)
            if name == "blown-up row":
                self.assertIn("per-joint offset bound", str(cm.exception))

    def test_interpolated_exactly_like_the_reference(self):
        """BasisPath at tau == TrajPath.at for a 'trajectory' whose points are the basis rows: same knots x slow,
        same slopes, same interval search, so the basis is evaluated at the reference's own trajectory time."""
        b = tc.parse_basis(basis_block(), SEG_T, self.cfg)
        for slow in (1.0, 2.0, 1.37):
            bp = tc.BasisPath(b, slow, d.pchip_slopes, d.hermite, "seg")
            for key, rows in (("c", b.bc), ("h", b.bh)):
                pts = [{n: r[k] for k, n in enumerate(tc.JOINTS)} for r in rows]
                start = dict(pts[0]) | {"j7": 0.0}
                p = d.TrajPath(start, SEG_T, pts, slow, ret=False)
                self.assertEqual(p.kinds, ["trajectory"])                  # no approach: starts at its first point
                rng = random.Random(7)
                for tau in [rng.uniform(0, SEG_T[-1] * slow) for _ in range(400)] + [x * slow for x in SEG_T[:-1]]:
                    _, q, v = p.at(tau)
                    bc, bh, dbc, dbh = bp.at(tau)
                    val, der = (bc, dbc) if key == "c" else (bh, dbh)
                    for n in tc.JOINTS:
                        self.assertEqual(val[n], q[n], (slow, tau, n))     # bit for bit
                        self.assertEqual(der[n], v[n], (slow, tau, n))

    def test_between_rows_the_basis_never_exceeds_its_rows(self):
        """The per-joint offset bound is taken at the rows; the monotone cubic never overshoots them."""
        rng = random.Random(3)
        times = [0.0] + sorted(rng.uniform(0.1, 9.9) for _ in range(40)) + [10.0]
        w = (times[3], times[-4])
        rows = [[(rng.uniform(-3, 3) if w[0] < t < w[1] else 0.0) * 1e-3 for _ in range(6)] for t in times]
        block = basis_block(times, w) | {"basis_c": rows, "basis_h": [[0.0] * 6 for _ in times]}
        b = tc.parse_basis(block, times, tc.load_config(cfg_file(joint_offset_max_mrad=60.0))[0])
        bp = tc.BasisPath(b, 1.0, d.pchip_slopes, d.hermite)
        for k in range(len(times) - 1):
            for s in [x / 50 for x in range(51)]:
                tau = times[k] + s * (times[k + 1] - times[k])
                bc = bp.at(tau)[0]
                for j, n in enumerate(tc.JOINTS):
                    lo, hi = sorted((rows[k][j], rows[k + 1][j]))
                    self.assertTrue(lo - 1e-15 <= bc[n] <= hi + 1e-15, (k, s, n))
        self.assertEqual(bp.at(times[2] + 0.01)[0], {n: 0.0 for n in tc.JOINTS})   # before the window: exactly 0
        self.assertEqual(bp.at(times[-2])[0], {n: 0.0 for n in tc.JOINTS})


# ---- pure: command file + state machine ---------------------------------------------------------------------------
class Commands(unittest.TestCase):
    def check(self, doc, last_seq=None, now=None):
        data = doc if isinstance(doc, bytes) else json.dumps(doc).encode()
        return tc.validate_command(data, "seg_004.json", last_seq, now or time.time_ns(), 1.5)

    def test_every_refusal_reason(self):
        good = cmd(5, 1.0, 0.5, "seg_004.json")
        self.assertIsNotNone(self.check(good)[0])
        now = time.time_ns()
        cases = {"parse": b"{not json", "too_large": json.dumps(good | {"pad": "x" * 5000}).encode(),
                 "schema": good | {"schema": "x"}, "segment": good | {"segment": "seg_003.json"},
                 "stale_seq": good, "bad_field": good | {"seq": "5"}, "non_finite": good | {"c_mm": float("nan")},
                 "time_order": good | {"t_meas_unix_ns": good["t_write_unix_ns"] + 1},
                 "stale_write": good | {"t_write_unix_ns": now - 2_000_000_000, "t_meas_unix_ns": now - 2_100_000_000},
                 "future_write": good | {"t_write_unix_ns": now + 2_000_000_000}}
        for why, doc in cases.items():
            c, reason = self.check(doc, last_seq=5 if why == "stale_seq" else None, now=now)
            self.assertIsNone(c, why)
            self.assertEqual(reason, why)
        for bad in (good | {"h_mm": float("inf")}, good | {"c_mm": True}, good | {"sigma_c_mm": -1},
                    good | {"t_write_unix_ns": 1.5}, {k: v for k, v in good.items() if k != "h_mm"}, [good]):
            self.assertIsNone(self.check(bad)[0], bad)
        self.assertEqual(self.check(b"\xff\xfe")[1], "parse")

    def test_huge_integers_and_odd_values_are_refused_never_raised(self):
        """audit 2026-11-18 F4: an int too large for a float raised OverflowError (-> internal abort -> park)."""
        good = cmd(5, 1.0, 0.5, "seg_004.json")
        for k in ("c_mm", "h_mm", "sigma_c_mm", "sigma_h_mm", "t_write_unix_ns", "t_meas_unix_ns"):
            # ints too large for a float (any field); for the times also past int64 nanoseconds
            for v in (10 ** 400, -(10 ** 400), 10 ** 309) + ((2 ** 63, -(2 ** 63)) if k.startswith("t_") else ()):
                doc = good | {k: v}
                if k == "t_write_unix_ns":
                    doc["t_meas_unix_ns"] = 0
                data = json.dumps(doc).encode()
                self.assertLessEqual(len(data), tc.MAX_CMD_BYTES)
                c, why = self.check(data)
                self.assertIsNone(c, (k, v))
                self.assertEqual(why, "bad_field", (k, v))
        rng = random.Random(4)
        odd = [10 ** 400, -(10 ** 400), 1e308, -1e308, 2 ** 63 - 1, 0, -1, "1", None, [], {}, [1.0], True, 1e-320]
        for _ in range(3000):
            doc = dict(good)
            for k in rng.sample(sorted(good), rng.randint(1, 4)):
                doc[k] = rng.choice(odd)
            c, why = self.check(doc)                            # never raises
            self.assertTrue((c is None) != (why is None))
            if c is not None:
                self.assertTrue(all(math.isfinite(c[k]) for k in ("c_mm", "h_mm")))

    def test_the_read_never_raises_into_the_loop(self):
        cfg = tc.load_config(cfg_file())[0]
        bp = tc.BasisPath(tc.parse_basis(basis_block(), SEG_T, cfg), 1.0, d.pchip_slopes, d.hermite, "seg_004.json")
        logs = []
        lc = tc.LoopCorrection(cfg, tmpdir(), lambda: 0.0, logs.append, time.time_ns, time.perf_counter)
        lc._start(bp)

        def boom(*a, **k):
            raise OSError("test: the file system is gone")
        lc.file.poll = boom
        lc._read(1.0)
        self.assertEqual(lc.seg_stats["refused"], {"read_error": 1})
        lc.file.poll = lambda: (b"{}", None)
        real = tc.validate_command
        tc.validate_command = lambda *a, **k: 1 / 0
        try:
            lc._read(2.0)
        finally:
            tc.validate_command = real
        self.assertEqual(lc.seg_stats["refused"], {"read_error": 1, "internal": 1})

    def test_file_is_read_only_when_it_changes_and_never_past_the_size_bound(self):
        f = tmpdir() / tc.CMD_FILE
        cf = tc.CommandFile(f)
        self.assertIsNone(cf.poll())                                   # missing: nothing, no error
        write_json(f, cmd(1, 1.0, 0.0))
        data, why = cf.poll()
        self.assertIsNone(why)
        self.assertEqual(json.loads(data)["seq"], 1)
        self.assertIsNone(cf.poll())                                   # unchanged: not read again
        write_json(f, cmd(2, 1.0, 0.0))
        self.assertEqual(json.loads(cf.poll()[0])["seq"], 2)
        f.write_bytes(b"x" * (tc.MAX_CMD_BYTES + 10))
        self.assertEqual(cf.poll(), (b"", "too_large"))


class StateMachine(unittest.TestCase):
    def make(self, **over):
        return tc.Corrector(CFG | over, (-5.0, 5.0), (0.0, 5.0))

    def run_for(self, corr, t0, seconds, in_window=True, dt=0.005):
        out = []
        t = t0
        while t < t0 + seconds - 1e-9:
            t += dt
            out.append((t, *corr.step(t, in_window), corr.state))
        return out

    def test_huge_target_clamped_and_followed_at_the_rate_limit(self):
        corr = self.make()
        corr.step(0.0, True)
        self.assertTrue(corr.accept({"seq": 1, "c_mm": 1000.0, "h_mm": 3.0, "write_age_s": 0.0}, 0.0))
        rows = self.run_for(corr, 0.0, 1.4)
        cs = [r[1] for r in rows]
        self.assertTrue(all(abs(b - a) <= 4.0 * 0.005 + 1e-12 for a, b in zip([0.0] + cs, cs)))
        self.assertAlmostEqual(cs[int(0.5 / 0.005) - 1], 2.0, places=9)  # 4 mm/s
        self.assertEqual(cs[-1], 5.0)                                    # clamped to the corridor, reached exactly
        self.assertEqual(max(r[2] for r in rows), 3.0)
        self.assertTrue(all(abs(r[3]) <= 4.0 + 1e-9 for r in rows))      # dc/dt within the rate
        self.assertEqual(corr.n_clamped, 1)

    def test_target_jump_is_rate_limited(self):
        corr = self.make()
        corr.step(0.0, True)
        corr.accept({"seq": 1, "c_mm": 4.0, "h_mm": 0.0, "write_age_s": 0.0}, 0.0)
        self.run_for(corr, 0.0, 1.2)
        self.assertEqual(corr.c, 4.0)
        corr.accept({"seq": 2, "c_mm": -4.0, "h_mm": 0.0, "write_age_s": 0.0}, 1.2)
        rows = self.run_for(corr, 1.2, 1.0)
        self.assertAlmostEqual(rows[-1][1], 0.0, places=9)               # 8 mm at 4 mm/s: half way after 1 s
        corr.accept({"seq": 3, "c_mm": -4.0, "h_mm": 0.0, "write_age_s": 0.0}, 2.2)   # fresh again (else: hold)
        rows = self.run_for(corr, 2.2, 1.05)
        self.assertEqual(rows[-1][1], -4.0)

    def test_negative_h_is_never_applied(self):
        corr = self.make()
        corr.step(0.0, True)
        corr.accept({"seq": 1, "c_mm": 0.0, "h_mm": -3.0, "write_age_s": 0.0}, 0.0)
        rows = self.run_for(corr, 0.0, 1.0)
        self.assertTrue(all(r[2] == 0.0 for r in rows))

    def test_writer_dies_hold_then_decay(self):
        corr = self.make()
        corr.step(0.0, True)
        corr.accept({"seq": 1, "c_mm": 3.0, "h_mm": 2.0, "write_age_s": 0.2}, 0.0)
        rows = self.run_for(corr, 0.0, 6.0)
        state_at = {round(t, 3): s for t, *_, s in rows}
        self.assertEqual(state_at[1.0], "fresh")
        self.assertEqual(state_at[1.5], "hold")                         # age 1.7 > 1.5
        self.assertEqual(state_at[2.5], "hold")
        self.assertEqual(state_at[3.0], "decay")                         # age 3.2 > 3.0
        c_hold = [r[1] for r in rows if r[-1] == "hold"]
        self.assertEqual(set(c_hold), {3.0})                             # kept exactly
        self.assertEqual(rows[-1][1:3], (0.0, 0.0))                     # back to 0 at the rate limit
        dec = [r for r in rows if r[-1] == "decay"]
        self.assertAlmostEqual(dec[0][0] + 3.0 / 4.0, next(t for t, c, *_ in dec if c == 0.0), delta=0.006)

    def test_outside_the_window_and_zero(self):
        corr = self.make()
        corr.step(0.0, False)
        corr.accept({"seq": 1, "c_mm": 3.0, "h_mm": 2.0, "write_age_s": 0.0}, 0.0)
        rows = self.run_for(corr, 0.0, 0.5, in_window=False)
        self.assertTrue(all(r[1] == 0.0 and r[2] == 0.0 and r[-1] == "outside_window" for r in rows))
        self.run_for(corr, 0.5, 0.5)
        self.assertGreater(corr.c, 1.5)
        corr.zero("abort signal")
        self.assertEqual((corr.c, corr.h, corr.cmd, corr.state), (0.0, 0.0, None, "zeroed:abort signal"))

    def test_a_stalled_cycle_cannot_jump(self):
        corr = self.make()
        corr.step(0.0, True)
        corr.accept({"seq": 1, "c_mm": 5.0, "h_mm": 0.0, "write_age_s": 0.0}, 0.0)
        c, *_ = corr.step(1.0, True)                                       # 1 s late: at most DT_MAX_S of travel
        self.assertAlmostEqual(c, 4.0 * tc.DT_MAX_S, places=12)


# ---- pure: gravity bound + the steady tap -------------------------------------------------------------------------
class GravityBound(unittest.TestCase):
    def test_bound_covers_every_numeric_slope(self):
        models = [d.gravity.GravityModel()]
        if GMODEL:
            models.append(d.gravity.GravityModel(extra=tuple(d.load_gravity_model(GMODEL)["extra"])))
        rng = random.Random(11)
        for gm in models:
            L = tc.gravity_slope_bound(gm, d.gravity.ARM_JOINTS)
            self.assertTrue(all(L[n, "j1"] == 0.0 for n in tc.JOINTS))    # J1 turns about gravity: checked vertical
            for _ in range(200):
                q = {n: rng.uniform(*d.limits(n)) for n in d.NAMES}
                g0 = gm.hold_torques(q)
                for j in tc.JOINTS:
                    g1 = gm.hold_torques(q | {j: q[j] + 1e-6})
                    for i in tc.JOINTS:
                        self.assertLessEqual(abs(g1[i] - g0[i]) / 1e-6, L[i, j] + 1e-3, (i, j, q))

    @unittest.skipUnless(GMODEL, "no repo gravity model")
    def test_steady_tap_changes_nothing_and_records_the_gravity(self):
        m = d.load_gravity_model(GMODEL)
        saved = dict(d.GRAV_SCALE)
        path = d.ReturnPath({n: 0.0 for n in d.NAMES} | {"j2": -1.2, "j3": -1.0, "j4": 0.8}, {n: 0.0 for n in d.NAMES}, 1.0)
        gm = d.gravity.GravityModel(extra=tuple(m["extra"]))
        try:
            d.GM_PLAIN = d.gravity.GravityModel()
            d.GM_COVERED.update(m["scale"])
            d.GRAV_SCALE.update(m["scale"])
            plain = d.gravity_sag_check(path, gm)                       # model, no laws: worst = gravity (< lim here)
            d.FF_FRICTION_MODEL.update({"j2": {"f0_nm": 0.42, "mu": 0.27, "eta": 0.9, "z0_rad": 0.0015}})
            d.FF_OBSERVER.update({"joints": {"j2": {"bw_hz": 0.3, "clamp_nm": 2.0}}, "freeze_after_s": 1.5, "decay_s": 1.0})
            laws = d.gravity_sag_check(path, gm)
            steady = {}
            tapped = d.gravity_sag_check(path, gm, steady=steady)
        finally:
            d.FF_FRICTION_MODEL.clear()
            d.FF_OBSERVER.clear()
            d.GM_PLAIN = None
            d.GM_COVERED.clear()
            d.GRAV_SCALE.clear()
            d.GRAV_SCALE.update(saved)
        self.assertEqual(tapped, laws)                                  # same problems, same worst (incl. t, delta)
        self.assertGreater(laws[1]["j2"]["nm"], plain[1]["j2"]["nm"] + 1.0)   # the laws' terms are in the total ...
        for n in ("j2", "j3", "j4"):
            self.assertAlmostEqual(steady["max"][n], plain[1][n]["nm"], places=9)   # ... the tap has gravity alone
        self.assertEqual(len(steady["samples"]), int(path.duration / d.GRAV_SAG_DT) + 1)
        self.assertTrue(any(s[4] for s in steady["samples"]))           # some samples with the sag neighbours ...
        self.assertTrue(not all(s[4] for s in steady["samples"]))       # ... some without

    def test_structurally_zero_gravity_joint_is_found_from_the_model(self):
        models = [d.gravity.GravityModel()] + ([d.gravity.GravityModel(extra=tuple(d.load_gravity_model(GMODEL)["extra"]))]
                                               if GMODEL else [])
        rng = random.Random(9)
        for gm in models:
            self.assertEqual(d._structural_zero_gravity(gm), {"j1"})
            for _ in range(300):
                q = {n: rng.uniform(-3.5, 3.5) for n in d.NAMES}
                self.assertEqual(gm.hold_torques(q)["j1"], 0.0)          # exactly (as -0.0)

    def test_tc_gravity_is_the_feed_forward_gravity_term(self):
        rng = random.Random(5)
        saved = dict(d.GRAV_SCALE)
        try:
            for model in ([None] + ([GMODEL] if GMODEL else [])):
                if model:
                    m = d.load_gravity_model(model)
                    gm = d.gravity.GravityModel(extra=tuple(m["extra"]))
                    d.GM_PLAIN = d.gravity.GravityModel()
                    d.GM_COVERED.update({k: v for k, v in m["scale"].items() if k != "j5"})   # j5 left uncovered
                    d.GRAV_SCALE.update(m["scale"])
                else:
                    gm = d.gravity.GravityModel()
                for _ in range(50):
                    q = {n: rng.uniform(*d.limits(n)) for n in d.NAMES}
                    seen = {}
                    if model:
                        d.feed_forward(gm, q, {}, 1.0, laws=lambda qq, gravs: seen.update(gravs) or (lambda n, s, c: c))
                    else:
                        seen = d.feed_forward(gm, q, {}, 1.0)
                    got = d.tc_gravity(gm, q)
                    for n in tc.JOINTS:
                        # covered joints: the runner computes base + (s g - base), here s g: equal to ~1 ulp
                        self.assertAlmostEqual(got[n], seen[n], places=12, msg=(model, n))
        finally:
            d.GM_PLAIN = None
            d.GM_COVERED.clear()
            d.GRAV_SCALE.clear()
            d.GRAV_SCALE.update(saved)


# ---- runner: arguments, default unchanged -------------------------------------------------------------------------
class Arguments(unittest.TestCase):
    def usage(self, *argv):
        bus = fakebus.FakeBus()
        rt = fm.Runtime(clock=bus.clock, sleep=bus.clock.sleep, tty_reader=lambda p: None, out_dir=tmpdir(), mb=bus.mod,
                        simulated=True, check_host=False, require_confirmation=False, install_signals=False,
                        log=lambda m: None)
        err = io.StringIO()
        with contextlib.redirect_stderr(err):
            rc = d.run(["--simulate", "--operator-go", "go", *argv], rt=rt)
        return rc, err.getvalue(), bus.calls

    def test_needs_chain_and_a_good_file_before_the_bus(self):
        rc, err, calls = self.usage("--trajectory", str(SMOKE), "--wait-go", "/tmp/x_go", "--trace-correction", cfg_file())
        self.assertEqual(rc, fm.EXIT_USAGE)
        self.assertIn("needs --chain", err)
        self.assertEqual(calls, [])
        rc, err, calls = self.usage("--trajectory", str(SMOKE), "--wait-go", "/tmp/x_go", "--chain", str(tmpdir() / "c"),
                                    "--trace-correction", cfg_file(rate_mm_s=9.0))
        self.assertEqual(rc, fm.EXIT_USAGE)
        self.assertIn("rate_mm_s", err)
        self.assertEqual(calls, [])
        self.assertEqual(d.TC_CONFIG, {})


@unittest.skipUnless(PRE_CHANGE.exists(), "no pre-change copy of demo_move.py")
class DefaultUnchanged(unittest.TestCase):
    """Without --trace-correction: every enable / MIT command / disable, the run CSV and the aux CSV are byte-identical
    to the runner before 2026-11-18 (backup_pre_trace_correction_2026-11-18/demo_move.py)."""

    @classmethod
    def setUpClass(cls):
        cls.pre = load_module(PRE_CHANGE, "demo_move_pre_trace_correction")

    def compare(self, *argv, setup=None, outcome="completed", upto_mode=None):
        """upto_mode: compare only the commands / CSV rows before the first row of that mode."""
        from test_ff_laws import first_difference, run
        streams, files, cut = [], [], []
        for module in (self.pre, d):
            rc, logs, s, bus = run(*argv, module=module, setup=setup(module) if setup else None)
            self.assertEqual(s["outcome"], outcome, (module.__name__, logs[-8:]))
            streams.append([c for c in bus.calls if c[1] in ("send_mit", "enable", "disable")])
            files.append((Path(s["csv"]).read_bytes(), Path(s["aux_csv"]).read_bytes()))
            self.assertNotIn("trace_correction", s)
            if upto_mode is not None:
                lines = files[-1][0].decode().splitlines()
                k = next(i for i, x in enumerate(lines) if i and x.split(",")[1] == upto_mode)
                cut.append(k - 1)                                  # data rows before it
        if upto_mode is not None:
            self.assertEqual(cut[0], cut[1])
            # enable phase: per motor enable + its hold command (14), then 7 send_mit per command cycle = CSV row
            upto = 2 * len(d.NAMES) + len(d.NAMES) * cut[0]
            self.assertEqual([c[1] for c in streams[0][:upto]].count("enable"), len(d.NAMES))
            streams = [x[:upto] for x in streams]
            files = [(b"\n".join(f[0].splitlines()[:cut[0] + 1]), b"") for f in files]
        self.assertGreater(len(streams[0]), 1000 if upto_mode else 10000)
        self.assertTrue(streams[0] == streams[1], first_difference(streams[0], streams[1]))   # (no slow list diff)
        self.assertTrue(files[0][0] == files[1][0], "run CSV differs")
        self.assertTrue(files[0][1] == files[1][1], "aux CSV differs")

    def test_plain_trajectory_run(self):
        self.compare("--trajectory", str(SMOKE))

    @unittest.skipUnless(GMODEL, "no repo gravity model")
    def test_gravity_model_and_both_laws(self):
        """With the laws on, 2026-11-18.3 (audit fixes) changes the stream by design: the friction state is
        re-anchored at every change of control mode (the first one after the start is settle -> to_zero: the zeroing
        starts at the pose measured before enabling, the settle holds the pose measured at enable, a step of a few
        µrad that is no longer counted as travel: ~3e-8 Nm, which the fake plant's stick-slip then amplifies) and the
        observer has its anti-windup. Through the settle the stream is still the pre-change one."""
        self.compare("--trajectory", str(SMOKE), "--gravity-model", GMODEL, "--friction-model", friction_file(),
                     "--observer", observer_file(), upto_mode="to_zero")

    def test_aborted_run_park(self):
        self.compare("--trajectory", str(FIRST), "--gravity-model", GMODEL or model_file(),
                     setup=lambda m: stop_at(12.0), outcome="aborted_parked")

    def test_guard_fault_hold_then_park(self):
        self.compare("--trajectory", str(FIRST), setup=lambda m: guard_trip_at(9.0, m), outcome="aborted_parked")

    def test_without_the_flag_a_basis_is_never_read(self):
        real = tc.parse_basis

        def boom(*a, **k):
            raise AssertionError("parse_basis called without the flag")
        tc.parse_basis = boom
        try:
            rc, logs, s, chain, bus, state = chain_run(seg_doc(basis_block()))
        finally:
            tc.parse_basis = real
        self.assertEqual(s["outcome"], "completed", logs[-8:])
        self.assertTrue((chain / "seg_001.accepted.json").exists())
        self.assertNotIn("trace_correction", s)
        self.assertNotIn("trace_correction", json.loads(state.read_text()))
        self.assertFalse(list(Path(s["csv"]).parent.glob("*.tc.csv")))


# ---- runner: the envelope pre-flight --------------------------------------------------------------------------------
class Envelope(unittest.TestCase):
    """chain_validate with the flag, the guard's real config, as the check thread runs it (no bus)."""

    def setUp(self):
        from arm_guard import config as agc
        from types import SimpleNamespace
        self.saved = d.GUARD
        d.GUARD = SimpleNamespace(cfg=agc.load())
        d.TC_CONFIG.update(tc.load_config(cfg_file())[0])
        self.gm = d.gravity.GravityModel()
        self.hold = {n: 0.0 for n in d.NAMES} | {f"j{i + 1}": x for i, x in enumerate(A)}
        self.start = {n: 0.0 for n in d.NAMES}

    def tearDown(self):
        d.GUARD = self.saved
        d.TC_CONFIG.clear()

    def validate(self, doc):
        f = tmpdir() / "seg_001.json"
        write_json(f, doc)
        return d.chain_validate(f, self.hold, self.start, self.start, self.gm, 1.0)

    def test_good_basis_accepted_with_its_report(self):
        path, info = self.validate(seg_doc(basis_block()))
        self.assertIsNotNone(path, info["problems"])
        self.assertIsNotNone(path.tc_basis)
        r = info["trace_correction"]
        self.assertEqual(r["sampled"]["corners"], [[-5.0, 0.0], [-5.0, 5.0], [5.0, 0.0], [5.0, 5.0]])
        self.assertEqual(r["sampled"]["n_corner_samples"], 201)            # 10 s window every 0.05 s
        # 4 distinct corners x 201 samples, 2 ticks each (both ends of the velocity range) except at the window's two
        # ends, where the basis is 0, the range is one value and one tick is sent (2026-11-18.2)
        self.assertEqual(r["guard"]["n_ticks"], 4 * (2 * 199 + 2))
        self.assertGreater(r["guard"]["min_keepout_m"], 0)
        self.assertAlmostEqual(r["offset_bound_mrad"]["j2"], 15.0, places=6)

    def test_without_basis_nothing_extra(self):
        path, info = self.validate(seg_doc())
        self.assertIsNotNone(path, info["problems"])
        self.assertIsNone(getattr(path, "tc_basis", None))
        self.assertNotIn("trace_correction", info)

    def test_blown_up_row_refused(self):
        block = basis_block()
        block["basis_c"][20] = [x * 1000 for x in block["basis_c"][20]]
        path, info = self.validate(seg_doc(block))
        self.assertIsNone(path)
        self.assertTrue(any("per-joint offset bound" in p for p in info["problems"]), info["problems"])

    def j5_case(self, margin_rad: float, bc5: float, bh5: float, limits: dict, side: str = "hi"):
        """J5 planned margin_rad inside its upper (or lower) limit, a basis moving only J5: (path, info)."""
        lo, hi = d.limits("j5")
        j5 = hi - margin_rad if side == "hi" else lo + margin_rad
        doc = traj([(t, A[:4] + [j5, A[5]]) for t in SEG_T])
        doc["trace_correction"] = basis_block(bc=[0.0, 0.0, 0.0, 0.0, bc5, 0.0], bh=[0.0, 0.0, 0.0, 0.0, bh5, 0.0],
                                              limits=limits)
        self.hold = self.hold | {"j5": j5}
        try:
            return self.validate(doc)
        finally:
            self.hold = self.hold | {"j5": A[4]}

    def test_only_distinct_corners_are_checked(self):
        cfg = tc.load_config(cfg_file())[0]
        cases = {((-5.0, 5.0), (0.0, 0.0)): [(-5.0, 0.0), (5.0, 0.0)],
                 ((-5.0, 5.0), (0.0, 5.0)): [(-5.0, 0.0), (-5.0, 5.0), (5.0, 0.0), (5.0, 5.0)],
                 ((0.0, 0.0), (0.0, 0.0)): [],
                 ((0.0, 0.0), (0.0, 5.0)): [(0.0, 0.0), (0.0, 5.0)],      # (0, 0) kept: h can move through it
                 ((0.0, 5.0), (0.0, 0.0)): [(0.0, 0.0), (5.0, 0.0)]}
        for (c, h), want in cases.items():
            b = tc.parse_basis(basis_block(limits={"c_mm": list(c), "h_mm": list(h)}), SEG_T, cfg)
            self.assertEqual(b.corners(), want, (c, h))
            self.assertEqual((b.c_moves, b.h_moves), (c[0] != c[1], h[0] != h[1]))
        # the report says what was checked
        path, info = self.validate(seg_doc(basis_block(limits={"c_mm": [-5.0, 5.0], "h_mm": [0.0, 0.0]})))
        self.assertIsNotNone(path, info["problems"])
        r = info["trace_correction"]
        self.assertEqual(r["sampled"]["corners"], [[-5.0, 0.0], [5.0, 0.0]])
        self.assertEqual(r["guard"]["n_ticks"], 2 * (2 * 199 + 2))
        path, info = self.validate(seg_doc(basis_block(limits={"c_mm": [0.0, 0.0], "h_mm": [0.0, 0.0]})))
        self.assertIsNotNone(path, info["problems"])
        self.assertEqual(info["trace_correction"]["sampled"]["corners"], [])
        self.assertIsNone(info["trace_correction"]["guard"])

    def test_a_violation_at_any_distinct_corner_is_caught(self):
        """J5 10 mrad inside a limit; offsets of 20 mrad at exactly one corner each time: refused every time."""
        cross = {"c_mm": [-5.0, 5.0], "h_mm": [0.0, 0.0]}
        full = {"c_mm": [-5.0, 5.0], "h_mm": [0.0, 5.0]}
        for limits, bc5, bh5, side, corner in ((cross, 0.004, 0.0, "hi", "c +5"), (cross, 0.004, 0.0, "lo", "c -5"),
                                               (full, 0.002, 0.002, "hi", "(+5, +5) only"),
                                               (full, -0.002, 0.002, "hi", "(-5, +5) only"),
                                               (full, 0.002, -0.002, "lo", "(-5, +5) only, low side"),
                                               (full, 0.0, -0.004, "lo", "h +5 only")):
            path, info = self.j5_case(0.015 if limits is full and bc5 and bh5 else 0.01, bc5, bh5, limits, side)
            self.assertIsNone(path, (corner, info.get("trace_correction")))
            self.assertTrue(any("j5" in p and "leaves" in p for p in info["problems"]), (corner, info["problems"]))
        # the same basis with a corridor of (0, 0) only: the correction can never act, so nothing is refused
        path, info = self.j5_case(0.01, 0.004, 0.0, {"c_mm": [0.0, 0.0], "h_mm": [0.0, 0.0]})
        self.assertIsNotNone(path, info["problems"])
        corr = tc.Corrector(CFG, (0.0, 0.0), (0.0, 0.0))
        corr.step(0.0, True)
        corr.accept({"seq": 1, "c_mm": 5.0, "h_mm": 5.0, "write_age_s": 0.0}, 0.0)
        for k in range(200):
            self.assertEqual(corr.step(0.005 * (k + 1), True), (0.0, 0.0, 0.0, 0.0))

    def test_a_corner_past_a_joint_limit_refuses(self):
        """J5 planned 10 mrad inside its limit, a basis that moves it 20 mrad at c = +-5 mm: the nominal segment
        passes, a corner leaves the limit -> refused. The same basis with J5 well inside: accepted."""
        block = basis_block(bc=[0.0, 0.0, 0.0, 0.0, 0.004, 0.0], bh=[0.0] * 6)
        hold5 = d.limits("j5")[1] - 0.01
        doc = traj([(t, A[:4] + [hold5, A[5]]) for t in SEG_T])
        self.hold = self.hold | {"j5": hold5}
        path, info = self.validate(doc)
        self.assertIsNotNone(path, info["problems"])                       # nominal: fine
        doc["trace_correction"] = block
        path, info = self.validate(doc)
        self.assertIsNone(path)
        self.assertTrue(any("j5" in p and "leaves" in p for p in info["problems"]), info["problems"])
        self.hold = self.hold | {"j5": A[4]}
        path, info = self.validate(seg_doc(block))
        self.assertIsNotNone(path, info["problems"])

    def test_gravity_margin_of_the_corrected_reference(self):
        """A J1-J3 cap between the nominal worst gravity (reference + full sag grid, brute force) and the corrected
        worst (corners + sag grid): the nominal check passes, the correction is refused on gravity."""
        path, info = self.validate(seg_doc(basis_block()))
        self.assertIsNotNone(path, info["problems"])
        bp = path.tc_basis
        deltas = [(a, b, c) for a in (-0.05, 0, 0.05) for b in (-0.05, 0, 0.05) for c in (-0.05, 0, 0.05)]
        nom = cor = 0.0
        k = 0
        while k * d.GRAV_SAG_DT <= path.duration:
            t = k * d.GRAV_SAG_DT
            k += 1
            _, q, _ = path.at(t)
            bc, bh, _, _ = bp.at(t)
            for c, h in [(0.0, 0.0)] + bp.basis.corners():
                qc = dict(q) | {n: q[n] + c * bc[n] + h * bh[n] for n in tc.JOINTS}
                for dd in deltas:
                    g = d.tc_gravity(self.gm, dict(qc) | {n: qc[n] + x for n, x in zip(("j2", "j3", "j4"), dd)})
                    m = max(abs(g[n]) for n in ("j1", "j2", "j3"))
                    if (c, h) == (0.0, 0.0):
                        nom = max(nom, m)
                    cor = max(cor, m)
        self.assertGreater(cor, nom + 0.02)
        saved = dict(fm.FF_CAP_BY_MODEL)
        try:
            fm.FF_CAP_BY_MODEL["4340P"] = (nom + cor) / 2          # (the way home crosses more: checked separately)
            nominal, _ = d.gravity_sag_check(path, self.gm)
            problems, rep = d.tc_envelope(path, bp, self.start, self.gm, None)
            fm.FF_CAP_BY_MODEL["4340P"] = cor + 0.01
            problems_ok, _ = d.tc_envelope(path, bp, self.start, self.gm, None)
        finally:
            fm.FF_CAP_BY_MODEL.clear()
            fm.FF_CAP_BY_MODEL.update(saved)
        self.assertEqual(nominal, [])                                     # today's check of the segment passes
        self.assertTrue(any(p.startswith("gravity margin") and "corner" in p for p in problems), problems)
        self.assertGreater(rep["gravity"]["samples"]["c_corners"], 0)
        self.assertEqual([p for p in problems_ok if p.startswith("gravity")], [])   # just above the true worst: passes


# ---- runner: simulated chain runs ----------------------------------------------------------------------------------
class ChainRuns(unittest.TestCase):
    def check_composition(self, s, rows_tc):
        """Every command sent = the plan + c x Bc + h x Bh (from the main CSV, the side file and the basis)."""
        main = {r["t_s"]: r for r in read_csv(s["csv"])}
        b = tc.parse_basis(basis_block(), SEG_T, tc.load_config(cfg_file())[0])
        bp = tc.BasisPath(b, 1.0, d.pchip_slopes, d.hermite)
        n = 0
        for r in rows_tc:
            if r["mode"] != "path":
                continue
            m = main[r["t_s"]]
            for j in tc.JOINTS:
                plan, off = float(r[f"{j}_plan"]), float(r[f"{j}_off"])
                self.assertAlmostEqual(float(m[f"{j}_ref"]), plan + off, delta=0.6e-4)    # CSV ref: 4 decimals
            if r["t_traj_s"]:
                bc, bh, _, _ = bp.at(float(r["t_traj_s"]))
                c, h = float(r["c_mm"]), float(r["h_mm"])
                for j in tc.JOINTS:
                    self.assertAlmostEqual(float(r[f"{j}_off"]), c * bc[j] + h * bh[j], delta=2e-7)
            n += 1
        return n

    def test_follow_rate_limit_composition_state_and_logs(self):
        seq = iter(range(1, 1000))
        writer = [(0.2 * k, lambda: cmd(next(seq), 4.0, 2.0)) for k in range(45)]       # 9 s at 5 Hz
        rc, logs, s, chain, bus, state = chain_run(seg_doc(basis_block()), "--trace-correction", cfg_file(),
                                                   writer=writer)
        self.assertEqual(s["outcome"], "completed", logs[-10:])
        t = s["trace_correction"]
        self.assertEqual(t["config"]["rate_mm_s"], 4.0)
        seg = t["segments"][0]
        self.assertEqual(seg["segment"], "seg_001.json")
        self.assertGreater(seg["accepted"], 30)
        self.assertEqual(seg["refused"], {})
        rows = read_csv(t["tc_csv"])
        path_rows = [r for r in rows if r["mode"] == "path"]
        cs = [float(r["c_mm"]) for r in path_rows]
        hs = [float(r["h_mm"]) for r in path_rows]
        self.assertEqual(max(cs), 4.0)
        self.assertEqual(max(hs), 2.0)
        ts = [float(r["t_s"]) for r in path_rows]
        for k in range(1, len(cs)):
            dt = min(ts[k] - ts[k - 1], tc.DT_MAX_S)
            self.assertLessEqual(abs(cs[k] - cs[k - 1]), 4.0 * dt + 1e-9, ts[k])
        # outside the window: nothing applied, before and after
        for r in path_rows:
            tt = float(r["t_traj_s"]) if r["t_traj_s"] else None
            if tt is not None and not WINDOW[0] <= tt <= WINDOW[1]:
                self.assertEqual(r["state"], "outside_window")
                self.assertTrue(all(float(r[f"{j}_off"]) == 0.0 for j in tc.JOINTS) or tt > WINDOW[1], r)
        # it ramps up at 4 mm/s once the window opens: 0 -> 4 mm takes 1 s
        k0 = next(k for k, r in enumerate(path_rows) if r["state"] == "fresh")
        k4 = next(k for k in range(k0, len(cs)) if cs[k] == 4.0)
        self.assertAlmostEqual(ts[k4] - ts[k0 - 1], 1.0, delta=0.02)
        self.assertGreater(self.check_composition(s, rows), 2000)
        self.assertGreater(max(abs(float(r["j1_off"])) for r in path_rows), 0.007)   # 4 mm x 2 mrad/mm
        # the main CSV keeps its format; the side files carry the correction
        with open(s["csv"]) as fh:
            self.assertEqual(fh.readline().strip().split(",")[:4], ["t_s", "mode", "seg", "j1_ref"])
        aux = read_csv(s["aux_csv"])
        self.assertEqual(list(aux[0])[-7:], tc.AUX_HEAD)
        self.assertTrue(any(r["tc_state"] == "fresh" for r in aux))
        last = json.loads(state.read_text())
        self.assertIn("trace_correction", last)
        self.assertEqual(sorted(last["trace_correction"]), sorted(
            ["active", "segment", "t_traj_s", "in_window", "state", "c_mm", "h_mm", "c_target_mm", "h_target_mm",
             "seq", "age_s", "offset_rad", "ref_plan_rad"]))
        self.assertFalse(s["guard"]["latched_at_end"])
        self.assertFalse([e for e in s["guard"]["events"] if e.get("kind") == "fault"])
        self.assertLess(t["poll"]["max_ms"], 20.0)

    def test_failures_injected(self):
        """malformed, wrong segment, stale seq, non-finite, huge (clamped), negative h (0), a jump (rate-limited),
        then the writer dies: hold, then back to 0 at the rate limit inside the window."""
        nan = json.dumps(cmd(3, 1.0, 1.0)).replace('"c_mm": 1.0', '"c_mm": NaN').encode()
        writer = [(1.5, lambda: cmd(1, 2.0, 1.0)), (1.8, b"{not json"), (2.0, lambda: cmd(2, 1.0, 1.0, "seg_999.json")),
                  (2.2, lambda: cmd(1, -3.0, 1.0)), (2.4, nan), (2.6, lambda: cmd(4, 1000.0, 1.0))]
        # the jump +5 -> -5 (2.5 s at 4 mm/s), kept fresh until it is done; then the writer dies (last write 6.4 s)
        writer += [(3.6 + 0.2 * k, lambda k=k: cmd(5 + k, -5.0, -3.0)) for k in range(15)]
        # (a writer that dies mid-ramp freezes the value where the hold starts: StateMachine covers that)
        rc, logs, s, chain, bus, state = chain_run(seg_doc(basis_block()), "--trace-correction", cfg_file(),
                                                   writer=writer)
        self.assertEqual(s["outcome"], "completed", logs[-10:])
        seg = s["trace_correction"]["segments"][0]
        self.assertEqual(seg["accepted"], 17)
        for why in ("parse", "segment", "stale_seq", "non_finite"):
            self.assertEqual(seg["refused"].get(why), 1, seg["refused"])
        self.assertEqual(seg["clamped"], 16)                               # c 1000, then every h -3
        rows = [r for r in read_csv(s["trace_correction"]["tc_csv"]) if r["mode"] == "path"]
        cs = [float(r["c_mm"]) for r in rows]
        hs = [float(r["h_mm"]) for r in rows]
        self.assertEqual(max(cs), 5.0)                                     # the huge target, clamped
        self.assertEqual(min(cs), -5.0)
        self.assertTrue(all(h >= 0.0 for h in hs))                         # never below the plan
        self.assertTrue(all(float(r["h_target_mm"]) >= 0.0 for r in rows))
        ts = [float(r["t_s"]) for r in rows]
        k5 = cs.index(5.0)
        km5 = cs.index(-5.0)
        self.assertGreaterEqual(ts[km5] - ts[k5], 10.0 / 4.0 - 0.01)       # +5 -> -5 at 4 mm/s
        states = [r["state"] for r in rows]
        i_hold = states.index("hold")
        i_dec = states.index("decay")
        self.assertLess(km5, i_dec)
        self.assertTrue(i_hold < i_dec)
        self.assertEqual(cs[i_dec - 1], cs[i_hold])                        # kept while holding
        self.assertTrue(any(c == 0.0 and r["state"] == "decay" for c, r in zip(cs, rows)))   # back to 0
        self.assertAlmostEqual(ts[i_dec] - ts[i_hold], 1.5, delta=0.1)     # hold from 1.5 s to 3 s of age
        self.check_composition(s, rows)

    def test_stop_while_correcting_goes_to_zero_and_parks(self):
        seq = iter(range(1, 1000))
        writer = [(0.2 * k, lambda: cmd(next(seq), 4.0, 2.0)) for k in range(60)]
        real = tc.LoopCorrection.command
        box = {}

        def spy(self_, *a, **k):          # the operator types stop once c has reached 3 mm
            out = real(self_, *a, **k)
            if self_.corr is not None and self_.corr.c >= 3.0 and "done" not in box:
                box["done"] = True
                box["rt"].stop_flag["why"] = "test: operator stop"
            return out
        tc.LoopCorrection.command = spy
        try:
            rc, logs, s, chain, bus, state = chain_run(seg_doc(basis_block()), "--trace-correction", cfg_file(),
                                                       writer=writer, setup=lambda b, rt: box.update(rt=rt))
        finally:
            tc.LoopCorrection.command = real
        self.assertIn("done", box)
        self.assertEqual(s["outcome"], "aborted_parked", logs[-10:])
        self.assertEqual(s["trigger"]["id"], "signal")
        self.assertEqual(s["trace_correction"]["zero_events"], ["abort signal"])
        self.assertEqual(s["trace_correction"]["segments"][0]["ended"], "zeroed: abort signal")
        main = read_csv(s["csv"])
        k = next(i for i, r in enumerate(main) if r["mode"] == "park")
        last, first_park = main[k - 1], main[k]
        # the park starts at the measured pose (the corrected one), not at the plan: no step back by the offset
        for j in tc.JOINTS:
            self.assertAlmostEqual(float(first_park[f"{j}_ref"]), float(last[f"{j}_pos"]), delta=2e-3)
        doc = json.loads(state.read_text())["trace_correction"]
        self.assertEqual((doc["state"], doc["c_mm"], doc["h_mm"], doc["active"]), ("zeroed:abort signal", 0.0, 0.0, False))
        tcrows = read_csv(s["trace_correction"]["tc_csv"])
        self.assertEqual(tcrows[-1]["state"], "zeroed:abort signal")

    @unittest.skipUnless(GMODEL, "no repo gravity model")
    def test_friction_model_follows_the_uncorrected_plan(self):
        """audit 2026-11-18 F5: tracker jitter (c = 2 +- 0.3 mm at 5 Hz) on a joint whose plan is still flipped the
        friction term at the tracker's rate; the friction model now follows the plan, the observer the command."""
        rng = random.Random(5)
        seq = iter(range(1, 1000))
        writer = [(0.2 * k, lambda: cmd(next(seq), 2.0 + rng.gauss(0.0, 0.3), 0.0)) for k in range(45)]
        with Recorder() as rec:
            rc, logs, s, chain, bus, state = chain_run(seg_doc(basis_block()), "--trace-correction", cfg_file(),
                                                       "--gravity-model", GMODEL, "--friction-model", friction_file(),
                                                       "--observer", observer_file(), writer=writer)
        self.assertEqual(s["outcome"], "completed", logs[-10:])
        dahl, obs = rec.of("DahlFriction.update"), rec.of("SlowObserver.update")
        self.assertEqual(len(dahl), len(obs))                       # one of each per cycle, in step
        # the cycles in which the command sent (the observer's reference) differs from the friction model's: the
        # correction is applied there (before the fix the two were always the same: no such cycle)
        corrected = [k for k in range(len(obs)) if obs[k][3][0]["j3"] != dahl[k][3][0]["j3"]]
        self.assertGreater(len(corrected), 1000)
        self.assertGreater(max(abs(obs[k][3][0]["j3"] - A[2]) for k in corrected), 1.5e-3)   # ~2 mm x 1 mrad/mm
        for k in corrected:
            self.assertAlmostEqual(dahl[k][3][0]["j3"], A[2], delta=1e-12)   # the plan (still), not the command
        ff = [dahl[k][5]["j3"] for k in corrected]
        flips = sum(1 for a, b in zip(ff, ff[1:]) if (a > 0) != (b > 0))
        self.assertEqual(flips, 0)
        self.assertLess(max(ff) - min(ff), 0.05)                    # only the load dependence (J3: mu = 0) -> ~0

    def test_a_correction_failure_zeroes_it_and_parks(self):
        seq = iter(range(1, 1000))
        writer = [(0.2 * k, lambda: cmd(next(seq), 4.0, 2.0)) for k in range(60)]
        real = tc.LoopCorrection.command

        def bad(self_, *a, **k):
            if self_.corr is not None and self_.corr.c >= 2.0:
                raise KeyError("test: injected correction bug")
            return real(self_, *a, **k)
        tc.LoopCorrection.command = bad
        try:
            rc, logs, s, chain, bus, state = chain_run(seg_doc(basis_block()), "--trace-correction", cfg_file(),
                                                       writer=writer)
        finally:
            tc.LoopCorrection.command = real
        self.assertEqual(s["outcome"], "aborted_parked", logs[-10:])
        self.assertEqual(s["trigger"]["id"], "trace_correction")
        self.assertIn("injected correction bug", s["stats"]["tc_failed"])
        self.assertEqual(s["trace_correction"]["zero_events"], ["failure"])
        self.assertEqual(s["trace_correction"]["segments"][0]["ended"], "zeroed: failure")
        self.assertTrue(any(x == "PARK complete" for x in logs))
        main = read_csv(s["csv"])
        k = next(i for i, r in enumerate(main) if r["mode"] == "park")
        for j in tc.JOINTS:     # the park starts at the measured (corrected) pose: no step back by the offset
            self.assertAlmostEqual(float(main[k][f"{j}_ref"]), float(main[k - 1][f"{j}_pos"]), delta=2e-3)

    def test_a_state_report_failure_is_reporting_only(self):
        seq = iter(range(1, 1000))
        writer = [(0.2 * k, lambda: cmd(next(seq), 3.0, 1.0)) for k in range(45)]
        real = tc.LoopCorrection.state_doc
        tc.LoopCorrection.state_doc = lambda *a, **k: 1 / 0
        try:
            rc, logs, s, chain, bus, state = chain_run(seg_doc(basis_block()), "--trace-correction", cfg_file(),
                                                       writer=writer)
        finally:
            tc.LoopCorrection.state_doc = real
        self.assertEqual(s["outcome"], "completed", logs[-10:])
        self.assertEqual(sum("WARNING: trace correction state for --state-file" in x for x in logs), 1)
        self.assertIsNone(json.loads(state.read_text())["trace_correction"])
        self.assertGreater(s["trace_correction"]["segments"][0]["accepted"], 30)   # the correction itself went on

    def test_no_writer_nothing_applied_and_plan_is_sent(self):
        rc, logs, s, chain, bus, state = chain_run(seg_doc(basis_block()), "--trace-correction", cfg_file())
        self.assertEqual(s["outcome"], "completed", logs[-10:])
        rows = [r for r in read_csv(s["trace_correction"]["tc_csv"]) if r["mode"] == "path"]
        self.assertGreater(len(rows), 2000)
        main = {r["t_s"]: r for r in read_csv(s["csv"])}
        for r in rows:
            self.assertEqual(r["c_mm"], "+0.0000")
            self.assertTrue(all(float(r[f"{j}_off"]) == 0.0 for j in tc.JOINTS))
            for j in tc.JOINTS:     # the command sent is the plan (CSV 4 decimals vs side file 6 decimals)
                self.assertAlmostEqual(float(main[r["t_s"]][f"{j}_ref"]), float(r[f"{j}_plan"]), delta=0.51e-4)
        self.assertEqual({r["state"] for r in rows}, {"outside_window", "no_command"})
        # exact: in no cycle was a new command built; the loop sent the very dicts the path gave it
        self.assertEqual(s["trace_correction"]["segments"][0]["cycles_applied"], 0)

    def test_blown_up_basis_refused_the_hold_goes_on(self):
        block = basis_block()
        block["basis_h"][24] = [x * 1000 for x in block["basis_h"][24]]
        rc, logs, s, chain, bus, state = chain_run(seg_doc(block), "--trace-correction", cfg_file())
        self.assertEqual(s["outcome"], "completed", logs[-10:])
        ref = json.loads((chain / "seg_001.refused.json").read_text())
        self.assertTrue(any("per-joint offset bound" in p for p in ref["problems"]), ref["problems"])
        self.assertEqual(s["trace_correction"]["segments"], [])

    def test_segment_without_basis_nothing_applied(self):
        rc, logs, s, chain, bus, state = chain_run(seg_doc(), "--trace-correction", cfg_file(),
                                                   writer=[(0.5, lambda: cmd(1, 3.0, 1.0))])
        self.assertEqual(s["outcome"], "completed", logs[-10:])
        self.assertEqual(s["trace_correction"]["segments"], [])
        self.assertEqual(s["trace_correction"]["poll"]["n"], 0)            # never even looked at the file
        self.assertEqual(read_csv(s["trace_correction"]["tc_csv"]), [])


class Version(unittest.TestCase):
    def test_version(self):
        self.assertGreaterEqual(d.SCRIPT_VERSION, "2026-11-18.3")


if __name__ == "__main__":
    unittest.main()
