"""Offline tests for the 2026-11-17 feed-forward laws (ff_laws.py) and their use in demo_move.py: --friction-model,
--observer, the worst-case pre-flight, the aux side file (motor temperatures), and that without the new flags the
command stream and the run CSV are byte-identical to the pre-change runner. fakebus + the real guard config
(--guard-sim), simulated time (the --chain test is paced in real time); no hardware.

  env -u PYTHONPATH ~/miniconda3/envs/rebot/bin/python -m unittest test_ff_laws
"""
from __future__ import annotations

import contextlib
import csv
import importlib.util
import io
import json
import math
import random
import tempfile
import threading
import unittest
from pathlib import Path

import demo_move as d
import fakebus
import ff_laws as fl
import first_move_j1 as fm
from test_chain_mode import A, B, Driver, write_traj
from test_demo_move import REPO_MODEL, model_file

HERE = Path(__file__).resolve().parent
TMP = tempfile.TemporaryDirectory(prefix="ff_laws_tests_")
SMOKE = HERE / "trajectories" / "smoke_raise.json"
FIRST = HERE / "trajectories" / "first_guarded_run.json"
PRE_CHANGE = HERE / "backup_pre_ff_laws_2026-11-17" / "demo_move.py"
GMODEL = str(REPO_MODEL) if REPO_MODEL.exists() else None

FRICTION = {"j1": {"f0_nm": 0.94, "mu": 0.0, "eta": 0.9, "z0_rad": 0.0015},
            "j2": {"f0_nm": 0.42, "mu": 0.27, "eta": 0.9, "z0_rad": 0.0015},
            "j3": {"f0_nm": 1.75, "mu": 0.0, "eta": 0.9, "z0_rad": 0.0015},
            "j4": {"f0_nm": 0.14, "mu": 0.0, "eta": 0.9, "z0_rad": 0.0015}}
OBSERVER = {"j1": {"bw_hz": 0.3, "clamp_nm": 2.0}, "j2": {"bw_hz": 0.3, "clamp_nm": 2.0},
            "j3": {"bw_hz": 0.3, "clamp_nm": 2.0}, "j4": {"bw_hz": 0.3, "clamp_nm": 0.6}}


def tmpfile(name: str, text: str) -> str:
    p = Path(tempfile.mkdtemp(dir=TMP.name)) / name
    p.write_text(text)
    return str(p)


def friction_file(joints=None, **over) -> str:
    doc = {"schema": fl.FRICTION_MODEL_SCHEMA, "provenance": {"note": "test"}, "joints": joints or FRICTION} | over
    return tmpfile("friction.json", "# test friction model\n" + json.dumps(doc, indent=1) + "\n")


def observer_file(joints=None, **over) -> str:
    doc = {"schema": fl.OBSERVER_SCHEMA, "freeze_after_s": 1.5, "decay_s": 1.0, "joints": joints or OBSERVER} | over
    return tmpfile("observer.json", "# test observer\n" + json.dumps(doc, indent=1) + "\n")


def gravity_model() -> str:
    return GMODEL or model_file()


def load_module(path: Path, name: str):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def run(*argv, module=d, setup=None, guard=True):
    """module.run like run-trajectory.sh --rehearse (--simulate [--guard-sim], --wait-go, --sim-auto-go 2).
    setup(bus, rt) runs before the bus is opened. Returns (rc, logs, summary, fake bus)."""
    logs: list[str] = []
    out = Path(tempfile.mkdtemp(dir=TMP.name))
    bus0 = fakebus.FakeBus()
    rt = fm.Runtime(clock=bus0.clock, sleep=bus0.clock.sleep, tty_reader=lambda p: None, out_dir=out, mb=bus0.mod,
                    simulated=True, check_host=False, require_confirmation=False, install_signals=False,
                    log=logs.append)
    buses = []

    def _setup(b):
        buses.append(b)
        if setup is not None:
            setup(b, rt)
    args = ["--simulate", "--operator-go", "go (test)", *argv, "--wait-go", str(out / "GO"), "--sim-auto-go", "2"]
    rc = module.run(args + (["--guard-sim"] if guard else []), rt=rt, bus_factory=None, sim_setup=_setup)
    summary = json.loads(next(out.glob("*_SIM.json")).read_text())
    return rc, logs, summary, (buses[0] if buses else None)


def usage(*argv):
    """d.run that must stop at the argument check: (rc, stderr, fake bus calls)."""
    bus = fakebus.FakeBus()
    rt = fm.Runtime(clock=bus.clock, sleep=bus.clock.sleep, tty_reader=lambda p: None,
                    out_dir=Path(tempfile.mkdtemp(dir=TMP.name)), mb=bus.mod, simulated=True, check_host=False,
                    require_confirmation=False, install_signals=False, log=lambda m: None)
    err = io.StringIO()
    with contextlib.redirect_stderr(err):
        rc = d.run(["--simulate", "--operator-go", "go", *argv], rt=rt)
    return rc, err.getvalue(), bus.calls


def rows_of(summary) -> list[dict]:
    with open(summary["csv"], newline="") as fh:
        return list(csv.DictReader(fh))


def stop_at(t_s: float):
    """setup: the operator presses Ctrl-C t_s (simulated) after the first enable."""
    def setup(bus, rt):
        def cb(now):
            c = bus.controller
            if c is not None and c.t_enable is not None and now - c.t_enable > t_s and not getattr(cb, "done", False):
                cb.done = True
                rt.stop_flag["why"] = "test Ctrl-C"
        bus.clock.on_advance.append(cb)
    return setup


def guard_trip_at(t_s: float, module=d):
    """setup: arm_guard latches (injected) t_s after the first enable; the simulated operator then says stop."""
    def setup(bus, rt):
        def cb(now):
            c, g = bus.controller, module.GUARD
            if c is not None and c.t_enable is not None and now - c.t_enable > t_s and g \
                    and not g.latched and not getattr(cb, "done", False):
                cb.done = True
                jr = next(iter(g.buses.values())).joints["j3"]
                g._trip(jr, ["test: injected fault"])
        bus.clock.on_advance.append(cb)
    return setup


class Recorder:
    """Wraps ff_laws.DahlFriction.update/.level and SlowObserver.update to record (thread, instance, args, result)."""

    def __init__(self):
        self.calls: list = []
        self.saved = {}

    def __enter__(self):
        rec = self.calls
        for cls, meth in ((fl.DahlFriction, "update"), (fl.DahlFriction, "level"), (fl.SlowObserver, "update")):
            real = getattr(cls, meth)
            self.saved[(cls, meth)] = real

            def wrapper(self_, *a, _real=real, _name=f"{cls.__name__}.{meth}", **k):
                out = _real(self_, *a, **k)
                rec.append((_name, threading.current_thread().name, id(self_), a, k,
                            dict(out) if isinstance(out, dict) else out))
                return out
            setattr(cls, meth, wrapper)
        return self

    def __exit__(self, *exc):
        for (cls, meth), real in self.saved.items():
            setattr(cls, meth, real)

    def of(self, name: str) -> list:
        return [c for c in self.calls if c[0] == name]


# ---- ff_laws, pure -------------------------------------------------------------------------------------------------
class DahlUnit(unittest.TestCase):
    P = {"f0_nm": 0.5, "mu": 0.2, "eta": 0.9, "z0_rad": 0.0015}

    def walk(self, law, q0, q1, steps, load=0.0):
        out = None
        for k in range(steps + 1):
            out = law.update({"j2": q0 + (q1 - q0) * k / steps}, {"j2": load})
        return out

    def test_long_move_saturates_at_plus_minus_one(self):
        law = fl.DahlFriction({"j2": self.P})
        self.walk(law, 0.0, 0.1, 1000)
        self.assertGreater(law.u["j2"], 0.999999)
        self.walk(law, 0.1, -0.1, 2000)
        self.assertLess(law.u["j2"], -0.999999)

    def test_reversal_crosses_zero_within_a_few_z0_and_reaches_the_other_side(self):
        law = fl.DahlFriction({"j2": self.P})
        self.walk(law, 0.0, 0.05, 500)
        z0, q = self.P["z0_rad"], 0.05
        crossed = None
        for k in range(1, 2001):                      # back down in 5 µrad steps
            q -= 5e-6
            law.update({"j2": q}, {})
            if crossed is None and law.u["j2"] <= 0.0:
                crossed = 0.05 - q
        self.assertIsNotNone(crossed)
        self.assertAlmostEqual(crossed, z0 * math.log(2.0), delta=1e-5)      # from +1: u = 0 after z0 ln 2
        self.assertLess(crossed, 1.0 * z0)
        self.assertLess(law.u["j2"], -0.99)                                   # 10 mrad = 6.7 z0 later
        # the speed does not matter: the same travel in 1 step or in 1000 gives the same state
        a, b = fl.DahlFriction({"j2": self.P}), fl.DahlFriction({"j2": self.P})
        self.walk(a, 0.0, 0.003, 1)
        self.walk(b, 0.0, 0.003, 1000)
        self.assertAlmostEqual(a.u["j2"], b.u["j2"], places=12)

    def test_holds_its_value_while_the_reference_stands_still(self):
        law = fl.DahlFriction({"j2": self.P})
        self.walk(law, 0.0, 0.002, 20, load=3.0)
        u = law.u["j2"]
        for _ in range(500):
            out = law.update({"j2": 0.002}, {"j2": 3.0})
        self.assertEqual(law.u["j2"], u)
        self.assertAlmostEqual(out["j2"], law.level("j2", 3.0) * u)
        out = law.update({}, {"j2": 3.0})                                     # no reference this cycle: kept
        self.assertEqual(law.u["j2"], u)

    def test_level_and_load_dependence(self):
        law = fl.DahlFriction({"j2": self.P})
        self.assertAlmostEqual(law.level("j2", 0.0), 0.9 * 0.5)
        self.assertAlmostEqual(law.level("j2", 5.0), 0.9 * (0.5 + 0.2 * 5.0))
        self.assertAlmostEqual(law.level("j2", -5.0), law.level("j2", 5.0))
        self.walk(law, 0.0, 0.05, 100)
        lo, hi = law.update({"j2": 0.05}, {"j2": 1.0})["j2"], law.update({"j2": 0.05}, {"j2": 7.0})["j2"]
        self.assertAlmostEqual(lo, 0.9 * (0.5 + 0.2), places=5)
        self.assertAlmostEqual(hi, 0.9 * (0.5 + 1.4), places=5)
        law.reset()
        self.assertEqual(law.u["j2"], 0.0)
        self.assertEqual(law.update({"j2": 1.0}, {"j2": 2.0})["j2"], 0.0)   # the first update after reset: no travel


class ObserverUnit(unittest.TestCase):
    J = {"j2": {"bw_hz": 0.3, "clamp_nm": 2.0}}
    DT = 0.005
    KP = {"j2": 100.0}

    def plant(self, obs, disturbance, seconds, moving=True, mode="run"):
        """A joint held by the PD spring against a constant disturbance: kp * (ref - q) + ff = disturbance."""
        ff = obs.ff["j2"]
        for _ in range(int(round(seconds / self.DT))):
            q = 0.3 - (disturbance - ff) / self.KP["j2"]
            ff = obs.update({"j2": 0.3}, {"j2": q}, self.KP, self.DT, moving, mode)["j2"]
        return ff

    def test_converges_to_the_constant_spring_torque_with_its_bandwidth(self):
        obs = fl.SlowObserver(self.J, 1.5, 1.0)
        tau = 1.0 / (2 * math.pi * 0.3)
        ff = self.plant(obs, 1.2, tau)
        self.assertAlmostEqual(ff, 1.2 * (1 - math.exp(-1.0)), delta=0.01)    # first order, bandwidth 0.3 Hz
        self.assertAlmostEqual(self.plant(obs, 1.2, 10 * tau), 1.2, delta=1e-3)  # = the initial error x kp
        # open loop, constant error: kp x error moved in at rate a, as an integrator
        obs2 = fl.SlowObserver(self.J, 1.5, 1.0)
        out = obs2.update({"j2": 0.01}, {"j2": 0.0}, self.KP, self.DT, True)
        self.assertAlmostEqual(out["j2"], (1 - math.exp(-2 * math.pi * 0.3 * self.DT)) * 100 * 0.01)

    def test_respects_the_clamp(self):
        obs = fl.SlowObserver(self.J, 1.5, 1.0)
        seen = []
        for _ in range(4000):
            seen.append(obs.update({"j2": 0.0}, {"j2": -0.5}, self.KP, self.DT, True)["j2"])
        self.assertEqual(max(seen), 2.0)
        self.assertTrue(all(abs(v) <= 2.0 for v in seen))
        for _ in range(4000):
            v = obs.update({"j2": 0.0}, {"j2": 0.5}, self.KP, self.DT, True)["j2"]
            self.assertGreaterEqual(v, -2.0)
        self.assertEqual(v, -2.0)

    def test_freezes_after_standstill_and_resumes_when_the_reference_moves(self):
        obs = fl.SlowObserver(self.J, 1.5, 1.0)
        self.plant(obs, 1.0, 1.0, moving=True)
        v0 = self.plant(obs, 1.0, 1.5, moving=False)                 # still: updates until freeze_after_s
        self.assertFalse(obs.frozen)
        frozen_at = self.plant(obs, 1.0, 0.1, moving=False)
        self.assertTrue(obs.frozen)
        self.assertGreater(frozen_at, v0 - 1e-12)
        later = self.plant(obs, 1.0, 5.0, moving=False)              # the error is still there: no creep
        self.assertEqual(later, frozen_at)
        resumed = self.plant(obs, 1.0, 0.5, moving=True)
        self.assertFalse(obs.frozen)
        self.assertGreater(resumed, later)

    def test_hold_keeps_and_decay_fades(self):
        obs = fl.SlowObserver(self.J, 1.5, 1.0)
        v = self.plant(obs, 1.5, 3.0)
        still = obs.still_s
        self.assertEqual(self.plant(obs, 0.0, 2.0, moving=False, mode="hold"), v)   # an error, but hold: kept
        self.assertEqual(obs.still_s, still)
        d1 = self.plant(obs, 0.0, 1.0, mode="decay")
        self.assertAlmostEqual(d1, v * math.exp(-1.0), delta=1e-9)
        self.assertLess(abs(self.plant(obs, 0.0, 5.0, mode="decay")), abs(v) * 0.01)
        with self.assertRaises(ValueError):
            obs.update({}, {}, {}, 0.005, True, "fast")

    def test_one_long_dt_integrates_at_most_dt_max(self):
        a, b = fl.SlowObserver(self.J, 1.5, 1.0), fl.SlowObserver(self.J, 1.5, 1.0)
        a.update({"j2": 0.01}, {"j2": 0.0}, self.KP, 2.0, True)
        b.update({"j2": 0.01}, {"j2": 0.0}, self.KP, fl.DT_MAX_S, True)
        self.assertEqual(a.ff, b.ff)
        out = a.update({"j2": 0.01}, {}, self.KP, 0.005, True)                # no measurement: left as it is
        self.assertEqual(out, b.ff)


class Loaders(unittest.TestCase):
    def test_the_documented_examples_load(self):
        f = tmpfile("f.json", "# comment\n" + json.dumps({"schema": fl.FRICTION_MODEL_SCHEMA, "provenance": "x",
                                                           "joints": {"j1": FRICTION["j1"], "j2": FRICTION["j2"]}}))
        joints, sha = fl.load_friction_model(f)
        self.assertEqual(joints["j2"]["mu"], 0.27)
        self.assertEqual(len(sha), 64)
        joints, top, sha = fl.load_observer(observer_file({"j2": OBSERVER["j2"], "j4": OBSERVER["j4"]}))
        self.assertEqual(top, {"freeze_after_s": 1.5, "decay_s": 1.0})
        self.assertEqual(joints["j4"]["clamp_nm"], 0.6)

    def test_bad_files_are_refused(self):
        p = dict(FRICTION["j2"])
        bad_f = [friction_file(schema="crackvision.friction_model/2"),
                 friction_file({"j2": p | {"eta": 1.2}}), friction_file({"j2": p | {"z0_rad": 0.0}}),
                 friction_file({"j2": p | {"f0_nm": 3.5}}), friction_file({"j2": p | {"mu": -0.1}}),
                 friction_file({"j7": p}), friction_file({"j9": p}), friction_file({"j2": p | {"f1_nm": 0.1}}),
                 friction_file({"j2": {k: v for k, v in p.items() if k != "eta"}}), friction_file({"j2": p | {"eta": True}}),
                 friction_file({"j2": p | {"eta": "0.9"}}), friction_file({"j2": [0.4]}),
                 tmpfile("f.json", '{"schema": "%s", "joints": {}}' % fl.FRICTION_MODEL_SCHEMA),
                 tmpfile("f.json", '{"schema": "%s", "joints": {"j2": {"f0_nm": NaN, "mu": 0, "eta": 0.9, "z0_rad": 0.001}}}'
                         % fl.FRICTION_MODEL_SCHEMA), tmpfile("f.json", "not json")]
        for f in bad_f:
            with self.assertRaises(ValueError, msg=Path(f).read_text()[:200]):
                fl.load_friction_model(f)
        o = dict(OBSERVER["j2"])
        bad_o = [observer_file(schema=fl.FRICTION_MODEL_SCHEMA), observer_file({"j2": o | {"bw_hz": 2.0}}),
                 observer_file({"j2": o | {"clamp_nm": 2.5}}), observer_file({"j7": o}),
                 observer_file({"j2": o | {"ki": 1.0}}), observer_file(freeze_after_s=0.0),
                 observer_file(decay_s=60.0), tmpfile("o.json", json.dumps({"schema": fl.OBSERVER_SCHEMA, "decay_s": 1.0,
                                                                             "joints": OBSERVER}))]
        for f in bad_o:
            with self.assertRaises(ValueError, msg=Path(f).read_text()[:200]):
                fl.load_observer(f)


# ---- the runner ----------------------------------------------------------------------------------------------------
class Refusals(unittest.TestCase):
    def test_laws_need_the_gravity_model_and_bad_files_are_refused_before_the_bus(self):
        for argv, want in ((["--friction-model", friction_file()], "needs --gravity-model"),
                           (["--observer", observer_file()], "needs --gravity-model"),
                           (["--gravity-model", gravity_model(), "--friction-model", friction_file(),
                             "--friction", "j5=0.1,j2=0.3"], "--friction names ['j2']"),
                           (["--gravity-model", gravity_model(), "--friction-model",
                             friction_file({"j2": FRICTION["j2"] | {"eta": 1.5}})], "outside"),
                           (["--gravity-model", gravity_model(), "--friction-model", friction_file({"j7": FRICTION["j2"]})],
                            "is not one of"),
                           (["--gravity-model", gravity_model(), "--friction-model", "/no/such/file.json"], "--friction-model"),
                           (["--gravity-model", gravity_model(), "--observer", observer_file({"j2": OBSERVER["j2"] | {"x": 1}})],
                            "unknown keys"),
                           (["--gravity-model", gravity_model(), "--observer", observer_file(schema="x")], "schema")):
            rc, err, calls = usage(*argv)
            self.assertEqual(rc, fm.EXIT_USAGE, (argv, err))
            self.assertIn(want, err, argv)
            self.assertEqual(calls, [], argv)                    # refused before the bus is even opened

    def test_friction_override_on_another_joint_is_accepted(self):
        rc, logs, s, _ = run("--trajectory", str(SMOKE), "--check-only", "--gravity-model", gravity_model(),
                             "--friction-model", friction_file(), "--friction", "j5=0.1")
        self.assertEqual(rc, fm.EXIT_OK, logs[-5:])
        self.assertEqual(s["outcome"], "check_ok")
        self.assertEqual(s["friction_override"], {"j5": 0.1})
        self.assertEqual(sorted(s["friction_model"]["joints"]), ["j1", "j2", "j3", "j4"])


@unittest.skipUnless(PRE_CHANGE.exists(), "no pre-change copy of demo_move.py")
class DefaultUnchanged(unittest.TestCase):
    """Without the new flags: every enable / MIT command (pos, vel, kp, kd, tau) / disable and the run CSV are
    byte-identical to the runner before 2026-11-17 (backup_pre_ff_laws_2026-11-17/demo_move.py)."""
    pre = None

    @classmethod
    def setUpClass(cls):
        cls.pre = load_module(PRE_CHANGE, "demo_move_pre_ff_laws")

    def compare(self, *argv, setup=None, outcome="completed"):
        """setup: None, or module -> setup(bus, rt)."""
        streams, csvs = [], []
        for module in (self.pre, d):
            rc, logs, s, bus = run(*argv, module=module, setup=setup(module) if setup else None)
            self.assertEqual(s["outcome"], outcome, (module.__name__, logs[-8:]))
            streams.append([c for c in bus.calls if c[1] in ("send_mit", "enable", "disable")])
            csvs.append(Path(s["csv"]).read_bytes())
        self.assertGreater(len(streams[0]), 10000)
        self.assertEqual(len(streams[0]), len(streams[1]))
        self.assertEqual(streams[0], streams[1])
        self.assertEqual(csvs[0], csvs[1])
        self.assertTrue(Path(s["aux_csv"]).exists())     # the new runner wrote its side file, and nothing else changed
        return s

    def test_plain_trajectory_run(self):
        self.compare("--trajectory", str(SMOKE))

    def test_run_with_the_gravity_model(self):
        self.compare("--trajectory", str(SMOKE), "--gravity-model", gravity_model())

    def test_aborted_run_park_with_the_gravity_model(self):
        s = self.compare("--trajectory", str(FIRST), "--gravity-model", gravity_model(), setup=lambda m: stop_at(12.0),
                         outcome="aborted_parked")
        self.assertTrue(s["stats"]["parked"])

    def test_guard_fault_hold_then_park(self):
        s = self.compare("--trajectory", str(FIRST), setup=lambda m: guard_trip_at(9.0, m), outcome="aborted_parked")
        self.assertEqual(s["stats"]["guard_faults"], 1)


def slow_traj() -> str:
    """From the raised smoke pose A: j1 up and j2 up-the-arm (more negative) at constant 0.01 / 0.005 rad/s for the
    interior of a 6 s trajectory (monotone cubic through equally spaced points = exactly linear inside)."""
    doc = json.loads(SMOKE.read_text())
    doc["points"] = [{"t_s": float(t), "positions": [A[0] + 0.01 * t, A[1] - 0.005 * t] + A[2:]} for t in range(7)]
    return tmpfile("slow.json", json.dumps(doc))


@unittest.skipUnless(GMODEL, "no repo gravity model")
class FrictionModelRun(unittest.TestCase):
    def test_full_level_at_trace_speed_and_in_the_final_hold_inside_the_caps(self):
        ffile = friction_file()
        with Recorder() as rec:
            rc, logs, s, _ = run("--trajectory", slow_traj(), "--gravity-model", GMODEL, "--friction-model", ffile)
        self.assertEqual(rc, fm.EXIT_OK, logs[-8:])
        self.assertFalse(s["guard_preflight"]["problems"])
        self.assertTrue(any(x.startswith("friction model for this run") for x in logs))
        self.assertEqual(s["friction_model"]["sha256"], fl.load_friction_model(ffile)[1])
        self.assertEqual(s["friction_model"]["joints"], FRICTION)
        self.assertIsNone(s["observer"])
        rows = rows_of(s)
        # exactly one update per command cycle (every row), all from the control loop's one instance
        ups = rec.of("DahlFriction.update")
        self.assertEqual(len(ups), len(rows))
        self.assertEqual(len({c[2] for c in ups}), 1)
        self.assertEqual(s["law_updates"], len(rows))
        gm = d.gravity.GravityModel(extra=tuple(d.load_gravity_model(GMODEL)["extra"]))
        scale = s["gravity_scale"]

        def fric(r, n):
            q = {m: float(r[f"{m}_pos"]) for m in d.NAMES}
            return float(r[f"{n}_ff"]) - scale[n] * gm.hold_torques(q)[n], gm.hold_torques(q)[n] * scale[n]
        t_path = float(next(r for r in rows if r["mode"] == "path")["t_s"])
        kinds = dict((k, T) for k, T in s["path_kinds"])
        t_traj = t_path + kinds["approach"]
        slow = [r for r in rows if r["mode"] == "path" and t_traj + 1.5 <= float(r["t_s"]) <= t_traj + 4.5]
        self.assertGreater(len(slow), 500)
        lvl1 = 0.9 * 0.94
        for r in slow:                                  # |v_ref| = 0.01 / 0.005 rad/s < 0.02: tanh would give 46 / 24 %
            f1, _ = fric(r, "j1")
            self.assertAlmostEqual(f1, +lvl1, delta=0.005)
            f2, g2 = fric(r, "j2")
            self.assertAlmostEqual(f2, -0.9 * (0.42 + 0.27 * abs(g2)), delta=0.01)
        final = [r for r in rows if r["mode"] == "final_hold"]
        self.assertGreater(len(final), 150)
        for r in final:                                 # the return moved j1 back down: u = -1, held at rest
            self.assertAlmostEqual(fric(r, "j1")[0], -lvl1, delta=0.005)
        for r in rows:
            for n in d.NAMES:
                self.assertLessEqual(abs(float(r[f"{n}_ff"])),
                                     fm.FF_CAP_BY_MODEL[fm.MODEL_OF[n]] - d.FF_LIMIT_MARGIN_NM + 1e-3, (n, r["t_s"]))
        self.assertEqual(d.FF_FRICTION_MODEL, {})       # per run: the next run is the default again
        self.assertEqual(d.FF_OBSERVER, {})

    def test_enable_command_has_no_friction_term_and_the_state_starts_at_the_first_cycle(self):
        with Recorder() as rec:
            rc, logs, s, bus = run("--trajectory", str(SMOKE), "--gravity-model", GMODEL, "--friction-model",
                                   friction_file())
        self.assertEqual(rc, fm.EXIT_OK, logs[-8:])
        first = rec.of("DahlFriction.update")[0]
        self.assertTrue(all(v == 0.0 for v in first[5].values()))      # settle: the reference = the measured hold
        # the enable command of j1 (load 0): the Coulomb term would be 0 there too; with the model it is exactly 0
        enable_mit = next(c for c in bus.calls if c[0] == "j1" and c[1] == "send_mit")
        self.assertEqual(enable_mit[2][4], 0.0)


@unittest.skipUnless(GMODEL, "no repo gravity model")
class ObserverRun(unittest.TestCase):
    def test_within_clamp_zero_through_settle_and_decays_in_a_park(self):
        with Recorder() as rec:
            rc, logs, s, _ = run("--trajectory", str(SMOKE), "--gravity-model", GMODEL, "--observer", observer_file(),
                                 setup=stop_at(9.5))
        self.assertEqual(s["outcome"], "aborted_parked", logs[-8:])
        self.assertEqual(s["trigger"]["id"], "signal")
        calls = rec.of("SlowObserver.update")
        rows = rows_of(s)
        self.assertEqual(len(calls), len(rows))                         # once per command cycle, park included
        modes = [c[3][5] for c in calls]
        csv_modes = [r["mode"] for r in rows]
        want = {"settle": "hold", "to_zero": "hold", "wait_go": "hold", "path": "run", "final_hold": "run",
                "park": "decay"}
        self.assertEqual(modes, [want[m] for m in csv_modes])
        for c in calls:
            for n, v in c[5].items():
                self.assertLessEqual(abs(v), OBSERVER[n]["clamp_nm"] + 1e-12)
        first_run = modes.index("run")
        self.assertTrue(all(v == 0.0 for c in calls[:first_run] for v in c[5].values()))   # 0 through settle..wait
        self.assertEqual({r["mode"] for r in rows[:first_run]}, {"settle", "to_zero", "wait_go"})
        decay = [c for c in calls if c[3][5] == "decay"]
        self.assertGreater(len(decay), 500)
        moved = {n: v for n, v in decay[0][5].items() if abs(v) > 0.05}
        self.assertTrue(moved, decay[0][5])                             # it had built up a correction before the park
        for n, v0 in moved.items():
            seq = [abs(c[5][n]) for c in decay]
            self.assertTrue(all(b <= a + 1e-15 for a, b in zip(seq, seq[1:])), n)
            self.assertLess(seq[-1], 0.1 * abs(v0), n)                  # >= 3 s park, decay_s 1 s
        # the observer's term is in the feed-forward actually sent (the torque abort sees it: ff = the total)
        self.assertGreater(s["observer"]["max_abs_nm"]["j2"], 0.05)

    def test_guard_hold_decays_too(self):
        with Recorder() as rec:
            rc, logs, s, _ = run("--trajectory", str(FIRST), "--gravity-model", GMODEL, "--observer", observer_file(),
                                 "--friction-model", friction_file(), setup=guard_trip_at(9.0))
        self.assertEqual(s["outcome"], "aborted_parked", logs[-8:])
        rows = rows_of(s)
        calls = rec.of("SlowObserver.update")
        # + 1: the cycle the guard refused (its send_mit raised mid-cycle, so no CSV row) had advanced the laws once
        self.assertEqual(len(calls), len(rows) + 1)
        self.assertEqual(len(rec.of("DahlFriction.update")), len(rows) + 1)
        decay = [c for c in calls if c[3][5] == "decay"]
        self.assertEqual(len(decay), sum(r["mode"] in ("guard_hold", "park") for r in rows))
        self.assertGreater(sum(r["mode"] == "guard_hold" for r in rows), 100)
        i0 = next(i for i, c in enumerate(calls) if c[3][5] == "decay")
        self.assertTrue(all(c[3][5] == "decay" for c in calls[i0:]))             # hold, then park: decaying
        vals = [max(abs(v) for v in c[5].values()) for c in calls[i0:]]
        self.assertTrue(all(b <= a + 1e-15 for a, b in zip(vals, vals[1:])))
        self.assertLess(vals[-1], 0.1 * max(vals[0], 1e-9) + 1e-12)


@unittest.skipUnless(GMODEL, "no repo gravity model")
class WorstCasePreflight(unittest.TestCase):
    def setUp(self):
        m = d.load_gravity_model(GMODEL)
        self.saved = (dict(d.GRAV_SCALE),)
        d.GM_PLAIN = d.gravity.GravityModel()
        d.GM_COVERED.update(m["scale"])
        d.GRAV_SCALE.update(m["scale"])
        d.FF_FRICTION_MODEL.update(FRICTION)
        d.FF_OBSERVER.update({"joints": OBSERVER, "freeze_after_s": 1.5, "decay_s": 1.0})
        self.gm = d.gravity.GravityModel(extra=tuple(m["extra"]))

    def tearDown(self):
        d.GM_PLAIN = None
        d.GM_COVERED.clear()
        d.GRAV_SCALE.clear()
        d.GRAV_SCALE.update(self.saved[0])
        d.FF_FRICTION_MODEL.clear()
        d.FF_OBSERVER.clear()

    def test_the_worst_case_bounds_every_command_the_laws_can_produce(self):
        rng = random.Random(20261117)
        dahl = fl.DahlFriction(FRICTION)
        wl = d.worst_case_laws()
        lims = {n: d.limits(n) for n in d.NAMES}
        n_trim = 0
        for _ in range(250):
            q = {n: rng.uniform(*lims[n]) for n in d.NAMES} | {"j1": rng.uniform(-1, 1)}
            if rng.random() < 0.3:
                q |= {"j2": rng.uniform(-0.1, 0.0), "j3": rng.uniform(-0.1, 0.0)}        # near the fold: J3 at the cap
            v = {n: rng.choice((0.0, rng.uniform(-0.05, 0.05), rng.uniform(-0.6, 0.6))) for n in d.NAMES}
            fade = rng.choice((0.0, 0.3, 1.0))
            worst = d.model_feed_forward(self.gm, q, v, fade, 0.0, wl)
            for k in range(30):
                u = {n: (rng.choice((-1.0, 1.0)) if k < 10 else rng.uniform(-1, 1)) for n in FRICTION}
                o = {n: (rng.choice((-1.0, 1.0)) if k < 10 else rng.uniform(-1, 1)) * p["clamp_nm"]
                     for n, p in OBSERVER.items()}

                def hook(qq, gravs, u=u, o=o):
                    def extra(n, steady, coulomb):
                        x = dahl.level(n, gravs[n]) * u[n] if n in u else coulomb
                        return x + o[n] if n in o else x
                    return extra
                ff = d.model_feed_forward(self.gm, q, v, fade, 0.0, hook)
                for n in d.NAMES:
                    self.assertLessEqual(abs(ff[n]), abs(worst[n]) + 1e-9, (n, q, u, o))
                    cap = fm.FF_CAP_BY_MODEL[fm.MODEL_OF[n]]
                    if abs(ff[n] - math.copysign(cap - d.FF_LIMIT_MARGIN_NM, ff[n])) < 1e-12:
                        n_trim += 1
        self.assertGreater(n_trim, 0)                     # the trim at the cap was exercised

    def test_the_preflight_never_touches_law_objects_it_did_not_make(self):
        path = d.ReturnPath({n: 0.0 for n in d.NAMES} | {"j2": -0.8, "j3": -1.2}, {n: 0.0 for n in d.NAMES}, 1.0)
        with Recorder() as rec:
            problems, worst = d.gravity_sag_check(path, self.gm)
        self.assertFalse(rec.of("DahlFriction.update"))
        self.assertFalse(rec.of("SlowObserver.update"))
        self.assertTrue(rec.of("DahlFriction.level"))
        self.assertEqual(problems, [])
        self.assertLessEqual(worst["j3"]["nm"], 10.0 - d.FF_LIMIT_MARGIN_NM + 1e-9)

    def test_the_sag_neighbours_are_still_chosen_by_gravity_alone(self):
        """With the laws the total sits at cap - margin almost everywhere; deciding the 26-neighbour sag expansion on
        it made the --chain check of the spec07 trace segment take > 30 s (= refused). Gravity decides, as before."""
        path = d.ReturnPath({n: 0.0 for n in d.NAMES} | {"j2": -0.8, "j3": -1.2, "j4": 0.3}, {n: 0.0 for n in d.NAMES}, 1.0)
        real, n = d.feed_forward, {"calls": 0}

        def counting(*a, **k):
            n["calls"] += 1
            return real(*a, **k)
        d.feed_forward = counting
        try:
            d.gravity_sag_check(path, self.gm)
            with_laws = n["calls"]
            saved = (dict(d.FF_FRICTION_MODEL), dict(d.FF_OBSERVER))
            d.FF_FRICTION_MODEL.clear()
            d.FF_OBSERVER.clear()
            n["calls"] = 0
            d.gravity_sag_check(path, self.gm)
            without = n["calls"]
            d.FF_FRICTION_MODEL.update(saved[0])
            d.FF_OBSERVER.update(saved[1])
        finally:
            d.feed_forward = real
        self.assertLessEqual(with_laws, without + path.duration / d.GRAV_SAG_DT + 2)   # + one evaluation per sample


@unittest.skipUnless(GMODEL, "no repo gravity model")
class ChainWithBothLaws(unittest.TestCase):
    def test_the_chain_check_thread_never_reads_or_advances_the_loop_state(self):
        chain = Path(tempfile.mkdtemp(dir=TMP.name)) / "chain"
        first = Path(tempfile.mkdtemp(dir=TMP.name)) / "first.json"
        write_traj(first, [(0.0, A), (0.5, A)])
        drv = Driver(chain, [[(0.0, A), (2.0, B)], "finish"])
        drv.start()
        with Recorder() as rec:
            rc, logs, s, _ = run("--trajectory", str(first), "--chain", str(chain), "--chain-wait", "20",
                                 "--gravity-model", GMODEL, "--friction-model", friction_file(),
                                 "--observer", observer_file())
        drv.join(timeout=1)
        self.assertEqual(s["outcome"], "completed", logs[-8:])
        self.assertEqual(s["chain_end"], "finish")
        self.assertTrue((chain / "seg_001.accepted.json").exists())
        rows = rows_of(s)
        ups = rec.of("DahlFriction.update") + rec.of("SlowObserver.update")
        self.assertEqual({c[1] for c in ups}, {"MainThread"})              # only the control loop advances them
        loop_ids = {c[2] for c in ups}
        self.assertEqual(len(loop_ids), 2)                                 # one Dahl + one observer, the loop's own
        self.assertEqual(len(rec.of("DahlFriction.update")), len(rows))
        self.assertEqual(len(rec.of("SlowObserver.update")), len(rows))
        bg = [c for c in rec.of("DahlFriction.level") if c[1] != "MainThread"]
        self.assertTrue(bg)                                                # the check thread did the worst case ...
        self.assertFalse({c[2] for c in bg} & loop_ids)                    # ... on its own objects
        self.assertTrue(any(r["mode"] == "chain_hold" for r in rows))


@unittest.skipUnless(GMODEL, "no repo gravity model")
class PreflightCoversTheRun(unittest.TestCase):
    def test_preflight_ticks_are_at_least_as_large_as_what_was_sent(self):
        from arm_guard import preflight
        real = preflight.check_plan
        seen = []

        def spy(cfg, start_raw, ticks):
            def tee():
                for t, cmds in ticks:
                    seen.append({n: c[4] for n, c in cmds.items()})
                    yield t, cmds
            return real(cfg, start_raw, tee())
        preflight.check_plan = spy
        try:
            rc, logs, s, bus = run("--trajectory", str(SMOKE), "--gravity-model", GMODEL, "--friction-model",
                                   friction_file(), "--observer", observer_file())
        finally:
            preflight.check_plan = real
        self.assertEqual(rc, fm.EXIT_OK, logs[-8:])
        sent = {n: max(abs(c[2][4]) for c in bus.calls if c[0] == n and c[1] == "send_mit") for n in d.NAMES}
        planned = {n: max(abs(x[n]) for x in seen) for n in d.NAMES}
        for n in d.NAMES:
            self.assertLessEqual(sent[n], planned[n] + 0.05, (n, sent, planned))
            self.assertLessEqual(planned[n], fm.FF_CAP_BY_MODEL[fm.MODEL_OF[n]] - d.FF_LIMIT_MARGIN_NM + 1e-9)


class AuxFile(unittest.TestCase):
    def test_every_run_writes_temperatures_at_most_once_a_second(self):
        rc, logs, s, _ = run("--trajectory", str(SMOKE))
        self.assertEqual(rc, fm.EXIT_OK, logs[-6:])
        self.assertIsNone(s["friction_model"])
        self.assertIsNone(s["observer"])
        with open(s["aux_csv"], newline="") as fh:
            rows = list(csv.DictReader(fh))
        self.assertEqual(list(rows[0])[:6], ["t_s", "mode", "j1_t_mos", "j1_t_rotor", "j1_obs_ff", "j1_dahl_u"])
        ts = [float(r["t_s"]) for r in rows]
        # rows are throttled on the loop clock (>= AUX_PERIOD_S apart); t_s is the cycle's own time, the same as the
        # main CSV row of that cycle, so the spacing seen here jitters by up to one (late) cycle
        self.assertTrue(all(b - a >= d.AUX_PERIOD_S - d.STALL_S for a, b in zip(ts, ts[1:])), ts)
        main = rows_of(s)
        self.assertLessEqual(len(rows), float(main[-1]["t_s"]) + 1.0 + 1)
        self.assertGreater(len(rows), 5)
        for r in rows:
            for n in d.NAMES:
                self.assertTrue(0.0 < float(r[f"{n}_t_mos"]) < 120.0)
                self.assertTrue(0.0 < float(r[f"{n}_t_rotor"]) < 120.0)
                self.assertEqual((r[f"{n}_obs_ff"], r[f"{n}_dahl_u"]), ("", ""))
        temps = s["temperatures_c"]
        self.assertEqual(sorted(temps), d.NAMES)
        for n in d.NAMES:
            for k in ("t_mos", "t_rotor"):
                self.assertEqual(sorted(temps[n][k]), ["end", "max", "start"])
                self.assertGreaterEqual(temps[n][k]["max"], temps[n][k]["start"])

    @unittest.skipUnless(GMODEL, "no repo gravity model")
    def test_with_the_laws_the_side_file_carries_their_state(self):
        rc, logs, s, _ = run("--trajectory", str(SMOKE), "--gravity-model", GMODEL, "--friction-model",
                             friction_file({"j2": FRICTION["j2"]}), "--observer", observer_file({"j3": OBSERVER["j3"]}))
        self.assertEqual(rc, fm.EXIT_OK, logs[-6:])
        with open(s["aux_csv"], newline="") as fh:
            rows = list(csv.DictReader(fh))
        self.assertTrue(all(r["j2_dahl_u"] != "" and r["j3_obs_ff"] != "" for r in rows))
        self.assertTrue(all(r["j2_obs_ff"] == "" and r["j3_dahl_u"] == "" for r in rows))
        self.assertTrue(any(abs(float(r["j2_dahl_u"])) > 0.5 for r in rows))
        self.assertTrue(all(abs(float(r["j3_obs_ff"])) <= 2.0 for r in rows))

    def test_an_unwritable_side_file_never_stops_the_run(self):
        saved = d.AUX_SUFFIX
        d.AUX_SUFFIX = "/no_such_dir/aux.csv"
        try:
            rc, logs, s, _ = run("--trajectory", str(SMOKE))
        finally:
            d.AUX_SUFFIX = saved
        self.assertEqual(rc, fm.EXIT_OK, logs[-6:])
        self.assertEqual(s["outcome"], "completed")
        self.assertIsNone(s["aux_csv"])
        self.assertTrue(any("WARNING: aux file" in x for x in logs))
        self.assertEqual(sorted(s["temperatures_c"]), d.NAMES)          # the summary still has them

    def test_a_write_error_mid_run_only_stops_the_side_file(self):
        rc0, _, s0, bus0 = run("--trajectory", str(SMOKE))
        real_open = open

        class Failing(io.StringIO):
            n = 0

            def write(self, x):
                Failing.n += 1
                if Failing.n > 3:
                    raise OSError(28, "No space left on device (test)")
                return len(x)

        def fake_open(path, *a, **k):
            return Failing() if str(path).endswith(d.AUX_SUFFIX) else real_open(path, *a, **k)
        d.open = fake_open
        try:
            rc, logs, s, bus = run("--trajectory", str(SMOKE))
        finally:
            del d.open
        self.assertEqual(rc, fm.EXIT_OK, logs[-6:])
        self.assertGreater(Failing.n, 3)
        self.assertEqual(sum("WARNING: aux file" in x for x in logs), 1)
        self.assertEqual(Path(s["csv"]).read_bytes(), Path(s0["csv"]).read_bytes())    # main CSV untouched
        self.assertEqual([c for c in bus.calls if c[1] == "send_mit"], [c for c in bus0.calls if c[1] == "send_mit"])

    def test_version(self):
        self.assertTrue(d.SCRIPT_VERSION.startswith("2026-11-17.1"))


if __name__ == "__main__":
    unittest.main()
