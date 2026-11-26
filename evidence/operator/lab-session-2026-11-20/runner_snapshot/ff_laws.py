"""Opt-in feed-forward laws for demo_move.py (2026-11-17, docs/motion/CONTROL_RESEARCH_2026-11-17.md in the repo).

Pure Python, no bus access, no motorbridge: these classes only turn numbers into feed-forward torques. demo_move.py
uses them only when the operator passes --friction-model / --observer for a run; without those flags they are never
constructed and the command stream is what it was before.

DahlFriction   Coulomb friction feed-forward switched by the reference DISPLACEMENT, not the reference speed.
               Why: the old term F * tanh(v_ref / 0.02) fades away below 0.02 rad/s, where a crack trace spends most of
               its time, and it is zero at the end of every move, so each joint stops short by friction / kp.
               Here the term moves to the other side over about z0 of reference travel after a reversal, at any speed,
               and keeps its value while the reference stands still. The level may grow with the gravity load the
               joint carries (J2: 0.42 + 0.27 * |load| Nm in the 2026-11 logs).

SlowObserver   A slow, clamped correction for what the model gets wrong: the torque the motor's position spring is
               still supplying (kp * error) is moved into the feed-forward through a first-order low-pass. With the
               PD loop inside the motor this is a clamped integrator of bandwidth bw_hz. It MUST stay slow: at 2 Hz
               (the joints' own mode) the simulation hunts and J4 goes unstable, so bw_hz is refused above 0.5 Hz.
               It stops updating once the whole reference has stood still for freeze_after_s (no creeping while the
               camera takes its frames), and it can be told to hold or to decay to zero (park, guard hold).

Audit fixes 2026-11-18 (demo_move.py 2026-11-18.3):
  DahlFriction.reanchor  the reference jumped without the arm travelling (park / guard hold start at the MEASURED pose,
                         any change of control mode): the next update counts travel from the new reference and the
                         friction side u is kept, so the friction term is continuous across the jump.
  DahlFriction.fade      u fades to 0 with a time constant (guard hold: the reference does not move; a held arm ends
                         with gravity feed-forward only, like the observer's "decay").
  SlowObserver.update(no_push=...)  conditional integration (anti-windup): for a joint whose extra term (friction +
                         observer) was trimmed at the cap, the observer does not move further in the direction that
                         deepens the trim; it may still unwind.
  Loaders                unknown TOP-LEVEL keys are refused too (only the keys the real config files use)."""
from __future__ import annotations

import hashlib
import json
import math
from pathlib import Path
from typing import Optional

FRICTION_MODEL_SCHEMA = "crackvision.friction_model/1"
OBSERVER_SCHEMA = "crackvision.ff_observer/1"
ARM_JOINTS = ("j1", "j2", "j3", "j4", "j5", "j6")          # never the gripper (j7)

# (min, max) accepted for each value; a file outside these is refused, not clipped
FRICTION_LIMITS = {"f0_nm": (0.0, 3.0), "mu": (0.0, 0.5), "eta": (0.0, 1.0), "z0_rad": (2e-4, 0.02)}
OBSERVER_LIMITS = {"bw_hz": (0.01, 0.5), "clamp_nm": (0.0, 2.0)}
OBSERVER_TOP_LIMITS = {"freeze_after_s": (0.2, 10.0), "decay_s": (0.2, 10.0)}
# the only top-level keys a file may have (2026-11-18 audit F8: exactly what config/robot/friction_model.yaml and
# ff_observer.yaml carry; everything but schema / joints / freeze_after_s / decay_s is provenance and not read)
FRICTION_TOP_KEYS = frozenset({"schema", "created_utc", "producer", "runs", "excluded_runs", "method", "fit",
                               "runner_flat_friction_nm", "joints"})
OBSERVER_TOP_KEYS = frozenset({"schema", "created_utc", "producer", "freeze_after_s", "decay_s", "joints"})
DT_MAX_S = 0.05                                              # one update never integrates more than this


def _read(path, schema: str, top_keys: frozenset) -> tuple[dict, str]:
    """JSON with '#' comment lines (the same style as config/robot/gravity_model.yaml). Returns (doc, sha256).
    A top-level key outside top_keys is refused (a misspelt or new key is never silently ignored)."""
    raw = Path(path).expanduser().read_bytes()
    text = "\n".join(l for l in raw.decode("utf-8").splitlines() if not l.lstrip().startswith("#"))
    doc = json.loads(text)
    if not isinstance(doc, dict) or doc.get("schema") != schema:
        raise ValueError(f"{path}: schema is {doc.get('schema') if isinstance(doc, dict) else None!r}, expected {schema!r}")
    unknown = set(doc) - set(top_keys)
    if unknown:
        raise ValueError(f"{path}: top level: unknown keys {sorted(unknown)} (allowed: {sorted(top_keys)})")
    return doc, hashlib.sha256(raw).hexdigest()


def _checked(path, where: str, values: dict, limits: dict) -> dict:
    out = {}
    for key, (lo, hi) in limits.items():
        if key not in values:
            raise ValueError(f"{path}: {where}: missing {key}")
        v = values[key]
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not lo <= v <= hi:
            raise ValueError(f"{path}: {where}: {key} = {v!r} is outside {lo} .. {hi}")
        out[key] = float(v)
    unknown = set(values) - set(limits)
    if unknown:
        raise ValueError(f"{path}: {where}: unknown keys {sorted(unknown)}")
    return out


def _joints(path, doc: dict, limits: dict) -> dict:
    joints = doc.get("joints")
    if not isinstance(joints, dict) or not joints:
        raise ValueError(f"{path}: no joints")
    out = {}
    for n, values in joints.items():
        if n not in ARM_JOINTS:
            raise ValueError(f"{path}: joint {n!r} is not one of {ARM_JOINTS}")
        if not isinstance(values, dict):
            raise ValueError(f"{path}: {n}: not a mapping")
        out[n] = _checked(path, n, values, limits)
    return out


def load_friction_model(path) -> tuple[dict, str]:
    """-> ({joint: {f0_nm, mu, eta, z0_rad}}, sha256 of the file). Raises ValueError on anything unexpected."""
    doc, sha = _read(path, FRICTION_MODEL_SCHEMA, FRICTION_TOP_KEYS)
    return _joints(path, doc, FRICTION_LIMITS), sha


def load_observer(path) -> tuple[dict, dict, str]:
    """-> ({joint: {bw_hz, clamp_nm}}, {freeze_after_s, decay_s}, sha256 of the file)."""
    doc, sha = _read(path, OBSERVER_SCHEMA, OBSERVER_TOP_KEYS)
    top = _checked(path, "top level", {k: doc[k] for k in OBSERVER_TOP_LIMITS if k in doc}, OBSERVER_TOP_LIMITS)
    return _joints(path, doc, OBSERVER_LIMITS), top, sha


class DahlFriction:
    def __init__(self, joints: dict) -> None:
        """joints: {name: {f0_nm, mu, eta, z0_rad}} as load_friction_model returns it."""
        self.joints = {n: dict(p) for n, p in joints.items()}
        self.u = {n: 0.0 for n in self.joints}               # -1 .. +1: which side the friction term is on
        self._last: dict[str, Optional[float]] = {n: None for n in self.joints}

    def reset(self) -> None:
        for n in self.joints:
            self.u[n] = 0.0
            self._last[n] = None

    def reanchor(self, q_ref: dict) -> None:
        """The reference jumped to q_ref WITHOUT the arm travelling there (park / guard hold start at the measured pose,
        a new control mode): the next update counts travel from q_ref on. u (the friction side) is not changed, so the
        friction term is continuous across the jump. Joints without a value in q_ref are left as they are."""
        for n in self.joints:
            q = q_ref.get(n)
            if q is not None:
                self._last[n] = q

    def fade(self, dt: float, tau_s: float) -> None:
        """u -> 0 with time constant tau_s over dt seconds (dt clamped to 0 .. DT_MAX_S as in SlowObserver.update):
        for a hold whose reference does not move (guard hold), so the held arm ends with no friction term."""
        if not (math.isfinite(tau_s) and tau_s > 0.0):
            raise ValueError(f"fade time constant {tau_s!r}")
        k = math.exp(-min(max(float(dt), 0.0), DT_MAX_S) / tau_s)
        for n in self.joints:
            self.u[n] *= k

    def level(self, n: str, load_nm: float) -> float:
        """The largest |torque| this law can add for joint n at this gravity load (the pre-flight's worst case)."""
        p = self.joints[n]
        return p["eta"] * (p["f0_nm"] + p["mu"] * abs(load_nm))

    def update(self, q_ref: dict, load_nm: dict) -> dict:
        """Call once per command cycle with the reference position about to be sent and the gravity feed-forward of
        each joint (Nm). Returns {joint: friction feed-forward, Nm} for the joints of the model."""
        out = {}
        for n, p in self.joints.items():
            q = q_ref.get(n)
            if q is not None:
                last = self._last[n]
                self._last[n] = q
                dq = 0.0 if last is None else q - last
                if dq != 0.0:
                    s = math.copysign(1.0, dq)
                    self.u[n] = s - (s - self.u[n]) * math.exp(-abs(dq) / p["z0_rad"])
            out[n] = self.level(n, load_nm.get(n, 0.0)) * self.u[n]
        return out


class SlowObserver:
    def __init__(self, joints: dict, freeze_after_s: float, decay_s: float) -> None:
        """joints: {name: {bw_hz, clamp_nm}} as load_observer returns it."""
        self.joints = {n: dict(p) for n, p in joints.items()}
        self.freeze_after_s = float(freeze_after_s)
        self.decay_s = float(decay_s)
        self.ff = {n: 0.0 for n in self.joints}
        self.still_s = 0.0
        self.n_blocked = {n: 0 for n in self.joints}         # cycles in which no_push held the value back

    def reset(self) -> None:
        for n in self.joints:
            self.ff[n] = 0.0
        self.still_s = 0.0

    @property
    def frozen(self) -> bool:
        return self.still_s > self.freeze_after_s

    def update(self, q_ref: dict, q_meas: dict, kp: dict, dt: float, ref_moving: bool, mode: str = "run",
               no_push: Optional[dict] = None) -> dict:
        """Call once per command cycle. q_meas: the latest measured positions (a joint without one is left as it is).
        kp: the position gain sent to each motor. dt: seconds since the previous call. ref_moving: True while any
        joint's reference velocity is non-zero. mode: "run" (correct), "hold" (keep the value), "decay" (fade to 0
        with time constant decay_s; for park and guard hold). no_push (anti-windup, "run" only): {joint: +1 or -1}
        for the joints whose total feed-forward was trimmed at the cap on that side; their value does not move further
        toward that side this update (a step back toward 0 / the other side is taken as usual). Returns {joint:
        feed-forward correction, Nm}."""
        dt = min(max(float(dt), 0.0), DT_MAX_S)
        if mode == "decay":
            k = math.exp(-dt / self.decay_s)
            for n in self.joints:
                self.ff[n] *= k
        elif mode == "run":
            self.still_s = 0.0 if ref_moving else self.still_s + dt
            if not self.frozen:
                for n, p in self.joints.items():
                    if q_ref.get(n) is None or q_meas.get(n) is None or n not in kp:
                        continue
                    a = 1.0 - math.exp(-2.0 * math.pi * p["bw_hz"] * dt)
                    step = a * kp[n] * (q_ref[n] - q_meas[n])
                    side = no_push.get(n, 0.0) if no_push else 0.0
                    if side and step * side > 0.0:              # would deepen the trim at the cap: hold it back
                        self.n_blocked[n] += 1
                        continue
                    v = self.ff[n] + step
                    self.ff[n] = max(-p["clamp_nm"], min(p["clamp_nm"], v))
        elif mode != "hold":
            raise ValueError(f"mode {mode!r}")
        return dict(self.ff)
