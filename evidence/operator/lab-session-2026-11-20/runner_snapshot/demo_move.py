#!/usr/bin/env python3
"""demo_move.py: a multi-waypoint, all-joint "show" move with the 2026-10-17 tuned gains (operator workspace only).

Every motor is enabled and follows a joint-space min-jerk path through the waypoints of a choreography, then
returns to the measured start (the folded rest) and everything is disabled. Feed-forward = URDF gravity
(gravity.py) x TUNED scale + Coulomb friction along the commanded velocity, as in first_move_j1.py.

Before anything is enabled the whole path is checked: URDF limits, planned peak speed per joint, and table
clearance (gripper_link z, forward kinematics every 0.05 s).

Abort handling (the arm may be raised, so it must not simply drop):
  - controllable faults (tracking, torque, velocity, a held position slipping, Ctrl-C): PARK = a slow min-jerk
    return from the measured pose to the start pose with the same gains, then disable all. A second Ctrl-C, a bus
    error or a lost motor during the park disables immediately.
  - uncontrollable faults (bus error, stale feedback, a motor fault status): hold 0.5 s if possible, disable all.
  - the park (and the hold after a guard fault) keeps the feed-forward fade-in where it was at the abort: an abort in
    the first second after enabling never steps J3 from 1x to the full 2.5x URDF gravity.
  - a Ctrl-C before anything is enabled (bus pre-check, path check, guard pre-flight) = refuse: nothing is enabled.
The 24 V switch is still the e-stop: cutting it while the arm is raised DROPS the arm.

arm_guard (2026-10-21; ~/Projects/rebot_crack_vision/packages/arm_guard, docs/motion/ARM_GUARD.md):
  - a real run refuses to start unless the guard is active on motorbridge with an approved config;
  - before anything is enabled, every command of the run is checked offline against the guard's rules (its
    startup check, joint windows, speed and stopping distance, gains, keep-out): a run the guard would stop is
    refused up front instead of stopping half-way;
  - if the guard faults anyway, it has already sent a hold and latched. This script then never parks past it or
    disables on its own (the arm may be raised): it keeps the arm holding and waits for the operator. Ctrl-C (or
    "stop" in run-trajectory.sh / basic-demo.sh) = reset the guard (logged) and PARK slowly to the fold; Ctrl-C
    again during the park = switch off now.
  - with --wait-go FILE, a file DEMO_OFF next to it ("off" in run-trajectory.sh) = switch everything off NOW, at any
    point after enabling (also from that hold, e.g. when every park attempt faults again). The arm drops if raised:
    support it first. A stale DEMO_OFF is removed before anything is enabled.

--gravity-model FILE (2026-10-29, per run, default off): the feed-forward gravity comes from a fitted model instead of
URDF x the tuned scales. FILE is a crackvision.gravity_model/1 file (the repo's config/robot/gravity_model.yaml, from
tools/fit_gravity_model.py): extra point masses (link, xyz, kg) for gravity.GravityModel(extra=...), the sha256 of the
URDF they were fitted on (refused unless it is model/reBot_B601_DM_with_gripper.urdf here), and the gravity scale to use
with it per joint (1.0 for J2-J6). The part above the plain URDF fades in over the first second as before; the caps and
the arm_guard pre-flight are unchanged. The Coulomb friction term is reduced where gravity + friction would pass the
feed-forward cap (it stays 0.05 Nm inside it; gravity alone over the cap still stops the run). File and sha256 go into
the run summary.

--friction jN=X[,jM=Y] (2026-10-29, per run, default off): the Coulomb friction feed-forward of those joints is X Nm
(0..first_move_j1.FRICTION_MAX_NM, joints j1-j6) for this run instead of first_move_j1.TUNED's value (J4: 0.5 Nm, which
the show-run logs say over-compensates J4's real ~0.18 Nm; docs/motion/J4_TUNING.md in the repo). It enters the
feed-forward exactly where the tuned value does (with or without --gravity-model, so also the trim at the caps), the
arm_guard pre-flight sees it, and the caps are unchanged. The summary records "friction" as used and
"friction_override"; the defaults are restored after the run.

--friction-model FILE (2026-11-17, per run, default off; needs --gravity-model): a crackvision.friction_model/1 file
(ff_laws.load_friction_model; docs/motion/CONTROL_RESEARCH_2026-11-17.md in the repo). For each joint in it the Coulomb
term FRICTION x tanh(v_ref / eps) is replaced by ff_laws.DahlFriction: switched by the reference DISPLACEMENT (it turns
over within a few z0_rad of reference travel after a reversal, at any speed, and keeps its value while the reference
stands still), level eta x (f0 + mu x |gravity feed-forward|). Its state is advanced once per command cycle in every
mode with the reference about to be sent (0 and not advanced at enable). Joints not in the file keep the tanh term.
Refused: without --gravity-model, or with --friction naming a joint of the file.

--observer FILE (2026-11-17, per run, default off; needs --gravity-model): a crackvision.ff_observer/1 file
(ff_laws.load_observer). ff_laws.SlowObserver adds a slow (<= 0.5 Hz), clamped correction kp x (q_ref - q_meas) per
joint of the file: "run" in path / chain_hold / final_hold (frozen after freeze_after_s of standstill), "hold" in settle
/ to_zero / wait_go, "decay" in park and the guard hold.

Both laws: the friction + observer terms give way at the cap exactly as the Coulomb term does with --gravity-model (the
total stays FF_LIMIT_MARGIN_NM inside it; gravity + bias alone over the cap still aborts / is refused). The pre-flight
(gravity margin, arm_guard pre-flight, --chain checks) evaluates the largest feed-forward they can add (friction at its
level and the observer at its clamp, in the sign that makes |ff| largest, then that trim) and never touches the control
loop's law state. File, sha256 and values go into the run summary.

Audit fixes (2026-11-18.3, laws on only; without the flags nothing changes):
- The friction state never counts a jump of the reference that the arm did not travel: at every change of control
  mode (park and guard hold start at the MEASURED pose; settle / zeroing / wait / path / chain hold / return / park /
  guard hold, also after a guard reset) ff_laws.DahlFriction.reanchor keeps the friction side and starts counting from
  the new reference, so the friction term is continuous across stops, aborts and guard faults. In a guard hold (the
  reference does not move) it fades to 0 with the observer's decay_s (DAHL_HOLD_DECAY_S without --observer); a park
  continues from the (continuous) value and follows its own travel.
- With --trace-correction the friction model follows the UNCORRECTED plan (tracker jitter does not flip it); the
  observer keeps the command actually sent.
- Observer anti-windup: a joint whose friction + observer term was trimmed at the cap in the previous cycle does not
  integrate further toward that side (it may unwind).
- A law (or the trace-correction hook) that raises: logged, dropped for the rest of the run, the feed-forward is the
  default one (gravity model + the flat friction term, same trim at the cap) and the run aborts to a normal park.
- Pre-flight report: gravity_margin_nm is the gravity-only margin as before; worst_case_total_margin_nm (laws on) is
  the margin of the worst-case total. The refusal rule is unchanged.

Every run (2026-11-17) also writes <base>.aux.csv, at most one row per second: t_s, mode, per joint the motor
temperatures t_mos / t_rotor, the observer correction (obs_ff) and the friction state (dahl_u) when in use; the summary
gets per-joint start / max / end temperatures. A write error there only stops the side file.

--trace-correction FILE (2026-11-18, per run, default off; needs --chain): a crackvision.trace_correction/1 file
(trace_correction.load_config: corridor for c / h in mm, rate, hold / decay times, per-joint offset bound, poll rate;
hard limits in code |c| <= 6, 0 <= h <= 8 mm, rate <= 5 mm/s, offset <= 60 mrad). A chain segment that carries a
"trace_correction" basis (rad/mm per joint at each point, from the repo) is checked as today and in addition over the
whole allowed envelope (trace_correction.py + tc_envelope: offset bound, limits and planned speed at the box corners
every CHECK_DT, floor and the guard's rules at the corners every TC_GEOM_DT, gravity margin + a slope bound); then,
while it plays, <chain dir>/trace_correction.json is polled (<= 20 Hz, bounded, never trusted) and the command sent is
q_ref + c x Bc + h x Bh (the basis interpolated like the reference), with its own velocity added. c / h follow the
clamped target at the rate limit, hold when the commands stop, return to 0 later; 0 outside the window, and out of the
command in holds, park, guard hold and after any abort. The corrected command is what the guard, the feed-forward laws,
the tracking abort, the CSV ref columns and --state-file see; <base>.tc.csv logs the uncorrected reference and c / h
every cycle of such a segment. Without the flag the basis is never read and the command stream is unchanged.

--trajectory FILE runs a crackvision.joint_trajectory/1 file (the repo's planner output, joint1..joint6) instead of
a choreography: after the zeroing and the second go, a min-jerk approach from the fold to its first point, the
trajectory itself (a monotone cubic through its points: no overshoot between points, at rest at both ends), a
min-jerk return to the fold, then everything is disabled. The gripper holds at 0. Needs --wait-go.

Usage (operator's go given in chat):
  env -u PYTHONPATH ~/miniconda3/envs/rebot/bin/python demo_move.py --operator-go "go" [--choreo wave]
  ... --trajectory FILE --wait-go runs/DEMO_GO [--slow 2]      (run-trajectory.sh wraps this)
  ... --simulate [--guard-sim]   (fakebus, simulated time; --guard-sim puts the real guard config in front of it)
"""
from __future__ import annotations

import argparse
import csv
import hashlib
import itertools
import json
import math
import os
import signal
import sys
import time
from pathlib import Path
from typing import Any, Optional

import ff_laws
import first_move_j1 as fm
import gravity
import trace_correction as tcm

SCRIPT_VERSION = "2026-11-18.3"   # audit fixes, laws on only (default stream unchanged): the friction model never counts a reference jump the arm did not travel (re-anchored at every mode change: park / guard hold start at the measured pose) and fades in a guard hold; with --trace-correction it follows the uncorrected plan; observer anti-windup at the cap trim; a failing law / trace-correction hook is dropped and the run parks with the default feed-forward; validate_command never raises (huge ints); strict top-level keys in the law files; pre-flight reports the gravity-only margin and the worst-case total separately; 2026-11-18.2: --trace-correction envelope: distinct corners only (2 for cross-track only), one guard tick when the velocity range is one value, no plain-URDF gravity for a structurally zero joint (exact duplicates only); 2026-11-18.1: + --trace-correction (bounded live trace correction for --chain segments that carry a basis: strict config, envelope pre-flight, polled command file, clamp / rate / hold / decay, zero on hold / park / abort; <base>.tc.csv; state-file key); default command stream and run CSV unchanged; 2026-11-17.1: + --friction-model (Dahl friction feed-forward) / --observer (slow clamped disturbance observer), per run, need --gravity-model, pre-flighted at their limits; + <base>.aux.csv motor temperatures on every run; default command stream and run CSV unchanged; 2026-11-11.2: chain review fixes: the return to the fold is guard-pre-flighted, a segment check times out after 30 s (= refused), chain_played/chain_refused published; 2026-11-11.1: + --chain DIR: one enabled session, segments appended while holding (each checked like a run: path, return to the fold, arm_guard pre-flight); default unchanged; 2026-10-29.4: audit-2 fixes: Ctrl-C before enabling = refuse (nothing enabled); park/guard hold keep the feed-forward fade of the abort (no 1x -> 2.5x J3 step in the first second); a stream gap while holding after a guard fault warns and keeps holding (default command stream unchanged); 2026-10-29.3: audit fixes: summary path_kinds; park/guard-hold clamp the feed-forward at the cap instead of zeroing it; pre-flight checks gravity at the reference +-0.05 rad on J2-J4; --gravity-model trims the Coulomb term up to the cap; guard hold clamped to the limits (default command stream unchanged); 2026-10-29.2: --friction (per-run Coulomb feed-forward override, j1-j6, 0..3 Nm; default unchanged); 2026-10-29.1: --gravity-model (per-run fitted gravity: crackvision.gravity_model/1 file, URDF sha256 checked; default unchanged); 2026-10-25.1: --ff-bias (per-run feed-forward offset, path only); 2026-10-23.1: --state-file; 2026-10-22.1: --gains (per-run override); 2026-10-21.1: arm_guard pre-flight / fault handling, --trajectory
NAMES = [n for n, *_ in fm.MOTORS]
GAINS = {n: fm.TUNED[n][:2] for n in fm.TUNED} | {"j7": (40.0, 0.5)}
GRAV_SCALE = {n: fm.TUNED[n][2] for n in fm.TUNED} | {"j7": 0.0}
FRICTION = {n: fm.TUNED[n][3] for n in fm.TUNED} | {"j7": 0.0}
PLAN_VEL_MAX = {"4340P": 0.60, "4310": 1.20}      # planned peak speed per joint, rad/s (refused above); was 0.4/0.8
VEL_ABORT = {"4340P": 1.00, "4310": 1.60}         # measured |vel| abort (DM4310 readings spike single samples)
# 2026-10-17 operator: J1 "facing the audience" = -3.765 rad as read after the operator turned it by hand
# (beyond the URDF's +-2.8). The demo may use J1 down to -3.9; everything else keeps the URDF limits.
AUDIENCE_J1 = -3.76
LIMITS = dict(fm.URDF_LIMITS) | {"j1": (-3.9, 2.8)}
SPEED = 1.0   # --speed: every choreography duration / SPEED; planned-speed caps and velocity aborts x SPEED
SPEED_MAX = 2.0
EXIT_J1_UNKNOWN = 4   # --j1-ref-file: J1 matches neither forward nor audience -> re-reference by hand


def plan_cap(model: str) -> float:
    return PLAN_VEL_MAX[model] * SPEED


def vel_abort(model: str) -> float:
    return VEL_ABORT[model] * SPEED


# --j1-here-is-zero (2026-10-18): after a power cycle J1 read +3.03 instead of -3.77, so J1's multi-turn position is
# not trusted across power cycles. The operator turns J1 by hand to the original forward direction; its reading
# there becomes J1's zero for this run (software offset; the motor's stored zero is never touched).
J1_OFFSET = 0.0
J2_DROOP_MAX = 0.45   # with the flag: J2 may start drooped (+) below the fold by this much; the zeroing lifts it


J2_ALLOW_DROOP = False


def limits(n: str) -> tuple[float, float]:
    lo, hi = LIMITS[n]
    if n == "j2" and J2_ALLOW_DROOP:
        hi = J2_DROOP_MAX     # J2 may sit drooped below the fold at the start; the zeroing lifts it to 0
    return (lo + J1_OFFSET, hi + J1_OFFSET) if n == "j1" else (lo, hi)


AUTO = None   # segment duration computed from the speed caps (90 %)
TRACK_ABORT_RAD = 0.10
PARK_TRACK_ABORT_RAD = 0.25
PARK_SPEED = 0.25                                 # rad/s planned peak while parking
TABLE_Z_MIN = 0.045                               # gripper_link origin above the base plane, m (2026-11-15 operator: was 0.07; = arm_guard.toml floor)
START_TOL_RAD = {"j7": 0.40}                      # gripper may start part-open (it rests near -0.2)
START_TOL_DEFAULT = 0.10                          # every other joint must start within this of 0 (the fold)
SETTLE_S = 1.0                                    # hold at start while the extra gravity fades in
FINAL_HOLD_S = 1.0
LOOP_HZ = 200.0
STALE_S = 0.20
STALL_S = 0.05
MAX_WAIT_S = 300.0     # --wait-go: no go within this -> disable all (the arm is at zero = its folded rest)
CHAIN_WAIT_S = 90.0    # --chain: holding a segment's end this long with no next segment -> return to the fold, off
CHAIN_JOIN_TOL = 0.03  # --chain: a segment's first point must be this close (rad, every joint) to the pose held now
CHAIN_POLL_S = 0.05    # --chain: how often the chain directory is looked at while holding
CHAIN_CHECK_TIMEOUT_S = 30.0   # --chain: a segment check that takes longer is a refusal (the hold goes on)

S = "start"   # a waypoint value meaning "the measured start position of that joint"
# (duration_s, {joint: absolute target rad or S}); joints not named keep their previous target.
Z = {n: 0.0 for n in ("j2", "j3", "j4", "j5", "j6", "j7")}
CHOREOS = {
    "show": [   # 2026-10-17: turn to the audience, then a faster, longer routine; ends folded, facing them
        (AUTO, {"j1": AUDIENCE_J1}),                                  # turn to face the audience (folded)
        (4.0, {"j2": -0.6, "j3": -1.2}),                              # rise
        (0.5, {}),
        (2.5, {"j1": AUDIENCE_J1 + 0.4, "j5": 0.5}),                  # look left
        (3.5, {"j1": AUDIENCE_J1 - 0.1, "j5": -0.6}),                 # look right (wrist; the base stays >= -3.9)
        (2.0, {"j1": AUDIENCE_J1, "j5": 0.0}),                        # face them
        (2.0, {"j4": 0.6}),                                           # nod
        (2.5, {"j6": 1.5, "j7": -1.0}),                               # roll + open
        (5.0, {"j6": -1.5, "j7": 0.0}),                               # roll the other way + close
        (2.5, {"j6": 0.0, "j4": 0.0}),
        (1.0, {"j5": 0.5}), (1.6, {"j5": -0.5}), (1.6, {"j5": 0.5}), (1.6, {"j5": -0.5}), (1.0, {"j5": 0.0}),  # wave
        (1.6, {"j7": -1.0}), (1.6, {"j7": 0.0}), (1.6, {"j7": -1.0}), (1.6, {"j7": 0.0}),                    # snap x2
        (3.0, {"j2": -0.8, "j3": -1.6, "j4": 0.5}),                   # reach up
        (0.8, {}),
        (3.0, {"j2": -0.6, "j3": -1.2, "j4": 0.0}),
        (5.0, dict(Z)),                                               # fold down, still facing the audience
    ],
    "wave": [
        (6.0, {"j2": -0.6, "j3": -1.2}),                      # rise out of the fold
        (1.0, {}),
        (4.0, {"j1": 0.5, "j5": 0.5}),                        # look left
        (1.0, {}),
        (6.0, {"j1": -0.5, "j5": -0.5}),                      # sweep right
        (1.0, {}),
        (4.0, {"j1": 0.0, "j5": 0.0, "j4": 0.4}),             # centre, nod the wrist
        (3.0, {"j6": 1.0, "j7": -1.0}),                       # roll the hand, open the gripper
        (4.0, {"j6": 0.0, "j7": S}),                          # roll back, close
        (2.0, {"j4": 0.0}),
        (6.0, {n: S for n in NAMES}),                         # back to the folded rest
    ],
}


def min_jerk(q0: float, q1: float, T: float, t: float) -> tuple[float, float]:
    s = max(0.0, min(1.0, t / T))
    return q0 + (q1 - q0) * (10 * s**3 - 15 * s**4 + 6 * s**5), (q1 - q0) * (30 * s**2 - 60 * s**3 + 30 * s**4) / T


class Path_:
    """Piecewise min-jerk joint path through absolute waypoints."""

    def __init__(self, start: dict[str, float], choreo: list, j1_offset: bool = True) -> None:
        """Choreography values for J1 are relative to J1_OFFSET; pass j1_offset=False for absolute targets."""
        self.segs: list[tuple[float, float, dict, dict]] = []   # (t0, T, q_from, q_to)
        q, t = dict(start), 0.0
        for T, wp in choreo:
            q_to = dict(q)
            for n, v in wp.items():
                q_to[n] = start[n] if v == S else float(v) + (J1_OFFSET if n == "j1" and j1_offset else 0.0)
            if T is AUTO:
                T = max(2.0, max(1.875 * abs(q_to[n] - q[n]) / (0.9 * plan_cap(fm.MODEL_OF[n])) for n in q))
            self.segs.append((t, T, dict(q), q_to))
            q, t = q_to, t + T
        self.duration = t
        self.end = q

    def at(self, t: float) -> tuple[int, dict[str, float], dict[str, float]]:
        for k, (t0, T, qa, qb) in enumerate(self.segs):
            if t < t0 + T:
                qv = {n: min_jerk(qa[n], qb[n], T, t - t0) for n in qa}
                return k, {n: v[0] for n, v in qv.items()}, {n: v[1] for n, v in qv.items()}
        return len(self.segs), dict(self.end), {n: 0.0 for n in self.end}


TRAJ_SCHEMA = "crackvision.joint_trajectory/1"
STATE_PERIOD_S = 0.05                             # --state-file publishing period
TRAJ_JOINTS = ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6"]
CHECK_DT = 0.005                                  # sampling step of the trajectory path check


def load_trajectory(path: str) -> tuple[dict, list[float], list[dict[str, float]]]:
    """Read and validate a crackvision.joint_trajectory/1 file. Returns (header, times, [{j1..j6: rad}])."""
    raw = Path(path).expanduser().read_bytes()
    d = json.loads(raw)
    if d.get("schema") != TRAJ_SCHEMA:
        raise ValueError(f"schema {d.get('schema')!r} != {TRAJ_SCHEMA!r}")
    if d.get("joint_names") != TRAJ_JOINTS:
        raise ValueError(f"joint_names {d.get('joint_names')} != {TRAJ_JOINTS}")
    pts = d.get("points") or []
    if len(pts) < 2:
        raise ValueError("needs at least 2 points")
    times, qs = [], []
    for k, pt in enumerate(pts):
        t, pos = pt.get("t_s"), pt.get("positions")
        if not (isinstance(t, (int, float)) and math.isfinite(t)) or not (isinstance(pos, list) and len(pos) == 6
                                                                           and all(isinstance(x, (int, float)) and
                                                                                   math.isfinite(x) for x in pos)):
            raise ValueError(f"point {k}: needs finite t_s and 6 finite positions")
        if (k == 0 and t != 0) or (k > 0 and t <= times[-1]):
            raise ValueError(f"point {k}: t_s must start at 0 and strictly increase")
        times.append(float(t))
        qs.append({f"j{i + 1}": float(x) for i, x in enumerate(pos)})
    header = {k: v for k, v in d.items() if k != "points"} | {"path": str(Path(path).expanduser().resolve()),
                                                               "sha256": hashlib.sha256(raw).hexdigest(),
                                                               "n_points": len(pts)}
    return header, times, qs


def pchip_slopes(t: list[float], y: list[float]) -> list[float]:
    """Monotone cubic (Fritsch-Carlson / PCHIP) slopes, zero at both ends: the curve never overshoots between two
    points, so a trajectory whose points are inside the limits stays inside them."""
    n = len(t)
    h = [t[i + 1] - t[i] for i in range(n - 1)]
    d = [(y[i + 1] - y[i]) / h[i] for i in range(n - 1)]
    m = [0.0] * n
    for i in range(1, n - 1):
        if d[i - 1] * d[i] > 0:
            w1, w2 = 2 * h[i] + h[i - 1], h[i] + 2 * h[i - 1]
            m[i] = (w1 + w2) / (w1 / d[i - 1] + w2 / d[i])
    return m


def hermite(y0: float, y1: float, m0: float, m1: float, h: float, s: float) -> tuple[float, float]:
    s2, s3 = s * s, s * s * s
    q = (2 * s3 - 3 * s2 + 1) * y0 + (s3 - 2 * s2 + s) * h * m0 + (-2 * s3 + 3 * s2) * y1 + (s3 - s2) * h * m1
    v = ((6 * s2 - 6 * s) * y0 + (3 * s2 - 4 * s + 1) * h * m0 + (-6 * s2 + 6 * s) * y1 + (3 * s2 - 2 * s) * h * m1) / h
    return q, v


class TrajPath:
    """approach (min-jerk, start -> first point) + the trajectory (monotone cubic) + return (min-jerk, last point ->
    start). Same interface as Path_: segs [(t0, T, q_from, q_to)] (one per piece, for logging), duration, end, at()."""

    def __init__(self, start: dict[str, float], times: list[float], qs: list[dict[str, float]], slow: float,
                 ret: bool = True) -> None:
        """ret=False (--chain): no return piece; the path ends (and holds) at its last point."""
        def auto(qa: dict, qb: dict) -> float:
            moves = [1.875 * abs(qb[n] - qa[n]) / (0.9 * plan_cap(fm.MODEL_OF[n])) for n in qa]
            return 0.0 if max(abs(qb[n] - qa[n]) for n in qa) < 1e-4 else max(2.0, max(moves)) * slow

        full = [dict(start) | q for q in qs]          # the gripper (and anything not in the file) keeps its start
        for q in full:
            q["j1"] += J1_OFFSET                       # file angles are physical; J1 runs relative to its reference
        self.times = [t * slow for t in times]
        self.points = full
        self.slopes = {n: pchip_slopes(self.times, [q[n] for q in full]) for n in start}
        pieces = [("approach", auto(start, full[0]), start, full[0]),
                  ("trajectory", self.times[-1], full[0], full[-1]),
                  ("return", auto(full[-1], start) if ret else 0.0, full[-1], dict(start))]
        self.segs, self.kinds, t = [], [], 0.0
        for kind, T, qa, qb in pieces:
            if T > 0:
                self.segs.append((t, T, dict(qa), dict(qb)))
                self.kinds.append(kind)
                t += T
        self.duration = t
        self.end = dict(start) if ret else dict(full[-1])

    def at(self, t: float) -> tuple[int, dict[str, float], dict[str, float]]:
        for k, (t0, T, qa, qb) in enumerate(self.segs):
            if t < t0 + T:
                if self.kinds[k] != "trajectory":
                    qv = {n: min_jerk(qa[n], qb[n], T, t - t0) for n in qa}
                    return k, {n: v[0] for n, v in qv.items()}, {n: v[1] for n, v in qv.items()}
                tau = t - t0
                i = max(0, min(len(self.times) - 2, next(i for i in range(len(self.times) - 1)
                                                          if tau < self.times[i + 1])))
                h = self.times[i + 1] - self.times[i]
                s = (tau - self.times[i]) / h
                q, v = {}, {}
                for n in qa:
                    q[n], v[n] = hermite(self.points[i][n], self.points[i + 1][n], self.slopes[n][i],
                                         self.slopes[n][i + 1], h, s)
                return k, q, v
        return len(self.segs), dict(self.end), {n: 0.0 for n in self.end}


def check_path_sampled(path, gm: gravity.GravityModel, start: dict[str, float]) -> list[str]:
    """check_path for any path: limits and planned speed sampled every CHECK_DT, table clearance every 0.05 s."""
    import threading
    problems, seen = [], set()
    t, next_z = 0.0, 0.0
    yield_gil = threading.current_thread() is not threading.main_thread()   # the --chain check thread
    k = 0
    while t <= path.duration + 1e-9:
        k += 1
        if yield_gil and k % 50 == 0:
            time.sleep(0.0005)
        _, q, v = path.at(t)
        for n in NAMES:
            lo, hi = limits(n)
            at_rest = abs(q[n] - start[n]) < 1e-9 and lo - START_LIMIT_MARGIN <= q[n] <= hi + START_LIMIT_MARGIN
            if not (lo <= q[n] <= hi or at_rest) and (n, "lim") not in seen:
                seen.add((n, "lim"))
                problems.append(f"t={t:.2f} s: {n} {q[n]:+.3f} outside URDF [{lo}, {hi}]")
            vmax = plan_cap(fm.MODEL_OF[n])
            if abs(v[n]) > vmax + 1e-9 and (n, "vel") not in seen:
                seen.add((n, "vel"))
                problems.append(f"t={t:.2f} s: {n} peak {abs(v[n]):.2f} rad/s > {vmax} (slow it down: --slow)")
        if t >= next_z:
            z = gripper_z(gm, q)
            if z < TABLE_Z_MIN and "z" not in seen:
                seen.add("z")
                problems.append(f"t={t:.2f} s: gripper_link z {z:.3f} m < {TABLE_Z_MIN} (table)")
            next_z += 0.05
        t += CHECK_DT
    return problems


def gripper_z(gm: gravity.GravityModel, q: dict[str, float]) -> float:
    urdf_q = {gravity.ARM_JOINTS[k]: v for k, v in q.items() if k in gravity.ARM_JOINTS}
    T = {gm.base: [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]}
    for name, typ, p, c, org, ax in gm.order:
        Tj = gravity._mm(T[p], org)
        if typ in ("revolute", "continuous"):
            Tj = gravity._mm(Tj, gravity._axis_rot(ax, urdf_q.get(name, 0.0)))
        T[c] = Tj
    return T["gripper_link"][2][3]


START_LIMIT_MARGIN = 0.03   # a return to the measured rest may sit this far past a URDF limit (j2 rests at +0.002)


def check_path(path: Path_, gm: gravity.GravityModel, start: dict[str, float]) -> list[str]:
    problems = []
    for k, (t0, T, qa, qb) in enumerate(path.segs):
        for n in NAMES:
            lo, hi = limits(n)
            at_rest = qb[n] == start[n] and lo - START_LIMIT_MARGIN <= qb[n] <= hi + START_LIMIT_MARGIN
            if not (lo <= qb[n] <= hi or at_rest):
                problems.append(f"segment {k}: {n} target {qb[n]:+.3f} outside URDF [{lo}, {hi}]")
            peak = 1.875 * abs(qb[n] - qa[n]) / T
            vmax = plan_cap(fm.MODEL_OF[n])
            if peak > vmax:
                problems.append(f"segment {k}: {n} peak {peak:.2f} rad/s > {vmax}")
    t = 0.0
    zmin_seen = math.inf
    while t <= path.duration:
        z = gripper_z(gm, path.at(t)[1])
        zmin_seen = min(zmin_seen, z)
        if z < TABLE_Z_MIN:
            problems.append(f"t={t:.2f} s: gripper_link z {z:.3f} m < {TABLE_Z_MIN} (table)")
            break
        t += 0.05
    return problems


def parse_gains(spec: str) -> dict[str, tuple[float, float]]:
    """'j2=100/4,j3=80/4' -> {'j2': (100.0, 4.0), 'j3': (80.0, 4.0)}, within this script's caps."""
    out = {}
    for item in spec.split(","):
        try:
            name, val = item.strip().split("=")
            kp_s, kd_s = val.split("/")
            kp, kd = float(kp_s), float(kd_s)
        except ValueError:
            raise ValueError(f"{item!r}: expected joint=kp/kd, e.g. j2=100/4") from None
        if name not in GAINS:
            raise ValueError(f"{name!r} is not one of {sorted(GAINS)}")
        if not (0.0 < kp <= fm.KP_MAX and 0.0 <= kd <= fm.KD_MAX):
            raise ValueError(f"{name}: kp {kp:g} / kd {kd:g} outside kp (0, {fm.KP_MAX:g}], kd [0, {fm.KD_MAX:g}]")
        out[name] = (kp, kd)
    return out


class DemoMotor:
    """enable/disable/reads and send_mit within this script's gain and feed-forward caps. No register writes."""
    _ALLOWED = ("request_feedback", "get_state", "get_register_u32", "get_register_f32", "enable", "disable")

    def __init__(self, name: str, motor: Any) -> None:
        object.__setattr__(self, "name", name)
        object.__setattr__(self, "_m", motor)

    def send_mit(self, pos: float, vel: float, kp: float, kd: float, tau: float) -> None:
        if (kp, kd) != GAINS[self.name]:
            raise PermissionError(f"{self.name}: gains {kp}/{kd} != {GAINS[self.name]}")
        if not abs(tau) <= fm.FF_CAP_BY_MODEL[fm.MODEL_OF[self.name]]:
            raise PermissionError(f"{self.name}: |tau_ff| {tau:.2f} over cap")
        lo, hi = limits(self.name)
        if not (math.isfinite(pos) and math.isfinite(vel) and lo - START_LIMIT_MARGIN <= pos <= hi + START_LIMIT_MARGIN):
            raise PermissionError(f"{self.name}: target {pos} outside URDF range")
        self._m.send_mit(float(pos), float(vel), float(kp), float(kd), float(tau))

    def __getattr__(self, attr: str) -> Any:
        if attr in DemoMotor._ALLOWED:
            return getattr(self._m, attr)
        raise PermissionError(f"{self.name}: '{attr}' is not allowed")

    def __setattr__(self, attr: str, value: Any) -> None:
        raise PermissionError("DemoMotor is immutable")


class Abort(Exception):
    def __init__(self, trigger: str, detail: str, controllable: bool) -> None:
        super().__init__(f"{trigger}: {detail}")
        self.trigger, self.detail, self.controllable = trigger, detail, controllable


# ---- arm_guard --------------------------------------------------------------------------------------------------
GUARD = None                  # the arm_guard Guard in front of the motors for this run (real, or --guard-sim)
GUARD_ERRORS: tuple = ()      # (arm_guard.GuardError,) once the guard is in place


def guard_missing() -> str:
    """'' if motorbridge in this process is patched by arm_guard with an approved config, else why not."""
    try:
        import arm_guard
    except Exception as e:  # noqa: BLE001
        return f"arm_guard is not importable ({e!r}); install its hook: python -m arm_guard install-hook"
    core = sys.modules.get("motorbridge.core")
    if core is None or not (getattr(core.Motor, "_arm_guard_patched", False)
                            and getattr(core.Controller, "_arm_guard_patched", False)):
        return "motorbridge is not patched by arm_guard in this interpreter (python -m arm_guard hook-status)"
    g = arm_guard.guard()
    if g.cfg is None:
        return f"arm_guard has no approved config, it would refuse all motion: {g.config_error}"
    return ""


def guarded_fakebus(bus, out_dir: Path):
    """--guard-sim: the real guard (repo config, approval checked) patched onto fakebus classes, on simulated time.
    Returns (guard, controller factory). Locks and events go to out_dir, never to the real ones."""
    from arm_guard import config as agc, runtime as agr
    from arm_guard.patch import patch
    cfg = agc.load()
    agr.LOCK_DIR = Path(out_dir) / "guard_locks_SIM"
    agr.EVENT_LOG = Path(out_dir) / "guard_events_SIM.jsonl"
    g = agr.Guard(cfg, clock=bus.clock, sleep=bus.clock.sleep)

    class SimMotor(fakebus_mod().FakeMotor):
        pass

    class SimController(fakebus_mod().FakeController):
        def __init__(self, channel: str, fbus) -> None:
            super().__init__(fbus)

        def add_damiao_motor(self, motor_id: int, feedback_id: int, model: str):
            base = fakebus_mod().FakeController.add_damiao_motor(self, motor_id, feedback_id, model)
            m = SimMotor(self, base._sim)
            self.motors[base._sim.name] = m
            return m

    patch(SimController, SimMotor, g)

    def factory(port: str, baud: int):
        bus.calls.append(("ctrl", "from_dm_serial", (port, baud)))
        bus.controller = SimController(port, bus)
        return bus.controller
    return g, factory


def fakebus_mod():
    import fakebus
    return fakebus


FF_BIAS: dict[str, float] = {}      # --ff-bias: extra feed-forward torque per joint, Nm (this run only)
FF_BIAS_MAX_NM = 2.0                # |bias| cap: a constant correction for the gravity model, never a drive
FF_BIAS_RAMP_S = 1.0                # fades in over the first and out over the last second of the path


def parse_ff_bias(spec: str) -> dict[str, float]:
    """'j2=1.4,j3=-0.9' -> {'j2': 1.4, 'j3': -0.9} (Nm, |bias| <= FF_BIAS_MAX_NM, arm joints j1..j6)."""
    out = {}
    for item in spec.split(","):
        try:
            name, val = item.strip().split("=")
            bias = float(val)
        except ValueError:
            raise ValueError(f"{item!r}: expected joint=Nm, e.g. j2=1.4") from None
        if name not in GAINS or name == "j7":
            raise ValueError(f"{name!r} is not one of {sorted(n for n in GAINS if n != 'j7')}")
        if not math.isfinite(bias) or abs(bias) > FF_BIAS_MAX_NM:
            raise ValueError(f"{name}: bias {val} Nm outside +-{FF_BIAS_MAX_NM:g} Nm")
        out[name] = bias
    return out


def bias_scale(t_in_path: float, duration: float) -> float:
    """0 outside the moving path, ramping to 1 over FF_BIAS_RAMP_S after its start and back to 0 before its end."""
    if t_in_path < 0 or t_in_path > duration:
        return 0.0
    return max(0.0, min(1.0, t_in_path / FF_BIAS_RAMP_S, (duration - t_in_path) / FF_BIAS_RAMP_S))


def parse_friction(spec: str) -> dict[str, float]:
    """'j4=0.18,j5=0.12' -> {'j4': 0.18, 'j5': 0.12} (Nm, 0 <= X <= first_move_j1.FRICTION_MAX_NM, arm joints j1..j6)."""
    out = {}
    for item in spec.split(","):
        try:
            name, val = item.strip().split("=")
            x = float(val)
        except ValueError:
            raise ValueError(f"{item!r}: expected joint=Nm, e.g. j4=0.18") from None
        if name not in GAINS or name == "j7":
            raise ValueError(f"{name!r} is not one of {sorted(n for n in GAINS if n != 'j7')}")
        if not (math.isfinite(x) and 0.0 <= x <= fm.FRICTION_MAX_NM):
            raise ValueError(f"{name}: Coulomb friction {val} Nm outside [0, {fm.FRICTION_MAX_NM:g}] Nm")
        out[name] = x
    return out


GRAVITY_MODEL_SCHEMA = "crackvision.gravity_model/1"
GM_PLAIN: Optional[gravity.GravityModel] = None   # --gravity-model: the plain URDF model (None = not in use)
GM_COVERED: dict[str, float] = {}                  # --gravity-model: joint -> gravity scale used with the model
FF_LIMIT_MARGIN_NM = 0.05                          # --gravity-model: the total stays this far inside the cap


def load_gravity_model(path: str) -> dict:
    """Read and check a crackvision.gravity_model/1 file (YAML in JSON style: '#' comment lines, then a JSON
    object; this environment has no PyYAML). Raises ValueError. Returns {file, sha256, urdf_sha256, extra, scale}."""
    p = Path(path).expanduser().resolve()
    raw = p.read_bytes()
    text = "\n".join(line for line in raw.decode("utf-8").splitlines() if not line.lstrip().startswith("#"))
    try:
        doc = json.loads(text)
    except ValueError as e:
        raise ValueError(f"not a JSON-style gravity model file: {e}") from None
    if not isinstance(doc, dict) or doc.get("schema") != GRAVITY_MODEL_SCHEMA:
        raise ValueError(f"schema {doc.get('schema') if isinstance(doc, dict) else None!r} != {GRAVITY_MODEL_SCHEMA!r}")
    urdf_sha = hashlib.sha256(Path(gravity.URDF).read_bytes()).hexdigest()
    want = (doc.get("urdf") or {}).get("sha256")
    if want != urdf_sha:
        raise ValueError(f"fitted on URDF sha256 {str(want)[:16]}..., but {gravity.URDF.name} here is {urdf_sha[:16]}... "
                         "(refit on this URDF)")
    bodies = doc.get("bodies")
    if not isinstance(bodies, list) or not 1 <= len(bodies) <= 20:
        raise ValueError("bodies must be a list of 1..20 point masses")
    extra, seen = [], set()
    for b in bodies:
        link, xyz, kg = (b.get("link"), b.get("xyz"), b.get("kg")) if isinstance(b, dict) else (None, None, None)
        if not (isinstance(link, str) and isinstance(xyz, list) and len(xyz) == 3
                and all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v) for v in xyz + [kg])
                and max(abs(v) for v in xyz) <= 1.0 and -0.5 <= kg <= 2.0):
            raise ValueError(f"bad body {b!r} (link, xyz within 1 m, kg in [-0.5, 2])")
        key = (link, tuple(float(v) for v in xyz))
        if key in seen:
            raise ValueError(f"duplicate body {b!r}")
        seen.add(key)
        extra.append((link, key[1], float(kg)))
    if sum(kg for _, _, kg in extra) > 5.0:
        raise ValueError("more than 5 kg of extra mass")
    scale = doc.get("scale")
    if not isinstance(scale, dict) or not scale or any(
            n not in ("j2", "j3", "j4", "j5", "j6") or not isinstance(v, (int, float)) or isinstance(v, bool)
            or not (math.isfinite(v) and 0.0 <= v <= 1.5) for n, v in scale.items()):
        raise ValueError(f"scale must map some of j2..j6 to 0..1.5, got {scale!r}")
    gm = gravity.GravityModel(extra=tuple(extra))
    links = {ln for name in gm.sub for ln in gm.sub[name]}
    for link, _, _ in extra:
        if link not in links:
            raise ValueError(f"body on {link!r}, which is not a moving link of the URDF")
    g0 = gm.hold_torques({})
    if not all(math.isfinite(v) for v in g0.values()):
        raise ValueError("the model does not evaluate")
    return {"file": str(p), "sha256": hashlib.sha256(raw).hexdigest(), "urdf_sha256": urdf_sha, "extra": extra,
            "scale": {n: float(v) for n, v in scale.items()}, "created_utc": doc.get("created_utc"),
            "extrapolated": doc.get("extrapolated")}


def feed_forward(gm: gravity.GravityModel, q: dict, v_ref: dict, fade: float, bias: float = 0.0,
                 laws=None) -> dict:
    """URDF gravity x tuned scale (the part above 1 fading in) + Coulomb friction along the commanded velocity
    + the per-run --ff-bias offset times `bias` (0..1, nonzero only while the path moves).
    With --gravity-model (GM_PLAIN set) the covered joints use the model instead: see model_feed_forward.
    laws: the --friction-model / --observer hook (LoopLaws.hook or worst_case_laws()); only with --gravity-model."""
    if GM_PLAIN is not None:
        return model_feed_forward(gm, q, v_ref, fade, bias, laws)
    if laws is not None:
        raise RuntimeError("--friction-model / --observer need --gravity-model")
    g = gm.hold_torques(q)
    out = {}
    for n in NAMES:
        sc = GRAV_SCALE[n]
        out[n] = (min(sc, 1.0) + fade * max(sc - 1.0, 0.0)) * g.get(n, 0.0) \
            + FRICTION[n] * math.tanh(v_ref.get(n, 0.0) / fm.FRICTION_VEL_EPS) + bias * FF_BIAS.get(n, 0.0)
    return out


def model_feed_forward(gm: gravity.GravityModel, q: dict, v_ref: dict, fade: float, bias: float = 0.0,
                       laws=None) -> dict:
    """--gravity-model: for a covered joint, gravity = s x model, where the part above min(s, 1) x plain URDF fades in
    over the first second (as the scale above 1 does today: at the fold the forearm rests on the J2 motor); other
    joints keep plain URDF x the tuned scale. + the Coulomb term and the --ff-bias offset as today, except that the
    Coulomb term is reduced where the sum would come within FF_LIMIT_MARGIN_NM of the cap (also when gravity alone is
    already within that margin: the total is then held at cap - margin). Gravity (+ bias) alone over the cap is left as
    it is, so ff_for's cap check and the guard pre-flight still stop the run.
    laws (2026-11-17, --friction-model / --observer): laws(q, {joint: gravity term}) -> extra(joint, steady, coulomb),
    the friction + observer terms that take the Coulomb term's place; the same trim at the cap applies to that sum."""
    g, g0 = gm.hold_torques(q), GM_PLAIN.hold_torques(q)
    gravs = {}
    for n in NAMES:
        sc = GRAV_SCALE[n]
        if n in GM_COVERED:
            base = min(sc, 1.0) * g0.get(n, 0.0)
            gravs[n] = base + fade * (sc * g.get(n, 0.0) - base)
        else:
            gravs[n] = (min(sc, 1.0) + fade * max(sc - 1.0, 0.0)) * g0.get(n, 0.0)
    extra = None if laws is None else laws(q, gravs)
    out = {}
    for n in NAMES:
        grav = gravs[n]
        steady = grav + bias * FF_BIAS.get(n, 0.0)
        fric = FRICTION[n] * math.tanh(v_ref.get(n, 0.0) / fm.FRICTION_VEL_EPS)
        if extra is not None:
            fric = extra(n, steady, fric)       # friction (Dahl or Coulomb) + observer: trimmed below like fric
        cap = fm.FF_CAP_BY_MODEL[fm.MODEL_OF[n]]
        lim = cap - FF_LIMIT_MARGIN_NM
        # audit 2026-10-29: also when gravity (+ bias) alone is within the margin of the cap (lim < |steady| <= cap):
        # the total is then held at lim (the Coulomb term gives way first); only |steady| > cap is left to abort
        if abs(steady + fric) > lim and abs(steady) <= cap:
            fric = math.copysign(lim, steady + fric) - steady
        out[n] = steady + fric
    return out


def clamp_ff(ff: dict) -> dict:
    """Each joint's feed-forward limited to +-(cap - FF_LIMIT_MARGIN_NM). Used only where ff_for would abort while the
    arm is already being parked or held (park, guard hold): a step of the feed-forward to 0 under load would drop the
    arm by gravity / kp (audit 2026-10-29: J2 9.9 Nm -> ~0.1 rad); holding just inside the cap is the safe choice."""
    out = {}
    for n, v in ff.items():
        lim = fm.FF_CAP_BY_MODEL[fm.MODEL_OF[n]] - FF_LIMIT_MARGIN_NM
        out[n] = max(-lim, min(lim, v))
    return out


# ---- --friction-model / --observer (2026-11-17) ---------------------------------------------------------------------
FF_FRICTION_MODEL: dict = {}   # --friction-model: {joint: {f0_nm, mu, eta, z0_rad}} for this run ({} = not in use)
FF_OBSERVER: dict = {}         # --observer: {"joints": {joint: {bw_hz, clamp_nm}}, "freeze_after_s", "decay_s"} ({} = off)
LAW_MODE = {"settle": "hold", "to_zero": "hold", "wait_go": "hold", "path": "run", "chain_hold": "run",
            "final_hold": "run", "park": "decay", "guard_hold": "decay"}   # control-loop mode -> SlowObserver mode
DAHL_FADE_MODES = ("guard_hold",)   # the friction state fades to 0 here (the reference does not move)
DAHL_HOLD_DECAY_S = 1.0        # ... with the observer's decay_s, or this without --observer (= ff_observer.yaml)
AUX_PERIOD_S = 1.0             # <base>.aux.csv: at most one row per this many seconds
AUX_SUFFIX = ".aux.csv"


def laws_in_use() -> bool:
    return bool(FF_FRICTION_MODEL or FF_OBSERVER)


def _ff(gm: gravity.GravityModel, q: dict, v_ref: dict, fade: float, bias: float = 0.0, laws=None) -> dict:
    """feed_forward, with the laws hook passed only when there is one (exactly today's call without the new flags)."""
    if laws is None:
        return feed_forward(gm, q, v_ref, fade, bias)
    return feed_forward(gm, q, v_ref, fade, bias, laws=laws)


def worst_case_laws():
    """For the pre-flight and the --chain check thread: a laws hook giving the LARGEST |feed-forward| the two laws can
    produce, never their present value. Per joint, the extra term ranges over [c - E, c + E]: c = the Coulomb term
    (0 for a joint of the friction model, whose Dahl term replaces it), E = DahlFriction.level(load) (|u| <= 1) +
    the observer clamp. The end of that range with the sign of steady + c gives the largest |steady + extra|, and the
    trim at the cap in model_feed_forward is monotone in it, so no command the loop can send has a larger |tau_ff|.
    Built from the loaded parameters with a FRESH DahlFriction (only level() is called): the control loop's own law
    objects live inside control() and are never seen here. None when neither flag is in use."""
    if not laws_in_use():
        return None
    dahl = ff_laws.DahlFriction(FF_FRICTION_MODEL) if FF_FRICTION_MODEL else None
    clamp = {n: p["clamp_nm"] for n, p in (FF_OBSERVER.get("joints") or {}).items()}

    def hook(q: dict, gravs: dict):
        def extra(n: str, steady: float, coulomb: float) -> float:
            in_dahl = dahl is not None and n in dahl.joints
            if not in_dahl and n not in clamp:
                return coulomb
            c = 0.0 if in_dahl else coulomb
            e = (dahl.level(n, gravs.get(n, 0.0)) if in_dahl else 0.0) + clamp.get(n, 0.0)
            return c + math.copysign(e, steady + c)
        return extra
    return hook


def trim_side(n: str, steady: float, extra: float) -> float:
    """The side (+1 / -1) on which model_feed_forward trims steady + extra at the cap for joint n, 0.0 when it does
    not trim (its rule: |steady + extra| > cap - FF_LIMIT_MARGIN_NM and |steady| <= cap). For the observer's
    anti-windup only; model_feed_forward keeps its own copy of the rule (the default command stream is untouched)."""
    cap = fm.FF_CAP_BY_MODEL[fm.MODEL_OF[n]]
    if abs(steady + extra) > cap - FF_LIMIT_MARGIN_NM and abs(steady) <= cap:
        return math.copysign(1.0, steady + extra)
    return 0.0


class LoopLaws:
    """The control loop's own --friction-model / --observer state. control() creates the only instance, so neither the
    pre-flight nor the --chain check thread can read or advance it (they use worst_case_laws()).
    Per command cycle: begin(q_ref, v_ref, mode[, q_fric]) with the reference about to be sent, then the feed-forward
    is computed with hook; the first evaluation in a cycle advances DahlFriction / SlowObserver exactly once, a second
    one in the same cycle (park / guard hold retry with the clamp) reuses that state. Before the first begin() (the
    enable command) the friction term is 0 and nothing is advanced.
    Audit fixes 2026-11-18: q_fric = the reference the friction model follows (the uncorrected plan with
    --trace-correction; default q_ref). At every change of control mode the friction model is re-anchored on the new
    reference (no travel counted: park / guard hold start at the measured pose); in DAHL_FADE_MODES it fades with
    fade_s. The trim side of each joint's extra term is recorded and handed to the observer's next update (no_push)."""

    def __init__(self, friction_model: dict, observer: dict, clock) -> None:
        self.dahl = ff_laws.DahlFriction(friction_model) if friction_model else None
        self.obs = ff_laws.SlowObserver(observer["joints"], observer["freeze_after_s"], observer["decay_s"]) \
            if observer else None
        self.fade_s = float(observer["decay_s"]) if observer else DAHL_HOLD_DECAY_S
        self.clock = clock
        self.t_last: Optional[float] = None
        self.cyc: Optional[tuple] = None
        self.done = False
        self.obs_out: dict = {}
        self.n_updates = 0
        self.max_abs = {"dahl": {}, "obs": {}}
        self.mode: Optional[str] = None       # the control mode of the previous begin()
        self.n_reanchor = 0
        self.trim: dict = {}                  # joint -> trim side of the last evaluated cycle (+1 / -1 / 0)

    def begin(self, q_ref: dict, v_ref: dict, mode: str, q_fric: Optional[dict] = None) -> None:
        now = self.clock()
        dt = 0.0 if self.t_last is None else now - self.t_last
        self.t_last = now
        rebase = mode != self.mode
        self.mode = mode
        self.cyc = (dict(q_ref), any(v_ref.get(n, 0.0) != 0.0 for n in TRAJ_JOINT_KEYS), LAW_MODE[mode], dt,
                    dict(q_ref if q_fric is None else q_fric), rebase, mode in DAHL_FADE_MODES)
        self.done = False

    def hook(self, q_meas: dict, gravs: dict):
        if self.cyc is None:                                   # the enable command: no reference yet
            dahl = {n: 0.0 for n in self.dahl.joints} if self.dahl else {}
            obs: dict = {}
        elif not self.done:
            q_ref, moving, mode, dt, q_fric, rebase, fade = self.cyc
            if self.dahl:
                if rebase:          # a new control mode: its reference is never counted as travel from the old one
                    self.dahl.reanchor(q_fric)
                    self.n_reanchor += 1
                if fade:
                    self.dahl.reanchor(q_fric)
                    self.dahl.fade(dt, self.fade_s)
                dahl = self.dahl.update(q_fric, gravs)
            else:
                dahl = {}
            if self.obs:
                kp = {n: GAINS[n][0] for n in self.obs.joints}
                no_push = {n: v for n, v in self.trim.items() if v} if mode == "run" else None
                self.obs_out = self.obs.update(q_ref, q_meas, kp, dt, moving, mode, no_push=no_push or None)
            obs = self.obs_out
            self.done = True
            self.n_updates += 1
        else:                                                  # same cycle again: no second update
            dahl = {n: self.dahl.level(n, gravs.get(n, 0.0)) * self.dahl.u[n] for n in self.dahl.joints} \
                if self.dahl else {}
            obs = self.obs_out
        for key, vals in (("dahl", dahl), ("obs", obs)):
            m = self.max_abs[key]
            for n, v in vals.items():
                if abs(v) > m.get(n, 0.0):
                    m[n] = abs(v)
        trim = self.trim

        def extra(n: str, steady: float, coulomb: float) -> float:
            v = dahl[n] if n in dahl else coulomb
            v = v + obs[n] if n in obs else v
            trim[n] = trim_side(n, steady, v)
            return v
        return extra


GRAV_SAG_RAD = 0.05    # guard_preflight: gravity is also evaluated at the reference +- this on J2, J3, J4
GRAV_SAG_DT = 0.05      # ... every this many seconds of the path (<= 0.03 rad of travel at the 0.6 rad/s plan cap)
GRAV_SAG_JOINTS = ("j2", "j3", "j4")


class _SteadyTap:
    """gravity_sag_check(steady=...) (--trace-correction only): records |gravity feed-forward| per joint at every pose
    the check evaluates, without changing any value: it wraps the laws hook (or stands in for none: the Coulomb term
    passes through as it is), and reads the gravity terms model_feed_forward hands the hook. Without --gravity-model
    there are no laws and the check's own values (v = 0, no bias) are the gravity itself.
    out["max"]: per joint the largest over all poses; out["samples"]: per sample (t, q, |gravity| at the reference,
    largest |gravity| over the poses evaluated there, whether the 26 sag neighbours were evaluated)."""

    def __init__(self, out: dict, wl) -> None:
        self.out, self.wl = out, wl
        self.max = out.setdefault("max", {n: 0.0 for n in NAMES})
        self.samples = out.setdefault("samples", [])
        self.cur: Optional[list] = None

    def start(self, t: float, q: dict) -> None:
        self.cur = [t, dict(q), None, {}, False]

    def end(self, expanded: bool) -> None:
        self.cur[4] = expanded
        self.samples.append(tuple(self.cur))
        self.cur = None

    def rec(self, vals: dict) -> None:
        cur = self.cur
        if cur is not None and cur[2] is None:
            cur[2] = {n: abs(v) for n, v in vals.items() if n in self.max}
        for n, v in vals.items():
            if n in self.max:
                a = abs(v)
                if a > self.max[n]:
                    self.max[n] = a
                if cur is not None and a > cur[3].get(n, -1.0):
                    cur[3][n] = a

    def identity(self, q: dict, gravs: dict):
        self.rec(gravs)
        return lambda n, steady, coulomb: coulomb

    def hook(self, q: dict, gravs: dict):
        self.rec(gravs)
        return self.wl(q, gravs) if self.wl is not None else (lambda n, steady, coulomb: coulomb)


def gravity_sag_check(path, gm: gravity.GravityModel, dt: float = GRAV_SAG_DT, e: float = GRAV_SAG_RAD,
                      steady: Optional[dict] = None, grav_only: Optional[dict] = None) -> tuple[list[str], dict]:
    """ff_for evaluates gravity at the MEASURED pose, the guard pre-flight at the reference. A sag (or lead) of up to e
    rad on J2-J4 must not push the feed-forward gravity (+ nothing else: v = 0, no bias) past the cap, or ff_for aborts
    mid-path. Worst case over the reference and the 26 neighbours {-e, 0, +e}^3 (the neighbours only where some joint's
    gravity is within 20 % of its cap: a 0.05 rad box moves it by far less). Returns (problems, worst per joint).
    steady (--trace-correction): a dict that receives the largest |gravity| alone per joint over the same poses (same
    evaluations, same results; tc_envelope adds its correction bound to it).
    grav_only (reporting only, audit 2026-11-18 F6): a dict that receives in "worst" the same per-joint worst as the
    return value, but of the feed-forward WITHOUT the --friction-model / --observer terms (the runner's gravity
    margin as before the laws) over the same poses; the problems and the returned worst are not changed by it."""
    caps = {n: fm.FF_CAP_BY_MODEL[fm.MODEL_OF[n]] for n in NAMES}
    deltas = [d for d in itertools.product((-e, 0.0, e), repeat=len(GRAV_SAG_JOINTS)) if any(d)]
    worst = {n: {"nm": 0.0, "t_s": None, "delta_rad": None} for n in NAMES}
    wl = worst_case_laws()    # --friction-model / --observer: + their terms at their limits (trimmed at the cap)
    tap = None if steady is None else _SteadyTap(steady, wl)
    wl_n = wl if tap is None or GM_PLAIN is None else tap.hook       # the hook for the neighbours
    gworst = None if grav_only is None else grav_only.setdefault(
        "worst", {n: {"nm": 0.0, "t_s": None, "delta_rad": None} for n in NAMES})
    k = 0
    while k * dt <= path.duration:
        t = k * dt
        _, q, _ = path.at(t)
        if tap is not None:
            tap.start(t, q)
        if tap is not None and GM_PLAIN is not None:
            g = feed_forward(gm, q, {}, 1.0, laws=tap.identity)       # the same values as without the hook
        else:
            g = feed_forward(gm, q, {}, 1.0)
            if tap is not None:
                tap.rec(g)
        cands = [(None, g if wl is None else _ff(gm, q, {}, 1.0, laws=wl))]
        # the neighbours where GRAVITY is near the cap (as before): the law terms are trimmed at cap - margin, so
        # they can never be what passes the cap, and deciding on the total would evaluate them nearly everywhere
        expanded = any(abs(g[n]) > 0.8 * caps[n] for n in NAMES)
        if expanded:
            for d in deltas:
                qq = dict(q) | {n: q[n] + dn for n, dn in zip(GRAV_SAG_JOINTS, d)}
                cands.append((d, _ff(gm, qq, {}, 1.0, laws=wl_n)))
                if tap is not None and GM_PLAIN is None:
                    tap.rec(cands[-1][1])
        if tap is not None:
            tap.end(expanded)
        for d, gg in cands:
            for n in NAMES:
                if abs(gg[n]) > worst[n]["nm"]:
                    worst[n] = {"nm": abs(gg[n]), "t_s": round(t, 3), "delta_rad": d}
        if gworst is not None:
            # without laws the candidates are already the gravity-only feed-forward; with them, the same poses again
            # without the law terms (g is that value at the reference)
            gcands = cands if wl is None else [(None, g)] + [
                (d, feed_forward(gm, dict(q) | {n: q[n] + dn for n, dn in zip(GRAV_SAG_JOINTS, d)}, {}, 1.0))
                for d, _ in cands[1:]]
            for d, gg in gcands:
                for n in NAMES:
                    if abs(gg[n]) > gworst[n]["nm"]:
                        gworst[n] = {"nm": abs(gg[n]), "t_s": round(t, 3), "delta_rad": d}
        k += 1
    problems = []
    for n in NAMES:
        w = worst[n]
        if w["nm"] > caps[n]:
            at = "at the reference" if w["delta_rad"] is None else (
                "with " + ", ".join(f"{j} {dj:+.2f}" for j, dj in zip(GRAV_SAG_JOINTS, w["delta_rad"])) + " rad of sag")
            problems.append(f"gravity margin: {n} feed-forward gravity reaches {w['nm']:.2f} Nm {at} (path t "
                            f"{w['t_s']:.1f} s), {w['nm'] - caps[n]:.2f} Nm over its {caps[n]:g} Nm cap (margin "
                            f"{caps[n] - w['nm']:+.2f} Nm): a {e} rad sag there would abort the run mid-path. Plan the "
                            "pose with more margin (less reach)"
                            + (", or run without --gravity-model" if GM_PLAIN is not None else "")
                            + (" (incl. the --friction-model / --observer terms at their limits)" if wl else ""))
    return problems, worst


def sampled_peaks(path, dt: float = CHECK_DT) -> dict[str, float]:
    peaks, t = {n: 0.0 for n in NAMES}, 0.0
    while t <= path.duration:
        for n, v in path.at(t)[2].items():
            peaks[n] = max(peaks[n], abs(v))
        t += dt
    return peaks


def guard_preflight(path, zeroing, measured: dict, start: dict, gm: gravity.GravityModel) -> dict:
    """Every MIT command this run will stream (settle, zeroing, the wait at zero, the path, the final hold), sampled
    at the loop rate exactly as control() builds them, through the guard's rules (arm_guard.preflight)."""
    from arm_guard import preflight
    period = 1.0 / LOOP_HZ
    zero = {n: 0.0 for n in NAMES}
    wl = worst_case_laws()    # --friction-model / --observer: their largest terms, never the loop's state

    def ticks():
        t, k = 0.0, 0
        t_zero_end = SETTLE_S + (zeroing.duration if zeroing is not None else 0.0)
        while t < t_zero_end + (period if zeroing is not None else 0.0):
            if t < SETTLE_S:
                q, v = measured, zero
            elif t < t_zero_end:
                _, q, v = zeroing.at(t - SETTLE_S)
            else:
                q, v = start, zero                         # holding at zero, waiting for the second go
            ff = _ff(gm, q, v, min(1.0, t / SETTLE_S), laws=wl)
            yield t, {n: (q[n], v[n], *GAINS[n], ff[n]) for n in NAMES}
            k += 1
            t = k * period
        t0 = t
        while t - t0 < path.duration + FINAL_HOLD_S:
            _, q, v = path.at(t - t0)
            ff = _ff(gm, q, v, 1.0, laws=wl)
            yield t, {n: (q[n], v[n], *GAINS[n], ff[n]) for n in NAMES}
            k += 1
            t = k * period
    pf = preflight.check_plan(GUARD.cfg, measured, ticks())
    gonly = {} if wl is not None else None     # laws on: also the gravity-only worst, for the report (F6)
    sag_problems, worst = gravity_sag_check(path, gm) if gonly is None else gravity_sag_check(path, gm, grav_only=gonly)
    pf["problems"] = list(pf["problems"]) + sag_problems

    def margins(ws: dict) -> dict:
        return {n: round(fm.FF_CAP_BY_MODEL[fm.MODEL_OF[n]] - w["nm"], 3) for n, w in ws.items()}
    # the gravity margin as before the laws (gravity alone, same poses); with the laws, the margin of the worst-case
    # total (law terms at their limits, trimmed at cap - FF_LIMIT_MARGIN_NM) separately. The refusal above uses the
    # worst-case total exactly as before.
    pf["gravity_margin_nm"] = margins(worst if gonly is None else gonly["worst"])
    if gonly is not None:
        pf["worst_case_total_margin_nm"] = margins(worst)
    return pf


class ReturnPath:
    """--chain: min-jerk from a held pose back to the start (the fold), auto-timed like TrajPath's return piece."""

    def __init__(self, hold: dict[str, float], start: dict[str, float], slow: float) -> None:
        moves = [1.875 * abs(start[n] - hold[n]) / (0.9 * plan_cap(fm.MODEL_OF[n])) for n in hold]
        T = max(2.0, max(moves)) * slow
        self.segs = [(0.0, T, dict(hold), dict(start))]
        self.kinds = ["return"]
        self.duration = T
        self.end = dict(start)

    def at(self, t: float) -> tuple[int, dict[str, float], dict[str, float]]:
        if t < self.duration:
            qa, qb = self.segs[0][2], self.segs[0][3]
            qv = {n: min_jerk(qa[n], qb[n], self.duration, t) for n in qa}
            return 0, {n: v[0] for n, v in qv.items()}, {n: v[1] for n, v in qv.items()}
        return 1, dict(self.end), {n: 0.0 for n in self.end}


def chain_return_problems(end: dict[str, float], start: dict[str, float], gm: gravity.GravityModel,
                          slow: float) -> list[str]:
    """The planned return from a segment's end to the fold (what --chain plays on finish or timeout) must pass the
    same path check as any run."""
    # the rest reference is the fold (start): the return ends exactly there, and a joint resting a hair past a URDF
    # limit at the fold (j2 +0.002) is allowed as in every run's return piece
    return [f"return to the fold: {p}" for p in check_path_sampled(ReturnPath(end, start, slow), gm, start)]


def chain_preflight(path, measured: dict, gm: gravity.GravityModel, steady: Optional[dict] = None) -> dict:
    """arm_guard pre-flight of one --chain segment: its commands (and a FINAL_HOLD_S hold at its end) through the
    guard's rules, starting from the session's measured fold (the guard's startup window), plus the gravity check.
    steady: see gravity_sag_check (--trace-correction only)."""
    from arm_guard import preflight
    period = 1.0 / LOOP_HZ
    wl = worst_case_laws()    # fresh, from the loaded parameters: never the control loop's law state

    def ticks():
        k, t = 0, 0.0
        while t < path.duration + FINAL_HOLD_S:
            _, q, v = path.at(t)
            ff = _ff(gm, q, v, 1.0, laws=wl)
            yield t, {n: (q[n], v[n], *GAINS[n], ff[n]) for n in NAMES}
            k += 1
            t = k * period
            if k % 25 == 0:
                time.sleep(0.0005)     # runs beside the 200 Hz loop (chain check thread): hand it the GIL often
    pf = preflight.check_plan(GUARD.cfg, measured, ticks())
    sag_problems, _worst = gravity_sag_check(path, gm) if steady is None else gravity_sag_check(path, gm, steady=steady)
    pf["problems"] = list(pf["problems"]) + sag_problems
    return pf


# ---- --trace-correction (2026-11-18) --------------------------------------------------------------------------------
TC_CONFIG: dict = {}           # --trace-correction: the loaded config for this run ({} = off)
TC_SUFFIX = ".tc.csv"
TC_GEOM_DT = 0.05              # envelope: corner poses (floor, keep-out, guard rules) every this many s of played time
_TC_SLOPES: dict = {}          # gravity slope bound per model (id(gm) -> table), computed once


_TC_ZERO_G: dict = {}          # id(model) -> joints whose gravity term hold_torques computes as exactly 0 (see below)


def _structural_zero_gravity(gm: gravity.GravityModel) -> set:
    """Joints whose hold_torques term is exactly 0.0 at every pose, by the code's own arithmetic: a revolute joint on
    the (fixed) base whose axis in the base frame is exactly (0, 0, +-1). With gravity exactly along -z, every r x m g
    then has z component exactly 0 and the axis has x, y exactly 0, so each term and the sum are exactly 0.0 (J1 of
    this URDF; checked here from the model, not assumed)."""
    key = id(gm)
    if key not in _TC_ZERO_G:
        out = set()
        if gravity.G[0] == 0.0 and gravity.G[1] == 0.0:
            ident = [[1.0 if i == j else 0.0 for j in range(4)] for i in range(4)]
            for name, typ, p, c, org, ax in gm.order:
                if p != gm.base or typ not in ("revolute", "continuous"):
                    continue
                Tj = gravity._mm(ident, org)                 # as hold_torques: T[base] (identity) x the joint origin
                n_ax = math.sqrt(sum(x * x for x in ax))
                a = [sum(Tj[i][k] * ax[k] for k in range(3)) / n_ax for i in range(3)]
                if a[0] == 0.0 and a[1] == 0.0:
                    out |= {s for s, u in gravity.ARM_JOINTS.items() if u == name}
        _TC_ZERO_G.clear()
        _TC_ZERO_G[key] = (gm, out)
    return _TC_ZERO_G[key][1]


def tc_gravity(gm: gravity.GravityModel, q: dict) -> dict:
    """The gravity term of the feed-forward at fade 1 for joints j1..j6, exactly as feed_forward / model_feed_forward
    compute it (the 'gravs' a laws hook receives): scale x model for covered joints, scale x plain URDF otherwise. The
    plain URDF is evaluated only for an uncovered joint whose term is not structurally 0 (with today's gravity model the
    only uncovered joint is J1, so one hold_torques per pose instead of two)."""
    g = gm.hold_torques(q)
    if GM_PLAIN is None:
        return {n: GRAV_SCALE[n] * g.get(n, 0.0) for n in TRAJ_JOINT_KEYS}
    g0, out = None, {}
    zero = _structural_zero_gravity(GM_PLAIN)
    for n in TRAJ_JOINT_KEYS:
        if n in GM_COVERED:
            out[n] = GRAV_SCALE[n] * g.get(n, 0.0)
        elif n in zero:
            out[n] = 0.0
        else:
            g0 = g0 if g0 is not None else GM_PLAIN.hold_torques(q)
            out[n] = (min(GRAV_SCALE[n], 1.0) + max(GRAV_SCALE[n] - 1.0, 0.0)) * g0.get(n, 0.0)
    return out


def tc_envelope(path, bp, measured: dict, gm: gravity.GravityModel, steady: Optional[dict]) -> tuple[list[str], dict]:
    """--trace-correction: the extra pre-flight of a segment that carries a basis, over the whole allowed (c, h) box.
    Outside the window the basis is exactly 0, so only the window is sampled (the nominal checks cover the rest).
    The corners are the DISTINCT corners of the effective box (Basis.corners: 4, or 2 for cross-track only, none for
    the box {(0, 0)}, where the correction is identically 0 and nothing beyond the nominal check is needed).
    1. limits and planned speed every CHECK_DT: per joint the reference + the offsets of the box corners (the offset
       is linear in c, h, so the corners bound it) inside limits(); |v_ref + c dBc + h dBh| + rate (|Bc| + |Bh|) at
       every corner <= plan_cap (the correction's own speed at its rate limit included; a term only for a scalar
       whose range is not a single value, the other one never moves).
    2. every TC_GEOM_DT, at each corner pose: gripper_link z >= TABLE_Z_MIN, and the guard's rules (arm_guard
       preflight.check_plan: joint windows, speed and stopping distance at both ends of the velocity range, gains,
       keep-out) with keep-out margin >= 0. tau_ff is sent as 0 there: arm_guard's tau_ff_max must be >= the runner's
       cap (checked), and the runner never sends more than its cap (ff_for aborts above it; item 3 shows gravity stays
       under it), so the guard's torque rule cannot be what trips.
    3. gravity margin: today's rule (gravity_sag_check: at the reference, and where some joint is above 0.8 x its cap
       also at the 26 sag neighbours, nothing over the cap) applied to the CORRECTED reference, at the nominal check's
       own samples (GRAV_SAG_DT) where the basis is not 0. E = scale x sum_j L_ij x b_j(t) bounds what the correction
       can add (L: gravity_slope_bound, a rigorous slope bound; b_j(t): the per-joint offset bound on the two basis
       rows around t). A sample passes if (a) the nominal check evaluated the sag neighbours there and their largest
       |gravity| + E <= cap, or (b) it did not and |gravity at the reference| + E <= 0.8 x cap (the corrected
       reference stays where today's rule needs no neighbours); otherwise (c) the 4 corner poses are evaluated, and
       at a corner above 0.8 x cap its 26 sag neighbours too, each <= cap.
    2026-11-18.2: only exact duplicates were removed (repeated corners; the second of two guard ticks whose velocity
    range is a single value; the plain-URDF gravity of a joint whose term is structurally 0, see tc_gravity).
    Runs in the --chain check thread: never touches the bus or the loop's state."""
    import threading
    t_start = time.perf_counter()
    yield_gil = threading.current_thread() is not threading.main_thread()
    b = bp.basis
    piece = tcm.trajectory_piece(path)
    problems, seen = [], set()

    def report(key, msg: str) -> None:
        if key not in seen and len(problems) < 12:
            seen.add(key)
            problems.append(msg)
    if piece is None:
        return ["the segment has no trajectory piece"], {}
    tp0 = piece[0]
    w0, w1 = bp.window
    corners = b.corners()
    rate = TC_CONFIG["rate_mm_s"]
    if not corners:                                 # the box {(0, 0)}: the command is always the nominal one
        return [], {"segment": bp.name, "window_s": list(b.window_s), "corridor": {"c_mm": list(b.c), "h_mm": list(b.h)},
                    "rate_mm_s": rate, "offset_bound_mrad": {n: 0.0 for n in TRAJ_JOINT_KEYS},
                    "offset_max_mrad": TC_CONFIG["joint_offset_max_mrad"], "gravity": None,
                    "sampled": {"corners": [], "note": "corridor is the single point (0, 0): nothing to check beyond "
                                                       "the nominal segment"},
                    "min_corner_gripper_z_m": None, "guard": None, "check_s": round(time.perf_counter() - t_start, 3)}
    # 1. limits + planned speed
    n_fine, k = 0, 0
    while True:
        tau = w0 + k * CHECK_DT
        if tau > w1 + 1e-9:
            break
        k += 1
        if yield_gil and k % 50 == 0:
            time.sleep(0.0005)
        _, q, v = path.at(tp0 + tau)
        bc, bh, dbc, dbh = bp.at(tau)
        n_fine += 1
        for n in TRAJ_JOINT_KEYS:
            offs = [c * bc[n] + h * bh[n] for c, h in corners]
            lo, hi = limits(n)
            if q[n] + min(offs) < lo or q[n] + max(offs) > hi:
                report((n, "lim"), f"t_traj={tau / bp.slow:.2f} s: {n} {q[n] + min(offs):+.3f}..{q[n] + max(offs):+.3f} "
                                   f"with the correction leaves [{lo}, {hi}]")
            vmax = max(abs(v[n] + c * dbc[n] + h * dbh[n]) for c, h in corners) + rate * b.rate_weight(bc, bh, n)
            cap = plan_cap(fm.MODEL_OF[n])
            if vmax > cap + 1e-9:
                report((n, "vel"), f"t_traj={tau / bp.slow:.2f} s: {n} up to {vmax:.2f} rad/s with the correction "
                                   f"> {cap} (planned-speed cap)")
    # 2. corner poses: floor and the guard's rules
    zmin = math.inf
    caps = {n: fm.FF_CAP_BY_MODEL[fm.MODEL_OF[n]] for n in NAMES}
    times = []
    k = 0
    while w0 + k * TC_GEOM_DT <= w1 + 1e-9:
        times.append(w0 + k * TC_GEOM_DT)
        k += 1
    samples = []
    for i, tau in enumerate(times):
        if yield_gil and i % 10 == 0:
            time.sleep(0.0005)
        _, q, v = path.at(tp0 + tau)
        samples.append((tau, q, v, bp.at(tau)))
    for c, h in corners:
        for i, (tau, q, v, (bc, bh, dbc, dbh)) in enumerate(samples):
            if yield_gil and i % 10 == 0:
                time.sleep(0.0005)
            qc = dict(q) | {n: q[n] + c * bc[n] + h * bh[n] for n in TRAJ_JOINT_KEYS}
            z = gripper_z(gm, qc)
            zmin = min(zmin, z)
            if z < TABLE_Z_MIN:
                report(("z", c, h), f"t_traj={tau / bp.slow:.2f} s: corner c {c:+g} h {h:+g} mm: gripper_link z "
                                    f"{z:.4f} m < {TABLE_Z_MIN} (table)")
    guard_info = None
    if GUARD is not None:
        from arm_guard import preflight
        for n in NAMES:
            j = GUARD.cfg.joints[n]
            if j.tau_ff_max < caps[n]:
                report(("tau", n), f"arm_guard tau_ff_max {j.tau_ff_max} < the runner's cap {caps[n]} on {n}: the "
                                   "corner check cannot stand in for the guard's torque rule")
        guard_info = {"n_ticks": 0, "min_keepout_m": math.inf}
        for c, h in corners:
            def ticks(c=c, h=h):
                for i, (tau, q, v, (bc, bh, dbc, dbh)) in enumerate(samples):
                    if yield_gil and i % 5 == 0:
                        time.sleep(0.0005)
                    qc, vm, vr = dict(q), dict(v), {}
                    for n in TRAJ_JOINT_KEYS:
                        qc[n] = q[n] + c * bc[n] + h * bh[n]
                        vm[n] = v[n] + c * dbc[n] + h * dbh[n]
                        vr[n] = rate * b.rate_weight(bc, bh, n)
                    # both ends of the velocity range (the stopping distance is directional); one tick if they coincide
                    for sgn in ((1.0, -1.0) if any(vr.values()) else (1.0,)):
                        yield tp0 + tau, {n: (qc[n], vm[n] + sgn * vr.get(n, 0.0), *GAINS[n], 0.0) for n in NAMES}
            pf = preflight.check_plan(GUARD.cfg, measured, ticks())
            guard_info["n_ticks"] += pf["n_ticks"]
            guard_info["min_keepout_m"] = min(guard_info["min_keepout_m"], pf["min_keepout_m"])
            for x in pf["problems"]:
                report(("guard", c, h, x[:40]), f"arm_guard at corner c {c:+g} h {h:+g} mm: {x}")
            if pf["min_keepout_m"] < 0:
                report(("keepout", c, h), f"arm_guard keep-out margin {pf['min_keepout_m'] * 1000:+.1f} mm at corner "
                                          f"c {c:+g} h {h:+g} mm")
    # 3. gravity margin: today's rule on the corrected reference
    if steady is None or "samples" not in steady:    # no guard (simulation without --guard-sim): run the sag check here
        steady = {}
        gravity_sag_check(path, gm, steady=steady)
    key = id(gm)
    if key not in _TC_SLOPES:
        _TC_SLOPES.clear()
        _TC_SLOPES[key] = (gm, tcm.gravity_slope_bound(gm, gravity.ARM_JOINTS))
    L = _TC_SLOPES[key][1]
    deltas = [dd for dd in itertools.product((-GRAV_SAG_RAD, 0.0, GRAV_SAG_RAD), repeat=len(GRAV_SAG_JOINTS)) if any(dd)]
    tiers = {"a_sag_grid_plus_bound": 0, "b_reference_plus_bound": 0, "c_corners": 0, "c_corner_sag_grids": 0}
    worst = {n: 0.0 for n in TRAJ_JOINT_KEYS}           # the largest |gravity| + E (a, b) or evaluated (c) used
    extra_max = {n: 0.0 for n in TRAJ_JOINT_KEYS}
    for i, (t, q, g_ref, g_max, expanded) in enumerate(steady["samples"]):
        if yield_gil and i % 10 == 0:
            time.sleep(0.0005)
        tau = t - tp0
        bl = bp.local_bound(tau)
        if not any(bl.values()):
            continue
        E = {n: GRAV_SCALE[n] * sum(L[n, m] * bl[m] for m in TRAJ_JOINT_KEYS) for n in TRAJ_JOINT_KEYS}
        for n in TRAJ_JOINT_KEYS:
            extra_max[n] = max(extra_max[n], E[n])
        if expanded and all(g_max.get(n, 0.0) + E[n] <= caps[n] for n in TRAJ_JOINT_KEYS):
            tiers["a_sag_grid_plus_bound"] += 1
            for n in TRAJ_JOINT_KEYS:
                worst[n] = max(worst[n], g_max.get(n, 0.0) + E[n])
            continue
        if not expanded and all(g_ref.get(n, 0.0) + E[n] <= 0.8 * caps[n] for n in TRAJ_JOINT_KEYS):
            tiers["b_reference_plus_bound"] += 1
            for n in TRAJ_JOINT_KEYS:
                worst[n] = max(worst[n], g_ref.get(n, 0.0) + E[n])
            continue
        tiers["c_corners"] += 1
        bc, bh, _, _ = bp.at(tau)
        for c, h in corners:
            qc = dict(q) | {n: q[n] + c * bc[n] + h * bh[n] for n in TRAJ_JOINT_KEYS}
            gc = tc_gravity(gm, qc)
            poses = [(None, gc)]
            if any(abs(gc[n]) > 0.8 * caps[n] for n in TRAJ_JOINT_KEYS):
                tiers["c_corner_sag_grids"] += 1
                poses += [(dd, tc_gravity(gm, dict(qc) | {n: qc[n] + dn for n, dn in zip(GRAV_SAG_JOINTS, dd)}))
                          for dd in deltas]
            for dd, gg in poses:
                for n in TRAJ_JOINT_KEYS:
                    worst[n] = max(worst[n], abs(gg[n]))
                    if abs(gg[n]) > caps[n]:
                        report(("grav", n), f"gravity margin: {n} feed-forward gravity reaches {abs(gg[n]):.2f} Nm at "
                                            f"t_traj={tau / bp.slow:.2f} s, corner c {c:+g} h {h:+g} mm"
                                            + ("" if dd is None else " with " + ", ".join(
                                                f"{j} {x:+.2f}" for j, x in zip(GRAV_SAG_JOINTS, dd)) + " rad of sag")
                                            + f": over its {caps[n]:g} Nm cap")
    bound = b.bound_rad
    info = {"segment": bp.name, "window_s": list(b.window_s), "corridor": {"c_mm": list(b.c), "h_mm": list(b.h)},
            "rate_mm_s": rate, "offset_bound_mrad": {n: round(x * 1000, 3) for n, x in bound.items()},
            "offset_max_mrad": TC_CONFIG["joint_offset_max_mrad"],
            "gravity": {"nominal_worst_nm": {n: round(steady["max"].get(n, 0.0), 3) for n in TRAJ_JOINT_KEYS},
                        "with_correction_worst_nm": {n: round(x, 3) for n, x in worst.items()},
                        "correction_bound_nm": {n: round(x, 3) for n, x in extra_max.items()},
                        "samples": tiers,
                        "bound": "E = gravity scale x sum_j L_ij x b_j(t); L: gravity_slope_bound (masses, rigid "
                                 "chain distances); b_j(t): per-joint offset bound on the basis rows around t"},
            "sampled": {"limits_speed_every_s": CHECK_DT, "n_limits_speed": n_fine, "corners_every_s": TC_GEOM_DT,
                        "n_corner_samples": len(samples), "corners": [list(x) for x in corners]},
            "min_corner_gripper_z_m": round(zmin, 4) if zmin < math.inf else None,
            "guard": None if guard_info is None else {"n_ticks": guard_info["n_ticks"],
                                                      "min_keepout_m": round(guard_info["min_keepout_m"], 4)},
            "check_s": round(time.perf_counter() - t_start, 3)}
    return problems, info


def chain_validate(file: Path, hold: dict[str, float], start: dict[str, float], measured: dict,
                   gm: gravity.GravityModel, slow: float) -> tuple[Optional["TrajPath"], dict]:
    """One --chain segment file -> (path, info) or (None, info with problems). Runs in a worker thread while the
    control loop holds: never touches the bus."""
    info: dict = {"file": str(file), "problems": []}
    try:
        header, times, qs = load_trajectory(str(file))
    except (OSError, ValueError) as e:
        info["problems"].append(f"unreadable: {e}")
        return None, info
    info |= {"sha256": header["sha256"], "n_points": header["n_points"], "purpose": header.get("purpose")}
    path = TrajPath(hold, times, qs, slow, ret=False)
    join = max(abs(path.points[0][n] - hold[n]) for n in TRAJ_JOINT_KEYS)
    info["join_rad"] = round(join, 4)
    if join > CHAIN_JOIN_TOL:
        info["problems"].append(f"first point is {join:.3f} rad from the pose held now (max {CHAIN_JOIN_TOL})")
        return None, info
    problems = check_path_sampled(path, gm, hold) + chain_return_problems(path.end, start, gm, slow)
    bp = steady = None
    if TC_CONFIG and "trace_correction" in header:      # --trace-correction only; never read without the flag
        try:
            bp = tcm.BasisPath(tcm.parse_basis(header["trace_correction"], times, TC_CONFIG), slow, pchip_slopes,
                               hermite, Path(file).name)
            steady = {}
        except ValueError as e:
            problems.append(f"trace correction: {e}")
    if GUARD is not None and not problems:
        pf = chain_preflight(path, measured, gm) if steady is None else chain_preflight(path, measured, gm, steady)
        problems += ["arm_guard: " + x for x in pf["problems"]]
        info["guard"] = {"n_ticks": pf["n_ticks"], "min_keepout_m": pf["min_keepout_m"], "warnings": pf["warnings"]}
        if not problems:     # the way home from this segment's end must pass the guard too (finish / timeout)
            pr = chain_preflight(ReturnPath(path.end, start, slow), measured, gm)
            problems += ["arm_guard (return to the fold): " + x for x in pr["problems"]]
            info["guard"]["return_min_keepout_m"] = pr["min_keepout_m"]
    if bp is not None and not problems:
        tp, info["trace_correction"] = tc_envelope(path, bp, measured, gm, steady if GUARD is not None else None)
        problems += ["trace correction: " + x for x in tp]
        path.tc_basis = bp
    info["problems"] = problems
    info["duration_s"] = round(path.duration, 3)
    info["kinds"] = [[k, round(seg[1], 3)] for k, seg in zip(path.kinds, path.segs)]
    return (None if problems else path), info


TRAJ_JOINT_KEYS = ("j1", "j2", "j3", "j4", "j5", "j6")
EARLY_STOP = {"n": 0}   # Ctrl-C received before control() installed its own handlers


def _early_signal(signum, _frame):  # noqa: ANN001
    EARLY_STOP["n"] += 1


def early_refusal(summary: dict, log) -> int:
    """A Ctrl-C arrived before anything was enabled: refuse (nothing is enabled)."""
    summary["outcome"], summary["refusal"] = "refused", "Ctrl-C (operator stop) before enabling"
    log("REFUSED (nothing was enabled): Ctrl-C / stop received before enabling")
    log("outcome: refused (Ctrl-C before enabling; nothing was enabled)")
    return fm.EXIT_REFUSED


def run(argv: list[str], rt: Optional[fm.Runtime] = None, bus_factory=None, sim_setup=None) -> int:
    """SIGINT is caught from the very start (bus pre-check, path check, guard pre-flight; run-trajectory.sh starts this
    in the background, where SIGINT would otherwise be ignored until control() installs its handlers): a Ctrl-C there
    makes the run refuse before anything is enabled. control() installs its own handlers (abort -> park) and restores
    this one; the caller's handler is restored at the end."""
    EARLY_STOP["n"] = 0
    old = None
    if rt is None or rt.install_signals:
        old = signal.signal(signal.SIGINT, _early_signal)
    try:
        return _run_main(argv, rt, bus_factory, sim_setup)
    finally:
        if old is not None:
            signal.signal(signal.SIGINT, old)


def _run_main(argv: list[str], rt: Optional[fm.Runtime] = None, bus_factory=None, sim_setup=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--choreo", default="wave", choices=sorted(CHOREOS))
    ap.add_argument("--slow", type=float, default=1.0, help="multiply every duration (>= 1)")
    ap.add_argument("--j1-here-is-zero", action="store_true",
                    help="J1's current reading is its zero for this run (operator turned it to the original forward "
                         "direction by hand); J2 may start drooped up to +0.45 rad and is lifted while zeroing")
    ap.add_argument("--j1-ref-file", default=None, metavar="FILE",
                    help="saved J1 reference: reused if J1 reads forward/audience relative to it, else exit 4; "
                         "with --j1-here-is-zero the new reference is saved there")
    ap.add_argument("--j1-offset", type=float, default=None, metavar="RAD",
                    help="reuse an earlier --j1-here-is-zero reading as J1 zero (valid only until the next power cycle)")
    ap.add_argument("--speed", type=float, default=1.0,
                    help=f"1..{SPEED_MAX}: durations / SPEED, planned-speed caps and velocity aborts x SPEED "
                         "(tracking abort and the park speed unchanged)")
    ap.add_argument("--operator-go", default=None, metavar="TEXT")
    ap.add_argument("--check-only", action="store_true", help="read-only pre-checks and path check; enable nothing")
    ap.add_argument("--port", default=fm.PORT_DEFAULT)
    ap.add_argument("--out-dir", default=None)
    ap.add_argument("--simulate", action="store_true")
    ap.add_argument("--wait-go", default=None, metavar="FILE",
                    help="enable, go to zero and hold; start the demo when FILE appears (disable after 5 min)")
    ap.add_argument("--trajectory", default=None, metavar="FILE",
                    help="run a crackvision.joint_trajectory/1 file instead of a choreography (needs --wait-go)")
    ap.add_argument("--gains", default=None, metavar="SPEC",
                    help="this run only: override MIT gains, e.g. j2=100/4,j3=80/4 (kp <= 100, kd <= 5)")
    ap.add_argument("--ff-bias", default=None, metavar="SPEC",
                    help="this run only: extra feed-forward torque per joint while the path moves, e.g. j2=1.4,j3=-0.9 "
                         "(Nm, |bias| <= 2; fades in/out over 1 s; the 10 Nm feed-forward cap and arm_guard still apply)")
    ap.add_argument("--gravity-model", default=None, metavar="FILE",
                    help="this run only: feed-forward gravity from a fitted crackvision.gravity_model/1 file (extra "
                         "point masses, URDF sha256 checked) instead of URDF x 0.6/2.5/2.5; caps, fade-in and arm_guard "
                         "unchanged; recorded in the run summary")
    ap.add_argument("--friction", default=None, metavar="SPEC",
                    help="this run only: Coulomb friction feed-forward per joint instead of the tuned value, e.g. "
                         f"j4=0.18 (Nm, 0..{fm.FRICTION_MAX_NM:g}, j1-j6); caps and arm_guard unchanged; recorded in "
                         "the run summary")
    ap.add_argument("--friction-model", default=None, metavar="FILE",
                    help="this run only, needs --gravity-model: crackvision.friction_model/1 file; for its joints the "
                         "Coulomb term is replaced by a reversal-aware (Dahl) friction feed-forward, level eta x (f0 + "
                         "mu x |gravity|); kept inside the caps, pre-flighted at its level; recorded in the run summary")
    ap.add_argument("--observer", default=None, metavar="FILE",
                    help="this run only, needs --gravity-model: crackvision.ff_observer/1 file; adds a slow (<= 0.5 Hz) "
                         "clamped correction kp x (ref - pos) per joint, frozen while the reference stands still, "
                         "decaying in park / guard hold; kept inside the caps, pre-flighted at its clamp; recorded")
    ap.add_argument("--chain", default=None, metavar="DIR",
                    help="with --trajectory: do not return after it; hold its last point and play DIR/seg_001.json, "
                         "seg_002.json, ... as they appear (each checked first; a refused one -> seg_NNN.refused.json "
                         "and the hold goes on); DIR/finish, or no next segment within --chain-wait s -> return to "
                         "the fold and switch off")
    ap.add_argument("--chain-wait", type=float, default=CHAIN_WAIT_S, metavar="S")
    ap.add_argument("--trace-correction", default=None, metavar="FILE",
                    help="this run only, needs --chain: crackvision.trace_correction/1 file; a chain segment that "
                         "carries a trace_correction basis is pre-flighted over the whole correction envelope and, "
                         "while it plays, follows DIR/trace_correction.json within the file's corridor and rate "
                         "(hard limits |c| <= 6 mm, 0 <= h <= 8 mm, <= 5 mm/s); recorded in the run summary")
    ap.add_argument("--state-file", default=None, metavar="FILE",
                    help="publish the measured arm pose here ~20 times a second (JSON, atomic replace; physical "
                         "joint angles, J1 reference removed) so a camera capture can be tied to it; output only")
    ap.add_argument("--guard-sim", action="store_true",
                    help="with --simulate: put arm_guard (repo config, approval checked) in front of the fake bus")
    ap.add_argument("--sim-auto-go", type=float, default=None, metavar="S",
                    help="with --simulate --wait-go: give the second go S seconds after reaching zero")
    args = ap.parse_args(argv)
    if args.slow < 1.0:
        print("usage error: --slow must be >= 1", file=sys.stderr)
        return fm.EXIT_USAGE
    if args.j1_offset is not None and args.j1_here_is_zero:
        print("usage error: --j1-offset and --j1-here-is-zero are exclusive", file=sys.stderr)
        return fm.EXIT_USAGE
    if not 1.0 <= args.speed <= SPEED_MAX:
        print(f"usage error: --speed must be in [1, {SPEED_MAX}]", file=sys.stderr)
        return fm.EXIT_USAGE
    traj = None
    if args.trajectory:
        if not args.wait_go:
            print("usage error: --trajectory needs --wait-go FILE (zero, hold, then the operator's second go)",
                  file=sys.stderr)
            return fm.EXIT_USAGE
        if args.speed != 1.0:
            print("usage error: --trajectory runs at the file's own timing; slow it down with --slow, never --speed",
                  file=sys.stderr)
            return fm.EXIT_USAGE
        try:
            traj = load_trajectory(args.trajectory)
        except (OSError, ValueError) as e:
            print(f"usage error: trajectory {args.trajectory}: {e}", file=sys.stderr)
            return fm.EXIT_USAGE
    if args.chain and not args.trajectory:
        print("usage error: --chain needs --trajectory (the first segment)", file=sys.stderr)
        return fm.EXIT_USAGE
    if not 5.0 <= args.chain_wait <= 600.0:
        print("usage error: --chain-wait must be in [5, 600] s", file=sys.stderr)
        return fm.EXIT_USAGE
    if args.sim_auto_go is not None and not (args.simulate and args.wait_go):
        print("usage error: --sim-auto-go needs --simulate and --wait-go", file=sys.stderr)
        return fm.EXIT_USAGE
    global SIM_AUTO_STOP_S
    SIM_AUTO_STOP_S = 3.0 if args.sim_auto_go is not None else None
    if args.guard_sim and not args.simulate:
        print("usage error: --guard-sim only applies to --simulate (a real run always needs the guard)",
              file=sys.stderr)
        return fm.EXIT_USAGE
    try:
        gains_override = parse_gains(args.gains) if args.gains else {}
        ff_bias = parse_ff_bias(args.ff_bias) if args.ff_bias else {}
    except ValueError as e:
        print(f"usage error: --gains / --ff-bias: {e}", file=sys.stderr)
        return fm.EXIT_USAGE
    try:
        friction_override = parse_friction(args.friction) if args.friction else {}
    except ValueError as e:
        print(f"usage error: --friction: {e}", file=sys.stderr)
        return fm.EXIT_USAGE
    gmodel = None
    if args.gravity_model:
        try:
            gmodel = load_gravity_model(args.gravity_model)
        except (OSError, ValueError, UnicodeDecodeError) as e:
            print(f"usage error: --gravity-model {args.gravity_model}: {e}", file=sys.stderr)
            return fm.EXIT_USAGE
    fmodel = omodel = None
    for flag, value in (("--friction-model", args.friction_model), ("--observer", args.observer)):
        if value and not args.gravity_model:
            print(f"usage error: {flag} needs --gravity-model (its terms are trimmed against the fitted gravity at "
                  "the cap, and the friction level uses that gravity)", file=sys.stderr)
            return fm.EXIT_USAGE
    if args.friction_model:
        try:
            joints, sha = ff_laws.load_friction_model(args.friction_model)
        except (OSError, ValueError, TypeError, UnicodeDecodeError) as e:
            print(f"usage error: --friction-model {args.friction_model}: {e}", file=sys.stderr)
            return fm.EXIT_USAGE
        both = sorted(set(joints) & set(friction_override))
        if both:
            print(f"usage error: --friction names {both}, which --friction-model {args.friction_model} also covers "
                  "(one friction law per joint)", file=sys.stderr)
            return fm.EXIT_USAGE
        fmodel = {"file": str(Path(args.friction_model).expanduser().resolve()), "sha256": sha, "joints": joints}
    if args.observer:
        try:
            joints, top, sha = ff_laws.load_observer(args.observer)
        except (OSError, ValueError, TypeError, UnicodeDecodeError) as e:
            print(f"usage error: --observer {args.observer}: {e}", file=sys.stderr)
            return fm.EXIT_USAGE
        omodel = {"file": str(Path(args.observer).expanduser().resolve()), "sha256": sha} | top | {"joints": joints}
    tmodel = None
    if args.trace_correction:
        if not args.chain:
            print("usage error: --trace-correction needs --chain (the basis comes with a chain segment and the "
                  "commands with DIR/trace_correction.json)", file=sys.stderr)
            return fm.EXIT_USAGE
        try:
            tcfg, sha = tcm.load_config(args.trace_correction)
        except (OSError, ValueError, TypeError, UnicodeDecodeError) as e:
            print(f"usage error: --trace-correction {args.trace_correction}: {e}", file=sys.stderr)
            return fm.EXIT_USAGE
        tmodel = {"file": str(Path(args.trace_correction).expanduser().resolve()), "sha256": sha, "config": tcfg}
    global SPEED
    SPEED = args.speed
    if not args.simulate and not args.check_only and not (args.operator_go and args.operator_go.strip()):
        print("usage error: --operator-go must quote the operator's go", file=sys.stderr)
        return fm.EXIT_USAGE
    if rt is None:
        fm_args = argparse.Namespace(out_dir=args.out_dir, simulate=args.simulate, simulate_fault="none", gravity=False)
        rt = fm.make_runtime(fm_args)
        if isinstance(rt, int):
            return rt
        if args.simulate:
            bus_factory = None
    choreo = [(T if T is AUTO else T * args.slow / args.speed, wp) for T, wp in CHOREOS[args.choreo]]
    log = rt.log
    gm = gravity.GravityModel(extra=tuple(gmodel["extra"])) if gmodel else gravity.GravityModel()
    stem = f"traj_{Path(args.trajectory).stem}" if traj else f"demo_{args.choreo}"
    base = Path(rt.out_dir) / f"{stem}_{time.strftime('%Y%m%dT%H%M%SZ', time.gmtime())}" \
                              f"{'_SIM' if rt.simulated else ''}"
    Path(rt.out_dir).mkdir(parents=True, exist_ok=True)
    summary: dict = {"script": "demo_move.py", "version": SCRIPT_VERSION,
                     "choreo": "trajectory" if traj else args.choreo, "slow": args.slow, "speed": args.speed,
                     "trajectory": traj[0] if traj else None,
                     "plan_cap": {m: PLAN_VEL_MAX[m] * args.speed for m in PLAN_VEL_MAX},
                     "vel_abort": {m: VEL_ABORT[m] * args.speed for m in VEL_ABORT},
                     "operator_go": args.operator_go, "gains": dict(GAINS) | gains_override,
                     "gains_override": gains_override, "ff_bias": ff_bias,
                     "gravity_scale": dict(GRAV_SCALE) | (gmodel["scale"] if gmodel else {}),
                     "gravity_model": None if gmodel is None else {k: gmodel[k] for k in (
                         "file", "sha256", "urdf_sha256", "scale", "created_utc", "extrapolated")}
                     | {"bodies": [list(b) for b in gmodel["extra"]], "ff_limit_margin_nm": FF_LIMIT_MARGIN_NM},
                     "friction": dict(FRICTION) | friction_override, "friction_override": friction_override,
                     "friction_model": None if fmodel is None else dict(fmodel),
                     "observer": None if omodel is None else dict(omodel),
                     "simulated": rt.simulated}
    if tmodel is not None:                              # only with the flag: the summary is otherwise as before
        summary["trace_correction"] = dict(tmodel)
    t_wall0 = time.time()
    saved_gains = dict(GAINS)
    saved_scale = dict(GRAV_SCALE)
    saved_friction = dict(FRICTION)
    global GM_PLAIN
    GM_PLAIN = None
    GM_COVERED.clear()
    if gmodel:
        GM_PLAIN = gravity.GravityModel()
        GM_COVERED.update(gmodel["scale"])
        GRAV_SCALE.update(gmodel["scale"])
        log(f"gravity model for this run: {gmodel['file']} (sha256 {gmodel['sha256'][:16]}...): "
            f"{len(gmodel['extra'])} extra point masses, {sum(kg for *_, kg in gmodel['extra']):.2f} kg; gravity scale "
            + ", ".join(f"{n} {v:g}" for n, v in gmodel["scale"].items())
            + f" (instead of URDF x {', '.join(f'{n} {saved_scale[n]:g}' for n in gmodel['scale'])}); the part above "
            f"the plain URDF fades in over {SETTLE_S:g} s; Coulomb term kept {FF_LIMIT_MARGIN_NM} Nm inside the caps"
            + ("; EXTRAPOLATED outside the logged poses" if gmodel.get("extrapolated") else ""))
    GAINS.update(gains_override)
    FF_BIAS.clear()
    FF_BIAS.update(ff_bias)
    if ff_bias:
        log("feed-forward bias for this run (path only): " + ", ".join(f"{n} {b:+g} Nm" for n, b in ff_bias.items()))
    FRICTION.update(friction_override)
    if friction_override:
        log("Coulomb friction feed-forward for this run: " + ", ".join(
            f"{n} {x:g} Nm (tuned {saved_friction[n]:g})" for n, x in friction_override.items()))
    if gains_override:
        log("gains override for this run: " + ", ".join(f"{n} kp {kp:g} kd {kd:g}" for n, (kp, kd) in gains_override.items()))
    FF_FRICTION_MODEL.clear()
    FF_OBSERVER.clear()
    if fmodel:
        FF_FRICTION_MODEL.update(fmodel["joints"])
        log(f"friction model for this run: {fmodel['file']} (sha256 {fmodel['sha256'][:16]}...): Dahl friction "
            "feed-forward instead of the Coulomb tanh term on " + ", ".join(
                f"{n} (eta {p['eta']:g} x ({p['f0_nm']:g} + {p['mu']:g} x |gravity|) Nm, z0 {p['z0_rad'] * 1000:g} "
                f"mrad)" for n, p in fmodel["joints"].items())
            + f"; other joints keep the tanh term; kept {FF_LIMIT_MARGIN_NM} Nm inside the caps")
    if omodel:
        FF_OBSERVER.update({k: omodel[k] for k in ("joints", "freeze_after_s", "decay_s")})
        log(f"observer for this run: {omodel['file']} (sha256 {omodel['sha256'][:16]}...): " + ", ".join(
            f"{n} {p['bw_hz']:g} Hz +-{p['clamp_nm']:g} Nm" for n, p in omodel["joints"].items())
            + f"; frozen after {omodel['freeze_after_s']:g} s with the reference still, decays over "
              f"{omodel['decay_s']:g} s in park / guard hold; kept {FF_LIMIT_MARGIN_NM} Nm inside the caps")
    TC_CONFIG.clear()
    if tmodel:
        TC_CONFIG.update(tmodel["config"])
        tc = tmodel["config"]
        log(f"trace correction for this run: {tmodel['file']} (sha256 {tmodel['sha256'][:16]}...): chain segments with "
            f"a basis follow {args.chain}/{tcm.CMD_FILE} within c {list(tc['c_mm'])} mm, h {list(tc['h_mm'])} mm, "
            f"{tc['rate_mm_s']:g} mm/s, hold after {tc['hold_after_s']:g} s, back to 0 after {tc['decay_after_s']:g} s, "
            f"<= {tc['joint_offset_max_mrad']:g} mrad per joint; each such segment is pre-flighted over that envelope")
        if traj and "trace_correction" in traj[0]:
            log(f"trace correction: {Path(args.trajectory).name} carries a basis, but only chain segments are "
                "corrected: ignored for this first trajectory")
    try:
        return _run(args, rt, bus_factory, choreo, gm, base, summary, sim_setup, traj)
    finally:
        TC_CONFIG.clear()
        FF_FRICTION_MODEL.clear()
        FF_OBSERVER.clear()
        GAINS.clear()
        GAINS.update(saved_gains)
        GRAV_SCALE.clear()
        GRAV_SCALE.update(saved_scale)
        FRICTION.clear()
        FRICTION.update(saved_friction)
        GM_PLAIN = None
        GM_COVERED.clear()
        if GUARD is not None:
            summary["guard"] = {"simulated": bool(rt.simulated), "config_sha256": GUARD.cfg.sha256,
                                "latched_at_end": GUARD.latched,
                                "events": [e for e in GUARD.events if e.get("t_wall", 0) >= t_wall0]}
        Path(f"{base}.json").write_text(json.dumps(summary, indent=2, default=str))
        log(f"summary: {base}.json")


def _run(args, rt, bus_factory, choreo, gm, base, summary, sim_setup, traj=None) -> int:
    global GUARD, GUARD_ERRORS, OFF_FILE
    OFF_FILE = None
    log, clock, sleep = rt.log, rt.clock, rt.sleep
    CallError = rt.mb.CallError
    if getattr(rt.mb, "__version__", "?") != fm.MOTORBRIDGE_VERSION:
        summary["outcome"] = "refused"
        log(f"REFUSED: motorbridge {getattr(rt.mb, '__version__', '?')} != {fm.MOTORBRIDGE_VERSION}")
        return fm.EXIT_REFUSED
    GUARD, GUARD_ERRORS = None, ()
    if not rt.simulated:
        why = guard_missing()
        if why:
            summary["outcome"] = "refused"
            log(f"REFUSED (nothing was enabled): {why}")
            return fm.EXIT_REFUSED
        import arm_guard
        GUARD, GUARD_ERRORS = arm_guard.guard(), (arm_guard.GuardError,)
    if rt.check_host:
        try:
            fm.host_prechecks(args.port)
        except fm.Refused as e:
            summary["outcome"] = "refused"
            log(f"REFUSED: {e}")
            return fm.EXIT_REFUSED
    if bus_factory is None and rt.simulated:
        import fakebus
        bus = fakebus.FakeBus()
        rt.mb = bus.mod
        rt.clock, rt.sleep = bus.clock, bus.clock.sleep
        clock, sleep = rt.clock, rt.sleep
        bus_factory = bus.factory
        # the fake plant's constant load: URDF x the tuned scales at the rest pose. With --gravity-model the plant
        # stays exactly that (only the commands change), so a rehearsal compares the command side on the same plant;
        # the fake bus has no rest contact at the fold, which the real forearm sits on at enable.
        plant_gm, plant_scale = (gm, GRAV_SCALE) if GM_PLAIN is None else \
            (GM_PLAIN, {n: fm.TUNED[n][2] for n in fm.TUNED} | {"j7": 0.0})
        for n, tq in plant_gm.hold_torques(dict(bus.rest)).items():
            bus.sims[n].load = -tq * plant_scale[n]
        for n, (inertia, coulomb) in {"j1": (0.3, 1.0), "j2": (0.5, 1.0), "j3": (0.3, 2.3)}.items():
            bus.sims[n].inertia, bus.sims[n].coulomb = inertia, coulomb    # measured 2026-10-17 (friction)
        if sim_setup:
            sim_setup(bus)
        if args.guard_sim:
            import arm_guard
            try:
                GUARD, bus_factory = guarded_fakebus(bus, Path(rt.out_dir))
            except arm_guard.GuardConfigError as e:
                summary["outcome"] = "refused"
                log(f"REFUSED: arm_guard config: {e}")
                return fm.EXIT_REFUSED
            GUARD_ERRORS = (arm_guard.GuardError,)
    factory = bus_factory or rt.mb.Controller.from_dm_serial
    raw_ctrl = factory(args.port, fm.BAUD)
    raw: dict[str, Any] = {}
    fm.ACTIVE, fm.HOLD_OTHERS = "j1", True          # precheck: every motor must be in MIT mode
    try:
        for name, mid, fid, model in fm.MOTORS:
            raw[name] = raw_ctrl.add_damiao_motor(mid, fid, model)
        ro = {n: fm.ReadOnlyMotor(n, m) for n, m in raw.items()}
        try:
            readings = fm.precheck_bus(ro, rt)
        except fm.Refused as e:
            # one retry: a single missed register read has refused several runs on 2026-10-17
            log(f"pre-check failed once ({e}); retrying")
            try:
                readings = fm.precheck_bus(ro, rt)
            except fm.Refused as e2:
                summary["outcome"] = "refused"
                log(f"REFUSED (nothing was enabled): {e2}")
                return fm.EXIT_REFUSED
        start = {n: readings[n]["pos"] for n in NAMES}
        summary["start"] = start
        if EARLY_STOP["n"]:
            return early_refusal(summary, log)
        # The waypoints are absolute angles: they assume encoder zero = the folded pose (set by the vendor,
        # never changed). Starting in the fold proves it before a big move (a re-zeroed motor would read far off).
        global J1_OFFSET, J2_ALLOW_DROOP
        ref_file = Path(args.j1_ref_file).expanduser() if args.j1_ref_file else None
        if ref_file is not None and not args.j1_here_is_zero:
            # reuse the saved reference only if J1 reads forward or audience relative to it; anything else means
            # a power cycle (J1 loses its turn count) or a hand move -> the operator must re-reference
            try:
                saved = json.loads(ref_file.read_text())["offset"]
            except (OSError, ValueError, KeyError):
                saved = None
            q1 = start["j1"]
            if saved is None or min(abs(q1 - saved), abs(q1 - saved - AUDIENCE_J1)) > 0.15:
                summary["outcome"] = "refused_j1_reference_unknown"
                log(f"REFUSED (nothing was enabled): J1 reads {q1:+.4f}, which is neither forward nor the audience "
                    f"relative to the saved reference {saved}. Turn the base to FORWARD by hand and re-reference.")
                return EXIT_J1_UNKNOWN
            args.j1_offset = saved
        if args.j1_offset is not None:
            J1_OFFSET = args.j1_offset      # today's reference, reused while the power stays on
        else:
            J1_OFFSET = start["j1"] if args.j1_here_is_zero else 0.0
        J2_ALLOW_DROOP = bool(args.j1_here_is_zero or args.j1_offset is not None)
        summary["j1_offset"] = J1_OFFSET
        if args.j1_here_is_zero and ref_file is not None:
            ref_file.write_text(json.dumps({"offset": J1_OFFSET, "set_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ",
                                                                                        time.gmtime())}))
            log(f"J1 reference saved to {ref_file}")
        if args.j1_here_is_zero:
            log(f"J1 reference: the operator turned J1 to the original forward direction; its reading "
                f"{J1_OFFSET:+.4f} rad is J1 zero for this run (software offset)")

        def _off(n: str, q: float) -> bool:
            if args.j1_offset is not None and n == "j1":   # forward or facing the audience, relative to the offset
                return min(abs(q - J1_OFFSET), abs(q - J1_OFFSET - AUDIENCE_J1)) > 0.15
            if args.j1_here_is_zero and n == "j1":
                return False            # J1 is the reference by definition
            if J2_ALLOW_DROOP and n == "j2":
                return not -START_TOL_DEFAULT <= q <= J2_DROOP_MAX
            if n == "j1" and abs(q - AUDIENCE_J1) <= 0.15:
                return False            # folded but already facing the audience
            return abs(q) > START_TOL_RAD.get(n, START_TOL_DEFAULT)
        off = [f"{n} {q:+.3f}" for n, q in start.items() if _off(n, q)]
        if off:
            summary["outcome"], summary["refusal"] = "refused", f"not in the folded rest: {off}"
            log(f"REFUSED (nothing was enabled): not starting from the folded rest (|q| > "
                f"{START_TOL_DEFAULT} rad): {', '.join(off)}. Put the arm in its fold; if it IS folded, a motor "
                "zero may have changed -> stop and check.")
            return fm.EXIT_REFUSED
        measured = dict(start)
        zeroing = None
        go_file = Path(args.wait_go).expanduser() if args.wait_go else None
        if go_file is not None:
            # 2026-10-17 operator: go to zero and hold first; the demo starts on the second go (a file the Claude
            # session creates with the operator's words). The demo then starts and ends at zero.
            start = {n: 0.0 for n in NAMES} | {"j1": measured["j1"]}   # J1 stays; the choreography turns it
            # (with --j1-here-is-zero, measured j1 IS zero: no base rotation while zeroing)
            T_z = max(3.0, max(1.875 * abs(measured[n] - start[n]) / PARK_SPEED for n in NAMES))
            zeroing = Path_(measured, [(T_z, dict(start))], j1_offset=False)   # absolute targets (no double offset)
            OFF_FILE = go_file.parent / "DEMO_OFF"
            try:
                go_file.unlink(missing_ok=True)
                OFF_FILE.unlink(missing_ok=True)
            except OSError as e:
                summary["outcome"] = "refused"
                log(f"REFUSED: cannot clear a stale go/off file next to {go_file}: {e}")
                return fm.EXIT_REFUSED
        if args.chain:
            cdir = Path(args.chain).expanduser()
            try:
                cdir.mkdir(parents=True, exist_ok=True)
                stale = sorted(p.name for p in cdir.iterdir() if p.name.startswith("seg_") or p.name == "finish")
            except OSError as e:
                stale = [f"cannot use the chain directory: {e}"]
            if stale:
                summary["outcome"], summary["refusal"] = "refused", f"chain directory not empty: {stale[:5]}"
                log(f"REFUSED (nothing was enabled): the chain directory {cdir} already holds {stale[:5]}: "
                    "use a fresh directory per run")
                return fm.EXIT_REFUSED
        if traj:
            path = TrajPath(start, traj[1], traj[2], args.slow, ret=not args.chain)
            problems = check_path_sampled(path, gm, start)
            if args.chain:
                problems += chain_return_problems(path.end, start, gm, args.slow)
        else:
            path = Path_(start, choreo)
            problems = check_path(path, gm, start)
        if problems:
            summary["outcome"], summary["refusal"] = "refused", problems
            log("REFUSED (path check; nothing was enabled):\n  " + "\n  ".join(problems))
            return fm.EXIT_REFUSED
        if traj:
            # the kind of every segment (a zero-length approach/return is dropped, so the trajectory may be seg 0):
            # tools/analyze_run_gains.py picks the trajectory segment by kind from here
            summary["path_kinds"] = [[k, round(seg[1], 4)] for k, seg in zip(path.kinds, path.segs)]
            pieces = ", ".join(f"{k} {seg[1]:.1f} s" for k, seg in zip(path.kinds, path.segs))
            log(f"pre-checks OK; path OK: trajectory {Path(args.trajectory).name} ({traj[0]['n_points']} points, "
                f"purpose {traj[0].get('purpose')!r}, x{args.slow:g} slower): {pieces}; gripper stays >= "
                f"{TABLE_Z_MIN} m above the base plane")
            peaks = sampled_peaks(path)
        else:
            log(f"pre-checks OK; path OK: {len(choreo)} segments, {path.duration:.1f} s + settle/hold, gripper stays "
                f">= {TABLE_Z_MIN} m above the base plane")
            peaks = {n: max(1.875 * abs(qb[n] - qa[n]) / T for _, T, qa, qb in path.segs) for n in NAMES}
        if GUARD is not None:
            pf = guard_preflight(path, zeroing, measured, start, gm)
            summary["guard_preflight"] = {k: pf[k] for k in ("problems", "warnings", "offsets", "n_ticks")} \
                | {"min_keepout_m": pf["min_keepout_m"], "gravity_margin_nm": pf.get("gravity_margin_nm")} \
                | ({"worst_case_total_margin_nm": pf["worst_case_total_margin_nm"]}
                   if "worst_case_total_margin_nm" in pf else {})
            if pf["problems"]:
                summary["outcome"], summary["refusal"] = "refused", ["arm_guard: " + x for x in pf["problems"]]
                log("REFUSED (arm_guard pre-flight: the guard would stop this run; nothing was enabled):\n  "
                    + "\n  ".join(pf["problems"]))
                return fm.EXIT_REFUSED
            if args.chain:
                pr = chain_preflight(ReturnPath(path.end, start, args.slow), measured, gm)
                if pr["problems"]:
                    summary["outcome"], summary["refusal"] = "refused", ["arm_guard (return): " + x for x in pr["problems"]]
                    log("REFUSED (arm_guard pre-flight of the return to the fold; nothing was enabled):\n  "
                        + "\n  ".join(pr["problems"]))
                    return fm.EXIT_REFUSED
            for wmsg in pf["warnings"]:
                log(f"WARNING (arm_guard pre-flight): {wmsg}")
            turns = {n: round(o / (2 * math.pi)) for n, o in pf["offsets"].items() if o}
            log(f"arm_guard pre-flight OK: {pf['n_ticks']} command cycles x {len(NAMES)} motors accepted; keep-out "
                f"margin >= {pf['min_keepout_m'] * 1000:.0f} mm" + (f"; whole-turn offsets {turns}" if turns else ""))
        summary["planned_peak_rad_s"] = peaks
        log(f"speed x{SPEED:g}: planned peaks " + ", ".join(f"{n} {v:.2f}" for n, v in peaks.items())
            + f" rad/s; velocity aborts {vel_abort('4340P'):.2f} (J1-J3) / {vel_abort('4310'):.2f} (J4-J7) rad/s; "
              f"tracking abort {TRACK_ABORT_RAD} rad")
        log("start: " + ", ".join(f"{n} {q:+.3f}" for n, q in start.items()))
        log("ABORT -> controlled PARK back to this start pose, then all motors off. 24 V switch = e-stop: "
            "cutting it while raised DROPS the arm.")
        if EARLY_STOP["n"]:
            return early_refusal(summary, log)
        if args.check_only:
            summary["outcome"] = "check_ok"
            return fm.EXIT_OK
        log(f"confirmation: the operator's go, given in chat: {args.operator_go!r}")
        motors = {n: DemoMotor(n, raw[n]) for n in NAMES}
        if go_file is not None:
            log(f"mode: enable, move to zero over {zeroing.duration:.1f} s, HOLD; the demo starts when {go_file} "
                f"appears (the operator's second go), or everything is disabled after {MAX_WAIT_S:.0f} s")
        if args.chain:
            log(f"chain: after the first segment the arm HOLDS and plays {args.chain}/seg_NNN.json as they appear "
                f"(each checked first); {args.chain}/finish or {args.chain_wait:.0f} s without one -> back to the fold")
        return control(args, rt, raw_ctrl, motors, path, start, gm, base, summary, measured, zeroing, go_file)
    finally:
        for m in raw.values():
            try:
                m.close()
            except Exception:  # noqa: BLE001
                pass
        for f in ("close_bus", "close"):
            try:
                getattr(raw_ctrl, f)()
            except Exception:  # noqa: BLE001
                pass


def control(args, rt, raw_ctrl, motors, path: Path_, start, gm, base, summary, measured=None, zeroing=None,
            go_file=None) -> int:
    log, clock, sleep = rt.log, rt.clock, rt.sleep
    CallError = rt.mb.CallError
    fresh = {n: fm.Freshness(clock, CallError) for n in NAMES}
    q_meas = dict(measured if measured is not None else start)
    enabled: list[str] = []
    stats = {"n_cmd": 0, "max_err": {n: 0.0 for n in NAMES}, "max_gap_s": 0.0, "parked": False}
    trigger: Optional[Abort] = None
    stop = {"n": 0}
    old = {}

    def on_signal(signum, _frame):  # noqa: ANN001
        stop["n"] += 1

    if rt.install_signals:
        for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
            old[sig] = signal.signal(sig, on_signal)
    if EARLY_STOP["n"] or stop["n"]:     # a Ctrl-C before this point: nothing is enabled yet -> refuse
        for sig, h in old.items():
            signal.signal(sig, h)
        return early_refusal(summary, log)
    fh = open(f"{base}.csv", "w", newline="")
    w = csv.writer(fh)
    w.writerow(["t_s", "mode", "seg"] + [f"{n}_{k}" for n in NAMES for k in ("ref", "pos", "vel", "torq", "ff")])
    state_file = Path(args.state_file).expanduser() if getattr(args, "state_file", None) else None
    state_next = [-math.inf]
    q_vel = {n: 0.0 for n in NAMES}
    q_torq = {n: 0.0 for n in NAMES}
    last_ff = {n: 0.0 for n in NAMES}
    cur = {"kinds": getattr(path, "kinds", None), "chain_k": 0, "played": 0, "refused": 0}
    # --friction-model / --observer: the ONLY law state of the run (the pre-flight and the chain check thread use
    # worst_case_laws(), never this object)
    laws = LoopLaws(FF_FRICTION_MODEL, FF_OBSERVER, clock) if laws_in_use() else None
    # audit 2026-11-18 (F2): a law that raises is dropped for the rest of the run (default feed-forward from then on)
    # and the run aborts to a normal park; the park and guard hold never call it again
    law_state: dict = {"on": laws is not None, "failure": None, "abort": None}

    def law_failed(where: str, e: Exception) -> None:
        if not law_state["on"]:
            return
        detail = f"{where}: {type(e).__name__}: {e}"
        law_state.update(on=False, failure=detail, abort=Abort(
            "ff_law", f"--friction-model / --observer failed ({detail}); dropped, default feed-forward", True))
        stats["ff_law_failure"] = detail
        log(f"ERROR: --friction-model / --observer law failed ({detail}). Dropped for the rest of this run: the "
            "feed-forward is the default one from here on (gravity model + its flat friction term, same trim at the "
            "cap); aborting to a park")

    def begin_laws(q_ref: dict, v_ref: dict, mode: str, q_fric: Optional[dict] = None) -> None:
        if not law_state["on"]:
            return
        try:
            laws.begin(q_ref, v_ref, mode, q_fric)
        except Exception as e:  # noqa: BLE001
            law_failed("begin", e)
    begin = begin_laws if laws is not None else None
    # --trace-correction: the ONLY correction state of the run (the chain check thread only builds bases)
    tcl = tcm.LoopCorrection(TC_CONFIG, Path(args.chain).expanduser(), clock, log, time.time_ns, time.perf_counter) \
        if TC_CONFIG and getattr(args, "chain", None) else None
    tc_fh = None
    if tcl is not None:
        try:
            tc_fh = open(f"{base}{TC_SUFFIX}", "w", newline="")
            tcl.csv_w = csv.writer(tc_fh)
            tcl.csv_w.writerow(tcm.TC_CSV_HEAD)
        except Exception as e:  # noqa: BLE001
            log(f"WARNING: trace correction side file {base}{TC_SUFFIX}: {e}; not writing it this run")
            tcl.csv_w = None
    # <base>.aux.csv (every run): temperatures + law state, <= 1 row/s; never raises into the loop
    last_st: dict = {}
    temps: dict = {}
    aux = {"fh": None, "w": None, "next": -math.inf, "warned": False}
    try:
        aux["fh"] = open(f"{base}{AUX_SUFFIX}", "w", newline="")
        aux["w"] = csv.writer(aux["fh"])
        aux["w"].writerow(["t_s", "mode"] + [f"{n}_{k}" for n in NAMES for k in ("t_mos", "t_rotor", "obs_ff", "dahl_u")]
                          + (tcm.AUX_HEAD if tcl is not None else []))
    except Exception as e:  # noqa: BLE001
        log(f"WARNING: aux file {base}{AUX_SUFFIX}: {e}; no temperature side file this run")
        aux["w"] = None

    def aux_step(t: float, mode: str) -> None:
        """Temperatures (start / max / end) every cycle; one aux row per AUX_PERIOD_S. Never raises."""
        try:
            for n, st in last_st.items():
                for k in ("t_mos", "t_rotor"):
                    v = getattr(st, k, None)
                    if isinstance(v, (int, float)) and math.isfinite(v):
                        r = temps.setdefault(n, {}).setdefault(k, {"start": v, "max": v, "end": v})
                        r["end"] = v
                        if v > r["max"]:
                            r["max"] = v
            if aux["w"] is None:
                return
            now = clock()
            if now < aux["next"]:
                return
            aux["next"] = now + AUX_PERIOD_S
            obs = laws.obs.ff if law_state["on"] and laws.obs is not None else {}
            dahl = laws.dahl.u if law_state["on"] and laws.dahl is not None else {}
            row = [f"{t:.3f}", mode]
            for n in NAMES:
                st = last_st.get(n)
                tm, tr = (getattr(st, "t_mos", None), getattr(st, "t_rotor", None)) if st is not None else (None, None)
                row += ["" if tm is None else f"{tm:.1f}", "" if tr is None else f"{tr:.1f}",
                        f"{obs[n]:+.4f}" if n in obs else "", f"{dahl[n]:+.4f}" if n in dahl else ""]
            if tcl is not None:
                row += tcl.aux_cols()
            aux["w"].writerow(row)
            aux["fh"].flush()
        except Exception as e:  # noqa: BLE001
            if not aux["warned"]:
                aux["warned"] = True
                try:
                    log(f"WARNING: aux file: {type(e).__name__}: {e}; no longer writing it")
                except Exception:  # noqa: BLE001
                    pass
            aux["w"] = None
    if state_file is not None:
        try:
            state_file.unlink(missing_ok=True)   # never let a stale pose from an earlier run be read
        except OSError as e:
            log(f"WARNING: --state-file {state_file}: {e}; not publishing the arm state")
            state_file = None

    def publish_state(t: float, mode: str, seg: int, q_ref: dict) -> None:
        """--state-file: the measured pose for crackvision.crack_trace (a camera capture at the scan pose). Never
        raises into the control loop: a write error only stops the publishing."""
        nonlocal state_file
        now = clock()
        if state_file is None or now < state_next[0]:
            return
        state_next[0] = now + STATE_PERIOD_S
        phys = {n: q_meas[n] - (J1_OFFSET if n == "j1" else 0.0) for n in NAMES}
        doc = {"schema": "rebot.arm_state/1", "script_version": SCRIPT_VERSION, "wall_time_ns": time.time_ns(),
               "simulated": bool(args.simulate), "t_s": round(t, 4), "mode": mode, "seg": seg,
               "segment_kind": ("chain_hold" if mode == "chain_hold" else
                                (cur["kinds"][seg] if cur["kinds"] and 0 <= seg < len(cur["kinds"]) else None)),
               "chain_index": cur["chain_k"], "chain_played": cur["played"], "chain_refused": cur["refused"],
               "joint_names": TRAJ_JOINTS, "positions_rad": [round(phys[f"j{i}"], 6) for i in range(1, 7)],
               "ref_rad": [round(q_ref[f"j{i}"] - (J1_OFFSET if i == 1 else 0.0), 6) for i in range(1, 7)],
               "velocity_rad_s": [round(q_vel[f"j{i}"], 5) for i in range(1, 7)], "gripper_rad": round(q_meas["j7"], 5),
               "torque_nm": [round(q_torq[f"j{i}"], 4) for i in range(1, 7)],
               "ff_nm": [round(last_ff[f"j{i}"], 4) for i in range(1, 7)]}
        if tcl is not None:   # ref_rad above = the command sent; here what was applied in this cycle + the plan
            try:
                doc["trace_correction"] = tcl.state_doc(J1_OFFSET)
            except Exception as e:  # noqa: BLE001  (reporting only: never into the loop, the park or the hold)
                doc["trace_correction"] = None
                if not stats.get("tc_state_doc_warned"):
                    stats["tc_state_doc_warned"] = True
                    log(f"WARNING: trace correction state for --state-file: {type(e).__name__}: {e}")
        try:
            tmp = state_file.with_name(state_file.name + ".tmp")
            tmp.write_text(json.dumps(doc))
            os.replace(tmp, state_file)
        except OSError as e:
            log(f"WARNING: --state-file {state_file}: {e}; no longer publishing the arm state")
            state_file = None

    def ff_for(q: dict, v_ref: dict, fade: float, bias: float = 0.0, clamp: bool = False) -> dict:
        out = None
        if law_state["on"]:
            try:
                out = feed_forward(gm, q, v_ref, fade, bias, laws=laws.hook)
            except Exception as e:  # noqa: BLE001  (F2: never let a law bug stop the park / hold)
                law_failed("feed-forward", e)
        if out is None:                             # no laws, or they were just dropped: the default feed-forward
            out = feed_forward(gm, q, v_ref, fade, bias)
        if clamp:                                   # park / guard hold only: never abort there, hold inside the cap
            return clamp_ff(out)
        for n, ff in out.items():
            cap = fm.FF_CAP_BY_MODEL[fm.MODEL_OF[n]]
            if abs(ff) > cap:
                raise Abort("gravity", f"{n} feed-forward {ff:+.2f} Nm > {cap}", True)
        return out

    def cycle(q_ref: dict, v_ref: dict, ff: dict, mode: str, seg: int, t: float, track_lim: float,
              t_prev: list) -> None:
        now = clock()
        gap = now - t_prev[0]
        stats["max_gap_s"] = max(stats["max_gap_s"], gap)
        if gap > STALL_S:
            raise Abort("stream", f"{gap * 1000:.0f} ms between command cycles", True)
        t_prev[0] = now
        for n in NAMES:
            try:
                motors[n].send_mit(q_ref[n], v_ref[n], *GAINS[n], ff[n])
            except CallError as e:
                raise Abort("bus", f"{n} send_mit: {e}", False) from e
            except GUARD_ERRORS as e:   # the guard already sent a hold and latched: never park/disable past it
                raise Abort("guard", f"{n}: {e}", True) from e
        if GUARD is not None and GUARD.latched and mode != "guard_hold":
            raise Abort("guard", f"latched: {GUARD.latched}", True)   # latched without a fault reaching us
        stats["n_cmd"] += 1
        row = [f"{t:.4f}", mode, seg]
        first: Optional[Abort] = None
        for n in NAMES:
            st = motors[n].get_state()
            fresh[n].observe(motors[n], st)
            if fresh[n].age() > STALE_S:
                first = first or Abort("stale", f"{n}: no fresh feedback for {fresh[n].age():.2f} s", False)
            if st is None:
                row += [f"{q_ref[n]:+.4f}", "", "", "", f"{ff[n]:+.3f}"]
                continue
            q_meas[n] = st.pos
            q_vel[n] = st.vel
            q_torq[n] = st.torq
            last_ff[n] = ff[n]
            last_st[n] = st
            row += [f"{q_ref[n]:+.4f}", f"{st.pos:+.5f}", f"{st.vel:+.4f}", f"{st.torq:+.3f}", f"{ff[n]:+.3f}"]
            if st.status_code != fm.ST_ENABLED:
                first = first or Abort("status", f"{n} reports {fm.STATUS_NAMES.get(st.status_code)}", False)
            err = abs(q_ref[n] - st.pos)
            stats["max_err"][n] = max(stats["max_err"][n], err)
            kp, kd = GAINS[n]
            if err > track_lim:
                first = first or Abort("tracking", f"{n} |ref-pos| {err:.3f} > {track_lim}", True)
            tl = kp * track_lim + kd * vel_abort(fm.MODEL_OF[n]) + fm.TORQUE_MARGIN_NM + abs(ff[n])
            if abs(st.torq) > tl:
                first = first or Abort("torque", f"{n} |torque| {abs(st.torq):.2f} > {tl:.2f}", True)
            if abs(st.vel) > vel_abort(fm.MODEL_OF[n]):
                first = first or Abort("velocity", f"{n} |vel| {abs(st.vel):.2f} > {vel_abort(fm.MODEL_OF[n]):.2f}",
                                       True)
        w.writerow(row)
        publish_state(t, mode, seg, q_ref)
        aux_step(t, mode)
        if first is not None:
            raise first

    period = 1.0 / LOOP_HZ
    outcome = "aborted"
    fade_cmd = [0.0]     # the feed-forward fade of the last command (0 at enable, min(1, t / SETTLE_S) after)
    try:
        try:
            # ---- enable one by one, each immediately holding its measured position ------------------------------
            ff0 = ff_for(q_meas, {}, 0.0)
            for n in NAMES:
                try:
                    motors[n].enable()
                except GUARD_ERRORS as e:
                    raise Abort("guard_enable", f"{n} enable refused by arm_guard: {e}", False) from e
                enabled.append(n)
                st = fm.wait_state(motors[n], rt, fm.ENABLE_CONFIRM_S,
                                   lambda s: s is not None and s.status_code == fm.ST_ENABLED)
                if st is None or st.status_code != fm.ST_ENABLED:
                    raise Abort("enable", f"{n} did not report ENABLED", False)
                q_meas[n] = st.pos
                try:
                    motors[n].send_mit(st.pos, 0.0, *GAINS[n], ff0[n])
                except GUARD_ERRORS as e:
                    raise Abort("guard", f"{n}: {e}", True) from e
                fresh[n].observe(motors[n], st)
            hold = dict(q_meas)
            log("all 7 motors ENABLED, holding the start pose; settling " + f"{SETTLE_S} s")
            t0 = clock()
            t_prev = [t0]
            next_t = t0 + period
            zero = {n: 0.0 for n in NAMES}
            t_path = None if zeroing is not None else SETTLE_S     # when the choreography starts
            t_wait = SETTLE_S + zeroing.duration if zeroing is not None else None
            last_seg = -1
            chain_dir = Path(args.chain).expanduser() if getattr(args, "chain", None) else None
            chain_on = chain_dir is not None          # True until finish/timeout: the path does not end the run
            hold_q: Optional[dict] = None
            hold_since = 0.0
            next_poll = 0.0
            pending: dict = {}
            chain_log: list = []
            summary["chain"] = chain_log
            if chain_on:
                sys.setswitchinterval(0.001)          # the segment check runs in a thread: keep this loop's turns short

            def chain_note(name: str, doc: dict) -> None:
                try:
                    tmp = chain_dir / (name + ".tmp")
                    tmp.write_text(json.dumps(doc, indent=1, default=str))
                    os.replace(tmp, chain_dir / name)
                except OSError as e:
                    log(f"WARNING: chain note {name}: {e}")

            def validate_bg(file: Path, hold: dict, box: dict) -> None:
                """box: this check's own result slot (a check abandoned after CHAIN_CHECK_TIMEOUT_S can never be
                taken for a later one's result)."""
                try:
                    box["result"] = chain_validate(file, hold, start, measured if measured is not None else start,
                                                   gm, args.slow)
                except Exception as e:  # noqa: BLE001
                    box["result"] = (None, {"file": str(file), "problems": [f"check failed: {type(e).__name__}: {e}"]})
            while True:
                poll_stop(rt, stop)
                if off_requested():
                    raise Abort("operator_off", f"switch off now: {off_requested()!r}", False)
                if stop["n"]:
                    raise Abort("signal", "Ctrl-C/SIGTERM", True)
                t = clock() - t0
                if t_path is not None and not chain_on and t >= t_path + path.duration + FINAL_HOLD_S:
                    outcome = "completed"
                    break
                if t < SETTLE_S:
                    seg, q_ref, v_ref, mode = -1, hold, zero, "settle"
                elif t_path is None and t < t_wait:
                    _, q_ref, v_ref = zeroing.at(t - SETTLE_S)
                    seg, mode = -3, "to_zero"
                elif t_path is None:
                    seg, q_ref, v_ref, mode = -4, start, zero, "wait_go"
                    if t - t_wait > MAX_WAIT_S:
                        log(f"no go within {MAX_WAIT_S:.0f} s: disabling (the arm is at zero, its folded rest)")
                        outcome = "no_go_timeout"
                        break
                    if rt.simulated and args.sim_auto_go is not None and t - t_wait >= args.sim_auto_go \
                            and not go_file.exists():
                        go_file.write_text("auto go (simulation)")
                    if go_file.exists():
                        try:
                            words = go_file.read_text().strip()
                        except OSError:
                            words = "?"
                        summary["second_go"] = words
                        log(f"second go received: {words!r}; starting the demo")
                        t_path = t
                    elif not stats.get("wait_logged"):
                        stats["wait_logged"] = True
                        log("at zero, HOLDING; waiting for the operator's go")
                elif chain_on and t >= t_path + path.duration:
                    # --chain: hold the end of the segment just played; the next one is checked in a thread
                    now_w = time.monotonic()
                    if hold_q is None:
                        hold_q, hold_since = dict(path.end), now_w
                        log(f"chain: segment {cur['chain_k']} done; HOLDING, waiting for "
                            f"seg_{cur['chain_k'] + 1:03d}.json or finish")
                        chain_note("status.json", {"state": "holding", "done": cur["chain_k"],
                                                   "played": cur["played"], "refused": cur["refused"],
                                                   "wall_time_ns": time.time_ns()})
                    seg, q_ref, v_ref, mode = -5, hold_q, zero, "chain_hold"
                    nxt = f"seg_{cur['chain_k'] + 1:03d}"
                    if "thread" in pending and ("result" in pending["box"]
                                                or now_w - pending["t0"] > CHAIN_CHECK_TIMEOUT_S):
                        newp, info = pending["box"].get("result") or (None, {
                            "file": str(chain_dir / f"{nxt}.json"),
                            "problems": [f"the check did not finish within {CHAIN_CHECK_TIMEOUT_S:.0f} s"]})
                        pending.clear()
                        cur["chain_k"] += 1
                        cur["refused" if newp is None else "played"] += 1
                        chain_log.append(info)
                        if newp is None:
                            log(f"chain: {nxt}.json REFUSED (still holding): " + "; ".join(info["problems"][:4]))
                            chain_note(f"{nxt}.refused.json", info)
                            chain_note("status.json", {"state": "holding", "done": cur["chain_k"],
                                                       "played": cur["played"], "refused": cur["refused"],
                                                       "wall_time_ns": time.time_ns()})
                            hold_since = now_w
                        else:
                            log(f"chain: {nxt}.json accepted ({info['duration_s']:.1f} s"
                                + (f", guard keep-out >= {info['guard']['min_keepout_m'] * 1000:.0f} mm"
                                   if "guard" in info else "") + "); playing")
                            chain_note(f"{nxt}.accepted.json", info)
                            path, t_path, hold_q, last_seg = newp, t, None, -1
                            cur["kinds"] = path.kinds
                            seg, q_ref, v_ref = path.at(0.0)
                            mode = "path"
                    elif "thread" not in pending and now_w >= next_poll:
                        next_poll = now_w + CHAIN_POLL_S
                        f = chain_dir / f"{nxt}.json"
                        fin = (chain_dir / "finish").exists()
                        timed_out = now_w - hold_since > args.chain_wait
                        if f.exists() and not fin:
                            import threading
                            log(f"chain: {f.name} found; checking it while holding")
                            pending["box"], pending["t0"] = {}, now_w
                            pending["thread"] = threading.Thread(target=validate_bg, args=(f, dict(hold_q), pending["box"]),
                                                                 daemon=True)
                            pending["thread"].start()
                        elif fin or timed_out:
                            why = "finish" if fin else f"no next segment within {args.chain_wait:.0f} s"
                            summary["chain_end"] = why
                            log(f"chain: {why}: returning to the fold")
                            path, t_path, hold_q, chain_on = ReturnPath(dict(path.end), start, args.slow), t, None, False
                            cur["kinds"] = path.kinds
                            seg, q_ref, v_ref = path.at(0.0)
                            mode = "path"
                            chain_note("status.json", {"state": "returning", "why": why, "wall_time_ns": time.time_ns()})
                else:
                    seg, q_ref, v_ref = path.at(t - t_path)
                    mode = "path" if seg < len(path.segs) else "final_hold"
                    if seg != last_seg and seg < len(path.segs):
                        log(f"  segment {seg}: {path.segs[seg][1]:.1f} s")
                        last_seg = seg
                q_plan = q_ref                      # the uncorrected plan (the friction model follows it)
                if tcl is not None and not stats.get("tc_failed"):
                    # --trace-correction: the command from here on is the corrected one, for all
                    try:
                        q_ref, v_ref = tcl.command(path, None if t_path is None else t - t_path, mode, seg, t, q_ref,
                                                   v_ref)
                    except Exception as e:  # noqa: BLE001  (F2: a correction bug zeroes the correction and parks)
                        stats["tc_failed"] = f"{type(e).__name__}: {e}"
                        log(f"ERROR: trace correction failed ({type(e).__name__}: {e}): correction zeroed; aborting to "
                            "a park")
                        try:
                            tcl.zero("failure")
                        except Exception as e2:  # noqa: BLE001
                            log(f"WARNING: trace correction zero: {type(e2).__name__}: {e2}")
                        raise Abort("trace_correction", f"{type(e).__name__}: {e}", True) from e
                fade_cmd[0] = min(1.0, t / SETTLE_S)
                if begin is not None:
                    # the laws follow the reference about to be sent, once a cycle; the friction model the plan
                    begin(q_ref, v_ref, mode, q_plan)
                ff = ff_for(q_meas, v_ref, fade_cmd[0],
                            bias_scale(t - t_path, path.duration) if mode == "path" and FF_BIAS else 0.0)
                if law_state["abort"] is not None:   # a law failed in this cycle (or at enable): park, no more laws
                    a, law_state["abort"] = law_state["abort"], None
                    raise a
                cycle(q_ref, v_ref, ff, mode, seg, t, TRACK_ABORT_RAD, t_prev)
                slack = next_t - clock()
                if slack > 0:
                    sleep(slack)
                    next_t += period
                else:
                    next_t = clock() + period
                if chain_dir is not None and rt.simulated:
                    time.sleep(period)          # simulated clock: pace a chain run in real time (files arrive in it)
        except Abort as a:
            trigger = a
        except CallError as e:
            trigger = Abort("bus", str(e), False)
        except Exception as e:  # noqa: BLE001
            trigger = Abort("internal", f"{type(e).__name__}: {e}", True)

        if trigger is not None:
            log(f"ABORT: [{trigger.trigger}] {trigger.detail}")
            if tcl is not None and not stats.get("tc_failed"):   # park / guard hold / the 0.5 s hold: measured pose
                try:
                    tcl.zero(f"abort {trigger.trigger}")
                except Exception as e:  # noqa: BLE001  (bookkeeping only: never in the way of the park)
                    log(f"WARNING: trace correction zero: {type(e).__name__}: {e}")
            if trigger.controllable and len(enabled) == len(NAMES):
                # park / guard hold keep the fade-in where the abort found it (an abort during the first second
                # must not step J3 from 1x to 2.5x URDF gravity)
                fade = fade_cmd[0]
                stats["ff_fade_at_abort"] = fade
                if trigger.trigger == "guard":
                    outcome = "park_guard_fault"
                else:
                    outcome = park(rt, motors, q_meas, start, ff_for, cycle, stats, stop, log, fade=fade, begin=begin)
                while outcome == "park_guard_fault":       # hold until the operator says park (reset + park)
                    outcome = guard_recover(rt, motors, q_meas, start, ff_for, cycle, stats, stop, log, fade=fade,
                                            begin=begin)
            elif enabled:
                log("the operator switches off: holding 0.5 s, then disabling all" if trigger.trigger == "operator_off"
                    else "uncontrollable fault: holding 0.5 s where possible, then disabling all")
                t_end = clock() + fm.ABORT_HOLD_S
                q_h = dict(q_meas)
                while clock() < t_end:
                    try:
                        for n in enabled:
                            motors[n].send_mit(q_h[n], 0.0, *GAINS[n], 0.0)
                    except Exception:  # noqa: BLE001
                        break
                    sleep(period)
    finally:
        not_off = []
        for n in reversed(enabled):
            try:
                motors[n].disable()
            except Exception as e:  # noqa: BLE001
                log(f"{n} disable failed: {e}; trying disable_all")
                try:
                    raw_ctrl.disable_all()
                except Exception:  # noqa: BLE001
                    pass
        for n in enabled:
            try:
                st = fm.wait_state(motors[n], rt, fm.DISABLE_CONFIRM_S,
                                   lambda s: s is not None and s.status_code == fm.ST_DISABLED)
                if st is None or st.status_code != fm.ST_DISABLED:
                    not_off.append(n)
            except Exception:  # noqa: BLE001
                not_off.append(n)
        if enabled and not not_off:
            log(f"all motors DISABLED (confirmed): {', '.join(enabled)}")
        elif not_off:
            log(f"WARNING: not confirmed DISABLED: {not_off} -> CUT 24 V NOW")
        for sig, h in old.items():
            signal.signal(sig, h)
        fh.close()
        summary.update(outcome=outcome, trigger=None if trigger is None else
                       {"id": trigger.trigger, "detail": trigger.detail}, stats=stats, csv=f"{base}.csv",
                       all_disabled_confirmed=not not_off)
        try:
            if aux["fh"] is not None:
                aux["fh"].close()
        except Exception:  # noqa: BLE001
            pass
        try:
            summary["aux_csv"] = f"{base}{AUX_SUFFIX}" if aux["fh"] is not None else None
            summary["temperatures_c"] = {n: {k: dict(r) for k, r in temps[n].items()} for n in NAMES if n in temps}
            if laws is not None:
                if isinstance(summary.get("friction_model"), dict) and laws.dahl is not None:
                    summary["friction_model"] |= {"max_abs_nm": dict(laws.max_abs["dahl"]),
                                                  "u_at_end": dict(laws.dahl.u), "reanchors": laws.n_reanchor,
                                                  "hold_fade_s": laws.fade_s}
                if isinstance(summary.get("observer"), dict) and laws.obs is not None:
                    summary["observer"] |= {"max_abs_nm": dict(laws.max_abs["obs"]), "ff_at_end_nm": dict(laws.obs.ff),
                                            "anti_windup_cycles": dict(laws.obs.n_blocked)}
                summary["law_updates"] = laws.n_updates
                summary["law_failure"] = law_state["failure"]
        except Exception as e:  # noqa: BLE001
            log(f"WARNING: temperature / law summary: {type(e).__name__}: {e}")
        if tcl is not None:
            try:
                if tc_fh is not None:
                    tc_fh.close()
                summary["trace_correction"] = dict(summary.get("trace_correction") or {}) | tcl.summary() | {
                    "tc_csv": f"{base}{TC_SUFFIX}" if tc_fh is not None else None}
            except Exception as e:  # noqa: BLE001
                log(f"WARNING: trace correction summary: {type(e).__name__}: {e}")
    log(f"outcome: {outcome}" + ("" if trigger is None else f" (trigger {trigger.trigger}: {trigger.detail})"))
    log("max |ref-pos| per joint: " + ", ".join(f"{n} {e:.3f}" for n, e in stats["max_err"].items())
        + f"; max gap {stats['max_gap_s'] * 1000:.1f} ms; csv {base}.csv")
    return fm.EXIT_OK if outcome == "completed" else fm.EXIT_ABORTED


def park(rt, motors, q_meas, start, ff_for, cycle, stats, stop, log, fade: float = 1.0, begin=None) -> str:
    """Slow min-jerk return from the measured pose to the start pose, then the caller disables all. fade = the
    feed-forward fade-in at the abort (control() passes it; kept for the whole park). begin = LoopLaws.begin with
    --friction-model / --observer (called once per park cycle with its reference, mode "park"), else None."""
    clock, sleep = rt.clock, rt.sleep
    q0 = {n: min(max(q, limits(n)[0]), limits(n)[1]) for n, q in q_meas.items()}   # e.g. J3 sagged past its stop
    start = dict(start) | {"j1": q0["j1"]}   # fold the arm; the base stays where it is (it carries no gravity)
    T = max(3.0, max(1.875 * abs(start[n] - q0[n]) / PARK_SPEED for n in NAMES))
    log(f"PARK: returning to the start pose over {T:.1f} s (Ctrl-C again = disable now)"
        + (f"; feed-forward fade-in kept at {fade:.3f} (as at the abort)" if fade < 1.0 else ""))
    stats["parked"] = True
    sigs_at_start = stop["n"]
    period = 1.0 / LOOP_HZ
    t0 = clock()
    t_prev = [t0]
    next_t = t0 + period
    try:
        while True:
            poll_stop(rt, stop)
            if off_requested():
                log(f"PARK interrupted: the operator switches off now ({off_requested()!r})")
                return "aborted_operator_off"
            if stop["n"] > sigs_at_start:
                log("PARK interrupted by a second Ctrl-C: disabling now")
                return "aborted_park_interrupted"
            t = clock() - t0
            if t >= T + 0.5:
                log("PARK complete")
                return "aborted_parked"
            qv = {n: min_jerk(q0[n], start[n], T, t) for n in q0}
            q_ref = {n: v[0] for n, v in qv.items()}
            v_ref = {n: v[1] for n, v in qv.items()}
            if begin is not None:
                begin(q_ref, v_ref, "park")
            try:
                ff = ff_for(q_meas, v_ref, fade)
            except Abort as a:   # never a step to 0 while holding under load: clamp just inside the cap instead
                ff = ff_for(q_meas, v_ref, fade, clamp=True)
                if not stats.get("park_ff_clamped"):
                    stats["park_ff_clamped"] = True
                    log(f"PARK: {a.detail}: feed-forward clamped to +-(cap - {FF_LIMIT_MARGIN_NM} Nm), not zeroed")
            try:
                cycle(q_ref, v_ref, ff, "park", -2, t, PARK_TRACK_ABORT_RAD, t_prev)
            except Abort as a:
                # keep parking through velocity/torque readings (sensor spikes); tracking/bus/stale stop the park
                if a.trigger == "guard":
                    log(f"PARK stopped by arm_guard: {a.detail}")
                    return "park_guard_fault"
                if a.trigger not in ("velocity", "torque"):
                    log(f"PARK stopped: [{a.trigger}] {a.detail}; disabling")
                    return "aborted_park_failed"
            slack = next_t - clock()
            if slack > 0:
                sleep(slack)
                next_t += period
            else:
                next_t = clock() + period
    except Exception as e:  # noqa: BLE001
        log(f"PARK error {type(e).__name__}: {e}; disabling")
        return "aborted_park_failed"


GUARD_NOTE_S = 30.0
SIM_AUTO_STOP_S = None   # --sim-auto-go: a simulated operator also says stop this long after a guard fault
SIM_MAX_PARKS = 2        # ... and after this many guard resets it says off instead
OFF_FILE: Optional[Path] = None   # --wait-go: <dir of the go file>/DEMO_OFF = switch off now


def off_requested() -> str:
    """The operator's words if DEMO_OFF exists, else ''."""
    if OFF_FILE is None or not OFF_FILE.exists():
        return ""
    try:
        return OFF_FILE.read_text().strip() or "off"
    except OSError:
        return "off"


def poll_stop(rt, stop: dict) -> None:
    """rt.stop_flag (set by tests and simulated operators) counts like one Ctrl-C."""
    if rt.stop_flag.get("why"):
        rt.stop_flag["why"] = None
        stop["n"] += 1


def guard_recover(rt, motors, q_meas, start, ff_for, cycle, stats, stop, log, fade: float = 1.0, begin=None) -> str:
    """The guard faulted: it sent a hold and latched, and now turns every command into a hold at the latched pose.
    Keep streaming (the arm keeps holding, feedback stays fresh) and wait for the operator; never disable on our
    own (a raised arm would drop). The next Ctrl-C/'stop' resets the guard with a logged reason and parks slowly to
    the fold; a Ctrl-C during that park switches off (park()'s own rule). fade = the feed-forward fade-in at the
    abort (kept here and in the park). A gap in the command stream (> STALL_S between cycles) only warns: the motors
    keep holding their last command through it (CAN timeout 0), so the hold is re-sent at once and kept."""
    clock, sleep = rt.clock, rt.sleep
    stats["guard_faults"] = stats.get("guard_faults", 0) + 1
    detail = (GUARD.latched if GUARD is not None else "") or "?"
    log(f"GUARD FAULT, HOLDING: {detail}")
    log("  The arm holds where the fault latched; nothing is switched off automatically (a raised arm would drop).")
    log("  Ctrl-C / 'stop' = reset the guard and PARK slowly to the fold. 'off' (DEMO_OFF) = switch off now, also "
        "if every park faults again: support the arm first, it DROPS. 24 V switch = e-stop (the arm DROPS).")
    sigs = stop["n"]
    period = 1.0 / LOOP_HZ
    zero = {n: 0.0 for n in NAMES}
    q_hold = {n: min(max(q, limits(n)[0]), limits(n)[1]) for n, q in q_meas.items()}   # as park(): e.g. J3 past its stop
    t0 = clock()
    t_prev = [t0]
    next_t, next_note = t0 + period, t0 + GUARD_NOTE_S
    while True:
        poll_stop(rt, stop)
        if off_requested():
            log(f"the operator switches off now ({off_requested()!r})")
            return "aborted_operator_off"
        if stop["n"] != sigs:
            break
        if begin is not None:          # --friction-model / --observer: once per hold cycle, observer decaying
            begin(q_hold, zero, "guard_hold")
        try:
            ff = ff_for(q_meas, {}, fade)
        except Abort as a:   # never a step to 0 while holding under load: clamp just inside the cap instead
            ff = ff_for(q_meas, {}, fade, clamp=True)
            if not stats.get("hold_ff_clamped"):
                stats["hold_ff_clamped"] = True
                log(f"  {a.detail}: feed-forward clamped to +-(cap - {FF_LIMIT_MARGIN_NM} Nm) while holding, not zeroed")
        try:   # the guard replaces the target with its latched hold; tracking/torque bounds do not apply here
            try:
                cycle(q_hold, zero, ff, "guard_hold", -5, clock() - t0, math.inf, t_prev)
            except Abort as a:
                if a.trigger != "stream":
                    raise
                # a late cycle (the host stalled): nothing was sent this cycle, the motors still hold the last
                # command (CAN timeout 0). Never disable for it here (a raised arm would drop): re-send the hold now.
                stats["hold_stream_gaps"] = stats.get("hold_stream_gaps", 0) + 1
                log(f"  WARNING while holding after the guard fault: [stream] {a.detail}; the motors hold through a "
                    f"gap (CAN timeout 0): re-sending the hold, still holding (gap {stats['hold_stream_gaps']})")
                t_prev[0] = clock()
                cycle(q_hold, zero, ff, "guard_hold", -5, clock() - t0, math.inf, t_prev)
        except Abort as a:
            if a.trigger in ("stale", "status", "bus", "guard"):
                log(f"while holding after the guard fault: [{a.trigger}] {a.detail}; cannot hold, disabling")
                return "aborted_guard_hold_failed"
        except PermissionError as e:   # a DemoMotor cap refused one command: keep holding (never drop the arm here)
            if not stats.get("hold_permission_logged"):
                stats["hold_permission_logged"] = True
                log(f"  WARNING while holding after the guard fault: a command was refused ({e}); still holding, "
                    "Ctrl-C / 'stop' = reset and park, 'off' = switch off")
        if clock() >= next_note:
            log(f"  still HOLDING after the guard fault ({clock() - t0:.0f} s): Ctrl-C / 'stop' = reset and park")
            next_note += GUARD_NOTE_S
        if rt.simulated and SIM_AUTO_STOP_S is not None and clock() - t0 >= SIM_AUTO_STOP_S:
            if stats.get("guard_resets", 0) >= SIM_MAX_PARKS and OFF_FILE is not None:
                log("  (simulation: the simulated operator supports the arm and says off)")
                OFF_FILE.write_text("off (simulated operator)")
            else:
                log("  (simulation: the simulated operator says stop)")
                rt.stop_flag["why"] = "simulated operator"
        slack = next_t - clock()
        if slack > 0:
            sleep(slack)
            next_t += period
        else:
            next_t = clock() + period
    reason = f"operator stop after guard fault: {detail}"
    if GUARD is not None:
        GUARD.reset(reason)
    stats["guard_resets"] = stats.get("guard_resets", 0) + 1
    log(f"arm_guard reset by the operator ({reason}); parking")
    return park(rt, motors, q_meas, start, ff_for, cycle, stats, stop, log, fade=fade, begin=begin)


if __name__ == "__main__":
    sys.exit(run(sys.argv[1:]))
