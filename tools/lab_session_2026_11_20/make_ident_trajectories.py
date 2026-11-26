"""tools/lab_session_2026_11_20/make_ident_trajectories.py — the 2026-11-20 identification trajectories (sweeps, excitation,
survey), every sample inside the load the 2026-11-18 crack trace put on J2.

Writes crackvision.joint_trajectory/1 files into data/lab20/trajectories/, for the runner with feed-forward "C1"
(--gravity-model + --friction-model) at slow 2:

  1. d_sweep_<L|M|H>_j123.json / d_sweep_<L|M|H>_j456.json: per-joint sweeps at three poses with clearly different J2
     gravity load (the fitted model config/robot/gravity_model.yaml, URDF + extra bodies, as the survey's Risk): L (low,
     ~LOW_TARGET_NM), M (mid, ~MID_TARGET_NM), H (the highest the reach rule allows at every sweep extreme). J1, J5,
     J6 at 0, J2-J4 from the survey's candidate grid (make_gravity_survey.candidate_grid, finer). Each joint alone,
     the others held: a 2 s settle at the pose, then a triangle sweep of +-0.15 rad about the pose value, ONE cycle per
     speed (centre -> +A -> -A -> centre, both directions), corners blended by make_j4_tuning_trajectory's min-jerk
     velocity ramp (RAMP_S 0.5 s), a 1 s hold after each speed, at FILE speeds 0.05, 0.10, 0.20, 0.35 rad/s. Played at
     slow 2 the real speeds are HALF: 0.025, 0.05, 0.10, 0.175 rad/s (and every duration doubles).
  2. d_excite.json: J1-J4 together about the M pose, each a sum of 4 sines at f = F0 x sqrt(n) for 16 distinct
     square-free n (square roots of distinct square-free integers are linearly independent over Q: no two frequencies
     are commensurate), F0 = 0.05 Hz (lowest 0.05 Hz, highest ~0.24 Hz in the file; half that at slow 2), amplitudes
     ~ 1/f (each term adds the same peak speed), phases from a fixed seed; EXC_S of excitation faded in/out by min-jerk
     windows of FADE_S (starts and ends at rest at the M pose); J5/J6 held. If a check fails the amplitudes are shrunk
     by AMP_SHRINK until it passes (the scale is recorded). The coefficients are in the file's "excitation" block.
  3. d_survey.json: ~/rebot_setup/trajectories/gravity_survey.json (never run on the arm) checked against the same
     rules; copied byte-identical if every sample passes, else rebuilt by make_gravity_survey.make (order, tour,
     build_file, its checks) with its pose selection wrapped to return the file's own poses minus the ones that break
     a rule (reported; the pose-id mapping is in the file's gravity_survey.source_pose_ids).

Rules for EVERY sample of EVERY file (the session's safety rules; a part that breaks one is dropped and reported):
  - make_gravity_survey.Checker.problems() == []: arm_guard joint windows with LIMIT_MARGIN at the held poses / sweep
    extremes / excitation, 0 on the transits (they leave the fold at the window edge); gripper_link >= 0.135 m;
    camera/mount >= 0.03 m; the guard keep-outs + 1 cm. At the held poses and sweep extremes (and at every excitation
    sample) also the survey's predicted-sag and model-cap filters (make_gravity_survey.Risk.problems).
  - Reach: crackvision.gravity_model.worst_ff_gravity(Q)["j2"]["nm"] <= the 2026-11-18 crack trace's value (read from
    evidence/operator/lab-session-2026-11-18/crack_trace/tr18_fric_smooth/smooth_run.json trace_gravity.j2.nm,
    8.17 Nm): the fitted model's J2 holding torque at each sample and its 26 neighbours +-0.05 rad on J2-J4, like
    smooth_run computed it. The largest gripper_link x per file is reported (the trace reached x 0.291 m), not filtered.
  - Transits fold <-> pose min-jerk at <= 60 % of the runner caps (make_gravity_survey.route, via its HUB if a direct
    move is not clear); every file starts and ends at the fold; peak file speed <= 60 % of RUNNER_SPEED_CAP_RAD_S.
No limit, cap, guard config or runner flag is changed by any of this.

  ./env.sh python tools/lab_session_2026_11_20/make_ident_trajectories.py      # -> data/lab20/trajectories/
  then (simulation, one at a time, under the lab20 lock):
  cd ~/rebot_setup; R=$HOME/Projects/rebot_crack_vision/config/robot
  flock /tmp/lab20_rehearse.lock env DEMO_EXTRA="--gains j2=100/4,j3=80/4 --gravity-model $R/gravity_model.yaml \
      --friction-model $R/friction_model.yaml" ./run-trajectory.sh --rehearse .../data/lab20/trajectories/FILE.json 2
"""

from __future__ import annotations

import argparse
import hashlib
import importlib.util
import itertools
import json
import math
import shutil
import sys
from pathlib import Path

import numpy as np

from crackvision import gravity_model as gmod
from crackvision.arm_ik import IKError, RUNNER_SPEED_CAP_RAD_S, check_motion_clearance, peak_speed_fraction, \
    trajectory_doc

ROOT = Path(__file__).resolve().parents[2]
_spec = importlib.util.spec_from_file_location("make_j4_tuning_trajectory", ROOT / "tools" / "make_j4_tuning_trajectory.py")
j4t = importlib.util.module_from_spec(_spec)
sys.modules.setdefault("make_j4_tuning_trajectory", j4t)
_spec.loader.exec_module(j4t)
ms = j4t.ms                          # make_gravity_survey, the same module instance make_j4_tuning_trajectory uses

PRODUCER = "tools/lab_session_2026_11_20/make_ident_trajectories.py"
OUT_DIR = ROOT / "data" / "lab20" / "trajectories"
REPORT = ROOT / "data" / "lab20" / "ident_trajectories_report.json"
SURVEY_SRC = Path.home() / "rebot_setup" / "trajectories" / "gravity_survey.json"
TRACE_RUN = ROOT / "evidence" / "operator" / "lab-session-2026-11-18" / "crack_trace" / "tr18_fric_smooth" / "smooth_run.json"
TRACE_X_M = 0.291                    # the 2026-11-18 trace's largest gripper_link x (for comparison only)
DT = j4t.DT                          # 0.05 s
SLOW = 2                             # the session plays these files at slow 2
AMP = 0.15                           # rad: sweep amplitude about the pose value
SPEEDS = (0.05, 0.10, 0.20, 0.35)    # rad/s FILE speeds (half at slow 2)
RAMP_S = j4t.RAMP_S                  # 0.5 s min-jerk velocity ramp at every corner (j4t.leg uses it)
SETTLE_S = 2.0
GAP_S = 1.0
GRID = (27, 27, 15)                  # candidate_grid(n2, n3, n4): J2/J3 every 0.05 rad, J4 every 0.1 rad
LOW_TARGET_NM, MID_TARGET_NM = 1.0, 4.0
BAND_NM = 0.25                       # a pose is "at" a target within this
SAG_BOX = gmod.SAG_BOX_RAD           # 0.05 rad, worst_ff_gravity's neighbourhood
# excitation
F0 = 0.05                            # Hz
SQRT_N = ((1, 6, 13, 19), (2, 7, 14, 21), (3, 10, 15, 22), (5, 11, 17, 23))   # distinct square-free n per J1..J4
EXC_AMP = (0.30, 0.20, 0.25, 0.35)   # rad: sum of the term amplitudes per joint (J1..J4) before any shrink
EXC_S = 75.0                         # s of excitation in the file (incl. the fades)
FADE_S = 3.0
SEED = 20261120
AMP_SHRINK = 0.9


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def trace_j2_bound(path: Path = TRACE_RUN) -> float:
    return float(json.loads(path.read_text())["trace_gravity"]["j2"]["nm"])


class Reach:
    """worst_ff_gravity's J2 value per sample (the same sum over the 27 neighbours, kept per sample to choose poses);
    the files themselves are checked with gmod.worst_ff_gravity."""

    def __init__(self, risk: ms.Risk) -> None:
        self.ug = risk.ug
        self.extra = risk.extra
        doc = gmod.load_model(gmod.DEFAULT_MODEL, urdf=self.ug.path)
        self.s2 = float((doc.get("scale") or {}).get("j2", 1.0))
        self.deltas = np.array(list(itertools.product((-SAG_BOX, 0.0, SAG_BOX), repeat=3)))

    def j2(self, Q: np.ndarray) -> np.ndarray:
        Q = np.atleast_2d(np.asarray(Q, dtype=float))
        w = np.zeros(len(Q))
        for d in self.deltas:
            QQ = Q.copy()
            QQ[:, 1:4] += d
            w = np.maximum(w, np.abs(self.ug.hold_torques(QQ, self.extra)[:, 1] * self.s2))
        return w

    def model(self, q: np.ndarray) -> np.ndarray:
        """(6,) the fitted model's plain holding torque at q, Nm."""
        return self.ug.hold_torques(np.atleast_2d(q), self.extra)[0]


def gripper(chk: ms.Checker, Q: np.ndarray) -> np.ndarray:
    return chk.ug.fk(np.atleast_2d(Q)).t["gripper_link"]


# ---- poses ---------------------------------------------------------------------------------------------------------

EXTREMES = np.vstack([np.zeros(6)] + [s * AMP * np.eye(6)[j] for j in range(6) for s in (-1, 1)])


def pose_problems(chk: ms.Checker, risk: ms.Risk, reach: Reach, bound: float, centre: np.ndarray) -> list[str]:
    """The pose and every joint's sweep extremes: Checker (LIMIT_MARGIN), the survey's sag/cap filters, the reach rule."""
    out = []
    for e in EXTREMES:
        q = centre + e
        tag = "centre" if not e.any() else f"j{int(np.argmax(np.abs(e))) + 1} {q[int(np.argmax(np.abs(e)))]:+.3f}"
        out += [f"{tag}: {p}" for p in chk.problems(q) + risk.problems(chk, q)]
        w = float(reach.j2(q)[0])
        if w > bound + 1e-9:
            out.append(f"{tag}: J2 gravity (sag box) {w:.2f} > {bound}")
    return out


def transit_legs(chk: ms.Checker, reach: Reach, bound: float, qa: np.ndarray, qb: np.ndarray) -> list[np.ndarray]:
    """make_gravity_survey.route, accepted only if every sample also keeps the reach rule; [] otherwise."""
    legs = ms.route(chk, qa, qb, ms.TRANSIT_MIN_S)
    if legs and max(float(reach.j2(lg).max()) for lg in legs) > bound + 1e-9:
        return []
    return legs


def choose_poses(chk: ms.Checker, risk: ms.Risk, reach: Reach, bound: float) -> tuple[dict, dict]:
    """L / M / H from the survey's candidate grid (finer): J2 model gravity at the centre near LOW_TARGET_NM /
    MID_TARGET_NM, and H = the highest centre J2 gravity whose pose, sweep extremes and transits keep every rule;
    within a band the pose nearest the logged data (make_gravity_survey.DATA_CENTRE, J2-J4) first."""
    C = ms.candidate_grid(*GRID)
    g2 = risk.ug.hold_torques(C, risk.extra)[:, 1]
    w = reach.j2((C[:, None, :] + EXTREMES[None]).reshape(-1, 6)).reshape(len(C), len(EXTREMES)).max(axis=1)
    fold = np.zeros(6)
    dist = np.linalg.norm(C[:, 1:4] - ms.DATA_CENTRE[1:4], axis=1)
    tried: dict[int, list[str]] = {}

    def ok(i: int) -> bool:
        if i not in tried:
            why = [] if w[i] <= bound + 1e-9 else [f"sweep extremes J2 gravity (sag box) {w[i]:.2f} > {bound}"]
            why = why or pose_problems(chk, risk, reach, bound, C[i])
            if not why and not transit_legs(chk, reach, bound, fold, C[i]):
                why = ["no clear transit from the fold within the reach rule"]
            tried[i] = why
        return not tried[i]

    def best_in(idx: np.ndarray) -> int | None:
        for i in idx[np.argsort(dist[idx], kind="stable")]:
            if ok(int(i)):
                return int(i)
        return None

    out, info = {}, {"grid": list(GRID), "n_candidates": int(len(C)),
                     "n_reach_ok_at_extremes": int((w <= bound + 1e-9).sum())}
    for name, target in (("L", LOW_TARGET_NM), ("M", MID_TARGET_NM)):
        k = best_in(np.nonzero(np.abs(g2 - target) <= BAND_NM)[0])
        if k is None:
            raise IKError(f"no clear pose with J2 gravity {target} +- {BAND_NM} Nm")
        out[name] = C[k]
    top = None
    for i in np.argsort(-g2, kind="stable"):
        if w[i] <= bound + 1e-9 and ok(int(i)):
            top = float(g2[i])
            break
    if top is None:
        raise IKError("no clear high-load pose")
    k = best_in(np.nonzero((g2 >= top - BAND_NM) & (g2 <= top + 1e-9))[0])
    out["H"] = C[k]
    info["highest_clear_centre_j2_gravity_nm"] = round(top, 3)
    info["checked_and_rejected"] = sum(1 for v in tried.values() if v)
    return out, info


# ---- trajectories --------------------------------------------------------------------------------------------------

def joint_samples(b: j4t.Builder, j: int, x: np.ndarray) -> None:
    qs = np.repeat(b.q[-1][None], len(x), axis=0)
    qs[:, j] = x
    b.samples(qs)


def one_cycle(c: float, v: float) -> tuple[np.ndarray, float]:
    """centre -> +AMP -> -AMP -> centre (one cycle, both directions), j4t.leg legs: samples and the lowest cruise speed."""
    out, cur, vs = [np.array([c])], c, []
    for p in (c + AMP, c - AMP, c):
        x, V = j4t.leg(cur, p, v)
        out.append(x[1:])
        vs.append(V)
        cur = p
    return np.concatenate(out), min(vs)


def transit(b: j4t.Builder, chk: ms.Checker, reach: Reach, bound: float, qb: np.ndarray) -> None:
    legs = transit_legs(chk, reach, bound, b.q[-1], qb)
    if not legs:
        raise IKError(f"no clear transit {np.round(b.q[-1], 3).tolist()} -> {np.round(qb, 3).tolist()}")
    for lg in legs:
        b.samples(lg)


def sweep_file(chk, reach, bound, name: str, centre: np.ndarray, joints: tuple[int, ...]) -> tuple[np.ndarray, np.ndarray, list, list]:
    """Returns (t, q, sections, blocks (the pose windows: LIMIT_MARGIN applies there))."""
    b = j4t.Builder()
    transit(b, chk, reach, bound, centre)
    t_block0 = b.now
    secs = []
    for j in joints:
        t0 = b.now
        b.hold(SETTLE_S)
        secs.append({"joint": f"j{j + 1}", "kind": "settle", "t0_s": t0, "t1_s": b.now})
        for v in SPEEDS:
            t0 = b.now
            x, V = one_cycle(float(centre[j]), v)
            joint_samples(b, j, x)
            secs.append({"joint": f"j{j + 1}", "kind": "sweep", "file_speed_rad_s": round(V, 4),
                         "played_speed_at_slow2_rad_s": round(V / SLOW, 4),
                         "range_rad": [round(float(centre[j]) - AMP, 4), round(float(centre[j]) + AMP, 4)],
                         "t0_s": t0, "t1_s": b.now})
            b.hold(GAP_S)
        assert np.abs(b.q[-1] - centre).max() < 1e-9
    blocks = [(t_block0, b.now)]
    transit(b, chk, reach, bound, np.zeros(6))
    return np.array(b.t), np.array(b.q), secs, blocks


def excitation_offsets(t: np.ndarray, amp_scale: float) -> tuple[np.ndarray, list[dict]]:
    """(len(t), 6) offsets about the centre: J1..J4 sums of sines, faded in and out (min-jerk windows), J5/J6 0."""
    rng = np.random.default_rng(SEED)
    phases = rng.uniform(0.0, 2 * math.pi, size=(4, 4))
    s_in = np.clip(t / FADE_S, 0, 1)
    s_out = np.clip((EXC_S - t) / FADE_S, 0, 1)
    win = (10 * s_in**3 - 15 * s_in**4 + 6 * s_in**5) * (10 * s_out**3 - 15 * s_out**4 + 6 * s_out**5)
    off = np.zeros((len(t), 6))
    coef = []
    for j in range(4):
        f = F0 * np.sqrt(np.array(SQRT_N[j], dtype=float))
        a = (1.0 / f) / np.sum(1.0 / f) * EXC_AMP[j] * amp_scale
        for k in range(4):
            off[:, j] += a[k] * np.sin(2 * math.pi * f[k] * t + phases[j, k])
        coef.append({"joint": f"j{j + 1}", "freq_hz": np.round(f, 6).tolist(), "sqrt_n": list(SQRT_N[j]),
                     "amp_rad": np.round(a, 6).tolist(), "phase_rad": np.round(phases[j], 6).tolist()})
    return off * win[:, None], coef


def excite_file(chk, risk, reach, bound, centre: np.ndarray) -> tuple[np.ndarray, np.ndarray, dict, list, list[str]]:
    """Shrinks the amplitudes by AMP_SHRINK until every excitation sample passes (Checker with LIMIT_MARGIN, Risk,
    reach) and the peak speed is <= SPEED_FRACTION of the cap. Returns (t, q, excitation block, blocks, attempts)."""
    te = np.linspace(0.0, EXC_S, int(round(EXC_S / DT)) + 1)
    scale, attempts = 1.0, []
    for _ in range(40):
        off, coef = excitation_offsets(te, scale)
        Q = centre + off
        frac = peak_speed_fraction(te, Q)
        why = [f"peak speed {frac.max():.3f} of the cap"] if frac.max() > ms.SPEED_FRACTION + 1e-6 else []
        if not why:
            w = reach.j2(Q)
            if w.max() > bound + 1e-9:
                why = [f"t={te[int(np.argmax(w))]:.2f} s J2 gravity (sag box) {w.max():.2f} > {bound}"]
        if not why:
            for tt, qq in zip(te, Q):
                p = chk.problems(qq) + risk.problems(chk, qq)
                if p:
                    why = [f"t={tt:.2f} s: {p[0]}"]
                    break
        attempts.append(f"amplitude scale {scale:.4f}: " + (why[0] if why else "ok"))
        if not why:
            break
        scale *= AMP_SHRINK
    else:
        raise IKError("excitation: no amplitude scale passes: " + attempts[-1])
    b = j4t.Builder()
    transit(b, chk, reach, bound, centre)
    t0 = b.now
    b.samples(Q)
    blocks = [(t0, b.now)]
    transit(b, chk, reach, bound, np.zeros(6))
    blk = {"centre": np.round(centre, 4).tolist(), "joints": ["j1", "j2", "j3", "j4"], "held": ["j5", "j6"],
           "model": "q_j(t) = centre_j + w(t) * sum_k amp_k sin(2 pi freq_k (t - t0) + phase_k)",
           "window": f"w = minjerk(min(1,(t-t0)/{FADE_S})) * minjerk(min(1,(t1-t)/{FADE_S})), minjerk(s)=10s^3-15s^4+6s^5",
           "f0_hz": F0, "seed": SEED, "amp_scale": round(scale, 6), "amp_sum_before_scale_rad": list(EXC_AMP),
           "duration_s": EXC_S, "fade_s": FADE_S, "t0_s": t0, "t1_s": b.now, "terms": coef,
           "played_at_slow2": "frequencies halved, durations doubled"}
    return np.array(b.t), np.array(b.q), blk, blocks, attempts


# ---- checks --------------------------------------------------------------------------------------------------------

def check_file(chk, risk, bound: float, t: np.ndarray, q: np.ndarray, blocks: list, extremes: list[np.ndarray],
               risk_all_in_blocks: bool = False) -> dict:
    """Every sample: Checker (LIMIT_MARGIN inside the pose blocks, 0 outside); Risk at `extremes` (held poses / sweep
    extremes) and, if risk_all_in_blocks, at every block sample; the reach rule with gmod.worst_ff_gravity over all
    samples; fold at both ends; peak speeds. Raises IKError. Returns the numbers for the report."""
    in_block = np.zeros(len(t), dtype=bool)
    for a, b in blocks:
        in_block |= (t >= a - 1e-9) & (t <= b + 1e-9)
    for i, qq in enumerate(q):
        p = chk.problems(qq, margin=ms.LIMIT_MARGIN if in_block[i] else 0.0)
        if not p and in_block[i] and risk_all_in_blocks:
            p = risk.problems(chk, qq)
        if p:
            raise IKError(f"t={t[i]:.2f} s q={np.round(qq, 3).tolist()}: {p[0]}")
    for e in extremes:
        p = chk.problems(e) + risk.problems(chk, e)
        if p:
            raise IKError(f"pose {np.round(e, 3).tolist()}: {p[0]}")
    if np.abs(q[0]).max() or np.abs(q[-1]).max():
        raise IKError("must start and end at the fold")
    wf = gmod.worst_ff_gravity(q)
    if wf["j2"]["nm"] > bound + 1e-9:
        k = wf["j2"]["index"]
        raise IKError(f"reach: worst_ff_gravity j2 {wf['j2']['nm']:.3f} > {bound} at t={t[k]:.2f} s")
    frac = peak_speed_fraction(t, q)
    if frac.max() > ms.SPEED_FRACTION + 1e-6:
        raise IKError(f"peak speed {frac.max():.3f} of the cap > {ms.SPEED_FRACTION}")
    clear = check_motion_clearance(chk.ik, q, floor_z_m=ms.BODY_Z_MIN)
    moving = np.abs(q).max(axis=1) > 1e-9
    gp = gripper(chk, q[moving])
    v = np.abs(np.diff(q, axis=0)) / np.diff(t)[:, None]
    return {"duration_file_s": round(float(t[-1]), 2), "duration_played_slow2_s": round(float(t[-1]) * SLOW, 2),
            "n_points": int(len(t)),
            "worst_ff_gravity_nm": {n: round(wf[n]["nm"], 3) for n in ("j2", "j3", "j4")},
            "worst_ff_gravity_j2_at_t_s": round(float(t[wf["j2"]["index"]]), 2), "j2_bound_nm": bound,
            "max_gripper_x_m": round(float(gp[:, 0].max()), 4), "min_gripper_z_m": round(float(gp[:, 2].min()), 4),
            "min_body_z_m": clear["min_body_z_m"],
            "peak_speed_rad_s": np.round(v.max(axis=0), 4).tolist(),
            "peak_speed_fraction_of_cap": np.round(frac, 3).tolist(),
            "joint_ranges": [[round(float(q[:, i].min()), 3), round(float(q[:, i].max()), 3)] for i in range(6)]}


def pose_info(reach: Reach, chk: ms.Checker, centre: np.ndarray) -> dict:
    g = reach.model(centre)
    p = gripper(chk, centre)[0]
    return {"q": np.round(centre, 4).tolist(), "model_gravity_j2_j3_j4_nm": np.round(g[1:4], 3).tolist(),
            "worst_ff_gravity_j2_at_pose_and_extremes_nm": round(float(reach.j2(centre + EXTREMES).max()), 3),
            "gripper_xyz_m": np.round(p, 4).tolist()}


def survey_pose_info(reach: Reach, chk: ms.Checker, c: np.ndarray) -> dict:
    """A survey pose: the model's plain gravity and the reach value at the pose and its +-DELTA approach points."""
    g = reach.model(c)
    pts = np.array([c - ms.DELTA * ms.SIGN, c, c + ms.DELTA * ms.SIGN])
    return {"q": np.round(c, 4).tolist(), "model_gravity_j2_j3_j4_nm": np.round(g[1:4], 3).tolist(),
            "worst_ff_gravity_j2_below_pose_above_nm": np.round(reach.j2(pts), 3).tolist(),
            "gripper_xyz_m": np.round(gripper(chk, c)[0], 4).tolist()}


# ---- the survey ----------------------------------------------------------------------------------------------------

def survey_problems(chk, risk, reach, bound: float, doc: dict) -> tuple[dict, list[str]]:
    """Per survey pose (id -> problems) and file-level problems (moves, reach over all samples, fold, speeds)."""
    t = np.array([p["t_s"] for p in doc["points"]])
    q = np.array([p["positions"] for p in doc["points"]])
    gs = doc["gravity_survey"]
    per: dict[int, list[str]] = {}
    for pose in gs["poses"]:
        c = np.array(pose["q"], dtype=float)
        why = []
        for tag, qq in (("pose", c), ("below", c - ms.DELTA * ms.SIGN), ("above", c + ms.DELTA * ms.SIGN)):
            why += [f"{tag}: {p}" for p in chk.problems(qq) + risk.problems(chk, qq)]
            w = float(reach.j2(qq)[0])
            if w > bound + 1e-9:
                why.append(f"{tag}: J2 gravity (sag box) {w:.2f} > {bound}")
        per[int(pose["id"])] = why
    file_why = []
    bad = ms.move_ok(chk, q)
    if bad:
        file_why.append(f"move: {bad[0]}")
    wf = gmod.worst_ff_gravity(q)
    if wf["j2"]["nm"] > bound + 1e-9:
        file_why.append(f"reach: worst_ff_gravity j2 {wf['j2']['nm']:.3f} > {bound} at t={t[wf['j2']['index']]:.2f} s")
    if np.abs(q[0]).max() or np.abs(q[-1]).max():
        file_why.append("does not start and end at the fold")
    frac = peak_speed_fraction(t, q)
    if frac.max() > ms.SPEED_FRACTION + 1e-6:
        file_why.append(f"peak speed {frac.max():.3f} of the cap")
    return per, file_why


def survey_numbers(chk, t: np.ndarray, q: np.ndarray) -> dict:
    wf = gmod.worst_ff_gravity(q)
    moving = np.abs(q).max(axis=1) > 1e-9
    gp = gripper(chk, q[moving])
    return {"duration_file_s": round(float(t[-1]), 2), "duration_played_slow2_s": round(float(t[-1]) * SLOW, 2),
            "n_points": int(len(t)), "worst_ff_gravity_nm": {n: round(wf[n]["nm"], 3) for n in ("j2", "j3", "j4")},
            "worst_ff_gravity_j2_at_t_s": round(float(t[wf["j2"]["index"]]), 2),
            "max_gripper_x_m": round(float(gp[:, 0].max()), 4), "min_gripper_z_m": round(float(gp[:, 2].min()), 4),
            "peak_speed_fraction_of_cap": np.round(peak_speed_fraction(t, q), 3).tolist()}


def make_survey(chk, risk, reach, bound: float, out: Path) -> dict:
    raw = SURVEY_SRC.read_bytes()
    doc = json.loads(raw)
    per, file_why = survey_problems(chk, risk, reach, bound, doc)
    bad_poses = {k: v for k, v in per.items() if v}
    t = np.array([p["t_s"] for p in doc["points"]])
    q = np.array([p["positions"] for p in doc["points"]])
    rep = {"source": str(SURVEY_SRC), "source_sha256": sha(SURVEY_SRC), "pose_problems": bad_poses,
           "file_problems": file_why, "poses": [{"id": p["id"], **survey_pose_info(reach, chk, np.array(p["q"]))}
                                                for p in doc["gravity_survey"]["poses"]]}
    if not bad_poses and not file_why:
        shutil.copyfile(SURVEY_SRC, out)
        assert sha(out) == rep["source_sha256"]
        rep |= {"result": "unchanged (byte-identical copy)", "sha256": sha(out)} | survey_numbers(chk, t, q)
        return rep
    # rebuild with make_gravity_survey's own machinery (make: order, tour, build_file, checks), its pose selection
    # wrapped so it returns THIS file's poses minus the ones that break a rule (today's select_poses would pick other
    # poses: the model changed after the file was made); the module itself is not edited
    keep = sorted((p for p in doc["gravity_survey"]["poses"] if not per[int(p["id"])]), key=lambda p: p["id"])
    kept = np.array([p["q"] for p in keep], dtype=float)
    orig_select = ms.select_poses
    ms.select_poses = lambda *a, **k: (kept.copy(), [])
    try:
        res = ms.make(n=len(kept), max_minutes=1e9)
    finally:
        ms.select_poses = orig_select
    (name, new), = res["files"].items()
    id_map = {i: int(p["id"]) for i, p in enumerate(keep)}           # new pose index -> the source file's pose id
    new["gravity_survey"]["source_pose_ids"] = {str(k): v for k, v in id_map.items()}
    new["gravity_survey"]["source"] = {"file": str(SURVEY_SRC), "sha256": rep["source_sha256"],
                                       "dropped_pose_ids": sorted(bad_poses), "dropped_why": {str(k): v for k, v in bad_poses.items()}}
    t = np.array([p["t_s"] for p in new["points"]])
    q = np.array([p["positions"] for p in new["points"]])
    per2, why2 = survey_problems(chk, risk, reach, bound, new)
    if any(per2.values()) or why2:
        raise IKError(f"rebuilt survey still fails: {why2 or {k: v for k, v in per2.items() if v}}")
    new["notes"] += (f" Rebuilt for the 2026-11-20 session by {PRODUCER} from {SURVEY_SRC.name} (sha256 "
                     f"{rep['source_sha256'][:12]}): its poses minus id(s) {sorted(bad_poses)} (break the reach rule "
                     f"worst_ff_gravity j2 <= {bound} Nm); gravity_survey.source_pose_ids maps the pose ids.")
    out.write_text(json.dumps(new, indent=1) + "\n")
    rep |= {"result": "filtered (rebuilt)", "dropped": {str(k): v for k, v in bad_poses.items()},
            "kept_source_pose_ids": [int(p["id"]) for p in keep], "new_to_source_pose_id": id_map,
            "sha256": sha(out)} | survey_numbers(chk, t, q)
    return rep


# ---- main ----------------------------------------------------------------------------------------------------------

def make(out_dir: Path = OUT_DIR) -> dict:
    chk = ms.Checker()
    risk = ms.Risk(gmod.DEFAULT_MODEL)
    if risk.extra is None:
        raise IKError(f"no gravity model at {gmod.DEFAULT_MODEL}")
    reach = Reach(risk)
    bound = trace_j2_bound()
    out_dir.mkdir(parents=True, exist_ok=True)
    poses, choice = choose_poses(chk, risk, reach, bound)
    report = {"j2_bound_nm": bound, "bound_source": str(TRACE_RUN.relative_to(ROOT)), "trace_max_gripper_x_m": TRACE_X_M,
              "gravity_model": str(gmod.DEFAULT_MODEL.relative_to(ROOT)), "gravity_model_sha256": gmod.file_sha256(gmod.DEFAULT_MODEL),
              "pose_choice": choice, "poses": {k: pose_info(reach, chk, v) for k, v in poses.items()}, "files": {}}
    common = (f"Every sample: make_gravity_survey Checker (arm_guard windows {ms.LIMIT_MARGIN} rad margin at the pose, 0 on "
              f"the transits; gripper_link >= {ms.GRIPPER_Z_MIN} m; camera/mount >= {ms.BODY_Z_MIN} m; keep-outs + 1 cm), "
              f"survey sag/cap filters at the pose and extremes, reach rule worst_ff_gravity j2 <= {bound} Nm (the "
              f"2026-11-18 crack trace). Starts and ends at the fold; transits min-jerk <= {ms.SPEED_FRACTION:.0%} of the "
              f"runner caps. For C1 (--gravity-model + --friction-model) at slow {SLOW}.")
    for name, centre in poses.items():
        for jn, joints in (("j123", (0, 1, 2)), ("j456", (3, 4, 5))):
            fn = f"d_sweep_{name}_{jn}"
            t, q, secs, blocks = sweep_file(chk, reach, bound, fn, centre, joints)
            ext = [centre] + [centre + s * AMP * np.eye(6)[j] for j in joints for s in (-1, 1)]
            num = check_file(chk, risk, bound, t, q, blocks, ext)
            g = reach.model(centre)
            notes = (f"Identification sweeps, pose {name} (J2 model gravity {g[1]:+.2f} Nm; q "
                     f"{np.round(centre, 3).tolist()}): {', '.join(f'J{j + 1}' for j in joints)} one after the other, "
                     f"others held; {SETTLE_S:g} s settle, then triangle sweeps +-{AMP} rad about the pose value, one cycle "
                     f"per speed (centre -> +A -> -A -> centre), min-jerk corners ({RAMP_S} s), {GAP_S:g} s hold after "
                     f"each, at FILE speeds {', '.join(f'{s:g}' for s in SPEEDS)} rad/s = played at slow {SLOW}: "
                     f"{', '.join(f'{s / SLOW:g}' for s in SPEEDS)} rad/s (durations x{SLOW}). " + common)
            doc = trajectory_doc(t, q, producer=PRODUCER, purpose="test", notes=notes,
                                 extra={"ident_sweep": {"pose": name, "q": np.round(centre, 4).tolist(),
                                                        "model_gravity_j2_j3_j4_nm": np.round(g[1:4], 3).tolist(),
                                                        "amplitude_rad": AMP, "file_speeds_rad_s": list(SPEEDS),
                                                        "played_speeds_at_slow2_rad_s": [s / SLOW for s in SPEEDS],
                                                        "ramp_s": RAMP_S, "settle_s": SETTLE_S, "gap_s": GAP_S,
                                                        "window_s": list(blocks[0]), "sections": secs,
                                                        "j2_bound_nm": bound}})
            p = out_dir / f"{fn}.json"
            p.write_text(json.dumps(doc, indent=1) + "\n")
            report["files"][fn] = {"path": str(p), "sha256": sha(p), "pose": name, "joints": [f"j{j + 1}" for j in joints],
                                   **num}
    t, q, blk, blocks, attempts = excite_file(chk, risk, reach, bound, poses["M"])
    num = check_file(chk, risk, bound, t, q, blocks, [poses["M"]], risk_all_in_blocks=True)
    notes = (f"Identification excitation about pose M (q {np.round(poses['M'], 3).tolist()}): J1-J4 together, each a sum "
             f"of 4 sines at F0 x sqrt(n) (F0 {F0} Hz, n distinct square-free: incommensurate), amplitudes ~1/f, fixed "
             f"phases (seed {SEED}), {EXC_S:g} s faded in/out over {FADE_S:g} s (starts and ends at rest); J5/J6 held; "
             f"amplitude scale {blk['amp_scale']}. Played at slow {SLOW}: frequencies halved, {EXC_S * SLOW:g} s. "
             "Every excitation sample also passes the survey's sag/cap filters. " + common)
    doc = trajectory_doc(t, q, producer=PRODUCER, purpose="test", notes=notes, extra={"excitation": blk})
    p = out_dir / "d_excite.json"
    p.write_text(json.dumps(doc, indent=1) + "\n")
    ex = (t >= blocks[0][0] - 1e-9) & (t <= blocks[0][1] + 1e-9)
    report["files"]["d_excite"] = {"path": str(p), "sha256": sha(p), "pose": "M", "amplitude_attempts": attempts,
                                   "amp_scale": blk["amp_scale"],
                                   "excitation_only_peak_speed_fraction_of_cap": np.round(
                                       peak_speed_fraction(t[ex], q[ex]), 3).tolist(),
                                   "excitation_only_joint_ranges": [[round(float(q[ex, i].min()), 3),
                                                                     round(float(q[ex, i].max()), 3)] for i in range(6)],
                                   **num}
    report["survey"] = make_survey(chk, risk, reach, bound, out_dir / "d_survey.json")
    report["survey"]["path"] = str(out_dir / "d_survey.json")
    return report


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0], formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog=__doc__)
    ap.add_argument("--out-dir", type=Path, default=OUT_DIR)
    ap.add_argument("--report", type=Path, default=REPORT, help="the JSON report")
    args = ap.parse_args(argv)
    try:
        rep = make(args.out_dir)
    except IKError as e:
        print(f"REFUSED: {e}", file=sys.stderr)
        return 1
    args.report.write_text(json.dumps(rep, indent=1) + "\n")
    print(f"reach bound: worst_ff_gravity j2 <= {rep['j2_bound_nm']} Nm ({rep['bound_source']}); pose choice "
          f"{ {k: v for k, v in rep['pose_choice'].items()} }")
    for k, v in rep["poses"].items():
        print(f"pose {k}: q {v['q']}, model gravity J2/J3/J4 {v['model_gravity_j2_j3_j4_nm']} Nm, worst_ff j2 at pose + "
              f"extremes {v['worst_ff_gravity_j2_at_pose_and_extremes_nm']} Nm, gripper {v['gripper_xyz_m']} m")
    for k, v in list(rep["files"].items()) + [("d_survey", rep["survey"])]:
        print(f"{k}: sha256 {v['sha256'][:12]}, {v['duration_file_s']} s file / {v['duration_played_slow2_s']} s at slow "
              f"{SLOW}, worst_ff_gravity {v['worst_ff_gravity_nm']} Nm (j2 at t {v['worst_ff_gravity_j2_at_t_s']} s), max "
              f"gripper x {v['max_gripper_x_m']} m, min gripper z {v['min_gripper_z_m']} m, peak/cap "
              f"{v['peak_speed_fraction_of_cap']}" + (f", amplitude scale {v['amp_scale']}" if "amp_scale" in v else ""))
    s = rep["survey"]
    print(f"survey: {s['result']}; pose problems {s['pose_problems'] or 'none'}; file problems {s['file_problems'] or 'none'}")
    if "amplitude_attempts" in rep["files"]["d_excite"]:
        print("excitation attempts: " + " | ".join(rep["files"]["d_excite"]["amplitude_attempts"]))
    print(f"report -> {args.report}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
