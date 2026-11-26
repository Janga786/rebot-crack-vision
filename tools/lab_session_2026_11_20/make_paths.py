"""tools/lab_session_2026_11_20/make_paths.py — the development paths P2, P3 and PE of the 2026-11-20 lab session.

Development data, not the paper's held-out test set.

All three are tool paths over the crack_01 plate, at the 2026-11-18 trace's hover and tilt, planned with the trace
planner's own pieces (crackvision.arm_ik.Piece / build_trajectory, the IK, timing, speed caps and floor check that
crack_trace.plan_trace uses, with smooth_run's settings: trace speed 0.02 m/s, transit 0.05 m/s, approach 0.04 m,
speed fraction 0.6, ramp 0.8 s), so they differ from P1 (the crack trace) only in the shape of the path:

  surface    the plate top as the 2026-11-18 trace plan saw it: z = 0.0195 m in base_link (that plan's surface points
             lay at z 0.0174-0.0221), normal +z. Tool point = the planner's fingertip, 0.045 m above it (the hover the
             2026-11-18 traces ran at), pointing straight down (tilt 0).
  curve      x(y) = 0.265 + 0.012 sin(2 pi (y + 0.060) / 0.105), y in [-0.060, +0.045] m: an S-curve lying over the
             2026-11-18 crack's own patch of the plate (crack x 0.259-0.291, y -0.068..+0.047); x stays in
             [0.253, 0.277], 7 mm nearer the base than first drawn (x0 0.272 put J2 at 8.29 N m, over the bound).
  P2         the curve out and back: y -0.060 -> +0.045, reverse -> -0.030, reverse -> +0.045 (two reversals of the
             direction of travel; the tool comes to rest at each).
  P3         the curve once, y -0.060 -> +0.045, with a hold in the middle (y = -0.0075), then a restart in the
             same direction. File hold 1.0 s = 2.0 s at slow 2 (the runner stretches every duration, holds included).
  PE         holds followed by restarts in both directions (Block E): along the same curve, six holds of 2, 2, 5, 5, 10,
             10 s at slow 2 (1, 1, 2.5, 2.5, 5, 5 s in the file); after the first of each length the tool goes on in
             the same direction, after the second it reverses.

Each file: approach from 4 cm above the first point, the path, retract 4 cm up (as a crack trace). The runner adds
the move from the fold and the return. Every sample is checked here: build_trajectory's gripper_link floor, the
whole-run body clearance (check_motion_clearance, fold -> path -> fold), and the session's reach rule: J2 gravity
from the fitted model with the runner's 0.05 rad sag box (gravity_model.worst_ff_gravity, as smooth_run checked the
2026-11-18 trace: 8.17 N m) <= 8.17 N m over the path and the lines from / to the fold, and tool x <= 0.291 m.

  ./env.sh python tools/lab_session_2026_11_20/make_paths.py [--out-dir data/lab20/trajectories]
"""
from __future__ import annotations

import argparse
import hashlib
import json
import logging
import math
import sys
from pathlib import Path

import numpy as np

from crackvision import crack_trace as ct, gravity_model as gmod
from crackvision.arm_ik import ArmIK, IKError, Piece, build_trajectory, check_motion_clearance, time_pieces, \
    trajectory_doc, DT_S

ROOT = Path(__file__).resolve().parents[2]
SURFACE_Z = 0.0195
NORMAL = np.array([0.0, 0.0, 1.0])
HOVER = 0.045
APPROACH = 0.04
TRACE_SPEED, TRANSIT_SPEED, SPEED_FRACTION, RAMP_S = 0.02, 0.05, 0.6, 0.8
X0, AX, Y0, Y1 = 0.265, 0.012, -0.060, 0.045   # x0 0.272 broke the J2 rule (8.29 > 8.17 N m); 0.268 passed by 0.007
J2_GRAVITY_MAX_NM = 8.17
X_MAX = 0.291
SLOW_INTENDED = 2.0


def curve(ya: float, yb: float, n: int | None = None) -> np.ndarray:
    """Surface points along the S-curve from y=ya to y=yb (either direction), ~1 mm apart."""
    n = n or max(2, int(abs(yb - ya) / 0.001) + 1)
    y = np.linspace(ya, yb, n)
    x = X0 + AX * np.sin(2 * math.pi * (y - Y0) / (Y1 - Y0))
    return np.column_stack([x, y, np.full_like(y, SURFACE_Z)])


def tool(p: np.ndarray) -> np.ndarray:
    return p + HOVER * NORMAL


def pieces_for(legs: list[tuple[float, float]]) -> list[Piece]:
    """approach + one stopping piece per leg + retract, like plan_trace's approach / trace / retract."""
    point = ct.tilted(NORMAL, np.zeros(3), 0.0)
    line = lambda a, b, n=25: a + (b - a) * np.linspace(0, 1, n)[:, None]
    first = tool(curve(*legs[0])[0])
    last = tool(curve(*legs[-1])[-1])
    out = [Piece(line(first + APPROACH * NORMAL, first), np.tile(point, (25, 1)), TRANSIT_SPEED, True, "approach")]
    for k, (a, b) in enumerate(legs):
        pts = tool(curve(a, b))
        out.append(Piece(pts, np.tile(point, (len(pts), 1)), TRACE_SPEED, True, f"leg{k}"))
    out.append(Piece(line(last, last + APPROACH * NORMAL), np.tile(point, (25, 1)), TRANSIT_SPEED, True, "retract"))
    return out


def insert_holds(t: np.ndarray, q: np.ndarray, at_s: list[float], hold_s: list[float]) -> tuple[np.ndarray, np.ndarray]:
    """Insert a hold of hold_s[i] (file seconds) at the sample at file time at_s[i] (a stop: the tool is at rest)."""
    t, q = t.copy(), q.copy()
    for ts, h in sorted(zip(at_s, hold_s), reverse=True):
        k = int(np.argmin(np.abs(t - ts)))
        if abs(t[k] - ts) > 1e-6:
            raise ValueError(f"no sample at the stop t={ts}")
        n = int(round(h / DT_S))
        th = t[k] + DT_S * np.arange(1, n + 1)
        t = np.concatenate([t[:k + 1], th, t[k + 1:] + n * DT_S])
        q = np.vstack([q[:k + 1], np.tile(q[k], (n, 1)), q[k + 1:]])
    return t, q


def build(name: str, legs: list[tuple[float, float]], holds: dict[int, float], ik: ArmIK, ug, extra) -> dict:
    """holds: {leg index: file seconds held at the END of that leg}."""
    pcs = pieces_for(legs)
    _t, _p, _n, spans = time_pieces(pcs, ramp_s=RAMP_S)
    q0 = ik.solve_global(pcs[0].points[0], pcs[0].pointing[0]).q
    t, q, rep = build_trajectory(ik, pcs, q0, ramp_s=RAMP_S, speed_fraction=SPEED_FRACTION,
                                 floor_z_m=ct.TIP_Z_MIN_M - 0.005)
    f = rep.slowed_by
    labels = [s[2] for s in spans]
    at, hs = [], []
    for li, h in holds.items():
        k = labels.index(f"leg{li}")
        at.append(spans[k][1] * f)
        hs.append(h)
    if at:
        t, q = insert_holds(t, q, at, hs)
    clear = check_motion_clearance(ik, q)
    tips = np.array([ik.fk(qq)[:3, 3] for qq in q])
    tau = ug.hold_torques(q, extra)
    # the bound as smooth_run checked the 2026-11-18 trace: worst_ff_gravity (the runner's 0.05 rad sag box) over
    # the path + a straight joint-space line from / back to the fold (the runner's approach / return)
    Qc = np.vstack([np.linspace(np.zeros(6), q[0], 40), q, np.linspace(q[-1], np.zeros(6), 40)])
    w = gmod.worst_ff_gravity(Qc, ug=ug)
    j2 = float(w["j2"]["nm"])
    problems = []
    if j2 > J2_GRAVITY_MAX_NM:
        problems.append(f"|J2 gravity| {j2:.2f} > {J2_GRAVITY_MAX_NM} N m")
    if tips[:, 0].max() > X_MAX + 1e-9:
        problems.append(f"tool x {tips[:, 0].max():.4f} > {X_MAX} m")
    if problems:
        raise IKError(f"{name}: " + "; ".join(problems))
    # where each stop / hold is in the file (seconds), for the analysis
    stops = []
    acc = 0.0
    hold_after = {labels.index(f"leg{li}"): h for li, h in holds.items()}
    for k, (a, b, lab) in enumerate(spans):
        stops.append({"piece": lab, "start_s": round(a * f + acc, 3), "end_s": round(b * f + acc, 3),
                      "hold_after_s": hold_after.get(k, 0.0)})
        acc += hold_after.get(k, 0.0)
    v = np.abs(np.diff(q, axis=0)) / np.diff(t)[:, None]
    info = {
        "path": name, "legs_y_m": legs, "holds_file_s": {str(k): h for k, h in holds.items()},
        "slow_intended": SLOW_INTENDED,
        "surface_z_m": SURFACE_Z, "hover_m": HOVER, "tilt_deg": 0.0, "trace_speed_m_s": TRACE_SPEED,
        "curve": {"x0": X0, "ax": AX, "y0": Y0, "y1": Y1},
        "pieces": stops, "planner_report": rep.__dict__, "clearance": clear,
        "duration_s": round(float(t[-1]), 3), "peak_speed_rad_s": [round(float(x), 3) for x in v.max(axis=0)],
        "worst_ff_gravity_nm": {n: round(float(w[n]["nm"]), 3) for n in ("j2", "j3", "j4")},
        "max_abs_j2_gravity_nm_no_sag": round(float(np.abs(tau[:, 1]).max()), 3),
        "max_abs_gravity_nm": [round(float(x), 3) for x in np.abs(tau).max(axis=0)],
        "tool_x_range_m": [round(float(tips[:, 0].min()), 4), round(float(tips[:, 0].max()), 4)],
        "tool_y_range_m": [round(float(tips[:, 1].min()), 4), round(float(tips[:, 1].max()), 4)],
        "tool_z_range_m": [round(float(tips[:, 2].min()), 4), round(float(tips[:, 2].max()), 4)],
    }
    notes = (f"lab session 2026-11-20, development path {name} (development data, not the held-out test set): "
             f"S-curve over the crack_01 plate at 45 mm hover, tilt 0, legs {legs}"
             + (f", holds (file s) {holds} = x{SLOW_INTENDED:g} at slow {SLOW_INTENDED:g}" if holds else ""))
    return trajectory_doc(t, q, producer=f"tools/lab_session_2026_11_20/make_paths.py:{name}", purpose="test",
                          notes=notes, extra={"lab20_path": info})


PATHS = {
    "P2": ([(Y0, Y1), (Y1, -0.030), (-0.030, Y1)], {}),
    "P3": ([(Y0, -0.0075), (-0.0075, Y1)], {0: 1.0}),
    # hold lengths at slow 2: 2 (go on), 2 (reverse), 5 (go on), 5 (reverse), 10 (go on), 10 (reverse)
    "PE": ([(Y0, -0.035), (-0.035, -0.010), (-0.010, -0.035), (-0.035, Y0), (Y0, -0.030), (-0.030, 0.000),
            (0.000, -0.025)], {0: 1.0, 1: 1.0, 2: 2.5, 3: 2.5, 4: 5.0, 5: 5.0}),
}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--out-dir", default=str(ROOT / "data" / "lab20" / "trajectories"))
    a = ap.parse_args(argv)
    logging.basicConfig(level=logging.WARNING)
    out = Path(a.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    ik = ArmIK()
    ug = gmod.UrdfGravity()
    extra = gmod.extra_bodies(gmod.load_model())
    # the reference: the 2026-11-18 trace segment through the same gravity code
    ref = ROOT / "evidence/operator/lab-session-2026-11-18/crack_trace/tr18_fric_smooth/seg_004.json"
    qr = np.array([p["positions"] for p in json.load(open(ref))["points"]])
    Qr = np.vstack([qr[:: max(1, len(qr) // 400)], qr[-1:], np.linspace(qr[-1], np.zeros(6), 40)])
    print(f"reference tr18_fric trace segment: worst ff gravity J2 {gmod.worst_ff_gravity(Qr, ug=ug)['j2']['nm']:.2f} N m "
          f"(smooth_run.json says 8.17), no sag box {np.abs(ug.hold_torques(qr, extra)[:, 1]).max():.2f}, tool x max "
          f"{max(ik.fk(qq)[0, 3] for qq in qr):.4f} m")
    for name, (legs, holds) in PATHS.items():
        doc = build(name, legs, holds, ik, ug, extra)
        p = out / f"{name.lower()}.json"
        if p.exists():
            raise SystemExit(f"{p} exists: nothing is overwritten in place (move it away first)")
        txt = json.dumps(doc, indent=1) + "\n"
        p.write_text(txt)
        i = doc["lab20_path"]
        print(f"{name}: {p} sha256 {hashlib.sha256(txt.encode()).hexdigest()[:12]}  {i['duration_s']} s in the file "
              f"({i['duration_s'] * SLOW_INTENDED:.1f} s at slow {SLOW_INTENDED:g}), slowed {i['planner_report']['slowed_by']}x; "
              f"peak rad/s {i['peak_speed_rad_s']}; worst ff gravity (sag box) {i['worst_ff_gravity_nm']} N m; "
              f"tool x {i['tool_x_range_m']} y {i['tool_y_range_m']} z {i['tool_z_range_m']}; clearance {i['clearance']}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
