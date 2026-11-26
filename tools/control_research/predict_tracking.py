"""Predict the joint tracking error of a PLANNED trajectory before it is run (OFFLINE ONLY; nothing here opens the motor
bus or the camera; ~/rebot_setup is only read, never imported except ff_laws.py, which is pure Python).

Input: a crackvision.joint_trajectory/1 file (e.g. data/crack_trace/spec07_smooth/seg_004.json) and --slow (default 2,
what the smooth run plays at).  Steps:
  1. the 200 Hz reference the runner sends in --chain mode (monotone cubic through the file's points, zero slope at both
     ends and at every local extremum; the segment starts from the held pose, no approach, no return);
  2. a "truth" for the joints: fitted gravity at the reference pose, friction f0 + mu*|gravity of the model in force|,
     viscous and inertia as twin.truth clamps them, NO replayed residual (a planned run has no log to borrow from);
  3. the twin's per-joint simulation (stick-slip friction, the motor's PD law, feed-forward refreshed every host cycle);
  4. three feed-forward laws:  a = as run on 2026-11-15 (gravity model + flat friction x tanh(v_ref/0.02)),
     b = friction model (the runner's DahlFriction, config/robot/friction_model.yaml),
     c = b + SlowObserver (config/robot/ff_observer.yaml), the whole chained segment treated as mode "path".
Outputs: per joint the error time series, and over a window per-joint rms/max (mrad), gripper-frame error rms/max (mm,
total / height / horizontal), significant reversals per joint (hysteresis 3 mrad on the reference), peak |gravity| J2, J3.

Which interpreter: the SYSTEM python3 (numpy 2.x, scipy, matplotlib), as the other control-research scripts.  The planner
(crackvision.crack_trace) also imports under the system python3 with PYTHONPATH=src, so nothing here needs ./env.sh.
Data: the twin needs D.pkl and x_11-11.npy (tools/control_research/run_all.sh DIR makes them; or copy them); pass --data DIR
(default: the current directory).  twin.py is imported unchanged; its simulate() is reused with a compatible run record
(see make_record): all the arrays simulate/truth read exist, and the logged velocity is zero so truth's residual is zero.

  PYTHONPATH=tools/control_research python3 tools/control_research/predict_tracking.py FILE.json --data DIR [--slow 2]
      [--laws a,b,c] [--window trace|cruise|all] [--save out.npz]
"""
from __future__ import annotations

import argparse
import json
import math
import multiprocessing as mp
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
CFG = os.path.join(REPO, "config", "robot")
JA = ["j1", "j2", "j3", "j4", "j5", "j6"]
HOST_DT = 0.005               # the runner's 200 Hz cycle (logged periods while moving: 5.02 ms mean)
TRAJ_SCHEMA = "crackvision.joint_trajectory/1"
MARGIN = 0.05                 # runner cap rule: extra gives way at cap - 0.05 Nm (runner_laws_in_twin.MARGIN)
REVERSAL_HYST_RAD = 0.003

# ------------------------------------------------------------------------------------------------ the twin stack (lazy)
_S = {}


def stack(data_dir: str | None = None):
    """Import kin, fit_model, twin from this directory; they read D.pkl / x_11-11.npy from the CURRENT directory at import,
    so chdir to the data directory for the import only."""
    if _S:
        return _S
    data_dir = os.path.abspath(data_dir or ".")
    for f in ("D.pkl", "x_11-11.npy"):
        if not os.path.exists(os.path.join(data_dir, f)):
            raise FileNotFoundError(f"{f} not in {data_dir}: run tools/control_research/run_all.sh DIR (15 min) or copy D.pkl and "
                                    "x_11-11.npy there, then pass --data DIR")
    if HERE not in sys.path:
        sys.path.insert(0, HERE)
    sys.path.insert(0, os.path.expanduser("~/rebot_setup"))
    cwd = os.getcwd()
    os.chdir(data_dir)
    try:
        import kin, fit_model, twin     # noqa: E401
        import ff_laws                  # the runner's own classes (pure Python, read-only import)
    finally:
        os.chdir(cwd)
    _S.update(kin=kin, I=fit_model, W=twin, ff_laws=ff_laws, data_dir=data_dir)
    return _S


# ------------------------------------------------------------------------------------------------ the runner's reference
def load_trajectory(path: str):
    """Same checks as ~/rebot_setup/demo_move.py load_trajectory (lines 236-261). -> (header dict, times (n,), q (n, 6))."""
    d = json.load(open(path))
    if d.get("schema") != TRAJ_SCHEMA:
        raise ValueError(f"schema {d.get('schema')!r} != {TRAJ_SCHEMA!r}")
    pts = d.get("points") or []
    if len(pts) < 2:
        raise ValueError("needs at least 2 points")
    t = np.array([p["t_s"] for p in pts], float)
    q = np.array([p["positions"] for p in pts], float)
    if q.shape[1] != 6 or t[0] != 0 or np.any(np.diff(t) <= 0):
        raise ValueError("t_s must start at 0 and strictly increase; 6 positions per point")
    return {k: v for k, v in d.items() if k != "points"}, t, q


def pchip_slopes(t: np.ndarray, y: np.ndarray) -> np.ndarray:
    """~/rebot_setup/demo_move.py pchip_slopes (lines 264-275), one joint, same arithmetic: Fritsch-Carlson slopes, zero at
    both ends and wherever the neighbouring secants differ in sign (local extremum) or one of them is zero."""
    n = len(t)
    h = np.diff(t)
    d = np.diff(y) / h
    m = np.zeros(n)
    for i in range(1, n - 1):
        if d[i - 1] * d[i] > 0:
            w1, w2 = 2 * h[i] + h[i - 1], h[i] + 2 * h[i - 1]
            m[i] = (w1 + w2) / (w1 / d[i - 1] + w2 / d[i])
    return m


def hermite(y0, y1, m0, m1, h, s):
    """demo_move.py hermite (lines 278-282), vectorised: position and velocity of the cubic at fraction s of an interval."""
    s2, s3 = s * s, s * s * s
    q = (2 * s3 - 3 * s2 + 1) * y0 + (s3 - 2 * s2 + s) * h * m0 + (-2 * s3 + 3 * s2) * y1 + (s3 - s2) * h * m1
    v = ((6 * s2 - 6 * s) * y0 + (3 * s2 - 4 * s + 1) * h * m0 + (-6 * s2 + 6 * s) * y1 + (3 * s2 - 2 * s) * h * m1) / h
    return q, v


def reference_at(times: np.ndarray, q: np.ndarray, slow: float, tau: np.ndarray, j1_offset: float = 0.0):
    """TrajPath.at (demo_move.py lines 313-336), trajectory piece only (chain mode: ret=False, and the first point is
    the held pose within 1e-4 rad, so there is no approach piece), evaluated at times tau (s since the segment started).
    The runner adds J1_OFFSET to J1 (line 298); pass j1_offset to get the LOGGED J1. Returns ref (n, 6), vref (n, 6)."""
    T = times * slow
    P = q.copy()
    P[:, 0] += j1_offset
    M = np.stack([pchip_slopes(T, P[:, k]) for k in range(6)], axis=1)
    tau = np.asarray(tau, float)
    # at(): i = first i with tau < times[i+1], clipped to 0..n-2   ==  searchsorted(times, tau, 'right') - 1
    i = np.clip(np.searchsorted(T, tau, side="right") - 1, 0, len(T) - 2)
    h = (T[i + 1] - T[i])[:, None]
    s = ((tau - T[i])[:, None]) / h
    ref, vref = hermite(P[i], P[i + 1], M[i], M[i + 1], h, s)
    return ref, vref


def host_grid(duration: float, dt: float = HOST_DT) -> np.ndarray:
    """cycle times 0, dt, 2dt ... while t < duration (the runner's path piece lasts t - t_path < duration)."""
    return np.arange(0, int(math.ceil(duration / dt - 1e-9))) * dt


# ------------------------------------------------------------------------------------------------ trace window
def tip_xyz(Q: np.ndarray, local=(0.0, 0.0, 0.0)) -> np.ndarray:
    """gripper_link frame (twin's kin FK, the runner's URDF), Q (n, 6)."""
    return stack()["kin"].tip({j: Q[:, i] for i, j in enumerate(JA)}, local=local)


def find_trace_window(times: np.ndarray, q: np.ndarray, doc: dict | None = None, slow: float = 1.0) -> dict:
    """The constant-tool-speed stretch of a seg_004-style file (transit -> stop -> approach -> stop -> trace -> stop -> retract).
    The file stores the crack length (crack_trace.segments[0].length_m) but not the sample span of the trace, so the span is
    found from the motion itself: the gripper_link speed from FK, cut into pieces at the full stops (speed minima below 20 %
    of the median moving speed), and the piece whose path length is closest to the recorded crack length is the trace (no
    record: the slowest piece). Within it, 'cruise' = samples with speed within 3 % of the plateau (between the cosine ramps).
    Returns file-time spans (s), multiply by slow for played time: trace=(t0, t1) stop to stop, cruise=(t0, t1)."""
    p = tip_xyz(q)
    seg = np.linalg.norm(np.diff(p, axis=0), axis=1)
    v = seg / np.diff(times)                       # speed per interval
    moving = np.median(v[v > 0.1 * v.max()])
    slow_iv = v < 0.2 * moving                     # intervals at (or ramping through) a full stop
    stops = [0]
    i = 0
    while i < len(v):
        if slow_iv[i]:
            j = i
            while j + 1 < len(v) and slow_iv[j + 1]:
                j += 1
            if i > 0 and j < len(v) - 1:           # a stop in the middle: cut at its slowest interval
                stops.append(i + int(np.argmin(v[i:j + 1])))
            i = j + 1
        else:
            i += 1
    stops.append(len(times) - 1)
    pieces = []
    for a, b in zip(stops[:-1], stops[1:]):
        L = float(seg[a:b].sum())
        if b - a < 3 or L < 1e-3:                  # a hold or a sliver, not a move
            continue
        vv = v[a:b]
        pieces.append(dict(i0=a, i1=b, length=L, speed=float(np.median(vv[vv > 0.5 * vv.max()]))))
    if not pieces:
        raise ValueError("no moving piece found")
    want = None
    if doc:
        try:
            want = float(doc["crack_trace"]["segments"][0]["length_m"])
        except (KeyError, IndexError, TypeError):
            want = None
    if want is not None:
        best = min(pieces, key=lambda c: abs(c["length"] - want))
        how = f"path length closest to the recorded crack length {want * 1000:.0f} mm"
    else:
        best = min(pieces, key=lambda c: c["speed"])
        how = "slowest moving piece (the file records no crack length)"
    a, b = best["i0"], best["i1"]
    plateau = float(np.percentile(v[a:b], 70)) if b > a else 0.0
    ok = np.flatnonzero(np.abs(v[a:b] - plateau) < 0.03 * plateau)
    c0, c1 = (a + int(ok[0]), a + int(ok[-1]) + 1) if len(ok) else (a, b)
    return dict(trace=(float(times[a]), float(times[b])), cruise=(float(times[c0]), float(times[c1])),
                index=(a, b), cruise_index=(c0, c1), length_m=best["length"], speed_m_s=plateau, how=how,
                speed_m_s_played=plateau / slow, pieces=[{k: (float(x) if not isinstance(x, int) else x) for k, x in c.items()}
                                                          for c in pieces])


# ------------------------------------------------------------------------------------------------ analysis helpers
def reversals(x: np.ndarray, hyst: float = REVERSAL_HYST_RAD) -> int:
    """Direction changes of x whose excursion before the change was at least hyst (the friction only flips after a few
    mrad of travel). A reversal is counted when x has come back by hyst from its running extreme."""
    if len(x) < 2:
        return 0
    n, d = 0, 0                    # d: 0 = no direction yet, +1 rising, -1 falling
    lo = hi = ext = x[0]
    for v in x[1:]:
        if d == 0:                 # the first move of at least hyst sets the direction (it is not a reversal)
            lo, hi = min(lo, v), max(hi, v)
            if v - lo >= hyst:
                d, ext = 1, v
            elif hi - v >= hyst:
                d, ext = -1, v
        elif d > 0:
            if v > ext:
                ext = v
            elif ext - v >= hyst:
                n += 1; d, ext = -1, v
        else:
            if v < ext:
                ext = v
            elif v - ext >= hyst:
                n += 1; d, ext = 1, v
    return n


def window_slice(res: dict, w: tuple[float, float] | None) -> slice:
    t = res["t"]
    if w is None:
        return slice(0, len(t))
    i0, i1 = np.searchsorted(t, w[0], "left"), np.searchsorted(t, w[1], "right")
    return slice(int(i0), int(i1))


def metrics(res: dict, w: tuple[float, float] | None = None, law: str | None = None) -> dict:
    """res: dict from predict(): t, ref (n,6), sim[law] (n,6). w = (t0, t1) in played seconds, or None for everything."""
    kin = stack()["kin"]
    sl = window_slice(res, w)
    ref = res["ref"][sl]
    out = {"n": int(ref.shape[0])}
    if law is not None:
        sim = res["sim"][law][sl]
        e = (ref - sim) * 1e3
        out["joint_rms_mrad"] = {j: float(np.sqrt(np.mean(e[:, i] ** 2))) for i, j in enumerate(JA)}
        out["joint_max_mrad"] = {j: float(np.abs(e[:, i]).max()) for i, j in enumerate(JA)}
        pr = kin.tip({j: ref[:, i] for i, j in enumerate(JA)})
        ps = kin.tip({j: sim[:, i] for i, j in enumerate(JA)})
        d = (ps - pr) * 1e3
        out["tip_rms_mm"] = float(np.sqrt(np.mean(np.sum(d ** 2, 1))))
        out["tip_max_mm"] = float(np.linalg.norm(d, axis=1).max())
        out["tip_height_rms_mm"] = float(np.sqrt(np.mean(d[:, 2] ** 2)))
        out["tip_height_range_mm"] = [float(d[:, 2].min()), float(d[:, 2].max())]
        out["tip_horiz_rms_mm"] = float(np.sqrt(np.mean(np.sum(d[:, :2] ** 2, 1))))
    out["reversals"] = {j: reversals(ref[:, i]) for i, j in enumerate(JA)}
    g = res["gravity"][sl]
    out["peak_gravity_nm"] = {"j2": float(np.abs(g[:, 0]).max()), "j3": float(np.abs(g[:, 1]).max())}
    return out


# ------------------------------------------------------------------------------------------------ truth + laws
def make_record(t: np.ndarray, ref: np.ndarray, vref: np.ndarray, q0: np.ndarray | None = None) -> dict:
    """A run record compatible with twin.simulate / twin.truth: t, mode, Y (regressor at the REFERENCE pose), and per joint
    q (only q[0] is read), ref, vref, tau/ff/v/a/vm. v is zero everywhere, so I.rows() finds no moving samples and truth()
    returns a zero residual; simulate(use_res=False) ignores it anyway."""
    S = stack(); kin = S["kin"]
    n = len(t)
    r = {"name": "predicted", "day": "", "t": t, "mode": np.array(["path"] * n), "gm": True,
         "Y": kin.regressor({j: ref[:, i] for i, j in enumerate(JA)})}
    for i, j in enumerate(JA):
        q = np.zeros(n)
        q[0] = ref[0, i] if q0 is None else q0[i]
        z = np.zeros(n)
        r[j] = dict(q=q, ref=ref[:, i].copy(), vref=vref[:, i].copy(), tau=z, ff=z, vm=z, v=z, a=z)
    r["dt"] = np.r_[HOST_DT, np.diff(t)]
    r["ref_moving"] = np.max(np.abs(vref), axis=1) > 1e-4         # runner_laws_in_twin.VREF_ZERO
    return r


def load_laws_config():
    S = stack(); ff = S["ff_laws"]
    fric = ff.load_friction_model(os.path.join(CFG, "friction_model.yaml"))[0]
    obs_j, obs_top, _ = ff.load_observer(os.path.join(CFG, "ff_observer.yaml"))
    return fric, obs_j, obs_top


def make_law(kind: str):
    """kind 'a' | 'b' | 'c'. Built like runner_laws_in_twin.make_law (same classes, same cap rule, same mode logic: every
    cycle of the chained segment is mode 'path' -> observer 'run'), with gravity_model.yaml in force (I.pi_cur)."""
    S = stack(); ff = S["ff_laws"]; W = S["W"]; I = S["I"]
    fric, obs_j, obs_top = load_laws_config()

    def law(s, k, j, r, qr, vr, qm, T):
        if not s:
            s["fr"] = ff.DahlFriction({j: fric[j]}) if kind in "bc" else None
            s["ob"] = ff.SlowObserver({j: obs_j[j]}, **obs_top) if kind == "c" else None
            s["trim"] = []
        g = 0.0 if j == "j1" else float(r["Y"][j][k] @ I.pi_cur)
        if kind == "a":
            extra = W.F_OLD[j] * math.tanh(vr / 0.02)
        else:
            extra = s["fr"].update({j: qr}, {j: g})[j]
        if s["ob"] is not None:
            extra += s["ob"].update({j: qr}, {j: qm}, {j: W.KP[j]}, r["dt"][k], bool(r["ref_moving"][k]), "run")[j]
        cap = W.CAP[j]; lim = cap - MARGIN; trimmed = False
        if abs(g + extra) > lim and abs(g) <= cap:               # the runner's cap rule (model_feed_forward)
            extra = math.copysign(lim, g + extra) - g; trimmed = True
        s["trim"].append(trimmed)
        law.last = s
        return g + extra
    return law


LAW_NAMES = {"a": "as run 11-15 (flat friction x tanh)", "b": "friction model (Dahl)", "c": "friction model + observer"}


def loo_fit(exclude: tuple[str, ...]):
    """The twin's friction/gravity fit (fit_model.fit, J1 as twin.j1_fit) refitted WITHOUT the named logged runs, for an honest
    test of the predictor on those runs. -> (x, j1f), pass as predict(fit=...). Takes about a minute."""
    S = stack(); I = S["I"]
    rest = [r for r in I.D if r["name"] not in exclude]
    A, b = [], []
    for r in rest:
        k = I.rows(r, "j1", 2); x = r["j1"]
        A.append(np.c_[np.sign(x["v"][k]), x["v"][k], x["a"][k]]); b.append(x["tau"][k])
    j1f = np.linalg.lstsq(np.vstack(A), np.concatenate(b), rcond=None)[0]
    return I.fit(rest), j1f


def _job(args):
    kind, j, r, fscale = args
    W = stack()["W"]
    law = make_law(kind)
    qs, ffs, taus = W.simulate(r, j, law, fscale=fscale, use_res=False)
    return kind, j, qs, ffs, np.array(law.last["trim"])


def predict(times: np.ndarray, q: np.ndarray, slow: float = 2.0, laws=("a", "b", "c"), j1_offset: float = 0.0,
            t_grid: np.ndarray | None = None, q0: np.ndarray | None = None, fscale: float = 1.0, procs: int | None = None,
            record_override: dict | None = None, fit=None) -> dict:
    """-> dict(t, ref, vref, gravity (n, 2: J2, J3 of the model in force), sim {law: (n, 6)}, ff {law: (n, 6)},
    trim {law: {joint: share}}, duration).  t_grid: host cycle times (default 5 ms); q0: the joints' start positions
    (default: at the reference, i.e. no stuck offset from the move before)."""
    S = stack(); I = S["I"]
    dur = float(times[-1] * slow)
    t = host_grid(dur) if t_grid is None else np.asarray(t_grid, float)
    ref, vref = reference_at(times, q, slow, t, j1_offset)
    r = make_record(t, ref, vref, q0) if record_override is None else record_override
    jobs = [(k, j, r, fscale) for k in laws for j in JA]
    W = S["W"]; saved = (W.X, W.J1F)
    if fit is not None:                       # patch the twin's module-level fit for this call (forked workers inherit it)
        W.X, W.J1F = np.asarray(fit[0]), np.asarray(fit[1])
    try:
        if procs == 1:
            out = [_job(a) for a in jobs]
        else:
            with mp.get_context("fork").Pool(min(procs or 12, len(jobs))) as pool:
                out = pool.map(_job, jobs, chunksize=1)
    finally:
        W.X, W.J1F = saved
    sim = {k: np.zeros((len(t), 6)) for k in laws}; ff = {k: np.zeros((len(t), 6)) for k in laws}
    trim = {k: {} for k in laws}
    for k, j, qs, ffs, tr in out:
        i = JA.index(j); sim[k][:, i] = qs; ff[k][:, i] = ffs; trim[k][j] = float(tr.mean()) if len(tr) else 0.0
    grav = np.stack([r["Y"][j] @ I.pi_cur for j in ("j2", "j3")], axis=1)
    return dict(t=t, ref=ref, vref=vref, gravity=grav, sim=sim, ff=ff, trim=trim, duration=dur, record=r)


def predict_file(path: str, slow: float = 2.0, **kw) -> dict:
    hdr, times, q = load_trajectory(path)
    res = predict(times, q, slow, **kw)
    res["header"] = hdr
    res["window"] = find_trace_window(times, q, hdr, slow)
    return res


def played_window(res: dict, which: str = "trace", slow: float = 2.0):
    if which == "all":
        return None
    a, b = res["window"][which]
    return (a * slow, b * slow)


# ------------------------------------------------------------------------------------------------ printing / CLI
def report(res: dict, slow: float, which: str, laws) -> str:
    w = played_window(res, which, slow)
    wd = res["window"]
    lines = [f"duration played {res['duration']:.2f} s ({len(res['t'])} cycles at {HOST_DT * 1e3:.0f} ms); trace window "
             f"{wd['trace'][0] * slow:.2f}-{wd['trace'][1] * slow:.2f} s played, cruise {wd['cruise'][0] * slow:.2f}-"
             f"{wd['cruise'][1] * slow:.2f} s, planned tool speed {wd['speed_m_s_played'] * 1000:.1f} mm/s played "
             f"({wd['how']}); window used: {which}"]
    for law in laws:
        m = metrics(res, w, law)
        lines.append(f"-- law {law}: {LAW_NAMES[law]}")
        lines.append("   joint rms  mrad " + " ".join(f"{m['joint_rms_mrad'][j]:6.2f}" for j in JA))
        lines.append("   joint max  mrad " + " ".join(f"{m['joint_max_mrad'][j]:6.2f}" for j in JA))
        lines.append(f"   gripper frame mm: rms {m['tip_rms_mm']:.2f}  max {m['tip_max_mm']:.2f}  | height rms {m['tip_height_rms_mm']:.2f} "
                     f"range {m['tip_height_range_mm'][0]:+.1f}..{m['tip_height_range_mm'][1]:+.1f} | horizontal rms {m['tip_horiz_rms_mm']:.2f}")
        trimmed = " ".join(f"{j} {100 * res['trim'][law][j]:.0f}%" for j in ("j2", "j3", "j4"))
        lines.append(f"   extra term trimmed at the cap (whole segment): {trimmed}")
    m0 = metrics(res, w)
    lines.append("   reversals (>3 mrad) " + " ".join(f"{j}:{m0['reversals'][j]}" for j in JA))
    lines.append(f"   peak |gravity| J2 {m0['peak_gravity_nm']['j2']:.2f} Nm  J3 {m0['peak_gravity_nm']['j3']:.2f} Nm")
    return "\n".join(lines)


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("file")
    ap.add_argument("--slow", type=float, default=2.0)
    ap.add_argument("--laws", default="a,b,c")
    ap.add_argument("--window", choices=("trace", "cruise", "all"), default="trace")
    ap.add_argument("--data", default=".", help="directory with D.pkl and x_11-11.npy")
    ap.add_argument("--j1-offset", type=float, default=0.0)
    ap.add_argument("--save", help="write t, ref and the simulated joints of each law to this .npz")
    a = ap.parse_args(argv)
    stack(a.data)
    laws = tuple(a.laws.split(","))
    res = predict_file(a.file, a.slow, laws=laws, j1_offset=a.j1_offset)
    print(report(res, a.slow, a.window, laws))
    if a.save:
        np.savez(a.save, t=res["t"], ref=res["ref"], **{f"sim_{k}": v for k, v in res["sim"].items()})
    return 0


if __name__ == "__main__":
    sys.exit(main())
