"""crackvision.trace_tracker_live — the trace tracker (crackvision.trace_tracker) fed frame by frame while the runner
plays a trace, plus the joint-space basis the runner needs to apply a bounded cross-track / height correction.

Pieces (docs/perception/TRACE_TRACKER.md, "Live tracker"):

  states        `StateHistory`: the arm states the runner publishes (every 50 ms) or logs (its 200 Hz CSV), with the
                joint state at any instant INTERPOLATED between the two states around it (`at`). `StatePoller` fills
                it from the state file in a thread; `states_from_runner_csv` from a recorded run.
  measurement   `CrackMeasurer`: the crack model + crack_filter gate (+ refine) + band-plane lift on one frame, then
                trace_tracker.measure_crack_only. Two stages: an ROI (a disc of ROI_RADIUS_MM around the foot point
                predicted from the previous good frame's plane; the model runs on a crop around it, or on the full
                frame's probabilities zeroed outside it) and the full frame. `stage_order` "roi_first" (live: fast)
                or "full_first" (the offline evaluation's order: full frame, ROI only as fallback). The ROI and lift
                code here is the ONE implementation; tools/trace_tracker_eval.py imports it.
  tracker       `LiveTracker.process(frame)`: state at the frame's capture time -> nominal reference -> on-the-trace
                test, encoder part, travel direction -> measurement -> trace_tracker.BiasKF (only on the trace) ->
                gates -> (apply mode) a target correction written to the chain dir. One JSON line per frame with
                every timestamp. Never raises: a failure is that frame's "why".
                `TrackerThread`: the same in a worker thread with a one-frame mailbox, so the frame recording never
                waits for it.
  basis         `correction_basis`: per trajectory point, the joint offset per mm of cross-track (`basis_c`) and of
                height (`basis_h`), from the arm Jacobian with the gripper's orientation held, zero outside the trace
                window, raised-cosine ramps at its ends. `check_basis` verifies it with the forward kinematics.

Bookkeeping. The camera measures the fingertip against the crack: m = (FK(q_meas) - FK(q_nominal)).dir + bias, where
q_nominal is the PLANNED reference (without any correction). The bias is what the filter estimates; the encoder part
is taken against the nominal reference, so it contains the correction the runner applied and the tracking error. In
shadow mode the runner applies nothing and q_nominal is the published reference: exactly the offline evaluation.
The target written in apply mode is the bias only: c_target = -b_c (and h_target = -b_h, only upward, if height is
enabled). Sign conventions as crackvision.trace_tracker (+c = fingertip LEFT of the crack, +h = higher).
"""

from __future__ import annotations

import csv
import json
import math
import os
import queue
import threading
import time
import traceback
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any, Callable, Sequence

import numpy as np

from crackvision import trace_tracker as tt

SCHEMA_LOG = "crackvision.trace_tracker_live/1"
SCHEMA_BASIS = "crackvision.trace_correction_basis/1"
SCHEMA_CMD = "crackvision.trace_correction_cmd/1"
COMMAND_FILE = "trace_correction.json"
ROI_RADIUS_MM = 35.0
CROP_PX = 288                     # the ROI stage's crop window (a 35 mm disc at 15-20 cm is 134-181 px; + 48 px context)
ON_TRACE_TOL_M = 0.002            # the offline rule: reference tool point within 2 mm of the planned hover path
MODES = ("off", "shadow", "apply")
CAPTURE_OFFSET_MAX_MS = 200.0     # LiveTracker(capture_offset_ms=...): a fixed camera latency, 0..200 ms


def _r(x, k: int = 4):
    if x is None:
        return None
    try:
        xf = float(x)
    except (TypeError, ValueError):
        return None
    return round(xf, k) if math.isfinite(xf) else None


def _rl(v, k: int = 6):
    return None if v is None else [_r(x, k) for x in np.asarray(v, float).ravel()]


# ---- arm states ------------------------------------------------------------------------------------------------------

@dataclass
class StateAt:
    """The arm at one instant, interpolated (or as recorded)."""
    positions: np.ndarray            # measured joints j1..j6 (rad, physical: the state file's convention)
    ref: np.ndarray                  # the commanded reference the runner published (corrected, if it applies one)
    ref_nominal: np.ndarray | None   # the planned reference, if the runner publishes it
    applied: tuple[float, float] | None   # (c_mm, h_mm) the runner says it applied at this instant, if it says
    method: str                      # "interp" | "nearest" | "recorded" | "hold_last"
    t_before_ns: int
    t_after_ns: int
    weight: float                    # of the later state
    mode: str | None = None
    chain_index: int | None = None
    raw_before: dict | None = None

    def log(self) -> dict:
        return {"method": self.method, "t_before_ns": self.t_before_ns, "t_after_ns": self.t_after_ns,
                "weight": _r(self.weight, 4), "mode": self.mode, "chain_index": self.chain_index,
                "positions_rad": _rl(self.positions), "ref_rad": _rl(self.ref),
                "ref_nominal_rad": _rl(self.ref_nominal), "applied_mm": None if self.applied is None
                else [_r(self.applied[0], 3), _r(self.applied[1], 3)]}


def state_correction(s: dict | None) -> tuple[float, float] | None:
    """The correction a runner state says is applied (c_mm, h_mm), or None if it says nothing. The runner (2026-11-18,
    --trace-correction) publishes s["trace_correction"] = {"c_mm", "h_mm" (applied in the cycle the state was
    written), "c_target_mm", ..., "ref_plan_rad"}; {"c_applied_mm", "h_applied_mm"} and top-level
    "trace_correction_c_mm" / "_h_mm" are accepted too."""
    if not isinstance(s, dict):
        return None
    d = s.get("trace_correction")
    if isinstance(d, dict):
        for kc, kh in (("c_applied_mm", "h_applied_mm"), ("c_mm", "h_mm"), ("c", "h")):
            if kc in d or kh in d:
                try:
                    c, h = float(d.get(kc) or 0.0), float(d.get(kh) or 0.0)
                except (TypeError, ValueError):
                    return None
                return (c, h) if math.isfinite(c) and math.isfinite(h) else None
    if "trace_correction_c_mm" in s or "trace_correction_h_mm" in s:
        try:
            return float(s.get("trace_correction_c_mm") or 0.0), float(s.get("trace_correction_h_mm") or 0.0)
        except (TypeError, ValueError):
            return None
    return None


def _nominal_of(s: dict) -> np.ndarray | None:
    """The planned (uncorrected) reference a state carries: the runner's trace_correction.ref_plan_rad (2026-11-18;
    None while no basis segment plays), or ref_nominal_rad."""
    v = s.get("ref_nominal_rad")
    if v is None and isinstance(s.get("trace_correction"), dict):
        tc = s["trace_correction"]
        v = tc.get("ref_plan_rad", tc.get("ref_nominal_rad"))
    try:
        return None if v is None else np.asarray(v, float)[:6]
    except (TypeError, ValueError):
        return None


class StateHistory:
    """Arm states in wall time (ns), deduplicated and kept sorted; thread-safe. `at(t_ns)` interpolates linearly
    between the two states around t_ns (measured joints, reference, nominal reference and applied correction alike).
    """

    def __init__(self, maxlen: int = 4000):
        self.maxlen = maxlen
        self.t: list[int] = []
        self.s: list[dict] = []
        self.lock = threading.Lock()

    def __len__(self) -> int:
        return len(self.t)

    def add(self, s: dict | None) -> bool:
        if not isinstance(s, dict) or not isinstance(s.get("wall_time_ns"), int):
            return False
        if s.get("positions_rad") is None or s.get("ref_rad") is None:
            return False
        w = s["wall_time_ns"]
        with self.lock:
            if self.t and w <= self.t[-1]:
                if w in self.t:
                    return False
                import bisect
                k = bisect.bisect_left(self.t, w)
                self.t.insert(k, w)
                self.s.insert(k, s)
            else:
                self.t.append(w)
                self.s.append(s)
            if len(self.t) > self.maxlen:
                del self.t[: len(self.t) - self.maxlen]
                del self.s[: len(self.s) - self.maxlen]
        return True

    def newest_ns(self) -> int | None:
        with self.lock:
            return self.t[-1] if self.t else None

    def at(self, t_ns: int, *, max_gap_s: float = 0.25, max_hold_s: float = 0.1) -> tuple[StateAt | None, str]:
        """(state at t_ns, "") or (None, why). Between two states: linear interpolation (refused if they are more
        than max_gap_s apart: the runner skipped publishing). After the newest state: that state if it is at most
        max_hold_s old ("hold_last"), else None. Before the oldest: None."""
        import bisect
        with self.lock:
            if not self.t:
                return None, "no arm state yet"
            k = bisect.bisect_left(self.t, t_ns)
            if k < len(self.t) and self.t[k] == t_ns:
                a = b = self.s[k]
                ta = tb = t_ns
            elif k == 0:
                return None, f"frame is {(self.t[0] - t_ns) / 1e6:.0f} ms before the first arm state"
            elif k == len(self.t):
                age = (t_ns - self.t[-1]) / 1e9
                if age > max_hold_s:
                    return None, f"newest arm state is {age * 1000:.0f} ms older than the frame"
                s = self.s[-1]
                return _state_at(s, s, self.t[-1], self.t[-1], 0.0, "hold_last"), ""
            else:
                a, b, ta, tb = self.s[k - 1], self.s[k], self.t[k - 1], self.t[k]
        if tb - ta > max_gap_s * 1e9:
            return None, f"no arm state for {(tb - ta) / 1e9:.2f} s around the frame"
        w = 0.0 if tb == ta else (t_ns - ta) / (tb - ta)
        return _state_at(a, b, ta, tb, w, "interp"), ""


def _state_at(a: dict, b: dict, ta: int, tb: int, w: float, method: str) -> StateAt:
    lerp = lambda x, y: (1.0 - w) * np.asarray(x, float)[:6] + w * np.asarray(y, float)[:6]   # noqa: E731
    na, nb = _nominal_of(a), _nominal_of(b)
    ca, cb = state_correction(a), state_correction(b)
    applied = None
    if ca is not None or cb is not None:
        ca, cb = ca or (0.0, 0.0), cb or (0.0, 0.0)
        applied = ((1 - w) * ca[0] + w * cb[0], (1 - w) * ca[1] + w * cb[1])
    near = a if w < 0.5 else b
    return StateAt(positions=lerp(a["positions_rad"], b["positions_rad"]), ref=lerp(a["ref_rad"], b["ref_rad"]),
                   ref_nominal=(lerp(na, nb) if na is not None and nb is not None else None), applied=applied,
                   method=method, t_before_ns=int(ta), t_after_ns=int(tb), weight=float(w), mode=near.get("mode"),
                   chain_index=near.get("chain_index"), raw_before=a)


def recorded_state_at(s: dict) -> StateAt:
    """A frame's own recorded state (smooth_run trace_frames/NNNN.json "state"), used as is: the offline evaluation's
    choice (the published state nearest the frame)."""
    q = np.asarray(s["positions_rad"], float)[:6]
    return StateAt(positions=q, ref=np.asarray(s["ref_rad"], float)[:6], ref_nominal=_nominal_of(s),
                   applied=state_correction(s), method="recorded", t_before_ns=int(s["wall_time_ns"]),
                   t_after_ns=int(s["wall_time_ns"]), weight=0.0, mode=s.get("mode"), chain_index=s.get("chain_index"),
                   raw_before=s)


CLOCK_SINGLE_OFFSET_MAX_MS = 50.0   # one wall-clock offset fits the real runner's CSV to <= 10.3 ms (spec06/07); the
                                   # simulated runner's t_s is its simulated time, which falls behind the wall clock
                                   # while the machine renders (2026-11-18: 0.4 s per frame): then piecewise-linear


def read_trace_correction_csv(tc_path: Path, j1_offset: float = 0.0) -> dict[str, dict]:
    """The runner's <run>.tc.csv (2026-11-18, --trace-correction; interface R8/R12): one row per command cycle while a
    basis segment plays, keyed by the main CSV's t_s text. Per row: the UNCORRECTED reference (`jN_plan`, J1 as sent:
    the runner's J1 offset removed here, as for the main CSV) and the correction applied in that cycle. A zeroing row
    (empty t_traj_s) never replaces the cycle row of the same t_s."""
    out: dict[str, dict] = {}
    with open(tc_path, newline="") as fh:
        for row in csv.DictReader(fh):
            key = row["t_s"]
            zeroing = not (row.get("t_traj_s") or "").strip()
            if key in out and zeroing:
                continue
            try:
                plan = [float(row[f"j{i}_plan"]) for i in range(1, 7)]
            except (KeyError, TypeError, ValueError):
                continue
            plan[0] -= j1_offset

            def f(k):
                try:
                    v = float(row.get(k) or 0.0)
                except ValueError:
                    return 0.0
                return v if math.isfinite(v) else 0.0
            out[key] = {"ref_plan_rad": plan, "c_mm": f("c_mm"), "h_mm": f("h_mm"), "state": row.get("state")}
    return out


def states_from_runner_csv(csv_path: Path, anchors: Sequence[dict], *, j1_offset: float | None = None,
                           tc_csv: Path | None | bool = None) -> tuple[StateHistory, dict]:
    """A StateHistory from the runner's 200 Hz CSV (traj_*.csv: t_s, mode, seg, jN_ref, jN_pos, ...) in WALL time.

    The CSV's t_s is the runner's own clock. The offset to wall time is found by matching published states
    (`anchors`, e.g. the states recorded next to the trace frames: positions to 1e-5 rad and reference to 6e-5 rad,
    the CSV's rounding) to CSV rows; anchors that match more than 3 rows (the arm at rest) are not used. J1 in the CSV
    includes the runner's J1 offset (its summary JSON's j1_offset), the state file's does not. If one offset leaves a
    residual over CLOCK_SINGLE_OFFSET_MAX_MS (the simulated runner: its t_s is simulated time), the map is
    piecewise-linear through the matched anchors instead (info "clock": "piecewise").

    `tc_csv` (default: <run>.tc.csv next to the CSV if it exists; False = never): with --trace-correction the main
    CSV's jN_ref is the CORRECTED command; the side file's jN_plan is the planned reference. Every state then carries
    `ref_nominal_rad` (jN_plan where the side file has the cycle, else its own ref: nothing is applied outside a basis
    segment) and `trace_correction` {c_mm, h_mm, state}, as the live state file does, so a replay counts an applied
    correction as applied, not as bias (2026-11-18 audit). Returns (history, info with the offset, the number of
    anchors used and the residual)."""
    csv_path = Path(csv_path)
    if j1_offset is None:
        js = csv_path.with_suffix(".json")
        j1_offset = float(json.loads(js.read_text()).get("j1_offset") or 0.0) if js.is_file() else 0.0
    if tc_csv is None:
        cand = csv_path.with_name(csv_path.name[:-4] + ".tc.csv")
        tc_csv = cand if cand.is_file() else None
    tc = read_trace_correction_csv(Path(tc_csv), j1_offset) if tc_csv else None
    T, P, R, modes, keys = [], [], [], [], []
    with open(csv_path, newline="") as fh:
        for row in csv.DictReader(fh):
            T.append(float(row["t_s"]))
            P.append([float(row[f"j{i}_pos"]) for i in range(1, 7)])
            R.append([float(row[f"j{i}_ref"]) for i in range(1, 7)])
            modes.append(row.get("mode"))
            keys.append(row["t_s"])
    T, P, R = np.array(T), np.array(P), np.array(R)
    P[:, 0] -= j1_offset
    R[:, 0] -= j1_offset
    offs, res_all = [], []
    matches, pairs = [], []
    for s in anchors:
        q, r = np.asarray(s["positions_rad"], float)[:6], np.asarray(s["ref_rad"], float)[:6]
        d = np.maximum(np.abs(P - q).max(1) / 1.0e-5, np.abs(R - r).max(1) / 6.0e-5)
        ks = np.where(d <= 1.0)[0]
        matches.append((s["wall_time_ns"] / 1e9, T[ks]))
        if 0 < len(ks) <= 3:
            offs.append(s["wall_time_ns"] / 1e9 - T[ks[0]])
            pairs.append((float(T[ks[0]]), s["wall_time_ns"] / 1e9))
    if not offs:
        raise ValueError(f"{csv_path.name}: no recorded state matches a CSV row: cannot align the clocks")
    off = float(np.median(offs))
    for w, ts in matches:
        if len(ts):
            res_all.append(float(np.min(np.abs(w - off - ts))))
    clock = "offset"
    wall_of = lambda x: x + off                                                      # noqa: E731
    res_single = round(1000 * max(res_all), 2)
    if res_single > CLOCK_SINGLE_OFFSET_MAX_MS and len(pairs) >= 2:
        pairs.sort()
        tp, wp = [pairs[0][0]], [pairs[0][1]]
        for t_, w_ in pairs[1:]:
            if t_ > tp[-1] and w_ > wp[-1]:                     # a monotone map only
                tp.append(t_)
                wp.append(w_)
        if len(tp) >= 2:
            tp_a, wp_a = np.array(tp), np.array(wp)

            def wall_of(x):                                                          # noqa: F811
                x = np.asarray(x, float)
                y = np.interp(x, tp_a, wp_a)
                y = np.where(x < tp_a[0], x - tp_a[0] + wp_a[0], y)
                return np.where(x > tp_a[-1], x - tp_a[-1] + wp_a[-1], y)
            clock = "piecewise"
            res_all = [float(np.min(np.abs(w - wall_of(ts)))) for w, ts in matches if len(ts)]
    W = wall_of(T)
    h = StateHistory(maxlen=len(T) + 10)
    n_tc = 0
    for k in range(len(T)):
        h.t.append(int(round(float(W[k]) * 1e9)))
        st = {"wall_time_ns": h.t[-1], "positions_rad": P[k].tolist(), "ref_rad": R[k].tolist(),
              "mode": modes[k], "csv_t_s": float(T[k])}
        if tc is not None:
            row = tc.get(keys[k])
            if row is not None:
                n_tc += 1
                st["ref_nominal_rad"] = row["ref_plan_rad"]
                st["trace_correction"] = {"c_mm": row["c_mm"], "h_mm": row["h_mm"], "state": row["state"]}
            else:
                st["ref_nominal_rad"] = R[k].tolist()
        h.s.append(st)
    order = np.argsort(h.t, kind="stable")
    h.t = [h.t[i] for i in order]
    h.s = [h.s[i] for i in order]
    info = {"csv": str(csv_path), "offset_s": off, "anchors_used": len(offs), "anchors_matched": len(res_all),
            "residual_ms_max": round(1000 * max(res_all), 2), "residual_ms_median": round(1000 * float(np.median(res_all)), 2),
            "rows": int(len(T)), "j1_offset": j1_offset}
    if clock != "offset":
        info |= {"clock": clock, "residual_ms_max_single_offset": res_single, "clock_points": len(tp)}
    if tc is not None:
        info |= {"tc_csv": str(tc_csv), "tc_rows_joined": n_tc}
    return h, info


class StatePoller:
    """Reads the runner's state file every period_s into a StateHistory (thread; read-only; never raises)."""

    def __init__(self, state_file: Path, history: StateHistory, not_before_ns: int | None = None,
                 period_s: float = 0.02):
        self.path, self.h, self.nb, self.period = Path(state_file), history, not_before_ns, period_s
        self._stop = threading.Event()
        self.reads = self.errors = 0
        self.th = threading.Thread(target=self._run, daemon=True, name="trace_tracker_states")

    def start(self) -> "StatePoller":
        self.th.start()
        return self

    def _run(self) -> None:
        from crackvision import crack_trace as ct
        while not self._stop.is_set():
            try:
                s = ct.read_state(self.path, self.nb)
                self.reads += 1
                if s is not None:
                    self.h.add(s)
            except Exception:  # noqa: BLE001
                self.errors += 1
            self._stop.wait(self.period)

    def stop(self) -> None:
        self._stop.set()
        self.th.join(timeout=1.0)


# ---- crack measurement (model + gate + lift); the ROI is shared with tools/trace_tracker_eval.py ---------------------

def roi_around_foot(tip_cam: np.ndarray, plane: tuple[np.ndarray, np.ndarray], intr, shape: tuple[int, int],
                    radius_mm: float = ROI_RADIUS_MM) -> np.ndarray | None:
    """A disc in the image around where the tip's foot point should be, from the previous good frame's plane
    (point mm, normal; camera frame). During a trace the plane barely moves in the camera frame."""
    from crackvision import specimen_eval as se
    p, n = plane
    tip = np.asarray(tip_cam, float) * 1000.0
    foot = tip - ((tip - p) @ n) * n
    if foot[2] <= 0:
        return None
    r, c = se.project_points(intr, foot[None] / 1000.0)
    rad = radius_mm / (foot[2] / intr.fx)
    rr, cc = np.indices(shape)
    return (rr - r[0]) ** 2 + (cc - c[0]) ** 2 <= rad ** 2


def lift_pieces(mask: np.ndarray, exclude: np.ndarray, depth: np.ndarray, scale: float, intr, cfg
                ) -> list[tt.CrackPiece]:
    """crack_path3d.paths_for_eval's band_plane chain (extract_polylines + lift_band), keeping the plane rms and
    band point counts the measurement variance needs."""
    from scipy import ndimage

    from crackvision import crack_path3d as cp3
    from crackvision import geometry
    P = cp3.BandParams.from_config(cfg)
    mask = np.asarray(mask, bool)
    if not mask.any():
        return []
    cls = geometry.classify_depth(depth, scale, P.valid_range_m)
    z = cls.depth_m[ndimage.binary_dilation(mask, iterations=12) & ~mask & cls.valid]
    mmpp = 1000.0 * float(np.median(z)) / (0.5 * (intr.fx + intr.fy)) if z.size else None
    out = []
    for pl in cp3.extract_polylines(mask, cfg, mmpp, P):
        bl = cp3.lift_band(pl["pixels_rc"], depth, mask, intr, scale, P, exclude_mask=np.asarray(exclude, bool) | mask)
        out += tt.pieces_from_lift(bl.p_cam, bl.n_cam, bl.valid, bl.plane_rms_m, bl.band_points,
                                   label=f"c{pl['component']} {pl['kind']}{'' if pl['branch_index'] is None else pl['branch_index']}",
                                   group=int(pl["component"]))
    return out


def intrinsics_of(color_intrinsics: dict):
    from crackvision import geometry
    ci = color_intrinsics
    return geometry.Intrinsics.from_stream_dict({"width": ci["width"], "height": ci["height"], "intrinsics": ci})


class CrackMasks:
    """The crack model + crack_filter gate (+ refine) on one frame, as smooth_run treats a scan frame (single frame,
    no burst vote). `cache`: probabilities as float16 npz per key (read if present, written if not). `predictor`: a
    LivePredictor to share (smooth_run's); `lock`: held around every model call. The refine map is computed only
    when the gate accepted something (it is used only then)."""

    def __init__(self, cfg, cache: Path | None = None, predictor=None, lock: threading.Lock | None = None,
                 eager_refine: bool = False):
        from crackvision import crack_filter as cf
        from crackvision.live_predictor import refine_scales_from_config
        self.cf, self.cfg = cf, cfg
        self.eager_refine = eager_refine          # the eval tool: both maps for every frame (and in its cache)
        self.params = cf.FilterParams.from_config(cfg)
        self.refine = refine_scales_from_config(cfg)
        self.cache = Path(cache) if cache else None
        self._pred = predictor
        self.lock = lock or threading.Lock()
        self.seconds: list[float] = []            # model time per full-frame probability call (eval tool's figure)
        self.calls: list[dict] = []               # per model call: what, wall start/end ns (cleared by the caller)

    def pred(self):
        if self._pred is None:
            from crackvision.live_predictor import LivePredictor
            self._pred = LivePredictor(self.cfg)
        return self._pred

    def _model(self, what: str, fn: Callable[[], np.ndarray]) -> np.ndarray:
        with self.lock:
            t0 = time.time_ns()
            out = fn()
            t1 = time.time_ns()
        self.calls.append({"what": what, "start_ns": t0, "end_ns": t1})
        return out

    def _refine(self, what: str, rgb: np.ndarray, p1: np.ndarray) -> np.ndarray:
        """predict_probs_multiscale(rgb, refine scales), reusing the scale-1 map already computed (p1): the same
        list of maps in the same order, averaged the same way, so the result is identical (the network is
        deterministic here; checked 2026-11-18) and one network pass cheaper."""
        pred = self.pred()
        sc = tuple(float(x) for x in self.refine)
        if getattr(pred, "scales", (1.0,)) != (1.0,) or 1.0 not in sc or len(sc) < 2:
            return self._model(what, lambda: pred.predict_probs_multiscale(rgb, sc))

        def run():
            out = [p1 if abs(x - 1.0) < 1e-9 else pred.predict_probs_multiscale(rgb, (x,)) for x in sc]
            return np.stack(out).mean(axis=0).astype(np.float32)
        return self._model(what, run)

    def _cached(self, key: str | None):
        f = self.cache / f"{key}.npz" if (self.cache is not None and key) else None
        if f is not None and f.is_file():
            d = np.load(f)
            return f, d["prob"].astype(np.float32), (d["refine"].astype(np.float32) if "refine" in d else None)
        return f, None, None

    def probs(self, key: str | None, rgb: np.ndarray) -> tuple[np.ndarray, Callable[[], np.ndarray | None]]:
        """(crack probability, a callable giving the refine map) for the full frame."""
        f, prob, ref = self._cached(key)
        if prob is not None:
            return prob, (lambda: ref)
        t0 = time.time()
        prob = self._model("full", lambda: self.pred().predict_probs(rgb))
        box: dict = {}

        def refine():
            if not self.refine:
                return None
            if "ref" not in box:
                box["ref"] = self._refine("full_refine", rgb, prob)
                if f is not None:            # the cache holds both maps or nothing
                    f.parent.mkdir(parents=True, exist_ok=True)
                    np.savez_compressed(f, prob=prob.astype(np.float16), refine=box["ref"].astype(np.float16))
            return box["ref"]
        if f is not None and not self.refine:
            f.parent.mkdir(parents=True, exist_ok=True)
            np.savez_compressed(f, prob=prob.astype(np.float16))
        if self.eager_refine:
            refine()
        self.seconds.append(time.time() - t0)
        return prob, refine

    def _gate(self, prob, refine, rgb, depth, scale, ci):
        res = self.cf.analyse(prob, self.params, gray=self.cf.to_gray(rgb), depth_u16=depth, depth_scale=scale,
                              intrinsics=ci)
        if self.refine and res.accepted:
            ref = refine()
            if ref is not None:
                res = self.cf.refine_accepted(res, ref, self.params)
        return np.asarray(res.accepted_mask, bool), np.asarray(res.candidate, bool), {
            "accepted": len(res.accepted), "components": len(res.components)}

    def mask(self, key: str | None, rgb, depth, scale, ci: dict, roi: np.ndarray | None = None
             ) -> tuple[np.ndarray, np.ndarray, dict]:
        """The accepted mask and the candidate mask on the full frame's probabilities. With `roi` (bool), the
        probabilities outside it are zeroed first: the same gate, on the crack near where the tracker expects it."""
        prob, refine = self.probs(key, rgb)
        if roi is not None:
            prob = prob * roi
            r0 = refine

            def refine():
                x = r0()
                return None if x is None else x * roi
        return self._gate(prob, refine, rgb, depth, scale, ci)

    def crop_box(self, roi: np.ndarray, margin_px: int = 48) -> tuple[int, int, int, int]:
        """(r0, r1, c0, c1): a square window of CROP_PX (or, for a disc too large for it, its bounding box + margin
        rounded up to 32 px) centred on the ROI and moved inside the image. A constant window size keeps the model's
        tile batches the same shape every frame: cuDNN's benchmark mode spends ~1 s on every new shape (measured
        2026-11-18), which a varying crop size triggered on most of the first frames."""
        rr, cc = np.nonzero(roi)
        H, W = roi.shape
        need = max(int(rr.max() - rr.min()), int(cc.max() - cc.min())) + 1 + 2 * margin_px
        side = CROP_PX if need <= CROP_PX else int(32 * math.ceil(need / 32))
        sh, sw = min(side, H), min(side, W)
        rc, ccen = 0.5 * (rr.min() + rr.max()), 0.5 * (cc.min() + cc.max())
        r0 = int(min(max(round(rc - sh / 2), 0), H - sh))
        c0 = int(min(max(round(ccen - sw / 2), 0), W - sw))
        return r0, r0 + sh, c0, c0 + sw

    def warm_up(self, shape: tuple[int, int]) -> float:
        """Run the model once on an empty full frame of `shape` and on an empty crop window (both maps), so that the
        first trace frames do not pay cuDNN's per-shape autotuning (~1 s each). Returns the seconds it took."""
        t0 = time.time()
        H, W = int(shape[0]), int(shape[1])
        for h, w in ((H, W), (min(CROP_PX, H), min(CROP_PX, W))):
            z = np.zeros((h, w, 3), np.uint8)
            p1 = self._model("warm_up", lambda: self.pred().predict_probs(z))
            if self.refine:
                self._refine("warm_up", z, p1)
        self.calls = []
        return time.time() - t0

    def mask_roi_crop(self, rgb, depth, scale, ci: dict, roi: np.ndarray, margin_px: int = 48
                      ) -> tuple[np.ndarray, np.ndarray, dict]:
        """The ROI stage with the model run on a CROP around the ROI (`crop_box`: a fixed-size window with at least
        margin_px of context around the disc) instead of the full frame: the crop's probabilities are pasted into an
        empty full-size map, zeroed outside the ROI, and the same gate runs on it. Faster (a few tiles instead of the
        whole frame at three scales); the probabilities near the crop differ slightly from the full frame's (other
        tile positions, less context)."""
        H, W = roi.shape
        r0, r1, c0, c1 = self.crop_box(roi, margin_px)
        crop = np.ascontiguousarray(rgb[r0:r1, c0:c1])
        pc = self._model("roi_crop", lambda: self.pred().predict_probs(crop))
        prob = np.zeros((H, W), np.float32)
        prob[r0:r1, c0:c1] = pc
        prob *= roi
        box: dict = {}

        def refine():
            if not self.refine:
                return None
            if "ref" not in box:
                rc = self._refine("roi_crop_refine", crop, pc)
                full = np.zeros((H, W), np.float32)
                full[r0:r1, c0:c1] = rc
                box["ref"] = full * roi
            return box["ref"]
        out = self._gate(prob, refine, rgb, depth, scale, ci)
        out[2]["crop"] = [r0, r1, c0, c1]
        return out


@dataclass
class MeasureResult:
    m: tt.Measurement
    stage: str                      # "roi" | "full_frame" | "roi_fallback" | "none"
    stages: list[dict]              # every stage tried: name, ok, why, gate info, timings
    plane_used: bool


class CrackMeasurer:
    """One frame -> the crack-only measurement, by stages. stage_order: "full_first" (the offline evaluation: the
    full frame; the ROI only when that fails) or "roi_first" (the ROI first when a previous plane exists; the full
    frame when the ROI gives nothing). roi_source: "crop" (the model on a crop) or "full" (the full frame's
    probabilities zeroed outside the ROI, the offline way). `plane` (the last good measurement's plane) is kept here.
    """

    def __init__(self, masks: CrackMasks, cfg, tip_cam: np.ndarray, *, stage_order: str = "roi_first",
                 roi_source: str = "crop", roi_radius_mm: float = ROI_RADIUS_MM, roi_margin_px: int = 48,
                 roi_fallback: bool = True):
        if stage_order not in ("roi_first", "full_first"):
            raise ValueError("stage_order must be roi_first or full_first")
        if roi_source not in ("crop", "full"):
            raise ValueError("roi_source must be crop or full")
        self.masks, self.cfg, self.tip = masks, cfg, np.asarray(tip_cam, float)
        self.order, self.roi_source, self.radius, self.margin = stage_order, roi_source, roi_radius_mm, roi_margin_px
        self.roi_fallback = roi_fallback
        self.plane: tuple[np.ndarray, np.ndarray] | None = None

    def _stage(self, name, key, rgb, depth, scale, intr, ci, travel_cam, roi=None) -> tuple[tt.Measurement, dict]:
        self.masks.calls = []
        t0 = time.time_ns()
        if roi is None:
            mask, cand, info = self.masks.mask(key, rgb, depth, scale, ci)
        elif self.roi_source == "crop":
            mask, cand, info = self.masks.mask_roi_crop(rgb, depth, scale, ci, roi, self.margin)
        else:
            mask, cand, info = self.masks.mask(key, rgb, depth, scale, ci, roi=roi)
        t1 = time.time_ns()
        m = tt.measure_crack_only(self.tip, lift_pieces(mask, cand, depth, scale, intr, self.cfg), intr.fx, travel_cam)
        t2 = time.time_ns()
        return m, {"stage": name, "ok": m.ok, "why": m.why, "gate": info, "start_ns": t0, "gate_end_ns": t1,
                   "end_ns": t2, "model_calls": list(self.masks.calls)}

    def measure(self, key: str | None, rgb, depth, scale: float, ci: dict, travel_cam: np.ndarray | None
                ) -> MeasureResult:
        intr = intrinsics_of(ci)
        stages = []
        roi = None
        if self.plane is not None and self.roi_fallback:
            roi = roi_around_foot(self.tip, self.plane, intr, depth.shape, self.radius)
            if roi is not None and not roi.any():          # the predicted foot is off the image
                roi = None
        if self.order == "roi_first" and roi is not None:
            m, info = self._stage("roi", key, rgb, depth, scale, intr, ci, travel_cam, roi)
            stages.append(info)
            if m.ok:
                self.plane = (m.nearest_cam_mm, m.normal_cam)
                return MeasureResult(m, "roi", stages, True)
        m, info = self._stage("full_frame", key, rgb, depth, scale, intr, ci, travel_cam)
        stages.append(info)
        stage = "full_frame"
        if not m.ok and self.order == "full_first" and roi is not None:
            m, info = self._stage("roi_fallback", key, rgb, depth, scale, intr, ci, travel_cam, roi)
            info["full_frame_why"] = stages[-1]["why"]
            stages.append(info)
            stage = "roi_fallback"
        if m.ok:
            self.plane = (m.nearest_cam_mm, m.normal_cam)
        return MeasureResult(m, stage, stages, roi is not None)


# ---- the nominal reference when a correction is applied -------------------------------------------------------------

class NominalTrace:
    """The planned trace segment (t, q) seen as tool points along the planned hover path. When the runner applies a
    correction and does not publish the nominal reference, the nominal one at an instant is found from the commanded
    joints: the corrected tool point lies off the path only across it (left, normal), so its position ALONG the path
    gives the trajectory time, and q(t) the nominal joints. Outside the trace window the correction is zero, so the
    commanded reference is the nominal one."""

    def __init__(self, t: np.ndarray, q: np.ndarray, plan: tt.PlannedTrace, ik, T_opt: np.ndarray, tip_cam: np.ndarray):
        self.t, self.q = np.asarray(t, float), np.asarray(q, float)
        self.plan, self.ik, self.T_opt, self.tip = plan, ik, T_opt, np.asarray(tip_cam, float)
        self.window_idx = trace_window(self.t, self.q, plan, ik, T_opt, tip_cam)
        a, b = self.window_idx
        self.arc = np.array([plan.locate(tt.tip_in_base(ik, T_opt, x, tip_cam))["arc_m"] for x in self.q[a:b + 1]])
        self.arc_mono = np.maximum.accumulate(self.arc)

    def nominal(self, q_cmd: np.ndarray) -> tuple[np.ndarray, float | None]:
        """(nominal joints, trajectory time or None when outside the window)."""
        a, b = self.window_idx
        loc = self.plan.locate(tt.tip_in_base(self.ik, self.T_opt, q_cmd, self.tip))
        if loc["distance_m"] > 0.012:
            return np.asarray(q_cmd, float), None
        s = loc["arc_m"]
        am = self.arc_mono
        if s <= am[0] or s >= am[-1]:
            return np.asarray(q_cmd, float), None
        # the first sample at or past s, then linear between it and the one before
        k = int(np.searchsorted(am, s, side="left"))
        k = min(max(k, 1), len(am) - 1)
        s0, s1 = am[k - 1], am[k]
        u = 0.0 if s1 <= s0 else (s - s0) / (s1 - s0)
        ia = a + k - 1
        tq = self.t[ia] + u * (self.t[ia + 1] - self.t[ia])
        return (1 - u) * self.q[ia] + u * self.q[ia + 1], float(tq)


# ---- the correction basis (segment file) ------------------------------------------------------------------------------

def trace_window(t: np.ndarray, q: np.ndarray, plan: tt.PlannedTrace, ik, T_opt: np.ndarray, tip_cam: np.ndarray,
                 tol_m: float = 0.0005) -> tuple[int, int]:
    """(first, last) index of the trace piece in a trace segment: the longest run of samples whose tool point lies
    within tol_m of the planned hover path (the piece from the end of the descent to the start of the retract; the
    planner's tool error is < 0.1 mm)."""
    d = np.array([plan.locate(tt.tip_in_base(ik, T_opt, x, tip_cam))["distance_m"] for x in q])
    on = d <= tol_m
    best, cur, start = (0, -1), 0, 0
    for i, o in enumerate(on):
        if o:
            if cur == 0:
                start = i
            cur += 1
            if cur > best[1] - best[0] + 1:
                best = (start, i)
        else:
            cur = 0
    if best[1] < best[0] + 2:
        raise ValueError("no trace window: the segment's tool path never follows the planned hover path")
    return best


def _jacobian_at(ik, q: np.ndarray, T_point: np.ndarray) -> np.ndarray:
    """6x6 geometric Jacobian of a point rigidly attached to gripper_link (rows: linear velocity, angular velocity)."""
    T, o, a = ik._walk(np.asarray(q, float), tip=T_point)
    p = T[:3, 3]
    return np.vstack([np.cross(a, p - o).T, a.T])


def ramp_weight(t: np.ndarray, t_a: float, t_b: float, ramp_s: float) -> np.ndarray:
    """0 outside [t_a, t_b]; a raised cosine from 0 to 1 over ramp_s after t_a and back to 0 over ramp_s before t_b
    (ramp_s is shortened to a third of the window for a very short one)."""
    t = np.asarray(t, float)
    r = min(ramp_s, (t_b - t_a) / 3.0)
    w = np.zeros_like(t)
    inside = (t >= t_a) & (t <= t_b)
    up = np.clip((t - t_a) / r, 0.0, 1.0)
    dn = np.clip((t_b - t) / r, 0.0, 1.0)
    w[inside] = (0.5 - 0.5 * np.cos(np.pi * np.minimum(up, dn)))[inside]
    return w


def correction_basis(ik, T_opt: np.ndarray, tip_cam: np.ndarray, t: np.ndarray, q: np.ndarray,
                     plan: tt.PlannedTrace, *, method: str = "pose", ramp_s: float = 1.0, damping: float = 1e-4,
                     limits: dict | None = None, axes: str = "c", runner: dict | None = None) -> tuple[dict, dict]:
    """The segment file's `trace_correction` block and diagnostics.

    For every trajectory point q_k: the Jacobian J of the fingertip point (the camera-frame tip through T_opt, the
    point the tracker measures and the planner plans) and the directions left_k = n x t_k, n (planned path tangent
    and plate normal at the reference tool point). method "pose": dq = J^-1 [d; 0] (the fingertip moves by d, the
    gripper keeps its orientation; damped least squares with `damping` on J J^T, which only matters near a
    singularity); "position": dq = Jv^T (Jv Jv^T + damping I)^-1 d (minimum joint motion, the orientation drifts).
    basis_c = w(t) dq(left, 1 mm), basis_h = w(t) dq(n, 1 mm), w = ramp_weight over the trace window, exactly 0 at and
    outside the window's end points (which are point times). `limits` (default: basis_limits for `axes` within the
    runner's config `runner`): the corridor the segment asks for. The block has exactly the keys the runner accepts
    (~/rebot_setup/trace_correction.parse_basis); everything descriptive is under "provenance"."""
    if method not in ("pose", "position"):
        raise ValueError("method must be pose or position")
    T_point = np.asarray(T_opt, float) @ _translation(tip_cam)
    a, b = trace_window(t, q, plan, ik, T_opt, tip_cam)
    w = ramp_weight(t, float(t[a]), float(t[b]), ramp_s)
    bc, bh = np.zeros((len(t), 6)), np.zeros((len(t), 6))
    cond, rot_c, rot_h, mag_c, mag_h = [], [], [], [], []
    for k in range(len(t)):
        if w[k] <= 0.0:
            continue
        loc = plan.locate(tt.tip_in_base(ik, T_opt, q[k], tip_cam))
        J = _jacobian_at(ik, q[k], T_point)
        s = np.linalg.svd(J, compute_uv=False)
        cond.append(float(s[0] / max(s[-1], 1e-12)))
        for d, out, rot, mag in ((loc["left"], bc, rot_c, mag_c), (loc["normal"], bh, rot_h, mag_h)):
            e = np.concatenate([np.asarray(d, float) * 1e-3, np.zeros(3)])
            if method == "pose":
                dq = J.T @ np.linalg.solve(J @ J.T + damping * 1e-6 * np.eye(6), e)
            else:
                Jv = J[:3]
                dq = Jv.T @ np.linalg.solve(Jv @ Jv.T + damping * 1e-6 * np.eye(3), e[:3])
            out[k] = w[k] * dq
            rot.append(float(np.linalg.norm(J[3:] @ dq)))
            mag.append(float(np.linalg.norm(dq)))
    bc = np.round(bc, 9)
    bh = np.round(bh, 9)
    lim = limits or basis_limits(bc, bh, axes, runner or RUNNER_DEFAULTS)
    # the runner's per-joint offset bound over the corridor's corners (trace_correction.offset_bound_rad)
    cm, hm = max(abs(lim["c_mm"][0]), abs(lim["c_mm"][1])), max(abs(lim["h_mm"][0]), abs(lim["h_mm"][1]))
    bound = (cm * np.abs(bc) + hm * np.abs(bh)).max(axis=0)
    block = {"schema": SCHEMA_BASIS, "units": {"c": "mm", "h": "mm", "basis": "rad_per_mm"},
             "joint_names": ["j1", "j2", "j3", "j4", "j5", "j6"],
             "t_s": [round(float(x), 6) for x in t],
             "basis_c": [[float(v) for v in r] for r in bc],
             "basis_h": [[float(v) for v in r] for r in bh],
             "window_s": [round(float(t[a]), 6), round(float(t[b]), 6)],
             "limits": {"c_mm": [float(x) for x in lim["c_mm"]], "h_mm": [float(x) for x in lim["h_mm"]]},
             "provenance": {"producer": "crackvision.trace_tracker_live.correction_basis", "method": method,
                            "ramp_s": float(min(ramp_s, (t[b] - t[a]) / 3)), "damping": damping,
                            "point": "the fingertip: tool.observed_in_camera_optical_m through the camera frame (the "
                                     "planner's tool tip)",
                            "directions": "c: left = n x t (t: planned travel, n: plate normal, up), h: n",
                            "offset_bound_mrad": [round(1000 * float(x), 3) for x in bound]}}
    diag = {"window_index": [int(a), int(b)], "window_s": block["window_s"], "limits": block["limits"],
            "offset_bound_mrad": block["provenance"]["offset_bound_mrad"],
            "cond_max": round(max(cond), 1) if cond else None, "cond_median": round(float(np.median(cond)), 1) if cond else None,
            "dq_per_mm_mrad": {"c_max": round(1000 * max(mag_c), 3) if mag_c else None,
                               "c_median": round(1000 * float(np.median(mag_c)), 3) if mag_c else None,
                               "h_max": round(1000 * max(mag_h), 3) if mag_h else None,
                               "h_median": round(1000 * float(np.median(mag_h)), 3) if mag_h else None},
            "per_joint_max_mrad_per_mm": {"c": [round(1000 * float(x), 3) for x in np.abs(bc).max(0)],
                                          "h": [round(1000 * float(x), 3) for x in np.abs(bh).max(0)]},
            "rotation_per_mm_mrad": {"c_max": round(1000 * max(rot_c), 4) if rot_c else None,
                                     "h_max": round(1000 * max(rot_h), 4) if rot_h else None}}
    return block, diag


RUNNER_CONFIG = Path("config") / "robot" / "trace_correction.yaml"
RUNNER_DEFAULTS = {"c_mm": [-5.0, 5.0], "h_mm": [0.0, 5.0], "joint_offset_max_mrad": 40.0}


def runner_limits(root: Path | None) -> dict:
    """The corridor and per-joint bound of the runner's trace-correction config (config/robot/trace_correction.yaml,
    JSON with '#' comment lines), or the defaults the runner ships with if it is not there."""
    out = dict(RUNNER_DEFAULTS)
    try:
        f = Path(root or ".") / RUNNER_CONFIG
        doc = json.loads("\n".join(x for x in f.read_text().splitlines() if not x.lstrip().startswith("#")))
        for k in out:
            if k in doc:
                out[k] = doc[k]
        out["source"] = str(f)
    except (OSError, ValueError):
        out["source"] = "defaults (no config/robot/trace_correction.yaml)"
    return out


def basis_limits(bc: np.ndarray, bh: np.ndarray, axes: str, runner: dict, margin: float = 0.9) -> dict:
    """The corridor this segment asks for: the runner's, cross-track shrunk if needed so that c_max |Bc| stays within
    margin x the runner's per-joint bound, and height [0, 0] with axes "c" (the runner can then never move the
    fingertip up or down) or, with "ch", as much as the bound leaves (at most the runner's)."""
    bmax = margin * float(runner["joint_offset_max_mrad"]) / 1000.0
    c_lo, c_hi = float(runner["c_mm"][0]), float(runner["c_mm"][1])
    ac = np.abs(np.asarray(bc, float)).max(axis=0)
    cm = max(abs(c_lo), abs(c_hi))
    if (cm * ac).max() > bmax:
        s = bmax / (cm * ac).max()
        c_lo, c_hi = c_lo * s, c_hi * s
        cm *= s
    if axes != "ch":
        return {"c_mm": [round(c_lo, 3), round(c_hi, 3)], "h_mm": [0.0, 0.0]}
    hm = float(runner["h_mm"][1])
    abc, abh = np.abs(np.asarray(bc, float)), np.abs(np.asarray(bh, float))
    with np.errstate(divide="ignore", invalid="ignore"):
        room = np.where(abh > 0, (bmax - cm * abc) / abh, np.inf)
    hm = max(0.0, min(hm, float(np.min(room))))
    return {"c_mm": [round(c_lo, 3), round(c_hi, 3)], "h_mm": [0.0, round(np.floor(hm * 10) / 10, 1)]}


def _translation(p) -> np.ndarray:
    T = np.eye(4)
    T[:3, 3] = np.asarray(p, float)
    return T


def basis_at(block: dict, t_s: float) -> tuple[np.ndarray, np.ndarray]:
    """basis_c, basis_h at trajectory time t_s, linear between the points (the runner uses its own interpolation)."""
    t = np.asarray(block["t_s"], float)
    bc, bh = np.asarray(block["basis_c"], float), np.asarray(block["basis_h"], float)
    return (np.array([np.interp(t_s, t, bc[:, j]) for j in range(6)]),
            np.array([np.interp(t_s, t, bh[:, j]) for j in range(6)]))


def check_basis(block: dict, ik, T_opt: np.ndarray, tip_cam: np.ndarray, q: np.ndarray, plan: tt.PlannedTrace,
                cs=(-5.0, -2.5, 0.0, 2.5, 5.0), hs=(0.0, 2.5, 5.0)) -> dict:
    """FK(q_k + c basis_c + h basis_h) - FK(q_k) at every point, against w_k (c left + h n) mm: max error inside the
    window (and on its plateau), max displacement outside it, and the gripper's orientation change."""
    t = np.asarray(block["t_s"], float)
    bc, bh = np.asarray(block["basis_c"], float), np.asarray(block["basis_h"], float)
    t_a, t_b = block["window_s"]
    w = ramp_weight(t, t_a, t_b, block["provenance"]["ramp_s"])
    T_point = np.asarray(T_opt, float) @ _translation(tip_cam)
    err_in, err_plateau, out_max, rot_max, err_c, err_h = 0.0, 0.0, 0.0, 0.0, 0.0, 0.0
    for k in range(len(t)):
        T0 = ik.fk_frame(q[k], T_point)
        loc = plan.locate(T0[:3, 3])
        for c in cs:
            for h in hs:
                if c == 0.0 and h == 0.0:
                    continue
                T1 = ik.fk_frame(q[k] + c * bc[k] + h * bh[k], T_point)
                d = (T1[:3, 3] - T0[:3, 3]) * 1000.0
                if w[k] <= 0.0:
                    out_max = max(out_max, float(np.linalg.norm(d)))
                    continue
                want = w[k] * (c * loc["left"] + h * loc["normal"])
                e = float(np.linalg.norm(d - want))
                err_in = max(err_in, e)
                if w[k] >= 1.0 - 1e-12:
                    err_plateau = max(err_plateau, e)
                err_c = max(err_c, abs(float(d @ loc["left"]) - w[k] * c))
                err_h = max(err_h, abs(float(d @ loc["normal"]) - w[k] * h))
                dR = T0[:3, :3].T @ T1[:3, :3]
                rot_max = max(rot_max, float(np.arccos(np.clip((np.trace(dR) - 1) / 2, -1, 1))))
    return {"max_error_mm_window": round(err_in, 4), "max_error_mm_plateau": round(err_plateau, 4),
            "max_error_c_mm": round(err_c, 4), "max_error_h_mm": round(err_h, 4),
            "max_displacement_outside_mm": round(out_max, 6), "max_rotation_mrad": round(1000 * rot_max, 4),
            "grid": {"c_mm": list(cs), "h_mm": list(hs)}}


# ---- the tracker ---------------------------------------------------------------------------------------------------

@dataclass
class GateParams:
    """When a target may be written (apply mode). Chosen from spec06/spec07 (docs/perception/TRACE_TRACKER.md)."""
    min_used: int = 2                 # measurements used on this axis since the start (or the last re-initialisation)
    min_used_after_reject: int = 3    # consecutive used measurements after a gated / re-initialised one (2026-11-18 sim:
                                      # a burst of consistent wrong frames passes the chi-square gate on its 2nd frame
                                      # once the first one's rejection has let the prior grow)
    max_sigma_c_mm: float = 1.0       # posterior sigma of the cross-track bias
    max_sigma_h_mm: float = 0.6
    max_age_s: float = 1.2            # capture -> write; an older estimate is not written
    corridor_c_mm: tuple[float, float] = (-5.0, 5.0)
    corridor_h_mm: tuple[float, float] = (0.0, 6.0)


@dataclass
class FrameIn:
    """One frame for the tracker."""
    key: str
    rgb: np.ndarray
    depth_u16: np.ndarray
    depth_scale: float
    color_intrinsics: dict
    capture_wall_ns: int
    arrival_wall_ns: int | None = None
    recorded_state: dict | None = None      # replay: the state recorded next to the frame (offline's choice)
    extra: dict = field(default_factory=dict)


class CorrectionWriter:
    """<chain dir>/trace_correction.json, atomically (tmp + os.replace), seq strictly increasing."""

    def __init__(self, chain_dir: Path, segment_name: str):
        self.dir, self.segment = Path(chain_dir), segment_name
        self.seq = 0
        self.written: list[dict] = []

    def write(self, c_mm: float, h_mm: float, t_meas_ns: int, sigma_c: float | None, sigma_h: float | None) -> dict:
        self.seq += 1
        doc = {"schema": SCHEMA_CMD, "seq": self.seq, "segment": self.segment, "c_mm": round(float(c_mm), 4),
               "h_mm": round(float(h_mm), 4), "t_meas_unix_ns": int(t_meas_ns), "t_write_unix_ns": time.time_ns(),
               "sigma_c_mm": _r(sigma_c, 4), "sigma_h_mm": _r(sigma_h, 4)}
        tmp = self.dir / f".{COMMAND_FILE}.tmp"
        tmp.write_text(json.dumps(doc) + "\n")
        os.replace(tmp, self.dir / COMMAND_FILE)
        self.written.append(doc)
        return doc


class LiveTracker:
    """The tracker for one trace. `process(frame)` does everything for one frame and returns its log record (also
    appended to `log_path` as one JSON line); it never raises. Not thread-safe by itself: one caller at a time
    (TrackerThread, or a replay loop)."""

    def __init__(self, *, plan: tt.PlannedTrace, ik, T_opt: np.ndarray, tip_cam: np.ndarray, measurer: CrackMeasurer,
                 states: StateHistory | None = None, mode: str = "shadow", axes: str = "c",
                 kf_params: tt.KFParams | None = None, gates: GateParams | None = None,
                 writer: CorrectionWriter | None = None, nominal: NominalTrace | None = None,
                 log_path: Path | None = None, state_wait_s: float = 0.2, state_source: str = "interp",
                 clock_ns: Callable[[], int] = time.time_ns, sleep: Callable[[float], None] = time.sleep,
                 capture_offset_ms: float = 0.0):
        if mode not in ("shadow", "apply"):
            raise ValueError("mode must be shadow or apply")
        if axes not in ("c", "ch"):
            raise ValueError("axes must be c or ch")
        if state_source not in ("interp", "recorded"):
            raise ValueError("state_source must be interp or recorded")
        self.plan, self.ik, self.T_opt, self.tip = plan, ik, T_opt, np.asarray(tip_cam, float)
        self.meas, self.mode, self.axes = measurer, mode, axes
        self.states = states if states is not None else StateHistory()     # (an empty history is falsy)
        self.kfp = kf_params or tt.KFParams()
        self.kf = tt.BiasKF(self.kfp)
        self.gates = gates or GateParams()
        self.writer, self.nominal = writer, nominal
        self.log_path = Path(log_path) if log_path else None
        self.state_wait_s, self.state_source = state_wait_s, state_source
        self.clock, self.sleep = clock_ns, sleep
        # a FIXED camera latency (2026-11-18): the frame was exposed this long before its stamp. A real D405 frame is
        # stamped at host arrival, after transfer and alignment (30-70 ms after the exposure, not yet measured on this
        # arm); the arm state, the age gate and the measurement time of a written target then use stamp - offset.
        # 0 (default) = the stamp as given, exactly as before. Simulated frames carry their exact render time: keep 0.
        if not (math.isfinite(float(capture_offset_ms)) and 0.0 <= float(capture_offset_ms) <= CAPTURE_OFFSET_MAX_MS):
            raise ValueError(f"capture_offset_ms must be in [0, {CAPTURE_OFFSET_MAX_MS:g}] ms")
        self.capture_offset_ms = float(capture_offset_ms)
        self.capture_offset_ns = int(round(self.capture_offset_ms * 1e6))
        self.hover_mm = plan.hover_m * 1000.0
        self.prev_arc_mm: float | None = None
        self.prev_wall_ns: int | None = None
        self.n_on_trace = 0
        self.used_since_reset = [0, 0]
        self.used_since_reject = [10 ** 6, 10 ** 6]          # consecutive used measurements since the last rejection
        self.last_h_target = 0.0
        self.records: list[dict] = []
        self._log_lock = threading.Lock()
        self.counts = {"frames": 0, "failed": 0, "on_trace": 0, "measured": 0, "written": 0, "gated_out": 0}
        if self.log_path is not None:
            self.log_path.parent.mkdir(parents=True, exist_ok=True)
            self.log_path.write_text("")

    # -- one frame ----------------------------------------------------------------------------------------------
    def capture_ns(self, fr: FrameIn) -> int:
        """The instant the frame shows: its stamp minus the fixed latency offset (0 by default: the stamp)."""
        return int(fr.capture_wall_ns) - self.capture_offset_ns

    def _state(self, fr: FrameIn) -> tuple[StateAt | None, str]:
        if self.state_source == "recorded":
            if fr.recorded_state is None:
                return None, "no recorded state with the frame"
            return recorded_state_at(fr.recorded_state), ""
        t_cap = self.capture_ns(fr)
        t_end = time.monotonic() + self.state_wait_s
        while True:
            newest = self.states.newest_ns()
            if newest is not None and newest >= t_cap:
                break
            if time.monotonic() >= t_end:
                break
            self.sleep(0.01)
        return self.states.at(t_cap)

    def _nominal(self, st: StateAt) -> tuple[np.ndarray, str, float | None]:
        if st.ref_nominal is not None:
            return st.ref_nominal, "published", None
        if st.applied is None or (abs(st.applied[0]) < 1e-9 and abs(st.applied[1]) < 1e-9):
            return st.ref, "ref (no correction applied)", None
        if self.nominal is None:
            raise RuntimeError("a correction is applied but there is no nominal trajectory to undo it")
        qn, tq = self.nominal.nominal(st.ref)
        return qn, "along-track lookup" if tq is not None else "ref (outside the window)", tq

    def process(self, fr: FrameIn) -> dict:
        t_start = self.clock()
        rec: dict[str, Any] = {"schema": SCHEMA_LOG, "frame": fr.key, "mode": self.mode,
                               "t": {"capture_ns": int(fr.capture_wall_ns), "arrival_ns": fr.arrival_wall_ns,
                                     "start_ns": t_start}, "ok": False}
        if self.capture_offset_ns:
            rec["t"] |= {"capture_offset_ms": self.capture_offset_ms, "capture_used_ns": self.capture_ns(fr)}
        if fr.extra:
            rec["frame_extra"] = fr.extra
        self.counts["frames"] += 1
        try:
            self._process(fr, rec)
        except Exception as exc:  # noqa: BLE001  a frame that fails gives no estimate; the run goes on
            rec["ok"] = False
            rec["why"] = f"{type(exc).__name__}: {exc}"
            rec["traceback"] = traceback.format_exc(limit=4)[-800:]
        rec["t"]["output_ns"] = self.clock()
        rec["t"]["latency_ms"] = round((rec["t"]["output_ns"] - self.capture_ns(fr)) / 1e6, 1)
        if fr.arrival_wall_ns is not None:
            rec["t"]["queue_ms"] = round((t_start - fr.arrival_wall_ns) / 1e6, 1)
        if not rec.get("ok"):
            self.counts["failed"] += 1
        self.records.append(rec)
        self._log(rec)
        return rec

    def _log(self, rec: dict) -> None:
        """One JSON line (the worker and TrackerThread.submit both log: one lock, whole lines)."""
        if self.log_path is None:
            return
        try:
            line = json.dumps(rec, default=_json_default) + "\n"
            with self._log_lock, open(self.log_path, "a") as fh:
                fh.write(line)
        except (OSError, TypeError, ValueError):
            pass

    def _process(self, fr: FrameIn, rec: dict) -> None:
        st, why = self._state(fr)
        rec["t"]["state_ns"] = self.clock()
        if st is None:
            rec["why"] = f"state: {why}"
            return
        rec["state"] = st.log()
        q_nom, nom_how, tq = self._nominal(st)
        rec["nominal"] = {"how": nom_how, "t_traj_s": _r(tq, 4), "ref_nominal_rad": _rl(q_nom)}
        p_ref = tt.tip_in_base(self.ik, self.T_opt, q_nom, self.tip)
        loc = self.plan.locate(p_ref)
        on_trace = bool(loc["distance_m"] <= ON_TRACE_TOL_M and not loc["at_end"])
        cj, hj, d = tt.encoder_part(self.ik, self.T_opt, st.positions, q_nom, self.tip, loc["left"], loc["normal"])
        R_bo = self.ik.fk_frame(st.positions, self.T_opt)[:3, :3]
        travel_cam = R_bo.T @ loc["tangent"]
        arc_mm = loc["arc_m"] * 1000.0
        rec |= {"on_trace": on_trace, "plan_dist_mm": _r(loc["distance_m"] * 1000, 3), "plan_arc_mm": _r(arc_mm, 3),
                "c_joint": _r(cj, 4), "h_joint": _r(hj, 4)}
        if st.applied is not None:
            # what the commanded reference holds of the correction (FK(cmd) - FK(nominal)), for the log
            dc = (tt.tip_in_base(self.ik, self.T_opt, st.ref, self.tip) - p_ref) * 1000.0
            rec["applied"] = {"state_c_mm": _r(st.applied[0], 3), "state_h_mm": _r(st.applied[1], 3),
                              "cmd_c_mm": _r(float(dc @ loc["left"]), 3), "cmd_h_mm": _r(float(dc @ loc["normal"]), 3)}
        mr = self.meas.measure(fr.key, fr.rgb, fr.depth_u16, fr.depth_scale, fr.color_intrinsics, travel_cam)
        m = mr.m
        rec["t"]["measure_end_ns"] = self.clock()
        rec["meas"] = m.summary() | {"stage": mr.stage}
        rec["stages"] = [{k: v for k, v in s.items()} for s in mr.stages]
        calls = [c for s in mr.stages for c in s["model_calls"]]
        if calls:
            rec["t"]["inference_start_ns"] = calls[0]["start_ns"]
            rec["t"]["inference_end_ns"] = calls[-1]["end_ns"]
            rec["t"]["inference_ms"] = round(sum(c["end_ns"] - c["start_ns"] for c in calls) / 1e6, 1)
        rec["c_meas"] = _r(m.cross_track_mm, 4) if m.ok else None
        rec["h_meas"] = _r(m.height_mm, 4) if m.ok else None
        rec["var_c"] = _r(m.var_ct, 5) if m.ok else None
        rec["var_h"] = _r(m.var_h, 5) if m.ok else None
        if m.ok:
            self.counts["measured"] += 1
        rec["ok"] = True
        if not on_trace:
            rec["filter"] = None
            return
        self.counts["on_trace"] += 1
        # the filter: exactly trace_tracker.run_filter over the frames on the trace
        if self.n_on_trace > 0:
            ds = abs(arc_mm - self.prev_arc_mm)
            dt = (st.t_before_ns - self.prev_wall_ns) / 1e9 if self.prev_wall_ns is not None else 0.0
            self.kf.predict(ds, dt)
        self.n_on_trace += 1
        self.prev_arc_mm, self.prev_wall_ns = arc_mm, st.t_before_ns
        b_prior, P_prior = self.kf.x.copy(), self.kf.P.copy()
        mz = np.array([m.cross_track_mm, m.height_mm - self.hover_mm]) if m.ok else np.full(2, np.nan)
        var = np.array([m.var_ct, m.var_h]) if m.ok else np.full(2, np.nan)
        u = self.kf.update(mz - np.array([cj, hj]), var)
        for a in range(2):
            if u["status"][a] == "used":
                self.used_since_reset[a] += 1
                self.used_since_reject[a] += 1
            elif u["status"][a] == "reset":
                self.used_since_reset[a] = 0
                self.used_since_reject[a] = 0
            elif u["status"][a] == "gated":
                self.used_since_reject[a] = 0
        rec["filter"] = {"b_prior": _rl(b_prior, 5), "P_prior": _rl(P_prior, 5), "b_post": _rl(self.kf.x, 5),
                         "P_post": _rl(self.kf.P, 5), "sigma_post": _rl(np.sqrt(self.kf.P), 4),
                         "innov": _rl(u["innov"], 5), "nis": _rl(u["nis"], 4), "status": list(u["status"]),
                         "used_since_reset": list(self.used_since_reset),
                         "used_since_reject": [min(x, 999) for x in self.used_since_reject],
                         "total_post": _rl(np.array([cj, hj]) + self.kf.x, 4)}
        rec["t"]["filter_end_ns"] = self.clock()
        self._decide(fr, rec, u["status"])

    def _decide(self, fr: FrameIn, rec: dict, status: list[str]) -> None:
        """Gates -> target -> (apply) write. In shadow mode the decision is logged only."""
        g = self.gates
        b, sig = self.kf.x, np.sqrt(self.kf.P)
        age = (self.clock() - self.capture_ns(fr)) / 1e9
        why = []
        if status[0] != "used":
            why.append(f"cross-track measurement {status[0]}")
        if self.used_since_reset[0] < g.min_used:
            why.append(f"{self.used_since_reset[0]} < {g.min_used} cross-track measurements used")
        elif self.used_since_reject[0] < g.min_used_after_reject:
            why.append(f"{self.used_since_reject[0]} < {g.min_used_after_reject} cross-track measurements used since "
                       "the last rejected one")
        if sig[0] > g.max_sigma_c_mm:
            why.append(f"sigma_c {sig[0]:.2f} > {g.max_sigma_c_mm} mm")
        if age > g.max_age_s:
            why.append(f"estimate {age:.2f} s old > {g.max_age_s} s")
        c_raw = -float(b[0])
        c_t = float(np.clip(c_raw, *g.corridor_c_mm))
        h_t, h_ok, h_why = 0.0, False, []
        if self.axes == "ch":
            if status[1] != "used":
                h_why.append(f"height measurement {status[1]}")
            if self.used_since_reset[1] < g.min_used:
                h_why.append(f"{self.used_since_reset[1]} < {g.min_used} height measurements used")
            elif self.used_since_reject[1] < g.min_used_after_reject:
                h_why.append(f"{self.used_since_reject[1]} < {g.min_used_after_reject} height measurements used since "
                             "the last rejected one")
            if sig[1] > g.max_sigma_h_mm:
                h_why.append(f"sigma_h {sig[1]:.2f} > {g.max_sigma_h_mm} mm")
            h_ok = not h_why
            # the runner never lowers the fingertip; a target below 0 is 0 (the hover floor rule stays as planned)
            h_t = float(np.clip(-float(b[1]), *g.corridor_h_mm)) if h_ok else self.last_h_target
        dec = {"pass": not why, "why": why, "target_c_mm": _r(c_t, 4), "target_c_unclamped_mm": _r(c_raw, 4),
               "saturated_c": bool(abs(c_t - c_raw) > 1e-9), "age_s": _r(age, 3), "axes": self.axes}
        if self.axes == "ch":
            dec |= {"target_h_mm": _r(h_t, 4), "height_pass": h_ok, "height_why": h_why,
                    "target_h_unclamped_mm": _r(-float(b[1]), 4)}
        if not why and self.mode == "apply" and self.writer is not None:
            doc = self.writer.write(c_t, h_t, self.capture_ns(fr), float(sig[0]), float(sig[1]) if self.axes == "ch" else None)
            if self.axes == "ch" and h_ok:
                self.last_h_target = h_t
            dec["written"] = {"seq": doc["seq"], "c_mm": doc["c_mm"], "h_mm": doc["h_mm"],
                              "t_write_ns": doc["t_write_unix_ns"]}
            self.counts["written"] += 1
            rec["t"]["write_ns"] = doc["t_write_unix_ns"]
        elif why:
            self.counts["gated_out"] += 1
        rec["decision"] = dec

    # -- summary ------------------------------------------------------------------------------------------------
    def summary(self) -> dict:
        recs = self.records
        lat = [r["t"]["latency_ms"] for r in recs if r.get("ok")]
        inf = [r["t"].get("inference_ms") for r in recs if r["t"].get("inference_ms") is not None]
        stages: dict[str, int] = {}
        for r in recs:
            s = (r.get("meas") or {}).get("stage") if (r.get("meas") or {}).get("ok") else None
            if s:
                stages[s] = stages.get(s, 0) + 1
        last = next((r["filter"] for r in reversed(recs) if r.get("filter")), None)
        fails: dict[str, int] = {}
        for r in recs:
            if not r.get("ok"):
                k = str(r.get("why", "?"))[:80]
                fails[k] = fails.get(k, 0) + 1
        pct = lambda v, p: None if not v else round(float(np.percentile(v, p)), 1)   # noqa: E731
        return {"mode": self.mode, "axes": self.axes, "counts": dict(self.counts), "measured_by_stage": stages,
                "latency_ms": {"median": pct(lat, 50), "p95": pct(lat, 95), "max": pct(lat, 100)},
                "inference_ms": {"median": pct(inf, 50), "p95": pct(inf, 95), "max": pct(inf, 100)},
                "last_filter": last, "failures": fails,
                "written": len(self.writer.written) if self.writer else 0,
                "kf": asdict(self.kfp), "gates": asdict(self.gates),
                "measurer": {"stage_order": self.meas.order, "roi_source": self.meas.roi_source,
                             "roi_radius_mm": self.meas.radius}, "state_source": self.state_source} | (
                {"capture_offset_ms": self.capture_offset_ms} if self.capture_offset_ns else {})


def _json_default(o):
    if isinstance(o, np.ndarray):
        return o.tolist()
    if isinstance(o, (np.floating, np.integer)):
        return o.item()
    if isinstance(o, np.bool_):
        return bool(o)
    return str(o)


class TrackerThread:
    """LiveTracker.process in a worker thread. `submit` never blocks: the mailbox holds one frame; a frame that
    arrives while one is still waiting replaces it (the replaced frame is logged as skipped). Nothing raised in the
    worker reaches the caller."""

    def __init__(self, tracker: LiveTracker, warmup: Callable[[], Any] | None = None):
        self.tr = tracker
        self.q: queue.Queue = queue.Queue(maxsize=1)
        self.skipped: list[str] = []
        self.errors = 0
        self.warmup, self.warmup_s, self.warmup_error = warmup, None, None
        self._stop = threading.Event()
        self.th = threading.Thread(target=self._run, daemon=True, name="trace_tracker")
        self.th.start()

    def submit(self, fr: FrameIn) -> None:
        try:
            if fr.arrival_wall_ns is None:
                fr.arrival_wall_ns = time.time_ns()
            try:
                self.q.put_nowait(fr)
            except queue.Full:
                try:
                    old = self.q.get_nowait()
                    self.skipped.append(old.key)
                    self.tr._log({"schema": SCHEMA_LOG, "frame": old.key, "ok": False,
                                  "why": "skipped: the tracker was still busy with an earlier frame",
                                  "t": {"capture_ns": old.capture_wall_ns, "arrival_ns": old.arrival_wall_ns}})
                except queue.Empty:
                    pass
                self.q.put_nowait(fr)
        except Exception:  # noqa: BLE001
            self.errors += 1

    def _run(self) -> None:
        if self.warmup is not None:               # in the worker: the caller (the trace segment) never waits for it
            try:
                t0 = time.time()
                self.warmup()
                self.warmup_s = round(time.time() - t0, 2)
            except Exception as exc:  # noqa: BLE001
                self.warmup_error = f"{type(exc).__name__}: {exc}"
        while not (self._stop.is_set() and self.q.empty()):
            try:
                fr = self.q.get(timeout=0.1)
            except queue.Empty:
                continue
            try:
                self.tr.process(fr)
            except Exception:  # noqa: BLE001  (process never raises; belt and braces)
                self.errors += 1

    def stop(self, timeout_s: float = 5.0) -> bool:
        """Finish the waiting frame (if any) and end. True if the worker ended within timeout_s."""
        self._stop.set()
        self.th.join(timeout=timeout_s)
        return not self.th.is_alive()
