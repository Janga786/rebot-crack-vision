"""Opt-in bounded trace correction for demo_move.py --chain (2026-11-18; interface with the repo:
crackvision.trace_tracker / smooth_run, the "trace_correction" interface note of 2026-11-17).

Pure Python, no bus access, no motorbridge: these functions only turn numbers into numbers. demo_move.py uses them only
when the operator passes --trace-correction CONFIG for a run; without that flag nothing here is constructed or called
and the command stream is what it was before.

The correction is two scalars, c (cross-track, mm, + = fingertip left of the crack looking along travel) and h (height,
mm, + = up). The repo side puts into the trace segment, for every trajectory point, the joint offset per mm of each
("basis", rad/mm). The runner sends

    q_cmd(t) = q_ref(t) + c(t) * Bc(t) + h(t) * Bh(t)
    v_cmd(t) = v_ref(t) + c * dBc/dt + h * dBh/dt + c' * Bc + h' * Bh

where Bc, Bh are interpolated exactly as the reference is (the same monotone cubic through the same knot times, the
same slow factor), and c, h move toward the latest valid command (<chain dir>/trace_correction.json) clamped to a
corridor, at a rate limit, held when the commands stop and returned to 0 when they stay away.

What is here:
  load_config        the strict loader of crackvision.trace_correction/1 (+ hard limits a file cannot exceed)
  parse_basis        the strict check of a segment's "trace_correction" block -> Basis
  BasisPath          the basis interpolated on the segment's (slowed) trajectory time
  offset_bound_rad   per joint, the largest |offset| any corrected command can have
  gravity_slope_bound   per joint pair, a pose-independent bound on |d gravity_i / d q_j| from the model's masses
  CommandFile / validate_command   the polled command file: bounded, non-blocking, never trusted
  Corrector          the scalar state machine: clamp, rate limit, freshness hold, decay, zero
  LoopCorrection     the control loop's one instance: polls, steps, composes the corrected command, logs
"""
from __future__ import annotations

import hashlib
import json
import math
import os
from pathlib import Path
from typing import Optional

CONFIG_SCHEMA = "crackvision.trace_correction/1"
BASIS_SCHEMA = "crackvision.trace_correction_basis/1"
CMD_SCHEMA = "crackvision.trace_correction_cmd/1"
CMD_FILE = "trace_correction.json"
JOINTS = ("j1", "j2", "j3", "j4", "j5", "j6")      # never the gripper (j7)
BASIS_UNITS = {"c": "mm", "h": "mm", "basis": "rad_per_mm"}

# hard limits in code: a config file outside these is refused, not clipped
HARD_C_MM = 6.0                 # |c| <= 6 mm
HARD_H_MM = 8.0                 # 0 <= h <= 8 mm (the correction may raise the fingertip, never lower it)
HARD_RATE_MM_S = 5.0            # rate <= 5 mm/s
HARD_OFFSET_MRAD = 60.0         # per-joint |offset| <= 60 mrad (the tracking abort is 100 mrad)
HARD_POLL_HZ = 20.0
HOLD_RANGE_S = (0.2, 5.0)
DECAY_MAX_S = 10.0
MAX_CMD_BYTES = 4096
FUTURE_TOL_S = 1.0              # a command written more than this in the future is refused
DT_MAX_S = 0.05                 # one step never integrates more than this (a stalled cycle cannot jump)
TIME_TOL_S = 1e-9
INFO_KEYS = ("notes", "provenance", "created_utc", "producer")   # descriptive keys a file may also carry


# ---- config -----------------------------------------------------------------------------------------------------
def _num(v) -> bool:
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _pair(path, key, v) -> tuple[float, float]:
    if not (isinstance(v, list) and len(v) == 2 and all(_num(x) for x in v) and v[0] <= v[1]):
        raise ValueError(f"{path}: {key} must be [lo, hi] (finite, lo <= hi), got {v!r}")
    return float(v[0]), float(v[1])


def load_config(path) -> tuple[dict, str]:
    """JSON with '#' comment lines (as config/robot/friction_model.yaml). -> ({c_mm, h_mm, rate_mm_s, hold_after_s,
    decay_after_s, joint_offset_max_mrad, poll_hz}, sha256). Raises ValueError on anything unexpected."""
    raw = Path(path).expanduser().read_bytes()
    text = "\n".join(l for l in raw.decode("utf-8").splitlines() if not l.lstrip().startswith("#"))
    doc = json.loads(text)
    if not isinstance(doc, dict) or doc.get("schema") != CONFIG_SCHEMA:
        raise ValueError(f"{path}: schema is {doc.get('schema') if isinstance(doc, dict) else None!r}, "
                         f"expected {CONFIG_SCHEMA!r}")
    keys = ("c_mm", "h_mm", "rate_mm_s", "hold_after_s", "decay_after_s", "joint_offset_max_mrad", "poll_hz")
    missing = [k for k in keys if k not in doc]
    if missing:
        raise ValueError(f"{path}: missing {missing}")
    unknown = set(doc) - set(keys) - {"schema"} - set(INFO_KEYS)
    if unknown:
        raise ValueError(f"{path}: unknown keys {sorted(unknown)}")
    c = _pair(path, "c_mm", doc["c_mm"])
    h = _pair(path, "h_mm", doc["h_mm"])
    if not (-HARD_C_MM <= c[0] <= 0.0 <= c[1] <= HARD_C_MM):
        raise ValueError(f"{path}: c_mm {list(c)} must contain 0 and stay within +-{HARD_C_MM} mm")
    if not (h[0] == 0.0 and 0.0 <= h[1] <= HARD_H_MM):
        raise ValueError(f"{path}: h_mm {list(h)} must be [0, hi] with hi <= {HARD_H_MM} mm (never lower the tip)")
    out = {"c_mm": c, "h_mm": h}
    for key, lo, hi, lo_open in (("rate_mm_s", 0.0, HARD_RATE_MM_S, True),
                                 ("hold_after_s", HOLD_RANGE_S[0], HOLD_RANGE_S[1], False),
                                 ("joint_offset_max_mrad", 0.0, HARD_OFFSET_MRAD, True),
                                 ("poll_hz", 0.0, HARD_POLL_HZ, True)):
        v = doc[key]
        if not _num(v) or not ((lo < v) if lo_open else (lo <= v)) or not v <= hi:
            raise ValueError(f"{path}: {key} = {v!r} is outside {'(' if lo_open else '['}{lo}, {hi}]")
        out[key] = float(v)
    v = doc["decay_after_s"]
    if not _num(v) or not out["hold_after_s"] <= v <= DECAY_MAX_S:
        raise ValueError(f"{path}: decay_after_s = {v!r} must be in [hold_after_s, {DECAY_MAX_S}]")
    out["decay_after_s"] = float(v)
    return out, hashlib.sha256(raw).hexdigest()


# ---- basis ------------------------------------------------------------------------------------------------------
class Basis:
    """A checked basis: rows on the segment's own knot times. c/h = the effective corridor (config AND the basis'
    limits), iw = (index of window start, index of window end) in the knot list."""

    def __init__(self, times, bc, bh, iw, c, h, offset_max_rad) -> None:
        self.times, self.bc, self.bh, self.iw, self.c, self.h = times, bc, bh, iw, c, h
        self.window_s = (times[iw[0]], times[iw[1]])
        self.offset_max_rad = offset_max_rad
        self.bound_rad = offset_bound_rad(bc, bh, c, h)
        self.c_moves = self.c[0] != self.c[1]      # False: c is clamped to its only value (0), so c' is always 0
        self.h_moves = self.h[0] != self.h[1]

    def corners(self) -> list[tuple[float, float]]:
        """The DISTINCT corners of the allowed (c, h) box: every offset c * Bc + h * Bh (linear in c, h) lies between
        their offsets. 4 for a full box, 2 when one scalar's range is a single value (e.g. h [0, 0]: cross-track
        only), none when the box is the single point (0, 0): the correction is then identically 0 (offset and its
        speed), so the command is the nominal one, which the nominal check covers. (0, 0) as ONE corner of a larger
        box is kept: there the other scalar can still be moving at the rate limit, which only the corner check covers."""
        out = [(c, h) for c in sorted(set(self.c)) for h in sorted(set(self.h))]
        return [] if out == [(0.0, 0.0)] else out

    def rate_weight(self, bc: dict, bh: dict, n: str) -> float:
        """|Bc| + |Bh| of joint n, each only if that scalar can move: the joint speed the correction adds per mm/s."""
        return (abs(bc[n]) if self.c_moves else 0.0) + (abs(bh[n]) if self.h_moves else 0.0)


def offset_bound_rad(bc, bh, c, h) -> dict:
    """Per joint: max over the rows of c_max * |Bc| + h_max * |Bh| (an upper bound of |c * Bc + h * Bh| over the box;
    the monotone cubic between rows never leaves the rows' range, so the bound holds between rows too)."""
    cm, hm = max(abs(c[0]), abs(c[1])), max(abs(h[0]), abs(h[1]))
    return {n: max(cm * abs(rc[k]) + hm * abs(rh[k]) for rc, rh in zip(bc, bh)) for k, n in enumerate(JOINTS)}


def parse_basis(block, times: list, cfg: dict) -> Basis:
    """The segment's "trace_correction" block, checked against the segment's knot times and the run's config.
    Raises ValueError with a short reason (the segment is then refused)."""
    if not isinstance(block, dict):
        raise ValueError("trace_correction is not an object")
    keys = {"schema", "units", "joint_names", "t_s", "basis_c", "basis_h", "window_s", "limits"}
    missing = sorted(keys - set(block))
    if missing:
        raise ValueError(f"basis: missing {missing}")
    unknown = sorted(set(block) - keys - set(INFO_KEYS))
    if unknown:
        raise ValueError(f"basis: unknown keys {unknown}")
    if block["schema"] != BASIS_SCHEMA:
        raise ValueError(f"basis: schema {block['schema']!r} != {BASIS_SCHEMA!r}")
    if block["units"] != BASIS_UNITS:
        raise ValueError(f"basis: units {block['units']!r} != {BASIS_UNITS!r}")
    if block["joint_names"] != list(JOINTS):
        raise ValueError(f"basis: joint_names {block['joint_names']!r} != {list(JOINTS)}")
    ts = block["t_s"]
    n = len(times)
    if not (isinstance(ts, list) and len(ts) == n and all(_num(t) for t in ts)):
        raise ValueError(f"basis: t_s must be {n} finite times (one per segment point)")
    bad = next((k for k, (a, b) in enumerate(zip(ts, times)) if abs(a - b) > TIME_TOL_S), None)
    if bad is not None:
        raise ValueError(f"basis: t_s[{bad}] = {ts[bad]} is not the segment's point time {times[bad]}")
    rows = {}
    for key in ("basis_c", "basis_h"):
        b = block[key]
        if not (isinstance(b, list) and len(b) == n and all(isinstance(r, list) and len(r) == 6 and all(_num(x) for x in r)
                                                            for r in b)):
            raise ValueError(f"basis: {key} must be {n} rows of 6 finite numbers")
        rows[key] = [[float(x) for x in r] for r in b]
    w = block["window_s"]
    if not (isinstance(w, list) and len(w) == 2 and all(_num(x) for x in w) and w[0] < w[1]):
        raise ValueError(f"basis: window_s must be [t_start, t_end] with t_start < t_end, got {w!r}")
    iw = []
    for x in w:
        k = next((k for k, t in enumerate(times) if abs(t - x) <= TIME_TOL_S), None)
        if k is None:
            raise ValueError(f"basis: window_s {x} is not one of the segment's point times (snap it to a point)")
        iw.append(k)
    for k in range(n):
        if (k <= iw[0] or k >= iw[1]) and any(x != 0.0 for x in rows["basis_c"][k] + rows["basis_h"][k]):
            raise ValueError(f"basis: row {k} (t {times[k]:.3f} s) is outside the window {list(w)} but not 0")
    lim = block["limits"]
    if not (isinstance(lim, dict) and set(lim) == {"c_mm", "h_mm"}):
        raise ValueError(f"basis: limits must be {{c_mm, h_mm}}, got {lim!r}")
    pc, ph = _pair("basis", "limits.c_mm", lim["c_mm"]), _pair("basis", "limits.h_mm", lim["h_mm"])
    c = (max(cfg["c_mm"][0], pc[0]), min(cfg["c_mm"][1], pc[1]))
    h = (max(cfg["h_mm"][0], ph[0]), min(cfg["h_mm"][1], ph[1]))
    if not (c[0] <= 0.0 <= c[1] and h[0] <= 0.0 <= h[1]):
        raise ValueError(f"basis: the corridor (config and basis limits) c {list(c)} h {list(h)} does not contain 0")
    h = (0.0, h[1])
    bmax = cfg["joint_offset_max_mrad"] / 1000.0
    basis = Basis(list(times), rows["basis_c"], rows["basis_h"], tuple(iw), c, h, bmax)
    over = {j: round(v * 1000, 2) for j, v in basis.bound_rad.items() if v > bmax}
    if over:
        k = max(range(n), key=lambda k: max(abs(x) for x in rows["basis_c"][k] + rows["basis_h"][k]))
        raise ValueError(f"basis: per-joint offset bound {over} mrad over {cfg['joint_offset_max_mrad']:g} mrad "
                         f"(largest row {k}, t {times[k]:.3f} s: a singular pose?)")
    return basis


class BasisPath:
    """The basis on played time, exactly as demo_move.TrajPath interpolates the reference: knot times x slow, the
    same monotone cubic slopes (pchip_slopes) and the same Hermite evaluation, the same interval search. at(tau) takes
    tau = played time since the start of the segment's trajectory piece (TrajPath.at's tau)."""

    def __init__(self, basis: Basis, slow: float, pchip_slopes, hermite, name: str = "") -> None:
        self.basis, self.name, self.slow, self._hermite = basis, name, float(slow), hermite
        self.times = [t * slow for t in basis.times]
        self.window = (self.times[basis.iw[0]], self.times[basis.iw[1]])
        self.series = {}
        for key, rows in (("c", basis.bc), ("h", basis.bh)):
            for k, n in enumerate(JOINTS):
                y = [r[k] for r in rows]
                self.series[key, n] = (y, pchip_slopes(self.times, y))
        self.zero = {n: 0.0 for n in JOINTS}

    def in_window(self, tau: float) -> bool:
        return self.window[0] <= tau <= self.window[1]

    def local_bound(self, tau: float) -> dict:
        """Per joint, c_max |Bc| + h_max |Bh| over the two rows around tau: bounds |offset| at tau (the monotone cubic
        stays between its rows). 0 outside [0, T)."""
        ts = self.times
        if not 0.0 <= tau < ts[-1]:
            return dict(self.zero)
        i = max(0, min(len(ts) - 2, next(i for i in range(len(ts) - 1) if tau < ts[i + 1])))
        b = self.basis
        cm, hm = max(abs(b.c[0]), abs(b.c[1])), max(abs(b.h[0]), abs(b.h[1]))
        return {n: max(cm * abs(b.bc[r][k]) + hm * abs(b.bh[r][k]) for r in (i, i + 1)) for k, n in enumerate(JOINTS)}

    def at(self, tau: float) -> tuple[dict, dict, dict, dict]:
        """-> (Bc, Bh, dBc/dt, dBh/dt) per joint (rad/mm, rad/mm per played second). 0 outside [0, T)."""
        ts = self.times
        if not 0.0 <= tau < ts[-1]:
            z = self.zero
            return dict(z), dict(z), dict(z), dict(z)
        i = max(0, min(len(ts) - 2, next(i for i in range(len(ts) - 1) if tau < ts[i + 1])))
        h = ts[i + 1] - ts[i]
        s = (tau - ts[i]) / h
        out = ({}, {}, {}, {})
        for (key, n), (y, m) in self.series.items():
            b, db = self._hermite(y[i], y[i + 1], m[i], m[i + 1], h, s)
            k = 0 if key == "c" else 1
            out[k][n], out[k + 2][n] = b, db
        return out


def trajectory_piece(path) -> Optional[tuple[float, float]]:
    """(t0, T) of the path's "trajectory" piece in played time, or None (a ReturnPath, a choreography)."""
    kinds = getattr(path, "kinds", None) or []
    for kind, seg in zip(kinds, getattr(path, "segs", [])):
        if kind == "trajectory":
            return seg[0], seg[1]
    return None


# ---- gravity bound ----------------------------------------------------------------------------------------------
def gravity_slope_bound(gm, arm_joints: dict) -> dict:
    """{(i, j): L} with |d g_i / d q_j| <= L for every pose (Nm/rad), from the model's masses (|m|, extra point masses
    included) and the rigid distances of the chain (the triangle inequality over the joint origins: no pose can put a
    mass farther from a joint than that). For a mass k below joint i, torque about a_i: tau = a_i . (r_ik x m_k g).
    Turning a joint j at or above i turns a_i and r_ik: |d tau| <= 2 |m g| |r_ik| (|m g| |r_ik| for j = i). Turning
    a joint j below i turns only the masses below j: |d tau| <= |m g| |r_jk|. A joint whose axis is along gravity
    and that carries the whole arm (J1, checked here, not assumed) cannot change any gravity torque: L = 0."""
    g = 9.81
    order = gm.order
    parent = {c: (p, org) for name, typ, p, c, org, ax in order}
    child = {name: c for name, typ, p, c, org, ax in order}

    def tr(org) -> float:
        return math.sqrt(org[0][3] ** 2 + org[1][3] ** 2 + org[2][3] ** 2)

    def dist(joint: str, mass: str) -> float:
        m_org = gm.inertial[mass][1]
        cur, d = gm._extra_parent.get(mass, mass), tr(m_org)
        while cur != child[joint]:
            p, org = parent[cur]
            d += tr(org)
            cur = p
        return d

    def masses(joint: str) -> list:
        return [k for k in gm.inertial if gm._extra_parent.get(k, k) in gm.sub[joint]]

    names = list(arm_joints.items())
    # the first moving joint, if it hangs on the base (gravity -Z in the base frame) and turns about the vertical:
    # it turns the whole arm about gravity, which changes no gravity torque
    vertical = set()
    for name, typ, p, c, org, ax in order:
        if typ not in ("revolute", "continuous"):
            continue
        n_ax = math.sqrt(sum(x * x for x in ax))
        a = [sum(org[i][k] * ax[k] for k in range(3)) / n_ax for i in range(3)]   # its axis in the parent frame
        if p == gm.base and abs(abs(a[2]) - 1.0) < 1e-9:
            vertical.add(name)
        break
    idx = {s: k for k, (s, _) in enumerate(names)}
    out = {}
    for si, ni in names:
        for sj, nj in names:
            if nj in vertical:
                out[si, sj] = 0.0
            elif idx[sj] <= idx[si]:
                k = 1.0 if sj == si else 2.0
                out[si, sj] = k * g * sum(abs(gm.inertial[m][0]) * dist(ni, m) for m in masses(ni))
            else:
                out[si, sj] = g * sum(abs(gm.inertial[m][0]) * dist(nj, m) for m in masses(nj))
    return out


# ---- command file -----------------------------------------------------------------------------------------------
class CommandFile:
    """<chain dir>/trace_correction.json. poll() looks at the file's (mtime_ns, size, inode) and reads it only when
    that changed: at most MAX_CMD_BYTES + 1 bytes, non-blocking. Returns None (nothing new) or (bytes, reason)."""

    def __init__(self, path: Path) -> None:
        self.path = Path(path)
        self.sig = None

    def reset(self) -> None:
        self.sig = None

    def poll(self):
        try:
            st = os.stat(self.path)
        except FileNotFoundError:
            self.sig = None
            return None
        except OSError:
            return None
        sig = (st.st_mtime_ns, st.st_size, st.st_ino)
        if sig == self.sig:
            return None
        self.sig = sig
        if st.st_size > MAX_CMD_BYTES:
            return b"", "too_large"
        try:
            fd = os.open(self.path, os.O_RDONLY | getattr(os, "O_NONBLOCK", 0))
            try:
                data = os.read(fd, MAX_CMD_BYTES + 1)
            finally:
                os.close(fd)
        except OSError:
            return b"", "read_error"
        return data, None


NS_ABS_MAX = 2 ** 63           # t_meas_unix_ns / t_write_unix_ns: an int64 nanosecond time, or the command is refused


def validate_command(data: bytes, segment: str, last_seq: Optional[int], now_ns: int, hold_after_s: float):
    """-> (command, None) or (None, reason). command: {seq, c_mm, h_mm, t_meas_unix_ns, t_write_unix_ns, write_age_s,
    sigma_c_mm, sigma_h_mm}. Never raises (audit 2026-11-18 F4: an integer too large for a float, or any other
    unexpected value, is a refusal: "bad_field", or "internal" for anything not foreseen)."""
    try:
        return _validate_command(data, segment, last_seq, now_ns, hold_after_s)
    except (OverflowError, ValueError, TypeError, ArithmeticError):
        return None, "bad_field"
    except Exception:  # noqa: BLE001  (never into the control loop)
        return None, "internal"


def _num_ok(v) -> bool:
    """A JSON number that is a finite float (an int too large for a float is not)."""
    if not isinstance(v, (int, float)) or isinstance(v, bool):
        return False
    try:
        return math.isfinite(float(v))
    except OverflowError:
        return False


def _validate_command(data: bytes, segment: str, last_seq: Optional[int], now_ns: int, hold_after_s: float):
    try:
        if len(data) > MAX_CMD_BYTES:
            return None, "too_large"
        doc = json.loads(data.decode("utf-8"))
    except (ValueError, UnicodeDecodeError, RecursionError):
        return None, "parse"
    if not isinstance(doc, dict):
        return None, "parse"
    if doc.get("schema") != CMD_SCHEMA:
        return None, "schema"
    if doc.get("segment") != segment:
        return None, "segment"
    seq = doc.get("seq")
    if not isinstance(seq, int) or isinstance(seq, bool) or seq < 0:
        return None, "bad_field"
    for k in ("c_mm", "h_mm"):
        v = doc.get(k)
        if not isinstance(v, (int, float)) or isinstance(v, bool):
            return None, "bad_field"
        if isinstance(v, float) and not math.isfinite(v):
            return None, "non_finite"
        if not _num_ok(v):                     # an int too large for a float
            return None, "bad_field"
    tm, tw = doc.get("t_meas_unix_ns"), doc.get("t_write_unix_ns")
    if not all(isinstance(x, int) and not isinstance(x, bool) and -NS_ABS_MAX < x < NS_ABS_MAX for x in (tm, tw)):
        return None, "bad_field"
    sig = {}
    for k in ("sigma_c_mm", "sigma_h_mm"):
        v = doc.get(k)
        if v is not None:
            if not _num_ok(v) or v < 0:
                return None, "bad_field"
            sig[k] = float(v)
    if last_seq is not None and seq <= last_seq:
        return None, "stale_seq"
    if tm > tw:
        return None, "time_order"
    age = (now_ns - tw) / 1e9
    if age > hold_after_s:
        return None, "stale_write"
    if age < -FUTURE_TOL_S:
        return None, "future_write"
    return {"seq": seq, "c_mm": float(doc["c_mm"]), "h_mm": float(doc["h_mm"]), "t_meas_unix_ns": tm,
            "t_write_unix_ns": tw, "write_age_s": max(age, 0.0)} | sig, None


# ---- the scalar state machine -----------------------------------------------------------------------------------
class Corrector:
    """c, h toward the clamped target at <= rate (mm/s of played time). Target: the latest accepted command while it
    is fresh (age <= hold_after_s); the value it has (hold) up to decay_after_s; 0 after that, before any command and
    outside the window. zero(reason) = 0 at once (only where the offset no longer enters the command)."""

    def __init__(self, cfg: dict, c_box: tuple, h_box: tuple) -> None:
        self.rate = cfg["rate_mm_s"]
        self.hold_after, self.decay_after = cfg["hold_after_s"], cfg["decay_after_s"]
        self.c_box, self.h_box = c_box, h_box
        self.c = self.h = 0.0
        self.c_t = self.h_t = 0.0
        self.cmd: Optional[dict] = None
        self.t_accept = 0.0
        self.t_last: Optional[float] = None
        self.state = "no_command"
        self.n_clamped = 0
        self.n_rate_limited = 0

    def accept(self, cmd: dict, now: float) -> bool:
        """Store a validated command (now = the loop clock). Returns True if its target had to be clamped."""
        self.cmd, self.t_accept = cmd, now
        clamped = not (self.c_box[0] <= cmd["c_mm"] <= self.c_box[1] and self.h_box[0] <= cmd["h_mm"] <= self.h_box[1])
        self.n_clamped += clamped
        return clamped

    def age(self, now: float) -> Optional[float]:
        return None if self.cmd is None else self.cmd["write_age_s"] + max(0.0, now - self.t_accept)

    def step(self, now: float, in_window: bool) -> tuple[float, float, float, float]:
        """-> (c, h, dc/dt, dh/dt). Call once per command cycle."""
        dt = 0.0 if self.t_last is None else min(max(now - self.t_last, 0.0), DT_MAX_S)
        self.t_last = now
        age = self.age(now)
        if not in_window:
            ct, ht, self.state = 0.0, 0.0, "outside_window"
        elif age is None:
            ct, ht, self.state = 0.0, 0.0, "no_command"
        elif age <= self.hold_after:
            ct = min(max(self.cmd["c_mm"], self.c_box[0]), self.c_box[1])
            ht = min(max(self.cmd["h_mm"], self.h_box[0]), self.h_box[1])
            self.state = "fresh"
        elif age <= self.decay_after:
            ct, ht, self.state = self.c, self.h, "hold"
        else:
            ct, ht, self.state = 0.0, 0.0, "decay"
        self.c_t, self.h_t = ct, ht
        lim = self.rate * dt
        c0, h0 = self.c, self.h
        limited = False
        for attr, target in (("c", ct), ("h", ht)):
            x = getattr(self, attr)
            if abs(target - x) <= lim:
                x = target
            else:
                x += math.copysign(lim, target - x)
                limited = True
            setattr(self, attr, x)
        self.n_rate_limited += limited
        # the box can only have been left by a target outside it, which the clamp prevents; kept as a last guard
        self.c = min(max(self.c, self.c_box[0]), self.c_box[1])
        self.h = min(max(self.h, self.h_box[0]), self.h_box[1])
        if dt > 0.0:
            return self.c, self.h, (self.c - c0) / dt, (self.h - h0) / dt
        return self.c, self.h, 0.0, 0.0

    def zero(self, reason: str) -> None:
        self.c = self.h = self.c_t = self.h_t = 0.0
        self.cmd = None
        self.state = f"zeroed:{reason}"


# ---- the control loop's instance --------------------------------------------------------------------------------
TC_CSV_HEAD = (["t_s", "mode", "seg", "segment", "t_traj_s", "in_window", "state", "c_target_mm", "h_target_mm",
                "c_mm", "h_mm", "seq", "age_s"] + [f"{n}_{k}" for n in JOINTS for k in ("plan", "off")])
AUX_HEAD = ["tc_state", "tc_c_mm", "tc_h_mm", "tc_c_target_mm", "tc_h_target_mm", "tc_seq", "tc_age_s"]


class LoopCorrection:
    """The ONLY correction state of a run: control() creates it, nothing else reads or advances it. Per command cycle
    command(path, t_in_path, mode, ...) returns the command to send (the very same dicts when nothing is applied).
    Never raises into the loop for file or logging trouble; a bad state (non-finite, over the offset bound) zeroes
    the correction and keeps the nominal command."""

    def __init__(self, cfg: dict, chain_dir: Path, clock, log, wall_ns, perf) -> None:
        self.cfg, self.clock, self.log, self.wall_ns, self.perf = cfg, clock, log, wall_ns, perf
        self.file = CommandFile(Path(chain_dir) / CMD_FILE)
        self.bp: Optional[BasisPath] = None
        self.corr: Optional[Corrector] = None
        self.next_poll = -math.inf
        self.seg_stats: Optional[dict] = None
        self.segments: list = []
        self.zero_events: list = []
        self.poll = {"n": 0, "reads": 0, "max_ms": 0.0, "sum_ms": 0.0}
        self.last = self._idle("off")
        self.csv_w = None

    def _idle(self, state: str) -> dict:
        return {"active": False, "segment": None, "t_traj_s": None, "in_window": False, "state": state, "c_mm": 0.0,
                "h_mm": 0.0, "c_target_mm": 0.0, "h_target_mm": 0.0, "seq": None, "age_s": None,
                "off": {n: 0.0 for n in JOINTS}, "plan": None}

    # -- segments --
    def _start(self, bp: BasisPath) -> None:
        self.bp = bp
        self.corr = Corrector(self.cfg, bp.basis.c, bp.basis.h)
        self.file.reset()                      # look at the file once at the start of every basis segment
        self.next_poll = -math.inf
        self.seg_stats = {"segment": bp.name, "accepted": 0, "refused": {}, "clamped": 0, "first_seq": None,
                          "last_seq": None, "max_abs_c_mm": 0.0, "max_h_mm": 0.0, "max_abs_off_mrad": {n: 0.0 for n in JOINTS},
                          "cycles": 0, "cycles_applied": 0, "rate_limited_cycles": 0, "states": {}}
        self.log(f"trace correction: {bp.name} carries a basis (window {bp.basis.window_s[0]:.2f}-"
                 f"{bp.basis.window_s[1]:.2f} s of trajectory time, c {list(bp.basis.c)} mm, h {list(bp.basis.h)} mm); "
                 f"reading {self.file.path.name}")

    def _end(self, why: str) -> None:
        if self.bp is None:
            return
        st = self.seg_stats
        st["rate_limited_cycles"] = self.corr.n_rate_limited
        st["clamped"] = self.corr.n_clamped
        st["ended"] = why
        self.segments.append(st)
        self.log(f"trace correction: {self.bp.name} ended ({why}): {st['accepted']} commands applied"
                 + (f", refused {st['refused']}" if st["refused"] else "") + f", {st['clamped']} clamped, max |c| "
                 f"{st['max_abs_c_mm']:.2f} mm, max h {st['max_h_mm']:.2f} mm")
        self.bp = self.corr = self.seg_stats = None

    def zero(self, reason: str) -> None:
        """stop / park / guard hold / abort: 0 at once (park and guard hold build their commands from the measured
        pose, so the offset leaves the command with no step)."""
        if self.corr is not None:
            self.corr.zero(reason)
        self._end(f"zeroed: {reason}")
        self.zero_events.append(reason)
        self.last = self._idle(f"zeroed:{reason}")
        self._row(None, "-", -1, None)

    # -- per cycle --
    def _read(self, now: float) -> None:
        if now < self.next_poll:
            return
        self.next_poll = now + 1.0 / self.cfg["poll_hz"]
        t0 = self.perf()
        try:
            got = self.file.poll()
        except Exception:  # noqa: BLE001  (audit 2026-11-18 F4: never into the loop; counted as a refusal)
            got = (b"", "read_error")
        if got is not None:
            data, why = got
            self.poll["reads"] += 1
            cmd = None
            if why is None:
                try:
                    cmd, why = validate_command(data, self.bp.name, self.seg_stats["last_seq"], self.wall_ns(),
                                                self.cfg["hold_after_s"])
                except Exception:  # noqa: BLE001  (validate_command never raises; kept as a last guard)
                    cmd, why = None, "internal"
            st = self.seg_stats
            if cmd is None:
                n = st["refused"].get(why, 0)
                st["refused"][why] = n + 1
                if n == 0:
                    self.log(f"trace correction: command refused ({why}); first of its kind in {self.bp.name}")
            else:
                clamped = self.corr.accept(cmd, now)
                st["accepted"] += 1
                st["last_seq"] = cmd["seq"]
                if st["first_seq"] is None:
                    st["first_seq"] = cmd["seq"]
                    self.log(f"trace correction: first command accepted (seq {cmd['seq']}, c {cmd['c_mm']:+.2f} mm, h "
                             f"{cmd['h_mm']:+.2f} mm{', clamped' if clamped else ''})")
        dt = (self.perf() - t0) * 1000.0
        self.poll["n"] += 1
        self.poll["sum_ms"] += dt
        self.poll["max_ms"] = max(self.poll["max_ms"], dt)

    def command(self, path, t_in_path: Optional[float], mode: str, seg: int, t: float, q_ref: dict, v_ref: dict):
        bp = getattr(path, "tc_basis", None) if mode == "path" else None
        if bp is None:
            if self.bp is not None:
                self._end("segment over" if mode != "path" else "path without a basis")
                self.last = self._idle("off")
            return q_ref, v_ref
        if bp is not self.bp:
            self._end("next segment")
            self._start(bp)
        now = self.clock()
        self._read(now)
        piece = trajectory_piece(path)
        tau = None if piece is None or t_in_path is None else t_in_path - piece[0]
        if tau is not None and 0.0 <= tau < piece[1]:
            bc, bh, dbc, dbh = bp.at(tau)
            in_window = bp.in_window(tau)
        else:
            z = bp.zero
            bc = bh = dbc = dbh = z
            in_window = False
        c, h, cd, hd = self.corr.step(now, in_window)
        q, v = q_ref, v_ref                   # the very same dicts unless something non-zero is added
        off = {n: 0.0 for n in JOINTS}
        if c != 0.0 or h != 0.0 or cd != 0.0 or hd != 0.0:
            vel, bad = {}, None
            for n in JOINTS:
                o = c * bc[n] + h * bh[n]
                vo = c * dbc[n] + h * dbh[n] + cd * bc[n] + hd * bh[n]
                if not (math.isfinite(o) and math.isfinite(vo)) or abs(o) > bp.basis.offset_max_rad + 1e-12:
                    bad = f"{n} offset {o!r} rad"
                    break
                off[n], vel[n] = o, vo
            if bad is not None:               # cannot happen after the pre-flight; never send it
                self.log(f"trace correction: {bad} outside the pre-flighted bound: zeroed, nominal command")
                self.corr.zero("internal")
                off = {n: 0.0 for n in JOINTS}
            elif any(off[n] != 0.0 or vel[n] != 0.0 for n in JOINTS):
                q, v = dict(q_ref), dict(v_ref)
                for n in JOINTS:
                    q[n] = q_ref[n] + off[n]
                    v[n] = v_ref.get(n, 0.0) + vel[n]
        st = self.seg_stats
        st["cycles"] += 1
        st["cycles_applied"] += q is not q_ref
        st["states"][self.corr.state] = st["states"].get(self.corr.state, 0) + 1
        st["max_abs_c_mm"] = max(st["max_abs_c_mm"], abs(self.corr.c))
        st["max_h_mm"] = max(st["max_h_mm"], self.corr.h)
        for n in JOINTS:
            m = abs(off[n]) * 1000.0
            if m > st["max_abs_off_mrad"][n]:
                st["max_abs_off_mrad"][n] = m
        age = self.corr.age(now)
        self.last = {"active": True, "segment": bp.name, "t_traj_s": None if tau is None else tau / bp.slow,
                     "in_window": in_window, "state": self.corr.state, "c_mm": self.corr.c, "h_mm": self.corr.h,
                     "c_target_mm": self.corr.c_t, "h_target_mm": self.corr.h_t,
                     "seq": None if self.corr.cmd is None else self.corr.cmd["seq"], "age_s": age, "off": off,
                     "plan": {n: q_ref[n] for n in JOINTS}}
        self._row(t, mode, seg, bp.name)
        return q, v

    # -- outputs --
    def _row(self, t, mode, seg, name) -> None:
        if self.csv_w is None:
            return
        try:
            L = self.last
            row = ["" if t is None else f"{t:.4f}", mode, seg, name or "",
                   "" if L["t_traj_s"] is None else f"{L['t_traj_s']:.4f}", int(L["in_window"]), L["state"],
                   f"{L['c_target_mm']:+.4f}", f"{L['h_target_mm']:+.4f}", f"{L['c_mm']:+.4f}", f"{L['h_mm']:+.4f}",
                   "" if L["seq"] is None else L["seq"], "" if L["age_s"] is None else f"{L['age_s']:.3f}"]
            for n in JOINTS:
                row += ["" if L["plan"] is None else f"{L['plan'][n]:+.6f}", f"{L['off'][n]:+.7f}"]
            self.csv_w.writerow(row)
        except Exception as e:  # noqa: BLE001
            self.csv_w = None
            try:
                self.log(f"WARNING: trace correction side file: {type(e).__name__}: {e}; no longer writing it")
            except Exception:  # noqa: BLE001
                pass

    def aux_cols(self) -> list:
        L = self.last
        return [L["state"], f"{L['c_mm']:+.4f}", f"{L['h_mm']:+.4f}", f"{L['c_target_mm']:+.4f}",
                f"{L['h_target_mm']:+.4f}", "" if L["seq"] is None else L["seq"],
                "" if L["age_s"] is None else f"{L['age_s']:.3f}"]

    def state_doc(self, j1_offset: float) -> dict:
        L = self.last
        return {"active": L["active"], "segment": L["segment"],
                "t_traj_s": None if L["t_traj_s"] is None else round(L["t_traj_s"], 4),
                "in_window": L["in_window"], "state": L["state"], "c_mm": round(L["c_mm"], 4),
                "h_mm": round(L["h_mm"], 4), "c_target_mm": round(L["c_target_mm"], 4),
                "h_target_mm": round(L["h_target_mm"], 4), "seq": L["seq"],
                "age_s": None if L["age_s"] is None else round(L["age_s"], 3),
                "offset_rad": [round(L["off"][n], 7) for n in JOINTS],
                "ref_plan_rad": None if L["plan"] is None else
                [round(L["plan"][n] - (j1_offset if n == "j1" else 0.0), 6) for n in JOINTS]}

    def summary(self) -> dict:
        if self.bp is not None:
            self._end("run over")
        p = dict(self.poll)
        p["mean_ms"] = p.pop("sum_ms") / p["n"] if p["n"] else 0.0
        return {"segments": self.segments, "zero_events": self.zero_events, "poll": p}
