#!/usr/bin/env python3
"""tools/trace_tracker_eval.py — the trace tracker (crackvision.trace_tracker) on the recorded trace frames, in
SHADOW MODE: offline, read-only on data/crack_trace, nothing is sent to the arm.

Per case (data/crack_trace/<case>_smooth/trace_frames):
  truth        the plate registered in each frame (crackvision.specimen_eval.register_plate, the acceptance rules of
               tools/trace_accuracy.py incl. the three-hole flag), the fixed fingertip point in the plate frame, then
               the SIGNED cross-track offset and height against the specimen's true main centreline
  measurement  the crack model on the frame (the case's own project.specimen.yaml: crack_filter gate, refine
               scales), its accepted mask -> centreline -> band-plane lift (crack_path3d.lift_band), then
               trace_tracker.measure_crack_only. --truth-mask: the specimen's mask drawn through the registration
               instead (tests the geometry only, labelled as such)
  encoder part FK(measured) - FK(reference) of the tip (the pipeline's ArmIK + end-effector file)
  filter       trace_tracker.run_filter over the frames ON THE TRACE (defined below), a process-noise sweep
  shadow       trace_tracker.shadow_replay for L = 1, 2; bias / bias with the joint part removed / total; with and
               without a corridor

"On the trace": the REFERENCE tool point (FK of the reference joints at the frame) lies within ON_TRACE_TOL_M of the
planned hover path (smooth_run.json trace.segments[0], surface points + hover x normal) and not at one of its ends.
This uses the trajectory only, never the measured height, so the transit from the scan pose (spec06 frames
0000-0003, which tools/trace_accuracy.py's height band counts as "at hover"), the approach and the retract are out.

    ./env.sh python tools/trace_tracker_eval.py                      # spec06 + spec07 + synthetic, model on the GPU
    ./env.sh python tools/trace_tracker_eval.py --truth-mask         # no model: the registered specimen mask
    ./env.sh python tools/trace_tracker_eval.py --cases spec07 --no-synthetic --cache /tmp/x
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import sys
import time
from pathlib import Path

import numpy as np
from PIL import Image

from crackvision import crack_trace as ct
from crackvision import geometry, kinematics
from crackvision import specimen as sp
from crackvision import specimen_eval as se
from crackvision import trace_tracker as tt
from crackvision import trace_tracker_live as ttl
from crackvision.arm_ik import ArmIK
from crackvision.config import load_config
from crackvision.recording import _read_depth_png

REPO = Path(__file__).resolve().parents[1]
OUT_DEFAULT = REPO / "evidence" / "perception" / "trace-tracker-2026-11-17"
ON_TRACE_TOL_M = 0.002
_ms = importlib.util.spec_from_file_location("trace_accuracy", REPO / "tools" / "trace_accuracy.py")
ta = importlib.util.module_from_spec(_ms)
_ms.loader.exec_module(ta)

# the reference palette's categorical order (dataviz skill), light surface
C_TRUTH, C_MEAS, C_EST, C_JOINT = "#0b0b0b", "#2a78d6", "#eb6834", "#1baf7a"
SURF, INK2 = "#fcfcfb", "#52514e"
Q_SWEEP = (0.003, 0.01, 0.03, 0.1, 0.3, 1.0, 3.0)
CORRIDOR_MM, MAX_STEP_MM = 5.0, 2.0


def r2(x, k=2):
    return None if x is None or not np.isfinite(x) else round(float(x), k)


# ---- per-frame pieces --------------------------------------------------------------------------------------------

def intrinsics_of(sess: dict) -> geometry.Intrinsics:
    ci = sess["color_intrinsics"]
    return geometry.Intrinsics.from_stream_dict({"width": ci["width"], "height": ci["height"], "intrinsics": ci})


def register(rgb, depth, scale, intr, spec) -> tuple[se.Registration | None, str, bool]:
    """trace_accuracy.measure's acceptance: clean registrations, or a 3-hole pose (flagged)."""
    try:
        reg = se.register_plate(rgb, depth, scale, intr, spec)
    except se.RegistrationError as exc:
        return None, str(exc)[:160], False
    three = bool(getattr(reg, "hidden_fiducials", [])) and reg.warnings == [getattr(se, "THREE_HOLE_NOTE", None)]
    if reg.warnings and not three:
        return None, "registered with warnings: " + "; ".join(reg.warnings)[:160], False
    return reg, "", three


def main_centreline3(spec) -> np.ndarray:
    xy, _w, _d = spec.centerline("main").dense(0.5)
    return np.column_stack([xy, np.zeros(len(xy))])


# The lift, the model + gate and the ROI are crackvision.trace_tracker_live's (one implementation for this tool, the
# live tracker and its replay harness, tools/trace_tracker_replay.py).
lift_pieces = ttl.lift_pieces
roi_around_foot = ttl.roi_around_foot
ROI_RADIUS_MM = ttl.ROI_RADIUS_MM


class ModelMasks(ttl.CrackMasks):
    """trace_tracker_live.CrackMasks with both probability maps computed (and cached) for every frame, as before."""

    def __init__(self, cfg, cache: Path | None):
        super().__init__(cfg, cache, eager_refine=True)


def truth_mask(spec, intr, reg) -> np.ndarray:
    X, Y = se.plate_xy_of_image(intr, reg.R, reg.t)
    r_, c_, ins = spec.xy_to_pixel(np.nan_to_num(X, nan=-1e6), np.nan_to_num(Y, nan=-1e6))
    return ins & np.isfinite(X) & spec.mask[r_, c_]


# ---- one real case -----------------------------------------------------------------------------------------------

def run_case(case: str, spec, ik: ArmIK, T_opt: np.ndarray, tip_cam: np.ndarray, use_model: bool,
             cache: Path | None, log=print, roi_fallback: bool = True) -> dict:
    out = REPO / "data" / "crack_trace" / f"{case}_smooth"
    fdir = out / "trace_frames"
    sess = json.loads((fdir / "session.json").read_text())
    rec = json.loads((out / "smooth_run.json").read_text())
    cfg = load_config(path=out / "project.specimen.yaml", root=REPO)
    intr, ci, scale = intrinsics_of(sess), sess["color_intrinsics"], float(sess["depth_scale_m_per_unit"])
    plan = tt.PlannedTrace.from_smooth_run(rec)
    hover_mm = plan.hover_m * 1000.0
    main3 = main_centreline3(spec)
    masks = ModelMasks(cfg, (cache / case) if cache else None) if use_model else None
    rows, plane = [], None              # plane: the last good measurement's (point mm, normal), camera frame
    for side in sorted(fdir.glob("[0-9]*.json")):
        stem = side.stem
        f = json.loads(side.read_text())
        st = f["state"]
        qm, qr = np.asarray(st["positions_rad"][:6], float), np.asarray(st["ref_rad"][:6], float)
        p_ref = tt.tip_in_base(ik, T_opt, qr, tip_cam)
        loc = plan.locate(p_ref)
        on_trace = bool(loc["distance_m"] <= ON_TRACE_TOL_M and not loc["at_end"])
        cj, hj, d = tt.encoder_part(ik, T_opt, qm, qr, tip_cam, loc["left"], loc["normal"])
        R_bo = ik.fk_frame(qm, T_opt)[:3, :3]
        travel_cam = R_bo.T @ loc["tangent"]
        row = {"frame": stem, "mode": st.get("mode"), "wall_s": st["wall_time_ns"] / 1e9, "skew_ms": f.get("state_skew_ms"),
               "on_trace": on_trace, "plan_dist_mm": r2(loc["distance_m"] * 1000), "plan_arc_mm": r2(loc["arc_m"] * 1000),
               "c_joint": r2(cj, 3), "h_joint": r2(hj, 3), "joint_3d_mm": r2(float(np.linalg.norm(d)), 3)}
        rgb = np.asarray(Image.open(fdir / f"{stem}_color.png").convert("RGB"))
        depth = _read_depth_png(fdir / f"{stem}_depth.png")
        reg, why, three = register(rgb, depth, scale, intr, spec)
        if reg is not None:
            p_mm = ta.tip_on_plate(reg.R, reg.t, tip_cam)
            travel_plate = reg.R.T @ travel_cam
            g = tt.tool_to_crack(p_mm, [0, 0, 0], [0, 0, 1], main3, travel_plate, tangent_window=4.0)
            uns = ta.against_centreline(p_mm, spec)
            row |= {"registered": True, "three_holes": three, "c_true": r2(g.cross_track, 3), "h_true": r2(g.height, 3),
                    "arc_true_mm": r2(g.arc, 1), "gap_true_mm": r2(g.along_gap, 2),
                    "unsigned_trace_accuracy_mm": uns["cross_track_mm"]}
        else:
            row |= {"registered": False, "why_unregistered": why}
        # crack-only measurement
        if use_model:
            mask, cand, info = masks.mask(stem, rgb, depth, scale, ci)
            row["filter"] = info
        elif reg is not None:
            mask, cand = truth_mask(spec, intr, reg), np.zeros(depth.shape, bool)
        else:
            mask = cand = None
        if mask is not None:
            pieces = lift_pieces(mask, cand, depth, scale, intr, cfg)
            m = tt.measure_crack_only(tip_cam, pieces, intr.fx, travel_cam)
            stage = "full_frame"
            if not m.ok and use_model and roi_fallback and plane is not None:
                roi = roi_around_foot(tip_cam, plane, intr, depth.shape)
                if roi is not None:
                    full_why = m.why
                    mask, cand, info2 = masks.mask(stem, rgb, depth, scale, ci, roi=roi)
                    m = tt.measure_crack_only(tip_cam, lift_pieces(mask, cand, depth, scale, intr, cfg), intr.fx,
                                              travel_cam)
                    stage = "roi_fallback"
                    row["filter_roi"] = info2 | {"full_frame_why": full_why}
            if m.ok:
                plane = (m.nearest_cam_mm, m.normal_cam)
            row["meas"] = m.summary() | {"stage": stage}
            row |= {"c_meas": r2(m.cross_track_mm, 3) if m.ok else None,
                    "h_meas": r2(m.height_mm, 3) if m.ok else None,
                    "var_c": r2(m.var_ct, 4) if m.ok else None, "var_h": r2(m.var_h, 4) if m.ok else None}
        else:
            row["meas"] = {"ok": False, "why": "no mask (truth-mask mode, frame not registered)"}
        rows.append(row)
        log(f"  {case} {stem}: on_trace={on_trace!s:5} reg={row.get('registered')} {row['meas'].get('stage', '')} "
            f"c_true={row.get('c_true')} c_meas={row.get('c_meas')} h_true={row.get('h_true')} h_meas={row.get('h_meas')} "
            f"cj={row['c_joint']} hj={row['h_joint']} {'' if row['meas'].get('ok') else row['meas'].get('why')}")
    return {"case": case, "hover_target_mm": round(hover_mm, 2), "rows": rows,
            "model_seconds_per_frame": (r2(float(np.mean(masks.seconds)), 2) if masks and masks.seconds else None)}


def check_case(case: str, root: Path | None = None) -> str | None:
    """None if data/crack_trace/<case>_smooth has everything run_case reads, else a one-line reason."""
    d = (root or REPO / "data" / "crack_trace") / f"{case}_smooth"
    if not d.is_dir():
        return f"case {case!r}: no folder {d}"
    fdir = d / "trace_frames"
    if not (fdir / "session.json").is_file():
        return f"case {case!r}: no trace_frames/session.json in {d} (no recorded trace frames)"
    if not any(fdir.glob("[0-9]*.json")):
        return f"case {case!r}: trace_frames/ has no per-frame [0-9]*.json files"
    for need in ("smooth_run.json", "project.specimen.yaml"):
        if not (d / need).is_file():
            return f"case {case!r}: missing {need} in {d}"
    return None


# ---- analysis ----------------------------------------------------------------------------------------------------

def arrays(res: dict) -> dict:
    """On-trace frames as (K, 2) arrays: [cross-track, height - hover target], NaN where missing."""
    rows = [r for r in res["rows"] if r["on_trace"]]
    hv = res["hover_target_mm"]
    g = lambda r, k: np.nan if r.get(k) is None else float(r[k])          # noqa: E731
    true = np.array([[g(r, "c_true"), g(r, "h_true") - hv] for r in rows])
    meas = np.array([[g(r, "c_meas"), g(r, "h_meas") - hv] for r in rows])
    var = np.array([[g(r, "var_c"), g(r, "var_h")] for r in rows])
    joint = np.array([[g(r, "c_joint"), g(r, "h_joint")] for r in rows])
    arc = np.array([g(r, "plan_arc_mm") for r in rows])
    wall = np.array([r["wall_s"] for r in rows])
    ds = np.concatenate([[0.0], np.abs(np.diff(arc))])
    dt = np.concatenate([[0.0], np.diff(wall)])
    return {"frames": [r["frame"] for r in rows], "true": true, "meas": meas, "var": var, "joint": joint, "arc": arc,
            "ds": ds, "dt": dt, "three": np.array([bool(r.get("three_holes")) for r in rows]),
            "stage": [r["meas"].get("stage") if r["meas"].get("ok") else None for r in rows],
            "sys": np.array([[g(r["meas"], "sigma_ct_systematic_mm"), g(r["meas"], "sigma_h_systematic_mm")]
                             for r in rows])}


def measurement_accuracy(A: dict) -> dict:
    out = {"on_trace_frames": len(A["frames"]), "with_truth": int(np.isfinite(A["true"][:, 0]).sum()),
           "measured": int(np.isfinite(A["meas"][:, 0]).sum()),
           "measured_by_stage": {st: int(sum(1 for x in A["stage"] if x == st)) for st in ("full_frame", "roi_fallback")},
           "median_sigma_systematic_mm": {"cross_track": r2(np.nanmedian(A["sys"][:, 0])),
                                          "height": r2(np.nanmedian(A["sys"][:, 1]))}}
    for a, name in enumerate(tt.AXES):
        e = A["meas"][:, a] - A["true"][:, a]
        ok = np.isfinite(e)
        z = e[ok] / np.sqrt(A["var"][ok, a])
        out[name] = {"both": int(ok.sum()), "bias": r2(np.mean(e[ok])) if ok.any() else None,
                     "rms": r2(np.sqrt(np.mean(e[ok] ** 2))) if ok.any() else None,
                     "sd": r2(np.std(e[ok])) if ok.any() else None,
                     "max_abs": r2(np.max(np.abs(e[ok]))) if ok.any() else None,
                     "median_sigma_claimed": r2(np.median(np.sqrt(A["var"][ok, a]))) if ok.any() else None,
                     "rms_normalised_error": r2(np.sqrt(np.mean(z ** 2))) if ok.any() else None}
    return out


def decomposition(A: dict) -> dict:
    out = {}
    for a, name in enumerate(tt.AXES):
        y, j = A["true"][:, a], A["joint"][:, a]
        ok = np.isfinite(y) & np.isfinite(j)
        y, j = y[ok], j[ok]
        b = y - j
        vy = float(np.var(y))
        out[name] = {"frames": int(ok.sum()),
                     "true": {"mean": r2(y.mean()), "sd": r2(y.std()), "rms": r2(np.sqrt(np.mean(y ** 2)))},
                     "joint_part": {"mean": r2(j.mean()), "sd": r2(j.std()), "rms": r2(np.sqrt(np.mean(j ** 2)))},
                     "rest_bias": {"mean": r2(b.mean()), "sd": r2(b.std()), "rms": r2(np.sqrt(np.mean(b ** 2)))},
                     "corr_true_joint": r2(np.corrcoef(y, j)[0, 1]) if len(y) > 2 and j.std() > 0 else None,
                     "variance_explained_by_joint": r2(1.0 - float(np.var(b)) / vy) if vy > 0 else None,
                     "mean_square_explained_by_joint": r2(1.0 - float(np.mean(b ** 2)) / float(np.mean(y ** 2)))}
    return out


def process_noise_from_truth(A: dict, max_lag: int = 6) -> dict:
    """Structure function of the true bias b = true - joint part: D(lag) = mean (b_k+lag - b_k)^2 against the mean
    arc travelled; a line D = 2 sigma_n^2 + q ds gives the random-walk rate q (mm^2/mm) and the noise floor. Fitted
    over all lags and over lags 1-3 (what a filter at 2.5 frames/s actually sees between frames)."""
    out = {}
    for a, name in enumerate(tt.AXES):
        b = A["true"][:, a] - A["joint"][:, a]
        pts = []
        for lag in range(1, max_lag + 1):
            dd, ss = [], []
            for k in range(len(b) - lag):
                if np.isfinite(b[k]) and np.isfinite(b[k + lag]):
                    dd.append((b[k + lag] - b[k]) ** 2)
                    ss.append(float(np.sum(A["ds"][k + 1:k + lag + 1])))
            if dd:
                pts.append((lag, float(np.mean(ss)), float(np.mean(dd)), len(dd)))
        fits = {}
        for tag, n in (("all_lags", max_lag), ("lags_1_3", 3)):
            sel = [p for p in pts if p[0] <= n]
            if len(sel) >= 2:
                S, D = np.array([p[1] for p in sel]), np.array([p[2] for p in sel])
                q, c0 = np.polyfit(S, D, 1)
                fits[tag] = {"q_per_mm": r2(q, 4), "noise_floor_sigma_mm": r2(math.sqrt(max(c0, 0) / 2), 2)}
        out[name] = {"lags": [{"lag": p[0], "mean_ds_mm": r2(p[1]), "D_mm2": r2(p[2], 3), "pairs": p[3]} for p in pts],
                     "fit": fits}
    return out


def filter_eval(A: dict, params: tt.KFParams) -> dict:
    F = tt.run_filter(A["meas"], A["var"], A["joint"], A["ds"], A["dt"], params)
    out = {"nis": tt.nis_stats(F["nis"], F["status"])}
    for a, name in enumerate(tt.AXES):
        btrue = A["true"][:, a] - A["joint"][:, a]
        ok = np.isfinite(btrue)
        e_post = F["b_post"][ok, a] - btrue[ok]
        e_prior = F["b_prior"][ok, a] - btrue[ok]
        skip = np.arange(len(btrue))[ok] >= 3                     # after the first three frames
        z = e_post / np.sqrt(F["P_post"][ok, a])
        out[name] = {"rms_post": r2(np.sqrt(np.mean(e_post ** 2))), "rms_post_after3": r2(np.sqrt(np.mean(e_post[skip] ** 2))),
                     "rms_prior_after3": r2(np.sqrt(np.mean(e_prior[skip] ** 2))),
                     "bias_post_after3": r2(np.mean(e_post[skip])), "median_sigma_post": r2(np.median(np.sqrt(F["P_post"][ok, a]))),
                     "rms_normalised_post": r2(np.sqrt(np.mean(z ** 2)))}
    return out, F


ONE_SHOT_AFTER = 3          # the "one-shot" variant freezes the bias estimate after this many on-trace frames
STEADY_FROM = 2             # "steady" statistics leave out the first frames (no estimate exists yet at L = 1, 2)


def replay_variants(y: np.ndarray, j: np.ndarray, b: np.ndarray) -> dict:
    """{variant: (error, correction)} for one axis: open loop, the shadow replays of trace_tracker.shadow_replay
    (L = 1, 2; bias / bias_joint_removed / total; free or corridor-limited) and a one-shot correction (the bias
    estimate frozen after ONE_SHOT_AFTER frames, i.e. a recalibration at the start of the trace, no loop)."""
    z = np.zeros_like(y)
    out = {"open_loop": (y, z), "open_loop_joint_removed": (y - j, z)}
    hold = b.copy()
    if len(hold) > ONE_SHOT_AFTER:
        hold[ONE_SHOT_AFTER:] = b[ONE_SHOT_AFTER - 1]
    out["one_shot_bias"] = tt.shadow_replay(y, j, hold, 1, "bias")
    out["one_shot_bias_joint_removed"] = tt.shadow_replay(y, j, hold, 1, "bias_joint_removed")
    for L in (1, 2):
        for mode in tt.REPLAY_MODES:
            for lim, kw in (("free", {}), ("corridor", {"corridor": CORRIDOR_MM, "max_step": MAX_STEP_MM})):
                out[f"L{L}_{mode}_{lim}"] = tt.shadow_replay(y, j, b, L, mode, **kw)
    return out


def replay_stats(e: np.ndarray, u: np.ndarray) -> dict:
    steady = e[STEADY_FROM:]
    steady = steady[np.isfinite(steady)]
    return tt.abs_stats(e) | {"max_abs_steady": r2(float(np.max(np.abs(steady)))) if len(steady) else None,
                              "max_abs_correction": r2(float(np.max(np.abs(u))))}


def shadow(A: dict, F: dict) -> dict:
    out = {"corridor_mm": CORRIDOR_MM, "max_step_mm": MAX_STEP_MM, "one_shot_after_frames": ONE_SHOT_AFTER,
           "steady_from_frame": STEADY_FROM}
    for a, name in enumerate(tt.AXES):
        V = replay_variants(A["true"][:, a], A["joint"][:, a], F["b_post"][:, a])
        out[name] = {k: replay_stats(e, u) for k, (e, u) in V.items()}
    return out


# ---- figures -----------------------------------------------------------------------------------------------------

def _style(ax):
    ax.set_facecolor(SURF)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color("#b9b8b2")
    ax.tick_params(colors=INK2, labelsize=8)
    ax.grid(True, color="#e6e5e0", lw=0.6)
    ax.axhline(0, color="#b9b8b2", lw=0.8)


def fig_timeseries(case: str, A: dict, F: dict, path: Path, label: str) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(2, 1, figsize=(9, 6.4), sharex=True, facecolor=SURF)
    x = A["arc"]
    for a, (ax, name) in enumerate(zip(axs, ("cross-track offset (mm, + = left of crack)",
                                              "height - planned hover (mm)"))):
        _style(ax)
        ax.plot(x, A["true"][:, a], "-o", color=C_TRUTH, lw=2, ms=4, label="truth (plate registration)")
        ok = np.isfinite(A["meas"][:, a])
        ax.errorbar(x[ok], A["meas"][ok, a], yerr=np.sqrt(A["var"][ok, a]), fmt="s", ms=4, color=C_MEAS,
                    elinewidth=1, capsize=2, label=f"crack-only measurement ±1σ ({label})")
        st = np.array([s[a] for s in F["status"]])
        g = st == "gated"
        if g.any():
            ax.plot(x[g], A["meas"][g, a], "x", color="#d03b3b", ms=9, mew=2, label="gated (rejected)")
        est, sd = F["total_post"][:, a], np.sqrt(F["P_post"][:, a])
        ax.plot(x, est, "-", color=C_EST, lw=2, label="filter estimate (encoder part + bias) ±1σ")
        ax.fill_between(x, est - sd, est + sd, color=C_EST, alpha=0.18, lw=0)
        ax.plot(x, A["joint"][:, a], "--", color=C_JOINT, lw=1.5, label="encoder part FK(meas) - FK(ref)")
        ax.set_ylabel(name, fontsize=9, color=INK2)
    axs[1].set_xlabel("position along the planned trace (mm)", fontsize=9, color=INK2)
    axs[0].legend(fontsize=7.5, loc="best", frameon=False, ncol=2)
    fig.suptitle(f"{case}: trace tracker in shadow mode (frames on the trace)", fontsize=11)
    fig.tight_layout()
    fig.savefig(path, dpi=110, facecolor=SURF)
    plt.close(fig)


def fig_shadow(results: dict, path: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    keys = [("open_loop", "open loop"), ("L1_bias_free", "L1 bias"), ("L2_bias_free", "L2 bias"),
            ("L1_bias_joint_removed_free", "L1 bias, joint\npart removed"), ("L1_total_free", "L1 total"),
            ("L2_total_free", "L2 total"), ("L1_total_corridor", "L1 total\ncorridor ±5"),
            ("one_shot_bias", "one-shot\nbias")]
    cases = list(results)
    fig, axs = plt.subplots(len(cases), 2, figsize=(11, 3.1 * len(cases)), facecolor=SURF, squeeze=False)
    for i, c in enumerate(cases):
        for a, name in enumerate(tt.AXES):
            ax = axs[i, a]
            _style(ax)
            S = results[c]["shadow"][name]
            med = [S[k]["median_abs"] for k, _ in keys]
            p95 = [S[k]["p95_abs"] for k, _ in keys]
            xx = np.arange(len(keys))
            ax.bar(xx - 0.2, med, 0.38, color=C_MEAS, label="median |error|")
            ax.bar(xx + 0.2, p95, 0.38, color=C_EST, label="p95 |error|")
            ax.set_xticks(xx, [lab for _, lab in keys], fontsize=7)
            ax.set_ylabel("mm", fontsize=9, color=INK2)
            ax.set_title(f"{c}: {name.replace('_', '-')}", fontsize=10)
            if i == 0 and a == 0:
                ax.legend(fontsize=8, frameon=False)
    fig.tight_layout()
    fig.savefig(path, dpi=110, facecolor=SURF)
    plt.close(fig)


# ---- synthetic check ---------------------------------------------------------------------------------------------

def paste_gripper(rgb: np.ndarray, depth_u16: np.ndarray, scale: float, g: dict) -> np.ndarray:
    """crackvision.depth_session.SimDepthCamera._paste_gripper, returning the gripper mask (in place on rgb/depth)."""
    import cv2
    H, W = depth_u16.shape
    ky, kx = H / float(g["size"][0]), W / float(g["size"][1])
    r0, r1 = (int(round(v * ky)) for v in g["box"][:2])
    c0, c1 = (int(round(v * kx)) for v in g["box"][2:])
    r1, c1 = min(r1, H), min(c1, W)
    size = (c1 - c0, r1 - r0)
    m = cv2.resize(g["mask"].astype(np.uint8), size, interpolation=cv2.INTER_NEAREST).astype(bool)
    rgb[r0:r1, c0:c1][m] = cv2.resize(g["rgb"], size, interpolation=cv2.INTER_LINEAR)[m]
    z = cv2.resize(g["depth_m"], size, interpolation=cv2.INTER_NEAREST)
    depth_u16[r0:r1, c0:c1][m] = np.round(z[m] / scale).astype(np.uint16)
    full = np.zeros((H, W), bool)
    full[r0:r1, c0:c1] = m
    return full


def scenarios(K: int, arcs: np.ndarray, main3: np.ndarray, rng: np.random.Generator) -> dict:
    """Injected (bias (K,2), joint (K,2)) per scenario; axes [cross-track, height]."""
    u = np.linspace(0, 1, K)
    z = np.zeros((K, 2))
    out = {"A_constant": (np.tile([3.0, -5.0], (K, 1)), z.copy()),
           "B_slow_drift": (np.column_stack([-2.0 + 6.0 * u, 3.0 * np.sin(np.pi * u)]), z.copy())}
    # C: a hand-eye rotation error of (1.5, -1.0, 0.5) deg about the plate axes, pivot = the scan camera 200 mm above
    # the plate centre. The plan is drawn from the scan view, so every planned point is displaced by -(dtheta x r).
    dth = np.radians([1.5, -1.0, 0.5])
    piv = np.array([75.0, 50.0, 200.0])
    cum = tt.arc_lengths(main3)
    bc = []
    for s in arcs:
        p = tt.point_at_arc(main3, s, cum)
        t = tt.local_tangent(main3, s, 4.0, cum)
        left = np.cross([0, 0, 1.0], t)
        d = -np.cross(dth, p - piv)
        bc.append([d @ left, d[2]])
    out["C_handeye_rotation"] = (np.array(bc), z.copy())
    k = np.arange(K)
    jd = np.column_stack([3.0 * np.sin(2 * np.pi * k / 4.3) + rng.normal(0, 1.0, K),
                          5.0 * np.sin(2 * np.pi * k / 6.1 + 1.0) + rng.normal(0, 1.5, K)])
    out["D_fast_joint_error"] = (np.tile([2.0, -4.0], (K, 1)), jd)
    out["E_constant_with_3_bad_frames"] = (np.tile([3.0, -5.0], (K, 1)), z.copy())
    return out


def run_synthetic(spec, tip_cam: np.ndarray, R0: np.ndarray, intr_d: dict, cfg, use_model: bool, out_dir: Path,
                  K: int = 27, hover_mm: float = 45.0, log=print) -> dict:
    from crackvision import synth_d405 as sd
    g = dict(np.load(REPO / "specimens" / "gripper_view" / "gripper_848x480.npz"))
    intr = geometry.Intrinsics.from_stream_dict({"width": intr_d["width"], "height": intr_d["height"], "intrinsics": intr_d})
    main3 = main_centreline3(spec)
    cum = tt.arc_lengths(main3)
    arcs = np.linspace(25.0, 140.0, K)
    rng = np.random.default_rng(7)
    sc = scenarios(K, arcs, main3, rng)
    masks = ModelMasks(cfg, None) if use_model else None
    results, series = {}, {}
    for name, (bias, joint) in sc.items():
        total = bias + joint
        meas = {"truth_mask": np.full((K, 2), np.nan), "model": np.full((K, 2), np.nan)}
        var = {"truth_mask": np.full((K, 2), np.nan), "model": np.full((K, 2), np.nan)}
        t0 = time.time()
        for k, s in enumerate(arcs):
            p = tt.point_at_arc(main3, s, cum)
            t = tt.local_tangent(main3, s, 4.0, cum)
            left = np.cross([0, 0, 1.0], t)
            target = p + total[k, 0] * left + np.array([0, 0, hover_mm + total[k, 1]])      # tip, plate mm
            tvec = tip_cam - R0 @ (target / 1000.0)
            r = sd.render(spec, R0, tvec, intrinsics=intr_d, seed=1000 + k, supersample=1)
            rgb, depth = np.array(r.rgb), np.array(r.depth_u16)
            gm = paste_gripper(rgb, depth, float(r.depth_scale), g)
            travel_cam = R0 @ t
            mask_t = np.asarray(r.gt_mask, bool) & ~gm
            for kind, (mk, cand) in (("truth_mask", (mask_t, np.zeros_like(mask_t))),) + (
                    (("model", masks.mask(f"syn_{name}_{k}", rgb, depth, float(r.depth_scale), intr_d)[:2]),) if masks else ()):
                pcs = lift_pieces(mk, cand, depth, float(r.depth_scale), intr, cfg)
                m = tt.measure_crack_only(tip_cam, pcs, intr.fx, travel_cam)
                if m.ok:
                    meas[kind][k] = [m.cross_track_mm, m.height_mm - hover_mm]
                    var[kind][k] = [m.var_ct, m.var_h]
        if name.startswith("E_"):
            for kind in meas:                        # three failed segmentations: a 10 mm / -8 mm wrong reading
                for k in (8, 9, 18):
                    meas[kind][k] = meas[kind][k] + np.array([10.0, -8.0])
        log(f"  synthetic {name}: {K} frames rendered in {time.time() - t0:.0f} s")
        ds = np.concatenate([[0.0], np.diff(arcs)])
        dt = np.full(K, 0.4)
        res = {}
        for kind in meas:
            if not np.isfinite(meas[kind]).any():
                continue
            F = tt.run_filter(meas[kind], var[kind], joint, ds, dt, tt.KFParams())
            r_axes = {}
            for a, ax_name in enumerate(tt.AXES):
                e_m = meas[kind][:, a] - total[:, a]
                okm = np.isfinite(e_m)
                if name.startswith("E_"):
                    okm[[8, 9, 18]] = False           # accuracy of the good frames only
                e_b = F["b_post"][:, a] - bias[:, a]
                half = np.arange(K) >= K // 2
                err_b1, _ = tt.shadow_replay(total[:, a], joint[:, a], F["b_post"][:, a], 1, "bias")
                err_j1, _ = tt.shadow_replay(total[:, a], joint[:, a], F["b_post"][:, a], 1, "bias_joint_removed")
                err_t1, _ = tt.shadow_replay(total[:, a], joint[:, a], F["b_post"][:, a], 1, "total")
                r_axes[ax_name] = {
                    "injected_bias_mean": r2(bias[:, a].mean()), "injected_bias_range": [r2(bias[:, a].min()), r2(bias[:, a].max())],
                    "injected_joint_rms": r2(np.sqrt(np.mean(joint[:, a] ** 2))),
                    "recovered_bias_mean_2nd_half": r2(F["b_post"][half, a].mean()),
                    "bias_error_rms_all": r2(np.sqrt(np.mean(e_b ** 2))),
                    "bias_error_rms_after3": r2(np.sqrt(np.mean(e_b[3:] ** 2))),
                    "bias_error_max_after3": r2(np.max(np.abs(e_b[3:]))),
                    "measurement_error_mean": r2(np.mean(e_m[okm])), "measurement_error_rms": r2(np.sqrt(np.mean(e_m[okm] ** 2))),
                    "measured_frames": int(np.isfinite(meas[kind][:, a]).sum()),
                    "open_loop": tt.abs_stats(total[:, a]), "shadow_L1_bias": tt.abs_stats(err_b1),
                    "shadow_L1_bias_joint_removed": tt.abs_stats(err_j1), "shadow_L1_total": tt.abs_stats(err_t1)}
            res[kind] = {"axes": r_axes, "nis": tt.nis_stats(F["nis"], F["status"])}
            series[(name, kind)] = (arcs, bias, F["b_post"], np.sqrt(F["P_post"]), meas[kind] - joint)
        results[name] = res
    fig_synthetic(series, out_dir / "synthetic_recovery.png")
    return {"frames_per_scenario": K, "arc_mm": [r2(arcs[0]), r2(arcs[-1])], "hover_mm": hover_mm,
            "pose_template": "R of a registered spec07 on-trace frame (plate in camera), fixed; t set so the fixed "
                             "fingertip lands on the injected point", "scenarios": results}


def fig_synthetic(series: dict, path: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    names = sorted({k[0] for k in series})
    kinds = sorted({k[1] for k in series})
    fig, axs = plt.subplots(len(names), 2, figsize=(10, 2.3 * len(names)), facecolor=SURF, squeeze=False, sharex=True)
    for i, nm in enumerate(names):
        for a, ax_name in enumerate(tt.AXES):
            ax = axs[i, a]
            _style(ax)
            first = True
            for kind, col in zip(kinds, (C_MEAS, C_EST)):
                if (nm, kind) not in series:
                    continue
                arcs, bias, b, sd, z = series[(nm, kind)]
                if first:
                    ax.plot(arcs, bias[:, a], "-", color=C_TRUTH, lw=2, label="injected bias")
                    first = False
                ax.plot(arcs, z[:, a], ".", color=col, ms=5, alpha=0.6, label=f"measurement - encoder part ({kind})")
                ax.plot(arcs, b[:, a], "-", color=col, lw=1.6, label=f"recovered bias ({kind})")
                ax.fill_between(arcs, b[:, a] - sd[:, a], b[:, a] + sd[:, a], color=col, alpha=0.15, lw=0)
            ax.set_title(f"{nm}: {ax_name.replace('_', '-')} (mm)", fontsize=9)
            if i == 0 and a == 0:
                ax.legend(fontsize=6.5, frameon=False)
    for a in range(2):
        axs[-1, a].set_xlabel("arc along the main centreline (mm)", fontsize=9, color=INK2)
    fig.tight_layout()
    fig.savefig(path, dpi=100, facecolor=SURF)
    plt.close(fig)


# ---- main --------------------------------------------------------------------------------------------------------

def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0], epilog=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--cases", nargs="+", default=None, metavar="NAME",
                   help="evaluate only these cases (e.g. spec08 or spec08_smooth); needs --out. default: every "
                        "<case>_smooth with real trace frames")
    p.add_argument("--truth-mask", action="store_true", help="no model: the registered specimen mask (geometry only)")
    p.add_argument("--no-synthetic", action="store_true")
    p.add_argument("--no-roi", action="store_true", help="no ROI fallback: only the full-frame gate")
    p.add_argument("--synthetic-model", action="store_true", help="also run the model on the synthetic frames")
    p.add_argument("--out", type=Path, default=OUT_DEFAULT)
    p.add_argument("--cache", type=Path, default=None, help="cache the model's probabilities here (npz)")
    a = p.parse_args(argv)
    if a.cases:
        if a.out.resolve() == OUT_DEFAULT.resolve():
            p.error("--cases needs an explicit --out (the default folder holds the 2026-11-17 results of the default call)")
        a.cases = [c[: -len("_smooth")] if c.endswith("_smooth") else c for c in a.cases]
        if len(set(a.cases)) != len(a.cases):
            p.error(f"--cases lists a case twice: {a.cases}")
        for msg in (check_case(c) for c in a.cases):
            if msg:
                p.error(msg)
    use_model = not a.truth_mask
    label = "model" if use_model else "TRUTH MASK"
    a.out.mkdir(parents=True, exist_ok=True)
    root = REPO / "data" / "crack_trace"
    cases = a.cases or sorted(d.name[: -len("_smooth")] for d in root.glob("spec*_smooth")
                              if (d / "trace_frames" / "session.json").is_file())
    spec = sp.load_specimen(sp.ensure_extracted(REPO / "specimens", "crack_01"))
    ee_path = kinematics.end_effector_path(REPO)
    ee = kinematics.load_end_effector(ee_path)
    tip_cam, tip_src = ta.tip_in_camera(ee_path)
    ik = ArmIK(end_effector=ee)
    _, T_opt = ct.camera_frames(ee)
    report = {"tool": "tools/trace_tracker_eval.py", "mode": "shadow (offline, nothing sent to the arm)",
              "measurement_mask": label, "roi_fallback": bool(use_model and not a.no_roi), "end_effector": str(ee_path.relative_to(REPO)), "tip_in_camera_m": tip_cam.tolist(),
              "tip_source": tip_src, "on_trace_rule": f"reference tool point within {ON_TRACE_TOL_M * 1000:g} mm of the "
              "planned hover path and not at its ends", "cases": {}}
    raw, skipped = {}, {}
    for case in cases:
        print(f"{case}:")
        # 2026-11-18 audit: a refused / aborted trace has no frame on the trace (and a case can fail in other ways):
        # such a case is skipped with a warning; the others are still evaluated and written
        try:
            res = run_case(case, spec, ik, T_opt, tip_cam, use_model, a.cache, roi_fallback=not a.no_roi)
            (a.out / f"{case}_frames.json").write_text(json.dumps(res, indent=1, default=float) + "\n")
            n_on = sum(1 for r in res["rows"] if r["on_trace"])
            if n_on == 0:
                skipped[case] = (f"no frame on the trace ({len(res['rows'])} recorded frames; refused or aborted "
                                 "trace?): nothing to evaluate")
                print(f"WARNING {case}: skipped: {skipped[case]}")
                continue
            A = arrays(res)
            qn = process_noise_from_truth(A)
            base = tt.KFParams()
            fe, F = filter_eval(A, base)
            sweep = {}
            for q in Q_SWEEP:
                fq, _ = filter_eval(A, tt.KFParams(q_per_mm=(q, q)))
                sweep[str(q)] = fq
            entry = {
                "frames": len(res["rows"]), "on_trace": A["frames"], "hover_target_mm": res["hover_target_mm"],
                "model_seconds_per_frame": res["model_seconds_per_frame"],
                "measurement_accuracy": measurement_accuracy(A), "decomposition": decomposition(A),
                "process_noise_from_truth": qn, "filter": {"params": base.__dict__, **fe}, "filter_q_sweep": sweep,
                "shadow": shadow(A, F)}
            fig_timeseries(case, A, F, a.out / f"{case}_timeseries.png", label)
        except Exception as exc:  # noqa: BLE001
            skipped[case] = f"{type(exc).__name__}: {exc}"
            print(f"WARNING {case}: skipped: {skipped[case]}")
            continue
        raw[case] = res
        report["cases"][case] = entry
    if skipped:
        report["skipped_cases"] = skipped
    cases = [c for c in cases if c in raw]
    # pooled (spec06 + spec07): the arrays end to end, the filter restarted per case
    if len(cases) > 1:
        As = [arrays(raw[c]) for c in cases]
        pooled_acc = {}
        for a_i, name in enumerate(tt.AXES):
            e = np.concatenate([A["meas"][:, a_i] - A["true"][:, a_i] for A in As])
            e = e[np.isfinite(e)]
            pooled_acc[name] = {"both": int(len(e)), "bias": r2(e.mean()), "rms": r2(np.sqrt(np.mean(e ** 2))),
                                "max_abs": r2(np.abs(e).max())}
        pooled_dec = {}
        for a_i, name in enumerate(tt.AXES):
            y = np.concatenate([A["true"][:, a_i] for A in As])
            j = np.concatenate([A["joint"][:, a_i] for A in As])
            ok = np.isfinite(y)
            pooled_dec[name] = {"frames": int(ok.sum()), "rms_true": r2(np.sqrt(np.mean(y[ok] ** 2))),
                                "rms_joint": r2(np.sqrt(np.mean(j[ok] ** 2))),
                                "rms_rest": r2(np.sqrt(np.mean((y[ok] - j[ok]) ** 2))),
                                "corr": r2(np.corrcoef(y[ok], j[ok])[0, 1]),
                                "variance_explained_by_joint": r2(1 - np.var(y[ok] - j[ok]) / np.var(y[ok]))}
        pooled_shadow = {}
        for a_i, name in enumerate(tt.AXES):
            agg: dict = {}
            for A in As:
                F = tt.run_filter(A["meas"], A["var"], A["joint"], A["ds"], A["dt"], tt.KFParams())
                for k, (e, u) in replay_variants(A["true"][:, a_i], A["joint"][:, a_i], F["b_post"][:, a_i]).items():
                    agg.setdefault(k, []).append((e, u))
            pooled_shadow[name] = {}
            for k, v in agg.items():
                e = np.concatenate([x[0] for x in v])
                st = np.concatenate([x[0][STEADY_FROM:] for x in v])
                st = st[np.isfinite(st)]
                pooled_shadow[name][k] = tt.abs_stats(e) | {"max_abs_steady": r2(float(np.max(np.abs(st)))),
                                                            "max_abs_correction": r2(float(max(np.max(np.abs(x[1])) for x in v)))}
        report["pooled"] = {"cases": cases, "measurement_accuracy": pooled_acc, "decomposition": pooled_dec,
                            "shadow": pooled_shadow}
    if report["cases"]:
        fig_shadow(report["cases"], a.out / "shadow_closed_loop.png")
    pose = None
    if not a.no_synthetic:
        # the synthetic part takes its camera pose from a registered on-trace frame (spec07's if evaluated)
        for c in sorted(raw, key=lambda c: c != "spec07"):
            st = next((r["frame"] for r in raw[c]["rows"] if r["on_trace"] and r.get("registered")
                       and not r.get("three_holes")), None)
            if st is not None:
                pose = (c, st)
                break
        if pose is None:
            report["synthetic"] = {"skipped": "no evaluated case has a registered frame on the trace (the plate pose "
                                              "for the synthetic frames comes from one)"}
            print(f"WARNING synthetic part skipped: {report['synthetic']['skipped']}")
    if pose is not None:
        print("synthetic:")
        ref_case, stem = pose
        fdir = REPO / "data" / "crack_trace" / f"{ref_case}_smooth" / "trace_frames"
        sess = json.loads((fdir / "session.json").read_text())
        reg, _, _ = register(np.asarray(Image.open(fdir / f"{stem}_color.png").convert("RGB")),
                             _read_depth_png(fdir / f"{stem}_depth.png"), float(sess["depth_scale_m_per_unit"]),
                             intrinsics_of(sess), spec)
        cfg = load_config(path=REPO / "data" / "crack_trace" / f"{ref_case}_smooth" / "project.specimen.yaml", root=REPO)
        intr_d = {k: sess["color_intrinsics"][k] for k in ("width", "height", "fx", "fy", "ppx", "ppy", "model", "coeffs")}
        report["synthetic"] = run_synthetic(spec, tip_cam, reg.R, intr_d, cfg, a.synthetic_model, a.out) | {
            "pose_from_frame": f"{ref_case} {stem}"}
    (a.out / "trace_tracker_eval.json").write_text(json.dumps(report, indent=1, default=float) + "\n")
    print(f"-> {a.out}")
    if skipped:
        print(f"WARNING {len(skipped)} of {len(skipped) + len(raw)} case(s) skipped: " + "; ".join(
            f"{c}: {w}" for c, w in skipped.items()))
    return 0 if raw else 1


if __name__ == "__main__":
    raise SystemExit(main())
