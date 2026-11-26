#!/usr/bin/env python3
"""tools/trace_tracker_replay.py — feed a RECORDED trace through the live tracker (crackvision.trace_tracker_live), frame
by frame in arrival order with the recorded timestamps, in shadow mode. Read-only on the run; nothing goes to the arm.

It proves that the live tracker computes what the offline evaluation (tools/trace_tracker_eval.py) computes, and it is
the operator's check after a real shadow run: what the live tracker logged during the run against a re-run here.

  --offline FRAMES_JSON  the offline evaluation's <case>_frames.json (default: evidence/perception/trace-tracker-
                         2026-11-17/<case>_frames.json if it exists). The offline filter is re-run from it exactly as
                         the eval tool does, and every per-frame quantity is compared.
  --live-log JSONL       a live run's <out>/trace_tracker_live.jsonl: compared frame by frame with this replay.
  --state-source         recorded: the state recorded next to each frame (the offline evaluation's choice: the
                         published state nearest the frame); interp: the joint state interpolated at the frame's
                         capture instant from the runner's 200 Hz CSV (what the live tracker does with the 50 ms
                         published states). Default: interp if the runner CSV is found, else recorded.
  --stages               full_first (offline order) or roi_first (live default); --roi-source full | crop.
  --cache DIR            model probabilities (float16 npz, as the eval tool caches them): the full-frame stage reads
                         them; a crop ROI stage always runs the model.
  --sim-truth            a simulated run (smooth-sim with --sim-specimen): the exact offset of the rendered fingertip
                         from the crack, per frame, from the rendered plate pose and the render state in the live log.
  --runner-csv / --runner-dir   the runner's 200 Hz log. Default: the newest main log traj_<case>_first_*.csv in
                         runs/ and runs_sim/ of the runner folder ($REBOT_RUNNER if set, else ~/rebot_setup; a smooth-sim
                         case is in runs_sim/); --runner-dir DIR looks in DIR (a runs folder, or a runner folder with
                         runs/ + runs_sim/) instead. The side files <run>.aux.csv / .tc.csv are never taken for the log;
                         <run>.tc.csv (runner --trace-correction) is READ when present: its planned (uncorrected)
                         reference and applied correction go into the states, as the live state file has them, so a
                         correction the runner applied is not counted as bias. The simulated runner's CSV clock is its
                         simulated time: it is mapped to the wall clock piecewise through the recorded states.
  --latency-ms MS [MS ...]   a fixed camera latency (frame exposed MS before its stamp; LiveTracker capture_offset_ms).
                         One value: the replay uses it. Several (e.g. 0 30 50 70): the replay runs once per value and
                         prints, per value, the spread of the encoder-corrected measurement on the trace (a weak signal:
                         on spec07 0-100 ms changed it by 0.1 mm; read the lag itself from the shadow log's
                         device_clock.host_minus_color_ms). Real runs only: a simulated frame carries its exact render
                         time.

    ./env.sh python tools/trace_tracker_replay.py --case spec07 --state-source recorded --stages full_first \\
        --roi-source full --cache <dir> --out /tmp/replay_spec07              # = the offline evaluation
    ./env.sh python tools/trace_tracker_replay.py --case tr18_ff0 \\
        --live-log data/crack_trace/tr18_ff0_smooth/trace_tracker_live.jsonl --out /tmp/replay_tr18   # after a shadow run
"""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
import time
from pathlib import Path

import numpy as np
from PIL import Image

from crackvision import crack_trace as ct
from crackvision import kinematics
from crackvision import trace_tracker as tt
from crackvision import trace_tracker_live as ttl
from crackvision.arm_ik import ArmIK
from crackvision.config import load_config
from crackvision.recording import _read_depth_png

REPO = Path(__file__).resolve().parents[1]
EVIDENCE = REPO / "evidence" / "perception" / "trace-tracker-2026-11-17"
from crackvision import runner_runs as rr  # noqa: E402


def r(x, k=4):
    return None if x is None or not np.isfinite(x) else round(float(x), k)


def runner_dirs(runner_dir: Path | None = None) -> list[Path]:
    """Where to look for a case's runner log: runs/ + runs_sim/ of the runner folder, or --runner-dir."""
    if runner_dir is None:
        return rr.runs_dirs(None)
    d = Path(runner_dir).expanduser()
    sub = [d / "runs", d / "runs_sim"]
    return sub if any(x.is_dir() for x in sub) else [d]


def find_runner_csv(case: str, dirs: list[Path] | None = None) -> Path | None:
    """The newest main log traj_<case>_first_<stamp>[_SIM].csv (never its .aux.csv / .tc.csv side file: 2026-11-18
    audit, `<run>.tc.csv` sorted after `<run>.csv`). None if there is none; two runs of that name stop with the reason."""
    try:
        return rr.find_run_csv(f"traj_{case}_first", dirs if dirs is not None else runner_dirs(), log=None)
    except rr.RunLookupError as exc:
        if str(exc).startswith("no runner log"):
            return None
        raise SystemExit(f"trace_tracker_replay: {exc}")


def load_eval_module():
    ms = importlib.util.spec_from_file_location("trace_tracker_eval", REPO / "tools" / "trace_tracker_eval.py")
    ev = importlib.util.module_from_spec(ms)
    ms.loader.exec_module(ev)
    return ev


def frames_of(run: Path) -> list[tuple[str, dict]]:
    fdir = run / "trace_frames"
    return [(p.stem, json.loads(p.read_text())) for p in sorted(fdir.glob("[0-9]*.json"))]


def capture_ns(side: dict) -> int:
    """The frame's capture instant as smooth_run had it: the state's wall time minus the recorded skew (0.1 ms)."""
    return int(side["state"]["wall_time_ns"] - round(float(side["state_skew_ms"]) * 1e6))


class ReplayClock:
    """The tracker's clock in a replay: the frame's recorded capture instant plus the time spent on it here, so the
    age gate, the logged latency and the gate decisions mean what they would have meant live (with this machine's
    processing time and no camera transfer)."""

    def __init__(self):
        self.base, self.t0 = None, None

    def start(self, capture_ns: int) -> None:
        self.base, self.t0 = int(capture_ns), time.time_ns()

    def __call__(self) -> int:
        return time.time_ns() if self.base is None else self.base + (time.time_ns() - self.t0)


def build_tracker(run: Path, a, states: ttl.StateHistory | None, log_path: Path, clock=None, masks=None,
                  capture_offset_ms: float = 0.0):
    rec = json.loads((run / "smooth_run.json").read_text())
    cfg_file = run / "project.specimen.yaml"
    cfg = load_config(path=cfg_file if cfg_file.is_file() else None, root=REPO)
    ee_path = Path(a.end_effector) if a.end_effector else kinematics.end_effector_path(REPO)
    ee = kinematics.load_end_effector(ee_path)
    _, T_opt = ct.camera_frames(ee)
    import yaml
    obs = ((yaml.safe_load(ee_path.read_text()) or {}).get("tool") or {}).get("observed_in_camera_optical_m")
    tip = (np.asarray(obs, float) if obs is not None else
           (np.linalg.inv(T_opt) @ np.append(np.asarray(ee.T_gripper_link_tool_tip, float)[:3, 3], 1.0))[:3])
    ik = ArmIK(end_effector=ee)
    plan = tt.PlannedTrace.from_smooth_run(rec)
    masks = masks or ttl.CrackMasks(cfg, cache=(Path(a.cache) / a.case) if a.cache else None)
    meas = ttl.CrackMeasurer(masks, cfg, tip, stage_order=a.stages, roi_source=a.roi_source,
                             roi_fallback=not a.no_roi)
    tr = ttl.LiveTracker(plan=plan, ik=ik, T_opt=T_opt, tip_cam=tip, measurer=meas, states=states, mode="shadow",
                         axes=a.axes, log_path=log_path, state_wait_s=0.0, state_source=a.state_source,
                         capture_offset_ms=capture_offset_ms, **({"clock_ns": clock} if clock is not None else {}))
    return tr, {"end_effector": str(ee_path), "tip_in_camera_m": tip.tolist(), "plan_hover_mm": plan.hover_m * 1000,
                "record": rec, "plan": plan, "ik": ik, "T_opt": T_opt, "tip": tip}


# ---- comparisons -------------------------------------------------------------------------------------------------------

QUANT = ("c_meas", "h_meas", "var_c", "var_h", "c_joint", "h_joint", "plan_arc_mm")


def offline_per_frame(frames_json: Path, ev) -> dict:
    """{frame: {quantity: value}} of the offline evaluation, with the filter re-run from its rows exactly as the eval
    tool does (trace_tracker.run_filter over the on-trace frames, KFParams())."""
    res = json.loads(frames_json.read_text())
    A = ev.arrays(res)
    F = tt.run_filter(A["meas"], A["var"], A["joint"], A["ds"], A["dt"], tt.KFParams())
    out = {}
    for row in res["rows"]:
        out[row["frame"]] = {k: row.get(k) for k in QUANT} | {"on_trace": row["on_trace"],
                                                               "stage": (row.get("meas") or {}).get("stage") if (row.get("meas") or {}).get("ok") else None}
        for k in ("c_true", "h_true"):
            out[row["frame"]][k] = row.get(k)
    for i, fr in enumerate(A["frames"]):
        out[fr] |= {"b_post": F["b_post"][i].tolist(), "P_post": F["P_post"][i].tolist(), "status": list(F["status"][i]),
                    "total_post": F["total_post"][i].tolist()}
    out["_hover_mm"] = res["hover_target_mm"]
    return out


def replay_per_frame(records: list[dict]) -> dict:
    out = {}
    for rec in records:
        if not rec.get("ok"):
            out[rec["frame"]] = {"ok": False, "why": rec.get("why")}
            continue
        d = {k: rec.get(k) for k in QUANT} | {"on_trace": rec.get("on_trace"),
                                              "stage": rec["meas"].get("stage") if rec["meas"].get("ok") else None}
        f = rec.get("filter")
        if f:
            d |= {"b_post": f["b_post"], "P_post": f["P_post"], "status": f["status"], "total_post": f["total_post"]}
        d["latency_ms"] = rec["t"].get("latency_ms")
        d["processing_ms"] = round((rec["t"]["output_ns"] - rec["t"]["start_ns"]) / 1e6, 1)
        d["inference_ms"] = rec["t"].get("inference_ms")
        d["queue_ms"] = rec["t"].get("queue_ms")
        d["decision"] = rec.get("decision")
        d["applied"] = rec.get("applied")
        d["frame_extra"] = rec.get("frame_extra")
        out[rec["frame"]] = d
    return out


def compare(a: dict, b: dict, label_a: str, label_b: str) -> dict:
    """Max |a - b| per quantity over the frames both have; mismatching on-trace flags, stages and statuses listed."""
    frames = sorted(k for k in a if not k.startswith("_") and k in b)
    diffs: dict[str, list] = {}
    flags = {"on_trace": [], "stage": [], "status": [], "measured_only_in_one": []}
    for f in frames:
        x, y = a[f], b[f]
        if x.get("ok") is False or y.get("ok") is False:
            flags["measured_only_in_one"].append(f)
            continue
        if bool(x.get("on_trace")) != bool(y.get("on_trace")):
            flags["on_trace"].append(f)
        if x.get("stage") != y.get("stage"):
            flags["stage"].append(f"{f}: {x.get('stage')} vs {y.get('stage')}")
        if x.get("status") is not None and y.get("status") is not None and list(x["status"]) != list(y["status"]):
            flags["status"].append(f"{f}: {x['status']} vs {y['status']}")
        for q in QUANT:
            if x.get(q) is None or y.get(q) is None:
                if (x.get(q) is None) != (y.get(q) is None) and q in ("c_meas", "h_meas"):
                    flags["measured_only_in_one"].append(f"{f} {q}")
                continue
            diffs.setdefault(q, []).append((abs(float(x[q]) - float(y[q])), f))
        for q, axis in (("b_post", 0), ("b_post", 1), ("total_post", 0), ("total_post", 1), ("P_post", 0)):
            if x.get(q) is not None and y.get(q) is not None and x[q][axis] is not None and y[q][axis] is not None:
                vx, vy = float(x[q][axis]), float(y[q][axis])
                if np.isfinite(vx) and np.isfinite(vy):
                    diffs.setdefault(f"{q}[{'ch'[axis]}]", []).append((abs(vx - vy), f))
    table = {q: {"n": len(v), "max_abs": r(max(d for d, _ in v), 6), "at": max(v)[1],
                 "median_abs": r(float(np.median([d for d, _ in v])), 6)} for q, v in diffs.items()}
    return {"a": label_a, "b": label_b, "frames_compared": len(frames), "max_abs_diff": table,
            "mismatch": {k: v for k, v in flags.items() if v}}


def latency_stats(per: dict) -> dict:
    vals = {k: [v[k] for v in per.values() if isinstance(v, dict) and v.get(k) is not None]
            for k in ("processing_ms", "inference_ms", "latency_ms", "queue_ms")}
    pct = lambda v, p: None if not v else round(float(np.percentile(v, p)), 1)        # noqa: E731
    return {k: {"n": len(v), "median": pct(v, 50), "p95": pct(v, 95), "max": pct(v, 100)} for k, v in vals.items()}


def latency_row(records: list[dict]) -> dict:
    """One --latency-ms value: on the trace frames, the measurement minus the encoder part (the raw bias the filter
    sees), its spread and frame-to-frame steps. A wrong latency puts the encoder part at the wrong instant, which
    shows up as extra spread while the arm moves; the right one makes it smallest."""
    on = [x for x in records if x.get("ok") and x.get("on_trace")]
    z = np.array([x["c_meas"] - x["c_joint"] for x in on if x.get("c_meas") is not None and x.get("c_joint") is not None])
    last = next((x["filter"]["b_post"][0] for x in reversed(on) if x.get("filter")), None)
    return {"on_trace": len(on), "measured": int(len(z)), "sd_c_mm": r(float(np.std(z)), 3) if len(z) > 1 else None,
            "mean_abs_step_c_mm": r(float(np.mean(np.abs(np.diff(z)))), 3) if len(z) > 1 else None,
            "b_last_c": r(last, 3) if last is not None else None}


def sim_truth(per: dict, info: dict, run: Path, spec) -> dict:
    """Simulated run: the exact signed cross-track offset / height of the rendered fingertip per frame (render state
    in the live log's frame_extra, plate transform there too: the shifted one during the trace)."""
    plan, ik, T_opt, tip = info["plan"], info["ik"], info["T_opt"], info["tip"]
    xy, _w, _d = spec.centerline("main").dense(0.5)
    main3 = np.column_stack([xy, np.zeros(len(xy))])
    out = {}
    for f, d in per.items():
        ex = (d or {}).get("frame_extra") or {}
        if "render_positions_rad" not in ex or "T_base_plate" not in ex:
            continue
        T_bp = np.asarray(ex["T_base_plate"], float)
        q = np.asarray(ex["render_positions_rad"], float)
        p_base = tt.tip_in_base(ik, T_opt, q, tip)
        p_plate = (np.linalg.inv(T_bp) @ np.append(p_base, 1.0))[:3] * 1000.0
        loc = plan.locate(p_base)
        travel_plate = T_bp[:3, :3].T @ loc["tangent"]
        g = tt.tool_to_crack(p_plate, [0, 0, 0], [0, 0, 1], main3, travel_plate, tangent_window=4.0)
        out[f] = {"c_true": g.cross_track, "h_true": g.height, "arc_true_mm": g.arc}
    return out


def sim_table(per: dict, truth: dict, hover_mm: float) -> dict:
    """Per on-trace frame of a simulated run: the exact offset (truth), the measurement, the estimates and what the
    runner applied; and the statistics an operator reads: open/closed-loop |c|, estimate errors, settling, overshoot.
    Truth bias = truth - encoder part (what the filter estimates)."""
    rows = []
    for f in sorted(truth):
        d = per.get(f) or {}
        if not d.get("on_trace"):
            continue
        tr = truth[f]
        cj = d.get("c_joint")
        cmd = (d.get("applied") or {}).get("cmd_c_mm") or 0.0
        track = None if cj is None else cj - cmd          # FK(measured) - FK(commanded): the joint tracking error
        row = {"frame": f, "arc_mm": d.get("plan_arc_mm"), "c_true": r(tr["c_true"], 3),
               "h_true_rel": r(tr["h_true"] - hover_mm, 3), "c_meas": d.get("c_meas"), "c_joint": cj,
               "bias_true": r(tr["c_true"] - cj, 3) if cj is not None else None,
               "tracking_c": r(track, 3), "c_true_minus_tracking": r(tr["c_true"] - track, 3) if track is not None else None,
               "b_post": (d.get("b_post") or [None])[0], "status": (d.get("status") or [None])[0],
               "applied_state_c": (d.get("applied") or {}).get("state_c_mm"),
               "applied_cmd_c": (d.get("applied") or {}).get("cmd_c_mm"),
               "target_c": (d.get("decision") or {}).get("target_c_mm"),
               "written": bool((d.get("decision") or {}).get("written"))}
        rows.append(row)
    out = {"rows": rows}
    if not rows:
        return out
    c = np.array([x["c_true"] for x in rows], float)
    arc = np.array([x["arc_mm"] for x in rows], float)
    e_meas = [x["c_meas"] - x["c_true"] for x in rows if x["c_meas"] is not None]
    e_bias = [x["b_post"] - x["bias_true"] for x in rows if x["b_post"] is not None and x["bias_true"] is not None]
    st = lambda v: {"n": len(v), "median_abs": r(float(np.median(np.abs(v))), 2), "p95_abs": r(float(np.percentile(np.abs(v), 95)), 2),   # noqa: E731
                    "max_abs": r(float(np.max(np.abs(v))), 2), "mean": r(float(np.mean(v)), 2)} if len(v) else {"n": 0}
    out["c_true"] = st(c)
    cr = np.array([x["c_true_minus_tracking"] for x in rows if x["c_true_minus_tracking"] is not None], float)
    out["c_true_minus_tracking"] = st(cr)
    out["second_half_c_true_minus_tracking"] = st(cr[len(cr) // 2:])
    # the closed phase: from the first frame at which the runner had applied more than 0.5 mm
    k0 = next((i for i, x in enumerate(rows) if abs(x["applied_cmd_c"] or 0.0) > 0.5), None)
    if k0 is not None:
        cc = np.array([x["c_true_minus_tracking"] for x in rows[k0:] if x["c_true_minus_tracking"] is not None], float)
        out["closed_phase"] = {"from_frame": rows[k0]["frame"], "from_arc_mm": rows[k0]["arc_mm"],
                               "c_true_minus_tracking": st(cc),
                               "open_before": st(np.array([x["c_true_minus_tracking"] for x in rows[:k0]
                                                           if x["c_true_minus_tracking"] is not None], float))}
    ap = [x["applied_cmd_c"] for x in rows if x["applied_cmd_c"] is not None]
    out["applied_cmd_c_range"] = [r(min(ap), 2), r(max(ap), 2)] if ap else None
    wr = [x["target_c"] for x in rows if x["written"]]
    out["written"] = len(wr)
    out["measurement_error"] = st(np.array(e_meas))
    out["bias_estimate_error"] = st(np.array(e_bias))
    for tag, v in (("c_true", c), ("c_true_minus_tracking",
                                   np.array([np.nan if x["c_true_minus_tracking"] is None else x["c_true_minus_tracking"]
                                             for x in rows], float))):
        within = np.abs(v) < 1.0
        settle = next((i for i in range(len(v)) if within[i:].all()), None)
        big = np.abs(v) > 0.5
        s0 = np.sign(v[0]) if abs(v[0]) > 0.5 else 0.0
        out[f"settling_{tag}"] = {
            "below_1mm_from_arc_mm": None if settle is None else r(arc[settle] - arc[0], 1),
            "overshoot_mm": r(float(max(0.0, np.nanmax(-s0 * v))), 2) if s0 else None,
            "sign_changes_beyond_0.5mm": int(np.sum(np.diff(np.sign(v[big])) != 0)) if big.sum() > 1 else 0}
    out["second_half_c_true"] = st(c[len(c) // 2:])
    return out


# ---- main ---------------------------------------------------------------------------------------------------------------

def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0], epilog=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--case", required=True, help="data/crack_trace/<case>_smooth (or --run-dir)")
    p.add_argument("--run-dir", type=Path, default=None)
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--state-source", choices=("recorded", "interp"), default=None)
    p.add_argument("--runner-csv", type=Path, default=None,
                   help="default: the newest traj_<case>_first_*.csv in runs/ or runs_sim/ of $REBOT_RUNNER (~/rebot_setup)")
    p.add_argument("--runner-dir", type=Path, default=None,
                   help="look for the runner CSV here (a runs folder, or a runner folder with runs/ and runs_sim/)")
    p.add_argument("--latency-ms", type=float, nargs="+", default=[0.0], metavar="MS",
                   help="fixed camera latency(ies) to replay with (default 0); several = a sweep")
    p.add_argument("--stages", choices=("roi_first", "full_first"), default="roi_first")
    p.add_argument("--roi-source", choices=("crop", "full"), default="crop")
    p.add_argument("--no-roi", action="store_true")
    p.add_argument("--axes", choices=("c", "ch"), default="c")
    p.add_argument("--cache", type=Path, default=None)
    p.add_argument("--end-effector", default=None)
    p.add_argument("--offline", type=Path, default=None, help="an eval <case>_frames.json (default: the 2026-11-17 one)")
    p.add_argument("--no-offline", action="store_true")
    p.add_argument("--live-log", type=Path, default=None)
    p.add_argument("--sim-truth", action="store_true")
    p.add_argument("--live-only", action="store_true",
                   help="no replay: only read the --live-log (with --sim-truth: the closed-loop table of a simulated run)")
    a = p.parse_args(argv)
    a.case = a.case[: -len("_smooth")] if a.case.endswith("_smooth") else a.case
    run = a.run_dir or REPO / "data" / "crack_trace" / f"{a.case}_smooth"
    if not (run / "trace_frames" / "session.json").is_file():
        p.error(f"no recorded trace frames in {run}")
    if a.out.resolve().is_relative_to((REPO / "data").resolve()) or a.out.resolve() == EVIDENCE.resolve():
        p.error("--out must not be inside data/ or the 2026-11-17 evidence folder")
    a.out.mkdir(parents=True, exist_ok=True)
    frames = frames_of(run)
    csv_path = a.runner_csv or find_runner_csv(a.case, runner_dirs(a.runner_dir))
    if csv_path is not None:
        print(f"runner CSV: {csv_path}")
    elif not a.live_only:
        print(f"runner CSV: none found for traj_{a.case}_first in {', '.join(map(str, runner_dirs(a.runner_dir)))} "
              "(--runner-csv / --runner-dir): the states recorded next to the frames are used")
    if a.state_source is None:
        a.state_source = "interp" if csv_path and not a.live_only else "recorded"
    states, csv_info = None, None
    if a.state_source == "interp":
        if not csv_path:
            p.error("--state-source interp needs the runner CSV (--runner-csv)")
        states, csv_info = ttl.states_from_runner_csv(csv_path, [side["state"] for _, side in frames])
        print(f"runner CSV {csv_path.name}: clock {csv_info.get('clock', 'offset')} from {csv_info['anchors_used']} "
              f"states, residual max {csv_info['residual_ms_max']} ms"
              + (f" (one offset: {csv_info['residual_ms_max_single_offset']} ms)" if csv_info.get("clock") else "")
              + (f"; planned reference + applied correction from {Path(csv_info['tc_csv']).name} "
                 f"({csv_info['tc_rows_joined']} cycles)" if csv_info.get("tc_csv") else ""))
    if any(not (0.0 <= x <= ttl.CAPTURE_OFFSET_MAX_MS) for x in a.latency_ms):
        p.error(f"--latency-ms must be in [0, {ttl.CAPTURE_OFFSET_MAX_MS:g}]")
    log_path = a.out / f"{a.case}_replay.jsonl"
    clock = ReplayClock()
    tr, info = build_tracker(run, a, states, log_path, clock, capture_offset_ms=a.latency_ms[0])
    sess = json.loads((run / "trace_frames" / "session.json").read_text())
    ci, scale = sess["color_intrinsics"], float(sess["depth_scale_m_per_unit"])
    live = {}
    if a.live_log:
        for line in a.live_log.read_text().splitlines():
            if line.strip():
                d = json.loads(line)
                live[d["frame"]] = d
    if not a.live_only and (a.roi_source == "crop" or not a.cache):
        # as the live tracker does before the trace: the model's shapes autotuned once (cuDNN), outside the timings
        print(f"model warm-up: {tr.meas.masks.warm_up((int(ci['height']), int(ci['width']))):.1f} s")
    t0 = time.time()
    if a.live_only:
        if not live:
            p.error("--live-only needs --live-log")
        frames = []

    def play(tracker, quiet=False):
        for stem, side in frames:
            rgb = np.asarray(Image.open(run / "trace_frames" / f"{stem}_color.png").convert("RGB"))
            depth = _read_depth_png(run / "trace_frames" / f"{stem}_depth.png")
            ex = (live.get(stem) or {}).get("frame_extra") or {}
            cap = int(ex["render_state_wall_ns"]) if ex.get("render_state_wall_ns") else capture_ns(side)
            fr = ttl.FrameIn(key=stem, rgb=rgb, depth_u16=depth, depth_scale=scale, color_intrinsics=ci,
                             capture_wall_ns=cap, recorded_state=side["state"], extra=ex)
            clock.start(cap)
            rec = tracker.process(fr)
            m = rec.get("meas") or {}
            fl = rec.get("filter") or {}
            if not quiet:
                print(f"  {stem}: on_trace={rec.get('on_trace')!s:5} {m.get('stage', ''):12} c_meas={rec.get('c_meas')} "
                      f"b={fl.get('b_post')} {fl.get('status', '')} proc={rec['t'].get('output_ns', 0) / 1e6 - rec['t']['start_ns'] / 1e6:.0f} ms "
                      f"{'' if rec.get('ok') else rec.get('why')}")
    play(tr)
    sweep = {}
    if len(a.latency_ms) > 1 and not a.live_only:
        if any((live.get(st) or {}).get("frame_extra", {}).get("render_state_wall_ns") for st, _ in frames):
            print("WARNING --latency-ms sweep on a simulated run: its frames carry their exact render time")
        if a.state_source == "recorded":
            print("WARNING --latency-ms sweep with --state-source recorded: the state recorded next to each frame is "
                  "used whatever the latency; only the age changes (give the runner CSV for a meaningful sweep)")
        sweep[a.latency_ms[0]] = latency_row(tr.records)
        for ms in a.latency_ms[1:]:
            t_k, _ = build_tracker(run, a, states, a.out / f"{a.case}_replay_latency{ms:g}ms.jsonl", clock,
                                   masks=tr.meas.masks, capture_offset_ms=ms)
            play(t_k, quiet=True)
            sweep[ms] = latency_row(t_k.records)
        print("latency sweep (frames on the trace; spread of measurement - encoder part = what the filter sees as bias):")
        for ms, row in sweep.items():
            print(f"  {ms:6g} ms: on_trace {row['on_trace']:3}  measured {row['measured']:3}  "
                  f"sd(c_meas - c_joint) {row['sd_c_mm']}  mean |step| {row['mean_abs_step_c_mm']} mm  last b_c {row['b_last_c']}")
    per = replay_per_frame(tr.records) if not a.live_only else replay_per_frame(list(live.values()))
    report = {"tool": "tools/trace_tracker_replay.py", "case": a.case, "run": str(run), "state_source": a.state_source,
              "runner_csv": csv_info, "stages": a.stages, "roi_source": a.roi_source, "cache": str(a.cache) if a.cache else None,
              "end_effector": info["end_effector"], "tip_in_camera_m": info["tip_in_camera_m"],
              "seconds": round(time.time() - t0, 1), "summary": tr.summary(), "latency": latency_stats(per)}
    if sweep:
        report["latency_sweep_ms"] = {f"{k:g}": v for k, v in sweep.items()}
    if not a.live_only:     # replay: latency = this machine's processing time (no camera transfer, no state wait)
        report["latency"] = {k: v for k, v in report["latency"].items() if k in ("processing_ms", "inference_ms", "latency_ms")}
    offline = a.offline or (EVIDENCE / f"{a.case}_frames.json")
    if not a.no_offline and offline.is_file():
        off = offline_per_frame(offline, load_eval_module())
        report["vs_offline"] = compare(off, per, f"offline ({offline})", "replay") | {"offline": str(offline)}
        acc = {}
        for ax, (km, kt) in enumerate((("c_meas", "c_true"), ("h_meas", "h_true"))):
            e = [float(per[f][km]) - float(off[f][kt]) for f in per
                 if f in off and per[f].get("on_trace") and per[f].get(km) is not None and off[f].get(kt) is not None]
            if e:
                acc["cross_track" if ax == 0 else "height"] = {"n": len(e), "bias": r(np.mean(e), 3),
                                                              "rms": r(math.sqrt(np.mean(np.square(e))), 3),
                                                              "max_abs": r(np.max(np.abs(e)), 3)}
        report["replay_measurement_vs_offline_truth"] = acc
    if live and not a.live_only:
        report["vs_live_log"] = compare(replay_per_frame(list(live.values())), per, f"live log ({a.live_log})", "replay")
    if a.sim_truth:
        from crackvision import specimen as sp
        spec = sp.load_specimen(sp.ensure_extracted(REPO / "specimens", "crack_01"))
        src = replay_per_frame(list(live.values())) if live else per
        truth = sim_truth(src, info, run, spec)
        report["sim_truth"] = sim_table(src, truth, info["plan_hover_mm"])
        t_ = report["sim_truth"]
        print("simulation truth (frames on the trace): |c_true| median/p95/max", t_.get("c_true"))
        print("  |c_true - tracking error| (what a bias-only loop removes)", t_.get("c_true_minus_tracking"),
              " applied", t_.get("applied_cmd_c_range"), " written", t_.get("written"))
        print("  measurement error", t_.get("measurement_error"), " bias estimate error", t_.get("bias_estimate_error"))
        print("  settling (c_true / c_true - tracking):", t_.get("settling_c_true"), t_.get("settling_c_true_minus_tracking"))
        if t_.get("closed_phase"):
            print("  closed phase from frame", t_["closed_phase"]["from_frame"], ":", t_["closed_phase"]["c_true_minus_tracking"],
                  " before:", t_["closed_phase"]["open_before"])
    (a.out / f"{a.case}_replay.json").write_text(json.dumps(report, indent=1, default=ttl._json_default) + "\n")
    v = report.get("vs_offline")
    if v:
        print("replay vs offline (max |diff|):")
        for q, d in v["max_abs_diff"].items():
            print(f"  {q:16} n={d['n']:3} max {d['max_abs']} (frame {d['at']})  median {d['median_abs']}")
        if v["mismatch"]:
            print("  mismatches:", json.dumps(v["mismatch"]))
    if live and not a.live_only:
        print("replay vs live log (max |diff|):")
        for q, d in report["vs_live_log"]["max_abs_diff"].items():
            print(f"  {q:16} n={d['n']:3} max {d['max_abs']} (frame {d['at']})  median {d['median_abs']}")
        if report["vs_live_log"]["mismatch"]:
            print("  mismatches:", json.dumps(report["vs_live_log"]["mismatch"]))
    print("latency:", json.dumps(report["latency"]))
    print(f"-> {a.out / (a.case + '_replay.json')}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
