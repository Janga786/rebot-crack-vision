#!/usr/bin/env python3
"""tools/replay_run.py — a finished smooth run in the live viewer, rebuilt from its saved data. Nothing moves.

The same view as `VIZ=1` during a run (crackvision.live_viz), on the run's own clock: the arm from the runner's 200 Hz
log (at 20 Hz), the planned segments when they were written, the sweep stops' images and filter overlays, the crack
and the planned trace, every trace frame with the crack model's mask, the plan drawn into it and the fingertip, and,
from tools/trace_accuracy.py, what the camera measured (fingertip height over the plate, distance off the true crack
line) next to the plan's own model of it.

    ./env.sh python tools/replay_run.py --case spec07            # writes data/crack_trace/spec07_smooth/replay.rrd
    ./env.sh python tools/replay_run.py --case spec07 --open     # + opens the viewer
    rerun data/crack_trace/spec07_smooth/replay.rrd              # later

Time alignment: the run's start (smooth_run.json t0_wall_ns, or the trace segment file's write time in the runner's
chain directory minus its event time); the runner's log against the trace frames' recorded joint states.
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np
from PIL import Image

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / "src"))

from crackvision import crack_trace as ct  # noqa: E402
from crackvision import kinematics  # noqa: E402
from crackvision.arm_ik import ArmIK  # noqa: E402
from crackvision.recording import _read_depth_png  # noqa: E402

RUNS = Path.home() / "rebot_setup" / "runs"
ARM_HZ = 20.0


def _rgb(p: Path) -> np.ndarray:
    return np.asarray(Image.open(p).convert("RGB"))


def runner_log(case: str, runs: Path = RUNS):
    from importlib import util
    spec = util.spec_from_file_location("arm_run_summary", REPO / "tools" / "arm_run_summary.py")
    mod = util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    # the newest real-run main log (UTC stamp; never <run>.aux.csv / .tc.csv: crackvision.runner_runs)
    path = mod.newest_for(case, runs)
    return (mod.load_csv(path), path) if path else (None, None)


def chain_dir(case: str, runs: Path = RUNS) -> Path | None:
    c = sorted(runs.glob(f"chain_{case}_*"), key=lambda p: p.stat().st_mtime)
    return c[-1] if c else None


def run_start_wall(rec: dict, out: Path, chain: Path | None) -> float:
    """The smooth run's t = 0 on the wall clock."""
    if rec.get("t0_wall_ns"):
        return rec["t0_wall_ns"] / 1e9
    ev = next((e for e in rec["events"] if e["what"].startswith("tracing the crack")), None)
    if chain is not None and ev is not None:
        for f in sorted(out.glob("seg_*.json")):
            if "crack_trace" in json.loads(f.read_text()) and (chain / f.name).is_file():
                return (chain / f.name).stat().st_mtime - ev["t_s"]
    raise SystemExit("replay_run: cannot place the run on the wall clock (no t0_wall_ns, no chain directory)")


def runner_offset(d: dict, frames: list[dict], guess: float) -> float:
    """wall = t_s + offset for the runner log: the offset that best matches the trace frames' recorded joints."""
    if not frames:
        return guess
    fw = np.array([f["state"]["wall_time_ns"] / 1e9 for f in frames])
    fq = np.array([f["state"]["positions_rad"][:6] for f in frames])
    best, best_err = guess, np.inf
    for off in guess + np.arange(-20.0, 20.0, 0.01):
        tt = fw - off
        if tt.min() < d["t"][0] or tt.max() > d["t"][-1]:
            continue
        q = np.column_stack([np.interp(tt, d["t"], d["pos"][:, j]) for j in range(6)])
        e = float(np.abs(q - fq).mean())
        if e < best_err:
            best, best_err = off, e
    return best


def seg_kind(doc: dict) -> str:
    n = doc.get("notes", "")
    if "crack_trace" in doc:
        return "trace"
    if n.startswith("sweep"):
        return "sweep"
    if "camera to" in n or "above the whole crack" in n:
        return "move_in"
    return "first"


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0], epilog=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--case", required=True)
    ap.add_argument("--rrd", type=Path, default=None)
    ap.add_argument("--open", action="store_true", help="also open the viewer")
    ap.add_argument("--no-model", action="store_true", help="no crack-model masks on the frames")
    ap.add_argument("--start", type=float, default=None,
                    help="seconds of run time to start at (the plan, crack and events before it are still drawn); "
                         "e.g. the 'tracing the crack' event's time to see the trace at once")
    ap.add_argument("--layout", choices=("full", "3d", "camera", "depth"), default="full",
                    help="full: the live view's layout; 3d: the 3D scene alone (for a presentation video)")
    ap.add_argument("--runs", type=Path, default=RUNS)
    ap.add_argument("--end-effector", type=Path, default=None, help="default: the one in force")
    a = ap.parse_args(argv)

    out = ct.trace_dir(REPO) / f"{a.case}_smooth"
    rec = json.loads((out / "smooth_run.json").read_text())
    rrd = a.rrd or (out / "replay.rrd")
    ik = ArmIK()
    ee = kinematics.load_end_effector(a.end_effector) if a.end_effector else kinematics.load_end_effector()
    T_cl, T_opt = ct.camera_frames(ee)

    fdir = out / "trace_frames"
    sess = json.loads((fdir / "session.json").read_text()) if (fdir / "session.json").is_file() else {}
    intr = sess.get("color_intrinsics")
    ds = float(sess.get("depth_scale_m_per_unit", 1e-4))
    frames = []
    for j in sorted(fdir.glob("[0-9]*.json")):
        f = json.loads(j.read_text())
        f["stem"] = j.stem
        frames.append(f)
    acc = {}
    if (out / "trace_accuracy.json").is_file():
        acc = {r["frame"]: r for r in json.loads((out / "trace_accuracy.json").read_text()).get("rows", [])}

    chain = chain_dir(a.case, a.runs)
    t0 = run_start_wall(rec, out, chain)
    d, csv_path = runner_log(a.case, a.runs)
    if d is None:
        raise SystemExit(f"replay_run: no runner log for {a.case} under {a.runs}")
    ev_ready = next((e["t_s"] for e in rec["events"] if e["what"].startswith("ready")), 0.0)
    off = runner_offset(d, frames, t0 + ev_ready + 1.0)
    print(f"replay {a.case}: run start {t0:.3f}, runner log {csv_path.name} at wall = t + {off:.3f} s, "
          f"{len(frames)} trace frames, {len(acc)} accuracy rows")

    predictor = None
    if not a.no_model:
        try:
            from crackvision.config import load_config
            from crackvision.live_predictor import LivePredictor
            predictor = LivePredictor(load_config())
        except Exception as exc:  # noqa: BLE001
            print(f"  (no crack model: {exc})")

    from crackvision.live_viz import LiveViz
    now = {"t": t0}
    viz = LiveViz(None, T_opt, save=rrd, spawn=a.open, app=f"reBot crack run {a.case} (replay)", loop=False,
                  clock=lambda: now["t"], layout=a.layout)
    viz.tool_tip = lambda q: ik.fk(np.asarray(q, float)[:6])[:3, 3]
    viz.groove_period = 0.0                       # the depth filters on every frame (the replay is not real time)
    try:
        from crackvision.config import load_config as _lc
        viz.cfg = _lc()
    except Exception:  # noqa: BLE001
        pass

    def mask_of(rgb):
        if predictor is None:
            return None
        try:
            return predictor.predict_probs(rgb) > 0.5
        except Exception:  # noqa: BLE001
            return None

    items: list[tuple[float, int, str, object]] = []          # (wall time, order, kind, payload)
    for t in np.arange(d["t"][0], d["t"][-1], 1.0 / ARM_HZ):
        k = int(np.searchsorted(d["t"], t))
        k = min(k, len(d["t"]) - 1)
        items.append((t + off, 1, "arm", k))
    for e in rec["events"]:
        items.append((t0 + e["t_s"], 0, "event", e))
    for f in sorted(out.glob("seg_*.json")):
        doc = json.loads(f.read_text())
        tw = (chain / f.name).stat().st_mtime if chain and (chain / f.name).is_file() else None
        if tw is not None:
            items.append((tw, 0, "segment", (int(f.stem.split("_")[1]), doc)))
    stop_ev = [e for e in rec["events"] if e["what"].startswith("sweep stop")]
    for k, e in enumerate(stop_ev):
        if (out / f"stop_{k:02d}_color.png").is_file():
            items.append((t0 + e["t_s"] - 0.05, 0, "stop", k))
    merged = (rec.get("search") or {}).get("merged")
    ev_whole = next((e for e in rec["events"] if e["what"].startswith("whole crack")), None)
    if merged and ev_whole:
        items.append((t0 + ev_whole["t_s"], 0, "crack", merged))
    ev_trace = next((e for e in rec["events"] if e["what"].startswith("tracing the crack")), None)
    segs = (rec.get("trace") or {}).get("segments") or []
    if segs and ev_trace:
        items.append((t0 + ev_trace["t_s"] - 0.01, 0, "trace", np.array(segs[0]["surface_points_m"])))
    for f in frames:
        items.append((f["state"]["wall_time_ns"] / 1e9, 2, "frame", f))
    items.sort(key=lambda x: (x[0], x[1]))

    if a.start is not None:
        items = [it for it in items if it[2] not in ("arm", "frame", "stop") or it[0] >= t0 + a.start]
    q_now, n_frames = None, 0
    t_first = t0 + a.start if a.start is not None else -np.inf
    for tw, _, kind, p in items:
        now["t"] = max(tw, t_first)              # with --start, what came before is drawn at the start
        if kind == "arm":
            k = p
            s = {"positions_rad": d["pos"][k].tolist(), "ref_rad": d["ref"][k].tolist(),
                 "velocity_rad_s": d["vel"][k].tolist(), "torque_nm": d["torq"][k].tolist(), "mode": str(d["mode"][k]),
                 "chain_index": int(d["seg"][k])}
            q_now = d["pos"][k][:6]
            viz.arm(s)
        elif kind == "event":
            kw = {k2: v for k2, v in p.items() if k2 not in ("t_s", "what")}
            line = f"[{p['t_s']:6.1f} s] {p['what']}" + ("" if not kw else "  " + ", ".join(
                f"{k2}={v}" for k2, v in kw.items() if k2 != "detail"))
            viz.text(line)
            viz.on_event(p["what"], kw)
        elif kind == "segment":
            idx, doc = p
            qq = np.array([pt["positions"] for pt in doc["points"]], float)
            qq = qq[:: max(1, len(qq) // 300)]
            viz.segment(idx, seg_kind(doc), np.array([ik.fk(x)[:3, 3] for x in qq]),
                        np.array([ik.fk_frame(x, T_cl)[:3, 3] for x in qq]))
        elif kind == "stop":
            k = p
            rgb = _rgb(out / f"stop_{k:02d}_color.png")
            if (out / f"stop_{k:02d}_overlay.png").is_file():
                viz.stop_overlay(k, _rgb(out / f"stop_{k:02d}_overlay.png"))
            if intr is not None and (out / f"stop_{k:02d}_depth.png").is_file():
                viz.camera_frame(rgb, _read_depth_png(out / f"stop_{k:02d}_depth.png"), ds, intr, mask_of(rgb),
                                 cloud=True, q=q_now)
        elif kind == "crack":
            viz.crack([], p)
        elif kind == "trace":
            viz.trace(None, p)
        elif kind == "frame":
            f = p
            n_frames += 1
            rgb = _rgb(fdir / f"{f['stem']}_color.png")
            depth = _read_depth_png(fdir / f"{f['stem']}_depth.png")
            if intr is not None:
                viz.camera_frame(rgb, depth, ds, intr, mask_of(rgb), cloud=(n_frames % 3 == 1),
                                 q=f["state"]["positions_rad"])
            if f["stem"] in acc:
                viz.measured(acc[f["stem"]])
    if acc:
        s = json.loads((out / "trace_accuracy.json").read_text())["summary"]
        h = s.get("at_hover") or {}
        viz.text(f"camera-measured at hover: fingertip {h.get('height_above_top_mm', {}).get('median')} mm above the "
                 f"plate (median), {h.get('cross_track_mm', {}).get('median')} mm off the true crack line (median)")
    viz.close()
    print(f"-> {rrd}  (open: rerun {rrd})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
