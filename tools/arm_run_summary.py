#!/usr/bin/env python3
"""tools/arm_run_summary.py — what the arm did in one runner log (~/rebot_setup/runs/traj_*.csv), in a minute.

The quick version of the 2026-11-12 log analysis (evidence/operator/smooth-run-2026-11-11/log_analysis_2026-11-12/):
the outcome and settings from the run's .json; the 200 Hz loop period (median / p99 / max, gaps over 25 ms, where
the largest one was) against the runner's 50 ms stall abort; per segment the largest |reference - measured| on J1-J4
against the 100 mrad tracking abort, and the error while holding; torque peaks. Reads only.

    ./env.sh python tools/arm_run_summary.py --case spec05          # the newest traj_*spec05*.csv (real runs; the
                                                                    # side files .aux.csv / .tc.csv are never taken)
    ./env.sh python tools/arm_run_summary.py --csv ~/rebot_setup/runs/traj_x.csv [--json out.json]
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

from crackvision.runner_runs import RunLookupError, find_run_csv, runner_root  # noqa: E402

RUNS = runner_root() / "runs"           # $REBOT_RUNNER/runs if set, else ~/rebot_setup/runs
TRACK_ABORT_MRAD = 100.0
STALL_ABORT_MS = 50.0
GAP_WARN_MS = 25.0
HOLD_MODES = ("chain_hold", "final_hold", "hold", "wait_go")


def load_csv(path: Path) -> dict:
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        raise ValueError(f"{path} has no rows")
    joints = [k[:-4] for k in rows[0] if k.endswith("_ref")]
    col = lambda name: np.array([float(r[name]) if r.get(name) not in (None, "") else np.nan for r in rows])  # noqa: E731
    return {"t": col("t_s"), "mode": np.array([r["mode"] for r in rows]),
            "seg": np.array([int(float(r["seg"])) for r in rows]), "joints": joints,
            "ref": np.column_stack([col(f"{j}_ref") for j in joints]),
            "pos": np.column_stack([col(f"{j}_pos") for j in joints]),
            "vel": np.column_stack([col(f"{j}_vel") for j in joints]),
            "torq": np.column_stack([col(f"{j}_torq") for j in joints])}


def summarise(d: dict, meta: dict | None = None) -> dict:
    meta = meta or {}
    t, err = d["t"], (d["ref"] - d["pos"]) * 1000.0
    dt = np.diff(t) * 1000.0
    k = int(np.nanargmax(dt)) if len(dt) else 0
    loop = {"median_ms": round(float(np.nanmedian(dt)), 2), "p99_ms": round(float(np.nanpercentile(dt, 99)), 2),
            "max_ms": round(float(np.nanmax(dt)), 1), "gaps_over_25ms": int((dt > GAP_WARN_MS).sum()),
            "max_at": {"t_s": round(float(t[k]), 2), "mode": str(d["mode"][k]), "seg": int(d["seg"][k])}} if len(dt) else {}
    segs = []
    for s in sorted(set(d["seg"].tolist())):
        m = d["seg"] == s
        if m.sum() < 20:
            continue
        hold = m & np.isin(d["mode"], HOLD_MODES) & (np.nanmax(np.abs(d["vel"][:, :6]), axis=1) < 0.05)
        row = {"seg": s, "modes": sorted(set(d["mode"][m].tolist())), "seconds": round(float(t[m][-1] - t[m][0]), 1),
               "max_abs_err_mrad": {d["joints"][j]: round(float(np.nanmax(np.abs(err[m, j]))), 1) for j in range(4)}}
        if hold.sum() >= 20:
            row["holding_err_mrad"] = {d["joints"][j]: round(float(np.nanmedian(err[hold, j])), 1) for j in range(4)}
        segs.append(row)
    j2 = d["joints"].index("j2") if "j2" in d["joints"] else 1
    worst_j2 = float(np.nanmax(np.abs(err[:, j2])))
    peaks = {d["joints"][j]: round(float(np.nanmax(np.abs(d["torq"][:, j]))), 2) for j in range(min(6, len(d["joints"])))}
    flags = []
    if worst_j2 > 0.8 * TRACK_ABORT_MRAD:
        flags.append(f"J2 tracking {worst_j2:.0f} mrad: within 20 % of the {TRACK_ABORT_MRAD:.0f} mrad abort")
    if loop and loop["max_ms"] > 0.6 * STALL_ABORT_MS:
        flags.append(f"loop gap {loop['max_ms']:.0f} ms: over 60 % of the {STALL_ABORT_MS:.0f} ms stall abort")
    return {"outcome": meta.get("outcome"), "slow": meta.get("slow"), "gravity_model": bool(meta.get("gravity_model")),
            "gains_override": meta.get("gains_override"), "duration_s": round(float(t[-1] - t[0]), 1),
            "loop": loop, "j2_worst_mrad": round(worst_j2, 1), "segments": segs, "torque_peaks_nm": peaks, "flags": flags}


def newest_for(case: str, runs: Path | None = None) -> Path | None:
    """The newest real-run main log traj_*<case>*.csv (by the UTC stamp in its name; 2026-11-18 audit: by file time
    it could take <run>.aux.csv, written after the main log). None if there is none; a case that fits two different
    runs stops with the reason (SystemExit). The file chosen is printed (stderr)."""
    try:
        return find_run_csv(case, [runs or RUNS], contains=True, real_only=True)
    except RunLookupError as exc:
        if str(exc).startswith("no runner log"):
            return None
        raise SystemExit(f"arm_run_summary: {exc}")


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0], epilog=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument("--case")
    g.add_argument("--csv", type=Path)
    p.add_argument("--json", type=Path, default=None)
    a = p.parse_args(argv)
    path = a.csv or newest_for(a.case)
    if path is None or not path.is_file():
        print(f"arm_run_summary: no runner log for {a.case or a.csv}", file=sys.stderr)
        return 3
    meta_p = path.with_suffix(".json")
    meta = json.loads(meta_p.read_text()) if meta_p.is_file() else {}
    s = summarise(load_csv(path), meta) | {"csv": str(path)}
    print(f"{path.name}: outcome {s['outcome']}, {s['duration_s']} s, slow x{s['slow']}, gravity model "
          f"{'ON' if s['gravity_model'] else 'off'}, gains {s['gains_override']}")
    if s["loop"]:
        L = s["loop"]
        print(f"  control loop: median {L['median_ms']} ms, p99 {L['p99_ms']}, max {L['max_ms']} ms "
              f"(seg {L['max_at']['seg']}, {L['max_at']['mode']}); {L['gaps_over_25ms']} gaps over 25 ms "
              f"(stall abort {STALL_ABORT_MS:.0f})")
    print(f"  J2 worst |ref - measured| {s['j2_worst_mrad']} mrad (abort {TRACK_ABORT_MRAD:.0f})")
    for r in s["segments"]:
        line = f"  seg {r['seg']:>3} {','.join(r['modes'])[:24]:24s} {r['seconds']:6.1f} s  max |err| " + \
            " ".join(f"{j} {v:5.1f}" for j, v in r["max_abs_err_mrad"].items())
        if "holding_err_mrad" in r:
            line += "   holding " + " ".join(f"{j} {v:+5.1f}" for j, v in r["holding_err_mrad"].items())
        print(line)
    print("  torque peaks N m: " + ", ".join(f"{j} {v}" for j, v in s["torque_peaks_nm"].items()))
    for f in s["flags"]:
        print(f"  ** {f} **")
    if a.json:
        a.json.write_text(json.dumps(s, indent=1) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
