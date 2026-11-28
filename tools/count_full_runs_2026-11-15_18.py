#!/usr/bin/env python3
"""tools/count_full_runs_2026-11-15_18.py — how many full runs on 2026-11-15 and 2026-11-18 traced the crack.

A full run is one `crack_pipeline.sh smooth` case on the real arm: search, scan, plan and trace, from scratch. This
reads each run's own record (`crack_trace/<case>_smooth/smooth_run.json`, the event log written during the run) and
counts the runs whose last event is "trace done". For the traced runs it also prints the camera-measured cross-track
distance of the fingertip from the true crack centreline at hover (median and max) and the fingertip's height above the
plate (`trace_accuracy.json`, tools/trace_accuracy.py).

For comparison it prints how far the first plans of 2026-11-11 (made with the CAD camera pose, before the pose was
re-estimated from data) lay beside the true centreline, from the 2026-11-12 trace-accuracy audit. Those are planned
paths: the audit found the fingertips still ended near the crack because other CAD errors cancelled the camera error.

Standard library only. Run from the repository root:  python3 tools/count_full_runs_2026-11-15_18.py
"""

from __future__ import annotations

import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
OP = ROOT / "evidence" / "operator"
SESSIONS = {
    "2026-11-15": OP / "lab-session-2026-11-15",
    "2026-11-18": OP / "lab-session-2026-11-18",
}
AUDIT = OP / "smooth-run-2026-11-11" / "trace_accuracy_audit_2026-11-12" / "audit_out.json"


def accuracy_file(session_dir: Path, case: str) -> Path | None:
    for p in (session_dir / "crack_trace" / f"{case}_smooth" / "trace_accuracy.json",
              session_dir / "analysis" / f"acc_{case}" / "trace_accuracy.json"):
        if p.is_file():
            return p
    return None


def main() -> int:
    runs = []
    for day, sdir in SESSIONS.items():
        for rec in sorted((sdir / "crack_trace").glob("*_smooth/smooth_run.json")):
            doc = json.loads(rec.read_text())
            events = doc.get("events") or []
            home = next((e for e in reversed(events) if str(e.get("what", "")).startswith("home")), {})
            why = home.get("why", "no home event")
            refused = next((e for e in events if "refused" in str(e.get("what", ""))), None)
            traced = why == "trace done"
            xt = None
            if traced:
                acc = accuracy_file(sdir, doc["case"])
                if acc is not None:
                    hov = json.loads(acc.read_text())["summary"]["at_hover"]
                    xt = (hov["cross_track_mm"]["median"], hov["cross_track_mm"]["max"],
                          hov["height_above_top_mm"]["median"])
            note = refused["what"] if refused else why
            runs.append((day, doc["case"], traced, note, xt))

    print(f"{'day':<11} {'case':<17} {'traced':<7} {'at hover: cross-track median / max, height median (mm)':<56} ending")
    for day, case, traced, note, xt in runs:
        cell = "" if xt is None else f"{xt[0]} / {xt[1]}, {xt[2]}"
        print(f"{day:<11} {case:<17} {'yes' if traced else 'no':<7} {cell:<56} {note}")
    n_traced = sum(1 for r in runs if r[2])
    xts = [r[4][0] for r in runs if r[4] is not None]
    hts = [r[4][2] for r in runs if r[4] is not None]
    print(f"\nfull runs: {len(runs)}; traced along the crack: {n_traced}")
    if xts:
        print(f"camera-measured cross-track median at hover, traced runs: {min(xts):.1f} to {max(xts):.1f} mm; "
              f"fingertip height above the plate at hover (median): {min(hts):.0f} to {max(hts):.0f} mm")

    audit = json.loads(AUDIT.read_text())
    lo = min(v["planned_vs_true"]["xy_dist_mm"]["min"] for v in audit.values())
    hi = max(v["planned_vs_true"]["xy_dist_mm"]["max"] for v in audit.values())
    print(f"2026-11-11 plans with the CAD camera pose ({', '.join(audit)}): planned path {lo:.1f} to {hi:.1f} mm "
          f"beside the true centreline")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
