"""tools/lab_session_2026_11_20/limits_from_11_18.py — the session's stop lines, read from the 2026-11-18 arm runs.

The 2026-11-20 session stops on "motor temperature above what 11-18 saw", "a loop gap near the abort limit" and
"unexplained lag". This script reads every 2026-11-18 runner summary (.json) and aux log (.aux.csv) in
evidence/operator/lab-session-2026-11-18/runner_logs (the 9 completed arm runs + the refused first trace) and writes:

  - per motor and sensor (t_mos, t_rotor) the highest temperature seen (from the aux logs, 1 row/s, and the
    summaries' max) -> the temperature stop line;
  - the largest loop gap (summary stats.max_gap_s) -> reported; the stop line is set in the runbook;
  - per joint the largest |ref - measured| of any run (summary stats.max_err) -> the lag line.

    python3 tools/lab_session_2026_11_20/limits_from_11_18.py [--out FILE.json]
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
LOGS = ROOT / "evidence" / "operator" / "lab-session-2026-11-18" / "runner_logs"
JOINTS = [f"j{i}" for i in range(1, 8)]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--logs", default=str(LOGS))
    ap.add_argument("--out", default=None)
    a = ap.parse_args()
    temps: dict[str, dict[str, float]] = {j: {"t_mos": float("-inf"), "t_rotor": float("-inf")} for j in JOINTS}
    gap = (0.0, "")
    err = {j: (0.0, "") for j in JOINTS}
    runs = []
    for js in sorted(glob.glob(os.path.join(a.logs, "traj_*.json"))):
        if js.endswith(".aux.json"):
            continue
        s = json.load(open(js))
        if s.get("simulated"):
            continue
        name = Path(js).stem
        runs.append((name, s.get("outcome")))
        st = s.get("stats") or {}
        if st.get("max_gap_s") is not None and st["max_gap_s"] > gap[0]:
            gap = (st["max_gap_s"], name)
        for j, v in (st.get("max_err") or {}).items():
            if v > err[j][0]:
                err[j] = (v, name)
        for j, d in (s.get("temperatures_c") or {}).items():
            for k in ("t_mos", "t_rotor"):
                if k in d and d[k].get("max") is not None:
                    temps[j][k] = max(temps[j][k], float(d[k]["max"]))
        aux = js[:-5] + ".aux.csv"
        if os.path.exists(aux):
            for r in csv.DictReader(open(aux)):
                for j in JOINTS:
                    for k in ("t_mos", "t_rotor"):
                        v = r.get(f"{j}_{k}")
                        if v not in (None, ""):
                            temps[j][k] = max(temps[j][k], float(v))
    out = {
        "source": str(Path(a.logs).relative_to(ROOT)),
        "runs": runs,
        "max_temperature_c": temps,
        "max_temperature_c_any": max(max(d.values()) for d in temps.values()),
        "max_loop_gap_ms": round(gap[0] * 1000, 1), "max_loop_gap_run": gap[1],
        "max_tracking_err_mrad": {j: round(v * 1000, 1) for j, (v, _) in err.items()},
        "max_tracking_err_run": {j: n for j, (_, n) in err.items()},
    }
    print(f"2026-11-18 arm runs read: {len(runs)} ({', '.join(f'{n}: {o}' for n, o in runs)})")
    print("highest temperature per motor (C), t_mos / t_rotor:")
    for j in JOINTS:
        print(f"  {j}: {temps[j]['t_mos']:.0f} / {temps[j]['t_rotor']:.0f}")
    print(f"highest of all: {out['max_temperature_c_any']:.0f} C")
    print(f"largest loop gap: {out['max_loop_gap_ms']} ms ({gap[1]}); runner abort 50 ms")
    print("largest |ref - measured| per joint (mrad), any phase: "
          + ", ".join(f"{j} {out['max_tracking_err_mrad'][j]}" for j in JOINTS))
    if a.out:
        Path(a.out).write_text(json.dumps(out, indent=1) + "\n")
        print(f"-> {a.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
