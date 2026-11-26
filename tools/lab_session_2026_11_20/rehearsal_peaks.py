"""tools/lab_session_2026_11_20/rehearsal_peaks.py — what a rehearsal predicts per joint: peak |torque| and largest
|ref - measured|, for the Block C gate (runs faster than 2026-11-18's slow 2 need the operator's yes on these numbers).

    python3 tools/lab_session_2026_11_20/rehearsal_peaks.py RUN [RUN ...]       RUN = a runs_sim log name or path

Reads the simulated runner's 200 Hz log (~/rebot_setup/runs_sim/<run>.csv): over the whole run and over the moving
part only (mode `path`, the chain segments `chain`), per joint j1-j6. Also prints the same for the 2026-11-18 real
run of the same kind when given with --real RUN (runs/). Caveat printed with it: the simulated motors carry one
fixed rest-pose gravity load, so simulated tracking errors on J2/J3 are not a prediction of the arm's (2026-11-18:
simulated J2 85-97 mrad on the trace where the arm had 31); the torques are the commanded MIT torques of the
simulated motor model.
"""
from __future__ import annotations

import argparse
import csv
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from crackvision import runner_runs  # noqa: E402

J = [f"j{i}" for i in range(1, 7)]


def peaks(path: Path) -> dict:
    tq = {j: 0.0 for j in J}
    er = {j: 0.0 for j in J}
    erm = {j: 0.0 for j in J}
    for r in csv.DictReader(open(path)):
        moving = r["mode"].startswith(("path", "chain_seg", "seg")) or r["mode"] == "path"
        for j in J:
            t = abs(float(r[f"{j}_torq"]))
            e = abs(float(r[f"{j}_ref"]) - float(r[f"{j}_pos"])) * 1000
            tq[j] = max(tq[j], t)
            er[j] = max(er[j], e)
            if moving:
                erm[j] = max(erm[j], e)
    return {"torque_nm": tq, "err_mrad": er, "err_moving_mrad": erm}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("runs", nargs="+")
    ap.add_argument("--real", nargs="*", default=[])
    a = ap.parse_args()
    rows = [(n, True) for n in a.runs] + [(n, False) for n in a.real]
    print("run | " + " | ".join(f"{j} peak N m / max err mrad" for j in J))
    for n, sim in rows:
        p = Path(n) if Path(n).exists() else Path(runner_runs.find_run_csv(n, runner_runs.runs_dirs(sim=sim)))
        k = peaks(p)
        print(f"{p.name} ({'sim' if sim else 'ARM'}) | " + " | ".join(
            f"{k['torque_nm'][j]:.2f} / {k['err_mrad'][j]:.1f}" for j in J))
    print("caveat: simulated motors carry one fixed rest-pose gravity load; simulated J2/J3 errors are not the arm's")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
