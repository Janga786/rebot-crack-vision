"""tools/lab_session_2026_11_20/rehearsal_status.py — which runs of data/lab20/schedule.json have passed their
rehearsal (data/lab20/rehearsals/verdicts.tsv, written by rehearse.sh; Block D by the agent's files, listed with
--extra TSV in the same format).

    python3 tools/lab_session_2026_11_20/rehearsal_status.py [--markdown]

Rehearsal of record per run (the 2026-11-18 conventions):
  - trajectory runs (P2, P3, PE, D): `run-trajectory.sh --rehearse FILE SLOW` with the run's own feed-forward and slow;
  - P1 (smooth runs): `crack_pipeline.sh smooth-sim` with the run's feed-forward at SIM_SLOW 1, the plate rendered at
    the 2026-11-18 spot ("0.25 0.0 90"): docs/LAB_SESSION_2026-11-18.md job 0 rehearses the slow-2 traces at slow 1
    because the simulated runner checks a trace segment for 28-30 s and more at slow 2 (it refused 2 of 3 there),
    against 20 s on the arm. P1 at another slow (3, 1.5) is ALSO rehearsed at its own SIM_SLOW, and is SKIPPED if that
    rehearsal is refused (the session's rule), whatever the reason.
A run is `ready` when its rehearsal of record completed (rc 0, `outcome: completed`, no ABORT / REFUSED / FAULT).
"""
from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
FFMAP = {"fric": "c1", "ff0": "ff0", "obs": "obs"}


def load(tsv: Path) -> dict:
    v = {}
    if not tsv.exists():
        return v
    for row in csv.reader(open(tsv), delimiter="\t"):
        if len(row) < 4:
            continue
        item, rc, oc, bad = row[:4]
        k = item.split(":")
        if k[0] == "rt":
            key = ("rt", Path(k[1]).stem, k[2], float(k[3]))
        else:
            key = ("ss", "p1", k[1], float(k[2]))
        ok = rc == "0" and oc.startswith("outcome: completed") and bad == "-"
        v[key] = ("completed" if ok else f"NOT OK: rc {rc}, {oc}, {bad}", row[-1] if len(row) > 5 else "")
    return v


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--markdown", action="store_true")
    ap.add_argument("--extra", nargs="*", default=[])
    a = ap.parse_args()
    v = load(ROOT / "data/lab20/rehearsals/verdicts.tsv")
    for e in a.extra:
        v |= load(Path(e))
    runs = json.load(open(ROOT / "data/lab20/schedule.json"))["runs"]
    combos = {}
    for r in runs:
        ff = FFMAP[r["ff"]]
        if r["path"] == "p1":
            key = ("ss", "p1", ff, 1.0)
            # slow 2: SIM_SLOW 1 is the rehearsal of record (2026-11-18 convention), not SIM_SLOW 2; other speeds
            # are also rehearsed at their own SIM_SLOW, and a refusal there skips them
            own = None if float(r["slow"]) == 2.0 else ("ss", "p1", ff, float(r["slow"]))
        else:
            key = ("rt", r["path"], ff, float(r["slow"]))
            own = None
        c = combos.setdefault((r["path"], r["ff"], r["slow"]), {"runs": [], "key": key, "own": own})
        c["runs"].append(r["n"])
    rows = []
    for (path, ff, slow), c in combos.items():
        st = v.get(c["key"], ("not yet rehearsed", ""))[0]
        info = ""
        if c["own"] and c["own"] != c["key"]:
            o = v.get(c["own"], ("not yet rehearsed", ""))[0]
            info = f"SIM_SLOW {slow:g}: {o}"
            if o.startswith("NOT OK"):
                st = "SKIP (own-speed rehearsal refused): " + o
        rows.append((path, ff, slow, len(c["runs"]), st, info, c["runs"]))
    if a.markdown:
        print("| Path | Feed-forward | Slow | Runs | Rehearsal of record | Also |")
        print("|---|---|---|---|---|---|")
        for p, f, s, n, st, info, ns in rows:
            print(f"| {p.upper()} | {f} | {s:g} | {n} | {st} | {info} |")
    else:
        for p, f, s, n, st, info, ns in rows:
            print(f"{p:16s} {f:4s} slow {s:<4g} runs {n:2d}: {st}  {info}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
