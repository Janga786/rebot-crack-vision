#!/usr/bin/env python3
"""Loop-period numbers for the arm's 200 Hz loop, from the logs in this repository.

October: every log of demo_move.py, the program that drives all seven motors (13 runs, 17 to 30 October 2026). A log has
one row per command cycle. A period is the step between two t_s values, which are printed to 0.1 ms. One run restarts
its clock when it parks; that one step is left out.
November: the raw logs are not in this repository, so only the longest gap of each run, from the run records.

    python3 tools/loop_stats.py          standard library only, about 1 s
"""

import csv
import gzip
import json
import statistics
from pathlib import Path

OPERATOR = Path(__file__).resolve().parents[1] / "evidence" / "operator"
NOV_21 = OPERATOR / "lab-session-2026-11-20" / "analysis" / "session_runs.json"


def read_log(path):
    opener = gzip.open if path.suffix == ".gz" else open
    with opener(path, "rt", newline="") as fh:
        return list(csv.DictReader(fh))


def october_logs():
    """[(run name, rows)]. A run that ended before the first command left a log without rows; it is skipped."""
    paths = sorted(p for p in OPERATOR.rglob("*.csv*")
                   if p.name.startswith(("traj_", "demo_")) and ".aux." not in p.name)
    logs = [(p.name.split(".")[0], read_log(p)) for p in paths]
    return [(name, rows) for name, rows in logs if rows]


def periods_ms(rows):
    t = [float(r["t_s"]) for r in rows]
    return [round((b - a) * 1000, 1) for a, b in zip(t, t[1:]) if b > a]


def percentile(ordered, p):
    k = (len(ordered) - 1) * p
    i = int(k)
    return ordered[i] + (k - i) * (ordered[min(i + 1, len(ordered) - 1)] - ordered[i])


def summary(periods):
    s = sorted(periods)
    return (f"{len(s):7d} cycles  median {percentile(s, .5):.1f} ms  p99 {percentile(s, .99):.1f}  "
            f"p99.9 {percentile(s, .999):.1f}  max {s[-1]:.1f}  over 10 ms {sum(x > 10 for x in s)}")


def november_gaps_ms():
    """{run name: (follows a crack, longest gap in ms)}, by the runner's own clock."""
    runs = {}
    for p in OPERATOR.rglob("traj_*_202611*.json"):
        doc = json.loads(p.read_text())
        gap = (doc.get("stats") or {}).get("max_gap_s")
        if gap:
            runs[p.stem] = (bool(doc.get("chain")), round(gap * 1000, 1))
    for r in json.loads(NOV_21.read_text()):
        if r.get("max_gap_ms"):
            runs[r["case"]] = (r["path"] == "p1", r["max_gap_ms"])
    return runs


def main():
    print("October, seven-motor runs")
    logs, everything = october_logs(), []
    for name, rows in logs:
        p = periods_ms(rows)
        everything += p
        print(f"  {name:<37} {summary(p)}")
    print(f"  {f'all {len(logs)} runs':<37} {summary(everything)}")
    fast = max(x for x in everything if x <= 10)
    slow = min(x for x in everything if x > 10)
    print(f"  no cycle between {fast:.1f} and {slow:.1f} ms")

    print("November, longest gap in each run")
    runs = november_gaps_ms()
    for label, crack in (("one trajectory file", False), ("crack runs", True)):
        gaps = {name: gap for name, (c, gap) in runs.items() if c == crack}
        worst = max(gaps, key=gaps.get)
        print(f"  {label:<20} {len(gaps)} runs  median {statistics.median(gaps.values()):.1f} ms  "
              f"over 20 ms in {sum(g > 20 for g in gaps.values())}  max {gaps[worst]:.1f} ms ({worst})")


if __name__ == "__main__":
    main()
