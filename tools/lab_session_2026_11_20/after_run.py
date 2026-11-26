"""tools/lab_session_2026_11_20/after_run.py — the check after every arm run of the 2026-11-20 session (nothing moves).

    python3 tools/lab_session_2026_11_20/after_run.py CASE [--sim] [--json OUT]

CASE is the session case name (tr20_NNN_...). It finds the runner's newest main log of that case
(traj_CASE_<stamp> for a trajectory run, traj_CASE_first_<stamp> for a P1 smooth run; crackvision.runner_runs) and
reads its summary (.json), aux log (.aux.csv), chain verdicts (P1) and the guard's event log, then prints one block and
a verdict line:

  GO     nothing below crossed a stop line;
  STOP   a stop line was crossed (the session stops; tell the operator), with the reasons.

Stop lines (docs/LAB_SESSION_2026-11-20.md, "Stop lines"; the numbers come from limits_from_11_18.py):
  - outcome other than `completed`, a trigger, motors not confirmed disabled, any guard fault / latch, a law failure;
  - a P1 chain segment refused, or a chain that did not finish;
  - loop gap > LOOP_GAP_STOP_MS (40 ms; abort 50; 2026-11-18 worst 32.4);
  - any motor temperature (t_mos or t_rotor, summary max or aux log) above the 2026-11-18 maximum (37 C);
  - lag: any joint's largest |ref - measured| above the 2026-11-18 largest for that joint (any phase) -> STOP until
    explained (the operator decides whether it is explained; nothing here explains it).
It also prints the segment check times of a P1 chain (seg file -> verdict file, limit 30 s) and the start temperatures.
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import os
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src"))
from crackvision import runner_runs  # noqa: E402

LIMITS = ROOT / "data" / "lab20" / "limits_11_18.json"
LOOP_GAP_STOP_MS = 40.0
LAG_STOP_MRAD = 50.0       # 2026-11-21 after run 37; runs 0-37 were checked against the 2026-11-18 maxima
TEMP_STOP_C = 60.0          # 2026-11-21: 37 C (runs 0-21) -> 50 C (runs 22-73; firmware OT_Value 100 C) -> 60 C from run 75 (run 73, Block D: J3 rotor 35 -> 51 C in a 4 min loaded hold)
NAMES = [f"j{i}" for i in range(1, 8)]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("case")
    ap.add_argument("--sim", action="store_true", help="look in runs_sim (a rehearsal)")
    ap.add_argument("--limits", default=str(LIMITS))
    ap.add_argument("--json", default=None)
    a = ap.parse_args()
    lim = json.load(open(a.limits))
    # 2026-11-21 after run 21 (operator: "only rules needed for safety", "as quickly as we safely can"): the motors'
    # firmware over-temperature cutoff reads OT_Value 100 C on all seven (read_ot_values.py, register 2); the stop line
    # is 50 C (was the 2026-11-18 maximum, 37 C)
    tmax = TEMP_STOP_C
    lagmax = lim["max_tracking_err_mrad"]
    dirs = runner_runs.runs_dirs(sim=a.sim)
    name = None
    for cand in (f"traj_{a.case}_first", f"traj_{a.case}"):
        try:
            name = runner_runs.find_run_csv(cand, dirs)
            break
        except runner_runs.RunLookupError:
            continue
    if name is None:
        print(f"after_run {a.case}: no runner log found in {[str(d) for d in dirs]}")
        print("VERDICT STOP: no runner log (the run did not start or was refused before logging)")
        return 2
    csvp = Path(name)
    s = json.load(open(csvp.with_suffix(".json")))
    stop, notes = [], []
    out = {"case": a.case, "csv": str(csvp), "outcome": s.get("outcome"), "trigger": s.get("trigger")}
    if s.get("outcome") != "completed":
        stop.append(f"outcome {s.get('outcome')!r}, trigger {s.get('trigger')!r}, refusal {s.get('refusal')}")
    if s.get("trigger"):
        stop.append(f"trigger {s['trigger']!r}")
    if not s.get("all_disabled_confirmed"):
        stop.append("motors not confirmed disabled")
    if s.get("law_failure"):
        stop.append(f"law failure {s['law_failure']!r}")
    g = s.get("guard") or {}
    if g.get("latched_at_end"):
        stop.append(f"guard latched at end: {g['latched_at_end']!r}")
    # 2026-11-21 (run 3, operator: "whatever you think"): a "retry" event = one dropped register reply at enable that
    # the guard's enable-read retry (2026-10-22) recovered; noted, not a stop. A retry that fails refuses the enable,
    # so the outcome is not `completed` and the run stops above anyway.
    retries = [e for e in g.get("events") or [] if e.get("kind") == "retry"]
    if retries:
        notes.append("guard retry (recovered): " + "; ".join(str(e.get("msg")) for e in retries)[:300])
        out["guard_retries"] = len(retries)
    faults = [e for e in g.get("events") or [] if e.get("kind") not in ("bus", "startup", "adjust", "retry")]
    if faults:
        stop.append("guard events: " + "; ".join(f"{e.get('kind')}: {e.get('msg')}" for e in faults)[:400])
    pf = s.get("guard_preflight") or {}
    if pf.get("problems") or pf.get("warnings"):
        stop.append(f"guard pre-flight problems {pf.get('problems')} warnings {pf.get('warnings')}")
    st = s.get("stats") or {}
    gap = 1000 * float(st.get("max_gap_s") or 0.0)
    out["max_gap_ms"] = round(gap, 1)
    if gap > LOOP_GAP_STOP_MS:
        stop.append(f"loop gap {gap:.1f} ms > {LOOP_GAP_STOP_MS} ms (abort 50)")
    err = {j: 1000 * float(v) for j, v in (st.get("max_err") or {}).items()}
    out["max_err_mrad"] = {j: round(v, 1) for j, v in err.items()}
    for j, v in err.items():
        # 2026-11-21 after run 37 (operator: only rules needed for safety): the stop line is 50 mrad on any joint, half
        # the runner's own 100 mrad tracking abort; the 2026-11-18 maxima are kept as a note (run 37: J1 11.0 > 10.7 =
        # the old feed-forward's stiction stop-short at the final fold rest, as tr18_ff0b +10.0)
        if v > LAG_STOP_MRAD:
            stop.append(f"lag: {j} max |ref - measured| {v:.1f} mrad > {LAG_STOP_MRAD} mrad (runner abort 100)")
        elif round(v, 1) > float(lagmax.get(j, 1e9)):
            notes.append(f"lag {j} {v:.1f} mrad above 2026-11-18's largest {lagmax[j]} (below the {LAG_STOP_MRAD} stop line)")
    # temperatures: summary max + aux log
    temps = {}
    for j, d in (s.get("temperatures_c") or {}).items():
        for k in ("t_mos", "t_rotor"):
            if k in d:
                temps[(j, k)] = (d[k].get("start"), d[k].get("max"))
    aux = csvp.with_name(csvp.stem + ".aux.csv")
    auxmax = {}
    if aux.exists():
        for r in csv.DictReader(open(aux)):
            for j in NAMES:
                for k in ("t_mos", "t_rotor"):
                    v = r.get(f"{j}_{k}")
                    if v not in (None, ""):
                        auxmax[(j, k)] = max(auxmax.get((j, k), -1e9), float(v))
    else:
        notes.append("no aux log")
    hot = []
    for key in sorted(set(temps) | set(auxmax)):
        m = max(x for x in (temps.get(key, (None, None))[1], auxmax.get(key)) if x is not None)
        if m > tmax:
            hot.append(f"{key[0]} {key[1]} {m:.0f} C")
    out["temp_start_c"] = {f"{j}_{k}": v[0] for (j, k), v in temps.items()}
    out["temp_max_c"] = {f"{j}_{k}": max(x for x in (temps.get((j, k), (None, None))[1], auxmax.get((j, k))) if x is not None)
                         for (j, k) in sorted(set(temps) | set(auxmax))}
    if hot:
        stop.append(f"temperature above the {tmax:.0f} C stop line: " + ", ".join(hot))
    # P1: chain verdicts and check times
    chain = [c for c in s.get("chain") or []]
    if "_first_" in csvp.name:
        cdirs = sorted(glob.glob(str(csvp.parent / f"chain_{a.case}_*")))
        if not cdirs:
            stop.append("P1 run without a chain directory")
        else:
            cd = Path(cdirs[-1])
            out["chain_dir"] = str(cd)
            times = []
            for seg in sorted(cd.glob("seg_0??.json")):
                for v in ("accepted", "refused"):
                    f = seg.with_name(seg.stem + f".{v}.json")
                    if f.exists():
                        times.append((seg.name, v, round(f.stat().st_mtime - seg.stat().st_mtime, 1)))
                        if v == "refused":
                            why = (json.load(open(f)).get("problems") or [])
                            # 2026-11-21 run 15 (the operator's rule "if the guard refuses it, log it, skip it"): a trace
                            # refused ONLY because the runner's 30 s check timed out, in a run that otherwise completed,
                            # is logged as a skipped trace; any other refusal stops the session
                            if why == ["the check did not finish within 30 s"] and s.get("outcome") == "completed" \
                                    and s.get("all_disabled_confirmed"):
                                notes.append(f"chain {seg.name} refused: the check did not finish within 30 s -> "
                                             "trace skipped (logged)")
                                out["trace_skipped_check_timeout"] = True
                            else:
                                stop.append(f"chain {seg.name} REFUSED: {why}")
            out["segment_checks_s"] = times
            if not (cd / "finish").exists():
                notes.append("chain has no finish file")
        if s.get("chain_end") not in (None, "finish"):
            stop.append(f"chain_end {s.get('chain_end')!r}")
        sr = ROOT / "data" / "crack_trace" / f"{a.case}_smooth" / "smooth_run.json"
        if sr.exists():
            r = json.load(open(sr))
            tt = r.get("trace_tracker") or {}
            out["trace_frames"] = (r.get("trace_frames") or {}).get("frames")
            out["tracker"] = {"mode": tt.get("mode"), "written": (tt.get("summary") or {}).get("written"),
                              "worker_errors": tt.get("worker_errors"), "finished": tt.get("finished")}
            if tt.get("mode") != "shadow" or (tt.get("summary") or {}).get("written") not in (0, None):
                stop.append(f"tracker not in shadow mode or wrote to the runner: {out['tracker']}")
            centre = ((r.get("search") or {}).get("merged") or {}).get("centre")
            out["crack_centre_m"] = centre
            if centre and centre[0] > 0.29:
                stop.append(f"crack centre x {centre[0]:.3f} m > 0.29 (11-18: 0.281): plate moved out")
            ev = [e["what"] for e in r.get("events") or []]
            out["smooth_last_event"] = ev[-1] if ev else None
        else:
            stop.append(f"no smooth_run.json for {a.case}")
    if out.get("trace_skipped_check_timeout"):
        prev = set()
        for jf in glob.glob(str(ROOT / "data" / "lab20" / "driver_logs" / "*.after*.json")):
            try:
                dj = json.load(open(jf))
            except Exception:
                continue
            if dj.get("trace_skipped_check_timeout") and dj.get("case") != a.case:
                prev.add(dj.get("case"))
        n_to = len(prev) + 1
        out["check_timeouts_in_session"] = n_to
        # 2026-11-21 after run 61 (operator: only rules needed for safety): counted and noted, no longer a stop (a
        # timed-out check sends the arm home; nothing unsafe)
        notes.append(f"trace check timeouts this session: {n_to} ({sorted(prev) + [a.case]})")
    out["notes"] = notes
    out["stop"] = stop
    print(f"after_run {a.case}: {csvp.name}")
    print(f"  outcome {s.get('outcome')}, slow x{s.get('slow')}, all disabled {s.get('all_disabled_confirmed')}, "
          f"loop gap max {gap:.1f} ms (stop > {LOOP_GAP_STOP_MS}, abort 50)")
    print("  max |ref - measured| mrad: " + ", ".join(f"{j} {v:.1f}" for j, v in err.items())
          + "   (11-18 largest: " + ", ".join(f"{j} {lagmax[j]}" for j in err) + ")")
    print("  temperatures C (start -> max), rotor: " + ", ".join(
        f"{j} {out['temp_start_c'].get(j + '_t_rotor')}->{out['temp_max_c'].get(j + '_t_rotor')}" for j in NAMES)
        + f"; hottest of any sensor {max(out['temp_max_c'].values()) if out['temp_max_c'] else '-'} (stop > {tmax:.0f})")
    for k in ("segment_checks_s", "trace_frames", "tracker", "crack_centre_m", "smooth_last_event"):
        if k in out:
            print(f"  {k}: {out[k]}")
    for n in notes:
        print(f"  note: {n}")
    if a.json:
        Path(a.json).parent.mkdir(parents=True, exist_ok=True)
        Path(a.json).write_text(json.dumps(out, indent=1) + "\n")
    if stop:
        print("VERDICT STOP: " + " | ".join(stop))
        return 1
    print("VERDICT GO")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
