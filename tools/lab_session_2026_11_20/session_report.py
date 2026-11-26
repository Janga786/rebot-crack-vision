"""tools/lab_session_2026_11_20/session_report.py — what ran in the 2026-11-20 lab session (run on the arm 2026-11-21),
one row per run of data/lab20/schedule.json plus the placement-check run, from the saved files only:

  data/lab20/driver_logs/<case>.after*.json   after_run.py's verdict file (the newest version: .after_v2 over .after)
  ~/rebot_setup/runs/traj_<case>[_first]_<stamp>.csv / .json   the runner's 200 Hz log (peak |torque| per joint) and summary
  data/lab20/skipped_runs.json                the runs skipped and why

    python3 tools/lab_session_2026_11_20/session_report.py [--runs-dir DIR] [--out-md FILE] [--out-json FILE]

--runs-dir: where the runner logs are (default ~/rebot_setup/runs; the evidence copy works too). Prints the tables
(one per block) and the session totals. Development data, not the held-out test set.
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import os
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DL = ROOT / "data" / "lab20" / "driver_logs"
J = [f"j{i}" for i in range(1, 7)]


def newest_after(case: str, dl: Path) -> dict | None:
    fs = sorted(glob.glob(str(dl / f"{case}.after*.json")))
    if not fs:
        return None
    v2 = [f for f in fs if f.endswith("_v2.json")]
    return json.load(open(v2[-1] if v2 else fs[-1]))


def peak_torque(csv_path: Path) -> dict:
    pk = {j: 0.0 for j in J}
    with open(csv_path) as fh:
        for r in csv.DictReader(fh):
            for j in J:
                v = abs(float(r[f"{j}_torq"]))
                if v > pk[j]:
                    pk[j] = v
    return {j: round(v, 2) for j, v in pk.items()}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs-dir", default=str(Path.home() / "rebot_setup" / "runs"))
    ap.add_argument("--driver-logs", default=str(DL))
    ap.add_argument("--lab20", default=str(ROOT / "data" / "lab20"))
    ap.add_argument("--out-md", default=None)
    ap.add_argument("--out-json", default=None)
    a = ap.parse_args()
    lab, dl, rd = Path(a.lab20), Path(a.driver_logs), Path(a.runs_dir)
    sched = json.load(open(lab / "schedule.json"))["runs"]
    skipped = json.load(open(lab / "skipped_runs.json"))
    runs = [dict(n=0, case="tr20_000_p1_fric_s2_check", block="check", path="p1", ff="fric", slow=2.0,
                 purpose="plate placement check (extra run)")] + sched
    rows = []
    for r in runs:
        row = {k: r[k] for k in ("n", "case", "block", "path", "ff", "slow", "purpose")}
        if str(r["n"]) in skipped:
            row |= {"status": "skipped", "why": skipped[str(r["n"])]}
            rows.append(row)
            continue
        af = newest_after(r["case"], dl)
        if af is None:
            row |= {"status": "not run"}
            rows.append(row)
            continue
        cs = sorted(c for c in glob.glob(str(rd / f"traj_{r['case']}*.csv")) if not c.endswith((".aux.csv", ".tc.csv")))
        row |= {"status": af.get("outcome"), "runner_log": os.path.basename(cs[-1]) if cs else None,
                "max_gap_ms": af.get("max_gap_ms"), "max_err_mrad": af.get("max_err_mrad"),
                "temp_max_c": max(af["temp_max_c"].values()) if af.get("temp_max_c") else None,
                "j3_rotor_c": [af.get("temp_start_c", {}).get("j3_t_rotor"), af.get("temp_max_c", {}).get("j3_t_rotor")],
                "guard_retries": af.get("guard_retries", 0), "notes": af.get("notes") or [], "stop": af.get("stop") or [],
                "trace_frames": af.get("trace_frames"), "crack_centre_m": af.get("crack_centre_m"),
                "trace_skipped_check_timeout": bool(af.get("trace_skipped_check_timeout")),
                "trace_check_s": next((s for (seg, v, s) in af.get("segment_checks_s", []) if seg == "seg_004.json"), None),
                "trace_check_verdict": next((v for (seg, v, s) in af.get("segment_checks_s", []) if seg == "seg_004.json"), None)}
        if cs:
            row["peak_torque_nm"] = peak_torque(Path(cs[-1]))
            sj = json.load(open(cs[-1][:-4] + ".json"))
            row["trigger"] = sj.get("trigger")
            ev = [e for e in (sj.get("guard") or {}).get("events") or [] if e.get("kind") == "retry"]
            row["guard_retries"] = len(ev)
        rows.append(row)
    out = []
    P = out.append
    ran = [x for x in rows if x["status"] not in ("skipped", "not run")]
    comp = [x for x in ran if x["status"] == "completed"]
    P(f"runs in the table: {len(rows)} (the placement check + {len(sched)} scheduled); run on the arm: {len(ran)}; "
      f"completed: {len(comp)}; aborted: {len(ran) - len(comp)}; skipped: {sum(x['status'] == 'skipped' for x in rows)}; "
      f"not run: {sum(x['status'] == 'not run' for x in rows)}")
    if ran:
        g = max(ran, key=lambda x: x["max_gap_ms"] or 0)
        t = max(ran, key=lambda x: x["temp_max_c"] or 0)
        P(f"largest loop gap: {g['max_gap_ms']} ms (run {g['n']} {g['case']}); hottest motor reading: {t['temp_max_c']:.0f} C "
          f"(run {t['n']} {t['case']})")
        for j in J:
            m = max(ran, key=lambda x: (x.get("max_err_mrad") or {}).get(j, 0))
            q = max((x for x in ran if x.get("peak_torque_nm")), key=lambda x: x["peak_torque_nm"][j])
            P(f"  {j}: largest |ref - measured| {m['max_err_mrad'][j]} mrad (run {m['n']}); peak |torque| "
              f"{q['peak_torque_nm'][j]} N m (run {q['n']})")
        P(f"recovered enable-read retries: {sum(x.get('guard_retries', 0) for x in ran)} in "
          f"{sum(1 for x in ran if x.get('guard_retries'))} runs")
        p1 = [x for x in ran if x["path"] == "p1"]
        acc = [x["trace_check_s"] for x in p1 if x.get("trace_check_verdict") == "accepted"]
        P(f"P1 runs: {len(p1)}; traces accepted {len(acc)} (check {min(acc)}-{max(acc)} s of 30), refused on the 30 s check: "
          f"{[x['n'] for x in p1 if x.get('trace_skipped_check_timeout')]}")
    for b, title in (("check", "Placement check"), ("ref", "Reference runs (C1 on P1, slow 2)"), ("A", "Block A: repeatability"),
                     ("B", "Block B: other feed-forward laws"), ("C", "Block C: speed"), ("D", "Block D: identification"),
                     ("E", "Block E: holds")):
        P("")
        P(f"### {title}")
        P("")
        P("| # | Case | Path | FF | Slow | Outcome | Loop gap ms | Largest lag mrad (J1-J4) | Peak torque N m (J1-J4) | J3 rotor C start->max | Trace check s | Notes |")
        P("|---|---|---|---|---|---|---|---|---|---|---|---|")
        for x in rows:
            if x["block"] != b:
                continue
            if x["status"] in ("skipped", "not run"):
                why = x.get("why", "session paused after run 76 (the gravity survey's abort)")
                P(f"| {x['n']} | `{x['case']}` | {x['path'].upper()} | {x['ff']} | {x['slow']:g} | **{x['status']}** | | | | | | "
                  f"{why.split(': ', 1)[-1][:220]} |")
                continue
            e, q = x["max_err_mrad"], x.get("peak_torque_nm") or {}
            notes = []
            if x.get("trigger"):
                notes.append(f"abort: {x['trigger'].get('detail')}")
            if x["trace_skipped_check_timeout"]:
                notes.append("trace refused: check > 30 s (arm went home)")
            if x.get("guard_retries"):
                notes.append(f"{x['guard_retries']} enable-read retry (recovered)")
            notes += [n for n in x["notes"] if n.startswith("lag ")]
            tc = "" if x["trace_check_s"] is None else f"{x['trace_check_s']} ({x['trace_check_verdict']})"
            P(f"| {x['n']} | `{x['case']}` | {x['path'].upper()} | {x['ff']} | {x['slow']:g} | {x['status']} | {x['max_gap_ms']} | "
              f"{' / '.join(str(e.get(j)) for j in J[:4])} | {' / '.join(str(q.get(j, '')) for j in J[:4])} | "
              f"{x['j3_rotor_c'][0]:.0f} -> {x['j3_rotor_c'][1]:.0f} | {tc} | {'; '.join(notes)} |")
    txt = "\n".join(out) + "\n"
    print(txt)
    if a.out_md:
        Path(a.out_md).write_text(txt)
    if a.out_json:
        Path(a.out_json).write_text(json.dumps(rows, indent=1) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
