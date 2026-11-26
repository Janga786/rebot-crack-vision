"""tools/lab_session_2026_11_20/cross_track_table.py — the camera's view of the P1 traces of the 2026-11-20 lab session:
one row per traced P1 run from tools/trace_accuracy.py's output (data/lab20/analysis/acc_<case>/trace_accuracy.json,
made with `trace_accuracy.py --frames acc_<case>/trace_frames`, a link to the run's own frames).

Per run, on the frames at hover (the trace itself): frames registered, cross-track distance of the fingertip to the
true crack centreline (unsigned: median / p95 / max, mm), height above the plate top (min / median, mm). Then per
group (block, feed-forward, slow): the mean, sample sd, min and max of the per-run medians. Camera only: no forward
kinematics and no camera-to-arm calibration enter (see trace_accuracy.py); the fingertip point is the camera-side edge
of the closed finger. Development data, not the held-out test set.

    python3 tools/lab_session_2026_11_20/cross_track_table.py [--out-md FILE] [--out-json FILE]
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--analysis", default=str(ROOT / "data" / "lab20" / "analysis"))
    ap.add_argument("--out-md", default=None)
    ap.add_argument("--out-json", default=None)
    a = ap.parse_args()
    A = Path(a.analysis)
    runs = [r for r in json.load(open(A / "session_runs.json")) if r["path"] == "p1"]
    rows, out = [], []
    P = out.append
    P("Camera cross-track of the P1 traces (`tools/trace_accuracy.py`, frames at hover = the trace itself), mm.")
    P("")
    P("| # | Case | Block | FF | Slow | Frames registered / recorded | At hover | Cross-track median / p95 / max | Height above the plate min / median | Note |")
    P("|---|---|---|---|---|---|---|---|---|---|")
    for r in runs:
        f = A / f"acc_{r['case']}" / "trace_accuracy.json"
        if r["status"] in ("skipped", "not run"):
            P(f"| {r['n']} | `{r['case']}` | {r['block']} | {r['ff']} | {r['slow']:g} | - | - | - | - | {r['status']} |")
            continue
        if not f.exists():
            why = "trace refused (30 s check): no trace frames" if r.get("trace_check_verdict") != "accepted" else "no trace_accuracy.json"
            P(f"| {r['n']} | `{r['case']}` | {r['block']} | {r['ff']} | {r['slow']:g} | - | - | - | - | {why} |")
            continue
        s = json.load(open(f))["summary"]
        h = s.get("at_hover") or {}
        if not h.get("frames"):
            P(f"| {r['n']} | `{r['case']}` | {r['block']} | {r['ff']} | {r['slow']:g} | {s['registered']} / {s['frames']} | 0 | - | - | no frame at hover registered |")
            continue
        c, z = h["cross_track_mm"], h["height_above_top_mm"]
        rows.append({"n": r["n"], "case": r["case"], "block": r["block"], "ff": r["ff"], "slow": r["slow"],
                     "frames": s["frames"], "registered": s["registered"], "at_hover": h["frames"],
                     "ct_median": c["median"], "ct_p95": c["p95"], "ct_max": c["max"], "h_min": z["min"], "h_median": z["median"]})
        P(f"| {r['n']} | `{r['case']}` | {r['block']} | {r['ff']} | {r['slow']:g} | {s['registered']} / {s['frames']} | {h['frames']} | "
          f"{c['median']:.2f} / {c['p95']:.2f} / {c['max']:.2f} | {z['min']:.1f} / {z['median']:.1f} | |")
    P("")
    P("| Group | Runs | Cross-track median: mean | sd | min | max | Height median: mean | sd |")
    P("|---|---|---|---|---|---|---|---|")
    groups: dict = {}
    for x in rows:
        key = ("A + ref + check" if x["block"] in ("A", "ref", "check") else x["block"], x["ff"], x["slow"])
        groups.setdefault(key, []).append(x)
        if x["block"] == "A":
            groups.setdefault(("A only", x["ff"], x["slow"]), []).append(x)
    for (b, f, s), g in sorted(groups.items(), key=lambda kv: (kv[0][0], kv[0][1], kv[0][2])):
        m = np.array([x["ct_median"] for x in g]); hz = np.array([x["h_median"] for x in g])
        sd = lambda v: (f"{v.std(ddof=1):.2f}" if len(v) > 1 else "-")
        P(f"| {b}, {f}, slow {s:g} | {len(g)} | {m.mean():.2f} | {sd(m)} | {m.min():.2f} | {m.max():.2f} | {hz.mean():.1f} | {sd(hz)} |")
    P("")
    P("(sd = sample standard deviation of the per-run medians; each P1 run re-detects the crack and re-plans the trace, "
      "so this spread includes the plan.)")
    txt = "\n".join(out) + "\n"
    sys.stdout.write(txt)
    if a.out_md:
        Path(a.out_md).write_text(txt)
    if a.out_json:
        Path(a.out_json).write_text(json.dumps(rows, indent=1) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
