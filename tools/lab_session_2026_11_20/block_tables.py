"""tools/lab_session_2026_11_20/block_tables.py — gripper error per run, one table per block, for the 2026-11-20 lab
session (run 2026-11-21). OFFLINE: reads the runner's logs only. Development data, not the held-out test set.

Gripper error = |FK(measured joints) - FK(reference joints)|, mm (tools/control_research/kin.tip, as
ab_compare.py): joint tracking only, not calibration. Per run, rms / max over:

  P1           the trace window (the crack itself, stop to stop) of the trace segment: ab_compare.trace_summary, the
               function behind `ab_compare.py --trace` (2026-11-18's numbers). A run whose trace was refused has none.
  P2, P3, PE   the legs of the path (first leg's start to the last leg's end, the holds between them included), from
               the file's lab20_path.pieces times x slow inside the run's `trajectory` segment: the part that
               corresponds to P1's trace window (not the runner's approach / return, not the 4 cm approach / retract).
  D            the whole `trajectory` segment (the file starts and ends at the fold).
Also per run: height rms (z part) and J2 / J3 rms (mrad) in the same window.

Block A: per path the mean, sample sd, min and max of the per-run rms and max over its repeats.

    python3 tools/lab_session_2026_11_20/block_tables.py [--out-md FILE] [--out-json FILE]
"""
from __future__ import annotations

import argparse
import contextlib
import hashlib
import io
import json
import os
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools" / "control_research"))
import ab_compare as ab  # noqa: E402
import kin  # noqa: E402
from load import load  # noqa: E402

JA = ab.JA


def quiet(fn, *a, **k):
    with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
        return fn(*a, **k)


def window_stats(d, sl) -> dict:
    dd = (kin.tip({j: d[j + "_pos"][sl] for j in JA}) - kin.tip({j: d[j + "_ref"][sl] for j in JA})) * 1e3
    nn = np.linalg.norm(dd, axis=1)
    e = {j: (d[j + "_ref"][sl] - d[j + "_pos"][sl]) * 1e3 for j in ("j2", "j3")}
    return {"rms": float(np.sqrt(np.mean(nn ** 2))), "max": float(nn.max()),
            "height_rms": float(np.sqrt(np.mean(dd[:, 2] ** 2))),
            "j2_rms": float(np.sqrt(np.mean(e["j2"] ** 2))), "j3_rms": float(np.sqrt(np.mean(e["j3"] ** 2))),
            "n": int(len(nn))}


def traj_run(csv_path: str, file_doc: dict | None) -> dict:
    d = quiet(load, csv_path)
    s = d["summary"]
    kinds = [k for k, _ in s["path_kinds"]]
    ki = kinds.index("trajectory")
    idx = np.nonzero((d["mode"] == "path") & (d["seg"] == ki))[0]
    if len(idx) == 0:
        raise ValueError("no trajectory rows")
    a, b = idx[0], idx[-1] + 1
    slow = float(s.get("slow", 1.0))
    pieces = (file_doc or {}).get("lab20_path", {}).get("pieces")
    if pieces:
        legs = [p for p in pieces if p["piece"].startswith("leg")]
        t0, t1 = legs[0]["start_s"] * slow, legs[-1]["end_s"] * slow
        tb = d["t"][a:b] - d["t"][a]
        i0, i1 = (a + int(x) for x in np.searchsorted(tb, [t0, t1]))
        if d["t"][b - 1] - d["t"][a] < t1 - 0.5:        # the run ended before the last leg (abort)
            i1 = b
        sl = slice(i0, i1)
        win = "legs"
    else:
        sl, win = slice(a, b), "trajectory"
    return window_stats(d, sl) | {"window": win, "window_s": round(float(d["t"][sl][-1] - d["t"][sl][0]), 1)}


def seg_file_offline(csv_path: str) -> str | None:
    """The trace segment file of a P1 run when the summary's absolute path (the lab machine's runs/chain_*/) is absent
    on this machine: the same chain_* folder beside the real log (evidence/.../runner_logs/), else beside the link.
    None = use the summary's path as before. A found file whose sha256 differs from the summary's is an error.
    Added 2026-11-21 (sim2real Phase 0) so the tables reproduce from the repo's evidence alone."""
    try:
        s = json.load(open(csv_path[:-4] + ".json"))
    except (OSError, ValueError):
        return None
    acc = [c for c in (s.get("chain") or []) if not c.get("problems")]
    ks = [i for i, c in enumerate(acc) if c.get("purpose") == "crack_task"]
    if not ks or not acc[ks[-1]].get("file") or os.path.exists(acc[ks[-1]]["file"]):
        return None
    f = acc[ks[-1]]["file"]
    tail = os.path.join(os.path.basename(os.path.dirname(f)), os.path.basename(f))
    want = acc[ks[-1]].get("sha256")
    for base in (os.path.dirname(os.path.realpath(csv_path)), os.path.dirname(os.path.abspath(csv_path))):
        cand = os.path.join(base, tail)
        if os.path.exists(cand):
            if want and hashlib.sha256(open(cand, "rb").read()).hexdigest() != want:
                raise ValueError(f"{cand}: sha256 differs from the run summary's segment")
            return cand
    return None


def p1_run(csv_path: str) -> dict:
    o = quiet(ab.trace_summary, csv_path, seg_file_offline(csv_path))
    g = o["gripper_mm"]
    return {"rms": g["rms"], "max": g["max"], "height_rms": g["height_rms"], "j2_rms": o["joints"]["j2"]["rms"],
            "j3_rms": o["joints"]["j3"]["rms"], "window": "trace", "window_s": round(o["window_s"][1] - o["window_s"][0], 1)}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--runs-dir", default=str(Path.home() / "rebot_setup" / "runs"))
    ap.add_argument("--lab20", default=str(ROOT / "data" / "lab20"))
    ap.add_argument("--out-md", default=None)
    ap.add_argument("--out-json", default=None)
    a = ap.parse_args()
    lab = Path(a.lab20)
    rows = json.load(open(lab / "analysis" / "session_runs.json"))
    res = []
    for r in rows:
        x = {k: r[k] for k in ("n", "case", "block", "path", "ff", "slow", "status")}
        if r["status"] in ("skipped", "not run") or not r.get("runner_log"):
            res.append(x)
            continue
        csvp = os.path.join(a.runs_dir, r["runner_log"])
        try:
            if r["path"] == "p1":
                if r.get("trace_check_verdict") != "accepted":
                    x["no_trace"] = "trace refused (30 s check)"
                else:
                    x |= p1_run(csvp)
            else:
                f = lab / "cases" / f"{r['case']}.json"
                x |= traj_run(csvp, json.load(open(f)) if f.exists() else None)
        except Exception as e:      # reported in the table, never hidden
            x["error"] = f"{type(e).__name__}: {e}"
        res.append(x)
    out = []
    P = out.append
    P("Gripper error (FK of measured - FK of reference joints, mm), per run. P1: the trace window; P2 / P3 / PE: the "
      "legs of the path; D: the whole trajectory. Encoders only (joint tracking, not calibration).")
    titles = {"check": "Placement check", "ref": "Reference runs (C1 on P1, slow 2)", "A": "Block A: repeatability (C1, slow 2)",
              "B": "Block B: other feed-forward laws (slow 2)", "C": "Block C: speed (C1)", "D": "Block D: identification (C1, slow 2)",
              "E": "Block E: holds (C1, slow 2)"}
    for b in ("check", "ref", "A", "B", "C", "D", "E"):
        P("")
        P(f"### {titles[b]}")
        P("")
        P("| # | Case | Path | FF | Slow | Gripper error rms / max (mm) | Height rms (mm) | J2 / J3 rms (mrad) | Window (s) | Note |")
        P("|---|---|---|---|---|---|---|---|---|---|")
        for x in res:
            if x["block"] != b:
                continue
            if "rms" in x:
                note = "aborted run: up to the abort" if x["status"] != "completed" else ""
                P(f"| {x['n']} | `{x['case']}` | {x['path'].upper()} | {x['ff']} | {x['slow']:g} | {x['rms']:.2f} / {x['max']:.2f} | "
                  f"{x['height_rms']:.2f} | {x['j2_rms']:.1f} / {x['j3_rms']:.1f} | {x['window']} {x['window_s']} | {note} |")
            else:
                P(f"| {x['n']} | `{x['case']}` | {x['path'].upper()} | {x['ff']} | {x['slow']:g} | - | - | - | - | "
                  f"{x.get('no_trace') or x.get('error') or x['status']} |")
        if b in ("A", "B", "C", "ref"):
            groups = {}
            for x in res:
                if x["block"] == b and "rms" in x:
                    groups.setdefault((x["path"], x["ff"], x["slow"]), []).append(x)
            P("")
            P("| Path | FF | Slow | Runs | rms: mean | sd | min | max | max: mean | sd | min | max |")
            P("|---|---|---|---|---|---|---|---|---|---|---|---|")
            for (p, f, s), g in sorted(groups.items()):
                r_ = np.array([x["rms"] for x in g]); m_ = np.array([x["max"] for x in g])
                sd = lambda v: (f"{v.std(ddof=1):.2f}" if len(v) > 1 else "-")
                P(f"| {p.upper()} | {f} | {s:g} | {len(g)} | {r_.mean():.2f} | {sd(r_)} | {r_.min():.2f} | {r_.max():.2f} | "
                  f"{m_.mean():.2f} | {sd(m_)} | {m_.min():.2f} | {m_.max():.2f} |")
            P("")
            P("(sd = sample standard deviation over the runs of that row; mm.)")
    txt = "\n".join(out) + "\n"
    sys.stdout.write(txt)
    if a.out_md:
        Path(a.out_md).write_text(txt)
    if a.out_json:
        Path(a.out_json).write_text(json.dumps(res, indent=1) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
