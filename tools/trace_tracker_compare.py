#!/usr/bin/env python3
"""tools/trace_tracker_compare.py — fingertip-to-crack offsets of groups of recorded trace runs, side by side.

Reads the outputs of tools/trace_tracker_eval.py: a trace_tracker_eval.json and, next to it, the per-case
<case>_frames.json it wrote (the frames are what the statistics are pooled from, so medians and percentiles are exact).
A group is LABEL=EVAL_JSON:CASE[,CASE...]; its cases are pooled frame by frame. Offsets are as in the eval JSON:
mm, signed, positive cross-track = fingertip LEFT of the crack looking along travel, height = fingertip height above
the crack plane minus the case's planned hover height (so 0 = at the planned hover; the two cases need not share a
hover). Frames: only those ON THE TRACE; truth = the plate registered in the frame. "encoder part" = FK(measured)
- FK(reference) of the tip; "rest (bias)" = true offset - encoder part. Population sd (ddof 0) like the eval tool.
No significance testing: with one or two runs per group these are descriptive numbers, read them with the frame
counts.

    ./env.sh python tools/trace_tracker_compare.py \\
        --a baseline=evidence/perception/trace-tracker-2026-11-17/trace_tracker_eval.json:spec06,spec07 \\
        --b friction=/tmp/new/trace_tracker_eval.json:spec08 --out /tmp/compare
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import numpy as np

AXES = ("cross_track", "height")
# (key, label) in print order
ROWS = (("on_trace", "frames on the trace"), ("with_truth", "frames with truth"),
        ("true_mean", "true offset mean"), ("true_sd", "true offset sd"), ("true_rms", "true offset rms"),
        ("true_median_abs", "true offset median |.|"), ("true_p95_abs", "true offset p95 |.|"),
        ("joint_rms", "encoder part rms"), ("rest_mean", "rest (bias) mean"), ("rest_sd", "rest (bias) sd"),
        ("var_explained_by_joint", "variance explained by encoder part"),
        ("meas_frames", "frames with measurement and truth"), ("meas_rms_vs_truth", "measurement rms vs truth"))
INT_KEYS = {"on_trace", "with_truth", "meas_frames"}


class CompareError(Exception):
    pass


def parse_group(text: str) -> tuple[str, Path, list[str]]:
    try:
        label, rest = text.split("=", 1)
        path, cases = rest.rsplit(":", 1)
    except ValueError:
        raise CompareError(f"group {text!r}: expected LABEL=EVAL_JSON:CASE[,CASE...]") from None
    names = [c.strip() for c in cases.split(",") if c.strip()]
    names = [c[: -len("_smooth")] if c.endswith("_smooth") else c for c in names]
    if not label or not path or not names:
        raise CompareError(f"group {text!r}: expected LABEL=EVAL_JSON:CASE[,CASE...]")
    if len(set(names)) != len(names):
        raise CompareError(f"group {label!r}: a case is listed twice")
    return label, Path(path), names


def load_case(eval_json: Path, case: str) -> dict:
    """Per-axis arrays of the on-trace frames of one case: true, joint, meas (NaN where missing)."""
    if not eval_json.is_file():
        raise CompareError(f"{eval_json}: no such file")
    rep = json.loads(eval_json.read_text())
    if case not in rep.get("cases", {}):
        raise CompareError(f"case {case!r} is not in {eval_json} (it has: {', '.join(sorted(rep.get('cases', {}))) or 'none'})")
    fj = eval_json.parent / f"{case}_frames.json"
    if not fj.is_file():
        raise CompareError(f"case {case!r}: {fj} is missing (the eval tool writes it next to trace_tracker_eval.json)")
    res = json.loads(fj.read_text())
    rows = [r for r in res["rows"] if r.get("on_trace")]
    want = rep["cases"][case].get("measurement_accuracy", {}).get("on_trace_frames")
    if want is not None and want != len(rows):
        raise CompareError(f"case {case!r}: {fj.name} has {len(rows)} on-trace frames but the eval JSON says {want}")
    hv = float(res["hover_target_mm"])

    def col(key: str, sub: float = 0.0) -> np.ndarray:
        return np.array([np.nan if r.get(key) is None else float(r[key]) - sub for r in rows])

    return {"true": np.stack([col("c_true"), col("h_true", hv)], 1), "joint": np.stack([col("c_joint"), col("h_joint")], 1),
            "meas": np.stack([col("c_meas"), col("h_meas", hv)], 1)}


def r(x, k=2):
    return None if x is None or not np.isfinite(x) else round(float(x), k)


def group_stats(parts: list[dict]) -> dict:
    out = {}
    for a, axis in enumerate(AXES):
        y = np.concatenate([p["true"][:, a] for p in parts])
        j = np.concatenate([p["joint"][:, a] for p in parts])
        m = np.concatenate([p["meas"][:, a] for p in parts])
        yt = y[np.isfinite(y)]
        ok = np.isfinite(y) & np.isfinite(j)
        b = y[ok] - j[ok]
        both = np.isfinite(y) & np.isfinite(m)
        s = {"on_trace": int(len(y)), "with_truth": int(len(yt))}
        if len(yt):
            s |= {"true_mean": r(yt.mean()), "true_sd": r(yt.std()), "true_rms": r(np.sqrt(np.mean(yt ** 2))),
                  "true_median_abs": r(np.median(np.abs(yt))), "true_p95_abs": r(np.percentile(np.abs(yt), 95))}
        if ok.any():
            vy = float(np.var(y[ok]))
            s |= {"joint_rms": r(np.sqrt(np.mean(j[ok] ** 2))), "rest_mean": r(b.mean()), "rest_sd": r(b.std()),
                  "var_explained_by_joint": r(1.0 - float(np.var(b)) / vy) if vy > 0 else None}
        s["meas_frames"] = int(both.sum())
        if both.any():
            s["meas_rms_vs_truth"] = r(np.sqrt(np.mean((m[both] - y[both]) ** 2)))
        out[axis] = s
    return out


def compare(group_specs: list[str]) -> dict:
    if len(group_specs) < 2:
        raise CompareError("need at least two groups (--a and --b)")
    groups = {}
    for text in group_specs:
        label, path, cases = parse_group(text)
        if label in groups:
            raise CompareError(f"label {label!r} used twice")
        groups[label] = {"eval_json": str(path), "cases": cases,
                         "stats": group_stats([load_case(path, c) for c in cases])}
    return {"convention": "mm; positive cross-track = fingertip left of the crack looking along travel; height = "
            "fingertip height above the crack plane minus the case's planned hover; frames on the trace only",
            "groups": groups}


def fmt(v) -> str:
    return "-" if v is None else (f"{v:d}" if isinstance(v, int) else f"{v:.2f}")


def tables(res: dict) -> str:
    labels = list(res["groups"])
    lines = [res["convention"], ""]
    lines += [f"{lab}: {', '.join(g['cases'])}  ({g['eval_json']})" for lab, g in res["groups"].items()] + [""]
    for axis in AXES:
        lines += [f"{axis} (mm)", "", "| quantity | " + " | ".join(labels) + " |", "|---|" + "---:|" * len(labels)]
        for key, name in ROWS:
            lines.append(f"| {name} | " + " | ".join(fmt(res["groups"][lab]["stats"][axis].get(key)) for lab in labels) + " |")
        lines.append("")
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0], epilog=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    for flag in ("--a", "--b", "--c", "--d"):
        p.add_argument(flag, dest="groups", action="append", metavar="LABEL=JSON:CASES",
                       help="a group of cases (flags may be repeated or mixed, order kept)")
    p.add_argument("--out", type=Path, default=None, help="folder for trace_tracker_compare.md / .json")
    a = p.parse_args(argv)
    try:
        res = compare(a.groups or [])
    except CompareError as exc:
        print(f"error: {exc}", file=sys.stderr)
        return 2
    text = tables(res)
    print(text)
    if a.out:
        a.out.mkdir(parents=True, exist_ok=True)
        (a.out / "trace_tracker_compare.md").write_text("# Trace tracker: group comparison\n\n" + text + "\n")
        (a.out / "trace_tracker_compare.json").write_text(json.dumps(res, indent=1) + "\n")
        print(f"-> {a.out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
