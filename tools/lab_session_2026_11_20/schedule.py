"""tools/lab_session_2026_11_20/schedule.py — the run order of the 2026-11-20 session (development data).

    python3 tools/lab_session_2026_11_20/schedule.py [--write]

Blocks A-E as asked, each block's runs in a random order (numpy default_rng(SEED + block index), fixed so the order
can be rebuilt), and a reference run (C1 on P1 at slow 2) at the start, after every 15 block runs and at the end.
Case names follow 2026-11-18 (tr18_fric / tr18_ff0b / tr18_obs): tr20_<NNN>_<path>_<fric|ff0|obs>_s<slow>[_ref], NNN the
run number (fixed width, so no case name is the start of another). Feed-forward: fric = C1 = gravity model + friction
model (as tr18_fric), ff0 = gravity model + flat friction (as tr18_ff0b), obs = friction model + observer (as tr18_obs).

P1 runs are `crack_pipeline.sh smooth CASE SLOW` (search -> scan -> plan -> trace, live tracker in shadow mode);
every other run is `run-trajectory.sh data/lab20/cases/CASE.json SLOW`, where CASE.json is a byte copy of the path's
file under the case name (the runner names its log after the file: traj_CASE_<stamp>). --write writes
data/lab20/schedule.json and the case copies (never overwriting one).
"""
from __future__ import annotations

import argparse
import hashlib
import json
import shutil
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
TRAJ = ROOT / "data" / "lab20" / "trajectories"
CASES = ROOT / "data" / "lab20" / "cases"
SEED = 20261120
REF_EVERY = 15

# estimated minutes per run (the arm's part + start-up, Enter, return, the check after it): P1 from the 2026-11-18
# start times (2.7-6.2 min apart, 127-133 s of runner time each at slow 2); trajectory runs = played length + ~70 s
MIN_P1 = {3.0: 5.0, 2.0: 4.0, 1.5: 3.5, 1.0: 3.0}


def slow_tag(s: float) -> str:
    return f"s{s:g}".replace(".", "p")


def traj_minutes(path: str, slow: float) -> float:
    f = TRAJ / f"{path}.json"
    if not f.exists():
        return float("nan")
    d = json.load(open(f))
    return round(d["points"][-1]["t_s"] * slow / 60 + 70 / 60 + 2 * 8 * slow / 2 / 60, 1)


def blocks(d_items: list[str], c_speeds: list[float]) -> list[tuple[str, list[dict]]]:
    A = [dict(path=p, ff="fric", slow=2.0, purpose="repeatability") for p in ("p1", "p2", "p3") for _ in range(10)]
    B = [dict(path=p, ff=f, slow=2.0, purpose=f"feed-forward law {f}") for p in ("p1", "p2", "p3") for f in ("ff0", "obs")
         for _ in range(3)]
    C = [dict(path=p, ff="fric", slow=s, purpose=f"speed slow {s:g}") for p in ("p1", "p2") for s in c_speeds
         for _ in range(3)]
    D = [dict(path=x, ff="fric", slow=2.0, purpose="identification") for x in d_items]
    E = [dict(path="pe", ff="fric", slow=2.0, purpose="holds 2/5/10 s + restarts") for _ in range(3)]
    return [("A", A), ("B", B), ("C", C), ("D", D), ("E", E)]


def make(d_items: list[str], c_speeds: list[float]) -> list[dict]:
    runs: list[dict] = []
    n_block = 0

    def ref(where: str) -> None:
        runs.append(dict(block="ref", path="p1", ff="fric", slow=2.0, purpose=f"reference ({where})"))

    ref("start")
    for bi, (name, items) in enumerate(blocks(d_items, c_speeds)):
        rng = np.random.default_rng(SEED + bi)
        for k in rng.permutation(len(items)):
            runs.append(dict(items[k], block=name))
            n_block += 1
            if n_block % REF_EVERY == 0:
                ref(f"after {n_block} block runs")
    if runs[-1]["block"] != "ref":
        ref("end")
    else:
        runs[-1]["purpose"] = runs[-1]["purpose"] + ", end"
    for i, r in enumerate(runs, 1):
        r["n"] = i
        r["case"] = f"tr20_{i:03d}_{r['path']}_{r['ff']}_{slow_tag(r['slow'])}" + ("_ref" if r["block"] == "ref" else "")
        r["kind"] = "smooth" if r["path"] == "p1" else "trajectory"
        r["minutes"] = MIN_P1[r["slow"]] if r["path"] == "p1" else traj_minutes(r["path"], r["slow"])
        r["faster_than_11_18"] = r["slow"] < 2.0
    return runs


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--write", action="store_true")
    ap.add_argument("--d-items", nargs="*", default=None,
                    help="Block D files (data/lab20/trajectories/<name>.json), in any order, repeats allowed")
    ap.add_argument("--c-speeds", nargs="*", type=float, default=[3.0, 2.0, 1.0])
    ap.add_argument("--copy-pending", action="store_true",
                    help="copy the Block D files that were pending when schedule.json was written (writes "
                         "data/lab20/schedule_d_files.json; schedule.json itself is not rewritten)")
    a = ap.parse_args()
    if a.copy_pending:
        sch = json.load(open(ROOT / "data" / "lab20" / "schedule.json"))
        done = {}
        for r in sch["runs"]:
            if not r.get("file_pending"):
                continue
            src = TRAJ / f"{r['path']}.json"
            dst = CASES / f"{r['case']}.json"
            if not src.exists():
                print(f"run {r['n']} {r['case']}: {src.name} not built -> skipped")
                done[r["case"]] = None
                continue
            if dst.exists() and dst.read_bytes() != src.read_bytes():
                raise SystemExit(f"{dst} exists with other content")
            if not dst.exists():
                shutil.copyfile(src, dst)
            done[r["case"]] = {"file": str(dst.relative_to(ROOT)), "sha256": hashlib.sha256(dst.read_bytes()).hexdigest(),
                               "minutes": traj_minutes(r["path"], r["slow"])}
            print(f"run {r['n']} {r['case']}: {done[r['case']]}")
        out = ROOT / "data" / "lab20" / "schedule_d_files.json"
        if out.exists():
            raise SystemExit(f"{out} exists")
        out.write_text(json.dumps(done, indent=1) + "\n")
        return 0
    d_items = a.d_items if a.d_items is not None else sorted(p.stem for p in TRAJ.glob("d_*.json"))
    runs = make(d_items, a.c_speeds)
    total = 0.0
    cum = []
    for r in runs:
        total += r["minutes"] if r["minutes"] == r["minutes"] else 0.0
        cum.append(total)
        r["cum_minutes"] = round(total, 1)
    print("| # | Case | Block | Path | Feed-forward | Slow | Purpose | Est. min | Cum. h |")
    print("|---|---|---|---|---|---|---|---|---|")
    for r in runs:
        print(f"| {r['n']} | `{r['case']}` | {r['block']} | {r['path'].upper()} | {r['ff']} | {r['slow']:g}"
              f"{' **(faster: needs your yes)**' if r['faster_than_11_18'] else ''} | {r['purpose']} | {r['minutes']} | "
              f"{r['cum_minutes'] / 60:.1f} |")
    by = {}
    for r in runs:
        by.setdefault(r["block"], [0, 0.0])
        by[r["block"]][0] += 1
        by[r["block"]][1] += r["minutes"] if r["minutes"] == r["minutes"] else 0.0
    print("\nper block: " + ", ".join(f"{b} {n} runs {m:.0f} min" for b, (n, m) in by.items())
          + f"; total {len(runs)} runs, {total:.0f} min ({total / 60:.1f} h) without cool-down pauses")
    if a.write:
        CASES.mkdir(parents=True, exist_ok=True)
        for r in runs:
            if r["kind"] != "trajectory":
                continue
            src = TRAJ / f"{r['path']}.json"
            dst = CASES / f"{r['case']}.json"
            if not src.exists():
                if r["block"] == "D":           # Block D files still being built: copied later (--copy-pending)
                    r["file_pending"] = True
                    continue
                raise SystemExit(f"missing {src}")
            if dst.exists():
                if dst.read_bytes() != src.read_bytes():
                    raise SystemExit(f"{dst} exists with other content: nothing is overwritten")
            else:
                shutil.copyfile(src, dst)
            r["file"] = str(dst.relative_to(ROOT))
            r["sha256"] = hashlib.sha256(dst.read_bytes()).hexdigest()
        out = ROOT / "data" / "lab20" / "schedule.json"
        if out.exists():
            raise SystemExit(f"{out} exists: move it away first (nothing is overwritten in place)")
        out.write_text(json.dumps({"seed": SEED, "ref_every": REF_EVERY, "c_speeds": a.c_speeds, "d_items": d_items,
                                   "runs": runs}, indent=1) + "\n")
        print(f"-> {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
