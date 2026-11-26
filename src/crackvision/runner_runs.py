"""crackvision.runner_runs — find one run log of the runner (~/rebot_setup/demo_move.py) by name. Standard library only:
tools/control_research/load.py (run with the system python3) imports it too.

The runner writes, per run, `<base>_<UTC stamp>[_SIM].csv` (the 200 Hz log), `.json` (its summary) and, since
2026-11-17, `<run>.aux.csv` (motor temperatures) and, with --trace-correction (2026-11-18), `<run>.tc.csv`. The two
side files end in `.csv` too, so a plain `glob(name + "*.csv")` finds them, and `[-1]` of an unsorted glob is any
of them (2026-11-18 audit: `ab_compare.py --trace traj_tr18_ff0_first` read an aux file and crashed;
`ab_compare.py traj_box` could silently read an older run). Here a name resolves to exactly one MAIN log: side files
are ignored, the newest run is chosen by the UTC stamp in its name (file time only when no stamp), and a name that
fits two different runs (two bases, or two files with the same stamp) is an error that lists them.

The runner folder is $REBOT_RUNNER if set (as scripts/crack_pipeline.sh), else ~/rebot_setup; real runs are in
runs/, simulated ones (`_SIM`) in runs_sim/.
"""

from __future__ import annotations

import os
import re
import sys
from pathlib import Path
from typing import Callable, Iterable

SIDE_SUFFIXES = (".aux.csv", ".tc.csv")
_STAMP = re.compile(r"_(\d{8}T\d{6}Z)(_SIM)?$")


class RunLookupError(LookupError):
    """No run log, or more than one run, fits the name."""


def runner_root() -> Path:
    return Path(os.environ.get("REBOT_RUNNER") or Path.home() / "rebot_setup")


def runs_dirs(sim: bool | None = False, root: Path | None = None) -> list[Path]:
    """runs/ (sim False), runs_sim/ (sim True) or both, real first (sim None)."""
    r = Path(root) if root is not None else runner_root()
    return {False: [r / "runs"], True: [r / "runs_sim"], None: [r / "runs", r / "runs_sim"]}[sim]


def is_side_file(p: Path | str) -> bool:
    return str(p).endswith(SIDE_SUFFIXES)


def is_main_csv(p: Path | str) -> bool:
    return str(p).endswith(".csv") and not is_side_file(p)


def split_run_name(p: Path | str) -> tuple[str, str | None, bool]:
    """(base, UTC stamp or None, simulated) of a main log: traj_box_20261118T150000Z_SIM.csv -> (traj_box,
    20261118T150000Z, True)."""
    stem = Path(p).name
    stem = stem[:-4] if stem.endswith(".csv") else stem
    m = _STAMP.search(stem)
    if not m:
        return stem, None, False
    return stem[: m.start()], m.group(1), bool(m.group(2))


def side_file(main_csv: Path | str, kind: str) -> Path:
    """<run>.aux.csv / <run>.tc.csv / <run>.json next to a main log."""
    p = Path(main_csv)
    return p.with_name(p.name[:-4] + (".json" if kind == "json" else f".{kind}.csv"))


def _stderr(msg: str) -> None:
    print(msg, file=sys.stderr, flush=True)


def find_run_csv(name: str | os.PathLike, dirs: Iterable[Path] | None = None, *, contains: bool = False,
                 real_only: bool = False, log: Callable[[str], None] | None = _stderr) -> Path:
    """The main log `name` stands for.

    - an existing file: itself (a side file is refused: give the run's main .csv);
    - else, in `dirs` (default: runs/ of the runner folder): every main log whose name starts with `name`
      (contains=True: `traj_*<name>*`, arm_run_summary's case lookup); real_only drops `_SIM` logs. If they belong to
      more than one base (the name without stamp), the base equal to `name` (contains: the base holding `name` as a
      whole `_`-separated part) is taken if there is exactly one such; otherwise the name is ambiguous. Of that
      base's logs the newest by UTC stamp (file time for logs without a stamp); two with the same stamp = ambiguous.
    Raises RunLookupError with a message for the operator; `log` gets one line naming the file chosen."""
    s = os.fspath(name)
    p = Path(s).expanduser()
    if p.is_file():
        if is_side_file(p):
            raise RunLookupError(f"{p} is a side file of a run (motor temperatures / trace correction): give the "
                                 f"run's main log {p.name[: -len(next(x for x in SIDE_SUFFIXES if p.name.endswith(x)))]}.csv")
        return p
    dirs = [Path(d) for d in (dirs if dirs is not None else runs_dirs(False))]
    key = s[:-4] if s.endswith(".csv") else s
    pattern = f"traj_*{key}*.csv" if contains else f"{key}*.csv"
    cands = [c for d in dirs if d.is_dir() for c in d.glob(pattern) if c.is_file() and is_main_csv(c)]
    if real_only:
        cands = [c for c in cands if not split_run_name(c)[2]]
    where = ", ".join(str(d) for d in dirs)
    if not cands:
        raise RunLookupError(f"no runner log {pattern} in {where} (side files .aux.csv / .tc.csv are not run logs)")
    bases = sorted({split_run_name(c)[0] for c in cands})
    if len(bases) > 1:
        tok = re.compile(rf"(^|_){re.escape(key)}(_|$)")
        pref = [b for b in bases if (tok.search(b) if contains else b == key)]
        if contains and len(pref) > 1:
            # a case whose name is the start of another's (tr18_tilt30 / tr18_tilt30_laws, 2026-11-18 session): the
            # case's own run is traj_<case> or traj_<case>_first, taken when exactly one such base exists
            own = [b for b in pref if b in (f"traj_{key}", f"traj_{key}_first")]
            pref = own if len(own) == 1 else pref
        if len(pref) != 1:
            raise RunLookupError(f"{s!r} fits {len(bases)} different runs in {where}: {', '.join(bases)}; "
                                 "give the full run name or the file's path")
        cands = [c for c in cands if split_run_name(c)[0] == pref[0]]

    def order(c: Path) -> tuple:
        st = split_run_name(c)[1]
        return (st is not None, st or "", c.stat().st_mtime if st is None else 0.0)
    cands.sort(key=order)
    if len(cands) > 1 and order(cands[-1]) == order(cands[-2]):
        raise RunLookupError(f"{s!r}: two runner logs with the same time: {cands[-2]} and {cands[-1]}; give the path")
    chosen = cands[-1]
    if log is not None:
        n = len(cands)
        log(f"run log for {s!r}: {chosen}" + (f" (newest of {n})" if n > 1 else ""))
    return chosen
