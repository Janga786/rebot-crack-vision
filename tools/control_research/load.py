import numpy as np, csv, json, glob, os, sys
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "src"))
from crackvision.runner_runs import find_run_csv, is_main_csv, runner_root, RunLookupError  # noqa: E402  (stdlib only)
# the runner's real-run logs: $REBOT_RUNNER/runs if set (as scripts/crack_pipeline.sh), else ~/rebot_setup/runs
RUNS = str(runner_root() / "runs")
J = ["j1","j2","j3","j4","j5","j6","j7"]
def resolve(name):
    """A run name (newest main log <name>*.csv in RUNS; <run>.aux.csv / .tc.csv side files ignored) or a path.
    Prints the file chosen; a name that fits nothing or two runs stops with the reason (2026-11-18 audit)."""
    try:
        return str(find_run_csv(name, [RUNS]))
    except RunLookupError as e:
        raise SystemExit(f"load: {e}")
def load(name):
    p = resolve(name)
    rows = list(csv.reader(open(p)))
    h = rows[0]; rows = [r for r in rows[1:] if len(r)==len(h) and "" not in r]
    d = {"t": np.array([float(r[0]) for r in rows]), "mode": np.array([r[1] for r in rows]), "seg": np.array([int(r[2]) for r in rows])}
    for n in J:
        for k in ("ref","pos","vel","torq","ff"):
            i = h.index(f"{n}_{k}")
            d[f"{n}_{k}"] = np.array([float(r[i]) for r in rows])
    d["summary"] = json.load(open(p[:-4]+".json"))
    d["path"] = p
    return d
