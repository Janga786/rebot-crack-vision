"""tools/lab_session_2026_11_20/thermal_11_18.py — how fast the motors warmed and cooled on 2026-11-18 (rotor sensors).

Per arm run of 2026-11-18 (aux logs, 1 row/s): start, max and end rotor temperature of J2-J4 and the run's start time
(UTC stamp in its name) and length, then for each gap between two runs the drop from one run's end to the next run's
start per minute of gap. Used to size the cool-down rule of the 2026-11-20 session.

    python3 tools/lab_session_2026_11_20/thermal_11_18.py
"""
import csv, glob, os, re, datetime as dt
from pathlib import Path
L = Path(__file__).resolve().parents[2] / "evidence/operator/lab-session-2026-11-18/runner_logs"
rows = []
for a in sorted(glob.glob(str(L / "traj_*.aux.csv"))):
    st = dt.datetime.strptime(re.search(r"_(\d{8}T\d{6}Z)\.aux", a).group(1), "%Y%m%dT%H%M%SZ")
    r = list(csv.DictReader(open(a)))
    if not r:
        continue
    T = float(r[-1]["t_s"])
    v = {j: [float(x[f"{j}_t_rotor"]) for x in r if x[f"{j}_t_rotor"]] for j in ("j2", "j3", "j4")}
    rows.append((os.path.basename(a)[:-8], st, T, v))
print("run, start UTC, length s, rotor C start/max/end J2 | J3 | J4")
for n, st, T, v in rows:
    print(f"  {n:45s} {st:%H:%M:%S} {T:6.0f}  " + " | ".join(f"{v[j][0]:.0f}/{max(v[j]):.0f}/{v[j][-1]:.0f}" for j in v))
print("cooling between runs (end of one -> start of the next), C per minute of gap:")
for (n0, s0, T0, v0), (n1, s1, T1, v1) in zip(rows, rows[1:]):
    gap = ((s1 - s0).total_seconds() - T0) / 60
    print(f"  {gap:5.1f} min gap: " + ", ".join(f"{j} {v0[j][-1]:.0f}->{v1[j][0]:.0f} ({(v1[j][0]-v0[j][-1])/gap:+.2f}/min)" for j in v0))
