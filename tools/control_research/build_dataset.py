import numpy as np, glob, os, pickle
from scipy.signal import savgol_filter
from load import *; import kin
runs = sorted(filter(is_main_csv, glob.glob(f"{RUNS}/traj_*2026111[15]T*.csv")))   # no .aux/.tc side files
D = []
for p in runs:
    d = load(p)
    if len(d["t"]) < 500: continue
    t = d["t"]; dt = 0.005
    Q = {n: d[n+"_pos"] for n in J[:6]}
    Y = kin.regressor(Q)
    r = {"name": os.path.basename(p)[5:-21], "day": os.path.basename(p)[-20:-12], "t": t, "mode": d["mode"], "Y": Y, "gm": bool(d["summary"].get("gravity_model"))}
    for n in J[:6]:
        r[n] = dict(q=d[n+"_pos"], ref=d[n+"_ref"], tau=d[n+"_torq"], ff=d[n+"_ff"], vm=d[n+"_vel"],
                    v=savgol_filter(d[n+"_pos"], 41, 3, deriv=1, delta=dt), a=savgol_filter(d[n+"_pos"], 61, 3, deriv=2, delta=dt),
                    vref=savgol_filter(d[n+"_ref"], 21, 3, deriv=1, delta=dt))
    D.append(r)
pickle.dump(D, open("D.pkl", "wb"))
print(len(D), "runs", [r["name"] for r in D])
