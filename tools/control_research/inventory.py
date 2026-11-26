import numpy as np, glob, os, json
from load import *
rows=[]
for p in sorted(filter(is_main_csv, glob.glob(f"{RUNS}/*.csv")), key=lambda p: p.split("_")[-1]):   # no .aux/.tc side files
    b=os.path.basename(p)
    if b.startswith("p1_"): continue
    try:
        s=json.load(open(p[:-4]+".json"))
    except Exception: s={}
    try:
        d=load(p)
    except Exception as e:
        print("skip",b,e); continue
    if len(d["t"])<50 or "j1_ref" not in d: continue
    t=d["t"]; dt=np.diff(t)*1e3
    mv = np.isin(d["mode"],["path","ramp","move","to_zero"]) if "mode" in d else np.ones(len(t),bool)
    out=[b[:-21], b[-20:-5], s.get("outcome","?"), f"{t[-1]:.0f}s"]
    g=s.get("gains",{})
    for n in J[:6]:
        e=(d[n+"_ref"]-d[n+"_pos"])*1e3
        out.append(f"{np.sqrt(np.mean(e**2)):.1f}/{abs(e).max():.0f}")
    out.append(f"{np.percentile(dt,99):.1f}/{dt.max():.0f}")
    out.append(str((s.get("trigger") or {}).get("id","")) if isinstance(s.get("trigger"),dict) else "")
    out.append("gm" if s.get("gravity_model") else "")
    out.append("/".join(f"{g[n][1]:g}" for n in ("j2","j3")) if g else "")
    rows.append(out)
print("run | stamp | outcome | dur | j1..j6 rms/max mrad | dt p99/max ms | trigger | gravmodel | kd j2/j3")
for r in rows: print(" | ".join(r))
