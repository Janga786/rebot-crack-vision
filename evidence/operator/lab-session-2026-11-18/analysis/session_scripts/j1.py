import csv, sys, numpy as np
name=sys.argv[1]; t0=float(sys.argv[2]); t1=float(sys.argv[3]); j=sys.argv[4]
rows=[r for r in csv.DictReader(open(name)) if r["mode"]=="path" and t0<=float(r["t_s"])<=t1]
print("cols with",j,":",[c for c in rows[0] if c.startswith(j+"_")])
for r in rows[::40]:
    print(f"  t {float(r['t_s']):6.2f} ref {float(r[j+'_ref']):+.4f} pos {float(r[j+'_pos']):+.4f} err {1e3*(float(r[j+'_ref'])-float(r[j+'_pos'])):+5.1f} mrad vel {float(r.get(j+'_vel',0) or 0):+.3f} ff {float(r[j+'_ff']):+.2f} tau {float(r.get(j+'_tau', r.get(j+'_torq',0)) or 0):+.2f}")
aux=[r for r in csv.DictReader(open(name.replace('.csv','.aux.csv'))) if t0-1<=float(r["t_s"])<=t1+1 and r["mode"]=="path"]
for r in aux: print(f"  aux t {float(r['t_s']):6.2f} obs {r[j+'_obs_ff']} dahl_u {r[j+'_dahl_u']}")
