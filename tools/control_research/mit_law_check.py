import numpy as np, sys
from load import *
d = load(sys.argv[1] if len(sys.argv)>1 else "traj_spec07_first_20261115")
t = d["t"]; dt = np.diff(t)
print("n", len(t), "dur", t[-1])
for m in np.unique(d["mode"]):
    k = (d["mode"][1:]==m)
    x = dt[k]*1000
    print(f"  mode {m:11s} n={k.sum():6d} dt mean {x.mean():.2f} p50 {np.median(x):.2f} p99 {np.percentile(x,99):.2f} p99.9 {np.percentile(x,99.9):.2f} max {x.max():.1f}  >7ms {np.mean(x>7)*100:.2f}%  >10ms {np.mean(x>10)*100:.2f}%")
G = d["summary"]["gains"]
for n in J[:6]:
    e = d[n+"_ref"]-d[n+"_pos"]
    mv = d["mode"]=="path"
    # vref by gradient of ref (4 decimals)
    vref = np.gradient(d[n+"_ref"], t)
    vnum = np.gradient(d[n+"_pos"], t)
    kp,kd = G[n]
    # MIT law regress: torq ~ a*e + b*(vref - vel) + c*ff + d
    A = np.c_[e, vref-d[n+"_vel"], d[n+"_ff"], np.ones_like(e)]
    best=None
    for lag in range(-2,4):   # torq[k] vs terms[k-lag]
        if lag>=0: Y = d[n+"_torq"][lag:]; X = A[:len(A)-lag]
        else: Y = d[n+"_torq"][:lag]; X = A[-lag:]
        c,res,_,_ = np.linalg.lstsq(X,Y,rcond=None)
        r = Y - X@c
        if best is None or r.std()<best[0]: best=(r.std(),lag,c)
    print(f"{n} kp {kp} kd {kd}: err rms {e[mv].std()*1e3:.1f} mean {e[mv].mean()*1e3:+.1f} max {abs(e).max()*1e3:.1f} mrad | torq fit lag {best[1]} resid {best[0]:.3f} Nm coef e {best[2][0]:.1f} dv {best[2][1]:.2f} ff {best[2][2]:.3f} c {best[2][3]:+.3f} | vel-vnum rms {np.std(d[n+'_vel']-vnum):.4f}")
