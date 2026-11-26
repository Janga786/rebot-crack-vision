import numpy as np, math
import kin, fit_model as I, twin as W, candidates as C
from kalman import kf_kin, lag_ms
D = W.D
r = [q for q in D if q["name"] == "spec07_first"][0]; t = r["t"]; p = r["mode"] == "path"
print("A. twin with known true velocity (spec07, as-run law): velocity estimate error, mrad/s rms in path / lag")
for j in ("j2", "j3", "j4"):
    qs, _, _ = W.simulate(r, j, W.law_baseline); vt = W.simulate.last_v.copy()
    d = np.r_[0, np.diff(qs)/np.clip(np.diff(t), 1e-3, None)]
    a = 1-np.exp(-2*np.pi*8*0.005); lp = np.empty_like(d); s = 0.0
    for i, v in enumerate(d): s += a*(v-s); lp[i] = s
    row = [f"diff {np.sqrt(np.mean((d-vt)[p]**2))*1e3:.1f}", f"diff+LP8Hz {np.sqrt(np.mean((lp-vt)[p]**2))*1e3:.1f} ({lag_ms(lp[p], vt[p]):+.0f}ms)"]
    for S in (2, 10, 50, 250):
        k1, _, _ = kf_kin(t, qs, S=S); row.append(f"KF S={S} {np.sqrt(np.mean((k1[:,1]-vt)[p]**2))*1e3:.1f} ({lag_ms(k1[p,1], vt[p]):+.0f}ms)")
    print("  ", j, " | ".join(row), f"| true speed rms {np.sqrt(np.mean(vt[p]**2))*1e3:.0f}")
# B. hunting: integrator / observer with strong stiction
print("B. motion while holding (chain_hold, after the first 2 s of each hold): peak-to-peak mrad, mean over holds; and number of slips")
def holds(r):
    m = r["mode"]; out = []; s = None
    for i in range(len(m)+1):
        if i < len(m) and m[i] == "chain_hold":
            if s is None: s = i
        elif s is not None:
            if r["t"][i-1]-r["t"][s] > 4: out.append((s, i))
            s = None
    return out
H = holds(r)
cands = {k: v for k, v in C.CANDS.items() if k[0] in "AEFG"}
cands["F' integrator, no deadband, no leak"] = C.mk(fric="dahl", eta=0.9, grav="new", integ=(60.0, 0.0, 0.0, 1.5))
cands["G' observer 2 Hz"] = C.mk(fric="dahl", eta=0.9, grav="new", kfdob=(2.0, 2.0))
cands["F'' integrator ki 300 (fast), deadband"] = C.mk(fric="dahl", eta=0.9, grav="new", integ=(300.0, 0.05, 0.0008, 1.5))
for fsr in (1.05, 1.5):
    print(f"  static/Coulomb ratio {fsr}")
    for cn, law in cands.items():
        row = []
        for j in ("j1", "j2", "j3", "j4"):
            qs, _, _ = W.simulate(r, j, law, fs_ratio=fsr)
            pp = []; slips = 0; eh = []
            for a, b in H:
                k0 = a + np.searchsorted(t[a:b]-t[a], 2.0)
                seg = qs[k0:b]; pp.append((seg.max()-seg.min())*1e3); slips += int(np.sum(np.abs(np.diff(seg)) > 0.9*W.LSB)); eh.append(abs(np.mean(r[j]["ref"][k0:b]-seg))*1e3)
            row.append(f"{j} p-p {np.mean(pp):.2f} moves {slips:3d} |e| {np.mean(eh):.1f}")
        print(f"    {cn:40s} " + " | ".join(row))
