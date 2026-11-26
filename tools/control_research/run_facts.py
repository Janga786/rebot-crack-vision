import numpy as np, math, glob, os
from scipy.signal import welch, butter, lfilter, savgol_filter
import kin, fit_model as I, twin as W, candidates as C
from load import load, RUNS
D = W.D; NPI = W.NPI
JA = ["j1"] + kin.JS
def blocks(m, name):
    out = []; s = None
    for i in range(len(m)+1):
        if i < len(m) and m[i] == name:
            if s is None: s = i
        elif s is not None: out.append((s, i)); s = None
    return out
print("1. loop period while holding between chained segments (spec05-07): first 1.5 s of each hold vs the rest")
for nm in ("spec05_first", "spec06_first", "spec07_first", "spec03_first"):
    r = [q for q in D if q["name"] == nm][0]; t = r["t"]; a_ = []; b_ = []
    for s, e in blocks(r["mode"], "chain_hold"):
        dt = np.diff(t[s:e])*1e3; tt = t[s+1:e]-t[s]
        a_.append(dt[tt < 1.5]); b_.append(dt[tt >= 1.5])
    a_ = np.concatenate(a_); b_ = np.concatenate(b_) if len(b_) else np.array([0.])
    pth = np.diff(t)[(r["mode"][1:] == "path")]*1e3
    print(f"   {nm}: hold first 1.5 s mean {a_.mean():.1f} p99 {np.percentile(a_,99):.1f} | hold later mean {b_.mean():.1f} p50 {np.median(b_):.1f} p99 {np.percentile(b_,99):.1f} max {b_.max():.0f} | moving mean {pth.mean():.2f} p99 {np.percentile(pth,99):.2f} p99.9 {np.percentile(pth,99.9):.1f} max {pth.max():.0f} ms")
print("2. torque load vs rated (rated 9 Nm 4340P, 3 Nm 4310): rms / max |torque| over each whole run, and time above rated")
RATED = {"j1":9,"j2":9,"j3":9,"j4":3,"j5":3,"j6":3}
for nm in ("spec06_first", "spec07_first", "search", "validation_r1_01"):
    r = [q for q in D if q["name"] == nm][0]
    print("   " + nm + ": " + " | ".join(f"{j} {np.sqrt(np.mean(r[j]['tau']**2)):.1f}/{np.abs(r[j]['tau']).max():.1f} ({np.mean(np.abs(r[j]['tau'])>RATED[j])*100:.0f}% > rated)" for j in ("j2","j3","j4")))
print("   feed-forward within 0.5 Nm of its cap (10 / 2.5 Nm), % of run: " + " | ".join(f"{nm} j3 {np.mean(np.abs(r['j3']['ff'])>9.5)*100:.1f}% j4 {np.mean(np.abs(r['j4']['ff'])>2.0)*100:.1f}%" for nm in ("spec06_first","spec07_first") for r in [[q for q in D if q['name']==nm][0]]))
print("3. velocity read-out spikes (|motor vel - smoothed| > 0.15 rad/s), count / samples over 16 runs")
for j in JA:
    c = sum(int(np.sum(np.abs(r[j]["vm"]-r[j]["v"]) > 0.15)) for r in D); n = sum(len(r["t"]) for r in D)
    mx = max(float(np.abs(r[j]["vm"]-r[j]["v"]).max()) for r in D)
    print(f"   {j}: {c}/{n}  worst jump {mx:.2f} rad/s")
print("4. spectrum of the tracking error while moving: strongest peak 1.5-25 Hz (Hz, share of 1.5-25 Hz power within +-0.5 Hz)")
def peak(e):
    f, P = welch(e - np.mean(e), fs=200, nperseg=1024); m = (f >= 1.5) & (f <= 25); k = np.argmax(P[m]); fp = f[m][k]
    return fp, P[m][np.abs(f[m]-fp) <= 0.5].sum()/P[m].sum(), np.sqrt(P[m].sum()*(f[1]-f[0]))*1e3
for lab, pat in (("kd 1 (show demo 10-21)", "demo_show_20261021T2204*"), ("kd 4 (spec07)", "traj_spec07_first_20261115*")):
    d = load(glob.glob(f"{RUNS}/{pat}.csv")[0]); p = d["mode"] == "path"
    print("   " + lab + ": " + " | ".join("%s %.1f Hz (%.0f%%, %.2f mrad rms in band)" % ((j,) + (lambda x: (x[0], x[1]*100, x[2]))(peak((d[j+"_ref"]-d[j+"_pos"])[p]))) for j in ("j1","j2","j3","j4")))
print("5. the trace segment on the real arm (longest moving block): gripper-frame error from joint errors, speed, friction ff delivered")
for nm in ("spec05_first", "spec06_first", "spec07_first", "spec03_first", "spec04_first"):
    r = [q for q in D if q["name"] == nm][0]; a, b = C.trace_block(r); sl = slice(a, b)
    pr = kin.tip({j: r[j]["ref"][sl] for j in JA}); pm = kin.tip({j: r[j]["q"][sl] for j in JA}); d = (pm - pr)*1e3
    n = np.linalg.norm(d, axis=1)
    vt = np.linalg.norm(savgol_filter(pr, 41, 3, deriv=1, delta=0.005, axis=0), axis=1)*1e3
    vm = np.linalg.norm(savgol_filter(pm, 41, 3, deriv=1, delta=0.005, axis=0), axis=1)*1e3
    deliv = {j: float(np.mean(np.abs(np.tanh(r[j]["vref"][sl]/0.02)))) for j in ("j1","j2","j3","j4")}
    slow = {j: float(np.mean(np.abs(r[j]["vref"][sl]) < 0.02)) for j in ("j2","j3")}
    print(f"   {nm} ({(b-a)*0.005:.0f} s): 3D rms {np.sqrt(np.mean(n**2)):.1f} max {n.max():.1f} mm | height error mean {d[:,2].mean():+.1f} rms {np.sqrt(np.mean(d[:,2]**2)):.1f} min {d[:,2].min():+.1f} max {d[:,2].max():+.1f} | horizontal rms {np.sqrt(np.mean(d[:,0]**2+d[:,1]**2)):.1f} | planned speed mean {vt.mean():.1f} mm/s, measured speed std/mean {np.std(vm)/np.mean(vm):.2f} (planned {np.std(vt)/np.mean(vt):.2f}) | friction ff delivered (mean |tanh|) " + " ".join(f"{j} {v*100:.0f}%" for j, v in deliv.items()) + f" | time with |v_ref|<0.02: j2 {slow['j2']*100:.0f}% j3 {slow['j3']*100:.0f}%")
print("6. where each hold settles relative to the direction it arrived from (real logs, all 16 runs)")
for j in JA:
    same = 0; tot = 0; mags = []
    for r in D:
        for s, e in blocks(r["mode"], "chain_hold"):
            if e - s < 300 or s < 400: continue
            dirn = np.sign(r[j]["ref"][s] - r[j]["ref"][s-400]); err = np.mean(r[j]["ref"][s+200:e] - r[j]["q"][s+200:e])
            if dirn == 0 or abs(r[j]["ref"][s] - r[j]["ref"][s-400]) < 0.01: continue
            tot += 1; same += int(np.sign(err) == dirn); mags.append(abs(err)*1e3)
    print(f"   {j}: stopped short of the target in {same}/{tot} holds; mean |error| {np.mean(mags) if mags else float('nan'):.1f} mrad = {np.mean(mags)*W.KP[j]/1e3 if mags else float('nan'):.2f} Nm of spring force left")
print("7. free-motion model residual (causal 5 Hz low-pass), leave-one-run-out -> smallest detectable contact")
bb, aa = butter(2, 5/100)
thr = {}
for j in kin.JS:
    R_ = []
    for r in D:
        if r["day"] != "20261115": continue
        x = C.xl(r); xx = r[j]; ji = kin.JS.index(j); f = x[NPI+4*ji:NPI+4*ji+4]
        G = r["Y"][j] @ x[:NPI]; Fc = f[0] + f[1]*np.abs(r["Y"][j] @ I.pi_cur)
        # causal friction direction from the reference (Dahl-like sign), as a controller would know it
        res = xx["tau"] - (G + Fc*np.tanh(xx["vref"]/0.003) + max(f[2],0)*xx["vref"])
        res = lfilter(bb, aa, res); mv = (r["mode"] == "path") & (r["t"] > 3)
        R_.append(res[mv])
    R_ = np.concatenate(R_); thr[j] = np.percentile(np.abs(R_), 99.9)
    print(f"   {j}: residual rms {np.std(R_):.2f} Nm, 99.9th pct {thr[j]:.2f} Nm, max {np.abs(R_).max():.2f}")
r = [q for q in D if q["name"] == "spec07_first"][0]; a, b = C.trace_block(r); k = (a+b)//2
Q = {j: r[j]["q"][k:k+1] for j in JA}; T, ji_ = kin.fk(Q); tipp = T["gripper_link"][0, :3, 3]
print("   lever of a vertical force at the gripper frame (mid-trace pose), and the push that would cross the threshold:")
for j in kin.JS:
    p_, a_ = ji_[j]; lever = float(np.dot(a_[0], np.cross(tipp - p_[0], np.array([0, 0, 1.0]))))
    print(f"     {j}: lever {lever:+.3f} m -> {thr[j]/abs(lever) if abs(lever) > 1e-3 else float('inf'):.1f} N")
print("8. twin without replaying the run's own residual (model only): real vs twin path rms mrad, corr")
for nm in ("spec07_first", "solve_r1_02"):
    r = [q for q in D if q["name"] == nm][0]; row = []
    for j in JA:
        qs, _, _ = W.simulate(r, j, W.law_logged, use_res=False); p = r["mode"] == "path"
        er = (r[j]["ref"]-r[j]["q"])[p]; es = (r[j]["ref"]-qs)[p]
        row.append(f"{j} {np.sqrt(np.mean(er**2))*1e3:.1f}|{np.sqrt(np.mean(es**2))*1e3:.1f} r={np.corrcoef(er, es)[0,1]:.2f}")
    print("   " + nm + ": " + "  ".join(row))
