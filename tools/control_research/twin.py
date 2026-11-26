"""Per-joint digital twin of the B601-DM joints, replaying a logged run.
Plant:  J*qdd = tau_m - load(t) - friction ;  tau_m = kp*(q_ref-q) + kd*(v_ref-v) + ff   (PD inside the motor, continuous;
q_ref, v_ref, ff refreshed at the logged host cycle times).  load(t) = fitted gravity + the slow unmodelled residual of
that same run (so the twin sees the disturbances the real joint saw).  Friction: Karnopp stick-slip, Fc = F0 + mu*|G|.
Feed-forward laws under test are plain functions called once per host cycle."""
import numpy as np, pickle, math
from scipy.signal import butter, filtfilt
import kin, fit_model as I
D = I.D; X = np.load("x_11-11.npy"); NPI = len(I.pi_cur)
KP = {"j1":100.,"j2":100.,"j3":80.,"j4":40.,"j5":40.,"j6":40.}; KD = {"j1":4.,"j2":4.,"j3":4.,"j4":1.,"j5":1.,"j6":1.}
F_OLD = {"j1":1.0,"j2":1.0,"j3":2.0,"j4":0.5,"j5":0.3,"j6":0.1}; CAP = {"j1":10.,"j2":10.,"j3":10.,"j4":2.5,"j5":2.5,"j6":2.5}
LSB = 25/65535
def j1_fit():
    A=[];b=[]
    for r in D:
        k = I.rows(r,"j1",2); x=r["j1"]; A.append(np.c_[np.sign(x["v"][k]), x["v"][k], x["a"][k]]); b.append(x["tau"][k])
    return np.linalg.lstsq(np.vstack(A), np.concatenate(b), rcond=None)[0]
J1F = j1_fit()
def truth(r, j):
    """per host cycle: fitted gravity G, Coulomb level Fc, inertia Jm, viscous b, slow residual res"""
    x = r[j]; n = len(x["q"])
    if j == "j1":
        G = np.zeros(n); Fc = np.full(n, J1F[0]); b = max(J1F[1], 0.0); Jm = max(J1F[2], 0.15)
    else:
        ji = kin.JS.index(j); f = X[NPI+4*ji:NPI+4*ji+4]
        G = r["Y"][j] @ X[:NPI]; Fc = np.maximum(f[0] + f[1]*np.abs(r["Y"][j] @ I.pi_cur), 0.03); b = max(f[2], 0.0); Jm = max(f[3], 0.05)
    k = I.rows(r, j, 1)
    res = np.zeros(n)
    if len(k) > 200:
        rr = x["tau"][k] - (G[k] + Fc[k]*np.sign(x["v"][k]) + b*x["v"][k] + Jm*x["a"][k])
        res = np.interp(np.arange(n), k, rr)
        bb, aa = butter(2, 1.0/100.0); res = filtfilt(bb, aa, res)
    return dict(G=G, Fc=Fc, b=b, J=Jm, res=res)
def simulate(r, j, ff_law, fscale=1.0, fs_ratio=1.05, dt=0.001, use_res=True, kp=None, kd=None, seed=0):
    x = r[j]; T = truth(r, j); t = r["t"]; n = len(t)
    kp = KP[j] if kp is None else kp; kd = KD[j] if kd is None else kd
    q = x["q"][0]; v = 0.0
    qs = np.empty(n); ffs = np.empty(n); taus = np.empty(n); vs = np.empty(n)
    state = {}; q_meas = round(q/LSB)*LSB
    load = T["G"] + (T["res"] if use_res else 0.0)
    for k in range(n):
        qr = x["ref"][k]; vr = x["vref"][k]
        ff = ff_law(state, k, j, r, qr, vr, q_meas, T)       # host: uses the previous cycle's feedback
        ff = max(-CAP[j], min(CAP[j], ff))
        t_end = t[k+1] if k+1 < n else t[k] + 0.005
        tt = t[k]; Fc = T["Fc"][k]*fscale; Fs = Fc*fs_ratio; L = load[k]; Jm = T["J"]; b = T["b"]
        while tt < t_end - 1e-9:
            h = min(dt, t_end - tt)
            tm = kp*(qr - q) + kd*(vr - v) + ff
            net = tm - L - b*v
            if abs(v) < 1e-5:
                if abs(net) <= Fs: v = 0.0; a = 0.0
                else: a = (net - math.copysign(Fc, net))/Jm
            else:
                a = (net - math.copysign(Fc, v))/Jm
                if (v + a*h)*v < 0:                   # would reverse inside the step: stop, let the stick test decide
                    v = 0.0; a = 0.0
            v += a*h; q += v*h; tt += h
        q_meas = round(q/LSB)*LSB
        qs[k] = q_meas; vs[k] = v; ffs[k] = ff; taus[k] = kp*(qr - q) + kd*(vr - v) + ff
    simulate.last_v = vs
    return qs, ffs, taus
# ---------------------------------------------------------------- feed-forward laws
def G_old(r, j, k): return 0.0 if j == "j1" else float(r["Y"][j][k] @ I.pi_cur)
def law_logged(s, k, j, r, qr, vr, qm, T): return r[j]["ff"][k]
def law_baseline(s, k, j, r, qr, vr, qm, T): return G_old(r, j, k) + F_OLD[j]*math.tanh(vr/0.02)
def stats(r, j, qs):
    e = (r[j]["ref"] - qs)*1e3; m = r["mode"]
    p = m == "path"; h = m == "chain_hold"
    return dict(rms=float(np.sqrt(np.mean(e[p]**2))), mx=float(np.abs(e[p]).max()), hold=float(np.mean(np.abs(e[h]))) if h.any() else float("nan"))
if __name__ == "__main__":
    for name in ("spec07_first", "spec06_first", "plate_a_first"):
        r = [q for q in D if q["name"] == name][0]
        print("==", name, "(real | twin replaying the logged ff | twin with the baseline law recomputed)")
        for j in ["j1"] + kin.JS:
            real = stats(r, j, r[j]["q"])
            qs, _, _ = simulate(r, j, law_logged); a = stats(r, j, qs)
            qs2, _, _ = simulate(r, j, law_baseline); b2 = stats(r, j, qs2)
            e_r = r[j]["ref"] - r[j]["q"]; e_s = r[j]["ref"] - qs; p = r["mode"] == "path"
            cc = np.corrcoef(e_r[p], e_s[p])[0, 1]
            print(f"  {j}: rms {real['rms']:.1f} | {a['rms']:.1f} | {b2['rms']:.1f}   max {real['mx']:.1f} | {a['mx']:.1f} | {b2['mx']:.1f}   hold |e| {real['hold']:.1f} | {a['hold']:.1f} | {b2['hold']:.1f}   corr(real, twin) {cc:.2f}")
