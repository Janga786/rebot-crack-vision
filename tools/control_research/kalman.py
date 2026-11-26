"""Kalman filters on the logged joint feedback.  KF-kin: x = [q, v, a], white-jerk process, measures the 16-bit position
(optionally the 12-bit motor velocity too, with a chi-square gate that throws out the single-sample spikes)."""
import numpy as np, pickle, sys
from scipy.signal import savgol_filter
LSB_Q = 25/65535
def kf_kin(t, zq, zv=None, lsb_v=None, S=50.0, gate=16.0):
    n = len(t); x = np.array([zq[0], 0.0, 0.0]); P = np.diag([1e-6, 1e-2, 1.0])
    Rq = LSB_Q**2/12 + (0.05e-3)**2
    Rv = None if zv is None else (lsb_v**2/12 + (1.5*lsb_v)**2)       # reported velocity is noisier than its grid
    out = np.empty((n, 3)); nis = np.zeros(n); rej = 0
    for k in range(n):
        if k:
            dt = min(max(t[k]-t[k-1], 1e-4), 0.05)
            F = np.array([[1, dt, dt*dt/2], [0, 1, dt], [0, 0, 1]])
            Q = S*np.array([[dt**5/20, dt**4/8, dt**3/6], [dt**4/8, dt**3/3, dt**2/2], [dt**3/6, dt**2/2, dt]])
            x = F@x; P = F@P@F.T + Q
        # position update
        y = zq[k] - x[0]; s = P[0, 0] + Rq; K = P[:, 0]/s
        nis[k] = y*y/s
        x = x + K*y; P = P - np.outer(K, P[0, :])
        if zv is not None:
            y = zv[k] - x[1]; s = P[1, 1] + Rv
            if y*y/s < gate:
                K = P[:, 1]/s; x = x + K*y; P = P - np.outer(K, P[1, :])
            else: rej += 1
        out[k] = x
    return out, nis, rej
def lag_ms(a, b, dt=0.005, m=40):
    a = a - a.mean(); b = b - b.mean()
    best = max(range(-m, m+1), key=lambda L: np.dot(a[max(0, L):len(a)+min(0, L)], b[max(0, -L):len(b)+min(0, -L)]))
    return best*dt*1e3
if __name__ == "__main__":
    import fit_model as I
    D = I.D
    LSBV = {"j1": 20/4095, "j2": 20/4095, "j3": 20/4095, "j4": 60/4095, "j5": 60/4095, "j6": 60/4095}
    runs = [r for r in D if r["name"] in ("spec07_first", "spec06_first", "solve_r1_02", "validation_r1_01")]
    print("velocity estimate error vs zero-phase reference (mrad/s rms, path mode; lag in ms)")
    print(f"{'joint':5s} {'motor vel':>16s} {'diff(pos)':>12s} {'diff+LP 8Hz':>16s} {'KF pos':>16s} {'KF pos+vel':>16s}  spikes gated")
    for j in ["j1","j2","j3","j4","j5","j6"]:
        E = {k: [] for k in "mdlkf"}; L = {k: [] for k in "mlkf"}; rejs = 0; nn = 0
        for r in runs:
            x = r[j]; t = r["t"]; p = (r["mode"] == "path") & np.r_[True, np.abs(np.diff(t)-0.005) < 0.002]
            vt = x["v"]
            d = np.r_[0, np.diff(x["q"])/np.clip(np.diff(t), 1e-3, None)]
            a = 1-np.exp(-2*np.pi*8*0.005); lp = np.empty_like(d); s = 0.0
            for i, v in enumerate(d): s += a*(v-s); lp[i] = s
            k1, _, _ = kf_kin(t, x["q"]); k2, _, rj = kf_kin(t, x["q"], x["vm"], LSBV[j])
            rejs += rj; nn += len(t)
            for key, est in (("m", x["vm"]), ("d", d), ("l", lp), ("k", k1[:, 1]), ("f", k2[:, 1])):
                E[key].append((est - vt)[p])
                if key in L: L[key].append(lag_ms(est[p], vt[p]))
        f = lambda k: np.sqrt(np.mean(np.concatenate(E[k])**2))*1e3
        print(f"{j:5s} {f('m'):8.1f} ({np.mean(L['m']):+4.0f}ms) {f('d'):12.1f} {f('l'):8.1f} ({np.mean(L['l']):+4.0f}ms) {f('k'):8.1f} ({np.mean(L['k']):+4.0f}ms) {f('f'):8.1f} ({np.mean(L['f']):+4.0f}ms)  {rejs}/{nn}")
    # process-noise sweep for the position-only filter
    print("jerk-noise sweep, KF pos only, J2 and J4 (rms mrad/s / lag ms)")
    for S in (2, 10, 50, 250, 1000, 5000):
        o = []
        for j in ("j2", "j4"):
            e = []; l = []
            for r in runs[:2]:
                x = r[j]; t = r["t"]; p = (r["mode"] == "path") & np.r_[True, np.abs(np.diff(t)-0.005) < 0.002]
                k1, nis, _ = kf_kin(t, x["q"], S=S); e.append((k1[:, 1]-x["v"])[p]); l.append(lag_ms(k1[p, 1], x["v"][p]))
            o.append(f"{j} {np.sqrt(np.mean(np.concatenate(e)**2))*1e3:.1f}/{np.mean(l):+.0f}")
        print("  S", S, "  ".join(o))
