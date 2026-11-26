import numpy as np, math
from scipy.signal import welch
import kin, fit_model as I, twin as W, candidates as C
D = W.D; LSBQ = W.LSB
class KF:
    """steady per-cycle [q, v, a] filter (white jerk S), position measurement only; fixed 5 ms model step"""
    def __init__(s, q0, S=10.0, dt=0.005):
        s.x = np.array([q0, 0., 0.]); s.P = np.diag([1e-6, 1e-2, 1.]); s.F = np.array([[1, dt, dt*dt/2], [0, 1, dt], [0, 0, 1]])
        s.Q = S*np.array([[dt**5/20, dt**4/8, dt**3/6], [dt**4/8, dt**3/3, dt**2/2], [dt**3/6, dt**2/2, dt]]); s.R = LSBQ**2/12 + 2.5e-9
    def step(s, z):
        s.x = s.F@s.x; s.P = s.F@s.P@s.F.T + s.Q
        y = z - s.x[0]; S_ = s.P[0, 0] + s.R; K = s.P[:, 0]/S_; s.x = s.x + K*y; s.P = s.P - np.outer(K, s.P[0, :]); return s.x[1]
def with_damp(base, kd_extra, raw=False):
    def law(s, k, j, r, qr, vr, qm, T):
        if "kf" not in s: s["kf"] = KF(qm); s["qm"] = qm
        v = s["kf"].step(qm)
        if raw: v = (qm - s["qm"])/0.005
        s["qm"] = qm
        return base(s, k, j, r, qr, vr, qm, T) + kd_extra*(vr - v)
    return law
def band(e):
    f, P = welch(e - e.mean(), fs=200, nperseg=1024); m = (f >= 1.2) & (f <= 25); return float(np.sqrt(P[m].sum()*(f[1]-f[0]))*1e3)
E_ = C.CANDS["E  D + gravity refit"]; A_ = C.CANDS["A  as run (flat friction, tanh 0.02)"]
tests = {"A as run": (A_, {}), "A + host damping 6 (Kalman velocity)": (with_damp(A_, 6.0), {}), "A + host damping 6 (raw difference)": (with_damp(A_, 6.0, raw=True), {}),
         "A, kp x1.5": (A_, {"kpx": 1.5}), "A, kp x2": (A_, {"kpx": 2.0}), "A, kp x2 + host damping 6": (with_damp(A_, 6.0), {"kpx": 2.0}),
         "E friction+gravity fixed": (E_, {}), "E + host damping 6 (Kalman)": (with_damp(E_, 6.0), {}), "E, kp x2 + host damping 6": (with_damp(E_, 6.0), {"kpx": 2.0})}
print("spec07 + spec06 in the twin: path rms / 1.2-25 Hz band rms / hold |e|  (mrad), and RMS ff+PD torque chatter (Nm, 20-100 Hz)")
for tn, (law, opt) in tests.items():
    row = []
    for j in ("j1", "j2", "j3", "j4"):
        acc = []
        for nm in ("spec07_first", "spec06_first"):
            r = [q for q in D if q["name"] == nm][0]
            qs, ffs, taus = W.simulate(r, j, law, kp=W.KP[j]*opt.get("kpx", 1.0)); st = W.stats(r, j, qs); p = r["mode"] == "path"
            f, P = welch(ffs[p], fs=200, nperseg=1024); ch = float(np.sqrt(P[f >= 20].sum()*(f[1]-f[0])))
            acc.append((st["rms"], band((r[j]["ref"]-qs)[p]), st["hold"], ch))
        a = np.mean(acc, axis=0); row.append(f"{j} {a[0]:4.1f}/{a[1]:4.2f}/{a[2]:4.1f} ch {a[3]:.2f}")
    print(f"  {tn:40s} " + " | ".join(row))
