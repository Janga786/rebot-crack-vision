import numpy as np, pickle
import kin
D = pickle.load(open("D.pkl","rb"))
pi_cur = kin.pi_of(kin.model_extra()); pi_urdf = kin.pi_of()
VMIN = 0.004
def rows(r, j, sub=4):
    x = r[j]; k = np.arange(0, len(x["q"]), sub)
    uni = np.r_[True, np.abs(np.diff(r["t"]) - 0.005) < 0.002]     # savgol assumes 5 ms: drop jittery cycles
    mv = (np.abs(x["v"]) > VMIN) & uni & (r["mode"] != "settle")
    k = k[mv[k]]
    return k
# joint-wise joint fit: gravity params shared, friction per joint
def build(Dset, pi_load):
    A = []; b = []; meta = []
    npi = len(pi_cur)
    for ri, r in enumerate(Dset):
        for ji, j in enumerate(kin.JS):
            k = rows(r, j); x = r[j]; Y = r["Y"][j][k]
            s = np.sign(x["v"][k]); load = np.abs(Y @ pi_load)
            F = np.zeros((len(k), 4*len(kin.JS)))
            F[:, 4*ji] = s; F[:, 4*ji+1] = s*load; F[:, 4*ji+2] = x["v"][k]; F[:, 4*ji+3] = x["a"][k]
            w = {"j2":1,"j3":1,"j4":3,"j5":6,"j6":6}[j]          # weight ~ 1/torque scale
            A.append(np.c_[Y, F]*w); b.append(x["tau"][k]*w); meta += [(ri, j, kk, w) for kk in k]
    return np.vstack(A), np.concatenate(b), meta
def fit(Dset, lam=1e-3, loaddep=True):
    A, b, meta = build(Dset, pi_cur)
    npi = len(pi_cur)
    if not loaddep: A[:, [npi+4*i+1 for i in range(5)]] = 0
    # ridge toward the current model for gravity params (min change), plain for friction
    x0 = np.r_[pi_cur, np.zeros(A.shape[1]-npi)]
    R = np.eye(A.shape[1])*np.sqrt(lam*len(b)); R[npi:, npi:] *= 0.01
    x = x0 + np.linalg.lstsq(np.vstack([A, R]), np.r_[b - A@x0, np.zeros(A.shape[1])], rcond=None)[0]
    return x
def pred(r, j, x, k=None):
    ji = kin.JS.index(j); npi = len(pi_cur); xx = r[j]
    k = np.arange(len(xx["q"])) if k is None else k
    Yg = r["Y"][j][k] @ x[:npi]; f = x[npi+4*ji:npi+4*ji+4]
    load = np.abs(r["Y"][j][k] @ pi_cur)
    return Yg, (f[0] + f[1]*load), f[2], f[3]
if __name__ == "__main__":
    for tag, Dset in (("11-15 only", [r for r in D if r["day"]=="20261115"]), ("11-11 + 11-15", D)):
        x = fit(Dset); npi = len(pi_cur)
        print("==", tag, len(Dset), "runs")
        for ji, j in enumerate(kin.JS):
            f = x[npi+4*ji:npi+4*ji+4]
            print(f"  {j}: F0 {f[0]:+.3f} Nm  mu {f[1]:+.3f} (x|G|)  b {f[2]:+.3f} Nms/rad  J {f[3]:+.4f} kgm2")
        # leave-one-run-out
        print("  leave-one-run-out, moving samples: rms(tau - model) Nm [new fit | current ff] -> /kp mrad")
        KP = {"j2":100,"j3":80,"j4":40,"j5":40,"j6":40}
        acc = {j: [[],[],[]] for j in kin.JS}
        for i, r in enumerate(Dset):
            xi = fit([q for q in Dset if q is not r])
            for j in kin.JS:
                k = rows(r, j, 1); xx = r[j]
                if len(k) < 50: continue
                Yg, Fm, bb, Jm = pred(r, j, xi, k)
                m = Yg + Fm*np.sign(xx["v"][k]) + bb*xx["v"][k] + Jm*xx["a"][k]
                acc[j][0].append(xx["tau"][k]-m); acc[j][1].append(xx["tau"][k]-xx["ff"][k]); acc[j][2].append(xx["tau"][k]-Yg)
        for j in kin.JS:
            a, c, g = (np.concatenate(v) for v in acc[j])
            print(f"   {j}: new {np.sqrt(np.mean(a**2)):.3f} Nm ({np.sqrt(np.mean(a**2))/KP[j]*1e3:.1f} mrad) | current ff {np.sqrt(np.mean(c**2)):.3f} Nm ({np.sqrt(np.mean(c**2))/KP[j]*1e3:.1f} mrad) | gravity-only refit {np.sqrt(np.mean(g**2)):.3f}")
        np.save(f"x_{tag[:5].strip()}.npy", x)
