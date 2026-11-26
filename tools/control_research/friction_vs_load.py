import numpy as np, pickle, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
import kin, fit_model as I
D = I.D; D15 = [r for r in D if r["day"]=="20261115"]
x = I.fit(D); npi = len(I.pi_cur)
# variant without load dependence (LORO) for comparison
KP = {"j2":100,"j3":80,"j4":40,"j5":40,"j6":40}
for ld in (True, False):
    acc = {j: [] for j in kin.JS}
    for r in D:
        xi = I.fit([q for q in D if q is not r], loaddep=ld)
        for j in kin.JS:
            k = I.rows(r, j, 1); xx = r[j]
            if len(k) < 50: continue
            Yg, Fm, bb, Jm = I.pred(r, j, xi, k)
            if not ld: Fm = xi[npi+4*kin.JS.index(j)]
            acc[j].append(xx["tau"][k] - (Yg + Fm*np.sign(xx["v"][k]) + bb*xx["v"][k] + Jm*xx["a"][k]))
    print("load-dependent" if ld else "constant Coulomb", {j: round(float(np.sqrt(np.mean(np.concatenate(v)**2))), 3) for j, v in acc.items()})
# nonparametric: friction half-difference vs load, binned
fig, ax = plt.subplots(2, 5, figsize=(24, 9))
for ji, j in enumerate(kin.JS):
    G = []; R = []; S = []; V = []
    for r in D:
        k = I.rows(r, j, 2); xx = r[j]
        Yg = r["Y"][j][k] @ x[:npi]
        G.append(Yg); R.append(xx["tau"][k] - Yg - x[npi+4*ji+3]*xx["a"][k]); S.append(np.sign(xx["v"][k])); V.append(np.abs(xx["v"][k]))
    G, R, S, V = map(np.concatenate, (G, R, S, V))
    a = ax[0, ji]; a.scatter(G[S>0], R[S>0], s=1, alpha=.15, c="C3", label="moving +"); a.scatter(G[S<0], R[S<0], s=1, alpha=.15, c="C0", label="moving -")
    a.set_title(f"{j}: torque - fitted gravity vs gravity load"); a.set_xlabel("gravity hold torque Nm"); a.grid(alpha=.3); a.legend(markerscale=8)
    bins = np.linspace(np.percentile(G, 1), np.percentile(G, 99), 9)
    print(j, "bins of gravity load: friction (half-difference of + and - directions), centre offset, n")
    for b0, b1 in zip(bins[:-1], bins[1:]):
        m = (G >= b0) & (G < b1)
        if (m & (S>0)).sum() > 100 and (m & (S<0)).sum() > 100:
            up, dn = np.median(R[m & (S>0)]), np.median(R[m & (S<0)])
            print(f"   G {b0:+.2f}..{b1:+.2f}: F {(up-dn)/2:+.3f}  centre {(up+dn)/2:+.3f}  n {(m&(S>0)).sum()}/{(m&(S<0)).sum()}")
    a = ax[1, ji]; a.scatter(V, R*S, s=1, alpha=.15); a.set_xscale("log"); a.set_xlabel("|v| rad/s"); a.set_title(f"{j}: friction (signed along motion) vs speed"); a.grid(alpha=.3)
    a.set_ylim(np.percentile(R*S, 0.5), np.percentile(R*S, 99.5))
fig.tight_layout(); fig.savefig("fric.png", dpi=60)
