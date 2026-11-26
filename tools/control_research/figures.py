import numpy as np, json, os, sys, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
import kin, fit_model as I, twin as W, candidates as C
OUT = sys.argv[1] if len(sys.argv) > 1 else "figs"; os.makedirs(OUT, exist_ok=True)
D = W.D; NPI = W.NPI; X = W.X
r = [q for q in D if q["name"] == "spec07_first"][0]; t = r["t"]
def shade(a):
    m = r["mode"]; s = None
    for i in range(len(m)+1):
        if i < len(m) and m[i] == "chain_hold":
            if s is None: s = i
        elif s is not None: a.axvspan(t[s], t[i-1], color="k", alpha=.07, lw=0); s = None
# 1 overview
fig, ax = plt.subplots(4, 2, figsize=(13, 9), sharex=True)
for i, j in enumerate(("j1", "j2", "j3", "j4")):
    ax[i, 0].plot(t, (r[j]["ref"]-r[j]["q"])*1e3, lw=.7, c="C0"); ax[i, 0].set_ylabel(f"{j.upper()} error, mrad"); ax[i, 0].axhline(0, c="k", lw=.4)
    ax[i, 1].plot(t, r[j]["tau"], lw=.7, c="C0", label="motor torque"); ax[i, 1].plot(t, r[j]["ff"], lw=.9, c="C1", label="feed-forward"); ax[i, 1].set_ylabel("Nm")
    for a in ax[i]: shade(a); a.grid(alpha=.25)
ax[0, 1].legend(loc="upper left", fontsize=8); ax[0, 0].set_title("Tracking error (reference - measured)"); ax[0, 1].set_title("Torque the motor applied vs the feed-forward it was sent")
for a in ax[-1]: a.set_xlabel("time, s  (grey = holding for the camera; 85-120 s = the crack trace)")
fig.suptitle("Real run spec07, 2026-11-15", y=.995); fig.tight_layout(); fig.savefig(f"{OUT}/run_overview_spec07.png", dpi=110); plt.close(fig)
# 2 friction vs load
fig, ax = plt.subplots(1, 3, figsize=(14, 4.2))
for a, j in zip(ax, ("j2", "j3", "j4")):
    ji = kin.JS.index(j); G = []; R = []; S = []
    for q in D:
        k = I.rows(q, j, 2); xx = q[j]; Yg = q["Y"][j][k] @ X[:NPI]
        G.append(Yg); R.append(xx["tau"][k] - Yg - X[NPI+4*ji+3]*xx["a"][k]); S.append(np.sign(xx["v"][k]))
    G, R, S = map(np.concatenate, (G, R, S))
    a.scatter(G[S > 0], R[S > 0], s=1, alpha=.12, c="C3", rasterized=True); a.scatter(G[S < 0], R[S < 0], s=1, alpha=.12, c="C0", rasterized=True)
    a.scatter([], [], c="C3", s=12, label="moving +"); a.scatter([], [], c="C0", s=12, label="moving -")
    f = X[NPI+4*ji:NPI+4*ji+2]; g = np.linspace(G.min(), G.max(), 50); Fc = f[0] + f[1]*np.abs(g)
    a.plot(g, Fc, "k", lw=1.2, label=f"fit {f[0]:.2f} + {f[1]:.2f}|load|"); a.plot(g, -Fc, "k", lw=1.2)
    a.axhline(W.F_OLD[j], c="C1", ls="--", lw=1.2, label=f"feed-forward today: {W.F_OLD[j]} Nm"); a.axhline(-W.F_OLD[j], c="C1", ls="--", lw=1.2)
    a.set_title(f"{j.upper()}: friction vs the gravity load it carries"); a.set_xlabel("gravity load on the joint, Nm"); a.set_ylabel("torque - gravity, Nm"); a.grid(alpha=.25); a.legend(fontsize=8, loc="upper left")
    lo, hi = np.percentile(R, [0.3, 99.7]); a.set_ylim(lo-0.3, hi+0.3)
fig.suptitle("16 real runs (2026-11-11 and 11-15), samples where the joint is moving", y=.995); fig.tight_layout(); fig.savefig(f"{OUT}/friction_vs_load.png", dpi=110); plt.close(fig)
# 3 twin vs real + candidates
fig, ax = plt.subplots(3, 1, figsize=(13, 9), sharex=True)
laws = {"simulated, as run": (C.CANDS["A  as run (flat friction, tanh 0.02)"], "C1"), "simulated, friction + gravity fixed (E)": (C.CANDS["E  D + gravity refit"], "C2"), "simulated, E + slow observer (G)": (C.CANDS["G  E + disturbance observer 0.3 Hz"], "C3")}
for a, j in zip(ax, ("j2", "j3", "j4")):
    a.plot(t, (r[j]["ref"]-r[j]["q"])*1e3, lw=1.6, c="0.6", label="real arm")
    for lab, (law, c) in laws.items():
        qs, _, _ = W.simulate(r, j, law); a.plot(t, (r[j]["ref"]-qs)*1e3, lw=.8, c=c, label=lab)
    shade(a); a.grid(alpha=.25); a.set_ylabel(f"{j.upper()} error, mrad"); a.axhline(0, c="k", lw=.4)
ax[0].legend(fontsize=8, ncol=4, loc="upper left"); ax[-1].set_xlabel("time, s"); ax[0].set_title("Run spec07: the real error, the simulation of the same run, and two candidate fixes in the simulation")
fig.tight_layout(); fig.savefig(f"{OUT}/twin_and_candidates_spec07.png", dpi=110); plt.close(fig)
# 4 candidate bars
res = json.load(open("cand.json")); names = list(res["1.0"].keys())
fig, ax = plt.subplots(1, 2, figsize=(13, 4.6))
y = np.arange(len(names))[::-1]
for a, key, ttl in ((ax[0], "tip_rms", "Trace: gripper-frame error, rms mm"), (ax[1], "tip_max", "Trace: gripper-frame error, worst mm")):
    v = np.array([res["1.0"][n][key] for n in names]); lo = np.array([min(res[s][n][key] for s in res) for n in names]); hi = np.array([max(res[s][n][key] for s in res) for n in names])
    a.barh(y, v, color=["0.55"] + ["C0"]*(len(names)-1)); a.errorbar(v, y, xerr=[v-lo, hi-v], fmt="none", ecolor="k", capsize=3, lw=1)
    a.set_yticks(y); a.set_yticklabels(names if a is ax[0] else [""]*len(names), fontsize=8); a.set_title(ttl, fontsize=10); a.grid(alpha=.25, axis="x")
fig.suptitle("Candidate feed-forward laws in the simulation (3 real traces; whiskers: true friction 0.7x to 1.3x the fitted value)", fontsize=10, y=.995)
fig.tight_layout(); fig.savefig(f"{OUT}/candidates_trace_error.png", dpi=110); plt.close(fig)
print(os.listdir(OUT))
