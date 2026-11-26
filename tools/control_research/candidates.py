import numpy as np, math, sys, json
import kin, fit_model as I, twin as W
D = W.D; NPI = W.NPI
EVAL = ["plate_a_first", "spec05_first", "spec06_first", "spec07_first"]
LORO = {}
def xl(r):
    if r["name"] not in LORO: LORO[r["name"]] = I.fit([q for q in D if q is not r])
    return LORO[r["name"]]
def Fmodel(r, j, k, x):
    if j == "j1": return W.J1F[0]
    ji = kin.JS.index(j); f = x[NPI+4*ji:NPI+4*ji+2]
    return max(f[0] + f[1]*abs(W.G_old(r, j, k)), 0.0)
def Gnew(r, j, k, x): return 0.0 if j == "j1" else float(r["Y"][j][k] @ x[:NPI])
def mk(fric="old", eps=0.02, grav="old", eta=1.0, z0=0.0015, integ=None, kfdob=None):
    def law(s, k, j, r, qr, vr, qm, T):
        x = xl(r)
        g = W.G_old(r, j, k) if grav == "old" else Gnew(r, j, k, x)
        Fc = W.F_OLD[j] if fric == "old" else Fmodel(r, j, k, x)
        if fric == "dahl":
            dq = qr - s.get("qr", qr); s["qr"] = qr
            u = s.get("u", 0.0)
            if dq != 0.0:
                sg = math.copysign(1.0, dq); u = sg - (sg - u)*math.exp(-abs(dq)/z0)
            s["u"] = u; f = eta*Fc*u
        else:
            f = eta*Fc*math.tanh(vr/eps)
        extra = 0.0
        if integ is not None:
            ki, leak, dead, lim = integ
            e = qr - qm
            if abs(e) > dead: s["i"] = s.get("i", 0.0) + ki*e*0.005
            s["i"] = max(-lim, min(lim, s.get("i", 0.0)*(1.0 - leak*0.005)))
            extra = s["i"]
        if kfdob is not None:
            # steady-state Kalman filter on [q, v, d]:  J*vdot = u - d,  u = PD torque + ff of the previous cycle - model terms
            # here: d = what the PD still has to supply (unmodelled load); fed back through a slow low-pass
            bw, lim = kfdob
            e = qr - qm; kp = W.KP[j]
            dhat = kp*e + s.get("dff", 0.0)                 # quasi-static disturbance estimate (PD effort + what is already fed)
            a = 1.0 - math.exp(-2*math.pi*bw*0.005)
            s["dff"] = max(-lim, min(lim, s.get("dff", 0.0) + a*(dhat - s.get("dff", 0.0))))
            extra += s["dff"]
        return g + f + extra
    return law
CANDS = {
 "A  as run (flat friction, tanh 0.02)": mk(),
 "B  friction values from the logs": mk(fric="new", eta=0.9),
 "C  B + sharper switch (eps 0.003)": mk(fric="new", eta=0.9, eps=0.003),
 "D  reversal-aware friction (Dahl)": mk(fric="dahl", eta=0.9),
 "E  D + gravity refit": mk(fric="dahl", eta=0.9, grav="new"),
 "F  E + slow integrator": mk(fric="dahl", eta=0.9, grav="new", integ=(60.0, 0.05, 0.0008, 1.5)),
 "G  E + disturbance observer 0.3 Hz": mk(fric="dahl", eta=0.9, grav="new", kfdob=(0.3, 2.0)),
 "H  as run + integrator only": mk(integ=(60.0, 0.05, 0.0008, 1.5)),
 "I  as run + observer only": mk(kfdob=(0.3, 2.0)),
}
def trace_block(r):
    m = r["mode"]; best = (0, 0, 0); s = None
    for i in range(len(m)+1):
        if i < len(m) and m[i] == "path":
            if s is None: s = i
        elif s is not None:
            if i - s > best[0]: best = (i - s, s, i)
            s = None
    return best[1], best[2]
def run(fscale=1.0, fs_ratio=1.05, cands=CANDS, joints=["j1"]+kin.JS):
    out = {}
    for cname, law in cands.items():
        acc = {j: dict(rms=[], mx=[], hold=[]) for j in joints}; tip = []; tipmax = []
        for name in EVAL:
            r = [q for q in D if q["name"] == name][0]
            Qs = {}
            for j in joints:
                qs, _, _ = W.simulate(r, j, law, fscale=fscale, fs_ratio=fs_ratio); Qs[j] = qs
                st = W.stats(r, j, qs)
                for k2 in st: acc[j][k2].append(st[k2])
            if name in ("spec06_first", "spec07_first", "spec05_first"):
                a, b = trace_block(r); sl = slice(a, b)
                pr = kin.tip({j: r[j]["ref"][sl] for j in joints}); ps = kin.tip({j: Qs[j][sl] for j in joints})
                d = np.linalg.norm(pr - ps, axis=1)*1e3; tip.append(np.sqrt(np.mean(d**2))); tipmax.append(d.max())
        out[cname] = dict(joints={j: {k2: float(np.nanmean(v)) if k2 != "mx" else float(np.max(v)) for k2, v in acc[j].items()} for j in joints},
                          tip_rms=float(np.mean(tip)), tip_max=float(np.max(tipmax)))
    return out
def show(out, title):
    print("==", title)
    print(f"{'candidate':38s} " + " ".join(f"{j:>14s}" for j in ["j1"]+kin.JS) + "   trace tip mm rms/max")
    for c, o in out.items():
        print(f"{c:38s} " + " ".join(f"{o['joints'][j]['rms']:4.1f}/{o['joints'][j]['mx']:4.1f}/{o['joints'][j]['hold']:4.1f}" for j in ["j1"]+kin.JS) + f"   {o['tip_rms']:.1f}/{o['tip_max']:.1f}")
if __name__ == "__main__":
    res = {}
    for fs in (1.0, 0.7, 1.3):
        o = run(fscale=fs); res[str(fs)] = o
        show(o, f"true friction = {fs} x fitted   (per joint: path rms / path max / hold mean |e|, mrad)")
    json.dump(res, open("cand.json", "w"), indent=1)
