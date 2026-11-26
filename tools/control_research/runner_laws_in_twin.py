"""The runner's real feed-forward laws in the twin: ~/rebot_setup/ff_laws.py (DahlFriction, SlowObserver; imported
read-only) with the real config files (config/robot/friction_model.yaml, ff_observer.yaml, gravity_model.yaml and
gravity_model_2026-11-17.yaml), scored exactly as candidates.py does.
OFFLINE ONLY: reads D.pkl and x_11-11.npy from the current directory, writes runner_laws.json, a figure, and the
leave-one-run-out config files under ./loro/. Nothing here opens the motor bus.

  A    as run: gravity_model.yaml + flat friction x tanh(v_ref / 0.02) (the runner's model_feed_forward)
  D'   gravity_model.yaml + DahlFriction(friction_model.yaml)
  E'   D' with gravity_model_2026-11-17.yaml
  G'   E' + SlowObserver(ff_observer.yaml); mode "hold" in settle / to_zero / wait_go, "run" in path / chain_hold /
       final_hold; ref_moving = any arm joint's |v_ref| > 1e-4 rad/s in that cycle; dt = the logged cycle period
Every law ends in the runner's cap rule: extra = friction (+ observer); where |gravity + extra| would pass cap - 0.05 Nm
and |gravity| <= cap, extra gives way so the total sits at cap - 0.05 (cap 10 Nm J1-J3, 2.5 Nm J4-J6).
Each of D', E', G' is run twice: with the config files as written (fitted on all 16 runs, so in-sample for the run
under test) and leave-one-run-out (friction and gravity files refitted without the run under test, same code).

The study's own candidate laws A, D, E, G (candidates.py) go through the same pipeline for a side-by-side.

  python3 runner_laws_in_twin.py [FIGURE_DIR]
"""
import sys, os, math, json, multiprocessing as mp, numpy as np
import kin, fit_model as I, twin as W, candidates as C, make_friction_model as M, make_gravity_refit as GR

sys.path.insert(0, os.path.expanduser("~/rebot_setup"))
import ff_laws                                                     # the runner's own classes, read-only

CFG = os.path.join(M.REPO, "config", "robot")
F_FRIC, F_OBS = os.path.join(CFG, "friction_model.yaml"), os.path.join(CFG, "ff_observer.yaml")
F_GOLD, F_GNEW = os.path.join(CFG, "gravity_model.yaml"), os.path.join(CFG, "gravity_model_2026-11-17.yaml")
MARGIN = 0.05
HOLD_MODES, RUN_MODES = {"settle", "to_zero", "wait_go"}, {"path", "chain_hold", "final_hold"}
VREF_ZERO = 1e-4
D = W.D; JA = ["j1"] + kin.JS; EVAL = C.EVAL; TRACES = ("spec05_first", "spec06_first", "spec07_first")
FSCALES = (1.0, 0.7, 1.3)


def gravity_pi(path):
    """the file through the frozen runner loader -> the regression's parameter vector (kin.pi_of(extra))."""
    pi = kin.pi_of(GR.gmod.extra_bodies(GR.gmod.read_model_text(open(path).read())))
    gm, probs, worst = GR.verify(path, pi)                         # frozen loader, its checks, runner gravity.py
    assert not probs and worst < 1e-6, (path, probs, worst)
    pi2 = kin.pi_of(list(gm["extra"]))
    assert np.allclose(pi, pi2)
    return pi2


# ---- configurations: all-runs files and leave-one-run-out files --------------------------------------------------
os.makedirs("loro", exist_ok=True)
FRIC = {"all": ff_laws.load_friction_model(F_FRIC)[0]}
OBS_J, OBS_TOP, _ = ff_laws.load_observer(F_OBS)
PI_OLD = gravity_pi(F_GOLD); PI_NEW = {"all": gravity_pi(F_GNEW)}
assert np.allclose(PI_OLD, I.pi_cur), "gravity_model.yaml through the loader != the twin's current model"
for name in EVAL:
    rest = [q for q in D if q["name"] != name]
    fp, gp = f"loro/friction_model_wo_{name}.yaml", f"loro/gravity_model_wo_{name}.yaml"
    M.make(rest, fp, exclude=[name], with_loro=False)
    FRIC[name] = ff_laws.load_friction_model(fp)[0]
    GR.make(rest, gp, with_compare=False, exclude=[name])
    PI_NEW[name] = gravity_pi(gp)

REF_MOVING = {}; DT = {}
for r in D:
    REF_MOVING[r["name"]] = np.max(np.abs(np.vstack([r[j]["vref"] for j in JA])), axis=0) > VREF_ZERO
    DT[r["name"]] = np.r_[0.005, np.diff(r["t"])]


def obs_mode(m):
    if m in HOLD_MODES:
        return "hold"
    if m in RUN_MODES:
        return "run"
    raise ValueError(f"log mode {m!r} not mapped")


def make_law(kind, fit="all", observer=False):
    """kind 'A' (as run) or 'dahl'; fit 'all' or 'loro'; gravity 'old' unless kind ends in E/G (new)."""
    grav_new = kind in ("E", "G")

    def law(s, k, j, r, qr, vr, qm, T):
        key = "all" if fit == "all" else r["name"]
        if not s:
            s["fr"] = ff_laws.DahlFriction({j: FRIC[key][j]})
            s["ob"] = ff_laws.SlowObserver({j: OBS_J[j]}, **OBS_TOP) if observer else None
            s["trim"] = []; s["frozen"] = []
        pi = PI_NEW[key] if grav_new else PI_OLD
        g = 0.0 if j == "j1" else float(r["Y"][j][k] @ pi)
        if kind == "A":
            extra = W.F_OLD[j] * math.tanh(vr / 0.02)
        else:
            extra = s["fr"].update({j: qr}, {j: g})[j]
        if s["ob"] is not None:
            extra += s["ob"].update({j: qr}, {j: qm}, {j: W.KP[j]}, DT[r["name"]][k], bool(REF_MOVING[r["name"]][k]),
                                    obs_mode(r["mode"][k]))[j]
            s["frozen"].append(s["ob"].frozen)
        cap = W.CAP[j]; lim = cap - MARGIN; trimmed = False
        if abs(g + extra) > lim and abs(g) <= cap:               # the runner's cap rule (model_feed_forward)
            extra = math.copysign(lim, g + extra) - g; trimmed = True
        s["trim"].append(trimmed)
        law.last = s
        return g + extra
    return law


LAWS = {"A  as run": make_law("A"),
        "D' Dahl friction (all-runs fit)": make_law("D"), "E' D' + refit gravity (all-runs fit)": make_law("E"),
        "G' E' + observer (all-runs fit)": make_law("G", observer=True),
        "D' Dahl friction (leave-one-out)": make_law("D", "loro"), "E' D' + refit gravity (leave-one-out)": make_law("E", "loro"),
        "G' E' + observer (leave-one-out)": make_law("G", "loro", observer=True),
        "D'+obs, gravity in force (all-runs fit)": make_law("D", observer=True),
        "D'+obs, gravity in force (leave-one-out)": make_law("D", "loro", observer=True)}
OURS = list(LAWS)
for k in ("A", "D", "E", "G"):                                   # the study's own laws, same pipeline, for comparison
    n = [c for c in C.CANDS if c.startswith(k + " ")][0]
    LAWS["study " + n] = C.CANDS[n]


def job(args):
    lname, name, j, fs, fsr = args
    r = [q for q in D if q["name"] == name][0]; law = LAWS[lname]
    qs, _, _ = W.simulate(r, j, law, fscale=fs, fs_ratio=fsr)
    st = getattr(law, "last", None) if lname in OURS else None
    return args, qs, np.array(st["trim"] if st else []), np.array(st["frozen"] if st else [], bool)


def score(res, lname, fs):
    """candidates.run's scoring on precomputed simulations."""
    acc = {j: dict(rms=[], mx=[], hold=[]) for j in JA}; tip = []; tipmax = []; trim = {j: [0, 0] for j in JA}; per = {}
    for name in EVAL:
        r = [q for q in D if q["name"] == name][0]; Qs = {}
        for j in JA:
            qs, tr, _ = res[(lname, name, j, fs, 1.05)]; Qs[j] = qs
            st = W.stats(r, j, qs)
            for k2 in st: acc[j][k2].append(st[k2])
            if name in TRACES and len(tr):
                a, b = C.trace_block(r); trim[j][0] += int(tr[a:b].sum()); trim[j][1] += b - a
        if name in TRACES:
            a, b = C.trace_block(r); sl = slice(a, b)
            pr = kin.tip({j: r[j]["ref"][sl] for j in JA}); ps = kin.tip({j: Qs[j][sl] for j in JA})
            d = np.linalg.norm(pr - ps, axis=1) * 1e3; tip.append(np.sqrt(np.mean(d ** 2))); tipmax.append(d.max())
            per[name] = (float(tip[-1]), float(d.max()))
    return dict(per_trace=per,joints={j: {k2: float(np.nanmean(v)) if k2 != "mx" else float(np.max(v)) for k2, v in acc[j].items()} for j in JA},
                tip_rms=float(np.mean(tip)), tip_max=float(np.max(tipmax)),
                trace_trim_pct={j: 100.0 * t / n if n else float("nan") for j, (t, n) in trim.items()})


def holds(r):
    m = r["mode"]; out = []; s = None
    for i in range(len(m) + 1):
        if i < len(m) and m[i] == "chain_hold":
            if s is None: s = i
        elif s is not None:
            if r["t"][i - 1] - r["t"][s] > 4: out.append((s, i))
            s = None
    return out


if __name__ == "__main__":
    figdir = sys.argv[1] if len(sys.argv) > 1 else "figs"
    jobs = [(l, n, j, fs, 1.05) for l in LAWS for n in EVAL for j in JA for fs in FSCALES]
    hunt = [(l, "spec07_first", j, 1.0, fsr) for l in ("D' Dahl friction (all-runs fit)", "G' E' + observer (all-runs fit)")
            for j in ("j1", "j2", "j3", "j4") for fsr in (1.05, 1.5)]
    hunt = [h for h in hunt if h not in jobs]
    with mp.get_context("fork").Pool(min(11, os.cpu_count() or 1)) as pool:
        out = pool.map(job, jobs + hunt, chunksize=1)
    res = {a: (qs, tr, fz) for a, qs, tr, fz in out}
    report = {"config": {"friction_model": F_FRIC, "observer": F_OBS, "gravity_old": F_GOLD, "gravity_new": F_GNEW,
                         "friction_all": FRIC["all"], "observer_joints": OBS_J, "observer_top": OBS_TOP}, "scores": {}}
    for fs in FSCALES:
        report["scores"][str(fs)] = {l: score(res, l, fs) for l in LAWS}
        C.show(report["scores"][str(fs)], f"true friction = {fs} x fitted   (per joint: path rms / path max / hold mean |e|, mrad)")
    print("== per scored block, true friction 1.0 / 0.7 / 1.3: rms/max mm. NB candidates.trace_block picks each run's longest"
          " path block: for spec05 that is the 9.4 s first move out of the fold (J3 starts on its rest), not a crack trace")
    for l in LAWS:
        print(f"   {l:42s} " + " | ".join(n[:6] + " " + " ".join("%.1f/%.1f" % tuple(report["scores"][str(fs)][l]["per_trace"][n]) for fs in FSCALES)
                                         for n in TRACES)
              + "  | spec06+07 rms %.2f" % np.mean([report["scores"]["1.0"][l]["per_trace"][n][0] for n in TRACES[1:]]))
    print("== share of the trace time (spec05-07) in which the extra term (friction + observer) is trimmed at the cap, %, true friction 1.0")
    for l in OURS:
        tp = report["scores"]["1.0"][l]["trace_trim_pct"]
        print(f"   {l:42s} " + "  ".join(f"{j} {tp[j]:5.1f}" for j in ("j2", "j3", "j4")))
    # hold hunting test (kalman_and_hunting.py part B) + the freeze rule
    r = [q for q in D if q["name"] == "spec07_first"][0]; t = r["t"]; H = holds(r)
    print("== motion while holding, spec07 (chain_hold > 4 s, after the first 2 s): p-p mrad, moves; after the observer froze:"
          " p-p, moves, freeze time into the hold; hold offset |e| mrad")
    report["hunting"] = {}
    for fsr in (1.05, 1.5):
        print(f"  static/Coulomb ratio {fsr}")
        for l in ("D' Dahl friction (all-runs fit)", "G' E' + observer (all-runs fit)"):
            row = []; rep = {}
            for j in ("j1", "j2", "j3", "j4"):
                qs, _, fz = res[(l, "spec07_first", j, 1.0, fsr)]
                pp = []; mv = 0; eh = []; ppf = []; mvf = 0; tf = []
                for a, b in H:
                    k0 = a + np.searchsorted(t[a:b] - t[a], 2.0); seg = qs[k0:b]
                    pp.append((seg.max() - seg.min()) * 1e3); mv += int(np.sum(np.abs(np.diff(seg)) > 0.9 * W.LSB))
                    eh.append(abs(np.mean(r[j]["ref"][k0:b] - seg)) * 1e3)
                    if len(fz):
                        kf = a + int(np.argmax(fz[a:b])) if fz[a:b].any() else b
                        tf.append(t[kf] - t[a] if kf < b else float("nan")); sf = qs[kf:b]
                        if len(sf) > 1:
                            ppf.append((sf.max() - sf.min()) * 1e3); mvf += int(np.sum(np.abs(np.diff(sf)) > 0.9 * W.LSB))
                rep[j] = dict(pp=float(np.mean(pp)), moves=mv, hold_e=float(np.mean(eh)))
                s = f"{j} p-p {np.mean(pp):.2f} moves {mv:3d}"
                if len(fz):
                    rep[j].update(pp_after_freeze=float(np.max(ppf)) if ppf else None, moves_after_freeze=mvf,
                                  freeze_s=[round(float(v), 3) for v in tf])
                    s += f" | frozen at {np.nanmin(tf):.2f}-{np.nanmax(tf):.2f} s: p-p {max(ppf) if ppf else float('nan'):.2f} moves {mvf}"
                row.append(s + f" |e| {np.mean(eh):.1f}")
                report["hunting"].setdefault(str(fsr), {}).setdefault(l, rep)
            print(f"    {l:36s} " + " || ".join(row))
    json.dump(report, open("runner_laws.json", "w"), indent=1, default=float)
    # figure (style of figures.py: candidates_trace_error.png)
    import matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
    os.makedirs(figdir, exist_ok=True); sc = report["scores"]; names = OURS
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.6)); y = np.arange(len(names))[::-1]
    col = ["0.55"] + ["C0"] * 3 + ["#9ecae1"] * 3 + ["C0", "#9ecae1"]
    real = TRACES[1:]                                            # spec06, spec07: the two crack traces

    def val(s_, n, key):
        if key == "rms3":
            return sc[s_][n]["tip_rms"]
        pt = sc[s_][n]["per_trace"]
        return float(np.mean([pt[t][0] for t in real])) if key == "rms2" else float(max(pt[t][1] for t in real))
    for a, key, ttl in ((ax[0], "rms3", "rms mm, 3 scored blocks (as the study)"),
                        (ax[1], "rms2", "rms mm, the 2 crack traces (spec06, spec07)"),
                        (ax[2], "max2", "worst mm, the 2 crack traces")):
        v = np.array([val("1.0", n, key) for n in names]); lo = np.array([min(val(s_, n, key) for s_ in sc) for n in names])
        hi = np.array([max(val(s_, n, key) for s_ in sc) for n in names])
        a.barh(y, v, color=col); a.errorbar(v, y, xerr=[v - lo, hi - v], fmt="none", ecolor="k", capsize=3, lw=1)
        for yy, vv, c in zip(y, v, col):
            a.text(vv / 2, yy, f"{vv:.1f}", va="center", ha="center", fontsize=8, color="k" if c == "#9ecae1" else "w")
        a.set_yticks(y); a.set_yticklabels(names if a is ax[0] else [""] * len(names), fontsize=8); a.set_title(ttl, fontsize=10)
        a.grid(alpha=.25, axis="x")
    fig.suptitle("Gripper-frame error from the joint errors: the runner's ff_laws.py with the real config files in the simulation "
                 "(dark: files fitted on all runs, light: leave-one-run-out; whiskers: true friction 0.7x to 1.3x the fit)",
                 fontsize=10, y=.995)
    fig.tight_layout(); p = os.path.join(figdir, "runner_laws_in_twin.png"); fig.savefig(p, dpi=110); plt.close(fig)
    print("figure", p)
