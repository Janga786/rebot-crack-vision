"""Fit the friction levels for the runner's opt-in friction feed-forward (~/rebot_setup/ff_laws.py DahlFriction) from the
run logs and write config/robot/friction_model.yaml (schema crackvision.friction_model/1).
OFFLINE ONLY: reads D.pkl (build_dataset.py) from the current directory; nothing here talks to the arm.

Model per joint (moving samples, both directions, fitted jointly with the gravity bodies as fit_model.py does):
    tau = G(q) + (f0 + mu*|G_cur(q)|) * sign(v) + b*v + J*a
mu (the part of the friction that grows with the gravity load) is fitted for J2 only: J3's load spans only 6.5-8 Nm,
J4-J6 carry almost none, so for them mu is fixed at 0. J1 has no gravity: tau = f0*sign(v) + b*v + J*a.
DahlFriction has no viscous term; f0 is the zero-speed (Coulomb) level, which is what matters at trace speed and at
the end of a move. Cross-check: the model-free friction of friction_vs_load.py (half the gap between the median
torque-minus-gravity moving one way and the other, per gravity-load bin).

  python3 make_friction_model.py [--out FILE] [--exclude RUN ...] [--no-loro]
"""
import sys, os, json, argparse, datetime, numpy as np
import kin, fit_model as I

REPO = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
sys.path.insert(0, os.path.join(REPO, "src"))
from crackvision.gravity_model import dump_model_text          # same file style as gravity_model.yaml

ETA, Z0 = 0.9, 0.0015                    # the values the study simulated (candidate D)
KP = {"j1": 100.0, "j2": 100.0, "j3": 80.0, "j4": 40.0, "j5": 40.0, "j6": 40.0}
LOAD_JOINTS = ("j2",)                    # joints with a fitted load term
NPI = len(I.pi_cur)


def fit_joint(Dset, lam=1e-3):
    """fit_model.fit with the load term only on LOAD_JOINTS. Returns x = [gravity params, per joint (f0, mu, b, J)]."""
    A, b, _ = I.build(Dset, I.pi_cur)
    for ji, j in enumerate(kin.JS):
        if j not in LOAD_JOINTS:
            A[:, NPI + 4 * ji + 1] = 0.0
    x0 = np.r_[I.pi_cur, np.zeros(A.shape[1] - NPI)]
    R = np.eye(A.shape[1]) * np.sqrt(lam * len(b)); R[NPI:, NPI:] *= 0.01
    return x0 + np.linalg.lstsq(np.vstack([A, R]), np.r_[b - A @ x0, np.zeros(A.shape[1])], rcond=None)[0]


def fit_j1(Dset):
    """J1 (vertical axis): tau = f0*sign(v) + b*v + J*a."""
    A, b = [], []
    for r in Dset:
        k = I.rows(r, "j1", 2); x = r["j1"]
        A.append(np.c_[np.sign(x["v"][k]), x["v"][k], x["a"][k]]); b.append(x["tau"][k])
    return np.linalg.lstsq(np.vstack(A), np.concatenate(b), rcond=None)[0]


def params(x, xj1):
    """-> {joint: dict(f0, mu, b, J)} from the fits."""
    out = {"j1": dict(f0=float(xj1[0]), mu=0.0, b=float(xj1[1]), J=float(xj1[2]))}
    for ji, j in enumerate(kin.JS):
        f = x[NPI + 4 * ji:NPI + 4 * ji + 4]
        out[j] = dict(f0=float(f[0]), mu=float(f[1]), b=float(f[2]), J=float(f[3]))
    return out


def model_free(Dset, x, xj1):
    """friction_vs_load.py's estimate: per gravity-load bin, half the difference of the median torque - gravity - J*a
    moving + and moving -. Returns {joint: dict(level (count-weighted mean over bins), bins [(mean |load|, F, n)],
    line (a, b) of F = a + b*|load| through the bins, median |v|)}. A bin is (mean |load|, F, n, median |v|)."""
    out = {}
    for j in ["j1"] + kin.JS:
        G, R, S, V = [], [], [], []
        for r in Dset:
            k = I.rows(r, j, 2); xx = r[j]
            if j == "j1":
                Yg = np.zeros(len(k)); Jm = xj1[2]
            else:
                ji = kin.JS.index(j); Yg = r["Y"][j][k] @ x[:NPI]; Jm = x[NPI + 4 * ji + 3]
            G.append(Yg); R.append(xx["tau"][k] - Yg - Jm * xx["a"][k]); S.append(np.sign(xx["v"][k])); V.append(np.abs(xx["v"][k]))
        G, R, S, V = map(np.concatenate, (G, R, S, V))
        edges = [-np.inf, np.inf] if j == "j1" else np.linspace(np.percentile(G, 1), np.percentile(G, 99), 9)
        bins = []
        for b0, b1 in zip(edges[:-1], edges[1:]):
            m = (G >= b0) & (G < b1)
            if (m & (S > 0)).sum() > 100 and (m & (S < 0)).sum() > 100:
                F = (np.median(R[m & (S > 0)]) - np.median(R[m & (S < 0)])) / 2
                bins.append((float(np.mean(np.abs(G[m]))), float(F), int(min((m & (S > 0)).sum(), (m & (S < 0)).sum())),
                             float(np.median(V[m]))))
        L, F, n, _ = (np.array(c, float) for c in zip(*bins))
        line = np.polyfit(L, F, 1, w=np.sqrt(n))[::-1] if len(bins) >= 3 and np.ptp(L) > 0.5 else (np.average(F, weights=n), 0.0)
        out[j] = dict(level=float(np.average(F, weights=n)), bins=bins, line=(float(line[0]), float(line[1])),
                      median_speed=float(np.median(V)))
    return out


def residual(r, j, p, x):
    """moving samples of run r: tau - (gravity + friction model + viscous + inertia), Nm."""
    k = I.rows(r, j, 1); xx = r[j]
    if len(k) < 50:
        return np.zeros(0)
    if j == "j1":
        g = np.zeros(len(k)); load = g
    else:
        g = r["Y"][j][k] @ x[:NPI]; load = np.abs(r["Y"][j][k] @ I.pi_cur)
    m = g + (p[j]["f0"] + p[j]["mu"] * load) * np.sign(xx["v"][k]) + p[j]["b"] * xx["v"][k] + p[j]["J"] * xx["a"][k]
    return xx["tau"][k] - m


def loro(Dset):
    """leave-one-run-out rms of the torque residual per joint (moving samples), Nm."""
    acc = {j: [] for j in ["j1"] + kin.JS}
    for r in Dset:
        rest = [q for q in Dset if q is not r]
        x = fit_joint(rest); p = params(x, fit_j1(rest))
        for j in acc:
            acc[j].append(residual(r, j, p, x))
    return {j: float(np.sqrt(np.mean(np.concatenate(v) ** 2))) for j, v in acc.items()}


def fit_on_bins(pj, bins):
    """the half-gap the fitted model predicts on the model-free bins (f0 + mu*|load| + b*median |v|), same weights:
    compares like with like (the model-free number includes the viscous part at the samples' speeds)."""
    L, F, n, V = (np.array(c, float) for c in zip(*bins))
    return float(np.average(pj["f0"] + pj["mu"] * L + pj["b"] * V, weights=n))


def joints_block(p):
    return {j: {"f0_nm": round(p[j]["f0"], 3), "mu": round(max(p[j]["mu"], 0.0), 3), "eta": ETA, "z0_rad": Z0}
            for j in ["j1"] + kin.JS}


HEADER = """config/robot/friction_model.yaml - friction levels for the B601-DM friction feed-forward
(crackvision.friction_model/1, written by tools/control_research/make_friction_model.py;
docs/motion/CONTROL_RESEARCH_2026-11-17.md sections 2.4, 2.5, 4 and 10).
YAML in JSON style: the runner's environment has no PyYAML and reads it with json. Do not hand-edit: refit instead.
Used only when the operator passes ~/rebot_setup/demo_move.py --friction-model THIS_FILE (per run, together with
--gravity-model). Without the flag the runner keeps its flat friction x tanh(v_ref / 0.02) term.
The runner (ff_laws.DahlFriction) sends eta * (f0_nm + mu * |gravity feed-forward|) on the side the reference last
moved to, switched over about z0_rad of reference travel after a reversal; only "schema" and "joints" are read.
How it was made: least squares on the moving samples of the 2026-11-11 and 11-15 runs, both directions, gravity
bodies fitted jointly (fit_model.py), torque = G + (f0 + mu*|G|) sign(v) + b v + J a; mu fitted for J2 only.
"model_free_nm" = half the gap between the median torque - gravity moving + and moving -, per gravity-load bin
(count-weighted mean); "fit_on_the_same_bins_nm" = what the fit predicts for those bins, including its viscous part at
their speeds. f0_nm is the zero-speed level: J4's friction rises from about 0.04 Nm below 0.01 rad/s to 0.12 Nm at
0.05 rad/s (viscous 0.4 Nm s/rad), so its model-free number (0.12, at a median 0.07 rad/s) is twice its f0."""


def build_doc(Dset, x, xj1, loro_rms=None, exclude=()):
    p = params(x, xj1); mf = model_free(Dset, x, xj1)
    prov = {}
    for j in ["j1"] + kin.JS:
        e = dict(f0_nm=round(p[j]["f0"], 3), mu=round(p[j]["mu"], 3), viscous_nm_s_rad=round(p[j]["b"], 3),
                 inertia_kg_m2=round(p[j]["J"], 4), model_free_nm=round(mf[j]["level"], 3),
                 model_free_median_speed_rad_s=round(mf[j]["median_speed"], 3),
                 fit_on_the_same_bins_nm=round(fit_on_bins(p[j], mf[j]["bins"]), 3))
        if j in LOAD_JOINTS:
            e["model_free_line"] = {"f0_nm": round(mf[j]["line"][0], 3), "mu": round(mf[j]["line"][1], 3)}
            e["model_free_bins"] = [[round(L, 2), round(F, 3)] for L, F, *_ in mf[j]["bins"]]
        if loro_rms:
            e["loro_residual_nm"] = round(loro_rms[j], 3); e["loro_residual_mrad"] = round(loro_rms[j] / KP[j] * 1e3, 1)
        prov[j] = e
    return {
        "schema": "crackvision.friction_model/1",
        "created_utc": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "producer": "tools/control_research/make_friction_model.py",
        "runs": [f"{r['name']} ({r['day']})" for r in Dset],
        "excluded_runs": list(exclude),
        "method": "moving samples (|v| > 0.004 rad/s, not settle, regular cycles), both directions; gravity bodies "
                  "fitted jointly (ridge toward gravity_model.yaml); load = |gravity of gravity_model.yaml|; mu for J2 "
                  "only; eta 0.9 and z0 0.0015 rad as simulated (candidate D)",
        "fit": prov,
        "runner_flat_friction_nm": {"j1": 1.0, "j2": 1.0, "j3": 2.0, "j4": 0.5, "j5": 0.3, "j6": 0.1},
        "joints": joints_block(p),
    }


def make(Dset, out, exclude=(), with_loro=True):
    x = fit_joint(Dset); xj1 = fit_j1(Dset)
    doc = build_doc(Dset, x, xj1, loro(Dset) if with_loro else None, exclude)
    with open(out, "w") as f:
        f.write(dump_model_text(doc, HEADER))
    return doc


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(REPO, "config", "robot", "friction_model.yaml"))
    ap.add_argument("--exclude", nargs="*", default=[], help="run names to leave out (leave-one-run-out files)")
    ap.add_argument("--no-loro", action="store_true")
    a = ap.parse_args()
    Dset = [r for r in I.D if r["name"] not in a.exclude]
    doc = make(Dset, a.out, a.exclude, not a.no_loro)
    sys.path.insert(0, os.path.expanduser("~/rebot_setup"))
    import ff_laws                                              # read-only: the runner's own loader
    joints, sha = ff_laws.load_friction_model(a.out)
    print(f"wrote {a.out} (sha256 {sha[:16]}..., loads with ff_laws.load_friction_model: {sorted(joints)})")
    print(f"{'joint':5s} {'f0':>6s} {'mu':>6s} {'b':>7s} | {'model-free':>10s} at median |v| {'':4s} fit, same bins | LORO rms")
    for j, e in doc["fit"].items():
        print(f"{j:5s} {e['f0_nm']:6.3f} {e['mu']:6.3f} {e['viscous_nm_s_rad']:7.3f} | {e['model_free_nm']:10.3f} "
              f"{e['model_free_median_speed_rad_s']:8.3f} rad/s {e['fit_on_the_same_bins_nm']:8.3f}"
              + (f" | {e['loro_residual_nm']:.3f} Nm ({e['loro_residual_mrad']} mrad)" if "loro_residual_nm" in e else "")
              + (f"   model-free line {e['model_free_line']['f0_nm']} + {e['model_free_line']['mu']}|load|" if "model_free_line" in e else ""))
