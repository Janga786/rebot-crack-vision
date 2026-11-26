"""Gravity refit including the 2026-11-15 runs, with J2's load-dependent friction fitted alongside so that friction is
not folded into gravity. Writes config/robot/gravity_model_2026-11-17.yaml (crackvision.gravity_model/1); it NEVER
touches config/robot/gravity_model.yaml (the file in force). OFFLINE ONLY: reads D.pkl (build_dataset.py) from the
current directory and, for a check at the poses of the old fit, the 2026-10 show-run logs in ~/rebot_setup/runs.

Why not tools/fit_gravity_model.py as it is: it fits one flat Coulomb level (+ viscous) per joint on moving samples
with |v_ref| > 0.03 rad/s, and moves unpaired holds back by one flat static band. J2's friction grows from about 0.5
to 2.5 Nm with its gravity load (docs/motion/CONTROL_RESEARCH_2026-11-17.md 2.4); with a flat level the load-dependent
part, sign(v)*|load|, is only cancelled where both directions are equally represented at every load, and the slow
trace rows (|v_ref| < 0.03, most of the 11-15 data) are not used at all.
Here: fit_model.py's joint regression (every moving sample of the 16 runs of 11-11 and 11-15, both directions,
gravity per link (m, m*r) with a ridge toward the model in force, friction (f0 + mu*|load|) sign(v) + b v + J a,
mu for J2 only, as make_friction_model.py), with the samples where the forearm can touch its rest (J3 > -0.05 rad)
left out as tools/fit_gravity_model.py does. The change of each link's (m, m*r) from the URDF becomes point masses
by tools/fit_gravity_model.py's bodies_to_extra (the runner accepts kg in [-0.5, 2], |xyz| <= 1 m).

Out-of-sample check, old (fitted 11-11, has never seen 11-15) vs new (refitted without the run under test), on each
of the nine 11-15 runs, moving samples of both directions:
  centre   the gravity error with friction removed symmetrically: per gravity-load bin, the mean of the median
           (torque - gravity - J a) moving + and moving -; rms over bins and runs, Nm (and mrad at the joint's kp)
  full     rms of torque - (gravity + friction + viscous + inertia), the friction refitted for each gravity model
           on the same other runs
  show     the centre error on the seven 2026-10 show runs (part of the old fit's data, not of the new one)

  python3 make_gravity_refit.py [--out FILE]
"""
import sys, os, glob, json, argparse, datetime, hashlib, numpy as np
from scipy.signal import savgol_filter
import kin, fit_model as I, make_friction_model as M
from load import load, RUNS, J

REPO = M.REPO
sys.path.insert(0, os.path.join(REPO, "tools"))
import fit_gravity_model as FGM                               # bodies_to_extra, Body (point-mass conversion)
from crackvision import gravity_model as gmod

NPI = M.NPI; KP = M.KP; JS = kin.JS
FOLD_J3 = -0.05
PI_URDF = kin.pi_of()
OLD_FILE = os.path.join(REPO, "config", "robot", "gravity_model.yaml")
SHOW_GLOBS = ["traj_figure8_202610*.csv", "traj_heart_202610*.csv", "traj_showreel_202610*.csv", "traj_box_202610*.csv"]


def rows(r, j, sub=4):
    k = I.rows(r, j, sub)
    return k[r["j3"]["q"][k] < FOLD_J3]


def build(Dset):
    """fit_model.build with the fold rows left out and the load term on J2 only."""
    A, b = [], []
    for r in Dset:
        for ji, j in enumerate(JS):
            k = rows(r, j); x = r[j]; Y = r["Y"][j][k]
            s = np.sign(x["v"][k]); load = np.abs(Y @ I.pi_cur)
            F = np.zeros((len(k), 4 * len(JS)))
            F[:, 4 * ji] = s; F[:, 4 * ji + 1] = s * load if j in M.LOAD_JOINTS else 0.0
            F[:, 4 * ji + 2] = x["v"][k]; F[:, 4 * ji + 3] = x["a"][k]
            w = {"j2": 1, "j3": 1, "j4": 3, "j5": 6, "j6": 6}[j]
            A.append(np.c_[Y, F] * w); b.append(x["tau"][k] * w)
    return np.vstack(A), np.concatenate(b)


def refit(Dset, lam=1e-3):
    """gravity + friction, ridge toward the model in force (as fit_model.fit)."""
    A, b = build(Dset)
    x0 = np.r_[I.pi_cur, np.zeros(A.shape[1] - NPI)]
    R = np.eye(A.shape[1]) * np.sqrt(lam * len(b)); R[NPI:, NPI:] *= 0.01
    return x0 + np.linalg.lstsq(np.vstack([A, R]), np.r_[b - A @ x0, np.zeros(A.shape[1])], rcond=None)[0]


def friction_given(Dset, pi_g):
    """friction (+ viscous, inertia) fitted with the gravity held at pi_g: the same treatment for the old model."""
    A, b = build(Dset)
    b = b - A[:, :NPI] @ pi_g; Af = A[:, NPI:]
    keep = np.abs(Af).sum(axis=0) > 0
    f = np.zeros(Af.shape[1]); f[keep] = np.linalg.lstsq(Af[:, keep], b, rcond=None)[0]
    return np.r_[pi_g, f]


def gravity(r, j, k, pi_g):
    return r["Y"][j][k] @ pi_g


def centre_bins(r, j, x, edges, nmin=50):
    """[(centre Nm, n)] per gravity-load bin of run r (edges on the old model's load): mean of the medians of
    torque - gravity - J a moving + and moving -, i.e. the gravity error with the friction removed symmetrically."""
    k = rows(r, j, 1); xx = r[j]
    if len(k) < 2 * nmin:
        return []
    ji = JS.index(j); Jm = x[NPI + 4 * ji + 3] if len(x) > NPI else 0.0
    R = xx["tau"][k] - gravity(r, j, k, x[:NPI]) - Jm * xx["a"][k]
    L = gravity(r, j, k, I.pi_cur); S = np.sign(xx["v"][k])
    out = []
    for b0, b1 in zip(edges[:-1], edges[1:]):
        m = (L >= b0) & (L < b1)
        if (m & (S > 0)).sum() >= nmin and (m & (S < 0)).sum() >= nmin:
            out.append(((np.median(R[m & (S > 0)]) + np.median(R[m & (S < 0)])) / 2, int((m).sum())))
    return out


def full_resid(r, j, x):
    k = rows(r, j, 1); xx = r[j]
    if len(k) < 50:
        return np.zeros(0)
    ji = JS.index(j); f = x[NPI + 4 * ji:NPI + 4 * ji + 4]
    load = np.abs(r["Y"][j][k] @ I.pi_cur)
    m = gravity(r, j, k, x[:NPI]) + (f[0] + f[1] * load) * np.sign(xx["v"][k]) + f[2] * xx["v"][k] + f[3] * xx["a"][k]
    return xx["tau"][k] - m


def wrms(cs):
    if not cs:
        return float("nan"), float("nan")
    c = np.array([a for a, _ in cs]); n = np.array([b for _, b in cs], float)
    return float(np.sqrt(np.average(c ** 2, weights=n))), float(np.average(c, weights=n))


def edges_for(Dset, j):
    L = np.concatenate([gravity(r, j, rows(r, j, 2), I.pi_cur) for r in Dset])
    return np.linspace(np.percentile(L, 1), np.percentile(L, 99), 9)


def run_dict(path):
    """a show run in the D.pkl layout (as build_dataset.py)."""
    d = load(path); dt = 0.005
    r = {"name": os.path.basename(path)[:-4], "day": os.path.basename(path)[-20:-12], "t": d["t"], "mode": d["mode"],
         "Y": kin.regressor({n: d[n + "_pos"] for n in J[:6]})}
    for n in J[:6]:
        r[n] = dict(q=d[n + "_pos"], ref=d[n + "_ref"], tau=d[n + "_torq"], ff=d[n + "_ff"], vm=d[n + "_vel"],
                    v=savgol_filter(d[n + "_pos"], 41, 3, deriv=1, delta=dt), a=savgol_filter(d[n + "_pos"], 61, 3, deriv=2, delta=dt))
    return r


def compare(D):
    """old vs new out of sample. Returns the report dict."""
    D15 = [r for r in D if r["day"] == "20261115"]
    edges = {j: edges_for(D15, j) for j in JS}
    acc = {m: {j: dict(c=[], f=[]) for j in JS} for m in ("old", "new")}
    for r in D15:
        rest = [q for q in D if q is not r]
        xs = {"new": refit(rest), "old": friction_given(rest, I.pi_cur)}
        for m, x in xs.items():
            for j in JS:
                acc[m][j]["c"] += centre_bins(r, j, x, edges[j]); acc[m][j]["f"].append(full_resid(r, j, x))
    rep = {"runs": [r["name"] for r in D15], "per_joint": {}}
    for j in JS:
        e = {}
        for m in ("old", "new"):
            rc, mc = wrms(acc[m][j]["c"]); f = np.concatenate(acc[m][j]["f"])
            e[m] = {"centre_rms_nm": round(rc, 3), "centre_mean_nm": round(mc, 3), "centre_rms_mrad": round(rc / KP[j] * 1e3, 2),
                    "full_rms_nm": round(float(np.sqrt(np.mean(f ** 2))), 3), "n_bins": len(acc[m][j]["c"])}
        rep["per_joint"][j] = e
    # the old fit's own ground: the 2026-10 show runs (gravity part only; their gains and speeds differ)
    show = []
    for g in SHOW_GLOBS:
        show += sorted(glob.glob(os.path.join(RUNS, g)))
    S = [run_dict(p) for p in show]
    xn = refit(D)
    rep["show_runs"] = {"runs": [r["name"] for r in S], "per_joint": {}}
    for j in JS:
        ed = edges_for(S, j); e = {}
        for m, x in (("old", friction_given(D, I.pi_cur)), ("new", xn)):
            rc, mc = wrms(sum((centre_bins(r, j, x, ed, 25) for r in S), []))
            e[m] = {"centre_rms_nm": round(rc, 3), "centre_mean_nm": round(mc, 3)}
        rep["show_runs"]["per_joint"][j] = e
    return rep


HEADER = """config/robot/gravity_model_2026-11-17.yaml - REFIT of the B601-DM gravity feed-forward on the 2026-11-11 and
11-15 runs (crackvision.gravity_model/1, written by tools/control_research/make_gravity_refit.py;
docs/motion/CONTROL_RESEARCH_2026-11-17.md section 10). NOT the file in force: that is config/robot/gravity_model.yaml.
YAML in JSON style: the runner's environment has no PyYAML and reads it with json. Do not hand-edit: refit instead.
Used only if the operator passes ~/rebot_setup/demo_move.py --gravity-model THIS_FILE (per run).
Fitted jointly with friction (f0 + mu*|load|) sign(v) + viscous + inertia, mu on J2 (its friction grows with load),
so the friction is not folded into gravity; the bodies are the change of each link's mass and first moment from the
URDF (equivalent point masses: only each link's total mass and first moment mean anything).
"residuals" holds the out-of-sample comparison with the file in force; read "recommendation" before using it."""


def model_doc(x, D, rep, n_rows):
    names = []
    bodies_spec = []; theta = []
    for k, L in enumerate(kin.LINKS):
        d = x[4 * k:4 * k + 4] - PI_URDF[4 * k:4 * k + 4]
        if np.abs(d).max() < 1e-5:
            continue
        bodies_spec.append(FGM.Body(f"{L}_delta", L, "free")); theta += list(d)
    extra = FGM.bodies_to_extra(bodies_spec, np.array(theta), names)
    bodies = [{"link": l, "xyz": [round(float(v), 5) for v in xyz], "kg": round(float(kg), 4), "from": n}
              for (l, xyz, kg), n in zip(extra, names)]
    vr = {}
    for j in JS:
        q = np.concatenate([r[j]["q"][rows(r, j, 1)] for r in D])
        vr[j] = [round(float(q.min()), 3), round(float(q.max()), 3)]
    old = gmod.read_model_text(open(OLD_FILE).read())
    crack = old.get("extrapolated_joints", {})
    outside = {k: v for k, v in crack.items() if k in vr and (v[0] < vr[k][0] - 0.05 or v[1] > vr[k][1] + 0.05)}
    return {
        "schema": gmod.SCHEMA,
        "created_utc": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
        "producer": "tools/control_research/make_gravity_refit.py",
        "urdf": {"sha256": gmod.file_sha256(gmod.DEFAULT_URDF), "file": gmod.DEFAULT_URDF.name,
                 "note": "the runner's ~/rebot_setup/model copy; demo_move.py --gravity-model refuses any other"},
        "bodies": bodies,
        "scale": {k: 1.0 for k in JS},
        "scale_note": "per-joint gravity scale the runner uses WITH this model; j1 is vertical",
        "fit": {"date": datetime.date.today().isoformat(), "runs": [f"{r['name']} ({r['day']})" for r in D],
                "starting_from": "config/robot/gravity_model.yaml (ridge toward it; created " + str(old.get("created_utc")) + ")",
                "method": "fit_model.py joint regression: every moving sample (|v| > 0.004 rad/s, regular cycles, not "
                          "settle), both directions, J3 > -0.05 rad left out (forearm rest); friction (f0 + mu*|load|) "
                          "sign(v) + b v + J a per joint, mu on J2 only; rows weighted 1/1/3/6/6 for J2..J6",
                "n_rows": n_rows,
                "friction_fitted": {j: {"f0_nm": round(float(x[NPI + 4 * i]), 3), "mu": round(float(x[NPI + 4 * i + 1]), 3),
                                        "viscous_nm_s_rad": round(float(x[NPI + 4 * i + 2]), 3)} for i, j in enumerate(JS)}},
        "residuals": rep,
        "valid_range": vr,
        "valid_range_note": "per-joint min/max of the fitted moving samples (a box, not their convex hull); j1 is vertical",
        "extrapolated": bool(outside),
        "extrapolated_joints": outside,
        "extrapolation_note": ("the crack-trajectory ranges listed in gravity_model.yaml reach beyond the fitted poses on "
                               "these joints") if outside else "the crack-trajectory ranges of gravity_model.yaml lie inside the fitted range",
    }


def verify(path, x):
    """the frozen runner loader + the repo's replica of its checks + the runner's gravity.py against the regression."""
    fro = os.path.join(REPO, "evidence", "operator", "rebot_setup_runner_2026-11-11")
    sys.path.insert(0, fro); sys.path.insert(1, os.path.expanduser("~/rebot_setup"))     # gravity.py, first_move_j1.py
    import demo_move as frozen
    assert os.path.dirname(os.path.abspath(frozen.__file__)) == fro, frozen.__file__
    gm = frozen.load_gravity_model(path)
    probs = gmod.runner_problems(gmod.read_model_text(open(path).read()))
    import gravity
    G = gravity.GravityModel(extra=tuple(gm["extra"]))
    rng = np.random.default_rng(1); worst = 0.0
    for _ in range(200):
        q = {f"j{i}": float(rng.uniform(-1.6, 1.6)) for i in range(1, 7)}
        a = G.hold_torques(q); Y = kin.regressor({k: np.array([v]) for k, v in q.items()})
        worst = max(worst, max(abs(a[j] - float(Y[j][0] @ x[:NPI])) for j in JS))
    return gm, probs, worst


def make(D, out, with_compare=True, exclude=()):
    """fit on D, write the file, verify it. Returns (doc, x, (frozen loader result, runner_problems, worst diff))."""
    assert os.path.abspath(out) != os.path.abspath(OLD_FILE), "never overwrite the file in force"
    x = refit(D)
    rep = compare(D) if with_compare else {"note": "leave-one-run-out file for runner_laws_in_twin.py",
                                           "excluded_runs": list(exclude)}
    rep["recommendation"] = ("keep config/robot/gravity_model.yaml. This refit is better out of sample on the 11-15 runs on "
                             "every joint, but only by 0.02 to 0.05 Nm (under 0.5 mrad); in the twin it takes 0.25 mm off "
                             "the rms of the two crack traces with the friction law alone and nothing with the observer on, "
                             "and at the 2026-10 show-run poses J4-J6 get slightly worse (J6 0.01 -> 0.09 Nm). "
                             "docs/motion/CONTROL_RESEARCH_2026-11-17.md section 10")
    doc = model_doc(x, D, rep, int(build(D)[0].shape[0]))
    with open(out, "w") as f:
        f.write(gmod.dump_model_text(doc, HEADER))
    return doc, x, verify(out, x)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(REPO, "config", "robot", "gravity_model_2026-11-17.yaml"))
    a = ap.parse_args()
    D = I.D
    doc, x, (gm, probs, worst) = make(D, a.out)
    rep = doc["residuals"]
    print(f"wrote {a.out}: {len(doc['bodies'])} bodies, {sum(b['kg'] for b in doc['bodies']):.3f} kg extra")
    print(f"  frozen runner loader: OK ({len(gm['extra'])} bodies, urdf {gm['urdf_sha256'][:12]}...); runner_problems: {probs or 'none'}")
    print(f"  runner gravity.py vs the regression at 200 random poses: max |diff| {worst:.2e} Nm")
    print("  out of sample on the 11-15 runs (old = in force, fitted 11-11; new = refitted without the run):")
    print("  joint | centre rms old -> new Nm (mrad) | centre mean old / new | full residual rms old -> new | show runs centre rms old -> new")
    for j in JS:
        o, n = rep["per_joint"][j]["old"], rep["per_joint"][j]["new"]; so, sn = rep["show_runs"]["per_joint"][j]["old"], rep["show_runs"]["per_joint"][j]["new"]
        print(f"  {j}    | {o['centre_rms_nm']:.3f} -> {n['centre_rms_nm']:.3f} ({o['centre_rms_mrad']:.2f} -> {n['centre_rms_mrad']:.2f}) | "
              f"{o['centre_mean_nm']:+.3f} / {n['centre_mean_nm']:+.3f} | {o['full_rms_nm']:.3f} -> {n['full_rms_nm']:.3f} | "
              f"{so['centre_rms_nm']:.3f} -> {sn['centre_rms_nm']:.3f}")
    print("  bodies:", json.dumps(doc["bodies"]))
    print("  valid_range:", doc["valid_range"], "extrapolated:", doc["extrapolated_joints"])
