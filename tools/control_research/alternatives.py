"""Alternative trace plans for the same crack, predicted under the three feed-forward laws (OFFLINE ONLY).
For spec06 and spec07: plan_trace from the SAME paths3d input and the SAME start pose (last point of seg_003.json) as the
real run, with
  as played (must reproduce seg_004.json; the residual is printed),
  the trace direction reversed (plan_trace(reverse=True): the order of the trace waypoints is reversed before anything else),
  each tool tilt forced to 0, 10, 20, 30 deg (plan_trace(tilts=[t])), in both directions.
Per variant: feasible or not (and why), duration, significant reversals J1-J4 in the trace window, peak |gravity| J2/J3 in the
window, the smooth run's J2 pre-check (gravity_model.worst_ff_gravity against the 10 Nm cap, exactly as smooth_run.py builds
its pose list), predicted gripper-frame error in the trace window (stop to stop) under laws a, b, c.
spec06 was planned on 2026-11-15 with the OLD guard floor 0.07 m (TIP_Z_MIN_M = 0.085; today 0.06), which is what made its hover
0.0702 m; the same value is set here so that the baseline reproduces the file. hover_m 0.05 and sigma_k 3 (the defaults).
Uses the system python3 (numpy 2.x, scipy; crackvision imports there with the repo's src on the path, no ./env.sh needed).

  PYTHONPATH=tools/control_research python3 alternatives.py [--data DIR] [--json out.json]
"""
import argparse, json, logging, os, sys
import numpy as np

import predict_tracking as P

sys.path.insert(0, os.path.join(P.REPO, "src"))
from crackvision import crack_trace as ct                      # noqa: E402
from crackvision import gravity_model as gmod                  # noqa: E402
from crackvision.arm_ik import IKError                         # noqa: E402

DATA = os.path.join(P.REPO, "data")
CASES = {"spec06": dict(hover_m=0.05, sigma_k=3.0, tip_z_min=0.085), "spec07": dict(hover_m=0.045, sigma_k=2.0, tip_z_min=None)}
LAWS = ("a", "b", "c")
LOG = logging.getLogger("alternatives"); LOG.addHandler(logging.NullHandler())


def plan_variant(case, cfg, *, reverse=False, tilt=None):
    doc = json.load(open(os.path.join(DATA, "paths3d", f"{case}_paths3d.json")))
    q_start = np.array(json.load(open(os.path.join(DATA, "crack_trace", f"{case}_smooth", "seg_003.json")))["points"][-1]["positions"])
    old = ct.TIP_Z_MIN_M
    if cfg["tip_z_min"] is not None:
        ct.TIP_Z_MIN_M = cfg["tip_z_min"]
    try:
        t, q, plan = ct.plan_trace(doc, hover_m=cfg["hover_m"], approach_m=0.04, trace_speed=0.02, transit_speed=0.05,
                                   max_tilt_deg=30.0, min_length_m=0.01, all_paths=False, max_segments=1, smooth=5, flat=True,
                                   speed_fraction=0.6, log=LOG, component=0, q_start=q_start, sigma_k=cfg["sigma_k"],
                                   reverse=reverse, tilts=None if tilt is None else [tilt])
    finally:
        ct.TIP_Z_MIN_M = old
    return np.round(t, 6), np.round(q, 6), plan          # as trajectory_doc writes them


def precheck(q):
    """smooth_run.py's J2 pre-check, same pose list."""
    Qc = np.vstack([q[:: max(1, len(q) // 400)], q[-1:], np.linspace(q[-1], np.zeros(6), 40)])
    w = gmod.worst_ff_gravity(Qc)
    return {n: round(w[n]["nm"], 2) for n in ("j2", "j3", "j4")}, list(w["over"])


def evaluate(t, q, plan, slow=2.0):
    hdr = {"crack_trace": {"segments": [{"length_m": plan["segments"][0]["length_m"]}]}}
    res = P.predict(t, q, slow, laws=LAWS)
    win = P.find_trace_window(t, q, hdr, slow)
    w = (win["trace"][0] * slow, win["trace"][1] * slow)
    m = {law: P.metrics(res, w, law) for law in LAWS}
    pc, over = precheck(q)
    return dict(feasible=True, tilt_deg=plan["segments"][0]["tilt_deg"], hover_m=plan["segments"][0]["hover_m"],
                duration_file_s=float(t[-1]), duration_played_s=float(t[-1] * slow), n_points=int(len(t)),
                trace_window_played_s=[round(w[0], 2), round(w[1], 2)], trace_speed_mm_s=round(win["speed_m_s"] * 1000, 2),
                trace_speed_played_mm_s=round(win["speed_m_s"] * 1000 / slow, 2),
                reversals_trace={j: m["a"]["reversals"][j] for j in P.JA[:4]},
                peak_gravity_nm=m["a"]["peak_gravity_nm"], precheck_nm=pc, precheck_over=over,
                tip={law: dict(rms=m[law]["tip_rms_mm"], max=m[law]["tip_max_mm"], height_rms=m[law]["tip_height_rms_mm"],
                               horiz_rms=m[law]["tip_horiz_rms_mm"]) for law in LAWS},
                joint_rms_mrad={law: m[law]["joint_rms_mrad"] for law in LAWS},
                trim={law: res["trim"][law] for law in LAWS}), (res, win)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--data", default="."); ap.add_argument("--json")
    ap.add_argument("--sensitivity", action="store_true", help="also: trace tip rms of four variants with the true friction 0.7x / 1.3x the fit")
    a = ap.parse_args()
    P.stack(a.data)
    out = {}
    for case, cfg in CASES.items():
        out[case] = {}
        # baseline: as played
        t, q, plan = plan_variant(case, cfg)
        f = json.load(open(os.path.join(DATA, "crack_trace", f"{case}_smooth", "seg_004.json")))["points"]
        ft, fq = np.array([p["t_s"] for p in f]), np.array([p["positions"] for p in f])
        resid = (float(np.abs(q - fq).max()), float(np.abs(t - ft).max())) if len(ft) == len(t) else None
        print(f"== {case}: baseline reproduces seg_004.json: (max joint diff rad, max time diff s) = {resid}; hover {plan['segments'][0]['hover_m']}, tilt {plan['segments'][0]['tilt_deg']}")
        out[case]["_baseline_residual"] = resid
        variants = [("as played", dict())] + [(f"reversed", dict(reverse=True))]
        for tilt in (0.0, 10.0, 20.0, 30.0):
            variants += [(f"tilt {tilt:.0f}", dict(tilt=tilt)), (f"tilt {tilt:.0f} reversed", dict(tilt=tilt, reverse=True))]
        seen = {}
        base_speed = None
        for name, kw in variants:
            try:
                t, q, plan = plan_variant(case, cfg, **kw)
            except IKError as e:
                out[case][name] = dict(feasible=False, why=str(e))
                print(f"  {name:20s} NOT FEASIBLE: {e}")
                continue
            key = (q.tobytes(), t.tobytes())
            if key in seen:
                out[case][name] = dict(same_as=seen[key]); print(f"  {name:20s} identical to '{seen[key]}'"); continue
            seen[key] = name
            r, _ = evaluate(t, q, plan)
            out[case][name] = r
            if name == "as played":
                base_speed = r["trace_speed_mm_s"]
            elif name in ("tilt 10", "tilt 20", "tilt 30") and base_speed:
                # the planner slows tilt 0 to keep J3 under 60 % of its speed cap but lets the tilted traces run at the full
                # 20 mm/s, so the tilt rows are also faster. Same trajectory, time-stretched to the as-played tool speed:
                slow2 = 2.0 * r["trace_speed_mm_s"] / base_speed
                r2, _ = evaluate(t, q, plan, slow=slow2)
                out[case][name + " @ as-played speed"] = r2
                tp2 = r2["tip"]
                print(f"  {name + ' @ as-played speed':20s} (slow {slow2:.2f}) played {r2['duration_played_s']:5.1f} s  tip rms/max a {tp2['a']['rms']:.2f}/{tp2['a']['max']:.2f} "
                      f"b {tp2['b']['rms']:.2f}/{tp2['b']['max']:.2f} c {tp2['c']['rms']:.2f}/{tp2['c']['max']:.2f}")
            tp = r["tip"]
            print(f"  {name:20s} tilt {r['tilt_deg']:4.0f} hover {r['hover_m']:.4f} dur {r['duration_file_s']:5.2f} s (x2 {r['duration_played_s']:5.1f})  "
                  f"rev J1-J4 {[r['reversals_trace'][j] for j in P.JA[:4]]}  peak G J2 {r['peak_gravity_nm']['j2']:.2f} J3 {r['peak_gravity_nm']['j3']:.2f}  "
                  f"precheck J2 {r['precheck_nm']['j2']:.2f} J3 {r['precheck_nm']['j3']:.2f} {'FAIL ' + ','.join(r['precheck_over']) if r['precheck_over'] else 'pass'}  "
                  f"tip rms/max a {tp['a']['rms']:.2f}/{tp['a']['max']:.2f} b {tp['b']['rms']:.2f}/{tp['b']['max']:.2f} c {tp['c']['rms']:.2f}/{tp['c']['max']:.2f}")
    if a.sensitivity:
        print("== sensitivity: trace-window gripper rms mm, true friction x0.7 / x1.0 / x1.3 (the feed-forward keeps the fitted values)")
        out["_sensitivity"] = {}
        for case, cfg in CASES.items():
            out["_sensitivity"][case] = {}
            for name, kw in (("as played", {}), ("reversed", dict(reverse=True)), ("tilt 20", dict(tilt=20.0)), ("tilt 30", dict(tilt=30.0))):
                t, q, plan = plan_variant(case, cfg, **kw)
                hdr = {"crack_trace": {"segments": [{"length_m": plan["segments"][0]["length_m"]}]}}
                win = P.find_trace_window(t, q, hdr, 2.0); w = (win["trace"][0] * 2, win["trace"][1] * 2)
                row = {}
                for fs in (0.7, 1.0, 1.3):
                    res = P.predict(t, q, 2.0, laws=LAWS, fscale=fs)
                    for law in LAWS:
                        row.setdefault(law, []).append(P.metrics(res, w, law)["tip_rms_mm"])
                out["_sensitivity"][case][name] = row
                print(f"  {case} {name:10s} " + "  ".join(f"{law}: " + "/".join(f"{x:.2f}" for x in row[law]) for law in LAWS))
    if a.json:
        json.dump(out, open(a.json, "w"), indent=1, default=float)


if __name__ == "__main__":
    main()
