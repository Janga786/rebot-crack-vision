"""End-to-end accuracy / error budget of the real 2026-11-11 crack traces (spec03, spec04 smooth runs; print02 step-by-step).

Read-only. Run:  cd ~/Projects/rebot_crack_vision && ./env.sh python <scratchpad>/iter7/audit.py

Frames / units (all lengths printed in mm unless marked):
  base     = base_link of presentation/sim/reBot_B601_DM_with_gripper.urdf (z up, table assumed z=0 by the fit)
  optical  = D405 colour optical frame (x right, y down, z along the view), what register_plate returns
  plate    = specimen frame (origin at a top corner, x along the 150 mm side, y along 100 mm, z up, z=0 = plate TOP)
  q        = URDF joint angles = runner CSV jN_pos/jN_ref with the runner's j1_offset SUBTRACTED from J1
             (verified: capture positions_rad == CSV pos - j1_offset to 5e-6 rad)
  CAD  ee  = config/robot/end_effector.yaml            (what every 11-11 plan used: camera lift AND tool point)
  FIT  ee  = config/robot/end_effector.fitted_2026-11-11.yaml   (fitted camera + fitted fingertip)
Error chain per trace sample i (vectors in base, decomposed on the TRUE centreline's local frame):
  T1 true centreline point (registered plate, FIT camera)         <- closest to P1
  P1 relifted pipeline surface point (FIT camera)                 perception     = P1 - T1
  P2 planned surface point (CAD camera)                           camera calib.  = P2 - P1
  P3 planned tool point = FK_CAD(ref_i)  (= P2 + hover * n_plan)  hover offset   = P3 - P2
  P4 fitted fingertip at the commanded joints FK_FIT(ref_i)       tool calib.    = P4 - P3
  P5 fitted fingertip at the measured joints  FK_FIT(pos_i)       tracking       = P5 - P4
  total = P5 - T1 (exact sum).  cross = signed horizontal cross-track (+ = left of the crack's direction),
  along = along-track, height = along the true plate normal.
"""
import json
import math
import os
import sys
from pathlib import Path

import numpy as np
from PIL import Image

from crackvision import crack_trace as ct, geometry, kinematics, specimen as sp, specimen_eval as se
from crackvision import gravity_model as gm
from crackvision.arm_ik import ArmIK
from crackvision.recording import _read_depth_png

np.set_printoptions(linewidth=200, suppress=True)
ROOT = Path.cwd()
assert (ROOT / "src/crackvision").is_dir(), "run from ~/Projects/rebot_crack_vision"
RUNS = Path(os.path.expanduser("~/rebot_setup/runs"))
OUT_JSON = Path(__file__).resolve().parent / "audit_out.json"

EE_CAD = kinematics.load_end_effector(ROOT / "config/robot/end_effector.yaml")
EE_FIT = kinematics.load_end_effector(ROOT / "config/robot/end_effector.fitted_2026-11-11.yaml")
IK_CAD = ArmIK(end_effector=EE_CAD)
IK_FIT = ArmIK(end_effector=EE_FIT)
_, TO_CAD = ct.camera_frames(EE_CAD)       # T_gripper_link_color_optical
_, TO_FIT = ct.camera_frames(EE_FIT)
SPEC = sp.load_specimen(sp.ensure_extracted(ROOT / "specimens", "crack_01"))
MAIN_XY = SPEC.centerline("main").dense(0.5)[0] * 1e-3            # plate frame, m
BR_XY = SPEC.centerline("branch_1").dense(0.5)[0] * 1e-3

CASES = {
    "spec03": dict(run="traj_spec03_first_20261111T211638Z", kind="smooth"),
    "spec04": dict(run="traj_spec04_first_20261111T212525Z", kind="smooth"),
    "print02": dict(run="traj_print02_trace_20261111T201121Z", kind="step"),
}


# ---- helpers ------------------------------------------------------------------------------------------------------
def H(R, t):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = t
    return T


def tf(T, p):
    p = np.atleast_2d(p)
    return p @ T[:3, :3].T + T[:3, 3]


def stats(x, unit=""):
    x = np.asarray(x, float)
    return dict(min=round(float(x.min()), 1), median=round(float(np.median(x)), 1), p95=round(float(np.percentile(x, 95)), 1),
                max=round(float(x.max()), 1), mean=round(float(x.mean()), 1), n=int(len(x)))


def s(d):
    return "min %(min).1f / med %(median).1f / p95 %(p95).1f / max %(max).1f (mean %(mean).1f, n=%(n)d)" % d


def closest_on_polyline(P, L):
    """closest point on polyline L (M,k) to each P (N,k): (point, segment index, unit tangent, arc length s)."""
    A, B = L[:-1], L[1:]
    AB = B - A
    l2 = (AB ** 2).sum(1)
    cum = np.r_[0, np.cumsum(np.sqrt(l2))]
    out_p, out_t, out_s = [], [], []
    for p in np.atleast_2d(P):
        u = np.clip(((p - A) * AB).sum(1) / np.maximum(l2, 1e-18), 0, 1)
        C = A + u[:, None] * AB
        d = ((C - p) ** 2).sum(1)
        k = int(d.argmin())
        out_p.append(C[k]); out_t.append(AB[k] / math.sqrt(l2[k])); out_s.append(cum[k] + u[k] * math.sqrt(l2[k]))
    return np.array(out_p), np.array(out_t), np.array(out_s)


def fk_pts(ik, Q):
    return np.array([ik.fk(q)[:3, 3] for q in Q])


def intr_of(cap):
    ci = cap["color_intrinsics"]
    return geometry.Intrinsics.from_stream_dict({"width": ci["width"], "height": ci["height"], "intrinsics": ci})


def register(rgb_path, depth_path, scale, intr):
    rgb = np.asarray(Image.open(rgb_path).convert("RGB"))
    d = _read_depth_png(depth_path)
    return se.register_plate(rgb, d, scale, intr, SPEC)


def plate_in_base(q, reg, To):
    T_base_opt = IK_CAD.fk_frame(q, To)              # chain only; tool not involved
    return T_base_opt @ H(reg.R, reg.t)


def describe_plate(T_bp):
    """summary of a registered plate in base: top-plane height at the main centreline, tilt, yaw, centreline ends."""
    main3 = np.column_stack([MAIN_XY, np.zeros(len(MAIN_XY))])
    mb = tf(T_bp, main3)
    n = T_bp[:3, 2]
    tilt = math.degrees(math.acos(min(1.0, abs(n[2]))))
    yaw = math.degrees(math.atan2(T_bp[1, 0], T_bp[0, 0]))
    corner = tf(T_bp, np.array([[0, 0, 0], [0.15, 0, 0], [0.15, 0.1, 0], [0, 0.1, 0]]))
    return dict(top_z_mm_at_crack=round(float(mb[:, 2].mean() * 1e3), 1), top_z_mm_corners=np.round(corner[:, 2] * 1e3, 1).tolist(),
                normal=np.round(n, 4).tolist(), tilt_deg=round(tilt, 2), plate_x_axis_yaw_deg=round(yaw, 1),
                main_start_mm=np.round(mb[0] * 1e3, 1).tolist(), main_end_mm=np.round(mb[-1] * 1e3, 1).tolist(),
                main_mid_mm=np.round(mb[len(mb) // 2] * 1e3, 1).tolist(), origin_mm=np.round(T_bp[:3, 3] * 1e3, 1).tolist())


def hold_q(run, off, k_hold):
    """median measured q over the k-th chain_hold (from +0.7 s to its end), URDF frame."""
    t, mode = run["t"], run["mode"]
    ch = (mode == "chain_hold").astype(int)
    idx = np.flatnonzero(np.diff(np.r_[0, ch, 0]))
    a, b = idx[::2][k_hold], idx[1::2][k_hold]
    sel = np.arange(a, b)[t[a:b] >= t[a] + 0.7]
    q = np.median(run["pos"][sel, :6], axis=0)
    q[0] -= off
    return q, (round(float(t[a]), 2), round(float(t[b - 1]), 2)), float(np.abs(run["pos"][sel, :6] - np.median(run["pos"][sel, :6], 0)).max())


# ---- the plan as it was made ----------------------------------------------------------------------------------------
def planned_path(case, kind):
    """(surface points (N,3) base m, unit plan normal, hover m, tool points, trajectory dict). CAD camera + CAD tool."""
    if kind == "smooth":
        d = ROOT / "data/crack_trace" / f"{case}_smooth"
        segs = sorted(d.glob("seg_*.json"))
        traj = json.loads(segs[-1].read_text())
        assert traj["purpose"] == "crack_task", segs[-1]
        rec = traj["crack_trace"]
        seg0 = rec["segments"][0]
        comp = rec["selection"]["paths_component"]
        doc = json.loads((ROOT / "data/paths3d" / f"{case}_paths3d.json").read_text())
        # what smooth_run passed to plan_trace: min_length 0.01, main only, max_segments 1, flat=True, smooth=5
        S = ct.crack_segments(doc, 0.01, False, comp)[0]
        p, nrm = S["points"], S["normals"]
        c, n, _ = ct._plane_fit(p, nrm.mean(axis=0))
        p = p - np.outer((p - c) @ n, n)
        p = ct._smooth(p, 5)
        assert abs(S["length_m"] - seg0["length_m"]) < 1e-4, (S["length_m"], seg0["length_m"])
        assert seg0["tilt_deg"] == 0.0
        h = seg0["hover_m"]
        return p, n, h, p + h * n, traj, segs[-1].name
    plan = json.loads((ROOT / "data/crack_trace" / f"{case}_trace_plan.json").read_text())
    traj = json.loads((ROOT / "data/crack_trace" / f"{case}_trace.json").read_text())
    seg0 = plan["segments"][0]
    p = np.array(seg0["surface_points_m"]); tp = np.array(seg0["tool_points_m"])
    assert seg0["tilt_deg"] == 0.0
    n = (tp - p).mean(0); n /= np.linalg.norm(n)
    return p, n, seg0["hover_m"], tp, traj, f"{case}_trace.json"


def find_trace_block(run, off, traj):
    """the CSV 'path' block whose ref matches the trace trajectory (first/last commanded points)."""
    t, mode, seg = run["t"], run["mode"], run["seg"]
    ch = np.r_[0, np.flatnonzero((mode[1:] != mode[:-1]) | (seg[1:] != seg[:-1])) + 1, len(t)]
    Q = np.array([pt["positions"] for pt in traj["points"]])
    best = None
    for a, b in zip(ch[:-1], ch[1:]):
        if mode[a] != "path":
            continue
        r = run["ref"][a:b, :6].copy(); r[:, 0] -= off
        e = max(np.abs(r[0] - Q[0]).max(), np.abs(r[-1] - Q[-1]).max())
        if best is None or e < best[0]:
            best = (e, a, b)
    e, a, b = best
    dur = t[b - 1] - t[a]
    return a, b, e, dur, traj["points"][-1]["t_s"]


# ---- main -----------------------------------------------------------------------------------------------------------
results = {}
for case, cfg in CASES.items():
    print("=" * 110)
    print(case)
    out = results[case] = {}
    cap = json.loads((ROOT / "data/captures" / f"{case}_capture.json").read_text())
    assert cap["end_effector"]["path"] == "config/robot/end_effector.yaml"
    assert cap["end_effector"]["sha256"] == ct._sha256(ROOT / "config/robot/end_effector.yaml"), "CAD ee changed since capture"
    q_scan = np.array(cap["robot"]["positions_rad"])
    intr = intr_of(cap)
    scale = cap["depth"]["depth_scale_m_per_unit"]
    rj = json.loads((RUNS / (cfg["run"] + ".json")).read_text())
    off = rj.get("j1_offset") or 0.0
    run = gm.load_run(RUNS / (cfg["run"] + ".csv"))

    # 1. registration of the scan frame ------------------------------------------------------------------------------
    try:
        reg = register(ROOT / f"data/camera/{case}/input/{case}.png", ROOT / f"data/camera/{case}/{case}_depth.png", scale, intr)
    except se.RegistrationError as exc:
        print("  REGISTRATION FAILED:", exc)
        out["error"] = f"registration failed: {exc}"
        continue
    print(f"  registration: {reg.method}, reproj rms {reg.reproj_px_rms:.2f} px (max {reg.reproj_px_max:.2f}), plate-plane rms "
          f"{reg.plane_rms_mm} mm, PnP vs depth-plane normal {reg.pnp_vs_plane_normal_deg} deg, warnings {reg.warnings}")
    cam_in_plate = -(reg.R.T @ reg.t)
    print(f"  camera centre in plate frame: {np.round(cam_in_plate * 1e3, 1)} mm")
    T_bp_fit = plate_in_base(q_scan, reg, TO_FIT)
    T_bp_cad = plate_in_base(q_scan, reg, TO_CAD)
    out["registration"] = reg.summary() | {"camera_in_plate_mm": np.round(cam_in_plate * 1e3, 1).tolist()}
    out["plate_fit"] = describe_plate(T_bp_fit)
    out["plate_cad"] = describe_plate(T_bp_cad)
    print("  plate in base, FIT camera:", out["plate_fit"])
    print("  plate in base, CAD camera:", out["plate_cad"])
    n_true = T_bp_fit[:3, 2]
    o_true = T_bp_fit[:3, 3]
    height = lambda P: (np.atleast_2d(P) - o_true) @ n_true     # m above the true plate top
    main_b = tf(T_bp_fit, np.column_stack([MAIN_XY, np.zeros(len(MAIN_XY))]))
    br_b = tf(T_bp_fit, np.column_stack([BR_XY, np.zeros(len(BR_XY))]))
    true_len = float(np.linalg.norm(np.diff(main_b, axis=0), axis=1).sum())

    # 1b. same plate from the other views of the session (in-sample: the camera fit used these views) ----------------
    views = [("scan", q_scan, T_bp_fit, T_bp_cad)]
    if cfg["kind"] == "smooth":
        sd = ROOT / "data/crack_trace" / f"{case}_smooth"
        for k in range(3):
            cp_, dp_ = sd / f"stop_{k:02d}_color.png", sd / f"stop_{k:02d}_depth.png"
            if not cp_.exists():
                continue
            qk, span, spread = hold_q(run, off, k)
            try:
                rk = register(cp_, dp_, scale, intr)
            except se.RegistrationError as exc:
                print(f"  stop {k}: registration failed ({str(exc)[:90]})")
                continue
            views.append((f"stop{k}", qk, plate_in_base(qk, rk, TO_FIT), plate_in_base(qk, rk, TO_CAD)))
            print(f"  stop {k}: hold {span} s (q spread {spread * 1e3:.1f} mrad), {rk.method}, reproj {rk.reproj_px_rms:.2f} px")
    cons = {}
    for lab, idx in (("FIT", 2), ("CAD", 3)):
        mids = np.array([tf(v[idx], np.column_stack([MAIN_XY, np.zeros(len(MAIN_XY))])) for v in views])  # (V, N, 3)
        ref_ = mids[0]
        dev = [np.linalg.norm(m - ref_, axis=1) for m in mids[1:]]
        tilts = [math.degrees(math.acos(min(1, abs(v[idx][2, 2])))) for v in views]
        topz = [float(tf(v[idx], np.column_stack([MAIN_XY, np.zeros(len(MAIN_XY))]))[:, 2].mean() * 1e3) for v in views]
        cons[lab] = dict(views=[v[0] for v in views], top_z_mm=np.round(topz, 1).tolist(), tilt_deg=np.round(tilts, 2).tolist(),
                         centreline_vs_scan_mm=[dict(view=views[j + 1][0], mean=round(float(d.mean() * 1e3), 1),
                                                     max=round(float(d.max() * 1e3), 1)) for j, d in enumerate(dev)])
        print(f"  multi-view consistency ({lab} camera): {cons[lab]}")
    out["multiview"] = cons

    # 2. the plan as it was made, and its check against the commanded joints ------------------------------------------
    P_plan, n_plan, hov, tool_plan, traj, segname = planned_path(case, cfg["kind"])
    Qc = np.array([pt["positions"] for pt in traj["points"]])
    fk_cmd = fk_pts(IK_CAD, Qc)
    _, _, _ = closest_on_polyline(fk_cmd[:1], tool_plan)
    dcmd = np.linalg.norm(closest_on_polyline(fk_cmd, tool_plan)[0] - fk_cmd, axis=1)
    on = dcmd < 1.5e-3
    print(f"  plan: {segname}, {len(P_plan)} surface pts, hover {hov * 1e3:.0f} mm along n_plan {np.round(n_plan, 3)} "
          f"(tilt from base z {math.degrees(math.acos(n_plan[2])):.1f} deg), length {np.linalg.norm(np.diff(P_plan, axis=0), axis=1).sum() * 1e3:.1f} mm")
    print(f"  check: commanded-joint FK_CAD within 1.5 mm of the reconstructed tool path at {on.sum()}/{len(Qc)} points; "
          f"on those max {dcmd[on].max() * 1e3:.2f} mm")
    out["plan"] = dict(segment_file=segname, n_surface=len(P_plan), hover_mm=round(hov * 1e3, 1), n_plan=np.round(n_plan, 4).tolist(),
                       n_plan_tilt_deg=round(math.degrees(math.acos(n_plan[2])), 1),
                       planned_surface_z_mm=stats(P_plan[:, 2] * 1e3),
                       reconstruction_check_max_mm=round(float(dcmd[on].max() * 1e3), 3), n_cmd_on_path=int(on.sum()))

    # 3. planned vs true; relifted (FIT camera) vs true --------------------------------------------------------------
    M = IK_CAD.fk_frame(q_scan, TO_FIT) @ np.linalg.inv(IK_CAD.fk_frame(q_scan, TO_CAD))
    P_rel = tf(M, P_plan)
    out["camera_shift_at_scan"] = dict(
        rot_deg=round(math.degrees(math.acos(min(1, (np.trace(M[:3, :3]) - 1) / 2))), 2),
        surface_shift_mm=stats(np.linalg.norm(P_rel - P_plan, axis=1) * 1e3))

    def vs_true(P, label):
        C, _, sarc = closest_on_polyline(P[:, :2], main_b[:, :2])
        dxy = np.linalg.norm(P[:, :2] - C, axis=1) * 1e3
        Cb, _, _ = closest_on_polyline(P[:, :2], np.vstack([main_b[:, :2]]))
        dbr = np.linalg.norm(P[:, :2] - closest_on_polyline(P[:, :2], br_b[:, :2])[0], axis=1) * 1e3
        mv = (P[:, :2] - C).mean(0) * 1e3
        hz = height(P) * 1e3
        r = dict(xy_dist_mm=stats(dxy), mean_offset_xy_mm=np.round(mv, 1).tolist(), height_above_true_top_mm=stats(hz),
                 covers_true_arc_mm=[round(float(sarc.min() * 1e3), 1), round(float(sarc.max() * 1e3), 1)],
                 true_main_length_mm=round(true_len * 1e3, 1), xy_dist_to_branch_mm_min=round(float(dbr.min()), 1))
        print(f"  {label}: xy dist to true main centreline {s(r['xy_dist_mm'])}; mean offset xy {r['mean_offset_xy_mm']} mm; "
              f"height above true top {s(r['height_above_true_top_mm'])}; covers true arc {r['covers_true_arc_mm']} of {r['true_main_length_mm']} mm")
        return r
    out["planned_vs_true"] = vs_true(P_plan, "planned surface (CAD cam) vs true")
    out["relifted_vs_true"] = vs_true(P_rel, "relifted surface (FIT cam) vs true")

    # 4. the trace in the runner log ----------------------------------------------------------------------------------
    a, b, e_match, dur, tdur = find_trace_block(run, off, traj)
    t = run["t"][a:b]
    ref = run["ref"][a:b, :6].copy(); pos = run["pos"][a:b, :6].copy()
    ref[:, 0] -= off; pos[:, 0] -= off
    print(f"  trace block: CSV t {t[0]:.2f}..{t[-1]:.2f} s ({dur:.2f} s; trajectory {tdur:.2f} s x slow {rj.get('slow')}), "
          f"end-point match {e_match * 1e3:.2f} mrad")
    st = slice(None, None, 2)          # 100 Hz is plenty
    t, ref, pos = t[st], ref[st], pos[st]
    tc_ref = fk_pts(IK_CAD, ref)       # planned tool (CAD tool point) at commanded joints
    tf_ref = fk_pts(IK_FIT, ref)
    tf_pos = fk_pts(IK_FIT, pos)
    gl_pos = fk_pts(ArmIK(tool="gripper_link"), pos[::5])
    dplan = np.linalg.norm(closest_on_polyline(tc_ref, tool_plan)[0] - tc_ref, axis=1)
    tr = dplan < 1.5e-3                # the 'trace' piece (CAD tool on the hover line), not approach/retract/transits
    i0, i1 = np.flatnonzero(tr)[[0, -1]]
    tr = np.zeros(len(t), bool); tr[i0:i1 + 1] = True
    print(f"  trace piece: t {t[i0]:.2f}..{t[i1]:.2f} s ({tr.sum()} samples @100 Hz); max |FK_CAD(ref) - planned tool path| "
          f"{dplan[tr].max() * 1e3:.2f} mm")
    dE = (tf_pos - tf_ref) * 1e3
    lat = np.linalg.norm(dE[:, :2], axis=1)
    jerr = np.abs(ref - pos) * 1e3
    # lag-free: distance of the measured tip to the commanded tip PATH
    dpath = np.linalg.norm(closest_on_polyline(tf_pos[tr], tf_ref[tr])[0] - tf_pos[tr], axis=1) * 1e3
    out["tracking"] = dict(lateral_same_time_mm=stats(lat[tr]), vertical_meas_minus_ref_mm=stats(dE[tr, 2]),
                           norm3d_mm=stats(np.linalg.norm(dE[tr], axis=1)), dist_to_commanded_path_mm=stats(dpath),
                           mean_vec_mm=np.round(dE[tr].mean(0), 1).tolist(),
                           whole_segment_lateral_max_mm=round(float(lat.max()), 1),
                           whole_segment_vertical_min_mm=round(float(dE[:, 2].min()), 1),
                           joint_err_mrad_max=np.round(jerr[tr].max(0), 1).tolist(),
                           joint_err_mrad_median=np.round(np.median((ref - pos)[tr], 0) * 1e3, 1).tolist())
    print(f"  tracking (FIT tip, meas vs ref, trace piece): lateral {s(out['tracking']['lateral_same_time_mm'])}; "
          f"vertical {s(out['tracking']['vertical_meas_minus_ref_mm'])}; to commanded path {s(out['tracking']['dist_to_commanded_path_mm'])}; "
          f"mean vec {out['tracking']['mean_vec_mm']}; joint err median (ref-pos) {out['tracking']['joint_err_mrad_median']} mrad")

    # 5. clearance --------------------------------------------------------------------------------------------------
    h_pos = height(tf_pos) * 1e3
    h_ref = height(tf_ref) * 1e3
    h_cad = height(tc_ref) * 1e3
    pl_xy = tf(np.linalg.inv(T_bp_fit), tf_pos)[:, :2] * 1e3
    over = (pl_xy[:, 0] > 0) & (pl_xy[:, 0] < 150) & (pl_xy[:, 1] > 0) & (pl_xy[:, 1] < 100)
    out["clearance"] = dict(fit_tip_meas_trace_mm=stats(h_pos[tr]), fit_tip_meas_whole_segment_min_mm=round(float(h_pos.min()), 1),
                            fit_tip_ref_trace_mm=stats(h_ref[tr]), cad_tool_ref_trace_mm=stats(h_cad[tr]),
                            tip_over_plate_fraction_trace=round(float(over[tr].mean()), 3),
                            fit_tip_meas_z_base_min_mm=round(float(tf_pos[:, 2].min() * 1e3), 1),
                            gripper_link_meas_z_base_min_mm=round(float(gl_pos[:, 2].min() * 1e3), 1),
                            plan_belief_mm=round(hov * 1e3, 1))
    print(f"  clearance above TRUE plate top: FIT tip @meas {s(out['clearance']['fit_tip_meas_trace_mm'])} "
          f"(whole segment min {out['clearance']['fit_tip_meas_whole_segment_min_mm']}); FIT tip @ref {s(out['clearance']['fit_tip_ref_trace_mm'])}; "
          f"CAD tool @ref {s(out['clearance']['cad_tool_ref_trace_mm'])}; plan believed {hov * 1e3:.0f}; tip over plate "
          f"{out['clearance']['tip_over_plate_fraction_trace'] * 100:.0f}% ; gripper_link z min {out['clearance']['gripper_link_meas_z_base_min_mm']} mm")

    # 6. error budget, per trace sample ----------------------------------------------------------------------------
    P5, P4, P3 = tf_pos[tr], tf_ref[tr], tc_ref[tr]
    P2 = P3 - hov * n_plan
    P1 = tf(M, P2)
    T1, tang, _ = closest_on_polyline(P1[:, :2], main_b[:, :2])
    T1 = np.column_stack([T1, o_true[2] + 0 * T1[:, 0]])
    # put T1 on the true plate top plane (z from the plane at that xy)
    T1[:, 2] = o_true[2] - ((T1[:, :2] - o_true[:2]) @ n_true[:2]) / n_true[2]
    perp = np.column_stack([-tang[:, 1], tang[:, 0]])
    def dec(V):
        V = np.atleast_2d(V)
        return np.column_stack([(V[:, :2] * perp).sum(1), (V[:, :2] * tang).sum(1), V @ n_true]) * 1e3
    terms = dict(perception=P1 - T1, camera_calibration=P2 - P1, hover_along_plan_normal=P3 - P2,
                 tool_calibration=P4 - P3, tracking=P5 - P4, total=P5 - T1)
    bud = {}
    print("  error budget on the trace piece (mm; mean +- std over samples) [cross-track, along-track, height]:")
    for k, V in terms.items():
        D = dec(V)
        bud[k] = dict(cross_mean=round(float(D[:, 0].mean()), 1), cross_std=round(float(D[:, 0].std()), 1),
                      along_mean=round(float(D[:, 1].mean()), 1), height_mean=round(float(D[:, 2].mean()), 1),
                      height_std=round(float(D[:, 2].std()), 1), horiz_norm_median=round(float(np.median(np.linalg.norm(V[:, :2], axis=1)) * 1e3), 1))
        print(f"    {k:<26} cross {bud[k]['cross_mean']:+7.1f} +- {bud[k]['cross_std']:4.1f}  along {bud[k]['along_mean']:+7.1f}  "
              f"height {bud[k]['height_mean']:+7.1f} +- {bud[k]['height_std']:4.1f}   |xy| med {bud[k]['horiz_norm_median']:5.1f}")
    # end to end: measured fingertip, projected along the true normal onto the plate, vs the true centreline
    C5, _, s5 = closest_on_polyline(P5[:, :2], main_b[:, :2])
    e2e = np.linalg.norm(P5[:, :2] - C5, axis=1) * 1e3
    bud["end_to_end_xy_dist_to_true_centreline_mm"] = stats(e2e)
    bud["end_to_end_covers_true_arc_mm"] = [round(float(s5.min() * 1e3), 1), round(float(s5.max() * 1e3), 1)]
    # same, if the tip had been the CAD tool point at the measured joints (what the plan 'thought' happened)
    print(f"  END-TO-END: fitted fingertip (measured joints) xy distance to the true centreline {s(bud['end_to_end_xy_dist_to_true_centreline_mm'])}; "
          f"covers true arc {bud['end_to_end_covers_true_arc_mm']} of {true_len * 1e3:.1f} mm")
    out["budget"] = bud
    # what the fitted plan would have done: relifted surface + fitted fingertip, same hover, perfect tracking -> cross = perception only
    # lag-free lateral tracking: xy distance of the measured tip to the commanded tip path
    dpxy = np.linalg.norm(closest_on_polyline(tf_pos[tr][:, :2], tf_ref[tr][:, :2])[0] - tf_pos[tr][:, :2], axis=1) * 1e3
    out["tracking"]["xy_dist_to_commanded_path_mm"] = stats(dpxy)
    print(f"  tracking, xy distance to the commanded tip path (lag removed): {s(stats(dpxy))}")

    # 7. sensitivity of the END-TO-END numbers to the camera fit ---------------------------------------------------
    # the fitted fingertip is itself an observation in the camera (observed_in_camera_optical_m), so perturbing the
    # camera pose moves BOTH the plate (seen at the scan pose) and the fingertip (seen in every view): mostly common-mode.
    y = __import__("yaml").safe_load((ROOT / "config/robot/end_effector.fitted_2026-11-11.yaml").read_text())
    obs = np.r_[y["tool"]["observed_in_camera_optical_m"], 1.0]
    tool_from_obs = (TO_FIT @ obs)[:3]
    tool_yaml = np.asarray(EE_FIT.T_gripper_link_tool_tip)[:3, 3]
    IK_GL = ArmIK(tool="gripper_link")
    sub = np.flatnonzero(tr)[::5]
    Tgl_pos = [IK_GL.fk(q) for q in pos[sub]]
    Tgl_scan = IK_GL.fk(q_scan)
    T_cp = H(reg.R, reg.t)

    def e2e_with(To):
        tool = (To @ obs)[:3]
        tips = np.array([T[:3, :3] @ tool + T[:3, 3] for T in Tgl_pos])
        Tbp = Tgl_scan @ To @ T_cp
        mb = tf(Tbp, np.column_stack([MAIN_XY, np.zeros(len(MAIN_XY))]))
        d = np.linalg.norm(tips[:, :2] - closest_on_polyline(tips[:, :2], mb[:, :2])[0], axis=1) * 1e3
        hgt = (tips - Tbp[:3, 3]) @ Tbp[:3, 2] * 1e3
        return float(np.median(d)), float(np.median(hgt)), float(hgt.min()), mb[len(mb) // 2] * 1e3

    nom = e2e_with(TO_FIT)
    sens = []
    for ax in range(3):
        for sgn in (-1, 1):
            Rr = np.eye(4); c_, s_ = math.cos(sgn * 0.0349), math.sin(sgn * 0.0349)
            i, j = [(1, 2), (2, 0), (0, 1)][ax]
            Rr[i, i] = Rr[j, j] = c_; Rr[i, j] = -s_; Rr[j, i] = s_
            Tt = np.eye(4); Tt[ax, 3] = sgn * 0.010
            for lab, d in ((f"rot{'xyz'[ax]}{'+' if sgn > 0 else '-'}2deg", Rr), (f"t{'xyz'[ax]}{'+' if sgn > 0 else '-'}10mm", Tt)):
                r = e2e_with(TO_FIT @ d)
                sens.append(dict(pert=lab, e2e_xy_median_mm=round(r[0], 1), clearance_median_mm=round(r[1], 1),
                                 clearance_min_mm=round(r[2], 1), crack_mid_shift_mm=round(float(np.linalg.norm(r[3] - nom[3])), 1)))
    out["camera_fit_sensitivity"] = dict(nominal=dict(e2e_xy_median_mm=round(nom[0], 1), clearance_median_mm=round(nom[1], 1),
                                                      clearance_min_mm=round(nom[2], 1)),
                                         tool_from_obs_vs_yaml_mm=round(float(np.linalg.norm(tool_from_obs - tool_yaml) * 1e3), 2),
                                         perturbations=sens)
    print(f"  camera-fit sensitivity (optical-frame perturbation; fingertip re-mapped from its camera observation; "
          f"obs->tool vs yaml {out['camera_fit_sensitivity']['tool_from_obs_vs_yaml_mm']} mm): nominal {out['camera_fit_sensitivity']['nominal']}")
    for r in sens:
        print(f"     {r['pert']:<12} e2e xy med {r['e2e_xy_median_mm']:5.1f}  clearance med {r['clearance_median_mm']:5.1f} "
              f"min {r['clearance_min_mm']:5.1f}   (crack itself moves {r['crack_mid_shift_mm']:5.1f} mm in base)")

    # 8. joint sensitivities of the fitted tip at the median trace pose (mm per mrad) ------------------------------
    qm = np.median(pos[tr], axis=0)
    J = np.array([(IK_FIT.fk(qm + 1e-3 * np.eye(6)[k])[:3, 3] - IK_FIT.fk(qm)[:3, 3]) * 1e3 for k in range(6)])  # mm per mrad
    out["tip_mm_per_mrad"] = {f"j{k + 1}": np.round(J[k], 3).tolist() for k in range(4)}
    print(f"  fitted tip mm per mrad at the median trace pose: " + ", ".join(f"j{k + 1} {np.round(J[k], 2)}" for k in range(4)))
    # residual tracking if J2/J3 sat in the friction band only (README: half bands 16.5 / 9.4 mrad, J1 +-9)
    out["tracking_if_friction_band_only_mm"] = dict(
        j2_16p5=np.round(16.5 * J[1], 1).tolist(), j3_9p4=np.round(9.4 * J[2], 1).tolist(), j1_9=np.round(9 * J[0], 1).tolist())
    print(f"  tip error for J2 16.5 / J3 9.4 / J1 9 mrad: {out['tracking_if_friction_band_only_mm']}")

    out["true_crack_base_fit_summary"] = dict(start=out["plate_fit"]["main_start_mm"], end=out["plate_fit"]["main_end_mm"],
                                              top_z=out["plate_fit"]["top_z_mm_at_crack"], tilt=out["plate_fit"]["tilt_deg"],
                                              yaw=out["plate_fit"]["plate_x_axis_yaw_deg"])

OUT_JSON.write_text(json.dumps(results, indent=1))
print("\nwrote", OUT_JSON)
