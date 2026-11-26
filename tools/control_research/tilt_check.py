"""What a forced tool tilt changes for a crack trace, on the geometry of a real smooth run (OFFLINE ONLY: reads the run's
paths3d and seg_003.json, plans with crackvision.crack_trace.plan_trace, writes nothing unless --json is given).

For the planner's own choice and each forced tilt (smooth_run --trace-tilt DEG = plan_trace(tilts=[DEG])):
  - feasible or not (the IKError text if not), hover, duration, peak joint speed as a fraction of the planner's cap;
  - lowest points over the whole played motion (fold -> trajectory -> fold, check_motion_clearance): the gripper_link
    origin (arm_guard floor 0.045 m; the planner keeps TIP_Z_MIN_M = floor + 15 mm for the tool tip), the camera boxes,
    and on the trace window the tool tip's height above the crack surface vs the hover-floor rule (sigma_k x sigma);
  - smallest margin to a joint limit (URDF, rad);
  - the smooth run's own J2 pre-check (gravity_model.worst_ff_gravity, 10 Nm cap; J3, J4 as computed);
  - which way the tool leans: angle between the horizontal part of the tool pointing and the direction of travel;
  - the camera on the trace window: share of the crack in the image, whether the crack point nearest the tool tip is in
    the image (and its pixel distance from the fingertip pixel), the camera-to-surface distance along the optical axis,
    and the angle between the optical axis and the surface normal;
  - how a fingertip-point error in the camera frame (the point is fixed in the camera frame) maps into height /
    across-track / along-track at the middle of the trace, per 1 mm along each optical axis.

  python3 tools/control_research/tilt_check.py [--case spec07] [--tilts 10,20,30] [--json out.json]
Uses the system python3 like alternatives.py (crackvision imports with the repo's src on the path). The end-effector
file is the one in force (config/project.yaml) unless CRACKVISION_END_EFFECTOR is set.
"""
import argparse, json, logging, math, os, sys
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.abspath(os.path.join(HERE, "..", ".."))
sys.path.insert(0, os.path.join(REPO, "src"))
sys.path.insert(0, HERE)
from crackvision import crack_trace as ct, kinematics                     # noqa: E402
from crackvision import gravity_model as gmod                              # noqa: E402
from crackvision.arm_ik import ArmIK, IKError, GRIPPER_FLOOR_Z_M, BODY_FLOOR_Z_M, check_motion_clearance, body_boxes, min_body_z  # noqa: E402
import predict_tracking as P                                                # noqa: E402
import kin                                                                  # noqa: E402

# find_trace_window needs only the gripper_link FK (kin.py), not the twin's data files
P.tip_xyz = lambda Q, local=(0.0, 0.0, 0.0): kin.tip({j: Q[:, i] for i, j in enumerate(P.JA)}, local=local)

LOG = logging.getLogger("tilt_check"); LOG.addHandler(logging.NullHandler())
CASES = {"spec07": dict(hover_m=0.04, sigma_k=2.0), "spec06": dict(hover_m=0.05, sigma_k=3.0)}


def plan(case, tilt, cfg):
    d = os.path.join(REPO, "data")
    doc = json.load(open(os.path.join(d, "paths3d", f"{case}_paths3d.json")))
    q0 = np.array(json.load(open(os.path.join(d, "crack_trace", f"{case}_smooth", "seg_003.json")))["points"][-1]["positions"])
    kw = dict(hover_m=cfg["hover_m"], approach_m=0.04, trace_speed=0.02, transit_speed=0.05, max_tilt_deg=30.0,
              min_length_m=0.01, all_paths=False, max_segments=1, smooth=5, flat=True, speed_fraction=0.6, log=LOG,
              component=0, q_start=q0, sigma_k=cfg["sigma_k"])
    if tilt is not None:
        kw["tilts"] = [float(tilt)]
    t, q, p = ct.plan_trace(doc, **kw)
    return np.round(t, 6), np.round(q, 6), p          # as trajectory_doc writes them


def analyse(case, tilt, cfg, intr, tip_cam):
    try:
        t, q, p = plan(case, tilt, cfg)
    except IKError as e:
        return {"tilt_request": tilt, "feasible": False, "why": str(e)}
    ik = ArmIK()
    ee = kinematics.load_end_effector()
    _, T_opt = ct.camera_frames(ee)
    s0 = p["segments"][0]
    surf = np.array(s0["surface_points_m"])
    hdr = {"crack_trace": {"segments": [{"length_m": s0["length_m"]}]}}
    win = P.find_trace_window(t, q, hdr, 1.0)
    i0, i1 = win["index"]
    rep = p["report"]
    clear = check_motion_clearance(ik, q)
    # plane of the crack surface (the planner flattens it with flat=True)
    c = surf.mean(0); _, _, vt = np.linalg.svd(surf - c); n = vt[2] * np.sign(vt[2][2])
    tips = np.array([ik.fk(x)[:3, 3] for x in q])                       # the tool tip (end effector in force)
    gl = np.array([ik.fk_frame(x, np.eye(4))[:3, 3] for x in q])         # gripper_link origin (the guard's floor point)
    h_tip = (tips[i0:i1 + 1] - c) @ n
    boxes = body_boxes(ik)
    bz = [min_body_z(ik, x, boxes) for x in q[i0:i1 + 1]]
    lo, hi = ik.lo + 0.05, ik.hi - 0.05                                   # ArmIK keeps 0.05 rad inside the URDF limits
    lim_margin = float(np.min(np.minimum(q - lo, hi - q)))
    # which way the tool leans vs the direction of travel (middle of the trace)
    m = (i0 + i1) // 2
    Tm = ik.fk(q[m]); point = Tm[:3, 0]
    travel = tips[min(m + 3, i1)] - tips[max(m - 3, i0)]; travel[2] = 0; travel /= np.linalg.norm(travel)
    ph = point - (point @ n) * n
    lean_deg = math.degrees(math.acos(min(1.0, abs(point @ -n))))
    if lean_deg >= 0.5:                                                  # no lean at tilt 0: no direction
        ph_u = ph / np.linalg.norm(ph)
        ang_travel = math.degrees(math.acos(np.clip(ph_u @ travel, -1, 1)))
        radial = np.array([tips[m][0], tips[m][1], 0.0]); radial /= np.linalg.norm(radial)
        ang_radial = math.degrees(math.acos(np.clip(ph_u @ radial, -1, 1)))
    else:
        ang_travel = ang_radial = None
    # the camera on the trace window
    W, H = int(intr["width"]), int(intr["height"])
    uv_tip = (intr["fx"] * tip_cam[0] / tip_cam[2] + intr["ppx"], intr["fy"] * tip_cam[1] / tip_cam[2] + intr["ppy"])
    share, near_in, near_px, dist, obl, near_edge = [], [], [], [], [], []
    for k in range(i0, i1 + 1, 3):
        T = ik.fk_frame(q[k], T_opt)
        uv = ct.project(T, intr, surf)
        Tinv = np.linalg.inv(T); zc = (Tinv[:3, :3] @ surf.T).T[:, 2] + Tinv[2, 3]
        inside = (uv[:, 0] >= 0) & (uv[:, 0] < W) & (uv[:, 1] >= 0) & (uv[:, 1] < H) & (zc > 0)
        share.append(float(inside.mean()))
        j = int(np.argmin(np.linalg.norm(surf[:, :2] - tips[k][:2], axis=1)))
        near_in.append(bool(inside[j])); near_px.append(float(np.hypot(uv[j, 0] - uv_tip[0], uv[j, 1] - uv_tip[1])))
        near_edge.append(float(min(uv[j, 0], W - uv[j, 0], uv[j, 1], H - uv[j, 1])))
        zax = T[:3, 2]
        dist.append(float(((c - T[:3, 3]) @ n) / (zax @ n)))              # along the optical axis to the plane
        obl.append(math.degrees(math.acos(min(1.0, abs(zax @ n)))))
    Tm_opt = ik.fk_frame(q[m], T_opt)
    across = np.cross(n, travel); across /= np.linalg.norm(across)
    err_map = {ax: {"height": round(float(Tm_opt[:3, i] @ n), 3), "across": round(float(Tm_opt[:3, i] @ across), 3),
                    "along": round(float(Tm_opt[:3, i] @ travel), 3)} for i, ax in enumerate("xyz")}
    Qc = np.vstack([q[:: max(1, len(q) // 400)], q[-1:], np.linspace(q[-1], np.zeros(6), 40)])
    w = gmod.worst_ff_gravity(Qc)
    sigma = float(s0["sigma_along_normal_m"])
    return {"tilt_request": tilt, "feasible": True, "tilt_deg": s0["tilt_deg"], "hover_m": s0["hover_m"],
            "hover_floor_sigma_m": p["hover_floor_sigma_m"], "hover_floor_3sigma_m": p["hover_floor_3sigma_m"],
            "sigma_along_normal_m": sigma, "duration_file_s": float(t[-1]),
            "trace_window_file_s": [round(win["trace"][0], 2), round(win["trace"][1], 2)],
            "trace_speed_mm_s_file": round(win["speed_m_s"] * 1000, 2), "slowed_by": rep["slowed_by"],
            "peak_speed_fraction_of_cap": rep["peak_speed_fraction_of_cap"],
            "min_gripper_link_z_m": round(float(gl[:, 2].min()), 4), "guard_floor_m": GRIPPER_FLOOR_Z_M,
            "clearance_whole_run": clear, "body_floor_m": BODY_FLOOR_Z_M,
            "trace_min_body_z_m": round(min(z for z, _ in bz), 4), "trace_lowest_box": min(bz)[1],
            "trace_min_tip_z_m": round(float(tips[i0:i1 + 1, 2].min()), 4), "tip_z_min_rule_m": ct.TIP_Z_MIN_M,
            "trace_tip_height_above_surface_m": [round(float(h_tip.min()), 4), round(float(h_tip.max()), 4)],
            "joint_limit_margin_rad": round(lim_margin, 3),
            "tool_lean_from_normal_deg": round(lean_deg, 1),
            "lean_vs_travel_deg": None if ang_travel is None else round(ang_travel, 0),
            "lean_vs_radial_out_deg": None if ang_radial is None else round(ang_radial, 0),
            "j2_precheck": {k: round(w[k]["nm"], 2) for k in ("j2", "j3", "j4")}, "j2_precheck_over": list(w["over"]),
            "view": {"crack_share_in_image_min": round(min(share), 3), "crack_share_in_image_median": round(float(np.median(share)), 3),
                     "nearest_crack_point_in_image": f"{sum(near_in)}/{len(near_in)}",
                     "nearest_point_px_from_fingertip_px_median": round(float(np.median(near_px)), 0),
                     "nearest_point_px_from_fingertip_px_max": round(float(np.max(near_px)), 0),
                     "nearest_point_min_px_to_edge": round(min(near_edge), 0),
                     "camera_to_surface_along_axis_m": [round(min(dist), 3), round(max(dist), 3)],
                     "optical_axis_vs_normal_deg": [round(min(obl), 1), round(max(obl), 1)],
                     "fingertip_px": [round(uv_tip[0]), round(uv_tip[1])]},
            "tip_error_map_per_mm_of_optical_axis": err_map}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    ap.add_argument("--case", default="spec07", choices=sorted(CASES))
    ap.add_argument("--tilts", default="10,20,30")
    ap.add_argument("--json")
    a = ap.parse_args(argv)
    d = os.path.join(REPO, "data", "crack_trace", f"{a.case}_smooth")
    intr = json.load(open(os.path.join(d, "trace_frames", "session.json")))["color_intrinsics"]
    ta = json.load(open(os.path.join(d, "trace_accuracy.json")))
    tip_cam = np.array(ta["tip_in_camera_m"], float)
    out = {"case": a.case, "end_effector": str(kinematics.end_effector_path()), "variants": []}
    for tilt in [None] + [float(x) for x in a.tilts.split(",") if x.strip()]:
        r = analyse(a.case, tilt, CASES[a.case], intr, tip_cam)
        out["variants"].append(r)
        print(json.dumps(r))
    if a.json:
        open(a.json, "w").write(json.dumps(out, indent=1) + "\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
