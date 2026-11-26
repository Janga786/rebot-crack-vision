"""Read-only: the plate's pose in base_link per run, from the scan image (FK at the scan pose) and from every trace
frame (FK of the measured joints), plus the planned path expressed in the plate frame (scan-time transform).
Writes only to the --out json given on the command line."""
import json, sys
from pathlib import Path
import numpy as np
from PIL import Image

from crackvision import crack_trace as ct, kinematics, geometry
from crackvision import specimen as sp, specimen_eval as se, trace_tracker as tt
from crackvision.arm_ik import ArmIK
from crackvision.recording import _read_depth_png

REPO = Path('/home/boosterk1/Projects/rebot_crack_vision')
cases = sys.argv[2:]
out_path = Path(sys.argv[1])
spec = sp.load_specimen(sp.ensure_extracted(REPO / 'specimens', 'crack_01'))
ee_path = kinematics.end_effector_path(REPO)
ee = kinematics.load_end_effector(ee_path)
ik = ArmIK(end_effector=ee)
_, T_opt = ct.camera_frames(ee)
xy, _w, _d = spec.centerline('main').dense(0.5)
main3 = np.column_stack([xy, np.zeros(len(xy))])          # mm, plate frame
tip_cam = np.array([0.0082, 0.0358, 0.1382])


def reg_of(rgb, depth, scale, intr):
    try:
        reg = se.register_plate(rgb, depth, scale, intr, spec)
    except se.RegistrationError as exc:
        return None, str(exc)[:100]
    three = bool(getattr(reg, 'hidden_fiducials', [])) and reg.warnings == [getattr(se, 'THREE_HOLE_NOTE', None)]
    if reg.warnings and not three:
        return None, 'warnings'
    return reg, ''


def T_of(R, t):
    T = np.eye(4); T[:3, :3] = R; T[:3, 3] = t; return T


def pose_summary(T):
    yaw = np.degrees(np.arctan2(T[1, 0], T[0, 0]))
    return {'origin_mm': (T[:3, 3] * 1000).round(2).tolist(), 'yaw_deg': round(float(yaw), 3)}


res = {'end_effector': str(ee_path)}
for c in cases:
    run = REPO / 'data' / 'crack_trace' / f'{c}_smooth'
    rec = json.loads((run / 'smooth_run.json').read_text())
    plan = tt.PlannedTrace.from_smooth_run(rec)
    cap = json.loads((REPO / 'data' / 'captures' / f'{c}_capture.json').read_text())
    ci = cap['color_intrinsics']
    intr = geometry.Intrinsics.from_stream_dict({'width': ci['width'], 'height': ci['height'], 'intrinsics': ci})
    rgb = np.asarray(Image.open(REPO / 'data' / 'camera' / c / 'input' / f'{c}.png').convert('RGB'))
    depth = _read_depth_png(REPO / cap['depth']['file'])
    reg, why = reg_of(rgb, depth, float(cap['depth']['depth_scale_m_per_unit']), intr)
    q_scan = np.array(cap['robot']['positions_rad'][:6])
    out = {'q_scan': q_scan.tolist()}
    if reg is None:
        out['scan_registration'] = why
        T_bp_scan = None
    else:
        T_bp_scan = ik.fk_frame(q_scan, T_opt) @ T_of(reg.R, reg.t)
        out['scan_plate_in_base'] = pose_summary(T_bp_scan) | {'reproj_px': round(reg.reproj_px_rms, 2)}
        # planned surface path in the plate frame (scan-time transform: FK error at the scan pose cancels)
        P = np.asarray(rec['trace']['segments'][0]['surface_points_m'], float)
        Pp = (np.linalg.inv(T_bp_scan) @ np.c_[P, np.ones(len(P))].T).T[:, :3] * 1000
        # signed lateral offset of each plan point from the true centreline, travel = plan direction
        tang = np.gradient(Pp[:, :2], axis=0); tang /= np.linalg.norm(tang, axis=1)[:, None]
        sl = []
        for k, p in enumerate(Pp):
            d = np.hypot(*(main3[:, :2] - p[:2]).T); j = int(np.argmin(d))
            v = p[:2] - main3[j, :2]
            left = np.array([-tang[k, 1], tang[k, 0]])
            sl.append(float(np.sign(v @ left) * d[j]))
        sl = np.array(sl)
        out['plan_vs_true_centreline_mm'] = {'mean': round(sl.mean(), 2), 'sd': round(sl.std(), 2),
                                             'min': round(sl.min(), 2), 'max': round(sl.max(), 2),
                                             'per_point': sl.round(2).tolist(), 'plan_z_mm_mean': round(float(Pp[:, 2].mean()), 2)}
    # trace frames: plate in base from FK(measured) and FK(reference)
    fdir = run / 'trace_frames'
    sess = json.loads((fdir / 'session.json').read_text())
    ci2 = sess['color_intrinsics']
    intr2 = geometry.Intrinsics.from_stream_dict({'width': ci2['width'], 'height': ci2['height'], 'intrinsics': ci2})
    sc2 = float(sess['depth_scale_m_per_unit'])
    rows = []
    for side in sorted(fdir.glob('[0-9]*.json')):
        st = json.loads(side.read_text())['state']
        qm, qr = np.array(st['positions_rad'][:6]), np.array(st['ref_rad'][:6])
        p_ref = tt.tip_in_base(ik, T_opt, qr, tip_cam)
        loc = plan.locate(p_ref)
        on = bool(loc['distance_m'] <= 0.002 and not loc['at_end'])
        if not on:
            continue
        rgb = np.asarray(Image.open(fdir / f'{side.stem}_color.png').convert('RGB'))
        depth = _read_depth_png(fdir / f'{side.stem}_depth.png')
        reg, why = reg_of(rgb, depth, sc2, intr2)
        row = {'frame': side.stem, 'arc_mm': round(loc['arc_m'] * 1000, 1)}
        if reg is None:
            row['why'] = why; rows.append(row); continue
        T_cp = T_of(reg.R, reg.t)
        Tm = ik.fk_frame(qm, T_opt) @ T_cp
        Tr = ik.fk_frame(qr, T_opt) @ T_cp
        row |= {'meas': pose_summary(Tm), 'ref': pose_summary(Tr)}
        if T_bp_scan is not None:
            # the true crack point under the tip, in base, via this frame's plate pose vs via the scan's plate pose
            tip_b = tt.tip_in_base(ik, T_opt, qm, tip_cam)
            tip_p_frame = (np.linalg.inv(Tm) @ np.append(tip_b, 1))[:3] * 1000   # = the camera truth
            tip_p_scan = (np.linalg.inv(T_bp_scan) @ np.append(tip_b, 1))[:3] * 1000  # where FK says the tip is on the scan's plate
            dv = tip_p_frame - tip_p_scan          # plate frame mm: apparent plate shift (frame vs scan), at the tip
            left_b = loc['left']; n_b = loc['normal']
            R_pb = np.linalg.inv(T_bp_scan)[:3, :3]
            row['tip_frame_minus_scan_mm'] = dv.round(2).tolist()
            row['shift_on_left_mm'] = round(float(dv @ (R_pb @ left_b)), 2)
            row['shift_on_normal_mm'] = round(float(dv @ (R_pb @ n_b)), 2)
        rows.append(row)
    out['trace_rows'] = rows
    ok = [r for r in rows if 'meas' in r]
    if ok:
        O = np.array([r['meas']['origin_mm'] for r in ok]); Y = np.array([r['meas']['yaw_deg'] for r in ok])
        out['trace_plate_in_base_meas'] = {'n': len(ok), 'origin_mean_mm': O.mean(0).round(2).tolist(),
                                           'origin_sd_mm': O.std(0).round(2).tolist(), 'yaw_mean_deg': round(Y.mean(), 3),
                                           'yaw_sd_deg': round(Y.std(), 3)}
        if T_bp_scan is not None:
            s = np.array([r['shift_on_left_mm'] for r in ok]); h = np.array([r['shift_on_normal_mm'] for r in ok])
            out['shift_frame_vs_scan_on_left_mm'] = {'mean': round(s.mean(), 2), 'sd': round(s.std(), 2),
                                                     'median': round(float(np.median(s)), 2), 'last': round(float(s[-1]), 2)}
            out['shift_frame_vs_scan_on_normal_mm'] = {'mean': round(h.mean(), 2), 'sd': round(h.std(), 2)}
    res[c] = out
    print(c, json.dumps({k: v for k, v in out.items() if k not in ('trace_rows',)} | {
        'plan_vs_true_centreline_mm': {k: v for k, v in out.get('plan_vs_true_centreline_mm', {}).items() if k != 'per_point'}}),
        flush=True)
out_path.write_text(json.dumps(res, indent=1) + '\n')
