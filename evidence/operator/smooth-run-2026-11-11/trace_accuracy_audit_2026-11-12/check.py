import json, csv, glob, numpy as np, cv2; from pathlib import Path
from crackvision import specimen_eval as se, specimen as sp, kinematics as K, geometry as G
from crackvision.arm_ik import ArmIK; from crackvision.crack_trace import camera_frames
spec = sp.load_specimen(sp.ensure_extracted(Path('specimens'), 'crack_01'))
xy = np.asarray(spec.centerline('main').dense(0.5)[0], float) / 1000; P = np.c_[xy, np.zeros(len(xy))]
ee = {k: K.load_end_effector(f'config/robot/{f}') for k, f in [('fit', 'end_effector.fitted_2026-11-11.yaml'), ('cad', 'end_effector.yaml')]}
ik = {k: ArmIK(end_effector=e) for k, e in ee.items()}; OFF = 0.00591278076171875
def tip(k, Q): return np.array([ik[k].fk(q)[:3, 3] for q in Q])
for C, win in [('spec03', (62.6, 77.3)), ('spec04', (71.3, 85.9))]:
    cap = json.load(open(f'data/captures/{C}_capture.json')); ci = cap['color_intrinsics']; qs = cap['robot']['positions_rad']
    intr = G.Intrinsics(ci['width'], ci['height'], ci['fx'], ci['fy'], ci['ppx'], ci['ppy'], ci['model'], tuple(ci['coeffs']))
    rgb = cv2.cvtColor(cv2.imread(f'data/camera/{C}/input/{C}.png'), cv2.COLOR_BGR2RGB); dep = cv2.imread(f'data/camera/{C}/{C}_depth.png', -1)
    reg = se.register_plate(rgb, dep, cap['depth']['depth_scale_m_per_unit'], intr, spec)
    out = {}
    for k in ('fit', 'cad'):
        T = ik[k].fk_frame(qs, camera_frames(ee[k])[1]); Rb = T[:3, :3] @ reg.R; tb = T[:3, :3] @ reg.t + T[:3, 3]
        cl = P @ Rb.T + tb; n = Rb[:, 2]; out[k] = (cl, n, tb)
        print(C, k, 'mid', np.round(cl.mean(0) * 1e3, 1), 'tilt', round(np.degrees(np.arccos(abs(n[2]))), 2), 'z ends', np.round(cl[[0, -1], 2] * 1e3, 1))
    d = (out['cad'][0] - out['fit'][0]) * 1e3; print(C, 'CAD-vs-fit same-point shift xy mean', np.round(d.mean(0), 1), 'median |xy|', round(np.median(np.hypot(d[:, 0], d[:, 1])), 1))
    rows = list(csv.DictReader(open(glob.glob(f'/home/boosterk1/rebot_setup/runs/traj_{C}_first_*.csv')[0])))
    t = np.array([float(r['t_s']) for r in rows]); seg = np.array([int(r['seg']) for r in rows]); mode = np.array([r['mode'] for r in rows])
    ref = np.array([[float(r[f'j{j}_ref']) for j in range(1, 7)] for r in rows]); pos = np.array([[float(r[f'j{j}_pos']) for j in range(1, 7)] for r in rows])
    ref[:, 0] -= OFF; pos[:, 0] -= OFF
    # check offset convention: CSV pos-OFF at scan should match capture joints; seg_004 point0/last vs CSV ref
    print(C, 'scan joint match mrad', round(1e3 * np.min(np.abs(pos - qs).max(1)), 3))
    sq = np.array([p['positions'] for p in json.load(open(f'data/crack_trace/{C}_smooth/seg_004.json'))['points']])
    print(C, 'seg004 start/end vs nearest CSV ref (mrad)', [round(1e3 * np.min(np.abs(ref - s).max(1)), 3) for s in (sq[0], sq[-1])], 'modes', sorted(set(mode)))
    cl, n, tb = out['fit']; w = (t >= win[0]) & (t <= win[1]); ws = w[::2]
    blk = np.where(seg == seg[w][0])[0]; blk = blk[::2]
    Tm, Tr = tip('fit', pos[w][::2]), tip('fit', ref[w][::2]); e = (Tm - Tr) * 1e3
    print(C, 'win seg', seg[w][0], 'mode', set(mode[w]), 'J2 ref-pos med mrad', round(1e3 * np.median(ref[w, 1] - pos[w, 1]), 1),
          'track dz med/min/max', np.round([np.median(e[:, 2]), e[:, 2].min(), e[:, 2].max()], 1), 'xy med/max', np.round([np.median(np.hypot(e[:, 0], e[:, 1])), np.hypot(e[:, 0], e[:, 1]).max()], 1), 'mean', np.round(e.mean(0), 1))
    h = (Tm - tb) @ n * 1e3; hb = (tip('fit', pos[blk]) - tb) @ n * 1e3
    print(C, 'clear fit-tip meas min/med/max', np.round([h.min(), np.median(h), h.max()], 1), 'whole seg min', round(hb.min(), 1),
          'CAD tool @ref med', round(np.median((tip('cad', ref[w][::2]) - tb) @ n * 1e3), 1), 'fit@ref med', round(np.median((Tr - tb) @ n * 1e3), 1))
    dxy = np.array([np.min(np.hypot(*(cl[:, :2] - p[:2]).T)) for p in Tm]) * 1e3
    print(C, 'e2e fit-tip xy to centreline med/p95/max', np.round([np.median(dxy), np.percentile(dxy, 95), dxy.max()], 1),
          'CAD tool @ref - fit tip @ref mean', np.round((tip('cad', ref[w][::2]) - Tr).mean(0) * 1e3, 1))
