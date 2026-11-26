"""Summaries over m1_*.json: dwell table in the crack workspace, friction-band fit, torque-sensor consistency."""
import json, glob
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
KP = np.array([100, 100, 80, 40, 40, 40.])
rows = []
for f in sorted(glob.glob(str(HERE / 'm1_*.json'))):
    d = json.load(open(f))
    for w in d['dwells']:
        if w['dur'] < 0.4 or w['outside_valid'] or abs(w['q'][1]) < 0.3:
            continue
        rows.append(dict(run=d['run'].replace('traj_', '')[:22], **w))
print(f'{len(rows)} crack-workspace dwells (>=0.4 s, J2 < -0.3, inside valid_range)')
print('run                    t_end_move dur | q2     q3     q4    | appr2 appr3 appr4 | err2  pc2  pdoc2 pold2 | err3  pc3  pold3 | err4 pc4 pold4 | tq-(kp*e+ff) j2 j3 j4')
for r in rows:
    e, pc, po, pd, a = r['err_mrad'], r['pred_cur_mrad'], r['pred_old_mrad'], r['pred_doc_formula_mrad'], r['approach']
    chk = np.array(r['torq']) - (KP * np.array(e) / 1e3 + np.array(r['ff']))
    print(f'{r["run"]:<22} {r["t_move_end"]:6.1f} {r["dur"]:5.1f} | {r["q"][1]:+.3f} {r["q"][2]:+.3f} {r["q"][3]:+.3f} | {a[1]:+.0f} {a[2]:+.0f} {a[3]:+.0f} | '
          f'{e[1]:5.1f} {pc[1]:5.1f} {pd[1]:5.1f} {po[1]:5.1f} | {e[2]:6.1f} {pc[2]:6.1f} {po[2]:6.1f} | {e[3]:5.1f} {pc[3]:5.1f} {po[3]:5.1f} | {chk[1]:+.2f} {chk[2]:+.2f} {chk[3]:+.2f}')
# friction-band fit: err - pred = c + b * appr  (per joint), current and old model
print('\nfit err - pred = c + b*approach_sign  (c = model bias, b = static-friction half-band), mrad and Nm')
for j in (1, 2, 3):
    A = np.array([[1.0, r['approach'][j]] for r in rows if r['approach'][j] != 0])
    for key in ('pred_cur_mrad', 'pred_old_mrad'):
        y = np.array([r['err_mrad'][j] - r[key][j] for r in rows if r['approach'][j] != 0])
        sol, *_ = np.linalg.lstsq(A, y, rcond=None)
        res = y - A @ sol
        print(f'  j{j + 1} {key:<14} n={len(y)}  c={sol[0]:+6.1f} mrad ({sol[0] * KP[j] / 1e3:+.2f} Nm)  b={sol[1]:+6.1f} mrad ({sol[1] * KP[j] / 1e3:+.2f} Nm)  resid rms {res.std():.1f} mrad, max {np.abs(res).max():.1f}; raw |err-pred| mean {np.abs(y).mean():.1f} max {np.abs(y).max():.1f}')
# J2 per pose band
print('\nJ2 by approach: err vs pred_cur')
for s in (-1, 1):
    y = [(r['q'][1], r['err_mrad'][1], r['pred_cur_mrad'][1]) for r in rows if r['approach'][1] == s]
    print(f'  approach {s:+d}: ' + ', '.join(f'q2 {q:+.2f}: {e:.0f} (pred {p:.0f})' for q, e, p in y))
# settle stats
st = [r['settle_strict_s'] for r in rows]
print('\nsettle strict s over crack dwells:', st)
