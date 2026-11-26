"""Runner-log analysis: tracking per block, dwells (rest error vs gravity model), settling, oscillation, loop timing.
Usage: env.sh python m1.py RUN [RUN...]   (RUN = basename without extension in ~/rebot_setup/runs)
Writes m1_<RUN>.json next to this script and prints a text report."""
import json, os, sys
from pathlib import Path
import numpy as np
from crackvision import gravity_model as gm

np.set_printoptions(linewidth=200, suppress=True)
R = Path(os.path.expanduser('~/rebot_setup/runs'))
HERE = Path(__file__).resolve().parent
UG = gm.UrdfGravity()
CUR = gm.load_model()
OLD = gm.load_model(HERE / 'gravity_model_fb48a5b.yaml')
EX_CUR, EX_OLD = gm.extra_bodies(CUR), gm.extra_bodies(OLD)
SC = np.array([gm.RUNNER_SCALE[k] for k in gm.ARM])
VR = CUR['valid_range']


def blocks(run):
    mode, seg = run['mode'], run['seg']
    k = 0; lab = []
    prev = None
    for m, s in zip(mode, seg):
        if m == 'chain_hold' and prev != 'chain_hold':
            k += 1
        lab.append(f'c{k}:{m}/{s}' if m in ('path', 'chain_hold', 'final_hold') else f'{m}/{s}')
        prev = m
    lab = np.array(lab)
    ch = np.r_[0, np.nonzero(lab[1:] != lab[:-1])[0] + 1, len(lab)]
    return lab, list(zip(ch[:-1], ch[1:]))


def dwells(t, ref, minlen=0.4, tol=2e-4):
    """Intervals [a, b] where ref (j1..j6) stays within tol of ref[b] (all joints) for >= minlen s; a = first tick of
    the dwell (move end)."""
    n = len(t)
    still = np.r_[False, np.all(np.abs(np.diff(ref, axis=0)) < 1e-9, axis=1)]
    out = []
    i = 0
    while i < n:
        if still[i]:
            j = i
            while j + 1 < n and still[j + 1]:
                j += 1
            b = j
            a = i - 1
            # walk back while ref within tol of the final value (slow min-jerk tail)
            while a > 0 and np.all(np.abs(ref[a - 1] - ref[b]) <= tol):
                a -= 1
            if t[b] - t[a] >= minlen:
                if out and a <= out[-1][1]:
                    out[-1] = (out[-1][0], b)
                else:
                    out.append((a, b))
            i = j + 1
        else:
            i += 1
    return out


def settle(t, pos, vel, a, b, tol=0.003, vtol=0.05, win=0.5):
    """(strict, window, per-joint strict) settle times after t[a]."""
    fin = np.median(pos[max(a, b - 60):b + 1], axis=0)
    okp = np.abs(pos[a:b + 1] - fin) <= tol
    okv = np.abs(vel[a:b + 1]) <= vtol
    ok = (okp & okv).all(1)
    bad = np.nonzero(~ok)[0]
    strict = 0.0 if len(bad) == 0 else (t[a + bad[-1] + 1] - t[a] if a + bad[-1] + 1 <= b else None)
    pj = []
    for j in range(pos.shape[1]):
        bj = np.nonzero(~(okp[:, j] & okv[:, j]))[0]
        pj.append(0.0 if len(bj) == 0 else (t[min(a + bj[-1] + 1, b)] - t[a]))
    # window criterion (smooth_run.wait_hold-like): ptp <= tol over [ts, ts+win] and |vel| <= vtol in it
    wt = None
    tt = t[a:b + 1]
    for k in range(0, len(tt)):
        e = np.searchsorted(tt, tt[k] + win)
        if e >= len(tt):
            break
        seg = pos[a + k:a + e + 1]
        if np.ptp(seg, axis=0).max() <= tol and np.abs(vel[a + k:a + e + 1]).max() <= vtol:
            wt = tt[k] - t[a]
            break
    return strict, wt, pj, fin


def osc(t, x, t0, t1):
    m = (t >= t0) & (t <= t1)
    if m.sum() < 200:
        return None
    tt, xx = t[m], x[m]
    xx = xx - np.polyval(np.polyfit(tt, xx, 1), tt)
    tu = np.arange(tt[0], tt[-1], 0.005)
    xu = np.interp(tu, tt, xx)
    w = np.hanning(len(xu))
    F = np.abs(np.fft.rfft(xu * w)); fr = np.fft.rfftfreq(len(xu), 0.005)
    k = F[1:].argmax() + 1
    return dict(rms=float(xx.std()), ptp=float(np.ptp(xx)), f=float(fr[k]), amp=float(2 * F[k] / w.sum()))


def main(names):
    for n in names:
        run = gm.load_run(R / f'{n}.csv'); js = json.loads((R / f'{n}.json').read_text())
        t = run['t']; ref = run['ref'][:, :6]; pos = run['pos'][:, :6]; vel = run['vel'][:, :6]
        tq = run['torq'][:, :6]; ff = run['ff'][:, :6]
        KP = np.array([js['gains'][k][0] for k in gm.ARM]); KD = np.array([js['gains'][k][1] for k in gm.ARM])
        q_phys = pos.copy(); q_phys[:, 0] -= js.get('j1_offset') or 0.0
        Gc = UG.hold_torques(q_phys, EX_CUR); Go = UG.hold_torques(q_phys, EX_OLD); Gu = UG.hold_torques(q_phys, ())
        err = ref - pos
        out = dict(run=n, gravity_model=js.get('gravity_model'), gains_override=js.get('gains_override'),
                   slow=js.get('slow'), outcome=js.get('outcome'), json_max_err=js['stats']['max_err'],
                   json_max_gap_ms=js['stats']['max_gap_s'] * 1e3)
        print(f'\n===== {n}  gm={js.get("gravity_model")} gains={js["gains"]} slow={js.get("slow")} outcome={js.get("outcome")}')
        print(f' whole-run max|ref-pos| mrad {np.round(np.abs(err).max(0) * 1e3, 1)}; |torq| max {np.round(np.abs(tq).max(0), 2)}; |ff| max {np.round(np.abs(ff).max(0), 2)}; |vel| max {np.round(np.abs(vel).max(0), 3)}')
        print(f' pos range: min {np.round(pos.min(0), 3)} max {np.round(pos.max(0), 3)}')
        out['max_err_mrad'] = (np.abs(err).max(0) * 1e3).tolist()
        out['torq_max'] = np.abs(tq).max(0).tolist(); out['ff_max'] = np.abs(ff).max(0).tolist()
        out['pos_min'] = pos.min(0).tolist(); out['pos_max'] = pos.max(0).tolist()
        j2 = np.abs(err[:, 1]).argmax()
        print(f' J2 max err {err[j2, 1] * 1e3:+.1f} mrad at t={t[j2]:.2f} {run["mode"][j2]}/{run["seg"][j2]} q={np.round(pos[j2], 3)} vref? torq {tq[j2, 1]:+.2f} ff {ff[j2, 1]:+.2f} Gcur {Gc[j2, 1]:+.2f}')
        # ---- blocks
        lab, bl = blocks(run)
        out['blocks'] = []
        print(' blocks: label t0..t1 | max|err| mrad j1..j6 | end err (last 0.25 s mean) j2 j3 j4')
        for a, b in bl:
            e = np.abs(err[a:b]).max(0) * 1e3
            ee = err[max(a, b - 50):b].mean(0) * 1e3
            out['blocks'].append(dict(label=lab[a], t0=float(t[a]), t1=float(t[b - 1]), max_err_mrad=e.tolist(), end_err_mrad=ee.tolist()))
            if t[b - 1] - t[a] > 0.2:
                print(f'  {lab[a]:<22} {t[a]:7.2f}..{t[b - 1]:7.2f} | {np.round(e, 1)} | {ee[1]:+6.1f} {ee[2]:+6.1f} {ee[3]:+6.1f}')
        # ---- loop timing
        dt = np.diff(t) * 1e3
        L = dict(median=float(np.median(dt)), mean=float(dt.mean()), p99=float(np.percentile(dt, 99)),
                 p999=float(np.percentile(dt, 99.9)), max=float(dt.max()), n=int(len(dt)),
                 n_gt7=int((dt > 7).sum()), n_gt10=int((dt > 10).sum()), n_gt20=int((dt > 20).sum()), n_gt30=int((dt > 30).sum()))
        bym = {}
        for m in np.unique(run['mode'][1:]):
            mm = run['mode'][1:] == m
            d = dt[mm]
            bym[str(m)] = dict(n=int(mm.sum()), p99=float(np.percentile(d, 99)), max=float(d.max()), n_gt10=int((d > 10).sum()))
        L['by_mode'] = bym
        top = np.argsort(dt)[::-1][:8]
        L['top'] = [dict(ms=float(dt[k]), t=float(t[k + 1]), where=str(lab[k + 1])) for k in top]
        out['loop'] = L
        print(f' loop dt ms: median {L["median"]:.2f} mean {L["mean"]:.3f} p99 {L["p99"]:.2f} p99.9 {L["p999"]:.2f} max {L["max"]:.1f}; >7 {L["n_gt7"]} >10 {L["n_gt10"]} >20 {L["n_gt20"]} >30 {L["n_gt30"]} of {L["n"]}')
        print('   by mode: ' + '; '.join(f'{m}: n={v["n"]} p99={v["p99"]:.1f} max={v["max"]:.1f} >10ms={v["n_gt10"]}' for m, v in bym.items()))
        print('   top gaps: ' + ', '.join(f'{d["ms"]:.1f}@{d["t"]:.2f}({d["where"]})' for d in L['top']))
        # ---- dwells
        out['dwells'] = []
        print(' dwells: t_end_of_move..t_end (len) label | q j2 j3 j4 | rest err mrad j1..j6 | pred cur j2 j3 j4 | pred old | tq-Gcur Nm j2 j3 j4 | settle strict/window s | per-joint | osc')
        for a, b in dwells(t, ref):
            m = slice(max(a, b - 100), b + 1)
            q = q_phys[m].mean(0); e = err[m].mean(0); f = ff[m].mean(0); tqm = tq[m].mean(0)
            gc, go, gu = Gc[m].mean(0), Go[m].mean(0), Gu[m].mean(0)
            pc = (gc - f) / KP; po = (go - f) / KP; pdoc = (gc - SC * gu) / KP
            st, wt, pj, fin = settle(t, pos, vel, a, b)
            # approach direction of the ref in the last 1 s before the dwell
            i0 = np.searchsorted(t, t[a] - 1.0)
            appr = np.sign(np.round((ref[a] - ref[i0]) * 1e3, 1))
            # peak lag at the move end and overshoot after
            e_at = err[a] * 1e3
            post = err[a:b + 1] * 1e3
            outside = [k for i, k in enumerate(gm.ARM) if k in VR and not (VR[k][0] - 1e-3 <= q[i] <= VR[k][1] + 1e-3)]
            o = {}
            if t[b] - t[a] > 1.5:
                for j in (1, 2, 3):
                    r = osc(t, pos[:, j], t[a] + 1.0, t[b]); rv = osc(t, vel[:, j], t[a] + 1.0, t[b]); rt = osc(t, tq[:, j], t[a] + 1.0, t[b])
                    o[f'j{j + 1}'] = dict(pos=r, vel=rv, torq=rt)
            # transient ringing in the first 1.5 s: zero crossings of vel j2/j3
            ring = {}
            for j in (1, 2, 3):
                mm = (t >= t[a]) & (t <= min(t[b], t[a] + 1.5))
                v = vel[mm, j]
                big = np.abs(v) > 0.02
                zc = np.nonzero(np.diff(np.sign(v[big])))[0] if big.sum() > 2 else []
                ring[f'j{j + 1}'] = dict(vel_absmax=float(np.abs(v).max()), sign_changes=int(len(zc)),
                                       pos_overshoot_mrad=float(np.abs(post[:, j] - post[-1, j]).max()))
            d = dict(t_move_end=float(t[a]), t_end=float(t[b]), dur=float(t[b] - t[a]), label=str(lab[b]), q=q.tolist(),
                     err_mrad=(e * 1e3).tolist(), pred_cur_mrad=(pc * 1e3).tolist(), pred_old_mrad=(po * 1e3).tolist(),
                     pred_doc_formula_mrad=(pdoc * 1e3).tolist(), torq=tqm.tolist(), ff=f.tolist(), G_cur=gc.tolist(), G_old=go.tolist(),
                     G_urdf=gu.tolist(), settle_strict_s=st, settle_window_s=wt, settle_per_joint_s=pj, approach=appr.tolist(),
                     err_at_move_end_mrad=e_at.tolist(), outside_valid=outside, osc=o, ring=ring,
                     rest_ptp_mrad=(np.ptp(pos[m], axis=0) * 1e3).tolist())
            out['dwells'].append(d)
            if d['dur'] >= 0.4:
                oss = ' '.join(f'{k}:{v["pos"]["ptp"] * 1e3:.2f}mrad/{v["torq"]["ptp"]:.2f}Nm@{v["torq"]["f"]:.1f}Hz' for k, v in o.items() if v['pos']) if o else '-'
                print(f'  {t[a]:7.2f}..{t[b]:7.2f} ({t[b] - t[a]:5.2f}) {lab[b]:<16} | {q[1]:+.3f} {q[2]:+.3f} {q[3]:+.3f} | {np.round(e * 1e3, 1)} | '
                      f'{pc[1] * 1e3:+6.1f} {pc[2] * 1e3:+6.1f} {pc[3] * 1e3:+6.1f} | {po[1] * 1e3:+6.1f} {po[2] * 1e3:+6.1f} {po[3] * 1e3:+6.1f} | '
                      f'{tqm[1] - gc[1]:+5.2f} {tqm[2] - gc[2]:+5.2f} {tqm[3] - gc[3]:+5.2f} | {st if st is None else round(st, 2)}/{wt if wt is None else round(wt, 2)} | '
                      f'{np.round(pj, 2)} | appr {appr[1:4]} {"OUT:" + ",".join(outside) if outside else ""} | {oss}')
        # ---- moving residual: model-implied error vs measured, path rows with |v_ref| large
        path = run['mode'] == 'path'
        vref = np.r_[np.zeros((1, 6)), np.diff(ref, axis=0) / np.maximum(np.diff(t), 1e-3)[:, None]]
        mov = path & (np.abs(vref[:, 1:4]).max(1) > 0.02)
        if mov.any():
            mi = (Gc[mov] - ff[mov]) / KP
            d = (err[mov] - mi) * 1e3
            out['moving_resid_mrad'] = dict(mean=d.mean(0).tolist(), rms=np.sqrt((d ** 2).mean(0)).tolist(), n=int(mov.sum()))
            print(f' moving rows ({mov.sum()}): measured err - (Gcur-ff)/kp  mean {np.round(d.mean(0), 1)} rms {np.round(np.sqrt((d ** 2).mean(0)), 1)} mrad (includes friction + damping lag)')
        (HERE / f'm1_{n}.json').write_text(json.dumps(out, indent=1, default=float))


if __name__ == '__main__':
    main(sys.argv[1:])
