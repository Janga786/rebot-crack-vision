import json,sys,numpy as np
sys.path.insert(0,'/home/boosterk1/Projects/rebot_crack_vision/src')
from crackvision import specimen as sp
from pathlib import Path
S='/tmp/claude-1000/-home-boosterk1/2d6990ee-ab59-46d8-a370-55c1b671acd4/scratchpad/lab18_after'
R=Path('/home/boosterk1/Projects/rebot_crack_vision')
spec=sp.load_specimen(sp.ensure_extracted(R/'specimens','crack_01'))
xy,_,_=spec.centerline('main').dense(0.5)
P=json.load(open(S+'/plate_in_base.json'))
def lat(p, sgn_dir):
    d=np.hypot(*(xy-p[:2]).T); j=int(np.argmin(d))
    t=xy[min(j+8,len(xy)-1)]-xy[max(j-8,0)]; t=t/np.linalg.norm(t)*sgn_dir
    left=np.array([-t[1],t[0]]); return float((p[:2]-xy[j])@left)
out={}
for c in sys.argv[1:]:
    E={r['frame']:r for r in json.load(open(f'{S}/eval_all/{c}_frames.json'))['rows']} if Path(f'{S}/eval_all/{c}_frames.json').exists() else {}
    A={r['frame']:r for r in json.load(open(f'{S}/acc_{c}/trace_accuracy.json'))['rows']}
    pr={r['frame']:r for r in P[c]['trace_rows'] if 'tip_frame_minus_scan_mm' in r}
    # travel direction sign in plate frame: decide from the order of arc along the centreline over trace frames
    fr=sorted(pr); arcs=[A[f]['arc_mm'] for f in fr if f in A]
    sg=1.0 if arcs[-1]>arcs[0] else -1.0
    rows=[]
    for f in fr:
        if f not in A or not A[f].get('registered'): continue
        p=np.array(A[f]['tip_plate_mm']); dv=np.array(pr[f]['tip_frame_minus_scan_mm'])
        ct_me=lat(p,sg); cs=lat(p-dv,sg)
        e=E.get(f,{})
        rows.append((ct_me,e.get('c_true',np.nan),cs,e.get('c_joint',np.nan),p[2]-(p-dv)[2]))
    X=np.array(rows,float)
    ctm,ct,cs,cj,dz=X.T
    print(f"{c}: n={len(X)}  c_true(mine) mean {ctm.mean():.2f} [eval {np.nanmean(ct):.2f}, max|diff| {np.nanmax(np.abs(ctm-ct)) if np.isfinite(ct).any() else float('nan'):.2f}] | "
          f"FK+scan-plate predicts c {cs.mean():.2f} (sd {cs.std():.2f}) | c_joint {np.nanmean(cj):.2f} -> plan part {np.nanmean(cs-cj):.2f} | "
          f"unseen (true - FK/scan) {np.mean(ctm-cs):.2f} sd {np.std(ctm-cs):.2f}, first3 {np.mean((ctm-cs)[:3]):.2f} last3 {np.mean((ctm-cs)[-3:]):.2f} | unseen height {dz.mean():.2f}")
    out[c]={'c_true':ctm.round(2).tolist(),'c_fk_scan':cs.round(2).tolist(),'c_joint':cj.round(2).tolist()}
json.dump(out,open(S+'/decomp2_'+'_'.join(sys.argv[1:])[:60]+'.json','w'))
