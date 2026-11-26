import json,sys,numpy as np
S='/tmp/claude-1000/-home-boosterk1/2d6990ee-ab59-46d8-a370-55c1b671acd4/scratchpad/lab18_after'
P=json.load(open(S+'/plate_in_base.json'))
for c in sys.argv[1:]:
    E={r['frame']:r for r in json.load(open(f'{S}/eval_all/{c}_frames.json'))['rows']}
    pr={r['frame']:r for r in P[c]['trace_rows']}
    rows=[]
    for f,r in E.items():
        if not r['on_trace'] or r.get('c_true') is None: continue
        p=pr.get(f,{})
        rows.append((r['plan_arc_mm'],r['c_true'],r.get('c_meas'),r['c_joint'],p.get('shift_on_left_mm'),r['h_true'],r['h_joint'],p.get('shift_on_normal_mm')))
    A=np.array([[np.nan if v is None else v for v in x] for x in rows],float)
    arc,ct,cm,cj,sh,ht,hj,shn=A.T
    plan=np.array(P[c]['plan_vs_true_centreline_mm']['per_point'])
    resid=ct-cj-sh
    m=np.isfinite(cm)
    print(f"{c}: n={len(A)} c_true mean {np.mean(ct):.2f} sd {np.std(ct):.2f} | c_joint mean {np.mean(cj):.2f} sd {np.std(cj):.2f} | shift(frame-scan) mean {np.nanmean(sh):.2f} | c_true-cj-shift mean {np.nanmean(resid):.2f} sd {np.nanstd(resid):.2f} (expect plan err ~{np.mean(plan):.2f})")
    print(f"     c_meas-c_true on measured frames: n={m.sum()} bias {np.mean(cm[m]-ct[m]):.2f} rms {np.sqrt(np.mean((cm[m]-ct[m])**2)):.2f} | bias(c_true-cj) first3 {np.mean((ct-cj)[:3]):.2f} last3 {np.mean((ct-cj)[-3:]):.2f} | h_true-hover: mean {np.mean(ht):.2f}")
