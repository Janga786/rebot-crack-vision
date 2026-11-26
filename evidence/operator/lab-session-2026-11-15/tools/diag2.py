exec(open('/tmp/claude-1000/-home-boosterk1/6de7efff-a635-4062-9723-be62a8da4f21/scratchpad/he01diag/diag.py').read().split('m0 = np.zeros')[0])
bl = sorted(set(batch.values())); bi = {p: bl.index(batch[p]) for p in batch}
def resid_b(p, sign=np.ones(6)):
    X = T6(p[:6]); out=[]
    for v in views:
        Tb = T6(p[6+6*bi[v.pose_id]:12+6*bi[v.pose_id]]); ids=v.detection.ids
        out.append((he.apply_T(ik.fk(v.q_rad*sign)@X@v.Hc, C[ids]) - he.apply_T(Tb, C[ids])).ravel())
    return np.concatenate(out)
p0 = np.r_[x6(X0), np.tile(x6(Tb0), len(bl))]
s = least_squares(resid_b, p0); r=s.fun.reshape(-1,3)
print(f"separate board pose per batch: corner rms {np.sqrt((r**2).sum(1).mean())*1000:.2f} mm, max {np.sqrt((r**2).sum(1)).max()*1000:.1f}")
for k in range(len(bl)):
    Tb=T6(s.x[6+6*k:12+6*k]); c=he.apply_T(Tb, np.array([[0.09,0.09,0]]))[0]
    print(f"   batch {bl[k]} board centre {np.round(c,4)}")
# sign flips (single board)
def resid_s(p, sign):
    X=T6(p[:6]); Tb=T6(p[6:12]); out=[]
    for v in views:
        ids=v.detection.ids
        out.append((he.apply_T(ik.fk(v.q_rad*sign)@X@v.Hc, C[ids]) - he.apply_T(Tb, C[ids])).ravel())
    return np.concatenate(out)
for j in range(6):
    sg=np.ones(6); sg[j]=-1
    Hg=[ik.fk(v.q_rad*sg) for v in views]
    try:
        Xs,_=he.calibrate_hand_eye(Hg,[v.Hc for v in views],"tsai")
    except Exception as e: print(j,e); continue
    Tbs=Hg[0]@Xs@views[0].Hc
    s=least_squares(resid_s, np.r_[x6(Xs),x6(Tbs)], args=(sg,)); r=s.fun.reshape(-1,3)
    print(f"joint{j+1} sign flipped: corner rms {np.sqrt((r**2).sum(1).mean())*1000:.2f} mm")
