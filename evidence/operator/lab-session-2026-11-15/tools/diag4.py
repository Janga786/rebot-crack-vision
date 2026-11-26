exec(open('/tmp/claude-1000/-home-boosterk1/6de7efff-a635-4062-9723-be62a8da4f21/scratchpad/he01diag/diag.py').read().split('m0 = np.zeros')[0])
def resid_k(p, kmask, omask):
    X=T6(p[:6]); Tb=T6(p[6:12]); nk=int(kmask.sum())
    k=np.ones(6); k[kmask]=1+p[12:12+nk]; o=np.zeros(6); o[omask]=p[12+nk:]
    out=[]
    for v in views:
        ids=v.detection.ids
        out.append((he.apply_T(ik.fk(v.q_rad*k+o)@X@v.Hc, C[ids]) - he.apply_T(Tb, C[ids])).ravel())
    return np.concatenate(out)
def fitk(kmask, omask, label):
    p0=np.r_[x6(X0), x6(Tb0), np.zeros(int(kmask.sum())+int(omask.sum()))]
    s=least_squares(resid_k, p0, args=(kmask,omask)); r=s.fun.reshape(-1,3)
    nk=int(kmask.sum()); k=np.ones(6); k[kmask]=1+s.x[12:12+nk]; o=np.zeros(6); o[omask]=s.x[12+nk:]
    X=T6(s.x[:6])
    print(f"{label:30s} rms {np.sqrt((r**2).sum(1).mean())*1000:6.2f} mm max {np.sqrt((r**2).sum(1)).max()*1000:5.1f}  scale {np.round(k,3)}  offs mrad {np.round(o*1000,1)}")
    return s
z=np.zeros(6,bool)
for j in range(6):
    m=z.copy(); m[j]=True; fitk(m, z, f"scale j{j+1}")
m=np.array([1,0,0,0,0,0],bool); fitk(m, np.array([0,1,1,1,1,1],bool), "scale j1 + offs j2..j6")
m=np.ones(6,bool); fitk(m, z, "scale all")
m=np.ones(6,bool); s=fitk(m, np.array([0,1,1,1,1,1],bool), "scale all + offs j2..j6")
