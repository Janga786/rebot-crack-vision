import json,numpy as np,sys
R='/home/boosterk1/Projects/rebot_crack_vision/data/crack_trace/'
cases=['tr18_ff0b','tr18_fric','tr18_obs','tr18_tilt30','tr18_tilt30_laws']
P={c:np.array(json.load(open(R+f'{c}_smooth/smooth_run.json'))['trace']['segments'][0]['surface_points_m'])*1000 for c in cases}
def resample(p,step=1.0):
    s=np.concatenate([[0],np.cumsum(np.linalg.norm(np.diff(p[:,:2],axis=0),axis=1))])
    ss=np.arange(0,s[-1],step)
    return np.stack([np.interp(ss,s,p[:,i]) for i in range(3)],1),ss
ref,ss=resample(P['tr18_fric'])
t=np.gradient(ref[:,:2],axis=0); t/=np.linalg.norm(t,axis=1)[:,None]
left=np.stack([-t[:,1],t[:,0]],1)   # z x t, z up
def signed(p):
    q,_=resample(p,0.25)
    out=[]
    for i in range(len(ref)):
        d=q[:,:2]-ref[i,:2]
        # nearest along the normal: points of q close to the normal line
        along=d@t[i]; k=np.argmin(np.abs(along))
        out.append(d[k]@left[i])
    return np.array(out)
print('reference = tr18_fric plan; signed lateral offset of each plan vs it (mm, + = left of travel), along arc')
idx=[0,10,20,30,40,60,80,100,120,len(ref)-1]
print('arc_mm      '+' '.join(f'{ss[i]:6.0f}' for i in idx))
for c in cases:
    s=signed(P[c])
    print(f'{c:17s}'+' '.join(f'{s[i]:6.2f}' for i in idx), f' mean {s.mean():.2f} sd {s.std():.2f} last20mm mean {s[ss>ss[-1]-20].mean():.2f}')
    # also z diff
print('travel direction (first->last)', np.round(ref[-1]-ref[0],1))
