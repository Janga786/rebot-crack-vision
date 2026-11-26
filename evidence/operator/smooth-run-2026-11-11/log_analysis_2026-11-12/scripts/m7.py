import sys, os, json, numpy as np
from crackvision import gravity_model as gm
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from m1 import dwells
R=os.path.expanduser('~/rebot_setup/runs/')
allrows=[]
for n in sys.argv[1:]:
    run=gm.load_run(R+n+'.csv'); t=run['t']; ref=run['ref'][:,:6]; pos=run['pos'][:,:6]; vel=run['vel'][:,:6]
    for a,b in dwells(t,ref):
        if t[b]-t[a]<0.4 or abs(pos[a,1])<0.3: continue
        bb=max(a+1,b-int(0.3*200))      # exclude the next move's start
        fin=np.median(pos[max(a,bb-60):bb+1],axis=0)
        # last time before bb where any joint was > 3 mrad from final, relative to the move end t[a]
        far=np.flatnonzero((np.abs(pos[:bb+1]-fin)>0.003).any(1))
        t_in=(t[far[-1]+1]-t[a]) if len(far) else -99
        fast=np.flatnonzero((np.abs(vel[:bb+1])>0.05).any(1))
        t_slow=(t[fast[-1]+1]-t[a]) if len(fast) else -99
        post=pos[a:bb+1]-fin
        vmax=np.abs(vel[a:bb+1]).max(0)
        # time the move took (ref moving) -> previous dwell end
        allrows.append((n[5:25],round(t[a],2),round(t[b]-t[a],2),round(t_in,3),round(t_slow,3),np.round(np.abs(post).max(0)*1e3,2).tolist(),np.round(vmax,3).tolist()))
for r in allrows: print(r)
ti=np.array([r[3] for r in allrows]); ts=np.array([r[4] for r in allrows])
print('within 3 mrad of final, relative to the move end: min %.3f median %.3f max %.3f s'%(ti.min(),np.median(ti),ti.max()))
print('|vel|<0.05 on all joints, relative to the move end: min %.3f median %.3f max %.3f s'%(ts.min(),np.median(ts),ts.max()))
