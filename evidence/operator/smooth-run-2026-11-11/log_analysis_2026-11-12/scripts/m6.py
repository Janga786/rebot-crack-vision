import sys, os, json, numpy as np
from crackvision import gravity_model as gm
np.set_printoptions(linewidth=220, suppress=True)
R=os.path.expanduser('~/rebot_setup/runs/')
UG=gm.UrdfGravity(); EX=gm.extra_bodies(gm.load_model())
for n in sys.argv[1:]:
    run=gm.load_run(R+n+'.csv'); js=json.load(open(R+n+'.json'))
    t=run['t']; ref=run['ref'][:,:6]; pos=run['pos'][:,:6]; ff=run['ff'][:,:6]; tq=run['torq'][:,:6]
    q=pos.copy(); q[:,0]-=js.get('j1_offset') or 0
    G=UG.hold_torques(q,EX)
    vref=np.r_[np.zeros((1,6)),np.diff(ref,axis=0)/np.maximum(np.diff(t),1e-3)[:,None]]
    fr=gm.runner_friction(vref)
    ffm,lim,refused=gm.model_feed_forward(G,fr)
    cap=np.array([gm.FF_CAP[k] for k in gm.ARM])
    i3=np.abs(ff[:,2]).argmax()
    print(n[:30],'|G_model| max',np.round(np.abs(G).max(0),2),'| model ff max',np.round(np.abs(ffm).max(0),2),'frac cap',np.round(np.abs(ffm).max(0)/cap,2),'friction-limited rows %',np.round(lim.mean(0)*100,1),'refused',refused.any(0).tolist())
    print('    logged ff max',np.round(np.abs(ff).max(0),2),'(J3 max at t=%.1f %s q3=%.3f)'%(t[i3],run['mode'][i3],pos[i3,2]),' |torq| max',np.round(np.abs(tq).max(0),2), ' max |tq - G_model| (moving incl.)',np.round(np.abs(tq-G).max(0),2))
