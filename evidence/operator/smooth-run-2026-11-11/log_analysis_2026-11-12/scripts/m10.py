import json, numpy as np
from crackvision import gravity_model as gm
np.set_printoptions(linewidth=200, suppress=True)
d=json.load(open('/home/boosterk1/Projects/rebot_crack_vision/config/calibration/handeye_poses.json'))
Q=np.array([p['q_rad'] for p in d['poses']]); ids=[p['id'] for p in d['poses']]
UG=gm.UrdfGravity(); doc=gm.load_model(); EX=gm.extra_bodies(doc)
Gm=UG.hold_torques(Q,EX); Gu=UG.hold_torques(Q,())
KP=np.array([gm.KP[k] for k in gm.ARM]); SC=np.array([gm.RUNNER_SCALE[k] for k in gm.ARM])
sag_stock=(Gm-SC*Gu)/KP*1e3
vr=doc['valid_range']
print('pose  q(j2..j6)                          G_model j2..j6               sag stock-ff mrad j2..j4   outside valid_range')
for i,q in enumerate(Q):
    out=[k for j,k in enumerate(gm.ARM) if k in vr and not (vr[k][0]<=q[j]<=vr[k][1])]
    print(ids[i], np.round(q[1:],2), np.round(Gm[i,1:],2), np.round(sag_stock[i,1:4],1), out)
print('max |G| j2..j6', np.round(np.abs(Gm).max(0)[1:],2), ' max |sag stock| j2..j4', np.round(np.abs(sag_stock).max(0)[1:4],1))
print('J2 G sign changes across poses:', (np.sign(Gm[:,1])>0).sum(), 'positive of', len(Q))
