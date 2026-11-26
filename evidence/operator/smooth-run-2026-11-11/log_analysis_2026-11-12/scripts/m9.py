import sys, os, json, numpy as np
from crackvision import gravity_model as gm, kinematics
from crackvision.arm_ik import ArmIK
sys.path.insert(0,'.'); from m1 import blocks
ROOT='/home/boosterk1/Projects/rebot_crack_vision/'
R=os.path.expanduser('~/rebot_setup/runs/')
ik_fit=ArmIK(end_effector=kinematics.load_end_effector(ROOT+'config/robot/end_effector.fitted_2026-11-11.yaml')); ik_gl=ArmIK(tool='gripper_link')
ik_cad=ArmIK(end_effector=kinematics.load_end_effector(ROOT+'config/robot/end_effector.yaml'))
for n in sys.argv[1:]:
    run=gm.load_run(R+n+'.csv'); js=json.load(open(R+n+'.json')); off=js.get('j1_offset') or 0
    t=run['t']; ref=run['ref'][:,:6].copy(); pos=run['pos'][:,:6].copy(); ref[:,0]-=off; pos[:,0]-=off
    lab,bl=blocks(run); print(n[:30])
    for a,b in bl:
        if t[b-1]-t[a]<0.3 or pos[a:b,1].min()>-1.0: continue
        s=np.arange(a,b,5)
        zf=np.array([ik_fit.fk(q)[2,3] for q in pos[s]]); zfr=np.array([ik_fit.fk(q)[2,3] for q in ref[s]]); zg=np.array([ik_gl.fk(q)[2,3] for q in pos[s]]); zc=np.array([ik_cad.fk(q)[2,3] for q in ref[s]])
        k=zf.argmin()
        print('  %-18s %6.1f..%6.1f tip(fit,meas) min %5.1f mm [at ref %5.1f, CAD-planned %5.1f] gripper_link(meas) min %5.1f mm ; J2 err there %4.1f mrad'%(lab[a],t[a],t[b-1],zf.min()*1e3,zfr[k]*1e3,zc[k]*1e3,zg.min()*1e3,(ref[s[k],1]-pos[s[k],1])*1e3))
