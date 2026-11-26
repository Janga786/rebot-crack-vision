import sys, os, json, numpy as np
from crackvision import gravity_model as gm, kinematics
from crackvision.arm_ik import ArmIK
ROOT='/home/boosterk1/Projects/rebot_crack_vision/'
R=os.path.expanduser('~/rebot_setup/runs/')
ee_cad=kinematics.load_end_effector(ROOT+'config/robot/end_effector.yaml')
ee_fit=kinematics.load_end_effector(ROOT+'config/robot/end_effector.fitted_2026-11-11.yaml')
ik_cad=ArmIK(end_effector=ee_cad); ik_fit=ArmIK(end_effector=ee_fit); ik_gl=ArmIK(tool='gripper_link')
for n in sys.argv[1:]:
    run=gm.load_run(R+n+'.csv'); js=json.load(open(R+n+'.json')); off=js.get('j1_offset') or 0
    t=run['t']; ref=run['ref'][:,:6].copy(); pos=run['pos'][:,:6].copy(); ref[:,0]-=off; pos[:,0]-=off
    mode=run['mode']
    sel=np.flatnonzero(mode=='path')[::10]
    def P(ik,Q): return np.array([ik.fk(q)[:3,3] for q in Q])
    tc_ref=P(ik_cad,ref[sel]); tf_ref=P(ik_fit,ref[sel]); tf_pos=P(ik_fit,pos[sel]); gl_pos=P(ik_gl,pos[sel]); gl_ref=P(ik_gl,ref[sel])
    dev=np.linalg.norm(tf_pos-tf_ref,axis=1)*1e3
    # crack-workspace rows only (J2 < -1.0)
    cw=pos[sel,1]<-1.0
    k=np.argmin(tf_pos[cw,2]); 
    print(n[:32], 'crack-ws rows', cw.sum())
    print('   min tip z: planned (CAD ee, ref) %.1f mm | fitted ee at ref %.1f mm | fitted ee at measured %.1f mm (t=%.1f)  [plate top ~ +14.6 mm]'%(tc_ref[cw,2].min()*1e3, tf_ref[cw,2].min()*1e3, tf_pos[cw,2].min()*1e3, t[sel][cw][k]))
    print('   gripper_link z min: ref %.1f mm, measured %.1f mm (guard floor now 70 mm)'%(gl_ref[cw,2].min()*1e3, gl_pos[cw,2].min()*1e3))
    print('   tip displacement measured-vs-ref (fitted ee): median %.1f, max %.1f mm; vertical (meas-ref) min %.1f mm'%(np.median(dev[cw]),dev[cw].max(),((tf_pos-tf_ref)[cw,2]).min()*1e3))
