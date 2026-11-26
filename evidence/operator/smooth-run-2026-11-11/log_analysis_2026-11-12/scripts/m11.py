import os, json, numpy as np
from crackvision import gravity_model as gm, kinematics
from crackvision.arm_ik import ArmIK
from crackvision.crack_trace import camera_frames
ROOT='/home/boosterk1/Projects/rebot_crack_vision/'
ee=kinematics.load_end_effector(ROOT+'config/robot/end_effector.fitted_2026-11-11.yaml')
ik=ArmIK(end_effector=ee)
T=ee.T_gripper_link_camera_link
# optical frame: camera_link -> optical (x right,y down,z fwd): quat [-0.5,0.5,-0.5,0.5]
from scipy.spatial.transform import Rotation as Rr
To=np.eye(4); To[:3,:3]=Rr.from_quat([-0.5,0.5,-0.5,0.5]).as_matrix()
for f in ['spec02','spec03','spec04','print02']:
    s=json.load(open(ROOT+f'data/camera/{f}/crack_trace_capture.json'))['state']
    qm=np.array(s['positions_rad']); qr=np.array(s['ref_rad'])
    Pm=ik.fk_frame(qm,T@To); Pr=ik.fk_frame(qr,T@To)
    tilt=lambda P: np.degrees(np.arccos(-P[2,2]))
    print(f,'camera centre z meas %.1f mm vs ref %.1f mm (drop %.1f mm); horizontal shift %.1f mm; optical-axis tilt from vertical meas %.1f deg, ref %.1f deg'%(Pm[2,3]*1e3,Pr[2,3]*1e3,(Pr[2,3]-Pm[2,3])*1e3,np.linalg.norm(Pm[:2,3]-Pr[:2,3])*1e3,tilt(Pm),tilt(Pr)))
