import json,numpy as np
from pathlib import Path
from PIL import Image
from crackvision import crack_trace as ct, kinematics, geometry, specimen as sp, specimen_eval as se
from crackvision.arm_ik import ArmIK
from crackvision.recording import _read_depth_png
REPO=Path('/home/boosterk1/Projects/rebot_crack_vision')
spec=sp.load_specimen(sp.ensure_extracted(REPO/'specimens','crack_01'))
ee=kinematics.load_end_effector(kinematics.end_effector_path(REPO)); ik=ArmIK(end_effector=ee); _,T_opt=ct.camera_frames(ee)
for c in ['tr18_ff0b','tr18_fric','tr18_obs','tr18_tilt30','tr18_tilt30_laws','spec07']:
    cap=json.loads((REPO/'data'/'captures'/f'{c}_capture.json').read_text()); ci=cap['color_intrinsics']
    intr=geometry.Intrinsics.from_stream_dict({'width':ci['width'],'height':ci['height'],'intrinsics':ci})
    rgb=np.asarray(Image.open(REPO/'data'/'camera'/c/'input'/f'{c}.png').convert('RGB')); depth=_read_depth_png(REPO/cap['depth']['file'])
    reg=se.register_plate(rgb,depth,float(cap['depth']['depth_scale_m_per_unit']),intr,spec)
    T=ik.fk_frame(np.array(cap['robot']['positions_rad'][:6]),T_opt)
    n_plate=T[:3,:3]@reg.R[:,2]; n_plate*=np.sign(n_plate[2])
    s=json.loads((REPO/'data'/'crack_trace'/f'{c}_smooth'/'smooth_run.json').read_text())['trace']['segments'][0]
    p=np.array(s['surface_points_m']); U,S,Vt=np.linalg.svd(p-p.mean(0)); n=Vt[2]*np.sign(Vt[2][2]); t=Vt[0]*np.sign((p[-1]-p[0])@Vt[0])
    left=np.cross(n_plate,t); left/=np.linalg.norm(left)
    d=np.degrees(np.arcsin((n-n_plate)@left)); h=s['hover_m']*1000
    print(f"{c:17s} plate normal (base) {np.round(n_plate,4)}  plan normal {np.round(n,4)}  plan-vs-plate tilt sideways {d:+.2f} deg -> hover tip sideways {h*np.sin(np.radians(d)):+.2f} mm (+ = left of travel); plate-normal vs base z {np.degrees(np.arccos(n_plate[2])):.2f} deg")
