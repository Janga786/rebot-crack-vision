import json,numpy as np
R='/home/boosterk1/Projects/rebot_crack_vision/data/crack_trace/'
for c in ['tr18_ff0b','tr18_fric','tr18_obs','tr18_tilt30','tr18_tilt30_laws','spec07']:
    s=json.load(open(R+f'{c}_smooth/smooth_run.json'))['trace']['segments'][0]
    p=np.array(s['surface_points_m']); m=p.mean(0); U,S,Vt=np.linalg.svd(p-m)
    n=Vt[2]*np.sign(Vt[2][2]); t=Vt[0]*np.sign((p[-1]-p[0])@Vt[0])
    left=np.cross([0,0,1.0],t); left/=np.linalg.norm(left)
    tilt_side=np.degrees(np.arcsin(n@left))      # + = normal leans to the LEFT of travel
    tilt_along=np.degrees(np.arcsin(n@t))
    print(f"{c:17s} s2/s1 {S[1]/S[0]:.3f} s3/s2 {S[2]/S[1]:.3f}  normal tilt sideways {tilt_side:+.2f} deg along {tilt_along:+.2f} deg"
          f" -> hover point sideways at {s['hover_m']*1000:.0f} mm: {s['hover_m']*1000*np.sin(np.radians(tilt_side)):+.2f} mm; plane_normal recorded: {'plane_normal' in s}")
print('--- relative to the plate normal from the scan registration (FK at scan pose):')
from scipy.spatial.transform import Rotation as Rot
P=json.load(open('/tmp/claude-1000/-home-boosterk1/2d6990ee-ab59-46d8-a370-55c1b671acd4/scratchpad/lab18_after/plate_in_base.json'))
