exec(open('/tmp/claude-1000/-home-boosterk1/6de7efff-a635-4062-9723-be62a8da4f21/scratchpad/he01diag/diag_val.py').read().split('m0 = np.zeros')[0])
from crackvision.config import load_config
cands = {"CAD (end_effector.yaml)": R/"config/robot/end_effector.yaml",
         "in force: fitted 2026-11-11": R/"config/robot/end_effector.fitted_2026-11-11.yaml",
         "new: handeye 20261115": R/"config/robot/end_effector.handeye_20261115.yaml"}
Hg=[v.T_base_gripper for v in views]; Hc=[v.Hc for v in views]
for name,p in cands.items():
    X = he.cad_T_gripper_optical(p)
    pts = np.array([he.apply_T(Hg[i]@X@Hc[i], C) for i in range(len(views))])   # (18,25,3) every corner per view
    mean = pts.mean(0); d = np.linalg.norm(pts-mean, axis=2)*1000
    print(f"{name:30s} board-corner spread across the 18 poses: rms {np.sqrt((d**2).mean()):6.1f} mm, max {d.max():6.1f} mm; board centre {np.round(mean.mean(0),3)}")
