import json, numpy as np
from pathlib import Path
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation as Rot
from crackvision import handeye as he
R = Path.home()/"Projects/rebot_crack_vision"
sdir = R/"data/handeye/he01"
board, _ = he.session_board(sdir, None, 50.0)
views = [v for v in he.load_session(sdir, board, role="validation") if v.pose is not None]
C = board.corners_m()
print(len(views), "views")
batch = {}
for b in json.loads((sdir/"session.json").read_text())["batches"]:
    for p in b["captured"]: batch[p] = Path(b["plan"]).stem[-2:]
ik = he._fk_arm()
def T6(x): return he.make_T(Rot.from_rotvec(x[:3]).as_matrix(), x[3:6])
def x6(T): return np.r_[Rot.from_matrix(T[:3,:3]).as_rotvec(), T[:3,3]]
X0, _ = he.calibrate_hand_eye([v.T_base_gripper for v in views], [v.Hc for v in views], "tsai")
Tbb0 = np.mean([ (v.T_base_gripper@X0@v.Hc)[:3,3] for v in views],axis=0)
Tb0 = views[0].T_base_gripper@X0@views[0].Hc; Tb0[:3,3]=Tbb0
def resid(p, offs_mask):
    X = T6(p[:6]); Tb = T6(p[6:12]); dq = np.zeros(6); dq[offs_mask] = p[12:]
    out=[]
    for v in views:
        ids = v.detection.ids
        Tg = ik.fk(v.q_rad + dq)
        a = he.apply_T(Tg@X@v.Hc, C[ids]); b = he.apply_T(Tb, C[ids])
        out.append((a-b).ravel())
    return np.concatenate(out)
def per_view(p, mask):
    r = resid(p, mask); k=0; res={}
    for v in views:
        n=len(v.detection.ids)*3; rr=r[k:k+n].reshape(-1,3); k+=n
        res[v.pose_id]=float(np.sqrt((rr**2).sum(1).mean())*1000)
    return res
def fit(mask, label):
    p0 = np.r_[x6(X0), x6(Tb0), np.zeros(int(np.sum(mask)))]
    s = least_squares(resid, p0, args=(mask,), loss="linear")
    r = s.fun.reshape(-1,3); rms = np.sqrt((r**2).sum(1).mean())*1000
    dq = np.zeros(6); dq[mask]=s.x[12:]
    Tb = T6(s.x[6:12])
    print(f"{label:34s} corner rms {rms:6.2f} mm  max {np.sqrt((r**2).sum(1)).max()*1000:6.1f}  dq mrad {np.round(dq*1000,1)}  board xyz {np.round(Tb[:3,3],4)}")
    return s.x, mask
m0 = np.zeros(6,bool)
p,_ = fit(m0, "hand-eye + board only")
pv = per_view(p, m0)
print("per view (mm), batch, q:")
for v in views: print(f"  {v.pose_id} b{batch[v.pose_id]} {pv[v.pose_id]:6.1f}  q {np.round(v.q_rad,3)}")
for j in range(1,6):
    m = np.zeros(6,bool); m[j]=True; fit(m, f"+ offset j{j+1}")
m = np.array([0,1,1,1,1,1],bool); p2,_=fit(m, "+ offsets j2..j6")
m = np.array([0,1,1,0,0,0],bool); fit(m, "+ offsets j2,j3")
m = np.array([0,1,1,1,0,0],bool); fit(m, "+ offsets j2,j3,j4")
print("depth - PnP (mm):", [round(v.depth_minus_pnp_mm,1) if v.depth_minus_pnp_mm is not None else None for v in views])
