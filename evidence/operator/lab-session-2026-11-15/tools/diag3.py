exec(open('/tmp/claude-1000/-home-boosterk1/6de7efff-a635-4062-9723-be62a8da4f21/scratchpad/he01diag/diag.py').read().split('m0 = np.zeros')[0])
p0 = np.r_[x6(X0), x6(Tb0)]
s = least_squares(resid, p0, args=(np.zeros(6,bool),))
X=T6(s.x[:6]); Tb=T6(s.x[6:12])
# per-view camera pose error: observed camera (from board) vs predicted (FK X)
rows=[]
for v in views:
    Tcam_pred = v.T_base_gripper@X
    Tcam_obs = Tb@he.inv_T(v.Hc)
    E = he.inv_T(v.T_base_gripper)@Tcam_obs@he.inv_T(X)   # the gripper->"camera-mount" error, in gripper frame
    rv = Rot.from_matrix(E[:3,:3]).as_rotvec(); t=E[:3,3]
    g = v.T_base_gripper[:3,:3].T@np.array([0,0,-1.0])   # gravity in gripper frame
    rows.append((v.pose_id, np.degrees(rv), t*1000, g))
print("pose  rot err deg (gripper frame)      trans err mm            gravity in gripper")
for p,rv,t,g in rows: print(f" {p}  {np.round(rv,2)}  {np.round(t,1)}  {np.round(g,2)}")
RV=np.array([r[1] for r in rows]); G=np.array([r[3] for r in rows]); TT=np.array([r[2] for r in rows])
A=np.c_[G, np.ones(len(G))]
for name,Y in (("rotation",RV),("translation",TT)):
    coef,res,_,_=np.linalg.lstsq(A,Y,rcond=None); pred=A@coef
    r2=1-((Y-pred)**2).sum()/((Y-Y.mean(0))**2).sum()
    print(f"{name} error explained by gravity direction in the gripper frame: R^2 = {r2:.2f}")
# vs joint angles linear
A2=np.c_[np.array([v.q_rad for v in views]), np.ones(len(views))]
for name,Y in (("rotation",RV),("translation",TT)):
    coef,_,_,_=np.linalg.lstsq(A2,Y,rcond=None); pred=A2@coef
    print(f"{name} error explained linearly by the 6 joint angles: R^2 = {1-((Y-pred)**2).sum()/((Y-Y.mean(0))**2).sum():.2f}")
