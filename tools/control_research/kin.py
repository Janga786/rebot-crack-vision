"""Vectorised FK + gravity regressor for the B601-DM, built from the runner's own URDF parser (gravity.py)."""
import sys, os, json, numpy as np
sys.path.insert(0, os.path.expanduser("~/rebot_setup"))
import gravity
GM = gravity.GravityModel()
SHORT = {v: k for k, v in gravity.ARM_JOINTS.items()}     # urdf joint name -> j1..
LINKS = ["link1","link2","link3","link4","link5","link6","gripper_link"]
G = np.array(gravity.G, float)
def _rot(ax, q):
    ax = np.asarray(ax, float); ax = ax/np.linalg.norm(ax)
    K = np.array([[0,-ax[2],ax[1]],[ax[2],0,-ax[0]],[-ax[1],ax[0],0]])
    s, c = np.sin(q)[:,None,None], np.cos(q)[:,None,None]
    R = np.eye(3)[None] + s*K[None] + (1-c)*(K@K)[None]
    T = np.tile(np.eye(4), (len(q),1,1)); T[:, :3, :3] = R
    return T
def fk(Q):
    """Q: dict j1..j6 -> arrays (N,). Returns T[link] (N,4,4), jinfo[jk] = (p (N,3), a (N,3))."""
    N = len(next(iter(Q.values())))
    T = {GM.base: np.tile(np.eye(4), (N,1,1))}; jinfo = {}
    for name, typ, p, c, org, ax in GM.order:
        Tj = T[p] @ np.asarray(org, float)[None]
        if typ in ("revolute", "continuous"):
            a = np.asarray(ax, float); a = a/np.linalg.norm(a)
            if name in SHORT:
                jinfo[SHORT[name]] = (Tj[:, :3, 3].copy(), Tj[:, :3, :3] @ a)
                Tj = Tj @ _rot(ax, np.asarray(Q.get(SHORT[name], np.zeros(N)), float))
        T[c] = Tj
    return T, jinfo
JS = ["j2","j3","j4","j5","j6"]
def regressor(Q):
    """Y[j] (N, 4*len(LINKS)): hold torque of joint j = Y[j] @ pi, pi = per link (m, m*cx, m*cy, m*cz)."""
    T, ji = fk(Q); N = len(next(iter(Q.values())))
    Y = {j: np.zeros((N, 4*len(LINKS))) for j in JS}
    for j in JS:
        p, a = ji[j]; sub = GM.sub[gravity.ARM_JOINTS[j]]
        for k, L in enumerate(LINKS):
            members = [L] + ([x for x in ("finger_left","finger_right") if False])
            if L not in sub: continue
            t = T[L][:, :3, 3]; R = T[L][:, :3, :3]
            # torque by gravity about axis: a . ((c - p) x m g); hold = minus that
            Y[j][:, 4*k] = -np.einsum("ni,ni->n", a, np.cross(t - p, G[None]))
            for ax_ in range(3):
                Y[j][:, 4*k+1+ax_] = -np.einsum("ni,ni->n", a, np.cross(R[:, :, ax_], G[None]))
    return Y
def pi_of(extra=()):
    """parameter vector of the URDF (+ extra point masses (link, xyz, kg)); fingers etc. folded into their parent chain link."""
    pi = np.zeros(4*len(LINKS))
    T0, _ = fk({j: np.zeros(1) for j in ["j1"]+JS})
    def add(link, c_local, m):
        # express in the nearest LINKS ancestor frame (zero pose is fine for fixed children; fingers are prismatic ~fixed)
        L = link
        if L not in LINKS:
            # find ancestor in LINKS
            par = {c: p for _, _, p, c, *_ in GM.order}
            while L not in LINKS: L = par[L]
        cw = T0[link][0] @ np.r_[c_local, 1.0]
        cl = np.linalg.inv(T0[L][0]) @ cw
        k = LINKS.index(L); pi[4*k] += m; pi[4*k+1:4*k+4] += m*cl[:3]
    root = __import__("xml.etree.ElementTree", fromlist=["x"]).parse(gravity.URDF).getroot()
    for l in root.findall("link"):
        i = l.find("inertial")
        if i is None or l.get("name") == GM.base: continue
        org = np.asarray(gravity._origin(i), float)
        add(l.get("name"), org[:3, 3], float(i.find("mass").get("value")))
    for link, xyz, m in extra: add(link, np.asarray(xyz, float), m)
    return pi
def model_extra(path=os.path.expanduser("~/Projects/rebot_crack_vision/config/robot/gravity_model.yaml")):
    txt = "\n".join(l for l in open(path) if not l.startswith("#"))
    d = json.loads(txt)
    return [(b["link"], b["xyz"], b["kg"]) for b in d["bodies"]]
def tip(Q, link="gripper_link", local=(0,0,0)):
    T, _ = fk(Q); return (T[link] @ np.r_[local, 1.0])[:, :3]
if __name__ == "__main__":
    # check against the runner's own model at random poses
    rng = np.random.default_rng(0); ex = model_extra()
    gm2 = gravity.GravityModel(extra=tuple((l, tuple(x), m) for l, x, m in ex))
    for _ in range(4):
        q = {f"j{i}": float(rng.uniform(-1.5, 1.5)) for i in range(1, 7)}
        Y = regressor({k: np.array([v]) for k, v in q.items()})
        a = gravity.GravityModel().hold_torques(q); b = gm2.hold_torques(q)
        print(" ".join(f"{j}: urdf {a[j]:+.4f}/{(Y[j]@pi_of())[0]:+.4f} model {b[j]:+.4f}/{(Y[j]@pi_of(ex))[0]:+.4f}" for j in JS))
