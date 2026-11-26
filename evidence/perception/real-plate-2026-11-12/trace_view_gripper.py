"""Run: ./env.sh python evidence/perception/real-plate-2026-11-12/trace_view_gripper.py  (RUNS=... for all 12 frames)"""
"""Realistic trace-frame harness: shift each real frame so a crack point sits just above the REAL gripper tip
(449, 322), paste the real gripper (from stop_spec03_2) on top, and register. Control = same shift, no gripper."""
import json, sys, numpy as np, cv2
from pathlib import Path
import os
REPO = Path(__file__).resolve().parents[3]
from PIL import Image
from scipy import ndimage
sys.path.insert(0, sys.argv.pop(1) if len(sys.argv) > 1 and sys.argv[1].startswith("/") else str(REPO / "src"))
from crackvision import geometry, specimen as sp, specimen_eval as se
from crackvision.recording import _read_depth_png
RUNS = Path(os.environ.get("RUNS", REPO / "tests/fixtures/real_plate_2026-11-11"))   # the 12 11-11 frames: RUNS=<dir of NAME/run_001>
spec = sp.load_specimen(sp.ensure_extracted(REPO / "specimens", "crack_01"))
def load(name):
    run = RUNS / f"{name}/run_001"; s = json.loads((run / "session.json").read_text()); ci = s["color_intrinsics"]
    intr = geometry.Intrinsics.from_stream_dict({"width": ci["width"], "height": ci["height"], "intrinsics": ci})
    return (np.asarray(Image.open(run / "color/000000_color.png").convert("RGB")), _read_depth_png(run / "depth/000000_depth.png"),
            s["depth_scale_m_per_unit"], intr)
# the gripper, from stop_spec03_2
grgb, gd, gsc, _ = load("stop_spec03_2")
H, W = gd.shape
gray = cv2.cvtColor(grgb, cv2.COLOR_RGB2GRAY)
nearv = (gd > 0) & (gd * gsc < 0.12)
nearv[:330] = False; nearv[:, :340] = False; nearv[:, 580:] = False
lab, _ = ndimage.label(ndimage.binary_closing(nearv, iterations=6)); core = lab == lab[470, 449]
g_mask = core | ((gd == 0) & (gray < 60) & ndimage.binary_dilation(core, iterations=10))
g_mask = ndimage.binary_closing(g_mask, iterations=3) & (np.arange(H)[:, None] >= 340)
print("gripper mask px", int(g_mask.sum()), "rows", np.nonzero(g_mask)[0].min(), "cols", np.nonzero(g_mask)[1].min(), np.nonzero(g_mask)[1].max())
TIP = (322, 449)
def shift(a, dy, dx, fill):
    out = np.full_like(a, fill); h, w = a.shape[:2]
    ys, yd = (slice(0, h - dy), slice(dy, h)) if dy >= 0 else (slice(-dy, h), slice(0, h + dy))
    xs, xd = (slice(0, w - dx), slice(dx, w)) if dx >= 0 else (slice(-dx, w), slice(0, w + dx))
    out[yd, xd] = a[ys, xs]; return out
def rot_to(a, b):
    a = a / np.linalg.norm(a); b = b / np.linalg.norm(b); v = np.cross(a, b); c = float(a @ b)
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx / (1 + c)
def rotate_view(rgb, d, sc, intr, R):
    """The image a camera rotated by R (new = R @ old coords) about its centre would see: exact for rgb and depth."""
    uu, vv = np.meshgrid(np.arange(W, dtype=np.float64), np.arange(H, dtype=np.float64))
    r1 = se.rays_of_pixels(intr, vv, uu)          # with the lens distortion
    r0 = r1 @ R            # = (R^T r1^T)^T
    vs, us = se.project_points(intr, np.where(r0[..., 2:3] > 1e-6, r0, 1.0))
    ok = r0[..., 2] > 0
    mx, my = np.where(ok, us, -10).astype(np.float32), np.where(ok, vs, -10).astype(np.float32)
    rgb2 = cv2.remap(rgb, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=(18, 18, 20))
    z0 = cv2.remap(d.astype(np.float32), mx, my, cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT, borderValue=0) * sc
    # point = z0 * r0 / r0_z  ->  new z = (R point)_z = z0 * r1_z / r0_z = z0 / r0_z
    z1 = np.where(z0 > 0, z0 / np.where(ok, r0[..., 2], 1), 0)
    return rgb2, np.round(z1 / sc).astype(np.uint16)
def corners(reg):
    pc = np.array([[0, 0, 0], [150, 0, 0], [150, 100, 0], [0, 100, 0]]) * 1e-3
    return pc @ reg.R.T + reg.t
def tryreg(rgb, d, sc, intr):
    try:
        r = se.register_plate(rgb, d, sc, intr, spec); return r, ("WARN" if r.warnings else "OK")
    except se.RegistrationError as e:
        return None, "REFUSE:" + str(e)[:60]
stats = {"control_ok": 0, "grip_ok": 0, "n": 0, "both": 0, "grip_only_fail": 0, "worst_mm": 0.0, "grip_warn": 0}
reasons = {}
names = sys.argv[1:] or sorted(p.name for p in RUNS.iterdir() if p.is_dir())
for name in names:
    rgb, d, sc, intr = load(name)
    reg0 = se.register_plate(rgb, d, sc, intr, spec)
    xy, _, _ = spec.centerlines[0].dense(0.5)
    arc = np.r_[0, np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]
    for f in (0.1, 0.3, 0.5, 0.7, 0.9):
        k = np.searchsorted(arc, f * arc[-1]); p = np.array([xy[k, 0], xy[k, 1], 0]) * 1e-3
        P = reg0.R @ p + reg0.t
        tip_ray = se.rays_of_pixels(intr, np.array([float(TIP[0])]), np.array([float(TIP[1])]))[0]
        Rv = rot_to(P, tip_ray)
        rs, ds = rotate_view(rgb, d, sc, intr, Rv)
        dy, dx = round(float(np.degrees(np.arccos(np.clip((P / np.linalg.norm(P)) @ (tip_ray / np.linalg.norm(tip_ray)), -1, 1)))), 1), round(float(P[2]), 3)
        rc, sc_ = tryreg(rs, ds, sc, intr)
        rg_, dg_ = rs.copy(), ds.copy(); rg_[g_mask] = grgb[g_mask]; dg_[g_mask] = gd[g_mask]
        rg, sg = tryreg(rg_, dg_, sc, intr)
        stats["n"] += 1; stats["control_ok"] += rc is not None; stats["grip_ok"] += rg is not None
        stats["grip_warn"] += sg == "WARN"
        if rc is not None and rg is None:
            stats["grip_only_fail"] += 1; reasons[sg] = reasons.get(sg, 0) + 1
        truth = None
        class _T: pass
        tr = _T(); tr.R = Rv @ reg0.R; tr.t = Rv @ reg0.t
        for nm, rr_ in (("control", rc), ("gripper", rg)):
            if rr_ is not None:
                e = float(np.linalg.norm(corners(rr_) - corners(tr), axis=1).max() * 1000)
                stats["worst_vs_truth_" + nm] = max(stats.get("worst_vs_truth_" + nm, 0), e)
                if e > 1: print("  TRUTH-DIFF", nm, name, f, round(e, 2), rr_.method, rr_.warnings)
        if rc is not None and rg is not None:
            stats["both"] += 1; e = float(np.linalg.norm(corners(rc) - corners(rg), axis=1).max() * 1000)
            stats["worst_mm"] = max(stats["worst_mm"], e)
            if e > 1: print("  DIFF", name, f, round(e, 2), rg.method, sg)
        print(f"{name:14s} f={f} rot={dy}deg z={dx} control={sc_[:40]:40s} gripper={sg[:300]}", flush=True)
print(stats); print(reasons)
