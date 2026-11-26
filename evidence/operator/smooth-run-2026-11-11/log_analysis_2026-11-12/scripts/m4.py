"""Depth/colour analysis of the saved D405 frames: table plane, plate segmentation, valid fraction, plate-top plane RMS,
groove depth, brightness, fingertip blob. Usage: env.sh python m4.py COLOR DEPTH [COLOR DEPTH ...]"""
import json, sys
from pathlib import Path
import numpy as np
import cv2
from PIL import Image

HERE = Path(__file__).resolve().parent
FX, FY, CX, CY = 436.2304382324219, 435.7750244140625, 418.736083984375, 248.59432983398438
SCALE = 1e-4
rng = np.random.default_rng(0)


def backproject(z):
    h, w = z.shape
    u, v = np.meshgrid(np.arange(w), np.arange(h))
    return np.stack([(u - CX) / FX * z, (v - CY) / FY * z, z], -1)


def fit_plane(P):
    c = P.mean(0)
    _, _, vt = np.linalg.svd(P - c, full_matrices=False)
    n = vt[-1]
    if n[2] > 0:
        n = -n       # normal toward the camera (camera looks along +z)
    return n, c


def ransac_plane(P, thr=0.003, it=400):
    best = None
    for _ in range(it):
        s = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        if n[2] > 0:
            n = -n
        d = (P - s[0]) @ n
        k = (np.abs(d) < thr).sum()
        if best is None or k > best[0]:
            best = (k, n, s[0])
    _, n, p = best
    inl = np.abs((P - p) @ n) < thr
    return fit_plane(P[inl])


def analyse(color_path, depth_path):
    rgb = np.array(Image.open(color_path).convert('RGB'))
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY).astype(float)
    z = np.array(Image.open(depth_path)).astype(float) * SCALE
    H, W = z.shape
    X = backproject(z)
    valid = z > 0
    out = dict(color=str(color_path), depth=str(depth_path), valid_all=float(valid.mean()),
               gray_mean=float(gray.mean()), sat_frac=float((rgb.max(-1) >= 250).mean()), dark_frac=float((gray < 15).mean()))
    # table plane: points 0.12..0.6 m
    m = valid & (z > 0.12) & (z < 0.6)
    idx = np.flatnonzero(m)
    P = X.reshape(-1, 3)[rng.choice(idx, min(20000, len(idx)), replace=False)]
    n, c = ransac_plane(P)
    h = np.full(z.shape, np.nan)
    h[valid] = (X[valid] - c) @ n          # height above the table, toward the camera (m)
    out['table_normal_cam'] = n.tolist()
    out['table_tilt_deg'] = float(np.degrees(np.arccos(abs(n[2]))))
    out['table_dist_m'] = float(abs(c @ n))
    band = np.nan_to_num(h, nan=-1)
    cand = ((band > 0.009) & (band < 0.022)).astype(np.uint8)
    cand = cv2.morphologyEx(cand, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    nlab, lab, stats, _ = cv2.connectedComponentsWithStats(cand)
    if nlab < 2:
        out['plate'] = None
        return out
    k = 1 + int(np.argmax(stats[1:, cv2.CC_STAT_AREA]))
    comp = (lab == k).astype(np.uint8)
    cnts, _ = cv2.findContours(comp, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    hull = cv2.convexHull(max(cnts, key=cv2.contourArea))
    region = np.zeros_like(comp)
    cv2.fillConvexPoly(region, hull, 1)
    touches = bool(region[0].any() or region[-1].any() or region[:, 0].any() or region[:, -1].any())
    # top face only: the band component with its holes (groove, pits, fiducials) filled; excludes the side wall
    ff = comp.copy()
    ff = cv2.morphologyEx(ff, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    filled = ff.copy()
    cnts2, _ = cv2.findContours(ff, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    cv2.drawContours(filled, [max(cnts2, key=cv2.contourArea)], -1, 1, thickness=-1)
    inner = cv2.erode(filled, np.ones((13, 13), np.uint8)).astype(bool)
    region = region.astype(bool)
    pg = np.median(gray[inner])
    dark = inner & (gray < 0.5 * pg)
    dark = cv2.morphologyEx(dark.astype(np.uint8), cv2.MORPH_OPEN, np.ones((2, 2), np.uint8)).astype(bool)
    near_dark = cv2.dilate(dark.astype(np.uint8), np.ones((9, 9), np.uint8)).astype(bool)
    top = inner & valid & ~near_dark & (np.abs(np.nan_to_num(h) - 0.015) < 0.006)
    Pt = X[top]
    # trimmed plane fit on the plate top
    keep = np.ones(len(Pt), bool)
    for _ in range(4):
        n2, c2 = fit_plane(Pt[keep])
        r = (Pt - c2) @ n2
        s = r[keep].std()
        keep = np.abs(r) < 3 * s
    r = (Pt - c2) @ n2
    # local roughness vs noise: residual after a 5x5 median (high-frequency part)
    zz = np.where(top, z, np.nan)
    resid_img = np.full(z.shape, np.nan)
    resid_img[top] = r
    hp = []
    ri = np.nan_to_num(resid_img).astype(np.float32)
    med = cv2.medianBlur((ri * 1e4).astype(np.float32), 5) / 1e4
    hp = (ri - med)[top & cv2.erode(top.astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)]
    dist = float(np.median(z[top]))
    # groove: dark pixels' depth below the plate-top plane
    gd = dark & valid
    below = -((X[gd] - c2) @ n2)       # + = below the plate top
    skel = None
    try:
        sk = cv2.ximgproc.thinning(dark.astype(np.uint8) * 255) > 0
        skel = sk & valid
    except Exception:
        # crude centreline: distance-transform ridge
        dt = cv2.distanceTransform(dark.astype(np.uint8), cv2.DIST_L2, 3)
        skel = (dt >= cv2.dilate(dt, np.ones((3, 3), np.uint8))) & dark & valid
    below_sk = -((X[skel] - c2) @ n2)
    dt = cv2.distanceTransform(dark.astype(np.uint8), cv2.DIST_L2, 3)
    wide = dark & valid & (dt >= 3)                 # groove pixels >= 3 px from the mouth edge (groove >= ~6 px wide)
    below_w = -((X[wide] - c2) @ n2)
    mm_per_px = dist / FX * 1e3
    out['plate'] = dict(area_px=int(region.sum()), touches_border=touches, bbox=cv2.boundingRect(hull),
                        centroid_px=[float(np.mean(np.nonzero(region)[1])), float(np.mean(np.nonzero(region)[0]))],
                        valid_frac_region=float(valid[region].mean()), valid_frac_inner=float(valid[inner].mean()),
                        valid_frac_top_nondark=float(valid[inner & ~near_dark].mean()),
                        dist_m=dist, mm_per_px=mm_per_px, height_above_table_mm=float(np.median(h[top]) * 1e3),
                        top_normal_cam=n2.tolist(), top_tilt_deg=float(np.degrees(np.arccos(abs(n2[2])))),
                        top_rms_mm=float(r[keep].std() * 1e3), top_rms_all_mm=float(r.std() * 1e3),
                        top_p95_abs_mm=float(np.percentile(np.abs(r), 95) * 1e3), n_top=int(len(r)),
                        top_highpass_rms_mm=float(hp.std() * 1e3) if len(hp) else None,
                        noise_model_mm=float(5.46 * dist ** 2),
                        stereo_theory_mm_0p08subpx=float(dist ** 2 * 0.08 / (FX * 0.018) * 1e3),
                        gray_plate=float(pg), gray_plate_p5_p95=[float(np.percentile(gray[inner], 5)), float(np.percentile(gray[inner], 95))],
                        plate_sat_frac=float((rgb[inner].max(-1) >= 250).mean()),
                        dark_px=int(dark.sum()), dark_valid_frac=float(valid[dark].mean()) if dark.any() else None,
                        groove_below_mm=dict(median=float(np.median(below) * 1e3), p75=float(np.percentile(below, 75) * 1e3),
                                             p90=float(np.percentile(below, 90) * 1e3), max=float(below.max() * 1e3)) if len(below) else None,
                        groove_skel_below_mm=dict(n=int(len(below_sk)), median=float(np.median(below_sk) * 1e3),
                                                  p90=float(np.percentile(below_sk, 90) * 1e3)) if len(below_sk) else None,
                        groove_wide_below_mm=dict(n=int(len(below_w)), median=float(np.median(below_w) * 1e3),
                                                  p90=float(np.percentile(below_w, 90) * 1e3), max=float(below_w.max() * 1e3)) if len(below_w) else None,
                        groove_width_px_p90=float(2 * np.percentile(dt[dark], 90)) if dark.any() else None)
    # fingertip / gripper: valid depth < 0.12 m or (invalid) in the lower half, largest blob touching the bottom edge
    near = (valid & (z < 0.12)).astype(np.uint8)
    nl, lb, st, ce = cv2.connectedComponentsWithStats(near)
    blobs = []
    for i in range(1, nl):
        if st[i, cv2.CC_STAT_AREA] > 300:
            blobs.append(dict(area=int(st[i, cv2.CC_STAT_AREA]), bbox=[int(v) for v in st[i, :4]], centroid=[float(v) for v in ce[i]],
                              z_min_m=float(z[lb == i].min()), z_med_m=float(np.median(z[lb == i]))))
    out['near_blobs'] = sorted(blobs, key=lambda b: -b['area'])[:3]
    # save a debug overlay
    dbg = rgb.copy()
    dbg[region & ~inner] = (0.5 * dbg[region & ~inner] + [0, 127, 0]).astype(np.uint8)
    dbg[dark] = [255, 0, 0]
    dbg[(valid & (z < 0.12))] = [255, 255, 0]
    tag = Path(depth_path).parent.name + '_' + Path(depth_path).stem
    Image.fromarray(dbg).save(HERE / f'dbg_{tag}.png')
    return out


if __name__ == '__main__':
    a = sys.argv[1:]
    res = []
    for c, d in zip(a[::2], a[1::2]):
        r = analyse(c, d)
        res.append(r)
        p = r['plate']
        print(f"\n{d}: valid {r['valid_all']:.3f} gray {r['gray_mean']:.0f} sat {r['sat_frac']:.3f} table tilt {r['table_tilt_deg']:.1f} deg dist {r['table_dist_m']:.3f} m")
        if p:
            print(f"  plate area {p['area_px']} px border {p['touches_border']} bbox {p['bbox']} dist {p['dist_m']:.4f} m ({p['mm_per_px']:.2f} mm/px) h {p['height_above_table_mm']:.1f} mm tilt {p['top_tilt_deg']:.1f}")
            print(f"  valid: region {p['valid_frac_region']:.4f} inner {p['valid_frac_inner']:.4f} top-nondark {p['valid_frac_top_nondark']:.4f}; dark {p['dark_px']} px valid {p['dark_valid_frac']}")
            print(f"  plate top RMS {p['top_rms_mm']:.3f} mm (all {p['top_rms_all_mm']:.3f}, p95 {p['top_p95_abs_mm']:.3f}, highpass {p['top_highpass_rms_mm']:.3f}) model 5.46z^2={p['noise_model_mm']:.3f} theory {p['stereo_theory_mm_0p08subpx']:.3f}")
            print(f"  groove below top mm: all {p['groove_below_mm']}  skel {p['groove_skel_below_mm']}  wide(>=3px in) {p['groove_wide_below_mm']} width_p90 {p['groove_width_px_p90']}")
            print(f"  plate gray {p['gray_plate']:.0f} p5/p95 {p['gray_plate_p5_p95']} sat {p['plate_sat_frac']:.4f}")
        print(f"  near blobs: {r['near_blobs']}")
    (HERE / 'm4_out.json').write_text(json.dumps(res, indent=1))
