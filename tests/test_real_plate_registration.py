"""Plate registration on REAL D405 frames (tests/fixtures/real_plate_2026-11-11): the outline-first method of
2026-11-12. On all 12 real 11-11 frames the old whole-image fiducial search registered 3 (one wrongly); the outline
method registers 12 of 12 to ~1 px."""

from __future__ import annotations

import importlib.util
import json
from pathlib import Path

import numpy as np
import pytest
from PIL import Image

from crackvision import geometry
from crackvision import specimen as sp
from crackvision import specimen_eval as se
from crackvision.recording import _read_depth_png

REPO = Path(__file__).resolve().parents[1]
FIX = REPO / "tests" / "fixtures" / "real_plate_2026-11-11"
RUNS = ["scan_spec04", "stop_spec03_2"]


@pytest.fixture(scope="module")
def spec():
    return sp.load_specimen(sp.ensure_extracted(REPO / "specimens", "crack_01"))


def _load(name):
    run = FIX / name / "run_001"
    s = json.loads((run / "session.json").read_text())
    ci = s["color_intrinsics"]
    intr = geometry.Intrinsics.from_stream_dict({"width": ci["width"], "height": ci["height"], "intrinsics": ci})
    rgb = np.asarray(Image.open(run / "color" / "000000_color.png").convert("RGB"))
    return rgb, _read_depth_png(run / "depth" / "000000_depth.png"), s["depth_scale_m_per_unit"], intr


@pytest.mark.parametrize("name", RUNS)
def test_real_frames_register_from_the_outline_and_the_holes(spec, name):
    rgb, depth, scale, intr = _load(name)
    reg = se.register_plate(rgb, depth, scale, intr, spec)
    assert reg.method == "outline+fiducials" and not reg.warnings, (reg.method, reg.warnings)
    assert reg.reproj_px_rms < 1.5 and reg.plane_rms_mm < 0.6
    cam = -(reg.R.T @ reg.t)
    assert 0.15 < cam[2] < 0.27, cam                              # the camera 15-27 cm above the plate's top
    # the two 180-degree poses differ: the crack picked the right one (the asymmetric hole agrees: rms < 1 mm)
    assert reg.fiducials_rc.shape == (4, 2)


def test_the_old_whole_image_search_fails_on_the_hard_frame(spec):
    rgb, depth, scale, intr = _load("scan_spec04")
    with pytest.raises(se.RegistrationError):
        se.register_plate(rgb, depth, scale, intr, spec, method="pattern")


def test_real_scoring_drops_off_surface_points(spec):
    """tools/depth_benchmark.py --real: the plate top scores ~0.3-0.8 mm once points that cannot be the plate (the
    table past an edge, an occluder) are dropped; before, 4-18 mm."""
    ms = importlib.util.spec_from_file_location("depth_benchmark", REPO / "tools" / "depth_benchmark.py")
    db = importlib.util.module_from_spec(ms)
    ms.loader.exec_module(db)
    from crackvision import depth_groove as dg
    from crackvision.config import load_config
    rows = db.study_real([FIX / n / "run_001" for n in RUNS], spec, dg.GrooveParams.from_config(load_config(root=REPO)), 0.25, 60)
    for r in rows[:2]:
        assert "error" not in r, r
        assert r["surface_rmse_mm"] < 1.0 and r["off_surface_points_dropped"] >= 0


def test_the_real_crack_at_the_plate_edge_is_not_rejected_as_raised(spec):
    """2026-11-12: with the groove filter on (specimen mode), two real 11-11 views rejected the crack as 'raised':
    its ring reached past the plate's edge onto the table and the least-squares plane sank under the plate top. The
    groove is now measured against the ring's dominant surface."""
    from crackvision import crack_filter as cf
    from crackvision.config import load_config
    from crackvision.live_predictor import LivePredictor
    cfg = load_config(root=REPO)
    cfg.raw.setdefault("crack_filter", {})["groove_filter"] = True
    rgb, depth, scale, intr = _load("stop_spec03_2")
    params = cf.FilterParams.from_config(cfg)
    try:
        lp = LivePredictor(cfg)
    except FileNotFoundError as exc:        # the checkpoint is not in git (scripts/fetch_model.py)
        pytest.skip(f"needs the OpenCrack checkpoint: {exc}"[:120])
    prob = lp.predict_probs(rgb)
    res = cf.analyse(prob, params, gray=cf.to_gray(rgb), depth_u16=depth, depth_scale=scale,
                     intrinsics={k: intr.__dict__[k] for k in ("fx", "fy", "ppx", "ppy")} | {"width": 848, "height": 480})
    acc = [c for c in res.components if c["accepted"]]
    assert len(acc) == 1, [(c["mean_p"], c["reject_reasons"]) for c in res.components]
    assert acc[0]["length_mm"] > 80 and acc[0].get("groove_plane", {}).get("method") == "dominant"
    assert not any("raised" in c["reject_reasons"] for c in res.components)


def test_a_depth_cut_along_an_edge_is_refused_not_mislocated(spec):
    """2026-11-12 review: with depth missing over the top 15 % of the plate the outline shrank on one side and
    print specks near its predicted holes 'confirmed' a pose 2-11 mm off. It must refuse instead."""
    rgb, depth, scale, intr = _load("scan_spec04")
    ref = se.register_plate(rgb, depth, scale, intr, spec)
    pc = np.array([[0, 0, 0], [150, 0, 0], [150, 100, 0], [0, 100, 0]]) * 1e-3
    rr, cc = se.project_points(intr, pc @ ref.R.T + ref.t)
    for name, cut in (("top", (slice(0, int(rr.min() + 0.15 * (rr.max() - rr.min()))), slice(None))),
                      ("right", (slice(None), slice(int(cc.max() - 0.15 * (cc.max() - cc.min())), None)))):
        d2 = depth.copy()
        d2[cut] = 0
        try:
            reg = se.register_plate(rgb, d2, scale, intr, spec)
        except se.RegistrationError:
            continue
        err = np.linalg.norm((pc @ reg.R.T + reg.t) - (pc @ ref.R.T + ref.t), axis=1).max() * 1000
        assert err < 1.0, f"{name} cut: a pose {err:.1f} mm off was returned instead of refusing"


def test_a_shadow_over_half_the_image_still_registers(spec):
    """Hole evidence is relative darkness (black-hat / closing), so a shadow does not hide the holes."""
    import cv2
    rgb, depth, scale, intr = _load("stop_spec03_2")
    ref = se.register_plate(rgb, depth, scale, intr, spec)
    H, W = rgb.shape[:2]
    g = cv2.GaussianBlur(np.where(np.arange(W)[None, :].repeat(H, 0) > W / 2, 0.5, 1.0).astype(np.float32), (0, 0), 6)
    reg = se.register_plate(np.clip(rgb * g[..., None], 0, 255).astype(np.uint8), depth, scale, intr, spec)
    pc = np.array([[0, 0, 0], [150, 0, 0], [150, 100, 0], [0, 100, 0]]) * 1e-3
    assert np.linalg.norm((pc @ reg.R.T + reg.t) - (pc @ ref.R.T + ref.t), axis=1).max() * 1000 < 1.0


# ---- trace frames: the gripper in front of the plate (2026-11-12) -------------------------------------------------
# A real frame turned (exact view synthesis: a pure camera rotation, with the lens model) so that a crack point
# sits just above the real fingertip's image position (449, 322), with the real gripper (colour + depth, cut from
# stop_spec03_2) pasted on top. The true pose is the original registration turned by the same rotation.

def _rot_to(a, b):
    a = a / np.linalg.norm(a)
    b = b / np.linalg.norm(b)
    v, c = np.cross(a, b), float(a @ b)
    vx = np.array([[0, -v[2], v[1]], [v[2], 0, -v[0]], [-v[1], v[0], 0]])
    return np.eye(3) + vx + vx @ vx / (1 + c)


def _rotate_view(rgb, depth, scale, intr, R):
    import cv2
    H, W = depth.shape
    vv, uu = np.mgrid[0:H, 0:W].astype(np.float64)
    r0 = se.rays_of_pixels(intr, vv, uu) @ R
    ok = r0[..., 2] > 1e-6
    vs, us = se.project_points(intr, np.where(ok[..., None], r0, 1.0))
    mx = np.where(ok, us, -10).astype(np.float32)
    my = np.where(ok, vs, -10).astype(np.float32)
    rgb2 = cv2.remap(rgb, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=(18, 18, 20))
    z0 = cv2.remap(depth.astype(np.float32), mx, my, cv2.INTER_NEAREST, borderMode=cv2.BORDER_CONSTANT,
                   borderValue=0) * scale
    z1 = np.where(z0 > 0, z0 / np.where(ok, r0[..., 2], 1.0), 0)
    return rgb2, np.round(z1 / scale).astype(np.uint16)


def _gripper(spec):
    import cv2
    from scipy import ndimage
    rgb, depth, scale, _ = _load("stop_spec03_2")
    H, W = depth.shape
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    nearv = (depth > 0) & (depth * scale < 0.12)
    nearv[:330] = False
    nearv[:, :340] = False
    nearv[:, 580:] = False
    lab, _ = ndimage.label(ndimage.binary_closing(nearv, iterations=6))
    core = lab == lab[470, 449]
    m = core | ((depth == 0) & (gray < 60) & ndimage.binary_dilation(core, iterations=10))
    return rgb, depth, ndimage.binary_closing(m, iterations=3) & (np.arange(H)[:, None] >= 340)


def test_trace_frames_with_the_gripper_in_front_register_accurately(spec):
    """The gripper is masked out of the hole search (its black edge had been taken for a hole: 1.1 mm off,
    unwarned, on two other 11-11 frames; 0.72 mm here at f=0.3, now 0.45) and a hole the outline's pose puts under
    it may be left out (the pose from the other three). Over the 12 real frames x 5 crack points: 36 -> 45 of 60
    views register, every one within 0.81 mm of the true pose (was 1.17)."""
    grgb, gdepth, gmask = _gripper(spec)
    rgb, depth, scale, intr = _load("scan_spec04")
    ref = se.register_plate(rgb, depth, scale, intr, spec)
    xy, _, _ = spec.centerlines[0].dense(0.5)
    arc = np.r_[0, np.cumsum(np.hypot(*np.diff(xy, axis=0).T))]
    tip = se.rays_of_pixels(intr, np.array([322.0]), np.array([449.0]))[0]
    pc = np.array([[0, 0, 0], [150, 0, 0], [150, 100, 0], [0, 100, 0]]) * 1e-3
    hidden_used = 0
    for f in (0.3, 0.5, 0.7, 0.9):
        k = np.searchsorted(arc, f * arc[-1])
        P = ref.R @ np.array([xy[k, 0], xy[k, 1], 0.0]) * 1e-3 + ref.t
        Rv = _rot_to(P, tip)
        r2, d2 = _rotate_view(rgb, depth, scale, intr, Rv)
        r2[gmask] = grgb[gmask]
        d2[gmask] = gdepth[gmask]
        reg = se.register_plate(r2, d2, scale, intr, spec)
        err = np.linalg.norm(pc @ reg.R.T + reg.t - (pc @ (Rv @ ref.R).T + Rv @ ref.t), axis=1).max() * 1000
        assert err < 1.0, f"f={f}: {err:.2f} mm from the true pose"
        assert reg.warnings == ([se.THREE_HOLE_NOTE] if reg.hidden_fiducials else [])
        hidden_used += bool(reg.hidden_fiducials)
    assert hidden_used >= 1


def test_a_hole_like_speck_next_to_a_hole_is_refused_or_harmless(spec):
    """2026-11-12 review: a hole-sized dark speck 2-4 mm from a hole was averaged into (or taken for) the hole and
    gave unwarned poses 1-2 mm off. A rival blob as dark as the hole, a hole diameter away, now makes that hole
    ambiguous (not found)."""
    import cv2
    rgb, depth, scale, intr = _load("scan_spec04")
    ref = se.register_plate(rgb, depth, scale, intr, spec)
    pc = np.array([[0, 0, 0], [150, 0, 0], [150, 100, 0], [0, 100, 0]]) * 1e-3
    fid = np.column_stack([spec.fiducials_mm, np.zeros(len(spec.fiducials_mm))]) * 1e-3
    mm_per_px = 1000 * float((-(ref.R.T @ ref.t))[2]) / intr.fx
    rad = max(1, int(round(0.5 * spec.fiducial_diameter_mm / mm_per_px)))
    worst = 0.0
    for h in (0, 2, 3):
        for dx, dy in ((3.0, 0.0), (0.0, 3.0), (-3.0, 0.0), (0.0, -3.0)):
            r0, c0 = se.project_points(intr, (fid[h] + np.array([dx, dy, 0]) * 1e-3) @ ref.R.T + ref.t)
            hr, hc = se.project_points(intr, fid[h:h + 1] @ ref.R.T + ref.t)
            dark = rgb[int(round(float(hr[0]))), int(round(float(hc[0])))].tolist()
            im = rgb.copy()
            cv2.circle(im, (int(round(float(c0))), int(round(float(r0)))), rad, dark, -1)
            try:
                reg = se.register_plate(im, depth, scale, intr, spec)
            except se.RegistrationError:
                continue
            if reg.warnings:
                continue
            worst = max(worst, float(np.linalg.norm(pc @ reg.R.T + reg.t - (pc @ ref.R.T + ref.t), axis=1).max()) * 1000)
    assert worst < 1.0, f"a speck next to a hole gave an unwarned pose {worst:.2f} mm off"
