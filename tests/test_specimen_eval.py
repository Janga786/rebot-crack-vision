"""tests/test_specimen_eval.py — the specimen loader, the synthetic D405 renderer and the evaluation harness.

Everything runs on the tracked crack_01 package (specimens/crack_01_specimen.zip) with frames rendered at half the
D405's resolution so the module stays quick. No GPU, no model, no camera: the detections here are the true mask, an
empty mask, and hand-placed components. All numbers are synthetic.
"""

from __future__ import annotations

import math
import zipfile
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("trimesh")          # the heightmap is read back from the STL

from crackvision import geometry
from crackvision import specimen as sp
from crackvision import specimen_eval as se
from crackvision import synth_d405 as sd

REPO = Path(__file__).resolve().parents[1]
# the real D405 colour intrinsics at half resolution (pixel centres preserved)
HALF = dict(sd.D405_COLOR_848) | {"width": 424, "height": 240, "fx": sd.D405_COLOR_848["fx"] / 2,
                                   "fy": sd.D405_COLOR_848["fy"] / 2,
                                   "ppx": (sd.D405_COLOR_848["ppx"] + 0.5) / 2 - 0.5,
                                   "ppy": (sd.D405_COLOR_848["ppy"] + 0.5) / 2 - 0.5}


@pytest.fixture(scope="module")
def spec() -> sp.Specimen:
    return sp.load_specimen(sp.ensure_extracted(REPO / "specimens", "crack_01"))


def _intr(d: dict) -> geometry.Intrinsics:
    return geometry.Intrinsics.from_stream_dict({"width": d["width"], "height": d["height"], "intrinsics": d})


@pytest.fixture(scope="module")
def frame(spec):
    """Top-down at 15 cm, half resolution: 0.69 mm per pixel, the scale of a full frame at 30 cm."""
    R, t = sd.look_at(spec, 0.15)
    return sd.render(spec, R, t, intrinsics=HALF, seed=3)


def _gt_detection(r: sd.Rendered) -> se.Detection:
    from scipy import ndimage
    lab, n = ndimage.label(r.gt_mask, structure=np.ones((3, 3), int))
    return se.Detection(mask=r.gt_mask, components=[{"id": i, "accepted": True, "reject_reasons": [], "flags": []}
                                                    for i in range(1, n + 1)], component_labels=lab)


# ---- loader ------------------------------------------------------------------------------------------------

def test_loader_matches_the_package(spec):
    assert spec.doc["schema"] == sp.SCHEMA and spec.name == "crack_01"
    assert spec.mask.shape == (1000, 1500) and int(spec.mask.sum()) == spec.doc["stats"]["crack_px"] == 47318
    assert np.allclose(spec.fiducials_mm, [[8, 8], [142, 8], [134, 92], [8, 92]])
    main, branch = spec.centerline("main"), spec.centerline("branch_1")
    assert len(main.xy_mm) == 405 and len(branch.xy_mm) == 86 and branch.parent == "main"
    assert 150 < main.length_mm < 170 and 25 < branch.length_mm < 35
    assert 0.59 <= main.width_mm.min() and main.width_mm.max() <= 4.94


def test_heightmap_is_the_stl_and_agrees_with_depth_gt(spec):
    z = spec.heightmap
    assert z.shape == (501, 751)
    assert z.max() == pytest.approx(0.317, abs=0.01) and z.min() == pytest.approx(-11.66, abs=0.02)
    hf = sd.HeightField(spec)
    for x, y in spec.fiducials_mm:                        # the fiducial holes are 2 mm deep
        assert hf.height(np.array([x]), np.array([y]))[0] == pytest.approx(-2.0, abs=0.15)
    X, Y = spec.pixel_centres()                           # depth_gt = -z at the crack pixels
    rr, cc = np.nonzero(spec.mask)
    pick = np.random.default_rng(0).choice(len(rr), 3000, replace=False)
    zz = hf.height(X[rr[pick], cc[pick]], Y[rr[pick], cc[pick]])
    assert np.median(np.abs(-zz - spec.depth_gt_mm[rr[pick], cc[pick]])) < 0.02


def test_label_raster_and_pixel_rule(spec):
    lab = spec.labels
    for k in (sp.LABEL_SURFACE, sp.LABEL_CRACK, sp.LABEL_PIT, sp.LABEL_SPALL, sp.LABEL_FIDUCIAL):
        assert (lab == k).any()
    assert int((lab == sp.LABEL_CRACK).sum()) == int(spec.mask.sum())
    r, c, inside = spec.xy_to_pixel(np.array([0.05, 149.95, -1.0]), np.array([99.95, 0.05, 50.0]))
    assert list(r[:2]) == [0, 999] and list(c[:2]) == [0, 1499] and list(inside) == [True, True, False]
    X, Y = spec.pixel_centres()                           # pixel rule: x = (c + 0.5) / 10, y = 100 - (r + 0.5) / 10
    assert X[0, 0] == pytest.approx(0.05) and Y[0, 0] == pytest.approx(99.95) and Y[999, 0] == pytest.approx(0.05)


def test_loader_refuses_a_wrong_schema_and_a_zip_that_escapes(tmp_path):
    (tmp_path / "bad").mkdir()
    (tmp_path / "bad" / "crack.json").write_text('{"schema": "something/9"}')
    with pytest.raises(sp.SpecimenError, match="schema"):
        sp.load_specimen(tmp_path / "bad")
    with zipfile.ZipFile(tmp_path / "evil_specimen.zip", "w") as zf:
        zf.writestr("../outside.txt", "x")
    with pytest.raises(sp.SpecimenError, match="unexpected member"):
        sp.ensure_extracted(tmp_path, "evil")
    assert not (tmp_path.parent / "outside.txt").exists()


# ---- renderer ----------------------------------------------------------------------------------------------

def test_look_at_geometry(spec):
    R, t = sd.look_at(spec, 0.2, tilt_deg=30, tilt_azimuth_deg=270, roll_deg=90)
    centre = -R.T @ t
    target = np.array([0.075, 0.05, 0.0])
    assert np.linalg.norm(centre - target) == pytest.approx(0.2)
    assert np.allclose(R @ target + t, [0, 0, 0.2], atol=1e-9)          # the target is on the optical axis
    assert np.allclose(R @ R.T, np.eye(3), atol=1e-9) and np.linalg.det(R) == pytest.approx(1.0)
    assert math.degrees(math.acos(-(R[2] @ np.array([0, 0, 1.0])))) == pytest.approx(30.0)
    R0, _ = sd.look_at(spec, 0.2)
    assert np.allclose(R0[0], [1, 0, 0]) and np.allclose(R0[1], [0, -1, 0])   # image x = plate x, image y down = -y


def test_render_truth_is_consistent(spec, frame):
    r = frame
    h, w = r.rgb.shape[:2]
    assert (h, w) == (240, 424) and r.depth_u16.dtype == np.uint16
    # exact depth at the image centre: the camera is 150 mm above the plate centre (texture is under 0.4 mm)
    assert r.depth_true_m[h // 2, w // 2] * 1000 == pytest.approx(150.0, abs=0.6)
    for k in (sd.LABEL_TABLE, sd.LABEL_SURFACE, sd.LABEL_CRACK, sd.LABEL_FIDUCIAL):
        assert (r.labels == k).any()
    # the crack mouth's area in the image against the truth: mask mm^2 / (mm per px)^2
    mm_per_px = 150.0 / HALF["fx"]
    assert r.gt_mask.sum() == pytest.approx(spec.mask.sum() / 100.0 / mm_per_px ** 2, rel=0.1)
    gray = r.rgb.astype(float).mean(axis=2)
    assert gray[r.labels == sd.LABEL_CRACK].mean() < 0.5 * gray[r.labels == sd.LABEL_SURFACE].mean()
    again = sd.render(spec, r.R, r.t, intrinsics=HALF, seed=3)
    assert np.array_equal(again.rgb, r.rgb) and np.array_equal(again.depth_u16, r.depth_u16)


def test_depth_model_noise_holes_and_occlusion(spec, frame):
    r = frame
    d = r.depth_u16.astype(float) * r.depth_scale
    valid = r.depth_u16 > 0
    assert valid.mean() > 0.9
    surf = valid & (r.labels == sd.LABEL_SURFACE)
    err_mm = (d[surf] - r.depth_true_m[surf]) * 1000
    # measured noise model: sigma_z = 5.46 mm/m^2 * z^2 = 0.12 mm at 0.15 m, plus quantisation and the window
    assert 0.05 < np.sqrt(np.mean(err_mm ** 2)) < 0.5
    # the right imager is at +x: the table just left of the plate (-x side) is hidden from it
    cols = np.nonzero((r.labels == sd.LABEL_SURFACE).any(axis=0))[0]
    rows = np.nonzero((r.labels == sd.LABEL_SURFACE).any(axis=1))[0]
    left = valid[rows[5]:rows[-5], cols[0] - 4:cols[0] - 1]
    right = valid[rows[5]:rows[-5], cols[-1] + 3:cols[-1] + 6]
    assert left.mean() < 0.5 < right.mean()
    # inside the crack the camera returns less depth than on the surface
    crack = r.labels == sd.LABEL_CRACK
    assert valid[crack].mean() < valid[r.labels == sd.LABEL_SURFACE].mean()


def test_hard_negatives_are_in_the_scene_and_in_the_labels(spec):
    negs = [{"kind": "cable", "points": [[-40.0, 60.0], [38.0, 72.0], [112.0, 76.0], [195.0, 84.0]], "radius_mm": 2.2},
            {"kind": "paper_text", "rect": [-25.0, -85.0, 175.0, -6.0],
             "lines": [{"text": "Photo: A. Example, CC BY-SA 4.0, via Wikimedia Commons", "x_mm": 12.0, "y_mm": 66.0,
                        "cap_height_mm": 2.2, "ink_gray": 15}]},
            {"kind": "bright_line", "p0": [-30.0, 86.0], "p1": [185.0, 72.0], "width_mm": 1.2, "gain": 150.0},
            {"kind": "tape", "p0": [28.0, 90.0], "p1": [112.0, 88.0], "width_mm": 8.0, "seam_mm": 0.8},
            {"kind": "shadow_edge", "point": [60.0, 30.0], "normal": [0.0, -1.0], "strength": 0.3, "soft_mm": 0.6}]
    R, t = sd.look_at(spec, 0.15)
    r = sd.render(spec, R, t, intrinsics=HALF, scene=sd.SceneConfig(negatives=negs), seed=1, supersample=1)
    for k in (sd.LABEL_CABLE, sd.LABEL_TEXT, sd.LABEL_BRIGHT_LINE, sd.LABEL_TAPE_SEAM, sd.LABEL_SHADOW_EDGE):
        assert (r.labels == k).any(), sd.LABEL_NAMES[k]
    cab = r.labels == sd.LABEL_CABLE                       # the cable is raised: nearer than the plate under it
    on_plate_cable = cab & (np.abs(r.plate_xy_mm[..., 0] - 75) < 40)
    assert (0.150 - r.depth_true_m[on_plate_cable]).mean() * 1000 > 2.0
    gray = r.rgb.astype(float).mean(axis=2)
    # the text label is the whole printed line (ink and the paper between the letters): its dark end is the ink
    assert np.percentile(gray[r.labels == sd.LABEL_TEXT], 5) < gray[r.labels == sd.LABEL_PAPER].mean() - 40
    assert (r.labels == sd.LABEL_PLATE_SHADOW).any()        # the plate shadows the table beside it
    assert gray[r.labels == sd.LABEL_BRIGHT_LINE].mean() > gray[r.labels == sd.LABEL_SURFACE].mean() + 20


# ---- harness -----------------------------------------------------------------------------------------------

def test_projection_is_the_inverse_of_deprojection():
    intr = _intr(sd.D405_COLOR_848)
    rr, cc = np.meshgrid(np.linspace(0, 479, 9), np.linspace(0, 847, 11), indexing="ij")
    pts = geometry.deproject_pixels(intr, rr, cc, 0.23)
    r2, c2 = se.project_points(intr, pts)
    assert np.abs(r2 - rr).max() < 1e-4 and np.abs(c2 - cc).max() < 1e-4


def test_registration_recovers_the_pose_also_rotated(spec, frame):
    for roll in (0, 180, 90):
        if roll == 0:
            r = frame
        else:
            R, t = sd.look_at(spec, 0.15 if roll == 180 else 0.2, tilt_deg=15, roll_deg=roll)
            r = sd.render(spec, R, t, intrinsics=HALF, seed=roll, supersample=1)
        reg = se.register_plate(r.rgb, r.depth_u16, r.depth_scale, _intr(HALF), spec)
        dR = reg.R @ r.R.T
        rot = math.degrees(math.acos(max(-1.0, min(1.0, (np.trace(dR) - 1) / 2))))
        centre = np.array([0.075, 0.05, 0.0])
        assert rot < 0.5, f"roll {roll}: rotation error {rot:.2f} deg"                 # 180 deg would mean a flipped plate
        assert np.linalg.norm((reg.R - r.R) @ centre + reg.t - r.t) * 1000 < 1.0
        assert reg.reproj_px_rms < 1.0 and reg.method in ("pnp+plane", "outline+fiducials")


def test_registration_fails_loudly_when_a_fiducial_is_hidden(spec):
    cable_over_fiducial_2 = [{"kind": "cable", "points": [[100.0, 92.0], [170.0, 92.0]], "radius_mm": 3.0}]
    R, t = sd.look_at(spec, 0.15)
    r = sd.render(spec, R, t, intrinsics=HALF, scene=sd.SceneConfig(negatives=cable_over_fiducial_2), seed=2, supersample=1)
    with pytest.raises(se.RegistrationError):
        se.register_plate(r.rgb, r.depth_u16, r.depth_scale, _intr(HALF), spec)
    with pytest.raises(se.RegistrationError, match="no depth"):
        se.register_plate(r.rgb, None, None, _intr(HALF), spec)
    # a real frame that cannot be registered is not scored; a synthetic one is scored through its true pose
    det = _gt_detection(r)
    rep, _ = se.evaluate_frame(spec, r.rgb, r.depth_u16, r.depth_scale, _intr(HALF), det)
    assert rep["scored"] is False and rep["pass"] is False and "registration failed" in rep["fail_reasons"][0]
    rep, _ = se.evaluate_frame(spec, r.rgb, r.depth_u16, r.depth_scale, _intr(HALF), det, gt_pose=(r.R, r.t))
    assert rep["scored"] is True and rep["pose_used"] == "gt"


def test_a_perfect_detection_scores_perfect(spec, frame):
    r = frame
    rep, _ = se.evaluate_frame(spec, r.rgb, r.depth_u16, r.depth_scale, _intr(HALF), _gt_detection(r),
                               gt_pose=(r.R, r.t), force_gt_pose=True)
    m = rep["mask"]
    assert m["iou"] == 1.0 and m["f1"] == 1.0 and m["precision"] == 1.0 and m["recall"] == 1.0 and m["f1_tol"] == 1.0
    assert rep["false_positives"]["survivors"] == 0
    for line in ("main", "branch_1"):
        assert rep["centerline"]["lines"][line]["length_recall"] > 0.95
    # the skeleton of the exact mask, at 0.69 mm per pixel, against the generator's centerline
    assert rep["centerline"]["lines"]["main"]["det_to_gt_mm"]["mean"] < 0.5
    # through the registered pose the strict IoU drops (sub-pixel shifts of a thin mask); everything else holds
    rep2, aux = se.evaluate_frame(spec, r.rgb, r.depth_u16, r.depth_scale, _intr(HALF), _gt_detection(r), gt_pose=(r.R, r.t))
    assert rep2["pose_used"] == "registered" and rep2["pass"] is True, rep2["fail_reasons"]
    assert rep2["mask"]["f1_tol"] >= 0.99 and rep2["registration"]["vs_gt"]["plate_centre_mm"] < 1.0
    assert set(aux) >= {"det_plate", "in_view", "map_r", "map_c"}


def test_an_empty_detection_scores_zero(spec, frame):
    r = frame
    det = se.Detection(mask=np.zeros(r.gt_mask.shape, bool), components=[], component_labels=np.zeros(r.gt_mask.shape, int))
    rep, _ = se.evaluate_frame(spec, r.rgb, r.depth_u16, r.depth_scale, _intr(HALF), det, gt_pose=(r.R, r.t))
    m = rep["mask"]
    assert m["recall"] == 0.0 and m["f1"] == 0.0 and m["iou"] == 0.0 and m["f1_tol"] == 0.0
    assert rep["centerline"]["lines"]["main"]["length_recall"] == 0.0
    assert rep["pass"] is False and any("main_length_recall" in f for f in rep["fail_reasons"])


def test_false_positives_are_named_and_counted(spec, frame):
    r = frame
    intr = _intr(HALF)
    det = _gt_detection(r)
    lab = det.component_labels.copy()
    comps = list(det.components)

    def blob(plate_xy, cid, accepted, reasons=()):
        rr, cc = se.project_points(intr, (np.array([*plate_xy, 0.0]) * 1e-3) @ r.R.T + r.t)
        ri, ci = int(round(float(rr))), int(round(float(cc)))
        lab[ri - 1:ri + 2, ci - 4:ci + 5] = cid
        comps.append({"id": cid, "accepted": accepted, "reject_reasons": list(reasons), "flags": []})

    from scipy import ndimage
    far = ndimage.distance_transform_edt(~spec.mask) / spec.px_per_mm          # mm to the crack, plate raster
    def clear(p):                                                               # a wide pit well away from the crack
        rr, cc, _ = spec.xy_to_pixel(p["x_mm"], p["y_mm"])
        return far[rr, cc] > 8.0 and 10 < p["x_mm"] < 140 and 10 < p["y_mm"] < 90
    pit = max((p for p in spec.doc["pits"] if clear(p)), key=lambda p: p["diameter_mm"])
    blob((pit["x_mm"], pit["y_mm"]), 101, True)                       # survives on a pit
    blob((30.0, 20.0), 102, False, ("low_confidence",))               # plain surface, killed by the confidence gate
    blob((-25.0, 50.0), 103, False, ("depth_step",))                  # off the plate (the table)
    mask = det.mask | np.isin(lab, [101])
    rep, _ = se.evaluate_frame(spec, r.rgb, r.depth_u16, r.depth_scale, intr,
                               se.Detection(mask=mask, components=comps, component_labels=lab), gt_pose=(r.R, r.t),
                               image_labels=r.labels, image_label_names=sd.LABEL_NAMES,
                               negative_labels=sd.NEGATIVE_LABELS, force_gt_pose=True)
    what = {c["id"]: c["what"] for c in rep["components"]}
    assert what[101] == "pit" and what[102] == "plain_surface" and what[103].startswith("off_plate")
    fp = rep["false_positives"]
    assert fp["survivors"] == 1 and fp["survivor_list"] == [{"id": 101, "what": "pit"}]
    assert fp["by_what"]["plain_surface"]["killed_by"] == {"low_confidence": 1}
    assert rep["pass"] is False and any("false_positive_survivors" in f for f in rep["fail_reasons"])


def test_criteria_come_from_the_config_file(tmp_path):
    assert se.Criteria.from_file(None) == se.Criteria()
    f = tmp_path / "specimen_eval.yaml"
    f.write_text("criteria:\n  main_length_recall: 0.8\n  tolerance_mm: 0.5\n  not_a_field: 1\n")
    c = se.Criteria.from_file(f)
    assert c.main_length_recall == 0.8 and c.tolerance_mm == 0.5 and c.main_centerline_mean_mm == 1.0
    shipped = se.Criteria.from_file(REPO / "config" / "specimen_eval.yaml")
    assert shipped == se.Criteria()          # the shipped file states the defaults explicitly
