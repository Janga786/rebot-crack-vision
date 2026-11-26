"""tests/test_specimens.py — specimens/generate.py: watertight meshes, GT alignment, print plan; eval on a synthetic capture."""

from __future__ import annotations

import json
import struct
import sys
from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest
from PIL import Image

trimesh = pytest.importorskip("trimesh")    # requirements-core; ./env.sh pip install -r requirements/requirements-core.txt

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "specimens"))
import eval_specimen as ev        # noqa: E402
import generate as gen            # noqa: E402
import specimen_sim as sim        # noqa: E402

CFG = gen.SpecimenConfig()


@pytest.fixture(scope="module")
def crack(tmp_path_factory):
    sp = gen.build_crack("crack_t", 3, CFG)
    out = tmp_path_factory.mktemp("spec") / "crack_t"
    return sp, out, gen.write_specimen(sp, out)


@pytest.fixture(scope="module")
def control():
    return gen.build_control("control", 3, CFG)


@pytest.fixture(scope="module")
def calibration():
    return gen.build_calibration("calibration", 1, CFG)


def test_stl_on_disk_is_a_watertight_binary_under_50mb(crack):
    sp, out, _ = crack
    path = out / "crack_t.stl"
    with open(path, "rb") as fh:
        head = fh.read(84)
    n = struct.unpack("<I", head[80:84])[0]
    assert path.stat().st_size == 84 + 50 * n              # binary STL
    assert path.stat().st_size < 50e6
    mesh = trimesh.load(path)                              # what a slicer reads: vertices merged from float32
    assert mesh.is_watertight and mesh.is_winding_consistent
    assert mesh.volume == pytest.approx(150 * 100 * 15, rel=0.03)
    assert mesh.bounds[0] == pytest.approx([0, 0, -15])
    assert mesh.bounds[1][:2] == pytest.approx([150, 100])
    assert 0 < mesh.bounds[1][2] < 0.5


@pytest.mark.parametrize("name", ["control", "calibration"])
def test_other_meshes_are_watertight(name, request):
    sp = request.getfixturevalue(name)
    mesh = gen.heightmap_to_mesh(sp.z, sp.cfg)
    assert mesh.is_watertight and mesh.is_winding_consistent and mesh.volume > 0


def test_mask_and_depth_line_up_with_the_stl(crack):
    sp, out, doc = crack
    mask = np.asarray(Image.open(out / "mask.png")) > 0
    depth = np.load(out / "depth_gt.npy")
    assert mask.shape == depth.shape == (1000, 1500)
    assert (depth[~mask] == 0).all()
    assert np.array_equal(np.round(depth * 1000).astype(np.uint16), np.asarray(Image.open(out / "depth_gt.png")))

    # read the surface back from the STL and sample it at the pixel centres, row flip included
    mesh = trimesh.load(out / "crack_t.stl")
    v = mesh.vertices[np.abs(mesh.vertices[:, 2] + 15) > 1e-3]
    i, j = np.round(v[:, 0] / 0.2).astype(int), np.round(v[:, 1] / 0.2).astype(int)
    surface = np.full((j.max() + 1, i.max() + 1), np.nan)
    surface[j, i] = v[:, 2]
    assert np.isfinite(surface).all()
    rows, cols = np.nonzero(mask)
    x, y = (cols + 0.5) / 10, 100 - (rows + 0.5) / 10
    z = gen.sample_nodes(surface, x, y, 0.2)
    assert np.abs(np.maximum(-z, 0) - depth[rows, cols]).max() < 1e-3
    # and the flipped mask must not match: a sign error in y cannot pass this
    assert (mask & mask[::-1]).sum() < 0.5 * mask.sum()


def test_every_deep_node_is_inside_the_mask(crack):
    sp, _, doc = crack
    X, Y = gen.node_xy(sp.cfg)
    deep = sp.z < -1.0
    for f in sp.fiducials:
        deep &= np.hypot(X - f["x_mm"], Y - f["y_mm"]) > 3
    r, c = gen.xy_to_pixel(sp.cfg, X[deep], Y[deep])
    assert sp.mask[r, c].mean() > 0.995


def test_centerlines_carry_true_widths_and_depths(crack):
    sp, out, doc = crack
    mask = np.asarray(Image.open(out / "mask.png")) > 0
    for line in doc["centerlines"]:
        xy = np.array(line["points_mm"])
        assert len(xy) == len(line["width_mm"]) == len(line["depth_mm"])
        r, c = gen.xy_to_pixel(sp.cfg, xy[:, 0], xy[:, 1])
        assert mask[r, c].mean() > 0.99
    w = np.concatenate([d["width_mm"] for d in doc["centerlines"]])
    d = np.concatenate([d["depth_mm"] for d in doc["centerlines"]])
    assert w.min() >= 0.6 and 4.0 <= w.max() <= 6.0
    assert d.max() <= 12.0 and d.min() > CFG.color_change_depth_mm + 0.5
    main = doc["centerlines"][0]
    assert np.corrcoef(main["width_mm"], main["depth_mm"])[0, 1] > 0.8     # depth tracks width
    assert 1 <= len(doc["centerlines"]) - 1 <= 3
    assert doc["stats"]["min_floor_mm"] >= 2.0


def test_surface_relief_cannot_expose_the_dark_filament(crack, control):
    limit = -(CFG.color_change_depth_mm - CFG.surface_color_margin_mm)
    assert crack[2]["stats"]["lowest_surface_mm"] >= limit - 1e-6
    sp = control
    X, Y = gen.node_xy(sp.cfg)
    away = np.ones(sp.z.shape, bool)
    for f in sp.fiducials:
        away &= np.hypot(X - f["x_mm"], Y - f["y_mm"]) > 2
    assert sp.z[away].min() >= limit - 1e-6


def test_seed_determinism_and_shared_texture(crack, control):
    sp = crack[0]
    again = gen.build_crack("x", 3, CFG)
    assert np.array_equal(sp.z, again.z) and np.array_equal(sp.mask, again.mask)
    assert not np.array_equal(sp.z, gen.build_crack("x", 4, CFG).z)
    assert not control.mask.any() and not control.centerlines
    same = np.isclose(sp.z, control.z, atol=1e-9)
    assert same.mean() > 0.85                 # identical surface everywhere the crack and spalls did not touch


def test_single_color_is_the_same_part(crack):
    sp = gen.build_crack("x", 3, replace(CFG, single_color=True))
    assert np.array_equal(sp.z, crack[0].z)
    plan = gen.print_plan(sp.cfg)
    assert plan["mode"] == "single" and plan["color_change_z_bed_mm"] is None


def test_print_plan_starts_dark_and_keeps_the_light_cap():
    plan = gen.print_plan(CFG)
    assert plan["color_change_z_bed_mm"] == 14.0
    assert "dark" in plan["first_filament"] and "light" in plan["second_filament"]
    for row in plan["layers"]:
        n = row["last_dark_layer_1based"] - 1
        assert row["change_z_mm"] == pytest.approx(gen.FIRST_LAYER_MM + n * row["layer_height_mm"])
        assert 1.0 <= row["light_cap_mm"] < 1.0 + row["layer_height_mm"]
    assert gen.print_plan(replace(CFG, thickness_mm=20))["color_change_z_bed_mm"] == 19.0


def test_fiducials_have_no_rotational_symmetry():
    f = gen.fiducial_positions(CFG)
    xy = np.array([[p["x_mm"], p["y_mm"]] for p in f])
    turned = np.array([CFG.length_mm, CFG.width_mm]) - xy
    assert np.min(np.linalg.norm(xy[:, None] - turned[None], axis=2), axis=1).max() > 5.0


def test_config_is_validated():
    with pytest.raises(ValueError):
        replace(CFG, thickness_mm=12).validate()              # 12 mm crack leaves no floor
    with pytest.raises(ValueError):
        replace(CFG, pit_depth_mm=(0.3, 0.95)).validate()     # pits would print dark


def test_calibration_slots(calibration):
    sp = calibration
    assert len(sp.slots) == 20
    assert {s["label"] for s in sp.slots} >= {"0.6x2", "5x12"}
    for s in sp.slots:
        cx = 0.5 * (s["x0_mm"] + s["x1_mm"])
        assert -gen.sample_nodes(sp.z, [cx], [s["y_mm"]], CFG.grid_mm)[0] == pytest.approx(s["depth_mm"], abs=0.02)
        # the wall crosses mid-height exactly at the nominal width (with the floor set by the 0.2 mm grid)
        across = np.arange(-s["width_mm"] / 2 - 0.5, s["width_mm"] / 2 + 0.5, 0.01)     # clear of the label
        z = gen.sample_nodes(sp.z, np.full(len(across), cx), s["y_mm"] + across, CFG.grid_mm)
        inside = across[z < -0.5 * s["depth_mm"]]
        assert inside.max() - inside.min() == pytest.approx(s["width_mm"], abs=0.12)
    assert sp.cfg.thickness_mm + sp.z.min() >= 2.0


def test_default_jobs():
    p = gen.build_parser()
    names = [n for _, n, _ in gen.plan_jobs(p.parse_args([]))]
    assert names == ["crack_01", "crack_02", "crack_03", "control", "calibration"]
    assert [(k, n) for k, n, _ in gen.plan_jobs(p.parse_args(["--control"]))] == [("control", "control")]
    assert gen.plan_jobs(p.parse_args(["--name", "a", "--seed", "9"])) == [("crack", "a", 9)]
    assert [s for _, _, s in gen.plan_jobs(p.parse_args(["--batch", "2", "--seed", "5"]))] == [5, 6]
    with pytest.raises(ValueError):
        gen.plan_jobs(p.parse_args(["--name", "a", "--batch", "2"]))


# ---- eval on a synthetic capture ------------------------------------------------------------------------------

def capture(sp, tmp_project, case, R, t, **kw):
    pred = sim.plate_mask_in_image(sp, R, t) if sp.mask.any() else np.zeros((720, 1280), bool)
    rgb, depth = sim.render(sp, R, t, **kw)
    sim.write_snap(tmp_project.root, case, rgb, depth, pred)
    return ev.load_capture(tmp_project.root, case, True)


@pytest.mark.parametrize("yaw,tilt", [(0, 0), (180, 0), (12, 8), (-170, -10)])
def test_eval_recovers_pose_and_scores_on_a_perfect_capture(crack, tmp_project, yaw, tilt):
    """Yaw 180 is the trap: only the asymmetric fiducial tells it apart from yaw 0."""
    sp, out, doc = crack
    R, t = sim.look_at_plate(sp, 0.13, yaw, tilt)
    cap = capture(sp, tmp_project, "c", R, t)
    report, reg, gt = ev.evaluate(cap, doc, out, allow_icp=False)
    assert reg.method == "fiducials" and reg.rms_mm < 1.0
    assert np.linalg.norm(reg.R - R) < 0.02
    plate_err = (reg.R.T @ (t - reg.t)) * 1000
    assert np.linalg.norm(plate_err[:2]) < 1.0
    assert report["mask"]["iou"] > 0.85
    assert report["centerline"]["pred_to_gt_mm"]["median"] < 1.0
    overall = report["cavity_depth"]["overall"]
    assert overall["points_measured"] > 0.9 * overall["points_in_view"]
    assert overall["mae_mm"] < 0.8 and abs(overall["bias_mm"]) < 0.25
    assert report["invalid_depth"]["inside_crack"] == 0


def test_eval_control_has_no_truth_and_reports_false_positives(control, tmp_path, tmp_project):
    out = tmp_path / "control"
    doc = gen.write_specimen(control, out)
    R, t = sim.look_at_plate(control, 0.13)
    cap = capture(control, tmp_project, "c", R, t)
    cap.pred[300:320, 500:700] = True
    report, _, _ = ev.evaluate(cap, doc, out, allow_icp=False)
    assert report["mask"]["iou"] == 0.0 or report["mask"]["iou"] is None
    assert report["mask"]["false_positive_fraction"] > 0
    assert report["cavity_depth"]["overall"]["points_in_view"] == 0


def test_eval_counts_dropout_in_the_crack(crack, tmp_project):
    sp, out, doc = crack
    R, t = sim.look_at_plate(sp, 0.13)
    cap = capture(sp, tmp_project, "c", R, t)
    cap.depth[cap.pred] = 0
    report, _, _ = ev.evaluate(cap, doc, out, allow_icp=False)
    assert report["invalid_depth"]["inside_crack"] > 0.9
    assert report["invalid_depth"]["on_surface"] < 0.05
    assert report["cavity_depth"]["overall"]["points_measured"] < 0.2 * report["cavity_depth"]["overall"]["points_in_view"]


@pytest.mark.parametrize("yaw", [0, 180])
def test_icp_fallback_when_fiducials_are_not_visible(crack, tmp_project, yaw):
    sp, out, doc = crack
    R, t = sim.look_at_plate(sp, 0.15, yaw, 5)
    cap = capture(sp, tmp_project, "c", R, t, flat_color=True)
    report, reg, _ = ev.evaluate(cap, doc, out)
    assert reg.method == "icp" and reg.warnings
    assert np.linalg.norm((reg.R.T @ (t - reg.t))[:2]) * 1000 < 3.0     # right way round, a few mm at worst
    assert np.linalg.norm(reg.R - R) < 0.1


def test_icp_refuses_when_noise_hides_the_orientation(crack, tmp_project):
    """Depth noise swamps the crack: a wrong 180-degree answer must never come back as a score."""
    sp, out, doc = crack
    R, t = sim.look_at_plate(sp, 0.30, 180, 6)
    cap = capture(sp, tmp_project, "c", R, t, flat_color=True, depth_noise_m=0.0008)
    with pytest.raises(ev.Precondition, match="orientation"):
        ev.evaluate(cap, doc, out)


def test_eval_at_working_distance_with_noise(crack, tmp_project):
    sp, out, doc = crack
    R, t = sim.look_at_plate(sp, 0.30, 7, 6)
    cap = capture(sp, tmp_project, "c", R, t, depth_noise_m=0.0005)
    report, reg, _ = ev.evaluate(cap, doc, out, allow_icp=False)
    centre = np.array([0.075, 0.05, 0.0])
    assert np.linalg.norm((reg.R @ centre + reg.t) - (R @ centre + t)) * 1000 < 0.5
    assert report["mask"]["f1_within_2px"] > 0.9


def test_cli_end_to_end(crack, tmp_project):
    sp, out, _ = crack
    R, t = sim.look_at_plate(sp, 0.13)
    capture(sp, tmp_project, "cli", R, t)
    root = tmp_project.root
    code = ev.main(["--root", str(root), "--case", "cli", "--specimen", out.name, "--specimen-dir", str(out.parent)])
    assert code == 0
    report = json.loads((root / "data" / "specimen_eval" / f"cli__{out.name}.json").read_text())
    assert report["registration"]["method"] == "fiducials"
    assert ev.main(["--root", str(root), "--case", "absent", "--specimen", out.name, "--specimen-dir", str(out.parent)]) == 3
