"""The printable ChArUco board: the definition file, the PDF that is printed, and what the detector makes of it.

The page size, the square size and the 50 mm check square are measured from the PDF file itself (its MediaBox, its
embedded image, and poppler's rasterisation of it), not from the drawing code."""

from __future__ import annotations

import importlib.util
import json
import shutil
import sys
from pathlib import Path

import numpy as np
import pytest
import yaml
from scipy.spatial.transform import Rotation

from crackvision import handeye as he

REPO = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("make_charuco_board", REPO / "tools" / "make_charuco_board.py")
mcb = importlib.util.module_from_spec(spec)
sys.modules["make_charuco_board"] = mcb
spec.loader.exec_module(mcb)

BOARD_YAML = REPO / "config" / "calibration" / "charuco_board.yaml"
INTR = json.loads((REPO / "config" / "calibration" / "handeye_poses.json").read_text())["camera"]["color_intrinsics"]


@pytest.fixture(scope="module")
def doc():
    return yaml.safe_load(BOARD_YAML.read_text())


@pytest.fixture(scope="module")
def board():
    return he.load_board(BOARD_YAML)


@pytest.fixture(scope="module")
def page(board, doc):
    return he.render_page(board, doc["page"])


def test_definition_file_is_complete_and_matches_the_pdf(doc, board):
    assert doc["schema"] == he.BOARD_SCHEMA
    assert (doc["dictionary"], doc["squares_x"], doc["squares_y"]) == (board.dictionary, board.squares_x, board.squares_y)
    assert doc["square_length_m"] == pytest.approx(0.030) and doc["marker_length_m"] == pytest.approx(0.022)
    assert doc["legacy_pattern"] is False and doc["n_corners"] == board.n_corners == 25
    pdf = REPO / doc["pdf"]["path"]
    assert he.sha256_file(pdf) == doc["pdf"]["sha256"], "the PDF is not the one the yaml was written with"
    assert board.sha256 == he.sha256_file(BOARD_YAML)


def test_pdf_is_one_us_letter_page_with_a_lossless_image_at_20_px_per_mm(doc):
    facts = mcb.pdf_facts(REPO / doc["pdf"]["path"])
    assert facts["pages"] == 1
    assert facts["page_pt"] == [612.0, 792.0]                                   # 8.5 x 11 in
    assert facts["page_mm"] == pytest.approx([215.9, 279.4], abs=1e-6)
    assert facts["image_px"] == [4318, 5588] and facts["image_filter"] != "DCTDecode"
    assert facts["image_px"][0] / facts["page_mm"][0] == pytest.approx(20.0, abs=1e-9)
    assert 600 / (facts["image_px"][1] / facts["page_mm"][1]) == pytest.approx(30.0, abs=1e-9)   # a 600 px square


def test_layout_keeps_printable_margins_and_a_quiet_zone(doc):
    lay = doc["page"]
    bx, by = lay["board_origin_mm"]
    bw, bh = lay["board_size_mm"]
    cs = lay["check_square"]
    assert min(bx, by, lay["size_mm"][0] - bx - bw) >= 12.0, "the board needs a white margin a printer can print"
    assert cs["size_mm"] == 50.0
    assert cs["origin_mm"][1] >= by + bh + 10.0, "quiet zone between the board and the check square"
    assert lay["size_mm"][1] - cs["origin_mm"][1] - cs["size_mm"] >= 12.0, "the check square must not be clipped"
    assert lay["size_mm"][0] - lay["text_origin_mm"][0] >= 100.0


@pytest.mark.skipif(shutil.which("pdftocairo") is None, reason="poppler's pdftocairo is not installed")
def test_squares_and_check_square_measured_from_the_rasterised_pdf(doc, board, page):
    checks = mcb.verify(REPO / doc["pdf"]["path"], board, doc["page"], page)
    assert checks["rasterised"] and checks["raster_pixels_differing"] == 0
    m = checks["square_mm_measured"]
    assert m["x_mean"] == pytest.approx(30.0, abs=0.005) and m["y_mean"] == pytest.approx(30.0, abs=0.005)
    assert m["max"] - m["min"] < 0.01
    assert checks["check_square_mm_measured"] == pytest.approx([50.0, 50.0], abs=0.051)


def test_check_command_passes_on_the_committed_files(capsys):
    assert mcb.main(["--check"]) == 0
    assert "squares 30.0000 x 30.0000 mm" in capsys.readouterr().out or shutil.which("pdftocairo") is None


def test_every_corner_is_found_on_the_page_raster_at_its_nominal_place(board, doc, page):
    k = doc["page"]["px_per_mm"]
    det = he.detect_board(page[::2, ::2], board)
    assert det.n == board.n_corners and det.n_markers == doc["n_markers"]
    ox, oy = doc["page"]["board_origin_mm"]
    want = board.corners_m()[:, :2] * 1000 + np.array([ox, oy])
    got = (det.corners_px * 2 + 0.5) / k                       # pixel index -> mm (a pixel's centre is +0.5)
    assert np.abs(got - want).max() < 0.06


def test_camera_model_round_trip_matches_the_repos_deprojection():
    rng = np.random.default_rng(0)
    px = rng.uniform([0, 0], [848, 480], (500, 2))
    norm = he.normalize_pixels(INTR, px)
    back = he.project_points(INTR, np.column_stack([norm, np.ones(len(norm))]))
    assert np.abs(back - px).max() < 1e-9
    assert np.abs(norm[:, 0] * INTR["fx"] + INTR["ppx"] - px[:, 0]).max() > 1.0, "the D405's distortion is not negligible"


def test_rendered_view_at_the_real_camera_geometry_is_detected_and_posed(board, doc, page):
    """848x480, the D405's intrinsics and distortion, 29 cm away, 30 deg tilt, blur + noise (synthetic)."""
    T_cb = he.make_T(Rotation.from_euler("xyz", [0.5, -0.15, 0.6]).as_matrix(), [-0.07, -0.10, 0.29])
    grey, depth = he.render_board_view(page, doc["page"], board, INTR, T_cb)
    rgb = he.degrade_image(grey, np.random.default_rng(1))
    assert rgb.shape == (480, 848, 3) and depth.dtype == np.uint16
    det = he.detect_board(rgb, board)
    assert det.n >= 20
    truth = he.project_points(INTR, he.apply_T(T_cb, board.corners_m()))[det.ids]
    assert np.linalg.norm(det.corners_px - truth, axis=1).max() < 0.4          # sub-pixel corners
    pose = he.board_pose(det, board, INTR)
    d_m, d_rad = he.transform_difference(pose.T_cam_board, T_cb)
    assert d_m < 0.0006 and np.degrees(d_rad) < 0.15 and pose.rms_px < 0.25 and pose.ambiguity < 0.3
    z_true = he.apply_T(T_cb, board.corners_m()[12:13])[0, 2]
    u, v = np.rint(he.project_points(INTR, he.apply_T(T_cb, board.corners_m()[12:13]))[0]).astype(int)
    assert depth[v, u] * 1e-4 == pytest.approx(z_true, abs=0.001)             # the rendered depth is the page's plane


def test_a_print_that_is_not_100_percent_shows_up_as_a_distance_error(board, doc, page):
    """The reason for the check square: a page printed at 99 % reads 1 % too far when taken as nominal."""
    T_cb = he.make_T(Rotation.from_euler("xyz", [0.2, 0.1, 0.0]).as_matrix(), [-0.09, -0.09, 0.30])
    grey, _ = he.render_board_view(page, doc["page"], board.scaled(0.99), INTR, T_cb)
    det = he.detect_board(he.degrade_image(grey, np.random.default_rng(2), noise_sigma=1.0), board)
    wrong = he.board_pose(det, board, INTR).T_cam_board[2, 3]
    right = he.board_pose(det, board.scaled(0.99), INTR).T_cam_board[2, 3]
    assert right == pytest.approx(0.30, abs=0.0006)
    assert wrong / right == pytest.approx(1 / 0.99, abs=0.002)
