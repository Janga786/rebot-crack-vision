"""crackvision.handeye — eye-in-hand calibration of the wrist D405 from ChArUco views (GEOM-04 solver, GEOM-05 kit).

What: the camera-to-gripper transform (`T_gripper_link_camera_color_optical_frame`, ADR-012 notation) from a
session of still views of one fixed ChArUco board, each with the measured joint angles of the arm:

  board      the board definition (config/calibration/charuco_board.yaml) and the exact page raster it prints from
  detect     ChArUco corners (OpenCV CharucoDetector, sub-pixel) and the board pose per view (planar PnP, both
             IPPE solutions refined, the D405's distortion model handled exactly as crackvision.geometry does)
  solve      AX = XB (A = gripper motion from FK, B = board motion in the camera) with Tsai, Park, Horaud, Andreff
             and Daniilidis, written in numpy after OpenCV's calibration_handeye.cpp (this env's OpenCV 5.0.0 has
             no cv2.calibrateHandEye; where a cv2 has it, it is called and cross-checked), per-view outlier
             rejection, method choice by the board-in-base consistency, optional joint reprojection refinement
  write      config/robot/end_effector.handeye_<UTCdate>.yaml: a copy of end_effector.yaml with only the
             `wrist_camera` block replaced (value_status: measured, uncertainty, provenance). end_effector.yaml
             itself is never touched.
  validate   held-out poses: every board corner lifted to base_link through FK + the new transform; its spread
             across the poses, next to the same number under the CAD prior (PLAN.md §4 layer 3)

Why: the camera mount is a CAD prior (sigma 1 cm / 5 deg). Every crack point lifted to base_link carries that error,
which is why the trace hovers 14 cm above the surface. docs/calibration/PLAN.md and ADR-013 are the method; the
operator steps are in docs/calibration/HANDEYE_KIT.md.

  ./env.sh python -m crackvision.handeye detect --image color.png
  ./env.sh python -m crackvision.handeye solve --session he01 [--check-square-mm 50.0]
  ./env.sh python -m crackvision.handeye validate --session he01 [--threshold-mm 3.0]

Conventions: `T_a_b` maps a point from frame b into frame a; metres, radians. The board frame is OpenCV's: origin
at the board's top-left corner as printed, +x right, +y down the page, +z into the paper. Nothing here talks to
hardware.
"""

from __future__ import annotations

import argparse
import datetime as dt
import hashlib
import json
import logging
import math
import sys
from dataclasses import dataclass, field
from functools import lru_cache
from pathlib import Path
from typing import Any, Iterable, Sequence

import numpy as np
import yaml
from scipy.spatial.transform import Rotation

from crackvision import geometry, kinematics
from crackvision.config import Config, ConfigError, add_common_args, find_root, load_config
from crackvision.logging_setup import EXIT_OK, EXIT_PRECONDITION, EXIT_RUNTIME, EXIT_USAGE, setup_logging

ROOT = find_root()
BOARD_SCHEMA = "crackvision.charuco_board/1"
VIEW_SCHEMA = "crackvision.handeye_view/1"
SESSION_SCHEMA = "crackvision.handeye_session/1"
REPORT_SCHEMA = "crackvision.handeye_report/1"
VALIDATION_SCHEMA = "crackvision.handeye_validation/1"
DEFAULT_BOARD = ROOT / "config" / "calibration" / "charuco_board.yaml"
DEFAULT_POSES = ROOT / "config" / "calibration" / "handeye_poses.json"
METHODS = ("tsai", "park", "horaud", "andreff", "daniilidis")
CHECK_SQUARE_MM = 50.0
# docs/calibration/PLAN.md §4 (all three layers are reported; the solver's gates default to them)
PLAN_REPROJ_RMS_PX = 0.5
PLAN_METHOD_ROT_DEG, PLAN_METHOD_TRANS_MM = 0.3, 1.5
PLAN_HELDOUT_POS_MM, PLAN_HELDOUT_ROT_DEG = 2.0, 0.5
# ADR-014 §5: a measured mount further than this from the CAD prior is flagged, never averaged away
CAD_FLAG_MM, CAD_FLAG_DEG = 10.0, 5.0


class HandEyeError(Exception):
    """A session, board or view the solver cannot use (the message says what to do)."""


def _utc_iso() -> str:
    return dt.datetime.now(dt.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def sha256_file(path: Path | str) -> str:
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


# ---- SE(3) helpers -------------------------------------------------------------------------------------------------

def make_T(R: np.ndarray, t: Sequence[float]) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = np.asarray(R, dtype=float)
    T[:3, 3] = np.asarray(t, dtype=float).reshape(3)
    return T


def inv_T(T: np.ndarray) -> np.ndarray:
    R, t = T[:3, :3], T[:3, 3]
    out = np.eye(4)
    out[:3, :3] = R.T
    out[:3, 3] = -R.T @ t
    return out


def rot_angle_rad(R: np.ndarray) -> float:
    """Angle of a rotation matrix. Near zero the trace formula loses half the digits (acos(1 - e) ~ sqrt(2e), so a
    matrix rounded to 9 decimals reads as 14 urad); there ||R - I||_F = 2 sqrt(2) sin(angle / 2) is used instead."""
    c = (float(np.trace(R)) - 1.0) / 2.0
    if c > 0.9:
        return float(2.0 * math.asin(min(1.0, float(np.linalg.norm(np.asarray(R) - np.eye(3))) / (2.0 * math.sqrt(2.0)))))
    return float(math.acos(max(-1.0, c)))


def transform_difference(Ta: np.ndarray, Tb: np.ndarray) -> tuple[float, float]:
    """(translation m, rotation rad) between two poses of the same frame."""
    return float(np.linalg.norm(Ta[:3, 3] - Tb[:3, 3])), rot_angle_rad(Ta[:3, :3].T @ Tb[:3, :3])


def fit_rigid(src: np.ndarray, dst: np.ndarray) -> np.ndarray:
    """Least-squares rigid transform T with dst ~= T * src (Kabsch); both (N, 3)."""
    cs, cd = src.mean(axis=0), dst.mean(axis=0)
    U, _, Vt = np.linalg.svd((src - cs).T @ (dst - cd))
    D = np.diag([1.0, 1.0, np.sign(np.linalg.det(Vt.T @ U.T))])
    R = Vt.T @ D @ U.T
    return make_T(R, cd - R @ cs)


def apply_T(T: np.ndarray, pts: np.ndarray) -> np.ndarray:
    return pts @ T[:3, :3].T + T[:3, 3]


# ---- the board -----------------------------------------------------------------------------------------------------

@dataclass(frozen=True)
class Board:
    """A ChArUco board as printed. `print_scale` = measured check square / 50 mm (1.0 = printed exactly)."""

    dictionary: str
    squares_x: int
    squares_y: int
    square_length_m: float
    marker_length_m: float
    legacy_pattern: bool = False
    print_scale: float = 1.0
    sha256: str = ""
    path: str = ""

    @property
    def square_m(self) -> float:
        return self.square_length_m * self.print_scale

    @property
    def marker_m(self) -> float:
        return self.marker_length_m * self.print_scale

    @property
    def size_m(self) -> tuple[float, float]:
        return self.squares_x * self.square_m, self.squares_y * self.square_m

    @property
    def n_corners(self) -> int:
        return (self.squares_x - 1) * (self.squares_y - 1)

    def scaled(self, print_scale: float) -> "Board":
        return Board(self.dictionary, self.squares_x, self.squares_y, self.square_length_m, self.marker_length_m,
                     self.legacy_pattern, float(print_scale), self.sha256, self.path)

    def corners_m(self) -> np.ndarray:
        """(n_corners, 3) interior chessboard corners in the board frame, index = ChArUco corner id."""
        s = self.square_m
        return np.array([[(i + 1) * s, (j + 1) * s, 0.0] for j in range(self.squares_y - 1)
                         for i in range(self.squares_x - 1)])

    def outline_m(self) -> np.ndarray:
        w, h = self.size_m
        return np.array([[0.0, 0.0, 0.0], [w, 0.0, 0.0], [w, h, 0.0], [0.0, h, 0.0]])

    def describe(self) -> str:
        return (f"{self.squares_x} x {self.squares_y} squares of {self.square_length_m * 1000:g} mm, markers "
                f"{self.marker_length_m * 1000:g} mm, {self.dictionary}"
                + ("" if self.print_scale == 1.0 else f", print scale {self.print_scale:.5f}"))


def board_from_doc(doc: dict, *, sha256: str = "", path: str = "") -> Board:
    if not isinstance(doc, dict) or doc.get("schema") != BOARD_SCHEMA:
        raise HandEyeError(f"board definition: schema {doc.get('schema') if isinstance(doc, dict) else None!r} != "
                           f"{BOARD_SCHEMA!r}")
    try:
        b = Board(str(doc["dictionary"]), int(doc["squares_x"]), int(doc["squares_y"]), float(doc["square_length_m"]),
                  float(doc["marker_length_m"]), bool(doc.get("legacy_pattern", False)),
                  float(doc.get("print_scale", 1.0)), sha256, path)
    except (KeyError, TypeError, ValueError) as exc:
        raise HandEyeError(f"board definition: {exc}") from exc
    if b.squares_x < 3 or b.squares_y < 3 or not 0 < b.marker_length_m < b.square_length_m:
        raise HandEyeError(f"board definition: implausible board {b}")
    _cv_dictionary(b.dictionary)
    return b


def load_board(path: Path | str | None = None) -> Board:
    path = Path(path) if path is not None else DEFAULT_BOARD
    try:
        doc = yaml.safe_load(path.read_text())
    except (OSError, yaml.YAMLError) as exc:
        raise HandEyeError(f"board definition {path}: {exc} (make it: ./env.sh python tools/make_charuco_board.py)") \
            from exc
    return board_from_doc(doc, sha256=sha256_file(path), path=str(path))


def _cv_dictionary(name: str):
    import cv2
    if not name.startswith("DICT_") or not hasattr(cv2.aruco, name):
        raise HandEyeError(f"board definition: unknown ArUco dictionary {name!r}")
    return cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, name))


@lru_cache(maxsize=8)
def _cv_board(dictionary: str, sx: int, sy: int, square_m: float, marker_m: float, legacy: bool):
    import cv2
    b = cv2.aruco.CharucoBoard((sx, sy), float(square_m), float(marker_m), _cv_dictionary(dictionary))
    b.setLegacyPattern(bool(legacy))
    return b


def cv_board(board: Board):
    return _cv_board(board.dictionary, board.squares_x, board.squares_y, board.square_m, board.marker_m,
                     board.legacy_pattern)


def board_image(board: Board, px_per_square: int) -> np.ndarray:
    """The board exactly as OpenCV draws it: uint8, (squares_y * px, squares_x * px), no margin."""
    img = cv_board(board).generateImage((board.squares_x * px_per_square, board.squares_y * px_per_square),
                                        marginSize=0, borderBits=1)
    return np.asarray(img, dtype=np.uint8)


def page_layout(board: Board, *, page_mm: tuple[float, float] = (215.9, 279.4), px_per_mm: int = 20,
                top_mm: float = 12.0, check_square_mm: float = CHECK_SQUARE_MM) -> dict:
    """Where everything sits on the printed page (mm from the page's top-left corner). 20 px/mm = 508 dpi makes
    the page, the squares and the check square whole numbers of pixels, so nothing is rounded."""
    bw, bh = board.squares_x * board.square_length_m * 1000, board.squares_y * board.square_length_m * 1000
    left = (page_mm[0] - bw) / 2
    left = round(left * px_per_mm) / px_per_mm
    strip_top = top_mm + bh
    strip_h = page_mm[1] - strip_top
    quiet = min(left, top_mm)
    cs_top = strip_top + (strip_h - check_square_mm) / 2
    cs_top = round(cs_top * px_per_mm) / px_per_mm
    return {"name": "us_letter", "orientation": "portrait", "size_mm": list(page_mm), "px_per_mm": px_per_mm,
            "dpi": px_per_mm * 25.4, "size_px": [int(round(page_mm[0] * px_per_mm)), int(round(page_mm[1] * px_per_mm))],
            "board_origin_mm": [left, top_mm], "board_size_mm": [bw, bh], "quiet_zone_mm": round(quiet, 2),
            "check_square": {"size_mm": check_square_mm, "origin_mm": [left, cs_top], "line_mm": 0.3,
                             "measure": "outer edge to outer edge"},
            "text_origin_mm": [left + check_square_mm + 6.0, cs_top]}


def render_page(board: Board, layout: dict) -> np.ndarray:
    """The page raster the PDF is made from: uint8 (H, W), 0 = black, 255 = white. The board, a 50 mm check
    square (outline, outer edge to outer edge), ticks every 10 mm along it, and the labels."""
    from PIL import Image, ImageDraw, ImageFont
    k = int(layout["px_per_mm"])
    W, H = layout["size_px"]
    px_sq = int(round(board.square_length_m * 1000 * k))
    if abs(px_sq - board.square_length_m * 1000 * k) > 1e-9:
        raise HandEyeError(f"a {board.square_length_m * 1000:g} mm square is not a whole number of pixels at {k} px/mm")
    page = np.full((H, W), 255, np.uint8)
    bx, by = (int(round(v * k)) for v in layout["board_origin_mm"])
    bimg = board_image(board, px_sq)
    page[by:by + bimg.shape[0], bx:bx + bimg.shape[1]] = bimg
    img = Image.fromarray(page)
    d = ImageDraw.Draw(img)
    cs = layout["check_square"]
    x0, y0 = (int(round(v * k)) for v in cs["origin_mm"])
    n, lw = int(round(cs["size_mm"] * k)), max(1, int(round(cs["line_mm"] * k)))
    for i in range(lw):                                     # outline: outer edge exactly n px across
        d.rectangle([x0 + i, y0 + i, x0 + n - 1 - i, y0 + n - 1 - i], outline=0)
    for mm in range(10, int(cs["size_mm"]), 10):            # 10 mm ticks inside the top and left edges
        d.rectangle([x0 + mm * k - lw // 2, y0, x0 + mm * k + (lw - 1) // 2, y0 + 3 * k], fill=0)
        d.rectangle([x0, y0 + mm * k - lw // 2, x0 + 3 * k, y0 + mm * k + (lw - 1) // 2], fill=0)
    big, small = ImageFont.load_default(size=int(4.2 * k)), ImageFont.load_default(size=int(2.9 * k))
    d.text((x0 + int(6 * k), y0 + int(19 * k)), f"{cs['size_mm']:.1f} mm", font=big, fill=0)
    tx, ty = (int(round(v * k)) for v in layout["text_origin_mm"])
    lines = [("PRINT AT 100 % / ACTUAL SIZE", big), ("(no \"fit to page\", no scaling)", small),
             (f"Measure this square with calipers: {cs['size_mm']:.1f} mm,", small),
             ("outer edge to outer edge, both directions.", small), ("", small),
             (f"ChArUco {board.squares_x} x {board.squares_y}, squares {board.square_length_m * 1000:.1f} mm, "
              f"markers {board.marker_length_m * 1000:.1f} mm", small),
             (f"{board.dictionary}, legacy pattern: {'yes' if board.legacy_pattern else 'no'}", small),
             (f"board {layout['board_size_mm'][0]:.0f} x {layout['board_size_mm'][1]:.0f} mm on US Letter "
              f"{layout['size_mm'][0]:g} x {layout['size_mm'][1]:g} mm", small),
             ("rebot_crack_vision: config/calibration/charuco_board.yaml", small)]
    y = ty
    for text, font in lines:
        if text:
            d.text((tx, y), text, font=font, fill=0)
        y += int((5.6 if font is big else 4.3) * k)
    return np.where(np.asarray(img) < 128, 0, 255).astype(np.uint8)


# ---- camera model --------------------------------------------------------------------------------------------------

def _intr(intr: dict) -> geometry.Intrinsics:
    return geometry.Intrinsics(width=int(intr["width"]), height=int(intr["height"]), fx=float(intr["fx"]),
                               fy=float(intr["fy"]), ppx=float(intr["ppx"]), ppy=float(intr["ppy"]),
                               model=str(intr.get("model", "none")),
                               coeffs=tuple(float(c) for c in intr.get("coeffs", (0.0,) * 5)))


def normalize_pixels(intr: dict, px: np.ndarray) -> np.ndarray:
    """(N, 2) pixels (u, v) -> undistorted normalised image coordinates (x/z, y/z), by the repo's own
    rs2_deproject_pixel_to_point (crackvision.geometry, verified against pyrealsense2)."""
    px = np.asarray(px, dtype=float).reshape(-1, 2)
    p = geometry.deproject_pixels(_intr(intr), px[:, 1], px[:, 0], 1.0)
    return p[:, :2]


def project_points(intr: dict, pts_cam: np.ndarray) -> np.ndarray:
    """(N, 3) points in the colour optical frame -> (N, 2) pixels: librealsense's rs2_project_point_to_pixel
    (the forward model geometry.deproject_pixels inverts)."""
    p = np.asarray(pts_cam, dtype=float).reshape(-1, 3)
    x, y = p[:, 0] / p[:, 2], p[:, 1] / p[:, 2]
    model = geometry._normalized_model(str(intr.get("model", "none")))
    c = [float(v) for v in intr.get("coeffs", (0.0,) * 5)]
    if model in ("none", "synthetic") or not any(c):
        pass
    elif model in ("inverse_brown_conrady", "modified_brown_conrady"):
        r2 = x * x + y * y
        f = 1 + c[0] * r2 + c[1] * r2 * r2 + c[4] * r2 * r2 * r2
        x, y = x * f, y * f
        x, y = (x + 2 * c[2] * x * y + c[3] * (r2 + 2 * x * x), y + 2 * c[3] * x * y + c[2] * (r2 + 2 * y * y))
    elif model == "brown_conrady":
        r2 = x * x + y * y
        f = 1 + c[0] * r2 + c[1] * r2 * r2 + c[4] * r2 * r2 * r2
        x, y = (x * f + 2 * c[2] * x * y + c[3] * (r2 + 2 * x * x), y * f + 2 * c[3] * x * y + c[2] * (r2 + 2 * y * y))
    else:
        raise HandEyeError(f"distortion model {intr.get('model')!r} is not supported")
    return np.stack([x * float(intr["fx"]) + float(intr["ppx"]), y * float(intr["fy"]) + float(intr["ppy"])], axis=1)


# ---- detection -----------------------------------------------------------------------------------------------------

@dataclass
class Detection:
    ids: np.ndarray                 # (N,) ChArUco corner ids
    corners_px: np.ndarray          # (N, 2) sub-pixel (u, v)
    n_markers: int
    n_frames: int = 1

    @property
    def n(self) -> int:
        return int(len(self.ids))


@dataclass
class BoardPose:
    T_cam_board: np.ndarray
    rms_px: float
    max_px: float
    n: int
    residuals_px: np.ndarray        # (N, 2)
    ambiguity: float                # rms of the chosen planar solution / rms of the other one (small = unambiguous)


def to_gray(image: np.ndarray) -> np.ndarray:
    a = np.asarray(image)
    if a.ndim == 3:
        a = a[..., :3].astype(np.float32) @ np.array([0.299, 0.587, 0.114], dtype=np.float32)
    return np.clip(np.rint(a), 0, 255).astype(np.uint8) if a.dtype != np.uint8 else a


@lru_cache(maxsize=8)
def _detector(dictionary: str, sx: int, sy: int, square_m: float, marker_m: float, legacy: bool):
    import cv2
    params = cv2.aruco.DetectorParameters()
    params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    cpar = cv2.aruco.CharucoParameters()
    cpar.tryRefineMarkers = True
    return cv2.aruco.CharucoDetector(_cv_board(dictionary, sx, sy, square_m, marker_m, legacy), cpar, params)


def detect_board(image: np.ndarray, board: Board) -> Detection:
    """ChArUco corners of `board` in an RGB or grey image. OpenCV interpolates each chessboard corner from the
    markers around it (local homography, so no camera model is assumed) and refines it with cornerSubPix."""
    det = _detector(board.dictionary, board.squares_x, board.squares_y, board.square_m, board.marker_m,
                    board.legacy_pattern)
    corners, ids, _mc, mids = det.detectBoard(to_gray(image))
    n_markers = 0 if mids is None else int(len(mids))
    if ids is None or len(ids) == 0:
        return Detection(np.zeros(0, int), np.zeros((0, 2)), n_markers)
    ids = np.asarray(ids).reshape(-1).astype(int)
    px = np.asarray(corners, dtype=float).reshape(-1, 2)
    order = np.argsort(ids)
    return Detection(ids[order], px[order], n_markers)


def merge_detections(dets: Sequence[Detection], min_fraction: float = 0.5) -> Detection:
    """One detection from several frames of the same still view: each corner's mean position over the frames that
    found it (corners found in fewer than min_fraction of the frames are dropped)."""
    dets = [d for d in dets if d.n]
    if not dets:
        return Detection(np.zeros(0, int), np.zeros((0, 2)), 0, 0)
    if len(dets) == 1:
        return dets[0]
    acc: dict[int, list[np.ndarray]] = {}
    for d in dets:
        for i, p in zip(d.ids, d.corners_px):
            acc.setdefault(int(i), []).append(p)
    keep = sorted(i for i, v in acc.items() if len(v) >= max(1, math.ceil(min_fraction * len(dets))))
    return Detection(np.array(keep, int), np.array([np.mean(acc[i], axis=0) for i in keep]).reshape(-1, 2),
                     max(d.n_markers for d in dets), len(dets))


def board_pose(det: Detection, board: Board, intr: dict, min_corners: int = 6) -> BoardPose | None:
    """The board's pose in the colour optical frame from its detected corners: planar PnP (IPPE gives the two
    mirror solutions; both are refined, the one with the lower reprojection error and the camera in front of the
    printed face wins). None with fewer than min_corners corners or no valid solution."""
    import cv2
    if det.n < max(4, min_corners):
        return None
    obj = board.corners_m()[det.ids].astype(np.float64)
    obj_cv = np.ascontiguousarray(obj).reshape(-1, 1, 3)
    norm_cv = np.ascontiguousarray(normalize_pixels(intr, det.corners_px), dtype=np.float64).reshape(-1, 1, 2)
    eye = np.eye(3)
    try:
        n_sol, rvecs, tvecs, _ = cv2.solvePnPGeneric(obj_cv, norm_cv, eye, None, flags=cv2.SOLVEPNP_IPPE)
    except cv2.error:
        return None
    cands = []
    for rvec, tvec in zip(rvecs[:n_sol], tvecs[:n_sol]):
        try:
            rvec, tvec = cv2.solvePnPRefineLM(obj_cv, norm_cv, eye, None, rvec, tvec)
        except cv2.error:
            continue
        T = make_T(Rotation.from_rotvec(np.asarray(rvec).reshape(3)).as_matrix(), np.asarray(tvec).reshape(3))
        if not np.all(np.isfinite(T)) or T[2, 3] <= 0 or inv_T(T)[2, 3] >= 0:   # board behind / seen from the back
            continue
        res = project_points(intr, apply_T(T, obj)) - det.corners_px
        cands.append((float(np.sqrt((res ** 2).sum(axis=1).mean())), T, res))
    if not cands:
        return None
    cands.sort(key=lambda c: c[0])
    rms, T, res = cands[0]
    amb = 0.0                                               # two refined solutions that are the same pose = no ambiguity
    if len(cands) > 1 and cands[1][0] > 0:
        d_m, d_rad = transform_difference(T, cands[1][1])
        if d_m > 1e-3 or d_rad > math.radians(0.5):
            amb = rms / cands[1][0]
    return BoardPose(T, rms, float(np.sqrt((res ** 2).sum(axis=1)).max()), det.n, res, float(amb))


# ---- synthetic views (pose planning and the offline proof; never used on real data) ------------------------------

@lru_cache(maxsize=4)
def _pixel_rays(key: tuple, supersample: int) -> tuple[np.ndarray, np.ndarray]:
    """Undistorted normalised coordinates (x, y) of supersample^2 sample points inside every pixel."""
    width, height, fx, fy, ppx, ppy, model, coeffs = key
    intr = geometry.Intrinsics(width=width, height=height, fx=fx, fy=fy, ppx=ppx, ppy=ppy, model=model, coeffs=coeffs)
    off = (np.arange(supersample) + 0.5) / supersample - 0.5
    u = (np.arange(width)[:, None] + off[None, :]).ravel()
    v = (np.arange(height)[:, None] + off[None, :]).ravel()
    uu, vv = np.meshgrid(u, v)
    p = geometry.deproject_pixels(intr, vv, uu, 1.0)
    return p[..., 0].astype(np.float32), p[..., 1].astype(np.float32)


def _intr_key(intr: dict) -> tuple:
    return (int(intr["width"]), int(intr["height"]), float(intr["fx"]), float(intr["fy"]), float(intr["ppx"]),
            float(intr["ppy"]), str(intr.get("model", "none")), tuple(float(c) for c in intr.get("coeffs", (0.0,) * 5)))


def render_board_view(page: np.ndarray, layout: dict, board: Board, intr: dict, T_cam_board: np.ndarray, *,
                      supersample: int = 3, table_gray: float = 105.0, depth_scale: float = 1e-4
                      ) -> tuple[np.ndarray, np.ndarray]:
    """What the colour camera sees of the printed page lying flat (the page raster warped through the board pose
    and the D405's own distortion model, area-averaged over supersample^2 rays per pixel), and the aligned depth
    of the page's plane. Returns (grey float32 (H, W) in 0..255, depth uint16). board.print_scale stretches the
    page, as a printer that does not print at exactly 100 % would."""
    W, H = int(intr["width"]), int(intr["height"])
    x, y = _pixel_rays(_intr_key(intr), supersample)
    R, t = np.asarray(T_cam_board[:3, :3], dtype=np.float32), np.asarray(T_cam_board[:3, 3], dtype=np.float32)
    n = R[:, 2]
    with np.errstate(divide="ignore", invalid="ignore"):
        lam = float(n @ t) / (n[0] * x + n[1] * y + n[2])                   # depth along the optical axis
    px, py, pz = lam * x - t[0], lam * y - t[1], lam - t[2]
    bx = R[0, 0] * px + R[1, 0] * py + R[2, 0] * pz                         # board frame, metres
    by = R[0, 1] * px + R[1, 1] * py + R[2, 1] * pz
    k = float(layout["px_per_mm"]) * 1000.0 / board.print_scale
    ox, oy = (float(v) * layout["px_per_mm"] for v in layout["board_origin_mm"])
    cu, cv = np.floor(bx * k + ox).astype(np.int64), np.floor(by * k + oy).astype(np.int64)
    inside = (lam > 0) & (cu >= 0) & (cu < page.shape[1]) & (cv >= 0) & (cv < page.shape[0])
    val = np.full(x.shape, table_gray, dtype=np.float32)
    val[inside] = page[cv[inside], cu[inside]]
    grey = val.reshape(H, supersample, W, supersample).mean(axis=(1, 3))
    z = np.where(lam > 0, lam, 0.0).reshape(H, supersample, W, supersample).mean(axis=(1, 3))
    depth = np.clip(np.rint(z / depth_scale), 0, 65535).astype(np.uint16)
    return grey, depth


def degrade_image(grey: np.ndarray, rng: np.random.Generator, *, blur_sigma_px: float = 0.8, noise_sigma: float = 2.5,
                  gradient: float = 0.25, white: float = 215.0, black: float = 28.0) -> np.ndarray:
    """A plausible camera frame from an ideal render: paper white / ink black levels, a mild lighting gradient in
    a random direction, lens blur, sensor noise. Returns RGB uint8."""
    from scipy import ndimage
    H, W = grey.shape
    img = black + (white - black) * grey / 255.0
    ang = rng.uniform(0, 2 * math.pi)
    u, v = np.meshgrid(np.linspace(-0.5, 0.5, W), np.linspace(-0.5, 0.5, H))
    img = img * (1.0 + gradient * (math.cos(ang) * u + math.sin(ang) * v))
    if blur_sigma_px > 0:
        img = ndimage.gaussian_filter(img, blur_sigma_px)
    img = img + rng.normal(0.0, noise_sigma, img.shape)
    g = np.clip(np.rint(img), 0, 255).astype(np.uint8)
    return np.repeat(g[:, :, None], 3, axis=2)


# ---- AX = XB: the five closed-form methods (numpy, after OpenCV's calibration_handeye.cpp) -------------------------

def _skew(v: np.ndarray) -> np.ndarray:
    return np.array([[0.0, -v[2], v[1]], [v[2], 0.0, -v[0]], [-v[1], v[0], 0.0]])


def _rot2quat(R: np.ndarray) -> np.ndarray:
    """(w, x, y, z) with w >= 0: the branches of OpenCV's rot2quat, then the sign fix OpenCV 4.13 applies in its
    Horaud and Daniilidis routines (`if (q(0) < 0) q *= -1`). Without it a relative rotation above 120 deg and its
    conjugate partner can come out with opposite signs and both methods fail."""
    m = R
    tr = m[0, 0] + m[1, 1] + m[2, 2]
    if tr > 0:
        S = math.sqrt(tr + 1.0) * 2
        q = np.array([0.25 * S, (m[2, 1] - m[1, 2]) / S, (m[0, 2] - m[2, 0]) / S, (m[1, 0] - m[0, 1]) / S])
    elif m[0, 0] > m[1, 1] and m[0, 0] > m[2, 2]:
        S = math.sqrt(1.0 + m[0, 0] - m[1, 1] - m[2, 2]) * 2
        q = np.array([(m[2, 1] - m[1, 2]) / S, 0.25 * S, (m[0, 1] + m[1, 0]) / S, (m[0, 2] + m[2, 0]) / S])
    elif m[1, 1] > m[2, 2]:
        S = math.sqrt(1.0 + m[1, 1] - m[0, 0] - m[2, 2]) * 2
        q = np.array([(m[0, 2] - m[2, 0]) / S, (m[0, 1] + m[1, 0]) / S, 0.25 * S, (m[1, 2] + m[2, 1]) / S])
    else:
        S = math.sqrt(1.0 + m[2, 2] - m[0, 0] - m[1, 1]) * 2
        q = np.array([(m[1, 0] - m[0, 1]) / S, (m[0, 2] + m[2, 0]) / S, (m[1, 2] + m[2, 1]) / S, 0.25 * S])
    return -q if q[0] < 0 else q


def _quat2rot(q: np.ndarray) -> np.ndarray:
    w, x, y, z = q
    return np.array([[1 - 2 * y * y - 2 * z * z, 2 * x * y - 2 * z * w, 2 * x * z + 2 * y * w],
                     [2 * x * y + 2 * z * w, 1 - 2 * x * x - 2 * z * z, 2 * y * z - 2 * x * w],
                     [2 * x * z - 2 * y * w, 2 * y * z + 2 * x * w, 1 - 2 * x * x - 2 * y * y]])


def _quat_minimal2rot(q: np.ndarray) -> np.ndarray:
    p = float(q @ q)
    w = math.sqrt(max(0.0, 1.0 - p))
    return 2 * np.outer(q, q) + 2 * w * _skew(q) + np.eye(3) - 2 * p * np.eye(3)


def _qmult(s: np.ndarray, t: np.ndarray) -> np.ndarray:
    return np.array([s[0] * t[0] - s[1] * t[1] - s[2] * t[2] - s[3] * t[3],
                     s[0] * t[1] + s[1] * t[0] + s[2] * t[3] - s[3] * t[2],
                     s[0] * t[2] - s[1] * t[3] + s[2] * t[0] + s[3] * t[1],
                     s[0] * t[3] + s[1] * t[2] - s[2] * t[1] + s[3] * t[0]])


def motion_pairs(Hg: Sequence[np.ndarray], Hc: Sequence[np.ndarray]) -> list[tuple[np.ndarray, np.ndarray]]:
    """Every pair i < j as (A, B) with A X = X B: A = gripper j <- gripper i, B = camera j <- camera i."""
    return [(inv_T(Hg[j]) @ Hg[i], Hc[j] @ inv_T(Hc[i])) for i in range(len(Hg)) for j in range(i + 1, len(Hg))]


def _lstsq(A: np.ndarray, b: np.ndarray) -> np.ndarray:
    return np.linalg.lstsq(A, b, rcond=None)[0]


def _translation(pairs, R: np.ndarray) -> np.ndarray:
    """(I - R_A) t = t_A - R t_B over all pairs (Park, Horaud)."""
    C = np.vstack([np.eye(3) - A[:3, :3] for A, _ in pairs])
    d = np.concatenate([A[:3, 3] - R @ B[:3, 3] for A, B in pairs])
    return _lstsq(C, d)


TSAI_PAIR_NORM_RANGE = (0.3, 1.7)     # OpenCV 4.13: |P| = 2 sin(angle / 2), i.e. 17.3 .. 116.4 deg


def calibrate_tsai(Hg, Hc) -> np.ndarray:
    """Tsai-Lenz. As OpenCV 4.13 does, a pair whose gripper or camera rotation is below 17.3 deg or above 116.4 deg
    (|P| outside 0.3..1.7) is left out of both the rotation and the translation system."""
    lo, hi = TSAI_PAIR_NORM_RANGE
    pairs, Pg, Pc = [], [], []
    for A, B in motion_pairs(Hg, Hc):
        g, c = 2 * _rot2quat(A[:3, :3])[1:], 2 * _rot2quat(B[:3, :3])[1:]
        ng, nc = float(np.linalg.norm(g)), float(np.linalg.norm(c))
        if ng < lo or nc < lo or ng > hi or nc > hi:
            continue
        pairs.append((A, B))
        Pg.append(g)
        Pc.append(c)
    if len(pairs) < 2:
        raise HandEyeError(f"Tsai: only {len(pairs)} pair(s) of views with a relative rotation of 17..116 deg")
    P_ = _lstsq(np.vstack([_skew(g + c) for g, c in zip(Pg, Pc)]), np.concatenate([c - g for g, c in zip(Pg, Pc)]))
    P = 2 * P_ / math.sqrt(1 + float(P_ @ P_))
    R = _quat_minimal2rot(P / 2.0)
    t = _lstsq(np.vstack([A[:3, :3] - np.eye(3) for A, _ in pairs]),
               np.concatenate([R @ B[:3, 3] - A[:3, 3] for A, B in pairs]))
    return make_T(R, t)


def calibrate_park(Hg, Hc) -> np.ndarray:
    pairs = motion_pairs(Hg, Hc)
    M = np.zeros((3, 3))
    for A, B in pairs:
        a = Rotation.from_matrix(A[:3, :3]).as_rotvec()
        b = Rotation.from_matrix(B[:3, :3]).as_rotvec()
        M += np.outer(b, a)
    w, V = np.linalg.eigh(M.T @ M)
    R = V @ np.diag(1.0 / np.sqrt(w)) @ V.T @ M.T
    return make_T(R, _translation(pairs, R))


def calibrate_horaud(Hg, Hc) -> np.ndarray:
    pairs = motion_pairs(Hg, Hc)
    A4 = np.zeros((4, 4))
    for A, B in pairs:
        r0, rx, ry, rz = _rot2quat(A[:3, :3])
        Q = np.array([[r0, -rx, -ry, -rz], [rx, r0, -rz, ry], [ry, rz, r0, -rx], [rz, -ry, rx, r0]])
        r0, rx, ry, rz = _rot2quat(B[:3, :3])
        W = np.array([[r0, -rx, -ry, -rz], [rx, r0, rz, -ry], [ry, -rz, r0, rx], [rz, ry, -rx, r0]])
        A4 += (Q - W).T @ (Q - W)
    _, V = np.linalg.eigh(A4)
    R = _quat2rot(V[:, 0])                                   # the eigenvector of the smallest eigenvalue
    return make_T(R, _translation(pairs, R))


def calibrate_andreff(Hg, Hc) -> np.ndarray:
    pairs = motion_pairs(Hg, Hc)
    rows, rhs = [], []
    for A, B in pairs:
        top = np.hstack([np.eye(9) - np.kron(A[:3, :3], B[:3, :3]), np.zeros((9, 3))])
        bot = np.hstack([np.kron(np.eye(3), B[:3, 3][None, :]), np.eye(3) - A[:3, :3]])
        rows += [top, bot]
        rhs += [np.zeros(9), A[:3, 3]]
    X = _lstsq(np.vstack(rows), np.concatenate(rhs))
    R = X[:9].reshape(3, 3)
    det = float(np.linalg.det(R))
    if abs(det) < 1e-7:
        raise HandEyeError("Andreff: det(R) is zero (degenerate motion set)")
    R = np.cbrt(1.0 / det) * R
    U, _, Vt = np.linalg.svd(R)
    R = U @ Vt
    if np.linalg.det(R) < 0:
        R = U @ np.diag([1.0, 1.0, -1.0]) @ Vt
    return make_T(R, X[9:12])


def _dual_quat(H: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    q = _rot2quat(H[:3, :3])
    return q, 0.5 * _qmult(np.concatenate([[0.0], H[:3, 3]]), q)


def calibrate_daniilidis(Hg, Hc) -> np.ndarray:
    pairs = motion_pairs(Hg, Hc)
    T = np.zeros((6 * len(pairs), 8))
    for k, (A, B) in enumerate(pairs):
        qa, qa_ = _dual_quat(A)
        qb, qb_ = _dual_quat(B)
        a, b, ap, bp = qa[1:], qb[1:], qa_[1:], qb_[1:]
        T[6 * k:6 * k + 3, 0] = a - b
        T[6 * k:6 * k + 3, 1:4] = _skew(a + b)
        T[6 * k + 3:6 * k + 6, 0] = ap - bp
        T[6 * k + 3:6 * k + 6, 1:4] = _skew(ap + bp)
        T[6 * k + 3:6 * k + 6, 4] = a - b
        T[6 * k + 3:6 * k + 6, 5:8] = _skew(a + b)
    v = np.linalg.svd(T)[2].T
    u1, v1, u2, v2 = v[:4, 6], v[4:, 6], v[:4, 7], v[4:, 7]
    a, b, c = float(u1 @ v1), float(u1 @ v2 + u2 @ v1), float(u2 @ v2)
    disc = max(0.0, b * b - 4 * a * c)
    if abs(a) < 1e-300:
        raise HandEyeError("Daniilidis: degenerate motion set")
    s1, s2 = (-b + math.sqrt(disc)) / (2 * a), (-b - math.sqrt(disc)) / (2 * a)
    sol1 = s1 * s1 * float(u1 @ u1) + 2 * s1 * float(u1 @ u2) + float(u2 @ u2)
    sol2 = s2 * s2 * float(u1 @ u1) + 2 * s2 * float(u1 @ u2) + float(u2 @ u2)
    s, val = (s1, sol1) if sol1 > sol2 else (s2, sol2)
    lam2 = math.sqrt(1.0 / val)
    lam1 = s * lam2
    qr, qd = lam1 * u1 + lam2 * u2, lam1 * v1 + lam2 * v2
    R = _quat2rot(qr)
    t = 2 * _qmult(qd, np.array([qr[0], -qr[1], -qr[2], -qr[3]]))[1:]
    return make_T(R, t)


_NUMPY_METHODS = {"tsai": calibrate_tsai, "park": calibrate_park, "horaud": calibrate_horaud,
                  "andreff": calibrate_andreff, "daniilidis": calibrate_daniilidis}


def opencv_has_handeye() -> bool:
    import cv2
    return hasattr(cv2, "calibrateHandEye")


def calibrate_opencv(Hg, Hc, method: str) -> np.ndarray:
    """cv2.calibrateHandEye (only where this OpenCV build has it)."""
    import cv2
    flag = getattr(cv2, f"CALIB_HAND_EYE_{method.upper()}")
    R, t = cv2.calibrateHandEye([H[:3, :3] for H in Hg], [H[:3, 3].reshape(3, 1) for H in Hg],
                                [H[:3, :3] for H in Hc], [H[:3, 3].reshape(3, 1) for H in Hc], method=flag)
    return make_T(np.asarray(R, dtype=float), np.asarray(t, dtype=float).reshape(3))


def calibrate_hand_eye(Hg: Sequence[np.ndarray], Hc: Sequence[np.ndarray], method: str, *, backend: str = "auto",
                       agree_mm: float = 0.01, agree_deg: float = 0.001) -> tuple[np.ndarray, dict]:
    """T_gripper_camera from gripper poses Hg[i] = T_base_gripper and board poses Hc[i] = T_camera_board
    (OpenCV's calibrateHandEye arguments as 4x4 matrices). backend: 'numpy', 'opencv', or 'auto' = OpenCV's own
    routine where this build has one and it agrees with the numpy result, else numpy. Returns (T, info)."""
    if method not in METHODS:
        raise HandEyeError(f"unknown hand-eye method {method!r}")
    if len(Hg) != len(Hc) or len(Hg) < 3:
        raise HandEyeError(f"hand-eye needs at least 3 views with matching poses, got {len(Hg)} / {len(Hc)}")
    info: dict[str, Any] = {"backend": "numpy"}
    T_np = _NUMPY_METHODS[method](Hg, Hc) if backend != "opencv" else None
    if backend == "numpy" or (backend == "auto" and not opencv_has_handeye()):
        return T_np, info
    T_cv = calibrate_opencv(Hg, Hc, method)
    if backend == "opencv":
        return T_cv, {"backend": "opencv"}
    d_m, d_rad = transform_difference(T_np, T_cv)
    info["numpy_vs_opencv"] = {"translation_mm": d_m * 1000, "rotation_deg": math.degrees(d_rad)}
    if d_m * 1000 <= agree_mm and math.degrees(d_rad) <= agree_deg:
        return T_cv, info | {"backend": "opencv"}
    info["note"] = ("cv2.calibrateHandEye disagrees with the numpy implementation (written after OpenCV 4.13; older "
                    "builds do not fix the quaternion sign for rotations above 120 deg): the numpy result is used")
    return T_np, info


# ---- consistency measures ------------------------------------------------------------------------------------------

def _stats(v: Iterable[float]) -> dict:
    a = np.asarray(list(v), dtype=float)
    if a.size == 0:
        return {"mean": None, "rms": None, "max": None}
    return {"mean": float(a.mean()), "rms": float(np.sqrt((a ** 2).mean())), "max": float(a.max())}


def axxb_residuals(Hg, Hc, X: np.ndarray) -> dict:
    """How well A X = X B holds over every pair of views: rotation (deg) and translation (mm) of the mismatch."""
    rot, tr = [], []
    for A, B in motion_pairs(Hg, Hc):
        L, Rr = A @ X, X @ B
        rot.append(math.degrees(rot_angle_rad(L[:3, :3].T @ Rr[:3, :3])))
        tr.append(float(np.linalg.norm(L[:3, 3] - Rr[:3, 3])) * 1000)
    return {"pairs": len(rot), "rotation_deg": _stats(rot), "translation_mm": _stats(tr)}


def board_in_base(Hg, Hc, X: np.ndarray, corners: np.ndarray) -> dict:
    """The board is one fixed thing: every view places each board corner somewhere in base_link (FK, X, PnP). The
    consensus is the per-corner median over the views; the spread is each view's distance from it.
    Returns per-view rms (mm), the stats over all corners and views, the consensus points and the board pose."""
    P = np.array([apply_T(G @ X @ C, corners) for G, C in zip(Hg, Hc)])        # (V, N, 3)
    centre = np.median(P, axis=0)
    dist = np.linalg.norm(P - centre[None], axis=2) * 1000                      # (V, N) mm
    T_bb = fit_rigid(corners, centre)
    rot = [math.degrees(rot_angle_rad(T_bb[:3, :3].T @ (G @ X @ C)[:3, :3])) for G, C in zip(Hg, Hc)]
    return {"per_view_rms_mm": np.sqrt((dist ** 2).mean(axis=1)), "per_view_max_mm": dist.max(axis=1),
            "per_view_rot_deg": np.array(rot), "corner_spread_mm": _stats(dist.ravel()),
            "consensus_m": centre, "T_base_board": T_bb, "points_m": P}


# ---- refinement ----------------------------------------------------------------------------------------------------

def refine_reprojection(views: Sequence["View"], X0: np.ndarray, T_bb0: np.ndarray, board: Board,
                        f_scale_px: float = 1.0) -> tuple[np.ndarray, np.ndarray, dict]:
    """Minimise the corner reprojection error of every view over the hand-eye transform and the board's pose in
    base_link together (12 parameters; soft-L1 loss). Returns (X, T_base_board, info)."""
    from scipy.optimize import least_squares
    corners = board.corners_m()
    obs = [(inv_T(v.T_base_gripper), corners[v.detection.ids], v.detection.corners_px, v.intrinsics) for v in views]

    def unpack(p):
        X = make_T(Rotation.from_rotvec(p[0:3]).as_matrix() @ X0[:3, :3], X0[:3, 3] + p[3:6])
        B = make_T(Rotation.from_rotvec(p[6:9]).as_matrix() @ T_bb0[:3, :3], T_bb0[:3, 3] + p[9:12])
        return X, B

    def fun(p):
        X, B = unpack(p)
        Xi = inv_T(X)
        return np.concatenate([(project_points(intr, apply_T(Xi @ Gi @ B, pts)) - px).ravel()
                               for Gi, pts, px, intr in obs])

    r0 = fun(np.zeros(12))
    sol = least_squares(fun, np.zeros(12), loss="soft_l1", f_scale=f_scale_px,
                        x_scale=np.array([0.01] * 3 + [0.001] * 3 + [0.01] * 3 + [0.001] * 3))
    X, B = unpack(sol.x)
    r1 = fun(sol.x)
    rms = lambda r: float(np.sqrt((r.reshape(-1, 2) ** 2).sum(axis=1).mean()))
    return X, B, {"converged": bool(sol.success), "iterations": int(sol.nfev), "reprojection_rms_px_before": rms(r0),
                  "reprojection_rms_px_after": rms(r1), "n_residuals": int(len(r1) // 2)}


def refine_consistency(Hg: Sequence[np.ndarray], Hc: Sequence[np.ndarray], X0: np.ndarray, T_bb0: np.ndarray,
                       corners: np.ndarray, f_scale_mm: float = 1.0) -> tuple[np.ndarray, np.ndarray, dict]:
    """Minimise, over the hand-eye transform and the board's pose in base_link together, the 3D distance between
    where each view puts the board's corners (FK, X, PnP) and the board (mm, soft-L1). This is the right model
    when the arm's pose errors dominate (joint readings, link lengths): they move the lifted points in 3D, they
    are not pixel noise. Returns (X, T_base_board, info)."""
    from scipy.optimize import least_squares

    def unpack(p):
        X = make_T(Rotation.from_rotvec(p[0:3]).as_matrix() @ X0[:3, :3], X0[:3, 3] + p[3:6])
        B = make_T(Rotation.from_rotvec(p[6:9]).as_matrix() @ T_bb0[:3, :3], T_bb0[:3, 3] + p[9:12])
        return X, B

    def fun(p):
        X, B = unpack(p)
        ref = apply_T(B, corners)
        return np.concatenate([(apply_T(G @ X @ C, corners) - ref).ravel() for G, C in zip(Hg, Hc)]) * 1000.0

    r0 = fun(np.zeros(12))
    sol = least_squares(fun, np.zeros(12), loss="soft_l1", f_scale=f_scale_mm,
                        x_scale=np.array([0.01] * 3 + [0.001] * 3 + [0.01] * 3 + [0.001] * 3))
    X, B = unpack(sol.x)
    rms = lambda r: float(np.sqrt((r.reshape(-1, 3) ** 2).sum(axis=1).mean()))
    return X, B, {"converged": bool(sol.success), "iterations": int(sol.nfev), "corner_rms_mm_before": rms(r0),
                  "corner_rms_mm_after": rms(fun(sol.x))}


ESTIMATORS = ("closed_form", "consistency", "reprojection")


def estimate(views: Sequence["View"], board: Board, method: str, how: str) -> tuple[np.ndarray, np.ndarray]:
    """(X, T_base_board) from a set of views: the closed-form `method`, optionally refined (`how`)."""
    corners = board.corners_m()
    Hg, Hc = [v.T_base_gripper for v in views], [v.Hc for v in views]
    X = _NUMPY_METHODS[method](Hg, Hc)
    B = board_in_base(Hg, Hc, X, corners)["T_base_board"]
    if how == "consistency":
        X, B, _ = refine_consistency(Hg, Hc, X, B, corners)
    elif how == "reprojection":
        X, B, _ = refine_reprojection(views, X, B, board)
    elif how != "closed_form":
        raise HandEyeError(f"unknown estimator {how!r}")
    return X, B


def cross_validate(views: Sequence["View"], board: Board, method: str, how: str, folds: int = 6) -> float:
    """Held-out error of an estimator (mm): the views are split into `folds` groups; each group in turn is left
    out, the transform and the board are estimated from the rest, and the left-out views' board corners (FK, X,
    PnP) are compared with that board. The rms over every left-out corner. Unlike a residual on the views that
    were fitted, this cannot be lowered by fitting the noise."""
    corners = board.corners_m()
    n = len(views)
    k = max(2, min(folds, n // 3))
    sq = []
    for f in range(k):
        test = set(range(f, n, k))
        X, B = estimate([v for i, v in enumerate(views) if i not in test], board, method, how)
        ref = apply_T(B, corners)
        for i in sorted(test):
            v = views[i]
            sq.append(((apply_T(v.T_base_gripper @ X @ v.Hc, corners) - ref) ** 2).sum(axis=1))
    return float(np.sqrt(np.mean(np.concatenate(sq)))) * 1000.0


# ---- sessions ------------------------------------------------------------------------------------------------------

@dataclass
class View:
    pose_id: str
    role: str
    q_rad: np.ndarray
    T_base_gripper: np.ndarray
    intrinsics: dict
    detection: Detection
    pose: BoardPose | None
    doc: dict = field(default_factory=dict)
    path: Path | None = None
    depth_minus_pnp_mm: float | None = None

    @property
    def Hc(self) -> np.ndarray:
        return self.pose.T_cam_board


def session_dir(root: Path, session: str) -> Path:
    return Path(root) / "data" / "handeye" / session


def fk_gripper(q: Sequence[float]) -> np.ndarray:
    """T_base_link_gripper_link from joint angles: the repo URDF through arm_ik.ArmIK, which is the same chain as
    crackvision.kinematics' FK (they agree to 1e-15, tests/test_handeye_poses.py) but does not refuse an angle a
    hair outside a URDF limit, which a MEASURED angle can be (J2 rests at +0.02 rad at the fold)."""
    return _fk_arm().fk(np.asarray(q, dtype=float))


@lru_cache(maxsize=1)
def _fk_arm():
    from crackvision.arm_ik import ArmIK
    return ArmIK(tool="gripper_link")


def read_image(path: Path) -> np.ndarray:
    from PIL import Image
    with Image.open(path) as im:
        return np.asarray(im.convert("RGB"))


def _depth_check(view_dir: Path, doc: dict, det: Detection, pose: BoardPose, board: Board) -> float | None:
    """Median over the detected corners of (D405 depth - PnP depth), mm: an independent check of the print scale
    and the intrinsics (the D405's depth does not know the board's size). None without a usable depth image."""
    try:
        from crackvision.recording import _read_depth_png
        depth = _read_depth_png(view_dir / doc["frames"][0]["depth"])
        scale = float(doc["depth_scale_m_per_unit"])
    except (OSError, KeyError, IndexError, TypeError, ValueError):
        return None
    z_pnp = apply_T(pose.T_cam_board, board.corners_m()[det.ids])[:, 2]
    uv = np.rint(det.corners_px).astype(int)
    ok = (uv[:, 0] >= 2) & (uv[:, 0] < depth.shape[1] - 2) & (uv[:, 1] >= 2) & (uv[:, 1] < depth.shape[0] - 2)
    diffs = []
    for (u, v), z in zip(uv[ok], z_pnp[ok]):
        patch = depth[v - 2:v + 3, u - 2:u + 3].astype(float)
        patch = patch[patch > 0]
        if patch.size >= 5:
            diffs.append(float(np.median(patch)) * scale - z)
    return float(np.median(diffs) * 1000) if len(diffs) >= 4 else None


def load_view(view_dir: Path, board: Board, *, all_frames: bool = True, min_corners: int = 6) -> View:
    """One captured view: its record, the corner detection (averaged over the kept frames of the burst, the arm
    was still) and the board pose. The gripper pose is recomputed from the measured joint angles."""
    try:
        doc = json.loads((view_dir / "view.json").read_text())
    except (OSError, json.JSONDecodeError) as exc:
        raise HandEyeError(f"{view_dir}: no readable view.json ({exc})") from exc
    if doc.get("schema") != VIEW_SCHEMA:
        raise HandEyeError(f"{view_dir}: schema {doc.get('schema')!r} != {VIEW_SCHEMA!r}")
    q = np.array(doc["q_measured_rad"], dtype=float)
    T = fk_gripper(q)
    stored = np.array(doc.get("T_base_link_gripper_link", T), dtype=float)
    if np.abs(stored - T).max() > 1e-6:
        raise HandEyeError(f"{view_dir}: the stored T_base_link_gripper_link is not FK of the stored joint angles "
                           f"(max difference {np.abs(stored - T).max():.2e}): the URDF changed since the capture?")
    frames = doc.get("frames") or []
    if not frames:
        raise HandEyeError(f"{view_dir}: view.json lists no frames")
    dets = []
    for fr in (frames if all_frames else frames[:1]):
        dets.append(detect_board(read_image(view_dir / fr["color"]), board))
    det = merge_detections(dets) if len(dets) > 1 else dets[0]
    intr = doc["color_intrinsics"]
    pose = board_pose(det, board, intr, min_corners=min_corners)
    v = View(str(doc["pose_id"]), str(doc.get("role", "solve")), q, T, intr, det, pose, doc, view_dir)
    if pose is not None:
        v.depth_minus_pnp_mm = _depth_check(view_dir, doc, det, pose, board)
    return v


def load_session(sdir: Path, board: Board, role: str = "solve", **kw) -> list[View]:
    """Every captured view of a session (sub-directory `role`), sorted by pose id."""
    base = Path(sdir) / role
    dirs = sorted(p.parent for p in base.glob("*/view.json")) if base.is_dir() else []
    if not dirs:
        raise HandEyeError(f"no captured views under {base} (capture first: scripts/handeye.sh capture SESSION)")
    return [load_view(d, board, **kw) for d in dirs]


def session_board(sdir: Path, board_path: Path | None, check_square_mm: float | None) -> tuple[Board, dict]:
    """The board for a session: the yaml, scaled by the measured check square. The measurement is remembered in
    the session's session.json, so `validate` uses the same scale as `solve`."""
    board = load_board(board_path)
    sj = Path(sdir) / "session.json"
    try:
        sdoc = json.loads(sj.read_text())
    except (OSError, json.JSONDecodeError):
        sdoc = {}
    want = (sdoc.get("board") or {}).get("sha256")
    if want and want != board.sha256:
        raise HandEyeError(f"the session was captured with board definition sha256 {want[:12]}..., but {board.path} is "
                           f"{board.sha256[:12]}...: use the board file the session was captured with (--board)")
    if check_square_mm is not None:
        if not 0.95 * CHECK_SQUARE_MM <= check_square_mm <= 1.05 * CHECK_SQUARE_MM:
            raise HandEyeError(f"--check-square-mm {check_square_mm} is more than 5 % from {CHECK_SQUARE_MM} mm: "
                               "reprint the board at 100 % scale")
        sdoc.setdefault("schema", SESSION_SCHEMA)
        sdoc["check_square_mm"] = float(check_square_mm)
        if sj.parent.is_dir():
            sj.write_text(json.dumps(sdoc, indent=1) + "\n")
    measured = sdoc.get("check_square_mm")
    scale = float(measured) / CHECK_SQUARE_MM if measured else 1.0
    return board.scaled(scale), {"check_square_mm": measured, "print_scale": scale,
                                 "measured": measured is not None}


# ---- the solve -----------------------------------------------------------------------------------------------------

@dataclass
class SolveOptions:
    min_corners: int = 12
    max_reproj_px: float = PLAN_REPROJ_RMS_PX
    min_views: int = 10
    outlier_k: float = 3.5
    outlier_floor_mm: float = 2.0
    refine: bool = True
    cv_folds: int = 6
    # a refinement is used only if it lowers the held-out error to below this x the closed form's. Synthetic sessions
    # (tools/handeye_sim.py): with image noise only the ratio is 0.56-0.86 and refining gains 0.1-0.2 mm; with 1 mrad
    # of joint noise it is 0.93-1.6 and refining LOSES about 1 mm. 0.8 keeps the second case out.
    refine_gain: float = 0.8
    backend: str = "auto"
    max_ambiguity: float = 0.8


def _method_table(Hg, Hc, corners: np.ndarray, backend: str) -> dict:
    out = {}
    for m in METHODS:
        try:
            X, info = calibrate_hand_eye(Hg, Hc, m, backend=backend)
            if not np.all(np.isfinite(X)):
                raise HandEyeError("non-finite result")
        except (HandEyeError, np.linalg.LinAlgError, ValueError, ZeroDivisionError) as exc:
            out[m] = {"failed": str(exc)}
            continue
        bb = board_in_base(Hg, Hc, X, corners)
        out[m] = {"X": X, "info": info, "axxb": axxb_residuals(Hg, Hc, X), "board": bb}
    return out


def _choose(table: dict) -> str:
    ok = [m for m in METHODS if "X" in table[m]]
    if not ok:
        raise HandEyeError("every hand-eye method failed: " + "; ".join(f"{m}: {table[m]['failed']}" for m in METHODS))
    return min(ok, key=lambda m: (table[m]["board"]["corner_spread_mm"]["rms"], table[m]["axxb"]["translation_mm"]["rms"]))


def pose_set_quality(Hg: Sequence[np.ndarray]) -> dict:
    """How well the gripper rotations constrain AX = XB: the relative-rotation angles between views and how far
    their axes are from all being parallel (the smallest singular value of the stacked unit axes, 0 = degenerate)."""
    ang, axes = [], []
    for i in range(len(Hg)):
        for j in range(i + 1, len(Hg)):
            rv = Rotation.from_matrix(Hg[i][:3, :3].T @ Hg[j][:3, :3]).as_rotvec()
            a = float(np.linalg.norm(rv))
            ang.append(math.degrees(a))
            if a > math.radians(5):
                axes.append(rv / a)
    s = np.linalg.svd(np.array(axes), compute_uv=False) / math.sqrt(len(axes)) if len(axes) >= 3 else np.zeros(3)
    return {"relative_rotation_deg": {"min": float(min(ang)), "median": float(np.median(ang)), "max": float(max(ang))},
            "axis_singular_values": [float(x) for x in s], "axis_diversity": float(s[-1])}


def solve_views(views: Sequence[View], board: Board, opts: SolveOptions | None = None) -> dict:
    """Gates, the five methods, iterative outlier rejection, the method choice and the optional refinement.
    Returns a dict with numpy members (the CLI turns it into the JSON report)."""
    opts = opts or SolveOptions()
    corners = board.corners_m()
    status: dict[str, dict] = {}
    cand: list[View] = []
    for v in views:
        st = {"n_corners": v.detection.n, "n_markers": v.detection.n_markers, "used": False, "reason": None,
              "reprojection_rms_px": None if v.pose is None else round(v.pose.rms_px, 4),
              "ambiguity": None if v.pose is None else round(v.pose.ambiguity, 3),
              "depth_minus_pnp_mm": None if v.depth_minus_pnp_mm is None else round(v.depth_minus_pnp_mm, 2)}
        if v.detection.n < opts.min_corners:
            st["reason"] = f"only {v.detection.n} corners (minimum {opts.min_corners})"
        elif v.pose is None:
            st["reason"] = "no board pose (PnP failed)"
        elif v.pose.rms_px > opts.max_reproj_px:
            st["reason"] = f"reprojection rms {v.pose.rms_px:.2f} px > {opts.max_reproj_px:g} px"
        elif v.pose.ambiguity > opts.max_ambiguity:
            st["reason"] = (f"planar pose ambiguous (the mirror solution fits {1 / max(v.pose.ambiguity, 1e-9):.1f}x "
                            "worse only): view the board less head-on or closer")
        else:
            cand.append(v)
        status[v.pose_id] = st
    if len(cand) < max(3, opts.min_views):
        raise HandEyeError(
            f"only {len(cand)} of {len(views)} views pass the detection gates (need {max(3, opts.min_views)}): "
            + "; ".join(f"{k}: {s['reason']}" for k, s in status.items() if s["reason"]))
    inl = list(cand)
    rejected: list[dict] = []
    while True:
        Hg, Hc = [v.T_base_gripper for v in inl], [v.Hc for v in inl]
        table = _method_table(Hg, Hc, corners, opts.backend)
        best = _choose(table)
        r = table[best]["board"]["per_view_rms_mm"]
        med = float(np.median(r))
        mad = float(np.median(np.abs(r - med))) * 1.4826
        thr = max(opts.outlier_floor_mm, med + opts.outlier_k * mad)
        k = int(np.argmax(r))
        if r[k] > thr and len(inl) > opts.min_views:
            v = inl.pop(k)
            rejected.append({"pose_id": v.pose_id, "residual_mm": round(float(r[k]), 3), "threshold_mm": round(thr, 3),
                             "method": best})
            status[v.pose_id]["reason"] = (f"outlier: its board corners sit {r[k]:.1f} mm rms from the other views' "
                                           f"(threshold {thr:.1f} mm)")
            continue
        break
    for v, rr, rot in zip(inl, r, table[best]["board"]["per_view_rot_deg"]):
        status[v.pose_id] |= {"used": True, "board_residual_mm": round(float(rr), 3),
                              "board_rotation_residual_deg": round(float(rot), 4)}
    X_closed = table[best]["X"]
    result = {"views": status, "inliers": [v.pose_id for v in inl], "rejected": rejected, "methods": table,
              "chosen_method": best, "X_closed_form": X_closed, "outlier_threshold_mm": thr,
              "pose_set": pose_set_quality(Hg), "n_captured": len(views), "n_gated": len(cand)}
    X, bb = X_closed, table[best]["board"]
    result["refinement"] = {"run": False, "chosen": "closed_form", "helped": False}
    if opts.refine:
        cand: dict[str, dict] = {}
        for how in ESTIMATORS:
            try:
                Xh, Bh = estimate(inl, board, best, how)
                bbh = board_in_base(Hg, Hc, Xh, corners)
                d_m, d_rad = transform_difference(X_closed, Xh)
                cand[how] = {"X": Xh, "T_base_board": Bh, "board": bbh,
                             "heldout_corner_rms_mm": cross_validate(inl, board, best, how, opts.cv_folds),
                             "board_spread_rms_mm": bbh["corner_spread_mm"]["rms"],
                             "board_spread_max_mm": bbh["corner_spread_mm"]["max"],
                             "change_from_closed_form_mm": d_m * 1000, "change_from_closed_form_deg": math.degrees(d_rad)}
            except (ValueError, np.linalg.LinAlgError, HandEyeError) as exc:
                cand[how] = {"error": f"{type(exc).__name__}: {exc}"}
        ok = [h for h in ESTIMATORS if "X" in cand[h]]
        chosen = "closed_form"
        if "closed_form" in ok:
            base = cand["closed_form"]["heldout_corner_rms_mm"]
            better = [h for h in ok if h != "closed_form" and cand[h]["heldout_corner_rms_mm"] < opts.refine_gain * base
                      and cand[h]["change_from_closed_form_mm"] < 30.0 and cand[h]["change_from_closed_form_deg"] < 5.0]
            if better:
                chosen = min(better, key=lambda h: cand[h]["heldout_corner_rms_mm"])
        if chosen != "closed_form":
            X, bb = cand[chosen]["X"], cand[chosen]["board"]
        result["refinement"] = {"run": True, "chosen": chosen, "helped": chosen != "closed_form",
                                "criterion": (f"held-out board-corner rms over {max(2, min(opts.cv_folds, len(inl) // 3))} "
                                              f"folds; a refinement is used only below {opts.refine_gain:g} x the closed "
                                              "form's"),
                                "candidates": {h: {k: v for k, v in c.items() if k != "board"} for h, c in cand.items()}}
    result |= {"X": X, "board": bb, "axxb": axxb_residuals(Hg, Hc, X),
               "final": best + ("" if result["refinement"]["chosen"] == "closed_form"
                                else "+" + result["refinement"]["chosen"])}
    return result


def cross_method(table: dict) -> dict:
    """Largest pairwise difference between the methods' transforms (PLAN.md §4 layer 2)."""
    ok = [m for m in METHODS if "X" in table[m]]
    worst_t, worst_r, pairs = 0.0, 0.0, {}
    for i, a in enumerate(ok):
        for b in ok[i + 1:]:
            d_m, d_rad = transform_difference(table[a]["X"], table[b]["X"])
            pairs[f"{a}-{b}"] = {"translation_mm": round(d_m * 1000, 4), "rotation_deg": round(math.degrees(d_rad), 5)}
            worst_t, worst_r = max(worst_t, d_m * 1000), max(worst_r, math.degrees(d_rad))
    return {"pairs": pairs, "max_translation_mm": worst_t, "max_rotation_deg": worst_r,
            "plan_layer2_pass": bool(worst_t < PLAN_METHOD_TRANS_MM and worst_r < PLAN_METHOD_ROT_DEG),
            "plan_layer2_limits": {"translation_mm": PLAN_METHOD_TRANS_MM, "rotation_deg": PLAN_METHOD_ROT_DEG}}


# ---- end_effector.handeye_<date>.yaml ------------------------------------------------------------------------------

def nominal_T_camera_link_optical() -> np.ndarray:
    return np.asarray(kinematics.NOMINAL_T_CAMERA_LINK_CAMERA_COLOR_OPTICAL_FRAME, dtype=float)


def cad_T_gripper_optical(end_effector: Path | None = None) -> np.ndarray:
    ee = kinematics.load_end_effector(end_effector)
    return np.asarray(ee.T_gripper_link_camera_link, dtype=float) @ nominal_T_camera_link_optical()


def camera_link_xyz_rpy(T_gripper_optical: np.ndarray) -> tuple[list[float], list[float], np.ndarray]:
    """xyz / fixed-axis rpy of camera_link in gripper_link for a solved optical-frame transform, through the fixed
    nominal camera_link -> colour optical transform (the one every consumer composes back on)."""
    T_cl = np.asarray(T_gripper_optical, dtype=float) @ inv_T(nominal_T_camera_link_optical())
    rpy = Rotation.from_matrix(T_cl[:3, :3]).as_euler("xyz")
    return [float(v) for v in T_cl[:3, 3]], [float(v) for v in rpy], T_cl


def compare_to_cad(X: np.ndarray, X_cad: np.ndarray) -> dict:
    """Solved minus CAD: translation per axis in gripper_link (mm), the rotation between them (deg, and as a
    rotation vector in the CAD optical frame)."""
    d = (X[:3, 3] - X_cad[:3, 3]) * 1000
    rv = Rotation.from_matrix(X_cad[:3, :3].T @ X[:3, :3]).as_rotvec()
    ang = math.degrees(float(np.linalg.norm(rv)))
    return {"translation_mm_gripper_xyz": [round(float(v), 3) for v in d],
            "translation_mm": round(float(np.linalg.norm(d)), 3), "rotation_deg": round(ang, 4),
            "rotation_vector_deg_optical_xyz": [round(math.degrees(float(v)), 4) for v in rv],
            "beyond_adr014_flag": bool(np.linalg.norm(d) > CAD_FLAG_MM or ang > CAD_FLAG_DEG),
            "adr014_flag_limits": {"translation_mm": CAD_FLAG_MM, "rotation_deg": CAD_FLAG_DEG}}


def _block_span(lines: list[str], key: str) -> tuple[int, int]:
    """[start, end) of the top-level `key:` block in a YAML text, the comments above the next key not included."""
    start = next((i for i, ln in enumerate(lines) if ln.startswith(f"{key}:")), None)
    if start is None:
        raise HandEyeError(f"no top-level '{key}:' block")
    end = len(lines)
    for i in range(start + 1, len(lines)):
        ln = lines[i]
        if ln and not ln[0].isspace() and not ln.startswith("#"):
            end = i
            break
    while end > start + 1 and (not lines[end - 1].strip() or lines[end - 1].startswith("#")):
        end -= 1
    return start, end


TOOL_OBSERVATION_KEY = "observed_in_camera_optical_m"


def tool_source_path(cfg: Config, arg: str | None) -> Path | None:
    """The end-effector file whose `tool` block the hand-eye result carries: --tool-from, else the file in force
    (config/project.yaml calibration.end_effector / $CRACKVISION_END_EFFECTOR); 'cad' / 'none' = keep the base's."""
    if arg and arg.lower() in ("cad", "none"):
        return None
    if arg:
        path = Path(arg)
        return path if path.is_absolute() else cfg.root / path
    return kinematics.end_effector_path(cfg.root)


def carried_tool_block(src: Path | None, base: Path, X: np.ndarray) -> tuple[dict | None, dict]:
    """The `tool` block for the hand-eye result, and what was done to it.

    The camera-only fits (config/robot/end_effector.fitted_*.yaml) locate the fingertip as the wrist camera sees it
    and map it into gripper_link through THEIR camera pose. With a new camera pose that mapping is stale, so a tool
    block that records the camera-frame observation (`observed_in_camera_optical_m`) is re-mapped through the solved
    transform X (T_gripper_link_camera_color_optical_frame); one without it is carried unchanged. A tool block equal
    to the base file's (the CAD prior) is left alone (None)."""
    base_tool = yaml.safe_load(base.read_text())["tool"]
    if src is None:
        return None, {"action": "kept_base", "file": base.name}
    src = Path(src)
    if not src.is_file():
        raise HandEyeError(f"the tool block source {src} does not exist")
    tool = yaml.safe_load(src.read_text())["tool"]
    info = {"file": src.name, "sha256": sha256_file(src)}
    if tool == base_tool:
        return None, info | {"action": "same_as_base"}
    tool = dict(tool)
    obs = tool.get(TOOL_OBSERVATION_KEY)
    if obs is None:
        return tool, info | {"action": "carried_unchanged",
                             "note": "no camera-frame observation in the source block: its xyz is kept as it is"}
    p = np.asarray(X, dtype=float) @ np.array([float(obs[0]), float(obs[1]), float(obs[2]), 1.0])
    old = [float(v) for v in tool["xyz_m"]]
    new = [round(float(v), 6) for v in p[:3]]
    moved = float(np.linalg.norm(np.array(new) - np.array(old)) * 1000)
    tool["xyz_m"] = new
    tool["provenance"] = "handeye_remapped"
    tool["remap"] = {"from_file": src.name, "from_sha256": sha256_file(src), "previous_xyz_m": old,
                     "moved_mm": round(moved, 2),
                     "how": f"{TOOL_OBSERVATION_KEY} mapped through the hand-eye T_gripper_link_camera_color_optical_frame"}
    return tool, info | {"action": "remapped", "previous_xyz_m": old, "xyz_m": new, "moved_mm": round(moved, 2)}


def write_end_effector_yaml(out: Path, base: Path, X: np.ndarray, *, uncertainty: dict, source: str,
                            handeye: dict, tool_block: dict | None = None) -> dict:
    """Write `out`: the text of `base` (end_effector.yaml) with only its wrist_camera block replaced by the
    measured camera_link pose. Checked before returning: every other top-level value is identical to the base
    file's, and kinematics.load_end_effector(out) gives back X through the nominal optical transform."""
    base_text = base.read_text()
    base_doc = yaml.safe_load(base_text)
    old = base_doc["wrist_camera"]
    xyz, rpy, T_cl = camera_link_xyz_rpy(X)
    axis = X[:3, 2]
    block = {"wrist_camera": {
        "model": old["model"], "frame": old["frame"],
        "xyz_m": [round(v, 6) for v in xyz], "rpy_rad": [round(v, 7) for v in rpy],
        "value_status": "measured", "provenance": "handeye_charuco", "mount": old["mount"], "source": source,
        "uncertainty": {"position_sigma_m": round(float(uncertainty["position_sigma_m"]), 6),
                        "rotation_sigma_rad": round(float(uncertainty["rotation_sigma_rad"]), 6),
                        "source": str(uncertainty["source"])},
        "assumptions": [
            "Kinematic model = presentation/sim/reBot_B601_DM_with_gripper.urdf (vendor link lengths, not measured); "
            "its errors and the joint zero offsets are absorbed into this transform for the calibrated workspace only.",
            "Joint angles are the motor encoders' as demo_move.py --state-file publishes them (J1 relative to its "
            "reference); gear backlash and link flex are not seen.",
            "camera_link -> camera_color_optical_frame is the fixed nominal D405 transform (xyz 0 0 0, rpy -pi/2 0 "
            "-pi/2); the solved quantity is the colour optical frame, camera_link is derived from it."],
        "derived": {"optical_axis_in_parent": [round(float(v), 4) for v in axis], "handeye": handeye}}}
    text = yaml.safe_dump(block, sort_keys=False, default_flow_style=None, width=110, allow_unicode=True)
    lines = base_text.splitlines()
    s, e = _block_span(lines, "wrist_camera")
    lines = lines[:s] + text.rstrip("\n").splitlines() + lines[e:]
    changed = {"wrist_camera"}
    if tool_block is not None:
        ts, te = _block_span(lines, "tool")
        ttext = yaml.safe_dump({"tool": tool_block}, sort_keys=False, default_flow_style=None, width=110,
                               allow_unicode=True)
        lines = lines[:ts] + ttext.rstrip("\n").splitlines() + lines[te:]
        changed.add("tool")
    head = [f"# GENERATED by crackvision.handeye {_utc_iso()} from {base.name} (sha256 {sha256_file(base)[:16]}...):",
            "# the wrist_camera block is the hand-eye calibration (value_status: measured)"
            + ("; the tool block is carried from the end-effector in force (see its provenance / remap)" if tool_block
               is not None else "") + ".",
            "# Every other line is a copy of the base file (collision proxies, padding). Not hand-edited.",
            "# Selecting this file instead of end_effector.yaml is a separate, deliberate step (it is not automatic)."]
    new_text = "\n".join(head + lines) + "\n"
    new_doc = yaml.safe_load(new_text)
    for k in base_doc:
        if k not in changed and new_doc.get(k) != base_doc[k]:
            raise HandEyeError(f"internal: the generated end-effector file changed '{k}'")
    if tool_block is not None and new_doc.get("tool") != tool_block:
        raise HandEyeError("internal: the tool block did not round-trip through the generated file")
    out.parent.mkdir(parents=True, exist_ok=True)
    tmp = out.with_name(out.name + ".tmp")
    tmp.write_text(new_text)
    try:
        ee = kinematics.load_end_effector(tmp)
        back = np.asarray(ee.T_gripper_link_camera_link, dtype=float) @ nominal_T_camera_link_optical()
        d_m, d_rad = transform_difference(back, X)
        tip = np.asarray(ee.T_gripper_link_tool_tip, dtype=float)[:3, 3]
        want = np.asarray((tool_block or base_doc["tool"])["xyz_m"], dtype=float)
        if float(np.abs(tip - want).max()) > 1e-9:
            raise HandEyeError("internal: the written file's tool tip does not load back")
        if ee.wrist_camera_value_status != "measured" or d_m > 2e-6 or d_rad > 2e-6:
            raise HandEyeError(f"internal: the written file does not load back to the solved transform "
                               f"({d_m * 1e6:.1f} um, {d_rad * 1e6:.1f} urad)")
    except Exception:
        tmp.unlink(missing_ok=True)
        raise
    tmp.replace(out)
    return {"path": str(out), "sha256": sha256_file(out), "xyz_m": block["wrist_camera"]["xyz_m"],
            "tool_xyz_m": [float(v) for v in (tool_block or base_doc["tool"])["xyz_m"]],
            "rpy_rad": block["wrist_camera"]["rpy_rad"], "roundtrip_um": d_m * 1e6, "roundtrip_urad": d_rad * 1e6}


# ---- JSON report ---------------------------------------------------------------------------------------------------

def _jsonable(o: Any) -> Any:
    if isinstance(o, dict):
        return {str(k): _jsonable(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_jsonable(v) for v in o]
    if isinstance(o, np.ndarray):
        return [_jsonable(v) for v in o.tolist()]
    if isinstance(o, (np.floating, float)):
        return None if not math.isfinite(float(o)) else round(float(o), 9)
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, (np.bool_,)):
        return bool(o)
    if isinstance(o, Path):
        return str(o)
    return o


def transform_doc(T: np.ndarray) -> dict:
    xyz, quat = kinematics.transform_to_xyz_quat(T)
    return {"matrix": np.asarray(T).round(9).tolist(), "xyz_m": [round(v, 7) for v in xyz],
            "quat_xyzw": [round(v, 9) for v in quat]}


def method_summary(entry: dict, X_cad: np.ndarray) -> dict:
    if "X" not in entry:
        return {"failed": entry["failed"]}
    bb = entry["board"]
    return {"T_gripper_link_camera_color_optical_frame": transform_doc(entry["X"]), "backend": entry["info"],
            "axxb": entry["axxb"], "board_corner_spread_mm": bb["corner_spread_mm"],
            "vs_cad": compare_to_cad(entry["X"], X_cad)}


def board_plane_check(T_base_board: np.ndarray, board: Board) -> dict:
    """Where the solve puts the board in base_link: its centre, and how level it lies. The table top is z = 0 in
    base_link, so a flat board on the table must come out near z = 0 and level; this needs no extra data."""
    w, h = board.size_m
    c = apply_T(T_base_board, np.array([[w / 2, h / 2, 0.0]]))[0]
    n = -T_base_board[:3, 2]                                 # the printed face looks along board -z
    tilt = math.degrees(math.acos(max(-1.0, min(1.0, float(n[2])))))
    yaw = math.degrees(math.atan2(T_base_board[1, 0], T_base_board[0, 0]))
    return {"centre_m": [round(float(v), 5) for v in c], "tilt_from_level_deg": round(tilt, 3),
            "x_axis_yaw_deg": round(yaw, 2), "corner_z_m": [round(float(v), 5) for v in
                                                           apply_T(T_base_board, board.outline_m())[:, 2]]}


def build_report(res: dict, board: Board, scale: dict, X_cad: np.ndarray, session: str) -> dict:
    X = res["X"]
    bb = res["board"]
    ref = dict(res["refinement"])
    ref["candidates"] = {h: ({k: (transform_doc(v) if k in ("X", "T_base_board") else v) for k, v in c.items()})
                         for h, c in ref.get("candidates", {}).items()}
    rms_px = [res["views"][p]["reprojection_rms_px"] for p in res["inliers"]]
    xyz, rpy, T_cl = camera_link_xyz_rpy(X)
    return _jsonable({
        "schema": REPORT_SCHEMA, "session": session, "created_utc": _utc_iso(),
        "board": {"description": board.describe(), "sha256": board.sha256, "file": board.path} | scale,
        "views": res["views"], "n_captured": res["n_captured"], "n_passed_gates": res["n_gated"],
        "n_used": len(res["inliers"]), "used": res["inliers"], "rejected_outliers": res["rejected"],
        "outlier_threshold_mm": res["outlier_threshold_mm"], "pose_set": res["pose_set"],
        "methods": {m: method_summary(res["methods"][m], X_cad) for m in METHODS},
        "cross_method": cross_method(res["methods"]),
        "chosen": {"method": res["chosen_method"], "final": res["final"],
                   "why": ("lowest rms spread of the board corners in base_link over the used views (each view "
                           "places the board through FK, the transform and PnP; a correct transform makes them "
                           "coincide)" + (f"; then the {res['refinement']['chosen']} refinement, which lowered the "
                                          "held-out (cross-validated) corner error" if res["refinement"].get("helped")
                                          else "; no refinement lowered the held-out (cross-validated) corner error, so "
                                          "none was used" if res["refinement"].get("run") else ""))},
        "refinement": ref,
        "result": {"T_gripper_link_camera_color_optical_frame": transform_doc(X),
                   "T_gripper_link_camera_link": transform_doc(T_cl), "camera_link_xyz_m": xyz,
                   "camera_link_rpy_rad": rpy, "axxb": res["axxb"], "board_corner_spread_mm": bb["corner_spread_mm"],
                   "reprojection_rms_px": _stats(rms_px), "vs_cad": compare_to_cad(X, X_cad),
                   "board_in_base": board_plane_check(bb["T_base_board"], board),
                   "T_base_link_board": transform_doc(bb["T_base_board"])},
        "plan_md": {"layer1_reprojection_rms_px_limit": PLAN_REPROJ_RMS_PX,
                    "layer1_views_over_limit": [p for p, s in res["views"].items()
                                                if s["reprojection_rms_px"] is not None
                                                and s["reprojection_rms_px"] > PLAN_REPROJ_RMS_PX]}})


APPROACH_DEADBAND_RAD = 0.01        # a joint that moved less than this into a stop has no approach direction
APPROACH_FLAG_MM = 0.5               # a sign-dependent residual this large (with >= 4 views each side) is worth a look


def approach_signs(sdir: Path) -> dict:
    """{pose_id: {"sign": [6 x -1/0/+1], "delta_rad": [6]}}: the direction each joint moved INTO each captured stop,
    from the batch files the capture played (data/handeye/SESSION/plan/*.json, later files win: a redo). The first
    stop of a file is reached by the runner's approach from the fold (q = 0)."""
    out: dict = {}
    files = sorted((p for p in (Path(sdir) / "plan").rglob("*.json") if not p.name.endswith("_manifest.json")),
                   key=lambda p: p.stat().st_mtime)              # incl. plan/played/: earlier rounds, older first
    for f in files:
        try:
            stops = json.loads(f.read_text())["handeye"]["stops"]
        except (OSError, json.JSONDecodeError, KeyError, TypeError):
            continue
        prev = np.zeros(6)
        for st in stops:
            q = np.asarray(st["q_rad"], float)
            d = q - prev
            out[st["pose_id"]] = {"sign": [0 if abs(v) < APPROACH_DEADBAND_RAD else int(np.sign(v)) for v in d],
                                  "delta_rad": [round(float(v), 4) for v in d], "file": f.name}
            prev = q
    return out


def approach_split(signs: dict, views: dict) -> dict:
    """The ISO 230-2 'reversal' screen for the hand-eye data: per joint, the mean board residual of the views whose
    joint arrived moving + against those arriving moving -. Backlash the encoders cannot see would show up as a
    difference. One transit moves several joints at once, so this screens, it does not attribute."""
    out: dict = {}
    for j in range(6):
        plus = [v["board_residual_mm"] for pid, v in views.items() if v.get("used") and v.get("board_residual_mm") is not None
                and pid in signs and signs[pid]["sign"][j] > 0]
        minus = [v["board_residual_mm"] for pid, v in views.items() if v.get("used") and v.get("board_residual_mm") is not None
                 and pid in signs and signs[pid]["sign"][j] < 0]
        row = {"n_plus": len(plus), "n_minus": len(minus)}
        if plus and minus:
            row |= {"mean_plus_mm": round(float(np.mean(plus)), 3), "mean_minus_mm": round(float(np.mean(minus)), 3),
                    "diff_mm": round(float(np.mean(plus) - np.mean(minus)), 3)}
            row["flag"] = bool(abs(row["diff_mm"]) > APPROACH_FLAG_MM and len(plus) >= 4 and len(minus) >= 4)
        out[f"j{j + 1}"] = row
    return out


def print_report(rep: dict, out=print) -> None:
    r = rep["result"]
    out(f"hand-eye solve, session {rep['session']}: {rep['n_used']} of {rep['n_captured']} views used "
        f"({rep['board']['description']})")
    for p, s in rep["views"].items():
        if not s["used"]:
            out(f"  view {p} NOT used: {s['reason']}")
    ps = rep["pose_set"]
    rr = ps["relative_rotation_deg"]
    out(f"  gripper rotations between views: {rr['min']:.0f}..{rr['max']:.0f} deg (median {rr['median']:.0f}), axis "
        f"diversity {ps['axis_diversity']:.2f} (0 = all parallel)")
    out("  method       AX=XB rot deg (rms/max)  AX=XB trans mm (rms/max)  board corners in base mm (rms/max)  "
        "vs CAD mm / deg")
    for m in METHODS:
        e = rep["methods"][m]
        if "failed" in e:
            out(f"  {m:<12} FAILED: {e['failed']}")
            continue
        a, b, c = e["axxb"], e["board_corner_spread_mm"], e["vs_cad"]
        out(f"  {m:<12} {a['rotation_deg']['rms']:8.3f} / {a['rotation_deg']['max']:<8.3f}   "
            f"{a['translation_mm']['rms']:8.2f} / {a['translation_mm']['max']:<8.2f}     "
            f"{b['rms']:8.2f} / {b['max']:<8.2f}              {c['translation_mm']:6.1f} / {c['rotation_deg']:.2f}"
            + ("   <- chosen" if m == rep["chosen"]["method"] else ""))
    cm = rep["cross_method"]
    out(f"  methods agree to {cm['max_translation_mm']:.2f} mm / {cm['max_rotation_deg']:.3f} deg at worst "
        f"(PLAN.md layer 2: < {PLAN_METHOD_TRANS_MM} mm, < {PLAN_METHOD_ROT_DEG} deg: "
        f"{'pass' if cm['plan_layer2_pass'] else 'NOT met'})")
    rf = rep["refinement"]
    if rf.get("run"):
        out("  refinement, judged on views left out of the fit (cross-validation):")
        for h, c in rf["candidates"].items():
            out(f"    {h:<13} " + (f"FAILED: {c['error']}" if "error" in c else
                                   f"held-out corner rms {c['heldout_corner_rms_mm']:.2f} mm; on the fitted views "
                                   f"{c['board_spread_rms_mm']:.2f} mm rms / {c['board_spread_max_mm']:.2f} max; "
                                   f"{c['change_from_closed_form_mm']:.2f} mm / {c['change_from_closed_form_deg']:.3f} deg "
                                   "from the closed form") + ("   <- used" if h == rf["chosen"] else ""))
    out(f"  RESULT ({rep['chosen']['final']}): AX=XB {r['axxb']['rotation_deg']['rms']:.3f} deg / "
        f"{r['axxb']['translation_mm']['rms']:.2f} mm rms; board corners in base: mean "
        f"{r['board_corner_spread_mm']['mean']:.2f} mm, max {r['board_corner_spread_mm']['max']:.2f} mm; "
        f"reprojection {r['reprojection_rms_px']['mean']:.2f} px")
    c = r["vs_cad"]
    out(f"  camera_link in gripper_link: xyz {np.round(r['camera_link_xyz_m'], 4).tolist()} m, rpy "
        f"{np.round(r['camera_link_rpy_rad'], 4).tolist()} rad")
    out(f"  difference from the CAD mount: {c['translation_mm_gripper_xyz']} mm (gripper x, y, z) = "
        f"{c['translation_mm']:.1f} mm, rotation {c['rotation_deg']:.2f} deg"
        + (f"  ** beyond ADR-014's {CAD_FLAG_MM:g} mm / {CAD_FLAG_DEG:g} deg flag: check the mount side and seating **"
           if c["beyond_adr014_flag"] else ""))
    b = r["board_in_base"]
    out(f"  the board comes out at {b['centre_m']} m in base_link, {b['tilt_from_level_deg']:.2f} deg from level "
        "(a flat board on the table should be near z = 0 and level)")


# ---- CLI -----------------------------------------------------------------------------------------------------------

def _resolve_board(cfg: Config, args: argparse.Namespace) -> Path:
    if getattr(args, "board", None):
        return Path(args.board)
    local = cfg.root / "config" / "calibration" / "charuco_board.yaml"
    return local if local.is_file() else DEFAULT_BOARD


def _base_end_effector(cfg: Config) -> Path:
    local = cfg.root / "config" / "robot" / "end_effector.yaml"
    return local if local.is_file() else kinematics.DEFAULT_END_EFFECTOR


def cmd_detect(cfg: Config, args: argparse.Namespace, log: logging.Logger) -> int:
    try:
        board = load_board(_resolve_board(cfg, args))
    except HandEyeError as exc:
        log.error("%s", exc)
        return EXIT_PRECONDITION
    det = detect_board(read_image(Path(args.image)), board)
    print(f"{args.image}: {det.n} of {board.n_corners} ChArUco corners, {det.n_markers} markers")
    return EXIT_OK if det.n >= args.min_corners else EXIT_PRECONDITION


def _uncertainty_from_solve(res: dict) -> dict:
    bb = res["board"]
    pos = float(np.sqrt((bb["per_view_rms_mm"] ** 2).mean())) / 1000
    rot = math.radians(float(np.sqrt((bb["per_view_rot_deg"] ** 2).mean())))
    return {"position_sigma_m": max(pos, 1e-4), "rotation_sigma_rad": max(rot, 1e-4),
            "source": ("solve-set residuals (the views used in the solve, NOT held out): rms over the views of each "
                       "view's board-corner distance / board rotation from the consensus board in base_link. "
                       "scripts/handeye.sh validate replaces this with the held-out residuals (PLAN.md §4 layer 3).")}


def cmd_solve(cfg: Config, args: argparse.Namespace, log: logging.Logger) -> int:
    sdir = session_dir(cfg.root, args.session)
    try:
        board, scale = session_board(sdir, _resolve_board(cfg, args), args.check_square_mm)
        views = load_session(sdir, board, "solve", all_frames=not args.single_frame)
        opts = SolveOptions(min_corners=args.min_corners, max_reproj_px=args.max_reproj_px, min_views=args.min_views,
                            outlier_floor_mm=args.outlier_floor_mm, refine=not args.no_refine, backend=args.backend)
        res = solve_views(views, board, opts)
    except HandEyeError as exc:
        log.error("%s", exc)
        return EXIT_PRECONDITION
    base = _base_end_effector(cfg)
    X_cad = cad_T_gripper_optical(base)
    rep = build_report(res, board, scale, X_cad, args.session)
    rep["synthetic"] = bool(any(v.doc.get("synthetic") for v in views))
    date = args.date or dt.datetime.now(dt.timezone.utc).strftime("%Y%m%d")
    synthetic = any(v.doc.get("synthetic") for v in views)
    if args.out_yaml:
        out_yaml = Path(args.out_yaml)
    elif synthetic:                      # a simulated session never leaves a measured-looking file in config/robot
        out_yaml = sdir / "end_effector.handeye_SYNTHETIC.yaml"
    else:
        out_yaml = cfg.root / "config" / "robot" / f"end_effector.handeye_{date}.yaml"
    if out_yaml.resolve() == base.resolve() or out_yaml.name == "end_effector.yaml":
        log.error("refusing to write %s: end_effector.yaml is never modified by the hand-eye kit", out_yaml)
        return EXIT_USAGE
    if out_yaml.exists() and not args.force:
        try:
            prev = (yaml.safe_load(out_yaml.read_text())["wrist_camera"]["derived"]["handeye"]).get("session")
        except Exception:  # noqa: BLE001 - any unreadable file is "not ours"
            prev = None
        if prev != args.session:
            log.error("%s exists and was not written for session %s (it says %r): pass --out-yaml or --force",
                      out_yaml, args.session, prev)
            return EXIT_PRECONDITION
    try:
        rep["approach_split"] = approach_split(approach_signs(sdir), rep.get("views", {}))
        signs_known = approach_signs(sdir)
        used = [pid for pid, v in rep.get("views", {}).items() if v.get("used")]
        missing = [pid for pid in used if pid not in signs_known]
        if missing:
            print(f"  approach-direction screen: no approach record for {len(missing)} used view(s) {missing[:6]}")
        rows = [(j, r) for j, r in rep["approach_split"].items() if "diff_mm" in r]
        if rows:
            j, r = max(rows, key=lambda x: abs(x[1]["diff_mm"]))
            flagged = [j2 for j2, r2 in rows if r2.get("flag")]
            print(f"  approach-direction screen (backlash): largest split {j}: + {r['mean_plus_mm']:.2f} mm (n {r['n_plus']}) "
                  f"vs - {r['mean_minus_mm']:.2f} mm (n {r['n_minus']})"
                  + (f"  ** {', '.join(flagged)} differ by > {APPROACH_FLAG_MM} mm: look at backlash **" if flagged else ""))
    except Exception as exc:  # noqa: BLE001 - a screen, never a reason to lose the solve
        log.warning("approach-direction screen skipped: %s", exc)
    print_report(rep)
    if not scale["measured"]:
        print("  NOTE the check square was not measured (--check-square-mm): the board is taken as printed exactly "
              "at 100 %. A 0.5 % print-scale error moves the camera about 1.5 mm along its optical axis.")
    if args.dry_run:
        log.info("dry-run: would write %s and %s", sdir / "handeye_report.json", out_yaml)
        return EXIT_OK
    r = rep["result"]
    try:
        tsrc = tool_source_path(cfg, getattr(args, "tool_from", None))
        tool_block, tool_info = carried_tool_block(tsrc, base, res["X"])
    except (HandEyeError, kinematics.KinematicsError, OSError, KeyError) as exc:
        log.error("the tool block to carry: %s (pass --tool-from cad to keep the CAD tool block)", exc)
        return EXIT_PRECONDITION
    if tsrc is not None and tsrc.resolve() != base.resolve():
        try:
            vs_force = compare_to_cad(res["X"], cad_T_gripper_optical(tsrc))
            rep["result"]["vs_in_force"] = {"file": tsrc.name} | vs_force
            print(f"  difference from the end-effector in force ({tsrc.name}): {vs_force['translation_mm']:.1f} mm, "
                  f"{vs_force['rotation_deg']:.2f} deg")
        except (kinematics.KinematicsError, OSError, KeyError) as exc:
            log.warning("could not compare with %s: %s", tsrc, exc)
    if tool_info["action"] == "remapped":
        print(f"  tool tip: the fingertip seen by the camera ({tool_info['file']}) re-mapped through the new transform: "
              f"{tool_info['previous_xyz_m']} -> {tool_info['xyz_m']} m in gripper_link (moved {tool_info['moved_mm']:.1f} mm)")
    elif tool_info["action"] == "carried_unchanged":
        print(f"  tool tip: carried unchanged from {tool_info['file']} (it records no camera-frame observation)")
    else:
        print(f"  tool tip: the base file's ({base.name})")
    handeye_meta = {
        "schema": "crackvision.handeye_result/1", "session": args.session, "solved_utc": rep["created_utc"],
        "method": rep["chosen"]["final"], "views_used": rep["n_used"], "views_captured": rep["n_captured"],
        "board_sha256": board.sha256, "print_scale": scale["print_scale"], "check_square_measured": scale["measured"],
        "T_gripper_link_camera_color_optical_frame": np.asarray(res["X"]).round(8).tolist(),
        "residuals": {"axxb_rotation_deg_rms": round(r["axxb"]["rotation_deg"]["rms"], 4),
                      "axxb_translation_mm_rms": round(r["axxb"]["translation_mm"]["rms"], 3),
                      "board_corner_spread_mm_mean": round(r["board_corner_spread_mm"]["mean"], 3),
                      "board_corner_spread_mm_max": round(r["board_corner_spread_mm"]["max"], 3),
                      "reprojection_rms_px_mean": round(r["reprojection_rms_px"]["mean"], 3)},
        "cad_prior": {"file": base.name, "sha256": sha256_file(base), "difference": r["vs_cad"]},
        "report": (sdir / "handeye_report.json").relative_to(cfg.root).as_posix()
        if (sdir / "handeye_report.json").is_relative_to(cfg.root) else str(sdir / "handeye_report.json"),
        "tool": tool_info,
        "validation": {"status": "not_run"}} | ({"synthetic": True} if synthetic else {})
    source = (("SYNTHETIC SESSION (simulated camera and arm; not a measurement of the real mount). " if synthetic else "")
              + f"Eye-in-hand hand-eye calibration, session {args.session}, solved {rep['created_utc']} by "
              f"crackvision.handeye: {rep['n_used']} of {rep['n_captured']} still views of a ChArUco board "
              f"({board.describe()}), gripper poses from FK of the measured joint angles, board poses from PnP, "
              f"AX = XB by {rep['chosen']['final']}. Residuals: AX=XB {r['axxb']['rotation_deg']['rms']:.3f} deg / "
              f"{r['axxb']['translation_mm']['rms']:.2f} mm rms, board corners in base_link mean "
              f"{r['board_corner_spread_mm']['mean']:.2f} mm / max {r['board_corner_spread_mm']['max']:.2f} mm. "
              f"Differs from the CAD prior by {r['vs_cad']['translation_mm']:.1f} mm / {r['vs_cad']['rotation_deg']:.2f} deg. "
              f"Report: data/handeye/{args.session}/handeye_report.json.")
    try:
        written = write_end_effector_yaml(out_yaml, base, res["X"], uncertainty=_uncertainty_from_solve(res),
                                          source=source, handeye=handeye_meta, tool_block=tool_block)
    except (HandEyeError, kinematics.KinematicsError, OSError) as exc:
        log.error("could not write %s: %s", out_yaml, exc)
        return EXIT_RUNTIME
    rep["outputs"] = {"end_effector_yaml": written, "base_end_effector": {"path": str(base), "sha256": sha256_file(base)}}
    (sdir / "handeye_report.json").write_text(json.dumps(rep, indent=1) + "\n")
    print(f"  wrote {out_yaml} (wrist_camera measured; tool {tool_info['action']}; end_effector.yaml untouched)\n"
          f"  report {sdir / 'handeye_report.json'}")
    print(f"next: scripts/handeye.sh validate {args.session}")
    return EXIT_OK


def validation_numbers(views: Sequence[View], board: Board, X: np.ndarray, T_base_board_ref: np.ndarray | None) -> dict:
    """Held-out views under a transform X: where each view puts every board corner in base_link, the spread of each
    corner across the views (distance from the corner's mean), and each view against the solve's board."""
    corners = board.corners_m()
    P = np.array([apply_T(v.T_base_gripper @ X @ v.Hc, corners) for v in views])
    mean = P.mean(axis=0)
    dist = np.linalg.norm(P - mean[None], axis=2) * 1000
    pair = max((float(np.linalg.norm(P[i] - P[j], axis=1).max()) * 1000
                for i in range(len(P)) for j in range(i + 1, len(P))), default=0.0)
    out = {"corner_spread_mm": _stats(dist.ravel()), "max_pairwise_corner_distance_mm": pair,
           "per_view_rms_mm": {v.pose_id: float(np.sqrt((d ** 2).mean())) for v, d in zip(views, dist)}}
    if T_base_board_ref is not None:
        ref = apply_T(T_base_board_ref, corners)
        dev = np.linalg.norm(P - ref[None], axis=2) * 1000
        rot = [math.degrees(rot_angle_rad(T_base_board_ref[:3, :3].T @ (v.T_base_gripper @ X @ v.Hc)[:3, :3]))
               for v in views]
        out["vs_solve_board"] = {"position_mm": _stats(dev.ravel()), "rotation_deg": _stats(rot),
                                 "per_view_position_rms_mm": {v.pose_id: float(np.sqrt((d ** 2).mean()))
                                                              for v, d in zip(views, dev)},
                                 "per_view_rotation_deg": {v.pose_id: float(r) for v, r in zip(views, rot)}}
    return out


def cmd_validate(cfg: Config, args: argparse.Namespace, log: logging.Logger) -> int:
    sdir = session_dir(cfg.root, args.session)
    rep_path = sdir / "handeye_report.json"
    try:
        rep = json.loads(rep_path.read_text())
    except (OSError, json.JSONDecodeError) as exc:
        log.error("no solve report %s (%s): run scripts/handeye.sh solve %s first", rep_path, exc, args.session)
        return EXIT_PRECONDITION
    try:
        board, scale = session_board(sdir, _resolve_board(cfg, args), None)
        views = load_session(sdir, board, "validation", all_frames=not args.single_frame)
    except HandEyeError as exc:
        log.error("%s", exc)
        return EXIT_PRECONDITION
    good, skipped = [], {}
    for v in views:
        if v.pose is None or v.detection.n < args.min_corners:
            skipped[v.pose_id] = f"{v.detection.n} corners" + ("" if v.pose is not None else ", no board pose")
        elif v.pose.rms_px > args.max_reproj_px:
            skipped[v.pose_id] = f"reprojection rms {v.pose.rms_px:.2f} px > {args.max_reproj_px:g}"
        else:
            good.append(v)
    if len(good) < 2:
        log.error("only %d usable validation view(s) (%s): capture them again (scripts/handeye.sh validate %s)",
                  len(good), skipped, args.session)
        return EXIT_PRECONDITION
    X = np.array(rep["result"]["T_gripper_link_camera_color_optical_frame"]["matrix"])
    T_bb = np.array(rep["result"]["T_base_link_board"]["matrix"])
    X_cad = cad_T_gripper_optical(_base_end_effector(cfg))
    new = validation_numbers(good, board, X, T_bb)
    cad = validation_numbers(good, board, X_cad, None)
    in_force, in_force_path = None, None
    try:
        in_force_path = kinematics.end_effector_path(cfg.root)
        ypath0 = Path((rep.get("outputs") or {}).get("end_effector_yaml", {}).get("path", ""))
        if in_force_path.resolve() not in (_base_end_effector(cfg).resolve(), ypath0.resolve() if ypath0.name else None):
            in_force = validation_numbers(good, board, cad_T_gripper_optical(in_force_path), None)
    except (kinematics.KinematicsError, OSError, KeyError) as exc:
        log.warning("no comparison with the end-effector in force: %s", exc)
    worst = new["corner_spread_mm"]["max"]
    ok = worst <= args.threshold_mm
    vs = new["vs_solve_board"]
    plan3 = bool(vs["position_mm"]["rms"] < PLAN_HELDOUT_POS_MM and vs["rotation_deg"]["max"] < PLAN_HELDOUT_ROT_DEG)
    sigma_pos = max(vs["position_mm"]["rms"] / 1000, 1e-4)
    sigma_rot = max(math.radians(vs["rotation_deg"]["rms"]), 1e-4)
    out = {"schema": VALIDATION_SCHEMA, "session": args.session, "created_utc": _utc_iso(),
           "views_used": [v.pose_id for v in good], "views_skipped": skipped, "board": scale,
           "threshold_mm": args.threshold_mm, "pass": bool(ok), "new_transform": new, "cad_transform": cad,
           "in_force_transform": ({"file": in_force_path.name} | in_force) if in_force is not None else None,
           "plan_layer3": {"position_rms_mm": vs["position_mm"]["rms"], "rotation_max_deg": vs["rotation_deg"]["max"],
                           "limits": {"position_mm": PLAN_HELDOUT_POS_MM, "rotation_deg": PLAN_HELDOUT_ROT_DEG},
                           "pass": plan3},
           "uncertainty": {"position_sigma_m": sigma_pos, "rotation_sigma_rad": sigma_rot}}
    print(f"hand-eye validation, session {args.session}: {len(good)} held-out views ({', '.join(v.pose_id for v in good)})"
          + (f"; skipped {skipped}" if skipped else ""))
    print("  each board corner lifted to base_link through FK + transform + PnP; spread of a corner across the views:")
    print(f"    new transform : mean {new['corner_spread_mm']['mean']:.2f} mm, max {new['corner_spread_mm']['max']:.2f} mm "
          f"(largest corner-to-corner distance between two views {new['max_pairwise_corner_distance_mm']:.2f} mm)")
    print(f"    CAD transform : mean {cad['corner_spread_mm']['mean']:.2f} mm, max {cad['corner_spread_mm']['max']:.2f} mm "
          f"(largest {cad['max_pairwise_corner_distance_mm']:.2f} mm)")
    if in_force is not None:
        print(f"    in force now  : mean {in_force['corner_spread_mm']['mean']:.2f} mm, max "
              f"{in_force['corner_spread_mm']['max']:.2f} mm ({in_force_path.name})")
    print(f"  against the board the solve found: position rms {vs['position_mm']['rms']:.2f} mm (max "
          f"{vs['position_mm']['max']:.2f}), rotation max {vs['rotation_deg']['max']:.3f} deg "
          f"(PLAN.md layer 3: < {PLAN_HELDOUT_POS_MM:g} mm, < {PLAN_HELDOUT_ROT_DEG:g} deg: {'pass' if plan3 else 'NOT met'})")
    print(f"  {'PASS' if ok else 'FAIL'}: max corner spread {worst:.2f} mm {'<=' if ok else '>'} {args.threshold_mm:g} mm")
    if args.dry_run:
        return EXIT_OK if ok else EXIT_RUNTIME
    (sdir / "validation_report.json").write_text(json.dumps(_jsonable(out), indent=1) + "\n")
    ypath = Path((rep.get("outputs") or {}).get("end_effector_yaml", {}).get("path", ""))
    if ypath.is_file() and not args.keep_yaml:
        try:
            ydoc = yaml.safe_load(ypath.read_text())
            meta = dict(ydoc["wrist_camera"]["derived"]["handeye"])
            meta["validation"] = {"status": "passed" if ok else "failed", "validated_utc": out["created_utc"],
                                  "views": out["views_used"], "threshold_mm": args.threshold_mm,
                                  "corner_spread_mm_mean": round(new["corner_spread_mm"]["mean"], 3),
                                  "corner_spread_mm_max": round(worst, 3),
                                  "cad_corner_spread_mm_max": round(cad["corner_spread_mm"]["max"], 3),
                                  "plan_layer3_pass": plan3}
            unc = {"position_sigma_m": sigma_pos, "rotation_sigma_rad": sigma_rot,
                   "source": (f"held-out validation, session {args.session}, {len(good)} views not used in the solve: "
                              "rms of the board-corner position / board rotation against the solve's board in "
                              "base_link (PLAN.md §4 layer 3)")}
            base_ee = _base_end_effector(cfg)
            keep_tool = ydoc["tool"] if ydoc["tool"] != yaml.safe_load(base_ee.read_text())["tool"] else None
            write_end_effector_yaml(ypath, base_ee, X, uncertainty=unc,
                                    source=ydoc["wrist_camera"]["source"], handeye=meta, tool_block=keep_tool)
            print(f"  {ypath.name}: uncertainty set from the held-out residuals ({sigma_pos * 1000:.2f} mm, "
                  f"{math.degrees(sigma_rot):.3f} deg), validation {'passed' if ok else 'FAILED'} recorded")
        except (HandEyeError, kinematics.KinematicsError, OSError, KeyError, TypeError) as exc:
            log.error("could not update %s: %s", ypath, exc)
            return EXIT_RUNTIME
    print(f"  report {sdir / 'validation_report.json'}")
    return EXIT_OK if ok else EXIT_RUNTIME


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="handeye", description=__doc__.split("\n\n")[0],
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    add_common_args(p)
    sub = p.add_subparsers(dest="cmd", required=True)
    d = sub.add_parser("detect", help="count the ChArUco corners in one image")
    d.add_argument("--image", required=True, type=Path)
    d.add_argument("--board", type=Path, default=None)
    d.add_argument("--min-corners", type=int, default=12)
    s = sub.add_parser("solve", help="solve the hand-eye transform of a captured session")
    v = sub.add_parser("validate", help="held-out poses: corner spread in base_link, new transform vs CAD")
    for sp in (s, v):
        sp.add_argument("--session", required=True)
        sp.add_argument("--board", type=Path, default=None, help="default config/calibration/charuco_board.yaml")
        sp.add_argument("--min-corners", type=int, default=12, help="fewest ChArUco corners for a view to count")
        sp.add_argument("--max-reproj-px", type=float, default=PLAN_REPROJ_RMS_PX,
                        help="largest PnP reprojection rms for a view to count (PLAN.md layer 1)")
        sp.add_argument("--single-frame", action="store_true", help="use only the sharpest frame of each burst")
    s.add_argument("--check-square-mm", type=float, default=None,
                   help="the printed 50 mm check square as measured with calipers (scales the board)")
    s.add_argument("--min-views", type=int, default=10, help="outlier rejection never goes below this many views")
    s.add_argument("--outlier-floor-mm", type=float, default=2.0,
                   help="a view is never rejected for a board residual below this")
    s.add_argument("--no-refine", action="store_true", help="skip the reprojection refinement")
    s.add_argument("--backend", choices=("auto", "numpy", "opencv"), default="auto")
    s.add_argument("--out-yaml", type=Path, default=None,
                   help="default config/robot/end_effector.handeye_<UTCdate>.yaml")
    s.add_argument("--date", default=None, help="UTC date for the file name (YYYYMMDD)")
    s.add_argument("--force", action="store_true", help="overwrite an output file written for another session")
    s.add_argument("--tool-from", default=None,
                   help="end-effector file whose tool block the result carries (re-mapped through the new camera "
                        "transform when it records the fingertip as the camera saw it); default: the file in force; "
                        "'cad' = the base file's tool block")
    v.add_argument("--threshold-mm", type=float, default=3.0, help="pass if the max corner spread is at most this")
    v.add_argument("--keep-yaml", action="store_true", help="do not write the held-out uncertainty into the yaml")
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        cfg = load_config(path=args.config, root=args.root)
    except ConfigError as exc:
        print(f"handeye: {exc}", file=sys.stderr)
        return EXIT_USAGE
    log = setup_logging("handeye", cfg, verbose=args.verbose, quiet=args.quiet)
    return {"detect": cmd_detect, "solve": cmd_solve, "validate": cmd_validate}[args.cmd](cfg, args, log)


if __name__ == "__main__":
    raise SystemExit(main())
