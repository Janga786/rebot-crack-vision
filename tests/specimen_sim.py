"""tests/specimen_sim.py — a synthetic top-down D405 capture of a specimen, in exactly the files `snap` saves.

Ideal pinhole, no occlusion, no stereo matcher: it exercises registration and bookkeeping, and says nothing about how
the real D405 behaves in a crack.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
from PIL import Image

from crackvision import geometry, naming
from crackvision.recording import _write_depth_png

SCALE = 0.0001
INTR = {"width": 1280, "height": 720, "fx": 654.0, "fy": 654.0, "ppx": 640.0, "ppy": 360.0, "model": "none",
        "coeffs": [0.0] * 5}


def look_at_plate(sp, distance_m: float, yaw_deg: float = 0.0, tilt_deg: float = 0.0, offset_mm=(0.0, 0.0)):
    """R, t (p_cam = R p_plate + t, metres): camera over the plate centre, plate +z toward the camera."""
    a, b = np.radians(yaw_deg), np.radians(tilt_deg)
    Rz = np.array([[np.cos(a), -np.sin(a), 0], [np.sin(a), np.cos(a), 0], [0, 0, 1]])
    Rx = np.array([[1, 0, 0], [0, np.cos(b), -np.sin(b)], [0, np.sin(b), np.cos(b)]])
    flip = np.diag([1.0, -1.0, -1.0])            # plate y up in the image, +z toward the camera
    R = Rx @ flip @ Rz
    centre = np.array([sp.cfg.length_mm / 2 + offset_mm[0], sp.cfg.width_mm / 2 + offset_mm[1], 0.0]) * 1e-3
    return R, np.array([0.0, 0.0, distance_m]) - R @ centre


def render(sp, R, t, seed: int = 0, depth_noise_m: float = 0.0, flat_color: bool = False):
    """(rgb, depth_u16) of the specimen on a table one plate thickness below."""
    from generate import sample_nodes

    cfg = sp.cfg
    intr = geometry.Intrinsics.from_stream_dict({"width": INTR["width"], "height": INTR["height"], "intrinsics": INTR})
    rr, cc = np.indices((intr.height, intr.width))
    rays = geometry.deproject_pixels(intr, rr, cc, 1.0)
    n = R[:, 2]

    def hit(z_mm):
        s = (n @ t + np.asarray(z_mm) * 1e-3) / (rays @ n)
        plate = (rays * s[..., None] - t) @ R * 1000
        return s, plate[..., 0], plate[..., 1]

    _, x, y = hit(0.0)
    z = np.zeros(x.shape)
    for _ in range(4):
        cx, cy = np.clip(x, 0, cfg.length_mm), np.clip(y, 0, cfg.width_mm)
        z = sample_nodes(sp.z, cx, cy, cfg.grid_mm)
        _, x, y = hit(z)
    on_plate = (x >= 0) & (x <= cfg.length_mm) & (y >= 0) & (y <= cfg.width_mm)
    z = np.where(on_plate, z, -cfg.thickness_mm)
    s, x, y = hit(z)

    gy, gx = np.gradient(sp.z, cfg.grid_mm)
    cx, cy = np.clip(x, 0, cfg.length_mm), np.clip(y, 0, cfg.width_mm)
    shade = np.clip(0.8 + 0.25 * (sample_nodes(gy, cx, cy, cfg.grid_mm) - sample_nodes(gx, cx, cy, cfg.grid_mm)), 0.3, 1.2)
    albedo = np.full(z.shape, 200.0) if cfg.single_color else np.where(z < -cfg.color_change_depth_mm, 42.0, 200.0)
    if flat_color:
        albedo, shade = np.full(z.shape, 200.0), np.ones(z.shape)
    gray = np.where(on_plate, albedo * shade, 90.0)
    rgb = np.clip(np.stack([gray] * 3, axis=2), 0, 255).astype(np.uint8)

    rng = np.random.default_rng(seed)
    depth_m = s + (rng.normal(0, depth_noise_m, s.shape) if depth_noise_m else 0.0)
    return rgb, np.clip(np.round(depth_m / SCALE), 0, 65535).astype(np.uint16)


def plate_mask_in_image(sp, R, t):
    """The true mask as seen in this view (the 'perfect model' prediction)."""
    from generate import mask_shape, xy_to_pixel

    intr = geometry.Intrinsics.from_stream_dict({"width": INTR["width"], "height": INTR["height"], "intrinsics": INTR})
    rr, cc = np.indices((intr.height, intr.width))
    rays = geometry.deproject_pixels(intr, rr, cc, 1.0)
    n = R[:, 2]
    s = (n @ t) / (rays @ n)
    plate = (rays * s[..., None] - t) @ R * 1000
    x, y = plate[..., 0], plate[..., 1]
    r, c = xy_to_pixel(sp.cfg, x, y)
    inside = (x >= 0) & (x < sp.cfg.length_mm) & (y >= 0) & (y < sp.cfg.width_mm)
    assert mask_shape(sp.cfg) == sp.mask.shape
    return sp.mask[r, c] & inside


def write_snap(root: Path, case: str, rgb, depth, pred=None) -> None:
    """The on-disk layout of crackvision.camera_pipeline.cmd_snap."""
    case_dir = root / "data" / "camera" / case
    (case_dir / "input").mkdir(parents=True, exist_ok=True)
    Image.fromarray(rgb, mode="RGB").save(case_dir / "input" / f"{case}.png")
    _write_depth_png(depth, case_dir / f"{case}_depth.png")
    info = {"color_intrinsics": INTR, "depth_scale_m_per_unit": SCALE, "aligned_to": "color"}
    (case_dir / "snap.json").write_text(json.dumps({"schema": "crackvision.camera_snap/1", "session_info": info}))
    if pred is not None:
        path = root / naming.prediction_path(case)
        path.parent.mkdir(parents=True, exist_ok=True)
        Image.fromarray(pred.astype(np.uint8), mode="L").save(path)
