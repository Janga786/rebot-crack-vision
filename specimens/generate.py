"""specimens/generate.py — parametric 3D-printable concrete-crack test specimens with exact ground truth.

    ./env.sh python specimens/generate.py                    # crack_01..03, control, calibration
    ./env.sh python specimens/generate.py --batch 5 --seed 7 # crack_01..05 from seeds 7..11
    ./env.sh python specimens/generate.py --name c1 --seed 3 # one crack specimen
    ./env.sh python specimens/generate.py --control          # same texture as crack_01, no crack
    ./env.sh python specimens/generate.py --calibration      # width x depth slot grid
    ./env.sh python specimens/generate.py --single-color     # same geometry, no filament change (name + _single)

Frame (all outputs, mm): origin at the bottom-left corner of the nominal top face, +x along the long edge, +y along
the short edge, +z out of the top face. The nominal top is z = 0, the flat back z = -thickness, so the STL needs no
offset: slicers drop it on the bed and bed Z = z + thickness.

Rasters: heightmap `z[j, i]` is node-based, z at (x, y) = (i, j) * grid_mm. mask.png / depth_gt are image-style,
10 px/mm: pixel (r, c) has its centre at x = (c + 0.5) / 10, y = width - (r + 0.5) / 10, so row 0 is the +y edge.
depth_gt is sampled from the final heightmap, so it cannot disagree with the mesh.
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path

import cv2
import numpy as np
from PIL import Image
from scipy import ndimage
from scipy.spatial import cKDTree

from crackvision.config import ConfigError, add_common_args, load_config
from crackvision.logging_setup import EXIT_OK, EXIT_RUNTIME, EXIT_USAGE, RunSummary, setup_logging

TOOL = "specimens_generate"
SCHEMA = "crackvision.specimen/1"
MAX_STL_MB = 50.0
FIRST_LAYER_MM = 0.20
LAYER_HEIGHTS_MM = (0.12, 0.14, 0.16)
LIGHT_RGB, DARK_RGB = np.array([206.0, 203.0, 196.0]), np.array([42.0, 42.0, 46.0])
SLOT_WIDTHS_MM = (0.6, 1.0, 2.0, 3.0, 5.0)
SLOT_DEPTHS_MM = (2.0, 4.0, 8.0, 12.0)


@dataclass(frozen=True)
class SpecimenConfig:
    length_mm: float = 150.0
    width_mm: float = 100.0
    thickness_mm: float = 15.0
    grid_mm: float = 0.2
    mask_px_per_mm: int = 10
    # surface
    texture_range_mm: float = 0.35          # P1-P99 height range of the fractal noise
    texture_beta: float = 2.0               # power-spectrum slope
    texture_wavelength_mm: tuple[float, float] = (0.8, 12.0)   # below 0.8 mm an FDM nozzle cannot reproduce it
    pit_count: int = 90
    pit_diameter_mm: tuple[float, float] = (0.6, 2.0)
    pit_depth_mm: tuple[float, float] = (0.25, 0.7)
    # crack
    width_max_mm: tuple[float, float] = (4.0, 6.0)
    width_min_mm: float = 0.6
    depth_max_mm: tuple[float, float] = (8.0, 12.0)
    depth_min_mm: float = 2.5               # must clear the colour change so the whole crack prints dark
    floor_min_mm: float = 2.0
    branches: tuple[int, int] = (1, 3)
    spalls: tuple[int, int] = (3, 6)
    spall_radius_mm: tuple[float, float] = (1.2, 3.0)
    spall_depth_mm: tuple[float, float] = (0.3, 0.7)
    # colour: bottom prints dark, the top color_change_depth_mm prints light
    color_change_depth_mm: float = 1.0
    surface_color_margin_mm: float = 0.2    # surface relief stays this far above the change, so no dark speckle
    single_color: bool = False
    # registration
    fiducial_diameter_mm: float = 3.0
    fiducial_depth_mm: float = 2.0
    fiducial_inset_mm: float = 8.0
    fiducial_asymmetry_mm: float = 8.0      # +x,+y corner moved in: a symmetric rectangle is ambiguous by 180 degrees
    fiducial_clearance_mm: float = 6.0      # crack mouth to fiducial centre

    def validate(self) -> None:
        d_top = self.color_change_depth_mm
        if self.length_mm < self.width_mm:
            raise ValueError("length_mm must be the long edge (+x)")
        if self.depth_max_mm[1] > self.thickness_mm - self.floor_min_mm:
            raise ValueError(f"depth {self.depth_max_mm[1]} mm leaves under {self.floor_min_mm} mm of floor")
        if self.depth_min_mm < d_top + 0.5:
            raise ValueError("depth_min_mm must clear the colour change by 0.5 mm or the tips print light")
        if self.pit_depth_mm[1] > d_top - self.surface_color_margin_mm or \
                self.spall_depth_mm[1] > d_top - self.surface_color_margin_mm:
            raise ValueError("pits and spalls must stay above the colour change")
        if self.width_min_mm < 0.6:
            raise ValueError("width_min_mm below the 0.6 mm FDM limit")


@dataclass
class Centerline:
    id: str
    kind: str                # main | branch | slot
    parent: str | None
    xy: np.ndarray           # (N, 2), mm
    width: np.ndarray        # (N,), mm
    depth: np.ndarray        # (N,), mm (nominal; crack.json holds the value read back from the heightmap)
    profile: np.ndarray = field(default_factory=lambda: np.array([]))   # cross-section exponent: 1 = V, large = U


@dataclass
class Specimen:
    name: str
    kind: str                # crack | control | calibration
    seed: int
    cfg: SpecimenConfig
    z: np.ndarray            # node heightmap, mm
    mask: np.ndarray         # bool, image-style raster
    depth_gt: np.ndarray     # float32 mm, image-style raster, 0 outside the mask
    centerlines: list[Centerline]
    fiducials: list[dict]
    spalls: list[dict]
    pits: list[dict]
    slots: list[dict]


# ---- rasters -------------------------------------------------------------------------------------------------

def node_shape(cfg: SpecimenConfig) -> tuple[int, int]:
    return int(round(cfg.width_mm / cfg.grid_mm)) + 1, int(round(cfg.length_mm / cfg.grid_mm)) + 1


def mask_shape(cfg: SpecimenConfig) -> tuple[int, int]:
    return int(round(cfg.width_mm * cfg.mask_px_per_mm)), int(round(cfg.length_mm * cfg.mask_px_per_mm))


def pixel_centres(cfg: SpecimenConfig) -> tuple[np.ndarray, np.ndarray]:
    """(x, y) mm of every mask pixel's centre, shape mask_shape(cfg)."""
    h, w = mask_shape(cfg)
    x = (np.arange(w) + 0.5) / cfg.mask_px_per_mm
    y = cfg.width_mm - (np.arange(h) + 0.5) / cfg.mask_px_per_mm
    return np.meshgrid(x, y)


def xy_to_pixel(cfg: SpecimenConfig, x, y) -> tuple[np.ndarray, np.ndarray]:
    """Inverse of pixel_centres, nearest pixel: (row, col)."""
    h, w = mask_shape(cfg)
    r = np.floor((cfg.width_mm - np.asarray(y)) * cfg.mask_px_per_mm).astype(int)
    c = np.floor(np.asarray(x) * cfg.mask_px_per_mm).astype(int)
    return np.clip(r, 0, h - 1), np.clip(c, 0, w - 1)


def sample_nodes(field_: np.ndarray, x, y, grid_mm: float) -> np.ndarray:
    """Bilinear sample of a node raster at plate (x, y) mm."""
    return ndimage.map_coordinates(field_, [np.asarray(y) / grid_mm, np.asarray(x) / grid_mm], order=1, mode="nearest")


def band_noise(shape: tuple[int, int], grid_mm: float, wavelength_mm: tuple[float, float], beta: float,
               rng: np.random.Generator) -> np.ndarray:
    """Zero-mean, unit-std fractal noise, band-limited to wavelength_mm, via spectral synthesis."""
    fy = np.fft.fftfreq(shape[0], grid_mm)[:, None]
    fx = np.fft.rfftfreq(shape[1], grid_mm)[None, :]
    f = np.hypot(fx, fy)
    f[0, 0] = 1.0
    lo, hi = 1.0 / wavelength_mm[1], 1.0 / wavelength_mm[0]
    amp = f ** (-beta / 2.0) * np.exp(-((f / hi) ** 4)) * (1.0 - np.exp(-((f / lo) ** 4)))
    amp[0, 0] = 0.0
    noise = np.fft.irfft2(np.fft.rfft2(rng.standard_normal(shape)) * amp, s=shape)
    return (noise - noise.mean()) / noise.std()


def stream(seed: int, label: str) -> np.random.Generator:
    """An independent stream per feature, so a crack specimen and its control share texture and pits exactly."""
    return np.random.default_rng([seed, sum(ord(ch) * 31 ** i for i, ch in enumerate(label)) % (2 ** 31)])


# ---- surface -------------------------------------------------------------------------------------------------

def fiducial_positions(cfg: SpecimenConfig) -> list[dict]:
    i, L, W = cfg.fiducial_inset_mm, cfg.length_mm, cfg.width_mm
    pts = [(i, i), (L - i, i), (L - i - cfg.fiducial_asymmetry_mm, W - i), (i, W - i)]
    return [{"id": k, "x_mm": x, "y_mm": y, "diameter_mm": cfg.fiducial_diameter_mm, "depth_mm": cfg.fiducial_depth_mm}
            for k, (x, y) in enumerate(pts)]


def node_xy(cfg: SpecimenConfig) -> tuple[np.ndarray, np.ndarray]:
    ny, nx = node_shape(cfg)
    return np.meshgrid(np.arange(nx) * cfg.grid_mm, np.arange(ny) * cfg.grid_mm)


def base_surface(cfg: SpecimenConfig, seed: int, fiducials: list[dict]) -> tuple[np.ndarray, list[dict]]:
    """Fractal texture + pits, with the texture faded out around each fiducial so its rim stays crisp."""
    shape = node_shape(cfg)
    noise = band_noise(shape, cfg.grid_mm, cfg.texture_wavelength_mm, cfg.texture_beta, stream(seed, "texture"))
    p1, p99 = np.percentile(noise, [1, 99])
    z = (noise - noise.mean()) * cfg.texture_range_mm / (p99 - p1)

    X, Y = node_xy(cfg)
    rng = stream(seed, "pits")
    pits = []
    for _ in range(cfg.pit_count):
        x, y = rng.uniform(1, cfg.length_mm - 1), rng.uniform(1, cfg.width_mm - 1)
        dia, depth = rng.uniform(*cfg.pit_diameter_mm), rng.uniform(*cfg.pit_depth_mm)
        if any(np.hypot(x - f["x_mm"], y - f["y_mm"]) < 5.0 for f in fiducials):
            continue
        pits.append({"x_mm": round(x, 2), "y_mm": round(y, 2), "diameter_mm": round(dia, 2), "depth_mm": round(depth, 2)})
        i0, i1 = int((x - dia) / cfg.grid_mm), int((x + dia) / cfg.grid_mm) + 2
        j0, j1 = int((y - dia) / cfg.grid_mm), int((y + dia) / cfg.grid_mm) + 2
        r = np.hypot(X[j0:j1, i0:i1] - x, Y[j0:j1, i0:i1] - y) / (dia / 2)
        z[j0:j1, i0:i1] -= depth * np.clip(1 - r ** 3, 0, 1)

    for f in fiducials:
        z *= np.clip((np.hypot(X - f["x_mm"], Y - f["y_mm"]) - 2.5) / 2.0, 0, 1)
    return z, pits


def clip_to_color_band(z: np.ndarray, cfg: SpecimenConfig) -> np.ndarray:
    return np.maximum(z, -(cfg.color_change_depth_mm - cfg.surface_color_margin_mm))


def cut_fiducials(z: np.ndarray, cfg: SpecimenConfig, fiducials: list[dict]) -> np.ndarray:
    X, Y = node_xy(cfg)
    for f in fiducials:
        cone = -f["depth_mm"] * (1 - np.hypot(X - f["x_mm"], Y - f["y_mm"]) / (f["diameter_mm"] / 2))
        z = np.minimum(z, cone)
    return z


# ---- crack geometry ------------------------------------------------------------------------------------------

def midpoint_path(a: np.ndarray, b: np.ndarray, rng: np.random.Generator, roughness: float = 0.07,
                  levels: int = 7, spacing_mm: float = 0.2) -> np.ndarray:
    """Jagged polyline a -> b by midpoint displacement, densified to about spacing_mm."""
    pts = np.array([a, b], dtype=float)
    length = float(np.linalg.norm(b - a))
    amp = roughness * length
    for _ in range(levels):
        seg = np.diff(pts, axis=0)
        normal = np.stack([-seg[:, 1], seg[:, 0]], axis=1) / np.maximum(np.linalg.norm(seg, axis=1, keepdims=True), 1e-9)
        mid = 0.5 * (pts[:-1] + pts[1:]) + normal * rng.normal(0, amp, (len(seg), 1))
        out = np.empty((len(pts) + len(mid), 2))
        out[::2], out[1::2] = pts, mid
        pts, amp = out, amp * 0.62
    s = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
    t = np.linspace(0, s[-1], max(int(s[-1] / spacing_mm) + 1, 2))
    return np.stack([np.interp(t, s, pts[:, 0]), np.interp(t, s, pts[:, 1])], axis=1)


def jitter_1d(n: int, rng: np.random.Generator, sigma: float) -> np.ndarray:
    v = ndimage.gaussian_filter1d(rng.standard_normal(n), sigma, mode="nearest")
    return v / max(float(v.std()), 1e-9)


def depth_from_width(w: np.ndarray, w_peak: float, d_peak: float, cfg: SpecimenConfig,
                     rng: np.random.Generator) -> np.ndarray:
    rel = np.clip((w - cfg.width_min_mm) / (w_peak - cfg.width_min_mm), 0, 1) ** 0.75
    d = cfg.depth_min_mm + (d_peak - cfg.depth_min_mm) * rel
    return np.clip(d * (1 + 0.05 * jitter_1d(len(w), rng, 12)), cfg.depth_min_mm, d_peak)


def clear_of(xy: np.ndarray, half_width: np.ndarray, fiducials: list[dict], clearance: float) -> bool:
    return all((np.hypot(xy[:, 0] - f["x_mm"], xy[:, 1] - f["y_mm"]) - half_width).min() >= clearance for f in fiducials)


def edge_point(edge: int, cfg: SpecimenConfig, rng: np.random.Generator) -> np.ndarray:
    L, W = cfg.length_mm, cfg.width_mm
    u, v = rng.uniform(0.15, 0.85) * L, rng.uniform(0.2, 0.8) * W
    return np.array([(0.0, v), (L, v), (u, 0.0), (u, W)][edge])


def main_centerline(cfg: SpecimenConfig, rng: np.random.Generator, fiducials: list[dict]) -> Centerline:
    L, W = cfg.length_mm, cfg.width_mm
    w_peak, d_peak = rng.uniform(*cfg.width_max_mm), rng.uniform(*cfg.depth_max_mm)
    for _ in range(500):
        edge = int(rng.integers(4))
        a = edge_point(edge, cfg, rng)
        edge_to_edge = rng.random() < 0.6
        if edge_to_edge:
            b = edge_point(int(rng.choice([e for e in range(4) if e != edge])), cfg, rng)
        else:
            b = np.array([rng.uniform(0.2, 0.8) * L, rng.uniform(0.25, 0.75) * W])
        if np.linalg.norm(b - a) < 0.9 * W:
            continue
        xy = np.clip(midpoint_path(a, b, rng), [0, 0], [L, W])
        # only the ends may run along the plate edge
        mid = xy[40:-40]
        if len(mid) == 0 or mid[:, 0].min() < 2 or mid[:, 0].max() > L - 2 or mid[:, 1].min() < 2 or mid[:, 1].max() > W - 2:
            continue
        s = np.linspace(0, 1, len(xy))
        peak = rng.uniform(0.3, 0.7) if edge_to_edge else rng.uniform(0.08, 0.25)
        start = 0.12 if edge_to_edge else 0.75
        env = np.where(s < peak, start + (1 - start) * np.sin(0.5 * np.pi * s / peak),
                       np.clip(np.cos(0.5 * np.pi * (s - peak) / (1 - peak)), 0, 1) ** 1.3)
        w = cfg.width_min_mm + (w_peak - cfg.width_min_mm) * env * (1 + 0.14 * jitter_1d(len(s), rng, 10))
        w = cfg.width_min_mm + (w - cfg.width_min_mm) * (w_peak - cfg.width_min_mm) / max(w.max() - cfg.width_min_mm, 1e-9)
        w = np.clip(w, cfg.width_min_mm, w_peak)
        if not clear_of(xy, w / 2, fiducials, cfg.fiducial_clearance_mm):
            continue
        profile = np.clip(2.2 + 0.8 * jitter_1d(len(s), rng, 25), 1.4, 4.0)
        return Centerline("main", "main", None, xy, w, depth_from_width(w, w_peak, d_peak, cfg, rng), profile)
    raise RuntimeError("no crack path clear of the fiducials in 500 tries; plate too small?")


def branch_centerlines(main: Centerline, cfg: SpecimenConfig, rng: np.random.Generator,
                       fiducials: list[dict]) -> list[Centerline]:
    L, W = cfg.length_mm, cfg.width_mm
    n_want, out = int(rng.integers(cfg.branches[0], cfg.branches[1] + 1)), []
    tries = 0
    while len(out) < n_want and tries < 400:
        tries += 1
        k = int(rng.uniform(0.15, 0.85) * len(main.xy))
        w0 = float(np.clip(0.55 * main.width[k], 0.9, 2.5))
        lo, hi = max(k - 10, 0), min(k + 10, len(main.xy) - 1)
        heading = np.arctan2(*(main.xy[hi] - main.xy[lo])[::-1]) + rng.choice([-1, 1]) * np.radians(rng.uniform(25, 55))
        length = rng.uniform(20, 55)
        end = main.xy[k] + length * np.array([np.cos(heading), np.sin(heading)])
        xy = midpoint_path(main.xy[k], end, rng, roughness=0.08)
        if xy[:, 0].min() < 3 or xy[:, 0].max() > L - 3 or xy[:, 1].min() < 3 or xy[:, 1].max() > W - 3:
            continue
        # past its first 12 mm a branch keeps clear of the main crack and of the other branches: no tangles or islands
        others = [main.xy] + [o.xy for o in out]
        gap = 0.5 * float(main.width.max()) + 2.0
        if any(cKDTree(o).query(xy[60:])[0].min() < gap for o in others):
            continue
        s = np.linspace(0, 1, len(xy))
        w = cfg.width_min_mm + (w0 - cfg.width_min_mm) * (1 - s) ** 1.2 * (1 + 0.14 * jitter_1d(len(s), rng, 8))
        w = np.clip(w, cfg.width_min_mm, w0 * 1.1)
        if not clear_of(xy, w / 2, fiducials, cfg.fiducial_clearance_mm):
            continue
        d_ref = float(main.depth.max())
        d = depth_from_width(w, float(main.width.max()), d_ref, cfg, rng)
        profile = np.clip(2.0 + 0.7 * jitter_1d(len(s), rng, 25), 1.4, 4.0)
        out.append(Centerline(f"branch_{len(out) + 1}", "branch", "main", xy, w, d, profile))
    if len(out) < cfg.branches[0]:
        raise RuntimeError("could not place the minimum number of branches")
    return out


def crack_field(lines: list[Centerline], x: np.ndarray, y: np.ndarray, edge_noise: np.ndarray, floor_noise: np.ndarray,
                cfg: SpecimenConfig) -> tuple[np.ndarray, np.ndarray]:
    """(p, D) at flattened points: p in [0, 1] is the cross-section value (0 at the mouth), D the depth in mm."""
    pts = np.stack([x, y], axis=1)
    edge, floor = sample_nodes(edge_noise, x, y, cfg.grid_mm), sample_nodes(floor_noise, x, y, cfg.grid_mm)
    p_all, d_all = np.zeros(len(pts)), np.zeros(len(pts))
    for line in lines:
        dist, idx = cKDTree(line.xy).query(pts, distance_upper_bound=0.75 * float(line.width.max()) + 1.0)
        near = np.isfinite(dist)
        half = np.maximum(0.5 * line.width[idx[near]] * (1 + 0.28 * edge[near]), 0.5 * cfg.width_min_mm)
        t = dist[near] / half
        p = np.clip(1 - t ** line.profile[idx[near]], 0, 1)
        d = p * np.minimum(line.depth[idx[near]] * (1 + 0.10 * floor[near]), float(line.depth.max()))
        p_all[near] = np.maximum(p_all[near], p)
        d_all[near] = np.maximum(d_all[near], d)
    return p_all, d_all


def place_spalls(lines: list[Centerline], cfg: SpecimenConfig, rng: np.random.Generator,
                 fiducials: list[dict]) -> list[dict]:
    """Shallow chips centred on the crack mouth. They stay above the colour change, like a light broken edge."""
    main, out = lines[0], []
    n_want = int(rng.integers(cfg.spalls[0], cfg.spalls[1] + 1))
    for _ in range(100):
        if len(out) >= n_want:
            break
        k = int(rng.integers(5, len(main.xy) - 5))
        tangent = main.xy[k + 3] - main.xy[k - 3]
        normal = np.array([-tangent[1], tangent[0]]) / max(float(np.linalg.norm(tangent)), 1e-9)
        c = main.xy[k] + rng.choice([-1, 1]) * 0.5 * main.width[k] * normal
        if any(np.hypot(c[0] - f["x_mm"], c[1] - f["y_mm"]) < 7 for f in fiducials):
            continue
        out.append({"x_mm": round(float(c[0]), 2), "y_mm": round(float(c[1]), 2),
                    "radius_mm": round(float(rng.uniform(*cfg.spall_radius_mm)), 2),
                    "depth_mm": round(float(rng.uniform(*cfg.spall_depth_mm)), 2)})
    return out


def apply_spalls(z: np.ndarray, spalls: list[dict], cfg: SpecimenConfig, noise: np.ndarray) -> np.ndarray:
    X, Y = node_xy(cfg)
    for s in spalls:
        r = np.hypot(X - s["x_mm"], Y - s["y_mm"]) / (s["radius_mm"] * (1 + 0.3 * noise))
        z = z - s["depth_mm"] * np.clip(1.6 * (1 - r), 0, 1)
    return z


# ---- specimens -----------------------------------------------------------------------------------------------

def finish(name: str, kind: str, seed: int, cfg: SpecimenConfig, z: np.ndarray, mask: np.ndarray, lines, fiducials,
           spalls, pits, slots) -> Specimen:
    """Common final step: floor check and depth_gt read back from the finished heightmap."""
    floor = cfg.thickness_mm + float(z.min())
    if floor < cfg.floor_min_mm - 1e-6:
        raise RuntimeError(f"{name}: floor thickness {floor:.2f} mm under the {cfg.floor_min_mm} mm limit")
    X, Y = pixel_centres(cfg)
    depth = np.zeros(mask.shape, dtype=np.float32)
    depth[mask] = np.maximum(-sample_nodes(z, X[mask], Y[mask], cfg.grid_mm), 0.0)
    return Specimen(name, kind, seed, cfg, z, mask, depth, lines, fiducials, spalls, pits, slots)


def build_crack(name: str, seed: int, cfg: SpecimenConfig) -> Specimen:
    cfg.validate()
    fiducials = fiducial_positions(cfg)
    z0, pits = base_surface(cfg, seed, fiducials)
    rng = stream(seed, "crack")
    main = main_centerline(cfg, rng, fiducials)
    lines = [main] + branch_centerlines(main, cfg, rng, fiducials)
    shape = node_shape(cfg)
    edge_noise = np.clip(band_noise(shape, cfg.grid_mm, (1.0, 5.0), 1.5, stream(seed, "edge")) * 0.5, -1, 1)
    floor_noise = np.clip(band_noise(shape, cfg.grid_mm, (1.0, 4.0), 1.0, stream(seed, "floor")) * 0.5, -1, 1)

    spalls = place_spalls(lines, cfg, rng, fiducials)
    base = clip_to_color_band(apply_spalls(z0, spalls, cfg, edge_noise), cfg)
    X, Y = node_xy(cfg)
    p, d = crack_field(lines, X.ravel(), Y.ravel(), edge_noise, floor_noise, cfg)
    p, d = p.reshape(shape), d.reshape(shape)
    z = np.maximum((1 - p) * base - d, -(cfg.thickness_mm - cfg.floor_min_mm))
    z = cut_fiducials(z, cfg, fiducials)

    mx, my = pixel_centres(cfg)
    mp, _ = crack_field(lines, mx.ravel(), my.ravel(), edge_noise, floor_noise, cfg)
    return finish(name, "crack", seed, cfg, z, mp.reshape(mx.shape) > 0, lines, fiducials, spalls, pits, [])


def build_control(name: str, seed: int, cfg: SpecimenConfig) -> Specimen:
    cfg.validate()
    fiducials = fiducial_positions(cfg)
    z0, pits = base_surface(cfg, seed, fiducials)
    z = cut_fiducials(clip_to_color_band(z0, cfg), cfg, fiducials)
    return finish(name, "control", seed, cfg, z, np.zeros(mask_shape(cfg), bool), [], fiducials, [], pits, [])


def slot_layout(cfg: SpecimenConfig) -> list[dict]:
    pitch_x = cfg.length_mm * 0.1833
    pitch_y = (cfg.width_mm - 21.0) / len(SLOT_DEPTHS_MM)
    slots = []
    for row, depth in enumerate(SLOT_DEPTHS_MM):
        for col, width in enumerate(SLOT_WIDTHS_MM):
            cx = cfg.length_mm / 2 + (col - (len(SLOT_WIDTHS_MM) - 1) / 2) * pitch_x
            cy = 19.0 + row * pitch_y
            half = 0.3 * pitch_x
            slots.append({"id": f"slot_w{width:g}_d{depth:g}", "label": f"{width:g}x{depth:g}", "width_mm": width,
                          "depth_mm": depth, "x0_mm": round(cx - half, 2), "x1_mm": round(cx + half, 2),
                          "y_mm": round(cy, 2)})
    return slots


def build_calibration(name: str, seed: int, cfg: SpecimenConfig) -> Specimen:
    """Straight flat-floored slots. Coverage antialiasing puts the wall's mid-height exactly at the nominal width."""
    cfg.validate()
    fiducials = fiducial_positions(cfg)
    z0, pits = base_surface(replace(cfg, pit_count=0), seed, fiducials)
    z = clip_to_color_band(z0, cfg)
    X, Y = node_xy(cfg)
    mx, my = pixel_centres(cfg)
    mask = np.zeros(mx.shape, bool)
    slots = slot_layout(cfg)
    lines = []
    for s in slots:
        half_w = s["width_mm"] / 2
        cx, half_l = 0.5 * (s["x0_mm"] + s["x1_mm"]), 0.5 * (s["x1_mm"] - s["x0_mm"])
        edge = np.maximum(np.abs(Y - s["y_mm"]) - half_w, np.abs(X - cx) - half_l)   # signed distance, + outside
        cover = np.clip(0.5 - edge / cfg.grid_mm, 0, 1)
        z = (1 - cover) * z - cover * s["depth_mm"]
        mask |= (np.abs(my - s["y_mm"]) < half_w) & (np.abs(mx - cx) < half_l)
        n = int(2 * half_l / 0.5) + 1
        xy = np.stack([np.linspace(s["x0_mm"], s["x1_mm"], n), np.full(n, s["y_mm"])], axis=1)
        lines.append(Centerline(s["id"], "slot", None, xy, np.full(n, s["width_mm"]), np.full(n, s["depth_mm"])))

    # Labels: Hershey strokes rastered on the node grid, cut below the colour change so they print dark.
    ny, nx = node_shape(cfg)
    ink = np.zeros((ny, nx), np.uint8)
    px = 1.0 / cfg.grid_mm
    for s in slots:
        size, _ = cv2.getTextSize(s["label"], cv2.FONT_HERSHEY_SIMPLEX, 0.85 * px / 5, int(round(0.8 * px)))
        org = (int((0.5 * (s["x0_mm"] + s["x1_mm"])) * px - size[0] / 2), int((cfg.width_mm - s["y_mm"] + 6.8) * px))
        cv2.putText(ink, s["label"], org, cv2.FONT_HERSHEY_SIMPLEX, 0.85 * px / 5, 255, int(round(0.8 * px)), cv2.LINE_8)
    z = np.minimum(z, np.where(ink[::-1] > 0, -(cfg.color_change_depth_mm + 0.5), np.inf))
    z = cut_fiducials(z, cfg, fiducials)
    return finish(name, "calibration", seed, cfg, z, mask, lines, fiducials, [], pits, slots)


# ---- mesh ----------------------------------------------------------------------------------------------------

def heightmap_to_mesh(z: np.ndarray, cfg: SpecimenConfig):
    """Closed mesh: the heightmap, four walls, and a flat back fanned from one centre vertex.

    The fan keeps the back to about 2 triangles per perimeter edge, so the STL stays near 2 triangles per grid cell
    (150 x 100 mm at 0.2 mm = 38 MB).
    """
    import trimesh

    ny, nx = z.shape
    X, Y = node_xy(cfg)
    top = np.stack([X.ravel(), Y.ravel(), z.ravel()], axis=1)
    idx = np.arange(ny * nx).reshape(ny, nx)
    a, b, c, d = idx[:-1, :-1].ravel(), idx[:-1, 1:].ravel(), idx[1:, 1:].ravel(), idx[1:, :-1].ravel()
    top_faces = np.concatenate([np.stack([a, b, c], 1), np.stack([a, c, d], 1)])

    ring = np.concatenate([idx[0, :-1], idx[:-1, -1], idx[-1, :0:-1], idx[:0:-1, 0]])    # counter-clockwise from +z
    n_top, n_ring = len(top), len(ring)
    back = top[ring] * [1, 1, 0] + [0, 0, -cfg.thickness_mm]
    centre = np.array([[cfg.length_mm / 2, cfg.width_mm / 2, -cfg.thickness_mm]])
    vertices = np.concatenate([top, back, centre])

    r0, r1 = np.arange(n_ring), np.roll(np.arange(n_ring), -1)
    b0, b1, t0, t1 = n_top + r0, n_top + r1, ring[r0], ring[r1]
    walls = np.concatenate([np.stack([b0, b1, t1], 1), np.stack([b0, t1, t0], 1)])
    fan = np.stack([np.full(n_ring, n_top + n_ring), b1, b0], 1)
    return trimesh.Trimesh(vertices, np.concatenate([top_faces, walls, fan]), process=False)


# ---- print plan ----------------------------------------------------------------------------------------------

def print_plan(cfg: SpecimenConfig) -> dict:
    """Layer schedule for the filament change. The print is built bottom-up: the DARK filament goes in first."""
    if cfg.single_color:
        return {"mode": "single", "color_change_z_bed_mm": None, "filament": "light concrete-gray matte PLA"}
    target = cfg.thickness_mm - cfg.color_change_depth_mm
    layers = []
    for h in LAYER_HEIGHTS_MM:
        # the last dark layer's top, never above the target: the light cap must keep its full thickness
        n = int(np.floor((target - FIRST_LAYER_MM) / h + 1e-9))
        z = FIRST_LAYER_MM + n * h
        layers.append({"layer_height_mm": h, "last_dark_layer_1based": n + 1, "first_light_layer_1based": n + 2,
                       "change_z_mm": round(z, 3), "light_cap_mm": round(cfg.thickness_mm - z, 3)})
    return {"mode": "two_color", "first_filament": "dark gray/black matte PLA",
            "second_filament": "light concrete-gray matte PLA", "color_change_z_bed_mm": round(target, 3),
            "color_change_z_frame_mm": -cfg.color_change_depth_mm, "first_layer_height_mm": FIRST_LAYER_MM,
            "layers": layers}


def print_plan_lines(name: str, plan: dict) -> list[str]:
    if plan["mode"] == "single":
        return [f"{name}: single colour, no filament change"]
    out = [f"{name}: START DARK, change to LIGHT at bed Z = {plan['color_change_z_bed_mm']:.2f} mm "
           f"(first layer {plan['first_layer_height_mm']} mm)"]
    for row in plan["layers"]:
        out.append(f"    {row['layer_height_mm']:.2f} mm layers: pause before layer {row['first_light_layer_1based']} "
                   f"(Z {row['change_z_mm']:.2f}, light cap {row['light_cap_mm']:.2f} mm)")
    return out


# ---- outputs -------------------------------------------------------------------------------------------------

def preview_rgb(sp: Specimen) -> np.ndarray:
    """Hillshaded top view (raster row 0 = +y) with the printed colours."""
    cfg = sp.cfg
    gy, gx = np.gradient(sp.z, cfg.grid_mm)
    normal = np.dstack([-gx, -gy, np.ones_like(gx)])
    normal /= np.linalg.norm(normal, axis=2, keepdims=True)
    light = np.array([-0.45, 0.45, 0.77])
    shade = np.clip(0.42 + 0.72 * (normal @ light), 0.12, 1.15)[..., None]
    if cfg.single_color:
        albedo = np.broadcast_to(LIGHT_RGB, (*sp.z.shape, 3))
    else:
        albedo = np.where((sp.z < -cfg.color_change_depth_mm)[..., None], DARK_RGB, LIGHT_RGB)
    return np.clip(albedo * shade, 0, 255).astype(np.uint8)[::-1]


def cross_section(sp: Specimen) -> tuple[np.ndarray, np.ndarray, str]:
    """(s, z) across the widest point of the widest centerline, or along the plate middle for a control."""
    cfg = sp.cfg
    if sp.centerlines:
        line = max(sp.centerlines, key=lambda c: (c.width.max(), c.depth.max()))
        widest = np.flatnonzero(line.width >= line.width.max() - 1e-9)
        k = int(widest[len(widest) // 2])     # mid-plateau: a slot's first sample sits on its end wall
        lo, hi = max(k - 8, 0), min(k + 8, len(line.xy) - 1)
        tangent = line.xy[hi] - line.xy[lo]
        n = np.array([-tangent[1], tangent[0]]) / np.linalg.norm(tangent)
        centre, half = line.xy[k], max(3 * float(line.width[k]), 12.0)
        title = f"{line.id}: width {line.width[k]:.1f} mm at ({centre[0]:.0f}, {centre[1]:.0f})"
    else:
        centre, n, half, title = np.array([cfg.length_mm / 2, cfg.width_mm / 2]), np.array([0.0, 1.0]), 12.0, "no crack"
    s = np.arange(-half, half, cfg.grid_mm / 2)
    pts = centre + s[:, None] * n
    keep = (pts[:, 0] >= 0) & (pts[:, 0] <= cfg.length_mm) & (pts[:, 1] >= 0) & (pts[:, 1] <= cfg.width_mm)
    return s[keep], sample_nodes(sp.z, pts[keep, 0], pts[keep, 1], cfg.grid_mm), title


def write_preview(sp: Specimen, path: Path) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    cfg = sp.cfg
    fig, (ax0, ax1) = plt.subplots(1, 2, figsize=(14, 5.4), gridspec_kw={"width_ratios": [1.6, 1]})
    ax0.imshow(preview_rgb(sp), extent=(0, cfg.length_mm, 0, cfg.width_mm), interpolation="antialiased")
    for f in sp.fiducials:
        ax0.plot(f["x_mm"], f["y_mm"], "o", mfc="none", mec="tab:orange", ms=9)
    ax0.set(title=f"{sp.name} ({sp.kind}, seed {sp.seed}): top view", xlabel="x, mm", ylabel="y, mm")
    s, z, title = cross_section(sp)
    ax1.fill_between(s, -cfg.thickness_mm, z, color="0.8" if cfg.single_color else "0.2", lw=0)
    if not cfg.single_color:
        cut = -cfg.color_change_depth_mm
        ax1.fill_between(s, cut, np.maximum(z, cut), where=z > cut, color="0.8", lw=0)
        ax1.axhline(cut, color="tab:orange", lw=1, ls="--", label=f"colour change, z = {cut:g} mm")
        ax1.legend(loc="lower right")
    ax1.plot(s, z, "k", lw=0.8)
    ax1.set(title=f"cross-section, {title}", xlabel="distance across, mm", ylabel="z, mm",
            ylim=(-cfg.thickness_mm - 1, 2))
    ax1.set_aspect("equal", adjustable="box")
    fig.tight_layout()
    fig.savefig(path, dpi=110)
    plt.close(fig)


def centerline_doc(line: Centerline, sp: Specimen, peak_depth: np.ndarray) -> dict:
    """Per-point truth, thinned to about 0.5 mm; depth is read back from the heightmap, not the nominal value."""
    cfg = sp.cfg
    step = 1 if line.kind == "slot" else max(int(round(0.5 / 0.2)), 1)
    keep = np.unique(np.r_[np.arange(0, len(line.xy), step), len(line.xy) - 1])
    r, c = xy_to_pixel(cfg, line.xy[keep, 0], line.xy[keep, 1])
    return {"id": line.id, "kind": line.kind, "parent": line.parent,
            "points_mm": np.round(line.xy[keep], 3).tolist(),
            "width_mm": np.round(line.width[keep], 3).tolist(),
            "depth_mm": np.round(peak_depth[r, c].astype(float), 3).tolist(),
            "depth_nominal_mm": np.round(line.depth[keep], 3).tolist()}


def specimen_stats(sp: Specimen, docs: list[dict], stl_mb: float, n_faces: int) -> dict:
    cfg = sp.cfg
    out = {"stl_mb": round(stl_mb, 2), "faces": n_faces, "min_floor_mm": round(cfg.thickness_mm + float(sp.z.min()), 3),
           "crack_px": int(sp.mask.sum()), "dark_mouth_fraction": None}
    X, Y = node_xy(cfg)
    r, c = xy_to_pixel(cfg, X.ravel(), Y.ravel())
    away = ~ndimage.binary_dilation(sp.mask, iterations=6)[r, c]
    for f in sp.fiducials:
        away &= np.hypot(X.ravel() - f["x_mm"], Y.ravel() - f["y_mm"]) > 2.0
    if sp.slots:                # engraved labels are meant to go dark
        away = np.zeros_like(away)
    if away.any():
        out["lowest_surface_mm"] = round(float(sp.z.ravel()[away].min()), 3)
    if sp.mask.any():
        out["dark_mouth_fraction"] = round(float((sp.depth_gt[sp.mask] > cfg.color_change_depth_mm).mean()), 3)
        depths = np.concatenate([d["depth_mm"] for d in docs])
        widths = np.concatenate([d["width_mm"] for d in docs])
        out["centerline_depth_mm"] = [round(float(depths.min()), 2), round(float(depths.max()), 2)]
        out["centerline_width_mm"] = [round(float(widths.min()), 2), round(float(widths.max()), 2)]
    return out


def write_specimen(sp: Specimen, out_dir: Path) -> dict:
    cfg = sp.cfg
    out_dir.mkdir(parents=True, exist_ok=True)
    mesh = heightmap_to_mesh(sp.z, cfg)
    if not mesh.is_watertight or not mesh.is_winding_consistent or mesh.volume <= 0:
        raise RuntimeError(f"{sp.name}: mesh is not a closed outward-facing manifold")
    stl = out_dir / f"{sp.name}.stl"
    mesh.export(stl, file_type="stl")
    stl_mb = stl.stat().st_size / 1e6
    if stl_mb >= MAX_STL_MB:
        raise RuntimeError(f"{sp.name}: STL is {stl_mb:.1f} MB, over {MAX_STL_MB:g} MB; raise grid_mm or shrink the plate")

    Image.fromarray(sp.mask.astype(np.uint8) * 255, mode="L").save(out_dir / "mask.png")
    np.save(out_dir / "depth_gt.npy", sp.depth_gt)
    # same store as the repo's depth PNGs: raw uint16 counts, the scale recorded beside them in crack.json
    Image.fromarray(np.round(sp.depth_gt * 1000).astype(np.uint16)).save(out_dir / "depth_gt.png")
    write_preview(sp, out_dir / "preview.png")

    peak = ndimage.maximum_filter(sp.depth_gt, size=2 * int(0.4 * cfg.mask_px_per_mm) + 1)
    docs = [centerline_doc(line, sp, peak) for line in sp.centerlines]
    plan = print_plan(cfg)
    doc = {
        "schema": SCHEMA, "name": sp.name, "kind": sp.kind, "seed": sp.seed,
        "frame": "mm; origin at the bottom-left corner of the nominal top face, +x long edge, +y short edge, +z out "
                 "of the top face; bed Z = z + thickness",
        "plate": {"length_mm": cfg.length_mm, "width_mm": cfg.width_mm, "thickness_mm": cfg.thickness_mm},
        "raster": {"px_per_mm": cfg.mask_px_per_mm, "shape_hw": list(sp.mask.shape),
                   "pixel_rule": "x = (col + 0.5) / px_per_mm, y = width_mm - (row + 0.5) / px_per_mm",
                   "depth_gt_png_mm_per_unit": 0.001, "depth_reference": "nominal top plane z = 0"},
        "fiducials": sp.fiducials, "centerlines": docs, "spalls": sp.spalls, "pits": sp.pits, "slots": sp.slots,
        "color_change_z_bed_mm": plan["color_change_z_bed_mm"], "print": plan, "config": asdict(cfg),
        "stats": specimen_stats(sp, docs, stl_mb, len(mesh.faces)),
    }
    (out_dir / "crack.json").write_text(json.dumps(doc, indent=1) + "\n", encoding="utf-8")
    return doc


# ---- CLI -----------------------------------------------------------------------------------------------------

def plan_jobs(args: argparse.Namespace) -> list[tuple[str, str, int]]:
    """(kind, name, seed) jobs. No mode flag and no --name: the standard set."""
    modes = bool(args.batch) + args.control + args.calibration
    if args.name and (modes > 1 or args.batch):
        raise ValueError("--name selects one specimen; it cannot be combined with --batch or several modes")
    if args.batch is not None and args.batch < 1:
        raise ValueError("--batch must be at least 1")
    if args.name and not modes:
        return [("crack", args.name, args.seed)]
    jobs: list[tuple[str, str, int]] = []
    if args.batch or not modes:
        jobs += [("crack", f"crack_{i + 1:02d}", args.seed + i) for i in range(args.batch or 3)]
    if args.control or not modes:
        jobs.append(("control", args.name or "control", args.seed))
    if args.calibration or not modes:
        jobs.append(("calibration", args.name or "calibration", args.seed))
    return jobs


def build_parser() -> argparse.ArgumentParser:
    p = add_common_args(argparse.ArgumentParser(description=__doc__.split("\n")[0]))
    p.add_argument("--seed", type=int, default=1)
    p.add_argument("--name", default=None)
    p.add_argument("--control", action="store_true", help="same texture as the crack specimen of this seed, no crack")
    p.add_argument("--calibration", action="store_true", help="slots: widths 0.6-5 mm x depths 2-12 mm")
    p.add_argument("--batch", type=int, default=None, help="crack_01..N from seeds seed..seed+N-1")
    p.add_argument("--single-color", action="store_true", help="no filament change; adds _single to the names")
    p.add_argument("--plate", type=float, nargs=3, metavar=("L", "W", "T"), help="plate size, mm (default 150 100 15)")
    p.add_argument("--out", type=Path, default=None, help="default specimens/out")
    return p


BUILDERS = {"crack": build_crack, "control": build_control, "calibration": build_calibration}


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        project = load_config(path=args.config, root=args.root)
        cfg = SpecimenConfig(single_color=args.single_color)
        if args.plate:
            cfg = replace(cfg, length_mm=args.plate[0], width_mm=args.plate[1], thickness_mm=args.plate[2])
        cfg.validate()
        jobs = plan_jobs(args)
    except (ConfigError, ValueError) as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_USAGE
    logger = setup_logging(TOOL, project, verbose=args.verbose, quiet=args.quiet)
    summary = RunSummary()
    out_root = args.out or project.root / "specimens" / "out"
    code = EXIT_OK
    for kind, name, seed in jobs:
        name = f"{name}_single" if cfg.single_color else name
        out_dir = out_root / name
        if args.dry_run:
            logger.info("dry run: would write %s (%s, seed %d)", out_dir, kind, seed)
            continue
        if args.skip_existing and (out_dir / "crack.json").is_file():
            logger.info("skip existing %s", out_dir)
            summary.increment("skipped")
            continue
        try:
            doc = write_specimen(BUILDERS[kind](name, seed, cfg), out_dir)
        except RuntimeError as exc:
            logger.error("%s", exc)
            summary.add_error(str(exc))
            code = EXIT_RUNTIME
            continue
        summary.increment("written")
        print(f"OK  {out_dir}  {json.dumps(doc['stats'])}")
        print("\n".join(print_plan_lines(name, doc["print"])))
    summary.write(project, TOOL, "ok" if code == EXIT_OK else "failed", code)
    return code


if __name__ == "__main__":
    raise SystemExit(main())
