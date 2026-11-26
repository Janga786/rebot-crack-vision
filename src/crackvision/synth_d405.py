"""crackvision.synth_d405 — a synthetic D405 view of a printed specimen: colour, depth with D405-like errors, exact truth.

The specimen's STL is a heightmap mesh, so the scene is ray-cast exactly as a height field: the plate's top surface
(texture, pits, spalls, fiducial holes, the crack groove with its walls and floor), its four side walls, and the
table it lies on one plate thickness below. Rays are the real camera's (the saved D405 colour intrinsics with their
distortion model, `crackvision.geometry.deproject_pixels`), so a rendered frame is read by the pipeline exactly like
a captured one.

Colour: the two-colour print (dark below the colour-change depth, light concrete-grey above), Lambertian shading
from the surface normal with a cast shadow toward the light and an ambient term that is occluded inside the groove,
2 x 2 supersampling, lens blur, sensor noise.

Depth: what the stereo pair would report, not the truth. Parameters marked (measured) come from
tools/measure_depth_noise.py on saved real frames; the rest are modelling assumptions until the real print is
measured (docs/OVERNIGHT_2026-11-05.md says which):
  - a point the right imager cannot see (baseline 18 mm) has no depth: holes on one side of every step, and in
    grooves that are narrow for their depth;
  - disparity gradients above the matcher's limit (steep groove walls) are invalid;
  - the matcher's window: a median over DepthModel.window_px, so a groove narrower than about half the window reads
    as the surface around it;
  - disparity noise of DepthModel.disparity_sigma_px, smooth over several pixels (measured), stronger where the
    image is dark, then quantised to 1/32 px (measured) and to the 0.1 mm depth unit;
  - flying pixels at depth edges, and blob-shaped dropouts in dark regions.

Hard negatives (SceneConfig.negatives) are placed in plate millimetres so their truth is exact too: a sheet of
paper with printed caption lines on the table, a bright thin line, a tape seam, a cable lying on the plate, a hard
shadow edge. `labels` says for every pixel what it shows.

Everything is in the plate frame (mm; crack.json) until the camera: `p_cam = R @ p_plate + t`, metres, the same
convention as specimens/eval_specimen.py. Nothing here touches hardware.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any

import numpy as np
from scipy import ndimage

from crackvision import geometry
from crackvision.specimen import LABEL_CRACK, LABEL_FIDUCIAL, LABEL_PIT, LABEL_SPALL, LABEL_SURFACE, Specimen

LABEL_TABLE, LABEL_SIDE = 0, 6
LABEL_TEXT, LABEL_BRIGHT_LINE, LABEL_TAPE_SEAM, LABEL_CABLE, LABEL_SHADOW_EDGE, LABEL_PAPER = 10, 11, 12, 13, 14, 15
LABEL_PLATE_SHADOW = 16             # the table where the plate itself blocks the light (in every frame, not a placed negative)
LABEL_NAMES = {LABEL_TABLE: "table", LABEL_SURFACE: "plain_surface", LABEL_CRACK: "crack", LABEL_PIT: "pit",
               LABEL_SPALL: "spall", LABEL_FIDUCIAL: "fiducial", LABEL_SIDE: "plate_side", LABEL_TEXT: "text",
               LABEL_BRIGHT_LINE: "bright_line", LABEL_TAPE_SEAM: "tape_seam", LABEL_CABLE: "cable",
               LABEL_SHADOW_EDGE: "shadow_edge", LABEL_PAPER: "paper", LABEL_PLATE_SHADOW: "plate_shadow"}
NEGATIVE_LABELS = (LABEL_TEXT, LABEL_BRIGHT_LINE, LABEL_TAPE_SEAM, LABEL_CABLE, LABEL_SHADOW_EDGE, LABEL_PLATE_SHADOW)

LIGHT_RGB, DARK_RGB = np.array([206.0, 203.0, 196.0]), np.array([42.0, 42.0, 46.0])     # specimens/generate.py
D405_COLOR_848 = {"width": 848, "height": 480, "fx": 436.2304382324219, "fy": 435.7750244140625,
                  "ppx": 418.736083984375, "ppy": 248.59432983398438, "model": "distortion.inverse_brown_conrady",
                  "coeffs": [-0.05390405282378197, 0.05609230697154999, 0.0004913255106657743,
                             0.0002767232072073966, -0.017763759940862656]}
"""The colour intrinsics of D405 <D405-serial-redacted> at 848x480, copied from data/recordings/preflight_20261030T184653Z/
session.json (saved frame metadata). `load_intrinsics` reads them from a recording when one is on disk."""


@dataclass
class DepthModel:
    fb_px_m: float = 7.984                 # focal length x baseline (measured from the disparity quantisation)
    subpixel_levels: int = 32              # D400 disparity resolution (measured step sizes agree)
    disparity_sigma_px: float = 0.0436     # (measured) temporal sigma_z = 5.46 mm/m^2 * z^2
    noise_corr_sigma_px: tuple[float, float] = (3.9, 5.5)    # (measured) (rows, cols) blur giving the residual's correlation
    baseline_m: float = 0.018              # D405 stereo baseline; the right imager sits at +x of the depth origin
    depth_unit_m: float = 1e-4
    window_px: int = 5                     # assumption: matcher support (median window)
    max_disparity_gradient: float = 1.0    # assumption: invalid above this (px of disparity per px)
    min_window_valid: float = 0.55         # assumption: a window with fewer valid pixels gives no depth
    dark_gray: float = 38.0                # assumption: below this grey level matching degrades
    dark_dropout: float = 0.55             # assumption: dropout probability at grey 0
    dark_noise_gain: float = 2.5           # assumption: noise multiplier at grey 0
    flying_pixel_fraction: float = 0.3     # assumption: share of edge pixels that keep a mixed depth
    random_hole_fraction: float = 0.002    # assumption
    min_depth_m: float = 0.07              # D405 minimum distance


@dataclass
class SceneConfig:
    light_dir: tuple[float, float, float] = (-0.45, 0.45, 0.77)     # toward the light, plate frame
    direct: float = 0.74
    ambient: float = 0.40
    table_rgb: tuple[float, float, float] = (58.0, 58.0, 62.0)
    exposure: float = 1.0
    blur_sigma_px: float = 0.7
    noise_gray: float = 2.0
    fdm_line_amplitude: float = 0.0        # albedo ripple of the top-layer extrusion lines (0 = smooth surface)
    fdm_line_pitch_mm: float = 0.45
    albedo_speckle: float = 0.025
    negatives: list[dict] = field(default_factory=list)


@dataclass
class Rendered:
    rgb: np.ndarray                  # uint8 (H, W, 3)
    depth_u16: np.ndarray            # uint16 (H, W), units of depth_scale, 0 = no depth
    depth_scale: float
    depth_true_m: np.ndarray         # float32 (H, W): the exact depth along the optical axis
    labels: np.ndarray               # uint8 (H, W): what each pixel shows (LABEL_*)
    gt_mask: np.ndarray              # bool: the crack mouth (mask.png) projected through the plate's top plane
    plate_xy_mm: np.ndarray          # float32 (H, W, 2): where each pixel's ray meets the plane z = 0
    hit_xyz_mm: np.ndarray           # float32 (H, W, 3): where each pixel's ray hits the scene, plate frame
    R: np.ndarray
    t: np.ndarray
    intrinsics: dict
    info: dict
    burst_depth_u16: list | None = None   # with render(burst=n): n - 1 more depth frames of the same view (new noise)


def load_intrinsics(root=None) -> dict:
    """The real D405 colour intrinsics at 848x480: from a saved recording when there is one, else the copy above."""
    import json
    from pathlib import Path
    if root is not None:
        for s in sorted((Path(root) / "data" / "recordings").glob("*/session.json")):
            ci = json.loads(s.read_text()).get("color_intrinsics", {})
            if ci.get("width") == 848 and ci.get("height") == 480:
                return {k: ci[k] for k in ("width", "height", "fx", "fy", "ppx", "ppy", "model", "coeffs")}
    return dict(D405_COLOR_848)


def look_at(spec: Specimen, distance_m: float, tilt_deg: float = 0.0, tilt_azimuth_deg: float = 270.0,
            roll_deg: float = 0.0, offset_mm: tuple[float, float] = (0.0, 0.0)) -> tuple[np.ndarray, np.ndarray]:
    """(R, t) with p_cam = R p_plate + t (m): the camera `distance_m` from the plate centre (+ offset), its optical
    axis through that point, tilted `tilt_deg` from the plate normal toward plate azimuth `tilt_azimuth_deg` (the
    camera moves that way; 270 = toward -y), rolled `roll_deg` about the optical axis. At tilt 0 and roll 0 the
    image shows the plate as mask.png does: +x to the right, +y up."""
    target = np.array([spec.length_mm / 2 + offset_mm[0], spec.width_mm / 2 + offset_mm[1], 0.0]) * 1e-3
    a, tl = math.radians(tilt_azimuth_deg), math.radians(tilt_deg)
    to_cam = np.array([math.sin(tl) * math.cos(a), math.sin(tl) * math.sin(a), math.cos(tl)])
    centre = target + distance_m * to_cam
    z_axis = -to_cam                                         # optical axis, plate frame
    up = np.array([0.0, 1.0, 0.0])                           # plate +y is "up" in the image
    x_axis = np.cross(-up, z_axis)                           # image x: plate +x at tilt 0
    if np.linalg.norm(x_axis) < 1e-9:
        x_axis = np.array([1.0, 0.0, 0.0])
    x_axis /= np.linalg.norm(x_axis)
    y_axis = np.cross(z_axis, x_axis)
    r = math.radians(roll_deg)
    x_r = math.cos(r) * x_axis + math.sin(r) * y_axis
    y_r = -math.sin(r) * x_axis + math.cos(r) * y_axis
    R = np.stack([x_r, y_r, z_axis])                         # rows = camera axes in the plate frame
    return R, -R @ centre


# ---- the height field --------------------------------------------------------------------------------------

class HeightField:
    """The plate as a height function: the STL's heightmap on the footprint, the table (-thickness) outside it."""

    def __init__(self, spec: Specimen):
        self.z = np.ascontiguousarray(spec.heightmap, dtype=np.float64)
        self.grid = spec.grid_mm
        self.L, self.W, self.T = spec.length_mm, spec.width_mm, spec.thickness_mm
        self.zmax = float(self.z.max()) + 0.02
        gy, gx = np.gradient(self.z, self.grid)
        self.gx, self.gy = gx, gy

    def inside(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        return (x >= 0.0) & (x <= self.L) & (y >= 0.0) & (y <= self.W)

    def _sample(self, f: np.ndarray, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        return ndimage.map_coordinates(f, [y / self.grid, x / self.grid], order=1, mode="nearest")

    def height(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        h = np.full(x.shape, -self.T)
        m = self.inside(x, y)
        if m.any():
            h[m] = self._sample(self.z, x[m], y[m])
        return h

    def normal(self, x: np.ndarray, y: np.ndarray) -> np.ndarray:
        n = np.stack([-self._sample(self.gx, x, y), -self._sample(self.gy, x, y), np.ones(x.shape)], axis=1)
        return n / np.linalg.norm(n, axis=1, keepdims=True)

    def footprint_interval(self, o: np.ndarray, u: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """(lam_in, lam_out) where the ray o + lam u is over the footprint (slab test); lam_in > lam_out = never."""
        lo, hi = np.full(len(u), -np.inf), np.full(len(u), np.inf)
        for ax, top in ((0, self.L), (1, self.W)):
            d = u[:, ax]
            with np.errstate(divide="ignore", invalid="ignore"):
                a, b = (0.0 - o[..., ax]) / d, (top - o[..., ax]) / d
            par = np.abs(d) < 1e-12
            near, far = np.minimum(a, b), np.maximum(a, b)
            out = par & ((o[..., ax] < 0.0) | (o[..., ax] > top))
            near, far = np.where(par, -np.inf, near), np.where(par, np.inf, far)
            near, far = np.where(out, np.inf, near), np.where(out, -np.inf, far)
            lo, hi = np.maximum(lo, near), np.minimum(hi, far)
        return lo, hi

    def cast(self, o: np.ndarray, u: np.ndarray, step_mm: float = 0.05) -> tuple[np.ndarray, np.ndarray]:
        """First hit of rays o + lam u (o (3,) mm, u (N, 3) unit, pointing down) with the plate or the table.
        Returns (lam mm, kind): kind 1 = plate top / groove, 2 = plate side wall, 0 = table."""
        n = len(u)
        lam_top = (self.zmax - o[2]) / u[:, 2]
        lam_table = (-self.T - o[2]) / u[:, 2]
        lin, lout = self.footprint_interval(o, u)
        start, end = np.maximum(lam_top, lin), np.minimum(lam_table, lout)
        lam = np.where(start <= end, start, lam_table)
        kind = np.zeros(n, np.uint8)
        active = start <= end
        prev = lam.copy()
        first = np.ones(n, bool)
        while active.any():
            idx = np.flatnonzero(active)
            p = o + u[idx] * lam[idx, None]
            below = p[:, 2] <= self.height(np.clip(p[:, 0], 0, self.L), np.clip(p[:, 1], 0, self.W))
            hit = idx[below]
            kind[hit] = np.where(first[hit], 2, 1)            # below at the first sample = entered through a side wall
            active[hit] = False
            go = idx[~below]
            first[go] = False
            prev[go] = lam[go]
            lam[go] += step_mm
            done = lam[go] > end[go]
            active[go[done]] = False
            lam[go[done]] = lam_table[go[done]]
        # a ray that starts exactly on the top slab above the surface is not a side-wall hit
        top_entry = (kind == 2) & (start <= lam_top + 1e-9)
        kind[top_entry] = 1
        ref = np.flatnonzero((kind == 1) & (prev < lam))
        if len(ref):
            a, b = prev[ref].copy(), lam[ref].copy()
            for _ in range(12):
                mid = 0.5 * (a + b)
                p = o + u[ref] * mid[:, None]
                below = p[:, 2] <= self.height(np.clip(p[:, 0], 0, self.L), np.clip(p[:, 1], 0, self.W))
                b = np.where(below, mid, b)
                a = np.where(below, a, mid)
            lam[ref] = b
        return lam, kind

    def visible(self, p: np.ndarray, v: np.ndarray, step_mm: float = 0.06, max_mm: float = 60.0) -> np.ndarray:
        """True where the ray from p (N, 3) along unit v (N, 3) or (3,) (going up) leaves the scene without hitting
        the plate. Points start 0.03 mm along the ray so a surface does not shadow itself."""
        v = np.ascontiguousarray(np.broadcast_to(v, p.shape))
        n = len(p)
        vis = np.ones(n, bool)
        up = v[:, 2] > 1e-6
        vis[~up] = False
        # only the stretch of the ray that is over the footprint and below the top of the plate can be blocked
        with np.errstate(divide="ignore", invalid="ignore"):
            lam_escape = np.where(up, (self.zmax - p[:, 2]) / np.where(up, v[:, 2], 1.0), 0.0)
        lin, lout = self.footprint_interval(p, v)
        lam = np.maximum(lin, 0.03)
        end = np.minimum(np.minimum(lout, lam_escape), max_mm)
        active = up & (lam <= end)
        while active.any():
            idx = np.flatnonzero(active)
            q = p[idx] + v[idx] * lam[idx, None]
            below = q[:, 2] < self._sample(self.z, np.clip(q[:, 0], 0, self.L), np.clip(q[:, 1], 0, self.W)) - 1e-6
            vis[idx[below]] = False
            lam[idx] += step_mm
            active[idx[below | (lam[idx] > end[idx])]] = False
        return vis


# ---- cables (capsules) ---------------------------------------------------------------------------------------

def _capsule_hit(o: np.ndarray, u: np.ndarray, pa: np.ndarray, pb: np.ndarray, r: float) -> np.ndarray:
    """Distance along rays o (3,) or (N, 3) + lam u (N, 3) to a capsule (segment pa-pb, radius r); inf = miss."""
    o = np.broadcast_to(o, u.shape)
    ba, oa = pb - pa, o - pa
    baba, bard, baoa = float(ba @ ba), u @ ba, oa @ ba
    rdoa, oaoa = np.einsum("ij,ij->i", u, oa), np.einsum("ij,ij->i", oa, oa)
    a = baba - bard * bard
    b = baba * rdoa - baoa * bard
    c = baba * oaoa - baoa * baoa - r * r * baba
    h = b * b - a * c
    out = np.full(len(u), np.inf)
    ok = (h >= 0) & (np.abs(a) > 1e-12)
    t = np.where(ok, (-b - np.sqrt(np.where(ok, h, 0.0))) / np.where(ok, a, 1.0), np.inf)
    y = baoa + t * bard
    body = ok & (y > 0) & (y < baba) & (t > 0)
    out[body] = t[body]
    cap = ok & ~body
    oc = np.where((y <= 0)[:, None], oa, o - pb)
    b2 = np.einsum("ij,ij->i", u, oc)
    h2 = b2 * b2 - (np.einsum("ij,ij->i", oc, oc) - r * r)
    t2 = -b2 - np.sqrt(np.where(h2 > 0, h2, 0.0))
    capok = cap & (h2 > 0) & (t2 > 0)
    out[capok] = t2[capok]
    return out


def _capsule_normal(p: np.ndarray, pa: np.ndarray, pb: np.ndarray) -> np.ndarray:
    ba = pb - pa
    s = np.clip(((p - pa) @ ba) / float(ba @ ba), 0.0, 1.0)
    n = p - (pa + s[:, None] * ba)
    return n / np.maximum(np.linalg.norm(n, axis=1, keepdims=True), 1e-9)


def _cable_segments(spec: Specimen, neg: dict) -> list[tuple[np.ndarray, np.ndarray, float]]:
    """Capsules of a cable given as plate (x, y) points: it lies on the plate's top where it is over the plate and
    on the table elsewhere, and drops over the plate's edge where it crosses it."""
    r = float(neg.get("radius_mm", 2.0))
    pts = np.array(neg["points"], float)
    L, W = spec.length_mm, spec.width_mm
    z_plate, z_table = 0.3 + r, -spec.thickness_mm + r
    level: list[tuple[np.ndarray, np.ndarray]] = []
    for a, b in zip(pts[:-1], pts[1:]):
        d = b - a
        cuts = {0.0, 1.0}
        for ax, lim, other_max in ((0, 0.0, W), (0, L, W), (1, 0.0, L), (1, W, L)):
            if abs(d[ax]) > 1e-12:
                tt = (lim - a[ax]) / d[ax]
                if 0.0 < tt < 1.0 and -1e-9 <= (a + tt * d)[1 - ax] <= other_max + 1e-9:
                    cuts.add(float(tt))
        ts = sorted(cuts)
        for t0, t1 in zip(ts[:-1], ts[1:]):
            m = a + 0.5 * (t0 + t1) * d
            z = z_plate if (0.0 <= m[0] <= L and 0.0 <= m[1] <= W) else z_table
            level.append((np.array([*(a + t0 * d), z]), np.array([*(a + t1 * d), z])))
    segs: list[tuple[np.ndarray, np.ndarray, float]] = []
    for k, (p0, p1) in enumerate(level):
        if k and abs(level[k - 1][1][2] - p0[2]) > 1e-6:
            segs.append((level[k - 1][1], p0, r))               # the drop at the plate's edge
        segs.append((p0, p1, r))
    return segs


# ---- flat negatives: albedo and labels in plate coordinates ---------------------------------------------------

def _dist_to_segment(x: np.ndarray, y: np.ndarray, p0, p1) -> tuple[np.ndarray, np.ndarray]:
    """(distance, signed side) of points to the segment p0-p1."""
    p0, p1 = np.asarray(p0, float), np.asarray(p1, float)
    d = p1 - p0
    L2 = float(d @ d)
    s = np.clip(((x - p0[0]) * d[0] + (y - p0[1]) * d[1]) / L2, 0.0, 1.0)
    dx, dy = x - (p0[0] + s * d[0]), y - (p0[1] + s * d[1])
    side = np.sign(dx * (-d[1]) + dy * d[0])
    return np.hypot(dx, dy), side


def paper_texture(neg: dict, px_per_mm: float = 8.0) -> np.ndarray:
    """Grey raster (0-255) of a sheet with printed lines of text: row 0 = the sheet's +y edge."""
    from PIL import Image, ImageDraw, ImageFont
    x0, y0, x1, y1 = neg["rect"]
    w, h = int(round((x1 - x0) * px_per_mm)), int(round((y1 - y0) * px_per_mm))
    img = Image.new("L", (w, h), int(neg.get("paper_gray", 238)))
    d = ImageDraw.Draw(img)
    for ln in neg.get("lines", []):
        size_px = max(6, int(round(ln.get("cap_height_mm", 2.0) * px_per_mm / 0.72)))     # cap height ~0.72 em
        try:
            font = ImageFont.truetype("DejaVuSans.ttf", size_px)
        except OSError:
            font = ImageFont.load_default(size_px)
        d.text((ln.get("x_mm", 4.0) * px_per_mm, h - ln["y_mm"] * px_per_mm - size_px), ln["text"],
               fill=int(ln.get("ink_gray", 40)), font=font)
    for ph in neg.get("photos", []):         # a printed photo block (darker textured rectangle), as on the crack prints
        px0, py0, px1, py1 = ph["rect"]
        rng = np.random.default_rng(int(ph.get("seed", 0)))
        hh, ww = int(round((py1 - py0) * px_per_mm)), int(round((px1 - px0) * px_per_mm))
        tex = ndimage.gaussian_filter(rng.normal(0, 1, (hh, ww)), 1.2)
        tex = np.clip(ph.get("gray", 105) + 22 * tex / max(tex.std(), 1e-9), 0, 255).astype(np.uint8)
        img.paste(Image.fromarray(tex), (int(round(px0 * px_per_mm)), h - int(round(py1 * px_per_mm))))
    return np.asarray(img, dtype=np.float64)


# ---- shading -------------------------------------------------------------------------------------------------

def _unit(v) -> np.ndarray:
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


class _Scene:
    """Everything a ray needs: the height field, the cables, the flat negatives and their textures."""

    def __init__(self, spec: Specimen, cfg: SceneConfig, seed: int):
        self.spec, self.cfg = spec, cfg
        self.hf = HeightField(spec)
        self.light = _unit(cfg.light_dir)
        self.cables = [seg for n in cfg.negatives if n["kind"] == "cable" for seg in _cable_segments(spec, n)]
        self.papers = []
        for n in cfg.negatives:
            if n["kind"] == "paper_text":
                tex = paper_texture(n)
                ink = np.zeros(tex.shape, bool)
                for ln in n.get("lines", []):                # the rows a line of print occupies, +- 1 mm
                    cap = ln.get("cap_height_mm", 2.0)
                    r1 = tex.shape[0] - int((ln["y_mm"] - 1.0) * 8)
                    r0 = tex.shape[0] - int((ln["y_mm"] + cap / 0.72 + 1.0) * 8)
                    ink[max(r0, 0):max(r1, 0)] = True
                line_band = ink & ndimage.maximum_filter((tex < 150).astype(np.uint8), size=17).astype(bool)
                self.papers.append((n, tex, line_band))
        self.lines = [n for n in cfg.negatives if n["kind"] == "bright_line"]
        self.tapes = [n for n in cfg.negatives if n["kind"] == "tape"]
        self.shadows = [n for n in cfg.negatives if n["kind"] == "shadow_edge"]
        rng = np.random.default_rng(seed)
        self.speckle = ndimage.gaussian_filter(rng.normal(0, 1, (int(spec.width_mm * 5) + 1, int(spec.length_mm * 5) + 1)), 0.8)
        self.speckle /= max(float(self.speckle.std()), 1e-9)
        ao_az = np.radians(np.arange(6) * 60.0 + 15.0)
        el = math.radians(55.0)
        self.ao_dirs = np.stack([np.cos(ao_az) * math.cos(el), np.sin(ao_az) * math.cos(el), np.full(6, math.sin(el))], 1)

    # geometry
    def trace(self, o: np.ndarray, u: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(lam, kind, cable index or -1): kind 0 table, 1 plate top/groove, 2 plate side, 3 cable."""
        lam, kind = self.hf.cast(o, u)
        which = np.full(len(u), -1, np.int16)
        for k, (pa, pb, r) in enumerate(self.cables):
            t = _capsule_hit(o, u, pa, pb, r)
            nearer = t < lam
            lam = np.where(nearer, t, lam)
            kind = np.where(nearer, 3, kind).astype(np.uint8)
            which[nearer] = k
        return lam, kind, which

    def lit(self, p: np.ndarray, v: np.ndarray) -> np.ndarray:
        vis = self.hf.visible(p, v)
        vb = np.broadcast_to(v, p.shape)
        for pa, pb, r in self.cables:
            t = _capsule_hit(p + 0.05 * vb, vb, pa, pb, r)
            vis &= ~np.isfinite(t)
        return vis

    # appearance
    def shade(self, o: np.ndarray, u: np.ndarray, lam: np.ndarray, kind: np.ndarray, which: np.ndarray
              ) -> tuple[np.ndarray, np.ndarray]:
        """(rgb float (N, 3) before the camera, label uint8 (N,)) for traced rays."""
        spec, cfg, hf = self.spec, self.cfg, self.hf
        p = o + u * lam[:, None]
        n = len(u)
        x, y, z = p[:, 0], p[:, 1], p[:, 2]
        albedo = np.tile(np.asarray(cfg.table_rgb, float), (n, 1))
        normal = np.tile(np.array([0.0, 0.0, 1.0]), (n, 1))
        label = np.full(n, LABEL_TABLE, np.uint8)
        top = kind == 1
        if top.any():
            xt, yt = np.clip(x[top], 0, hf.L), np.clip(y[top], 0, hf.W)
            normal[top] = hf.normal(xt, yt)
            dark = (z[top] < -spec.color_change_depth_mm) & (not spec.single_color)
            a = np.where(dark[:, None], DARK_RGB, LIGHT_RGB)
            sp = ndimage.map_coordinates(self.speckle, [yt * 5, xt * 5], order=1, mode="nearest")
            a = a * (1.0 + cfg.albedo_speckle * sp)[:, None]
            if cfg.fdm_line_amplitude:
                ph = 2 * math.pi * (xt + yt) / (math.sqrt(2.0) * cfg.fdm_line_pitch_mm)
                a = a * (1.0 + cfg.fdm_line_amplitude * np.sin(ph) * (z[top] > -0.5))[:, None]
            albedo[top] = a
            r, c, _ = spec.xy_to_pixel(xt, yt)
            lab = spec.labels[r, c]
            # a ray that enters the mouth lands on a wall or the floor: it shows the crack wherever it is below the
            # texture band, even if the hit's own (x, y) is just outside the mouth raster
            lab = np.where((z[top] < -0.9) & (lab == LABEL_SURFACE), LABEL_CRACK, lab)
            label[top] = lab
        side = kind == 2
        if side.any():
            xs, ys = x[side], y[side]
            dist = np.stack([xs, hf.L - xs, ys, hf.W - ys], axis=1)
            outward = np.array([[-1.0, 0, 0], [1.0, 0, 0], [0, -1.0, 0], [0, 1.0, 0]])[np.argmin(dist, axis=1)]
            normal[side] = outward
            dark = (z[side] < -spec.color_change_depth_mm) & (not spec.single_color)
            albedo[side] = np.where(dark[:, None], DARK_RGB, LIGHT_RGB)
            label[side] = LABEL_SIDE
        table = kind == 0
        for neg, tex, line_band in self.papers:
            x0, y0, x1, y1 = neg["rect"]
            m = table & (x >= x0) & (x < x1) & (y >= y0) & (y < y1)
            if m.any():
                tr, tc = (y1 - y[m]) * 8.0 - 0.5, (x[m] - x0) * 8.0 - 0.5
                g = ndimage.map_coordinates(tex, [tr, tc], order=1, mode="nearest")
                albedo[m] = g[:, None] * np.array([1.0, 1.0, 0.98])
                on_line = line_band[np.clip(np.rint(tr).astype(int), 0, tex.shape[0] - 1),
                                    np.clip(np.rint(tc).astype(int), 0, tex.shape[1] - 1)]
                label[m] = np.where(on_line, LABEL_TEXT, LABEL_PAPER)
        flat = top | table                                   # tape, bright lines and shadow edges lie on flat things
        for neg in self.tapes:
            d, _ = _dist_to_segment(x, y, neg["p0"], neg["p1"])
            on = flat & (d <= neg.get("width_mm", 18.0) / 2) & (label != LABEL_CRACK) & (label != LABEL_FIDUCIAL)
            albedo[on] = np.asarray(neg.get("rgb", (196.0, 178.0, 140.0)))
            seam = on & (d <= neg.get("seam_mm", 0.6) / 2)
            albedo[seam] = np.asarray(neg.get("seam_rgb", (70.0, 60.0, 48.0)))
            label[seam] = LABEL_TAPE_SEAM
        cab = kind == 3
        for k, (pa, pb, r) in enumerate(self.cables):
            m = cab & (which == k)
            if m.any():
                normal[m] = _capsule_normal(p[m], pa, pb)
                albedo[m] = np.array([26.0, 26.0, 29.0])
                label[m] = LABEL_CABLE
        # light
        ndl = np.clip(normal @ self.light, 0.0, None)
        vis = np.ones(n, bool)
        need = ndl > 0
        vis[need] = self.lit(p[need] + 0.02 * normal[need], self.light)
        direct = cfg.direct * ndl * vis
        label[table & ~vis & (label == LABEL_TABLE)] = LABEL_PLATE_SHADOW
        for neg in self.shadows:
            pt, nrm = np.asarray(neg["point"], float), _unit(list(neg["normal"]) + [0.0])[:2]
            sd = (x - pt[0]) * nrm[0] + (y - pt[1]) * nrm[1]                 # > 0 = in the shadow
            soft = max(float(neg.get("soft_mm", 0.8)), 1e-3)
            f = np.clip(0.5 + sd / soft, 0.0, 1.0)
            direct = direct * (1.0 - f * (1.0 - float(neg.get("strength", 0.25))))
            band = flat & (np.abs(sd) <= max(soft, 1.0)) & ((label == LABEL_SURFACE) | (label == LABEL_TABLE))
            label[band] = LABEL_SHADOW_EDGE
        ao = np.ones(n)
        deep = top & (z < -0.3)
        if deep.any():
            pd = p[deep] + 0.02 * normal[deep]
            ao[deep] = 0.18 + 0.82 * np.mean([self.lit(pd, d) for d in self.ao_dirs], axis=0)
        rgb = albedo * (cfg.ambient * ao + direct)[:, None] * cfg.exposure
        for neg in self.lines:
            d, _ = _dist_to_segment(x, y, neg["p0"], neg["p1"])
            w = float(neg.get("width_mm", 1.0))
            g = np.exp(-0.5 * (d / (w / 2.355)) ** 2) * flat
            rgb = rgb + (float(neg.get("gain", 150.0)) * g)[:, None]
            on = flat & (d <= w / 2) & ((label == LABEL_SURFACE) | (label == LABEL_TABLE))
            label[on] = LABEL_BRIGHT_LINE
        return rgb, label


def render(spec: Specimen, R: np.ndarray, t: np.ndarray, *, intrinsics: dict | None = None,
           scene: SceneConfig | None = None, depth_model: DepthModel | None = None, seed: int = 0,
           supersample: int = 2, burst: int = 1) -> Rendered:
    """One synthetic D405 frame of `spec` seen from pose (R, t). burst > 1 adds burst - 1 further depth frames of the
    same view in `burst_depth_u16`: the geometry is traced once, the sensor model (noise, dropouts, flying pixels)
    is drawn again for each. The real camera's error is uncorrelated from frame to frame (measured); that its
    dropouts are too is an assumption."""
    intr_d = intrinsics or dict(D405_COLOR_848)
    cfg, dm = scene or SceneConfig(), depth_model or DepthModel()
    intr = geometry.Intrinsics.from_stream_dict({"width": intr_d["width"], "height": intr_d["height"], "intrinsics": intr_d})
    H, W = intr.height, intr.width
    sc = _Scene(spec, cfg, seed)
    rng = np.random.default_rng(seed)
    centre = -(R.T @ t) * 1000.0                             # camera centre, plate mm

    def rays(dr: float, dc: float) -> tuple[np.ndarray, np.ndarray]:
        rr, cc = np.indices((H, W), dtype=np.float64)
        r3 = geometry.deproject_pixels(intr, rr + dr, cc + dc, 1.0).reshape(-1, 3)
        norm = np.linalg.norm(r3, axis=1)
        return (r3 / norm[:, None]) @ R, norm                # unit directions in the plate frame, |ray| at z_cam = 1

    # geometry and labels at the pixel centres
    u0, norm0 = rays(0.0, 0.0)
    if (u0[:, 2] > -0.05).any():
        raise ValueError("the camera does not look down at the plate for every pixel (tilt too large for this view)")
    lam0, kind0, which0 = sc.trace(centre, u0)
    hit0 = centre + u0 * lam0[:, None]
    rgb0, label0 = sc.shade(centre, u0, lam0, kind0, which0)
    depth_true = (lam0 / norm0 * 1e-3).reshape(H, W)         # metres along the optical axis
    # colour: supersampled
    if supersample > 1:
        acc = np.zeros((H * W, 3))
        offs = (np.arange(supersample) + 0.5) / supersample - 0.5
        for dr in offs:
            for dc in offs:
                u, _ = rays(dr, dc)
                lam, kind, which = sc.trace(centre, u)
                acc += sc.shade(centre, u, lam, kind, which)[0]
        color = (acc / supersample ** 2).reshape(H, W, 3)
    else:
        color = rgb0.reshape(H, W, 3)
    clean = np.stack([ndimage.gaussian_filter(color[..., k], cfg.blur_sigma_px) for k in range(3)], axis=2)
    noisy = clean + rng.normal(0.0, cfg.noise_gray, clean.shape)
    rgb = np.clip(np.round(noisy), 0, 255).astype(np.uint8)

    # the crack mouth through the plate's top plane (what a detection is scored against)
    lam_plane = (0.0 - centre[2]) / u0[:, 2]
    pxy = (centre + u0 * lam_plane[:, None])[:, :2]
    r, c, inside = spec.xy_to_pixel(pxy[:, 0], pxy[:, 1])
    gt_mask = (spec.mask[r, c] & inside).reshape(H, W)

    depth_u16, dinfo = simulate_depth(depth_true, clean @ np.array([0.299, 0.587, 0.114]), sc, hit0, kind0, R, t,
                                      dm, rng)
    gray_clean = clean @ np.array([0.299, 0.587, 0.114])
    more = [simulate_depth(depth_true, gray_clean, sc, hit0, kind0, R, t, dm, np.random.default_rng([seed, k]))[0]
            for k in range(1, max(int(burst), 1))]
    info = {"depth_model": dm.__dict__ | {"noise_corr_sigma_px": list(dm.noise_corr_sigma_px)}, "seed": seed,
            "supersample": supersample, **dinfo}
    return Rendered(rgb=rgb, depth_u16=depth_u16, depth_scale=dm.depth_unit_m, depth_true_m=depth_true.astype(np.float32),
                    labels=label0.reshape(H, W), gt_mask=gt_mask, plate_xy_mm=pxy.reshape(H, W, 2).astype(np.float32),
                    hit_xyz_mm=hit0.reshape(H, W, 3).astype(np.float32), R=R, t=t, intrinsics=intr_d, info=info,
                    burst_depth_u16=more or None)


def _fill_nearest(a: np.ndarray, valid: np.ndarray) -> np.ndarray:
    if valid.all() or not valid.any():
        return a
    idx = ndimage.distance_transform_edt(~valid, return_distances=False, return_indices=True)
    return a[tuple(idx)]


def simulate_depth(depth_true: np.ndarray, gray: np.ndarray, sc: _Scene, hit: np.ndarray, kind: np.ndarray,
                   R: np.ndarray, t: np.ndarray, dm: DepthModel, rng: np.random.Generator) -> tuple[np.ndarray, dict]:
    """The depth map a D405 would report for the exact depth `depth_true` (see the module docstring)."""
    H, W = depth_true.shape
    disp = dm.fb_px_m / depth_true
    # 1. occlusion: the right imager, baseline along camera +x
    right = (R.T @ (np.array([dm.baseline_m, 0.0, 0.0]) - t)) * 1000.0
    v = right - hit
    v /= np.linalg.norm(v, axis=1, keepdims=True)
    off = np.where((kind == 1)[:, None], np.array([0.0, 0.0, 0.02]), 0.0)
    seen = sc.lit(hit + off, v).reshape(H, W)
    # 2. disparity gradient limit
    gy, gx = np.gradient(disp)
    steep = np.hypot(gx, gy) > dm.max_disparity_gradient
    valid = seen & ~steep
    # 3. the matcher's window: the dominant surface wins
    filled = _fill_nearest(disp, valid)
    win = ndimage.median_filter(filled, size=dm.window_px, mode="nearest")
    support = ndimage.uniform_filter(valid.astype(np.float64), size=dm.window_px, mode="nearest")
    valid = valid & (support >= dm.min_window_valid)
    # 4. flying pixels: some pixels next to a depth edge keep a blend of both sides
    edge = ndimage.binary_dilation(~valid, iterations=1) & valid
    fly = edge & (rng.random((H, W)) < dm.flying_pixel_fraction)
    blend = ndimage.gaussian_filter(filled, 1.5)
    win = np.where(fly, blend, win)
    # 5. dark regions: more noise, and blob-shaped dropouts
    darkness = np.clip((dm.dark_gray - gray) / dm.dark_gray, 0.0, 1.0)
    blob = ndimage.gaussian_filter(rng.normal(0, 1, (H, W)), 1.3)
    u_blob = (np.argsort(np.argsort(blob.ravel())) / blob.size).reshape(H, W)           # uniform, spatially smooth
    valid &= ~(u_blob < dm.dark_dropout * darkness)
    hole = ndimage.gaussian_filter(rng.normal(0, 1, (H, W)), 1.0)
    valid &= ~(hole > np.quantile(hole, 1.0 - dm.random_hole_fraction))
    # 6. correlated disparity noise, quantisation
    nz = ndimage.gaussian_filter(rng.normal(0, 1, (H, W)), dm.noise_corr_sigma_px)
    nz *= dm.disparity_sigma_px / max(float(nz.std()), 1e-12)
    d = win + nz * (1.0 + (dm.dark_noise_gain - 1.0) * darkness)
    d = np.round(d * dm.subpixel_levels) / dm.subpixel_levels
    z = dm.fb_px_m / np.maximum(d, 1e-6)
    valid &= (z >= dm.min_depth_m) & (z < 65535 * dm.depth_unit_m)
    out = np.where(valid, np.round(z / dm.depth_unit_m), 0).astype(np.uint16)
    err = (out[valid].astype(np.float64) * dm.depth_unit_m - depth_true[valid]) * 1000.0
    info = {"depth_valid_fraction": round(float(valid.mean()), 4),
            "depth_occluded_fraction": round(float((~seen).mean()), 4),
            "depth_error_mm_rms_all_valid": round(float(np.sqrt(np.mean(err ** 2))), 4) if err.size else None}
    return out, info


def rectified_intrinsics(intr: dict | None = None) -> dict:
    """The same pinhole without distortion: what the D405's rectified left/right ("Infrared 1/2") streams have."""
    d = dict(intr or D405_COLOR_848)
    d["coeffs"] = [0.0] * 5
    return d


def render_pair(spec: Specimen, R: np.ndarray, t: np.ndarray, *, scene: SceneConfig | None = None,
                depth_model: DepthModel | None = None, seed: int = 0, supersample: int = 2, frames: int = 1,
                intrinsics: dict | None = None) -> tuple[Rendered, np.ndarray]:
    """A rectified left/right pair of the view (R, t): the left frame as `render` gives it (distortion-free
    intrinsics) and the right imager's colour image, one baseline along camera +x. Both are ray-traced, so the pair
    carries the true parallax, occlusion and shading of the groove: a stereo matcher run on it is tested on images,
    not on `simulate_depth`'s assumptions. frames > 1 gives the mean of that many frames from a still camera (the
    image noise is divided by sqrt(frames))."""
    import dataclasses
    dm = depth_model or DepthModel()
    cfg = scene or SceneConfig()
    cfg = dataclasses.replace(cfg, noise_gray=cfg.noise_gray / math.sqrt(max(int(frames), 1)))
    intr = rectified_intrinsics(intrinsics)
    left = render(spec, R, t, intrinsics=intr, scene=cfg, depth_model=dm, seed=seed, supersample=supersample)
    right = render(spec, R, np.asarray(t, float) - np.array([dm.baseline_m, 0.0, 0.0]), intrinsics=intr, scene=cfg,
                   depth_model=dm, seed=seed + 7919, supersample=supersample)
    return left, right.rgb


# ---- frame files ---------------------------------------------------------------------------------------------

FRAME_SCHEMA = "crackvision.synthetic_frame/1"


def save_frame(out_dir, name: str, r: Rendered, extra: dict[str, Any] | None = None) -> dict:
    """<name>_color.png, _depth.png (16-bit), _gt_mask.png, _labels.png, _depth_true.npy and <name>.json."""
    import json
    from pathlib import Path
    from PIL import Image
    from crackvision.recording import _write_depth_png
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    Image.fromarray(r.rgb).save(out / f"{name}_color.png")
    _write_depth_png(r.depth_u16, out / f"{name}_depth.png")
    Image.fromarray((r.gt_mask * 255).astype(np.uint8)).save(out / f"{name}_gt_mask.png")
    Image.fromarray(r.labels).save(out / f"{name}_labels.png")
    np.save(out / f"{name}_depth_true.npy", r.depth_true_m)
    doc = {"schema": FRAME_SCHEMA, "name": name, "synthetic": True, "color_intrinsics": r.intrinsics,
           "depth_scale_m_per_unit": r.depth_scale, "aligned_to": "color",
           "pose": {"R": np.round(r.R, 9).tolist(), "t_m": np.round(r.t, 9).tolist(),
                    "convention": "p_cam = R @ p_plate + t, metres"},
           "label_names": {str(k): v for k, v in LABEL_NAMES.items()}, "render": r.info, **(extra or {})}
    (out / f"{name}.json").write_text(json.dumps(doc, indent=1) + "\n")
    return doc
