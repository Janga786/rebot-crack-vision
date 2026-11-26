"""crackvision.specimen — loader for a printed crack specimen's ground truth (`crackvision.specimen/1`).

A specimen folder (specimens/crack_01/, written by specimens/generate.py) holds crack.json, mask.png, depth_gt.npy and
the print model <name>.stl. This module reads them into one object and adds what the evaluation needs on top:

  - the plate frame's raster rule (crack.json `raster.pixel_rule`): pixel (r, c) has its centre at
    x = (c + 0.5) / px_per_mm, y = width_mm - (r + 0.5) / px_per_mm; row 0 is the +y edge;
  - a label raster in that frame: surface, crack, pit, spall, fiducial (what a detection landed on);
  - the node heightmap z[j, i] at (x, y) = (i, j) * grid_mm, read back from the STL's top surface, so a renderer
    ray-casts exactly the geometry that is printed.

The tracked package is specimens/<name>_specimen.zip; `ensure_extracted` unpacks it next to itself when the folder
is missing (the extracted folder is git-ignored). Nothing here depends on specimens/generate.py.
"""

from __future__ import annotations

import json
import zipfile
from dataclasses import dataclass, field
from functools import cached_property
from pathlib import Path

import numpy as np

SCHEMA = "crackvision.specimen/1"
LABEL_SURFACE, LABEL_CRACK, LABEL_PIT, LABEL_SPALL, LABEL_FIDUCIAL = 1, 2, 3, 4, 5
LABEL_NAMES = {0: "off_plate", LABEL_SURFACE: "plain_surface", LABEL_CRACK: "crack", LABEL_PIT: "pit",
               LABEL_SPALL: "spall", LABEL_FIDUCIAL: "fiducial"}


class SpecimenError(Exception):
    """The specimen folder is missing, incomplete or not a crackvision.specimen/1 package."""


@dataclass
class CenterlineGT:
    id: str
    kind: str
    parent: str | None
    xy_mm: np.ndarray            # (N, 2)
    width_mm: np.ndarray         # (N,)
    depth_mm: np.ndarray         # (N,) read back from the heightmap
    depth_nominal_mm: np.ndarray

    @property
    def length_mm(self) -> float:
        return float(np.linalg.norm(np.diff(self.xy_mm, axis=0), axis=1).sum())

    def dense(self, step_mm: float = 0.1) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(xy, width, depth) resampled every step_mm of arc length (linear between the listed points)."""
        seg = np.linalg.norm(np.diff(self.xy_mm, axis=0), axis=1)
        s = np.concatenate([[0.0], np.cumsum(seg)])
        q = np.arange(0.0, s[-1] + 1e-9, step_mm)
        xy = np.stack([np.interp(q, s, self.xy_mm[:, 0]), np.interp(q, s, self.xy_mm[:, 1])], axis=1)
        return xy, np.interp(q, s, self.width_mm), np.interp(q, s, self.depth_mm)


@dataclass
class Specimen:
    name: str
    kind: str
    dir: Path
    doc: dict
    mask: np.ndarray             # bool (H, W), plate raster
    depth_gt_mm: np.ndarray      # float32 (H, W), crack depth below the nominal top, 0 outside the mask
    centerlines: list[CenterlineGT] = field(default_factory=list)

    # ---- plate geometry ----
    @property
    def length_mm(self) -> float:
        return float(self.doc["plate"]["length_mm"])

    @property
    def width_mm(self) -> float:
        return float(self.doc["plate"]["width_mm"])

    @property
    def thickness_mm(self) -> float:
        return float(self.doc["plate"]["thickness_mm"])

    @property
    def px_per_mm(self) -> float:
        return float(self.doc["raster"]["px_per_mm"])

    @property
    def grid_mm(self) -> float:
        return float(self.doc.get("config", {}).get("grid_mm", 0.2))

    @property
    def color_change_depth_mm(self) -> float:
        return float(self.doc.get("config", {}).get("color_change_depth_mm", 1.0))

    @property
    def single_color(self) -> bool:
        return bool(self.doc.get("config", {}).get("single_color", False))

    @property
    def fiducials_mm(self) -> np.ndarray:
        """(N, 2) plate xy of the fiducial holes, in id order."""
        f = sorted(self.doc["fiducials"], key=lambda d: d["id"])
        return np.array([[d["x_mm"], d["y_mm"]] for d in f], dtype=float)

    @property
    def fiducial_diameter_mm(self) -> float:
        return float(self.doc["fiducials"][0]["diameter_mm"])

    def centerline(self, cid: str) -> CenterlineGT:
        for c in self.centerlines:
            if c.id == cid:
                return c
        raise KeyError(cid)

    # ---- rasters ----
    def pixel_centres(self) -> tuple[np.ndarray, np.ndarray]:
        """(x, y) mm of every plate-raster pixel centre."""
        h, w = self.mask.shape
        x = (np.arange(w) + 0.5) / self.px_per_mm
        y = self.width_mm - (np.arange(h) + 0.5) / self.px_per_mm
        return np.meshgrid(x, y)

    def xy_to_pixel(self, x, y) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """(row, col, inside) of plate points; rows/cols are clipped, `inside` says whether the point is on the plate."""
        h, w = self.mask.shape
        x, y = np.asarray(x, float), np.asarray(y, float)
        inside = (x >= 0) & (x < self.length_mm) & (y > 0) & (y <= self.width_mm)
        r = np.floor((self.width_mm - y) * self.px_per_mm).astype(int)
        c = np.floor(x * self.px_per_mm).astype(int)
        return np.clip(r, 0, h - 1), np.clip(c, 0, w - 1), inside

    @cached_property
    def labels(self) -> np.ndarray:
        """uint8 plate raster: LABEL_SURFACE everywhere, then pits, spalls, fiducials and (last) the crack mask."""
        X, Y = self.pixel_centres()
        lab = np.full(self.mask.shape, LABEL_SURFACE, np.uint8)
        for p in self.doc.get("pits", []):
            lab[np.hypot(X - p["x_mm"], Y - p["y_mm"]) <= p["diameter_mm"] / 2] = LABEL_PIT
        for s in self.doc.get("spalls", []):
            lab[np.hypot(X - s["x_mm"], Y - s["y_mm"]) <= s["radius_mm"]] = LABEL_SPALL
        for f in self.doc.get("fiducials", []):
            lab[np.hypot(X - f["x_mm"], Y - f["y_mm"]) <= f["diameter_mm"] / 2] = LABEL_FIDUCIAL
        lab[self.mask] = LABEL_CRACK
        return lab

    @cached_property
    def heightmap(self) -> np.ndarray:
        """Node heightmap z[j, i] (mm) at (x, y) = (i, j) * grid_mm, from the STL's top surface."""
        return heightmap_from_stl(self.dir / f"{self.name}.stl", self.length_mm, self.width_mm, self.grid_mm,
                                  self.thickness_mm)


def heightmap_from_stl(stl: Path, length_mm: float, width_mm: float, grid_mm: float, thickness_mm: float) -> np.ndarray:
    """The generator writes a heightmap mesh (specimens/generate.py heightmap_to_mesh): every top vertex sits on a
    grid node. Read the nodes back; refuse a mesh that is not one (a node without a vertex, or two heights on one)."""
    import trimesh
    if not stl.is_file():
        raise SpecimenError(f"{stl} not found")
    v = np.asarray(trimesh.load(stl, process=False).vertices, dtype=np.float64)
    ny, nx = int(round(width_mm / grid_mm)) + 1, int(round(length_mm / grid_mm)) + 1
    i, j = np.rint(v[:, 0] / grid_mm).astype(int), np.rint(v[:, 1] / grid_mm).astype(int)
    on_grid = (np.abs(v[:, 0] - i * grid_mm) < 1e-3) & (np.abs(v[:, 1] - j * grid_mm) < 1e-3)
    top = on_grid & (v[:, 2] > -thickness_mm + 1e-6) & (i >= 0) & (i < nx) & (j >= 0) & (j < ny)
    z = np.full((ny, nx), np.nan)
    z[j[top], i[top]] = v[top, 2]
    zmax = np.full((ny, nx), -np.inf)
    np.maximum.at(zmax, (j[top], i[top]), v[top, 2])
    zmin = np.full((ny, nx), np.inf)
    np.minimum.at(zmin, (j[top], i[top]), v[top, 2])
    if np.isnan(z).any():
        raise SpecimenError(f"{stl.name}: {int(np.isnan(z).sum())} grid nodes have no top vertex: not a heightmap mesh")
    if float((zmax - zmin).max()) > 1e-4:
        raise SpecimenError(f"{stl.name}: a grid node carries two heights: not a heightmap mesh")
    return z


def ensure_extracted(specimens_dir: Path, name: str) -> Path:
    """specimens/<name>/ ; unpacked from specimens/<name>_specimen.zip if it is not there yet."""
    d = Path(specimens_dir) / name
    if (d / "crack.json").is_file():
        return d
    z = Path(specimens_dir) / f"{name}_specimen.zip"
    if not z.is_file():
        raise SpecimenError(f"neither {d}/crack.json nor {z} exists")
    with zipfile.ZipFile(z) as zf:
        bad = [n for n in zf.namelist() if n.startswith("/") or ".." in Path(n).parts or not n.startswith(f"{name}/")]
        if bad:
            raise SpecimenError(f"{z.name}: unexpected member {bad[0]!r}")
        zf.extractall(specimens_dir)
    return d


def load_specimen(path: Path) -> Specimen:
    """Read a specimen folder. Raises SpecimenError on anything that does not match the schema."""
    from PIL import Image
    d = Path(path)
    cj = d / "crack.json"
    if not cj.is_file():
        raise SpecimenError(f"{cj} not found")
    doc = json.loads(cj.read_text())
    if doc.get("schema") != SCHEMA:
        raise SpecimenError(f"{cj}: schema {doc.get('schema')!r}, expected {SCHEMA!r}")
    h, w = doc["raster"]["shape_hw"]
    mask = np.asarray(Image.open(d / "mask.png")) > 0
    depth = np.load(d / "depth_gt.npy", allow_pickle=False).astype(np.float32)
    if mask.shape != (h, w) or depth.shape != (h, w):
        raise SpecimenError(f"{d}: mask {mask.shape} / depth {depth.shape} do not match crack.json {(h, w)}")
    if len(doc.get("fiducials", [])) < 4:
        raise SpecimenError(f"{d}: fewer than four fiducials in crack.json")
    lines = [CenterlineGT(c["id"], c["kind"], c.get("parent"), np.array(c["points_mm"], float),
                          np.array(c["width_mm"], float), np.array(c["depth_mm"], float),
                          np.array(c.get("depth_nominal_mm", c["depth_mm"]), float)) for c in doc.get("centerlines", [])]
    return Specimen(name=doc["name"], kind=doc["kind"], dir=d, doc=doc, mask=mask, depth_gt_mm=depth, centerlines=lines)
