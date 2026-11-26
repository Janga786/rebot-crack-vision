"""crackvision.multiframe — confirm a crack only where several frames agree, and fuse their 3D centerlines.

One frame can be wrong in ways the next one is not: a speck that flickers, a component the gate accepts once, a
centerline pixel that lands half a pixel to the side. This module keeps a **consensus map** of crack centerline
points in a common frame:

  - every frame contributes the 3D centerline points of its accepted components (crackvision.crack_path3d), moved
    into the common frame by that frame's camera pose: FK + hand-eye for the arm (base_link), or the specimen's
    fiducials (plate frame), or identity for a burst at one pose (camera frame);
  - the points fall into cells of `cell_mm`; each cell keeps a recursive weighted mean (the information form of a
    static Kalman filter: mean += w / (W + w) * (z - mean), with w = 1 / sigma^2 of that observation, sigma from the
    measured depth noise and the pixel footprint at that distance, so a close view counts for more);
  - a fused point is **confirmed** when enough of the frames that had it in view saw a crack there
    (`min_frames`, `min_frame_fraction`), and, when it was in view from at least `min_poses` distinct poses, when
    at least that many poses saw it. "In view" is decided by projecting the point into each frame.

What this buys and what it does not: a detection that appears in one frame or from one pose only is dropped, and the
centerline's sideways error averages down. A false positive that is fixed in the world and detected every time (a
line of print, a tape seam) is confirmed like a crack; the gates in crack_filter are what reject those.

Across poses the common frame is only as good as the camera pose: `pose_slack_mm` widens the matching distance
between different poses (use the hand-eye uncertainty: several mm with the CAD transform, about a millimetre once it
is calibrated or when the specimen's fiducials give the pose).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any

import numpy as np
from scipy.spatial import cKDTree

from crackvision import geometry

NOISE_K_MM_PER_M2 = 5.46            # measured (tools/measure_depth_noise.py): sigma_z = k z^2


@dataclass
class TrackParams:
    cell_mm: float = 1.0                # consensus grid
    match_mm: float = 1.5               # a frame supports a fused point when it has a centerline point this close
    pose_slack_mm: float = 0.0          # added to match_mm between different poses (camera pose uncertainty)
    min_frames: int = 2                 # frames that must agree ...
    min_frame_fraction: float = 0.6     # ... and their share of the frames that had the point in view
    min_poses: int = 2                  # distinct poses that must agree, when that many had the point in view
    view_margin_px: int = 12            # a point this close to the image edge does not count as "in view"
    min_polyline_mm: float = 5.0        # confirmed pieces shorter than this are not returned as polylines

    @classmethod
    def from_config(cls, cfg: Any) -> "TrackParams":
        raw = cfg if isinstance(cfg, dict) else (getattr(cfg, "raw", {}) or {})
        section = dict(raw.get("multiframe", {}) or {})
        known = {f for f in cls.__dataclass_fields__}
        return cls(**{k: v for k, v in section.items() if k in known})


@dataclass
class Observation:
    """One frame's accepted crack centerlines."""
    frame_id: str
    pose_id: str                        # frames taken from the same camera pose share it
    T_common_cam: np.ndarray            # (4, 4): camera optical frame -> common frame
    intrinsics: geometry.Intrinsics
    points_cam_m: np.ndarray            # (N, 3) valid lifted centerline points
    width_mm: np.ndarray | None = None  # (N,)

    @classmethod
    def from_paths(cls, frame_id: str, pose_id: str, T_common_cam: np.ndarray, intrinsics: geometry.Intrinsics,
                   paths: list[dict]) -> "Observation":
        """From crackvision.crack_path3d.paths_for_eval output (only the valid points are kept)."""
        pts, wid = [], []
        for p in paths or []:
            v = np.asarray(p["valid"], bool)
            pts.append(np.asarray(p["points_cam_m"], float)[v])
            wid.append(np.asarray(p.get("width_mm", np.full(len(v), np.nan)), float)[v])
        return cls(frame_id, pose_id, np.asarray(T_common_cam, float), intrinsics,
                   np.concatenate(pts) if pts else np.empty((0, 3)), np.concatenate(wid) if wid else np.empty(0))


@dataclass
class Fused:
    points_m: np.ndarray                # (M, 3) fused centerline points, common frame
    sigma_mm: np.ndarray                # (M,) standard deviation of the fused position (from the weights)
    width_mm: np.ndarray                # (M,) weighted mean width (NaN if never given)
    frames_support: np.ndarray          # (M,) frames with a centerline point within the matching distance
    frames_in_view: np.ndarray
    poses_support: np.ndarray
    poses_in_view: np.ndarray
    confirmed: np.ndarray               # (M,) bool
    polylines: list[np.ndarray] = field(default_factory=list)     # ordered confirmed pieces, (K, 3) each

    @property
    def confirmed_points_m(self) -> np.ndarray:
        return self.points_m[self.confirmed]


def observation_sigma_mm(z_m: np.ndarray, f_px: float) -> np.ndarray:
    """One centerline point's position uncertainty: depth noise along the ray and half a pixel sideways."""
    return np.hypot(NOISE_K_MM_PER_M2 * z_m * z_m, 0.5 * 1000.0 * z_m / f_px)


class ConsensusMap:
    """The recursive map. `add` a frame at a time; `fuse` whenever a result is wanted."""

    def __init__(self, params: TrackParams | None = None):
        self.P = params or TrackParams()
        self._mean: dict[tuple[int, int, int], np.ndarray] = {}
        self._w: dict[tuple[int, int, int], float] = {}
        self._wid: dict[tuple[int, int, int], tuple[float, float]] = {}
        self._obs: list[tuple[Observation, np.ndarray]] = []       # (observation, its points in the common frame)

    def add(self, obs: Observation) -> None:
        T = obs.T_common_cam
        pts = obs.points_cam_m @ T[:3, :3].T + T[:3, 3] if len(obs.points_cam_m) else np.empty((0, 3))
        self._obs.append((obs, pts))
        if not len(pts):
            return
        f = 0.5 * (obs.intrinsics.fx + obs.intrinsics.fy)
        w = 1.0 / observation_sigma_mm(obs.points_cam_m[:, 2], f) ** 2
        keys = np.floor(pts * 1000.0 / self.P.cell_mm).astype(np.int64)
        wid = obs.width_mm if obs.width_mm is not None and len(obs.width_mm) == len(pts) else np.full(len(pts), np.nan)
        for k, p, wi, wd in zip(map(tuple, keys), pts, w, wid):
            W = self._w.get(k, 0.0)
            m = self._mean.get(k)
            self._mean[k] = p.copy() if m is None else m + (wi / (W + wi)) * (p - m)      # recursive weighted mean
            self._w[k] = W + wi
            if np.isfinite(wd):
                sw, sm = self._wid.get(k, (0.0, 0.0))
                self._wid[k] = (sw + wi, sm + wi * wd)

    @property
    def frames(self) -> int:
        return len(self._obs)

    def fuse(self) -> Fused:
        P = self.P
        keys = list(self._mean)
        if not keys:
            z = np.zeros(0, int)
            return Fused(np.empty((0, 3)), np.empty(0), np.empty(0), z, z, z, z, np.zeros(0, bool))
        pts = np.array([self._mean[k] for k in keys])
        sigma = 1.0 / np.sqrt(np.array([self._w[k] for k in keys]))
        width = np.array([self._wid[k][1] / self._wid[k][0] if k in self._wid else np.nan for k in keys])
        # two cells can hold the same stretch of crack split by the grid: merge means closer than half a cell
        pts, sigma, width = _merge_close(pts, sigma, width, 0.5 * P.cell_mm * 1e-3)
        M = len(pts)
        pose_ids = sorted({o.pose_id for o, _ in self._obs})
        f_sup, f_in = np.zeros(M, int), np.zeros(M, int)
        p_sup = np.zeros((M, len(pose_ids)), bool)
        p_in = np.zeros((M, len(pose_ids)), bool)
        # which pose first put a point where: the matching distance grows by pose_slack between different poses
        own_pose = self._nearest_pose(pts, pose_ids)
        for obs, op in self._obs:
            j = pose_ids.index(obs.pose_id)
            Tinv = np.linalg.inv(obs.T_common_cam)
            pc = pts @ Tinv[:3, :3].T + Tinv[:3, 3]
            intr = obs.intrinsics
            with np.errstate(divide="ignore", invalid="ignore"):
                u = pc[:, 0] / pc[:, 2] * intr.fx + intr.ppx
                v = pc[:, 1] / pc[:, 2] * intr.fy + intr.ppy
            in_view = (pc[:, 2] > 0) & (u >= P.view_margin_px) & (u <= intr.width - 1 - P.view_margin_px) \
                & (v >= P.view_margin_px) & (v <= intr.height - 1 - P.view_margin_px)
            f_in += in_view
            p_in[:, j] |= in_view
            if len(op):
                d, _ = cKDTree(op).query(pts)
                tol = (P.match_mm + np.where(own_pose == j, 0.0, P.pose_slack_mm)) * 1e-3
                sup = d <= tol
                f_sup += sup
                p_sup[:, j] |= sup
        n_pin, n_psup = p_in.sum(axis=1), p_sup.sum(axis=1)
        confirmed = (f_sup >= P.min_frames) & (f_sup >= P.min_frame_fraction * np.maximum(f_in, 1)) \
            & ((n_pin < P.min_poses) | (n_psup >= P.min_poses))
        out = Fused(pts, sigma, width, f_sup, f_in, n_psup, n_pin, confirmed)
        out.polylines = order_polylines(pts[confirmed], 1.8 * P.cell_mm * 1e-3, P.min_polyline_mm * 1e-3)
        return out

    def _nearest_pose(self, pts: np.ndarray, pose_ids: list[str]) -> np.ndarray:
        best, owner = np.full(len(pts), np.inf), np.zeros(len(pts), int)
        for obs, op in self._obs:
            if len(op):
                d, _ = cKDTree(op).query(pts)
                closer = d < best
                best[closer], owner[closer] = d[closer], pose_ids.index(obs.pose_id)
        return owner


def _merge_close(pts: np.ndarray, sigma: np.ndarray, width: np.ndarray, radius_m: float
                 ) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    pairs = cKDTree(pts).query_pairs(radius_m, output_type="ndarray")
    if not len(pairs):
        return pts, sigma, width
    keep = np.ones(len(pts), bool)
    w = 1.0 / sigma ** 2
    pts, width = pts.copy(), width.copy()
    for i, j in pairs:
        if keep[i] and keep[j]:
            tot = w[i] + w[j]
            pts[i] = (w[i] * pts[i] + w[j] * pts[j]) / tot
            if np.isfinite(width[i]) and np.isfinite(width[j]):
                width[i] = (w[i] * width[i] + w[j] * width[j]) / tot
            elif np.isfinite(width[j]):
                width[i] = width[j]
            w[i] = tot
            keep[j] = False
    return pts[keep], 1.0 / np.sqrt(w[keep]), width[keep]


def order_polylines(pts: np.ndarray, link_m: float, min_length_m: float) -> list[np.ndarray]:
    """Ordered pieces of a point set: points closer than `link_m` are linked, each connected piece is ordered along
    the longest path of its minimum spanning tree (its main line), lightly smoothed; short pieces are dropped."""
    from scipy.sparse import coo_matrix
    from scipy.sparse.csgraph import connected_components, minimum_spanning_tree, shortest_path
    n = len(pts)
    if n < 2:
        return []
    pairs = cKDTree(pts).query_pairs(link_m, output_type="ndarray")
    if not len(pairs):
        return []
    d = np.linalg.norm(pts[pairs[:, 0]] - pts[pairs[:, 1]], axis=1)
    g = coo_matrix((d, (pairs[:, 0], pairs[:, 1])), shape=(n, n))
    n_comp, lab = connected_components(g, directed=False)
    out = []
    for c in range(n_comp):
        idx = np.flatnonzero(lab == c)
        if len(idx) < 3:
            continue
        sub = g.tocsr()[idx][:, idx]
        mst = minimum_spanning_tree(sub)
        mst = mst + mst.T
        d0 = shortest_path(mst, indices=0, directed=False)
        a = int(np.argmax(np.where(np.isfinite(d0), d0, -1)))
        da, pred = shortest_path(mst, indices=a, directed=False, return_predecessors=True)
        b = int(np.argmax(np.where(np.isfinite(da), da, -1)))
        if da[b] < min_length_m:
            continue
        path = [b]
        while path[-1] != a and pred[path[-1]] >= 0:
            path.append(int(pred[path[-1]]))
        line = pts[idx[path[::-1]]]
        if len(line) >= 5:                                   # a 3-point moving average, ends kept
            sm = line.copy()
            sm[1:-1] = (line[:-2] + line[1:-1] + line[2:]) / 3.0
            line = sm
        out.append(line)
    out.sort(key=lambda p: -len(p))
    return out


def confirm_components(masks: list[np.ndarray], min_frames: int, min_overlap: float = 0.3) -> list[dict]:
    """Same-pose confirmation in the image, without depth: connected components of each frame's accepted mask are
    matched across frames by overlap (intersection over the smaller one); a component is confirmed when it has a
    match in at least `min_frames` frames (itself included). Returns one row per component of the LAST frame:
    {"id", "area_px", "frames", "confirmed"}; `confirmed_mask` gives the mask of the confirmed ones."""
    from scipy import ndimage
    if not masks:
        return []
    lab, n = ndimage.label(np.asarray(masks[-1], bool), structure=np.ones((3, 3), int))
    rows = []
    for i in range(1, n + 1):
        m = lab == i
        hits = 1
        for other in masks[:-1]:
            inter = int((m & np.asarray(other, bool)).sum())
            if inter >= min_overlap * min(int(m.sum()), max(int(np.asarray(other, bool).sum()), 1)) and inter > 0:
                hits += 1
        rows.append({"id": i, "area_px": int(m.sum()), "frames": hits, "confirmed": hits >= min_frames})
    return rows


def confirmed_mask(masks: list[np.ndarray], min_frames: int, min_overlap: float = 0.3) -> np.ndarray:
    """The last frame's accepted mask with only the components `confirm_components` confirms."""
    from scipy import ndimage
    if not masks:
        return np.zeros((0, 0), bool)
    lab, _ = ndimage.label(np.asarray(masks[-1], bool), structure=np.ones((3, 3), int))
    ok = [r["id"] for r in confirm_components(masks, min_frames, min_overlap) if r["confirmed"]]
    return np.isin(lab, ok)
