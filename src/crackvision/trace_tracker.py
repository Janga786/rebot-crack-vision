"""crackvision.trace_tracker — where the fingertip is relative to the crack during a trace, from the wrist camera and
the joint encoders, fused in a small Kalman filter. SHADOW MODE: offline, nothing here commands the arm.

Four pieces, all pure numpy (no model, no camera, no motors):

  geometry        `tool_to_crack`: the tip, a local surface plane and a crack polyline (one frame, any units) ->
                  foot point, height, nearest crack point, local tangent, SIGNED cross-track offset, arc position.
  measurement     `measure_crack_only`: one frame's crack centreline lifted into the CAMERA frame (with the local
                  band planes of crack_path3d.lift_band) and the fixed fingertip-in-camera point -> the tip's signed
                  cross-track offset and height, each with a variance. No fiducials, no hand-eye, no FK.
  encoder part    `encoder_part`: FK(measured joints) - FK(reference joints) of the tip point, projected on the
                  crack's cross-track direction and the surface normal (what joint tracking alone does to the tip).
  filter          `BiasKF` / `run_filter`: per axis, total offset = encoder part + bias; the bias is a random walk;
                  the camera measures the total. Chi-square gating, NIS.
  shadow replay   `shadow_replay`: what the error would have been had the reference been shifted by minus the
                  estimate available L frames earlier, with an optional per-frame step limit and corridor.

Sign convention (used everywhere in this module)
------------------------------------------------
    n     unit surface normal pointing away from the surface, toward the tool (camera frame: toward the camera;
          plate frame: +z)
    t     unit crack tangent at the nearest point, oriented along the direction of travel
    left  = n x t   (looking along the travel with n up, `left` points to the left)
    foot  = tip - ((tip - p0) . n) n          the tip dropped onto the plane (p0 a point of the plane)
    h     = (tip - p0) . n                    height of the tip above the plane
    c     = +-|foot - nearest|, the sign of (foot - nearest) . left
                                              SIGNED cross-track offset: positive = the tip is LEFT of the crack
    s     arc length from the polyline's first point (after orienting it along the travel) to the nearest point

Beyond either end of the polyline, `nearest` is the end point and c = (foot - end) . left, the offset from the end
tangent's extension; `along_gap` says how far past the end the foot lies (the extrapolation distance).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Sequence

import numpy as np

# ---- small vector helpers ------------------------------------------------------------------------------------


def unit(v: np.ndarray) -> np.ndarray:
    v = np.asarray(v, float)
    n = float(np.linalg.norm(v))
    if n < 1e-15:
        raise ValueError("zero-length vector")
    return v / n


def arc_lengths(poly: np.ndarray) -> np.ndarray:
    poly = np.asarray(poly, float)
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(poly, axis=0), axis=1))])


def point_at_arc(poly: np.ndarray, s: float, cum: np.ndarray | None = None) -> np.ndarray:
    poly = np.asarray(poly, float)
    cum = arc_lengths(poly) if cum is None else cum
    s = float(np.clip(s, 0.0, cum[-1]))
    return np.array([np.interp(s, cum, poly[:, k]) for k in range(poly.shape[1])])


def nearest_on_polyline(poly: np.ndarray, q: np.ndarray) -> tuple[np.ndarray, int, float, float]:
    """(nearest point, segment index, arc length at it, distance) of point q to the polyline's segments."""
    P = np.asarray(poly, float)
    q = np.asarray(q, float)
    if len(P) == 1:
        return P[0].copy(), 0, 0.0, float(np.linalg.norm(q - P[0]))
    a, b = P[:-1], P[1:]
    ab = b - a
    L2 = np.einsum("ij,ij->i", ab, ab)
    u = np.where(L2 > 0, np.einsum("ij,ij->i", q - a, ab) / np.maximum(L2, 1e-30), 0.0)
    u = np.clip(u, 0.0, 1.0)
    proj = a + u[:, None] * ab
    d = np.linalg.norm(proj - q, axis=1)
    k = int(np.argmin(d))
    cum = arc_lengths(P)
    return proj[k], k, float(cum[k] + u[k] * math.sqrt(L2[k])), float(d[k])


def local_tangent(poly: np.ndarray, s: float, window: float, cum: np.ndarray | None = None) -> np.ndarray:
    """Unit tangent at arc s: the chord between the points window/2 before and after it (clipped to the ends)."""
    cum = arc_lengths(poly) if cum is None else cum
    lo, hi = max(s - window / 2, 0.0), min(s + window / 2, cum[-1])
    if hi - lo < 1e-9 * max(1.0, cum[-1]):
        lo, hi = 0.0, cum[-1]
    return unit(point_at_arc(poly, hi, cum) - point_at_arc(poly, lo, cum))


def local_curvature(poly: np.ndarray, s: float, window: float, cum: np.ndarray | None = None) -> float:
    """|curvature| at arc s (1/units): the turn between the tangents of the two half-windows over their spacing."""
    cum = arc_lengths(poly) if cum is None else cum
    if cum[-1] < window:
        return 0.0
    t0 = local_tangent(poly, max(s - window / 2, window / 2), window, cum)
    t1 = local_tangent(poly, min(s + window / 2, cum[-1] - window / 2), window, cum)
    ang = math.acos(float(np.clip(t0 @ t1, -1.0, 1.0)))
    return ang / max(window, 1e-12)


# ---- (a) signed tool-to-crack geometry ------------------------------------------------------------------------


@dataclass
class ToolCrack:
    foot: np.ndarray           # tip dropped on the plane
    height: float              # (tip - p0) . n
    nearest: np.ndarray        # nearest crack point (on the plane), or the end point when extrapolating
    tangent: np.ndarray        # unit, along the travel
    normal: np.ndarray         # unit plane normal (toward the tool)
    left: np.ndarray           # n x t
    cross_track: float         # signed distance, + = tip left of the crack
    arc: float                 # arc position of `nearest` along the (oriented) polyline
    distance: float            # in-plane distance foot -> polyline (selection metric)
    along_gap: float           # > 0: the foot lies this far past an end of the polyline (extrapolated)
    length: float              # polyline length
    curvature: float           # |curvature| near the nearest point
    reversed: bool             # the polyline was reversed to follow the travel direction


def tool_to_crack(tip: Sequence[float], plane_point: Sequence[float], plane_normal: Sequence[float],
                  polyline: np.ndarray, travel_dir: Sequence[float] | None = None, *,
                  tangent_window: float = 4.0) -> ToolCrack:
    """The tip against a crack polyline on a plane (all inputs in one frame and one length unit; `tangent_window`
    in that unit). `plane_normal` must point toward the tool side. The polyline is projected onto the plane; with
    `travel_dir` it is oriented so that its tangent at the nearest point has a positive component along it (without:
    the polyline's own order is the travel direction). See the module docstring for the sign convention."""
    tip = np.asarray(tip, float)
    p0 = np.asarray(plane_point, float)
    n = unit(plane_normal)
    P = np.asarray(polyline, float)
    if P.ndim != 2 or P.shape[1] != 3 or len(P) < 2:
        raise ValueError("polyline must be (N >= 2, 3)")
    P = P - np.outer((P - p0) @ n, n)                       # onto the plane
    h = float((tip - p0) @ n)
    foot = tip - h * n
    cum = arc_lengths(P)
    near, _k, s, dist = nearest_on_polyline(P, foot)
    t = local_tangent(P, s, tangent_window, cum)
    rev = False
    if travel_dir is not None:
        tv = np.asarray(travel_dir, float)
        tv = tv - (tv @ n) * n
        if np.linalg.norm(tv) > 1e-12 and float(t @ tv) < 0:
            P = P[::-1].copy()
            cum = arc_lengths(P)
            s = cum[-1] - s
            t = -t
            rev = True
    gap, eps = 0.0, 1e-9 * max(1.0, cum[-1])
    if s <= eps:
        gap = max(-float((foot - P[0]) @ t), 0.0)
    elif s >= cum[-1] - eps:
        gap = max(float((foot - P[-1]) @ t), 0.0)
    left = np.cross(n, t)
    side = float((foot - near) @ left)
    # the signed DISTANCE to the crack (as tools/trace_accuracy.py measures it, unsigned); past an end, the offset
    # from the end tangent's extension
    c = math.copysign(dist, side) if gap == 0.0 else side
    return ToolCrack(foot=foot, height=h, nearest=near, tangent=t, normal=n, left=left, cross_track=c, arc=float(s),
                     distance=dist, along_gap=gap, length=float(cum[-1]),
                     curvature=local_curvature(P, s, 2 * tangent_window, cum), reversed=rev)


# ---- (b) crack-only measurement in the camera frame ------------------------------------------------------------


@dataclass
class CrackPiece:
    """A run of valid lifted centreline points (camera frame, mm), with the band plane each point was lifted with."""
    points_mm: np.ndarray            # (N, 3)
    normals: np.ndarray              # (N, 3) unit, toward the camera
    plane_rms_mm: np.ndarray         # (N,) inlier rms of the band plane(s)
    band_points: np.ndarray          # (N,) depth pixels behind the plane(s)
    label: str = ""
    group: int = 0                   # pieces of one connected crack component share a group


def pieces_from_lift(points_cam_m: np.ndarray, normals_cam: np.ndarray, valid: np.ndarray,
                     plane_rms_m: np.ndarray | None = None, band_points: np.ndarray | None = None, *,
                     label: str = "", group: int = 0, min_points: int = 5) -> list[CrackPiece]:
    """Split one lifted polyline (crack_path3d.BandLift fields, metres) into runs of consecutive valid points."""
    v = np.asarray(valid, bool)
    n = len(v)
    rms = np.zeros(n) if plane_rms_m is None else np.nan_to_num(np.asarray(plane_rms_m, float))
    bp = np.full(n, 64) if band_points is None else np.asarray(band_points, float)
    out, k = [], 0
    while k < n:
        if not v[k]:
            k += 1
            continue
        j = k
        while j < n and v[j]:
            j += 1
        if j - k >= min_points:
            out.append(CrackPiece(points_mm=np.asarray(points_cam_m, float)[k:j] * 1000.0,
                                  normals=np.asarray(normals_cam, float)[k:j],
                                  plane_rms_mm=rms[k:j] * 1000.0, band_points=bp[k:j],
                                  label=f"{label} [{k}:{j}]", group=group))
        k = j
    return out


@dataclass
class MeasureParams:
    pixel_sigma_px: float = 1.0          # centreline position noise, image pixels
    depth_frac_sigma: float = 0.005      # D405 range-SCALE error (fraction of range): the same in every frame, so it
                                         # is reported as a systematic term and NOT put in the per-frame variance
    plane_sigma_floor_mm: float = 0.05   # per-frame plane offset floor (the band plane's own rms / sqrt(n) is often less)
    normal_floor_rad: float = 0.005      # band-plane normal uncertainty floor (~0.3 deg)
    tangent_window_mm: float = 6.0       # chord used for the local tangent
    curvature_prior_per_mm: float = 1 / 40.0   # unseen curvature assumed when extrapolating past a visible end
    max_distance_mm: float = 15.0        # nearest visible crack farther than this sideways from the foot: none
    max_gap_mm: float = 20.0             # foot farther than this past a visible end: no measurement
    branch_window_mm: float = 4.0        # a second candidate within this (distance difference) makes the choice ambiguous
    floor_ct_mm: float = 0.3
    floor_h_mm: float = 0.3
    min_points: int = 5
    min_piece_mm: float = 2.0            # shorter runs of lifted points are ignored (no usable tangent)


@dataclass
class Measurement:
    ok: bool
    why: str = ""
    cross_track_mm: float = float("nan")
    height_mm: float = float("nan")
    var_ct: float = float("nan")         # mm^2
    var_h: float = float("nan")          # mm^2
    terms_ct: dict = field(default_factory=dict)     # per-frame variance terms (mm^2); var_* = their sum
    terms_h: dict = field(default_factory=dict)
    var_ct_sys: float = float("nan")     # systematic (common to all frames: a range-scale error), mm^2, not in var_*
    var_h_sys: float = float("nan")
    distance_mm: float = float("nan")
    gap_mm: float = float("nan")
    curvature_per_mm: float = float("nan")
    piece: str = ""
    candidates: int = 0
    arc_mm: float = float("nan")
    foot_cam_mm: np.ndarray | None = None
    nearest_cam_mm: np.ndarray | None = None
    tangent_cam: np.ndarray | None = None
    normal_cam: np.ndarray | None = None
    left_cam: np.ndarray | None = None

    def summary(self) -> dict:
        r = lambda x, k=3: None if x is None or not np.isfinite(x) else round(float(x), k)      # noqa: E731
        return {"ok": self.ok, "why": self.why, "cross_track_mm": r(self.cross_track_mm), "height_mm": r(self.height_mm),
                "sigma_ct_mm": r(math.sqrt(self.var_ct)) if np.isfinite(self.var_ct) else None,
                "sigma_h_mm": r(math.sqrt(self.var_h)) if np.isfinite(self.var_h) else None,
                "terms_ct_mm2": {k: r(v, 4) for k, v in self.terms_ct.items()},
                "terms_h_mm2": {k: r(v, 4) for k, v in self.terms_h.items()},
                "sigma_ct_systematic_mm": r(math.sqrt(self.var_ct_sys)) if np.isfinite(self.var_ct_sys) else None,
                "sigma_h_systematic_mm": r(math.sqrt(self.var_h_sys)) if np.isfinite(self.var_h_sys) else None,
                "distance_mm": r(self.distance_mm), "gap_mm": r(self.gap_mm),
                "curvature_per_mm": r(self.curvature_per_mm, 5), "piece": self.piece, "candidates": self.candidates}


def _local_plane(piece: CrackPiece, i: int, half_window_mm: float) -> tuple[np.ndarray, np.ndarray, float, float]:
    """(point, unit normal, rms mm, band points) of the band plane around piece point i (mean over +-half window)."""
    s = arc_lengths(piece.points_mm)
    sel = np.abs(s - s[i]) <= half_window_mm
    nrm = unit(piece.normals[sel].mean(axis=0))
    return piece.points_mm[i], nrm, float(np.mean(piece.plane_rms_mm[sel])), float(np.mean(piece.band_points[sel]))


def measure_crack_only(tip_cam_m: Sequence[float], pieces: list[CrackPiece], fx: float,
                       travel_dir_cam: Sequence[float] | None = None, params: MeasureParams | None = None,
                       band_window_mm: float = 24.0) -> Measurement:
    """The tip's signed cross-track offset and height (mm) against the crack seen in ONE frame, camera frame only.

    For every piece: the band plane next to the piece point nearest the tip's foot (two passes: the foot depends on
    the plane), then `tool_to_crack`. The piece with the smallest in-plane distance wins. Variances (mm^2):
      cross-track  floor + pixel noise (sigma_px x mm/px at the crack) + plane offset (range error, moves the crack
                   point along its oblique ray: sigma_d |r.left| / |r.n|) + plane tilt (height x sigma_n: a tilted
                   normal moves the foot sideways) + extrapolation past a visible end (gap x tangent-direction error
                   + 0.5 curvature gap^2) + branch ambiguity (a second candidate almost as near with another offset)
      height       floor + plane offset + plane tilt over the lever from the plane's point to the foot
    A range-scale error of the depth camera (depth_frac_sigma) shifts the plane the same way in every frame: it is
    returned apart (var_ct_sys, var_h_sys) because a filter must not average it as if it were noise.
    Along the crack nothing is measured (a straight crack does not show where along it the tip is)."""
    P = params or MeasureParams()
    tip = np.asarray(tip_cam_m, float) * 1000.0
    use = [pc for pc in pieces if len(pc.points_mm) >= P.min_points
           and arc_lengths(pc.points_mm)[-1] >= P.min_piece_mm]
    if not use:
        return Measurement(ok=False, why="no lifted crack in the frame")
    allp = np.vstack([pc.points_mm for pc in use])
    alln = np.vstack([pc.normals for pc in use])
    n0 = unit(np.median(alln, axis=0))
    p0 = np.median(allp, axis=0)
    tv = None if travel_dir_cam is None else np.asarray(travel_dir_cam, float)
    cands = []
    for pc in use:
        pp, nn = p0, n0
        res = None
        for _ in range(2):
            foot = tip - ((tip - pp) @ nn) * nn
            proj = pc.points_mm - np.outer((pc.points_mm - pp) @ nn, nn)
            i = int(np.argmin(np.linalg.norm(proj - foot, axis=1)))
            pp, nn, rms, nb = _local_plane(pc, i, band_window_mm / 2)
            res = tool_to_crack(tip, pp, nn, pc.points_mm, tv, tangent_window=P.tangent_window_mm)
        cands.append((res, pc, i, rms, nb))
    cands.sort(key=lambda c: c[0].distance)
    best, pc, i, rms, nb = cands[0]
    m = Measurement(ok=True, cross_track_mm=best.cross_track, height_mm=best.height, distance_mm=best.distance,
                    gap_mm=best.along_gap, curvature_per_mm=best.curvature, piece=pc.label, candidates=len(cands),
                    arc_mm=best.arc, foot_cam_mm=best.foot, nearest_cam_mm=best.nearest, tangent_cam=best.tangent,
                    normal_cam=best.normal, left_cam=best.left)
    if abs(best.cross_track) > P.max_distance_mm:
        m.ok, m.why = False, (f"nearest visible crack {abs(best.cross_track):.1f} mm sideways from the foot point "
                              f"(> {P.max_distance_mm})")
        return m
    if best.along_gap > P.max_gap_mm:
        m.ok, m.why = False, f"foot {best.along_gap:.1f} mm past the visible end of the crack (> {P.max_gap_mm})"
        return m
    z = float(np.linalg.norm(best.nearest))          # range to the crack point (mm)
    mmpp = z / fx
    # plane: offset and tilt uncertainty (n_eff: depth errors are correlated over ~8 px, as crack_path3d counts them)
    n_eff = max(nb / 64.0, 1.0)
    sig_off = max(rms / math.sqrt(n_eff), P.plane_sigma_floor_mm)           # per frame
    sig_sys = P.depth_frac_sigma * z                                           # common to all frames
    sig_n = max(rms / (0.5 * band_window_mm) / math.sqrt(n_eff), P.normal_floor_rad)
    r = unit(best.nearest)
    rn = abs(float(r @ best.normal))
    s_pix = P.pixel_sigma_px * mmpp
    # tangent direction error from a line through the window's points at s_pix noise each
    n_win = max(int(P.tangent_window_mm / max(mmpp, 1e-6)), 2)
    sig_theta = s_pix * math.sqrt(12.0 / n_win) / P.tangent_window_mm
    g = best.along_gap
    kappa = max(best.curvature, P.curvature_prior_per_mm) if g > 0 else 0.0
    terms_ct = {"floor": P.floor_ct_mm ** 2, "pixel": s_pix ** 2,
                "plane_offset": (sig_off * abs(float(r @ best.left)) / max(rn, 0.2)) ** 2,
                "plane_tilt": (abs(best.height) * sig_n) ** 2,
                "extrapolation": (g * sig_theta + 0.5 * kappa * g * g) ** 2}
    amb = 0.0
    for res2, _pc2, *_ in cands[1:]:
        dd = res2.distance - best.distance
        if dd < P.branch_window_mm:
            w = 1.0 - dd / P.branch_window_mm
            amb = max(amb, w * (res2.cross_track - best.cross_track) ** 2)
    terms_ct["branch"] = amb
    lever = best.distance + g
    terms_h = {"floor": P.floor_h_mm ** 2, "plane_offset": sig_off ** 2, "plane_tilt": (lever * sig_n) ** 2}
    m.terms_ct, m.terms_h = terms_ct, terms_h
    m.var_ct, m.var_h = float(sum(terms_ct.values())), float(sum(terms_h.values()))
    m.var_ct_sys = (sig_sys * abs(float(r @ best.left)) / max(rn, 0.2)) ** 2
    m.var_h_sys = sig_sys ** 2
    return m


# ---- (c) encoder part -----------------------------------------------------------------------------------------


def tip_in_base(ik, T_gripper_link_optical: np.ndarray, q: Sequence[float], tip_cam_m: Sequence[float]) -> np.ndarray:
    """The fixed camera-frame tip point in base_link (m) at joints q, through the pipeline's chain
    (crackvision.arm_ik.ArmIK.fk_frame with the end-effector file's camera frame, as smooth_run uses it)."""
    T = ik.fk_frame(np.asarray(q, float)[:6], T_gripper_link_optical)
    return (T @ np.append(np.asarray(tip_cam_m, float), 1.0))[:3]


def encoder_part(ik, T_gripper_link_optical: np.ndarray, q_meas: Sequence[float], q_ref: Sequence[float],
                 tip_cam_m: Sequence[float], left_base: Sequence[float], normal_base: Sequence[float]
                 ) -> tuple[float, float, np.ndarray]:
    """(c_joint mm, h_joint mm, displacement mm (3,)): FK(measured) - FK(reference) of the tip, on `left_base`
    (the cross-track direction, + = left) and `normal_base` (up from the surface)."""
    d = (tip_in_base(ik, T_gripper_link_optical, q_meas, tip_cam_m)
         - tip_in_base(ik, T_gripper_link_optical, q_ref, tip_cam_m)) * 1000.0
    return float(d @ unit(left_base)), float(d @ unit(normal_base)), d


@dataclass
class PlannedTrace:
    """The planned trace of a smooth run (smooth_run.json trace.segments[0]): surface points on their fitted plane,
    the tool path at hover above them, in base_link (m). Travel = the points' order."""
    surface_m: np.ndarray
    normal: np.ndarray
    hover_m: float

    @property
    def tool_m(self) -> np.ndarray:
        return self.surface_m + self.hover_m * self.normal

    @classmethod
    def from_smooth_run(cls, rec: dict, segment: int = 0) -> "PlannedTrace":
        s = rec["trace"]["segments"][segment]
        p = np.asarray(s["surface_points_m"], float)
        if s.get("plane_normal") is not None:
            # the planner's own normal, recorded when it did not use the crack-only fit (crack_trace.PLANE_FIT_*,
            # 2026-11-18): the tracker and the planner then use the same plane
            n = unit(np.asarray(s["plane_normal"], float))
        else:
            c = p.mean(axis=0)
            n = np.linalg.svd(p - c)[2][2]
            n = n if n[2] > 0 else -n                   # crack_trace._plane_fit with an upward hint
        return cls(surface_m=p, normal=n, hover_m=float(s["hover_m"]))

    def locate(self, p_base: Sequence[float], window_m: float = 0.006) -> dict:
        """Where a base-frame tool point is against the planned tool path: distance (m), arc (m), at an end or
        not, and the path's tangent / left / normal there."""
        T = self.tool_m
        near, _k, s, d = nearest_on_polyline(T, np.asarray(p_base, float))
        cum = arc_lengths(T)
        t = local_tangent(T, s, window_m, cum)
        t = unit(t - (t @ self.normal) * self.normal)
        return {"distance_m": d, "arc_m": s, "length_m": float(cum[-1]), "at_end": bool(s < 1e-6 or s > cum[-1] - 1e-6),
                "tangent": t, "left": np.cross(self.normal, t), "normal": self.normal.copy()}


# ---- (d) the Kalman filter -------------------------------------------------------------------------------------


AXES = ("cross_track", "height")


@dataclass
class KFParams:
    """Per axis (cross-track, height). Process noise: the bias is a random walk whose variance grows by
    q_per_mm x (arc travelled, mm) + q_per_s x (time, s) between frames (mm^2)."""
    q_per_mm: tuple[float, float] = (0.3, 0.03)      # from the 2026-11-15 traces (docs/perception/TRACE_TRACKER.md)
    q_per_s: tuple[float, float] = (0.0, 0.0)
    p0: tuple[float, float] = (100.0, 100.0)          # prior variance of the bias (mm^2): 10 mm sigma
    x0: tuple[float, float] = (0.0, 0.0)
    gate_chi2: float = 6.63                            # 1 dof, 99 %: a measurement this far out is rejected
    reset_after: int = 3                               # this many rejections in a row: re-acquire (P back to p0)
    joint_sigma_mm: float = 0.3                        # encoder part (state/frame skew, encoder resolution)


class BiasKF:
    """Two independent scalar random-walk filters (cross-track bias, height bias), written out explicitly.

        state      b_k                      (per axis)
        predict    b_k|k-1 = b_k-1          P_k|k-1 = P_k-1 + q_per_mm ds + q_per_s dt
        measure    z_k = m_k - j_k = b_k + v_k,   R_k = var(m_k) + joint_sigma^2
                   (m: camera measurement of the total offset, j: encoder part, both known at frame k)
        innovate   y = z - b_k|k-1,  S = P_k|k-1 + R_k,  NIS = y^2 / S
        gate       NIS > gate_chi2: rejected (b, P keep the prediction); after `reset_after` rejections in a row
                   the next measurement re-initialises the axis (b = z, P = R) so a real jump is not refused forever
        update     K = P/S,  b += K y,  P = (1 - K) P
    """

    def __init__(self, params: KFParams | None = None) -> None:
        self.p = params or KFParams()
        self.x = np.array(self.p.x0, float)
        self.P = np.array(self.p.p0, float)
        self.rejected_in_row = np.zeros(2, int)

    def predict(self, ds_mm: float, dt_s: float) -> None:
        ds, dt = max(float(ds_mm), 0.0), max(float(dt_s), 0.0)
        self.P = self.P + np.array(self.p.q_per_mm) * ds + np.array(self.p.q_per_s) * dt

    def update(self, z: Sequence[float], R: Sequence[float]) -> dict:
        """z, R: per axis; NaN = no measurement on that axis. Returns per-axis innovation, S, NIS, status."""
        z, R = np.asarray(z, float), np.asarray(R, float)
        out = {"innov": np.full(2, np.nan), "S": np.full(2, np.nan), "nis": np.full(2, np.nan),
               "status": ["none", "none"]}
        for a in range(2):
            if not (np.isfinite(z[a]) and np.isfinite(R[a])):
                continue
            Ra = R[a] + self.p.joint_sigma_mm ** 2
            y = z[a] - self.x[a]
            S = self.P[a] + Ra
            nis = y * y / S
            out["innov"][a], out["S"][a], out["nis"][a] = y, S, nis
            if nis > self.p.gate_chi2:
                self.rejected_in_row[a] += 1
                if self.rejected_in_row[a] > self.p.reset_after:
                    self.x[a], self.P[a] = z[a], Ra
                    self.rejected_in_row[a] = 0
                    out["status"][a] = "reset"
                else:
                    out["status"][a] = "gated"
                continue
            K = self.P[a] / S
            self.x[a] += K * y
            self.P[a] = (1.0 - K) * self.P[a]
            self.rejected_in_row[a] = 0
            out["status"][a] = "used"
        return out


def run_filter(m: np.ndarray, var_m: np.ndarray, joint: np.ndarray, ds_mm: np.ndarray, dt_s: np.ndarray,
               params: KFParams | None = None) -> dict:
    """The filter over a frame sequence. m, var_m, joint: (K, 2) camera measurement of the total offset, its
    variance, encoder part (NaN = no measurement); ds_mm, dt_s: (K,) travel / time since the previous frame (the
    first is ignored). Returns per-frame prior/posterior bias and variance, the total estimate (encoder part +
    posterior bias), innovations, NIS and status."""
    K = len(m)
    kf = BiasKF(params)
    out = {k: np.full((K, 2), np.nan) for k in ("b_prior", "P_prior", "b_post", "P_post", "innov", "S", "nis")}
    out["status"] = np.empty((K, 2), dtype=object)
    for k in range(K):
        if k > 0:
            kf.predict(ds_mm[k], dt_s[k])
        out["b_prior"][k], out["P_prior"][k] = kf.x, kf.P
        z = np.asarray(m[k], float) - np.asarray(joint[k], float)
        u = kf.update(z, var_m[k])
        out["b_post"][k], out["P_post"][k] = kf.x, kf.P
        out["innov"][k], out["S"][k], out["nis"][k] = u["innov"], u["S"], u["nis"]
        out["status"][k] = u["status"]
    out["total_post"] = np.asarray(joint, float) + out["b_post"]
    return out


def nis_stats(nis: np.ndarray, status: np.ndarray) -> dict:
    """Per axis: the mean NIS over the measurements that were used (expected ~1 when the variances are right),
    the mean over all offered, and the fraction gated (rejected)."""
    res = {}
    for a, name in enumerate(AXES):
        st = np.array([s[a] for s in status])
        offered = st != "none"
        used = st == "used"
        v = nis[:, a]
        res[name] = {"offered": int(offered.sum()), "used": int(used.sum()),
                     "gated": int((st == "gated").sum()), "reset": int((st == "reset").sum()),
                     "gated_fraction": round(float((st == "gated").sum() / max(offered.sum(), 1)), 3),
                     "nis_mean_used": None if not used.any() else round(float(np.mean(v[used])), 3),
                     "nis_mean_offered": None if not offered.any() else round(float(np.mean(v[offered])), 3)}
    return res


# ---- (e) shadow closed-loop replay -------------------------------------------------------------------------------


REPLAY_MODES = ("bias", "bias_joint_removed", "total")


def shadow_replay(true_total: np.ndarray, joint: np.ndarray, est_bias: np.ndarray, lag: int, mode: str = "bias", *,
                  max_step: float | None = None, corridor: float | None = None) -> tuple[np.ndarray, np.ndarray]:
    """One axis. The error at frame k had the reference been shifted by u_k, where u_k aims at minus the estimate
    available `lag` frames earlier (frames k < lag get no correction):

        bias                 target u_k = -b^_(k-L)            error = true_k + u_k        (joint part still there)
        bias_joint_removed   target u_k = -b^_(k-L)            error = true_k - j_k + u_k  (if the control work
                             removed the joint part: what the camera adds on top of it)
        total                target u_k = -(j_(k-L) + b^_(k-L)) error = true_k + u_k        (lagged total offset)

    `max_step`: |u_k - u_(k-1)| at most this per frame; `corridor`: |u_k| at most this. A NaN estimate holds the
    previous correction. Linear superposition is assumed: shifting the reference does not change the tracking
    error (j) or the bias. Returns (error, u)."""
    if mode not in REPLAY_MODES:
        raise ValueError(f"mode must be one of {REPLAY_MODES}")
    y = np.asarray(true_total, float)
    j = np.asarray(joint, float)
    b = np.asarray(est_bias, float)
    K = len(y)
    u = np.zeros(K)
    prev = 0.0
    for k in range(K):
        target = prev
        if k - lag >= 0:
            src = b[k - lag] + (j[k - lag] if mode == "total" else 0.0)
            if np.isfinite(src):
                target = -src
        step = target - prev
        if max_step is not None:
            step = float(np.clip(step, -max_step, max_step))
        val = prev + step
        if corridor is not None:
            val = float(np.clip(val, -corridor, corridor))
        u[k] = val
        prev = val
    err = y + u - (j if mode == "bias_joint_removed" else 0.0)
    return err, u


def abs_stats(e: np.ndarray) -> dict:
    """median / p95 / max of |e| and the signed mean and rms, over finite values (mm)."""
    e = np.asarray(e, float)
    e = e[np.isfinite(e)]
    if not len(e):
        return {"n": 0}
    a = np.abs(e)
    return {"n": int(len(e)), "median_abs": round(float(np.median(a)), 2), "p95_abs": round(float(np.percentile(a, 95)), 2),
            "max_abs": round(float(a.max()), 2), "mean": round(float(e.mean()), 2),
            "rms": round(float(np.sqrt(np.mean(e ** 2))), 2)}
