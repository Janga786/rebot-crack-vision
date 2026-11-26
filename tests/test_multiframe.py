"""tests/test_multiframe.py — the consensus map (crackvision.multiframe): confirmation rules and recursive fusion.

Centerline points are placed by hand on a plane in front of an ideal pinhole camera; synthetic, no model.
"""

from __future__ import annotations

import numpy as np
import pytest

from crackvision import geometry
from crackvision import multiframe as mf

INTR = geometry.Intrinsics(width=848, height=480, fx=436.0, fy=436.0, ppx=424.0, ppy=240.0, model="none",
                           coeffs=(0.0,) * 5)


def line(x0: float, x1: float, y: float = 0.0, z: float = 0.20, step: float = 0.0005) -> np.ndarray:
    x = np.arange(x0, x1, step)
    return np.column_stack([x, np.full_like(x, y), np.full_like(x, z)])


def obs(frame: str, pose: str, pts: np.ndarray, T: np.ndarray | None = None) -> mf.Observation:
    return mf.Observation(frame, pose, np.eye(4) if T is None else T, INTR, pts, np.full(len(pts), 2.0))


def shifted(dx: float = 0.0, dy: float = 0.0, dz: float = 0.0) -> np.ndarray:
    """T_common_cam of a camera displaced by (dx, dy, dz) in the common frame (same orientation)."""
    T = np.eye(4)
    T[:3, 3] = [dx, dy, dz]
    return T


def test_recursive_mean_is_the_weighted_mean_and_a_close_view_counts_for_more():
    m = mf.ConsensusMap(mf.TrackParams(cell_mm=1.0, min_frames=1, min_frame_fraction=0.0))
    near = np.array([[0.0102, 0.0, 0.10]])                 # the same crack point, seen from 10 cm ...
    far = np.array([[0.0102, 0.0003, 0.30]])               # ... and from 30 cm, 0.3 mm to the side
    T_far = shifted(dz=-0.20)                              # the far camera is 20 cm further back
    m.add(obs("a", "p1", near))
    m.add(obs("b", "p2", far, T_far))
    f = m.fuse()
    assert len(f.points_m) == 1
    w_near = 1.0 / mf.observation_sigma_mm(np.array([0.10]), 436.0)[0] ** 2
    w_far = 1.0 / mf.observation_sigma_mm(np.array([0.30]), 436.0)[0] ** 2
    expect_y = (w_far * 0.0003) / (w_near + w_far)
    assert f.points_m[0, 1] == pytest.approx(expect_y, abs=1e-9)
    assert f.points_m[0, 1] < 0.00005                       # the close view dominates: w ~ 1 / sigma^2
    assert f.sigma_mm[0] == pytest.approx(1.0 / np.sqrt(w_near + w_far))
    assert f.width_mm[0] == pytest.approx(2.0)


def test_a_flicker_at_one_pose_is_not_confirmed():
    m = mf.ConsensusMap(mf.TrackParams(min_frames=2, min_frame_fraction=0.6))
    crack, speck = line(-0.03, 0.03), line(0.01, 0.02, y=0.03)
    rng = np.random.default_rng(0)
    for k in range(5):
        pts = crack + rng.normal(0, 0.0002, crack.shape)
        if k == 3:
            pts = np.vstack([pts, speck])                   # one frame also accepts something else
        m.add(obs(f"f{k}", "one", pts))
    f = m.fuse()
    on_crack = np.abs(f.points_m[:, 1]) < 0.002
    assert f.confirmed[on_crack].mean() > 0.97 and not f.confirmed[~on_crack].any()
    assert (f.frames_support[~on_crack] == 1).all() and (f.frames_in_view[~on_crack] == 5).all()
    assert len(f.polylines) == 1
    length = np.linalg.norm(np.diff(f.polylines[0], axis=0), axis=1).sum()
    assert length == pytest.approx(0.06, abs=0.004)


def test_across_poses_needs_agreement_only_where_several_poses_look():
    P = mf.TrackParams(min_frames=2, min_frame_fraction=0.5, min_poses=2)
    m = mf.ConsensusMap(P)
    crack = line(-0.03, 0.03)                               # seen from every pose
    once = line(-0.02, 0.0, y=0.02)                         # in every pose's view, detected from one pose only
    edge = line(0.250, 0.270, y=0.0)                        # only pose A can see this far right
    for pose, T in (("A", shifted(dx=0.10)), ("B", shifted(dx=-0.05)), ("C", shifted(dx=0.0))):
        Tinv = np.linalg.inv(T)
        to_cam = lambda q: q @ Tinv[:3, :3].T + Tinv[:3, 3]            # noqa: E731
        for k in range(2):
            pts = [to_cam(crack)]
            if pose == "B":
                pts.append(to_cam(once))
            if pose == "A":
                pts.append(to_cam(edge))
            m.add(obs(f"{pose}{k}", pose, np.vstack(pts), T))
    f = m.fuse()
    x, y = f.points_m[:, 0], f.points_m[:, 1]
    is_crack, is_once, is_edge = (np.abs(y) < 0.002) & (x < 0.05), y > 0.015, x > 0.24
    assert f.confirmed[is_crack].mean() > 0.97 and (f.poses_support[is_crack] == 3).all()
    assert not f.confirmed[is_once].any()                   # three poses looked, one saw it
    assert (f.poses_in_view[is_once] == 3).all() and (f.poses_support[is_once] == 1).all()
    assert f.confirmed[is_edge].all() and (f.poses_in_view[is_edge] == 1).all()     # one pose could see it: its frames decide


def test_pose_error_needs_slack():
    crack = line(-0.03, 0.03)
    def run(slack):
        m = mf.ConsensusMap(mf.TrackParams(min_frames=2, min_poses=2, pose_slack_mm=slack))
        m.add(obs("a", "A", crack))
        m.add(obs("b", "B", crack + [0.0, 0.004, 0.0]))     # the second pose puts the crack 4 mm to the side
        return m.fuse()
    assert not run(0.0).confirmed.any()
    assert run(4.0).confirmed.all()


def test_order_polylines_orders_and_drops_short_pieces():
    rng = np.random.default_rng(1)
    pts = line(0.0, 0.05, step=0.001)
    pts[:, 1] = 0.004 * np.sin(pts[:, 0] * 200)
    stub = line(0.08, 0.083, step=0.001)
    mixed = np.vstack([pts, stub])
    rng.shuffle(mixed)
    lines = mf.order_polylines(mixed, 0.0018, 0.005)
    assert len(lines) == 1 and len(lines[0]) == len(pts)
    xs = lines[0][:, 0]
    assert (np.diff(xs) > 0).all() or (np.diff(xs) < 0).all()
    assert mf.order_polylines(np.empty((0, 3)), 0.002, 0.005) == []


def test_image_space_confirmation_for_a_burst_without_depth():
    base = np.zeros((60, 80), bool)
    base[30, 10:70] = True
    masks = [base.copy() for _ in range(4)]
    masks[1][10:13, 10:20] = True                           # a blob in one frame only
    masks[3][10:13, 10:20] = True                           # ... and in the last
    rows = mf.confirm_components(masks, min_frames=3)
    assert sorted((r["frames"], r["confirmed"]) for r in rows) == [(2, False), (4, True)]
    keep = mf.confirmed_mask(masks, min_frames=3)
    assert keep[30, 40] and not keep[11, 15]
    assert mf.TrackParams.from_config({"multiframe": {"min_frames": 3, "junk": 1}}).min_frames == 3
