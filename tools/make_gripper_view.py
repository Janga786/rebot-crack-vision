#!/usr/bin/env python3
"""tools/make_gripper_view.py — cut the real gripper out of a real D405 frame for the simulator (2026-11-12).

The camera is rigidly mounted on the gripper, so the gripper looks the same in every frame: what stands in front
of the camera at < 15 cm near the fingertip's image position, plus its black no-depth body right next to it. Saved
as specimens/gripper_view/gripper_848x480.npz (crop box, colour, depth in metres, mask); crackvision.depth_session
pastes it into the simulated frames (depth-sim, smooth-sim) so the trace frames show what the real ones will.

    ./env.sh python tools/make_gripper_view.py [--run tests/fixtures/real_plate_2026-11-11/stop_spec03_2/run_001]
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import cv2
import numpy as np
from PIL import Image
from scipy import ndimage

REPO = Path(__file__).resolve().parents[1]
OUT = REPO / "specimens" / "gripper_view" / "gripper_848x480.npz"
TIP_RC = (351, 449)          # the fitted fingertip's image position (observed_in_camera_optical_m)
NEAR_M = 0.15                # the fingertip is 13.8 cm out; the plate in a trace frame >= 17 cm


def cut(rgb: np.ndarray, depth_u16: np.ndarray, scale: float) -> dict:
    from crackvision.recording import _read_depth_png  # noqa: F401  (same package; keeps the import cheap here)
    H, W = depth_u16.shape
    gray = cv2.cvtColor(rgb, cv2.COLOR_RGB2GRAY)
    nearv = (depth_u16 > 0) & (depth_u16 * scale < NEAR_M)
    keep = np.zeros_like(nearv)
    keep[TIP_RC[0] - 20:, TIP_RC[1] - 110:TIP_RC[1] + 130] = True
    nearv &= keep
    lab, _ = ndimage.label(ndimage.binary_closing(nearv, iterations=6))
    ids, counts = np.unique(lab[lab > 0], return_counts=True)
    if not len(ids):
        raise SystemExit("no gripper (nothing nearer than 15 cm below the fingertip)")
    core = lab == ids[np.argmax(counts)]
    m = core | ((depth_u16 == 0) & (gray < 60) & ndimage.binary_dilation(core, iterations=10))
    m = ndimage.binary_closing(m, iterations=3) & (np.arange(H)[:, None] >= TIP_RC[0] - 10)
    rr, cc = np.nonzero(m)
    r0, r1, c0, c1 = rr.min(), rr.max() + 1, cc.min(), cc.max() + 1
    return {"box": np.array([r0, r1, c0, c1]), "size": np.array([H, W]), "mask": m[r0:r1, c0:c1],
            "rgb": rgb[r0:r1, c0:c1], "depth_m": (depth_u16[r0:r1, c0:c1] * scale).astype(np.float32)}


def main() -> int:
    from crackvision.recording import _read_depth_png
    p = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    p.add_argument("--run", type=Path, default=REPO / "tests/fixtures/real_plate_2026-11-11/stop_spec03_2/run_001")
    p.add_argument("--out", type=Path, default=OUT)
    a = p.parse_args()
    s = json.loads((a.run / "session.json").read_text())
    rgb = np.asarray(Image.open(a.run / "color/000000_color.png").convert("RGB"))
    d = _read_depth_png(a.run / "depth/000000_depth.png")
    g = cut(rgb, d, float(s["depth_scale_m_per_unit"]))
    a.out.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(a.out, source=str(a.run.relative_to(REPO) if a.run.is_relative_to(REPO) else a.run), **g)
    print(f"{a.out}: box {g['box'].tolist()}, {int(g['mask'].sum())} px")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
