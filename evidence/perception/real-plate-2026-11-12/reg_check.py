import json, sys
from pathlib import Path
import numpy as np
from PIL import Image
from crackvision import geometry, specimen as sp, specimen_eval as se
from crackvision.recording import _read_depth_png
spec = sp.load_specimen(sp.ensure_extracted(Path("specimens"), "crack_01"))
for run in sorted(Path(sys.argv[1]).glob("*/run_001")):
    s = json.loads((run / "session.json").read_text()); ci = s["color_intrinsics"]
    intr = geometry.Intrinsics.from_stream_dict({"width": ci["width"], "height": ci["height"], "intrinsics": ci})
    rgb = np.asarray(Image.open(run / "color/000000_color.png").convert("RGB")); d = _read_depth_png(run / "depth/000000_depth.png")
    for m in ("pattern", "outline"):
        try:
            r = se.register_plate(rgb, d, s["depth_scale_m_per_unit"], intr, spec, method=m)
            cam = -(r.R.T @ r.t)
            print(f"{run.parent.name:16s} {m:8s} OK {r.method:20s} reproj {r.reproj_px_rms:5.2f}px plane {r.plane_rms_mm} cam_h {cam[2]*100:5.1f}cm warn {len(r.warnings)} {[w[:70] for w in r.warnings]}")
        except se.RegistrationError as e:
            print(f"{run.parent.name:16s} {m:8s} FAIL {str(e)[:110]}")
