import json, sys
from pathlib import Path
import numpy as np
from PIL import Image
from crackvision import crack_filter as cf, specimen as sp, specimen_eval as se, geometry
from crackvision.config import load_config
from crackvision.live_predictor import LivePredictor
from crackvision.recording import _read_depth_png
cfg = load_config(); cfg.raw.setdefault("crack_filter", {})["groove_filter"] = True
P = cf.FilterParams.from_config(cfg); lp = LivePredictor(cfg)
spec = sp.load_specimen(sp.ensure_extracted(Path("specimens"), "crack_01"))
gains = (0.5, 0.7, 1.0, 1.3, 1.6, 1.8)
tab = {g: [] for g in gains}
for run in sorted(Path(sys.argv[1]).glob("*/run_001")):
    s = json.loads((run / "session.json").read_text()); ci = s["color_intrinsics"]
    intr = geometry.Intrinsics.from_stream_dict({"width": ci["width"], "height": ci["height"], "intrinsics": ci})
    rgb0 = np.asarray(Image.open(run / "color/000000_color.png").convert("RGB")).astype(np.float32)
    d = _read_depth_png(run / "depth/000000_depth.png")
    reg = se.register_plate(rgb0.astype(np.uint8), d, s["depth_scale_m_per_unit"], intr, spec)
    X, Y = se.plate_xy_of_image(intr, reg.R, reg.t)
    r_, c_, ins = spec.xy_to_pixel(np.nan_to_num(X, nan=-1e6), np.nan_to_num(Y, nan=-1e6))
    gt = np.where(ins & np.isfinite(X), spec.mask[r_, c_], False)
    for g in gains:
        rgb = np.clip(rgb0 * g, 0, 255).astype(np.uint8)
        res = cf.analyse(lp.predict_probs(rgb), P, gray=cf.to_gray(rgb), depth_u16=d, depth_scale=s["depth_scale_m_per_unit"], intrinsics=ci)
        acc = res.accepted_mask
        crack = [c for c in res.components if c["accepted"]]
        tp = (acc & gt).sum(); rec = tp / max(gt.sum(), 1); prec = tp / max(acc.sum(), 1)
        mp = max([c["mean_p"] for c in crack], default=0.0)
        tab[g].append((rec, prec, mp, len(crack), float(np.median(rgb))))
for g in gains:
    a = np.array(tab[g]); print(f"gain x{g}: median grey {np.median(a[:,4]):5.0f}  crack accepted in {int((a[:,3]>0).sum())}/{len(a)}  pixel recall {a[:,0].mean():.3f} precision {a[:,1].mean():.3f}  best mean_p {a[:,2].mean():.3f} (min {a[:,2].min():.3f})")
