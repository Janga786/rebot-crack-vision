#!/usr/bin/env python3
"""The gate's groove verdict from one depth frame against a fused burst, on synthetic bursts and real recordings.

Synthetic: the burst groups of the 140-frame set (five frames per pose; the crack at 15, 20 and 30 cm, and the
all-negatives scene at 20 cm). Real: every still recording under data/recordings (30 frames of flat paper prints,
848x480): nothing there has a groove, so every "verified" is a false one.

For each component of the gate: the verdict with frame 0's depth, and with the burst fused by
crackvision.depth_fusion.fuse_burst (the gate told how many frames went in). Writes
evidence/perception/depth-2026-11-09/groove_fusion.{json,md}. Reads files only.
"""

from __future__ import annotations

import argparse
import json
import sys
from collections import Counter
from pathlib import Path

import numpy as np
from PIL import Image

from crackvision import crack_filter as cf
from crackvision import depth_fusion as df
from crackvision.config import ConfigError, add_common_args, load_config
from crackvision.logging_setup import EXIT_OK, EXIT_USAGE
from crackvision.recording import _read_depth_png

TOOL = "groove_fusion_study"


def what(labels: np.ndarray | None, mask: np.ndarray) -> str:
    if labels is None:
        return "flat paper scene"
    from crackvision import synth_d405 as sd
    v = labels[mask]
    if float((v == sd.LABEL_CRACK).mean()) >= 0.15:              # the model's mask is fatter than the crack
        return "crack"
    k = int(np.bincount(v).argmax())
    return sd.LABEL_NAMES.get(k, str(k))


def run(predictor, params, rgb, stack, scale, intr, labels) -> list[dict]:
    prob = predictor.predict_probs(rgb)
    gray = cf.to_gray(rgb)
    fb = df.fb_px_m(intr["fx"])
    fused = df.fuse_burst(stack, scale, fb)
    one = cf.analyse(prob, params, gray=gray, depth_u16=stack[0], depth_scale=scale, intrinsics=intr)
    many = cf.analyse(prob, params, gray=gray, depth_u16=fused.as_u16(scale), depth_scale=scale, intrinsics=intr,
                      depth_frames=len(stack))
    rows = []
    for a, b in zip(one.components, many.components):
        ga, gb = a.get("groove") or {}, b.get("groove") or {}
        rows.append({"component": a["id"], "on": what(labels, one.labels == a["id"]), "distance_m": a.get("depth_m"),
                     "length_mm": a.get("length_mm"),
                     "one_frame": {k: ga.get(k) for k in ("verdict", "median_mm", "p90_mm", "valid_fraction", "threshold_mm")},
                     "fused": {k: gb.get(k) for k in ("verdict", "median_mm", "p90_mm", "valid_fraction", "threshold_mm")}})
    return rows


def main(argv: list[str] | None = None) -> int:
    p = add_common_args(argparse.ArgumentParser(description=__doc__.split("\n")[0]))
    p.add_argument("--out", type=Path, default=None)
    args = p.parse_args(argv)
    try:
        cfg = load_config(path=args.config, root=args.root)
    except ConfigError as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_USAGE
    root = cfg.root
    from crackvision.live_predictor import LivePredictor
    predictor = LivePredictor(cfg)
    params = cf.FilterParams.from_config(cfg)
    doc = {"schema": "crackvision.groove_fusion_study/1", "synthetic": [], "real": []}
    syn = root / "data" / "synthetic_d405" / "crack_01"
    bursts = sorted({f.name.rsplit("_k", 1)[0] for f in syn.glob("burst*_k0_color.png")})
    for b in bursts:
        ks = sorted(syn.glob(f"{b}_k*_color.png"))
        meta = json.loads((syn / f"{b}_k0.json").read_text())
        stack = np.stack([_read_depth_png(c.with_name(c.name.replace("_color", "_depth"))) for c in ks])
        rgb = np.asarray(Image.open(ks[0]).convert("RGB"))
        labels = np.asarray(Image.open(syn / f"{b}_k0_labels.png"))
        doc["synthetic"].append({"burst": b, "frames": len(ks),
                                 "components": run(predictor, params, rgb, stack, float(meta["depth_scale_m_per_unit"]),
                                                   meta["color_intrinsics"], labels)})
    for rec in sorted((root / "data" / "recordings").glob("*/")):
        if not (rec / "session.json").is_file():
            continue
        info = json.loads((rec / "session.json").read_text())
        if info["color_intrinsics"]["width"] != 848:
            continue
        ds, cs = sorted((rec / "depth").glob("*_depth.png"))[:30], sorted((rec / "color").glob("*_color.png"))
        if len(ds) < 5 or not cs:
            continue
        stack = np.stack([_read_depth_png(f) for f in ds])
        rgb = np.asarray(Image.open(cs[0]).convert("RGB"))
        doc["real"].append({"recording": rec.name, "frames": len(ds),
                            "components": run(predictor, params, rgb, stack, float(info["depth_scale_m_per_unit"]),
                                              info["color_intrinsics"], None)})
    L = ["# Groove verdict: one depth frame against a fused burst", "", "`tools/groove_fusion_study.py`.", ""]
    for key, title, label in (("synthetic", "Synthetic bursts (5 frames)", "synthetic"), ("real", "Real still recordings (30 frames, flat paper: no groove exists)", "saved real frames")):
        L += [f"## {title}: {label}", "", "| Scene | # | on | distance m | one frame: verdict (median / p90 / threshold mm, valid) | fused: verdict (median / p90 / threshold mm, valid) |",
              "|---|---|---|---|---|---|"]
        tally = Counter()
        for s in doc[key]:
            for c in s["components"]:
                a, b = c["one_frame"], c["fused"]
                if a["verdict"] is None and b["verdict"] is None:
                    continue
                tally[(c["on"] == "crack", a["verdict"], b["verdict"])] += 1
                L.append(f"| {s.get('burst', s.get('recording'))} | {c['component']} | {c['on']} | {c['distance_m']} | "
                         f"{a['verdict']} ({a['median_mm']} / {a['p90_mm']} / {a['threshold_mm']}, {a['valid_fraction']}) | "
                         f"{b['verdict']} ({b['median_mm']} / {b['p90_mm']} / {b['threshold_mm']}, {b['valid_fraction']}) |")
        doc[key + "_tally"] = [{"crack": k[0], "one_frame": k[1], "fused": k[2], "components": v} for k, v in sorted(tally.items(), key=str)]
        L.append("")
    out = args.out or root / "evidence" / "perception" / "depth-2026-11-09"
    out.mkdir(parents=True, exist_ok=True)
    (out / "groove_fusion.json").write_text(json.dumps(doc, indent=1) + "\n")
    (out / "groove_fusion.md").write_text("\n".join(L) + "\n")
    print("\n".join(L))
    return EXIT_OK


if __name__ == "__main__":
    raise SystemExit(main())
