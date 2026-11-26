#!/usr/bin/env python3
"""Per detected component: the gate's groove verdict (ring plane, model noise) against the point cloud's
(crackvision.pointcloud.component_evidence: local surface, measured roughness).

Synthetic: every frame of the 140-frame set; each component of the gate is named by what it lies on (crack, text,
tape seam, bright line, cable, shadow edge, ...), so "groove" on anything but the crack or the cable's shadow side is
a false verification and "flat"/"raised" on the crack is a false rejection. Saved real frames: the 2026-10-30 search
stops and the first frame of each still recording (a paper print on a desk: no crack there has a groove).

Writes evidence/perception/accuracy-2026-11-10/depth_evidence.{json,md}. Reads files only; the gate's decisions are
not changed by anything here.
"""

from __future__ import annotations

import argparse
import json
import sys
from collections import Counter, defaultdict
from pathlib import Path

import cv2
import numpy as np

from crackvision import crack_filter as cf
from crackvision import depth_fusion as df
from crackvision import pointcloud as pc
from crackvision.config import ConfigError, add_common_args, load_config
from crackvision.logging_setup import EXIT_OK, EXIT_USAGE
from crackvision.recording import _read_depth_png

TOOL = "depth_evidence_study"
OLD = {"verified": "groove", "flat": "flat", "raised": "raised", "unverified_narrow": "unknown", "unverified_no_depth": "unknown"}


def what(labels: np.ndarray | None, mask: np.ndarray) -> str:
    if labels is None:
        return "real scene"
    from crackvision import synth_d405 as sd
    v = labels[mask]
    if float((v == sd.LABEL_CRACK).mean()) >= 0.15:
        return "crack"
    return sd.LABEL_NAMES.get(int(np.bincount(v).argmax()), "?")


def run(predictor, params, P, rgb, depth_u16, scale, intr, labels) -> list[dict]:
    prob = predictor.predict_probs(rgb)
    res = cf.analyse(prob, params, gray=cf.to_gray(rgb), depth_u16=depth_u16, depth_scale=scale, intrinsics=intr)
    fb = df.fb_px_m(intr["fx"])
    ls = pc.local_surface(depth_u16.astype(np.float64) * scale, fb, P)
    rows = []
    for c in res.components:
        m = res.component_mask(c["id"])
        g = c.get("groove") or {}
        ev = pc.component_evidence(ls, m, P, dark_width_px=g.get("dark_width_px"))
        rows.append({"component": c["id"], "on": what(labels, m), "accepted": bool(c["accepted"]), "distance_m": c.get("depth_m"),
                     "gate": OLD.get(g.get("verdict"), "unknown"), "gate_detail": g, "cloud": ev["verdict"], "cloud_detail": ev})
    return rows


def to_md(doc: dict) -> str:
    L = ["# Depth evidence per component: gate's ring-plane test against the point cloud's local surface", ""]
    for part, title in (("synthetic", "Synthetic, 140 frames, one depth frame each"), ("real", "Saved real frames (paper print on a desk; no crack with a groove)")):
        t = doc.get(part + "_table")
        if not t:
            continue
        L += [f"## {title}", "", "| Component lies on | n | gate: groove / flat / raised / unknown | cloud: groove / flat / raised / unknown |",
              "|---|---|---|---|"]
        for on, r in t.items():
            L.append(f"| {on} | {r['n']} | " + " / ".join(str(r["gate"].get(k, 0)) for k in ("groove", "flat", "raised", "unknown")) + " | "
                     + " / ".join(str(r["cloud"].get(k, 0)) for k in ("groove", "flat", "raised", "unknown")) + " |")
        L.append("")
    if doc.get("crack_by_distance"):
        L += ["## Synthetic crack components by distance: verified as a groove", "", "| Distance cm | n | gate | cloud |", "|---|---|---|---|"]
        for d, r in doc["crack_by_distance"].items():
            L.append(f"| {d} | {r['n']} | {r['gate']} | {r['cloud']} |")
    return "\n".join(L) + "\n"


def table(rows: list[dict]) -> dict:
    t: dict = defaultdict(lambda: {"n": 0, "gate": Counter(), "cloud": Counter()})
    for r in rows:
        e = t[r["on"]]
        e["n"] += 1
        e["gate"][r["gate"]] += 1
        e["cloud"][r["cloud"]] += 1
    return {k: {"n": v["n"], "gate": dict(v["gate"]), "cloud": dict(v["cloud"])} for k, v in sorted(t.items(), key=lambda kv: -kv[1]["n"])}


def main(argv: list[str] | None = None) -> int:
    p = add_common_args(argparse.ArgumentParser(description=__doc__.split("\n")[0]))
    p.add_argument("--set", default="crack_01", help="folder under data/synthetic_d405")
    p.add_argument("--limit", type=int, default=None)
    args = p.parse_args(argv)
    try:
        cfg = load_config(path=args.config, root=args.root)
    except ConfigError as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_USAGE
    from crackvision import synth_d405 as sd
    from crackvision.live_predictor import LivePredictor
    root = Path(cfg.root)
    predictor, params, P = LivePredictor(cfg), cf.FilterParams.from_config(cfg), pc.CloudParams.from_config(cfg)
    syn, real = [], []
    d = root / "data" / "synthetic_d405" / args.set
    names = sorted(f.stem for f in d.glob("*.json") if f.stem != "manifest")[:args.limit]
    for k, name in enumerate(names):
        meta = json.loads((d / f"{name}.json").read_text())
        rgb = cv2.cvtColor(cv2.imread(str(d / f"{name}_color.png")), cv2.COLOR_BGR2RGB)
        labels = cv2.imread(str(d / f"{name}_labels.png"), cv2.IMREAD_UNCHANGED)
        for r in run(predictor, params, P, rgb, _read_depth_png(d / f"{name}_depth.png"), float(meta["depth_scale_m_per_unit"]),
                     meta["color_intrinsics"], labels):
            syn.append({"frame": name, **r})
        if (k + 1) % 20 == 0:
            print(f"{TOOL}: {k + 1}/{len(names)}", flush=True)
    intr = sd.load_intrinsics(root)
    stops = root / "data" / "crack_trace" / "print01_search"
    views = [(f"2026-10-30 {c.name[:7]}", c, c.with_name(c.name.replace("_color", "_depth")), 1e-4, intr)
             for c in sorted(stops.glob("stop_*_color.png"))]
    for s in sorted((root / "data" / "recordings").glob("*/session.json")):
        doc = json.loads(s.read_text())
        if doc.get("color_intrinsics", {}).get("width") == 848 and (s.parent / "color").is_dir():
            c = sorted((s.parent / "color").glob("*.png"))
            dp = sorted((s.parent / "depth").glob("*.png"))
            if c and dp:
                views.append((s.parent.name, c[0], dp[0], float(doc["depth_scale_m_per_unit"]), doc["color_intrinsics"]))
    for name, c, dp, scale, it in views:
        if not dp.exists():
            continue
        rgb = cv2.cvtColor(cv2.imread(str(c)), cv2.COLOR_BGR2RGB)
        for r in run(predictor, params, P, rgb, _read_depth_png(dp), scale, it, None):
            real.append({"frame": name, **r})
    by_d: dict = defaultdict(lambda: {"n": 0, "gate": 0, "cloud": 0})
    for r in syn:
        if r["on"] == "crack" and r["distance_m"]:
            e = by_d[int(round(r["distance_m"] * 20)) * 5]
            e["n"] += 1
            e["gate"] += r["gate"] == "groove"
            e["cloud"] += r["cloud"] == "groove"
    doc = {"tool": TOOL, "cloud_params": P.__dict__, "synthetic_table": table(syn), "real_table": table(real),
           "crack_by_distance": {str(k): v for k, v in sorted(by_d.items())}, "synthetic": syn, "real": real}
    out = root / "evidence" / "perception" / "accuracy-2026-11-10"
    out.mkdir(parents=True, exist_ok=True)
    (out / "depth_evidence.json").write_text(json.dumps(doc, indent=1, default=float) + "\n")
    (out / "depth_evidence.md").write_text(to_md(doc))
    print(to_md(doc))
    return EXIT_OK


if __name__ == "__main__":
    sys.exit(main())
