#!/usr/bin/env python3
"""The classical dark-ridge filter and gap bridging (crackvision.ridge) on the synthetic set and the saved real frames.

Synthetic (data/synthetic_d405/<specimen>, the 140-frame set; truth = the true pose, gt_mask and labels of each
frame): four variants of the accepted mask — the gate as configured, + bridging, + outline refinement
(inference.refine_scales [1.0, 2.0]), + both — scored in the image:
  length recall   share of each true centerline (0.1 mm steps, projected with the true pose) within 1 mm of the
                  accepted mask's skeleton; main crack and branches pooled separately
  clDice          centre-line Dice against gt_mask (1 px tolerance)
  pieces          connected pieces of the accepted mask on the crack (1 = detected whole)
  added pixels    what bridging (and, in the +extend variants, following the ridge past each end) added, on the crack (within 1 mm of gt_mask) and off it, by what the pixel shows
Also: the ridge filter alone as a detector (pixel precision / recall against gt_mask, 1 px tolerance) next to the
gate's accepted mask, and the second-opinion number (share of a component's skeleton on a ridge) for components on
the crack and on each kind of negative.

Saved real frames (2026-10-30 search stops, first frame of each still recording): bridges added and refused, and
whether any added pixel lies on a row of print (text_veto.find_text_lines) or within 3 px of a component the gate
rejected.

Writes evidence/perception/accuracy-2026-11-10/ridge_study.{json,md} and overlays of every real-frame bridge.
Reads files only; the predictor runs frame by frame.
"""

from __future__ import annotations

import argparse
import json
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np
from PIL import Image
from scipy import ndimage

from crackvision import crack_filter as cf
from crackvision import geometry, ridge, text_veto
from crackvision import specimen as sp
from crackvision import specimen_eval as se
from crackvision import synth_d405 as sd
from crackvision.config import ConfigError, add_common_args, load_config
from crackvision.logging_setup import EXIT_OK, EXIT_PRECONDITION, EXIT_USAGE
from crackvision.recording import _read_depth_png

TOOL = "ridge_study"
VARIANTS = ("default", "default+bridge", "default+bridge+extend", "refined", "refined+bridge", "refined+bridge+extend")
NB8 = np.ones((3, 3), int)


def synth_frames(d: Path) -> list[str]:
    return sorted(p.name[:-len("_color.png")] for p in d.glob("*_color.png") if (d / (p.name[:-len("_color.png")] + ".json")).is_file())


def centerline_pixels(spec: sp.Specimen, intr: geometry.Intrinsics, R: np.ndarray, t: np.ndarray):
    """[(kind, rows, cols, tolerance px for 1 mm)] of the true centerlines in view."""
    out = []
    for ln in spec.centerlines:
        xy, _, _ = ln.dense(0.1)
        pc = np.column_stack([xy, np.zeros(len(xy))]) * 1e-3 @ R.T + t
        rr, cc = se.project_points(intr, pc)
        vis = (rr >= 0) & (rr <= intr.height - 1) & (cc >= 0) & (cc <= intr.width - 1) & (pc[:, 2] > 0)
        out.append((ln.kind, rr[vis], cc[vis], intr.fx * 1e-3 / pc[vis, 2]))
    return out


def score_mask(mask: np.ndarray, gt: np.ndarray, lines, on_crack: np.ndarray) -> dict:
    from skimage.morphology import skeletonize
    sk = skeletonize(mask)
    dist = ndimage.distance_transform_edt(~sk) if sk.any() else np.full(mask.shape, np.inf)
    hits = defaultdict(lambda: [0, 0])
    for kind, rr, cc, tol in lines:
        if len(rr) == 0:
            continue
        d = dist[np.clip(np.rint(rr).astype(int), 0, mask.shape[0] - 1), np.clip(np.rint(cc).astype(int), 0, mask.shape[1] - 1)]
        k = "main" if kind == "main" else "branch"
        hits[k][0] += int((d <= tol).sum())
        hits[k][1] += len(d)
    lab, _ = ndimage.label(mask, structure=NB8)
    ids = np.unique(lab[mask & on_crack])
    cl = ridge.cldice(mask, gt, tolerance_px=1)
    return {"hits": {k: v for k, v in hits.items()}, "pieces_on_crack": int((ids > 0).sum()),
            "cldice": cl["cldice"], "tprec": cl["tprec"], "tsens": cl["tsens"]}


def pr_tolerant(det: np.ndarray, gt: np.ndarray) -> tuple[int, int, int, int]:
    """(detected px within 1 px of truth, detected px, true px within 1 px of a detection, true px)."""
    gt_g, det_g = ndimage.binary_dilation(gt, structure=NB8), ndimage.binary_dilation(det, structure=NB8)
    return int((det & gt_g).sum()), int(det.sum()), int((gt & det_g).sum()), int(gt.sum())


def what(labels: np.ndarray, mask: np.ndarray) -> str:
    v = labels[mask]
    if len(v) == 0:
        return "none"
    if float((v == sd.LABEL_CRACK).mean()) >= 0.15:
        return "crack"
    return sd.LABEL_NAMES.get(int(np.bincount(v).argmax()), "?")


def run_synthetic(cfg, predictor, params, RP: ridge.RidgeParams, specimen: str, scales, limit: int | None) -> dict:
    d = cfg.root / "data" / "synthetic_d405" / specimen
    names = synth_frames(d)
    if limit:
        names = names[:: max(len(names) // limit, 1)][:limit]
    spec = sp.load_specimen(sp.ensure_extracted(cfg.root / "specimens", specimen))
    agg = {v: {"hits": defaultdict(lambda: [0, 0]), "pieces": [], "cldice": [], "whole": 0} for v in VARIANTS}
    added = {v: defaultdict(int) for v in VARIANTS if "+" in v}
    bridges = {v: 0 for v in added}
    refused = {v: defaultdict(int) for v in added}
    pr = {"ridge>=min": [0, 0, 0, 0], "ridge>=2min": [0, 0, 0, 0], "ridge>=4min": [0, 0, 0, 0], "gate accepted": [0, 0, 0, 0],
          "network p>0.5": [0, 0, 0, 0]}
    support = defaultdict(list)
    frames_with_crack = 0
    per_frame = []
    for name in names:
        meta = json.loads((d / f"{name}.json").read_text())
        intr_d = meta["color_intrinsics"]
        intr = geometry.Intrinsics.from_stream_dict({"width": intr_d["width"], "height": intr_d["height"], "intrinsics": intr_d})
        rgb = np.asarray(Image.open(d / f"{name}_color.png").convert("RGB"))
        depth = _read_depth_png(d / f"{name}_depth.png")
        labels = np.asarray(Image.open(d / f"{name}_labels.png"))
        gt = np.asarray(Image.open(d / f"{name}_gt_mask.png")) > 0
        R, t = np.array(meta["pose"]["R"]), np.array(meta["pose"]["t_m"])
        gray = cf.to_gray(rgb)
        prob = predictor.predict_probs_multiscale(rgb, (1.0,))
        res = cf.analyse(prob, params, gray=gray, depth_u16=depth, depth_scale=float(meta["depth_scale_m_per_unit"]),
                         intrinsics=intr_d)
        ref = cf.refine_accepted(res, predictor.predict_probs_multiscale(rgb, tuple(scales)), params) if res.accepted else res
        resp = ridge.dark_ridge_response(gray, RP.sigmas_px, gradient_k=RP.gradient_k, blob_beta=RP.blob_beta)
        masks = {"default": res.accepted_mask, "refined": ref.accepted_mask}
        for base in ("default", "refined"):
            b = ridge.bridge_result(res, gray, prob, accepted_mask=masks[base], P=RP, response=resp)
            v = f"{base}+bridge"
            masks[v] = b.mask
            bridges[v] += len(b.bridges)
            for x in b.refused:
                refused[v][x["why"]] += 1
            lines_tol = float(np.median(np.concatenate([tol for *_, tol in centerline_pixels(spec, intr, R, t)] or [np.array([4.0])])))
            near_gt = ndimage.binary_dilation(gt, iterations=max(int(round(lines_tol)), 1)) if gt.any() else gt
            e = ridge.extend_result(res, gray, prob, accepted_mask=b.mask, P=RP, response=resp)
            ve = f"{base}+bridge+extend"
            masks[ve] = e.mask
            bridges[ve] += len(e.bridges)
            for x in e.bridges:
                refused[ve]["stopped:" + x["stopped"]] += 1
            for vv, add in ((v, b.added), (ve, e.added)):
                added[vv]["on_crack"] += int((add & near_gt).sum())
                off = add & ~near_gt
                for lab_id in np.unique(labels[off]):
                    added[vv]["off_crack:" + sd.LABEL_NAMES.get(int(lab_id), str(lab_id))] += int((off & (labels == lab_id)).sum())
        lines = centerline_pixels(spec, intr, R, t)
        has_crack = bool(gt.any())
        frames_with_crack += has_crack
        on_crack = ndimage.binary_dilation(gt, iterations=2)
        row = {"frame": name}
        for v in VARIANTS:
            s = score_mask(masks[v], gt, lines, on_crack)
            for k, (a, n) in s["hits"].items():
                agg[v]["hits"][k][0] += a
                agg[v]["hits"][k][1] += n
            if has_crack:
                agg[v]["pieces"].append(s["pieces_on_crack"])
                agg[v]["whole"] += s["pieces_on_crack"] == 1
                if s["cldice"] is not None:
                    agg[v]["cldice"].append(s["cldice"])
            row[v] = {"pieces": s["pieces_on_crack"], "cldice": None if s["cldice"] is None else round(s["cldice"], 4)}
        per_frame.append(row)
        for key, det in (("ridge>=min", resp >= RP.min_response), ("ridge>=2min", resp >= 2 * RP.min_response),
                         ("ridge>=4min", resp >= 4 * RP.min_response), ("gate accepted", res.accepted_mask), ("network p>0.5", prob > 0.5)):
            for i, x in enumerate(pr_tolerant(det, gt)):
                pr[key][i] += x
        sup = ridge.component_support(res.labels, res.components, resp, RP)
        for c in res.components:
            s = sup.get(c["id"], {}).get("ridge_support")
            if s is not None:
                support[what(labels, res.labels == c["id"])].append((s, bool(c["accepted"])))
        print(f"{TOOL}: {name}: pieces {[row[v]['pieces'] for v in VARIANTS]}", file=sys.stderr)

    def rate(a, n):
        return None if n == 0 else round(a / n, 4)

    table = {}
    for v in VARIANTS:
        a = agg[v]
        table[v] = {"main_length_recall": rate(*a["hits"]["main"]), "branch_length_recall": rate(*a["hits"]["branch"]),
                    "cldice_mean": round(float(np.mean(a["cldice"])), 4) if a["cldice"] else None,
                    "pieces_on_crack_mean": round(float(np.mean(a["pieces"])), 3) if a["pieces"] else None,
                    "frames_crack_in_one_piece": int(a["whole"]), "frames_with_crack": frames_with_crack}
    detector = {k: {"precision_1px": rate(v[0], v[1]), "recall_1px": rate(v[2], v[3]), "detected_px": v[1]} for k, v in pr.items()}
    second = {k: {"components": len(v), "ridge_support_median": round(float(np.median([s for s, _ in v])), 3),
                  "ridge_support_p10": round(float(np.percentile([s for s, _ in v], 10)), 3),
                  "ridge_support_p90": round(float(np.percentile([s for s, _ in v], 90)), 3),
                  "accepted_by_gate": int(sum(a for _, a in v))} for k, v in sorted(support.items())}
    return {"label": "synthetic", "set": str(d.relative_to(cfg.root)), "frames": len(names), "variants": table,
            "bridging": {v: {"bridges": bridges[v], "refused": dict(refused[v]), "added_px": dict(added[v])} for v in added},
            "ridge_alone_as_detector": detector, "second_opinion_by_what_the_component_shows": second, "per_frame": per_frame}


def real_frames(root: Path) -> list[tuple[str, Path, Path, Path]]:
    out = []
    search = root / "data" / "crack_trace" / "print01_search"
    rec0 = root / "data" / "recordings" / "preflight_20261030T184653Z" / "session.json"
    for c in sorted(search.glob("stop_*_color.png")):
        out.append((f"oct30/{c.name[:7]}", c, c.with_name(c.name.replace("_color", "_depth")), rec0))
    for rec in sorted((root / "data" / "recordings").glob("*/")):
        cs, ds = sorted((rec / "color").glob("*_color.png")), sorted((rec / "depth").glob("*_depth.png"))
        if cs and ds and (rec / "session.json").is_file():
            out.append((f"recordings/{rec.name}", cs[0], ds[0], rec / "session.json"))
    return out


def run_real(cfg, predictor, params, RP: ridge.RidgeParams, scales, out_dir: Path) -> dict:
    rows = []
    for tag, color, depth, session in real_frames(cfg.root):
        info = json.loads(session.read_text())
        intr, scale = info["color_intrinsics"], float(info["depth_scale_m_per_unit"])
        rgb = np.asarray(Image.open(color).convert("RGB"))
        if rgb.shape[1] != intr["width"]:
            continue
        gray = cf.to_gray(rgb)
        prob = predictor.predict_probs_multiscale(rgb, (1.0,))
        res = cf.analyse(prob, params, gray=gray, depth_u16=_read_depth_png(depth), depth_scale=scale, intrinsics=intr)
        ref = cf.refine_accepted(res, predictor.predict_probs_multiscale(rgb, tuple(scales)), params) if res.accepted else res
        resp = ridge.dark_ridge_response(gray, RP.sigmas_px, gradient_k=RP.gradient_k, blob_beta=RP.blob_beta)
        text_rows = text_veto.find_text_lines(gray, params.text or text_veto.TextParams())[1]
        rejected = np.asarray(res.candidate, bool) & ~np.asarray(res.accepted_mask, bool) & ~ridge.short_fragments(res)
        near_rej = ndimage.binary_dilation(rejected, iterations=3) if rejected.any() else rejected
        sup = ridge.component_support(res.labels, res.components, resp, RP)
        row = {"frame": tag, "accepted": [c["id"] for c in res.accepted],
               "rejected": {str(c["id"]): c["reject_reasons"] for c in res.components if not c["accepted"]},
               "ridge_support": {str(k): v["ridge_support"] for k, v in sup.items()}}
        for base, m in (("default", res.accepted_mask), ("refined", ref.accepted_mask)):
            b = ridge.bridge_result(res, gray, prob, accepted_mask=m, P=RP, response=resp)
            lab0 = ndimage.label(m, structure=NB8)[1]
            lab1 = ndimage.label(b.mask, structure=NB8)[1]
            row[base] = {"bridges": [{k: x[k] for k in ("from", "to", "gap_px", "path_px", "gap_mm", "turn_deg", "response_p") if k in x}
                                     for x in b.bridges],
                         "refused": dict(sorted({w: sum(1 for x in b.refused if x["why"] == w) for w in {x["why"] for x in b.refused}}.items())),
                         "added_px": int(b.added.sum()), "pieces_before_after": [int(lab0), int(lab1)],
                         "added_px_on_text_rows": int((b.added & text_rows).sum()),
                         "added_px_within_3px_of_rejected": int((b.added & near_rej).sum())}
            e = ridge.extend_result(res, gray, prob, accepted_mask=b.mask, P=RP, response=resp)
            row[base] |= {"extensions": [{k: x[k] for k in ("from", "to", "length_px", "length_mm", "stopped") if k in x} for x in e.bridges],
                          "extension_px": int(e.added.sum()), "extension_px_on_text_rows": int((e.added & text_rows).sum()),
                          "extension_px_within_3px_of_rejected": int((e.added & near_rej).sum())}
            if b.added.any() or e.added.any():
                ov = rgb.copy()
                ov[m] = (0.5 * ov[m] + 0.5 * np.array([255, 0, 0])).astype(np.uint8)
                ov[b.added] = (0, 255, 0)
                ov[e.added] = (255, 255, 0)
                free = text_rows & ~m & ~b.added & ~e.added
                ov[free] = (0.7 * ov[free] + 0.3 * np.array([0, 120, 255])).astype(np.uint8)
                Image.fromarray(ov).save(out_dir / f"ridge_bridge_{tag.replace('/', '_')}_{base}.png")
        rows.append(row)
        print(f"{TOOL}: {tag}: bridges default {len(row['default']['bridges'])}, refined {len(row['refined']['bridges'])}", file=sys.stderr)
    return {"label": "saved real frames", "rows": rows}


def to_md(doc: dict) -> str:
    md = ["# Ridge filter, gap bridging and clDice", "",
          f"`tools/ridge_study.py`; ridge parameters {doc['ridge_params']}; refine scales {doc['scales']}.", ""]
    s = doc.get("synthetic")
    if s:
        md += [f"## Synthetic ({s['frames']} frames of `{s['set']}`)", "",
               "| Accepted mask | main recall | branch recall | clDice | pieces on the crack (mean) | frames with the crack in one piece |",
               "|---|---|---|---|---|---|"]
        for v, r in s["variants"].items():
            md.append(f"| {v} | {r['main_length_recall']} | {r['branch_length_recall']} | {r['cldice_mean']} | "
                      f"{r['pieces_on_crack_mean']} | {r['frames_crack_in_one_piece']} / {r['frames_with_crack']} |")
        md += ["", "| Variant | bridges / extensions | refused, or why extensions stopped | pixels added on the crack | pixels added off the crack (what they show) |", "|---|---|---|---|---|"]
        for v, r in s["bridging"].items():
            off = {k.split(":", 1)[1]: n for k, n in r["added_px"].items() if k.startswith("off_crack")}
            md.append(f"| {v} | {r['bridges']} | {r['refused']} | {r['added_px'].get('on_crack', 0)} | {off or 0} |")
        md += ["", "| Detector (pixels, 1 px tolerance) | precision | recall |", "|---|---|---|"]
        for k, r in s["ridge_alone_as_detector"].items():
            md.append(f"| {k} | {r['precision_1px']} | {r['recall_1px']} |")
        md += ["", "| Gate component shows | components | ridge support median (p10-p90) | accepted by the gate |", "|---|---|---|---|"]
        for k, r in s["second_opinion_by_what_the_component_shows"].items():
            md.append(f"| {k} | {r['components']} | {r['ridge_support_median']} ({r['ridge_support_p10']}-{r['ridge_support_p90']}) | {r['accepted_by_gate']} |")
    r = doc.get("real")
    if r:
        md += ["", "## Saved real frames", "",
               "| Frame | accepted | base | bridges (gap px) | refused | pieces before -> after | bridge px | on text rows | within 3 px of rejected | extensions (px, why stopped) | extension px | on text rows | within 3 px of rejected |",
               "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
        for row in r["rows"]:
            for base in ("default", "refined"):
                b = row[base]
                md.append(f"| {row['frame']} | {row['accepted']} | {base} | {[x['gap_px'] for x in b['bridges']]} | {b['refused']} | "
                          f"{b['pieces_before_after'][0]} -> {b['pieces_before_after'][1]} | {b['added_px']} | "
                          f"{b['added_px_on_text_rows']} | {b['added_px_within_3px_of_rejected']} | "
                          f"{[(x['length_px'], x['stopped']) for x in b['extensions']]} | {b['extension_px']} | "
                          f"{b['extension_px_on_text_rows']} | {b['extension_px_within_3px_of_rejected']} |")
    return "\n".join(md) + "\n"


def main(argv: list[str] | None = None) -> int:
    p = add_common_args(argparse.ArgumentParser(description=__doc__.split("\n")[0]))
    p.add_argument("--specimen", default="crack_01")
    p.add_argument("--scales", type=float, nargs="+", default=[1.0, 2.0])
    p.add_argument("--limit", type=int, default=None, help="synthetic: use about this many frames (evenly spaced)")
    p.add_argument("--skip-synthetic", action="store_true")
    p.add_argument("--skip-real", action="store_true")
    p.add_argument("--tag", default=None)
    p.add_argument("--out", type=Path, default=None)
    args = p.parse_args(argv)
    try:
        cfg = load_config(path=args.config, root=args.root)
    except ConfigError as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_USAGE
    if not args.skip_synthetic and not (cfg.root / "data" / "synthetic_d405" / args.specimen).is_dir():
        print(f"{TOOL}: no synthetic set for {args.specimen} (tools/make_synthetic_set.py)", file=sys.stderr)
        return EXIT_PRECONDITION
    from crackvision.live_predictor import LivePredictor
    predictor = LivePredictor(cfg)
    params = cf.FilterParams.from_config(cfg)
    RP = ridge.RidgeParams.from_config(cfg)
    out = args.out or cfg.root / "evidence" / "perception" / "accuracy-2026-11-10"
    out.mkdir(parents=True, exist_ok=True)
    doc = {"schema": "crackvision.ridge_study/1", "ridge_params": RP.__dict__ | {"sigmas_px": list(RP.sigmas_px)},
           "scales": args.scales}
    if not args.skip_synthetic:
        doc["synthetic"] = run_synthetic(cfg, predictor, params, RP, args.specimen, args.scales, args.limit)
    if not args.skip_real:
        doc["real"] = run_real(cfg, predictor, params, RP, args.scales, out)
    stem = "ridge_study" + (f"_{args.tag}" if args.tag else "")
    (out / f"{stem}.json").write_text(json.dumps(doc, indent=1) + "\n")
    md = to_md(doc)
    (out / f"{stem}.md").write_text(md)
    print(md)
    return EXIT_OK


if __name__ == "__main__":
    raise SystemExit(main())
