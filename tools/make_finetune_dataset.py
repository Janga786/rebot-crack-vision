"""tools/make_finetune_dataset.py — a labelled synthetic dataset in the crack model's training format (nnU-Net v2 raw).

    ./env.sh python specimens/generate.py --batch 4 --seed 2 --out specimens/out     # four other crack shapes (seeds 2-5)
    ./env.sh python specimens/generate.py --control --seed 2 --out specimens/out     # a plate without a crack
    ./env.sh python tools/make_finetune_dataset.py                                    # -> nnunet/raw/Dataset601_SpecimenSynth/

Writes `imagesTr/<case>_0000.png` (RGB, 848x480, what `NaturalImage2DIO` reads), `labelsTr/<case>.png` (uint8
{0, 1}: the crack mouth; they look black, as every nnU-Net label file does), `dataset.json` with the same keys as the
OpenCrack model's own, and `manifest.json` (every frame's specimen, pose, light and negatives).

Frames are random views of the generated specimens through crackvision.synth_d405: distance 10-32 cm, tilt up to
32 deg, any rotation, a random light, a random table colour, and in half of them one to three hard negatives (caption
text on a sheet, a bright line, a tape seam, a cable, a shadow edge) whose pixels are background in the label.

**The tracked specimen crack_01 (seed 1) is not in this set**: it is the held-out benchmark
(`bash scripts/synthetic_benchmark.sh`). New weights are to be adopted only if they beat the released ones on that
benchmark AND on the saved real frames (`tools/validate_saved_frames.py`). Nothing here trains anything (adr/010);
the folder is git-ignored. Label: synthetic.
"""

from __future__ import annotations

import argparse
import copy
import json
import sys
import time
import zlib
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

from crackvision.config import ConfigError, add_common_args, load_config
from crackvision.logging_setup import EXIT_OK, EXIT_PRECONDITION, EXIT_USAGE

TOOL = "make_finetune_dataset"
DATASET = "Dataset601_SpecimenSynth"


def frame_params(rng: np.random.Generator, negatives: dict) -> dict:
    el = np.radians(rng.uniform(25, 80))
    az = rng.uniform(0, 2 * np.pi)
    fr = {"distance_m": float(rng.uniform(0.10, 0.32)), "tilt_deg": float(rng.uniform(0, 32)),
          "tilt_azimuth_deg": float(rng.uniform(0, 360)), "roll_deg": float(rng.uniform(0, 360)),
          "offset_mm": [float(rng.uniform(-20, 20)), float(rng.uniform(-20, 20))],
          "light_dir": [float(np.cos(el) * np.cos(az)), float(np.cos(el) * np.sin(az)), float(np.sin(el))],
          "direct": float(rng.uniform(0.55, 1.0)), "ambient": float(rng.uniform(0.25, 0.5)),
          "exposure": float(rng.uniform(0.85, 1.1)), "blur_sigma_px": float(rng.uniform(0.5, 1.0)),
          "noise_gray": float(rng.uniform(1.5, 3.0)),
          "table_gray": float(rng.choice([rng.uniform(40, 110), rng.uniform(170, 225)])), "negatives": []}
    if rng.random() < 0.5:
        kinds = rng.choice(["text", "bright_line", "tape", "cable", "shadow"], size=int(rng.integers(1, 4)), replace=False)
        for k in kinds:
            for neg in copy.deepcopy(negatives[str(k)]):
                dx, dy = rng.uniform(-8, 8, 2)                      # move it a little, so it is not always in one place
                for key in ("p0", "p1", "point"):
                    if key in neg:
                        neg[key] = [neg[key][0] + float(dx), neg[key][1] + float(dy)]
                if "points" in neg:
                    neg["points"] = [[x + float(dx), y + float(dy)] for x, y in neg["points"]]
                fr["negatives"].append(neg)
    return fr


def render_one(job: tuple[str, str, str, dict, dict]) -> dict:
    spec_dir, out_dir, case, intr, fr = job
    from PIL import Image
    from crackvision import specimen as sp
    from crackvision import synth_d405 as sd
    spec = sp.load_specimen(Path(spec_dir))
    g = fr["table_gray"]
    scene = sd.SceneConfig(light_dir=tuple(fr["light_dir"]), direct=fr["direct"], ambient=fr["ambient"],
                           exposure=fr["exposure"], blur_sigma_px=fr["blur_sigma_px"], noise_gray=fr["noise_gray"],
                           table_rgb=(g, g, g * 1.03), negatives=fr["negatives"])
    R, t = sd.look_at(spec, fr["distance_m"], fr["tilt_deg"], fr["tilt_azimuth_deg"], fr["roll_deg"],
                      offset_mm=tuple(fr["offset_mm"]))
    try:
        r = sd.render(spec, R, t, intrinsics=intr, scene=scene, seed=zlib.crc32(case.encode()) & 0x7FFFFFFF)
    except ValueError as exc:                                       # a view that does not look down at every pixel
        return {"case": case, "skipped": str(exc)}
    out = Path(out_dir)
    Image.fromarray(r.rgb).save(out / "imagesTr" / f"{case}_0000.png")
    # the crack mouth, minus where something lying on the plate hides it (a cable crossing the crack is background)
    label = r.gt_mask & (r.labels != sd.LABEL_CABLE)
    Image.fromarray(label.astype(np.uint8)).save(out / "labelsTr" / f"{case}.png")           # {0, 1}
    return {"case": case, "specimen": spec.name, "specimen_dir": Path(spec_dir).name, "kind": spec.kind,
            "crack_px": int(label.sum()), "hidden_by_cable_px": int((r.gt_mask & ~label).sum()), "frame": fr}


def main(argv: list[str] | None = None) -> int:
    p = add_common_args(argparse.ArgumentParser(description=__doc__.split("\n")[0]))
    p.add_argument("--specimens", type=Path, default=None, help="folder of generated specimens (default specimens/out)")
    p.add_argument("--per-specimen", type=int, default=80)
    p.add_argument("--seed", type=int, default=20261105)
    p.add_argument("--workers", type=int, default=10)
    p.add_argument("--out", type=Path, default=None, help=f"default nnunet/raw/{DATASET}")
    args = p.parse_args(argv)
    try:
        cfg = load_config(path=args.config, root=args.root)
    except ConfigError as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_USAGE
    root = cfg.root
    src = args.specimens or root / "specimens" / "out"
    dirs = sorted(d for d in src.glob("*/") if (d / "crack.json").is_file())
    held_out = json.loads((root / "specimens" / "crack_01" / "crack.json").read_text())["seed"] \
        if (root / "specimens" / "crack_01" / "crack.json").is_file() else 1
    dirs = [d for d in dirs if not (json.loads((d / "crack.json").read_text())["kind"] == "crack"
                                    and json.loads((d / "crack.json").read_text())["seed"] == held_out)]
    if not dirs:
        print(f"{TOOL}: no specimens under {src} (see this file's header for the two generate.py commands)", file=sys.stderr)
        return EXIT_PRECONDITION
    import importlib.util
    spec_ = importlib.util.spec_from_file_location("make_synthetic_set", Path(__file__).with_name("make_synthetic_set.py"))
    ms = importlib.util.module_from_spec(spec_)
    spec_.loader.exec_module(ms)
    from crackvision import synth_d405 as sd
    out = args.out or root / "nnunet" / "raw" / DATASET
    if args.dry_run:
        print(f"dry-run: would render {args.per_specimen} frames of each of {len(dirs)} specimens into {out}")
        return EXIT_OK
    (out / "imagesTr").mkdir(parents=True, exist_ok=True)
    (out / "labelsTr").mkdir(parents=True, exist_ok=True)
    rng = np.random.default_rng(args.seed)
    intr = sd.load_intrinsics(root)
    jobs = []
    for d in dirs:
        doc = json.loads((d / "crack.json").read_text())
        n = args.per_specimen if doc["kind"] == "crack" else args.per_specimen // 2
        for k in range(n):
            jobs.append((str(d), str(out), f"synth_{doc['kind']}_s{doc['seed']:02d}_{k:03d}", intr, frame_params(rng, ms.NEGATIVES)))
    t0 = time.monotonic()
    with ProcessPoolExecutor(max_workers=max(1, args.workers)) as ex:
        done = list(ex.map(render_one, jobs))
    ok = [d for d in done if "skipped" not in d]
    (out / "dataset.json").write_text(json.dumps({
        "channel_names": {"0": "R", "1": "G", "2": "B"}, "labels": {"background": 0, "crack": 1},
        "numTraining": len(ok), "file_ending": ".png", "name": "SpecimenSynth",
        "description": "Synthetic D405 views of generated crack specimens with exact masks and hard negatives "
                       "(tools/make_finetune_dataset.py). Synthetic; crack_01 (seed 1) is held out.",
        "overwrite_image_reader_writer": "NaturalImage2DIO"}, indent=2) + "\n")
    (out / "manifest.json").write_text(json.dumps({"schema": "crackvision.finetune_dataset/1", "synthetic": True,
                                                   "held_out_seed": held_out, "intrinsics": intr, "frames": ok,
                                                   "skipped": [d for d in done if "skipped" in d]}, indent=1) + "\n")
    pos = sum(1 for d in ok if d["crack_px"] > 0)
    print(f"{len(ok)} frames ({pos} with a crack in view, {len(ok) - pos} without; {len(done) - len(ok)} skipped) from "
          f"{len(dirs)} specimens into {out} in {time.monotonic() - t0:.0f} s; held out: crack seed {held_out}")
    return EXIT_OK


if __name__ == "__main__":
    raise SystemExit(main())
