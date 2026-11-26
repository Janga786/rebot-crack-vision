"""tools/make_synthetic_set.py — render the synthetic D405 benchmark set of a specimen (crackvision.synth_d405).

    ./env.sh python tools/make_synthetic_set.py                    # crack_01 -> data/synthetic_d405/crack_01/
    ./env.sh python tools/make_synthetic_set.py --quick            # 8 frames (the unit-test subset)

The set (manifest.json lists every frame with its pose, lighting and negatives):

  sweep      distance 10 / 15 / 20 / 30 cm x tilt 0 / 15 / 30 deg x in-plane rotation 0 / 90 / 180 deg, each under
             two lights (A: high and soft, B: low and raking): 72 frames of the plate on a plain table
  negatives  at 15 / 20 / 30 cm, tilt 0 and 15 deg: one frame per hard negative (printed caption text on a sheet
             next to the plate, a bright thin line, a tape seam, a cable lying on the plate, a hard shadow edge)
             and one with all of them: 36 frames
  burst      five frames each at three poses (and one pose with every negative), differing only in sensor noise:
             20 frames, for the multi-frame consistency test (tools/multiframe_benchmark.py)
  textview   the camera centred on the caption line at 20 / 25 / 30 cm (the plate partly in view, so the fiducials
             are not all visible and these frames are scored through the true pose): 12 frames. This is the
             2026-10-30 situation: the crack model fires on a line of small print when it is in the middle of the
             view.

Every frame is seeded from its name, so the set is reproducible. Label: **synthetic**.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
import zlib
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

from crackvision.config import ConfigError, add_common_args, load_config
from crackvision.logging_setup import EXIT_OK, EXIT_PRECONDITION, EXIT_USAGE

TOOL = "make_synthetic_set"
DISTANCES_M = (0.10, 0.15, 0.20, 0.30)
TILTS_DEG = (0, 15, 30)
ROLLS_DEG = (0, 90, 180)
LIGHTS = {"A": {"light_dir": (-0.45, 0.45, 0.77), "direct": 0.74, "ambient": 0.40},
          "B": {"light_dir": (0.80, 0.25, 0.42), "direct": 0.95, "ambient": 0.30}}
CAPTION = "Longitudinal crack in rough concrete render. Photo: A. Example, CC BY-SA 4.0, via Wikimedia Commons (resized)"
NEGATIVES = {
    "text": [{"kind": "paper_text", "rect": [-25.0, -85.0, 175.0, -6.0], "paper_gray": 238,
              "lines": [{"text": CAPTION, "x_mm": 12.0, "y_mm": 66.0, "cap_height_mm": 2.2, "ink_gray": 15},
                        {"text": "Figure 3. Specimen crack_01, two-colour print, 150 x 100 x 15 mm", "x_mm": 12.0,
                         "y_mm": 58.0, "cap_height_mm": 2.4, "ink_gray": 30}],
              "photos": [{"rect": [12.0, 4.0, 150.0, 52.0], "gray": 105, "seed": 3}]}],
    "bright_line": [{"kind": "bright_line", "p0": [-30.0, 86.0], "p1": [185.0, 72.0], "width_mm": 1.2, "gain": 150.0}],
    "tape": [{"kind": "tape", "p0": [166.0, -60.0], "p1": [176.0, 160.0], "width_mm": 20.0, "seam_mm": 0.7},
             {"kind": "tape", "p0": [28.0, 86.0], "p1": [112.0, 80.0], "width_mm": 12.0, "seam_mm": 0.6}],
    "cable": [{"kind": "cable", "points": [[-40.0, 60.0], [38.0, 72.0], [112.0, 76.0], [195.0, 84.0]], "radius_mm": 2.2}],
    "shadow": [{"kind": "shadow_edge", "point": [60.0, 74.0], "normal": [0.2, 1.0], "strength": 0.28, "soft_mm": 0.6}],
}
NEGATIVES["all"] = [n for k in ("text", "bright_line", "tape", "cable", "shadow") for n in NEGATIVES[k]]


def frame_list(quick: bool) -> list[dict]:
    frames = []
    for d in DISTANCES_M:
        for tilt in TILTS_DEG:
            for roll in ROLLS_DEG:
                for light in LIGHTS:
                    frames.append({"name": f"sweep_d{int(d * 100):02d}_t{tilt:02d}_r{roll:03d}_L{light}", "group": "sweep",
                                   "distance_m": d, "tilt_deg": tilt, "roll_deg": roll, "light": light, "negatives": None})
    for d in (0.15, 0.20, 0.30):
        for tilt in (0, 15):
            for neg in NEGATIVES:
                frames.append({"name": f"neg_{neg}_d{int(d * 100):02d}_t{tilt:02d}", "group": "negatives",
                               "distance_m": d, "tilt_deg": tilt, "roll_deg": 0, "light": "A", "negatives": neg})
    # the camera centred on the caption, as at the 2026-10-30 search stops: the model fires on the text there
    for d in (0.20, 0.25, 0.30):
        for off in ((0.0, -70.0), (0.0, -45.0)):
            for tilt in (0, 15):
                frames.append({"name": f"textview_d{int(d * 100):02d}_o{int(-off[1]):02d}_t{tilt:02d}", "group": "textview",
                               "distance_m": d, "tilt_deg": tilt, "roll_deg": 0, "light": "A", "negatives": "text",
                               "offset_mm": list(off)})
    # bursts: the same pose five times with different sensor noise (multi-frame consistency at one pose)
    for d, tilt, neg in ((0.15, 0, None), (0.20, 15, None), (0.30, 0, None), (0.20, 15, "all")):
        for k in range(5):
            frames.append({"name": f"burst{'neg' if neg else ''}_d{int(d * 100):02d}_t{tilt:02d}_k{k}", "group": "burst",
                           "distance_m": d, "tilt_deg": tilt, "roll_deg": 0, "light": "A", "negatives": neg,
                           "burst": f"burst{'neg' if neg else ''}_d{int(d * 100):02d}_t{tilt:02d}"})
    if quick:
        keep = {"sweep_d15_t00_r000_LA", "sweep_d20_t15_r090_LA", "sweep_d30_t00_r000_LB", "sweep_d10_t00_r000_LA",
                "textview_d25_o70_t00", "neg_cable_d20_t00", "neg_all_d15_t00", "sweep_d20_t30_r180_LB"}
        frames = [f for f in frames if f["name"] in keep]
    return frames


def render_one(job: tuple[str, str, dict, dict]) -> dict:
    spec_dir, out_dir, intr, fr = job
    from crackvision import specimen as sp
    from crackvision import synth_d405 as sd
    spec = sp.load_specimen(Path(spec_dir))
    scene = sd.SceneConfig(**LIGHTS[fr["light"]], negatives=NEGATIVES[fr["negatives"]] if fr["negatives"] else [])
    R, t = sd.look_at(spec, fr["distance_m"], fr["tilt_deg"], 270.0, fr["roll_deg"],
                      offset_mm=tuple(fr.get("offset_mm", (0.0, 0.0))))
    seed = zlib.crc32(fr["name"].encode()) & 0x7FFFFFFF
    t0 = time.monotonic()
    r = sd.render(spec, R, t, intrinsics=intr, scene=scene, seed=seed)
    sd.save_frame(out_dir, fr["name"], r, extra={"specimen": spec.name, "frame": fr,
                                                 "scene": {"light": LIGHTS[fr["light"]],
                                                           "negatives": NEGATIVES[fr["negatives"]] if fr["negatives"] else []}})
    return {**fr, "seed": seed, "render_s": round(time.monotonic() - t0, 2),
            "depth_valid_fraction": r.info["depth_valid_fraction"]}


def main(argv: list[str] | None = None) -> int:
    p = add_common_args(argparse.ArgumentParser(description=__doc__.split("\n")[0]))
    p.add_argument("--specimen", default="crack_01")
    p.add_argument("--out", type=Path, default=None, help="default data/synthetic_d405/<specimen>[_quick]")
    p.add_argument("--quick", action="store_true", help="the 8-frame subset")
    p.add_argument("--group", default=None, help="render only this group (sweep / negatives / textview / burst) and "
                                                 "merge it into the folder's manifest")
    p.add_argument("--workers", type=int, default=10)
    args = p.parse_args(argv)
    try:
        cfg = load_config(path=args.config, root=args.root)
    except ConfigError as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_USAGE
    from crackvision import specimen as sp
    from crackvision import synth_d405 as sd
    try:
        spec_dir = sp.ensure_extracted(cfg.root / "specimens", args.specimen)
    except sp.SpecimenError as exc:
        print(f"{TOOL}: {exc}", file=sys.stderr)
        return EXIT_PRECONDITION
    out = args.out or cfg.root / "data" / "synthetic_d405" / (args.specimen + ("_quick" if args.quick else ""))
    intr = sd.load_intrinsics(cfg.root)
    frames = frame_list(args.quick)
    if args.group:
        frames = [f for f in frames if f["group"] == args.group]
    if args.dry_run:
        print(f"dry-run: would render {len(frames)} frames into {out}")
        return EXIT_OK
    out.mkdir(parents=True, exist_ok=True)
    t0 = time.monotonic()
    jobs = [(str(spec_dir), str(out), intr, fr) for fr in frames]
    with ProcessPoolExecutor(max_workers=max(1, args.workers)) as ex:
        done = list(ex.map(render_one, jobs))
    if args.group and (out / "manifest.json").is_file():       # keep the other groups' entries
        old = json.loads((out / "manifest.json").read_text())["frames"]
        done = [f for f in old if f["group"] != args.group] + done
    manifest = {"schema": "crackvision.synthetic_set/1", "specimen": args.specimen, "synthetic": True,
                "intrinsics": intr, "frames": done, "negatives": NEGATIVES, "lights": LIGHTS}
    (out / "manifest.json").write_text(json.dumps(manifest, indent=1) + "\n")
    print(f"rendered {len(done)} frames into {out} in {time.monotonic() - t0:.0f} s "
          f"(mean {sum(d['render_s'] for d in done) / len(done):.1f} s a frame per worker)")
    return EXIT_OK


if __name__ == "__main__":
    raise SystemExit(main())
