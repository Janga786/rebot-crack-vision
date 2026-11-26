# 3D-printed crack specimens

Plates with a known crack, so the RGB mask and D405 depth can be scored against exact truth. Full details:
docstrings in `generate.py` and `eval_specimen.py`; output schema: `crack.json`. New dependency: `trimesh`
(`./env.sh pip install -r requirements/requirements-core.txt`).

```bash
./env.sh python specimens/generate.py     # crack_01..03, control, calibration -> specimens/out/ (not in git)
```

Options: `--seed`, `--name`, `--batch N`, `--control`, `--calibration`, `--single-color`, `--plate L W T`. Seed N's
control has exactly the same texture as the crack from seed N, and `--single-color` is the same part under a `_single`
name.

## Printing

**The print is built bottom-up, so load the DARK filament first and change to LIGHT.** The dark body shows in the crack
and the top 1.0 mm prints light. The generator prints the layer for each height, and `crack.json` holds the same plan.
For the default 15 mm plate:

| Layer height (first layer 0.20) | Change at Z | Pause before layer | Light cap |
|---|---|---|---|
| 0.12 mm | 14.00 mm | 117 | 1.00 mm |
| 0.14 mm | 13.92 mm | 100 | 1.08 mm |
| 0.16 mm | 13.96 mm | 88 | 1.04 mm |

Set it in the slicer's layer preview (Bambu / Prusa: filament change on the layer slider; Cura: "Pause at height"
script) and confirm the preview shows the colour starting at that Z; slicers number layers differently.

Matte PLA only, no silk or glossy. 0.12–0.16 mm layers, 4 walls, face up, no supports. The STL is in the plate frame
(z from -15 to 0); slicers put it on the bed by themselves. A 0.6 mm gap may close up with a 0.4 mm nozzle: the
calibration plate shows what your printer really produced.

## Evaluating

```bash
./env.sh python scripts/camera.py snap --name crack_01_20cm
./env.sh python specimens/eval_specimen.py --case crack_01_20cm --specimen crack_01
./env.sh python specimens/eval_specimen.py --case calib_20cm --specimen calibration --no-pred
```

Writes `data/specimen_eval/<case>__<specimen>.json` and `_overlay.png` (truth red, prediction green). Check the overlay
first. Score `control` too: its `false_positive_fraction` is the false-positive check.

Reading the numbers:

- **All four fiducials must be in view.** They are the only registration that resolves the plate's in-plane position
  well. One corner is inset 8 mm further, because a symmetric rectangle would be ambiguous by 180°.
- **The ICP fallback** is much weaker: a flat plate barely constrains it in-plane, it warns, and it refuses when it
  cannot tell the orientation. Single-colour plates reach it more often, because they have no dark dot in the dimples.
- **Keep the crack near the image centre, viewed square-on.** Off-axis, the ray through the mouth hits a wall, so
  measured cavity depth is the deepest *visible* point, a lower bound.
- **Cavity depth reads high by about 1.6 × noise σ** on a flat floor (it is a 95th percentile).
- **Calibration plate:** capture it twice, rotated 90°. Slots parallel to the stereo baseline and across it fail
  differently. `mask.png` is the crack mouth; `spalls` and `pits` are in `crack.json` and are not in the mask.
