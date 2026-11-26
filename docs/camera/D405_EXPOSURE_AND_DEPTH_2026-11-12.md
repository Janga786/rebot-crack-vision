# D405 exposure and depth: what the camera does, what we changed (2026-11-12)

Research (web + librealsense v2.58.4 source) and a code map of how this repo drives the D405, done overnight with
nothing run on the arm. Sources are listed with each claim; "inference" marks our own reasoning.

## What was true of our setup

- **No sensor option is ever written on the main path** (snap, live, crack_trace, smooth_run, depth_session burst):
  auto-exposure (AE), gain, preset, depth unit are whatever the device has. Only `stereo_capture` writes options.
- **The D405 has no separate colour sensor**: colour comes off the stereo imagers, so the depth sensor's AE, exposure
  and gain set the colour image's brightness too (librealsense `d400-factory.cpp` / `d400-color.cpp`; issue
  [#12815](https://github.com/IntelRealSense/librealsense/issues/12815)).
- Our camera runs firmware 5.15.1.55 with SDK 2.58.4; the SDK's validated pairing is 5.17.0.10+
  ([v2.58.4 notes](https://github.com/realsenseai/librealsense/releases/tag/v2.58.4)). What 5.17.0.9 fixed for the
  D405 is "RGB dark if colour-only streaming" and YUYV under ROS 2
  ([v2.56.4 notes](https://github.com/IntelRealSense/librealsense/releases/tag/v2.56.4)); the AE-region fix for the
  D405 is host-side ([PR #13538](https://github.com/IntelRealSense/librealsense/pull/13538), already in 2.58.4).
  Updating the firmware stays the operator's decision.
- On 2026-11-11 the plate's brightness swung 92-233 between stops and one stop had 40 % of the plate saturated, with
  the floor and the operator's legs in view.
- Read off the real camera on 2026-11-12 (`session_info["sensor_options"]`): AE on, gain 16, visual preset 0, depth
  unit 0.1 mm, HDR off, `auto_exposure_limit` 165000 us, `auto_gain_limit` 248, and the **AE region
  [106, 60, 742, 420]**: the default meters on the central 3/4 of the image, not the whole frame. In the dark room the
  depth-frame metadata read exposure 31979 us at gain 246 while the colour metadata read gain 0 (the colour AE
  metadata is unreliable on this firmware; the depth sensor's is the one to read).

## Changed (2026-11-12)

| Change | Why | Default |
|---|---|---|
| The arm-path camera (`crack_trace.open_live_camera`, used by search / scan / smooth / depth) now uses the bounded-wait source (one 2 s frame wait) | it used the plain source, 3 x 5 s per frame: a cable dropout stalled a stop for 15 s+, past the burst deadline | on |
| `stereo_capture` writes `enable_auto_exposure` only when it is off, restores it only if changed, and checks a frame still arrives after the restore (`post_restore_frame_ok`) | #12815: on FW 5.15.1 writing AE = 1 while it was on froze the D405's colour until a power cycle; the fix was not to write it | on |
| Every frame records the depth sensor's own `depth_exposure_us` / `depth_gain`; every camera start records the sensor's options and AE region (`session_info["sensor_options"]`); every smooth-run burst records exposure, gain, median grey, saturation and `ae_settled` | the colour AE metadata is fixed only on FW >= 5.17.3; nothing recorded what AE did | on (record only) |
| `realsense.ae_roi` in `config/project.yaml`: `center` (the middle half each way, vs the default central 3/4) or `[min_x, min_y, max_x, max_y]`, set on the DEPTH sensor, read back into `session_info["ae_roi"]`, never fatal. Tested on the real D405 (FW 5.15.1.55): accepted, read back exactly, frames kept flowing, restored; whether it improves the plate's exposure needs a lit scene | Intel: AE averages inside its region; over-exposure is as bad as under ([tuning guide](https://dev.realsenseai.com/docs/tuning-depth-cameras-for-best-performance)) | **off** (`null`) |

Not changed, on purpose: no manual exposure / exposure lock (the crack model's probabilities were measured on AE
images; it needs an A/B on saved frames first), no visual preset change and no post-processing filters on the
measurement path (Intel: edge-preserving filters round edges, "better to leave a hole than give false values"
([post-processing paper](https://dev.realsenseai.com/docs/depth-post-processing)); every preset keeps the 9x9 census
window, which is what fills a 1-11 px groove).

## Does exposure matter for crack detection? (measured, 2026-11-12)

The 12 real 11-11 frames of the plate, brightness scaled 0.5x to 1.8x (clipped like over-exposure) and run through
the crack model + gate (specimen mode; `evidence/perception/real-plate-2026-11-12/brightness.py`):

| brightness | crack accepted | pixel recall | precision | crack mean p |
|---|---|---|---|---|
| x0.5 | 12/12 | 0.957 | 0.465 | 0.918 |
| x1.0 | 12/12 | 0.957 | 0.464 | 0.918 |
| x1.8 (plate near clipping) | 12/12 | 0.965 | 0.430 | 0.917 |

The network normalises each image, so the 92-233 brightness swings of 11-11 do not change detection; only
saturation costs a little precision. Hence no exposure lock and the AE region stays opt-in; exposure matters for the
DEPTH (stereo matching on a saturated or dark surface), which the depth session measures with its bracket.

## Depth facts that matter for the groove

- Error grows with z²: eps_z = z²/(f·B)·eps_d, eps_d ≈ 0.05-0.1 px on texture ([Keselman et al.](https://ar5iv.arxiv.org/html/1705.05548)).
  Our measured plate noise, 8 mm/m²·z² (0.32 mm at 20 cm), is eps_d ≈ 0.06 px.
- At 20 cm a pixel is 0.46 mm and the 9-pixel matching window 4.1 mm: the whole groove (0.6-4.9 mm) fits inside one
  window, so the matched disparity follows the rims (inference; consistent with the 20-40 % groove depth read on
  11-11).
- **Edges parallel to the stereo baseline**: 3x worse depth RMSE and half the density in a D415 study of printed
  fixtures ([arXiv 1903.09169](https://arxiv.org/pdf/1903.09169)). Our default placement (crack left-right) puts the
  crack ALONG the D405's baseline (image x = base -y). The depth session's second run (plate turned 90°) measures
  exactly this; if the turned plate reads the groove much better, the pipeline can use that orientation closer to
  the arm (the J2 reach rule still applies: every crack point within ~0.29 m of the J1 axis).
- Moving the camera between frames beats averaging a still burst (fixed-pattern sub-pixel noise does not average
  out; Keselman et al.): the depth session's side views h20_a / h20_b exist for that.
- Independent D405 tests: sub-mm on planes at 12-20 cm, poor on thin structures and depth edges
  ([PMC10284995](https://pmc.ncbi.nlm.nih.gov/articles/PMC10284995/)).

## Options found but not used

- `auto_exposure_limit` / `auto_gain_limit`: exist on global-shutter D400s (FW >= 5.12.10.11) but are read-only while
  streaming and reported to throw "HW not ready" on 5.15.1.
- `depth_auto_exposure_mode`: needs FW >= 5.17.3.20, not available here.
- AE setpoint via advanced mode (`STAEControl.meanIntensitySetPoint`, D405 default 1000): a candidate for a later,
  evidence-driven change.
