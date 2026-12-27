# Documentation index and command reference

The [top-level README](../README.md) is the short version. This page is the map of everything else.

## Start here

| If you want | Read |
|---|---|
| Every result with its conditions, what each problem turned out to be, and the timeline | [`RESULTS.md`](RESULTS.md) |
| What is in `evidence/`, and which version of the 200 Hz program ran when | [`EVIDENCE.md`](EVIDENCE.md) |
| How a camera frame becomes a trace | [`motion/CRACK_TRACE_PIPELINE.md`](motion/CRACK_TRACE_PIPELINE.md), [`motion/SMOOTH_RUN.md`](motion/SMOOTH_RUN.md) |
| How crack detection was scored on real frames | [`crack_detection_real.md`](../evidence/perception/real-plate-2026-11-12/crack_detection_real.md) |
| Why a printed caption passed as a crack, and what rejects it now | [`OVERNIGHT_2026-11-05.md`](OVERNIGHT_2026-11-05.md) |
| How the arm is controlled and what was measured | [`motion/CONTROLLER_TUNING.md`](motion/CONTROLLER_TUNING.md) |
| Why the tracking error is what it is, and what was predicted before the arm test | [`motion/CONTROL_RESEARCH_2026-11-17.md`](motion/CONTROL_RESEARCH_2026-11-17.md) |
| What keeps a bad command off the motors | [`motion/ARM_GUARD.md`](motion/ARM_GUARD.md), [`integration/SAFETY_CASE.md`](integration/SAFETY_CASE.md) |
| The design as a whole | [`ARCHITECTURE.md`](ARCHITECTURE.md), [`TECHNICAL_APPROACH.md`](TECHNICAL_APPROACH.md), [`adr/`](adr) |
| Setup from a clean clone | [`RUNBOOK.md`](RUNBOOK.md) |

## Sessions on the arm

Each has a plan written before the session and a record written after it.

| Date | Plan | Record |
|---|---|---|
| 2026-10-14 to 10-17 | | [`motion/CONTROLLER_TUNING.md`](motion/CONTROLLER_TUNING.md), [`evidence/operator/controller-tuning-2026-10/`](../evidence/operator/controller-tuning-2026-10) |
| 2026-10-22 | [`motion/FIRST_GUARDED_RUN.md`](motion/FIRST_GUARDED_RUN.md) | [`evidence/operator/first-guarded-run-2026-10-22/`](../evidence/operator/first-guarded-run-2026-10-22/README.md), [`SESSION_2026-10-21_22.md`](SESSION_2026-10-21_22.md) |
| 2026-10-23, 10-25 | | [`evidence/operator/powered-show-runs-2026-10-23_25/`](../evidence/operator/powered-show-runs-2026-10-23_25) |
| 2026-10-30 | [`motion/FIRST_CRACK_RUN_PLAN.md`](motion/FIRST_CRACK_RUN_PLAN.md) | [`evidence/operator/first-crack-run-2026-10-30/`](../evidence/operator/first-crack-run-2026-10-30/README.md) |
| 2026-11-11 | [`LAB_RUNBOOK_2026-11-05.md`](LAB_RUNBOOK_2026-11-05.md) | [`first-crack-run-2026-11-11/`](../evidence/operator/first-crack-run-2026-11-11/README.md), [`smooth-run-2026-11-11/`](../evidence/operator/smooth-run-2026-11-11/README.md), its [log analysis](../evidence/operator/smooth-run-2026-11-11/log_analysis_2026-11-12/README.md) and [accuracy audit](../evidence/operator/smooth-run-2026-11-11/trace_accuracy_audit_2026-11-12/README.md) |
| 2026-11-15 | [`LAB_SESSION_2026-11-12.md`](LAB_SESSION_2026-11-12.md) | [`evidence/operator/lab-session-2026-11-15/`](../evidence/operator/lab-session-2026-11-15/README.md) |
| 2026-11-18 | [`LAB_SESSION_2026-11-18.md`](LAB_SESSION_2026-11-18.md) | [`evidence/operator/lab-session-2026-11-18/`](../evidence/operator/lab-session-2026-11-18/README.md) |
| 2026-11-21 | [`LAB_SESSION_2026-11-20.md`](LAB_SESSION_2026-11-20.md) | [`evidence/operator/lab-session-2026-11-20/`](../evidence/operator/lab-session-2026-11-20/README.md) |

## Workstation studies (nothing run on the arm)

| Date | Report |
|---|---|
| 2026-11-05 | [`OVERNIGHT_2026-11-05.md`](OVERNIGHT_2026-11-05.md): the caption failure reproduced and fixed, the printable specimen, the synthetic benchmark, the hand-eye kit |
| 2026-11-09 | [`DEPTH_ACCURACY_2026-11-09.md`](DEPTH_ACCURACY_2026-11-09.md): depth fusion, groove visibility, outline refinement |
| 2026-11-10 | [`ACCURACY_2026-11-10.md`](ACCURACY_2026-11-10.md): what stereo can and cannot see of a groove; methods measured and rejected |
| 2026-11-12 | [`OVERNIGHT_2026-11-12.md`](OVERNIGHT_2026-11-12.md): audit of the first traces, plate registration on real frames |
| 2026-11-17 | [`motion/CONTROL_RESEARCH_2026-11-17.md`](motion/CONTROL_RESEARCH_2026-11-17.md), [`perception/TRACE_TRACKER.md`](perception/TRACE_TRACKER.md) |

## By topic

**Motion and control.** [`motion/`](motion): controller tuning, gravity model, J4 tuning, arm_guard, Cartesian
planning, time parameterization, reachability, robot model, ROS 2 workspace, vendor driver notes.

**Perception.** [`perception/CRACK_SELECTION_RESEARCH.md`](perception/CRACK_SELECTION_RESEARCH.md),
[`perception/PATH_ACCURACY.md`](perception/PATH_ACCURACY.md), [`perception/TRACE_TRACKER.md`](perception/TRACE_TRACKER.md),
[`D405_TEST_PLAN.md`](D405_TEST_PLAN.md).

**Camera.** [`camera/D405_SETUP.md`](camera/D405_SETUP.md), [`camera/D405_FIRST_CONNECTION.md`](camera/D405_FIRST_CONNECTION.md),
[`camera/CAPTURE_LIVE.md`](camera/CAPTURE_LIVE.md), [`camera/D405_EXPOSURE_AND_DEPTH_2026-11-12.md`](camera/D405_EXPOSURE_AND_DEPTH_2026-11-12.md).

**Calibration and geometry.** [`calibration/PLAN.md`](calibration/PLAN.md), [`calibration/HANDEYE_KIT.md`](calibration/HANDEYE_KIT.md),
[`calibration/JOINT_OFFSETS_RESEARCH_2026-11-12.md`](calibration/JOINT_OFFSETS_RESEARCH_2026-11-12.md),
[`calibration/TCP_BORESIGHT_PROCEDURE.md`](calibration/TCP_BORESIGHT_PROCEDURE.md),
[`geometry/PATH3D_VERIFICATION.md`](geometry/PATH3D_VERIFICATION.md), [`geometry/UNCERTAINTY_BUDGET.md`](geometry/UNCERTAINTY_BUDGET.md).

**Safety.** [`integration/SAFETY_CASE.md`](integration/SAFETY_CASE.md) and the failure cases under
[`integration/safety/`](integration/safety); open items in [`../TODO.md`](../TODO.md).

**Planning and contracts.** [`ARCHITECTURE.md`](ARCHITECTURE.md), [`INTERFACES.md`](INTERFACES.md) (I/O contracts every
command satisfies), [`RISKS.md`](RISKS.md), [`VALIDATION_PLAN.md`](VALIDATION_PLAN.md), [`adr/`](adr) (decision
records 001 to 021).

**Reproducibility.** [`RUNBOOK.md`](RUNBOOK.md), [`ENVIRONMENT_SNAPSHOT.md`](ENVIRONMENT_SNAPSHOT.md),
[`host/REPRO_AUDIT.md`](host/REPRO_AUDIT.md), [`host/HOST_MANIFEST.md`](host/HOST_MANIFEST.md),
[`LICENSE-NOTICES.md`](LICENSE-NOTICES.md).

**History.** [`progress/`](progress) (weekly write-ups from the first phase).

## Command reference

Run everything through `./env.sh`, which isolates the project's Python environment from ROS. Every command accepts
the common flags in [`INTERFACES.md`](INTERFACES.md) §0.3 and uses its exit codes (§0.2).

### Segmentation on files (no hardware)

```
   RGB image                binary mask              1-pixel skeleton
data/input_originals/  ->  OpenCrack nnU-Net v2  ->  {0,1} mask  ->  overlay / comparison
                              (2D, fold 0)          data/predictions/    data/overlays/
                                                                          data/comparisons/
                                                            |
                                                            v
                                              remove_small_objects + skeletonize
                                                            |
                                                            v
                                                data/skeletons/ (1-px {0,255} raster)
```

Every stage keeps the frame invariant: a `(row, col)` in the mask is the same `(row, col)` in the original image.
Nothing resizes, crops or pads ([`INTERFACES.md`](INTERFACES.md) §0.5). That is what lets a mask pixel be looked up
in the aligned depth frame later.

| Command | Purpose |
|---|---|
| `./run_test.sh` | One command: `check_env` → `prepare_inputs` → `inference` → `visualize` → `skeleton` → `summarize_run`. |
| `./env.sh python scripts/check_env.py` | Environment check (Python, CUDA, nnU-Net, model files). |
| `./env.sh python scripts/fetch_model.py` | Downloads the OpenCrack weights and writes `config/model_manifest.json`. |
| `./env.sh python scripts/verify_model.py` | Verifies the model tree against the manifest (`--check-hashes` for sha256). |
| `./env.sh python scripts/smoke_test.py` | Synthetic end-to-end smoke test with the real checkpoint. |
| `./env.sh python -m crackvision.prepare_inputs` | Converts images in `data/input_originals/` to 3-channel PNGs. |
| `./env.sh python -m crackvision.inference` | Runs the model over `data/nnunet_input/`. |
| `./env.sh python -m crackvision.visualize` | Renders masks, overlays and comparisons. |
| `./env.sh python -m crackvision.skeleton` | Cleans and skeletonizes a mask to a 1-pixel centreline. |
| `./env.sh pytest tests/ -v` | The test suite. Without the full environment, see [Tests without the lab machine](#tests-without-the-lab-machine). |
| `bash scripts/synthetic_benchmark.sh [--quick]` | Scores detection and the 3D path stage on rendered views of the specimen (GPU). |

Predictions in `data/predictions/` are `{0,1}`-valued PNGs and look solid black. That is correct; look at
`data/overlays/` and `data/comparisons/` instead.

### Tests without the lab machine

They need Python 3.11 and no GPU, camera or arm. From the top of the repo:

```bash
python3.11 -m venv .venv && . .venv/bin/activate
pip install -r requirements/requirements-test.txt && pip install -e .
python -m pytest -q packages/arm_guard/tests    # the guard: 16 s
python -m pytest -q tests                       # perception, geometry, planning: 4 min
bash tools/run_runner_tests.sh                  # the 200 Hz program on a simulated bus: 10 min
cd ros2_ws/src/crackvision_motion && python -m pytest -q test \
  --ignore=test/test_cartesian_moveit.py --ignore=test/test_execute_trajectory.py \
  --ignore=test/test_plan_crack_path.py --ignore=test/test_plan_view.py \
  --ignore=test/test_preview_trajectory.py      # motion planning without ROS: 75 s
```

| Tests | Passed | Skipped |
|---|---|---|
| Guard | 201 | 1 |
| Perception and planning | 1,157 | 45 |
| 200 Hz program | 213 | 17 |
| Motion, no ROS | 563 | 0 |

- Nearly all skipped tests need a GPU, the camera's software, the motor library, the model's weights or files from the
  lab machine. The counts are with `poppler-utils` installed. Without it one more is skipped.
- Seven test files need ROS 2 and are left out.
- Times are from a container limited to 2 CPUs of a Ryzen 9 9950X3D.
- What the guard's tests cover, and what they miss, is in [its README](../packages/arm_guard/README.md#tests).

### Camera

| Command | Purpose |
|---|---|
| `./env.sh python scripts/check_realsense.py` | Verifies the RealSense software stack; works with no camera attached. |
| `./env.sh python scripts/camera.py check\|snap\|live\|record` | The physical D405: first-connection evidence, capture and full pipeline, live model view in a browser, lossless recording ([`camera/D405_SETUP.md`](camera/D405_SETUP.md)). |
| `./env.sh python scripts/capture_d405.py` | Depth-aligned colour and raw depth from a D405 (or `--synthetic`). |

### Arm

The motion commands need the arm, its vendor runner and an operator at the power switch. They are documented where
they are used: [`motion/SMOOTH_RUN.md`](motion/SMOOTH_RUN.md) (`scripts/crack_pipeline.sh`),
[`calibration/HANDEYE_KIT.md`](calibration/HANDEYE_KIT.md) (`scripts/handeye.sh`) and the session plans above.

## Layout

```
src/crackvision/     the pipeline (segmentation, gate, paths, 3D lift, calibration, IK, checks, tracker)
packages/arm_guard/  last-line motor-command safety filter
scripts/             entry points and one-command pipelines
tools/               benchmarks, studies, generators, log analysis
tests/               unit, integration and contract tests
config/              every tunable; no magic numbers in source
evidence/            session records, analysis and figures
specimens/           the printable crack plate and its ground truth
ros2_ws/             ROS 2 packages (description, MoveIt planning, camera)
presentation/        slide deck, figures and the offline demo
```
