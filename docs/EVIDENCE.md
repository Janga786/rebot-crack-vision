# What is in `evidence/`

One folder per session on the arm, plus the studies run on saved images. The files in it are records. I don't edit
them after the fact, so some of them say things that were true on the day and are not true now. This page says how
they fit together.

## Sessions

| Folder in [`evidence/operator/`](../evidence/operator) | What it holds |
|---|---|
| [`HOST-04`](../evidence/operator/HOST-04), [`MOT-09`](../evidence/operator/MOT-09) | 10 October: the USB-CAN adapter, the motor scans and the first readings. Motors off |
| [`controller-tuning-2026-10`](../evidence/operator/controller-tuning-2026-10) | 14 and 17 October: 41 logged runs, one joint at a time and then all seven |
| [`first-guarded-run-2026-10-22`](../evidence/operator/first-guarded-run-2026-10-22/README.md) | The first runs with `arm_guard` in front of the motors |
| [`powered-show-runs-2026-10-23_25`](../evidence/operator/powered-show-runs-2026-10-23_25) | Figures drawn in the air. About half of October's loop-timing data comes from here |
| [`j4-tuning-2026-10-29`](../evidence/operator/j4-tuning-2026-10-29/README.md) | Analysis of the wrist joint from earlier logs |
| [`first-crack-run-2026-10-30`](../evidence/operator/first-crack-run-2026-10-30/README.md) | The first search. The arm went to a printed caption |
| [`first-crack-run-2026-11-11`](../evidence/operator/first-crack-run-2026-11-11/README.md), [`smooth-run-2026-11-11`](../evidence/operator/smooth-run-2026-11-11/README.md) | The first full runs, their log analysis and the accuracy audit |
| [`lab-session-2026-11-15`](../evidence/operator/lab-session-2026-11-15/README.md) | The camera calibration that failed its check, and three full runs |
| [`lab-session-2026-11-18`](../evidence/operator/lab-session-2026-11-18/README.md) | Six full runs, comparing friction models |
| [`lab-session-2026-11-20`](../evidence/operator/lab-session-2026-11-20/README.md) | 74 runs. The folder is named for the plan; the arm ran on 21 November |

[`evidence/perception/`](../evidence/perception), [`evidence/camera/`](../evidence/camera) and
[`evidence/crack_trace/`](../evidence/crack_trace) hold studies on saved images. Nothing moved for those.

## The 200 Hz program, and which version ran when

The program that commands the motors is `demo_move.py`. It lives in its own folder on the lab machine, outside this
repo, so what is here are copies of that folder: the `rebot_setup_runner_<date>` folders, and one inside a session
folder when that is what ran. Each run's summary file records the version.

| Session | Version in the run files | Copy |
|---|---|---|
| 14 October | 2026-10-14.1 | none |
| 17 October | 2026-10-14.1, then 2026-10-17.1 | [`controller-tuning-2026-10/code`](../evidence/operator/controller-tuning-2026-10/code) (the later one) |
| 22 October | 2026-10-21.1 | none. The [22 October copy](../evidence/operator/rebot_setup_runner_2026-10-22) is the next version |
| 23 October | 2026-10-23.1 | [23 October](../evidence/operator/rebot_setup_runner_2026-10-23) |
| 25 October | 2026-10-23.1, then 2026-10-25.1 | [23 October](../evidence/operator/rebot_setup_runner_2026-10-23), [25 October](../evidence/operator/rebot_setup_runner_2026-10-25) |
| 30 October | 2026-10-29.4 | [29 October](../evidence/operator/rebot_setup_runner_2026-10-29) |
| 11 November | 2026-10-29.4, then 2026-11-11.1 | [29 October](../evidence/operator/rebot_setup_runner_2026-10-29) for the first three runs. The [11 November copy](../evidence/operator/rebot_setup_runner_2026-11-11) is the next version, 2026-11-11.2 |
| 15 November | 2026-11-11.2 | [in the session folder](../evidence/operator/lab-session-2026-11-15/rebot_setup_runner), with the floor limit lowered from 0.07 to 0.045 m that day |
| 18 November | 2026-11-18.3 | [18 November](../evidence/operator/rebot_setup_runner_2026-11-18) |
| 21 November | 2026-11-18.3 | [in the session folder](../evidence/operator/lab-session-2026-11-20/runner_snapshot), the same bytes as the 18 November copy |

The READMEs of the 17 and 18 November copies say that nothing in them has run on the arm. They were made before the
session. The 17 November version never ran. The 18 November version ran on 18 and 21 November.

`first_move_j1.py`, next to `demo_move.py`, started as the single-joint program. `demo_move.py` still uses its motor
and feedback code.

## What is not here

The raw 200 Hz logs and camera frames of the November sessions, about 1.7 GB, are in my private working repository.
Each session folder has the summaries, the analysis and the scripts, and says what was left out. I am glad to share
the raw data on request.

October's logs are here in full, so `python3 tools/loop_stats.py` can recompute October's loop timing.
