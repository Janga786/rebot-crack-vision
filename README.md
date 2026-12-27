# A robot arm that finds a crack and traces it

A wrist camera finds a crack-shaped groove in a 3D-printed plate, and a real seven-motor arm follows it.

- **27 of 29 runs in one test session** traced their whole planned path, with the plate taped in one place. In the other
  two, my check before the trace ran past its 30 s limit and the arm went home. I skipped two more runs that would have
  hit the same limit. Over two earlier days it was 7 of 9: about 130 mm of a crack of nearly 160
  ([both counts](docs/RESULTS.md#results)).
- **Seeing, my part:** the checks on what the crack network finds, the 3D line, and the score against the plate's CAD
  file. The network is not mine: [OpenCrack](https://huggingface.co/fadeevla/opencrack-nnunet) by V. A. Fadeev, with its
  public weights.
- **Moving, my part:** the planner, [the 200 Hz loop](#the-200-hz-loop) that commands the motors over CAN, and
  [the safety filter](#the-safety-filter) that checks each command my code sends.

<p align="center">
  <img src="docs/media/hero_trace.gif" width="100%"
       alt="Wrist-camera view of a real run: the fingertip follows the crack, marked in red on a 3D-printed plate, and its measured distance is shown">
</p>

*A real run on 15 November 2026. The fingertip hovers about 4 cm above the plate.*

<p align="center">
  <img src="docs/media/arm_with_d405.jpg" width="48%"
       alt="The arm in the lab, with the depth camera on its wrist">
  <img src="docs/media/arm_over_plate.gif" width="48%"
       alt="Phone video of the arm holding its wrist camera a few centimeters above a gray plate with a crack-shaped groove">
</p>

*The arm in the lab, and phone footage of its wrist camera over the plate.*

Jangara Bliss, B.S. Computer Engineering, expected May 2027. This is my senior design project at Fort Lewis College,
begun in September 2026 and advised by Dr. Yiyan Li.
[56-second video](evidence/operator/lab-session-2026-11-15/video/spec07_showcase.mp4) ·
[project page](https://janga786.github.io/projects/rebot-crack-inspection/)

Start with [`text_veto.py`](src/crackvision/text_veto.py#L191-L269) (tells small print from a crack),
[`core.py`](packages/arm_guard/src/arm_guard/core.py#L131-L187) (the rules each command must pass) and
[`demo_move.py`](evidence/operator/lab-session-2026-11-20/runner_snapshot/demo_move.py#L2088-L2139) (one loop cycle).

## Finding the crack

1. The camera looks at the plate from three places. OpenCrack gives each pixel a probability of being crack.
2. [My checks](src/crackvision/crack_filter.py) drop a candidate if the network is unsure, the size is wrong, the surface
   around it is not flat, it is no darker than its surroundings, or it looks like print.
3. What is left is thinned to a line and placed in 3D with the depth image.
4. The camera moves over the whole crack and looks again. The fingertip's path is planned from that view.

**The day it chose a caption.** On 30 October the first search on the arm picked the printed caption under a photo of a
crack. The network gave it almost 0.9, and it passed every check. Print is interrupted at each letter and word, so the
new check counts interruptions. On the saved frames it rejects the caption in all 9 views and the crack in none of 8.
Several views show the same sheet, and I set the threshold on these same frames
([report](docs/OVERNIGHT_2026-11-05.md#5-p3-printed-text-and-depth-based-rejection)).

**The score.** The plate is printed from a file, so the true crack is known. On 12 real frames the line found is 0.45 mm
off on average. Recall, the share of the main crack found within 1 mm, is 0.86. My target was 0.90.
My earlier code scored 0.47 on the same frames and rejected the crack in two of them
([record](evidence/perception/real-plate-2026-11-12/crack_detection_real.md)).

- It is one plate.
- I chose the settings on the same 12 frames.
- Only [2 of the 12](tests/fixtures/real_plate_2026-11-11) are public.

## The 200 Hz loop

The planner writes one file per move. The loop's program checks it and plays it
([diagram](docs/RESULTS.md#from-camera-image-to-motor-command)). It talks to the motors directly, without ROS. The
[ROS 2 packages](ros2_ws/src) here describe the arm to MoveIt, plan views and paths, and read the camera's position. The
runs above did not use them. No learned controller has run on the arm.

Cycle time in ms. The target is 5.

| Runs | Typical | p99 | Worst |
|---|---|---|---|
| October | 5.0 | 5.1 | 16.6 |
| November, moving | 5.0 | 5.2 | 20 |
| November, holding | 10 to 11 | 22 | 32 |

Typical is the median for October ([13 runs](tools/loop_stats.py), none with crack tracing) and the mean for
[three runs of 15 November](docs/motion/CONTROL_RESEARCH_2026-11-17.md#28-loop-timing-fine-while-moving-slow-while-holding).
The longest gap was 40.8 ms. The program aborts at 50.

**October's slow cycles fit a blocking read.** When a motor's feedback has not changed for 50 ms, the loop
[asks it for a register](evidence/operator/lab-session-2026-11-20/runner_snapshot/first_move_j1.py#L363-L384) and waits
up to 10 ms. Of the 346 slow cycles, 342 fall where a read was due. Among equally quiet cycles, 40 % do
([script](tools/loop_read_check.py)). I have not timed the reads. November's slow holds are
[still open](docs/RESULTS.md#limits-and-open-problems).

**The vendor's model was wrong about the elbow.** From two motor torques at one pose I estimated a gravity load of
6.6 N·m, against 2.7 in the model. Correcting for gravity and friction, with new gains, cut the holding error on one
lift from 0.050 to 0.003 rad ([write-up](docs/motion/CONTROLLER_TUNING.md#6-identification-of-the-real-loads)).

## The safety filter

The filter is a package called `arm_guard`. It replaces the motor library's send calls when Python starts. In the Python environments where it is installed,
every script goes through it. It refuses a command if:

- a number in it is not finite, or the stiffness or torque is over its cap
- the target is outside the joint's range, or too far from where the joint is
- the joint could not stop before its limit at that speed
- the commanded pose would enter a keep-out zone, such as the table
- the motor reports a fault, or its feedback is old

That motor gets a hold where it is instead, and the program gets an exception. From then on every command, to any motor,
goes out as a hold, until someone resets the guard with a written reason. My 200 Hz program catches the exception and
keeps sending, so all seven motors hold from the next cycle. If a program dies on the exception, the other motors stay
on the last command they accepted, because their own timeout is off.

**A failed motor ends differently.** If a motor reports a fault or stops answering, my program switches all seven off, and
a raised arm falls. It was meant to hold for half a second first. With the guard on, the guard refuses that hold too, and
the program [gives up on it at once](evidence/operator/lab-session-2026-11-20/runner_snapshot/demo_move.py#L2358-L2369). I
know this from the code: in none of the recorded runs did a motor fail while the arm was moving.

The guard itself does not cut the power, because the motors have no brake that I know of. Code that calls the library's
C functions directly goes around the guard. [More on the guard](packages/arm_guard/README.md).

## Run the guard's tests

No arm needed. Python 3.11:

```bash
git clone --depth 1 https://github.com/Janga786/rebot-crack-vision
cd rebot-crack-vision
python3.11 -m venv .venv && . .venv/bin/activate
pip install pytest==9.1.1
python -m pytest -q packages/arm_guard/tests    # 201 passed, 1 skipped, about 20 s
```

## How I know where the fingertip is

My first good traces, on 11 November, were luck. Two ended 3 to 4 mm from the crack, but
[an audit](evidence/operator/smooth-run-2026-11-11/trace_accuracy_audit_2026-11-12/README.md) found errors of 25 to 70 mm
in the CAD camera and tool model that cancelled out.

Now a [script](tools/trace_accuracy.py) measures that distance with the camera alone: it finds the plate and compares the
fingertip with the true crack. The median was 1.0 to 7.2 mm per run on 15 and 18 November, and 6.2 mm over 15 runs on
21 November. That day an older friction model gave 3.7 in three runs, and I don't know why yet.

**The camera calibration failed its check:** 16.4 mm on held-out poses, with a 3 mm limit. The CAD value gives 32.6, so I
kept the calibration ([session](evidence/operator/lab-session-2026-11-15/README.md#1-hand-eye-calibration-session-he01)).

A run counts as traced when its log ends in "trace done". On 11 November, before these counts, 2 of 4 did.
[Why the others stopped](docs/RESULTS.md#results).

## What you can recompute

- **From logs in this repo:** October's [loop timing](tools/loop_stats.py), the
  [elbow's load](evidence/operator/controller-tuning-2026-10/analysis/analyze.py) and
  [7 of 9](tools/count_full_runs_2026-11-15_18.py). The elbow script needs the install below and redraws its figures;
  `git checkout evidence` puts them back.
- **Only from saved results:** 27 of 29 in one test session, and the
  [distances](evidence/operator/lab-session-2026-11-20/analysis/cross_track.md).
- **Not from here:** 0.45 mm and recall 0.86 (10 frames missing), the caption check, the calibration, and November's
  loop timing (their recordings are private).

## Tests that need no arm

```bash
pip install -r requirements/requirements-test.txt && pip install -e .
python -m pytest -q tests             # perception, geometry, planning: 4 min
bash tools/run_runner_tests.sh        # the 200 Hz program on a simulated bus: 10 min
```

[Counts and skips](docs/README.md#tests-without-the-lab-machine) · [workflow](.github/workflows/tests.yml)

## Limits

- **No concrete, no contact.** Every trace is above one 3D-printed plate.
- **The trace is open loop.** A tracker measures the distance but does not steer.
- **The arm is not commissioned.** Joint limits are the vendor's. A raised arm falls when I cut the 24 V switch, the only
  emergency stop, and when the program switches off after a motor fault.

[More limits](docs/RESULTS.md#limits-and-open-problems).

## My part, and what I used

I built the software in this repo, brought up the arm and ran it. I was at the power switch for every powered run. My
teammate is building a second arm. I am the only person working on this one.

Also not mine: the arm (Seeed reBot B601-DM), its Damiao motors, the RealSense D405 camera, the motor library
[`motorbridge`](https://github.com/motorbridge/motorbridge), and [nnU-Net](https://github.com/MIC-DKFZ/nnUNet), which
OpenCrack is built on. [Licences and notices](docs/LICENSE-NOTICES.md).

[Sessions on the arm](docs/EVIDENCE.md) · [all documentation](docs/README.md) · [cite this repo](CITATION.cff).
[MIT License](LICENSE) for my code and documentation.
[janga786.github.io](https://janga786.github.io) · [LinkedIn](https://www.linkedin.com/in/jangarabliss/)
