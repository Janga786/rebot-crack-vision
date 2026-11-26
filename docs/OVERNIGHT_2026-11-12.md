# Overnight 2026-11-12: what was done, what was found, what to run

Unattended session (~7 h of research-and-improve, with a pause at a usage limit after the lab session was prepared). **Nothing ran on the arm or
the motor bus**; the camera was only read (and its exposure / AE region set and put back). Every commit is on
rebot-capstone `main`. Start with the runbook: **[LAB_SESSION_2026-11-12.md](LAB_SESSION_2026-11-12.md)**
(`bash scripts/lab_session.sh check` first).

## The three jobs, ready

| Job | Command | Proof it works (no hardware) |
|---|---|---|
| 1. camera-to-arm calibration | `bash scripts/handeye.sh capture he01` ... `validate he01` | pose list re-chosen for the real (fitted) camera; synthetic demo 0.09 mm / 0.02 deg from the hidden mount, validate PASS; 10 rehearsals of the batch files `completed` |
| 2. depth test on the print | `bash scripts/crack_pipeline.sh depth plate_a 2`, then `depth-report plate_a` | full simulated session (rendered plate, simulated runner) + report; live camera path run on the real D405 (camera only) |
| 3. full pipeline | `bash scripts/crack_pipeline.sh smooth spec05 2`, then `tools/trace_accuracy.py --case spec05` | simulated end-to-end on the rendered plate: sweep, scan, trace, home; trace frames registered 28/28 |

## What the real 2026-11-11 data says (measured tonight, from saved frames and logs)

- **The 11-11 traces were not accurate, they were lucky.** The plan used the CAD camera: it put the crack 70 mm
  too far out; the CAD tool point and the tilted hover were off by 46 and 25 mm the other way; the three cancelled
  to 3-4 mm. The real fingertip passed **12 mm** above the plate where the plan believed 80 mm
  ([audit](../evidence/operator/smooth-run-2026-11-11/trace_accuracy_audit_2026-11-12/README.md)).
  Planning with the fitted (or hand-eye) end-effector removes all three; J2 sag (62-64 mrad, -14 mm at the tip) is
  what remains, and the gravity model (now on) targets it.
- **The camera's own depth does not see into the groove**: it reads 5-11 % of the 2-12 mm groove depth at 13-24 cm,
  whatever the width ([real-plate evidence](../evidence/perception/real-plate-2026-11-12/README.md)). The depth
  test's stereo bracket (our own matcher on the left/right images) is what can still change that.
- **Crack detection on the real print**: centreline 0.40-0.55 mm (mean), p95 ~1 mm, 86 % of the crack's length
  found, after tonight's changes (was 0.59-0.85 mm and 50-75 %).
- Arm behaviour ([log analysis](../evidence/operator/smooth-run-2026-11-11/log_analysis_2026-11-12/README.md)): J2
  rests at gravity +- a 16.5 mrad friction band depending on approach; no oscillation with kd 4; control-loop gaps
  (up to 40.6 ms of 50) come from the runner's own segment check.

## What changed in the code (by area)

- **Calibration**: poses chosen with the real camera; the result keeps the real fingertip (it used to fall back to
  the CAD tip, 5 cm off); a backlash screen; joint zero offsets researched and deliberately not added
  ([why](calibration/JOINT_OFFSETS_RESEARCH_2026-11-12.md)).
- **Perception**: plate registration from the outline first (real frames 12/12, was 3/12), hardened after review;
  outline refinement at scales 1-2-3 in the scan; groove test against the plate's dominant surface (two real views
  were rejected as "raised") and the "flat" verdict only for lines >= 14 px (the real crack, 6.7 px at 15 cm, was
  close to being rejected).
- **Camera** ([notes](camera/D405_EXPOSURE_AND_DEPTH_2026-11-12.md)): the arm path used a 3 x 5 s frame wait (a
  dropout stalled a stop); a known D405 freeze trigger in the stereo capture removed; exposure / gain / settings
  recorded; an opt-in auto-exposure region.
- **Pipeline**: the trace is refused before sending when J2 would hit its cap (crack beyond ~0.29 m); frames recorded
  during the trace and `tools/trace_accuracy.py` (fingertip vs crack from the camera alone); the arm-held depth
  session; `smooth-sim` on the rendered 3D-printed plate (`SIM_SPECIMEN`).
- **Plate registration under bad light** (second review round, 17 agents): holes judged by darkness relative to
  their surroundings, every outline side within 5 %, 3 of 4 corners agreeing with the holes, and the plate's top
  also found by depth (a plate's height above the table). On the 12 real frames with synthetic perturbations:
  half-image shadows 33 -> 47 of 48 register, lighting ramps 45 -> 48, an edge depth cut that used to give a pose
  2-11 mm off (labelled precise) is now refused; every registered pose within 0.3 mm of the clean one
  ([evidence](../evidence/perception/real-plate-2026-11-12/README.md)). The same round found trace frames from an
  older run being mixed into a new run's accuracy report (fixed).
- **Trace frames with the gripper in view**: the simulator drew no gripper, so its trace frames all registered;
  real 11-11 frames turned to trace views with the real gripper pasted (exact view synthesis, true pose known)
  registered 36 of 60 and two were 1.1 mm off with no warning (the gripper's black edge taken for a hole). Now the
  gripper (>= 25 mm in front of the plate's plane) is kept out of the hole search, a hole under it may be left out
  (pose from three, labelled: ~1.2 mm at the corners) and the outline is joined across it: 45 of 60, all within
  0.92 mm. An independent review of that code found three ways to an unwarned 1-2.4 mm pose (a half-masked hole, a
  speck next to a hole, the 3-hole pose's own error), all fixed and re-run; registration ~1.75x slower than before
  the gripper work (was 3-5x before that fix). The simulator now pastes the real gripper into its frames
  ([evidence](../evidence/perception/real-plate-2026-11-12/README.md)).
- **Checked and left alone**: crack detection is unchanged from 0.5x to 1.8x brightness (no exposure lock needed);
  a lower refinement grow threshold buys 0.4-0.8 % recall for 0.3-3 % precision (kept 0.5); test-time augmentation
  no gain.
- **Review**: a 41-agent review of the new code found 7 real defects (a wrong plate pose labelled precise, a refused
  trace holding the arm at the scan pose, a refined outline that could cover only part of the crack, a stereo
  restore that could leave the camera on manual exposure, ...): all fixed and re-checked.

## Open (the operator's or later)

- Everything above still has to meet the real arm and camera: run jobs 1-3 with a go per run.
- Lights on (the D405 has no projector; at 06:00 the room read grey 3-16).
- The ROS-side end-effector loader rejects the fitted / hand-eye files' extra keys (the Python pipeline is fine).
- Camera mount vs gripper-flange pitch cannot be told apart by camera data (an inclinometer can).
