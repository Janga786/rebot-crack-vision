# Control-system research from the run logs (2026-11-17)

**What this is:** a study of what the B601-DM arm's joint control is actually doing, taken from the runner's own
logs, and a ranked list of changes with the gain each one is expected to give. It also answers the question "would a
Kalman filter help?".

**What this is not:** a change. The runner (`~/rebot_setup/demo_move.py`), the guard and every config are untouched,
and nothing was run on the arm. Every "after" number below comes from a simulation of the joints, not from the arm.

**Result in short**

- During a crack trace the joint tracking error alone moves the gripper frame **about 6 mm rms, up to 12.7 mm**, and
  the height above the plate swings by **about ±11 mm** (runs spec06 and spec07, 2026-11-15; spec05 has no trace, §10).
- Almost all of it is **friction divided by stiffness**, not gravity and not sensing. Three specific faults in the
  friction feed-forward cause it (§2.2 to §2.4), and all three are fixable in the host code.
- In simulation, fixing the friction feed-forward and refitting gravity takes the trace error from 6.6 to
  **3.9 mm rms**; adding a slow disturbance observer takes it to **2.0 mm rms** (§4).
- A Kalman filter does not improve tracking by itself, because the position loop runs inside the motor. Its useful
  roles here are a clean velocity for extra damping and the disturbance observer above (§5).

---

## 1. What was analysed, and how

| | |
|---|---|
| Logs | the 200 Hz run logs in `~/rebot_setup/runs` (72 CSV logs, 2026-10-14 to 11-15; the 38 multi-joint runs are in the inventory); the **16 runs of 2026-11-11 and 11-15** (223 000 samples) for the model fits |
| Signals per joint | reference, position, velocity, motor torque, feed-forward |
| Model fit | gravity (point masses per link, as `gravity_model.yaml`), friction = constant + a part that grows with the gravity load, viscous, inertia. Scored leave-one-run-out |
| Simulation ("twin") | one rigid joint each with stick-slip friction and the motor's own PD law, replaying a real run's reference at the logged cycle times (§3) |
| Candidates | nine feed-forward laws run through the twin on four real runs, each at three friction levels (§4) |
| Code | `tools/control_research/` (`run_all.sh` regenerates every number and figure here, offline) |

A side check confirmed the motor's control law from the logs: the reported torque equals
`kp·(ref − pos) + kd·(v_ref − vel) + ff` with fitted kp of 100.0 / 80.6 / 42.0 / 40.1 against the commanded
100 / 80 / 40 / 40 (residual 0.03 Nm). The kp units, listed as unverified in CONTROLLER_TUNING §12, are Nm/rad.

## 2. What the logs show

![spec07 overview](figures/control_research/run_overview_spec07.png)

### 2.1 The error in task terms

Gripper-frame error computed from the joint errors alone (forward kinematics of reference vs measured joints), over
the trace segment of each run:

| Run | Trace | 3D rms / max (mm) | Height error mean, range (mm) | Horizontal rms (mm) |
|---|---|---|---|---|
| spec03 (11-11, before the gravity refit) | 25 s | 16.6 / 24.6 | −15.2, −22.4 to −6.7 | 5.9 |
| spec04 (11-11) | 24 s | 16.5 / 23.6 | −15.1, −21.5 to −6.9 | 5.9 |
| spec05 (11-15; no crack trace: a search sweep only. The 9 s is its first move out of the fold, see §10) | 9 s | 7.0 / 12.6 | −2.2, −8.2 to +12.5 | 4.2 |
| spec06 (11-15) | 36 s | 6.0 / 12.3 | −1.6, −11.6 to +8.0 | 2.6 |
| spec07 (11-15) | 35 s | 6.2 / 12.7 | −0.4, −11.1 to +10.1 | 3.1 |

The gravity refit of 11-11 removed the 15 mm mean sag. What is left is a swing of about ±11 mm in height that
changes sign partway through the trace. That swing is friction (next sections). This is on top of any hand-eye or
kinematic error, which this study does not measure.

### 2.2 Every joint stops short by friction ÷ stiffness

In the grey bands of the figure (holds for the camera) each joint sits at a constant offset whose sign follows the
direction it arrived from. Over all 16 runs:

| Joint | Stopped short of the target | Mean hold offset | Spring torque left at rest |
|---|---|---|---|
| J1 | 16 of 16 holds | 5.6 mrad | 0.56 Nm |
| J3 | 19 of 19 holds | 11.4 mrad | 0.91 Nm |
| J2 | 10 of 19 holds | 19.9 mrad | 1.99 Nm |

The mechanism: the friction feed-forward is switched by the reference velocity, so it fades to zero as the move ends.
The joint then needs the PD spring to push it the last few milliradians, and it stops as soon as the spring force
drops below the friction. The offset left is `friction / kp`. J2 is mixed because the 11-11 runs still had a
gravity error larger than its friction band.

### 2.3 The friction feed-forward is mostly off at trace speed

The feed-forward is `F · tanh(v_ref / 0.02 rad/s)`. Joint speeds in a trace are below that 0.02 rad/s most of the
time, so the joints get only a fraction of the friction term while the real friction stays at its full value down
to the slowest speeds logged (0.004 rad/s; no drop-off is visible in the data).

| Trace | Time with \|v_ref\| < 0.02 rad/s (J2 / J3) | Share of the friction term delivered (J1 / J2 / J3 / J4) |
|---|---|---|
| spec06 | 82 % / 64 % | 57 % / 40 % / 53 % / 39 % |
| spec07 | 83 % / 65 % | 58 % / 43 % / 52 % / 39 % |

### 2.4 J2's friction grows with the load it carries

![friction vs load](figures/control_research/friction_vs_load.png)

Half the gap between the torque needed moving one way and the other, binned by gravity load, with no model assumed:

| J2 gravity load (Nm) | −1.4 to −0.2 | 0.9 to 2.1 | 2.1 to 3.2 | 3.2 to 4.4 | 4.4 to 5.6 | 5.6 to 6.7 | 6.7 to 7.9 |
|---|---|---|---|---|---|---|---|
| Friction (Nm) | 0.58 | 0.73 | 1.02 | 1.56 | 1.65 | 1.99 | 2.49 |

Fit: **0.42 Nm + 0.27 × |load|**. The feed-forward uses a flat 1.0 Nm, so J2 is over-compensated near the fold and
under-compensated by up to 1.5 Nm at full reach, where the trace happens. With the load term the leave-one-run-out
torque residual of J2 drops from 0.64 Nm to 0.27 Nm. The band's centre stays within 0.07 Nm of zero in every bin but
the last, so this is friction and not a gravity error.

This corrects the 2026-11-17 first reading ("69 % of the J2 error is explained by pose, so it is gravity residual"):
the pose dependence is real, but it is load-dependent friction. A gravity refit alone will not remove it.

### 2.5 Friction values the logs support

| Joint | Feed-forward today (Nm) | From the logs (Nm) | Note |
|---|---|---|---|
| J1 | 1.0 | 0.94 | fine |
| J2 | 1.0 | 0.42 + 0.27 × \|load\| (0.5 to 2.7) | §2.4 |
| J3 | 2.0 | 1.75 (1.4 to 1.6 in the joint fit) | its load only spans 6.5 to 8 Nm, so a load term cannot be separated |
| J4 | 0.5 | 0.02 to 0.14, plus 0.32 Nm·s/rad viscous | over-compensated about 4×; same finding as J4_TUNING.md, still not adopted |
| J5 | 0.3 | about 0.09 | over-compensated about 3× |
| J6 | 0.1 | about 0.09 | fine |

J3 is the least predictable joint: its residual stays at 0.6 Nm (7 mrad) with any of these models.

### 2.6 Gravity model

After the 11-11 refit the gravity model is good: the centre of the friction band is within about 0.2 Nm for J2 and
J3 across the workspace the runs cover. A refit on the 11-15 logs is still worth doing (it is cheap), but the
simulation puts its gain at about 0.5 mm rms on the trace, far less than the friction changes.

### 2.7 The 2 Hz wobble is the PD loop's own lightly damped mode

The error spectrum while moving peaks at 1.6 to 2.5 Hz on J1 to J4. The fitted inertias predict exactly that:

| Joint | Inertia (kg·m²) | √(kp/J) / 2π | Damping ratio at kd 4 |
|---|---|---|---|
| J2 | 0.69 | 1.9 Hz | 0.24 |
| J3 | 0.50 | 2.0 Hz | 0.32 |

A well-damped loop has a ratio near 0.7, which would need kd of about 11 on J2. The script caps kd at 5 and the
Damiao manual gives 0 to 5 as the MIT kd range. Stick-slip keeps exciting this mode. In the band 1.5 to 25 Hz the
error is 1.0 to 1.4 mrad rms on J2 and J3 (kd 4, spec07), against 1.5 to 2.0 at kd 1 (a show run of 10-21, so a
different path).

### 2.8 Loop timing: fine while moving, slow while holding

| Phase (spec05 to spec07) | Mean period | p99 | Worst |
|---|---|---|---|
| Moving | 5.02 ms | 5.1 to 5.2 ms | 15 to 20 ms |
| Holding, first 1.5 s | 5.0 ms | 5.1 to 6.7 ms | |
| Holding, after 1.5 s | 10.1 to 11.3 ms | 21 to 22 ms | 24 to 32 ms |

The slow cycles reported earlier ("p99 18 ms in smooth runs") are all in the holds. The likely cause is the camera, the model and the segment check running then; the logs do
not show which. The arm is standing still then and the motor holds its last command, so tracking is not
affected. The cost is margin: the worst cycle (32 ms) is at 64 % of the 50 ms stream-gap abort. This moves loop
isolation down the list: it protects against a false abort, it does not improve accuracy.

### 2.9 J2 and J3 work near or above their rated torque

| Run | J2 rms / max (Nm) | J2 time above 9 Nm rated | J3 rms / max (Nm) | J3 time above rated |
|---|---|---|---|---|
| spec06 | 5.9 / 11.7 | 20 % | 7.1 / 10.8 | 11 % |
| spec07 | 5.8 / 11.4 | 19 % | 7.0 / 10.9 | 10 % |
| validation_r1_01 | 0.7 / 2.2 | 0 % | 8.2 / 10.6 | 21 % |

J3 carries 7 to 8 Nm for the whole run in every pose used, against a rated 9 Nm. The feed-forward sits within 0.5 Nm
of its 10 Nm cap for 5.5 % of spec06 and spec07 on J3 (J4: within 0.5 Nm of its 2.5 Nm cap for 7.5 %), and J2 needs more than 10 Nm at full reach (gravity about 8
plus friction about 2.5). Motor temperatures are in every feedback frame (`t_mos`, `t_rotor`) but the run CSV does
not record them, so there is no thermal evidence either way.

### 2.10 Velocity read-outs

Single-sample jumps of more than 0.15 rad/s away from the smoothed velocity, over 223 000 samples per joint: J1 to
J3 none, J4 351, J5 4, J6 118 (worst 0.29 rad/s). They are far below the 1.6 rad/s abort.

## 3. The simulation

Each joint is one inertia with stick-slip friction, driven by the motor's PD law plus a feed-forward that is
refreshed at the logged cycle times. The load is the fitted gravity plus the slow part of what the model does not
explain in that same run, so the simulated joint meets the disturbances the real one met.

Fidelity, real vs simulated tracking error on run spec07 (path rms in mrad, and correlation of the two error traces):

| | J1 | J2 | J3 | J4 | J5 | J6 |
|---|---|---|---|---|---|---|
| Real | 3.7 | 15.6 | 9.2 | 7.1 | 1.6 | 3.5 |
| Simulated, replaying the run's residual | 3.8 (0.98) | 15.5 (0.99) | 9.0 (0.97) | 7.7 (0.98) | 1.9 (0.95) | 2.9 (0.98) |
| Simulated, model only | 3.1 (0.94) | 14.6 (0.98) | 6.4 (0.82) | 7.5 (0.89) | 1.9 (0.80) | 1.8 (0.69) |

The hold offsets are not fed in; they come out of the stick-slip model (J2 11.2 simulated vs 11.1 mrad real).

![simulation and candidates](figures/control_research/twin_and_candidates_spec07.png)

What the simulation cannot tell: anything about stability at higher gains (it has no delay, no flexible modes and
no motor-internal filtering), and it shows about a third of the real 2 Hz vibration. Worst-case ("max") numbers are
less reliable than rms because the replayed residual is uncertain around reversals.

## 4. Candidate feed-forward laws

All candidates leave the motor gains and the reference alone and change only the feed-forward torque sent each cycle.
Friction and gravity parameters for each run were fitted on the *other* runs.

- **A** as run: flat friction × tanh(v_ref / 0.02).
- **B** friction values from the logs (§2.5), 90 % of them, same switch.
- **C** B with a sharper switch (0.003 rad/s).
- **D** friction switched by reference *displacement* instead of speed (a Dahl model): after a reversal the term
  moves to the other side over about 1.5 mrad of reference travel, at any speed, and it keeps its value when the
  reference stops.
- **E** D plus the gravity refit.
- **F** E plus a slow integrator on the position error (with a dead band, a leak and a ±1.5 Nm clamp).
- **G** E plus a slow disturbance observer: the torque the PD spring is still supplying is low-passed at 0.3 Hz and
  moved into the feed-forward (±2 Nm clamp).
- **H**, **I** the integrator or the observer alone on today's feed-forward.

![candidates](figures/control_research/candidates_trace_error.png)

Mean over four real runs (plate_a, spec05, spec06, spec07), true friction equal to the fit. Per joint: path rms /
hold offset, mrad. Trace error is the gripper frame over the three traces; the bracket is the range when the true
friction is 0.7× to 1.3× what the feed-forward assumes. (Correction, §10: "the three traces" are each run's longest
path segment. For spec06 and spec07 that is the crack trace; spec05 has no trace, and its segment is the first move
out of the fold, starting with the forearm on its rest.)

| | J1 | J2 | J3 | J4 | Trace rms (mm) | Trace max (mm) |
|---|---|---|---|---|---|---|
| A as run | 3.9 / 6.3 | 11.0 / 10.5 | 9.4 / 13.0 | 8.1 / 2.9 | 6.6 (5.3 to 8.7) | 12.7 |
| B values only | 4.4 / 7.1 | 7.9 / 9.2 | 11.3 / 16.3 | 4.2 / 3.5 | 6.0 (4.6 to 8.3) | 12.5 |
| C sharper switch | 2.2 / 2.5 | 3.8 / 3.0 | 8.0 / 7.2 | 4.2 / 3.1 | 4.5 (4.5 to 6.2) | 14.2 |
| D reversal-aware | 1.9 / 2.1 | 3.4 / 2.6 | 7.2 / 6.5 | 4.3 / 3.0 | 4.4 (4.4 to 6.1) | 11.9 |
| E D + gravity refit | 1.9 / 2.1 | 3.3 / 2.6 | 6.8 / 6.4 | 3.9 / 2.3 | 3.9 (3.7 to 6.2) | 10.3 |
| F E + integrator | 1.5 / 0.8 | 3.3 / 1.1 | 4.9 / 2.1 | 1.6 / 0.6 | 2.4 (2.2 to 4.3) | 9.3 |
| G E + observer | 1.3 / 0.3 | 3.0 / 0.5 | 4.0 / 1.4 | 1.4 / 0.2 | 2.0 (2.0 to 3.9) | 6.9 |
| H A + integrator | 3.4 / 3.0 | 6.8 / 3.6 | 8.1 / 8.4 | 2.5 / 0.7 | 4.1 (2.9 to 5.7) | 9.3 |
| I A + observer | 2.2 / 0.8 | 4.1 / 1.0 | 5.6 / 2.9 | 2.2 / 0.2 | 3.0 (2.1 to 4.6) | 10.6 |

Reading it:

- Correcting the values alone (B) does little. The switch is the fault: the term has to be present at trace speed
  and at the end of a move (C, D).
- D is preferred over C. It gives the same gain without a 2 × friction torque step whenever a slow reference
  crosses zero speed, and its worst case is lower.
- The observer (G) gives the largest single step and also covers what the model gets wrong, which is why it holds up
  best when the friction is 30 % off. It is not a substitute for the friction fix: G on top of E beats I on top of A.
- The simulation applies the 10 Nm feed-forward cap, as the runner does. At full reach J2's correct feed-forward
  exceeds it, so part of J2's remaining error is the cap, not the law.

**The observer must be slow.** While holding, with the static friction 1.5× the moving friction:

| | J1 | J2 | J4 |
|---|---|---|---|
| G, 0.3 Hz | still | still | 0.6 mrad peak to peak, 6 small moves |
| Same observer at 2 Hz | 9.9 mrad, 702 moves | 3.4 mrad, 334 moves | **113 mrad, 1177 moves (unstable)** |

At 0.3 Hz it is quiet; at 2 Hz, the joint's own mode, it hunts, and on J4 it goes unstable. The limit in between was
not mapped. A fast integrator shows the same tendency (ki 300: J3 creeps 1.3 mrad). Whatever is built needs a hard bandwidth limit, a clamp, and to freeze
while the camera is taking a frame.

## 5. Would a Kalman filter help?

The position and damping loop runs inside each motor, on the motor's own high-rate encoder signal. The host cannot
put a filter into that loop; it can only change the reference and the feed-forward torque at 200 Hz. So a Kalman
filter is an estimator for host-side features, and each has to be judged on its own.

**Velocity estimate.** A three-state filter (position, velocity, acceleration; white-jerk noise) on the 16-bit
position, tested in the simulation where the true velocity is known:

| Estimator | Error (mrad/s rms, J2 / J3 / J4) | Lag |
|---|---|---|
| Difference of two positions | 24.2 / 24.6 / 24.1 | 0 |
| Difference + 8 Hz low-pass | 4.2 / 4.3 / 4.6 | 15 ms |
| Kalman filter | 4.3 / 4.1 / 5.5 | 0 to 5 ms |

It matches a low-pass differentiator's noise without the lag. The motor's own velocity read-out has a grid of
4.9 mrad/s (J1 to J3) and 14.7 mrad/s (J4 to J6), so the filter is about as fine on the big joints and about 3× finer
on the wrist, with no single-sample spikes. On the real logs the filter and the motor read-out agree with a
zero-phase reference equally well (13 to 18 mrad/s on J1 to J3). **For velocity alone it is not worth adding.**

**Extra damping from the host.** Adding `6 · (v_ref − v_filtered)` to the feed-forward, which gets past the kd cap
of 5: in simulation the 1.2 to 25 Hz vibration drops about 40 % (J2 0.32 → 0.19 mrad, J3 0.36 → 0.21) and the path
rms barely changes. Using a raw position difference instead gives the same damping with 8× the torque chatter
(0.15 vs 0.02 Nm), so this is the one place the filter earns its keep. The gain is small in absolute terms.

**Disturbance observer.** Candidate G is this. A full Kalman version carries the disturbance torque as a state and
gets its bandwidth from the noise settings; with the PD loop in the motor it reduces, at these speeds, to the
low-passed spring torque that was simulated. This is the largest gain in the table.

**Contact detection (touching the plate to find its height).** Not feasible with today's friction knowledge. The
free-motion torque residual (5 Hz filter, 99.9th percentile) is 4.5 Nm on J2 and 3.3 Nm on J3, which at the
trace pose is a push of **14 to 16 N** at the gripper before it could be told from friction. The wrist joints have
almost no lever for a vertical force in that pose. It would still work as a crash detector, about 2 to 3× more
sensitive than the present torque abort.

## 6. Recommended order

Everything that touches the runner should follow the existing pattern: a per-run flag, default unchanged, rehearsal
first, then an A/B on the arm, which is the operator's.

| # | Change | Expected (simulation) | Cost and risk |
|---|---|---|---|
| 1 | Friction feed-forward: values from §2.5, J2 load term, reversal-aware switch (D) | trace 6.6 → 4.4 mm rms; hold offsets J2 10.5 → 2.6, J3 13.0 → 6.5 mrad | host code only. Over-estimated friction makes a joint overshoot by (excess / kp), hence 90 % of the fit |
| 2 | Gravity refit on the 11-15 logs | → 3.9 mm | existing tool |
| 3 | Slow disturbance observer (0.3 Hz, ±2 Nm, frozen during captures) | → 2.0 mm; hold offsets under 1.5 mrad | host code; hunting if made faster (§4). The torque abort must count it as feed-forward |
| 4 | kp sweep on J2 and J3 above 100 (150, then 200) | error scales as 1/kp: J2 15.9 → 8.2 mrad at 2× in simulation | needs the arm: the simulation cannot judge stability. kp is capped at 100 by the script, not by the motor (MIT range 0 to 500) |
| 5 | Log `t_mos` and `t_rotor` in the run CSV | none on accuracy | trivial; answers whether J3 at 80 to 90 % of rated is a heat problem |
| 6 | J2 reach: move the plate closer, or decide on the J2 feed-forward cap | removes the cap trimming at full reach | placement is free; the cap is an operator decision |
| 7 | Kalman velocity + host damping | 40 % less 2 Hz vibration | small gain; do after 1 to 3 |
| 8 | Hold-phase loop period (segment check in another process) | none on accuracy | only abort margin |

Not worth doing: inertia feed-forward (accelerations are too small), a Kalman filter for velocity alone, contact
touch-off through the motors, and iterative learning control (not tested; each trace is a different path, so there
is no repeated trajectory to learn on).

## 7. Limits of this study

- No candidate has been run on the arm. The simulation reproduces the logged runs well, but it was built from those
  same runs.
- The friction fit covers the poses and speeds of 16 runs on two days. Temperature and wear will move it; the
  ±30 % columns are the allowance for that.
- J3's load never leaves 6.5 to 8 Nm in the data, so whether its friction grows with load like J2's is unknown.
- The trace error is the gripper frame from joint errors only. The fingertip is further out, and hand-eye and
  kinematic errors add to it.

## 8. Sources consulted

Pointers gathered for this study; the papers were not all read in full.

- Damiao DM-J4310-2EC manual (MIT law, kp 0 to 500, kd 0 to 5): <https://aifitlab-wiki.super.site/damiao-docs/dm-j4310-2ec-v11-motor-instruction-manual>
- Damiao register list (TIMEOUT register 9, PMAX/VMAX/TMAX): <https://wiki.seeedstudio.com/damiao_series/>
- Friction and hunting with integral action: Olsson and Åström, "Friction generated limit cycles", IEEE TCST 2001, <https://lup.lub.lu.se/search/files/4772595/625711.pdf>; Canudas de Wit et al., "A new model for control of systems with friction", IEEE TAC 1995, <https://ieeexplore.ieee.org/document/376053>
- Velocity from a quantised encoder by Kalman filter: Bélanger, IJRR 1998
- Momentum observer for sensorless collision detection: De Luca et al., IROS 2006, DOI 10.1109/IROS.2006.282053
- No public arm on these motors was found that documents a friction model, a Kalman filter or a disturbance observer
  with equations (OpenArm mentions an observer for teleoperation, without detail).

## 9. Reproducing

```bash
tools/control_research/run_all.sh /tmp/control_research     # about 15 min, offline, system python3
```

It reads `~/rebot_setup/runs` and the runner's `gravity.py` and URDF, and writes one text file per step plus the
figures. Steps: `inventory` (all runs), `mit_law_check`, `build_dataset`, `fit_model`, `friction_vs_load`, `twin`
(fidelity), `candidates` (§4), `kalman`, `kalman_and_hunting` (§4, §5), `run_facts` (§2), `gains_and_damping`
(§5, §6), `figures`.

## 10. Implemented 2026-11-17 (opt-in, not yet run on the arm)

Changes 1 and 3 of §6 now exist as opt-in runner flags with config files. Nothing has been run on the arm. All numbers
below come from the logs and the simulation.

### 10.1 What exists

| Item | What it is |
|---|---|
| `~/rebot_setup/ff_laws.py` | `DahlFriction` (candidate D: friction switched by reference displacement, level eta·(f0 + mu·\|gravity\|)) and `SlowObserver` (candidate G: clamped slow integrator of `kp·error`, frozen after the reference has stood still for `freeze_after_s`), plus the file loaders and their accepted ranges |
| `demo_move.py --friction-model FILE` | replaces the flat friction × tanh term by `DahlFriction` for the joints in the file. Needs `--gravity-model` |
| `demo_move.py --observer FILE` | adds `SlowObserver`: "run" in path / chain_hold / final_hold, "hold" in settle / to_zero / wait_go, "decay" in park and guard hold. Needs `--gravity-model` |
| Cap rule | friction + observer give way at the cap like the Coulomb term does today (total held 0.05 Nm inside 10 / 2.5 Nm). The pre-flight checks both terms at their limits |
| `<run>.aux.csv` | written on every run, about once per second: mode, per joint `t_mos`, `t_rotor`, observer term, friction state |
| Default | without the two flags the command stream is unchanged |

The runner part is in `demo_move.py` 2026-11-17.1 (not part of this repo). The config files:

`config/robot/friction_model.yaml` (`tools/control_research/make_friction_model.py`; eta 0.9 and z0 0.0015 rad on every joint, as simulated):

| Joint | f0 (Nm) | mu | Model-free (Nm) | Fit on the same bins (Nm) | Leave-one-run-out torque residual |
|---|---|---|---|---|---|
| J1 | 0.941 | 0 | 0.952 | 0.943 | 0.17 Nm (1.7 mrad) |
| J2 | 0.424 | 0.274 | 1.088 over the bins; a line through them: 0.365 + 0.277·\|load\| | 1.099 | 0.27 Nm (2.7 mrad) |
| J3 | 1.771 | 0 | 1.752 | 1.762 | 0.61 Nm (7.6 mrad) |
| J4 | 0.056 | 0 | 0.121 | 0.091 | 0.21 Nm (5.3 mrad) |
| J5 | 0.089 | 0 | 0.096 | 0.097 | 0.07 Nm (1.7 mrad) |
| J6 | 0.093 | 0 | 0.094 | 0.096 | 0.09 Nm (2.1 mrad) |

- Fit: all moving samples of the 16 runs, both directions, gravity bodies fitted jointly (as `fit_model.py`). mu is
  fitted on J2 only; J3's load spans only 6.5 to 8 Nm, so its flat f0 already includes the load.
- "Model-free" is `friction_vs_load.py`'s number: half the gap between the median torque − gravity moving one way and
  the other, per load bin. "Fit on the same bins" adds the fit's viscous part at those samples' speeds.
- J4 is the one joint more than 20 % off the model-free value. f0 is the friction at zero speed. J4's friction rises
  from about 0.04 Nm below 0.01 rad/s to about 0.11 Nm at 0.02 to 0.08 rad/s, faster than a straight viscous line. The
  model-free 0.12 Nm is taken at a median 0.07 rad/s. The file keeps f0 = 0.056 Nm, about what candidate D used
  (0.017 + 0.035·\|load\|). At most this under-compensates J4 by about 0.05 Nm (about 1 mrad).

`config/robot/ff_observer.yaml` (hand-written from candidate G):

| | freeze_after_s | decay_s | bw_hz | clamp_nm |
|---|---|---|---|---|
| J1 to J3 | 1.5 | 1.0 | 0.3 | 2.0 |
| J4 to J6 | 1.5 | 1.0 | 0.3 | 0.6 (2.5 Nm feed-forward cap) |

`config/robot/gravity_model_2026-11-17.yaml`: the gravity refit of §10.3. It is **not** in force, and it is not
recommended.

### 10.2 The real laws in the simulation

`tools/control_research/runner_laws_in_twin.py` imports `ff_laws.py` unchanged, loads the config files with its loaders
(the gravity files with the runner's own loader, frozen copy), and runs the runner's mode logic and cap rule in the twin.
`ref_moving` comes from all six joints' logged reference velocities (|v_ref| < 1e-4 rad/s counts as still), and `dt` is
the logged cycle period. Scoring is as in §4. "All runs" means the config files as written, which were fitted on all 16
runs, so the scored run is in the fit. "Leave-one-out" refits both files without the scored run, with the same code.

Scored as in §4: per joint path rms / hold offset (mrad), and the gripper frame over the three scored segments.
True friction = the fit; the bracket is 0.7× to 1.3×.

| | J1 | J2 | J3 | J4 | Trace rms (mm) | Trace max (mm) |
|---|---|---|---|---|---|---|
| A as run (reproduces §4 row A exactly) | 3.9 / 6.3 | 11.0 / 10.5 | 9.4 / 13.0 | 8.1 / 2.9 | 6.6 (5.3 to 8.7) | 12.7 |
| D' friction file, all runs | 1.9 / 2.1 | 3.4 / 2.7 | 7.2 / 6.6 | 4.2 / 3.1 | 4.4 (4.4 to 6.1) | 11.8 |
| D' leave-one-out | 1.9 / 2.1 | 3.5 / 2.6 | 7.2 / 6.5 | 4.2 / 3.1 | 4.4 (4.4 to 6.1) | 11.7 |
| E' D' + gravity refit, all runs | 1.9 / 2.1 | 3.2 / 2.6 | 7.3 / 6.3 | 3.6 / 2.3 | 4.0 (4.0 to 5.8) | 12.2 |
| E' leave-one-out | 1.9 / 2.1 | 3.3 / 2.5 | 7.3 / 6.3 | 3.7 / 2.4 | 4.1 (4.1 to 5.9) | 12.1 |
| G' E' + observer file, all runs | 0.9 / 0.3 | 2.7 / 0.8 | 4.5 / 1.5 | 1.7 / 0.4 | 2.7 (2.6 to 4.2) | 12.4 |
| G' leave-one-out | 0.9 / 0.3 | 2.7 / 0.8 | 4.5 / 1.5 | 1.7 / 0.4 | 2.7 (2.6 to 4.2) | 12.7 |
| D' + observer, gravity in force (the A/B below), all runs | 0.9 / 0.3 | 2.7 / 0.8 | 4.4 / 1.5 | 1.7 / 0.4 | 2.6 (2.5 to 4.2) | 12.8 |
| same, leave-one-out | 0.9 / 0.3 | 2.7 / 0.8 | 4.4 / 1.5 | 1.7 / 0.4 | 2.6 (2.5 to 4.2) | 12.8 |
| §4 D / E / G (study) | | | | | 4.4 / 3.9 / 2.0 | 11.9 / 10.3 / 6.9 |

The two real crack traces only (spec06, spec07), true friction = the fit, gripper frame in mm:

| | A | D' | E' | G' | D' + observer | study D | study E | study G |
|---|---|---|---|---|---|---|---|---|
| rms, all runs | 6.05 | 2.88 | 2.50 | 1.59 | 1.59 | 2.86 | 2.36 | 1.60 |
| rms, leave-one-out | | 2.89 | 2.64 | 1.59 | 1.59 | | | |
| worst, all runs | 12.7 | 6.4 | 5.7 | 5.4 | 5.4 | 6.4 | 5.3 | 6.7 |
| worst, leave-one-out | | 6.5 | 5.9 | 5.4 | 5.4 | | | |

![runner laws in the simulation](figures/control_research/runner_laws_in_twin.png)

Reading it:

- The real classes with the real files reproduce the study. A matches row A exactly. D' matches D (the leave-one-out
  and all-runs versions differ by 0.1 mm or less). On the two crack traces, G' matches G (1.59 vs 1.60 mm rms) and
  its worst case is lower (5.4 vs 6.7 mm).
- Leave-one-run-out changes nothing material. The friction values move by 0.01 Nm or less between folds.
- **G' is 2.7 mm, not 2.0, over the three scored segments.** The whole difference is spec05's segment, which is the
  first move out of the fold (§4 correction). The runner keeps the observer at zero ("hold") while it settles, zeroes
  and waits for the go. That is deliberate: there the forearm rests on the J2 motor, and integrating the contact torque
  would be wrong on the arm. The study's G integrated through those phases (the twin has no rest contact), so it began
  the first move with a correction already built up. Running the observer in every mode reproduces the study's spec05
  numbers (J3 segment rms 5.8 vs 7.9 mrad, max 13.2 vs 24.0).
- **E' worst case 12.2 vs E 10.3 mm** has the same cause. The worst point is 0.9 s after leaving the fold, with J3 at
  −0.023 rad (on the rest). The refit leaves out samples with J3 > −0.05 rad (rest contact, as `fit_gravity_model.py`
  does). The study's E fitted them in, and the twin's load there is the logged torque, contact included. With E's
  gravity in place of the file's, E' reproduces E exactly.
- The freeze rule helps. Without it, G' has a worst case of 8.0 / 7.4 mm (spec06 / spec07) at the start of each
  trace instead of 5.4 / 4.8: the observer would integrate the stuck offset through the long scan hold and carry it
  into a move the other way. The freeze also costs a little. Hold offsets on J4 / J5 are 0.4 / 0.65 mrad instead of 0.2
  / 0.3, because the observer stops before it has removed all of the offset.
- Checked with no material effect (trace rms 2.69 mm in all three): the 0.6 Nm wrist clamp (it never limits; 2.0 Nm
  gives the same numbers); stopping the observer from integrating while its output is trimmed at the cap (anti-windup);
  and timing the freeze from the end of the path, as the runner will (below).

Share of the scored segments in which the extra term (friction + observer) is trimmed at the cap, true friction = the fit:

| | J2 | J3 | J4 |
|---|---|---|---|
| A (Coulomb term trimmed) | 0 % | 4.5 % | 0 % |
| D' | 17.5 % | 0 % | 0 % |
| E' | 21.5 % | 0 % | 0 % |
| G' and D' + observer | 44 to 45 % | 8.0 % | 0 % |

At full reach J2 needs more than the 10 Nm cap allows (§2.9, §6 item 6). With the observer, J2's term sits at the cap
for almost half of the trace segments. The J2 cap and plate placement remain the operator's decision.

**Hold test** (as in §4: spec07, holds longer than 4 s, from 2 s into each hold; G' with the files as written):

| Static / Coulomb friction | | J1 | J2 | J3 | J4 |
|---|---|---|---|---|---|
| 1.05 | D', hold offset (mrad) | 2.0 | 2.2 | 5.4 | 3.0 |
| 1.05 | G', hold offset (mrad) | 0.2 | 0.2 | 1.2 | 0.4 |
| 1.05 | G', motion after 2 s | none | none | none | none |
| 1.5 | D', hold offset (mrad) | 2.0 | 2.2 | 8.0 | 3.1 |
| 1.5 | G', hold offset (mrad) | 0.2 | 0.2 | 2.3 | 0.2 |
| 1.5 | G', motion after 2 s | none | none | none | none |

- In the twin the observer froze 0.4 to 1.3 s into each hold. The logged reference is stored to 0.1 mrad, so the
  reconstructed reference already looks still up to 1.1 s before the path ends. The runner sees the exact v_ref and will
  freeze about 1.5 s into a hold. Both are before the 2 s point.
- Counted from the moment of freezing, every joint is still except J4 at ratio 1.5: two slips (0.76 mrad) within 0.1 s
  of the freeze, in the first hold, with the feed-forward unchanged. That is the end of the arriving move settling, not
  the observer.
- After the freeze the observer cannot hunt: the feed-forward is constant until the reference moves again.

### 10.3 Gravity refit with the 11-15 logs

`tools/fit_gravity_model.py` fits one flat Coulomb level (+ viscous) per joint, on moving samples with |v_ref| > 0.03 rad/s,
and corrects unpaired holds by one flat static band. J2's friction grows with its load (§2.4). A flat level cancels the
load-dependent part only where both directions are equally represented at every load. It also ignores the slow trace
samples, which are most of the 11-15 data. The refit (`tools/control_research/make_gravity_refit.py`) therefore uses the
joint fit of `fit_model.py`:

- every moving sample of the 16 runs, both directions;
- friction `(f0 + mu·|load|)·sign(v)` + viscous + inertia, with mu on J2;
- J3 > −0.05 rad left out (rest contact);
- a ridge toward the file in force.

It is written as 7 point masses (1.98 kg). The runner's loader (frozen copy) accepts it, and the runner's `gravity.py`
with these bodies matches the regression to 2e-4 Nm.

Out of sample on each of the nine 11-15 runs. "Old" is the file in force, fitted on 11-11, which has never seen
these runs. "New" is refitted without the run under test. The "centre" error is the gravity error with friction
removed symmetrically: per load bin, the mean of the median torque − gravity moving + and moving −. "Full" is the rms
of torque − (gravity + friction + viscous + inertia), with the friction refitted for each gravity model on the same
other runs. "Show runs" is the centre error at the poses of the seven 2026-10 show runs, which the old file was fitted
on and the new one was not.

| Joint | Centre rms, old → new (Nm) | Same in mrad | Centre mean, old / new (Nm) | Full rms, old → new (Nm) | Show runs, old → new (Nm) |
|---|---|---|---|---|---|
| J2 | 0.108 → 0.065 | 1.08 → 0.65 | −0.048 / −0.012 | 0.257 → 0.240 | 0.119 → 0.111 |
| J3 | 0.212 → 0.181 | 2.65 → 2.26 | −0.143 / −0.053 | 0.432 → 0.412 | 0.218 → 0.145 |
| J4 | 0.106 → 0.086 | 2.65 → 2.16 | −0.068 / −0.027 | 0.153 → 0.135 | 0.042 → 0.050 |
| J5 | 0.057 → 0.025 | 1.42 → 0.62 | −0.011 / +0.002 | 0.074 → 0.051 | 0.033 → 0.037 |
| J6 | 0.069 → 0.048 | 1.73 → 1.20 | +0.059 / +0.007 | 0.100 → 0.085 | 0.007 → 0.086 |

**Recommendation: keep `config/robot/gravity_model.yaml`.**

- The refit is better out of sample on every joint of the 11-15 runs, but only by 0.02 to 0.05 Nm (under 0.5 mrad).
- At the show-run poses, J4 to J6 get slightly worse (J6 by 0.08 Nm).
- In the simulation it takes about 0.25 mm off the rms of the two crack traces with the friction law alone (2.89 →
  2.64 mm, leave-one-out), less than the 0.5 mm estimated in §2.6. With the observer on it gives nothing (1.59 mm
  either way): the observer absorbs a gravity error of this size.
- The old file is what the smooth run's own pre-check uses, so keeping it also keeps that check and the runner in step.

The new file stays in the repo for a later A/B. The better next refit is the gravity survey (`gravity_survey.json`),
whose holds cover the crack workspace from both sides.

### 10.4 What the operator runs

Real runs are the operator's. Of the lines below, only the third rehearsal line (friction model + observer, the
real config files) was run, on 2026-11-17: pre-flight OK for 8209 command cycles, outcome completed, no guard fault.

The first real test should be a simple trajectory at slow 2, the friction model first and the observer second, each
compared with a run as today. `trajectories/box.json` (the 15 cm box, run on 2026-10-25 with the same kd 4 gains) is
the simple one. It has no holds, so for hold offsets, follow it with a trajectory that holds. `gravity_survey.json`
holds 3 s at 20 crack-workspace poses, from both sides, but it has never been run on the arm, so rehearse it first.

**(a) Rehearsal** (simulation, real guard config, no hardware; `run-trajectory.sh` passes `DEMO_EXTRA` to the runner):

```bash
cd ~/rebot_setup
R=$HOME/Projects/rebot_crack_vision/config/robot
BASE="--gains j2=100/4,j3=80/4 --gravity-model $R/gravity_model.yaml"
DEMO_EXTRA="$BASE" ./run-trajectory.sh --rehearse trajectories/box.json 2
DEMO_EXTRA="$BASE --friction-model $R/friction_model.yaml" ./run-trajectory.sh --rehearse trajectories/box.json 2
DEMO_EXTRA="$BASE --friction-model $R/friction_model.yaml --observer $R/ff_observer.yaml" ./run-trajectory.sh --rehearse trajectories/box.json 2
```

**(b) The A/B on the arm**: the same three lines without `--rehearse`, one at a time, in this order. Go on to the
next only if the previous one completed with no guard fault and no WARNING:

```bash
DEMO_EXTRA="$BASE" ./run-trajectory.sh trajectories/box.json 2
DEMO_EXTRA="$BASE --friction-model $R/friction_model.yaml" ./run-trajectory.sh trajectories/box.json 2
DEMO_EXTRA="$BASE --friction-model $R/friction_model.yaml --observer $R/ff_observer.yaml" ./run-trajectory.sh trajectories/box.json 2
```

The smooth run can also take the flags. `scripts/crack_pipeline.sh smooth` and `smooth-sim` pass `DEMO_EXTRA` to the
runner, but a set `DEMO_EXTRA` **replaces** their default (`--gains j2=100/4,j3=80/4 --gravity-model
config/robot/gravity_model.yaml`), so it must repeat both:

```bash
cd ~/Projects/rebot_crack_vision
R=$PWD/config/robot
DEMO_EXTRA="--gains j2=100/4,j3=80/4 --gravity-model $R/gravity_model.yaml --friction-model $R/friction_model.yaml" scripts/crack_pipeline.sh smooth-sim
DEMO_EXTRA="--gains j2=100/4,j3=80/4 --gravity-model $R/gravity_model.yaml --friction-model $R/friction_model.yaml" scripts/crack_pipeline.sh smooth CASE 2
```

The smooth run keeps its own J2 gravity pre-check, because the string contains `--gravity-model`. That check always
uses `config/robot/gravity_model.yaml` and not the friction or observer terms; the runner's pre-flight checks those at
their limits. Use the smooth run only after the simple trajectory has been run both ways.

### 10.5 What to compare after the A/B

`tools/control_research/ab_compare.py RUN.csv ...` prints, per run:

- the flags it ran with;
- per joint path rms / max and hold offset (mrad);
- the gripper-frame error from the joint errors (FK of reference vs measured);
- the maximum motor temperatures from the aux file.

The expected values are the simulation's for the 11-15 crack runs (§10.2), not for `box.json`. Compare each run with
the run as today on the same trajectory.

| What | Expected if the simulation is right | Watch for |
|---|---|---|
| Hold offsets J1 to J3 | friction model: J1 about 2, J2 about 2.5, J3 about 6.5 mrad (as run in the simulation: 6.3, 10.5, 13.0); + observer: 1.5 or less | overshoot past the target (sign of the offset flips): friction over-estimated |
| Path rms per joint | J2 and J3 well below today's; J4 about halved (its flat 0.5 Nm term was 4× too high) | a 2 Hz ring on J4 or anything not settling |
| Gripper frame from joint errors | about half of today's rms with the friction model (crack traces: 6.1 → 2.9 mm), a quarter with the observer (1.6 mm) | a larger worst case than today |
| Motion during holds, observer on | none after the freeze (about 1.5 s into a hold) | any creep or hunting: stop, do not raise bw_hz |
| `t_mos` / `t_rotor` (aux file) | no rise against the run as today | J2 / J3 rising run over run: the J2 term sits at the cap for long stretches |
| Run summary | `friction_model`, `observer` with file, sha256 and the largest terms used | `law_updates` missing or 0 |

Reproduce: `run_all.sh` now ends with `make_friction_model`, `make_gravity_refit` (both written into the output
directory; the config files are not overwritten) and `runner_laws_in_twin`, about 2 minutes more.


## 11. Predicting the tracking error of a planned trace (2026-11-17)

Offline only. Nothing here touched the arm, the camera or `~/rebot_setup`. The runner, the guard and the config files are unchanged.

### 11.1 What the tool does

`tools/control_research/predict_tracking.py FILE.json --data DIR [--slow 2] [--laws a,b,c] [--window trace|cruise|all]`
takes a `crackvision.joint_trajectory/1` file and predicts the joint tracking error the arm would show.

1. **Reference.** It rebuilds the 200 Hz reference the runner sends in `--chain` mode. The code is a copy of `demo_move.py`
   `pchip_slopes`, `hermite` and `TrajPath.at` (the source lines are in the comments): a monotone cubic through the file's points,
   zero slope at both ends and at every local extremum. There is no approach and no return. The reference velocity is the
   derivative of the same cubic.
2. **Truth.** There is no log to borrow from, so the "truth" is built from the fit alone: fitted gravity at the reference pose,
   friction `f0 + mu·|gravity of the model in force|`, and viscous and inertia terms as `twin.truth` clamps them. No replayed
   residual.
3. **Simulation.** It reuses `twin.simulate` unchanged (stick-slip friction, the motor's PD law, feed-forward refreshed every
   host cycle). `make_record` builds a run record that `simulate` and `truth` accept; the logged velocity in it is zero, so
   `truth` finds no moving samples and its residual is zero. Nothing in `twin.py` was changed.
4. **Feed-forward laws.** (a) as run on 2026-11-15: gravity model + flat friction × tanh(v_ref / 0.02); (b) the runner's
   `DahlFriction` with `config/robot/friction_model.yaml`; (c) b + `SlowObserver` with `config/robot/ff_observer.yaml`. The
   runner's cap rule is applied. For (c) the whole chained segment is treated as mode "path". The observer starts at zero and
   the Dahl state starts neutral; the runner would carry both over from the segments before.
5. **Outputs.** Per joint the error time series; over a window per-joint rms and max (mrad); gripper-frame error rms and max
   (mm, `kin.tip` of reference vs simulated joints) with its height and horizontal parts; significant reversals per joint
   (hysteresis 3 mrad on the reference); peak |gravity| on J2 and J3.

`find_trace_window` finds the trace in a `seg_004`-style file. The file stores the crack length but not the sample span of the
trace, so the tool cuts the motion into pieces at the full stops (from the gripper_link speed by forward kinematics) and takes the
piece whose path length is closest to the recorded crack length. "Trace window" below is that piece, stop to stop (spec07: 10.9 to
30.3 s played, 19.4 s). "Cruise" is the part at constant speed between the 0.8 s cosine ramps (81 % of it).

Interpreter: everything ran with the system `python3` (numpy 2.4.6, scipy, matplotlib). The planner (`crackvision.crack_trace`,
`gravity_model`) also imports there with `src` on the path, so no `./env.sh` is needed for the scripts. The tests ran under
`./env.sh`. The twin needs `D.pkl` and `x_11-11.npy` (made by `run_all.sh`), passed with `--data DIR`.

Other files: `validate_predictor.py` (§11.2), `alternatives.py` (§11.3), `tests/test_predict_tracking.py` (the reference and the
reversal counter, no logged data needed). `run_all.sh` now ends with the two scripts (about 2 minutes).

**The planned tool speed on the trace is constant.** Tool-tip speed from the file by forward kinematics: on the trace stretch
(stop to stop) spec07 stays between 14.1 and 14.5 mm/s in file time, 7.2 mm/s as played at `--slow 2` (spec06: 13.9 to 14.2 mm/s). Over the
whole file (transit, approach, trace, retract) it runs from 0 to 36 mm/s, 2.5 times the trace speed. The "±60 %" figure quoted
earlier was taken over the whole file, not the trace. This document did not contain it.

### 11.2 Validation against the two real runs of 2026-11-15

`validate_predictor.py`, law (a), spec06 and spec07 `seg_004.json`, against the longest `path` block of the runner logs (aligned
at its start).

**Checks before anything else**

| Check | spec06 | spec07 |
|---|---|---|
| Max \|reference rebuilt − logged `jN_ref`\| (mrad, all six joints, at the logged cycle times, J1 + the run's `j1_offset` 0.005913) | 0.059 | 0.057 |
| Max \|law (a) feed-forward rebuilt − logged `jN_ff`\| (Nm) J2 / J3 / J4 (J1, J5, J6 exactly 0) | 0.22 / 0.12 / 0.10 | 0.21 / 0.12 / 0.10 |

The reference matches to the 0.1 mrad resolution of the log. The feed-forward differs by up to 0.2 Nm on J2 (cause not traced;
0.2 Nm / kp is 2 mrad).

**Fit used.** The shipped fit (`x_11-11.npy`) was made on all 16 runs, so it saw these two. The numbers below use a fit refitted
without spec06 and spec07 ("P3"). The shipped fit gives nearly the same (trace window gripper rms 5.40 / 5.52 mm against 5.34 / 5.48
for spec06 / spec07). Starting the joints at the logged position and using the logged cycle times changes the gripper numbers by
less than 0.1 mm, so the stuck offset at the start and the timing jitter do not matter. The 14 other runs are from the same arm and
the same two days.

**Per joint, rms in mrad, real / predicted (correlation of the two error series).**

Trace window (stop to stop):

| | J1 | J2 | J3 | J4 | J5 | J6 |
|---|---|---|---|---|---|---|
| spec06 | 2.5 / 1.8 (0.66) | 22.8 / 20.5 (0.99) | 7.6 / 7.4 (0.87) | 2.9 / 4.0 (0.22) | 1.2 / 2.4 (0.40) | 1.8 / 2.1 (0.12) |
| spec07 | 2.3 / 1.7 (0.52) | 21.9 / 20.4 (0.99) | 10.0 / 8.0 (0.77) | 2.0 / 3.8 (0.43) | 1.0 / 2.2 (−0.19) | 1.7 / 2.1 (0.13) |

Whole played segment (transit, approach, trace, retract):

| | J1 | J2 | J3 | J4 | J5 | J6 |
|---|---|---|---|---|---|---|
| spec06 | 3.9 / 3.5 (0.93) | 21.6 / 19.2 (0.99) | 6.7 / 6.2 (0.85) | 7.0 / 8.3 (0.92) | 1.4 / 2.3 (0.71) | 3.6 / 2.0 (0.86) |
| spec07 | 3.7 / 3.1 (0.91) | 20.8 / 18.8 (0.99) | 8.5 / 6.6 (0.85) | 6.7 / 8.0 (0.92) | 1.5 / 2.2 (0.59) | 3.4 / 2.0 (0.88) |

Maximum |error| in the trace window, real / predicted (mrad): J2 31.8 / 25.7 and 30.7 / 25.1; J3 13.2 / 11.8 and 15.0 / 13.1.

**Gripper frame (FK of reference vs joints), mm, real / predicted.**

| | rms | max | height rms | height mean | horizontal rms | corr of the height error |
|---|---|---|---|---|---|---|
| spec06, trace window | 5.80 / 5.34 | 9.20 / 9.62 | 5.61 / 5.17 | −2.2 / −1.0 | 1.48 / 1.31 | 0.99 |
| spec07, trace window | 6.17 / 5.48 | 11.41 / 9.93 | 5.60 / 5.19 | −0.8 / −0.9 | 2.60 / 1.75 | 0.98 |
| spec06, cruise only | 5.30 / 4.61 | 9.20 / 9.17 | 5.16 / 4.48 | | 1.24 / 1.09 | 0.98 |
| spec07, cruise only | 5.25 / 4.74 | 11.13 / 9.58 | 4.84 / 4.52 | | 2.04 / 1.41 | 0.97 |
| spec06, whole segment | 6.03 / 5.48 | 12.31 / 9.68 | 5.42 / 4.97 | −1.6 / −0.1 | 2.64 / 2.31 | 0.97 |
| spec07, whole segment | 6.17 / 5.53 | 12.69 / 10.01 | 5.34 / 4.93 | −0.4 / −0.1 | 3.09 / 2.51 | 0.97 |

**Where it is good.** J2 (the joint that makes the height error): correlation 0.99, rms 7 to 11 % low. The height error of the
gripper frame follows the real one (correlation 0.97 to 0.99) and its rms is 7 to 8 % low. Whole-segment correlations (J2 0.99,
J3 0.85, J4 0.92) are as good as or better than the earlier model-only simulation of whole runs (0.98, 0.82, 0.89).

**Where it is weak.**

- It under-predicts: gripper rms by 7 to 11 %; the gripper worst case by 13 % on the spec07 trace (9.9 against 11.4 mm), 21 % over the
  whole segments, and 5 % too high on the spec06 trace; J2's maximum by 18 to 19 %; J3's rms on spec07 by 20 %. The mean J2 and J3
  offsets are 3 to 31 % too small (J2 mean, spec06 trace: 14.2 mrad real, 9.8 predicted).
- J1, J4, J5, J6 inside the trace window are small (1 to 4 mrad rms) and the prediction does not follow their shape: correlation
  0.5 to 0.7 on J1, 0.2 to 0.4 on J4, −0.2 to 0.4 on J5, 0.1 on J6. J4 and J5 are predicted 1.4 to 2.2 times too large. These
  joints add little to the gripper-frame error, but their individual numbers must not be read as predictions.
- J6 over the whole segment: a real peak of 10 mrad that the prediction (2.8 mrad) does not have. It is not in the trace window and was not
  traced.
- Only spec06 and spec07 were checked: two traces of one crack shape, tilt 0, played forward, at about 7 mm/s. Laws (b) and (c)
  have never run on the arm, so no real number exists for them. Other tilts, the reverse direction and other speeds are
  extrapolations.

### 11.3 Alternative plans for the same crack

`alternatives.py` plans from the same `paths3d` input and the same start pose (last point of `seg_003.json`) as the real runs, with
the same end-effector file (`end_effector.handeye_20261115.yaml`, the one in force).

- **As played reproduces the file.** spec07: `plan_trace(doc, hover_m=0.045, approach_m=0.04, trace_speed=0.02, transit_speed=0.05,
  max_tilt_deg=30, min_length_m=0.01, all_paths=False, max_segments=1, smooth=5, flat=True, speed_fraction=0.6, component=0,
  q_start=<last point of seg_003>, sigma_k=2.0)`: max joint difference 9.3e-7 rad (1.0e-6 after rounding to the file's 6 places), max
  time difference 1.4e-5 s.
- **spec06** is the same call with `hover_m=0.05`, `sigma_k=3.0` and the guard floor of that day: `crack_trace.TIP_Z_MIN_M = 0.085`
  (floor 0.07 + 15 mm; today it is 0.06). That floor is what raised the hover to 0.0702 m (3 σ is 0.0552 m). Residual 8.7e-7 rad
  (1.0e-6 rounded), time 4.4e-5 s. The alternatives for spec06 use the same floor.
- **New optional arguments of `plan_trace`** (defaults give today's output exactly): `reverse=False` traces each segment from its
  other end (the trace waypoints are reversed right after `crack_segments`, before the plane fit and the smoothing), and
  `tilts=None` is the list of tilts to try in order (default: today's 0, 10, 20, 30, 40 up to `max_tilt_deg`, first feasible wins;
  `[20.0]` forces 20°; a forced tilt that cannot be followed raises `IKError` with the reason). Proof of the default: old and new
  code give bit-identical `t`, `q` and report on spec03, spec04, spec06 and spec07 (checked once against a saved copy of the old
  file), and `tests/test_crack_trace.py` reproduces the recorded spec07 trace to 2e-6 rad. `reverse` is not wired into
  `smooth_run.py`; `tilts` is, since 2026-11-18, as `smooth_run --trace-tilt DEG` (opt-in, `tilts=[DEG]`; without it
  the call is unchanged; `docs/LAB_SESSION_2026-11-18.md` job 5).
- Every variant was feasible; none failed the IK or the clearance check, and every one passes the smooth run's J2 pre-check.

Predicted gripper-frame error in the trace window (stop to stop), mm, with the fit that includes these runs. "a / b / c" are the
three laws of §11.1. Reversals are those of the reference in the trace window (hysteresis 3 mrad); the planned reference has none
on J1 and J4. Pre-check = `worst_ff_gravity` on the smooth run's pose list (cap 10 Nm; J3 is 8.2 in every row).

**spec06**

| Variant | Played (s) | Trace speed played (mm/s) | Reversals J1/J2/J3/J4 | Peak gravity J2 / J3 (Nm) | J2 pre-check (Nm) | a: rms / max | b: rms / max | c: rms / max |
|---|---|---|---|---|---|---|---|---|
| as played (tilt 0) | 36.0 | 7.3 | 0/2/5/0 | 8.19 / 6.52 | 8.72 | 5.40 / 9.25 | 1.76 / 3.18 | 1.11 / 2.14 |
| reversed (tilt 0) | 39.3 | 6.5 | 0/2/5/0 | 8.19 / 6.52 | 8.72 | 5.56 / 8.95 | 2.00 / 3.26 | 0.82 / 3.05 |
| tilt 10 | 27.6 | 9.6 | 0/2/2/0 | 6.99 / 6.85 | 7.54 | 4.33 / 7.45 | 1.15 / 2.58 | 0.74 / 2.76 |
| tilt 10 reversed | 29.8 | 8.5 | 0/2/2/0 | 6.99 / 6.85 | 7.54 | 4.23 / 7.26 | 1.62 / 3.01 | 0.70 / 2.30 |
| tilt 20 | 25.6 | 10.3 | 0/2/2/0 | 5.82 / 7.16 | 6.36 | 3.26 / 6.78 | 0.82 / 2.62 | 0.72 / 2.37 |
| tilt 20 reversed | 24.7 | 10.3 | 0/2/2/0 | 5.82 / 7.16 | 6.36 | 3.09 / 6.14 | 1.37 / 2.97 | 0.69 / 2.31 |
| tilt 30 | 25.6 | 10.2 | 0/2/2/0 | 4.72 / 7.43 | 5.23 | 2.75 / 6.52 | 0.78 / 2.15 | 0.69 / 2.77 |
| tilt 30 reversed | 24.7 | 10.2 | 0/2/2/0 | 4.72 / 7.43 | 5.23 | 2.97 / 6.04 | 1.12 / 2.79 | 0.78 / 2.93 |
| tilt 10, stretched to the as-played speed | 36.0 | 7.3 | 0/2/2/0 | 6.99 / 6.85 | 7.54 | 4.59 / 8.85 | 1.15 / 2.57 | 0.74 / 2.66 |
| tilt 20, same | 35.9 | 7.3 | 0/2/2/0 | 5.82 / 7.16 | 6.36 | 3.99 / 8.52 | 0.81 / 2.69 | 0.67 / 2.44 |
| tilt 30, same | 35.8 | 7.3 | 0/2/2/0 | 4.72 / 7.43 | 5.23 | 4.08 / 8.29 | 0.72 / 1.94 | 0.73 / 2.46 |

**spec07**

| Variant | Played (s) | Trace speed played (mm/s) | Reversals J1/J2/J3/J4 | Peak gravity J2 / J3 (Nm) | J2 pre-check (Nm) | a: rms / max | b: rms / max | c: rms / max |
|---|---|---|---|---|---|---|---|---|
| as played (tilt 0) | 35.1 | 7.4 | 0/2/4/0 | 8.17 / 6.45 | 8.71 | 5.52 / 9.41 | 1.83 / 3.36 | 1.15 / 2.66 |
| reversed (tilt 0) | 40.5 | 6.2 | 0/2/4/0 | 8.17 / 6.45 | 8.71 | 5.69 / 9.65 | 2.04 / 3.27 | 0.75 / 2.68 |
| tilt 10 | 25.9 | 10.1 | 0/2/2/0 | 6.99 / 6.76 | 7.53 | 4.45 / 7.31 | 1.23 / 2.76 | 0.76 / 3.21 |
| tilt 10 reversed | 28.9 | 8.7 | 0/2/2/0 | 6.99 / 6.76 | 7.53 | 4.06 / 7.36 | 1.63 / 3.11 | 0.77 / 2.82 |
| tilt 20 | 25.3 | 10.3 | 0/2/2/0 | 5.84 / 7.04 | 6.37 | 3.36 / 7.00 | 0.85 / 2.22 | 0.76 / 3.04 |
| tilt 20 reversed | 24.3 | 10.3 | 0/2/2/0 | 5.84 / 7.04 | 6.37 | 3.07 / 6.21 | 1.37 / 2.96 | 0.80 / 2.29 |
| tilt 30 | 25.3 | 10.2 | 0/2/2/0 | 4.77 / 7.28 | 5.28 | 2.80 / 6.78 | 0.70 / 1.79 | 0.84 / 2.88 |
| tilt 30 reversed | 24.3 | 10.2 | 0/2/2/0 | 4.76 / 7.28 | 5.28 | 2.87 / 6.02 | 1.11 / 2.66 | 0.81 / 3.04 |
| tilt 10, stretched to the as-played speed | 35.0 | 7.4 | 0/2/2/0 | 6.99 / 6.76 | 7.53 | 4.67 / 9.07 | 1.18 / 2.77 | 0.69 / 2.99 |
| tilt 20, same | 35.0 | 7.4 | 0/2/2/0 | 5.84 / 7.04 | 6.37 | 4.11 / 8.74 | 0.84 / 2.22 | 0.72 / 2.81 |
| tilt 30, same | 34.8 | 7.4 | 0/2/2/0 | 4.77 / 7.28 | 5.28 | 4.12 / 8.55 | 0.67 / 1.92 | 0.77 / 2.69 |

What the tables say:

- **Tilt is the only lever with a large effect, and only with law (a).** Forcing 30° instead of the planner's 0° takes the
  predicted trace rms from 5.40 to 2.75 mm (spec06) and 5.52 to 2.80 mm (spec07). About half of that is speed, not geometry:
  the planner slows the tilt-0 trace to keep J3 under 60 % of its speed cap (7.3 mm/s as played) and lets the tilted traces run at the full
  planned 10 mm/s as played. Time-stretching the tilted traces back to 7.3 mm/s gives 4.1 mm for tilt 30 (and for tilt 20: 4.0 and 4.1), so the geometry
  alone is worth 1.3 to 1.4 mm. Law (a) works better at higher speed because its tanh term delivers more of the friction. The
  tilted traces are also 10 s shorter (25 s against 35 s played). J2's gravity peak falls from 8.2 to 4.7 Nm and J2's rms from
  21 to 10 mrad. Why the geometry helps was not tested (J2's lighter load is the obvious candidate).
- **Direction changes little and has no consistent sign.** Reversing moves the rms by −0.4 to +0.2 mm for laws (a) and (c), and
  makes (b) worse by 0.2 to 0.55 mm. The reversed tilt-0 trace is also 3 to 5 s slower (the speed cap). J1 and J3 errors rise when
  reversed, the height error falls.
- **With laws (b) and (c) the choice matters much less.** Tilt 30 against tilt 0: (b) 1.8 to 0.7 mm, (c) 1.1 to 0.7 or 0.8 mm. Among tilts 10 to 30 the (c) numbers lie within 0.15 mm
  of each other, and tilt 10 to 30 against tilt 0 is 0.3 to 0.4 mm at best.
- **Reversals do not discriminate.** J1 and J4 have none; J2 has 2 in every variant; J3 has 4 to 5 at tilt 0 and 2 for every
  tilt. (With a 0.1 mrad threshold the logs show 7 to 9 per joint, as in the brief; that is the log's resolution.)
- **Robustness to the friction level.** Same variants with the true friction at 0.7× and 1.3× the fit
  (`alternatives.py --sensitivity`, trace rms mm, 0.7 / 1.0 / 1.3×):

| | a, tilt 0 | a, tilt 30 | a, reversed | b, tilt 0 | b, tilt 30 | c, tilt 0 | c, tilt 30 | c, reversed |
|---|---|---|---|---|---|---|---|---|
| spec06 | 4.6 / 5.4 / 7.0 | 2.2 / 2.8 / 5.3 | 3.5 / 5.6 / 8.0 | 3.1 / 1.8 / 2.7 | 2.5 / 0.8 / 3.3 | 1.8 / 1.1 / 2.7 | 1.7 / 0.7 / 0.8 | 1.3 / 0.8 / 0.9 |
| spec07 | 4.7 / 5.5 / 7.3 | 2.3 / 2.8 / 5.3 | 3.5 / 5.7 / 8.2 | 3.2 / 1.8 / 2.7 | 2.4 / 0.7 / 3.4 | 1.9 / 1.2 / 2.8 | 1.8 / 0.8 / 0.9 | 1.5 / 0.8 / 0.9 |

  With law (a) tilt 30 is better than tilt 0 at all three friction levels (by 1.7 to 2.7 mm). The direction is not: reversed is
  better at 0.7× and worse at 1.3×. With (b), tilt 30 is better at the fitted level and worse than tilt 0 at 1.3× (3.3 and 3.4 against 2.7 mm). With (c)
  it is as good at 0.7× and much better at 1.3× (0.8 against 2.7 mm). A 30 % friction mismatch moves a single variant by 1 to 2 mm, more than the
  differences between variants at the fitted level.
- **Why tilt 30 holds up under (c) at 1.3× friction.** At tilt 0, J2's extra term (friction + observer) is trimmed at the 10 Nm cap
  during about 16 % (b) and 35-36 % (c) of the segment (spec06 15.5 / 34.7 %, spec07 15.6 / 35.7 %; `alternatives.py`
  JSON, `trim`, true friction 1.0×); at tilt 30 never (J2 gravity 4.7 instead of 8.2 Nm). That is the cap of §6 item 6 and
  §10.2. A trace that stays away from the cap leaves the observer room to work; this comes from the same simulation and has not been seen on the arm.

### 11.4 Recommendation

**Do not wire a prediction-driven choice of direction or tilt into the planner now.**

- With the feed-forward as run on 2026-11-15 (law a), forcing 20 to 30° is predicted to cut the gripper-frame rms from about 5.5 to
  2.8 to 3.4 mm, about half of it through the higher trace speed the planner then allows. That is the one real gain, and it would be
  available without a predictor: it is a choice of `tilts=[30.0]` (or a flag on `smooth_run`). It also keeps J2's extra term off the 10 Nm cap, which
  the plan with tilt 0 does not. It has never been run on the arm,
  and the validation covers only tilt-0 traces at 7 mm/s, so it is a prediction in a region the two checks do not reach.
  What it does to the camera view during the trace frames, and to the hand-eye error at another tool pose, was not looked at.
- With the new laws the gain from choosing the plan is small: (b) 1.8 → 0.7 mm, (c) 1.1 → 0.7 to 0.8 mm for the best tilt, and for (c) every tilt
  and direction lies within 0.4 mm of the others. The feed-forward change itself is worth far more than any plan choice: 5.5 → 1.8
  mm (b) and → 1.1 mm (c) at the planner's own tilt-0 plan.
- The predictor is good enough to rank very different options (a against b against c; tilt 0 against tilt 30 under law a) and not
  good enough to rank options within about 0.5 mm of each other. It under-predicts by 7 to 11 %, the 30 % friction mismatch moves a
  variant by more than the spread between variants under (b) and (c), and (b) and (c) have no real run to check them against.
  A choice by predicted error between two plans that differ by 0.2 to 0.4 mm would be a coin toss.
- Sensible order: run the A/B of §10.5 for the feed-forward laws first. Then re-run `alternatives.py` with the real result in
  hand. If the real friction-model trace comes out near the predicted 1.8 mm, the predictor is confirmed where it matters and the
  remaining plan choices are worth about 1 mm at most. A real tilt-30 trace against the tilt-0 trace of the same crack (one extra
  trace, same laws) would test the one plan effect that is large.

### 11.5 Reproducing

```bash
cd /tmp/control_research            # a directory with D.pkl and x_11-11.npy (run_all.sh makes them; ~15 min)
export PYTHONPATH=$HOME/Projects/rebot_crack_vision/tools/control_research
P=$HOME/Projects/rebot_crack_vision/tools/control_research
python3 $P/predict_tracking.py $HOME/Projects/rebot_crack_vision/data/crack_trace/spec07_smooth/seg_004.json --data . --slow 2
python3 $P/validate_predictor.py --data . --json validate_predictor.json     # about 5 s
python3 $P/alternatives.py --data . --json alternatives.json --sensitivity     # about 2 min (45 s without --sensitivity)
```

Planner tests: `./env.sh python -m pytest tests/test_crack_trace.py tests/test_arm_ik.py tests/test_predict_tracking.py -q -p no:cacheprovider`.
