# arm_guard

A last check on every command my Python code sends to the arm's motors. It uses only the standard library. Where it is
installed it loads when Python starts, so a planner, the vendor's own software or a quick script goes through the same
rules.

It has run in front of the motors since 22 October 2026.

## What it does

The guard replaces the send methods of the motor library, `motorbridge`. For each command it reads the motor's latest
feedback and checks these rules:

| Rule | A command is refused if | Code |
|---|---|---|
| R1 | a number in it is not finite | [`core.py`](src/arm_guard/core.py#L131-L187) |
| R2 | the target is outside the joint's range | same function |
| R3 | the target is more than 0.15 rad from the measured position (gripper 0.3) | same function |
| R4 | the joint could not stop before its limit at that speed | [`stop_speed`](src/arm_guard/core.py#L98-L107) |
| R5 | the stiffness or the torque is over its cap | same function as R1 |
| R6 | the commanded pose would enter a keep-out zone: table, base column, upper arm | [`check_pose`](src/arm_guard/core.py#L248-L255) |
| R7 | the motor reports a fault, or its position, speed or torque is past its stop level, or its feedback is older than 0.25 s | [`check_state`](src/arm_guard/core.py#L110-L128) |
| S1 | at the first enable, a joint is not near its folded position | [`startup_check`](src/arm_guard/core.py#L190-L218) |

Two values are lowered instead of refused: a damping gain over its cap, and the speed limit in position mode.

After a refusal the guard latches. From then on it replaces each command with one that holds that motor where it was
([`runtime.py`](src/arm_guard/runtime.py#L289-L328)). It stays latched until someone resets it with a written reason.
The latch is kept in memory: a restarted program starts unlatched and repeats the startup check.

It also refuses velocity mode, a second program on the same bus, any library method it does not know
([`patch.py`](src/arm_guard/patch.py)), and motor settings writes. Two kinds of write pass: the vendor's loop gains
within set ranges, and any made inside `config_writes()` while that motor is off.

## What it does not do

- It does not cover code that goes around Python's `motorbridge` classes: the library's C functions called directly,
  and its command-line tools `ws_gateway` and `motor_cli`.
- It cannot help if the computer dies. The motors keep their last command, because their own timeout is off.
- Its limits are only as good as its numbers. The joint ranges are the vendor's, and the keep-out zones are rough
  shapes. Neither has been measured on this arm.
- It has a gap between threads. The lock is released just before the command is sent
  ([`patch.py`](src/arm_guard/patch.py#L91-L100)), so a command that passed could still go out while another thread trips
  the guard. The 200 Hz program sends from one thread.

The only hardware stop is the 24 V switch.

## Tests

```bash
pip install pytest==9.1.1
python -m pytest -q packages/arm_guard/tests     # from the top of the repo
```

201 passed, 1 skipped (it needs the real `motorbridge`). They cover each rule, 180,000 random and hostile commands, a
simulated arm driven by a planner that sends garbage, and a replay of the 34 logs of the October tuning runs.

The random tests alone would miss two rules: with R7 or the latch switched off they still pass. The ordinary tests
catch both. No test sends from two threads at once.

## Files

| File | What it holds |
|---|---|
| [`core.py`](src/arm_guard/core.py) | The rules, as functions with no state |
| [`runtime.py`](src/arm_guard/runtime.py) | Which motor is which joint, how old the feedback is, the latch and the hold |
| [`patch.py`](src/arm_guard/patch.py) | The replaced `motorbridge` methods |
| [`config.py`](src/arm_guard/config.py) | Loads the limits and checks that the file is the approved one |
| [`kinematics.py`](src/arm_guard/kinematics.py) | Where each link is, for the keep-out check |
| [`autoload.py`](src/arm_guard/autoload.py) | Loads the guard with `motorbridge` |
| [`vendor_patches/`](vendor_patches) | The change that makes the vendor's ROS driver require the guard |

The limits are in [`config/robot/arm_guard.toml`](../../config/robot/arm_guard.toml). The full description, with how to
install it and how to reset it, is in [`docs/motion/ARM_GUARD.md`](../../docs/motion/ARM_GUARD.md).
