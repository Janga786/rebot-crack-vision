#!/usr/bin/env bash
# scripts/handeye.sh — eye-in-hand calibration of the wrist D405 (reBot B601-DM), docs/calibration/HANDEYE_KIT.md.
#
#   board                      verify the printable board (docs/calibration/charuco_board_letter.pdf) against
#                              config/calibration/charuco_board.yaml. Nothing moves.
#   plan                       the batch trajectories of config/calibration/handeye_poses.json -> data/handeye/plan/,
#                              every one rehearsed in simulation with the real guard config at x1 and x2. Nothing moves.
#   camera-check               CAMERA, ARM OFF: connected? USB 3? frames? how many board corners in view?
#   capture SESSION [slow] [--batch-size N] [--redo p03,p07]
#                              ARM + CAMERA: for every pose still missing in data/handeye/SESSION/: the missing poses
#                              are grouped into batches (rehearsed first), and for each batch the capture waits until
#                              the camera is connected, then run-trajectory.sh plays it (you press Enter at the fold,
#                              as for any run) while the capture records image + measured joint angles at every stop.
#                              Poses missed (camera dropped, run stopped) are queued again, up to 3 rounds. Run it
#                              again with the same SESSION to resume. slow defaults to 2.
#   status SESSION             which poses are captured, with the ChArUco corner count of each
#   solve SESSION [--check-square-mm 50.0] [solver options]
#                              the transform + report + config/robot/end_effector.handeye_<UTCdate>.yaml. Nothing moves.
#   validate SESSION [slow] [--threshold-mm 3.0]
#                              ARM + CAMERA: the held-out validation poses (same capture path), then the spread of the
#                              board corners in base_link under the new transform and under the CAD one, pass/fail.
#   sim [args]                 the offline proof on synthetic data (tools/handeye_sim.py), several seeds. Nothing moves.
#   demo [--drop]              no hardware: the whole chain (plan, rehearse, capture with a synthetic camera while the
#                              arm state is replayed in real time, solve, validate); --drop pulls the synthetic
#                              camera's cable once, to show the missed poses being queued again. About 5 minutes.
#
# Every ARM step is the operator's and goes ONLY through ~/rebot_setup/run-trajectory.sh (guard pre-flight, hold at
# the fold, Enter to go, stop/off). Runner extras via DEMO_EXTRA as in crack_pipeline.sh session: unset -> the kd 4
# override "--gains j2=100/4,j3=80/4"; set without --gains -> the override is prepended; set with --gains -> as given;
# set to empty -> the stock gains. Never --ff-bias here (the bias keeps J2 moving while the camera captures).
# config/robot/end_effector.yaml is never modified.
set -uo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RUNNER="${REBOT_RUNNER:-$HOME/rebot_setup}"
PY=("$REPO/env.sh" python)
CAP=("${PY[@]}" -m crackvision.handeye_capture)
HE=("${PY[@]}" -m crackvision.handeye)
POSES=("${PY[@]}" "$REPO/tools/make_handeye_poses.py")
SIM=("${PY[@]}" "$REPO/tools/handeye_sim.py")
DATA="$REPO/data/handeye"
DEFAULT_EXTRA="--gains j2=100/4,j3=80/4"
MAX_ROUNDS=3

die() { echo "handeye: $*" >&2; exit 1; }

merge_extra() {   # the runner extras of this session (crackvision.first_run.merge_demo_extra's rule)
  if [ -z "${DEMO_EXTRA+x}" ]; then echo "$DEFAULT_EXTRA"; return; fi
  case " $DEMO_EXTRA " in
    "  "|*" --gains "*|*" --gains="*) echo "$DEMO_EXTRA" ;;
    *) echo "$DEFAULT_EXTRA $DEMO_EXTRA" ;;
  esac
}

# run_batch ROLE SESSION TRAJ SLOW [capture args...]   -> 0 = the arm run completed (missed poses are re-queued by
# the caller), 3 = the camera never connected (the arm was not started), else the runner's exit code
run_batch() {
  local role=$1 session=$2 traj=$3 slow=$4; shift 4
  local sdir="$DATA/$session" name; name=$(basename "$traj" .json)
  local ready="$sdir/logs/$name.ready" log="$sdir/logs/${name}_capture.log" cap rc rrc i
  mkdir -p "$sdir/logs" "$(dirname "$STATE")"
  rm -f "$STATE" "$ready"                       # never let the capture read an earlier run's pose
  echo "== $name: starting the capture; waiting for the camera (log $log)"
  "${CAP[@]}" run --session "$session" --role "$role" --plan "$traj" --state-file "$STATE" --ready-file "$ready" \
      "${SIMARGS[@]}" "$@" 2>>"$log" &
  cap=$!
  until [ -f "$ready" ]; do
    if ! kill -0 "$cap" 2>/dev/null; then
      wait "$cap"; rc=$?
      [ "$rc" -eq 0 ] && return 0               # every pose of this batch was already on disk
      echo "== $name: the capture stopped before the camera was ready (exit $rc): the arm was NOT started"
      return 3
    fi
    sleep 0.5
  done
  if [ "$ARM" = replay ]; then
    echo "== $name: replaying the arm state in real time (no motor)"
    "${SIM[@]}" replay-state "$traj" "$STATE" --slow "$slow"; rrc=$?
  else
    echo "== $name: the camera is ready. Starting the runner: press Enter at its prompt when the arm holds at the fold."
    DEMO_EXTRA="--state-file $STATE $EXTRA" "$RUNNER/run-trajectory.sh" "$traj" "$slow"; rrc=$?
  fi
  for i in 1 2 3 4 5 6 7 8; do kill -0 "$cap" 2>/dev/null || break; sleep 1; done   # let it see the end of the run
  kill -0 "$cap" 2>/dev/null && kill "$cap" 2>/dev/null
  wait "$cap" 2>/dev/null
  if [ "$rrc" -ne 0 ]; then
    echo "== $name: the arm run ended with exit $rrc. Stopping here; nothing else is started."
    echo "   When the cause is cleared, run the same command again: it continues with the poses still missing."
    return "$rrc"
  fi
  return 0
}

# capture_role ROLE SESSION SLOW BATCH REDO   -> 0 = every pose of ROLE is on disk
capture_role() {
  local role=$1 session=$2 slow=$3 batch=$4 redo=$5
  local sdir="$DATA/$session" round ids plan_dir traj rc prefix redo_args
  mkdir -p "$sdir/logs"
  for round in $(seq 1 "$MAX_ROUNDS"); do
    redo_args=()
    if [ -n "$redo" ] && [ "$round" -eq 1 ]; then
      ids=$redo; redo_args=(--redo)
    else
      ids=$("${CAP[@]}" -q status --session "$session" --role "$role" --ids-only) || die "status failed"
    fi
    [ -z "$ids" ] && break
    prefix="${role}_r${round}"
    plan_dir="$sdir/plan"
    echo "== round $round ($role): poses to capture: $ids"
    echo "== planning the batches and rehearsing each one in simulation (real guard config, x$slow; nothing moves)"
    DEMO_EXTRA="$REHEARSE_EXTRA" "${POSES[@]}" plan --ids "$ids" --batch-size "$batch" --out-dir "$plan_dir" \
        --prefix "$prefix" --rehearse --slows "$slow" || die "planning or rehearsal failed: nothing was run"
    for traj in "$plan_dir/${prefix}"_[0-9][0-9].json; do
      run_batch "$role" "$session" "$traj" "$slow" "${redo_args[@]}"; rc=$?
      [ "$rc" -eq 0 ] || return "$rc"
    done
  done
  "${CAP[@]}" -q status --session "$session" --role "$role"
}

parse_capture_args() {   # sets SESSION SLOW BATCH REDO REST from "$@"
  SESSION=${1:?usage: $0 $cmd SESSION [slow] [options]}; shift
  SLOW=2; BATCH=5; REDO=""; REST=()
  if [ "$#" -gt 0 ] && [[ "$1" =~ ^[0-9]+([.][0-9]+)?$ ]]; then SLOW=$1; shift; fi
  while [ "$#" -gt 0 ]; do
    case "$1" in
      --batch-size) BATCH=${2:?--batch-size N}; shift 2 ;;
      --redo) REDO=${2:?--redo p03,p07}; shift 2 ;;
      *) REST+=("$1"); shift ;;
    esac
  done
  [[ "$SESSION" =~ ^[A-Za-z0-9_.-]+$ ]] || die "SESSION may only hold letters, digits, _ . -"
}

ARM=runner; SIMARGS=(); STATE="$RUNNER/runs/arm_state.json"; EXTRA=$(merge_extra)
REHEARSE_EXTRA=$EXTRA                           # rehearsals use the gains the real run will use
cmd=${1:-}; shift || true
case "$cmd" in
  board)
    "${PY[@]}" "$REPO/tools/make_charuco_board.py" --check ;;

  plan)
    "${POSES[@]}" verify || die "the pose list no longer passes its checks (URDF, guard config or gravity model changed?)"
    echo "rehearsing with DEMO_EXTRA=\"$REHEARSE_EXTRA\" (what capture and validate will use)"
    DEMO_EXTRA="$REHEARSE_EXTRA" "${POSES[@]}" plan --rehearse "$@" \
      && DEMO_EXTRA="$REHEARSE_EXTRA" "${POSES[@]}" plan --role validation --rehearse "$@" ;;

  camera-check)
    "${CAP[@]}" -q check "$@" ;;

  capture)
    parse_capture_args "$@"
    [ "${#REST[@]}" -eq 0 ] || die "unknown option(s) for capture: ${REST[*]}"
    [ -x "$RUNNER/run-trajectory.sh" ] || die "no runner at $RUNNER/run-trajectory.sh"
    echo "hand-eye capture, session $SESSION: slow x$SLOW, batches of $BATCH, DEMO_EXTRA=\"$EXTRA\""
    case " $EXTRA " in *" --ff-bias"*) echo "WARNING: DEMO_EXTRA has --ff-bias: J2 keeps moving and the stops may never be still" ;; esac
    capture_role solve "$SESSION" "$SLOW" "$BATCH" "$REDO"; rc=$?
    if [ "$rc" -eq 0 ]; then echo "next: $0 solve $SESSION --check-square-mm <the check square you measured, mm>"
    else echo "capture not complete (exit $rc): $0 status $SESSION shows what is missing; run capture again to continue"; fi
    exit "$rc" ;;

  status)
    SESSION=${1:?usage: $0 status SESSION}
    "${CAP[@]}" -q status --session "$SESSION" --role solve; rc=$?
    [ -d "$DATA/$SESSION/validation" ] && "${CAP[@]}" -q status --session "$SESSION" --role validation
    exit "$rc" ;;

  solve)
    SESSION=${1:?usage: $0 solve SESSION [--check-square-mm X]}; shift
    "${HE[@]}" -q solve --session "$SESSION" "$@" ;;

  validate)
    parse_capture_args "$@"
    [ -f "$DATA/$SESSION/handeye_report.json" ] || die "no solve yet: $0 solve $SESSION"
    echo "hand-eye validation, session $SESSION: slow x$SLOW, DEMO_EXTRA=\"$EXTRA\""
    capture_role validation "$SESSION" "$SLOW" "$BATCH" "$REDO"; rc=$?
    [ "$rc" -eq 0 ] || { echo "validation poses not all captured (exit $rc); run validate again to continue"; exit "$rc"; }
    "${HE[@]}" -q validate --session "$SESSION" "${REST[@]}" ;;

  sim)
    "${SIM[@]}" run "$@" ;;

  demo)
    SESSION="demo_$(date -u +%Y%m%dT%H%M%SZ)"; W="$DATA/$SESSION/demo"; mkdir -p "$W"
    ARM=replay; STATE="$W/arm_state.json"; SIMARGS=(--sim "$W/sim_camera.json")
    DROP=(); [ "${1:-}" = "--drop" ] && DROP=(--drop-after-frames 150 --drop-down-s 12)
    echo "== SYNTHETIC demo, session $SESSION: no arm, no camera; every number below is synthetic"
    "${SIM[@]}" spec --out "$W/sim_camera.json" --seed 3 "${DROP[@]}" || exit 1
    capture_role solve "$SESSION" 1 5 "" || die "demo capture failed"
    "${HE[@]}" -q solve --session "$SESSION" --out-yaml "$W/end_effector.handeye_demo.yaml" || die "demo solve failed"
    capture_role validation "$SESSION" 1 5 "" || die "demo validation capture failed"
    "${HE[@]}" -q validate --session "$SESSION" || die "demo validation failed"
    "${SIM[@]}" score --session "$SESSION" --spec "$W/sim_camera.json" || die "the demo did not recover the hidden transform"
    echo "demo OK (synthetic): $DATA/$SESSION" ;;

  *) sed -n '2,36p' "$0"; exit 2 ;;
esac
