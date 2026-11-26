#!/usr/bin/env bash
# scripts/crack_pipeline.sh — camera sees a crack -> the arm traces it (reBot B601-DM + wrist D405).
#
#   search-plan               the search sweep: the camera, looking straight down, visits 6 stops over the table
#                             (x 0.26/0.36, y -0.15/0/0.15, 25 cm up); rehearsed in simulation with arm_guard
#   search CASE [slow]        ARM + CAMERA: run-trajectory.sh plays the sweep; crack_trace search-capture runs the crack
#                             model at every stop and locates the crack (data/crack_trace/CASE_search/)
#   scan-plan --from-search CASE   the scan pose centred on the crack the search found
#   scan-plan [crack_trace scan-plan args]   the scan pose (camera 25 cm above the target, default table x=0.30)
#                                           -> data/crack_trace/scan.json, rehearsed in simulation with arm_guard
#   scan CASE [slow]          ARM + CAMERA: run-trajectory.sh moves the arm to the scan pose and holds it; meanwhile
#                             crack_trace capture waits for the arm to settle, captures, and runs the crack model.
#                             You press Enter at the fold like any run-trajectory.sh run. The arm returns to the fold.
#   plan CASE [plan args]     path3d -> the trace trajectory (the best accepted crack; --all-paths: every crack) +
#                             preview image, rehearsed in simulation (x1 and x2)
#   trace CASE [slow]         ARM: run-trajectory.sh plays data/crack_trace/CASE_trace.json (approach, trace, fold)
#   demo [IMAGE [X Y]]        no hardware: the whole chain with IMAGE printed 20 cm wide at (X, Y) on the table (default
#                             crack test print #1 at 0.34 -0.12): search-plan, rendered camera views, the sweep with
#                             the arm state replayed in real time (tools/replay_arm_state.py, no motor) and the model
#                             run at every stop, scan-plan --from-search, scan + capture, plan, guarded rehearsals.
#
# The first run on the powered arm (docs/motion/FIRST_CRACK_RUN.md; logic in src/crackvision/first_run.py):
#   preflight                 go/no-go at the desk: env, model, guard approval + hooks, runner sha256, camera free +
#                             D405 USB 3 + a validated capture, stale files cleaned, disk, search.json/scan.json
#                             regenerated and rehearsed x1 and x2, print PDF, crack gate on -> data/crack_trace/
#                             preflight_<UTC>.json; exit 0 only with no FAIL. Nothing moves.
#   bench [CASE]              CAMERA, ARM OFF: the print under the camera now, the crack gate, a plain-words component
#                             table + overlay + verdict (data/crack_trace/bench/CASE/). bench --live: the filtered
#                             live view (http://127.0.0.1:8090, Ctrl-C to stop) for aiming.
#   session CASE [slow]       search -> scan-plan --from-search -> scan -> plan -> preview -> trace, slow 2 and the kd 4
#                             override by default (DEMO_EXTRA set without --gains: the kd 4 gains are prepended; with
#                             --gains: used as given; empty: stock gains), a typed yes before every step, stops on any
#                             failure. Calls only the subcommands above; every arm step is run-trajectory.sh's.
#   smooth CASE [slow]        ONE run, ONE go (docs/motion/SMOOTH_RUN.md): crackvision.smooth_run drives the runner's
#                             --chain mode: search stop by stop and STOP at the first stop that sees a crack, move the
#                             camera to 15 cm above it, plan the trace from there, trace, home. Motors stay on (holding)
#                             between the steps; every step is checked by the runner + arm_guard before it plays.
#                             VIZ=1: live 3D view (Rerun): the arm, the camera + crack mask, point clouds, the plan.
#                             A CASE that already holds a run (data/crack_trace/CASE_smooth/smooth_run.json) is refused
#                             before anything starts (the run would delete it); OVERWRITE=1 replaces it.
#   smooth-sim [IMAGE [X Y]]  the same run in simulation (fake bus, real guard config, rendered camera views of IMAGE
#                             printed 15 cm wide at (X, Y)); no hardware is touched. SIM_SLOW=2: at the real slow factor.
#   depth CASE [slow]         ARM + CAMERA (docs/LAB_SESSION_2026-11-12.md job 2): one chained run, the camera straight
#                             down over the 3D-printed plate at 30/25/20 cm + two side views at 20 cm; burst + stereo
#                             bracket (+ 1280x720 at 20 cm) per held view (src/crackvision/depth_session.py).
#                             DEPTH_ARGS="--views h20,h20_a,h20_b --plate-yaw-deg 0" for the plate turned 90 deg.
#   depth-sim                 the same in simulation (simulated runner, rendered specimen); nothing is touched.
#   depth-report CASE         after a depth run, nothing moves: depth benchmark + stereo study -> REPORT.md
#   replay CASE [--start S]   after a smooth run, nothing moves: the run in the viewer from its saved data (camera with
#                             the crack mask, the plan and the fingertip drawn in, depth, 3D arm, what the camera measured)
#   archive CASE              copies the case, the runner's run files, the preflight and the guard events into
#                             evidence/operator/first-crack-run-<date>/ with sha256s and a README to fill in.
#
# Every ARM step is the operator's: it goes through ~/rebot_setup/run-trajectory.sh (guard pre-flight, hold at the
# fold, Enter to go, stop/off). Extra runner flags via DEMO_EXTRA, e.g. DEMO_EXTRA="--gains j2=100/4,j3=80/4" (split on
# spaces, unquoted: no quotes or spaces inside a value; no --ff-bias for search/scan, the capture would not settle).
# Camera mount and tool tip: the end-effector in force (config/project.yaml calibration.end_effector: the 2026-11-11 fit
# until a hand-eye result is selected); the planner hovers by max(5 cm, 3 sigma) of it.
set -uo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
RUNNER="${REBOT_RUNNER:-$HOME/rebot_setup}"
PY="$HOME/miniconda3/envs/rebot/bin/python"
CT=("$REPO/env.sh" python -m crackvision.crack_trace)
OUT="$REPO/data/crack_trace"
SCAN="$OUT/scan.json"
STATE="$RUNNER/runs/arm_state.json"

die() { echo "crack_pipeline: $*" >&2; exit 1; }
rehearse() {   # TRAJ SLOW
  local out rc
  out=$("$RUNNER/run-trajectory.sh" --rehearse "$1" "$2" 2>&1); rc=$?
  echo "$out" | grep -E "^(pre-checks|arm_guard pre-flight|outcome)|REFUS|refus|GUARD FAULT" | sed 's/^/  /'
  echo "$out" | grep -q "^outcome: completed" && [ "$rc" -eq 0 ] || { echo "  rehearsal x$2 FAILED (exit $rc)"; return 1; }
}

smooth_case_guard() {   # CASE: a real smooth run deletes data/crack_trace/CASE_smooth/ at its start (smooth_run.py)
  # 2026-11-18: refuse to reuse a case name that already holds a run, before anything starts (OVERWRITE=1 to replace)
  local d="$OUT/${1}_smooth" rec
  for rec in "$d/smooth_run.json" "$d/trace_frames/session.json"; do
    if [ -f "$rec" ] && [ "${OVERWRITE:-0}" != 1 ]; then
      echo "crack_pipeline: case '$1' already holds a run ($rec, $(date -r "$rec" '+%Y-%m-%d %H:%M')): a new run with" \
           "this name would DELETE it at its start. Nothing was started. Pick a new case name, or set OVERWRITE=1 to" \
           "replace it." >&2
      return 1
    fi
  done
  return 0
}

wait_ready() {   # PID READY_FILE LOG WHAT: the capture must have its camera and model up BEFORE the arm is started
  local pid=$1 ready=$2 log=$3 what=$4 i
  for i in $(seq 1 "${CAPTURE_READY_S:-180}"); do
    [ -f "$ready" ] && return 0
    if ! kill -0 "$pid" 2>/dev/null; then
      echo "crack_pipeline: $what ended before it was ready; the arm was NOT started. Its log ($log):" >&2
      { grep -E "ERROR|camera" "$log" || tail -5 "$log"; } | tail -4 | cut -c1-300 | sed 's/^/  /' >&2
      return 1
    fi
    sleep 1
  done
  echo "crack_pipeline: $what was not ready after ${CAPTURE_READY_S:-180} s; the arm was NOT started (log $log)" >&2
  kill "$pid" 2>/dev/null
  return 1
}

cmd=${1:-}; shift || true
case "$cmd" in
  search-plan)
    "${CT[@]}" search-plan --out "$OUT/search.json" "$@" || die "search-plan failed"
    echo "rehearsal (simulation, real guard config):"
    rehearse "$OUT/search.json" 1 && rehearse "$OUT/search.json" 2 || exit 1 ;;

  search)
    CASE=${1:?usage: search CASE [slow]}; SLOW=${2:-1}
    [ -f "$OUT/search.json" ] || die "no $OUT/search.json: run search-plan first"
    mkdir -p "$RUNNER/runs" "$OUT"; rm -f "$STATE"
    READY="$OUT/${CASE}_search.ready"; rm -f "$READY"
    "${CT[@]}" -q search-capture --case "$CASE" --search "$OUT/search.json" --state-file "$STATE" \
        --ready-file "$READY" > "$OUT/${CASE}_search.log" 2>&1 &
    cap=$!
    echo "search-capture starting in the background: camera + crack model (log $OUT/${CASE}_search.log)"
    wait_ready "$cap" "$READY" "$OUT/${CASE}_search.log" "search-capture" || { wait "$cap" 2>/dev/null; exit 3; }
    echo "search-capture ready (camera streaming, model loaded)"
    DEMO_EXTRA="--state-file $STATE ${DEMO_EXTRA:-}" "$RUNNER/run-trajectory.sh" "$OUT/search.json" "$SLOW"
    rrc=$?
    if kill -0 "$cap" 2>/dev/null; then sleep 3; kill "$cap" 2>/dev/null; fi
    wait "$cap"; crc=$?
    grep -E "^stop|^search" "$OUT/${CASE}_search.log"
    grep -E "camera (dropout|reconnected|usb2_warning)|skipped" "$OUT/${CASE}_search.log" | sed 's/^/  /'
    [ "$rrc" -eq 0 ] || echo "the arm run ended with exit $rrc"
    [ "$crc" -eq 0 ] || echo "search exit $crc (see the log)"
    # a failed arm run fails the step even when the capture succeeded (the arm run's code first)
    [ "$rrc" -eq 0 ] && [ "$crc" -eq 0 ] && echo "next: $0 scan-plan --from-search $CASE"
    exit $(( rrc ? rrc : crc )) ;;

  scan-plan)
    "${CT[@]}" scan-plan --out "$SCAN" "$@" || die "scan-plan failed"
    echo "rehearsal (simulation, real guard config):"; rehearse "$SCAN" 1 && rehearse "$SCAN" 2 || exit 1 ;;

  scan)
    CASE=${1:?usage: scan CASE [slow]}; SLOW=${2:-1}
    [ -f "$SCAN" ] || die "no $SCAN: run scan-plan first"
    mkdir -p "$RUNNER/runs" "$OUT"; rm -f "$STATE"   # never let the capture read an earlier run's pose
    READY="$OUT/${CASE}_capture.ready"; rm -f "$READY"
    "${CT[@]}" -q capture --case "$CASE" --scan "$SCAN" --state-file "$STATE" --ready-file "$READY" \
        > "$OUT/${CASE}_capture.log" 2>&1 &
    cap=$!
    echo "capture starting in the background: camera + crack model (log $OUT/${CASE}_capture.log)"
    wait_ready "$cap" "$READY" "$OUT/${CASE}_capture.log" "capture" || { wait "$cap" 2>/dev/null; exit 3; }
    echo "capture ready (camera streaming, model loaded)"
    DEMO_EXTRA="--state-file $STATE ${DEMO_EXTRA:-}" "$RUNNER/run-trajectory.sh" "$SCAN" "$SLOW"
    rrc=$?
    if kill -0 "$cap" 2>/dev/null; then sleep 2; kill "$cap" 2>/dev/null; fi
    wait "$cap"; crc=$?
    cat "$OUT/${CASE}_capture.log" | grep -vE "^\s*$" | tail -5
    [ "$rrc" -eq 0 ] || echo "the arm run ended with exit $rrc"
    [ "$crc" -eq 0 ] || echo "capture exit $crc (see the log)"
    # a failed arm run fails the step even when the capture succeeded (the arm run's code first)
    [ "$rrc" -eq 0 ] && [ "$crc" -eq 0 ] && echo "next: $0 plan $CASE"
    exit $(( rrc ? rrc : crc )) ;;

  plan)
    CASE=${1:?usage: plan CASE [plan args]}; shift
    "${CT[@]}" plan --case "$CASE" "$@" || die "plan failed"
    echo "rehearsal (simulation, real guard config):"
    rehearse "$OUT/${CASE}_trace.json" 1 && rehearse "$OUT/${CASE}_trace.json" 2 || exit 1
    echo "look at the preview, then: $0 trace $CASE 2" ;;

  trace)
    CASE=${1:?usage: trace CASE [slow]}; SLOW=${2:-1}
    T="$OUT/${CASE}_trace.json"; [ -f "$T" ] || die "no $T: run plan first"
    "$RUNNER/run-trajectory.sh" "$T" "$SLOW" ;;

  demo)
    IMAGE=${1:-$REPO/data/crack_targets/images/01_crack.jpg}
    PRINT_AT=(${2:-0.34} ${3:--0.12} 0.0)       # where the print lies on the table (off-centre on purpose)
    LIKE=$(ls -d "$REPO"/data/recordings/*/ 2>/dev/null | head -1)
    [ -f "$IMAGE" ] || die "no image $IMAGE"; [ -n "$LIKE" ] || die "no D405 recording under data/recordings (intrinsics)"
    CASE="demo_$(date -u +%Y%m%dT%H%M%SZ)"; W="$OUT/$CASE"; mkdir -p "$W"
    REPLAY=("$REPO/env.sh" python "$REPO/tools/replay_arm_state.py")
    echo "== 1. search sweep, print hidden at ${PRINT_AT[*]}"
    "${CT[@]}" search-plan --out "$W/search.json" || exit 1
    rehearse "$W/search.json" 1 || exit 1
    "${CT[@]}" make-replay --image "$IMAGE" --search "$W/search.json" --print-center "${PRINT_AT[@]}" --like "$LIKE" \
        --out "$W/search_replay" | tail -1
    echo "== 2. the sweep, played in real time (arm state replayed, no motor) while search-capture runs the model"
    "${CT[@]}" -q search-capture --case "${CASE}_s" --search "$W/search.json" --state-file "$W/arm_state.json" \
        --replay "$W/search_replay" --timeout-s 120 > "$W/search.log" 2>&1 &
    cap=$!; sleep 14
    "${REPLAY[@]}" "$W/search.json" "$W/arm_state.json" --lead-s 1
    wait "$cap"; crc=$?; grep -E "^stop|^search" "$W/search.log" | sed 's/^/  /'
    [ "$crc" -eq 0 ] || die "search failed (exit $crc): $W/search.log"
    echo "== 3. scan pose centred on what the search found"
    "${CT[@]}" scan-plan --from-search "${CASE}_s" --out "$W/scan.json" || exit 1
    rehearse "$W/scan.json" 1 || exit 1
    "${CT[@]}" make-replay --image "$IMAGE" --scan "$W/scan.json" --print-center "${PRINT_AT[@]}" --like "$LIKE" \
        --out "$W/replay" | tail -1
    echo "== 4. the scan, played in real time + capture + crack model"
    rm -f "$W/arm_state.json"
    "${CT[@]}" -q capture --case "$CASE" --scan "$W/scan.json" --state-file "$W/arm_state.json" --replay "$W/replay" \
        --timeout-s 120 > "$W/capture.log" 2>&1 &
    cap=$!; sleep 12
    "${REPLAY[@]}" "$W/scan.json" "$W/arm_state.json" --lead-s 1
    wait "$cap"; crc=$?; grep -vE "^\s*$" "$W/capture.log" | tail -3 | sed 's/^/  /'
    [ "$crc" -eq 0 ] || die "capture failed (exit $crc): $W/capture.log"
    echo "== 5. plan + rehearse"; "$0" plan "$CASE" || exit 1
    echo "demo OK: trajectory $OUT/${CASE}_trace.json, preview $OUT/${CASE}_trace_preview.png" ;;

  preflight|bench|session|archive)
    "$REPO/env.sh" python -m crackvision.first_run "$cmd" "$@" ;;

  smooth|smooth-sim)
    if [ "$cmd" = smooth ]; then
      CASE=${1:?usage: smooth CASE [slow]}; SLOW=${2:-2}; SIMARGS=()
      smooth_case_guard "$CASE" || exit 2
    else
      # SIM_SLOW=2: rehearse at the real run's slow factor (default 1, as before); the runner's segment checks and
      # the observer's holds then take as long as on the arm (2026-11-18)
      IMAGE=${1:-$REPO/data/crack_targets/images/01_crack.jpg}; SLOW=${SIM_SLOW:-1}
      LIKE=$(ls -d "$REPO"/data/recordings/*/ 2>/dev/null | head -1)
      [ -f "$IMAGE" ] && [ -n "$LIKE" ] || die "smooth-sim needs an image and a D405 recording under data/recordings"
      CASE="smoothsim_$(date -u +%Y%m%dT%H%M%SZ)"
      SIMARGS=(--sim-image "$IMAGE" --sim-print-center "${2:-0.33}" "${3:--0.02}" 0.0 --sim-like "$LIKE")
      # SIM_SPECIMEN="X Y YAW_DEG": render the 3D-printed plate there instead of the photo (fiducials + groove)
      [ -n "${SIM_SPECIMEN:-}" ] && SIMARGS=(--sim-specimen $SIM_SPECIMEN)
    fi
    STAMP=$(date -u +%Y%m%dT%H%M%SZ)
    RUNS="$RUNNER/runs"; [ "$cmd" = smooth-sim ] && RUNS="$RUNNER/runs_sim"
    CHAIN="$RUNS/chain_${CASE}_$STAMP"; SSTATE="$RUNS/arm_state_${CASE}.json"; FIRST="$OUT/${CASE}_first.json"
    mkdir -p "$RUNS" "$OUT"; rm -f "$SSTATE"
    READY="$OUT/${CASE}_smooth.ready"; LOGF="$OUT/${CASE}_smooth.log"; rm -f "$READY"
    # the runner's 200 Hz loop must always get a core: the orchestrator (model, path3d, viewer) runs niced, with
    # fewer math threads (2026-11-11: a 40.8 ms loop gap while it planned, limit 50 ms)
    GCHECK=""   # smooth_run's J2 pre-check mirrors the runner's --gravity-model check: only when the runner gets it
    if [ -n "${DEMO_EXTRA+x}" ]; then case " $DEMO_EXTRA " in *" --gravity-model "*) ;; *) GCHECK="--no-gravity-check" ;; esac; fi
    OMP_NUM_THREADS=4 MKL_NUM_THREADS=4 OPENBLAS_NUM_THREADS=4 nice -n 10 \
    "$REPO/env.sh" python -m crackvision.smooth_run $GCHECK --case "$CASE" --chain-dir "$CHAIN" --state-file "$SSTATE"         --first "$FIRST" --ready-file "$READY" "${SIMARGS[@]}" ${VIZ:+--viz} ${SMOOTH_ARGS:-} > "$LOGF" 2>&1 &
    orch=$!
    echo "smooth $CASE: camera + crack model starting (log $LOGF)"
    wait_ready "$orch" "$READY" "$LOGF" "smooth_run" || { wait "$orch" 2>/dev/null; exit 3; }
    tail -n +1 -f "$LOGF" --pid="$orch" 2>/dev/null | grep --line-buffered -E "^\[|^    (crack filter|  #)" &
    tailpid=$!
    EXTRA="--chain $CHAIN --chain-wait 120 --state-file $SSTATE"
    if [ "$cmd" = smooth ]; then
      # one Enter at the fold starts everything; stop + Enter / Ctrl-C = park to the fold; the 24 V switch = e-stop
      DEMO_EXTRA="$EXTRA ${DEMO_EXTRA---gains j2=100/4,j3=80/4 --gravity-model $REPO/config/robot/gravity_model.yaml}" "$RUNNER/run-trajectory.sh" "$FIRST" "$SLOW"
      rrc=$?
    else
      SIMGO=$(mktemp -u /tmp/smooth_go.XXXXXX)
      (cd "$RUNNER" && env -u PYTHONPATH "$PY" -u demo_move.py --simulate --guard-sim --operator-go "smooth-sim" \
          --trajectory "$FIRST" --slow "$SLOW" --wait-go "$SIMGO" --sim-auto-go 2 $EXTRA \
          ${DEMO_EXTRA---gains j2=100/4,j3=80/4 --gravity-model $REPO/config/robot/gravity_model.yaml} > "$OUT/${CASE}_runner_sim.log" 2>&1)
      rrc=$?; rm -f "$SIMGO"
      grep -E "^(pre-checks|arm_guard pre-flight|chain:|outcome|ABORT|REFUS)|GUARD FAULT" "$OUT/${CASE}_runner_sim.log" \
        | sed 's/^/  runner: /'
    fi
    if kill -0 "$orch" 2>/dev/null; then sleep 3; kill "$orch" 2>/dev/null; fi
    wait "$orch"; orc=$?; sleep 0.3; kill "$tailpid" 2>/dev/null
    echo "smooth $CASE: arm run exit $rrc, smooth_run exit $orc; record $OUT/${CASE}_smooth/smooth_run.json"
    [ -f "$OUT/${CASE}_smooth/trace_preview.png" ] && echo "  trace preview $OUT/${CASE}_smooth/trace_preview.png"
    exit $(( rrc ? rrc : orc )) ;;
  depth|depth-sim)
    # the depth test on the 3D-printed plate (src/crackvision/depth_session.py, docs/LAB_SESSION_2026-11-12.md):
    # one chained run like `smooth`, the camera straight down over the plate at 30/25/20 cm + two side views at 20 cm;
    # burst + stereo bracket (+ 1280x720 at 20 cm) at every held view; then `depth-report CASE` (nothing moves)
    if [ "$cmd" = depth ]; then
      CASE=${1:?usage: depth CASE [slow]}; SLOW=${2:-2}; SIMARGS=()
    else
      CASE="depthsim_$(date -u +%Y%m%dT%H%M%SZ)"; SLOW=1; SIMARGS=(--sim)
    fi
    STAMP=$(date -u +%Y%m%dT%H%M%SZ)
    RUNS="$RUNNER/runs"; [ "$cmd" = depth-sim ] && RUNS="$RUNNER/runs_sim"
    CHAIN="$RUNS/chain_${CASE}_$STAMP"; SSTATE="$RUNS/arm_state_${CASE}.json"; FIRST="$REPO/data/depth_session/${CASE}_first.json"
    mkdir -p "$RUNS" "$REPO/data/depth_session"; rm -f "$SSTATE"
    READY="$REPO/data/depth_session/${CASE}.ready"; LOGF="$REPO/data/depth_session/${CASE}.log"; rm -f "$READY"
    OMP_NUM_THREADS=4 MKL_NUM_THREADS=4 OPENBLAS_NUM_THREADS=4 nice -n 10 \
    "$REPO/env.sh" python -m crackvision.depth_session run --case "$CASE" --chain-dir "$CHAIN" --state-file "$SSTATE" \
        --first "$FIRST" --ready-file "$READY" "${SIMARGS[@]}" ${DEPTH_ARGS:-} > "$LOGF" 2>&1 &
    orch=$!
    echo "depth $CASE: planning + camera check (log $LOGF)"
    wait_ready "$orch" "$READY" "$LOGF" "depth_session" || { wait "$orch" 2>/dev/null; exit 3; }
    tail -n +1 -f "$LOGF" --pid="$orch" 2>/dev/null | grep --line-buffered -E "^\[|WARNING|ERROR" &
    tailpid=$!
    EXTRA="--chain $CHAIN --chain-wait 120 --state-file $SSTATE"
    if [ "$cmd" = depth ]; then
      DEMO_EXTRA="$EXTRA ${DEMO_EXTRA---gains j2=100/4,j3=80/4 --gravity-model $REPO/config/robot/gravity_model.yaml}" "$RUNNER/run-trajectory.sh" "$FIRST" "$SLOW"
      rrc=$?
    else
      SIMGO=$(mktemp -u /tmp/depth_go.XXXXXX)
      (cd "$RUNNER" && env -u PYTHONPATH "$PY" -u demo_move.py --simulate --guard-sim --operator-go "depth-sim" \
          --trajectory "$FIRST" --slow "$SLOW" --wait-go "$SIMGO" --sim-auto-go 2 $EXTRA \
          ${DEMO_EXTRA---gains j2=100/4,j3=80/4 --gravity-model $REPO/config/robot/gravity_model.yaml} > "$REPO/data/depth_session/${CASE}_runner_sim.log" 2>&1)
      rrc=$?; rm -f "$SIMGO"
      grep -E "^(pre-checks|arm_guard pre-flight|chain:|outcome|ABORT|REFUS)|GUARD FAULT" "$REPO/data/depth_session/${CASE}_runner_sim.log" \
        | sed 's/^/  runner: /'
    fi
    if kill -0 "$orch" 2>/dev/null; then sleep 3; kill "$orch" 2>/dev/null; fi
    wait "$orch"; orc=$?; sleep 0.3; kill "$tailpid" 2>/dev/null
    echo "depth $CASE: arm run exit $rrc, depth_session exit $orc; record $REPO/data/depth_session/$CASE/depth_session.json"
    [ "$rrc" -eq 0 ] && [ "$orc" -eq 0 ] && echo "next (nothing moves): $0 depth-report $CASE"
    exit $(( rrc ? rrc : orc )) ;;

  depth-report)
    CASE=${1:?usage: depth-report CASE}
    "$REPO/env.sh" python -m crackvision.depth_session report --case "$CASE" ;;

  replay)
    CASE=${1:?usage: replay CASE [--start SECONDS]}; shift
    [ -f "$REPO/data/crack_trace/${CASE}_smooth/trace_accuracy.json" ] || \
      "$REPO/env.sh" python "$REPO/tools/trace_accuracy.py" --case "$CASE" || true
    "$REPO/env.sh" python "$REPO/tools/replay_run.py" --case "$CASE" --open "$@" ;;

  *) sed -n "2,$(( $(grep -n '^set -uo' "$0" | cut -d: -f1) - 1 ))p" "$0"; exit 2 ;;
esac
