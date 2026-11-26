#!/usr/bin/env bash
# tools/lab_session_2026_11_20/drive.sh — the 2026-11-20 session's run driver: the 2026-11-18 procedure (each run
# typed into a tmux session, the Enter at the fold sent only after the startup lines were checked; the operator at the
# arm with stop + Enter in that tmux session and the 24 V switch), one step per call. Nothing here starts on its own.
#
#   drive.sh temps            READ-ONLY motor status + temperatures (~/rebot_setup/p1_registers.py; refuses while a
#                             runner holds the bus); cool-down gate: GO only if every rotor <= COOL_START_C (29 C)
#   drive.sh start N          types run N of data/lab20/schedule.json into tmux session lab20 and waits until the
#                             arm HOLDS at the fold (or the command ends); prints the startup lines and the checks
#   drive.sh go N             sends the Enter (an empty line) to lab20, only if run N is holding and its checks passed
#   drive.sh finish N         waits for run N's command to end, saves the terminal log and the runner's live log under
#                             data/lab20/driver_logs/, runs after_run.py (verdict GO / STOP)
#   drive.sh stop             types stop + Enter into lab20 (park to the fold, switch off)
set -u
REPO=$(cd "$(dirname "$0")/../.." && pwd)
S=lab20
SCHED=$REPO/data/lab20/schedule.json
DL=$REPO/data/lab20/driver_logs
COOL_START_C=${COOL_START_C:-42}   # 2026-11-21 after run 21: stop line 50 C (firmware cutoff 100 C); P2/P3 rose J2-J4 <= 6 C
mkdir -p "$DL"
R=$REPO/config/robot
BASE="--gains j2=100/4,j3=80/4 --gravity-model $R/gravity_model.yaml"
FR="--friction-model $R/friction_model.yaml"; OB="--observer $R/ff_observer.yaml"
SMOOTH="--hover-m 0.04 --hover-sigma-k 2 --trace-tracker shadow"
SHA_FR=7ac47a76ce5e; SHA_OB=83aa9a8e84d2; SHA_GM=d75f6c9e5f96

field() { python3 -c "import json,sys; r=json.load(open('$SCHED'))['runs'][$1-1]; print(r['$2'])"; }
busy() { pgrep -af "python[0-9.]* .*demo_move.py" | grep -v -- "--simulate" | grep -q demo_move; }   # a real runner (rehearsals use --simulate and the fake bus)

cmd_for() {   # N -> the command line typed into tmux
  local n=$1 case path ff slow ex
  case=$(field "$n" case); path=$(field "$n" path); ff=$(field "$n" ff); slow=$(field "$n" slow)
  case $ff in fric) ex="$BASE $FR" ;; obs) ex="$BASE $FR $OB" ;; ff0) ex="" ;; esac
  if [ "$path" = p1 ]; then
    if [ "$ff" = ff0 ]; then pre="env -u DEMO_EXTRA"; else pre="env DEMO_EXTRA=\"$ex\""; fi
    echo "cd $REPO && $pre SMOOTH_ARGS=\"$SMOOTH\" bash scripts/crack_pipeline.sh smooth $case $slow 2>&1 | tee $DL/$case.term.log; echo LAB20_DONE $case rc=\${PIPESTATUS[0]}"
  else
    [ "$ff" = ff0 ] && ex="$BASE"     # a trajectory run's default has no gravity model: ff0 = BASE (as box.json A/B)
    echo "cd ~/rebot_setup && env DEMO_EXTRA=\"$ex\" ./run-trajectory.sh $REPO/data/lab20/cases/$case.json $slow 2>&1 | tee $DL/$case.term.log; echo LAB20_DONE $case rc=\${PIPESTATUS[0]}"
  fi
}

checks() {   # N: the startup lines of the run's terminal log
  local n=$1 case ff f ok=1
  case=$(field "$n" case); ff=$(field "$n" ff); f=$DL/$case.term.log
  grep -E "gravity model for this run|friction model for this run|observer for this run|pre-checks OK|arm_guard pre-flight|WARNING|REFUSED|ABORT|GUARD FAULT|HOLDING|Holding at zero|already holds a run" "$f" | cut -c1-220
  grep -q "gravity model for this run.*$SHA_GM" "$f" || { echo "CHECK: gravity model line with sha $SHA_GM missing"; ok=0; }
  if [ "$ff" = ff0 ]; then
    grep -q "friction model for this run" "$f" && { echo "CHECK: friction model on for an ff0 run"; ok=0; }
  else
    grep -q "friction model for this run.*$SHA_FR" "$f" || { echo "CHECK: friction model line with sha $SHA_FR missing"; ok=0; }
  fi
  if [ "$ff" = obs ]; then
    grep -q "observer for this run.*$SHA_OB" "$f" || { echo "CHECK: observer line with sha $SHA_OB missing"; ok=0; }
  else
    grep -q "observer for this run" "$f" && { echo "CHECK: observer on for a non-obs run"; ok=0; }
  fi
  grep -q "arm_guard pre-flight OK" "$f" || { echo "CHECK: no 'arm_guard pre-flight OK'"; ok=0; }
  grep -qE "WARNING|REFUSED|GUARD FAULT|ABORT: " "$f" && { echo "CHECK: WARNING / REFUSED / FAULT / ABORT line"; ok=0; }
  grep -q "Holding at zero" "$f" || { echo "CHECK: not holding at zero"; ok=0; }
  [ $ok = 1 ] && echo "CHECKS PASS ($case)" || echo "CHECKS FAIL ($case): do not send the Enter"
  [ $ok = 1 ]
}

case ${1:-} in
  temps)
    busy && { echo "a runner is running: no read now"; exit 2; }
    # 2026-11-21: before a P1 run the gate is 1 C lower (P1 warms J3 by 7-8 C; 29 + 8 = 37 = the stop line). The next
    # run = the lowest-numbered run without a terminal log that is not in skipped_runs.json.
    nextp=$(python3 -c "
import json, os
r = json.load(open('$SCHED'))['runs']
sk = json.load(open('$REPO/data/lab20/skipped_runs.json'))
for x in r:
    if str(x['n']) in sk or os.path.exists('$DL/' + x['case'] + '.term.log'):
        continue
    print(x['path']); break
" 2>/dev/null)
    # P1 (2026-11-21, runs 0-14): per-joint start gates so each joint's largest P1 rise keeps >= 2 C under 37 C:
    # J3 rose 8 (run 12: 28 -> 36) -> 27; J2 rose 7 -> 28; J4 rose 3 -> 29 (= the normal gate)
    G2=$COOL_START_C; G3=$COOL_START_C; G4=$COOL_START_C
    if [ "$nextp" = p1 ] && [ -z "${COOL_START_FORCE:-}" ]; then G2=40; G3=40; G4=44; fi
    # Block D (2026-11-21): ~4 min at a loaded pose, longer than any run so far, rise unknown -> start J2/J3 <= 38 C
    case "$nextp" in d_*) [ -z "${COOL_START_FORCE:-}" ] && { G2=38; G3=36; G4=42; } ;; esac   # P1 rose J2/J3 <= 8, J4 <= 4 C (stop 50)
    out=$(cd ~/rebot_setup && timeout 60 env -u PYTHONPATH ~/miniconda3/envs/rebot/bin/python p1_registers.py 2>&1)
    stamp=$(date -u +%Y%m%dT%H%M%SZ); echo "$out" > "$DL/temps_$stamp.txt"; echo "$out" | tail -8
    # the gate applies to the joints that warm in a run (J2-J4: +3..+8 C); J1, J5-J7 rose <= 1 C in every run and
    # rest at the room/electronics level (28-29 C on 2026-11-21): their gate is 35 C (stop line 37). 2026-11-21 run 14.
    # a gate below the arm's resting level can never pass (run 15, 2026-11-21: J3 had cooled to 28 C = J1 / J7): each
    # J2-J4 gate is at least the resting level = the coolest rotor of J1, J5, J6, J7 (they do not warm in a run)
    rest=$(echo "$out" | awk '/^j[1567] /{v=$(NF-2)+0; if (m=="" || v<m) m=v} END{print m}')
    for g in G2 G3 G4; do [ -n "$rest" ] && [ "${!g}" -lt "$rest" ] && printf -v $g '%s' "$rest"; done
    echo "$out" | awk -v g2="$G2" -v g3="$G3" -v g4="$G4" -v other=48 '/^j[1-7] /{n++; tr=$(NF-2); l=other; if ($1=="j2") l=g2; if ($1=="j3") l=g3; if ($1=="j4") l=g4; if (tr+0 > l) hot=hot" "$1" "tr} END{
      if (n<7) {print "TEMPS: only " n "/7 motors answered"; exit 3}
      if (hot!="") {print "COOL-DOWN: rotor above the gate (J2 " g2 ", J3 " g3 ", J4 " g4 ", others " other " C):" hot; exit 1} print "TEMPS GO (rotor J2 <= " g2 ", J3 <= " g3 ", J4 <= " g4 ", others <= " other " C)"}' ;;
  start)
    n=${2:?N}; case=$(field "$n" case)
    skip=$(python3 -c "import json; print(json.load(open('$REPO/data/lab20/skipped_runs.json')).get('$n',''))" 2>/dev/null)
    [ -n "$skip" ] && { echo "run $n is SKIPPED (data/lab20/skipped_runs.json): $skip"; exit 3; }
    busy && { echo "a runner is still running: not starting $case"; exit 2; }
    tmux has-session -t $S 2>/dev/null || { echo "no tmux session $S (create it: tmux new -d -s $S -x 220 -y 50)"; exit 2; }
    [ -e "$DL/$case.term.log" ] && { echo "$DL/$case.term.log exists: run $n was started before; never reuse a case"; exit 2; }
    echo "run $n: $case"; c=$(cmd_for "$n"); echo "  $c"
    tmux send-keys -t $S "$c" Enter
    for i in $(seq 1 600); do      # up to 10 min (camera + model start for P1, the J1 question, zeroing)
      sleep 1
      grep -q "Holding at zero" "$DL/$case.term.log" 2>/dev/null && break
      tmux capture-pane -p -t $S | grep -qE "LAB20_DONE $case rc=[0-9]" && break
    done
    checks "$n" ;;
  go)
    n=${2:?N}; case=$(field "$n" case)
    checks "$n" >/dev/null || { checks "$n"; exit 1; }
    tmux send-keys -t $S "" Enter; echo "Enter sent for $case" ;;
  finish)
    n=${2:?N}; case=$(field "$n" case)
    until tmux capture-pane -p -S -200 -t $S | grep -qE "LAB20_DONE $case rc=[0-9]"; do sleep 2; done
    tmux capture-pane -p -S -3000 -t $S > "$DL/$case.pane.txt"
    cp ~/rebot_setup/runs/trajectory_live.log "$DL/$case.runner_live.log" 2>/dev/null
    tmux capture-pane -p -S -200 -t $S | grep -E "LAB20_DONE $case rc=[0-9]"
    python3 "$REPO/tools/lab_session_2026_11_20/after_run.py" "$case" --json "$DL/$case.after.json" ;;
  stop)
    tmux send-keys -t $S "stop" Enter; echo "stop sent" ;;
  *) sed -n 2,16p "$0"; exit 2 ;;
esac
