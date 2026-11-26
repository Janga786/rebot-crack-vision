#!/usr/bin/env bash
# tools/lab_session_2026_11_20/session_loop.sh FROM TO — runs FROM..TO of data/lab20/schedule.json one at a time, each
# exactly as drive.sh does it by hand (the operator's go for this range was given in chat):
#   1. temps (read-only; waits while any rotor > 29 C, re-reading every 30 s (2026-11-21 run 19: was 120 s); any other temps failure = STOP)
#   2. start (types the run into tmux lab20, waits for the hold at the fold, checks the startup lines)
#   3. go (the Enter, only if those checks passed; otherwise `stop` is typed: park + off)
#   4. finish (logs + after_run.py verdict)
# It STOPS (exit 1) at the first failed check, refused start, or STOP verdict and never starts the next run then.
# A run listed in data/lab20/skipped_runs.json is logged and passed over. A file STOP_LOOP next to this session's
# driver logs (data/lab20/driver_logs/STOP_LOOP) stops the loop before the next run. One line per event on stdout.
set -u
D=$(cd "$(dirname "$0")" && pwd)
REPO=$(cd "$D/../.." && pwd)
DRIVE=$D/drive.sh
SKIP=$REPO/data/lab20/skipped_runs.json
STOPF=$REPO/data/lab20/driver_logs/STOP_LOOP
for n in $(seq "$1" "$2"); do
  [ -e "$STOPF" ] && { echo "LOOP STOPPED before run $n: $STOPF exists"; exit 1; }
  if python3 -c "import json,sys; sys.exit(0 if '$n' in json.load(open('$SKIP')) else 1)" 2>/dev/null; then
    echo "run $n: SKIPPED (data/lab20/skipped_runs.json)"; continue
  fi
  while :; do
    t=$("$DRIVE" temps 2>&1); rc=$?
    [ $rc -eq 0 ] && break
    if [ $rc -eq 1 ]; then echo "run $n: $(echo "$t" | tail -1); waiting 30 s"; sleep 30; continue; fi
    echo "STOP before run $n: temperature read failed: $(echo "$t" | tail -1)"; exit 1
  done
  echo "run $n: $(echo "$t" | tail -1 | cut -c1-80); starting"
  s=$("$DRIVE" start "$n" 2>&1); src=$?
  echo "$s" | grep -E "^run $n:|CHECKS" | sed "s/^/  /"
  if [ $src -ne 0 ]; then
    echo "STOP at run $n: start/check failed (exit $src)"; echo "$s" | tail -8 | sed 's/^/    /'
    if tmux capture-pane -p -t lab20 | grep -q "Holding at zero"; then "$DRIVE" stop; echo "  stop typed (park + off)"; fi
    exit 1
  fi
  "$DRIVE" go "$n" | sed 's/^/  /' || { echo "STOP at run $n: go refused"; "$DRIVE" stop; exit 1; }
  f=$("$DRIVE" finish "$n" 2>&1); frc=$?
  echo "$f" | grep -E "LAB20_DONE|outcome|loop gap|max \|ref|temperatures|segment_checks|trace_frames|crack_centre|VERDICT" | sed 's/^/  /' | cut -c1-260
  [ $frc -eq 0 ] || { echo "STOP after run $n: after_run verdict not GO"; exit 1; }
done
echo "LOOP DONE: runs $1-$2"
