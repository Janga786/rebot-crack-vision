#!/usr/bin/env bash
# he_auto.sh SESSION_NAME "COMMAND" — run COMMAND (an arm job) in tmux session SESSION_NAME and press the operator's
# Enter at each ">>> Holding at zero" prompt, on the operator's standing go. Never answers the J1 "type yes" question.
# Stops pressing (and exits non-zero) on any refusal / abort / fault. The operator can `tmux attach -t NAME` at any
# time and type stop + Enter, and the 24 V switch stays the e-stop.
set -uo pipefail
NAME=${1:?name}; CMD=${2:?command}; DIR=${3:-$HOME/Projects/rebot_crack_vision}
LOG=${LOGDIR:-/tmp/claude-1000/-home-boosterk1/6de7efff-a635-4062-9723-be62a8da4f21/scratchpad}/${NAME}_$(date -u +%H%M%S).log
: > "$LOG"
tmux has-session -t "$NAME" 2>/dev/null && { echo "DRIVER: tmux session $NAME already exists"; exit 3; }
tmux new-session -d -s "$NAME" -x 200 -y 50 -c "$DIR"
tmux pipe-pane -t "$NAME" -o "cat >> '$LOG'"
tmux send-keys -t "$NAME" "$CMD; rc=\$?; echo; echo \"[job exited \$rc]\"" Enter
echo "DRIVER: started '$CMD' in tmux $NAME, log $LOG"
sent=0
BAD='REFUSED|ABORT: [[]|GUARD FAULT|uncontrollable fault: |Traceback|no go within|not confirmed|^outcome: (refused|abort|fault|no_go|park|disabl|error|stop)'
bad() { grep -E "$BAD" "$LOG"; grep -E '^outcome: ' "$LOG" | grep -vE '^outcome: (completed|check_ok)'; }
while :; do
  sleep 1
  if [ -n "$(bad)" ]; then
    echo "DRIVER: STOPPED pressing: $(bad | sort -u | head -3 | tr '\n' ' ')"
    # wait for the job to finish on its own (the runner parks / holds by itself); never type anything more
    until grep -q '^\[job exited' "$LOG"; do sleep 2; done
    echo "DRIVER: $(grep '^\[job exited' "$LOG" | tail -1)"; exit 2
  fi
  if grep -q 'type yes' "$LOG" && ! grep -q 'J1 reference' "$LOG.answered" 2>/dev/null; then
    echo "DRIVER: J1 QUESTION: the operator must turn the base forward and type yes in tmux $NAME (not answered by the driver)"
    echo "J1 reference" > "$LOG.answered"
  fi
  n=$(grep -c '>>> Holding at zero. Press Enter' "$LOG")
  if [ "$n" -gt "$sent" ]; then
    sleep 1
    tmux send-keys -t "$NAME" "" Enter
    sent=$n
    echo "DRIVER: $(date -u +%H:%M:%S) Enter sent (go #$sent)"
  fi
  if grep -q '^\[job exited' "$LOG"; then
    [ -n "$(bad)" ] && continue          # an abort printed with the exit: report it through the branch above
    rc=$(grep '^\[job exited' "$LOG" | tail -1 | grep -o '[0-9]*')
    echo "DRIVER: job finished, exit $rc, $sent go(s) sent"
    exit "${rc:-1}"
  fi
done
