#!/usr/bin/env bash
# tools/lab_session_2026_11_20/rehearse.sh ITEM...   the 2026-11-20 session's rehearsals, in simulation only
#
# ITEM = rt:PATH_FILE:FF:SLOW     ~/rebot_setup/run-trajectory.sh --rehearse FILE SLOW with feed-forward FF
#      = ss:FF:SIM_SLOW           scripts/crack_pipeline.sh smooth-sim (P1, the crack_01 plate rendered at the
#                                 2026-11-18 spot, SIM_SPECIMEN "0.25 0.0 90"), feed-forward FF, SIM_SLOW
# FF = c1 (gravity model + friction model, as tr18_fric) | ff0 (gravity model + flat friction, as tr18_ff0b) |
#      obs (friction model + observer, as tr18_obs)
# Every rehearsal holds /tmp/lab20_rehearse.lock (two simulated runners at once collide). Output per item:
# data/lab20/rehearsals/<item>.txt, and one line per item in data/lab20/rehearsals/verdicts.tsv:
#   item  rc  outcome-line  first ABORT/REFUSED/GUARD FAULT line (or -)
# Nothing here opens the real bus.
set -u
REPO=$(cd "$(dirname "$0")/../.." && pwd)
R=$REPO/config/robot
BASE="--gains j2=100/4,j3=80/4 --gravity-model $R/gravity_model.yaml"
FR="--friction-model $R/friction_model.yaml"; OB="--observer $R/ff_observer.yaml"
SMOOTH="--hover-m 0.04 --hover-sigma-k 2 --trace-tracker shadow"
OUT=$REPO/data/lab20/rehearsals; mkdir -p "$OUT"
ff() { case $1 in c1) echo "$BASE $FR" ;; ff0) echo "$BASE" ;; obs) echo "$BASE $FR $OB" ;; *) echo "bad FF $1" >&2; exit 2 ;; esac; }
for item in "$@"; do
  IFS=: read -r kind a b c <<<"$item"
  tag=$(echo "$item" | tr ':/' '__' | sed 's/.json//')
  f=$OUT/$tag.txt
  if [ -e "$f" ]; then f=$OUT/${tag}_$(date -u +%H%M%S).txt; fi       # never overwrite an earlier rehearsal
  start=$(date -u +%FT%TZ)
  if [ "$kind" = rt ]; then
    ( cd ~/rebot_setup && flock /tmp/lab20_rehearse.lock env DEMO_EXTRA="$(ff "$b")" ./run-trajectory.sh --rehearse "$a" "$c" ) > "$f" 2>&1
    rc=$?
  elif [ "$kind" = ss ]; then
    ( cd "$REPO" && flock /tmp/lab20_rehearse.lock env SIM_SPECIMEN="0.25 0.0 90" SIM_SLOW="$b" DEMO_EXTRA="$(ff "$a")" \
        SMOOTH_ARGS="$SMOOTH" bash scripts/crack_pipeline.sh smooth-sim ) > "$f" 2>&1
    rc=$?
  else
    echo "bad item $item" >&2; continue
  fi
  oc=$(grep -m1 -oE "outcome: [a-z_]+.*" "$f" | head -c 160); [ -n "$oc" ] || oc=-
  bad=$(grep -m1 -E "ABORT: |REFUSED|GUARD FAULT|exit [1-9]" "$f" | head -c 200); [ -n "$bad" ] || bad=-
  printf '%s\t%s\t%s\t%s\t%s\t%s\n' "$item" "$rc" "$oc" "$bad" "$start" "$(basename "$f")" | tee -a "$OUT/verdicts.tsv"
done
