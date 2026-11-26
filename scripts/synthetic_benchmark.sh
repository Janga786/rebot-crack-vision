#!/usr/bin/env bash
# scripts/synthetic_benchmark.sh — the synthetic specimen benchmark as one command (a regression test).
#
#   bash scripts/synthetic_benchmark.sh            # the full set (140 frames): about 5 min to render once, 5 min to score
#   bash scripts/synthetic_benchmark.sh --quick    # the 8-frame subset: about 1 min
#   bash scripts/synthetic_benchmark.sh --update   # after an intended change: write this run's numbers as the new baseline
#
# Renders the set if it is not on disk (tools/make_synthetic_set.py: crack_01 seen by a simulated D405 at 10-30 cm,
# three tilts, three rotations, two lights, plus hard negatives), runs the crack model, the crack gate as configured
# and the 3D path stage on every frame, scores them against the specimen's exact truth
# (crackvision.specimen_eval), and compares the session's numbers with the stored baseline
# (tests/fixtures/synthetic_benchmark_{full,quick}.json). Exit 0 = no metric is worse than its limit.
# Every number is SYNTHETIC. Needs the GPU and the OpenCrack checkpoint; touches no hardware.
set -uo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$REPO" || exit 2
MODE=full; UPDATE=0; EXTRA=()
for a in "$@"; do
  case "$a" in
    --quick) MODE=quick ;;
    --update) UPDATE=1 ;;
    *) EXTRA+=("$a") ;;
  esac
done
BASE="tests/fixtures/synthetic_benchmark_${MODE}.json"
ARGS=(--no-overlays --tag regression)
[ "$MODE" = quick ] && ARGS+=(--quick)
if [ "$UPDATE" -eq 1 ]; then
  ./env.sh python tools/specimen_benchmark.py "${ARGS[@]}" --write-baseline "$BASE" "${EXTRA[@]}"
else
  [ -f "$BASE" ] || { echo "no baseline $BASE: run with --update once"; exit 2; }
  ./env.sh python tools/specimen_benchmark.py "${ARGS[@]}" --check "$BASE" "${EXTRA[@]}"
fi
