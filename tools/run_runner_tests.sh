#!/usr/bin/env bash
# Run the tests of the 200 Hz runner on a simulated motor bus. No arm is needed and nothing under evidence/ is changed.
#
#   bash tools/run_runner_tests.sh                     all six files, about 10 minutes on 2 CPUs
#   bash tools/run_runner_tests.sh test_chain_mode.py  one file
#
# The runner's 18 November snapshot does not include three trajectory files that its tests read. They are in the
# October snapshots, so this puts everything together in a temporary folder first.
set -euo pipefail

repo="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
snapshots="$repo/evidence/operator"
tmp="$(mktemp -d)"
trap 'rm -rf "$tmp"' EXIT

cp -r "$snapshots/rebot_setup_runner_2026-11-18" "$tmp/rebot_setup"
mkdir -p "$tmp/rebot_setup/trajectories/fancy" "$tmp/Projects"
cp "$snapshots"/rebot_setup_runner_2026-10-22/trajectories/{smoke_raise,first_guarded_run}.json \
   "$tmp/rebot_setup/trajectories/"
cp "$snapshots/rebot_setup_runner_2026-10-23/trajectories/fancy/heart.json" "$tmp/rebot_setup/trajectories/fancy/"
ln -s "$repo" "$tmp/Projects/rebot_crack_vision"     # where the tests look for this repo, under the home folder

cd "$tmp/rebot_setup"
export HOME="$tmp" PYTHONPATH="$repo/packages/arm_guard/src:$repo/src"

# Each file gets its own process. When all six share one, a test in test_trace_correction.py fails; why is not known.
status=0
for file in ${1:-test_*.py}; do
  echo "== $file"
  python -m unittest "${file%.py}" || status=1
done
exit $status
