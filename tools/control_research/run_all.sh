#!/usr/bin/env bash
# Control-system research, 2026-11-17 (docs/motion/CONTROL_RESEARCH_2026-11-17.md).
# OFFLINE ONLY: reads the runner's logs (~/rebot_setup/runs/*.csv, *.json) and its gravity.py / URDF, and writes text and
# figures into the output directory (default /tmp/control_research). Nothing here opens the motor bus or changes the runner.
# Needs python3 with numpy, scipy, matplotlib (the system python has them). Takes about 15 minutes (+ about 2 for the
# 2026-11-17 steps at the end, which also import ~/rebot_setup/ff_laws.py read-only).
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
OUT=${1:-/tmp/control_research}
mkdir -p "$OUT"; cd "$OUT"
export PYTHONPATH="$HERE"
for s in inventory mit_law_check build_dataset fit_model friction_vs_load twin candidates kalman kalman_and_hunting run_facts gains_and_damping; do
  echo "### $s"; python3 "$HERE/$s.py" 2>&1 | tee "$s.txt"
done
python3 "$HERE/figures.py" "$OUT/figs"
# 2026-11-17 implementation (section 10): the fits behind config/robot/friction_model.yaml and
# gravity_model_2026-11-17.yaml, written HERE into $OUT (the config files are not overwritten; compare them), then the
# runner's real ff_laws.py with the real config files in the twin (+ leave-one-run-out files in $OUT/loro)
echo "### make_friction_model"; python3 "$HERE/make_friction_model.py" --out "$OUT/friction_model.yaml" 2>&1 | tee make_friction_model.txt
echo "### make_gravity_refit"; python3 "$HERE/make_gravity_refit.py" --out "$OUT/gravity_model_2026-11-17.yaml" 2>&1 | tee make_gravity_refit.txt
echo "### runner_laws_in_twin"; python3 "$HERE/runner_laws_in_twin.py" "$OUT/figs" 2>&1 | tee runner_laws_in_twin.txt
# 2026-11-17 (section 11): the tracking-error predictor, its validation against the two real runs, and the alternative plans.
# Both import crackvision from ../../src with the SYSTEM python3 (numpy, scipy), no ./env.sh needed; they read D.pkl and
# x_11-11.npy from $OUT (made above) and write nothing into the repo.
echo "### validate_predictor"; python3 "$HERE/validate_predictor.py" --data "$OUT" --json "$OUT/validate_predictor.json" 2>&1 | tee validate_predictor.txt
echo "### alternatives"; python3 "$HERE/alternatives.py" --data "$OUT" --json "$OUT/alternatives.json" --sensitivity 2>&1 | tee alternatives.txt
