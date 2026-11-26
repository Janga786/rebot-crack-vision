#!/usr/bin/env bash
# scripts/lab_session.sh check — every no-motion check of docs/LAB_SESSION_2026-11-12.md, in order, one GO / NO-GO.
#
# Nothing here moves the arm or opens the motor bus: the board PDF, the hand-eye pose list against today's URDF /
# guard / gravity model, the depth-session views, the camera (connected, USB 3, lit), and crack_pipeline.sh preflight
# (which re-plans and rehearses the step-by-step files in simulation). About 6 minutes.
#
#   bash scripts/lab_session.sh check          # all of it
#   bash scripts/lab_session.sh check --quick  # without the preflight's rehearsals
#   bash scripts/lab_session.sh check --sims   # + the three jobs rehearsed end to end in simulation (~10 min more)
#   bash scripts/lab_session.sh after handeye|depth|smooth CASE   # after a real run: runner log summary + analysis
set -uo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PY=("$REPO/env.sh" python)
cmd=${1:-}; shift || true
if [ "$cmd" = after ]; then
  # after a real run, nothing moves: what the arm did (runner log) + the job's own analysis
  KIND=${1:?usage: $0 after handeye|depth|smooth CASE}; CASE=${2:?usage: $0 after $KIND CASE}
  echo "== the arm (newest runner log for $CASE)"
  "${PY[@]}" "$REPO/tools/arm_run_summary.py" --case "$CASE" --json "$REPO/data/arm_run_summary_${CASE}.json" || true
  case "$KIND" in
    handeye) echo "== hand-eye session $CASE"; bash "$REPO/scripts/handeye.sh" status "$CASE" ;;
    depth)   echo "== depth session $CASE"; bash "$REPO/scripts/crack_pipeline.sh" depth-report "$CASE" | tail -40 ;;
    smooth)  echo "== trace accuracy (camera only)"; "${PY[@]}" "$REPO/tools/trace_accuracy.py" --case "$CASE" ;;
    *) echo "unknown kind $KIND"; exit 2 ;;
  esac
  exit 0
fi
[ "$cmd" = check ] || { sed -n '2,12p' "$0"; exit 2; }
QUICK=0; SIMS=0
for a in "$@"; do case "$a" in --quick) QUICK=1 ;; --sims) SIMS=1 ;; esac; done

declare -a NAMES RESULTS
row() { NAMES+=("$1"); RESULTS+=("$2"); printf '  %-34s %s\n' "$1" "$2"; }

echo "lab session check $(date -u +%Y-%m-%dT%H:%M:%SZ) (nothing moves)"

out=$(bash "$REPO/scripts/handeye.sh" board 2>&1); rc=$?
[ $rc -eq 0 ] && row "hand-eye board PDF" "PASS  $(echo "$out" | tail -1 | cut -c1-90)" || row "hand-eye board PDF" "FAIL  $(echo "$out" | tail -1 | cut -c1-90)"

out=$("${PY[@]}" "$REPO/tools/make_handeye_poses.py" verify 2>&1); rc=$?
[ $rc -eq 0 ] && row "hand-eye poses (verify)" "PASS  $(echo "$out" | tail -1)" || row "hand-eye poses (verify)" "FAIL  $(echo "$out" | tail -2 | tr '\n' ' ' | cut -c1-120)"

out=$("${PY[@]}" -m crackvision.depth_session plan 2>&1); rc=$?
[ $rc -eq 0 ] && row "depth session views (x 0.25)" "PASS  $(echo "$out" | grep -c '^h') views reachable, min gripper z $(echo "$out" | grep -o 'min gripper z [0-9.]*' | awk '{print $4}' | sort -n | head -1) m" \
             || row "depth session views (x 0.25)" "FAIL  $(echo "$out" | tail -1 | cut -c1-110)"

out=$("${PY[@]}" - <<'EOF' 2>&1
import logging, sys, numpy as np
from crackvision.config import load_config
from crackvision import crack_trace as ct, depth_session as ds
cfg = load_config()
cam = ct.open_live_camera(cfg, ds.stream_args(False), logging.getLogger("lab_session"))
if cam is None:
    print("FAIL  the D405 could not be opened"); sys.exit(1)
try:
    info = cam.session_info or {}
    fr = ct.read_burst(cam, 10)
finally:
    cam.close()
usb = str(info.get("device", {}).get("usb_type", "?"))
if len(fr) < 10:
    print(f"FAIL  only {len(fr)} frames"); sys.exit(1)
grey = float(np.median([np.median(f.color_rgb) for f in fr]))
dexp = [f.extra.get("depth_exposure_us") for f in fr if f.extra.get("depth_exposure_us")]
dgain = [f.extra.get("depth_gain") for f in fr if f.extra.get("depth_gain")]
msg = f"USB {usb}, median grey {grey:.0f}, exposure {np.median(dexp) if dexp else '?'} us, gain {np.median(dgain) if dgain else '?'}"
if not usb.startswith("3"):
    print("FAIL  " + msg + ": not USB 3, reseat"); sys.exit(1)
if grey < 40 or (dgain and np.median(dgain) > 120):
    print("WARN  " + msg + ": the scene is dark (the D405 has no projector): lights on"); sys.exit(0)
print("PASS  " + msg)
EOF
); rc=$?
row "camera (USB 3, lit)" "$(echo "$out" | grep -E '^(PASS|WARN|FAIL)' | tail -1 | cut -c1-110)"

if [ $QUICK -eq 0 ]; then
  out=$(bash "$REPO/scripts/crack_pipeline.sh" preflight 2>&1); rc=$?
  verdict=$(echo "$out" | grep -E '^(GO|NO-GO)' | tail -1 | cut -c1-100)
  [ $rc -eq 0 ] && row "crack_pipeline.sh preflight" "PASS  $verdict" || row "crack_pipeline.sh preflight" "FAIL  $verdict (see data/crack_trace/preflight_*.json)"
fi

if [ $SIMS -eq 1 ]; then      # the three jobs rehearsed end to end in simulation (~10 min; no arm, no camera)
  out=$(bash "$REPO/scripts/handeye.sh" demo 2>&1); rc=$?
  [ $rc -eq 0 ] && row "sim: hand-eye chain (demo)" "PASS  $(echo "$out" | grep 'SYNTHETIC check' | cut -c1-90)" \
               || row "sim: hand-eye chain (demo)" "FAIL  $(echo "$out" | tail -1 | cut -c1-100)"
  out=$(bash "$REPO/scripts/crack_pipeline.sh" depth-sim 2>&1); rc=$?
  [ $rc -eq 0 ] && row "sim: depth session" "PASS  $(echo "$out" | grep -c ' done ') views, runner $(echo "$out" | grep -o 'outcome: [a-z]*' | tail -1)" \
               || row "sim: depth session" "FAIL  $(echo "$out" | grep -E 'ERROR|exit' | tail -1 | cut -c1-100)"
  out=$(SIM_SPECIMEN="0.25 0.0 90" bash "$REPO/scripts/crack_pipeline.sh" smooth-sim 2>&1); rc=$?
  [ $rc -eq 0 ] && row "sim: smooth run on the plate" "PASS  $(echo "$out" | grep -o 'tracing the crack  length_mm=[0-9]*' | tail -1), $(echo "$out" | grep -o 'outcome: [a-z]*' | tail -1)" \
               || row "sim: smooth run on the plate" "FAIL  $(echo "$out" | grep -E 'refused|ERROR|exit' | tail -1 | cut -c1-100)"
fi

nfail=0; nwarn=0
for r in "${RESULTS[@]}"; do case "$r" in FAIL*) nfail=$((nfail+1));; WARN*) nwarn=$((nwarn+1));; esac; done
echo
if [ $nfail -eq 0 ]; then echo "GO: no FAIL, $nwarn WARN. Next: docs/LAB_SESSION_2026-11-12.md job 1 (every arm step is the operator's)."
else echo "NO-GO: $nfail FAIL, $nwarn WARN: fix those first."; exit 1; fi
