"""scripts/capture_live.py — thin CLI wrapper for `crackvision.capture_session` (dropout-safe live D405 capture).

    ./env.sh python scripts/capture_live.py --session bench1                # until Ctrl-C; http://127.0.0.1:8091
    ./env.sh python scripts/capture_live.py --session arm1 --seconds 120    # on the arm, with the runner's --state-file
    ./env.sh python scripts/capture_live.py --session dry --replay data/recordings/<session> --loop --seconds 20

Saves colour PNG + 16-bit depth PNG + a JSON sidecar per frame under data/captures/<session>/run_NNN/, survives the
camera dropping off USB (logs it, reconnects, continues the numbering) and re-checks the USB link every time.
All logic lives in src/crackvision/capture_session.py and resilient_camera.py; see docs/camera/CAPTURE_LIVE.md.
"""

from crackvision.capture_session import cli

if __name__ == "__main__":
    cli()
