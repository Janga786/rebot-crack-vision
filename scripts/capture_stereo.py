"""scripts/capture_stereo.py — thin CLI wrapper for `crackvision.stereo_capture` (camera only, arm not involved).

    ./env.sh python scripts/capture_stereo.py --list                      # what the camera offers; run this first
    ./env.sh python scripts/capture_stereo.py --session groove_a          # auto + 4x + 8x exposure, 15 frames each
    ./env.sh python scripts/capture_stereo.py --session groove_b --bracket 2,4,8,16 --depth-units 0.00001
    ./env.sh python tools/stereo_groove_study.py --real data/captures_stereo/groove_a

Saves the left and right imager pictures and the chip's depth for a still view at several exposures, and puts the
camera's settings back. See src/crackvision/stereo_capture.py and docs/ACCURACY_2026-11-10.md.
"""

import sys

from crackvision.stereo_capture import main

if __name__ == "__main__":
    sys.exit(main())
