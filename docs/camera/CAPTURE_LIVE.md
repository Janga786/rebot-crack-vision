# capture_live: dropout-safe live capture from the D405

**Status (2026-11-04): built and tested without hardware** (a fake camera whose cable falls out, replayed real
recordings, the real crack model on the GPU). Not yet run on the real camera: see "Not yet checked on the real
camera" at the end.

On the first real crack run (2026-10-30) the D405's USB cable fell out twice while the wrist moved and the
frames were lost. `scripts/capture_live.py` assumes the camera can disconnect at any moment:

- every saved frame is on disk within a fraction of a second, and no file is ever half-written;
- when the camera drops, the tool says so, keeps retrying, and carries on **in the same run folder with the
  frame numbers continuing**;
- the USB link is printed at the start and after every reconnect, with a banner if it is USB 2.x;
- the arm's measured pose is stored with each frame when the arm runner publishes it (read-only);
- a browser preview shows the picture, the crack overlay and the connection state.

Code: `src/crackvision/capture_session.py` (the tool), `src/crackvision/resilient_camera.py`
(`ResilientCamera`, reusable by other tools). Tests: `tests/test_capture_session.py`,
`tests/test_resilient_camera.py`.

## Commands

Always from the repo root, always through `./env.sh`.

```bash
# Bench: camera on the desk. Runs until Ctrl-C, saves 5 frames a second.
./env.sh python scripts/capture_live.py --session bench1
#   then open http://127.0.0.1:8091/

# On the arm. Start this first, then run the arm the usual way with the runner publishing its pose
# (DEMO_EXTRA="--state-file $HOME/rebot_setup/runs/arm_state.json", as scripts/crack_pipeline.sh does).
# The tool only READS that file. It is the default path, so no option is needed:
./env.sh python scripts/capture_live.py --session arm1
./env.sh python scripts/capture_live.py --session arm1 --seconds 120        # stops by itself after 2 minutes

# Every frame (30 a second, about 30 MB/s) for a fixed count:
./env.sh python scripts/capture_live.py --session bench1 --all-frames --frames 300

# Dry runs with no camera: replay a recording, optionally with simulated cable dropouts
./env.sh python scripts/capture_live.py --session dry --replay data/recordings/preflight_20261030T184653Z --loop --seconds 20
./env.sh python scripts/capture_live.py --session dry --replay data/recordings/preflight_20261030T184653Z --loop --seconds 30 --replay-drop-every 120

# What would happen, nothing written:
./env.sh python scripts/capture_live.py --session bench1 --dry-run
```

Useful options (`--help` has all of them):

| Option | Meaning |
|---|---|
| `--session NAME` | `data/captures/NAME/run_NNN/`. Every invocation makes the next `run_NNN`; an earlier run is never touched. Default name: `capture_<UTC date>` |
| `--frames N` / `--seconds S` | Stop after N saved frames / after S seconds of wall time (dropouts included). Without them: Ctrl-C |
| `--save-fps F` | Frames saved per second, default 5. `--save-fps 0` or `--all-frames` saves every frame |
| `--no-overlay` | Start with the crack overlay off (the page's button turns it on) |
| `--no-model` | Do not load the crack model at all |
| `--no-preview` | No browser page (and no model) |
| `--port P` | Preview port, default 8091 (`camera.py live` uses 8090). If it is taken, the next free one up to +9 is used and printed |
| `--state-file PATH` / `--no-arm-state` | The arm runner's state file (default `~/rebot_setup/runs/arm_state.json`) / do not read it |
| `--hd`, `--width --height --fps`, `--warmup`, `--serial` | As `scripts/camera.py`. Default: `config/project.yaml` `realsense:` (848×480 @ 30, depth aligned to colour, 30 warm-up frames after every connect) |
| `--min-free-gb G` | Stop when the disk has less than this free (default 5) |
| `--fsync` | fsync every file: survives a power cut, slower |

One program at a time can hold the camera: do not run this while `camera.py` or a capturing step of
`scripts/crack_pipeline.sh` is running.

## What is written

```
data/captures/<session>/run_001/
    session.json             run id, requested streams, device, USB link, intrinsics, depth scale, every
                             connection, every dropout, counts. Rewritten (atomically) as the run goes on
    events.jsonl             append-only log, one JSON object per line: run_start, connected, connect_failed,
                             dropout, reconnected, usb2_warning, frames_skipped, write_error, run_end, ...
    color/000000_color.png   8-bit RGB, lossless
    depth/000000_depth.png   16-bit depth in device units, aligned to colour (metres = value x depth_scale_m_per_unit)
    frames/000000.json       the frame's sidecar, written last: a frame is complete when this file exists
    .tmp/                    files being written; empty after a normal end
```

- A file is written under `.tmp/` and then hard-linked to its final name. `color/`, `depth/` and `frames/` only
  ever hold complete files, and an existing file is never replaced or deleted. After a kill, `.tmp/` may hold a
  few partial files: ignore or delete them.
- `session.json` says `"status": "running"` while the tool runs. If the process is gone and it still says
  `running`, the tool was killed; the frames on disk are complete all the same.
- The run folder has the layout of a `crackvision.recording` session, so `RecordingReader`, `ReplaySource` and
  `camera.py snap --replay data/captures/<session>/run_001` read it directly.

`frames/NNNNNN.json`:

| Key | Meaning |
|---|---|
| `frame_index` | Number of the saved frame = the file name. Continues across reconnects |
| `capture_index` | Counts every frame the camera delivered in this run (saved or not) |
| `connection` | Which connection delivered it (1, 2, ...; `session.json` `connections` has each one's device, USB link and intrinsics) |
| `color_timestamp`, `depth_timestamp` (+ `_domain`) | Device time in seconds. With domain `global_time` (the real D405) it is on the host's clock |
| `color_frame_number`, `depth_frame_number` | The device's own counters (they restart after a reconnect) |
| `host_monotonic_ns` | Host monotonic clock when the frame left the camera driver |
| `host_wall_time_ns`, `host_wall_utc` | Host wall clock when the capture loop received the frame |
| `usb_type` | The USB link at that moment |
| `arm_state` | `null`, or what the runner published: `positions_rad`, `velocity_rad_s`, `segment_kind`, `wall_time_ns`, ..., plus `age_s` (how old the pose was when the frame arrived). Poses older than 0.5 s are not used (`--state-max-age`) |
| `run_id`, `session`, `run` | `bench1/run_001` |
| `extra` | Exposure, gain |

A dropout in `session.json` (`dropouts`) and in `events.jsonl`:
`{"t_utc": "...", "error": "...", "reconnected_utc": "..." or null, "down_s": 12.3 or null}`.

## The preview page

http://127.0.0.1:8091/ shows the stream with a two-line header: `LIVE` / `NO FRAMES n s` /
`CAMERA DISCONNECTED n s` / `WAITING FOR CAMERA`, the USB link, saved frames, dropouts, skipped frames, the
frame rate, the writer queue, the overlay/model state and whether the arm pose is arriving. The header bar is
black when all is well, orange on USB 2, red while there are no frames.

The **overlay** button (or `GET /toggle`, `/toggle?on=1`, `/toggle?on=0`) turns the crack overlay on and off:
accepted components red, rejected yellow (`crack_filter`, the gate of the pipeline). The model runs in its own
thread on the newest frame; capture and saving do not wait for it. `GET /status` returns the numbers as JSON.

## Console messages

| Message | Meaning | What to do |
|---|---|---|
| `camera connected: ... USB 3.2 (OK)` | Streaming; the link is USB 3 | Nothing |
| A `#####` banner: `THE D405 IS ON A USB 2.1 LINK` | The link came up as USB 2 (at the start or after a reconnect). Either it streams in a reduced mode, or it is attached and refuses 848×480@30 | Reseat the cable: camera end first, then the host end quickly and firmly. The tool re-checks by itself |
| `no camera yet ... Waiting for it` | No camera at the start. The line above says why | Plug it in; the tool connects by itself |
| `camera not available (attempt N): ...; next try in S s` | A connection attempt failed. Waits go 0.5, 1, 2, 4, 8, 8, ... s | Check the cable if it goes on |
| `NO FRAMES for N s: the camera stopped answering` | The stream stopped. librealsense needs up to about 20 s to report an unplugged camera | Wait; the next line will be a dropout |
| `camera dropout #N after M frame(s): <error>; reconnecting in 0.5 s` | The camera is gone (error text from librealsense) | Check the cable. Nothing saved is lost |
| `camera reconnected after S s (N attempt(s)), USB x` and `camera RECONNECTED: ...` | It is back, in the same run folder; the USB link was read again | Look at the USB link |
| `the camera came back with different color_intrinsics ...` | The reconnected camera reports another calibration or mode | Treat the frames of that connection separately (`connection` in each sidecar) |
| `[  35 s] LIVE \| USB 3.2 \| captured ... \| saved ... \| queue ... \| skipped ... \| dropouts ...` | Status every 5 s | `queue` should stay near 0 |
| `WRITER QUEUE FULL: N frame(s) skipped` | PNG writing is slower than the frames arrive; those frames were not saved (counted in `skipped`) | Lower `--save-fps`, raise `--workers`, check the disk |
| `WRITE ERROR: ...` | A frame could not be written (disk full, permissions). Exit code 1 at the end | Free space |
| `DISK LOW: ... stopping the capture` | Less than `--min-free-gb` free | Free space |
| `CRACK MODEL NOT AVAILABLE (...)` | No GPU or no weights. The capture goes on without the overlay | `scripts/fetch_model.py`, `nvidia-smi` |
| `the camera thread is still waiting inside librealsense` | Ctrl-C arrived while librealsense was still looking for a camera that just died. Everything captured is written and the tool exits without waiting | Nothing |
| `writing the N frame(s) still queued ... (Ctrl-C again drops them)` | Normal at the end | Wait a second |

The final summary lists the folder, frames captured/saved/skipped, every dropout with its times, USB warnings,
how many frames carry the arm pose, and `camera frame(s) never reached the capture loop` if the device's frame
counter shows gaps. Exit code 0: frames were saved and nothing failed to write (dropouts are not failures).
1: no frame saved, a write error, or the disk guard. 2: bad arguments. 3: `pyrealsense2` missing, `--replay`
folder missing, or the disk already below `--min-free-gb`.

## Limits

- **Detection delay after an unplug.** The tool asks librealsense for a frame with a 2 s timeout. After a
  physical unplug librealsense first searches for the device itself and only then raises (seen 2026-10-22:
  `Device disconnected. Failed to reconnect`), so the dropout line can come up to about 20 s after the cable
  left. The page and `NO FRAMES` say it after 1–3 s. If the cable goes back in during that window,
  librealsense resumes by itself; the tool sees the gap, logs a dropout of kind `stall` and reopens the camera
  so that the USB link is read again.
- **Warm-up after every reconnect**: 30 frames (1 s) are discarded for auto-exposure, as at the start.
- **While the crack model loads** (the first 7 s or so, until `crack model loaded` is printed) the capture loop
  misses some camera frames (most likely PyTorch's import holding Python's interpreter lock; a shorter switch
  interval made no difference). Measured 2026-11-04 with a fake
  camera serving real D405 frames at a fixed 30 a second, 20 s runs: 29 of about 595 frames missed with the
  default settings (98 frames saved at 5 a second), 30 missed with `--all-frames` (the other 565 all saved),
  none missed with `--all-frames --no-model` (595 saved). After the model has loaded no frame was missed. If
  the first seconds matter, use `--no-model`, or start the tool and wait for `crack model loaded`.
- **Arm pose timing**: the runner publishes about 20 times a second, so a pose is up to about 50 ms older than
  its frame (`arm_state.age_s`). For calibration use frames where `velocity_rad_s` is near zero.
- `--frames N` counts saved frames. `--seconds` counts wall time from the start, dropouts included.

## Not yet checked on the real camera

Tested only against fakes so far. The first real session should confirm:

1. The error text and timing of a real unplug (pull the cable on the bench once, on purpose, and watch for
   `NO FRAMES`, `camera dropout #1`, `camera RECONNECTED`).
2. That a replug is found again within a few attempts and the USB link printed is right (try one slow
   insertion: it should come back as USB 2.x with the banner).
3. `camera frame(s) never reached the capture loop` in the summary: with the model on, expect about 30 from
   the model's loading time and none after it. If the number keeps growing during a run, use `--no-model`.
