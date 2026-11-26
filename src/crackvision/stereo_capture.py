"""crackvision.stereo_capture — the D405's left and right images with the chip's depth, over an exposure bracket.

What crackvision.stereo needs and the normal capture (colour + depth, auto-exposure) does not save:
  - both imagers' rectified 8-bit images ("Infrared 1" = left, "Infrared 2" = right; on the D405 they are
    visible-light images, the name is historical) together with the depth frame of the same instant;
  - the same still view at several fixed exposures: the surface is exposed correctly at one, the inside of a groove
    only at a much longer one where the surface is saturated;
  - a burst at each exposure, so the images can be averaged.

One capture is a folder:
    session.json                       schema crackvision.stereo_capture/1: device, intrinsics of the left imager,
                                       baseline, depth scale, the options as read back, one entry per set
    auto/                              auto-exposure: left_000.png right_000.png depth_000.png ...
    exp_x4/ exp_x8/ ...                fixed exposure = the auto set's exposure times the factor (gain as set)
tools/stereo_groove_study.py --real <folder> reads it.

The camera's settings are put back when the capture ends, however it ends: auto-exposure on, and exposure, gain and
depth unit as found. `--list` prints what this camera offers (stream profiles and option ranges) without capturing;
run it once first: whether Y8 left + right + Z16 stream together on the D405 was not confirmed from the documents
(docs/ACCURACY_2026-11-10.md), so the first run on the camera is the test.

`pyrealsense2` is imported lazily and can be injected (tests use a fake). Camera only: nothing here touches the arm.
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import numpy as np

SCHEMA = "crackvision.stereo_capture/1"
OPTIONS = ("enable_auto_exposure", "exposure", "gain", "depth_units", "visual_preset", "hdr_enabled")


class StereoCaptureError(RuntimeError):
    pass


def _import_rs() -> Any:
    import pyrealsense2 as rs
    return rs


def _info(dev: Any, rs: Any, key: str) -> str | None:
    try:
        k = getattr(rs.camera_info, key)
        return str(dev.get_info(k)) if dev.supports(k) else None
    except Exception:  # noqa: BLE001
        return None


def find_device(rs: Any, serial: str | None = None) -> Any:
    devices = list(rs.context().query_devices())
    if serial:
        devices = [d for d in devices if _info(d, rs, "serial_number") == serial]
    if not devices:
        raise StereoCaptureError("no RealSense camera found" + (f" with serial {serial}" if serial else "")
                                 + ": is the D405 plugged into a USB 3 port (`lsusb` should list an Intel RealSense device)?")
    return devices[0]


def describe(rs: Any, serial: str | None = None) -> dict:
    """Stream profiles and option ranges of the camera's stereo module (nothing is started)."""
    dev = find_device(rs, serial)
    sensor = dev.first_depth_sensor()
    profiles = []
    for p in sensor.get_stream_profiles():
        try:
            v = p.as_video_stream_profile()
            profiles.append({"stream": str(p.stream_type()).split(".")[-1], "index": int(p.stream_index()),
                             "format": str(p.format()).split(".")[-1], "width": int(v.width()), "height": int(v.height()),
                             "fps": int(p.fps())})
        except Exception:  # noqa: BLE001 — a non-video profile
            continue
    options = {}
    for name in OPTIONS:
        opt = getattr(rs.option, name, None)
        if opt is None or not sensor.supports(opt):
            continue
        r = sensor.get_option_range(opt)
        options[name] = {"value": float(sensor.get_option(opt)), "min": float(r.min), "max": float(r.max),
                         "step": float(r.step), "default": float(r.default)}
    return {"name": _info(dev, rs, "name"), "serial": _info(dev, rs, "serial_number"),
            "firmware": _info(dev, rs, "firmware_version"), "usb": _info(dev, rs, "usb_type_descriptor"),
            "profiles": profiles, "options": options}


def _get(sensor: Any, rs: Any, name: str) -> float | None:
    opt = getattr(rs.option, name, None)
    try:
        return float(sensor.get_option(opt)) if opt is not None and sensor.supports(opt) else None
    except Exception:  # noqa: BLE001
        return None


def _set(sensor: Any, rs: Any, name: str, value: float) -> float | None:
    """Set an option, clamped to its range; returns the value read back (None if the camera has no such option)."""
    opt = getattr(rs.option, name, None)
    if opt is None or not sensor.supports(opt):
        return None
    r = sensor.get_option_range(opt)
    v = min(max(float(value), float(r.min)), float(r.max))
    if float(r.step) > 0:
        v = float(r.min) + round((v - float(r.min)) / float(r.step)) * float(r.step)
    sensor.set_option(opt, v)
    return float(sensor.get_option(opt))


def _actual_exposure(frame: Any, rs: Any) -> float | None:
    try:
        k = rs.frame_metadata_value.actual_exposure
        return float(frame.get_frame_metadata(k)) if frame.supports_frame_metadata(k) else None
    except Exception:  # noqa: BLE001
        return None


def _write_png(path: Path, arr: np.ndarray) -> None:
    from PIL import Image
    if arr.dtype == np.uint16:
        from crackvision.recording import _write_depth_png
        _write_depth_png(arr, path, 1)
    else:
        Image.fromarray(arr).save(path, compress_level=1)


def capture(out_dir: Path, *, rs: Any = None, serial: str | None = None, width: int = 848, height: int = 480, fps: int = 30,
            frames: int = 15, bracket: tuple[float, ...] = (4.0, 8.0), gain: float | None = None,
            depth_units: float | None = None, warmup: int = 30, settle: int = 10, timeout_ms: int = 5000,
            log=print, sleep=time.sleep) -> dict:
    """Capture the auto-exposure set and one fixed-exposure set per bracket factor into out_dir. Returns session.json's
    content. Raises StereoCaptureError if the camera or a stream is missing; settings are restored either way."""
    rs = rs or _import_rs()
    dev = find_device(rs, serial)
    sn = _info(dev, rs, "serial_number")
    pipeline, config = rs.pipeline(), rs.config()
    if sn:
        config.enable_device(sn)
    config.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
    config.enable_stream(rs.stream.infrared, 1, width, height, rs.format.y8, fps)
    config.enable_stream(rs.stream.infrared, 2, width, height, rs.format.y8, fps)
    try:
        profile = pipeline.start(config)
    except Exception as exc:  # noqa: BLE001
        raise StereoCaptureError(f"the camera refused depth + left + right at {width}x{height}@{fps}: {type(exc).__name__}: "
                                 f"{exc}. Run with --list to see what it offers.") from exc
    sensor = profile.get_device().first_depth_sensor()
    before = {name: _get(sensor, rs, name) for name in OPTIONS}
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    sets: list[dict] = []
    post_restore_ok = None
    try:
        if depth_units is not None:
            log(f"depth unit {before['depth_units']} -> {_set(sensor, rs, 'depth_units', depth_units)} m")
        scale = float(sensor.get_depth_scale())
        left_p = profile.get_stream(rs.stream.infrared, 1).as_video_stream_profile()
        right_p = profile.get_stream(rs.stream.infrared, 2).as_video_stream_profile()
        i = left_p.get_intrinsics()
        intr = {"width": int(i.width), "height": int(i.height), "fx": float(i.fx), "fy": float(i.fy), "ppx": float(i.ppx),
                "ppy": float(i.ppy), "model": str(i.model).split(".")[-1], "coeffs": [float(c) for c in i.coeffs]}
        baseline = abs(float(left_p.get_extrinsics_to(right_p).translation[0]))
        if not 0.005 < baseline < 0.2:
            raise StereoCaptureError(f"left-to-right baseline reads {baseline} m: not a stereo pair")

        def grab(name: str, n: int, discard: int, want_exposure: float | None) -> dict:
            d = out_dir / name
            d.mkdir(exist_ok=True)
            waited = 0
            while waited < discard + 30:                       # until the new exposure is in the frames
                fs = pipeline.wait_for_frames(timeout_ms)
                waited += 1
                act = _actual_exposure(fs.get_infrared_frame(1), rs)
                if waited >= discard and (want_exposure is None or act is None or abs(act - want_exposure) <= 0.05 * want_exposure + 1):
                    break
            exposures, medians = [], []
            for k in range(n):
                fs = pipeline.wait_for_frames(timeout_ms)
                l, r, dp = fs.get_infrared_frame(1), fs.get_infrared_frame(2), fs.get_depth_frame()
                if not l or not r or not dp:
                    raise StereoCaptureError(f"set {name}, frame {k}: the frameset lacks left, right or depth")
                la = np.asanyarray(l.get_data()).copy()
                _write_png(d / f"left_{k:03d}.png", la)
                _write_png(d / f"right_{k:03d}.png", np.asanyarray(r.get_data()).copy())
                _write_png(d / f"depth_{k:03d}.png", np.asanyarray(dp.get_data()).astype(np.uint16))
                exposures.append(_actual_exposure(l, rs))
                medians.append(float(np.median(la)))
            known = [e for e in exposures if e is not None]
            return {"name": name, "frames": n, "exposure_us": float(np.median(known)) if known else _get(sensor, rs, "exposure"),
                    "exposure_from": "frame metadata" if known else "option", "gain": _get(sensor, rs, "gain"),
                    "auto_exposure": bool(_get(sensor, rs, "enable_auto_exposure")),
                    "left_median_grey": round(float(np.median(medians)), 1),
                    "left_saturated_fraction": round(float((la >= 250).mean()), 4)}

        # librealsense #12815 (D405, FW 5.15.1, Python): writing enable_auto_exposure=1 while AE was already on froze
        # the colour stream until a power cycle; the maintainers' fix was not to write it. Write only when it is off.
        if _get(sensor, rs, "enable_auto_exposure") != 1.0:
            _set(sensor, rs, "enable_auto_exposure", 1)
            log("auto-exposure was off: switched on for the 'auto' set")
        auto = grab("auto", frames, warmup, None)
        sets.append(auto)
        log(f"auto: exposure {auto['exposure_us']} us, gain {auto['gain']}, median grey {auto['left_median_grey']}")
        base = auto["exposure_us"]
        if bracket and not base:
            raise StereoCaptureError("the camera did not report its auto exposure; cannot scale a bracket from it")
        for f in bracket:
            _set(sensor, rs, "enable_auto_exposure", 0)
            if gain is not None:
                _set(sensor, rs, "gain", gain)
            got = _set(sensor, rs, "exposure", base * f)
            if got is None:
                raise StereoCaptureError("the camera has no manual exposure option")
            if got > 1e6 / fps:
                log(f"exposure {got:.0f} us is longer than a frame at {fps} fps: the camera will slow down for this set")
            s = grab(f"exp_x{f:g}", frames, settle, got)
            s["factor"], s["exposure_requested_us"] = float(f), float(got)
            sets.append(s)
            log(f"x{f:g}: exposure {s['exposure_us']} us, median grey {s['left_median_grey']}, "
                f"saturated {100 * s['left_saturated_fraction']:.1f} %")
    finally:
        restored, restore_errors = {}, {}
        try:
            # each option on its own (2026-11-12 review: one failed write used to skip the rest and leave the camera
            # on manual exposure at 8x); auto-exposure last, and back ON if it was on or its state was unknown
            for name in ("exposure", "gain", "depth_units"):
                try:
                    if before.get(name) is not None and _get(sensor, rs, name) != before[name]:
                        restored[name] = _set(sensor, rs, name, before[name])
                except Exception as exc:  # noqa: BLE001
                    restore_errors[name] = f"{type(exc).__name__}: {exc}"
            want_ae = before.get("enable_auto_exposure")
            want_ae = 1.0 if want_ae is None else want_ae
            for _attempt in range(2):
                try:
                    if _get(sensor, rs, "enable_auto_exposure") != want_ae:
                        restored["enable_auto_exposure"] = _set(sensor, rs, "enable_auto_exposure", want_ae)
                    restore_errors.pop("enable_auto_exposure", None)
                    break
                except Exception as exc:  # noqa: BLE001
                    restore_errors["enable_auto_exposure"] = f"{type(exc).__name__}: {exc}"
            if restore_errors:
                log(f"WARNING: could not put back {sorted(restore_errors)}: {restore_errors}")
            try:            # the stream must still deliver after the restore (#12815's freeze shows up here, not later)
                pipeline.wait_for_frames(timeout_ms)
                post_restore_ok = True
            except Exception:  # noqa: BLE001
                post_restore_ok = False
                log("WARNING: no frame after the settings were put back: the camera may need a power cycle")
        finally:
            pipeline.stop()
    doc = {"schema": SCHEMA, "utc": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
           "device": {"name": _info(dev, rs, "name"), "serial": sn, "firmware": _info(dev, rs, "firmware_version"),
                      "usb": _info(dev, rs, "usb_type_descriptor")},
           "width": width, "height": height, "fps": fps, "intrinsics": intr, "baseline_m": baseline,
           "depth_scale": scale, "options_before": before, "options_restored": restored,
           "options_after": {name: _get(sensor, rs, name) for name in OPTIONS}, "post_restore_frame_ok": post_restore_ok,
           "restore_errors": restore_errors,
           "sets": sets}
    (out_dir / "session.json").write_text(json.dumps(doc, indent=1) + "\n")
    return doc


def ensure_auto_exposure(rs: Any = None, serial: str | None = None, log=print) -> dict:
    """Auto-exposure back ON on the D405's depth sensor (which also drives its colour) if it is off: a sensor option
    only, no stream is started. For a capture that ended with the camera on manual exposure (2026-11-12 review)."""
    rs = rs or _import_rs()
    sensor = find_device(rs, serial).first_depth_sensor()
    before = _get(sensor, rs, "enable_auto_exposure")
    after = before
    if before is not None and before != 1.0:
        after = _set(sensor, rs, "enable_auto_exposure", 1)
        log(f"auto-exposure was off after the capture: switched back on ({after})")
    return {"before": before, "after": after}


def main(argv: list[str] | None = None, rs: Any = None) -> int:
    p = argparse.ArgumentParser(description="Left/right images + depth from the D405 over an exposure bracket.")
    p.add_argument("--session", default=None, help="name: saved under data/captures_stereo/<name>/")
    p.add_argument("--out", type=Path, default=None, help="folder (instead of --session)")
    p.add_argument("--list", action="store_true", help="print the camera's stream profiles and option ranges, then exit")
    p.add_argument("--serial", default=None)
    p.add_argument("--hd", action="store_true", help="1280x720 (default 848x480)")
    p.add_argument("--fps", type=int, default=30)
    p.add_argument("--frames", type=int, default=15, help="frames per exposure")
    p.add_argument("--bracket", default="4,8", help="exposure factors relative to auto-exposure (\"\" = auto only)")
    p.add_argument("--gain", type=float, default=None, help="gain for the fixed-exposure sets (default: as the camera has it)")
    p.add_argument("--depth-units", type=float, default=None, metavar="M",
                   help="depth unit in metres for this capture (e.g. 0.00001); restored afterwards")
    args = p.parse_args(argv)
    try:
        rs = rs or _import_rs()
        if args.list:
            print(json.dumps(describe(rs, args.serial), indent=1))
            return 0
        if not (args.session or args.out):
            p.error("--session NAME or --out DIR (or --list)")
        root = Path(__file__).resolve().parents[2]
        out = args.out or root / "data" / "captures_stereo" / args.session
        if out.exists() and any(out.iterdir()):
            print(f"capture_stereo: {out} exists and is not empty; pick another name", file=sys.stderr)
            return 2
        w, h = (1280, 720) if args.hd else (848, 480)
        bracket = tuple(float(x) for x in args.bracket.split(",") if x.strip())
        doc = capture(out, rs=rs, serial=args.serial, width=w, height=h, fps=args.fps, frames=args.frames, bracket=bracket,
                      gain=args.gain, depth_units=args.depth_units)
    except StereoCaptureError as exc:
        print(f"capture_stereo: {exc}", file=sys.stderr)
        return 3
    print(f"capture_stereo: {len(doc['sets'])} sets x {args.frames} frames in {out}; baseline {doc['baseline_m'] * 1000:.2f} mm, "
          f"depth unit {doc['depth_scale']} m. Next: ./env.sh python tools/stereo_groove_study.py --real {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
