"""tests/fake_rs_dropout.py — failure injection for the camera fakes (crackvision.resilient_camera and
crackvision.capture_session): a fake clock, a scripted camera for `ResilientCamera`, and `FlakyRS`, the
tests/fake_rs.py `pyrealsense2` stand-in with a cable that falls out and comes back, possibly as USB 2."""

from __future__ import annotations

import time

import numpy as np

from crackvision.recording import CaptureFrame
from fake_rs import FakeDevice, FakePipeline, FakeRS

UNPLUGGED = "Device disconnected. Failed to reconnect: No device connected"   # librealsense's text (+ the timeout)


class FakeClock:
    """`clock` and `sleep` for ResilientCamera: sleeping advances the clock, nothing really waits."""

    def __init__(self, start: float = 1_800_000_000.0) -> None:
        self.t = start
        self.sleeps: list[float] = []

    def __call__(self) -> float:
        return self.t

    def sleep(self, seconds: float) -> None:
        self.sleeps.append(seconds)
        self.t += seconds

    def advance(self, seconds: float) -> None:
        self.t += seconds


def make_frame(i: int, w: int = 64, h: int = 48, mono_ns: int | None = None, number: int | None = None) -> CaptureFrame:
    rgb = np.full((h, w, 3), i % 251, np.uint8)
    rgb[:, : w // 2, 0] = 200
    depth = np.full((h, w), 1000 + i, np.uint16)
    n = i + 1 if number is None else number
    return CaptureFrame(i, rgb, depth, 1000.0 + i / 30, "hardware_clock", 1000.0 + i / 30, "hardware_clock", n, n,
                        int(i * 1e9 / 30) if mono_ns is None else mono_ns)


def info(usb: str | None = "3.2", w: int = 64, h: int = 48) -> dict:
    device = {"name": "Fake D405", "serial": "FAKE0001", "firmware": "5.17.0.10"}
    if usb is not None:
        device["usb_type"] = usb
    return {"device": device, "color": {"width": w, "height": h, "fps": 30, "format": "rgb8"},
            "depth": {"width": w, "height": h, "fps": 30, "format": "z16"},
            "color_intrinsics": {"fx": 60.0, "fy": 60.0, "ppx": w / 2, "ppy": h / 2, "model": "none",
                                 "coeffs": [0.0] * 5, "width": w, "height": h},
            "depth_scale_m_per_unit": 1e-4,
            "extrinsics_depth_to_color": {"rotation": [1, 0, 0, 0, 1, 0, 0, 0, 1], "translation": [0.0, 0.0, 0.0]},
            "aligned_to": "color"}


class Conn:
    """One connection of a ScriptedCamera: `frames` frames, then `error` (None = the source just ends; frames=None
    = it never fails). `stall_s` makes the frame with that source index take that long on the given clock."""

    def __init__(self, frames: int | None = 5,
                 error: Exception | None = RuntimeError("Frame didn't arrive within 2000"),
                 usb: str | None = "3.2", stall_at: int | None = None, stall_s: float = 0.0, exit_error: bool = False):
        self.frames, self.error, self.usb = frames, error, usb
        self.stall_at, self.stall_s, self.exit_error = stall_at, stall_s, exit_error


class _ScriptedSource:
    def __init__(self, camera: "ScriptedCamera", conn: Conn) -> None:
        self.camera, self.conn = camera, conn
        self.session_info = info(conn.usb, camera.w, camera.h)
        self.entered = self.exited = False

    def __enter__(self) -> "_ScriptedSource":
        self.entered = True
        return self

    def __exit__(self, *exc: object) -> None:
        self.exited = True
        if self.conn.exit_error:
            raise RuntimeError("stop() cannot be called before start()")

    def frames(self, n: int | None = None):
        i = 0
        while self.conn.frames is None or i < self.conn.frames:
            if self.conn.stall_at == i and self.camera.clock is not None:
                self.camera.clock.advance(self.conn.stall_s)
            yield make_frame(i, self.camera.w, self.camera.h)
            self.camera.delivered += 1
            i += 1
        if self.conn.error is not None:
            raise self.conn.error


class ScriptedCamera:
    """`open_fn` for ResilientCamera. `script` is a list: an Exception = this open attempt fails with it, a Conn =
    this attempt connects. Past the end of the script every attempt fails with `after`, or, if `after` is a Conn,
    connects to it."""

    def __init__(self, script: list, clock: FakeClock | None = None, w: int = 64, h: int = 48,
                 after: Exception | Conn | None = None) -> None:
        self.script, self.clock, self.w, self.h = list(script), clock, w, h
        self.after = after if after is not None else RuntimeError("the script ran out")
        self.opens = 0
        self.open_times: list[float] = []
        self.sources: list[_ScriptedSource] = []
        self.delivered = 0

    def __call__(self) -> _ScriptedSource:
        self.opens += 1
        if self.clock is not None:
            self.open_times.append(self.clock())
        step = self.script.pop(0) if self.script else self.after
        if isinstance(step, Exception):
            raise step
        source = _ScriptedSource(self, step)
        self.sources.append(source)
        return source


class _FlakyPipeline(FakePipeline):
    def __init__(self, world: "FlakyRS") -> None:
        super().__init__(world)
        self.limit: int | None = None
        self.dead = False

    def start(self, config):
        w = self.world
        if not w.present():
            raise RuntimeError("No device connected")
        if w.refuse_on_usb2 and not w.device.info["usb_type_descriptor"].startswith("3"):
            raise RuntimeError("Couldn't resolve requests")
        self.limit = w.next_limit()
        w.starts += 1
        return super().start(config)

    def wait_for_frames(self, timeout_ms=5000):
        w = self.world
        if self.dead or self.stopped:
            raise RuntimeError("wait_for_frames cannot be called before start()")
        if not w.plugged or (self.limit is not None and self.n >= self.limit):
            if w.plugged:
                w.unplug()
            self.dead = True
            raise RuntimeError(f"{UNPLUGGED}{timeout_ms}")
        if w.frame_period_s:
            time.sleep(w.frame_period_s)
        return super().wait_for_frames(timeout_ms)


class FlakyRS(FakeRS):
    """FakeRS with a cable. `plan` is one dict per dropout, consumed in order:
        {"frames": N, "absent_s": S, "usb": "2.1"}
    the pipeline of that connection delivers N framesets (warm-up and the one start() reads included) and then
    fails as an unplugged D405 does; the device is missing from query_devices() for S seconds of `clock`, then it
    is back with that USB link. After the plan the camera stays. `refuse_on_usb2`: on a link below USB 3 the device
    is listed but pipeline.start() fails, as the real D405 does for modes USB 2 cannot carry.
    `frame_period_s` paces wait_for_frames in real time (tests that run the CLI)."""

    def __init__(self, plan=(), clock=time.monotonic, refuse_on_usb2: bool = False, frame_period_s: float = 0.0,
                 **kwargs) -> None:
        super().__init__(**kwargs)
        self.plan = [dict(p) for p in plan]
        self.clock, self.refuse_on_usb2, self.frame_period_s = clock, refuse_on_usb2, frame_period_s
        self.plugged = True
        self.back_at: float | None = None
        self.back_usb = "3.2"
        self.starts = 0
        self.unplugs = 0

    def next_limit(self) -> int | None:
        return self.plan[0]["frames"] if self.plan else None

    def unplug(self) -> None:
        step = self.plan.pop(0) if self.plan else {}
        self.plugged = False
        self.unplugs += 1
        self.back_at = self.clock() + float(step.get("absent_s", 0.0))
        self.back_usb = step.get("usb", "3.2")

    def present(self) -> bool:
        if not self.plugged and self.back_at is not None and self.clock() >= self.back_at:
            self.plugged = True
            self.device.info["usb_type_descriptor"] = self.back_usb
        return self.plugged

    def context(self):
        from types import SimpleNamespace
        return SimpleNamespace(query_devices=lambda: list(self.devices) if self.present() else [])

    def pipeline(self):
        p = _FlakyPipeline(self)
        self.pipelines.append(p)
        return p


__all__ = ["Conn", "FakeClock", "FakeDevice", "FlakyRS", "ScriptedCamera", "UNPLUGGED", "info", "make_frame"]
